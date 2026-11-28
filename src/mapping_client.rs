//! Client for the LiDAR mapping and localization service
//!
//! The service runs as its own process (`hopper-lidar-mapping serve`), subscribes to
//! the point cloud this binary publishes and answers JSON queries under a zenoh prefix.
//! This keeps its status and latest pose for the web interface, passes commands to it
//! and turns the LiDAR on while it's mapping or localizing.

use crate::configuration::MappingConfig;
use crate::error::HopperError;
use crate::navigation::{NavigationPose, Observation};
use crate::sensors::Sensors;
use anyhow::{anyhow, Context};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::{
    sync::{
        atomic::{AtomicU64, Ordering},
        Arc,
    },
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};
use tokio::sync::watch;
use tracing::*;
use zenoh::{bytes::Encoding, handlers::RingChannel, sample::SampleKind, Session};

/// Building the search grid for a large map takes a while on the Raspberry Pi
const QUERY_TIMEOUT: Duration = Duration::from_secs(15);
/// Plans should take ~50 ms. Navigation asks again rather than wait for a slow one.
const PLAN_TIMEOUT: Duration = Duration::from_secs(2);

/// A command for the mapping service, see its README for details
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "op", rename_all = "snake_case")]
pub enum MappingCommand {
    /// Start a fresh map from the next scan
    StartMapping {
        #[serde(default)]
        discard_unsaved: bool,
    },
    /// Save the map being built under a new name. Mapping continues.
    SaveMap {
        map_id: String,
    },
    /// Track against a saved map. Searches the whole map when `initial_pose` is left out.
    Localize {
        map_id: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        initial_pose: Option<MapPose>,
        #[serde(default)]
        discard_unsaved: bool,
    },
    /// Stop mapping or localizing
    Idle {
        #[serde(default)]
        discard_unsaved: bool,
    },
    DeleteMap {
        map_id: String,
    },
    /// Record raw scans. The service names the recording from the time when `recording_id` is left out.
    StartRecording {
        #[serde(default, skip_serializing_if = "Option::is_none")]
        recording_id: Option<String>,
    },
    StopRecording,
    DeleteRecording {
        recording_id: String,
    },
}

impl MappingCommand {
    pub fn op(&self) -> &'static str {
        match self {
            MappingCommand::StartMapping { .. } => "start_mapping",
            MappingCommand::SaveMap { .. } => "save_map",
            MappingCommand::Localize { .. } => "localize",
            MappingCommand::Idle { .. } => "idle",
            MappingCommand::DeleteMap { .. } => "delete_map",
            MappingCommand::StartRecording { .. } => "start_recording",
            MappingCommand::StopRecording => "stop_recording",
            MappingCommand::DeleteRecording { .. } => "delete_recording",
        }
    }

    /// Whether a successful command changes the list of saved maps
    pub fn changes_catalog(&self) -> bool {
        matches!(
            self,
            MappingCommand::SaveMap { .. } | MappingCommand::DeleteMap { .. }
        )
    }
}

/// The two files of a recording
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RecordingFile {
    /// `<id>.hplidar`, the raw point clouds
    Scans,
    /// `<id>.poses.jsonl`, the poses the service computed while recording
    Poses,
}

impl RecordingFile {
    /// Split a download name like `hall.hplidar` into the recording ID and file
    pub fn from_file_name(name: &str) -> Option<(&str, Self)> {
        if let Some(id) = name.strip_suffix(".hplidar") {
            Some((id, Self::Scans))
        } else {
            name.strip_suffix(".poses.jsonl")
                .map(|id| (id, Self::Poses))
        }
    }

    fn key(self) -> &'static str {
        match self {
            Self::Scans => "hplidar",
            Self::Poses => "poses",
        }
    }

    pub fn content_type(self) -> &'static str {
        match self {
            Self::Scans => "application/octet-stream",
            Self::Poses => "application/x-ndjson",
        }
    }
}

/// Pose of the LiDAR in the map frame
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct MapPose {
    pub x_m: f64,
    pub y_m: f64,
    pub yaw_rad: f64,
}

/// A point in the map frame
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct MapPoint {
    pub x_m: f64,
    pub y_m: f64,
}

/// `plan` query: a path from the mapper's latest accepted pose to `goal`
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlanRequest {
    pub goal: MapPoint,
    pub map_id: String,
    pub tracker_generation: u64,
}

/// Path for a [`PlanRequest`], in the map frame of the LiDAR origin
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Plan {
    pub map_id: String,
    pub tracker_generation: u64,
    pub start: MapPoint,
    /// Where the path ends. Not the requested goal when `goal_adjusted` is set.
    pub goal: MapPoint,
    /// The goal was moved to the nearest reachable free cell
    pub goal_adjusted: bool,
    /// From the start to the goal, line of sight waypoints at most 0.5 m apart
    pub path: Vec<MapPoint>,
    pub length_m: f64,
}

/// Error the mapping service replied with
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MappingError {
    pub code: String,
    pub message: String,
}

impl MappingError {
    fn unreachable(error: anyhow::Error) -> Self {
        Self {
            code: "unreachable".to_owned(),
            message: format!("{error:#}"),
        }
    }

    fn from_reply(reply: &Value) -> Option<Self> {
        if reply.get("ok").and_then(Value::as_bool) != Some(false) {
            return None;
        }
        let error = reply.get("error");
        let field = |name| {
            error
                .and_then(|error| error.get(name))
                .and_then(Value::as_str)
                .unwrap_or_default()
                .to_owned()
        };
        Some(Self {
            code: field("code"),
            message: field("message"),
        })
    }
}

#[derive(Debug, Clone, Default, PartialEq, Serialize)]
pub struct MappingServiceStatus {
    /// Whether the mapping service is running
    pub online: bool,
    /// Latest status the service published, as it sent it. None until the first one arrives.
    pub status: Option<Value>,
}

impl MappingServiceStatus {
    /// Whether the service is mapping, localizing or recording and needs scans
    fn needs_lidar(&self) -> bool {
        let Some(status) = self.status.as_ref().filter(|_| self.online) else {
            return false;
        };
        let tracking = status
            .get("mode")
            .and_then(Value::as_str)
            .is_some_and(|mode| mode != "idle");
        let recording = status
            .get("recording")
            .is_some_and(|recording| !recording.is_null());
        tracking || recording
    }
}

/// A saved map's points as x, y pairs
#[derive(Debug, Clone, Serialize)]
pub struct MapPoints {
    /// x0, y0, x1, y1, ... in meters, rounded to millimeters
    pub points: Vec<f64>,
}

#[derive(Clone)]
pub struct MappingClient {
    session: Arc<Session>,
    prefix: String,
    status: watch::Receiver<MappingServiceStatus>,
    pose: watch::Receiver<Option<Arc<Value>>>,
    request_prefix: String,
    request_counter: Arc<AtomicU64>,
}

impl MappingClient {
    pub fn status(&self) -> watch::Receiver<MappingServiceStatus> {
        self.status.clone()
    }

    /// Latest pose message from the service, as it sent it
    pub fn pose(&self) -> watch::Receiver<Option<Arc<Value>>> {
        self.pose.clone()
    }

    pub(crate) fn navigation(&self, now: Instant) -> Option<Observation> {
        let status = self.status.borrow();
        let tracking = status.status.as_ref()?;
        if !status.online
            || tracking.get("mode")?.as_str()? != "localization"
            || tracking.get("tracking")?.as_str()? != "tracking"
        {
            return None;
        }
        let pose = self.pose.borrow();
        let observation = NavigationPose::deserialize(pose.as_deref()?)
            .ok()?
            .observation(now)?;
        let map = &observation.map;
        (tracking.get("service_instance_id")?.as_str()? == map.service_instance_id
            && tracking.get("tracker_generation")?.as_u64()? == map.tracker_generation
            && tracking.get("map_id")?.as_str()? == map.map_id)
            .then_some(observation)
    }

    pub async fn command(&self, command: &MappingCommand) -> Result<Value, MappingError> {
        #[derive(Serialize)]
        struct Request<'a> {
            request_id: String,
            #[serde(flatten)]
            command: &'a MappingCommand,
        }
        let request_id = format!(
            "{}-{}",
            self.request_prefix,
            self.request_counter.fetch_add(1, Ordering::Relaxed)
        );
        let request = serde_json::to_string(&Request {
            request_id,
            command,
        })
        .map_err(|error| MappingError::unreachable(error.into()))?;
        info!(%request, "Sending mapping command");
        let reply = self
            .query("command", Some(request))
            .await
            .map_err(MappingError::unreachable)?;
        match MappingError::from_reply(&reply) {
            Some(error) => {
                warn!(code = %error.code, message = %error.message, "Mapping command failed");
                Err(error)
            }
            None => Ok(reply),
        }
    }

    /// Saved maps as `[{"map_id": "...", "point_count": 123}]`
    pub async fn list_maps(&self) -> Result<Value, MappingError> {
        let reply = self
            .query("maps", None)
            .await
            .map_err(MappingError::unreachable)?;
        if let Some(error) = MappingError::from_reply(&reply) {
            return Err(error);
        }
        Ok(reply.get("maps").cloned().unwrap_or(Value::Array(vec![])))
    }

    /// Points of a saved map, or of the map in use when `map_id` is None
    pub async fn map_points(&self, map_id: Option<&str>) -> Result<MapPoints, MappingError> {
        let key = match map_id {
            Some(map_id) => format!("maps/{map_id}"),
            None => "active_map".to_owned(),
        };
        let reply = self
            .query(&key, None)
            .await
            .map_err(MappingError::unreachable)?;
        if let Some(error) = MappingError::from_reply(&reply) {
            return Err(error);
        }

        #[derive(Deserialize)]
        struct Document {
            points: Vec<Point>,
        }
        #[derive(Deserialize)]
        struct Point {
            x_m: f64,
            y_m: f64,
        }
        let document: Document = serde_json::from_value(reply)
            .map_err(|error| MappingError::unreachable(error.into()))?;
        let round = |value: f64| (value * 1000.0).round() / 1000.0;
        Ok(MapPoints {
            points: document
                .points
                .iter()
                .flat_map(|point| [round(point.x_m), round(point.y_m)])
                .collect(),
        })
    }

    /// Recordings as `[{"recording_id": "...", "bytes": 123, "poses_bytes": 45, "active": false, ...}]`
    pub async fn list_recordings(&self) -> Result<Value, MappingError> {
        let reply = self
            .query("recordings", None)
            .await
            .map_err(MappingError::unreachable)?;
        if let Some(error) = MappingError::from_reply(&reply) {
            return Err(error);
        }
        Ok(reply
            .get("recordings")
            .cloned()
            .unwrap_or(Value::Array(vec![])))
    }

    /// Up to 256 KiB of a recording file from `offset`. Empty at the end of the file.
    pub async fn recording_chunk(
        &self,
        recording_id: &str,
        file: RecordingFile,
        offset: u64,
    ) -> Result<Vec<u8>, MappingError> {
        let suffix = format!("recordings/{recording_id}/{}?offset={offset}", file.key());
        let (encoding, bytes) = self
            .query_raw(&suffix, None)
            .await
            .map_err(MappingError::unreachable)?;
        if encoding == Encoding::APPLICATION_OCTET_STREAM {
            return Ok(bytes);
        }
        let reply: Value = serde_json::from_slice(&bytes)
            .map_err(|error| MappingError::unreachable(error.into()))?;
        Err(
            MappingError::from_reply(&reply).unwrap_or_else(|| MappingError {
                code: "invalid_reply".to_owned(),
                message: "the mapping service sent JSON instead of recording data".to_owned(),
            }),
        )
    }

    /// Plan a path to the request's goal. Errors carry the service's codes, like `no_path`.
    pub async fn plan(&self, request: &PlanRequest) -> Result<Plan, MappingError> {
        let payload = serde_json::to_string(request)
            .map_err(|error| MappingError::unreachable(error.into()))?;
        let (_, bytes) = self
            .query_raw_with_timeout("plan", Some(payload), PLAN_TIMEOUT)
            .await
            .map_err(MappingError::unreachable)?;
        let reply: Value = serde_json::from_slice(&bytes)
            .map_err(|error| MappingError::unreachable(error.into()))?;
        parse_plan_reply(reply)
    }

    async fn query(&self, suffix: &str, payload: Option<String>) -> anyhow::Result<Value> {
        let (_, bytes) = self.query_raw(suffix, payload).await?;
        serde_json::from_slice(&bytes).context("parsing the mapping service reply")
    }

    async fn query_raw(
        &self,
        suffix: &str,
        payload: Option<String>,
    ) -> anyhow::Result<(Encoding, Vec<u8>)> {
        self.query_raw_with_timeout(suffix, payload, QUERY_TIMEOUT)
            .await
    }

    async fn query_raw_with_timeout(
        &self,
        suffix: &str,
        payload: Option<String>,
        timeout: Duration,
    ) -> anyhow::Result<(Encoding, Vec<u8>)> {
        let key = format!("{}/{suffix}", self.prefix);
        let mut get = self.session.get(&key).timeout(timeout);
        if let Some(payload) = payload {
            get = get.payload(payload).encoding(Encoding::APPLICATION_JSON);
        }
        let replies = get.await.map_err(HopperError::ZenohError)?;
        let reply = replies
            .recv_async()
            .await
            .map_err(|_| anyhow!("the mapping service did not reply, is it running?"))?;
        Ok(match reply.into_result() {
            Ok(sample) => (
                sample.encoding().clone(),
                sample.payload().to_bytes().into_owned(),
            ),
            Err(error) => (
                error.encoding().clone(),
                error.payload().to_bytes().into_owned(),
            ),
        })
    }
}

/// `{"ok": true, "result": {...}}` or `{"ok": false, "error": {...}}`
fn parse_plan_reply(reply: Value) -> Result<Plan, MappingError> {
    if let Some(error) = MappingError::from_reply(&reply) {
        return Err(error);
    }
    let invalid = |message: String| MappingError {
        code: "invalid_reply".to_owned(),
        message,
    };
    if reply.get("ok").and_then(Value::as_bool) != Some(true) {
        return Err(invalid("the plan reply has no \"ok\"".to_owned()));
    }
    let result = reply
        .get("result")
        .cloned()
        .ok_or_else(|| invalid("the plan reply has no result".to_owned()))?;
    serde_json::from_value(result).map_err(|error| invalid(format!("bad plan: {error}")))
}

pub async fn start_mapping_client(
    zenoh_session: Arc<Session>,
    config: &MappingConfig,
    sensors: Sensors,
) -> anyhow::Result<MappingClient> {
    let prefix = config.prefix.trim_end_matches('/').to_owned();
    let (status_sender, status) = watch::channel(MappingServiceStatus::default());
    let (pose_sender, pose) = watch::channel(None);

    let alive = zenoh_session
        .liveliness()
        .declare_subscriber(format!("{prefix}/alive"))
        .history(true)
        .await
        .map_err(HopperError::ZenohError)?;
    let status_subscriber = zenoh_session
        .declare_subscriber(format!("{prefix}/status"))
        .await
        .map_err(HopperError::ZenohError)?;
    let pose_subscriber = zenoh_session
        .declare_subscriber(format!("{prefix}/pose"))
        .with(RingChannel::new(1))
        .await
        .map_err(HopperError::ZenohError)?;

    tokio::spawn({
        let status_sender = status_sender.clone();
        async move {
            while let Ok(sample) = alive.recv_async().await {
                let online = sample.kind() == SampleKind::Put;
                info!(online, "Mapping service presence changed");
                status_sender.send_if_modified(|current| {
                    let changed = current.online != online;
                    current.online = online;
                    if !online {
                        current.status = None;
                    }
                    changed
                });
            }
        }
    });

    tokio::spawn(async move {
        while let Ok(sample) = status_subscriber.recv_async().await {
            match serde_json::from_slice::<Value>(&sample.payload().to_bytes()) {
                Ok(new_status) => {
                    status_sender.send_modify(|current| {
                        // a status can only come from a running service, even if
                        // its liveliness token hasn't arrived yet
                        current.online = true;
                        current.status = Some(new_status);
                    });
                }
                Err(error) => warn!(%error, "Bad mapping service status"),
            }
        }
    });

    tokio::spawn(async move {
        while let Ok(sample) = pose_subscriber.recv_async().await {
            match serde_json::from_slice::<Value>(&sample.payload().to_bytes()) {
                Ok(new_pose) => {
                    pose_sender.send_replace(Some(Arc::new(new_pose)));
                }
                Err(error) => warn!(%error, "Bad mapping service pose"),
            }
        }
    });

    // LiDAR follows the service's mode. Only changes count, so a remote can still
    // turn the LiDAR off while the service is mapping.
    tokio::spawn({
        let mut status = status.clone();
        async move {
            let mut needed = false;
            loop {
                let now_needed = status.borrow_and_update().needs_lidar();
                if now_needed != needed {
                    needed = now_needed;
                    sensors.set_mapping_active(needed);
                }
                if status.changed().await.is_err() {
                    break;
                }
            }
        }
    });

    let started = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_millis();
    Ok(MappingClient {
        session: zenoh_session,
        prefix,
        status,
        pose,
        request_prefix: format!("hopper-{started}"),
        request_counter: Arc::new(AtomicU64::new(0)),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn commands_serialize_like_the_service_expects() {
        let localize = MappingCommand::Localize {
            map_id: "workshop".to_owned(),
            initial_pose: None,
            discard_unsaved: false,
        };
        assert_eq!(
            serde_json::to_value(&localize).unwrap(),
            json!({"op": "localize", "map_id": "workshop", "discard_unsaved": false})
        );
        let seeded: MappingCommand = serde_json::from_value(json!({
            "op": "localize",
            "map_id": "workshop",
            "initial_pose": {"x_m": 1.0, "y_m": -0.5, "yaw_rad": 0.25}
        }))
        .unwrap();
        assert_eq!(
            seeded,
            MappingCommand::Localize {
                map_id: "workshop".to_owned(),
                initial_pose: Some(MapPose {
                    x_m: 1.0,
                    y_m: -0.5,
                    yaw_rad: 0.25
                }),
                discard_unsaved: false,
            }
        );
        let start: MappingCommand = serde_json::from_value(json!({"op": "start_mapping"})).unwrap();
        assert_eq!(start.op(), "start_mapping");
    }

    #[test]
    fn plan_requests_and_replies_match_the_service() {
        let request = PlanRequest {
            goal: MapPoint { x_m: 2.0, y_m: 1.0 },
            map_id: "living-room".to_owned(),
            tracker_generation: 12,
        };
        assert_eq!(
            serde_json::to_value(&request).unwrap(),
            json!({"goal": {"x_m": 2.0, "y_m": 1.0}, "map_id": "living-room", "tracker_generation": 12})
        );
        let plan = parse_plan_reply(json!({"ok": true, "result": {
            "map_id": "living-room", "tracker_generation": 12,
            "start": {"x_m": 0.1, "y_m": 0.0},
            "goal": {"x_m": 2.0, "y_m": 1.0},
            "goal_adjusted": false,
            "path": [{"x_m": 0.1, "y_m": 0.0}, {"x_m": 1.2, "y_m": 0.4}, {"x_m": 2.0, "y_m": 1.0}],
            "length_m": 2.1
        }}))
        .unwrap();
        assert_eq!(plan.path.len(), 3);
        assert_eq!(plan.path[1], MapPoint { x_m: 1.2, y_m: 0.4 });
        assert_eq!(plan.tracker_generation, 12);
        assert!(!plan.goal_adjusted);
        assert_eq!(plan.length_m, 2.1);

        let error = parse_plan_reply(
            json!({"ok": false, "error": {"code": "no_path", "message": "walled in"}}),
        )
        .unwrap_err();
        assert_eq!(error.code, "no_path");
        assert_eq!(
            parse_plan_reply(json!({"ok": true})).unwrap_err().code,
            "invalid_reply"
        );
        assert_eq!(
            parse_plan_reply(json!({"ok": true, "result": {"path": []}}))
                .unwrap_err()
                .code,
            "invalid_reply"
        );
    }

    #[test]
    fn reads_errors_from_replies() {
        let error = MappingError::from_reply(&json!({
            "request_id": "1",
            "ok": false,
            "error": {"code": "unsaved_changes", "message": "save first"}
        }))
        .unwrap();
        assert_eq!(error.code, "unsaved_changes");
        assert_eq!(MappingError::from_reply(&json!({"ok": true})), None);
        assert_eq!(MappingError::from_reply(&json!({"version": 1})), None);
    }

    #[test]
    fn lidar_is_needed_while_mapping_or_localizing() {
        let status = |online, mode: &str| MappingServiceStatus {
            online,
            status: Some(json!({ "mode": mode })),
        };
        assert!(status(true, "mapping").needs_lidar());
        assert!(status(true, "localization").needs_lidar());
        assert!(!status(true, "idle").needs_lidar());
        assert!(!status(false, "mapping").needs_lidar());
        assert!(!MappingServiceStatus::default().needs_lidar());
        let recording = MappingServiceStatus {
            online: true,
            status: Some(json!({"mode": "idle", "recording": {"recording_id": "rec-1"}})),
        };
        assert!(recording.needs_lidar());
        let stopped = MappingServiceStatus {
            online: true,
            status: Some(json!({"mode": "idle", "recording": null})),
        };
        assert!(!stopped.needs_lidar());
    }

    #[test]
    fn splits_download_names() {
        assert_eq!(
            RecordingFile::from_file_name("hall.hplidar"),
            Some(("hall", RecordingFile::Scans))
        );
        assert_eq!(
            RecordingFile::from_file_name("hall.poses.jsonl"),
            Some(("hall", RecordingFile::Poses))
        );
        assert_eq!(RecordingFile::from_file_name("hall.json"), None);
        let start: MappingCommand =
            serde_json::from_value(json!({"op": "start_recording"})).unwrap();
        assert_eq!(
            serde_json::to_value(&start).unwrap(),
            json!({"op": "start_recording"})
        );
    }
}
