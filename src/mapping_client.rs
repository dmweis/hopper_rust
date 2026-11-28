//! Client for the LiDAR mapping and localization service
//!
//! The service runs as its own process (`hopper-lidar-mapping serve`), subscribes to
//! the point cloud this binary publishes and answers JSON queries under a zenoh prefix.
//! This keeps its status and latest pose for the web interface, passes commands to it
//! and turns the LiDAR on while it's mapping or localizing.

use crate::configuration::MappingConfig;
use crate::error::HopperError;
use crate::sensors::Sensors;
use anyhow::{anyhow, Context};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::{
    sync::{
        atomic::{AtomicU64, Ordering},
        Arc,
    },
    time::{Duration, SystemTime, UNIX_EPOCH},
};
use tokio::sync::watch;
use tracing::*;
use zenoh::{bytes::Encoding, sample::SampleKind, Session};

/// Building the search grid for a large map takes a while on the Raspberry Pi
const QUERY_TIMEOUT: Duration = Duration::from_secs(15);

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
}

impl MappingCommand {
    pub fn op(&self) -> &'static str {
        match self {
            MappingCommand::StartMapping { .. } => "start_mapping",
            MappingCommand::SaveMap { .. } => "save_map",
            MappingCommand::Localize { .. } => "localize",
            MappingCommand::Idle { .. } => "idle",
            MappingCommand::DeleteMap { .. } => "delete_map",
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

/// Pose of the LiDAR in the map frame
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct MapPose {
    pub x_m: f64,
    pub y_m: f64,
    pub yaw_rad: f64,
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
    /// Whether the service is mapping or localizing and needs scans
    fn needs_lidar(&self) -> bool {
        self.online
            && self
                .status
                .as_ref()
                .and_then(|status| status.get("mode"))
                .and_then(Value::as_str)
                .is_some_and(|mode| mode != "idle")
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

    async fn query(&self, suffix: &str, payload: Option<String>) -> anyhow::Result<Value> {
        let key = format!("{}/{suffix}", self.prefix);
        let mut get = self.session.get(&key).timeout(QUERY_TIMEOUT);
        if let Some(payload) = payload {
            get = get.payload(payload).encoding(Encoding::APPLICATION_JSON);
        }
        let replies = get.await.map_err(HopperError::ZenohError)?;
        let reply = replies
            .recv_async()
            .await
            .map_err(|_| anyhow!("the mapping service did not reply, is it running?"))?;
        let bytes = match reply.into_result() {
            Ok(sample) => sample.payload().to_bytes().into_owned(),
            Err(error) => error.payload().to_bytes().into_owned(),
        };
        serde_json::from_slice(&bytes).context("parsing the mapping service reply")
    }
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
    }
}
