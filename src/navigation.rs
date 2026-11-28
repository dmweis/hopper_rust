//! Reactive map navigation. Mapper observations and browser intent both expire.

use crate::mapping_client::MapPose;
use crate::motion_controller::walking::MoveCommand;
use nalgebra::Vector2;
use serde::{Deserialize, Serialize};
use std::{
    f64::consts::{PI, TAU},
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};
use tokio::sync::watch;

const HEADINGS: usize = 24;
const ANGLE_STEP: f64 = TAU / HEADINGS as f64;
const MIN_CLEARANCE_MM: u16 = 150;
pub(crate) const MAX_GOAL_DISTANCE_M: f64 = 3.0;
const ARRIVAL_RADIUS_M: f64 = 0.15;
const MAX_SAMPLE_AGE: Duration = Duration::from_millis(700);
pub(crate) const BROWSER_TIMEOUT: Duration = Duration::from_millis(800);
const MOTION_TIMEOUT: Duration = Duration::from_millis(250);
const PROGRESS_TIMEOUT: Duration = Duration::from_secs(8);
const RUN_TIMEOUT: Duration = Duration::from_secs(180);
const STEP_M: f32 = 0.015;

#[derive(Debug, Clone, PartialEq, Eq, Deserialize, Serialize)]
pub struct NavigationMap {
    pub service_instance_id: String,
    pub tracker_generation: u64,
    pub map_id: String,
}

#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
pub struct NavigationTarget {
    #[serde(flatten)]
    pub map: NavigationMap,
    pub attempt_id: u64,
    pub x_m: f64,
    pub y_m: f64,
}

impl NavigationTarget {
    fn offset(&self, pose: MapPose) -> (f64, f64) {
        (self.x_m - pose.x_m, self.y_m - pose.y_m)
    }
}

#[derive(Deserialize)]
pub(crate) struct NavigationPose {
    #[serde(flatten)]
    pub map: NavigationMap,
    mode: String,
    pose_stale: bool,
    status: String,
    timestamp: ScanTimestamp,
    pose: MapPose,
    navigation: LocalClearance,
}

#[derive(Deserialize)]
struct ScanTimestamp {
    seconds: u64,
    nanos: u32,
}

#[derive(Deserialize)]
struct LocalClearance {
    clearance_mm: [u16; HEADINGS],
}

pub(crate) struct Observation {
    pub map: NavigationMap,
    pose: MapPose,
    clearance_mm: [u16; HEADINGS],
    valid_until: Instant,
}

impl NavigationPose {
    pub fn observation(self, now: Instant) -> Option<Observation> {
        if self.mode != "localization"
            || self.pose_stale
            || self.status != "accepted"
            || self.timestamp.nanos >= 1_000_000_000
            || ![self.pose.x_m, self.pose.y_m, self.pose.yaw_rad]
                .iter()
                .all(|value| value.is_finite())
            || self
                .navigation
                .clearance_mm
                .iter()
                .any(|limit| *limit > 500)
        {
            return None;
        }
        let capture =
            UNIX_EPOCH.checked_add(Duration::new(self.timestamp.seconds, self.timestamp.nanos))?;
        let age = SystemTime::now().duration_since(capture).ok()?;
        Some(Observation {
            map: self.map,
            pose: self.pose,
            clearance_mm: self.navigation.clearance_mm,
            valid_until: now + MAX_SAMPLE_AGE.checked_sub(age)?,
        })
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum NavigationPhase {
    #[default]
    Idle,
    Walking,
    WaitingForClearance,
    Arrived,
    Blocked,
    Stalled,
    Stopped,
    TrackingUnavailable,
    RobotBusy,
    GoalOutOfRange,
}

#[derive(Debug, Default, Clone, PartialEq, Serialize)]
pub struct NavigationStatus {
    pub phase: NavigationPhase,
    pub target: Option<NavigationTarget>,
}

#[derive(Debug, Default)]
pub(crate) struct Navigation {
    pub status: NavigationStatus,
    run: Option<Run>,
}

#[derive(Debug)]
struct Run {
    browser: watch::Receiver<Instant>,
    started: Instant,
    best_distance: f64,
    progress: Instant,
}

pub(crate) enum NavigationUpdate {
    Walk(MoveCommand, Instant),
    Stop,
}

impl Navigation {
    pub fn active(&self) -> bool {
        self.run.is_some()
    }

    pub fn start(
        &mut self,
        target: NavigationTarget,
        browser: watch::Receiver<Instant>,
        observation: Option<Observation>,
        ready: bool,
        now: Instant,
    ) {
        if self.active() {
            return;
        }
        let phase = if browser.has_changed().is_err() || now >= *browser.borrow() + BROWSER_TIMEOUT
        {
            NavigationPhase::Stopped
        } else if !ready {
            NavigationPhase::RobotBusy
        } else if let Some(observation) =
            observation.filter(|sample| sample.map == target.map && now < sample.valid_until)
        {
            let (x, y) = target.offset(observation.pose);
            let distance = x.hypot(y);
            if !distance.is_finite() || distance > MAX_GOAL_DISTANCE_M {
                NavigationPhase::GoalOutOfRange
            } else if distance <= ARRIVAL_RADIUS_M {
                NavigationPhase::Arrived
            } else {
                self.run = Some(Run {
                    browser,
                    started: now,
                    best_distance: distance,
                    progress: now,
                });
                NavigationPhase::Walking
            }
        } else {
            NavigationPhase::TrackingUnavailable
        };
        self.status = NavigationStatus {
            phase,
            target: Some(target),
        };
    }

    pub fn stop(&mut self, phase: NavigationPhase) -> bool {
        if self.run.take().is_none() {
            return false;
        }
        self.status.phase = phase;
        true
    }

    pub fn tick(
        &mut self,
        observation: Option<Observation>,
        ready: bool,
        now: Instant,
    ) -> Option<NavigationUpdate> {
        let run = self.run.as_mut()?;
        let browser_deadline = *run.browser.borrow() + BROWSER_TIMEOUT;
        let target = self
            .status
            .target
            .as_ref()
            .expect("active navigation has a target");
        let observation =
            observation.filter(|sample| sample.map == target.map && now < sample.valid_until);
        let phase = if run.browser.has_changed().is_err() || now >= browser_deadline {
            NavigationPhase::Stopped
        } else if !ready {
            NavigationPhase::RobotBusy
        } else if let Some(sample) = observation {
            let (x, y) = target.offset(sample.pose);
            let distance = x.hypot(y);
            let heading = choose_heading(y.atan2(x) - sample.pose.yaw_rad, &sample.clearance_mm);
            if distance <= ARRIVAL_RADIUS_M {
                NavigationPhase::Arrived
            } else {
                if distance <= run.best_distance - 0.05 {
                    run.best_distance = distance;
                    run.progress = now;
                }
                if now.duration_since(run.started) >= RUN_TIMEOUT {
                    NavigationPhase::Stalled
                } else if now.duration_since(run.progress) >= PROGRESS_TIMEOUT {
                    if heading.is_some() {
                        NavigationPhase::Stalled
                    } else {
                        NavigationPhase::Blocked
                    }
                } else if let Some(heading) = heading {
                    self.status.phase = NavigationPhase::Walking;
                    let scale = ((distance - ARRIVAL_RADIUS_M) / 0.20).clamp(0.35, 1.0) as f32;
                    let direction = Vector2::new(heading.cos() as f32, heading.sin() as f32);
                    let deadline = (now + MOTION_TIMEOUT)
                        .min(browser_deadline)
                        .min(sample.valid_until);
                    return Some(NavigationUpdate::Walk(
                        MoveCommand::new(direction * STEP_M * scale, 0.0),
                        deadline,
                    ));
                } else {
                    self.status.phase = NavigationPhase::WaitingForClearance;
                    return Some(NavigationUpdate::Stop);
                }
            }
        } else {
            NavigationPhase::TrackingUnavailable
        };
        self.stop(phase);
        Some(NavigationUpdate::Stop)
    }
}

fn choose_heading(desired: f64, clearance: &[u16; HEADINGS]) -> Option<f64> {
    clearance
        .iter()
        .enumerate()
        .filter(|(_, limit)| **limit >= MIN_CLEARANCE_MM)
        .map(|(i, limit)| {
            let heading = i as f64 * ANGLE_STEP;
            let error = ((heading - desired + PI).rem_euclid(TAU) - PI).abs();
            (heading, error, *limit)
        })
        .filter(|(_, error, _)| *error <= PI / 3.0)
        .min_by(|(_, left, left_clearance), (_, right, right_clearance)| {
            left.total_cmp(right)
                .then_with(|| right_clearance.cmp(left_clearance))
        })
        .map(|(heading, _, _)| heading)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn target() -> NavigationTarget {
        NavigationTarget {
            map: NavigationMap {
                service_instance_id: "mapper".into(),
                tracker_generation: 2,
                map_id: "room".into(),
            },
            attempt_id: 1,
            x_m: 1.0,
            y_m: 0.0,
        }
    }

    fn observation(now: Instant, clearance_mm: [u16; HEADINGS]) -> Observation {
        Observation {
            map: target().map,
            pose: MapPose {
                x_m: 0.0,
                y_m: 0.0,
                yaw_rad: 0.0,
            },
            clearance_mm,
            valid_until: now + MAX_SAMPLE_AGE,
        }
    }

    #[test]
    fn walks_in_the_lidar_frame_and_tries_a_clear_side_heading() {
        let now = Instant::now();
        let (_browser, lease) = watch::channel(now);
        let mut navigation = Navigation::default();
        let mut scan = observation(now, [0; HEADINGS]);
        scan.pose.yaw_rad = PI / 2.0;
        scan.clearance_mm[19] = 300;
        navigation.start(
            target(),
            lease,
            Some(observation(now, [500; HEADINGS])),
            true,
            now,
        );
        let Some(NavigationUpdate::Walk(command, deadline)) =
            navigation.tick(Some(scan), true, now)
        else {
            panic!("expected a sidestep");
        };
        assert!(command.direction().x > 0.0 && command.direction().y < -0.01);
        assert_eq!(command.rotation(), 0.0);
        assert_eq!(deadline, now + MOTION_TIMEOUT);
    }

    #[test]
    fn waits_for_clearance_then_stops_if_blocked() {
        let now = Instant::now();
        let (browser, lease) = watch::channel(now);
        let mut navigation = Navigation::default();
        navigation.start(
            target(),
            lease,
            Some(observation(now, [500; HEADINGS])),
            true,
            now,
        );
        assert!(matches!(
            navigation.tick(Some(observation(now, [0; HEADINGS])), true, now),
            Some(NavigationUpdate::Stop)
        ));
        assert_eq!(
            navigation.status.phase,
            NavigationPhase::WaitingForClearance
        );
        let later = now + PROGRESS_TIMEOUT;
        browser.send_replace(later);
        navigation.tick(Some(observation(later, [0; HEADINGS])), true, later);
        assert_eq!(navigation.status.phase, NavigationPhase::Blocked);
        assert!(!navigation.active());
    }

    #[test]
    fn a_mappers_wire_pose_expires_at_the_scan_deadline() {
        let start = Instant::now();
        let capture = UNIX_EPOCH.elapsed().unwrap();
        let clearance_mm = [500u16; HEADINGS];
        let make_pose = |stamp: Duration| {
            serde_json::from_value::<NavigationPose>(serde_json::json!({
                "service_instance_id": "mapper",
                "tracker_generation": 2,
                "map_id": "room",
                "mode": "localization",
                "pose_stale": false,
                "status": "accepted",
                "timestamp": { "seconds": stamp.as_secs(), "nanos": stamp.subsec_nanos() },
                "pose": { "x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0 },
                "navigation": { "clearance_mm": clearance_mm },
            }))
            .unwrap()
        };
        let sample = make_pose(capture).observation(start).unwrap();
        let deadline = sample.valid_until;
        let (browser, lease) = watch::channel(start);
        let mut navigation = Navigation::default();
        navigation.start(
            target(),
            lease,
            Some(observation(start, [500; HEADINGS])),
            true,
            start,
        );
        browser.send_replace(deadline);

        assert!(matches!(
            navigation.tick(Some(sample), true, deadline),
            Some(NavigationUpdate::Stop)
        ));
        assert_eq!(
            navigation.status.phase,
            NavigationPhase::TrackingUnavailable
        );
        assert!(make_pose(capture - MAX_SAMPLE_AGE)
            .observation(start)
            .is_none());
    }

    #[test]
    fn rejects_replaced_tracker_and_stops_when_the_browser_leaves() {
        let now = Instant::now();
        let (browser, lease) = watch::channel(now);
        let mut navigation = Navigation::default();
        let mut replaced = observation(now, [500; HEADINGS]);
        replaced.map.tracker_generation += 1;
        navigation.start(target(), lease.clone(), Some(replaced), true, now);
        assert_eq!(
            navigation.status.phase,
            NavigationPhase::TrackingUnavailable
        );
        navigation.start(
            target(),
            lease,
            Some(observation(now, [500; HEADINGS])),
            true,
            now,
        );
        drop(browser);
        assert!(matches!(
            navigation.tick(Some(observation(now, [500; HEADINGS])), true, now),
            Some(NavigationUpdate::Stop)
        ));
        assert_eq!(navigation.status.phase, NavigationPhase::Stopped);
    }
}
