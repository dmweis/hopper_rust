//! Map navigation along planned paths. Mapper observations, plans and browser intent all expire.
//!
//! The mapping service plans a path on its occupancy grid. Navigation asks for one when it
//! starts, then again every [`REPLAN_INTERVAL`], when Hopper drifts off the path and when it
//! has waited for clearance for [`CLEARANCE_REPLAN_DELAY`]. Plans arrive over zenoh while the
//! control loop keeps ticking: [`Navigation::plan_request`] hands out the queries and
//! [`Navigation::plan_reply`] takes the answers, and ticks only use a plan while it's fresh.
//!
//! Every tick follows a carrot [`LOOKAHEAD_M`] along the path from the closest point on it,
//! turned into the LiDAR frame with the pose yaw. The mapper's local clearance then picks the
//! heading closest to it, like before. Hopper walks holonomically and doesn't turn.

use crate::mapping_client::{MapPoint, MapPose, MappingError, Plan, PlanRequest};
use crate::motion_controller::walking::MoveCommand;
use nalgebra::Vector2;
use serde::{Deserialize, Serialize};
use std::{
    f64::consts::{PI, TAU},
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};
use tokio::sync::watch;
use tracing::*;

const HEADINGS: usize = 24;
const ANGLE_STEP: f64 = TAU / HEADINGS as f64;
const MIN_CLEARANCE_MM: u16 = 150;
/// Sanity bound on the straight line distance to a goal. The planner decides what's reachable.
pub(crate) const MAX_GOAL_DISTANCE_M: f64 = 30.0;
const ARRIVAL_RADIUS_M: f64 = 0.15;
const MAX_SAMPLE_AGE: Duration = Duration::from_millis(700);
pub(crate) const BROWSER_TIMEOUT: Duration = Duration::from_millis(800);
const MOTION_TIMEOUT: Duration = Duration::from_millis(250);
const PROGRESS_TIMEOUT: Duration = Duration::from_secs(8);
/// A run may take this long, plus [`RUN_TIMEOUT_PER_M`] for every meter of the first plan
const RUN_TIMEOUT: Duration = Duration::from_secs(180);
/// Enough for walking the path at 5 cm/s on top of [`RUN_TIMEOUT`]
const RUN_TIMEOUT_PER_M: Duration = Duration::from_secs(20);
const MAX_RUN_TIMEOUT: Duration = Duration::from_secs(20 * 60);
const STEP_M: f32 = 0.015;
/// How far ahead along the path the carrot is
const LOOKAHEAD_M: f64 = 0.35;
/// Closest path points are searched from this far behind the last one...
const PATH_SEARCH_BEHIND_M: f64 = 0.1;
/// ...to this far ahead of it, so a path that doubles back past a thin wall can't skip ahead
const PATH_SEARCH_AHEAD_M: f64 = 1.0;
/// Further from the path than this asks for a new plan
const OFF_PATH_M: f64 = 0.25;
const REPLAN_INTERVAL: Duration = Duration::from_millis(1500);
/// Waiting for clearance this long asks for a new plan
const CLEARANCE_REPLAN_DELAY: Duration = Duration::from_secs(1);
/// Shortest time between plan requests, also the retry delay after a failed one
const MIN_REPLAN_GAP: Duration = Duration::from_millis(300);
/// A plan request without an answer for this long is given up on
const PLAN_REQUEST_TIMEOUT: Duration = Duration::from_millis(2500);
/// Plans older than this, counted from their request, aren't followed
const MAX_PLAN_AGE: Duration = Duration::from_secs(5);
/// Without a plan to follow for this long navigation gives up
const PLAN_UNAVAILABLE_TIMEOUT: Duration = Duration::from_secs(4);
/// Longest path accepted from the mapper
const MAX_PATH_POINTS: usize = 4096;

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
    /// Waiting for a path from the mapping service, standing still
    Planning,
    Walking,
    WaitingForClearance,
    Arrived,
    Blocked,
    Stalled,
    Stopped,
    TrackingUnavailable,
    RobotBusy,
    GoalOutOfRange,
    /// The planner found no way to the goal
    NoPath,
    /// No free cell near the goal
    GoalBlocked,
    GoalOutsideMap,
    /// The mapping service didn't answer with a usable plan
    PlannerUnavailable,
}

impl NavigationPhase {
    /// Phase a failed plan ends navigation with, None for errors worth retrying
    fn from_plan_error(error: &MappingError) -> Option<Self> {
        match error.code.as_str() {
            "no_path" => Some(Self::NoPath),
            "goal_blocked" => Some(Self::GoalBlocked),
            "goal_outside_map" => Some(Self::GoalOutsideMap),
            "not_localized" | "stale_tracker" => Some(Self::TrackingUnavailable),
            // busy, unreachable, timeouts, older services without a planner
            _ => None,
        }
    }
}

/// The path being followed, for the web interface
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct NavigationPlan {
    pub path: Vec<MapPoint>,
    pub goal: MapPoint,
    pub goal_adjusted: bool,
    pub length_m: f64,
}

#[derive(Debug, Default, Clone, PartialEq, Serialize)]
pub struct NavigationStatus {
    pub phase: NavigationPhase,
    pub target: Option<NavigationTarget>,
    /// Latest plan of the current or last run
    pub plan: Option<NavigationPlan>,
}

#[derive(Debug, Default)]
pub(crate) struct Navigation {
    pub status: NavigationStatus,
    run: Option<Run>,
    /// IDs of plan requests, unique for the life of the process
    plan_requests: u64,
}

#[derive(Debug)]
struct Run {
    browser: watch::Receiver<Instant>,
    started: Instant,
    deadline: Instant,
    /// Shortest remaining path length so far
    best_remaining: f64,
    progress: Instant,
    plan: Option<FollowedPlan>,
    /// Plan request waiting for an answer and when it was sent
    in_flight: Option<(u64, Instant)>,
    last_request: Option<Instant>,
    /// Last time there was a fresh plan to follow, or the start
    last_usable_plan: Instant,
    off_path: bool,
    waiting_since: Option<Instant>,
}

/// A plan query to send with [`crate::mapping_client::MappingClient::plan`]
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct PlanQuery {
    pub id: u64,
    pub request: PlanRequest,
}

/// The answer to a [`PlanQuery`]
#[derive(Debug, Clone)]
pub(crate) struct PlanReply {
    pub id: u64,
    pub result: Result<Plan, MappingError>,
}

pub(crate) enum NavigationUpdate {
    Walk(MoveCommand, Instant),
    Stop,
}

/// Where to head next on a path
#[derive(Debug, Clone, Copy, PartialEq)]
struct PathFollow {
    carrot: Vector2<f64>,
    /// Distance from the closest point on the path
    off_path_m: f64,
    /// Along the path from the closest point, plus the way back to it
    remaining_m: f64,
}

#[derive(Debug, Clone)]
struct FollowedPlan {
    points: Vec<Vector2<f64>>,
    /// Path length up to each point
    distances: Vec<f64>,
    goal: Vector2<f64>,
    requested: Instant,
    /// Path length to the last closest point
    progress_m: f64,
    /// Not followed yet
    new: bool,
}

impl FollowedPlan {
    /// Checks the plan belongs to the target's map and is well formed
    fn new(plan: &Plan, target: &NavigationTarget, requested: Instant) -> Result<Self, String> {
        if plan.map_id != target.map.map_id
            || plan.tracker_generation != target.map.tracker_generation
        {
            return Err(format!(
                "plan for {} generation {}",
                plan.map_id, plan.tracker_generation
            ));
        }
        if plan.path.is_empty() || plan.path.len() > MAX_PATH_POINTS {
            return Err(format!("path with {} points", plan.path.len()));
        }
        let points: Vec<_> = plan
            .path
            .iter()
            .map(|point| Vector2::new(point.x_m, point.y_m))
            .collect();
        if !points
            .iter()
            .chain(std::iter::once(&Vector2::new(plan.goal.x_m, plan.goal.y_m)))
            .all(|point| point.x.is_finite() && point.y.is_finite())
        {
            return Err("path with invalid points".to_owned());
        }
        let mut distances = Vec::with_capacity(points.len());
        let mut total = 0.0;
        distances.push(0.0);
        for pair in points.windows(2) {
            total += (pair[1] - pair[0]).norm();
            distances.push(total);
        }
        Ok(Self {
            goal: *points.last().expect("checked not empty"),
            points,
            distances,
            requested,
            progress_m: 0.0,
            new: true,
        })
    }

    fn length(&self) -> f64 {
        *self.distances.last().unwrap_or(&0.0)
    }

    /// Point `distance` along the path, clamped to its ends
    fn point_at(&self, distance: f64) -> Vector2<f64> {
        let segment = self
            .distances
            .windows(2)
            .position(|pair| distance <= pair[1])
            .unwrap_or(self.points.len().saturating_sub(2));
        let Some(end) = self.points.get(segment + 1) else {
            return self.points[0];
        };
        let start = self.points[segment];
        let length = self.distances[segment + 1] - self.distances[segment];
        if length <= f64::EPSILON {
            return *end;
        }
        let t = ((distance - self.distances[segment]) / length).clamp(0.0, 1.0);
        start + (end - start) * t
    }

    /// Find the closest point near the last one and the carrot ahead of it
    fn follow(&mut self, position: Vector2<f64>) -> PathFollow {
        let from = (self.progress_m - PATH_SEARCH_BEHIND_M).max(0.0);
        let to = self.progress_m + PATH_SEARCH_AHEAD_M;
        let mut best = (f64::INFINITY, self.progress_m.min(self.length()));
        if self.points.len() == 1 {
            best = ((position - self.points[0]).norm(), 0.0);
        }
        for (segment, pair) in self.points.windows(2).enumerate() {
            let (start_distance, end_distance) =
                (self.distances[segment], self.distances[segment + 1]);
            if end_distance < from || start_distance > to {
                continue;
            }
            let length = end_distance - start_distance;
            let along = if length <= f64::EPSILON {
                0.0
            } else {
                (position - pair[0]).dot(&(pair[1] - pair[0])) / length
            };
            let distance_on_path = (start_distance + along.clamp(0.0, length)).clamp(from, to);
            let closest = self.point_at(distance_on_path);
            let distance = (position - closest).norm();
            if distance < best.0 {
                best = (distance, distance_on_path);
            }
        }
        let (off_path_m, progress_m) = best;
        self.progress_m = progress_m;
        PathFollow {
            carrot: self.point_at(progress_m + LOOKAHEAD_M),
            off_path_m,
            remaining_m: self.length() - progress_m + off_path_m,
        }
    }
}

fn run_timeout(path_length_m: f64) -> Duration {
    RUN_TIMEOUT
        .saturating_add(RUN_TIMEOUT_PER_M.mul_f64(path_length_m.clamp(0.0, 1000.0)))
        .min(MAX_RUN_TIMEOUT)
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
                    deadline: now + RUN_TIMEOUT,
                    best_remaining: f64::INFINITY,
                    progress: now,
                    plan: None,
                    in_flight: None,
                    last_request: None,
                    last_usable_plan: now,
                    off_path: false,
                    waiting_since: None,
                });
                NavigationPhase::Planning
            }
        } else {
            NavigationPhase::TrackingUnavailable
        };
        self.status = NavigationStatus {
            phase,
            target: Some(target),
            plan: None,
        };
    }

    pub fn stop(&mut self, phase: NavigationPhase) -> bool {
        if self.run.take().is_none() {
            return false;
        }
        self.status.phase = phase;
        true
    }

    /// The plan query to send now, if one is due
    ///
    /// Due without a plan, when the plan is [`REPLAN_INTERVAL`] old, when Hopper is off the
    /// path, and once after waiting for clearance for [`CLEARANCE_REPLAN_DELAY`].
    /// Only one is in flight at a time.
    pub fn plan_request(&mut self, now: Instant) -> Option<PlanQuery> {
        let run = self.run.as_mut()?;
        if let Some((_, sent)) = run.in_flight {
            if now.saturating_duration_since(sent) < PLAN_REQUEST_TIMEOUT {
                return None;
            }
            debug!("Plan request timed out");
            run.in_flight = None;
        }
        if run
            .last_request
            .is_some_and(|last| now.saturating_duration_since(last) < MIN_REPLAN_GAP)
        {
            return None;
        }
        let due = match &run.plan {
            None => true,
            Some(plan) => {
                now.saturating_duration_since(plan.requested) >= REPLAN_INTERVAL
                    || run.off_path
                    || run.waiting_since.is_some_and(|since| {
                        let replan_at = since + CLEARANCE_REPLAN_DELAY;
                        now >= replan_at && plan.requested < replan_at
                    })
            }
        };
        if !due {
            return None;
        }
        let target = self.status.target.as_ref()?;
        self.plan_requests += 1;
        run.in_flight = Some((self.plan_requests, now));
        run.last_request = Some(now);
        Some(PlanQuery {
            id: self.plan_requests,
            request: PlanRequest {
                goal: MapPoint {
                    x_m: target.x_m,
                    y_m: target.y_m,
                },
                map_id: target.map.map_id.clone(),
                tracker_generation: target.map.tracker_generation,
            },
        })
    }

    /// Take the answer to a plan query. Stops navigation for errors the planner won't recover from.
    pub fn plan_reply(&mut self, reply: PlanReply) -> Option<NavigationUpdate> {
        let run = self.run.as_mut()?;
        let requested = match run.in_flight {
            Some((id, sent)) if id == reply.id => sent,
            // an old request that timed out, or one from an earlier run
            _ => return None,
        };
        run.in_flight = None;
        let target = self.status.target.as_ref()?;
        match reply.result {
            Ok(plan) => match FollowedPlan::new(&plan, target, requested) {
                Ok(followed) => {
                    if run.plan.is_none() {
                        run.deadline = run.started + run_timeout(followed.length());
                    }
                    run.plan = Some(followed);
                    run.off_path = false;
                    self.status.plan = Some(NavigationPlan {
                        path: plan.path,
                        goal: plan.goal,
                        goal_adjusted: plan.goal_adjusted,
                        length_m: plan.length_m,
                    });
                    None
                }
                Err(reason) => {
                    warn!(%reason, "Ignoring an unusable plan");
                    None
                }
            },
            Err(error) => match NavigationPhase::from_plan_error(&error) {
                Some(phase) => {
                    info!(code = %error.code, message = %error.message, "Planning failed");
                    self.stop(phase);
                    Some(NavigationUpdate::Stop)
                }
                None => {
                    debug!(code = %error.code, message = %error.message, "Planning failed, retrying");
                    None
                }
            },
        }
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
            let position = Vector2::new(sample.pose.x_m, sample.pose.y_m);
            let plan = run
                .plan
                .as_mut()
                .filter(|plan| now.saturating_duration_since(plan.requested) <= MAX_PLAN_AGE);
            if now >= run.deadline {
                NavigationPhase::Stalled
            } else if let Some(plan) = plan {
                run.last_usable_plan = now;
                let follow = plan.follow(position);
                if std::mem::take(&mut plan.new) {
                    // a new route can be longer than the old one
                    run.best_remaining = run.best_remaining.max(follow.remaining_m);
                }
                let goal_distance = (plan.goal - position).norm();
                if goal_distance <= ARRIVAL_RADIUS_M {
                    NavigationPhase::Arrived
                } else {
                    run.off_path = follow.off_path_m > OFF_PATH_M;
                    if follow.remaining_m <= run.best_remaining - 0.05 {
                        run.best_remaining = follow.remaining_m;
                        run.progress = now;
                    }
                    let toward = follow.carrot - position;
                    let heading = choose_heading(
                        toward.y.atan2(toward.x) - sample.pose.yaw_rad,
                        &sample.clearance_mm,
                    );
                    if now.duration_since(run.progress) >= PROGRESS_TIMEOUT {
                        if heading.is_some() {
                            NavigationPhase::Stalled
                        } else {
                            NavigationPhase::Blocked
                        }
                    } else if let Some(heading) = heading {
                        run.waiting_since = None;
                        self.status.phase = NavigationPhase::Walking;
                        let scale = ((goal_distance.min(follow.remaining_m) - ARRIVAL_RADIUS_M)
                            / 0.20)
                            .clamp(0.35, 1.0) as f32;
                        let direction = Vector2::new(heading.cos() as f32, heading.sin() as f32);
                        let deadline = (now + MOTION_TIMEOUT)
                            .min(browser_deadline)
                            .min(sample.valid_until);
                        return Some(NavigationUpdate::Walk(
                            MoveCommand::new(direction * STEP_M * scale, 0.0),
                            deadline,
                        ));
                    } else {
                        run.waiting_since.get_or_insert(now);
                        self.status.phase = NavigationPhase::WaitingForClearance;
                        return Some(NavigationUpdate::Stop);
                    }
                }
            } else if now.saturating_duration_since(run.last_usable_plan)
                >= PLAN_UNAVAILABLE_TIMEOUT
            {
                NavigationPhase::PlannerUnavailable
            } else {
                // stand still until a fresh plan arrives
                run.waiting_since = None;
                self.status.phase = NavigationPhase::Planning;
                return Some(NavigationUpdate::Stop);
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

    fn at(now: Instant, x_m: f64, y_m: f64, yaw_rad: f64) -> Observation {
        let mut sample = observation(now, [500; HEADINGS]);
        sample.pose = MapPose { x_m, y_m, yaw_rad };
        sample
    }

    fn plan(path: &[(f64, f64)]) -> Plan {
        let path: Vec<_> = path
            .iter()
            .map(|&(x_m, y_m)| MapPoint { x_m, y_m })
            .collect();
        Plan {
            map_id: "room".into(),
            tracker_generation: 2,
            start: path[0],
            goal: *path.last().unwrap(),
            goal_adjusted: false,
            length_m: 0.0,
            path,
        }
    }

    fn straight_plan() -> Plan {
        plan(&[(0.0, 0.0), (0.5, 0.0), (1.0, 0.0)])
    }

    /// Start navigating to [`target`] and answer the first plan request with `answer`
    fn started(
        now: Instant,
        lease: watch::Receiver<Instant>,
        answer: Result<Plan, MappingError>,
    ) -> (Navigation, Option<NavigationUpdate>) {
        let mut navigation = Navigation::default();
        navigation.start(
            target(),
            lease,
            Some(observation(now, [500; HEADINGS])),
            true,
            now,
        );
        assert_eq!(navigation.status.phase, NavigationPhase::Planning);
        let query = navigation.plan_request(now).expect("asks for a plan");
        assert_eq!(
            query.request,
            PlanRequest {
                goal: MapPoint { x_m: 1.0, y_m: 0.0 },
                map_id: "room".into(),
                tracker_generation: 2,
            }
        );
        let update = navigation.plan_reply(PlanReply {
            id: query.id,
            result: answer,
        });
        (navigation, update)
    }

    fn error(code: &str) -> MappingError {
        MappingError {
            code: code.into(),
            message: "test".into(),
        }
    }

    fn followed(path: &[(f64, f64)]) -> FollowedPlan {
        FollowedPlan::new(&plan(path), &target(), Instant::now()).unwrap()
    }

    #[test]
    fn carrot_is_a_lookahead_past_the_closest_point() {
        let mut path = followed(&[(0.0, 0.0), (0.5, 0.0), (0.5, 1.0)]);
        let follow = path.follow(Vector2::new(0.1, 0.05));
        assert!((follow.carrot - Vector2::new(0.45, 0.0)).norm() < 1e-9);
        assert!((follow.off_path_m - 0.05).abs() < 1e-9);
        assert!((follow.remaining_m - (1.4 + 0.05)).abs() < 1e-9);
        // around the corner
        let follow = path.follow(Vector2::new(0.4, 0.0));
        assert!((follow.carrot - Vector2::new(0.5, 0.25)).norm() < 1e-9);
        // clamped to the end
        let follow = path.follow(Vector2::new(0.5, 0.9));
        assert!((follow.carrot - Vector2::new(0.5, 1.0)).norm() < 1e-9);
        assert!((follow.remaining_m - 0.1).abs() < 1e-9);
        // a single point path leads to that point
        let mut point = followed(&[(0.3, 0.2)]);
        let follow = point.follow(Vector2::new(0.0, 0.0));
        assert!((follow.carrot - Vector2::new(0.3, 0.2)).norm() < 1e-9);
    }

    #[test]
    fn closest_point_doesnt_skip_ahead_past_a_thin_wall() {
        // out 2 m, around and back on the other side of a wall at y = 0.1
        let mut path = followed(&[(0.0, 0.0), (2.0, 0.0), (2.0, 0.2), (0.0, 0.2)]);
        let follow = path.follow(Vector2::new(0.2, 0.08));
        // the way back passes 0.12 m away, but that's 3.8 m along the path
        assert!(follow.carrot.y < 0.01, "{follow:?}");
        assert!((path.progress_m - 0.2).abs() < 1e-9);
    }

    #[test]
    fn carrot_is_turned_into_the_lidar_frame() {
        let now = Instant::now();
        let (_browser, lease) = watch::channel(now);
        let (mut navigation, _) = started(now, lease, Ok(straight_plan()));
        // facing +Y in the map, the goal is to the robot's right
        let Some(NavigationUpdate::Walk(command, _)) =
            navigation.tick(Some(at(now, 0.0, 0.0, PI / 2.0)), true, now)
        else {
            panic!("expected walking");
        };
        let direction = command.direction();
        assert!(
            direction.y < -0.01 && direction.x.abs() < 1e-3,
            "{direction:?}"
        );
        assert_eq!(command.rotation(), 0.0);
        assert_eq!(navigation.status.phase, NavigationPhase::Walking);
        assert_eq!(navigation.status.plan.as_ref().unwrap().path.len(), 3);
    }

    #[test]
    fn walks_in_the_lidar_frame_and_tries_a_clear_side_heading() {
        let now = Instant::now();
        let (_browser, lease) = watch::channel(now);
        let (mut navigation, _) = started(now, lease, Ok(straight_plan()));
        let mut scan = observation(now, [0; HEADINGS]);
        scan.pose.yaw_rad = PI / 2.0;
        scan.clearance_mm[19] = 300;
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
    fn stands_still_until_the_first_plan() {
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
        let query = navigation.plan_request(now).unwrap();
        assert!(matches!(
            navigation.tick(Some(observation(now, [500; HEADINGS])), true, now),
            Some(NavigationUpdate::Stop)
        ));
        assert_eq!(navigation.status.phase, NavigationPhase::Planning);
        assert!(navigation.active());
        navigation.plan_reply(PlanReply {
            id: query.id,
            result: Ok(straight_plan()),
        });
        let later = now + Duration::from_millis(100);
        browser.send_replace(later);
        assert!(matches!(
            navigation.tick(Some(observation(later, [500; HEADINGS])), true, later),
            Some(NavigationUpdate::Walk(..))
        ));
    }

    #[test]
    fn plan_errors_end_with_their_own_phase() {
        for (code, phase) in [
            ("no_path", NavigationPhase::NoPath),
            ("goal_blocked", NavigationPhase::GoalBlocked),
            ("goal_outside_map", NavigationPhase::GoalOutsideMap),
            ("not_localized", NavigationPhase::TrackingUnavailable),
            ("stale_tracker", NavigationPhase::TrackingUnavailable),
        ] {
            let now = Instant::now();
            let (_browser, lease) = watch::channel(now);
            let (navigation, update) = started(now, lease, Err(error(code)));
            assert!(matches!(update, Some(NavigationUpdate::Stop)), "{code}");
            assert_eq!(navigation.status.phase, phase, "{code}");
            assert!(!navigation.active());
        }
    }

    #[test]
    fn retries_busy_planners_then_gives_up() {
        let now = Instant::now();
        let (browser, lease) = watch::channel(now);
        let (mut navigation, update) = started(now, lease, Err(error("busy")));
        assert!(update.is_none());
        assert!(navigation.active());
        assert!(
            navigation.plan_request(now).is_none(),
            "waits before retrying"
        );
        let retry = now + MIN_REPLAN_GAP;
        let query = navigation.plan_request(retry).expect("retries");
        navigation.plan_reply(PlanReply {
            id: query.id,
            result: Err(error("unreachable")),
        });
        let mut time = retry;
        while time < now + PLAN_UNAVAILABLE_TIMEOUT {
            browser.send_replace(time);
            assert!(matches!(
                navigation.tick(Some(observation(time, [500; HEADINGS])), true, time),
                Some(NavigationUpdate::Stop)
            ));
            assert_eq!(navigation.status.phase, NavigationPhase::Planning);
            time += Duration::from_millis(50);
        }
        browser.send_replace(time);
        navigation.tick(Some(observation(time, [500; HEADINGS])), true, time);
        assert_eq!(navigation.status.phase, NavigationPhase::PlannerUnavailable);
        assert!(!navigation.active());
    }

    #[test]
    fn ignores_stale_and_foreign_plans() {
        let now = Instant::now();
        let (_browser, lease) = watch::channel(now);
        let mut navigation = Navigation::default();
        navigation.start(
            target(),
            lease,
            Some(observation(now, [500; HEADINGS])),
            true,
            now,
        );
        let first = navigation.plan_request(now).unwrap();
        // the request times out and a new one goes out
        let later = now + PLAN_REQUEST_TIMEOUT;
        let second = navigation.plan_request(later).unwrap();
        assert_ne!(first.id, second.id);
        navigation.plan_reply(PlanReply {
            id: first.id,
            result: Err(error("no_path")),
        });
        assert!(navigation.active(), "a late reply doesn't count");
        let mut other_map = straight_plan();
        other_map.tracker_generation = 3;
        navigation.plan_reply(PlanReply {
            id: second.id,
            result: Ok(other_map),
        });
        assert!(navigation.status.plan.is_none());
        assert!(navigation.active());
    }

    #[test]
    fn replans_on_a_timer_off_the_path_and_while_waiting() {
        let now = Instant::now();
        let (browser, lease) = watch::channel(now);
        let (mut navigation, _) = started(now, lease, Ok(straight_plan()));
        let tick = |navigation: &mut Navigation, sample: Observation, time: Instant| {
            browser.send_replace(time);
            navigation.tick(Some(sample), true, time)
        };
        // on the path and fresh: nothing to ask
        let soon = now + MIN_REPLAN_GAP;
        tick(&mut navigation, at(soon, 0.1, 0.0, 0.0), soon);
        assert!(navigation.plan_request(soon).is_none());
        // the plan gets old
        let old = now + REPLAN_INTERVAL;
        tick(&mut navigation, at(old, 0.1, 0.0, 0.0), old);
        let query = navigation.plan_request(old).expect("replans on a timer");
        assert!(navigation.plan_request(old).is_none(), "one at a time");
        navigation.plan_reply(PlanReply {
            id: query.id,
            result: Ok(straight_plan()),
        });

        // pushed off the path
        let pushed = old + MIN_REPLAN_GAP;
        tick(&mut navigation, at(pushed, 0.2, 0.4, 0.0), pushed);
        let query = navigation
            .plan_request(pushed)
            .expect("replans off the path");
        navigation.plan_reply(PlanReply {
            id: query.id,
            result: Ok(plan(&[(0.2, 0.4), (1.0, 0.0)])),
        });

        // blocked: waits, then asks once after a second
        let blocked = pushed + MIN_REPLAN_GAP;
        let mut wall = at(blocked, 0.2, 0.4, 0.0);
        wall.clearance_mm = [0; HEADINGS];
        assert!(matches!(
            tick(&mut navigation, wall, blocked),
            Some(NavigationUpdate::Stop)
        ));
        assert_eq!(
            navigation.status.phase,
            NavigationPhase::WaitingForClearance
        );
        assert!(navigation.plan_request(blocked).is_none());
        let waited = blocked + CLEARANCE_REPLAN_DELAY;
        let mut wall = at(waited, 0.2, 0.4, 0.0);
        wall.clearance_mm = [0; HEADINGS];
        tick(&mut navigation, wall, waited);
        let query = navigation
            .plan_request(waited)
            .expect("replans while waiting");
        navigation.plan_reply(PlanReply {
            id: query.id,
            result: Ok(plan(&[(0.2, 0.4), (1.0, 0.0)])),
        });
        let still = waited + MIN_REPLAN_GAP;
        let mut wall = at(still, 0.2, 0.4, 0.0);
        wall.clearance_mm = [0; HEADINGS];
        tick(&mut navigation, wall, still);
        assert!(
            navigation.plan_request(still).is_none(),
            "only once per wait"
        );
    }

    #[test]
    fn stops_following_an_old_plan() {
        let now = Instant::now();
        let (browser, lease) = watch::channel(now);
        let (mut navigation, _) = started(now, lease, Ok(straight_plan()));
        let mut time = now;
        while time <= now + MAX_PLAN_AGE {
            browser.send_replace(time);
            navigation.tick(Some(at(time, 0.1, 0.0, 0.0)), true, time);
            time += Duration::from_millis(250);
        }
        assert_eq!(navigation.status.phase, NavigationPhase::Walking);
        let old = now + MAX_PLAN_AGE + Duration::from_millis(1);
        browser.send_replace(old);
        assert!(matches!(
            navigation.tick(Some(at(old, 0.1, 0.0, 0.0)), true, old),
            Some(NavigationUpdate::Stop)
        ));
        assert_eq!(navigation.status.phase, NavigationPhase::Planning);
    }

    #[test]
    fn arrives_at_an_adjusted_goal() {
        let now = Instant::now();
        let (_browser, lease) = watch::channel(now);
        let mut adjusted = plan(&[(0.0, 0.0), (0.8, 0.0)]);
        adjusted.goal_adjusted = true;
        let (mut navigation, _) = started(now, lease, Ok(adjusted));
        navigation.tick(Some(at(now, 0.7, 0.0, 0.0)), true, now);
        assert_eq!(navigation.status.phase, NavigationPhase::Arrived);
        assert!(navigation.status.plan.as_ref().unwrap().goal_adjusted);
        assert!(!navigation.active());
    }

    #[test]
    fn far_goals_are_fine_up_to_the_sanity_bound() {
        let now = Instant::now();
        let (_browser, lease) = watch::channel(now);
        let mut navigation = Navigation::default();
        let mut far = target();
        far.x_m = 12.0;
        navigation.start(
            far.clone(),
            lease.clone(),
            Some(observation(now, [500; HEADINGS])),
            true,
            now,
        );
        assert_eq!(navigation.status.phase, NavigationPhase::Planning);
        navigation.stop(NavigationPhase::Stopped);
        far.x_m = MAX_GOAL_DISTANCE_M + 1.0;
        navigation.start(
            far,
            lease,
            Some(observation(now, [500; HEADINGS])),
            true,
            now,
        );
        assert_eq!(navigation.status.phase, NavigationPhase::GoalOutOfRange);
        assert!(run_timeout(30.0) > RUN_TIMEOUT + Duration::from_secs(500));
        assert_eq!(run_timeout(1e9), MAX_RUN_TIMEOUT);
    }

    #[test]
    fn waits_for_clearance_then_stops_if_blocked() {
        let now = Instant::now();
        let (browser, lease) = watch::channel(now);
        let (mut navigation, _) = started(now, lease, Ok(straight_plan()));
        assert!(matches!(
            navigation.tick(Some(observation(now, [0; HEADINGS])), true, now),
            Some(NavigationUpdate::Stop)
        ));
        assert_eq!(
            navigation.status.phase,
            NavigationPhase::WaitingForClearance
        );
        // keep the plan fresh while blocked
        let mut time = now;
        while time < now + PROGRESS_TIMEOUT {
            time += Duration::from_millis(500);
            if let Some(query) = navigation.plan_request(time) {
                navigation.plan_reply(PlanReply {
                    id: query.id,
                    result: Ok(straight_plan()),
                });
            }
            browser.send_replace(time);
            navigation.tick(Some(observation(time, [0; HEADINGS])), true, time);
        }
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
        let (mut navigation, _) = started(start, lease, Ok(straight_plan()));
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
        assert!(navigation.plan_request(now).is_none());
        let (mut navigation, _) = started(now, lease, Ok(straight_plan()));
        drop(browser);
        assert!(matches!(
            navigation.tick(Some(observation(now, [500; HEADINGS])), true, now),
            Some(NavigationUpdate::Stop)
        ));
        assert_eq!(navigation.status.phase, NavigationPhase::Stopped);
        assert!(navigation.plan_request(now).is_none());
    }

    #[test]
    fn stops_when_the_robot_gets_busy() {
        let now = Instant::now();
        let (_browser, lease) = watch::channel(now);
        let (mut navigation, _) = started(now, lease, Ok(straight_plan()));
        assert!(matches!(
            navigation.tick(Some(observation(now, [500; HEADINGS])), false, now),
            Some(NavigationUpdate::Stop)
        ));
        assert_eq!(navigation.status.phase, NavigationPhase::RobotBusy);
    }

    #[test]
    fn status_serializes_the_plan_for_the_browser() {
        let now = Instant::now();
        let (_browser, lease) = watch::channel(now);
        let (navigation, _) = started(now, lease, Ok(straight_plan()));
        let json = serde_json::to_value(&navigation.status).unwrap();
        assert_eq!(json["phase"], "planning");
        assert_eq!(
            json["plan"]["path"][1],
            serde_json::json!({"x_m": 0.5, "y_m": 0.0})
        );
        assert_eq!(json["plan"]["goal_adjusted"], false);
        assert_eq!(
            serde_json::to_value(NavigationPhase::PlannerUnavailable).unwrap(),
            "planner_unavailable"
        );
    }
}
