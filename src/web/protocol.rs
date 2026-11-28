//! Messages between the browser and the hopper binary, sent as JSON over a WebSocket
//!
//! Keep in sync with `web/src/protocol.ts`.

use crate::mapping_client::{MappingCommand, MappingError, MappingServiceStatus};
use crate::motion_controller::gait::{GaitConfig, GaitType, Limit};
use crate::motion_controller::phoenix::{PhoenixGaitTable, PhoenixGaitTables};
use crate::motion_controller::{BodyState, DanceMove, LiftedLeg, MotionStatus};
use crate::navigation::{NavigationStatus, NavigationTarget};
use crate::zenoh_remotes::remote_controller::WalkingConfigMsg;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Sent by the browser
#[derive(Debug, Clone, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ClientMessage {
    /// Walk. Values are -1.0 to 1.0: `x` forward, `y` left, `yaw` turning left.
    ///
    /// Scaled by the walking config. The browser repeats this while driving,
    /// the robot stops if it doesn't hear from the browser for [`DRIVE_TIMEOUT_MS`].
    Drive {
        x: f32,
        y: f32,
        yaw: f32,
    },
    /// Hold a body pose while standing still. Values are -1.0 to 1.0.
    ///
    /// `x` forward, `y` left, `z` up. `roll`, `pitch` and `yaw` follow the
    /// Steam Controller pose mode. Repeated like [`ClientMessage::Drive`].
    Pose {
        x: f32,
        y: f32,
        z: f32,
        roll: f32,
        pitch: f32,
        yaw: f32,
    },
    /// Stop walking and return to the neutral pose
    Stop,
    BodyState {
        state: BodyState,
    },
    /// Change walking settings. Fields left out stay as they are.
    WalkingConfig(WalkingConfigMsg),
    /// Switch between the regular and fast stride and step time, like the left paddle
    SpeedMode {
        fast: bool,
    },
    /// Body height offset in meters, positive is higher
    HeightOffset {
        meters: f32,
    },
    Dance {
        dance: DanceMove,
    },
    /// Compliance slope for every servo
    ComplianceSlope {
        value: u8,
    },
    /// Moving speed for every servo
    MotorSpeed {
        value: u16,
    },
    /// Everything on the settings page back to what the robot starts with
    ResetSettings,
    FaceColor {
        color: String,
    },
    FaceAnimation {
        animation: String,
    },
    FaceRandom,
    FaceDefault,
    Say {
        text: String,
    },
    RandomAstromech,
    RandomSound,
    /// Turn the LiDAR on or off. Turning it off also stops high fives.
    SetLidar {
        active: bool,
    },
    /// Turn high five detection on or off. Turning it on also turns the LiDAR on.
    SetHighFives {
        active: bool,
    },
    /// Turn face tracking on or off. While it's on Hopper turns to look at faces.
    SetFaceTracking {
        active: bool,
    },
    SetWakeWordListening {
        listening: bool,
    },
    /// Pass a command to the mapping service. Answered with [`ServerMessage::MappingReply`].
    Mapping {
        command: MappingCommand,
    },
    /// Answered with [`ServerMessage::MappingMaps`]
    MappingListMaps,
    /// Start walking to a goal in the current saved map
    NavigationStart {
        target: NavigationTarget,
    },
    /// Renew the goal owned by this connection
    NavigationKeepalive,
    /// Release the goal owned by this connection
    NavigationRelease,
    /// Points of a saved map, or of the map in use when `map_id` is left out.
    /// Answered with [`ServerMessage::MappingMap`].
    MappingGetMap {
        #[serde(default)]
        map_id: Option<String>,
        #[serde(default)]
        request_id: Option<u64>,
    },
}

/// Robot stops walking if the browser stays silent for this long while driving
pub const DRIVE_TIMEOUT_MS: u64 = 400;

/// Sent to the browser
#[derive(Debug, Clone, Serialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ServerMessage {
    /// Sent once after connecting
    Hello(Box<Hello>),
    /// Sent when something changes and at least once a second
    Status(Box<Status>),
    Error {
        message: String,
    },
    /// Latest pose from the mapping service, as it sent it
    MappingPose {
        pose: serde_json::Value,
    },
    /// Saved maps, as `[{"map_id": "...", "point_count": 123}]`
    MappingMaps {
        maps: serde_json::Value,
    },
    MappingMap {
        #[serde(skip_serializing_if = "Option::is_none")]
        request_id: Option<u64>,
        /// None for the map in use
        map_id: Option<String>,
        /// x0, y0, x1, y1, ... in meters
        points: Vec<f64>,
    },
    /// Result of a [`ClientMessage::Mapping`] command or a failed map request
    MappingReply {
        op: &'static str,
        /// The mapping service's error, or None if the request worked
        error: Option<MappingError>,
    },
}

#[derive(Debug, Clone, Serialize)]
pub struct Hello {
    pub gaits: Vec<GaitInfo>,
    pub dances: Vec<DanceInfo>,
    pub face_colors: Vec<&'static str>,
    pub face_animations: Vec<&'static str>,
    pub limits: Limits,
    /// Phoenix's own gait tables, for resetting edited ones
    pub phoenix_default_tables: BTreeMap<GaitType, PhoenixGaitTable>,
    /// How often the browser should repeat drive and pose messages
    pub drive_repeat_ms: u64,
}

#[derive(Debug, Clone, Serialize)]
pub struct GaitInfo {
    pub id: GaitType,
    pub name: &'static str,
    pub engine: GaitEngine,
}

#[derive(Debug, Clone, Copy, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum GaitEngine {
    Original,
    Phase,
    Phoenix,
}

#[derive(Debug, Clone, Serialize)]
pub struct DanceInfo {
    pub id: DanceMove,
    pub name: &'static str,
}

#[derive(Debug, Clone, Copy, Serialize)]
pub struct Range {
    pub min: f32,
    pub max: f32,
    pub step: f32,
}

impl Range {
    const fn new(min: f32, max: f32, step: f32) -> Self {
        Self { min, max, step }
    }

    /// Same range the robot clamps the setting to
    const fn from_limit(limit: Limit, step: f32) -> Self {
        Self::new(limit.min, limit.max, step)
    }

    /// `None` for values that aren't finite
    pub fn clamp(&self, value: f32) -> Option<f32> {
        value.is_finite().then(|| value.clamp(self.min, self.max))
    }
}

/// Ranges the web remote accepts for each setting. Values outside are clamped.
#[derive(Debug, Clone, Copy, Serialize)]
pub struct Limits {
    pub max_step_distance_m: Range,
    pub step_time_ms: Range,
    pub step_height_m: Range,
    pub max_yaw_rate_deg: Range,
    pub balance_strength: Range,
    pub swing_scale: Range,
    pub vertical_lift: Range,
    pub lift_boost: Range,
    pub height_offset_m: Range,
    pub compliance_slope: Range,
    pub motor_speed: Range,
    pub max_balance_shift_m: Range,
    pub balance_shift_speed_mps: Range,
    pub balance_lookahead: Range,
    pub max_balance_lookahead_s: Range,
    pub balance_shift_penalty: Range,
    pub direction_deceleration_m: Range,
    pub rotation_deceleration_deg: Range,
    pub phoenix_balance_center_height_m: Range,
    pub phoenix_home_position_limit_m: Range,
    pub phoenix_home_rotation_limit_deg: Range,
    pub non_walk_step_height_m: Range,
    pub body_translation_step_m: Range,
    pub body_rotation_step_deg: Range,
}

pub const LIMITS: Limits = Limits {
    max_step_distance_m: Range::new(0.005, 0.05, 0.001),
    step_time_ms: Range::new(100.0, 1000.0, 10.0),
    step_height_m: Range::new(0.01, 0.06, 0.001),
    max_yaw_rate_deg: Range::new(5.0, 45.0, 1.0),
    balance_strength: Range::new(0.0, 1.0, 0.05),
    swing_scale: Range::new(0.5, 1.0, 0.05),
    vertical_lift: Range::new(0.0, 0.3, 0.01),
    lift_boost: Range::from_limit(GaitConfig::LIFT_BOOST_LIMIT, 0.1),
    // same as the D-pad on the Steam Controller
    height_offset_m: Range::new(-0.03, 0.05, 0.005),
    compliance_slope: Range::new(2.0, 254.0, 1.0),
    motor_speed: Range::new(1.0, 1023.0, 1.0),
    max_balance_shift_m: Range::from_limit(GaitConfig::MAX_BALANCE_SHIFT_LIMIT, 0.001),
    balance_shift_speed_mps: Range::from_limit(GaitConfig::BALANCE_SHIFT_SPEED_LIMIT, 0.01),
    balance_lookahead: Range::from_limit(GaitConfig::BALANCE_LOOKAHEAD_LIMIT, 0.01),
    max_balance_lookahead_s: Range::from_limit(
        GaitConfig::MAX_BALANCE_LOOKAHEAD_SECONDS_LIMIT,
        0.01,
    ),
    balance_shift_penalty: Range::from_limit(GaitConfig::BALANCE_SHIFT_PENALTY_LIMIT, 0.01),
    direction_deceleration_m: Range::from_limit(GaitConfig::DIRECTION_DECELERATION_LIMIT, 0.005),
    rotation_deceleration_deg: Range::from_limit(GaitConfig::ROTATION_DECELERATION_DEG_LIMIT, 5.0),
    phoenix_balance_center_height_m: Range::from_limit(
        GaitConfig::PHOENIX_BALANCE_CENTER_HEIGHT_LIMIT,
        0.005,
    ),
    phoenix_home_position_limit_m: Range::from_limit(
        GaitConfig::PHOENIX_HOME_POSITION_LIMIT_LIMIT,
        0.0005,
    ),
    phoenix_home_rotation_limit_deg: Range::from_limit(
        GaitConfig::PHOENIX_HOME_ROTATION_LIMIT_DEG_LIMIT,
        0.5,
    ),
    non_walk_step_height_m: Range::from_limit(GaitConfig::NON_WALK_STEP_HEIGHT_LIMIT, 0.001),
    body_translation_step_m: Range::from_limit(GaitConfig::BODY_TRANSLATION_STEP_LIMIT, 0.0005),
    body_rotation_step_deg: Range::from_limit(GaitConfig::BODY_ROTATION_STEP_DEG_LIMIT, 0.25),
};

impl WalkingConfigMsg {
    /// Keep values from the web remote in [`LIMITS`]
    pub fn clamped(self) -> Self {
        let limits = LIMITS;
        let clamp = |value: Option<f32>, range: Range| value.and_then(|v| range.clamp(v));
        Self {
            max_step_distance_m: clamp(self.max_step_distance_m, limits.max_step_distance_m),
            step_time_ms: clamp(self.step_time_ms.map(|v| v as f32), limits.step_time_ms)
                .map(|v| v.round() as u32),
            step_height_m: clamp(self.step_height_m, limits.step_height_m),
            max_yaw_rate_deg: clamp(self.max_yaw_rate_deg, limits.max_yaw_rate_deg),
            aggressive_leg_lift: self.aggressive_leg_lift,
            gait: self.gait,
            balance: self.balance,
            balance_strength: clamp(self.balance_strength, limits.balance_strength),
            swing_scale: clamp(self.swing_scale, limits.swing_scale),
            vertical_lift: clamp(self.vertical_lift, limits.vertical_lift),
            lift_boost: clamp(self.lift_boost, limits.lift_boost),
            max_balance_shift_m: clamp(self.max_balance_shift_m, limits.max_balance_shift_m),
            balance_shift_speed_mps: clamp(
                self.balance_shift_speed_mps,
                limits.balance_shift_speed_mps,
            ),
            balance_lookahead: clamp(self.balance_lookahead, limits.balance_lookahead),
            max_balance_lookahead_s: clamp(
                self.max_balance_lookahead_s,
                limits.max_balance_lookahead_s,
            ),
            balance_shift_penalty: clamp(self.balance_shift_penalty, limits.balance_shift_penalty),
            direction_deceleration_m: clamp(
                self.direction_deceleration_m,
                limits.direction_deceleration_m,
            ),
            rotation_deceleration_deg: clamp(
                self.rotation_deceleration_deg,
                limits.rotation_deceleration_deg,
            ),
            phoenix_balance_center_height_m: clamp(
                self.phoenix_balance_center_height_m,
                limits.phoenix_balance_center_height_m,
            ),
            phoenix_home_position_limit_m: clamp(
                self.phoenix_home_position_limit_m,
                limits.phoenix_home_position_limit_m,
            ),
            phoenix_home_rotation_limit_deg: clamp(
                self.phoenix_home_rotation_limit_deg,
                limits.phoenix_home_rotation_limit_deg,
            ),
            phoenix_balance_delay: self.phoenix_balance_delay,
            phoenix_gait_tables: self.phoenix_gait_tables,
            non_walk_step_height_m: clamp(
                self.non_walk_step_height_m,
                limits.non_walk_step_height_m,
            ),
            body_translation_step_m: clamp(
                self.body_translation_step_m,
                limits.body_translation_step_m,
            ),
            body_rotation_step_deg: clamp(
                self.body_rotation_step_deg,
                limits.body_rotation_step_deg,
            ),
        }
    }
}

impl WalkingConfigMsg {
    /// Drop gait tables that the robot would reject, so the browser can be told why
    pub fn take_invalid_gait_tables(&mut self) -> Vec<String> {
        let Some(tables) = self.phoenix_gait_tables.as_mut() else {
            return vec![];
        };
        let mut errors = vec![];
        tables.retain(|gait, table| match PhoenixGaitTables::check(*gait, table) {
            Ok(()) => true,
            Err(error) => {
                errors.push(error);
                false
            }
        });
        errors
    }
}

/// Which remote is moving the robot
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Driver {
    Idle,
    Web,
    Gamepad,
    Navigation,
}

/// State of the remote control loop, shared by the web remote and the Steam Controller
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct ControlStatus {
    /// Every field is set
    pub walking: WalkingConfigMsg,
    pub fast_walking: bool,
    pub height_offset_m: f32,
    pub driver: Driver,
    pub navigation: NavigationStatus,
    /// Last value set from a remote, the robot starts with 64
    pub compliance_slope: u8,
    /// Last value set from a remote, the robot starts with 1023
    pub motor_speed: u16,
}

#[derive(Debug, Clone, Serialize)]
pub struct Status {
    pub control: ControlStatus,
    pub motion: MotionStatus,
    /// None when the robot has no lidar
    pub lidar_active: Option<bool>,
    /// None when the robot has no lidar
    pub high_fives_active: Option<bool>,
    /// None when Hopper was built without face tracking or it failed to start
    pub face_tracking_active: Option<bool>,
    /// None when the mapping client is disabled
    pub mapping: Option<MappingServiceStatus>,
    pub wake_word_listening: Option<bool>,
}

pub fn hello() -> Hello {
    let gaits = GaitType::ALL
        .iter()
        .map(|&gait| GaitInfo {
            id: gait,
            name: gait.display_name(),
            engine: if gait.is_original() {
                GaitEngine::Original
            } else if gait.pattern().is_some() {
                GaitEngine::Phase
            } else {
                GaitEngine::Phoenix
            },
        })
        .collect();

    let dances = vec![
        DanceInfo {
            id: DanceMove::HappyDance,
            name: "Happy dance",
        },
        DanceInfo {
            id: DanceMove::WaveHi,
            name: "Wave",
        },
        DanceInfo {
            id: DanceMove::WaveHiWithSound,
            name: "Wave + sound",
        },
        DanceInfo {
            id: DanceMove::Roar,
            name: "Roar",
        },
        DanceInfo {
            id: DanceMove::SadEmote,
            name: "Sad",
        },
        DanceInfo {
            id: DanceMove::CombatCry,
            name: "Combat cry",
        },
        DanceInfo {
            id: DanceMove::PanicSquirm,
            name: "Panic",
        },
        DanceInfo {
            id: DanceMove::LiftLeg {
                leg: LiftedLeg::LeftFront,
                time: 4,
            },
            name: "Lift leg",
        },
        DanceInfo {
            id: DanceMove::Random,
            name: "Random",
        },
    ];

    Hello {
        gaits,
        dances,
        // names the face controller accepts, see zenoh_remotes/face_controller.rs
        face_colors: vec!["red", "green", "blue", "yellow", "purple", "cyan", "off"],
        face_animations: vec![
            "larson_scanner",
            "run_animation",
            "breathing",
            "solid_color",
            "speaking",
            "cycle_all_colors",
            "cycle_bright_colors",
            "cycle_normal_colors",
            "count_down_basic",
            "off",
        ],
        limits: LIMITS,
        phoenix_default_tables: PhoenixGaitTables::default().to_map(),
        drive_repeat_ms: DRIVE_TIMEOUT_MS / 5,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_drive_message() {
        let message: ClientMessage =
            serde_json::from_str(r#"{"type":"drive","x":0.5,"y":-0.25,"yaw":0.0}"#).unwrap();
        assert!(matches!(message, ClientMessage::Drive { x, .. } if x == 0.5));
    }

    #[test]
    fn parses_partial_walking_config() {
        let message: ClientMessage =
            serde_json::from_str(r#"{"type":"walking_config","gait":"phoenix_ripple12"}"#).unwrap();
        let ClientMessage::WalkingConfig(config) = message else {
            panic!("wrong message {message:?}");
        };
        assert_eq!(config.gait, Some(GaitType::PhoenixRipple12));
        assert_eq!(config.step_time_ms, None);
    }

    #[test]
    fn parses_reset_settings() {
        let message: ClientMessage = serde_json::from_str(r#"{"type":"reset_settings"}"#).unwrap();
        assert!(matches!(message, ClientMessage::ResetSettings));
    }

    #[test]
    fn parses_dances_it_sends() {
        for dance in hello().dances {
            let json = serde_json::json!({"type": "dance", "dance": dance.id});
            let message: ClientMessage = serde_json::from_value(json).unwrap();
            assert!(matches!(message, ClientMessage::Dance { .. }));
        }
    }

    #[test]
    fn hello_has_phoenix_default_tables() {
        let tables = hello().phoenix_default_tables;
        assert_eq!(tables.len(), 6);
        for (gait, table) in tables {
            assert!(gait.is_phoenix());
            assert_eq!(table.validate(), Ok(()));
        }
    }

    #[test]
    fn invalid_gait_tables_are_taken_out_with_a_reason() {
        let json = serde_json::json!({
            "type": "walking_config",
            "phoenix_gait_tables": {
                "phoenix_ripple12": PhoenixGaitTables::default().phoenix_ripple12,
                "phoenix_wave24": {
                    "steps_in_gait": 24,
                    "nr_lifted_positions": 3,
                    "front_down_position": 2,
                    "lift_div_factor": 2,
                    "tl_div_factor": 0,
                    "half_lift_height": 3,
                    "leg_numbers": {
                        "left_front": 9, "right_front": 21, "left_middle": 5,
                        "right_middle": 17, "left_rear": 1, "right_rear": 13
                    }
                },
                "ripple": PhoenixGaitTables::default().phoenix_ripple12,
            }
        });
        let ClientMessage::WalkingConfig(mut config) = serde_json::from_value(json).unwrap() else {
            panic!("not a walking config");
        };
        let errors = config.take_invalid_gait_tables();
        assert_eq!(errors.len(), 2, "{errors:?}");
        assert!(errors
            .iter()
            .any(|error| error.contains("phoenix wave 24") && error.contains("tl_div_factor")));
        assert!(errors
            .iter()
            .any(|error| error.contains("not a Phoenix style gait")));
        let tables = config.phoenix_gait_tables.unwrap();
        assert_eq!(
            tables.keys().collect::<Vec<_>>(),
            [&GaitType::PhoenixRipple12]
        );
    }

    #[test]
    fn clamps_walking_config() {
        let config = WalkingConfigMsg {
            step_time_ms: Some(5),
            step_height_m: Some(f32::NAN),
            swing_scale: Some(2.0),
            ..Default::default()
        }
        .clamped();
        assert_eq!(config.step_time_ms, Some(100));
        assert_eq!(config.step_height_m, None);
        assert_eq!(config.swing_scale, Some(1.0));
    }
}
