//! Phase based gait engine
//!
//! Inspired by the Phoenix hexapod code by Kurt Eckhardt (KurtE):
//! <https://github.com/KurtE/Arduino_Phoenix_Parts>.
//! The tripod, staggered tripod, ripple and wave gaits use Phoenix's gait tables,
//! and the balance mode and swing settings follow ideas from it.
//!
//! The way feet are moved is this engine's own, see below.
//! [`super::phoenix`] works much more like Phoenix itself.
//!
//! Every gait is described by a [`GaitPattern`]: a repeating cycle in which
//! each leg lifts off at its own phase and spends a fixed fraction of the
//! cycle in the air (the swing). The rest of the cycle the leg is on the
//! ground (the stance).
//!
//! Unlike Phoenix, which moves grounded legs by `TravelLength / TLDivFactor`
//! per step, grounded legs here are integrated as one rigid body: every tick
//! all of them are transformed by the same body motion. That keeps the
//! distances between grounded feet constant, so they never drag across the
//! floor, no matter how many legs are in stance or how far apart their phases are.
//!
//! Swinging legs move from where they lifted off to a touchdown point ahead
//! of their neutral position, so that a full stance carries them to the same
//! distance behind it.
//!
//! `MoveCommand` keeps the same meaning as with the original tripod:
//! * `direction` is the half stride: feet touch down `direction` ahead
//!   of neutral and lift off `direction` behind it
//! * `rotation` is the yaw covered over one stance
//! * `step_time` is the duration of a single swing
//!
//! Gaits that keep more legs on the ground therefore walk slower for the same
//! command but are more stable.

use super::phoenix::PhoenixGaitTables;
use super::walking::MoveCommand;
use crate::hexapod::HexapodTypes;
use crate::ik_controller::leg_positions::LegPositions;
use nalgebra::{Point3, Rotation2, Vector2};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use std::f32::consts::PI;

/// Longest time step the engine will integrate in one tick
///
/// Protects against big jumps if the control loop stalls
const MAX_TICK_SECONDS: f32 = 0.05;
/// Shortest swing duration allowed
const MIN_SWING_SECONDS: f32 = 0.1;
/// Legs closer than this to their touchdown point don't lift when the robot is stopping
const SETTLE_DISTANCE: f32 = 0.002;
/// Hard limit on how far a grounded foot may drift from its neutral position
///
/// The ramp on walking speed keeps feet well within this limit.
/// It only acts as a safety net for the IK.
pub(crate) const MAX_FOOT_EXCURSION: f32 = 0.07;
/// Smallest rate at which the walking command speeds up in meters per cycle
const DIRECTION_ACCELERATION_FLOOR: f32 = 0.005;
/// Smallest rate at which the rotation command speeds up in radians per cycle
const ROTATION_ACCELERATION_FLOOR: f32 = 2.0 * PI / 180.0;
/// Legs that are less than this far through their swing window when the engine
/// starts begin a shortened swing right away instead of waiting for the next cycle.
/// Keeps those swings at most 1.5 times as fast as a normal one.
const MAX_LATE_SWING_START: f32 = 1.0 / 3.0;
const STOPPED_EPSILON: f32 = 1e-5;
/// Balance shift below which the engine counts as settled
const BALANCE_SETTLED_SHIFT: f32 = 0.0005;

/// Tunable gait parameters that apply to every gait
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(default)]
pub struct GaitConfig {
    /// Shift the body over the feet that are on the ground
    ///
    /// Similar to the balance mode of Phoenix.
    pub balance: bool,
    /// How far towards the most stable spot the body shifts.
    /// 0.0 is no shift, 1.0 is all the way.
    pub balance_strength: f32,
    /// Scales how much of the cycle each leg spends in the air. 0.5 to 1.0.
    ///
    /// A swing still lasts `step_time`, so lower values make the cycle longer:
    /// more feet on the ground, slower and steadier walking.
    /// Like changing Phoenix's `TLDivFactor`.
    /// Applied when the robot starts walking.
    pub swing_scale: f32,
    /// Portion of the swing at each end where the foot only moves up or down. 0.0 to 0.3.
    ///
    /// Lifts the foot clear before it swings forward and sets it down vertically,
    /// so it doesn't scuff. Similar to the half lift positions of Phoenix.
    /// Applied when the robot starts walking.
    pub vertical_lift: f32,
    /// How quickly a swinging foot reaches full height. 1.0 to 3.0.
    ///
    /// The foot height follows `min(1, lift_boost * sin(pi * progress)) * step_height`.
    /// 1.0 is a plain sine. Higher values reach full height sooner and hold it longer.
    /// Aggressive leg lift raises this to at least 2.0.
    /// Applied when the robot starts walking.
    pub lift_boost: f32,

    // Advanced settings of the phase based gaits.
    // Balance settings take effect right away.
    /// Furthest balance may shift the body in meters. 0.0 to 0.035.
    ///
    /// A bigger shift pushes feet closer to the reach limit of the IK.
    pub max_balance_shift_m: f32,
    /// Fastest balance may shift the body in meters per second. 0.05 to 0.3.
    pub balance_shift_speed_mps: f32,
    /// How far ahead balance plans, as a portion of the cycle. 0.0 to 0.5.
    ///
    /// Also capped at [`GaitConfig::max_balance_lookahead_s`] and 0.9 of the swing time.
    pub balance_lookahead: f32,
    /// Longest look ahead of balance in seconds. 0.1 to 0.5.
    pub max_balance_lookahead_s: f32,
    /// Preference for not shifting, so the body doesn't wander between equally good spots.
    /// Meters of stability margin given up per meter of shift. 0.0 to 0.2.
    pub balance_shift_penalty: f32,
    /// How quickly walking slows down, in meters of half stride per cycle. 0.02 to 0.2.
    ///
    /// Slowing down never pushes feet past their stride so it can be quick.
    /// Speeding up always takes a full cycle and isn't tunable.
    pub direction_deceleration_m: f32,
    /// How quickly turning slows down, in degrees of rotation per stance per cycle. 10 to 120.
    pub rotation_deceleration_deg: f32,

    // Advanced settings of the Phoenix style gaits.
    /// Height of the virtual center that Phoenix balance measures angles around, in meters. 0.05 to 0.3.
    ///
    /// Phoenix uses 150 mm, tuned for its robot. Hopper's body is about 0.10 m off the ground.
    /// Takes effect right away.
    pub phoenix_balance_center_height_m: f32,
    /// Gait offsets below this count as home, which decides when walking stops. In meters, 0.001 to 0.005.
    ///
    /// Phoenix `cGPlimit`. With larger values the robot stops with feet slightly off neutral
    /// and the motion controller then slides them there.
    /// Applied when the robot starts walking.
    pub phoenix_home_position_limit_m: f32,
    /// Rotation part of [`GaitConfig::phoenix_home_position_limit_m`], in degrees. 1.0 to 5.0.
    pub phoenix_home_rotation_limit_deg: f32,
    /// Phoenix `BALANCE_DELAY`: each gait step lasts 100 ms longer while balance is on
    ///
    /// Off by default so speeds stay comparable with the phase based gaits.
    /// Takes effect from the next gait step.
    pub phoenix_balance_delay: bool,
    /// Gait tables of the Phoenix style gaits, Phoenix's own by default
    ///
    /// Change them with [`PhoenixGaitTables::set`], which rejects tables that don't walk properly.
    /// Applied when the robot starts walking.
    pub phoenix_gait_tables: PhoenixGaitTables,

    // Advanced body settings, used by the motion controller for every gait.
    /// Step height when standing up and sitting down, in meters. 0.01 to 0.05.
    pub non_walk_step_height_m: f32,
    /// How far the body moves towards a new pose each tick (50 Hz), in meters. 0.001 to 0.008.
    pub body_translation_step_m: f32,
    /// How far the body turns towards a new pose each tick (50 Hz), in degrees. 0.25 to 3.0.
    pub body_rotation_step_deg: f32,
}

/// Allowed range of a tunable setting
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Limit {
    pub min: f32,
    pub max: f32,
}

impl Limit {
    pub const fn new(min: f32, max: f32) -> Self {
        Self { min, max }
    }

    /// `value` clamped into the range, `default` if it isn't finite
    pub fn clamp(&self, value: f32, default: f32) -> f32 {
        if value.is_finite() {
            value.clamp(self.min, self.max)
        } else {
            default
        }
    }
}

impl Default for GaitConfig {
    fn default() -> Self {
        Self {
            balance: false,
            balance_strength: 1.0,
            swing_scale: 1.0,
            vertical_lift: 0.0,
            lift_boost: 1.0,
            max_balance_shift_m: Self::DEFAULT_MAX_BALANCE_SHIFT,
            balance_shift_speed_mps: Self::DEFAULT_BALANCE_SHIFT_SPEED,
            balance_lookahead: Self::DEFAULT_BALANCE_LOOKAHEAD,
            max_balance_lookahead_s: Self::DEFAULT_MAX_BALANCE_LOOKAHEAD_SECONDS,
            balance_shift_penalty: Self::DEFAULT_BALANCE_SHIFT_PENALTY,
            direction_deceleration_m: Self::DEFAULT_DIRECTION_DECELERATION,
            rotation_deceleration_deg: Self::DEFAULT_ROTATION_DECELERATION_DEG,
            phoenix_balance_center_height_m: Self::DEFAULT_PHOENIX_BALANCE_CENTER_HEIGHT,
            phoenix_home_position_limit_m: Self::DEFAULT_PHOENIX_HOME_POSITION_LIMIT,
            phoenix_home_rotation_limit_deg: Self::DEFAULT_PHOENIX_HOME_ROTATION_LIMIT_DEG,
            phoenix_balance_delay: false,
            phoenix_gait_tables: PhoenixGaitTables::default(),
            non_walk_step_height_m: Self::DEFAULT_NON_WALK_STEP_HEIGHT,
            body_translation_step_m: Self::DEFAULT_BODY_TRANSLATION_STEP,
            body_rotation_step_deg: Self::DEFAULT_BODY_ROTATION_STEP_DEG,
        }
    }
}

impl GaitConfig {
    pub const MIN_SWING_SCALE: f32 = 0.5;
    pub const MAX_VERTICAL_LIFT: f32 = 0.3;
    pub const LIFT_BOOST_LIMIT: Limit = Limit::new(1.0, 3.0);
    /// Lift boost of aggressive leg lift
    const AGGRESSIVE_LIFT_BOOST: f32 = 2.0;

    const DEFAULT_MAX_BALANCE_SHIFT: f32 = 0.025;
    const DEFAULT_BALANCE_SHIFT_SPEED: f32 = 0.15;
    const DEFAULT_BALANCE_LOOKAHEAD: f32 = 0.25;
    const DEFAULT_MAX_BALANCE_LOOKAHEAD_SECONDS: f32 = 0.3;
    const DEFAULT_BALANCE_SHIFT_PENALTY: f32 = 0.05;
    const DEFAULT_DIRECTION_DECELERATION: f32 = 0.1;
    const DEFAULT_ROTATION_DECELERATION_DEG: f32 = 60.0;

    const DEFAULT_NON_WALK_STEP_HEIGHT: f32 = 0.03;
    const DEFAULT_BODY_TRANSLATION_STEP: f32 = 0.004;
    const DEFAULT_BODY_ROTATION_STEP_DEG: f32 = 1.0;

    pub const NON_WALK_STEP_HEIGHT_LIMIT: Limit = Limit::new(0.01, 0.05);
    pub const BODY_TRANSLATION_STEP_LIMIT: Limit = Limit::new(0.001, 0.008);
    pub const BODY_ROTATION_STEP_DEG_LIMIT: Limit = Limit::new(0.25, 3.0);

    const DEFAULT_PHOENIX_BALANCE_CENTER_HEIGHT: f32 = 0.15;
    const DEFAULT_PHOENIX_HOME_POSITION_LIMIT: f32 = 0.002;
    const DEFAULT_PHOENIX_HOME_ROTATION_LIMIT_DEG: f32 = 2.0;

    pub const PHOENIX_BALANCE_CENTER_HEIGHT_LIMIT: Limit = Limit::new(0.05, 0.3);
    pub const PHOENIX_HOME_POSITION_LIMIT_LIMIT: Limit = Limit::new(0.001, 0.005);
    pub const PHOENIX_HOME_ROTATION_LIMIT_DEG_LIMIT: Limit = Limit::new(1.0, 5.0);
    pub const MAX_BALANCE_SHIFT_LIMIT: Limit = Limit::new(0.0, 0.035);
    pub const BALANCE_SHIFT_SPEED_LIMIT: Limit = Limit::new(0.05, 0.3);
    pub const BALANCE_LOOKAHEAD_LIMIT: Limit = Limit::new(0.0, 0.5);
    pub const MAX_BALANCE_LOOKAHEAD_SECONDS_LIMIT: Limit = Limit::new(0.1, 0.5);
    pub const BALANCE_SHIFT_PENALTY_LIMIT: Limit = Limit::new(0.0, 0.2);
    pub const DIRECTION_DECELERATION_LIMIT: Limit = Limit::new(0.02, 0.2);
    pub const ROTATION_DECELERATION_DEG_LIMIT: Limit = Limit::new(10.0, 120.0);

    pub(crate) fn non_walk_step_height(&self) -> f32 {
        Self::NON_WALK_STEP_HEIGHT_LIMIT.clamp(
            self.non_walk_step_height_m,
            Self::DEFAULT_NON_WALK_STEP_HEIGHT,
        )
    }

    /// Meters per tick
    pub(crate) fn body_translation_step(&self) -> f32 {
        Self::BODY_TRANSLATION_STEP_LIMIT.clamp(
            self.body_translation_step_m,
            Self::DEFAULT_BODY_TRANSLATION_STEP,
        )
    }

    /// Radians per tick
    pub(crate) fn body_rotation_step(&self) -> f32 {
        Self::BODY_ROTATION_STEP_DEG_LIMIT
            .clamp(
                self.body_rotation_step_deg,
                Self::DEFAULT_BODY_ROTATION_STEP_DEG,
            )
            .to_radians()
    }

    pub(crate) fn phoenix_balance_center_height(&self) -> f32 {
        Self::PHOENIX_BALANCE_CENTER_HEIGHT_LIMIT.clamp(
            self.phoenix_balance_center_height_m,
            Self::DEFAULT_PHOENIX_BALANCE_CENTER_HEIGHT,
        )
    }

    pub(crate) fn phoenix_home_position_limit(&self) -> f32 {
        Self::PHOENIX_HOME_POSITION_LIMIT_LIMIT.clamp(
            self.phoenix_home_position_limit_m,
            Self::DEFAULT_PHOENIX_HOME_POSITION_LIMIT,
        )
    }

    /// Radians
    pub(crate) fn phoenix_home_rotation_limit(&self) -> f32 {
        Self::PHOENIX_HOME_ROTATION_LIMIT_DEG_LIMIT
            .clamp(
                self.phoenix_home_rotation_limit_deg,
                Self::DEFAULT_PHOENIX_HOME_ROTATION_LIMIT_DEG,
            )
            .to_radians()
    }

    pub(crate) fn balance_strength(&self) -> f32 {
        Limit::new(0.0, 1.0).clamp(self.balance_strength, 1.0)
    }

    fn lift_boost(&self) -> f32 {
        Self::LIFT_BOOST_LIMIT.clamp(self.lift_boost, 1.0)
    }

    fn max_balance_shift(&self) -> f32 {
        Self::MAX_BALANCE_SHIFT_LIMIT
            .clamp(self.max_balance_shift_m, Self::DEFAULT_MAX_BALANCE_SHIFT)
    }

    fn balance_shift_speed(&self) -> f32 {
        Self::BALANCE_SHIFT_SPEED_LIMIT.clamp(
            self.balance_shift_speed_mps,
            Self::DEFAULT_BALANCE_SHIFT_SPEED,
        )
    }

    fn balance_lookahead(&self) -> f32 {
        Self::BALANCE_LOOKAHEAD_LIMIT.clamp(self.balance_lookahead, Self::DEFAULT_BALANCE_LOOKAHEAD)
    }

    fn max_balance_lookahead_seconds(&self) -> f32 {
        Self::MAX_BALANCE_LOOKAHEAD_SECONDS_LIMIT.clamp(
            self.max_balance_lookahead_s,
            Self::DEFAULT_MAX_BALANCE_LOOKAHEAD_SECONDS,
        )
    }

    fn balance_shift_penalty(&self) -> f32 {
        Self::BALANCE_SHIFT_PENALTY_LIMIT.clamp(
            self.balance_shift_penalty,
            Self::DEFAULT_BALANCE_SHIFT_PENALTY,
        )
    }

    /// Meters of half stride per cycle
    fn direction_deceleration(&self) -> f32 {
        Self::DIRECTION_DECELERATION_LIMIT.clamp(
            self.direction_deceleration_m,
            Self::DEFAULT_DIRECTION_DECELERATION,
        )
    }

    /// Radians per cycle
    fn rotation_deceleration(&self) -> f32 {
        Self::ROTATION_DECELERATION_DEG_LIMIT
            .clamp(
                self.rotation_deceleration_deg,
                Self::DEFAULT_ROTATION_DECELERATION_DEG,
            )
            .to_radians()
    }

    fn swing_scale(&self) -> f32 {
        if self.swing_scale.is_finite() {
            self.swing_scale.clamp(Self::MIN_SWING_SCALE, 1.0)
        } else {
            1.0
        }
    }

    fn vertical_lift(&self) -> f32 {
        if self.vertical_lift.is_finite() {
            self.vertical_lift.clamp(0.0, Self::MAX_VERTICAL_LIFT)
        } else {
            0.0
        }
    }
}

#[derive(
    Debug,
    Clone,
    Copy,
    PartialEq,
    Eq,
    PartialOrd,
    Ord,
    Hash,
    Default,
    Serialize,
    Deserialize,
    JsonSchema,
    clap::ValueEnum,
)]
#[serde(rename_all = "snake_case")]
pub enum GaitType {
    /// The original step based tripod
    ///
    /// Not handled by the [`GaitEngine`]
    #[default]
    // older walking configs call it classic_tripod
    #[serde(alias = "classic_tripod")]
    OriginalTripod,
    /// Alternating tripod, three legs in the air at a time. Fastest.
    Tripod,
    /// Phoenix "Tripple 12". Tripods with legs lifting one after another.
    StaggeredTripod,
    /// Legs lift in diagonal pairs, four legs on the ground at all times
    Tetrapod,
    /// Phoenix "Ripple 12". Two legs in the air at a time, rippling rear to front.
    Ripple,
    /// Phoenix "Wave 24". One leg in the air at a time. Slowest and most stable.
    Wave,
    /// Phoenix style gait engine, gait "Tripod 8"
    PhoenixTripod8,
    /// Phoenix style gait engine, gait "Tripod 6"
    PhoenixTripod6,
    /// Phoenix style gait engine, gait "Tripple 12"
    PhoenixTripple12,
    /// Phoenix style gait engine, gait "Tripple 16"
    PhoenixTripple16,
    /// Phoenix style gait engine, gait "Ripple 12"
    PhoenixRipple12,
    /// Phoenix style gait engine, gait "Wave 24"
    PhoenixWave24,
}

impl GaitType {
    pub const ALL: [GaitType; 12] = [
        GaitType::OriginalTripod,
        GaitType::Tripod,
        GaitType::StaggeredTripod,
        GaitType::Tetrapod,
        GaitType::Ripple,
        GaitType::Wave,
        GaitType::PhoenixTripod8,
        GaitType::PhoenixTripod6,
        GaitType::PhoenixTripple12,
        GaitType::PhoenixTripple16,
        GaitType::PhoenixRipple12,
        GaitType::PhoenixWave24,
    ];

    /// Next gait in [`GaitType::ALL`], wraps around
    pub fn next(self) -> Self {
        let index = Self::ALL.iter().position(|gait| *gait == self).unwrap_or(0);
        Self::ALL[(index + 1) % Self::ALL.len()]
    }

    pub fn display_name(self) -> &'static str {
        match self {
            GaitType::OriginalTripod => "original tripod",
            GaitType::Tripod => "tripod",
            GaitType::StaggeredTripod => "staggered tripod",
            GaitType::Tetrapod => "tetrapod",
            GaitType::Ripple => "ripple",
            GaitType::Wave => "wave",
            GaitType::PhoenixTripod8 => "phoenix tripod 8",
            GaitType::PhoenixTripod6 => "phoenix tripod 6",
            GaitType::PhoenixTripple12 => "phoenix tripple 12",
            GaitType::PhoenixTripple16 => "phoenix tripple 16",
            GaitType::PhoenixRipple12 => "phoenix ripple 12",
            GaitType::PhoenixWave24 => "phoenix wave 24",
        }
    }

    /// Gait runs on the Phoenix style engine ([`super::phoenix::PhoenixGaitEngine`])
    pub fn is_phoenix(self) -> bool {
        super::phoenix::phoenix_table(self).is_some()
    }

    /// Same gait on the other engine, for comparing the phase based and Phoenix style engines
    pub fn engine_counterpart(self) -> Option<GaitType> {
        let counterpart = match self {
            GaitType::Tripod => GaitType::PhoenixTripod8,
            GaitType::StaggeredTripod => GaitType::PhoenixTripple12,
            GaitType::Ripple => GaitType::PhoenixRipple12,
            GaitType::Wave => GaitType::PhoenixWave24,
            GaitType::PhoenixTripod8 => GaitType::Tripod,
            GaitType::PhoenixTripple12 => GaitType::StaggeredTripod,
            GaitType::PhoenixRipple12 => GaitType::Ripple,
            GaitType::PhoenixWave24 => GaitType::Wave,
            _ => return None,
        };
        Some(counterpart)
    }

    pub fn is_original(self) -> bool {
        self == GaitType::OriginalTripod
    }

    /// Phase pattern for this gait. `None` for the original tripod and the Phoenix style gaits.
    pub fn pattern(self) -> Option<GaitPattern> {
        // Phases are fractions of a cycle at which each leg lifts off.
        // Phoenix gaits are converted from their tables as
        // phase = (GaitLegNr - first GaitLegNr) / StepsInGait
        // swing = (StepsInGait - TLDivFactor) / StepsInGait
        let pattern = match self {
            GaitType::OriginalTripod
            | GaitType::PhoenixTripod8
            | GaitType::PhoenixTripod6
            | GaitType::PhoenixTripple12
            | GaitType::PhoenixTripple16
            | GaitType::PhoenixRipple12
            | GaitType::PhoenixWave24 => return None,
            GaitType::Tripod => GaitPattern::new(
                // Phoenix Tripod 8: 8 steps, legs at 1 or 5, TLDivFactor 4
                LegPhases {
                    left_front: 0.0,
                    left_middle: 0.5,
                    left_rear: 0.0,
                    right_front: 0.5,
                    right_middle: 0.0,
                    right_rear: 0.5,
                },
                0.5,
            ),
            GaitType::StaggeredTripod => GaitPattern::new(
                // Phoenix Tripple 12: RR 5, RM 10, RF 3, LR 11, LM 4, LF 9
                // 12 steps, TLDivFactor 8
                LegPhases {
                    left_front: 6.0 / 12.0,
                    left_middle: 1.0 / 12.0,
                    left_rear: 8.0 / 12.0,
                    right_front: 0.0,
                    right_middle: 7.0 / 12.0,
                    right_rear: 2.0 / 12.0,
                },
                4.0 / 12.0,
            ),
            GaitType::Tetrapod => GaitPattern::new(
                // Not in Phoenix. Diagonal pairs moving rear to front:
                // (left rear, right middle) -> (left middle, right front) -> (left front, right rear)
                LegPhases {
                    left_front: 2.0 / 3.0,
                    left_middle: 1.0 / 3.0,
                    left_rear: 0.0,
                    right_front: 1.0 / 3.0,
                    right_middle: 0.0,
                    right_rear: 2.0 / 3.0,
                },
                1.0 / 3.0,
            ),
            GaitType::Ripple => GaitPattern::new(
                // Phoenix Ripple 12: RR 7, RM 11, RF 3, LR 1, LM 5, LF 9
                // 12 steps, TLDivFactor 8
                LegPhases {
                    left_front: 8.0 / 12.0,
                    left_middle: 4.0 / 12.0,
                    left_rear: 0.0,
                    right_front: 2.0 / 12.0,
                    right_middle: 10.0 / 12.0,
                    right_rear: 6.0 / 12.0,
                },
                4.0 / 12.0,
            ),
            GaitType::Wave => GaitPattern::new(
                // Phoenix Wave 24: RR 13, RM 17, RF 21, LR 1, LM 5, LF 9
                // 24 steps, TLDivFactor 20
                LegPhases {
                    left_front: 8.0 / 24.0,
                    left_middle: 4.0 / 24.0,
                    left_rear: 0.0,
                    right_front: 20.0 / 24.0,
                    right_middle: 16.0 / 24.0,
                    right_rear: 12.0 / 24.0,
                },
                4.0 / 24.0,
            ),
        };
        Some(pattern)
    }
}

/// Lift off phase per leg. Named fields keep the gait tables readable.
struct LegPhases {
    left_front: f32,
    left_middle: f32,
    left_rear: f32,
    right_front: f32,
    right_middle: f32,
    right_rear: f32,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GaitPattern {
    /// Phase at which each leg lifts off, in leg order: left front, right front, left middle, right middle, left rear, right rear
    lift_off_phases: [f32; 6],
    /// Fraction of the cycle a leg spends in the air
    swing_fraction: f32,
}

impl GaitPattern {
    fn new(phases: LegPhases, swing_fraction: f32) -> Self {
        let phases = HexapodTypes::new(
            phases.left_front,
            phases.left_middle,
            phases.left_rear,
            phases.right_front,
            phases.right_middle,
            phases.right_rear,
        );
        let legs = phases.as_legs();
        Self {
            lift_off_phases: legs.map(|phase| *phase),
            swing_fraction,
        }
    }

    /// Fraction of the cycle a leg spends in the air
    pub fn swing_fraction(&self) -> f32 {
        self.swing_fraction
    }

    /// Fraction of the cycle a leg spends on the ground
    pub fn duty_factor(&self) -> f32 {
        1.0 - self.swing_fraction
    }

    /// Phase at which each leg lifts off, in leg order: left front, right front, left middle, right middle, left rear, right rear
    pub fn lift_off_phases(&self) -> [f32; 6] {
        self.lift_off_phases
    }

    /// Same lift off phases with each leg spending `scale` times as long in the air
    fn with_swing_scale(self, scale: f32) -> Self {
        Self {
            swing_fraction: self.swing_fraction * scale,
            ..self
        }
    }

    fn leg_phase(&self, cycle_phase: f32, leg: usize) -> f32 {
        (cycle_phase - self.lift_off_phases[leg]).rem_euclid(1.0)
    }
}

#[derive(Debug, Clone, Copy)]
struct Swing {
    lift_off: Point3<f32>,
    /// Progress through the swing window at which the swing started
    ///
    /// Zero unless the leg was already inside its window when the engine started
    start_progress: f32,
    /// If false the leg slides to its touchdown point without lifting
    ///
    /// Used for legs that are already in place while stopping
    lift: bool,
}

#[derive(Debug, Clone, Copy)]
struct LegState {
    position: Point3<f32>,
    swing: Option<Swing>,
    /// Was the leg inside its swing window last tick
    ///
    /// Swings only start on entering the window.
    /// A leg that is mid window when the engine starts waits for the next cycle.
    in_swing_window: bool,
    /// Leg is at its neutral position since the robot stopped
    settled: bool,
}

pub struct GaitEngine {
    gait: GaitType,
    pending_gait: Option<GaitType>,
    phase: f32,
    active: bool,
    legs: [LegState; 6],
    /// Ramped version of the commanded half stride
    direction: Vector2<f32>,
    /// Ramped version of the commanded rotation per stance
    rotation: f32,
    config: GaitConfig,
    /// Swing settings latched when walking started
    swing_scale: f32,
    vertical_lift: f32,
    lift_boost: f32,
    /// Body offset applied by balance mode
    balance_shift: Vector2<f32>,
    /// Last written positions, including the balance shift
    output: LegPositions,
}

impl GaitEngine {
    pub fn new(gait: GaitType) -> Self {
        let leg = LegState {
            position: Point3::origin(),
            swing: None,
            in_swing_window: false,
            settled: true,
        };
        Self {
            gait,
            pending_gait: None,
            phase: 0.0,
            active: false,
            legs: [leg; 6],
            direction: Vector2::zeros(),
            rotation: 0.0,
            config: GaitConfig::default(),
            swing_scale: 1.0,
            vertical_lift: 0.0,
            lift_boost: 1.0,
            balance_shift: Vector2::zeros(),
            output: LegPositions::from_legs([&Point3::origin(); 6]),
        }
    }

    pub fn config(&self) -> GaitConfig {
        self.config
    }

    /// Change tunable parameters
    ///
    /// Balance settings take effect on the next tick.
    /// Swing settings take effect the next time the robot starts walking.
    pub fn set_config(&mut self, config: GaitConfig) {
        self.config = config;
    }

    /// Body offset currently applied by balance mode
    pub fn balance_shift(&self) -> Vector2<f32> {
        self.balance_shift
    }

    /// Legs currently in the air, in leg order: left front, right front, left middle, right middle, left rear, right rear
    pub fn lifted_legs(&self) -> [bool; 6] {
        self.legs
            .map(|leg| leg.swing.map(|swing| swing.lift).unwrap_or(false))
    }

    /// Legs on the ground and not repositioning, in the order of [`Self::lifted_legs`]
    ///
    /// These move rigidly with the body. A swing without lift slides its foot, so it isn't one.
    pub fn grounded_legs(&self) -> [bool; 6] {
        self.legs.map(|leg| !self.active || leg.swing.is_none())
    }

    /// Currently executing gait
    pub fn gait(&self) -> GaitType {
        self.gait
    }

    /// Gait that will be executing once any pending switch is done
    pub fn requested_gait(&self) -> GaitType {
        self.pending_gait.unwrap_or(self.gait)
    }

    /// Switch gait
    ///
    /// If the engine is walking it will first come to a stop, return all legs
    /// to neutral and only then switch.
    pub fn request_gait(&mut self, gait: GaitType) {
        if !self.active {
            self.gait = gait;
            self.pending_gait = None;
            self.phase = 0.0;
        } else if gait == self.gait {
            self.pending_gait = None;
        } else {
            self.pending_gait = Some(gait);
        }
    }

    /// Engine is walking or returning legs to neutral
    pub fn is_active(&self) -> bool {
        self.active
    }

    /// Start walking from the given pose
    ///
    /// The pose doesn't have to be neutral, legs are brought back in line during the first cycle.
    pub fn start(&mut self, pose: &LegPositions) {
        self.swing_scale = self.config.swing_scale();
        self.vertical_lift = self.config.vertical_lift();
        self.lift_boost = self.config.lift_boost();
        let Some(pattern) = self.pattern() else {
            return;
        };
        self.active = true;
        self.direction = Vector2::zeros();
        self.rotation = 0.0;
        self.balance_shift = Vector2::zeros();
        self.output = *pose;
        for (index, (leg, position)) in self.legs.iter_mut().zip(pose.as_legs()).enumerate() {
            let leg_phase = pattern.leg_phase(self.phase, index);
            let progress = leg_phase / pattern.swing_fraction;
            leg.position = *position;
            leg.settled = false;
            leg.swing = None;
            // Legs early enough in their swing window start a shortened swing on the first tick.
            // Legs late in it wait for the next cycle.
            leg.in_swing_window = (MAX_LATE_SWING_START..1.0).contains(&progress);
        }
    }

    /// Pattern of the current gait with swing settings applied
    fn pattern(&self) -> Option<GaitPattern> {
        self.gait
            .pattern()
            .map(|pattern| pattern.with_swing_scale(self.swing_scale))
    }

    /// Last written positions
    pub fn positions(&self) -> LegPositions {
        self.output
    }

    /// Advance the gait by `dt` seconds
    ///
    /// `neutral` is the stance the robot would stand in if not walking.
    /// It may change between ticks.
    pub fn tick(&mut self, dt: f32, neutral: &LegPositions, command: &MoveCommand) -> LegPositions {
        let Some(pattern) = self.pattern() else {
            self.active = false;
            return self.positions();
        };
        if !self.active {
            return self.positions();
        }
        let dt = dt.clamp(0.0, MAX_TICK_SECONDS);
        let swing_fraction = pattern.swing_fraction;
        let swing_time = command.step_time().as_secs_f32().max(MIN_SWING_SECONDS);
        let cycle_time = swing_time / swing_fraction;
        let stance_time = cycle_time - swing_time;

        // stop before switching gaits
        let stopping = self.pending_gait.is_some() || !command.should_move();
        let (target_direction, target_rotation) = if stopping {
            (Vector2::zeros(), 0.0)
        } else {
            (command.direction(), command.rotation())
        };

        // Speed up over a full cycle.
        // A leg that starts its stance at neutral right as walking starts would otherwise
        // travel a full stride behind neutral instead of half of one.
        let direction_rate = if target_direction.norm() >= self.direction.norm() {
            target_direction.norm().max(DIRECTION_ACCELERATION_FLOOR)
        } else {
            self.config.direction_deceleration()
        } * dt
            / cycle_time;
        self.direction = move_vector_towards(self.direction, target_direction, direction_rate);
        let rotation_rate = if target_rotation.abs() >= self.rotation.abs() {
            target_rotation.abs().max(ROTATION_ACCELERATION_FLOOR)
        } else {
            self.config.rotation_deceleration()
        } * dt
            / cycle_time;
        self.rotation = move_scalar_towards(self.rotation, target_rotation, rotation_rate);

        let moving =
            self.direction.norm() > STOPPED_EPSILON || self.rotation.abs() > STOPPED_EPSILON;

        // body velocity that carries a foot from touchdown to lift off over one stance
        let velocity = self.direction * 2.0 / stance_time;
        let yaw_rate = self.rotation / stance_time;
        // grounded feet move opposite to the body
        let body_rotation = Rotation2::new(-yaw_rate * dt);
        let body_translation = velocity * dt;
        let touchdown_rotation = Rotation2::new(self.rotation / 2.0);
        let half_stride = self.direction;

        self.phase = (self.phase + dt / cycle_time).rem_euclid(1.0);

        for (index, (leg, neutral)) in self.legs.iter_mut().zip(neutral.as_legs()).enumerate() {
            let leg_phase = pattern.leg_phase(self.phase, index);
            let in_swing_window = leg_phase < swing_fraction;
            let entered_window = in_swing_window && !leg.in_swing_window;
            leg.in_swing_window = in_swing_window;

            let touchdown_xy = touchdown_rotation * neutral.xy().coords + half_stride;
            let touchdown = Point3::new(touchdown_xy.x, touchdown_xy.y, neutral.z);

            if moving {
                leg.settled = false;
            } else if leg.swing.is_none()
                && horizontal_distance(&leg.position, neutral) < SETTLE_DISTANCE
            {
                leg.settled = true;
            }

            // settled legs stay put
            if entered_window && leg.swing.is_none() && !leg.settled {
                // the foot is still on the ground this tick, move it with the body
                let moved = body_rotation * (leg.position.xy().coords - body_translation);
                leg.position = Point3::new(moved.x, moved.y, neutral.z);
                let lift =
                    moving || horizontal_distance(&leg.position, &touchdown) > SETTLE_DISTANCE;
                leg.swing = Some(Swing {
                    lift_off: leg.position,
                    // normally just one tick into the window
                    start_progress: leg_phase / swing_fraction,
                    lift,
                });
            }

            match leg.swing {
                Some(swing) if in_swing_window => {
                    let window_progress = leg_phase / swing_fraction;
                    let progress = ((window_progress - swing.start_progress)
                        / (1.0 - swing.start_progress))
                        .clamp(0.0, 1.0);
                    leg.position = swing_position(
                        &swing,
                        &touchdown,
                        progress,
                        command.step_height(),
                        swing_lift_boost(self.lift_boost, command.aggressive_leg_lift()),
                        self.vertical_lift,
                    );
                }
                Some(_) => {
                    // touchdown
                    leg.position = touchdown;
                    leg.swing = None;
                    if !moving {
                        leg.settled = true;
                    }
                }
                None => {
                    let moved = body_rotation * (leg.position.xy().coords - body_translation);
                    let mut offset = moved - neutral.xy().coords;
                    if offset.norm() > MAX_FOOT_EXCURSION {
                        offset = offset.normalize() * MAX_FOOT_EXCURSION;
                    }
                    let xy = neutral.xy().coords + offset;
                    leg.position = Point3::new(xy.x, xy.y, neutral.z);
                }
            }
        }

        let touchdown = neutral
            .as_legs()
            .map(|neutral| touchdown_rotation * neutral.xy().coords + half_stride);
        let balance_context = BalanceContext {
            pattern,
            cycle_time,
            swing_time,
            velocity,
            yaw_rate,
            touchdown,
        };
        self.update_balance(&balance_context, dt);
        let shifted: Vec<Point3<f32>> = self
            .legs
            .iter()
            .map(|leg| {
                Point3::new(
                    leg.position.x - self.balance_shift.x,
                    leg.position.y - self.balance_shift.y,
                    leg.position.z,
                )
            })
            .collect();
        self.output = LegPositions::from_legs([
            &shifted[0],
            &shifted[1],
            &shifted[2],
            &shifted[3],
            &shifted[4],
            &shifted[5],
        ]);

        if !moving
            && self.balance_shift.norm() < BALANCE_SETTLED_SHIFT
            && self
                .legs
                .iter()
                .all(|leg| leg.settled && leg.swing.is_none())
        {
            self.active = false;
            if let Some(gait) = self.pending_gait.take() {
                self.gait = gait;
                self.phase = 0.0;
            }
        }

        self.positions()
    }

    /// Move the balance shift towards the most stable spot for the next moment
    ///
    /// Predicts which feet will be on the ground now and a short time ahead
    /// and picks the body shift that keeps the body furthest inside all of those support
    /// polygons. That way the body moves away from a leg before it lifts.
    /// With a tripod, where both sets of legs alternate, this keeps the body centered.
    fn update_balance(&mut self, context: &BalanceContext, dt: f32) {
        let config = self.config;
        let target = if config.balance {
            let lookahead = (context.cycle_time * config.balance_lookahead())
                .min(config.max_balance_lookahead_seconds())
                .min(context.swing_time * 0.9);
            let polygons: Vec<Vec<Vector2<f32>>> = [0.0, lookahead / 2.0, lookahead]
                .iter()
                .map(|ahead| self.predict_support(context, *ahead))
                .filter(|feet| feet.len() >= 3)
                .map(|feet| convex_hull(&feet))
                .collect();
            if polygons.is_empty() {
                Vector2::zeros()
            } else {
                most_stable_shift(
                    &polygons,
                    config.max_balance_shift(),
                    config.balance_shift_penalty(),
                ) * config.balance_strength()
            }
        } else {
            Vector2::zeros()
        };
        self.balance_shift = move_vector_towards(
            self.balance_shift,
            target,
            config.balance_shift_speed() * dt,
        );
    }

    /// Where the grounded feet will be `ahead` seconds from now, without balance shift
    fn predict_support(&self, context: &BalanceContext, ahead: f32) -> Vec<Vector2<f32>> {
        let future_phase = self.phase + ahead / context.cycle_time;
        let body_rotation = Rotation2::new(-context.yaw_rate * ahead);
        self.legs
            .iter()
            .enumerate()
            .filter_map(|(index, leg)| {
                let lifting = leg.swing.map(|swing| swing.lift).unwrap_or(false);
                let grounded_now = !lifting;
                // settled legs and legs waiting for their next cycle won't lift soon
                let stays_down = leg.settled || (leg.swing.is_none() && leg.in_swing_window);
                let future_leg_phase = context.pattern.leg_phase(future_phase, index);
                let in_swing_later = future_leg_phase < context.pattern.swing_fraction;
                if grounded_now && (stays_down || !in_swing_later) {
                    Some(body_rotation * (leg.position.xy().coords - context.velocity * ahead))
                } else if lifting && !in_swing_later {
                    // lands before then
                    Some(context.touchdown[index])
                } else {
                    None
                }
            })
            .collect()
    }
}

/// What balance mode needs to know about the current tick
struct BalanceContext {
    pattern: GaitPattern,
    cycle_time: f32,
    swing_time: f32,
    velocity: Vector2<f32>,
    yaw_rate: f32,
    touchdown: [Vector2<f32>; 6],
}

/// Body shift that maximizes the smallest stability margin over all polygons
///
/// Shifts are at most `max_shift` long. `penalty` is the margin given up per meter of shift.
/// Coarse grid search followed by a finer one around the best point.
/// Polygons are tiny (at most 6 points) so this is cheap.
fn most_stable_shift(polygons: &[Vec<Vector2<f32>>], max_shift: f32, penalty: f32) -> Vector2<f32> {
    let score = |shift: Vector2<f32>| {
        polygons
            .iter()
            .map(|polygon| polygon_margin(polygon, shift))
            .fold(f32::INFINITY, f32::min)
            - shift.norm() * penalty
    };
    let mut best = Vector2::zeros();
    let mut best_score = score(best);
    let mut search = |center: Vector2<f32>, step: f32, steps: i32, best: &mut Vector2<f32>| {
        for x in -steps..=steps {
            for y in -steps..=steps {
                let candidate = center + Vector2::new(x as f32, y as f32) * step;
                if candidate.norm() > max_shift {
                    continue;
                }
                let candidate_score = score(candidate);
                if candidate_score > best_score {
                    best_score = candidate_score;
                    *best = candidate;
                }
            }
        }
    };
    if max_shift <= 0.0 {
        return best;
    }
    let coarse_step = max_shift / 4.0;
    search(Vector2::zeros(), coarse_step, 4, &mut best);
    let center = best;
    search(center, coarse_step / 4.0, 4, &mut best);
    best
}

/// Distance from `point` to the edge of a counter clockwise convex polygon.
/// Negative if the point is outside.
pub(crate) fn polygon_margin(polygon: &[Vector2<f32>], point: Vector2<f32>) -> f32 {
    if polygon.len() < 3 {
        return f32::NEG_INFINITY;
    }
    let mut margin = f32::INFINITY;
    for i in 0..polygon.len() {
        let a = polygon[i];
        let b = polygon[(i + 1) % polygon.len()];
        let edge = b - a;
        // inside is to the left of each edge
        let signed_distance = edge.perp(&(point - a)) / edge.norm();
        margin = margin.min(signed_distance);
    }
    margin
}

/// Counter clockwise convex hull (monotone chain)
pub(crate) fn convex_hull(points: &[Vector2<f32>]) -> Vec<Vector2<f32>> {
    let mut points = points.to_vec();
    points.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
    let mut hull: Vec<Vector2<f32>> = Vec::new();
    for pass in 0..2 {
        let start = hull.len();
        for point in &points {
            while hull.len() >= start + 2 {
                let a = hull[hull.len() - 2];
                let b = hull[hull.len() - 1];
                if (b - a).perp(&(point - a)) <= 0.0 {
                    hull.pop();
                } else {
                    break;
                }
            }
            hull.push(*point);
        }
        hull.pop();
        if pass == 0 {
            points.reverse();
        }
    }
    hull
}

/// Lift boost of a swing, see [`GaitConfig::lift_boost`]
fn swing_lift_boost(lift_boost: f32, aggressive_leg_lift: bool) -> f32 {
    if aggressive_leg_lift {
        lift_boost.max(GaitConfig::AGGRESSIVE_LIFT_BOOST)
    } else {
        lift_boost
    }
}

/// Foot position `progress` (0.0 to 1.0) of the way through a swing
///
/// `lift_boost` shapes the height, see [`GaitConfig::lift_boost`].
/// `vertical_lift` is the portion of the swing at each end where the foot only moves vertically
fn swing_position(
    swing: &Swing,
    touchdown: &Point3<f32>,
    progress: f32,
    step_height: f32,
    lift_boost: f32,
    vertical_lift: f32,
) -> Point3<f32> {
    let progress = progress.clamp(0.0, 1.0);
    let vertical_lift = vertical_lift.clamp(0.0, GaitConfig::MAX_VERTICAL_LIFT);
    let horizontal = ((progress - vertical_lift) / (1.0 - 2.0 * vertical_lift)).clamp(0.0, 1.0);
    // ease in and out so the foot rises before it moves forward
    let horizontal_progress = (1.0 - (horizontal * PI).cos()) / 2.0;
    let xy = swing.lift_off.xy().coords
        + (touchdown.xy().coords - swing.lift_off.xy().coords) * horizontal_progress;
    let base_height = swing.lift_off.z + (touchdown.z - swing.lift_off.z) * progress;
    let lift_boost = GaitConfig::LIFT_BOOST_LIMIT.clamp(lift_boost, 1.0);
    let lift = if swing.lift {
        // a boost above 1 reaches full height sooner and holds it
        ((progress * PI).sin() * lift_boost).min(1.0) * step_height
    } else {
        0.0
    };
    Point3::new(xy.x, xy.y, base_height + lift)
}

fn horizontal_distance(a: &Point3<f32>, b: &Point3<f32>) -> f32 {
    (a.xy() - b.xy()).norm()
}

fn move_vector_towards(current: Vector2<f32>, target: Vector2<f32>, max: f32) -> Vector2<f32> {
    let difference = target - current;
    let distance = difference.norm();
    if distance <= max {
        target
    } else {
        current + difference / distance * max
    }
}

fn move_scalar_towards(current: f32, target: f32, max: f32) -> f32 {
    current + (target - current).clamp(-max, max)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motion_controller::stance::relaxed_stance;
    use approx::assert_relative_eq;
    use std::time::Duration;

    const DT: f32 = 0.02;
    const STEP_TIME: Duration = Duration::from_millis(400);

    fn walk_command(x: f32, y: f32, rotation_deg: f32) -> MoveCommand {
        MoveCommand::with_optional_fields(
            Vector2::new(x, y),
            rotation_deg.to_radians(),
            STEP_TIME,
            0.03,
            false,
        )
    }

    fn cycle_ticks(gait: GaitType) -> usize {
        let pattern = gait.pattern().unwrap();
        (STEP_TIME.as_secs_f32() / pattern.swing_fraction() / DT).ceil() as usize
    }

    fn new_gaits() -> impl Iterator<Item = GaitType> {
        GaitType::ALL
            .into_iter()
            .filter(|gait| gait.pattern().is_some())
    }

    /// Grounded feet as written, including any balance shift
    fn grounded(engine: &GaitEngine) -> Vec<Point3<f32>> {
        let positions = engine.positions();
        engine
            .legs
            .iter()
            .zip(positions.as_legs())
            .filter(|(leg, _)| leg.swing.as_ref().map(|swing| !swing.lift).unwrap_or(true))
            .map(|(_, position)| *position)
            .collect()
    }

    fn balanced_engine(gait: GaitType) -> GaitEngine {
        let mut engine = GaitEngine::new(gait);
        engine.set_config(GaitConfig {
            balance: true,
            ..Default::default()
        });
        engine
    }

    /// Smallest stability margin while walking steadily
    fn min_stability_margin(mut engine: GaitEngine, command: &MoveCommand) -> f32 {
        let gait = engine.gait();
        let neutral = relaxed_stance();
        engine.start(neutral);
        let mut min_margin = f32::INFINITY;
        for tick in 0..cycle_ticks(gait) * 6 {
            engine.tick(DT, neutral, command);
            if tick > cycle_ticks(gait) * 2 {
                min_margin = min_margin.min(stability_margin(&grounded(&engine)));
            }
        }
        min_margin
    }

    /// Distance from origin to the edge of the support polygon.
    /// Negative if origin is outside of it.
    fn stability_margin(feet: &[Point3<f32>]) -> f32 {
        let points: Vec<Vector2<f32>> = feet.iter().map(|foot| foot.xy().coords).collect();
        polygon_margin(&convex_hull(&points), Vector2::zeros())
    }

    #[test]
    fn original_tripod_has_no_pattern() {
        assert!(GaitType::OriginalTripod.pattern().is_none());
        for gait in new_gaits() {
            assert!(gait.pattern().is_some());
        }
    }

    #[test]
    fn gait_cycling_visits_all_gaits() {
        let mut gait = GaitType::OriginalTripod;
        for expected in GaitType::ALL.iter().skip(1) {
            gait = gait.next();
            assert_eq!(gait, *expected);
        }
        assert_eq!(gait.next(), GaitType::OriginalTripod);
    }

    #[test]
    fn engine_without_command_stays_idle() {
        let mut engine = GaitEngine::new(GaitType::Ripple);
        assert!(!engine.is_active());
        let neutral = relaxed_stance();
        engine.start(neutral);
        let pose = engine.tick(DT, neutral, &MoveCommand::default());
        assert!(!engine.is_active());
        assert_eq!(&pose, neutral);
    }

    #[test]
    fn grounded_feet_never_slip() {
        let neutral = relaxed_stance();
        for gait in new_gaits() {
            for command in [
                walk_command(0.025, 0.0, 0.0),
                walk_command(0.0, 0.02, 0.0),
                walk_command(0.0, 0.0, 15.0),
                walk_command(0.02, 0.015, 12.0),
            ] {
                let mut engine = GaitEngine::new(gait);
                engine.start(neutral);
                let mut previous = engine.positions();
                let mut previous_grounded: Vec<bool> =
                    engine.legs.iter().map(|leg| leg.swing.is_none()).collect();
                for _ in 0..cycle_ticks(gait) * 4 {
                    let pose = engine.tick(DT, neutral, &command);
                    let grounded: Vec<bool> =
                        engine.legs.iter().map(|leg| leg.swing.is_none()).collect();
                    let now = pose.as_legs();
                    let before = previous.as_legs();
                    for a in 0..6 {
                        for b in (a + 1)..6 {
                            if grounded[a]
                                && grounded[b]
                                && previous_grounded[a]
                                && previous_grounded[b]
                            {
                                assert_relative_eq!(
                                    horizontal_distance(now[a], now[b]),
                                    horizontal_distance(before[a], before[b]),
                                    epsilon = 1e-5
                                );
                            }
                        }
                    }
                    previous = pose;
                    previous_grounded = grounded;
                }
            }
        }
    }

    #[test]
    fn statically_stable_while_walking() {
        let neutral = relaxed_stance();
        for gait in new_gaits() {
            for command in [
                walk_command(0.03, 0.0, 0.0),
                walk_command(0.0, 0.03, 0.0),
                walk_command(0.02, 0.02, 15.0),
            ] {
                let mut engine = GaitEngine::new(gait);
                engine.start(neutral);
                for _ in 0..cycle_ticks(gait) * 4 {
                    engine.tick(DT, neutral, &command);
                    let feet = grounded(&engine);
                    assert!(
                        feet.len() >= 3,
                        "{gait:?} has only {} feet down",
                        feet.len()
                    );
                    let margin = stability_margin(&feet);
                    assert!(
                        margin > 0.02,
                        "{gait:?} stability margin {margin} with command {command:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn expected_number_of_legs_in_the_air() {
        let neutral = relaxed_stance();
        let expected = [
            (GaitType::Tripod, 3),
            (GaitType::StaggeredTripod, 3),
            (GaitType::Tetrapod, 2),
            (GaitType::Ripple, 2),
            (GaitType::Wave, 1),
        ];
        for (gait, max_lifted) in expected {
            let mut engine = GaitEngine::new(gait);
            engine.start(neutral);
            let mut seen_max = 0;
            for _ in 0..cycle_ticks(gait) * 4 {
                engine.tick(DT, neutral, &walk_command(0.025, 0.0, 0.0));
                let lifted = 6 - grounded(&engine).len();
                seen_max = seen_max.max(lifted);
            }
            assert_eq!(seen_max, max_lifted, "{gait:?}");
        }
    }

    #[test]
    fn feet_stay_within_stride() {
        let neutral = relaxed_stance();
        let half_stride = 0.03;
        for gait in new_gaits() {
            let mut engine = GaitEngine::new(gait);
            engine.start(neutral);
            for tick in 0..cycle_ticks(gait) * 6 {
                let pose = engine.tick(DT, neutral, &walk_command(half_stride, 0.0, 0.0));
                // feet can overshoot a little while speeding up
                let limit = if tick < cycle_ticks(gait) * 2 {
                    half_stride * 1.25
                } else {
                    half_stride + 0.001
                };
                for (foot, neutral_foot) in pose.as_legs().iter().zip(neutral.as_legs()) {
                    let excursion = horizontal_distance(foot, neutral_foot);
                    assert!(
                        excursion < limit,
                        "{gait:?} foot {excursion} from neutral on tick {tick}"
                    );
                }
            }
        }
    }

    #[test]
    fn walks_at_expected_speed() {
        let neutral = relaxed_stance();
        let half_stride = 0.025;
        for gait in new_gaits() {
            let pattern = gait.pattern().unwrap();
            let swing_time = STEP_TIME.as_secs_f32();
            let stance_time = swing_time / pattern.swing_fraction() - swing_time;
            let expected_speed = 2.0 * half_stride / stance_time;

            let mut engine = GaitEngine::new(gait);
            engine.start(neutral);
            // let the speed ramp up, measure away from the tripod switch over
            for _ in 0..cycle_ticks(gait) * 2 + 5 {
                engine.tick(DT, neutral, &walk_command(half_stride, 0.0, 0.0));
            }
            let before = engine.legs;
            engine.tick(DT, neutral, &walk_command(half_stride, 0.0, 0.0));
            let (before, after) = before
                .iter()
                .zip(engine.legs.iter())
                .find(|(before, after)| before.swing.is_none() && after.swing.is_none())
                .unwrap_or_else(|| panic!("{gait:?} has no grounded legs"));
            let speed = (before.position.x - after.position.x) / DT;
            assert_relative_eq!(speed, expected_speed, max_relative = 0.01);
        }
    }

    #[test]
    fn stops_back_in_neutral() {
        let neutral = relaxed_stance();
        for gait in new_gaits() {
            let mut engine = GaitEngine::new(gait);
            engine.start(neutral);
            for _ in 0..cycle_ticks(gait) * 3 {
                engine.tick(DT, neutral, &walk_command(0.02, 0.01, 10.0));
            }
            assert!(engine.is_active());
            let mut ticks = 0;
            while engine.is_active() {
                engine.tick(DT, neutral, &MoveCommand::default());
                ticks += 1;
                assert!(ticks < cycle_ticks(gait) * 5, "{gait:?} never stopped");
            }
            let pose = engine.positions();
            for (foot, neutral_foot) in pose.as_legs().iter().zip(neutral.as_legs()) {
                assert_relative_eq!(**foot, *neutral_foot, epsilon = SETTLE_DISTANCE);
            }
        }
    }

    #[test]
    fn starts_from_mid_stride_pose() {
        let neutral = relaxed_stance();
        // left over from a original tripod step
        let start = neutral
            .transform(
                nalgebra::Vector3::new(0.02, 0.0, 0.0),
                nalgebra::UnitQuaternion::identity(),
            )
            .merge_with(neutral, crate::hexapod::LegFlags::RLR_TRIPOD);
        let mut engine = GaitEngine::new(GaitType::Ripple);
        engine.start(&start);
        let mut ticks = 0;
        while engine.is_active() {
            engine.tick(DT, neutral, &MoveCommand::default());
            ticks += 1;
            assert!(ticks < cycle_ticks(GaitType::Ripple) * 3, "never settled");
        }
        for (foot, neutral_foot) in engine.positions().as_legs().iter().zip(neutral.as_legs()) {
            assert_relative_eq!(**foot, *neutral_foot, epsilon = SETTLE_DISTANCE);
        }
    }

    #[test]
    fn gait_switch_waits_for_stop() {
        let neutral = relaxed_stance();
        let command = walk_command(0.02, 0.0, 0.0);
        let mut engine = GaitEngine::new(GaitType::Tripod);
        engine.start(neutral);
        for _ in 0..cycle_ticks(GaitType::Tripod) * 2 {
            engine.tick(DT, neutral, &command);
        }
        engine.request_gait(GaitType::Wave);
        assert_eq!(engine.gait(), GaitType::Tripod);
        assert_eq!(engine.requested_gait(), GaitType::Wave);
        let mut ticks = 0;
        while engine.is_active() {
            engine.tick(DT, neutral, &command);
            ticks += 1;
            assert!(ticks < 500, "never switched");
        }
        assert_eq!(engine.gait(), GaitType::Wave);
        // resumes walking with the new gait
        engine.start(&engine.positions());
        engine.tick(DT, neutral, &command);
        assert!(engine.is_active());
    }

    #[test]
    fn accepts_old_classic_tripod_name() {
        let gait: GaitType = serde_yaml::from_str("classic_tripod").unwrap();
        assert_eq!(gait, GaitType::OriginalTripod);
        assert_eq!(
            serde_yaml::to_string(&gait).unwrap().trim(),
            "original_tripod"
        );
    }

    #[test]
    fn idle_gait_switch_is_immediate() {
        let mut engine = GaitEngine::new(GaitType::Tripod);
        engine.request_gait(GaitType::OriginalTripod);
        assert_eq!(engine.gait(), GaitType::OriginalTripod);
    }

    #[test]
    fn balance_improves_stability() {
        for gait in new_gaits() {
            for command in [walk_command(0.025, 0.0, 0.0), walk_command(0.02, 0.0, 10.0)] {
                let without = min_stability_margin(GaitEngine::new(gait), &command);
                let with = min_stability_margin(balanced_engine(gait), &command);
                // A tripod alternates between two mirrored triangles,
                // so the best it can do is stay centered.
                // Wave always has five feet down and gains little.
                let required = match gait {
                    GaitType::Tripod => without - 0.001,
                    GaitType::Wave => without,
                    _ => without + 0.005,
                };
                assert!(
                    with > required,
                    "{gait:?} margin with balance {with} without {without}"
                );
            }
        }
    }

    #[test]
    fn balanced_grounded_feet_never_slip() {
        let neutral = relaxed_stance();
        let command = walk_command(0.02, 0.015, 12.0);
        for gait in new_gaits() {
            let mut engine = balanced_engine(gait);
            engine.start(neutral);
            let mut previous = engine.positions();
            let mut previous_grounded: Vec<bool> =
                engine.legs.iter().map(|leg| leg.swing.is_none()).collect();
            for _ in 0..cycle_ticks(gait) * 4 {
                let pose = engine.tick(DT, neutral, &command);
                let grounded: Vec<bool> =
                    engine.legs.iter().map(|leg| leg.swing.is_none()).collect();
                let now = pose.as_legs();
                let before = previous.as_legs();
                for a in 0..6 {
                    for b in (a + 1)..6 {
                        if grounded[a]
                            && grounded[b]
                            && previous_grounded[a]
                            && previous_grounded[b]
                        {
                            assert_relative_eq!(
                                horizontal_distance(now[a], now[b]),
                                horizontal_distance(before[a], before[b]),
                                epsilon = 1e-5
                            );
                        }
                    }
                }
                previous = pose;
                previous_grounded = grounded;
            }
        }
    }

    #[test]
    fn balance_shift_is_bounded_and_smooth() {
        let neutral = relaxed_stance();
        for gait in new_gaits() {
            let mut engine = balanced_engine(gait);
            engine.start(neutral);
            let mut previous_shift = engine.balance_shift();
            let mut max_shift: f32 = 0.0;
            for _ in 0..cycle_ticks(gait) * 4 {
                engine.tick(DT, neutral, &walk_command(0.03, 0.0, 15.0));
                let shift = engine.balance_shift();
                assert!(shift.norm() <= GaitConfig::DEFAULT_MAX_BALANCE_SHIFT + 1e-6);
                assert!(
                    (shift - previous_shift).norm()
                        <= GaitConfig::DEFAULT_BALANCE_SHIFT_SPEED * DT + 1e-6
                );
                max_shift = max_shift.max(shift.norm());
                previous_shift = shift;
            }
            assert!(max_shift > 0.002, "{gait:?} balance never shifted the body");
        }
    }

    #[test]
    fn balanced_stop_returns_body_to_neutral() {
        let neutral = relaxed_stance();
        for gait in new_gaits() {
            let mut engine = balanced_engine(gait);
            engine.start(neutral);
            for _ in 0..cycle_ticks(gait) * 3 {
                engine.tick(DT, neutral, &walk_command(0.02, 0.01, 10.0));
            }
            let mut ticks = 0;
            while engine.is_active() {
                engine.tick(DT, neutral, &MoveCommand::default());
                ticks += 1;
                assert!(ticks < cycle_ticks(gait) * 5, "{gait:?} never stopped");
            }
            for (foot, neutral_foot) in engine.positions().as_legs().iter().zip(neutral.as_legs()) {
                assert_relative_eq!(
                    **foot,
                    *neutral_foot,
                    epsilon = SETTLE_DISTANCE + BALANCE_SETTLED_SHIFT
                );
            }
        }
    }

    #[test]
    fn balance_off_does_not_shift() {
        let neutral = relaxed_stance();
        let mut engine = GaitEngine::new(GaitType::Wave);
        engine.start(neutral);
        for _ in 0..cycle_ticks(GaitType::Wave) * 2 {
            engine.tick(DT, neutral, &walk_command(0.025, 0.0, 0.0));
            assert_eq!(engine.balance_shift(), Vector2::zeros());
        }
    }

    fn configured_engine(gait: GaitType, config: GaitConfig) -> GaitEngine {
        let mut engine = GaitEngine::new(gait);
        engine.set_config(config);
        engine
    }

    #[test]
    fn shorter_swing_keeps_more_feet_down() {
        let neutral = relaxed_stance();
        let command = walk_command(0.025, 0.0, 0.0);
        let short = GaitConfig {
            swing_scale: 0.5,
            ..Default::default()
        };
        for gait in new_gaits() {
            let ticks = cycle_ticks(gait) * 8;
            let mut normal = GaitEngine::new(gait);
            let mut shortened = configured_engine(gait, short);
            normal.start(neutral);
            shortened.start(neutral);
            let mut normal_min_down = 6;
            let mut shortened_min_down = 6;
            for tick in 0..ticks {
                normal.tick(DT, neutral, &command);
                shortened.tick(DT, neutral, &command);
                if tick > ticks / 2 {
                    normal_min_down = normal_min_down.min(grounded(&normal).len());
                    shortened_min_down = shortened_min_down.min(grounded(&shortened).len());
                }
            }
            assert!(
                shortened_min_down >= normal_min_down,
                "{gait:?} {shortened_min_down} feet down with short swing, {normal_min_down} without"
            );
            assert!(
                min_stability_margin(configured_engine(gait, short), &command)
                    >= min_stability_margin(GaitEngine::new(gait), &command) - 0.001,
                "{gait:?} got less stable with a shorter swing"
            );
        }
        // ripple with half the swing lifts one leg at a time
        let mut engine = configured_engine(GaitType::Ripple, short);
        engine.start(neutral);
        for _ in 0..cycle_ticks(GaitType::Ripple) * 8 {
            engine.tick(DT, neutral, &command);
            assert!(grounded(&engine).len() >= 5);
        }
    }

    #[test]
    fn shorter_swing_walks_slower() {
        let neutral = relaxed_stance();
        let half_stride = 0.025;
        let scale = 0.5;
        let pattern = GaitType::Ripple.pattern().unwrap().with_swing_scale(scale);
        let swing_time = STEP_TIME.as_secs_f32();
        let stance_time = swing_time / pattern.swing_fraction() - swing_time;
        let expected_speed = 2.0 * half_stride / stance_time;

        let mut engine = configured_engine(
            GaitType::Ripple,
            GaitConfig {
                swing_scale: scale,
                ..Default::default()
            },
        );
        engine.start(neutral);
        for _ in 0..cycle_ticks(GaitType::Ripple) * 5 {
            engine.tick(DT, neutral, &walk_command(half_stride, 0.0, 0.0));
        }
        let before = engine.legs;
        engine.tick(DT, neutral, &walk_command(half_stride, 0.0, 0.0));
        let (before, after) = before
            .iter()
            .zip(engine.legs.iter())
            .find(|(before, after)| before.swing.is_none() && after.swing.is_none())
            .unwrap();
        let speed = (before.position.x - after.position.x) / DT;
        assert_relative_eq!(speed, expected_speed, max_relative = 0.01);
    }

    #[test]
    fn swing_settings_apply_on_next_start() {
        let neutral = relaxed_stance();
        let command = walk_command(0.025, 0.0, 0.0);
        let mut engine = GaitEngine::new(GaitType::Ripple);
        engine.start(neutral);
        let mut previous = engine.positions();
        for tick in 0..cycle_ticks(GaitType::Ripple) * 4 {
            if tick == cycle_ticks(GaitType::Ripple) {
                engine.set_config(GaitConfig {
                    swing_scale: 0.5,
                    vertical_lift: 0.3,
                    lift_boost: 3.0,
                    ..Default::default()
                });
            }
            let pose = engine.tick(DT, neutral, &command);
            // no jumps when settings change mid walk
            for (leg, (now, before)) in pose.as_legs().iter().zip(previous.as_legs()).enumerate() {
                assert!(
                    (**now - *before).norm() < 0.01,
                    "tick {tick} leg {leg} jumped {} swing {:?} phase {}",
                    (**now - *before).norm(),
                    engine.legs[leg].swing,
                    engine.phase
                );
            }
            previous = pose;
        }
        assert_relative_eq!(engine.pattern().unwrap().swing_fraction(), 4.0 / 12.0);
        assert_relative_eq!(engine.lift_boost, 1.0);
        while engine.is_active() {
            engine.tick(DT, neutral, &MoveCommand::default());
        }
        engine.start(&engine.positions());
        assert_relative_eq!(engine.pattern().unwrap().swing_fraction(), 2.0 / 12.0);
        assert_relative_eq!(engine.lift_boost, 3.0);
    }

    #[test]
    fn lift_boost_is_clamped() {
        assert_relative_eq!(GaitConfig::default().lift_boost(), 1.0);
        for (value, expected) in [(0.0, 1.0), (5.0, 3.0), (f32::NAN, 1.0), (2.5, 2.5)] {
            let config = GaitConfig {
                lift_boost: value,
                ..Default::default()
            };
            assert_relative_eq!(config.lift_boost(), expected);
        }
    }

    #[test]
    fn lift_boost_shapes_swing_height() {
        let swing = Swing {
            lift_off: Point3::new(-0.02, 0.0, -0.1),
            start_progress: 0.0,
            lift: true,
        };
        let touchdown = Point3::new(0.02, 0.0, -0.1);
        let height = |boost: f32, progress: f32| {
            swing_position(&swing, &touchdown, progress, 0.03, boost, 0.0).z + 0.1
        };
        for step in 0..=20 {
            let progress = step as f32 / 20.0;
            // default keeps the plain sine
            assert_relative_eq!(
                height(1.0, progress),
                (progress * PI).sin() * 0.03,
                epsilon = 1e-6
            );
            // 2.0 is what aggressive leg lift always did
            assert_relative_eq!(
                height(2.0, progress),
                ((progress * PI).sin() * 2.0).min(1.0) * 0.03,
                epsilon = 1e-6
            );
            // more boost is never lower and never above step height
            assert!(height(3.0, progress) >= height(2.0, progress) - 1e-6);
            assert!(height(3.0, progress) <= 0.03 + 1e-6);
        }
        assert_relative_eq!(height(3.0, 0.0), 0.0, epsilon = 1e-6);
        assert_relative_eq!(height(3.0, 1.0), 0.0, epsilon = 1e-6);
        assert!(height(3.0, 0.15) > height(1.0, 0.15) + 0.01);
        // clamped inside too
        assert_relative_eq!(height(10.0, 0.05), height(3.0, 0.05), epsilon = 1e-6);
    }

    #[test]
    fn aggressive_leg_lift_boosts_at_least_two() {
        assert_relative_eq!(swing_lift_boost(1.0, false), 1.0);
        assert_relative_eq!(swing_lift_boost(1.0, true), 2.0);
        assert_relative_eq!(swing_lift_boost(2.5, true), 2.5);
        assert_relative_eq!(swing_lift_boost(2.5, false), 2.5);
    }

    #[test]
    fn vertical_lift_moves_foot_straight_up_and_down() {
        let swing = Swing {
            lift_off: Point3::new(0.0, 0.0, -0.1),
            start_progress: 0.0,
            lift: true,
        };
        let touchdown = Point3::new(0.05, 0.0, -0.1);
        for progress in [0.0, 0.1, 0.2] {
            let position = swing_position(&swing, &touchdown, progress, 0.03, 1.0, 0.2);
            assert_relative_eq!(position.x, 0.0);
        }
        for progress in [0.8, 0.9, 1.0] {
            let position = swing_position(&swing, &touchdown, progress, 0.03, 1.0, 0.2);
            assert_relative_eq!(position.x, 0.05);
        }
        let middle = swing_position(&swing, &touchdown, 0.5, 0.03, 1.0, 0.2);
        assert_relative_eq!(middle, Point3::new(0.025, 0.0, -0.07), epsilon = 1e-6);
        let lifted = swing_position(&swing, &touchdown, 0.2, 0.03, 1.0, 0.2);
        assert!(
            lifted.z > -0.1 + 0.015,
            "foot only at {} at end of lift",
            lifted.z
        );
    }

    #[test]
    fn swing_settings_are_clamped() {
        let config = GaitConfig {
            swing_scale: 0.1,
            vertical_lift: 0.9,
            ..Default::default()
        };
        assert_relative_eq!(config.swing_scale(), GaitConfig::MIN_SWING_SCALE);
        assert_relative_eq!(config.vertical_lift(), GaitConfig::MAX_VERTICAL_LIFT);
        let config = GaitConfig {
            swing_scale: f32::NAN,
            vertical_lift: f32::NAN,
            ..Default::default()
        };
        assert_relative_eq!(config.swing_scale(), 1.0);
        assert_relative_eq!(config.vertical_lift(), 0.0);
    }

    #[test]
    fn advanced_defaults_match_old_constants() {
        let config = GaitConfig::default();
        assert_relative_eq!(config.max_balance_shift(), 0.025);
        assert_relative_eq!(config.balance_shift_speed(), 0.15);
        assert_relative_eq!(config.balance_lookahead(), 0.25);
        assert_relative_eq!(config.max_balance_lookahead_seconds(), 0.3);
        assert_relative_eq!(config.balance_shift_penalty(), 0.05);
        assert_relative_eq!(config.direction_deceleration(), 0.1);
        assert_relative_eq!(config.rotation_deceleration(), 60.0 * PI / 180.0);
    }

    #[test]
    fn advanced_settings_are_clamped() {
        let high = GaitConfig {
            max_balance_shift_m: 1.0,
            balance_shift_speed_mps: 10.0,
            balance_lookahead: 2.0,
            max_balance_lookahead_s: 5.0,
            balance_shift_penalty: 1.0,
            direction_deceleration_m: 1.0,
            rotation_deceleration_deg: 1000.0,
            ..Default::default()
        };
        assert_relative_eq!(high.max_balance_shift(), 0.035);
        assert_relative_eq!(high.balance_shift_speed(), 0.3);
        assert_relative_eq!(high.balance_lookahead(), 0.5);
        assert_relative_eq!(high.max_balance_lookahead_seconds(), 0.5);
        assert_relative_eq!(high.balance_shift_penalty(), 0.2);
        assert_relative_eq!(high.direction_deceleration(), 0.2);
        assert_relative_eq!(high.rotation_deceleration(), 120.0_f32.to_radians());
        let low = GaitConfig {
            max_balance_shift_m: -1.0,
            balance_shift_speed_mps: 0.0,
            balance_lookahead: -1.0,
            max_balance_lookahead_s: 0.0,
            balance_shift_penalty: -1.0,
            direction_deceleration_m: 0.0,
            rotation_deceleration_deg: 0.0,
            ..Default::default()
        };
        assert_relative_eq!(low.max_balance_shift(), 0.0);
        assert_relative_eq!(low.balance_shift_speed(), 0.05);
        assert_relative_eq!(low.balance_lookahead(), 0.0);
        assert_relative_eq!(low.max_balance_lookahead_seconds(), 0.1);
        assert_relative_eq!(low.balance_shift_penalty(), 0.0);
        assert_relative_eq!(low.direction_deceleration(), 0.02);
        assert_relative_eq!(low.rotation_deceleration(), 10.0_f32.to_radians());
        let not_finite = GaitConfig {
            max_balance_shift_m: f32::NAN,
            balance_shift_speed_mps: f32::INFINITY,
            balance_lookahead: f32::NAN,
            max_balance_lookahead_s: f32::NEG_INFINITY,
            balance_shift_penalty: f32::NAN,
            direction_deceleration_m: f32::NAN,
            rotation_deceleration_deg: f32::NAN,
            balance_strength: f32::NAN,
            ..Default::default()
        };
        let defaults = GaitConfig::default();
        assert_relative_eq!(not_finite.max_balance_shift(), defaults.max_balance_shift());
        assert_relative_eq!(
            not_finite.balance_shift_speed(),
            defaults.balance_shift_speed()
        );
        assert_relative_eq!(not_finite.balance_lookahead(), defaults.balance_lookahead());
        assert_relative_eq!(
            not_finite.max_balance_lookahead_seconds(),
            defaults.max_balance_lookahead_seconds()
        );
        assert_relative_eq!(
            not_finite.balance_shift_penalty(),
            defaults.balance_shift_penalty()
        );
        assert_relative_eq!(
            not_finite.direction_deceleration(),
            defaults.direction_deceleration()
        );
        assert_relative_eq!(
            not_finite.rotation_deceleration(),
            defaults.rotation_deceleration()
        );
        assert_relative_eq!(not_finite.balance_strength(), 1.0);
    }

    #[test]
    fn body_settings_default_and_clamp() {
        let config = GaitConfig::default();
        assert_relative_eq!(config.non_walk_step_height(), 0.03);
        assert_relative_eq!(config.body_translation_step(), 0.004);
        assert_relative_eq!(config.body_rotation_step(), PI / 180.0);
        let high = GaitConfig {
            non_walk_step_height_m: 1.0,
            body_translation_step_m: 1.0,
            body_rotation_step_deg: 90.0,
            ..Default::default()
        };
        assert_relative_eq!(high.non_walk_step_height(), 0.05);
        assert_relative_eq!(high.body_translation_step(), 0.008);
        assert_relative_eq!(high.body_rotation_step(), 3.0_f32.to_radians());
        let low = GaitConfig {
            non_walk_step_height_m: -1.0,
            body_translation_step_m: 0.0,
            body_rotation_step_deg: 0.0,
            ..Default::default()
        };
        assert_relative_eq!(low.non_walk_step_height(), 0.01);
        assert_relative_eq!(low.body_translation_step(), 0.001);
        assert_relative_eq!(low.body_rotation_step(), 0.25_f32.to_radians());
        let not_finite = GaitConfig {
            non_walk_step_height_m: f32::NAN,
            body_translation_step_m: f32::INFINITY,
            body_rotation_step_deg: f32::NAN,
            ..Default::default()
        };
        assert_relative_eq!(not_finite.non_walk_step_height(), 0.03);
        assert_relative_eq!(not_finite.body_translation_step(), 0.004);
        assert_relative_eq!(not_finite.body_rotation_step(), PI / 180.0);
    }

    #[test]
    fn older_configs_get_advanced_defaults() {
        let config: GaitConfig = serde_yaml::from_str("balance: true\nswing_scale: 0.8").unwrap();
        assert_eq!(
            config,
            GaitConfig {
                balance: true,
                swing_scale: 0.8,
                ..Default::default()
            }
        );
    }

    #[test]
    fn max_balance_shift_applies_right_away_and_smoothly() {
        let neutral = relaxed_stance();
        let command = walk_command(0.03, 0.0, 15.0);
        for gait in new_gaits() {
            let mut engine = balanced_engine(gait);
            engine.start(neutral);
            for _ in 0..cycle_ticks(gait) * 2 {
                engine.tick(DT, neutral, &command);
            }
            let limited = 0.004;
            engine.set_config(GaitConfig {
                balance: true,
                max_balance_shift_m: limited,
                ..Default::default()
            });
            let speed = GaitConfig::default().balance_shift_speed();
            // long enough to move from the old limit to the new one
            let settle_ticks = (0.025 / (speed * DT)).ceil() as usize + 1;
            let mut previous = engine.balance_shift();
            for tick in 0..cycle_ticks(gait) * 3 {
                engine.tick(DT, neutral, &command);
                let shift = engine.balance_shift();
                assert!(
                    (shift - previous).norm() <= speed * DT + 1e-6,
                    "{gait:?} jumped"
                );
                if tick >= settle_ticks {
                    assert!(shift.norm() <= limited + 1e-6, "{gait:?} shift {shift:?}");
                }
                previous = shift;
            }
            assert!(engine.is_active());
        }
    }

    #[test]
    fn zero_balance_shift_keeps_body_centered() {
        let neutral = relaxed_stance();
        let mut engine = configured_engine(
            GaitType::Ripple,
            GaitConfig {
                balance: true,
                max_balance_shift_m: 0.0,
                ..Default::default()
            },
        );
        engine.start(neutral);
        for _ in 0..cycle_ticks(GaitType::Ripple) * 3 {
            engine.tick(DT, neutral, &walk_command(0.03, 0.0, 0.0));
            assert_relative_eq!(engine.balance_shift().norm(), 0.0);
        }
    }

    #[test]
    fn balance_shift_speed_limits_shift_rate() {
        let neutral = relaxed_stance();
        let speed = 0.05;
        let mut engine = configured_engine(
            GaitType::Ripple,
            GaitConfig {
                balance: true,
                balance_shift_speed_mps: speed,
                ..Default::default()
            },
        );
        engine.start(neutral);
        let mut previous = engine.balance_shift();
        let mut fastest: f32 = 0.0;
        for _ in 0..cycle_ticks(GaitType::Ripple) * 3 {
            engine.tick(DT, neutral, &walk_command(0.03, 0.0, 0.0));
            let shift = engine.balance_shift();
            fastest = fastest.max((shift - previous).norm() / DT);
            previous = shift;
        }
        assert!(fastest <= speed + 1e-4, "shifted at {fastest} m/s");
        assert!(fastest > speed * 0.5, "balance barely moved");
    }

    #[test]
    fn faster_deceleration_stops_sooner() {
        let neutral = relaxed_stance();
        let ticks_to_stop = |config: GaitConfig| {
            let mut engine = configured_engine(GaitType::Ripple, config);
            engine.start(neutral);
            for _ in 0..cycle_ticks(GaitType::Ripple) * 3 {
                engine.tick(DT, neutral, &walk_command(0.03, 0.0, 30.0));
            }
            let mut ticks = 0;
            while engine.direction.norm() > STOPPED_EPSILON
                || engine.rotation.abs() > STOPPED_EPSILON
            {
                engine.tick(DT, neutral, &MoveCommand::default());
                ticks += 1;
                assert!(ticks < 10_000);
            }
            ticks
        };
        let slow = ticks_to_stop(GaitConfig {
            direction_deceleration_m: 0.02,
            rotation_deceleration_deg: 10.0,
            ..Default::default()
        });
        let default = ticks_to_stop(GaitConfig::default());
        let fast = ticks_to_stop(GaitConfig {
            direction_deceleration_m: 0.2,
            rotation_deceleration_deg: 120.0,
            ..Default::default()
        });
        assert!(slow > default && default > fast, "{slow} {default} {fast}");
    }

    #[test]
    fn swing_lifts_and_lands() {
        let swing = Swing {
            lift_off: Point3::new(0.0, 0.0, -0.1),
            start_progress: 0.0,
            lift: true,
        };
        let touchdown = Point3::new(0.05, 0.0, -0.1);
        let start = swing_position(&swing, &touchdown, 0.0, 0.03, 1.0, 0.0);
        let middle = swing_position(&swing, &touchdown, 0.5, 0.03, 1.0, 0.0);
        let end = swing_position(&swing, &touchdown, 1.0, 0.03, 1.0, 0.0);
        assert_relative_eq!(start, swing.lift_off, epsilon = 1e-6);
        assert_relative_eq!(middle, Point3::new(0.025, 0.0, -0.07), epsilon = 1e-6);
        assert_relative_eq!(end, touchdown, epsilon = 1e-6);
    }

    /// Prints a comparison of all gaits. Run with `--ignored --nocapture`.
    #[test]
    #[ignore]
    fn print_gait_comparison() {
        let neutral = relaxed_stance();
        let half_stride = 0.025;
        println!("| gait | duty factor | cycle (s) | speed (cm/s) | min legs down | min stability margin (mm) | with balance (mm) |");
        println!("|---|---|---|---|---|---|---|");
        for gait in new_gaits() {
            let pattern = gait.pattern().unwrap();
            let swing_time = STEP_TIME.as_secs_f32();
            let cycle = swing_time / pattern.swing_fraction();
            let speed = 2.0 * half_stride / (cycle - swing_time);
            let mut engine = GaitEngine::new(gait);
            engine.start(neutral);
            let mut min_down = 6;
            let mut min_margin = f32::INFINITY;
            for tick in 0..cycle_ticks(gait) * 6 {
                engine.tick(DT, neutral, &walk_command(half_stride, 0.0, 0.0));
                if tick > cycle_ticks(gait) * 2 {
                    let feet = grounded(&engine);
                    min_down = min_down.min(feet.len());
                    min_margin = min_margin.min(stability_margin(&feet));
                }
            }
            let balanced_margin =
                min_stability_margin(balanced_engine(gait), &walk_command(half_stride, 0.0, 0.0));
            println!(
                "| {} | {:.2} | {:.2} | {:.1} | {} | {:.0} | {:.0} |",
                gait.display_name(),
                pattern.duty_factor(),
                cycle,
                speed * 100.0,
                min_down,
                min_margin * 1000.0,
                balanced_margin * 1000.0
            );
        }
    }
}
