//! Phoenix style gait engine and balance mode
//!
//! Hopper's version of the gait engine of the Phoenix hexapod code by Kurt Eckhardt (KurtE),
//! which inspired it: <https://github.com/KurtE/Arduino_Phoenix_Parts>.
//! It works like Phoenix's `GaitSeq`, `Gait`, `BalCalcOneLeg` and `BalanceBody`
//! and uses the same gait tables.
//!
//! Kept alongside [`super::gait::GaitEngine`] so both can be compared on the real robot.
//!
//! Phoenix computes one set of foot positions per gait step and hands them to the
//! servo controller, which moves there linearly over the step time.
//! This engine does the same: it computes a keyframe per gait step and interpolates
//! linearly between keyframes every control tick.
//!
//! Differences from Phoenix, mostly to fit Hopper:
//! * Coordinates. Phoenix uses X lateral (left legs outward), Z forward and Y down.
//!   Hopper uses x forward, y left and z up.
//! * Units. Phoenix limits in millimeters and degrees are converted to meters and radians.
//! * Step time. One gait step lasts `step_time / (StepsInGait - TLDivFactor)`,
//!   so a swing takes `step_time` like in the phase based gaits.
//!   Phoenix uses `NomGaitSpeed` per step instead.
//!   `BALANCE_DELAY` (100 ms extra per step in balance mode) is off by default so speeds stay
//!   comparable, see [`GaitConfig::phoenix_balance_delay`].
//! * Travel request. Phoenix starts walking when travel exceeds a dead zone of 4.
//!   Here any non zero [`MoveCommand`] starts walking. Gamepad dead zones live in the remote.
//! * Balance rotations. Phoenix sums angles from an integer `atan2` and corrects with constant
//!   offsets. Here each angle is measured relative to the foot's neutral position, which gives
//!   the same result without the wrap around bookkeeping.
//! * Safety. Feet are kept within the same reach limit as the phase based gaits.

use super::gait::{GaitConfig, GaitType, MAX_FOOT_EXCURSION};
use super::stance::relaxed_stance;
use super::walking::MoveCommand;
use crate::ik_controller::leg_positions::LegPositions;
use nalgebra::{Point3, Rotation3, Vector2, Vector3};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::f32::consts::PI;
use std::time::Duration;
use tracing::warn;

/// Phoenix `BALANCE_DELAY`, extra time per gait step in balance mode
const BALANCE_DELAY_SECONDS: f32 = 0.1;
/// Shortest gait step
const MIN_STEP_SECONDS: f32 = 0.02;
const MAX_TICK_SECONDS: f32 = 0.05;

/// Longest gait an edited table may have
const MAX_STEPS_IN_GAIT: i32 = 48;
/// Largest `LiftDivFactor` an edited table may have
const MAX_LIFT_DIV_FACTOR: i32 = 16;
/// Largest `HalfLiftHeigth` an edited table may have
const MAX_HALF_LIFT_HEIGHT: i32 = 10;
/// `NrLiftedPos` values that Phoenix's `Gait()` handles
const SUPPORTED_LIFTED_POSITIONS: [i32; 4] = [1, 2, 3, 5];
const LEG_NAMES: [&str; 6] = [
    "left front",
    "right front",
    "left middle",
    "right middle",
    "left rear",
    "right rear",
];

/// A Phoenix `PHOENIXGAIT` table entry
///
/// Field names follow Phoenix: `StepsInGait`, `NrLiftedPos`, `FrontDownPos`,
/// `LiftDivFactor`, `TLDivFactor`, `HalfLiftHeigth` and `GaitLegNr`.
/// Edited tables are checked with [`PhoenixGaitTable::validate`] before they are used.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
pub struct PhoenixGaitTable {
    /// `NomGaitSpeed`, milliseconds per step. Only informational here.
    #[serde(default)]
    pub nominal_speed_ms: u16,
    /// Gait steps in one cycle
    pub steps_in_gait: i32,
    /// Gait steps a leg is in the air for. 1, 2, 3 or 5.
    pub nr_lifted_positions: i32,
    /// Step after lift off at which the leg is put down in front
    pub front_down_position: i32,
    /// Divides the stride for the half height positions
    pub lift_div_factor: i32,
    /// Gait steps a leg spends pushing the body forward, each moving it stride / `tl_div_factor`
    pub tl_div_factor: i32,
    /// Lowers the half height positions: they are at 3 / (3 + this) of the step height
    pub half_lift_height: i32,
    /// `GaitLegNr`: gait step at which each leg lifts, 1 to `steps_in_gait`.
    /// In leg order: left front, right front, left middle, right middle, left rear, right rear.
    #[serde(with = "named_legs")]
    #[schemars(with = "named_legs::LegNumbers")]
    pub leg_numbers: [i32; 6],
}

/// Leg numbers by leg name in messages, so the order can't be mixed up
mod named_legs {
    use schemars::JsonSchema;
    use serde::{Deserialize, Deserializer, Serialize, Serializer};

    #[derive(Serialize, Deserialize, JsonSchema)]
    pub struct LegNumbers {
        left_front: i32,
        right_front: i32,
        left_middle: i32,
        right_middle: i32,
        left_rear: i32,
        right_rear: i32,
    }

    pub fn serialize<S: Serializer>(legs: &[i32; 6], serializer: S) -> Result<S::Ok, S::Error> {
        let [left_front, right_front, left_middle, right_middle, left_rear, right_rear] = *legs;
        LegNumbers {
            left_front,
            right_front,
            left_middle,
            right_middle,
            left_rear,
            right_rear,
        }
        .serialize(serializer)
    }

    pub fn deserialize<'de, D: Deserializer<'de>>(deserializer: D) -> Result<[i32; 6], D::Error> {
        let legs = LegNumbers::deserialize(deserializer)?;
        Ok([
            legs.left_front,
            legs.right_front,
            legs.left_middle,
            legs.right_middle,
            legs.left_rear,
            legs.right_rear,
        ])
    }
}

impl PhoenixGaitTable {
    /// Table row in Phoenix order: speed, steps, lifted, front down, lift div, TL div, half lift,
    /// then `GaitLegNr` for RR, RM, RF, LR, LM, LF
    #[allow(clippy::too_many_arguments)]
    const fn phoenix(
        nominal_speed_ms: u16,
        steps_in_gait: i32,
        nr_lifted_positions: i32,
        front_down_position: i32,
        lift_div_factor: i32,
        tl_div_factor: i32,
        half_lift_height: i32,
        [rr, rm, rf, lr, lm, lf]: [i32; 6],
    ) -> Self {
        Self {
            nominal_speed_ms,
            steps_in_gait,
            nr_lifted_positions,
            front_down_position,
            lift_div_factor,
            tl_div_factor,
            half_lift_height,
            leg_numbers: [lf, rf, lm, rm, lr, rr],
        }
    }

    /// Steps from the first lifted position to touchdown
    pub fn swing_steps(&self) -> i32 {
        self.steps_in_gait - self.tl_div_factor
    }

    /// Check an edited table before it is used
    ///
    /// Checks the ranges of every field and then walks the gait in simulation:
    /// every leg has to touch down once per cycle, travel exactly one stride while
    /// on the ground, at least three feet have to be down at all times and the
    /// robot has to come to a stop. The original tables are hand tuned,
    /// the simulation is the safety net for edited ones.
    pub fn validate(&self) -> Result<(), String> {
        self.check_ranges()?;
        self.simulate_walking()?;
        self.simulate_stop()
    }

    fn check_ranges(&self) -> Result<(), String> {
        let steps = self.steps_in_gait;
        if !(2..=MAX_STEPS_IN_GAIT).contains(&steps) {
            return Err(format!(
                "steps_in_gait must be 2 to {MAX_STEPS_IN_GAIT}, got {steps}"
            ));
        }
        if !SUPPORTED_LIFTED_POSITIONS.contains(&self.nr_lifted_positions) {
            return Err(format!(
                "nr_lifted_positions must be 1, 2, 3 or 5, got {}",
                self.nr_lifted_positions
            ));
        }
        if !(1..steps).contains(&self.front_down_position) {
            return Err(format!(
                "front_down_position must be at least 1 and less than steps_in_gait ({steps}), got {}",
                self.front_down_position
            ));
        }
        if !(1..=MAX_LIFT_DIV_FACTOR).contains(&self.lift_div_factor) {
            return Err(format!(
                "lift_div_factor must be 1 to {MAX_LIFT_DIV_FACTOR}, got {}",
                self.lift_div_factor
            ));
        }
        if !(1..steps).contains(&self.tl_div_factor) {
            return Err(format!(
                "tl_div_factor must be at least 1 and less than steps_in_gait ({steps}), got {}",
                self.tl_div_factor
            ));
        }
        if !(0..=MAX_HALF_LIFT_HEIGHT).contains(&self.half_lift_height) {
            return Err(format!(
                "half_lift_height must be 0 to {MAX_HALF_LIFT_HEIGHT}, got {}",
                self.half_lift_height
            ));
        }
        for (leg, number) in self.leg_numbers.iter().enumerate() {
            if !(1..=steps).contains(number) {
                return Err(format!(
                    "{} leg number must be 1 to steps_in_gait ({steps}), got {number}",
                    LEG_NAMES[leg]
                ));
            }
        }
        Ok(())
    }

    /// Run `Gait()` for a few cycles while walking straight and check how each leg moves
    fn simulate_walking(&self) -> Result<(), String> {
        const STRIDE: f32 = 0.04;
        const CYCLES: usize = 4;
        let travel = Travel {
            forward: STRIDE,
            left: 0.0,
            rotation: 0.0,
        };
        let limits = HomeLimits::from_config(&GaitConfig::default());
        let steps = self.steps_in_gait as usize;
        let mut offsets = [GaitOffset::default(); 6];
        let mut keyframes = vec![offsets];
        let mut gait_step = 1;
        for _ in 0..steps * CYCLES {
            for (leg, offset) in offsets.iter_mut().enumerate() {
                *offset = gait(
                    self,
                    gait_step,
                    self.leg_numbers[leg],
                    *offset,
                    true,
                    &travel,
                    0.03,
                    &limits,
                );
            }
            keyframes.push(offsets);
            gait_step = gait_step % self.steps_in_gait + 1;
        }
        let down = |keyframe: usize, leg: usize| keyframes[keyframe][leg].down >= 0.0;
        // the first cycle starts from neutral, skip it
        let first = steps;
        for keyframe in first + 1..keyframes.len() {
            let planted = (0..6)
                .filter(|leg| down(keyframe - 1, *leg) && down(keyframe, *leg))
                .count();
            if planted < 3 {
                return Err(format!(
                    "only {planted} feet stay on the ground during gait step {}",
                    (keyframe - 1) % steps + 1
                ));
            }
        }
        for (leg, name) in LEG_NAMES.iter().enumerate() {
            let touchdowns: Vec<usize> = (first + 1..keyframes.len())
                .filter(|keyframe| !down(keyframe - 1, leg) && down(*keyframe, leg))
                .collect();
            for cycle in 1..CYCLES {
                let window = cycle * steps + 1..=(cycle + 1) * steps;
                let count = touchdowns.iter().filter(|t| window.contains(t)).count();
                if count != 1 {
                    return Err(format!(
                        "{name} leg touches down {count} times per cycle instead of once"
                    ));
                }
            }
            for keyframe in first + 1..keyframes.len() {
                if down(keyframe - 1, leg) && down(keyframe, leg) {
                    let moved =
                        keyframes[keyframe][leg].forward - keyframes[keyframe - 1][leg].forward;
                    let expected = -STRIDE / self.tl_div_factor as f32;
                    if (moved - expected).abs() > 1e-5 {
                        return Err(format!("{name} leg slips while on the ground"));
                    }
                }
            }
            // A foot coming down or lifting off while moving with the body, like on
            // Phoenix's Tripod 6, is already or still pushing the body.
            let body_step = -STRIDE / self.tl_div_factor as f32;
            let with_body = |keyframe: usize| {
                let moved = keyframes[keyframe][leg].forward - keyframes[keyframe - 1][leg].forward;
                (moved - body_step).abs() < 1e-5
            };
            for touchdown in &touchdowns {
                let touchdown = *touchdown;
                let Some(lift_off) =
                    (touchdown + 1..keyframes.len()).find(|keyframe| !down(*keyframe, leg))
                else {
                    continue;
                };
                let start = if with_body(touchdown) {
                    touchdown - 1
                } else {
                    touchdown
                };
                let end = if with_body(lift_off) {
                    lift_off
                } else {
                    lift_off - 1
                };
                let travelled = keyframes[start][leg].forward - keyframes[end][leg].forward;
                if (travelled - STRIDE).abs() > STRIDE * 0.01 {
                    return Err(format!(
                        "{name} leg covers {:.0}% of its stride while on the ground instead of 100%",
                        travelled / STRIDE * 100.0
                    ));
                }
            }
        }
        Ok(())
    }

    /// Walk on the engine with this table, then check that it comes to a stop
    fn simulate_stop(&self) -> Result<(), String> {
        const DT: f32 = 0.02;
        let neutral = relaxed_stance();
        let step_time = Duration::from_millis(400);
        let mut engine = PhoenixGaitEngine::new(GaitType::PhoenixTripod8);
        engine.start(neutral);
        engine.table = *self;
        let step_seconds =
            (step_time.as_secs_f32() / self.swing_steps() as f32).max(MIN_STEP_SECONDS);
        let cycle_ticks = (step_seconds * self.steps_in_gait as f32 / DT).ceil() as usize;
        let walk = MoveCommand::with_optional_fields(
            Vector2::new(0.02, 0.01),
            10.0_f32.to_radians(),
            step_time,
            0.03,
            false,
        );
        for _ in 0..cycle_ticks * 3 {
            engine.tick(DT, neutral, &walk);
        }
        for _ in 0..cycle_ticks * 4 {
            engine.tick(DT, neutral, &MoveCommand::default());
            if !engine.is_active() {
                return Ok(());
            }
        }
        Err("the robot doesn't come to a stop".to_owned())
    }
}

/// Tables of all Phoenix style gaits, the original Phoenix ones by default
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(default)]
pub struct PhoenixGaitTables {
    pub phoenix_tripod8: PhoenixGaitTable,
    pub phoenix_tripod6: PhoenixGaitTable,
    pub phoenix_tripple12: PhoenixGaitTable,
    pub phoenix_tripple16: PhoenixGaitTable,
    pub phoenix_ripple12: PhoenixGaitTable,
    pub phoenix_wave24: PhoenixGaitTable,
}

impl Default for PhoenixGaitTables {
    fn default() -> Self {
        let table = |gait| phoenix_table(gait).expect("Phoenix style gait");
        Self {
            phoenix_tripod8: table(GaitType::PhoenixTripod8),
            phoenix_tripod6: table(GaitType::PhoenixTripod6),
            phoenix_tripple12: table(GaitType::PhoenixTripple12),
            phoenix_tripple16: table(GaitType::PhoenixTripple16),
            phoenix_ripple12: table(GaitType::PhoenixRipple12),
            phoenix_wave24: table(GaitType::PhoenixWave24),
        }
    }
}

impl PhoenixGaitTables {
    /// `None` for gaits that don't run on the Phoenix style engine
    pub fn get(&self, gait: GaitType) -> Option<&PhoenixGaitTable> {
        let table = match gait {
            GaitType::PhoenixTripod8 => &self.phoenix_tripod8,
            GaitType::PhoenixTripod6 => &self.phoenix_tripod6,
            GaitType::PhoenixTripple12 => &self.phoenix_tripple12,
            GaitType::PhoenixTripple16 => &self.phoenix_tripple16,
            GaitType::PhoenixRipple12 => &self.phoenix_ripple12,
            GaitType::PhoenixWave24 => &self.phoenix_wave24,
            _ => return None,
        };
        Some(table)
    }

    fn get_mut(&mut self, gait: GaitType) -> Option<&mut PhoenixGaitTable> {
        let table = match gait {
            GaitType::PhoenixTripod8 => &mut self.phoenix_tripod8,
            GaitType::PhoenixTripod6 => &mut self.phoenix_tripod6,
            GaitType::PhoenixTripple12 => &mut self.phoenix_tripple12,
            GaitType::PhoenixTripple16 => &mut self.phoenix_tripple16,
            GaitType::PhoenixRipple12 => &mut self.phoenix_ripple12,
            GaitType::PhoenixWave24 => &mut self.phoenix_wave24,
            _ => return None,
        };
        Some(table)
    }

    /// Replace the table of `gait` if it passes [`PhoenixGaitTable::validate`]
    ///
    /// The error names the gait and what is wrong with the table.
    /// The robot keeps walking with the old table until it stops.
    pub fn set(&mut self, gait: GaitType, table: PhoenixGaitTable) -> Result<(), String> {
        Self::check(gait, &table)?;
        if let Some(current) = self.get_mut(gait) {
            *current = table;
        }
        Ok(())
    }

    /// Whether [`PhoenixGaitTables::set`] would accept `table` for `gait`
    pub fn check(gait: GaitType, table: &PhoenixGaitTable) -> Result<(), String> {
        if phoenix_table(gait).is_none() {
            return Err(format!(
                "{} is not a Phoenix style gait and has no gait table",
                gait.display_name()
            ));
        }
        table
            .validate()
            .map_err(|error| format!("Rejected {} gait table: {error}", gait.display_name()))
    }

    /// Every table by gait
    pub fn to_map(&self) -> BTreeMap<GaitType, PhoenixGaitTable> {
        GaitType::ALL
            .iter()
            .filter_map(|gait| self.get(*gait).map(|table| (*gait, *table)))
            .collect()
    }
}

/// Phoenix gait table for a gait type, `None` for gaits that don't run on this engine
pub fn phoenix_table(gait: GaitType) -> Option<PhoenixGaitTable> {
    use PhoenixGaitTable as T;
    // Values copied from the APG[] table in Phoenix_Code.h
    let table = match gait {
        GaitType::PhoenixRipple12 => T::phoenix(70, 12, 3, 2, 2, 8, 3, [7, 11, 3, 1, 5, 9]),
        GaitType::PhoenixTripod8 => T::phoenix(70, 8, 3, 2, 2, 4, 3, [1, 5, 1, 5, 1, 5]),
        GaitType::PhoenixTripple12 => T::phoenix(50, 12, 3, 2, 2, 8, 3, [5, 10, 3, 11, 4, 9]),
        GaitType::PhoenixTripple16 => T::phoenix(50, 16, 5, 3, 4, 10, 1, [6, 13, 4, 14, 5, 12]),
        GaitType::PhoenixWave24 => T::phoenix(70, 24, 3, 2, 2, 20, 3, [13, 17, 21, 1, 5, 9]),
        GaitType::PhoenixTripod6 => T::phoenix(50, 6, 2, 1, 2, 4, 1, [1, 4, 1, 4, 1, 4]),
        _ => return None,
    };
    Some(table)
}

/// Phoenix `GaitPosX/Y/Z` and `GaitRotY` for one leg, in Hopper's frame
#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct GaitOffset {
    /// Phoenix `GaitPosZ`
    forward: f32,
    /// Phoenix `GaitPosX`
    left: f32,
    /// Phoenix `GaitPosY`. Negative is lifted, like in Phoenix.
    down: f32,
    /// Phoenix `GaitRotY`, radians
    rotation: f32,
}

/// Phoenix `cGPlimit`: gait offsets below these count as home
#[derive(Debug, Clone, Copy, PartialEq)]
struct HomeLimits {
    position: f32,
    /// Radians. Phoenix keeps rotation in degrees and uses the same limit.
    rotation: f32,
}

impl HomeLimits {
    fn from_config(config: &GaitConfig) -> Self {
        Self {
            position: config.phoenix_home_position_limit(),
            rotation: config.phoenix_home_rotation_limit(),
        }
    }

    fn is_away(&self, offset: &GaitOffset) -> bool {
        offset.forward.abs() > self.position
            || offset.left.abs() > self.position
            || offset.rotation.abs() > self.rotation
    }
}

/// Phoenix `TravelLength`, full stride per stance
#[derive(Debug, Clone, Copy, Default)]
struct Travel {
    forward: f32,
    left: f32,
    rotation: f32,
}

/// Phoenix `TotalTrans` and `Total*Bal1`
#[derive(Debug, Clone, Copy, PartialEq)]
struct Balance {
    translation: Vector3<f32>,
    roll: f32,
    pitch: f32,
    yaw: f32,
}

impl Default for Balance {
    fn default() -> Self {
        Self {
            translation: Vector3::zeros(),
            roll: 0.0,
            pitch: 0.0,
            yaw: 0.0,
        }
    }
}

pub struct PhoenixGaitEngine {
    gait: GaitType,
    config: GaitConfig,
    active: bool,
    /// Phoenix `GaitStep`, 1 to `StepsInGait`
    gait_step: i32,
    offsets: [GaitOffset; 6],
    /// Offsets of the keyframe the legs are moving from
    previous_offsets: [GaitOffset; 6],
    /// Phoenix `fWalking`
    walking: bool,
    /// Phoenix `bExtraCycle`
    extra_cycle: i32,
    keyframe_from: LegPositions,
    keyframe_to: LegPositions,
    step_elapsed: f32,
    /// Extra time of the current gait step, Phoenix `BALANCE_DELAY`
    ///
    /// Set with each keyframe so a change never moves a foot mid step
    step_delay: f32,
    /// Latched when walking starts
    home_limits: HomeLimits,
    /// Gait table, latched when walking starts
    table: PhoenixGaitTable,
    output: LegPositions,
}

impl PhoenixGaitEngine {
    pub fn new(gait: GaitType) -> Self {
        let origin = LegPositions::from_legs([&Point3::origin(); 6]);
        Self {
            gait,
            config: GaitConfig::default(),
            active: false,
            gait_step: 1,
            offsets: [GaitOffset::default(); 6],
            previous_offsets: [GaitOffset::default(); 6],
            walking: false,
            extra_cycle: 0,
            keyframe_from: origin,
            keyframe_to: origin,
            step_elapsed: 0.0,
            step_delay: 0.0,
            home_limits: HomeLimits::from_config(&GaitConfig::default()),
            table: phoenix_table(gait).unwrap_or(PhoenixGaitTables::default().phoenix_tripod8),
            output: origin,
        }
    }

    pub fn gait(&self) -> GaitType {
        self.gait
    }

    /// Switch gait. Only takes effect while stopped.
    pub fn request_gait(&mut self, gait: GaitType) {
        if !self.active {
            self.gait = gait;
            self.gait_step = 1;
        }
    }

    pub fn is_active(&self) -> bool {
        self.active
    }

    /// Uses the balance and `phoenix_` settings. Swing settings only apply to the phase based gaits.
    ///
    /// Balance settings take effect with the next keyframe, home limits when walking starts.
    pub fn set_config(&mut self, config: GaitConfig) {
        self.config = config;
    }

    pub fn positions(&self) -> LegPositions {
        self.output
    }

    /// Legs in the air or on their way up or down, in leg order:
    /// left front, right front, left middle, right middle, left rear, right rear
    pub fn lifted_legs(&self) -> [bool; 6] {
        let mut lifted = [false; 6];
        for (leg, lifted) in lifted.iter_mut().enumerate() {
            *lifted = self.active
                && (self.offsets[leg].down < 0.0 || self.previous_offsets[leg].down < 0.0);
        }
        lifted
    }

    /// Start walking from `pose`
    ///
    /// Like Phoenix this assumes the legs are about at neutral.
    /// The first keyframe is reached over one gait step.
    pub fn start(&mut self, pose: &LegPositions) {
        let Some(default_table) = phoenix_table(self.gait) else {
            return;
        };
        self.table = match self.config.phoenix_gait_tables.get(self.gait) {
            Some(table) if *table != default_table => match table.validate() {
                Ok(()) => *table,
                Err(error) => {
                    // tables are checked when they are set, this is only a safety net
                    warn!(gait = ?self.gait, %error, "Invalid gait table, using the Phoenix one");
                    default_table
                }
            },
            _ => default_table,
        };
        self.active = true;
        self.gait_step = 1;
        self.offsets = [GaitOffset::default(); 6];
        self.previous_offsets = [GaitOffset::default(); 6];
        self.walking = false;
        self.extra_cycle = 0;
        self.step_delay = 0.0;
        self.home_limits = HomeLimits::from_config(&self.config);
        self.keyframe_from = *pose;
        self.keyframe_to = *pose;
        // compute the first keyframe on the first tick
        self.step_elapsed = f32::INFINITY;
        self.output = *pose;
    }

    pub fn tick(&mut self, dt: f32, neutral: &LegPositions, command: &MoveCommand) -> LegPositions {
        if phoenix_table(self.gait).is_none() {
            self.active = false;
            return self.output;
        }
        let table = self.table;
        if !self.active {
            return self.output;
        }
        let swing_time = command.step_time().as_secs_f32();
        let base_step_time = (swing_time / table.swing_steps() as f32).max(MIN_STEP_SECONDS);

        if self.step_elapsed.is_infinite() {
            // first tick after start
            self.step_elapsed = 0.0;
            self.keyframe_to = self.next_keyframe(&table, neutral, command);
        } else {
            self.step_elapsed += dt.clamp(0.0, MAX_TICK_SECONDS);
            while self.step_elapsed >= base_step_time + self.step_delay && self.active {
                self.step_elapsed -= base_step_time + self.step_delay;
                self.keyframe_from = self.keyframe_to;
                let feet_down = self.offsets.iter().all(|offset| offset.down >= 0.0);
                if !self.walking && !command.should_move() && feet_down {
                    // Reached the last keyframe of the stop.
                    // Phoenix keeps running GaitSeq while not walking, which also puts down
                    // a foot that was still in the air when fWalking turned off.
                    // Here the engine runs until that has happened and then stops.
                    self.active = false;
                    self.step_elapsed = 0.0;
                    break;
                }
                self.keyframe_to = self.next_keyframe(&table, neutral, command);
            }
        }

        let progress = (self.step_elapsed / (base_step_time + self.step_delay)).clamp(0.0, 1.0);
        let from = self.keyframe_from.as_legs();
        let to = self.keyframe_to.as_legs();
        let interpolated: Vec<Point3<f32>> = from
            .iter()
            .zip(to)
            .map(|(from, to)| Point3::from(from.coords.lerp(&to.coords, progress)))
            .collect();
        self.output = LegPositions::from_legs([
            &interpolated[0],
            &interpolated[1],
            &interpolated[2],
            &interpolated[3],
            &interpolated[4],
            &interpolated[5],
        ]);
        self.output
    }

    /// One Phoenix main loop iteration: `GaitSeq`, balance, foot positions and the `fWalking` check
    fn next_keyframe(
        &mut self,
        table: &PhoenixGaitTable,
        neutral: &LegPositions,
        command: &MoveCommand,
    ) -> LegPositions {
        // GaitSeq
        let travel_request = self.walking || command.should_move();
        let travel = if command.should_move() {
            Travel {
                forward: command.direction().x * 2.0,
                left: command.direction().y * 2.0,
                rotation: command.rotation(),
            }
        } else {
            Travel::default()
        };
        let lift_height = command.step_height();
        self.previous_offsets = self.offsets;
        for leg in 0..6 {
            self.offsets[leg] = gait(
                table,
                self.gait_step,
                table.leg_numbers[leg],
                self.offsets[leg],
                travel_request,
                &travel,
                lift_height,
                &self.home_limits,
            );
        }
        self.gait_step += 1;
        if self.gait_step > table.steps_in_gait {
            self.gait_step = 1;
        }

        let keyframe = self.compose(neutral);
        self.step_delay = if self.config.balance && self.config.phoenix_balance_delay {
            BALANCE_DELAY_SECONDS
        } else {
            0.0
        };

        // fWalking and bExtraCycle
        let away_from_home = self
            .offsets
            .iter()
            .any(|offset| self.home_limits.is_away(offset));
        if away_from_home {
            self.extra_cycle = table.nr_lifted_positions + 1;
            self.walking = true;
        } else if self.extra_cycle > 0 {
            self.extra_cycle -= 1;
            self.walking = self.extra_cycle > 0;
        }

        keyframe
    }

    /// Foot positions from neutral, gait offsets and balance
    fn compose(&self, neutral: &LegPositions) -> LegPositions {
        let neutral = neutral.as_legs();
        let feet: Vec<Point3<f32>> = neutral
            .iter()
            .zip(self.offsets.iter())
            .map(|(neutral, offset)| {
                Point3::new(
                    neutral.x + offset.forward,
                    neutral.y + offset.left,
                    neutral.z - offset.down,
                )
            })
            .collect();
        let balance = if self.config.balance {
            balance_body(&feet, &neutral, self.config.phoenix_balance_center_height())
        } else {
            Balance::default()
        };
        let strength = self.config.balance_strength();
        let positions: Vec<Point3<f32>> = feet
            .iter()
            .zip(self.offsets.iter())
            .zip(neutral.iter())
            .map(|((foot, offset), neutral)| {
                let rotation = Rotation3::from_euler_angles(
                    balance.roll * strength,
                    balance.pitch * strength,
                    balance.yaw * strength + offset.rotation,
                );
                let mut position = rotation * (foot - balance.translation * strength);
                // keep feet within reach
                let reach = position.xy() - neutral.xy();
                if reach.norm() > MAX_FOOT_EXCURSION {
                    let limited = neutral.xy() + reach.normalize() * MAX_FOOT_EXCURSION;
                    position.x = limited.x;
                    position.y = limited.y;
                }
                position
            })
            .collect();
        LegPositions::from_legs([
            &positions[0],
            &positions[1],
            &positions[2],
            &positions[3],
            &positions[4],
            &positions[5],
        ])
    }
}

/// Phoenix `Gait(leg)`: gait offset of one leg for the current step
#[allow(clippy::too_many_arguments)]
fn gait(
    table: &PhoenixGaitTable,
    gait_step: i32,
    leg_number: i32,
    current: GaitOffset,
    travel_request: bool,
    travel: &Travel,
    lift_height: f32,
    home_limits: &HomeLimits,
) -> GaitOffset {
    let steps = table.steps_in_gait;
    let leg_step = gait_step - leg_number;
    let lifted = table.nr_lifted_positions;
    let lift_div = table.lift_div_factor as f32;
    let half_lift = -3.0 * lift_height / (3.0 + table.half_lift_height as f32);
    let away_from_home = home_limits.is_away(&current);

    if (travel_request && lifted % 2 == 1 && leg_step == 0)
        || (!travel_request && leg_step == 0 && away_from_home)
    {
        // up, centered
        GaitOffset {
            forward: 0.0,
            left: 0.0,
            down: -lift_height,
            rotation: 0.0,
        }
    } else if travel_request
        && ((lifted == 2 && leg_step == 0)
            || (lifted >= 3 && (leg_step == -1 || leg_step == steps - 1)))
    {
        // optional half height rear
        GaitOffset {
            forward: -travel.forward / lift_div,
            left: -travel.left / lift_div,
            down: half_lift,
            rotation: -travel.rotation / lift_div,
        }
    } else if travel_request && lifted >= 2 && (leg_step == 1 || leg_step == -(steps - 1)) {
        // optional half height front
        GaitOffset {
            forward: travel.forward / lift_div,
            left: travel.left / lift_div,
            down: half_lift,
            rotation: travel.rotation / lift_div,
        }
    } else if travel_request && lifted == 5 && leg_step == -2 {
        // optional half height rear for 5 lifted positions
        GaitOffset {
            forward: -travel.forward / 2.0,
            left: -travel.left / 2.0,
            down: -lift_height / 2.0,
            rotation: -travel.rotation / 2.0,
        }
    } else if travel_request && lifted == 5 && (leg_step == 2 || leg_step == -(steps - 2)) {
        // optional half height front for 5 lifted positions
        GaitOffset {
            forward: travel.forward / 2.0,
            left: travel.left / 2.0,
            down: -lift_height / 2.0,
            rotation: travel.rotation / 2.0,
        }
    } else if (leg_step == table.front_down_position
        || leg_step == -(steps - table.front_down_position))
        && current.down < 0.0
    {
        // leg front down position
        GaitOffset {
            forward: travel.forward / 2.0,
            left: travel.left / 2.0,
            down: 0.0,
            rotation: travel.rotation / 2.0,
        }
    } else {
        // move body forward
        let tl_div = table.tl_div_factor as f32;
        GaitOffset {
            forward: current.forward - travel.forward / tl_div,
            left: current.left - travel.left / tl_div,
            down: 0.0,
            rotation: current.rotation - travel.rotation / tl_div,
        }
    }
}

/// Phoenix `BalCalcOneLeg` for every leg followed by `BalanceBody`
///
/// The body follows the average of all six feet, lifted ones included:
/// it shifts by their average offset and rotates to cancel their average angle
/// around a center `center_height` above the ground. Phoenix uses 150 mm.
fn balance_body(feet: &[Point3<f32>], neutral: &[&Point3<f32>; 6], center_height: f32) -> Balance {
    let count = feet.len() as f32;
    let mut translation = Vector3::zeros();
    let mut roll = 0.0;
    let mut pitch = 0.0;
    let mut yaw = 0.0;
    for (foot, neutral) in feet.iter().zip(neutral.iter()) {
        let lift = foot.z - neutral.z;
        // Phoenix TotalTrans. Its Y (down) total moves feet down by the average lift.
        translation += Vector3::new(foot.x - neutral.x, foot.y - neutral.y, lift);
        // angles around a center `center_height` above the foot's ground level
        let height = lift - center_height;
        let neutral_height = -center_height;
        yaw += wrap_angle(foot.y.atan2(foot.x) - neutral.y.atan2(neutral.x));
        roll += wrap_angle(height.atan2(foot.y) - neutral_height.atan2(neutral.y));
        pitch += wrap_angle(foot.x.atan2(height) - neutral.x.atan2(neutral_height));
    }
    Balance {
        translation: translation / count,
        roll: -roll / count,
        pitch: -pitch / count,
        yaw: -yaw / count,
    }
}

fn wrap_angle(angle: f32) -> f32 {
    let wrapped = (angle + PI).rem_euclid(2.0 * PI) - PI;
    if wrapped <= -PI {
        wrapped + 2.0 * PI
    } else {
        wrapped
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motion_controller::gait::{convex_hull, polygon_margin, GaitEngine};
    use crate::motion_controller::stance::relaxed_stance;
    use approx::assert_relative_eq;
    use nalgebra::{distance, Vector2};
    use std::time::Duration;

    const DT: f32 = 0.02;
    const STEP_TIME: Duration = Duration::from_millis(400);
    const LIFTED: f32 = 0.002;

    fn walk_command(x: f32, y: f32, rotation_deg: f32) -> MoveCommand {
        MoveCommand::with_optional_fields(
            Vector2::new(x, y),
            rotation_deg.to_radians(),
            STEP_TIME,
            0.03,
            false,
        )
    }

    fn phoenix_gaits() -> impl Iterator<Item = GaitType> {
        GaitType::ALL
            .into_iter()
            .filter(|gait| phoenix_table(*gait).is_some())
    }

    fn step_seconds(gait: GaitType) -> f32 {
        STEP_TIME.as_secs_f32() / phoenix_table(gait).unwrap().swing_steps() as f32
    }

    fn cycle_ticks(gait: GaitType) -> usize {
        let table = phoenix_table(gait).unwrap();
        (step_seconds(gait) * table.steps_in_gait as f32 / DT).ceil() as usize
    }

    fn engine(gait: GaitType, balance: bool) -> PhoenixGaitEngine {
        let mut engine = PhoenixGaitEngine::new(gait);
        engine.set_config(GaitConfig {
            balance,
            ..Default::default()
        });
        engine
    }

    fn lifted_legs(pose: &LegPositions, neutral: &LegPositions) -> Vec<bool> {
        pose.as_legs()
            .iter()
            .zip(neutral.as_legs())
            .map(|(foot, neutral)| foot.z > neutral.z + LIFTED)
            .collect()
    }

    #[test]
    fn tables_match_phoenix() {
        let ripple = phoenix_table(GaitType::PhoenixRipple12).unwrap();
        // Phoenix order RR 7, RM 11, RF 3, LR 1, LM 5, LF 9
        assert_eq!(ripple.leg_numbers, [9, 3, 5, 11, 1, 7]);
        assert_eq!(ripple.swing_steps(), 4);
        for gait in phoenix_gaits() {
            let table = phoenix_table(gait).unwrap();
            assert!(table
                .leg_numbers
                .iter()
                .all(|leg| (1..=table.steps_in_gait).contains(leg)));
        }
        assert!(phoenix_table(GaitType::Ripple).is_none());
    }

    #[test]
    fn expected_number_of_legs_in_the_air() {
        let neutral = relaxed_stance();
        let expected = [
            (GaitType::PhoenixTripod8, 3),
            (GaitType::PhoenixTripod6, 3),
            (GaitType::PhoenixTripple12, 3),
            (GaitType::PhoenixTripple16, 3),
            (GaitType::PhoenixRipple12, 2),
            (GaitType::PhoenixWave24, 1),
        ];
        for (gait, max_lifted) in expected {
            let mut engine = engine(gait, false);
            engine.start(neutral);
            let mut seen_max = 0;
            for _ in 0..cycle_ticks(gait) * 4 {
                let pose = engine.tick(DT, neutral, &walk_command(0.025, 0.0, 0.0));
                let lifted = lifted_legs(&pose, neutral).iter().filter(|l| **l).count();
                seen_max = seen_max.max(lifted);
            }
            assert_eq!(seen_max, max_lifted, "{gait:?}");
        }
    }

    #[test]
    fn walks_at_expected_speed() {
        let neutral = relaxed_stance();
        let half_stride = 0.025;
        for gait in phoenix_gaits() {
            let table = phoenix_table(gait).unwrap();
            // a grounded foot moves TravelLength / TLDivFactor per step
            let expected_speed =
                2.0 * half_stride / table.tl_div_factor as f32 / step_seconds(gait);
            let mut engine = engine(gait, false);
            engine.start(neutral);
            let command = walk_command(half_stride, 0.0, 0.0);
            for _ in 0..cycle_ticks(gait) * 3 {
                engine.tick(DT, neutral, &command);
            }
            // find a foot that stays on the ground over one tick
            let mut measured = None;
            for _ in 0..cycle_ticks(gait) {
                let before = engine.positions();
                let after = engine.tick(DT, neutral, &command);
                let lifted_before = lifted_legs(&before, neutral);
                let lifted_after = lifted_legs(&after, neutral);
                for leg in 0..6 {
                    let moved = before.as_legs()[leg].x - after.as_legs()[leg].x;
                    if !lifted_before[leg] && !lifted_after[leg] && moved > 0.0 {
                        measured = Some(moved / DT);
                    }
                }
                if measured.is_some() {
                    break;
                }
            }
            assert_relative_eq!(measured.unwrap(), expected_speed, max_relative = 0.02);
        }
    }

    #[test]
    fn grounded_feet_dont_slip_walking_straight() {
        let neutral = relaxed_stance();
        {
            for gait in phoenix_gaits() {
                let mut engine = engine(gait, false);
                engine.start(neutral);
                let command = walk_command(0.02, 0.01, 0.0);
                let mut previous = engine.tick(DT, neutral, &command);
                for _ in 0..cycle_ticks(gait) * 4 {
                    let pose = engine.tick(DT, neutral, &command);
                    let grounded_before = lifted_legs(&previous, neutral);
                    let grounded_now = lifted_legs(&pose, neutral);
                    for a in 0..6 {
                        for b in (a + 1)..6 {
                            let all_down = !grounded_before[a]
                                && !grounded_before[b]
                                && !grounded_now[a]
                                && !grounded_now[b];
                            // touchdown happens over a step, skip feet on their way down
                            let settled = (pose.as_legs()[a].z - neutral.as_legs()[a].z).abs()
                                < 1e-4
                                && (pose.as_legs()[b].z - neutral.as_legs()[b].z).abs() < 1e-4
                                && (previous.as_legs()[a].z - neutral.as_legs()[a].z).abs() < 1e-4
                                && (previous.as_legs()[b].z - neutral.as_legs()[b].z).abs() < 1e-4;
                            if all_down && settled {
                                assert_relative_eq!(
                                    distance(&pose.as_legs()[a].xy(), &pose.as_legs()[b].xy()),
                                    distance(
                                        &previous.as_legs()[a].xy(),
                                        &previous.as_legs()[b].xy()
                                    ),
                                    epsilon = 1e-5
                                );
                            }
                        }
                    }
                    previous = pose;
                }
            }
        }
    }

    #[test]
    fn stops_back_in_neutral() {
        let neutral = relaxed_stance();
        for balance in [false, true] {
            for gait in phoenix_gaits() {
                let mut engine = engine(gait, balance);
                engine.start(neutral);
                for _ in 0..cycle_ticks(gait) * 3 {
                    engine.tick(DT, neutral, &walk_command(0.02, 0.01, 10.0));
                }
                assert!(engine.is_active());
                let mut ticks = 0;
                while engine.is_active() {
                    engine.tick(DT, neutral, &MoveCommand::default());
                    ticks += 1;
                    assert!(ticks < cycle_ticks(gait) * 6, "{gait:?} never stopped");
                }
                for (foot, neutral_foot) in
                    engine.positions().as_legs().iter().zip(neutral.as_legs())
                {
                    // Phoenix stops once every leg is within cGPlimit of home
                    assert!(
                        distance(*foot, neutral_foot) < 0.004,
                        "{gait:?} balance {balance} stopped {} from neutral",
                        distance(*foot, neutral_foot)
                    );
                }
            }
        }
    }

    #[test]
    fn balance_moves_body_while_walking() {
        let neutral = relaxed_stance();
        let command = walk_command(0.025, 0.0, 0.0);
        for gait in phoenix_gaits() {
            let mut plain = engine(gait, false);
            let mut balanced = engine(gait, true);
            plain.start(neutral);
            balanced.start(neutral);
            let mut max_difference: f32 = 0.0;
            for _ in 0..cycle_ticks(gait) * 3 {
                let a = plain.tick(DT, neutral, &command);
                let b = balanced.tick(DT, neutral, &command);
                for (a, b) in a.as_legs().iter().zip(b.as_legs()) {
                    max_difference = max_difference.max(distance(*a, b));
                }
            }
            assert!(max_difference > 0.001, "{gait:?} balance did nothing");
        }
    }

    #[test]
    fn balance_is_zero_at_neutral() {
        let neutral = relaxed_stance();
        let feet: Vec<Point3<f32>> = neutral.as_legs().iter().map(|foot| **foot).collect();
        let balance = balance_body(&feet, &neutral.as_legs(), 0.15);
        assert_relative_eq!(balance.translation, Vector3::zeros(), epsilon = 1e-6);
        assert_relative_eq!(balance.roll, 0.0, epsilon = 1e-6);
        assert_relative_eq!(balance.pitch, 0.0, epsilon = 1e-6);
        assert_relative_eq!(balance.yaw, 0.0, epsilon = 1e-6);
    }

    #[test]
    fn wrap_angle_stays_in_range() {
        assert_relative_eq!(wrap_angle(3.0 * PI / 2.0), -PI / 2.0, epsilon = 1e-5);
        assert_relative_eq!(wrap_angle(-3.0 * PI / 2.0), PI / 2.0, epsilon = 1e-5);
        assert_relative_eq!(wrap_angle(0.1), 0.1, epsilon = 1e-6);
    }

    #[test]
    fn phoenix_defaults_match_old_constants() {
        let config = GaitConfig::default();
        assert_relative_eq!(config.phoenix_balance_center_height(), 0.15);
        assert_relative_eq!(config.phoenix_home_position_limit(), 0.002);
        assert_relative_eq!(config.phoenix_home_rotation_limit(), 2.0 * PI / 180.0);
        assert!(!config.phoenix_balance_delay);
    }

    #[test]
    fn phoenix_settings_are_clamped() {
        let high = GaitConfig {
            phoenix_balance_center_height_m: 1.0,
            phoenix_home_position_limit_m: 1.0,
            phoenix_home_rotation_limit_deg: 90.0,
            ..Default::default()
        };
        assert_relative_eq!(high.phoenix_balance_center_height(), 0.3);
        assert_relative_eq!(high.phoenix_home_position_limit(), 0.005);
        assert_relative_eq!(high.phoenix_home_rotation_limit(), 5.0_f32.to_radians());
        let low = GaitConfig {
            phoenix_balance_center_height_m: -1.0,
            phoenix_home_position_limit_m: 0.0,
            phoenix_home_rotation_limit_deg: 0.0,
            ..Default::default()
        };
        assert_relative_eq!(low.phoenix_balance_center_height(), 0.05);
        assert_relative_eq!(low.phoenix_home_position_limit(), 0.001);
        assert_relative_eq!(low.phoenix_home_rotation_limit(), 1.0_f32.to_radians());
        let not_finite = GaitConfig {
            phoenix_balance_center_height_m: f32::NAN,
            phoenix_home_position_limit_m: f32::INFINITY,
            phoenix_home_rotation_limit_deg: f32::NAN,
            ..Default::default()
        };
        assert_relative_eq!(not_finite.phoenix_balance_center_height(), 0.15);
        assert_relative_eq!(not_finite.phoenix_home_position_limit(), 0.002);
        assert_relative_eq!(not_finite.phoenix_home_rotation_limit(), 2.0 * PI / 180.0);
    }

    #[test]
    fn lower_balance_center_tilts_more() {
        let neutral = relaxed_stance();
        // left front foot lifted
        let mut feet: Vec<Point3<f32>> = neutral.as_legs().iter().map(|foot| **foot).collect();
        feet[0].z += 0.03;
        let high = balance_body(&feet, &neutral.as_legs(), 0.3);
        let default = balance_body(&feet, &neutral.as_legs(), 0.15);
        let low = balance_body(&feet, &neutral.as_legs(), 0.1);
        assert!(low.roll.abs() > default.roll.abs() && default.roll.abs() > high.roll.abs());
        assert!(low.pitch.abs() > default.pitch.abs() && default.pitch.abs() > high.pitch.abs());
        assert_relative_eq!(low.translation, default.translation);
    }

    #[test]
    fn balance_center_applies_right_away_without_jumps() {
        let neutral = relaxed_stance();
        let command = walk_command(0.025, 0.0, 0.0);
        for gait in phoenix_gaits() {
            let mut reference = engine(gait, true);
            let mut engine = engine(gait, true);
            engine.start(neutral);
            reference.start(neutral);
            let mut previous = engine.positions();
            let mut max_difference: f32 = 0.0;
            for tick in 0..cycle_ticks(gait) * 3 {
                if tick == cycle_ticks(gait) {
                    engine.set_config(GaitConfig {
                        balance: true,
                        phoenix_balance_center_height_m: 0.08,
                        ..Default::default()
                    });
                }
                let pose = engine.tick(DT, neutral, &command);
                let reference_pose = reference.tick(DT, neutral, &command);
                for (now, before) in pose.as_legs().iter().zip(previous.as_legs()) {
                    assert!(distance(*now, before) < 0.01, "{gait:?} jumped");
                }
                for (a, b) in pose.as_legs().iter().zip(reference_pose.as_legs()) {
                    max_difference = max_difference.max(distance(*a, b));
                }
                previous = pose;
            }
            assert!(
                max_difference > 0.0005,
                "{gait:?} center height did nothing"
            );
        }
    }

    #[test]
    fn home_limits_latch_when_walking_starts() {
        let neutral = relaxed_stance();
        let mut engine = engine(GaitType::PhoenixRipple12, false);
        engine.start(neutral);
        let wide = GaitConfig {
            phoenix_home_position_limit_m: 0.005,
            phoenix_home_rotation_limit_deg: 5.0,
            ..Default::default()
        };
        for _ in 0..cycle_ticks(GaitType::PhoenixRipple12) {
            engine.tick(DT, neutral, &walk_command(0.02, 0.0, 0.0));
        }
        engine.set_config(wide);
        engine.tick(DT, neutral, &walk_command(0.02, 0.0, 0.0));
        assert_eq!(
            engine.home_limits,
            HomeLimits::from_config(&GaitConfig::default())
        );
        while engine.is_active() {
            engine.tick(DT, neutral, &MoveCommand::default());
        }
        engine.start(neutral);
        assert_eq!(engine.home_limits, HomeLimits::from_config(&wide));
    }

    #[test]
    fn stops_within_wider_home_limits() {
        let neutral = relaxed_stance();
        for gait in phoenix_gaits() {
            let mut engine = PhoenixGaitEngine::new(gait);
            let config = GaitConfig {
                phoenix_home_position_limit_m: 0.005,
                phoenix_home_rotation_limit_deg: 5.0,
                ..Default::default()
            };
            engine.set_config(config);
            engine.start(neutral);
            for _ in 0..cycle_ticks(gait) * 3 {
                engine.tick(DT, neutral, &walk_command(0.02, 0.01, 10.0));
            }
            let mut ticks = 0;
            while engine.is_active() {
                engine.tick(DT, neutral, &MoveCommand::default());
                ticks += 1;
                assert!(ticks < cycle_ticks(gait) * 6, "{gait:?} never stopped");
            }
            let limits = HomeLimits::from_config(&config);
            for offset in engine.offsets {
                assert!(!limits.is_away(&offset), "{gait:?} stopped at {offset:?}");
                assert_relative_eq!(offset.down, 0.0);
            }
        }
    }

    /// Seconds per gait step measured from when the keyframes change
    fn measured_step_seconds(engine: &mut PhoenixGaitEngine, command: &MoveCommand) -> f32 {
        let neutral = relaxed_stance();
        let steps = phoenix_table(engine.gait()).unwrap().steps_in_gait;
        let mut seen = vec![];
        let mut last_step = engine.gait_step;
        let mut time = 0.0;
        while seen.len() < (steps * 2) as usize {
            engine.tick(DT, neutral, command);
            time += DT;
            if engine.gait_step != last_step {
                last_step = engine.gait_step;
                seen.push(time);
            }
        }
        (seen[seen.len() - 1] - seen[0]) / (seen.len() - 1) as f32
    }

    #[test]
    fn balance_delay_slows_steps_only_with_balance() {
        let neutral = relaxed_stance();
        let command = walk_command(0.02, 0.0, 0.0);
        let gait = GaitType::PhoenixRipple12;
        let base = step_seconds(gait);
        for (balance, delay, expected) in [
            (false, false, base),
            (true, false, base),
            (false, true, base),
            (true, true, base + BALANCE_DELAY_SECONDS),
        ] {
            let mut engine = PhoenixGaitEngine::new(gait);
            engine.set_config(GaitConfig {
                balance,
                phoenix_balance_delay: delay,
                ..Default::default()
            });
            engine.start(neutral);
            let measured = measured_step_seconds(&mut engine, &command);
            assert_relative_eq!(measured, expected, epsilon = DT);
        }
    }

    #[test]
    fn balance_delay_toggle_never_jumps() {
        let neutral = relaxed_stance();
        let command = walk_command(0.025, 0.0, 0.0);
        for gait in phoenix_gaits() {
            let mut engine = engine(gait, true);
            engine.start(neutral);
            let mut previous = engine.positions();
            for tick in 0..cycle_ticks(gait) * 4 {
                // toggle at odd times, mid step
                if tick % 7 == 3 {
                    let mut config = engine.config;
                    config.phoenix_balance_delay = !config.phoenix_balance_delay;
                    engine.set_config(config);
                }
                let pose = engine.tick(DT, neutral, &command);
                for (now, before) in pose.as_legs().iter().zip(previous.as_legs()) {
                    // a step never moves a foot more than the lift height
                    assert!(distance(*now, before) < 0.012, "{gait:?} jumped");
                }
                previous = pose;
            }
        }
    }

    /// Not a Phoenix gait. Like Tripod 8 with two more steps on the ground.
    fn tripod10() -> PhoenixGaitTable {
        PhoenixGaitTable::phoenix(70, 10, 3, 2, 2, 6, 3, [1, 6, 1, 6, 1, 6])
    }

    #[test]
    fn original_tables_are_valid() {
        for gait in phoenix_gaits() {
            let table = phoenix_table(gait).unwrap();
            assert_eq!(table.validate(), Ok(()), "{gait:?}");
            assert_eq!(PhoenixGaitTables::default().get(gait), Some(&table));
        }
        assert_eq!(PhoenixGaitTables::default().get(GaitType::Ripple), None);
        assert_eq!(tripod10().validate(), Ok(()));
    }

    #[test]
    fn tables_with_bad_fields_are_rejected() {
        let ripple = phoenix_table(GaitType::PhoenixRipple12).unwrap();
        let cases: [(PhoenixGaitTable, &str); 10] = [
            (
                PhoenixGaitTable {
                    steps_in_gait: 1,
                    ..ripple
                },
                "steps_in_gait",
            ),
            (
                PhoenixGaitTable {
                    steps_in_gait: 100,
                    ..ripple
                },
                "steps_in_gait",
            ),
            (
                PhoenixGaitTable {
                    nr_lifted_positions: 4,
                    ..ripple
                },
                "nr_lifted_positions",
            ),
            (
                PhoenixGaitTable {
                    front_down_position: 0,
                    ..ripple
                },
                "front_down_position",
            ),
            (
                PhoenixGaitTable {
                    lift_div_factor: 0,
                    ..ripple
                },
                "lift_div_factor",
            ),
            (
                PhoenixGaitTable {
                    tl_div_factor: 0,
                    ..ripple
                },
                "tl_div_factor",
            ),
            (
                PhoenixGaitTable {
                    tl_div_factor: 12,
                    ..ripple
                },
                "tl_div_factor",
            ),
            (
                PhoenixGaitTable {
                    half_lift_height: -3,
                    ..ripple
                },
                "half_lift_height",
            ),
            (
                PhoenixGaitTable {
                    leg_numbers: [9, 3, 5, 11, 0, 7],
                    ..ripple
                },
                "left rear leg number",
            ),
            (
                PhoenixGaitTable {
                    leg_numbers: [9, 3, 5, 11, 1, 13],
                    ..ripple
                },
                "right rear leg number",
            ),
        ];
        for (table, field) in cases {
            let error = table.validate().unwrap_err();
            assert!(error.contains(field), "{error} doesn't mention {field}");
        }
    }

    #[test]
    fn simulation_rejects_tables_that_dont_walk() {
        let ripple = phoenix_table(GaitType::PhoenixRipple12).unwrap();
        // feet push for 7 steps of stride / 8: short of a full stride
        let short = PhoenixGaitTable {
            tl_div_factor: 7,
            ..ripple
        };
        assert!(
            short.validate().unwrap_err().contains("stride"),
            "{:?}",
            short.validate()
        );
        // every leg lifts at once
        let all_up = PhoenixGaitTable {
            leg_numbers: [1; 6],
            ..ripple
        };
        assert!(all_up
            .validate()
            .unwrap_err()
            .contains("feet stay on the ground"));
        // tripod 8 with four legs up at once
        let tripod = phoenix_table(GaitType::PhoenixTripod8).unwrap();
        let four_up = PhoenixGaitTable {
            leg_numbers: [1, 5, 1, 1, 1, 5],
            ..tripod
        };
        assert!(four_up
            .validate()
            .unwrap_err()
            .contains("feet stay on the ground"));
        // the front down position is never reached so legs stay in the air
        let wave = phoenix_table(GaitType::PhoenixWave24).unwrap();
        let never_down = PhoenixGaitTable {
            front_down_position: 20,
            ..wave
        };
        assert!(never_down.validate().is_err());
    }

    #[test]
    fn setting_tables_validates_them() {
        let mut tables = PhoenixGaitTables::default();
        let ripple = phoenix_table(GaitType::PhoenixRipple12).unwrap();
        let bad = PhoenixGaitTable {
            tl_div_factor: 0,
            ..ripple
        };
        let error = tables.set(GaitType::PhoenixRipple12, bad).unwrap_err();
        assert!(error.contains("phoenix ripple 12"), "{error}");
        assert_eq!(tables, PhoenixGaitTables::default());
        let error = tables.set(GaitType::Ripple, ripple).unwrap_err();
        assert!(error.contains("not a Phoenix style gait"), "{error}");
        tables.set(GaitType::PhoenixTripod8, tripod10()).unwrap();
        assert_eq!(tables.get(GaitType::PhoenixTripod8), Some(&tripod10()));
    }

    #[test]
    fn tables_serialize_with_leg_names() {
        let tables = PhoenixGaitTables::default();
        let json = serde_json::to_value(tables).unwrap();
        // Phoenix order RR 7, RM 11, RF 3, LR 1, LM 5, LF 9
        assert_eq!(json["phoenix_ripple12"]["leg_numbers"]["left_front"], 9);
        assert_eq!(json["phoenix_ripple12"]["leg_numbers"]["right_rear"], 7);
        let parsed: PhoenixGaitTables = serde_json::from_value(json).unwrap();
        assert_eq!(parsed, tables);
        let map = serde_json::to_string(&tables.to_map()).unwrap();
        let parsed: BTreeMap<GaitType, PhoenixGaitTable> = serde_json::from_str(&map).unwrap();
        assert_eq!(parsed, tables.to_map());
        assert_eq!(parsed.len(), 6);
        // older configs without tables
        let config: GaitConfig = serde_yaml::from_str("balance: true").unwrap();
        assert_eq!(config.phoenix_gait_tables, tables);
    }

    #[test]
    fn edited_table_applies_when_walking_starts() {
        let neutral = relaxed_stance();
        let gait = GaitType::PhoenixTripod8;
        let mut engine = PhoenixGaitEngine::new(gait);
        engine.start(neutral);
        let command = walk_command(0.025, 0.0, 0.0);
        for _ in 0..cycle_ticks(gait) * 2 {
            engine.tick(DT, neutral, &command);
        }
        let mut config = GaitConfig::default();
        config.phoenix_gait_tables.set(gait, tripod10()).unwrap();
        engine.set_config(config);
        let mut previous = engine.positions();
        for _ in 0..cycle_ticks(gait) * 2 {
            let pose = engine.tick(DT, neutral, &command);
            for (now, before) in pose.as_legs().iter().zip(previous.as_legs()) {
                assert!(distance(*now, before) < 0.012, "jumped");
            }
            previous = pose;
        }
        assert_eq!(engine.table, phoenix_table(gait).unwrap());
        while engine.is_active() {
            engine.tick(DT, neutral, &MoveCommand::default());
        }
        engine.start(neutral);
        assert_eq!(engine.table, tripod10());
        // walks at the speed of the new table
        let step_seconds = STEP_TIME.as_secs_f32() / tripod10().swing_steps() as f32;
        let expected_speed = 2.0 * 0.025 / tripod10().tl_div_factor as f32 / step_seconds;
        for _ in 0..cycle_ticks(gait) * 3 {
            engine.tick(DT, neutral, &command);
        }
        let mut measured = None;
        for _ in 0..cycle_ticks(gait) * 2 {
            let before = engine.positions();
            let after = engine.tick(DT, neutral, &command);
            let lifted_before = lifted_legs(&before, neutral);
            let lifted_after = lifted_legs(&after, neutral);
            for leg in 0..6 {
                let moved = before.as_legs()[leg].x - after.as_legs()[leg].x;
                if !lifted_before[leg] && !lifted_after[leg] && moved > 0.0 {
                    measured = Some(moved / DT);
                }
            }
        }
        assert_relative_eq!(measured.unwrap(), expected_speed, max_relative = 0.02);
    }

    #[test]
    fn invalid_table_in_config_falls_back_to_phoenix() {
        let neutral = relaxed_stance();
        let gait = GaitType::PhoenixRipple12;
        let mut config = GaitConfig::default();
        // skipping PhoenixGaitTables::set
        config.phoenix_gait_tables.phoenix_ripple12.tl_div_factor = 0;
        let mut engine = PhoenixGaitEngine::new(gait);
        engine.set_config(config);
        engine.start(neutral);
        assert_eq!(engine.table, phoenix_table(gait).unwrap());
        for _ in 0..cycle_ticks(gait) * 2 {
            let pose = engine.tick(DT, neutral, &walk_command(0.02, 0.0, 0.0));
            assert!(pose
                .as_legs()
                .iter()
                .all(|foot| foot.coords.iter().all(|v| v.is_finite())));
        }
    }

    /// Largest change in distance between two feet over a stretch where both stay planted
    ///
    /// The first and last tick of each stretch are left out, that's where a foot lifts or lands.
    fn max_stance_drift(
        mut tick: impl FnMut() -> (LegPositions, [bool; 6]),
        ticks: usize,
        warmup: usize,
    ) -> f32 {
        let samples: Vec<(LegPositions, [bool; 6])> = (0..ticks).map(|_| tick()).collect();
        let mut drift: f32 = 0.0;
        for a in 0..6 {
            for b in (a + 1)..6 {
                let mut start: Option<f32> = None;
                for index in warmup.max(1)..ticks.saturating_sub(1) {
                    let planted = (index - 1..=index + 1)
                        .all(|sample| !samples[sample].1[a] && !samples[sample].1[b]);
                    let pose = &samples[index].0;
                    let current = distance(&pose.as_legs()[a].xy(), &pose.as_legs()[b].xy());
                    match (planted, start) {
                        (true, None) => start = Some(current),
                        (true, Some(first)) => drift = drift.max((current - first).abs()),
                        (false, _) => start = None,
                    }
                }
            }
        }
        drift
    }

    fn min_margin(
        mut tick: impl FnMut() -> (LegPositions, [bool; 6]),
        ticks: usize,
        warmup: usize,
    ) -> f32 {
        let mut margin = f32::INFINITY;
        for index in 0..ticks {
            let (pose, lifted) = tick();
            if index > warmup {
                let feet: Vec<Vector2<f32>> = pose
                    .as_legs()
                    .iter()
                    .zip(lifted)
                    .filter(|(_, lifted)| !lifted)
                    .map(|(foot, _)| foot.xy().coords)
                    .collect();
                margin = margin.min(polygon_margin(&convex_hull(&feet), Vector2::zeros()));
            }
        }
        margin
    }

    /// Compares the Phoenix style engine with the phase based gaits.
    /// Run with `--ignored --nocapture`.
    #[test]
    #[ignore]
    fn print_phoenix_comparison() {
        let neutral = relaxed_stance();
        let straight = walk_command(0.025, 0.0, 0.0);
        let turning = walk_command(0.02, 0.0, 12.0);
        let pairs = [
            (GaitType::PhoenixTripod8, Some(GaitType::Tripod)),
            (GaitType::PhoenixTripod6, None),
            (GaitType::PhoenixTripple12, Some(GaitType::StaggeredTripod)),
            (GaitType::PhoenixTripple16, None),
            (GaitType::PhoenixRipple12, Some(GaitType::Ripple)),
            (GaitType::PhoenixWave24, Some(GaitType::Wave)),
        ];
        println!("| gait | min margin (mm) | with balance (mm) | foot drift turning (mm) |");
        println!("|---|---|---|---|");
        for (phoenix, ours) in pairs {
            let ticks = cycle_ticks(phoenix) * 6;
            let warmup = cycle_ticks(phoenix) * 2;
            let run = |balance: bool, command: MoveCommand| {
                let mut engine = engine(phoenix, balance);
                engine.start(neutral);
                move || {
                    let pose = engine.tick(DT, neutral, &command);
                    (pose, engine.lifted_legs())
                }
            };
            println!(
                "| {} | {:.0} | {:.0} | {:.2} |",
                phoenix.display_name(),
                min_margin(run(false, straight), ticks, warmup) * 1000.0,
                min_margin(run(true, straight), ticks, warmup) * 1000.0,
                max_stance_drift(run(false, turning), ticks, warmup) * 1000.0,
            );
            if let Some(ours) = ours {
                let run = |balance: bool, command: MoveCommand| {
                    let mut engine = GaitEngine::new(ours);
                    engine.set_config(GaitConfig {
                        balance,
                        ..Default::default()
                    });
                    engine.start(neutral);
                    move || {
                        let pose = engine.tick(DT, neutral, &command);
                        (pose, engine.lifted_legs())
                    }
                };
                println!(
                    "| {} | {:.0} | {:.0} | {:.2} |",
                    ours.display_name(),
                    min_margin(run(false, straight), ticks, warmup) * 1000.0,
                    min_margin(run(true, straight), ticks, warmup) * 1000.0,
                    max_stance_drift(run(false, turning), ticks, warmup) * 1000.0,
                );
            }
        }
    }
}
