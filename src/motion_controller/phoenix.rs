//! Port of the Phoenix hexapod gait sequencer and balance mode
//!
//! Based on the original Phoenix hexapod code. Follows `GaitSeq`, `Gait`,
//! `BalCalcOneLeg` and `BalanceBody` and uses the gait tables (`APG[]`) from
//! `Phoenix_Code.h` in <https://github.com/KurtE/Arduino_Phoenix_Parts>.
//! The Phoenix software is by Jeroen Janssen (Xan), with the C and Arduino port by
//! Kurt Eckhardt (KurtE) and contributions by Kåre Halvorsen (Zenta), originally for the
//! Lynxmotion Phoenix hexapod (Phoenix software V2.0).
//!
//! Kept alongside [`super::gait::GaitEngine`] so both can be compared on the real robot.
//!
//! Phoenix computes one set of foot positions per gait step and hands them to the
//! servo controller, which moves there linearly over the step time.
//! This port does the same: it computes a keyframe per gait step and interpolates
//! linearly between keyframes every control tick.
//!
//! Differences from Phoenix, mostly to fit Hopper:
//! * Coordinates. Phoenix uses X lateral (left legs outward), Z forward and Y down.
//!   Hopper uses x forward, y left and z up.
//! * Units. Phoenix limits in millimeters and degrees are converted to meters and radians.
//! * Step time. One gait step lasts `step_time / (StepsInGait - TLDivFactor)`,
//!   so a swing takes `step_time` like in the phase based gaits.
//!   Phoenix uses `NomGaitSpeed` per step instead.
//!   `BALANCE_DELAY` (100 ms extra per step in balance mode) isn't applied so speeds stay comparable.
//! * Travel request. Phoenix starts walking when travel exceeds a dead zone of 4.
//!   Here any non zero [`MoveCommand`] starts walking. Gamepad dead zones live in the remote.
//! * Balance rotations. Phoenix sums angles from an integer `atan2` and corrects with constant
//!   offsets. Here each angle is measured relative to the foot's neutral position, which gives
//!   the same result without the wrap around bookkeeping.
//! * Safety. Feet are kept within the same reach limit as the phase based gaits.

use super::gait::{GaitConfig, GaitType, MAX_FOOT_EXCURSION};
use super::walking::MoveCommand;
use crate::ik_controller::leg_positions::LegPositions;
use nalgebra::{Point3, Rotation3, Vector3};
use std::f32::consts::PI;

/// Phoenix `cGPlimit`: gait offsets below 2 mm count as home
const GAIT_POSITION_LIMIT: f32 = 0.002;
/// Phoenix `cGPlimit` for rotation, which Phoenix keeps in degrees
const GAIT_ROTATION_LIMIT: f32 = 2.0 * PI / 180.0;
/// Phoenix lowers the center of rotation used for balance 150 mm below the body
const BALANCE_CENTER_HEIGHT: f32 = 0.15;
/// Shortest gait step
const MIN_STEP_SECONDS: f32 = 0.02;
const MAX_TICK_SECONDS: f32 = 0.05;

/// A Phoenix `PHOENIXGAIT` table entry
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PhoenixGaitTable {
    /// `NomGaitSpeed`, milliseconds per step. Only informational here.
    pub nominal_speed_ms: u16,
    pub steps_in_gait: i32,
    pub nr_lifted_positions: i32,
    pub front_down_position: i32,
    pub lift_div_factor: i32,
    pub tl_div_factor: i32,
    pub half_lift_height: i32,
    /// `GaitLegNr` in leg order: left front, right front, left middle, right middle, left rear, right rear:
    /// left front, right front, left middle, right middle, left rear, right rear
    pub leg_numbers: [i32; 6],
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
}

/// Phoenix gait table for a gait type, `None` for gaits that aren't Phoenix ports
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

    /// Uses `balance`. Swing settings only apply to the phase based gaits.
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
        if phoenix_table(self.gait).is_none() {
            return;
        }
        self.active = true;
        self.gait_step = 1;
        self.offsets = [GaitOffset::default(); 6];
        self.previous_offsets = [GaitOffset::default(); 6];
        self.walking = false;
        self.extra_cycle = 0;
        self.keyframe_from = *pose;
        self.keyframe_to = *pose;
        // compute the first keyframe on the first tick
        self.step_elapsed = f32::INFINITY;
        self.output = *pose;
    }

    pub fn tick(&mut self, dt: f32, neutral: &LegPositions, command: &MoveCommand) -> LegPositions {
        let Some(table) = phoenix_table(self.gait) else {
            self.active = false;
            return self.output;
        };
        if !self.active {
            return self.output;
        }
        let swing_time = command.step_time().as_secs_f32();
        let step_time = (swing_time / table.swing_steps() as f32).max(MIN_STEP_SECONDS);

        if self.step_elapsed.is_infinite() {
            // first tick after start
            self.step_elapsed = 0.0;
            self.keyframe_to = self.next_keyframe(&table, neutral, command);
        } else {
            self.step_elapsed += dt.clamp(0.0, MAX_TICK_SECONDS);
            while self.step_elapsed >= step_time && self.active {
                self.step_elapsed -= step_time;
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

        let progress = (self.step_elapsed / step_time).clamp(0.0, 1.0);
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
            );
        }
        self.gait_step += 1;
        if self.gait_step > table.steps_in_gait {
            self.gait_step = 1;
        }

        let keyframe = self.compose(neutral);

        // fWalking and bExtraCycle
        let away_from_home = self.offsets.iter().any(|offset| {
            offset.forward.abs() > GAIT_POSITION_LIMIT
                || offset.left.abs() > GAIT_POSITION_LIMIT
                || offset.rotation.abs() > GAIT_ROTATION_LIMIT
        });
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
            balance_body(&feet, &neutral)
        } else {
            Balance::default()
        };
        let strength = self.config.balance_strength.clamp(0.0, 1.0);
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
) -> GaitOffset {
    let steps = table.steps_in_gait;
    let leg_step = gait_step - leg_number;
    let lifted = table.nr_lifted_positions;
    let lift_div = table.lift_div_factor as f32;
    let half_lift = -3.0 * lift_height / (3.0 + table.half_lift_height as f32);
    let away_from_home = current.forward.abs() > GAIT_POSITION_LIMIT
        || current.left.abs() > GAIT_POSITION_LIMIT
        || current.rotation.abs() > GAIT_ROTATION_LIMIT;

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
/// around a center 150 mm above the ground.
fn balance_body(feet: &[Point3<f32>], neutral: &[&Point3<f32>; 6]) -> Balance {
    let count = feet.len() as f32;
    let mut translation = Vector3::zeros();
    let mut roll = 0.0;
    let mut pitch = 0.0;
    let mut yaw = 0.0;
    for (foot, neutral) in feet.iter().zip(neutral.iter()) {
        let lift = foot.z - neutral.z;
        // Phoenix TotalTrans. Its Y (down) total moves feet down by the average lift.
        translation += Vector3::new(foot.x - neutral.x, foot.y - neutral.y, lift);
        // angles around a center BALANCE_CENTER_HEIGHT above the foot's ground level
        let height = lift - BALANCE_CENTER_HEIGHT;
        let neutral_height = -BALANCE_CENTER_HEIGHT;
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
        let balance = balance_body(&feet, &neutral.as_legs());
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

    /// Compares the Phoenix port with the phase based gaits.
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
