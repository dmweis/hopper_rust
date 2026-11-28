//! Body motion measured from the feet the gait keeps on the ground
//!
//! Grounded feet don't move in the world, so between two written poses they move
//! through the body frame exactly opposite to the body. A least squares rigid fit
//! of the grounded feet from one tick to the next gives the planar body motion
//! the gait executed. That works the same for every gait engine, and it includes
//! the ramps, the balance shift and posing, unlike the raw remote command.
//!
//! It's still only what the legs were told to do. Slipping feet, servo lag and
//! compliance mean the real motion is often 20–40% off, so it's a weak prior.

use crate::ik_controller::leg_positions::LegPositions;
use nalgebra::{Rotation2, Vector2};
use serde::Serialize;

/// Fewer grounded feet than this aren't a reliable fit
const MIN_GROUNDED_FEET: usize = 3;
/// Per tick motion beyond these is a glitch, the gaits move far slower
const MAX_TICK_TRANSLATION_M: f64 = 0.02;
const MAX_TICK_ROTATION_RAD: f64 = 0.06;

/// Body pose dead reckoned from the gait, in the frame the body started in
///
/// +X forward, +Y left, counterclockwise yaw.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize)]
pub struct GaitOdometry {
    pub x_m: f64,
    pub y_m: f64,
    /// Not wrapped, so it never jumps
    pub yaw_rad: f64,
    /// The gait is stepping
    pub walking: bool,
}

impl GaitOdometry {
    /// Apply a motion given in the current body frame
    fn compose(&mut self, delta: BodyMotion) {
        let (sin, cos) = self.yaw_rad.sin_cos();
        self.x_m += cos * delta.x_m - sin * delta.y_m;
        self.y_m += sin * delta.x_m + cos * delta.y_m;
        self.yaw_rad += delta.yaw_rad;
    }
}

/// Planar body motion in the body frame at the start of the motion
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct BodyMotion {
    pub x_m: f64,
    pub y_m: f64,
    pub yaw_rad: f64,
}

#[derive(Debug, Default)]
pub struct LegOdometry {
    pose: GaitOdometry,
}

impl LegOdometry {
    pub fn pose(&self) -> GaitOdometry {
        self.pose
    }

    pub fn set_walking(&mut self, walking: bool) {
        self.pose.walking = walking;
    }

    /// Integrate the body motion between two written poses
    ///
    /// `grounded` marks the feet that were on the ground for both poses,
    /// in [`LegPositions::as_legs`] order.
    pub fn step(&mut self, before: &LegPositions, after: &LegPositions, grounded: [bool; 6]) {
        if let Some(motion) = body_motion(before, after, grounded) {
            self.pose.compose(motion);
        }
    }
}

/// Feet to fit the motion of a tick on, from the grounded feet before and after it
///
/// Normally the feet grounded for the whole tick. When the gait swaps the feet it
/// stands on, as a tripod does, too few are down at both ends, but the feet that
/// lift off still moved with the body until then.
pub fn grounded_through(before: [bool; 6], after: [bool; 6]) -> [bool; 6] {
    let both: [bool; 6] = std::array::from_fn(|leg| before[leg] && after[leg]);
    if both.iter().filter(|grounded| **grounded).count() >= MIN_GROUNDED_FEET {
        both
    } else {
        before
    }
}

/// Body motion that moves the grounded feet from `before` to `after`
///
/// None with fewer than [`MIN_GROUNDED_FEET`] grounded feet or an implausible jump.
pub fn body_motion(
    before: &LegPositions,
    after: &LegPositions,
    grounded: [bool; 6],
) -> Option<BodyMotion> {
    let mut from = [Vector2::zeros(); 6];
    let mut to = [Vector2::zeros(); 6];
    let mut count = 0;
    for ((before, after), grounded) in before.as_legs().iter().zip(after.as_legs()).zip(grounded) {
        if grounded {
            from[count] = Vector2::new(before.x as f64, before.y as f64);
            to[count] = Vector2::new(after.x as f64, after.y as f64);
            count += 1;
        }
    }
    if count < MIN_GROUNDED_FEET {
        return None;
    }
    let (rotation, translation) = rigid_fit(&from[..count], &to[..count]);
    // feet move by p' = R p + t, so the body moved by the inverse of that
    let yaw_rad = -rotation;
    let body = -(Rotation2::new(rotation).inverse() * translation);
    let motion = BodyMotion {
        x_m: body.x,
        y_m: body.y,
        yaw_rad,
    };
    (motion.x_m.hypot(motion.y_m) <= MAX_TICK_TRANSLATION_M
        && motion.yaw_rad.abs() <= MAX_TICK_ROTATION_RAD
        && motion.x_m.is_finite()
        && motion.y_m.is_finite()
        && motion.yaw_rad.is_finite())
    .then_some(motion)
}

/// Least squares rotation angle and translation with `to ≈ R(angle) · from + t`
///
/// The 2D Kabsch solution: the angle comes from the summed cross and dot products
/// of the centered point pairs.
pub fn rigid_fit(from: &[Vector2<f64>], to: &[Vector2<f64>]) -> (f64, Vector2<f64>) {
    let count = from.len().max(1) as f64;
    let from_center = from.iter().sum::<Vector2<f64>>() / count;
    let to_center = to.iter().sum::<Vector2<f64>>() / count;
    let (mut dot, mut cross) = (0.0, 0.0);
    for (from, to) in from.iter().zip(to) {
        let (a, b) = (from - from_center, to - to_center);
        dot += a.dot(&b);
        cross += a.perp(&b);
    }
    let angle = cross.atan2(dot);
    let translation = to_center - Rotation2::new(angle) * from_center;
    (angle, translation)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motion_controller::gait::{GaitEngine, GaitType};
    use crate::motion_controller::phoenix::PhoenixGaitEngine;
    use crate::motion_controller::stance::relaxed_stance;
    use crate::motion_controller::walking::MoveCommand;
    use approx::assert_relative_eq;
    use nalgebra::{Isometry3, Translation3, UnitQuaternion, Vector3};
    use std::time::Duration;

    const DT: f32 = 0.02;

    /// Feet as they'd be after the body moved by `motion`
    fn moved_feet(feet: &LegPositions, motion: BodyMotion) -> LegPositions {
        let body = Isometry3::from_parts(
            Translation3::new(motion.x_m as f32, motion.y_m as f32, 0.0),
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), motion.yaw_rad as f32),
        );
        let legs = feet
            .as_legs()
            .map(|foot| body.inverse_transform_point(foot));
        LegPositions::from_legs([&legs[0], &legs[1], &legs[2], &legs[3], &legs[4], &legs[5]])
    }

    #[test]
    fn rigid_fit_recovers_a_known_transform() {
        let from = [
            Vector2::new(0.2, 0.1),
            Vector2::new(-0.1, 0.3),
            Vector2::new(0.0, -0.2),
        ];
        let rotation = Rotation2::new(0.3);
        let translation = Vector2::new(0.05, -0.02);
        let to: Vec<_> = from.iter().map(|p| rotation * p + translation).collect();
        let (angle, fitted) = rigid_fit(&from, &to);
        assert_relative_eq!(angle, 0.3, epsilon = 1e-12);
        assert_relative_eq!(fitted, translation, epsilon = 1e-12);
    }

    #[test]
    fn body_motion_inverts_the_foot_motion() {
        let feet = *relaxed_stance();
        let motion = BodyMotion {
            x_m: 0.004,
            y_m: -0.002,
            yaw_rad: 0.01,
        };
        let after = moved_feet(&feet, motion);
        let estimate = body_motion(&feet, &after, [true; 6]).unwrap();
        assert_relative_eq!(estimate.x_m, motion.x_m, epsilon = 1e-6);
        assert_relative_eq!(estimate.y_m, motion.y_m, epsilon = 1e-6);
        assert_relative_eq!(estimate.yaw_rad, motion.yaw_rad, epsilon = 1e-6);
    }

    #[test]
    fn lifted_feet_are_ignored_and_too_few_feet_give_nothing() {
        let feet = *relaxed_stance();
        let motion = BodyMotion {
            x_m: 0.003,
            ..Default::default()
        };
        let after = moved_feet(&feet, motion);
        // a swinging foot moves the other way
        let mut legs = after.as_legs().map(|foot| *foot);
        legs[0] += Vector3::new(0.01, 0.0, 0.02);
        let after =
            LegPositions::from_legs([&legs[0], &legs[1], &legs[2], &legs[3], &legs[4], &legs[5]]);
        let grounded = [false, true, true, true, true, true];
        let estimate = body_motion(&feet, &after, grounded).unwrap();
        assert_relative_eq!(estimate.x_m, 0.003, epsilon = 1e-6);
        assert!(body_motion(&feet, &after, [true, true, false, false, false, false]).is_none());
        // a jump is a glitch, not motion
        let jumped = moved_feet(
            &feet,
            BodyMotion {
                x_m: 0.1,
                ..Default::default()
            },
        );
        assert!(body_motion(&feet, &jumped, [true; 6]).is_none());
    }

    #[test]
    fn swapping_tripods_fits_on_the_feet_that_lift_off() {
        let lrl = [true, false, false, true, true, false];
        let rlr = lrl.map(|leg| !leg);
        assert_eq!(grounded_through(lrl, rlr), lrl);
        let all = [true; 6];
        assert_eq!(grounded_through(all, rlr), rlr);
    }

    #[test]
    fn composes_motion_in_the_body_frame() {
        let mut odometry = GaitOdometry {
            yaw_rad: std::f64::consts::FRAC_PI_2,
            ..Default::default()
        };
        odometry.compose(BodyMotion {
            x_m: 1.0,
            y_m: 0.0,
            yaw_rad: 0.1,
        });
        assert_relative_eq!(odometry.x_m, 0.0, epsilon = 1e-12);
        assert_relative_eq!(odometry.y_m, 1.0, epsilon = 1e-12);
        assert_relative_eq!(odometry.yaw_rad, std::f64::consts::FRAC_PI_2 + 0.1);
    }

    fn command(x: f32, y: f32, rotation: f32) -> MoveCommand {
        MoveCommand::with_optional_fields(
            nalgebra::Vector2::new(x, y),
            rotation,
            Duration::from_millis(360),
            0.03,
            false,
        )
    }

    /// Walk the phase based engine and integrate it like the motion controller does
    fn walk_phase_engine(gait: GaitType, command: &MoveCommand, ticks: usize) -> GaitOdometry {
        let neutral = relaxed_stance();
        let mut engine = GaitEngine::new(gait);
        engine.start(neutral);
        let mut odometry = LegOdometry::default();
        let mut before = engine.positions();
        let mut grounded_before = engine.grounded_legs();
        for _ in 0..ticks {
            let after = engine.tick(DT, neutral, command);
            let grounded_after = engine.grounded_legs();
            let grounded = grounded_through(grounded_before, grounded_after);
            odometry.step(&before, &after, grounded);
            before = after;
            grounded_before = grounded_after;
        }
        odometry.pose()
    }

    #[test]
    fn phase_gait_odometry_matches_its_walking_speed() {
        let half_stride = 0.025;
        for gait in [GaitType::Tripod, GaitType::Ripple, GaitType::Wave] {
            let pattern = gait.pattern().unwrap();
            let swing_time = 0.36;
            let stance_time = swing_time / pattern.swing_fraction() - swing_time;
            let speed = 2.0 * half_stride / stance_time;
            let short = walk_phase_engine(gait, &command(half_stride, 0.0, 0.0), 200);
            let long = walk_phase_engine(gait, &command(half_stride, 0.0, 0.0), 400);
            // once up to speed, 200 more ticks cover 4 s
            let distance = long.x_m - short.x_m;
            assert_relative_eq!(distance, speed as f64 * 4.0, max_relative = 0.02);
            assert!(long.y_m.abs() < 0.01, "{gait:?} drifted sideways");
            assert!(long.yaw_rad.abs() < 0.01, "{gait:?} turned");
        }
    }

    #[test]
    fn phase_gait_odometry_turns_counterclockwise_for_positive_rotation() {
        let rotation = 0.2;
        let gait = GaitType::Tripod;
        let pattern = gait.pattern().unwrap();
        let stance_time = 0.36 / pattern.swing_fraction() - 0.36;
        let yaw_rate = rotation / stance_time;
        let short = walk_phase_engine(gait, &command(0.0, 0.0, rotation), 200);
        let long = walk_phase_engine(gait, &command(0.0, 0.0, rotation), 400);
        assert_relative_eq!(
            long.yaw_rad - short.yaw_rad,
            yaw_rate as f64 * 4.0,
            max_relative = 0.02
        );
        assert!(long.x_m.hypot(long.y_m) < 0.05, "turning in place moved");
    }

    #[test]
    fn phoenix_gait_odometry_walks_forward_and_left() {
        let neutral = relaxed_stance();
        let mut engine = PhoenixGaitEngine::new(GaitType::PhoenixTripod8);
        engine.start(neutral);
        let mut odometry = LegOdometry::default();
        let mut before = engine.positions();
        let mut grounded_before = engine.lifted_legs().map(|lifted| !lifted);
        let walk = command(0.02, 0.01, 0.0);
        for _ in 0..300 {
            let after = engine.tick(DT, neutral, &walk);
            let grounded_after = engine.lifted_legs().map(|lifted| !lifted);
            let grounded = grounded_through(grounded_before, grounded_after);
            odometry.step(&before, &after, grounded);
            before = after;
            grounded_before = grounded_after;
        }
        let pose = odometry.pose();
        assert!(pose.x_m > 0.1, "{pose:?}");
        assert_relative_eq!(pose.y_m / pose.x_m, 0.5, max_relative = 0.15);
        assert!(pose.yaw_rad.abs() < 0.02, "{pose:?}");
    }

    #[test]
    fn original_tripod_odometry_covers_two_half_strides_per_step() {
        use crate::motion_controller::walking::{
            step_with_relaxed_transformation, StepIterator, Tripod,
        };
        let relaxed = *relaxed_stance();
        let walk = command(0.02, 0.0, 0.0);
        let mut tripod = Tripod::LRL;
        let mut pose = relaxed;
        let mut odometry = LegOdometry::default();
        let mut after_warmup = GaitOdometry::default();
        for step in 0..10 {
            tripod.invert();
            let target = step_with_relaxed_transformation(&pose, &relaxed, &tripod, walk);
            let grounded = crate::motion_controller::leg_mask(!tripod.as_flag());
            for next in StepIterator::step(pose, target, 0.001, 0.03, tripod, false) {
                odometry.step(&pose, &next, grounded);
                pose = next;
            }
            if step == 1 {
                after_warmup = odometry.pose();
            }
        }
        let distance = odometry.pose().x_m - after_warmup.x_m;
        assert_relative_eq!(distance, 8.0 * 2.0 * 0.02, max_relative = 0.02);
        assert!(odometry.pose().yaw_rad.abs() < 1e-3);
    }

    #[test]
    fn standing_still_doesnt_move() {
        let feet = *relaxed_stance();
        let mut odometry = LegOdometry::default();
        for _ in 0..100 {
            odometry.step(&feet, &feet, [true; 6]);
        }
        assert_eq!(odometry.pose(), GaitOdometry::default());
    }
}
