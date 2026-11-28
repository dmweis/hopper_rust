pub mod leg_positions;

use crate::{
    body_controller::{
        motor_controller::{HexapodCompliance, HexapodMotorSpeed},
        motor_positions::{BodyMotorPositions, LegMotorPositions, OptionalBodyMotorPositions},
        BodyController,
    },
    error::HopperError,
    zenoh_remotes::pose_publisher::ZenohPosePublisher,
};
use crate::{
    error::HopperResult,
    hopper_body_config::{HopperConfig, LegConfig},
};
use async_trait::async_trait;
use leg_positions::*;
use nalgebra::{Point3, Vector3};
use tracing::*;

#[async_trait]
pub trait IkControllable: BodyController {
    async fn move_to_positions(&mut self, positions: &LegPositions) -> HopperResult<()>;
    async fn read_leg_positions(&mut self) -> HopperResult<LegPositions>;
    async fn disable_motors(&mut self) -> HopperResult<()>;
}

pub struct IkController {
    body_controller: Box<dyn BodyController>,
    body_configuration: HopperConfig,
    pose_publisher: ZenohPosePublisher,
}

impl IkController {
    pub fn new(
        body_controller: Box<dyn BodyController>,
        body_configuration: HopperConfig,
        pose_publisher: zenoh::pubsub::Publisher<'static>,
    ) -> Box<Self> {
        let pose_publisher = ZenohPosePublisher::new(pose_publisher);

        Box::new(IkController {
            body_controller,
            body_configuration,
            pose_publisher,
        })
    }
}

#[async_trait]
impl BodyController for IkController {
    async fn move_motors_to(&mut self, positions: &BodyMotorPositions) -> HopperResult<()> {
        self.body_controller.move_motors_to(positions).await
    }

    async fn move_optional_motors_to(
        &mut self,
        positions: &OptionalBodyMotorPositions,
    ) -> HopperResult<()> {
        self.body_controller
            .move_optional_motors_to(positions)
            .await
    }

    async fn set_compliance_slope(&mut self, compliance: u8) -> HopperResult<()> {
        self.body_controller.set_compliance_slope(compliance).await
    }

    async fn set_body_compliance_slope(
        &mut self,
        compliance: HexapodCompliance,
    ) -> HopperResult<()> {
        self.body_controller
            .set_body_compliance_slope(compliance)
            .await
    }

    async fn set_motor_speed(&mut self, speed: u16) -> HopperResult<()> {
        self.body_controller.set_motor_speed(speed).await
    }

    async fn set_body_motor_speed(&mut self, speed: HexapodMotorSpeed) -> HopperResult<()> {
        self.body_controller.set_body_motor_speed(speed).await
    }

    async fn set_torque(&mut self, torque: bool) -> HopperResult<()> {
        self.body_controller.set_torque(torque).await
    }

    async fn read_motor_positions(&mut self) -> HopperResult<BodyMotorPositions> {
        self.body_controller.read_motor_positions().await
    }

    async fn read_mean_voltage(&mut self) -> HopperResult<f32> {
        self.body_controller.read_mean_voltage().await
    }

    async fn scan_motors(&mut self) -> HopperResult<()> {
        self.body_controller.scan_motors().await
    }

    async fn clear_serial_io_buffers(&mut self) -> HopperResult<()> {
        self.body_controller.clear_serial_io_buffers().await
    }
}

#[async_trait]
impl IkControllable for IkController {
    async fn move_to_positions(&mut self, positions: &LegPositions) -> HopperResult<()> {
        let motor_positions = calculate_ik(positions, &self.body_configuration)?;
        self.body_controller
            .move_motors_to(&motor_positions)
            .await?;
        self.pose_publisher.set_pose(*positions);
        Ok(())
    }

    async fn read_leg_positions(&mut self) -> HopperResult<LegPositions> {
        let motor_positions = self.body_controller.read_motor_positions().await?;
        let leg_positions = calculate_fk(&motor_positions, &self.body_configuration);
        Ok(leg_positions)
    }

    async fn disable_motors(&mut self) -> HopperResult<()> {
        self.body_controller.set_torque(false).await?;
        Ok(())
    }
}

pub(crate) fn calculate_ik(
    positions: &LegPositions,
    body_config: &HopperConfig,
) -> HopperResult<BodyMotorPositions> {
    let left_front = calculate_ik_for_leg(
        positions.left_front(),
        body_config,
        body_config.legs.left_front(),
    )?;
    let right_front = calculate_ik_for_leg(
        positions.right_front(),
        body_config,
        body_config.legs.right_front(),
    )?;
    let left_middle = calculate_ik_for_leg(
        positions.left_middle(),
        body_config,
        body_config.legs.left_middle(),
    )?;
    let right_middle = calculate_ik_for_leg(
        positions.right_middle(),
        body_config,
        body_config.legs.right_middle(),
    )?;
    let left_rear = calculate_ik_for_leg(
        positions.left_rear(),
        body_config,
        body_config.legs.left_rear(),
    )?;
    let right_rear = calculate_ik_for_leg(
        positions.right_rear(),
        body_config,
        body_config.legs.right_rear(),
    )?;
    Ok(BodyMotorPositions::new(
        left_front,
        left_middle,
        left_rear,
        right_front,
        right_middle,
        right_rear,
    ))
}

pub(crate) fn calculate_fk(
    motor_positions: &BodyMotorPositions,
    body_config: &HopperConfig,
) -> LegPositions {
    let left_front = calculate_fk_for_leg(
        motor_positions.left_front(),
        body_config,
        body_config.legs.left_front(),
    );
    let right_front = calculate_fk_for_leg(
        motor_positions.right_front(),
        body_config,
        body_config.legs.right_front(),
    );
    let left_middle = calculate_fk_for_leg(
        motor_positions.left_middle(),
        body_config,
        body_config.legs.left_middle(),
    );
    let right_middle = calculate_fk_for_leg(
        motor_positions.right_middle(),
        body_config,
        body_config.legs.right_middle(),
    );
    let left_rear = calculate_fk_for_leg(
        motor_positions.left_rear(),
        body_config,
        body_config.legs.left_rear(),
    );
    let right_rear = calculate_fk_for_leg(
        motor_positions.right_rear(),
        body_config,
        body_config.legs.right_rear(),
    );
    LegPositions::new(
        left_front,
        left_middle,
        left_rear,
        right_front,
        right_middle,
        right_rear,
    )
}

/// How far the coxa may turn either way from its neutral (pointing straight out) position.
/// Targets beyond this are not an error: the coxa stops at the limit and the foot goes to
/// the closest point it can reach in that leg plane.
const COXA_ANGLE_LIMIT: f32 = std::f32::consts::FRAC_PI_2;

/// Wraps an angle into [-pi, pi].
fn normalize_angle(angle: f32) -> f32 {
    use std::f32::consts::{PI, TAU};
    (angle + PI).rem_euclid(TAU) - PI
}

fn calculate_ik_for_leg(
    target: &Point3<f32>,
    body_config: &HopperConfig,
    leg_config: &LegConfig,
) -> HopperResult<LegMotorPositions> {
    if !(target.x.is_finite() && target.y.is_finite() && target.z.is_finite()) {
        warn!(
            "Failed IK for leg: {} non finite target: {}",
            leg_config.position, &target
        );
        return Err(HopperError::GenericIkError);
    }
    let coxa_position = leg_config.position;
    let relative_vector: Vector3<f32> = target - coxa_position;
    let desired_angle =
        normalize_angle(relative_vector.y.atan2(relative_vector.x) + leg_config.angle_offset);
    let target_angle = desired_angle.clamp(-COXA_ANGLE_LIMIT, COXA_ANGLE_LIMIT);
    let radial_distance = (relative_vector.x.powi(2) + relative_vector.y.powi(2)).sqrt();
    // When the coxa is at its limit the target is outside the leg plane. Project it onto the
    // plane so the femur and tibia reach the nearest point. This is also what keeps targets
    // right under the coxa solvable, where tiny offsets can point the target anywhere.
    let projected_radial_distance = radial_distance * (desired_angle - target_angle).cos();
    if target_angle != desired_angle {
        debug!(
            "Coxa joint limit for leg: {} target: {} wanted {:.1} deg",
            leg_config.position,
            &target,
            desired_angle.to_degrees()
        );
    }
    let horizontal_distance = projected_radial_distance - body_config.coxa_length;
    let distance = (horizontal_distance.powi(2) + relative_vector.z.powi(2)).sqrt();
    // use sss triangle solution to calculate angles
    // use law of cosinus to get angles in two corners
    let angle_by_tibia = get_alpha_angle(
        &distance,
        &body_config.femur_length,
        &body_config.tibia_length,
    );
    let angle_by_femur = get_alpha_angle(
        &body_config.tibia_length,
        &body_config.femur_length,
        &distance,
    );
    // we have angles of the SSS triangle. now we need angle for the servos
    let ground_target_angle = horizontal_distance.atan2(-relative_vector.z);
    let femur_angle = angle_by_femur + ground_target_angle;
    let corrected_femur =
        (leg_config.femur_correction + body_config.femur_offset + femur_angle).abs();
    let corrected_tibia =
        (leg_config.tibia_correction + body_config.tibia_offset + angle_by_tibia).abs();
    let corrected_coxa = 150_f32.to_radians() + target_angle;
    Ok(LegMotorPositions::new(
        corrected_coxa,
        corrected_femur,
        corrected_tibia,
    ))
}

fn calculate_fk_for_leg(
    motor_positions: &LegMotorPositions,
    body_config: &HopperConfig,
    leg_config: &LegConfig,
) -> Point3<f32> {
    let femur_angle = (motor_positions.femur()
        - (leg_config.femur_correction + body_config.femur_offset).abs())
    .abs();
    let tibia_angle = (motor_positions.tibia()
        - (leg_config.tibia_correction + body_config.tibia_offset).abs())
    .abs();
    let coxa_angle = motor_positions.coxa() - 150_f32.to_radians() - leg_config.angle_offset;
    let base_x = coxa_angle.cos();
    let base_y = coxa_angle.sin();
    let coxa_vector = Vector3::new(base_x, base_y, 0.0) * body_config.coxa_length;
    let femur_x = (femur_angle - 90_f32.to_radians()).sin() * body_config.femur_length;
    let femur_y = (femur_angle - 90_f32.to_radians()).cos() * body_config.femur_length;
    let femur_vector = Vector3::new(base_x * femur_y, base_y * femur_y, femur_x);
    // to calculate tibia we need angle between tibia and a vertical line
    // we get this by calculating the angles formed by a horizontal line from femur
    // femur and part of tibia by knowing that the sum of angles is 180
    // than we just remove this from teh tibia angle and done
    let angle_tibia_vector =
        tibia_angle - (90_f32.to_radians() - (femur_angle - 90_f32.to_radians()));
    let tibia_x = angle_tibia_vector.sin() * body_config.tibia_length;
    let tibia_y = angle_tibia_vector.cos() * body_config.tibia_length;
    let tibia_vector = Vector3::new(base_x * tibia_x, base_y * tibia_x, -tibia_y);
    let coxa_position = leg_config.position;
    coxa_position + coxa_vector + femur_vector + tibia_vector
}

fn get_alpha_angle(a: &f32, b: &f32, c: &f32) -> f32 {
    let upper = b.powi(2) + c.powi(2) - a.powi(2);
    let bottom = 2.0 * b * c;
    let divident: f32 = (-1_f32).max((1_f32).min(upper / bottom));
    divident.acos()
}

#[cfg(test)]
mod tests {
    use crate::motion_controller::stance;

    use super::*;
    use approx::assert_relative_eq;

    #[test]
    fn get_angle_equilateral_triangle() {
        let angle = get_alpha_angle(&1.0, &1.0, &1.0);
        assert_relative_eq!(60_f32.to_radians(), angle);
    }

    #[test]
    fn get_angle_by_a_right_angled() {
        let b = 2_f32;
        let c = 2_f32;
        let a = (b.powi(2) + c.powi(2)).sqrt();
        let angle = get_alpha_angle(&a, &b, &c);
        assert_relative_eq!(90_f32.to_radians(), angle);
    }

    #[test]
    fn basic_ik_left_front() {
        let hopper_body_config = HopperConfig::default();
        let target = Point3::new(0.18, 0.15, -0.09);
        let motor_positions = calculate_ik_for_leg(
            &target,
            &hopper_body_config,
            hopper_body_config.legs.left_front(),
        )
        .unwrap();
        assert_relative_eq!(motor_positions.coxa().to_degrees(), 113.28124);
        assert_relative_eq!(motor_positions.femur().to_degrees(), 112.15929);
        assert_relative_eq!(motor_positions.tibia().to_degrees(), 196.29994);
    }

    #[test]
    fn basic_ik_right_front() {
        let hopper_body_config = HopperConfig::default();
        let target = Point3::new(0.18, -0.15, -0.09);
        let motor_positions = calculate_ik_for_leg(
            &target,
            &hopper_body_config,
            hopper_body_config.legs.right_front(),
        )
        .unwrap();
        assert_relative_eq!(motor_positions.coxa().to_degrees(), 186.71875);
        assert_relative_eq!(motor_positions.femur().to_degrees(), 188.0706);
        assert_relative_eq!(motor_positions.tibia().to_degrees(), 103.929955);
    }

    #[test]
    fn full_ik_resting_pose_magic_number() {
        // This is a magic number test for hoppers standard resting position
        // if it fails it's a good indicator something went wrong
        // but not a good indicator of what went wrong
        let hopper_body_config = HopperConfig::default();
        let pose = LegPositions::new(
            Point3::new(0.18, 0.15, -0.09),
            Point3::new(0.0, 0.22, -0.09),
            Point3::new(-0.18, 0.15, -0.09),
            Point3::new(0.18, -0.15, -0.09),
            Point3::new(0.0, -0.22, -0.09),
            Point3::new(-0.18, -0.15, -0.09),
        );
        let motor_positions = calculate_ik(&pose, &hopper_body_config).unwrap();
        let expected_motor_positions = BodyMotorPositions::new(
            LegMotorPositions::new(1.9771307, 1.9575489, 3.4260802),
            LegMotorPositions::new(2.6187901, 1.9678993, 3.3529518),
            LegMotorPositions::new(3.2604494, 1.9575489, 3.4260802),
            LegMotorPositions::new(3.258857, 3.2824512, 1.8139199),
            LegMotorPositions::new(2.6171975, 3.2721004, 1.8870485),
            LegMotorPositions::new(1.9755381, 3.2824512, 1.8139199),
        );
        for (actual, expected) in motor_positions
            .as_legs()
            .iter()
            .zip(expected_motor_positions.as_legs())
        {
            assert_relative_eq!(actual.coxa(), expected.coxa(), epsilon = 1e-5);
            assert_relative_eq!(actual.femur(), expected.femur(), epsilon = 1e-5);
            assert_relative_eq!(actual.tibia(), expected.tibia(), epsilon = 1e-5);
        }
    }

    #[test]
    fn test_fk_against_ik_left_front() {
        let hopper_body_config = HopperConfig::default();
        let target = Point3::new(0.18, 0.15, -0.09);
        let motor_positions = calculate_ik_for_leg(
            &target,
            &hopper_body_config,
            hopper_body_config.legs.left_front(),
        )
        .unwrap();
        let fk_calculated = calculate_fk_for_leg(
            &motor_positions,
            &hopper_body_config,
            hopper_body_config.legs.left_front(),
        );
        assert_relative_eq!(&target, &fk_calculated);
    }

    #[test]
    fn test_fk_against_ik_right_front() {
        let hopper_body_config = HopperConfig::default();
        let target = Point3::new(0.18, -0.15, -0.09);
        let motor_positions = calculate_ik_for_leg(
            &target,
            &hopper_body_config,
            hopper_body_config.legs.right_front(),
        )
        .unwrap();
        let fk_calculated = calculate_fk_for_leg(
            &motor_positions,
            &hopper_body_config,
            hopper_body_config.legs.right_front(),
        );
        assert_relative_eq!(&target, &fk_calculated);
    }

    #[test]
    fn test_full_fk_against_ik() {
        let hopper_body_config = HopperConfig::default();
        let origin = LegPositions::new(
            Point3::new(0.18, 0.15, -0.09),
            Point3::new(0.0, 0.22, -0.09),
            Point3::new(-0.18, 0.15, -0.09),
            Point3::new(0.18, -0.15, -0.09),
            Point3::new(0.0, -0.22, -0.09),
            Point3::new(-0.18, -0.15, -0.09),
        );
        let motor_positions = calculate_ik(&origin, &hopper_body_config).unwrap();
        let result = calculate_fk(&motor_positions, &hopper_body_config);
        assert_relative_eq!(origin.left_front(), result.left_front());
        assert_relative_eq!(origin.left_middle(), result.left_middle());
        assert_relative_eq!(origin.left_rear(), result.left_rear());
        assert_relative_eq!(origin.right_front(), result.right_front());
        assert_relative_eq!(origin.right_middle(), result.right_middle());
        assert_relative_eq!(origin.right_rear(), result.right_rear());
    }

    fn all_legs(config: &HopperConfig) -> [&LegConfig; 6] {
        [
            config.legs.left_front(),
            config.legs.left_middle(),
            config.legs.left_rear(),
            config.legs.right_front(),
            config.legs.right_middle(),
            config.legs.right_rear(),
        ]
    }

    /// Point at `radius` from the coxa, `angle` away from the leg's neutral direction.
    fn target_around_coxa(leg: &LegConfig, angle: f32, radius: f32, z: f32) -> Point3<f32> {
        let world_angle = angle - leg.angle_offset;
        leg.position + Vector3::new(world_angle.cos() * radius, world_angle.sin() * radius, z)
    }

    #[test]
    fn normalize_angle_wraps() {
        assert_relative_eq!(normalize_angle(0.5), 0.5);
        assert_relative_eq!(normalize_angle(-0.5), -0.5);
        assert_relative_eq!(
            normalize_angle(270_f32.to_radians()),
            (-90_f32).to_radians()
        );
        assert_relative_eq!(
            normalize_angle((-269_f32).to_radians()),
            91_f32.to_radians(),
            epsilon = 1e-5
        );
    }

    #[test]
    fn ik_never_fails_for_any_direction() {
        let config = HopperConfig::default();
        for leg in all_legs(&config) {
            for radius in [0.0_f32, 0.0005, 0.002, 0.01, 0.06, 0.117, 0.2] {
                for z in [-0.09_f32, -0.02, 0.0, 0.03] {
                    for deg in -180..180 {
                        let target = target_around_coxa(leg, (deg as f32).to_radians(), radius, z);
                        let motors = calculate_ik_for_leg(&target, &config, leg)
                            .unwrap_or_else(|_| panic!("IK failed for {target} r {radius}"));
                        assert!(motors.coxa().is_finite());
                        assert!(motors.femur().is_finite());
                        assert!(motors.tibia().is_finite());
                        let coxa_from_center = motors.coxa() - 150_f32.to_radians();
                        assert!(coxa_from_center.abs() <= COXA_ANGLE_LIMIT + 1e-5);
                    }
                }
            }
        }
    }

    #[test]
    fn ik_round_trips_inside_coxa_limit() {
        let config = HopperConfig::default();
        for leg in all_legs(&config) {
            for deg in (-85..=85).step_by(5) {
                let target = target_around_coxa(leg, (deg as f32).to_radians(), 0.117, -0.09);
                let motors = calculate_ik_for_leg(&target, &config, leg).unwrap();
                let reached = calculate_fk_for_leg(&motors, &config, leg);
                assert_relative_eq!(target, reached, epsilon = 1e-4);
            }
        }
    }

    #[test]
    fn ik_past_coxa_limit_reaches_closest_point() {
        let config = HopperConfig::default();
        let radius = 0.117;
        for leg in all_legs(&config) {
            for overshoot_deg in [1_f32, 5.0, 20.0] {
                for side in [1_f32, -1.0] {
                    let angle = side * (90.0 + overshoot_deg).to_radians();
                    let target = target_around_coxa(leg, angle, radius, -0.09);
                    let motors = calculate_ik_for_leg(&target, &config, leg).unwrap();
                    assert_relative_eq!(
                        motors.coxa(),
                        150_f32.to_radians() + side * COXA_ANGLE_LIMIT,
                        epsilon = 1e-5
                    );
                    // The foot lands on the leg plane, as close to the target as it can get.
                    let reached = calculate_fk_for_leg(&motors, &config, leg);
                    let expected_miss = radius * overshoot_deg.to_radians().sin();
                    assert_relative_eq!((target - reached).norm(), expected_miss, epsilon = 1e-4);
                }
            }
        }
    }

    #[test]
    fn ik_coxa_is_continuous_across_limit() {
        let config = HopperConfig::default();
        let leg = config.legs.left_front();
        let mut last_coxa: Option<f32> = None;
        for tenth_deg in 800..1000 {
            let angle = (tenth_deg as f32 / 10.0).to_radians();
            let target = target_around_coxa(leg, angle, 0.117, -0.09);
            let coxa = calculate_ik_for_leg(&target, &config, leg).unwrap().coxa();
            if let Some(last) = last_coxa {
                assert!((coxa - last).abs() < 0.2_f32.to_radians());
            }
            last_coxa = Some(coxa);
        }
    }

    #[test]
    fn ik_foot_under_coxa_stays_close() {
        let config = HopperConfig::default();
        for leg in all_legs(&config) {
            for deg in (-180..180).step_by(10) {
                let target = target_around_coxa(leg, (deg as f32).to_radians(), 0.002, -0.09);
                let motors = calculate_ik_for_leg(&target, &config, leg).unwrap();
                let reached = calculate_fk_for_leg(&motors, &config, leg);
                assert!((target - reached).norm() <= 0.002 + 1e-4);
            }
        }
    }

    #[test]
    fn ik_rejects_non_finite_target() {
        let config = HopperConfig::default();
        let leg = config.legs.left_front();
        let target = Point3::new(f32::NAN, 0.15, -0.09);
        assert!(calculate_ik_for_leg(&target, &config, leg).is_err());
    }

    #[test]
    fn test_ik_for_grounded() {
        let hopper_body_config = HopperConfig::default();
        let _calculated = calculate_ik(stance::grounded_stance(), &hopper_body_config).unwrap();
    }
}
