//! Dead reckoned body pose on `hopper/odometry/v1`, a motion prior for the mapping service
//!
//! Translation comes from the gait ([`GaitOdometry`]): the motion of the grounded feet.
//! That's what the legs were told to do, so its scale is easily 20–40% off.
//!
//! Yaw comes from the BNO055 in the face board when its gyro is calibrated, otherwise from the gait.
//! It integrates the gyro rate around the measured up direction instead of reading the heading
//! of the fused quaternion. The firmware runs the BNO055 in its default NDOF mode, where the
//! heading follows the magnetometer, and the servos and the house bend that field. The heading
//! also jumps whenever the magnetometer calibration changes. The gyro has none of that: over
//! the 0.1–1 s the mapper compares scans, a residual bias of ~0.1 °/s doesn't matter, and a
//! bias estimate taken while Hopper stands still keeps it from adding up over minutes.
//! The up direction (gravity) from the quaternion only uses the accelerometer and gyro,
//! so it's fine to use. Projecting the angular velocity on it gives the rate around the
//! world vertical, counterclockwise positive, however the board is mounted.
//!
//! Units: the face firmware prints `bno.getVector(VECTOR_GYROSCOPE)` from the Adafruit library,
//! which is degrees per second at 1/16 °/s resolution. The sample at rest
//! `{x:0.13, y:0.19, z:0.06}` is 2, 3 and 1 LSB of 1/16 °/s, about 0.003 rad/s.
//! In rad/s it would mean 11 °/s while sitting still. Readings arrive at ~19 Hz,
//! the firmware sends one every 50 ms, and every one of them is integrated.
//!
//! Every yaw source only contributes changes, so switching sources never jumps.
//! The pose isn't wrapped and never resets while the process runs.

use crate::configuration::{ImuConfig, OdometryConfig};
use crate::error::HopperError;
use crate::imu::ImuReading;
use crate::motion_controller::leg_odometry::GaitOdometry;
use nalgebra::{Rotation2, Vector2, Vector3};
use serde::{Deserialize, Serialize};
use std::{
    sync::Arc,
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};
use tokio::sync::watch;
use tracing::*;
use zenoh::Session;

/// The firmware prints the gyro in degrees per second
const GYRO_RAD_PER_UNIT: f64 = std::f64::consts::PI / 180.0;
/// IMU readings further apart than this aren't integrated across
const MAX_SAMPLE_GAP: Duration = Duration::from_millis(250);
/// The IMU needs to be healthy this long before yaw comes from it
const IMU_WARMUP: Duration = Duration::from_millis(500);
/// Longest the IMU yaw is carried forward at the last rate to the publish time
const MAX_EXTRAPOLATION: Duration = Duration::from_millis(60);
/// Gyro rates below this on every axis, with the gait not moving, count as standing still
const STILL_RATE_DEG_S: f64 = 1.5;
/// Standing still this long before the bias estimate follows the gyro
const STILL_SETTLE: Duration = Duration::from_secs(1);
const BIAS_TIME_CONSTANT_S: f64 = 5.0;
/// Bias estimates are clamped to this, the BNO055 compensates most of the offset itself
const MAX_BIAS_RAD_S: f64 = 1.0 * GYRO_RAD_PER_UNIT;
/// Faster yaw changes than this are a glitch, Hopper turns at well under 1 rad/s
const MAX_YAW_RATE_RAD_S: f64 = 4.0;
/// Larger gait changes between two publishes are a glitch
const MAX_GAIT_STEP_M: f64 = 0.5;
const MAX_GAIT_STEP_RAD: f64 = 1.0;
/// Time constant of the published velocity, it smooths the step rhythm
const VELOCITY_TIME_CONSTANT_S: f64 = 0.15;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum YawSource {
    Imu,
    Gait,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Timestamp {
    pub seconds: u64,
    pub nanos: u32,
}

impl From<SystemTime> for Timestamp {
    fn from(time: SystemTime) -> Self {
        let since_epoch = time.duration_since(UNIX_EPOCH).unwrap_or_default();
        Self {
            seconds: since_epoch.as_secs(),
            nanos: since_epoch.subsec_nanos(),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct PlanarPose {
    pub x_m: f64,
    pub y_m: f64,
    pub yaw_rad: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BodyVelocity {
    pub x_mps: f64,
    pub y_mps: f64,
    pub yaw_radps: f64,
}

/// Body roll and pitch, positive pitch is nose down like ROS
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Tilt {
    pub roll_rad: f64,
    pub pitch_rad: f64,
}

/// `hopper/odometry/v1`, see `SPEC.md` interface 1
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OdometryMessage {
    pub timestamp: Timestamp,
    pub frame_id: String,
    pub child_frame_id: String,
    pub pose: PlanarPose,
    pub velocity: BodyVelocity,
    pub yaw_source: YawSource,
    pub tilt: Option<Tilt>,
    pub walking: bool,
}

/// How the IMU sits in the body: Hopper's axes in the IMU frame
#[derive(Debug, Clone, Copy)]
pub struct ImuMount {
    forward: Vector3<f64>,
    left: Vector3<f64>,
    up: Vector3<f64>,
    yaw_sign: f64,
}

impl ImuMount {
    pub fn new(up_axis: [f32; 3], forward_axis: [f32; 3], yaw_sign: f32) -> Self {
        let up = Vector3::from(up_axis.map(f64::from))
            .try_normalize(1e-6)
            .unwrap_or_else(Vector3::z);
        let forward = Vector3::from(forward_axis.map(f64::from));
        let forward = (forward - up * forward.dot(&up))
            .try_normalize(1e-6)
            .unwrap_or_else(|| {
                warn!("IMU forward axis is parallel to the up axis, picking another one");
                up.cross(&Vector3::x())
                    .try_normalize(1e-6)
                    .unwrap_or_else(|| up.cross(&Vector3::y()).normalize())
            });
        Self {
            forward,
            left: up.cross(&forward),
            up,
            yaw_sign: if yaw_sign < 0.0 { -1.0 } else { 1.0 },
        }
    }

    pub fn from_config(config: &ImuConfig) -> Self {
        Self::new(config.face_up_axis(), config.forward_axis, config.yaw_sign)
    }

    /// Body roll and pitch from the world up direction in the IMU frame
    pub fn tilt(&self, up_in_sensor: Vector3<f64>) -> Tilt {
        let up = Vector3::new(
            up_in_sensor.dot(&self.forward),
            up_in_sensor.dot(&self.left),
            up_in_sensor.dot(&self.up),
        );
        Tilt {
            roll_rad: up.y.atan2(up.z),
            pitch_rad: (-up.x).atan2(up.y.hypot(up.z)),
        }
    }
}

/// Counterclockwise rate around the world vertical in rad/s, from a reading in °/s
fn yaw_rate(reading: &ImuReading, up_in_sensor: &Vector3<f64>) -> f64 {
    let rate = &reading.angular_velocity;
    let rate = Vector3::new(rate.x as f64, rate.y as f64, rate.z as f64);
    rate.dot(up_in_sensor) * GYRO_RAD_PER_UNIT
}

#[derive(Debug, Clone, Copy)]
struct ImuSample {
    at: Instant,
    /// Rate around the vertical before the bias, with the mount sign applied
    rate: f64,
    up: Vector3<f64>,
}

/// Gyro yaw integration with a bias estimate from standing still
#[derive(Debug)]
pub struct ImuYaw {
    mount: ImuMount,
    min_gyro_calibration: u8,
    yaw: f64,
    bias: f64,
    last: Option<ImuSample>,
    still_since: Option<Instant>,
    healthy_since: Option<Instant>,
}

impl ImuYaw {
    pub fn new(mount: ImuMount, min_gyro_calibration: u8) -> Self {
        Self {
            mount,
            min_gyro_calibration,
            yaw: 0.0,
            bias: 0.0,
            last: None,
            still_since: None,
            healthy_since: None,
        }
    }

    /// Bias estimate in rad/s
    pub fn bias(&self) -> f64 {
        self.bias
    }

    /// Add a reading that arrived at `at`. `gait_still` is true while the gait isn't moving the body.
    pub fn sample(&mut self, reading: &ImuReading, at: Instant, gait_still: bool) {
        let up = reading.up_in_sensor_frame().map(f64::from);
        let rate = self.mount.yaw_sign * yaw_rate(reading, &up);
        let calibrated = reading.calibration.gyro >= self.min_gyro_calibration;
        let dt = self
            .last
            .and_then(|last| at.checked_duration_since(last.at))
            .filter(|dt| *dt <= MAX_SAMPLE_GAP);

        if let (Some(dt), Some(last)) = (dt, self.last) {
            let dt = dt.as_secs_f64();
            if calibrated {
                // trapezoid between the two readings
                self.yaw += ((last.rate + rate) / 2.0 - self.bias) * dt;
            }
            let gyro = &reading.angular_velocity;
            let slow = [gyro.x, gyro.y, gyro.z]
                .iter()
                .all(|rate| (*rate as f64).abs() < STILL_RATE_DEG_S);
            if gait_still && slow && calibrated {
                let still_since = *self.still_since.get_or_insert(at);
                if at.duration_since(still_since) >= STILL_SETTLE {
                    let gain = (dt / BIAS_TIME_CONSTANT_S).min(1.0);
                    self.bias = (self.bias + (rate - self.bias) * gain)
                        .clamp(-MAX_BIAS_RAD_S, MAX_BIAS_RAD_S);
                }
            } else {
                self.still_since = None;
            }
        } else {
            self.still_since = None;
        }

        if calibrated && (dt.is_some() || self.last.is_none()) {
            self.healthy_since.get_or_insert(at);
        } else {
            self.healthy_since = None;
        }
        self.last = Some(ImuSample { at, rate, up });
    }

    /// Integrated yaw carried forward to `now`, None while the IMU isn't usable
    pub fn yaw_at(&self, now: Instant) -> Option<f64> {
        let last = self.last?;
        let healthy_since = self.healthy_since?;
        let since_last = now.checked_duration_since(last.at).unwrap_or_default();
        if since_last > MAX_SAMPLE_GAP || now.duration_since(healthy_since) < IMU_WARMUP {
            return None;
        }
        Some(self.yaw + (last.rate - self.bias) * since_last.min(MAX_EXTRAPOLATION).as_secs_f64())
    }

    /// Body tilt from the latest reading, None when it's old
    pub fn tilt_at(&self, now: Instant) -> Option<Tilt> {
        let last = self.last?;
        (now.checked_duration_since(last.at).unwrap_or_default() <= MAX_SAMPLE_GAP)
            .then(|| self.mount.tilt(last.up))
    }
}

/// Fuses gait translation with IMU or gait yaw into the published pose
#[derive(Debug)]
pub struct OdometryEstimator {
    pose: PlanarPose,
    velocity: BodyVelocity,
    yaw_source: YawSource,
    last_gait: Option<GaitOdometry>,
    last_imu_yaw: Option<f64>,
    last_update: Option<Instant>,
    imu: Option<ImuYaw>,
}

impl OdometryEstimator {
    pub fn new(imu: Option<ImuYaw>) -> Self {
        Self {
            pose: PlanarPose {
                x_m: 0.0,
                y_m: 0.0,
                yaw_rad: 0.0,
            },
            velocity: BodyVelocity {
                x_mps: 0.0,
                y_mps: 0.0,
                yaw_radps: 0.0,
            },
            yaw_source: YawSource::Gait,
            last_gait: None,
            last_imu_yaw: None,
            last_update: None,
            imu,
        }
    }

    pub fn imu_mut(&mut self) -> Option<&mut ImuYaw> {
        self.imu.as_mut()
    }

    /// Advance to `now` with the latest gait odometry and build the message
    pub fn update(
        &mut self,
        gait: GaitOdometry,
        now: Instant,
        stamp: SystemTime,
    ) -> OdometryMessage {
        let (local, gait_yaw) = match self.last_gait {
            Some(last) => {
                let offset = Vector2::new(gait.x_m - last.x_m, gait.y_m - last.y_m);
                let local = Rotation2::new(-last.yaw_rad) * offset;
                let yaw = gait.yaw_rad - last.yaw_rad;
                if local.norm() <= MAX_GAIT_STEP_M && yaw.abs() <= MAX_GAIT_STEP_RAD {
                    (local, yaw)
                } else {
                    warn!(?last, ?gait, "Ignoring a jump in the gait odometry");
                    (Vector2::zeros(), 0.0)
                }
            }
            None => (Vector2::zeros(), 0.0),
        };
        self.last_gait = Some(gait);
        let dt = self
            .last_update
            .and_then(|last| now.checked_duration_since(last))
            .map(|dt| dt.as_secs_f64())
            .unwrap_or(0.0);
        self.last_update = Some(now);

        let imu_yaw = self.imu.as_ref().and_then(|imu| imu.yaw_at(now));
        let imu_change = imu_yaw
            .zip(self.last_imu_yaw)
            .map(|(now, before)| now - before)
            .filter(|change| change.abs() <= MAX_YAW_RATE_RAD_S * dt.max(0.05));
        self.last_imu_yaw = imu_yaw;
        let source = if imu_change.is_some() {
            YawSource::Imu
        } else {
            YawSource::Gait
        };
        if source != self.yaw_source {
            info!(?source, "Odometry yaw source changed");
            self.yaw_source = source;
        }
        let yaw_change = imu_change.unwrap_or(gait_yaw);

        let offset = Rotation2::new(self.pose.yaw_rad) * local;
        self.pose.x_m += offset.x;
        self.pose.y_m += offset.y;
        self.pose.yaw_rad += yaw_change;

        if dt > 0.0 && dt < 1.0 {
            let gain = dt / (VELOCITY_TIME_CONSTANT_S + dt);
            let blend = |current: f64, measured: f64| current + (measured - current) * gain;
            self.velocity = BodyVelocity {
                x_mps: blend(self.velocity.x_mps, local.x / dt),
                y_mps: blend(self.velocity.y_mps, local.y / dt),
                yaw_radps: blend(self.velocity.yaw_radps, yaw_change / dt),
            };
        } else if dt >= 1.0 {
            self.velocity = BodyVelocity {
                x_mps: 0.0,
                y_mps: 0.0,
                yaw_radps: 0.0,
            };
        }

        OdometryMessage {
            timestamp: stamp.into(),
            frame_id: "odom".to_owned(),
            child_frame_id: "hopper_body".to_owned(),
            pose: self.pose,
            velocity: self.velocity,
            yaw_source: source,
            tilt: self.imu.as_ref().and_then(|imu| imu.tilt_at(now)),
            walking: gait.walking,
        }
    }
}

/// Publish odometry until the process exits
///
/// `imu` is the face IMU's mounting and readings, None without an IMU.
pub async fn start_odometry_publisher(
    zenoh_session: Arc<Session>,
    config: &OdometryConfig,
    imu: Option<(&ImuConfig, watch::Receiver<Option<ImuReading>>)>,
    mut gait: watch::Receiver<GaitOdometry>,
) -> anyhow::Result<()> {
    let publisher = zenoh_session
        .declare_publisher(config.topic.clone())
        .await
        .map_err(HopperError::ZenohError)?;
    let rate_hz = if config.rate_hz.is_finite() {
        config.rate_hz.clamp(1.0, 50.0)
    } else {
        25.0
    };
    let min_gyro_calibration = config.min_gyro_calibration;
    let (imu_yaw, mut readings) = match imu {
        Some((imu_config, readings)) => (
            Some(ImuYaw::new(
                ImuMount::from_config(imu_config),
                min_gyro_calibration,
            )),
            Some(readings),
        ),
        None => (None, None),
    };
    info!(topic = %config.topic, rate_hz, imu = readings.is_some(), "Publishing odometry");
    let mut estimator = OdometryEstimator::new(imu_yaw);

    tokio::spawn(async move {
        let mut interval = tokio::time::interval(Duration::from_secs_f64(1.0 / rate_hz));
        interval.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        // gait pose at the previous IMU reading, to tell whether the body moved since
        let mut gait_at_last_reading = *gait.borrow();
        loop {
            tokio::select! {
                _ = interval.tick() => {
                    let message = estimator.update(*gait.borrow_and_update(), Instant::now(), SystemTime::now());
                    match serde_json::to_string(&message) {
                        Ok(json) => {
                            if let Err(error) = publisher.put(json).await {
                                error!("Failed to publish odometry: {error}");
                            }
                        }
                        Err(error) => error!("Failed to serialize odometry: {error}"),
                    }
                }
                changed = async { readings.as_mut().expect("guarded by the select").changed().await }, if readings.is_some() => {
                    if changed.is_err() {
                        warn!("IMU readings ended, odometry yaw comes from the gait");
                        readings = None;
                        continue;
                    }
                    let Some(reading) = *readings.as_mut().expect("checked above").borrow_and_update() else {
                        continue;
                    };
                    let gait_now = *gait.borrow();
                    let still = !gait_now.walking && gait_now == gait_at_last_reading;
                    gait_at_last_reading = gait_now;
                    if let Some(imu) = estimator.imu_mut() {
                        imu.sample(&reading, Instant::now(), still);
                    }
                }
            }
        }
    });
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::imu::{ImuCalibration, ImuQuaternion, ImuVector};
    use approx::assert_relative_eq;
    use nalgebra::{Matrix3, Rotation3, UnitQuaternion};

    /// The face IMU: its -Z points up, body +X along its +X
    fn face_mount() -> ImuMount {
        ImuMount::new([0.0, 0.0, -1.0], [1.0, 0.0, 0.0], 1.0)
    }

    /// Reading of an IMU mounted like `mount` on a body with orientation `body` (world from body)
    fn reading(
        mount: &ImuMount,
        body: UnitQuaternion<f64>,
        rate_deg_s: Vector3<f64>,
        gyro_calibration: u8,
    ) -> ImuReading {
        // columns are the body axes in the sensor frame
        let sensor_from_body = Matrix3::from_columns(&[mount.forward, mount.left, mount.up]);
        let body_from_sensor = Rotation3::from_matrix_unchecked(sensor_from_body.transpose());
        let world_from_sensor = body * UnitQuaternion::from_rotation_matrix(&body_from_sensor);
        let q = world_from_sensor.quaternion();
        ImuReading {
            orientation: ImuQuaternion {
                x: q.i as f32,
                y: q.j as f32,
                z: q.k as f32,
                w: q.w as f32,
            },
            linear_acceleration: ImuVector {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            angular_velocity: ImuVector {
                x: rate_deg_s.x as f32,
                y: rate_deg_s.y as f32,
                z: rate_deg_s.z as f32,
            },
            calibration: ImuCalibration {
                system: 0,
                gyro: gyro_calibration,
                accel: 0,
                mag: 0,
            },
        }
    }

    const IMU_PERIOD: Duration = Duration::from_millis(51);

    #[test]
    fn integrates_degrees_per_second_counterclockwise_for_an_upside_down_mount() {
        let mount = face_mount();
        let mut imu = ImuYaw::new(mount, 2);
        let start = Instant::now();
        // turning left at 30 °/s: the body's +Z rate, which is the sensor's -Z
        let turning = reading(
            &mount,
            UnitQuaternion::identity(),
            Vector3::new(0.0, 0.0, -30.0),
            3,
        );
        let mut now = start;
        for _ in 0..=40 {
            imu.sample(&turning, now, false);
            now += IMU_PERIOD;
        }
        let last = now - IMU_PERIOD;
        let yaw = imu.yaw_at(last).unwrap();
        assert_relative_eq!(yaw, (30.0f64 * 40.0 * 0.051).to_radians(), epsilon = 1e-4);
        // the sign override flips it
        let mut now = start;
        let mut flipped = ImuYaw::new(ImuMount::new([0.0, 0.0, -1.0], [1.0, 0.0, 0.0], -1.0), 2);
        for _ in 0..=20 {
            flipped.sample(&turning, now, false);
            now += IMU_PERIOD;
        }
        assert!(flipped.yaw_at(now - IMU_PERIOD).unwrap() < 0.0);
    }

    #[test]
    fn yaw_rate_follows_the_vertical_when_tilted() {
        let mount = face_mount();
        // nose down 20°, turning around the world vertical at 10 °/s
        let body = UnitQuaternion::from_axis_angle(&Vector3::y_axis(), 20f64.to_radians());
        let world_rate = Vector3::new(0.0, 0.0, 10.0);
        let sample = reading(&mount, body, Vector3::zeros(), 3);
        let up = sample.up_in_sensor_frame().map(f64::from);
        // world rate expressed in the sensor frame
        let q = &sample.orientation;
        let world_from_sensor = UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(
            q.w as f64, q.x as f64, q.y as f64, q.z as f64,
        ));
        let sensor_rate = world_from_sensor.inverse_transform_vector(&world_rate);
        let tilted = reading(&mount, body, sensor_rate, 3);
        assert_relative_eq!(yaw_rate(&tilted, &up), 10f64.to_radians(), epsilon = 1e-4);
    }

    #[test]
    fn extracts_roll_and_pitch() {
        let mount = face_mount();
        let check = |body: UnitQuaternion<f64>, roll: f64, pitch: f64| {
            let sample = reading(&mount, body, Vector3::zeros(), 3);
            let tilt = mount.tilt(sample.up_in_sensor_frame().map(f64::from));
            assert_relative_eq!(tilt.roll_rad, roll, epsilon = 1e-3);
            assert_relative_eq!(tilt.pitch_rad, pitch, epsilon = 1e-3);
        };
        check(UnitQuaternion::identity(), 0.0, 0.0);
        check(
            UnitQuaternion::from_axis_angle(&Vector3::y_axis(), 0.2),
            0.0,
            0.2,
        );
        check(
            UnitQuaternion::from_axis_angle(&Vector3::x_axis(), -0.15),
            -0.15,
            0.0,
        );
        // heading doesn't matter
        check(
            UnitQuaternion::from_axis_angle(&Vector3::z_axis(), 2.0)
                * UnitQuaternion::from_axis_angle(&Vector3::y_axis(), 0.1),
            0.0,
            0.1,
        );
    }

    #[test]
    fn the_captured_upright_packet_is_level() {
        let reading = ImuReading::from_packet(
            b"0.6721,-0.7404,-0.0074,-0.0045, -0.06,0.07,-0.09, 0.00,0.00,0.13, 0,3,0,0",
        )
        .unwrap();
        let tilt = face_mount().tilt(reading.up_in_sensor_frame().map(f64::from));
        assert!(
            tilt.roll_rad.abs() < 0.035 && tilt.pitch_rad.abs() < 0.035,
            "{tilt:?}"
        );
    }

    #[test]
    fn estimates_the_bias_while_standing_still() {
        let mount = face_mount();
        let mut imu = ImuYaw::new(mount, 2);
        // the sample at rest: 0.06 °/s on the sensor's Z, -0.06 °/s around the vertical
        let resting = reading(
            &mount,
            UnitQuaternion::identity(),
            Vector3::new(0.13, 0.19, 0.06),
            3,
        );
        let start = Instant::now();
        let mut now = start;
        for _ in 0..(60.0 / 0.051) as usize {
            imu.sample(&resting, now, true);
            now += IMU_PERIOD;
        }
        assert_relative_eq!(imu.bias(), -0.06f64.to_radians(), max_relative = 0.01);
        let settled = imu.yaw_at(now - IMU_PERIOD).unwrap();
        for _ in 0..(60.0 / 0.051) as usize {
            imu.sample(&resting, now, true);
            now += IMU_PERIOD;
        }
        // under 0.05° in the second minute
        let drift = imu.yaw_at(now - IMU_PERIOD).unwrap() - settled;
        assert!(drift.abs() < 0.05f64.to_radians(), "{}", drift.to_degrees());

        // walking doesn't touch the bias
        let bias = imu.bias();
        for _ in 0..100 {
            imu.sample(&resting, now, false);
            now += IMU_PERIOD;
        }
        assert_eq!(imu.bias(), bias);
    }

    #[test]
    fn needs_calibration_and_fresh_readings() {
        let mount = face_mount();
        let mut imu = ImuYaw::new(mount, 2);
        let uncalibrated = reading(&mount, UnitQuaternion::identity(), Vector3::zeros(), 1);
        let calibrated = reading(&mount, UnitQuaternion::identity(), Vector3::zeros(), 3);
        let start = Instant::now();
        let mut now = start;
        for _ in 0..20 {
            imu.sample(&uncalibrated, now, true);
            now += IMU_PERIOD;
        }
        assert_eq!(imu.yaw_at(now), None);
        imu.sample(&calibrated, now, true);
        assert_eq!(imu.yaw_at(now), None, "still warming up");
        for _ in 0..12 {
            now += IMU_PERIOD;
            imu.sample(&calibrated, now, true);
        }
        assert!(imu.yaw_at(now).is_some());
        assert!(imu.tilt_at(now).is_some());
        let later = now + Duration::from_millis(300);
        assert_eq!(imu.yaw_at(later), None);
        assert_eq!(imu.tilt_at(later), None);
    }

    fn gait(x_m: f64, y_m: f64, yaw_rad: f64) -> GaitOdometry {
        GaitOdometry {
            x_m,
            y_m,
            yaw_rad,
            walking: true,
        }
    }

    #[test]
    fn rotates_gait_translation_by_the_odometry_yaw() {
        let mut estimator = OdometryEstimator::new(None);
        let start = Instant::now();
        let stamp = SystemTime::now();
        estimator.update(gait(0.0, 0.0, 0.0), start, stamp);
        // turn left 90° in place, then walk 1 m forward in the gait frame
        estimator.update(
            gait(0.0, 0.0, 0.9),
            start + Duration::from_millis(40),
            stamp,
        );
        estimator.update(
            gait(0.0, 0.0, std::f64::consts::FRAC_PI_2),
            start + Duration::from_millis(80),
            stamp,
        );
        let message = estimator.update(
            gait(0.0, 0.4, std::f64::consts::FRAC_PI_2),
            start + Duration::from_millis(120),
            stamp,
        );
        assert_eq!(message.yaw_source, YawSource::Gait);
        assert_eq!(message.tilt, None);
        assert_relative_eq!(message.pose.yaw_rad, std::f64::consts::FRAC_PI_2);
        assert_relative_eq!(message.pose.x_m, 0.0, epsilon = 1e-12);
        assert_relative_eq!(message.pose.y_m, 0.4, epsilon = 1e-12);
        assert!(message.velocity.x_mps > 0.0);
    }

    #[test]
    fn switching_yaw_sources_never_jumps() {
        let mount = face_mount();
        let mut estimator = OdometryEstimator::new(Some(ImuYaw::new(mount, 2)));
        // the IMU says 20 °/s, the gait 40 °/s: they disagree on purpose
        let imu_turning = reading(
            &mount,
            UnitQuaternion::identity(),
            Vector3::new(0.0, 0.0, -20.0),
            3,
        );
        let imu_lost = reading(
            &mount,
            UnitQuaternion::identity(),
            Vector3::new(0.0, 0.0, -20.0),
            0,
        );
        let gait_rate = 40f64.to_radians();
        let start = Instant::now();
        let stamp = SystemTime::now();
        let mut last_yaw = 0.0;
        let mut sources = vec![];
        for tick in 0..200u32 {
            let now = start + Duration::from_millis(40) * tick;
            if tick % 5 != 4 {
                let calibrated = !(80..120).contains(&tick);
                let sample = if calibrated { &imu_turning } else { &imu_lost };
                estimator.imu_mut().unwrap().sample(sample, now, false);
            }
            let message =
                estimator.update(gait(0.0, 0.0, gait_rate * 0.04 * tick as f64), now, stamp);
            let change = message.pose.yaw_rad - last_yaw;
            assert!(
                change.abs() <= 45f64.to_radians() * 0.04,
                "tick {tick} jumped by {change}"
            );
            last_yaw = message.pose.yaw_rad;
            sources.push(message.yaw_source);
        }
        assert!(sources[60..80]
            .iter()
            .all(|source| *source == YawSource::Imu));
        assert!(sources[90..120]
            .iter()
            .all(|source| *source == YawSource::Gait));
        assert_eq!(sources[199], YawSource::Imu);
    }

    #[test]
    fn serializes_like_the_spec() {
        let message = OdometryEstimator::new(None).update(
            GaitOdometry::default(),
            Instant::now(),
            UNIX_EPOCH + Duration::new(1795893530, 123000000),
        );
        assert_eq!(
            serde_json::to_value(&message).unwrap(),
            serde_json::json!({
                "timestamp": {"seconds": 1795893530u64, "nanos": 123000000},
                "frame_id": "odom",
                "child_frame_id": "hopper_body",
                "pose": {"x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0},
                "velocity": {"x_mps": 0.0, "y_mps": 0.0, "yaw_radps": 0.0},
                "yaw_source": "gait",
                "tilt": null,
                "walking": false
            })
        );
        let with_tilt = OdometryMessage {
            tilt: Some(Tilt {
                roll_rad: 0.1,
                pitch_rad: -0.2,
            }),
            yaw_source: YawSource::Imu,
            ..message
        };
        let json = serde_json::to_value(&with_tilt).unwrap();
        assert_eq!(
            json["tilt"],
            serde_json::json!({"roll_rad": 0.1, "pitch_rad": -0.2})
        );
        assert_eq!(json["yaw_source"], "imu");
        let parsed: OdometryMessage = serde_json::from_value(json).unwrap();
        assert_eq!(parsed, with_tilt);
    }
}
