//! BNO055 IMU readings streamed by the MCU that drives the face LEDs.

use std::{
    io::{self, Read},
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc,
    },
    thread::{self, JoinHandle},
    time::Duration,
};

use nalgebra::{Quaternion, UnitQuaternion, Vector3};
use serde::Serialize;
use serialport::TTYPort;
use tokio::{
    sync::watch,
    time::{timeout, Instant},
};
use tracing::*;
use zenoh::Session;

use crate::{configuration::ImuConfig, error::HopperError};

const MAX_PACKET_LENGTH: usize = 256;
const READING_TIMEOUT: Duration = Duration::from_secs(1);
const TELEMETRY_INTERVAL: Duration = Duration::from_millis(500);
const FILTER_ALPHA: f32 = 0.4;
const MIN_FILTERED_UP_NORM: f32 = 0.1;

#[derive(Serialize, Debug, Clone, Copy)]
pub struct ImuReading {
    pub orientation: ImuQuaternion,
    /// Linear acceleration with gravity removed, in m/s².
    pub linear_acceleration: ImuVector,
    pub angular_velocity: ImuVector,
    pub calibration: ImuCalibration,
}

#[derive(Serialize, Debug, Clone, Copy)]
pub struct ImuQuaternion {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub w: f32,
}

#[derive(Serialize, Debug, Clone, Copy)]
pub struct ImuVector {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

#[derive(Serialize, Debug, Clone, Copy)]
pub struct ImuCalibration {
    pub system: u8,
    pub gyro: u8,
    pub accel: u8,
    pub mag: u8,
}

impl ImuReading {
    pub(crate) fn from_packet(packet: &[u8]) -> Option<Self> {
        let mut fields = std::str::from_utf8(packet).ok()?.split(',');
        let mut measurements = [0.0_f32; 10];
        for value in &mut measurements {
            *value = fields.next()?.trim().parse().ok()?;
            if !value.is_finite() {
                return None;
            }
        }
        let mut calibration = [0_u8; 4];
        for value in &mut calibration {
            *value = fields.next()?.trim().parse().ok()?;
            if *value > 3 {
                return None;
            }
        }
        if fields.next().is_some() {
            return None;
        }

        let [x, y, z, w, ax, ay, az, gx, gy, gz] = measurements;
        // The BNO055 reports a unit quaternion rounded to four decimal places.
        let norm_squared = w * w + x * x + y * y + z * z;
        if !(0.95..=1.05).contains(&norm_squared) {
            return None;
        }
        let [system, gyro, accel, mag] = calibration;
        Some(Self {
            orientation: ImuQuaternion { x, y, z, w },
            linear_acceleration: ImuVector {
                x: ax,
                y: ay,
                z: az,
            },
            angular_velocity: ImuVector {
                x: gx,
                y: gy,
                z: gz,
            },
            calibration: ImuCalibration {
                system,
                gyro,
                accel,
                mag,
            },
        })
    }

    /// World up direction in the IMU frame, from the fused orientation
    pub(crate) fn up_in_sensor_frame(&self) -> Vector3<f32> {
        let ImuQuaternion { x, y, z, w } = self.orientation;
        let orientation = UnitQuaternion::new_normalize(Quaternion::new(w, x, y, z));
        orientation.inverse_transform_vector(&Vector3::z())
    }
}

#[derive(Clone, Debug, Default)]
pub struct OrientationStatus {
    upside_down: Arc<AtomicBool>,
}

impl OrientationStatus {
    pub fn is_upside_down(&self) -> bool {
        self.upside_down.load(Ordering::Relaxed)
    }

    fn set_upside_down(&self, upside_down: bool) {
        if self.upside_down.swap(upside_down, Ordering::Relaxed) != upside_down {
            if upside_down {
                warn!("IMU detected that hopper is upside down");
            } else {
                info!("IMU cleared the upside-down state");
            }
        }
    }
}

/// Compares the filtered world up direction to Hopper's up axis in the IMU frame.
struct TiltDetector {
    up_axis: Vector3<f32>,
    upside_down_angle: f32,
    righted_angle: f32,
    filtered_up: Option<Vector3<f32>>,
    upside_down: bool,
}

impl TiltDetector {
    fn new(config: &ImuConfig) -> Self {
        Self {
            up_axis: Vector3::from(config.face_up_axis()).normalize(),
            upside_down_angle: config.upside_down_angle_degrees.to_radians(),
            righted_angle: config.righted_angle_degrees.to_radians(),
            filtered_up: None,
            upside_down: false,
        }
    }

    fn process(&mut self, up: Vector3<f32>) -> bool {
        self.filtered_up = Some(match self.filtered_up {
            Some(previous) => previous.lerp(&up, FILTER_ALPHA),
            None => up,
        });
        if let Some(tilt) = self.tilt() {
            if self.upside_down {
                self.upside_down = tilt >= self.righted_angle;
            } else {
                self.upside_down = tilt > self.upside_down_angle;
            }
        }
        self.upside_down
    }

    fn tilt(&self) -> Option<f32> {
        self.filtered_up
            .filter(|up| up.norm() >= MIN_FILTERED_UP_NORM)
            .map(|up| up.angle(&self.up_axis))
    }

    fn reset(&mut self) {
        self.filtered_up = None;
        self.upside_down = false;
    }
}

/// The IMU is disabled by default. Set this env var to `1`/`true`/`yes`/`on` to enable it
/// (it also needs an `imu` section in the config).
pub const IMU_ENABLE_ENV_VAR: &str = "HOPPER_ENABLE_IMU";

/// Whether the IMU was enabled through [`IMU_ENABLE_ENV_VAR`]
pub fn imu_enabled_from_env() -> bool {
    is_enabled_flag(std::env::var(IMU_ENABLE_ENV_VAR).ok().as_deref())
}

fn is_enabled_flag(value: Option<&str>) -> bool {
    matches!(
        value
            .map(|value| value.trim().to_ascii_lowercase())
            .as_deref(),
        Some("1" | "true" | "yes" | "on")
    )
}

pub async fn start_imu_driver(
    config: &ImuConfig,
    mut readings: watch::Receiver<Option<ImuReading>>,
    zenoh_session: Arc<Session>,
) -> anyhow::Result<OrientationStatus> {
    let telemetry_publisher = zenoh_session
        .declare_publisher(config.status_topic.clone())
        .await
        .map_err(HopperError::ZenohError)?;
    let orientation_status = OrientationStatus::default();
    let mut detector = TiltDetector::new(config);

    tokio::spawn({
        let orientation_status = orientation_status.clone();
        async move {
            let mut next_telemetry = Instant::now();
            loop {
                match timeout(READING_TIMEOUT, readings.changed()).await {
                    Ok(Ok(())) => {}
                    Ok(Err(_)) => break,
                    Err(_) => {
                        if detector.filtered_up.is_some() {
                            warn!("Face IMU readings timed out");
                            detector.reset();
                            orientation_status.set_upside_down(false);
                        }
                        continue;
                    }
                }
                let Some(reading) = *readings.borrow_and_update() else {
                    continue;
                };
                let upside_down = detector.process(reading.up_in_sensor_frame());
                orientation_status.set_upside_down(upside_down);
                let now = Instant::now();
                if now >= next_telemetry {
                    next_telemetry = now + TELEMETRY_INTERVAL;
                    let telemetry = serde_json::json!({
                        "tilt_degrees": detector.tilt().map(f32::to_degrees),
                        "upside_down": upside_down,
                        "reading": reading,
                    });
                    if let Err(error) = telemetry_publisher.put(telemetry.to_string()).await {
                        error!("Failed to publish IMU telemetry: {error}");
                    }
                }
            }
            orientation_status.set_upside_down(false);
        }
    });

    Ok(orientation_status)
}

pub(crate) struct ImuSerialReader {
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl ImuSerialReader {
    pub(crate) fn spawn(port: TTYPort, sender: watch::Sender<Option<ImuReading>>) -> Self {
        let stop = Arc::new(AtomicBool::new(false));
        let reader_stop = stop.clone();
        let thread = thread::spawn(move || {
            if let Err(error) = read_imu_packets(port, &sender, &reader_stop) {
                warn!("Face IMU serial reader stopped: {error}");
            }
        });
        Self {
            stop,
            thread: Some(thread),
        }
    }
}

impl Drop for ImuSerialReader {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

fn read_imu_packets(
    mut port: impl Read,
    sender: &watch::Sender<Option<ImuReading>>,
    stop: &AtomicBool,
) -> io::Result<()> {
    let mut buffer = [0; MAX_PACKET_LENGTH];
    let mut packet = Vec::with_capacity(MAX_PACKET_LENGTH);
    while !stop.load(Ordering::Relaxed) && !sender.is_closed() {
        let bytes_read = match port.read(&mut buffer) {
            Ok(0) => return Err(io::Error::from(io::ErrorKind::UnexpectedEof)),
            Ok(bytes_read) => bytes_read,
            Err(error)
                if matches!(
                    error.kind(),
                    io::ErrorKind::TimedOut
                        | io::ErrorKind::Interrupted
                        | io::ErrorKind::WouldBlock
                ) =>
            {
                continue;
            }
            Err(error) => return Err(error),
        };
        for &byte in &buffer[..bytes_read] {
            if byte == b'\n' {
                if packet.len() < MAX_PACKET_LENGTH {
                    if let Some(reading) = ImuReading::from_packet(&packet) {
                        if sender.send(Some(reading)).is_err() {
                            return Ok(());
                        }
                    }
                }
                packet.clear();
            } else if packet.len() < MAX_PACKET_LENGTH {
                packet.push(byte);
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    const UPRIGHT_PACKET: &[u8] =
        b"0.6721,-0.7404,-0.0074,-0.0045, -0.06,0.07,-0.09, 0.00,0.00,0.13, 0,3,0,0\r\n";

    fn test_detector() -> TiltDetector {
        let config = serde_yaml::from_str::<ImuConfig>("{}").unwrap();
        TiltDetector::new(&config)
    }

    #[test]
    fn imu_flag_is_off_unless_explicitly_enabled() {
        assert!(!is_enabled_flag(None));
        assert!(!is_enabled_flag(Some("")));
        assert!(!is_enabled_flag(Some("0")));
        assert!(!is_enabled_flag(Some("false")));
        assert!(!is_enabled_flag(Some("nope")));
        assert!(is_enabled_flag(Some("1")));
        assert!(is_enabled_flag(Some("true")));
        assert!(is_enabled_flag(Some(" YES ")));
        assert!(is_enabled_flag(Some("on")));
    }

    #[test]
    fn parses_captured_face_imu_packet() {
        let reading = ImuReading::from_packet(UPRIGHT_PACKET).unwrap();
        assert_eq!(reading.orientation.x, 0.6721);
        assert_eq!(reading.orientation.w, -0.0045);
        assert_eq!(reading.linear_acceleration.z, -0.09);
        assert_eq!(reading.angular_velocity.z, 0.13);
        assert_eq!(reading.calibration.gyro, 3);
        let mut detector = test_detector();
        assert!(!detector.process(reading.up_in_sensor_frame()));
        assert!(detector.tilt().unwrap().to_degrees() < 2.0);
    }

    #[test]
    fn legacy_imu_config_uses_the_face_mounting_axis() {
        let config = serde_yaml::from_str::<ImuConfig>(
            "serial_port: /dev/hopper_imu\nup_axis: [0.0, 0.0, 1.0]",
        )
        .unwrap();
        let mut detector = TiltDetector::new(&config);
        let reading = ImuReading::from_packet(UPRIGHT_PACKET).unwrap();
        assert!(!detector.process(reading.up_in_sensor_frame()));

        let custom = serde_yaml::from_str::<ImuConfig>("up_axis: [0.0, 0.0, 1.0]").unwrap();
        assert_eq!(custom.face_up_axis(), [0.0, 0.0, 1.0]);
    }

    #[test]
    fn rejects_invalid_face_imu_packets() {
        for packet in [
            &b"0,0,0,0,0,0,0,0,0,0,0,0,0,0"[..],
            b"NaN,0,0,1,0,0,0,0,0,0,0,0,0,0",
            b"0,0,0,1,0,0,0,0,0,0,0,0,0,4",
            b"0,0,0,1,0,0,0,0,0,0,0,0,0",
            b"0,0,0,1,0,0,0,0,0,0,0,0,0,0,0",
        ] {
            assert!(ImuReading::from_packet(packet).is_none(), "{packet:?}");
        }
    }

    #[test]
    fn detects_inversion_and_righting_from_quaternions() {
        let mut detector = test_detector();
        let upright = ImuReading::from_packet(UPRIGHT_PACKET).unwrap();
        let inverted = ImuReading::from_packet(b"0,0,0,1,0,0,0,0,0,0,0,3,0,0").unwrap();
        assert!(!detector.process(upright.up_in_sensor_frame()));
        // One inverted reading should not trip the filter.
        assert!(!detector.process(inverted.up_in_sensor_frame()));
        for _ in 0..5 {
            detector.process(inverted.up_in_sensor_frame());
        }
        assert!(detector.upside_down);
        assert!(detector.tilt().unwrap().to_degrees() > 175.0);
        for _ in 0..5 {
            detector.process(upright.up_in_sensor_frame());
        }
        assert!(!detector.upside_down);
    }

    #[test]
    fn hysteresis_keeps_state_between_thresholds() {
        let mut detector = test_detector();
        detector.process(Vector3::z());
        let angle = 110.0_f32.to_radians();
        let between = Vector3::new(angle.sin(), 0.0, -angle.cos());
        for _ in 0..20 {
            assert!(detector.process(between));
        }
        for _ in 0..20 {
            detector.process(Vector3::x());
        }
        assert!(!detector.upside_down);
        for _ in 0..20 {
            assert!(!detector.process(between));
        }
    }
}
