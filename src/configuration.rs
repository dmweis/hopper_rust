use config::Config;
use serde::Deserialize;
use std::{path::PathBuf, str, sync::Once};
use tracing::*;
use zenoh::config::Config as ZenohConfig;

use crate::error::HopperError;

/// Use default config if no path is provided
pub fn get_configuration(config: &Option<PathBuf>) -> Result<HopperConfig, anyhow::Error> {
    let settings = if let Some(config) = config {
        info!("Using configuration from {:?}", config);
        Config::builder()
            .add_source(config::Environment::with_prefix("APP"))
            .add_source(config::File::with_name(
                config
                    .to_str()
                    .ok_or_else(|| anyhow::anyhow!("Failed to convert path"))?,
            ))
            .build()?
    } else {
        info!("Using dev configuration");
        Config::builder()
            .add_source(config::Environment::with_prefix("APP"))
            .add_source(config::File::with_name("config/settings"))
            .add_source(config::File::with_name("config/dev_settings"))
            .build()?
    };

    let config: HopperConfig = settings.try_deserialize()?;
    if !config.tts_service_config.azure_api_key.is_empty() {
        static WARN_DEPRECATED_KEY: Once = Once::new();
        WARN_DEPRECATED_KEY.call_once(|| {
            warn!("tts_service_config.azure_api_key is deprecated and ignored");
        });
    }

    Ok(config)
}

#[derive(Deserialize, Debug, Clone)]
pub struct HopperConfig {
    pub base: BaseConfig,
    pub tts_service_config: TtsServiceConfig,
    pub lidar: LidarConfig,
    pub zenoh: HopperZenohConfig,
    pub camera: CameraConfig,
    pub openai: HopperOpenAiConfig,
    pub imu: Option<ImuConfig>,
    /// Missing from older settings files, so it falls back to the defaults
    #[serde(default)]
    pub web: WebConfig,
    /// Missing from older settings files, so it falls back to the defaults
    #[serde(default)]
    pub mapping: MappingConfig,
    /// Missing from older settings files, so it falls back to the defaults
    #[serde(default)]
    pub odometry: OdometryConfig,
}

fn default_odometry_topic() -> String {
    "hopper/odometry/v1".to_string()
}

fn default_odometry_rate_hz() -> f64 {
    25.0
}

fn default_odometry_min_gyro_calibration() -> u8 {
    2
}

/// Dead reckoned body pose for the mapping service, see [`crate::odometry`]
#[derive(Deserialize, Debug, Clone)]
pub struct OdometryConfig {
    #[serde(default = "default_web_enabled")]
    pub enabled: bool,
    #[serde(default = "default_odometry_topic")]
    pub topic: String,
    /// Messages per second, 20 to 30 is what the mapping service expects
    #[serde(default = "default_odometry_rate_hz")]
    pub rate_hz: f64,
    /// Lowest BNO055 gyro calibration status (0 to 3) for taking yaw from the IMU.
    /// Below it yaw comes from the gait.
    #[serde(default = "default_odometry_min_gyro_calibration")]
    pub min_gyro_calibration: u8,
}

impl Default for OdometryConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            topic: default_odometry_topic(),
            rate_hz: default_odometry_rate_hz(),
            min_gyro_calibration: default_odometry_min_gyro_calibration(),
        }
    }
}

fn default_mapping_prefix() -> String {
    "hopper/lidar/mapping/v1".to_string()
}

/// The LiDAR mapping service, which runs as a separate process
#[derive(Deserialize, Debug, Clone)]
pub struct MappingConfig {
    #[serde(default = "default_web_enabled")]
    pub enabled: bool,
    /// Zenoh prefix of the mapping service's API, `service.prefix` in its settings
    #[serde(default = "default_mapping_prefix")]
    pub prefix: String,
}

impl Default for MappingConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            prefix: default_mapping_prefix(),
        }
    }
}

fn default_web_enabled() -> bool {
    true
}

fn default_web_listen() -> String {
    "0.0.0.0:8080".to_string()
}

/// Browser remote control served by the hopper binary
#[derive(Deserialize, Debug, Clone)]
pub struct WebConfig {
    #[serde(default = "default_web_enabled")]
    pub enabled: bool,
    /// Address and port to serve the web interface on
    #[serde(default = "default_web_listen")]
    pub listen: String,
}

impl Default for WebConfig {
    fn default() -> Self {
        Self {
            enabled: default_web_enabled(),
            listen: default_web_listen(),
        }
    }
}

#[derive(Deserialize, Debug, Clone)]
pub struct BaseConfig {
    pub dynamixel_port: String,
    pub face_port: String,
}

#[derive(Deserialize, Debug, Clone)]
pub struct TtsServiceConfig {
    /// Deprecated and ignored. Accepted for compatibility with existing configurations.
    #[serde(default)]
    pub azure_api_key: String,
    pub eleven_labs_api_key: String,
    pub cache_dir_path: Option<String>,
    pub audio_repository_path: Option<String>,
}

fn default_wakeword_topic_prefix() -> String {
    "wakeword".to_string()
}

/// Named like this because OpenAiConfig is already a type in the openai crate
#[derive(Deserialize, Debug, Clone)]
pub struct HopperOpenAiConfig {
    pub api_key: String,
    #[serde(default = "default_wakeword_topic_prefix")]
    pub wakeword_topic_prefix: String,
}

fn default_imu_up_axis() -> [f32; 3] {
    [0.0, 0.0, -1.0]
}

fn default_upside_down_angle_degrees() -> f32 {
    125.0
}

fn default_righted_angle_degrees() -> f32 {
    100.0
}

fn default_imu_forward_axis() -> [f32; 3] {
    [1.0, 0.0, 0.0]
}

fn default_imu_yaw_sign() -> f32 {
    1.0
}

fn default_imu_status_topic() -> String {
    "hopper/status/imu".to_string()
}

#[derive(Deserialize, Debug, Clone)]
pub struct ImuConfig {
    #[serde(rename = "serial_port")]
    legacy_serial_port: Option<String>,
    /// unit vector pointing up in the IMU frame when the robot is upright
    #[serde(default = "default_imu_up_axis")]
    pub up_axis: [f32; 3],
    /// tilt angle in degrees past which the robot counts as upside down
    #[serde(default = "default_upside_down_angle_degrees")]
    pub upside_down_angle_degrees: f32,
    /// tilt angle in degrees under which the robot counts as righted again
    #[serde(default = "default_righted_angle_degrees")]
    pub righted_angle_degrees: f32,
    #[serde(default = "default_imu_status_topic")]
    pub status_topic: String,
    /// Direction of Hopper's forward (+X) in the IMU frame. Only roll and pitch use it.
    /// Not verified on the robot.
    #[serde(default = "default_imu_forward_axis")]
    pub forward_axis: [f32; 3],
    /// Flips the IMU yaw rate if it turns out to run clockwise. 1 or -1.
    ///
    /// The yaw rate is the gyro rate around the measured up direction, which is counterclockwise
    /// whatever the mounting, so this should stay 1. Nobody has checked it on the robot yet.
    #[serde(default = "default_imu_yaw_sign")]
    pub yaw_sign: f32,
}

impl ImuConfig {
    pub(crate) fn face_up_axis(&self) -> [f32; 3] {
        if self.legacy_serial_port.as_deref() == Some("/dev/hopper_imu")
            && self.up_axis == [0.0, 0.0, 1.0]
        {
            info!("Using the face IMU up axis (-Z) for the legacy IMU configuration");
            default_imu_up_axis()
        } else {
            self.up_axis
        }
    }
}

#[derive(Deserialize, Debug, Clone)]
pub struct LidarConfig {
    pub serial_port: String,
    pub state_topic: String,
    pub point_cloud_topic: String,
    pub start_state_on: bool,
}

#[derive(Deserialize, Debug, Clone)]
pub struct HopperZenohConfig {
    pub connect: Vec<zenoh_config::EndPoint>,
    pub listen: Vec<zenoh_config::EndPoint>,
    pub config_path: Option<String>,
}

impl HopperZenohConfig {
    pub fn get_zenoh_config(&self) -> anyhow::Result<ZenohConfig> {
        let mut config = if let Some(conf_file) = &self.config_path {
            ZenohConfig::from_file(conf_file).map_err(HopperError::ZenohError)?
        } else {
            ZenohConfig::default()
        };
        apply_endpoints(&mut config, &self.connect, &self.listen)?;
        Ok(config)
    }
}

/// Override the connect/listen endpoints of a zenoh config.
///
/// Empty lists leave the corresponding setting untouched.
pub fn apply_endpoints(
    config: &mut ZenohConfig,
    connect: &[zenoh_config::EndPoint],
    listen: &[zenoh_config::EndPoint],
) -> anyhow::Result<()> {
    fn to_json(endpoints: &[zenoh_config::EndPoint]) -> anyhow::Result<String> {
        let endpoints: Vec<String> = endpoints.iter().map(|e| e.to_string()).collect();
        Ok(serde_json::to_string(&endpoints)?)
    }
    if !connect.is_empty() {
        config
            .insert_json5("connect/endpoints", &to_json(connect)?)
            .map_err(HopperError::ZenohError)?;
    }
    if !listen.is_empty() {
        config
            .insert_json5("listen/endpoints", &to_json(listen)?)
            .map_err(HopperError::ZenohError)?;
    }
    Ok(())
}

#[derive(Deserialize, Debug, Clone)]
pub struct CameraConfig {
    pub id: usize,
    pub image_topic: String,
    pub image_width: u32,
    pub image_height: u32,
}

#[cfg(test)]
mod tests {
    use super::*;

    static DEFAULT_CONFIG: &str = include_str!("../config/settings.yaml");

    fn deserialize_config(contents: &str) -> HopperConfig {
        Config::builder()
            .add_source(config::File::from_str(contents, config::FileFormat::Yaml))
            .build()
            .unwrap()
            .try_deserialize()
            .unwrap()
    }

    #[test]
    fn test_config() {
        let config = deserialize_config(DEFAULT_CONFIG);
        assert!(config.tts_service_config.azure_api_key.is_empty());
    }

    #[test]
    fn odometry_defaults_without_a_section() {
        let config = deserialize_config(DEFAULT_CONFIG);
        assert_eq!(config.odometry.topic, "hopper/odometry/v1");
        let without = DEFAULT_CONFIG.split("odometry:").next().unwrap().to_owned();
        let config = deserialize_config(&without);
        assert!(config.odometry.enabled);
        assert_eq!(config.odometry.topic, "hopper/odometry/v1");
        assert_eq!(config.odometry.rate_hz, 25.0);
        let imu = config.imu.unwrap();
        assert_eq!(imu.forward_axis, [1.0, 0.0, 0.0]);
        assert_eq!(imu.yaw_sign, 1.0);
    }

    #[test]
    fn test_config_with_legacy_tts_key() {
        let legacy_config = DEFAULT_CONFIG.replace(
            "tts_service_config:\n",
            "tts_service_config:\n  azure_api_key: old-key\n",
        );
        let config = deserialize_config(&legacy_config);
        assert_eq!(config.tts_service_config.azure_api_key, "old-key");
    }

    #[test]
    fn test_zenoh_config_endpoints() {
        let mut hopper_config = deserialize_config(DEFAULT_CONFIG);
        assert!(hopper_config.zenoh.connect.is_empty());
        let default_config = hopper_config.zenoh.get_zenoh_config().unwrap();
        let listen = default_config.get_json("listen/endpoints").unwrap();
        assert!(listen.contains("tcp/127.0.0.1:0"), "{listen}");

        hopper_config.zenoh.connect = vec!["tcp/localhost:7447".parse().unwrap()];
        let zenoh_config = hopper_config.zenoh.get_zenoh_config().unwrap();
        let connect = zenoh_config.get_json("connect/endpoints").unwrap();
        assert!(connect.contains("tcp/localhost:7447"), "{connect}");
    }
}
