//! LiDAR and high fives
//!
//! High fives need the LiDAR, and so does the mapping service while it's mapping
//! or localizing. Every remote goes through [`Sensors`] so the two switches stay
//! consistent.

use crate::error::HopperError;
use crate::high_five::HighFiveServiceController;
use crate::lidar::LidarServiceController;
use std::sync::{
    atomic::{AtomicBool, Ordering},
    Arc,
};
use tracing::*;
use zenoh::Session;

#[derive(Clone, Debug)]
pub struct Sensors {
    lidar: LidarServiceController,
    high_fives: HighFiveServiceController,
    /// Whether the mapping service is mapping or localizing
    mapping_active: Arc<AtomicBool>,
}

impl Sensors {
    pub fn new(lidar: LidarServiceController, high_fives: HighFiveServiceController) -> Self {
        Self {
            lidar,
            high_fives,
            mapping_active: Arc::new(AtomicBool::new(false)),
        }
    }

    pub fn lidar_active(&self) -> bool {
        self.lidar.is_active()
    }

    pub fn high_fives_active(&self) -> bool {
        self.high_fives.is_active()
    }

    /// Turning the LiDAR off also stops high fives
    pub fn set_lidar(&self, active: bool) {
        if !active {
            self.high_fives.set_active(false);
        }
        self.lidar.set_active(active);
    }

    /// Turning high fives on also turns the LiDAR on. Turning them off leaves the LiDAR running.
    pub fn set_high_fives(&self, active: bool) {
        if active {
            self.lidar.set_active(true);
        }
        self.high_fives.set_active(active);
    }

    /// For the remotes that have one switch for both: the Steam Controller and voice commands
    ///
    /// Turning high fives off also turns the LiDAR off, unless the mapping service is using it.
    pub fn set_high_fives_with_lidar(&self, active: bool) {
        self.set_high_fives(active);
        if !active && !self.mapping_active.load(Ordering::Relaxed) {
            self.lidar.set_active(false);
        }
    }

    /// Called when the mapping service starts or stops mapping, localizing or recording
    ///
    /// Starting turns the LiDAR on. Stopping turns it off unless high fives are on.
    pub fn set_mapping_active(&self, active: bool) {
        self.mapping_active.store(active, Ordering::Relaxed);
        if active {
            info!("Mapping service needs the LiDAR for mapping, localizing or recording, turning it on");
            self.lidar.set_active(true);
        } else if !self.high_fives_active() {
            info!("Mapping service no longer needs the LiDAR, turning it off");
            self.lidar.set_active(false);
        }
    }

    /// Turn the LiDAR on or off with messages ending in "on" or "off" on `topic`
    pub async fn listen_for_lidar_commands(
        &self,
        zenoh_session: Arc<Session>,
        topic: &str,
    ) -> anyhow::Result<()> {
        let subscriber = zenoh_session
            .declare_subscriber(topic)
            .await
            .map_err(HopperError::ZenohError)?;
        let sensors = self.clone();
        tokio::spawn(async move {
            while let Ok(sample) = subscriber.recv_async().await {
                info!("Received message on {}", sample.key_expr());
                match sample.payload().try_to_string() {
                    Ok(message) => {
                        info!("Message: {}", message);
                        let active = message.to_lowercase().ends_with("on");
                        info!(active, "Setting lidar from zenoh");
                        sensors.set_lidar(active);
                    }
                    Err(_) => warn!("Failed to parse message: {:?}", sample.payload()),
                }
            }
        });
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sensors() -> Sensors {
        Sensors::new(
            LidarServiceController::default(),
            HighFiveServiceController::default(),
        )
    }

    #[test]
    fn high_fives_need_the_lidar() {
        let sensors = sensors();
        sensors.set_high_fives(true);
        assert!(sensors.lidar_active());
        assert!(sensors.high_fives_active());

        sensors.set_high_fives(false);
        assert!(sensors.lidar_active());
        assert!(!sensors.high_fives_active());

        sensors.set_high_fives(true);
        sensors.set_lidar(false);
        assert!(!sensors.lidar_active());
        assert!(!sensors.high_fives_active());

        sensors.set_lidar(true);
        assert!(sensors.lidar_active());
        assert!(!sensors.high_fives_active());
    }

    #[test]
    fn single_switch_keeps_the_lidar_for_mapping() {
        let sensors = sensors();
        sensors.set_high_fives_with_lidar(true);
        sensors.set_high_fives_with_lidar(false);
        assert!(!sensors.lidar_active());

        sensors.set_mapping_active(true);
        sensors.set_high_fives_with_lidar(true);
        sensors.set_high_fives_with_lidar(false);
        assert!(sensors.lidar_active());
    }

    #[test]
    fn mapping_turns_the_lidar_on_and_off() {
        let sensors = sensors();
        sensors.set_mapping_active(true);
        assert!(sensors.lidar_active());
        sensors.set_mapping_active(false);
        assert!(!sensors.lidar_active());

        sensors.set_high_fives(true);
        sensors.set_mapping_active(true);
        sensors.set_mapping_active(false);
        assert!(sensors.lidar_active());
        assert!(sensors.high_fives_active());
    }
}
