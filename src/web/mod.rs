//! Browser remote control
//!
//! Serves the web interface from `web/` (embedded at build time) and a WebSocket
//! that passes commands to the remote control loop in
//! [`crate::zenoh_remotes::remote_controller::simple_zenoh_controller`],
//! which the Steam Controller also uses.

mod api;
mod assets;
pub mod protocol;
mod server;

use crate::motion_controller::{BodyState, DanceMove};
use crate::navigation::NavigationTarget;
use crate::zenoh_remotes::remote_controller::WalkingConfigMsg;
use protocol::ControlStatus;
use std::time::Instant;
use tokio::sync::{mpsc, watch};

pub use server::start_web_server;

/// Commands for the remote control loop
#[derive(Debug, Clone)]
pub enum ControlCommand {
    /// See [`protocol::ClientMessage::Drive`]
    Drive {
        x: f32,
        y: f32,
        yaw: f32,
    },
    /// See [`protocol::ClientMessage::Pose`]
    Pose {
        x: f32,
        y: f32,
        z: f32,
        roll: f32,
        pitch: f32,
        yaw: f32,
    },
    Stop,
    NavigationStart {
        target: NavigationTarget,
        browser: watch::Receiver<Instant>,
    },
    BodyState(BodyState),
    WalkingConfig(WalkingConfigMsg),
    SpeedMode {
        fast: bool,
    },
    HeightOffset(f32),
    Dance(DanceMove),
    ComplianceSlope(u8),
    MotorSpeed(u16),
    /// Walking config, speed, body height and servo settings back to startup values
    ResetSettings,
}

/// Web server side of the link to the remote control loop
#[derive(Clone)]
pub struct WebLink {
    pub commands: mpsc::Sender<ControlCommand>,
    pub status: watch::Receiver<ControlStatus>,
}

/// Remote control loop side of the link to the web server
pub struct ControlLink {
    pub commands: mpsc::Receiver<ControlCommand>,
    pub status: watch::Sender<ControlStatus>,
}

pub fn control_link(initial_status: ControlStatus) -> (WebLink, ControlLink) {
    let (command_sender, command_receiver) = mpsc::channel(32);
    let (status_sender, status_receiver) = watch::channel(initial_status);
    (
        WebLink {
            commands: command_sender,
            status: status_receiver,
        },
        ControlLink {
            commands: command_receiver,
            status: status_sender,
        },
    )
}
