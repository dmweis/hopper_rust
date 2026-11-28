use anyhow::Result;
use clap::Parser;
use gilrs::Gilrs;
use hopper_rust::error::HopperError;
use hopper_rust::utilities::RateTracker;
use hopper_rust::zenoh_remotes::topic_consts::HOPPER_CONTROL_LOOP_RATE;
use hopper_rust::{hopper_body_config, logging, motion_controller};
use motion_controller::{
    gait::{GaitConfig, GaitType},
    visualizer::GroundType,
    walking::MoveCommand,
};
use nalgebra::Vector2;
use std::path::Path;
use std::{thread::sleep, time::Duration};
use tokio::sync::mpsc::channel;
use tracing::*;
use zenoh::config::Config as ZenohConfig;

/// Visualize Hopper
#[derive(Parser)]
#[command(author, version)]
struct Args {
    /// Sets path to body config file (.yaml)
    /// If unset uses default value.
    #[arg(long)]
    body_config: Option<String>,
    /// type of floor to draw in visualizer
    #[arg(short, long, default_value = "ChessBoard")]
    ground: GroundType,
    /// Walking gait. Can be cycled with the gamepad North button.
    #[arg(long, value_enum, default_value_t = GaitType::default())]
    gait: GaitType,
    /// Shift the body over the grounded feet
    #[arg(long)]
    balance: bool,
    /// Portion of the cycle each leg spends in the air relative to the gait. 0.5 to 1.0
    #[arg(long, default_value_t = 1.0)]
    swing_scale: f32,
    /// Portion of each swing end where the foot only moves vertically. 0.0 to 0.3
    #[arg(long, default_value_t = 0.0)]
    vertical_lift: f32,
    /// Sets the level of verbosity
    #[arg(short, long, action = clap::ArgAction::Count)]
    verbose: u8,

    /// Endpoints to connect to.
    #[clap(short = 'e', long)]
    connect: Vec<zenoh_config::EndPoint>,

    /// Endpoints to listen on.
    #[clap(long)]
    listen: Vec<zenoh_config::EndPoint>,
}

#[tokio::main]
async fn main() -> Result<()> {
    let args: Args = Args::parse();
    logging::setup_tracing(args.verbose);
    info!("Started main visualizer");

    let _config = args
        .body_config
        .map(|path| hopper_body_config::HopperConfig::load(Path::new(&path)))
        .unwrap_or_else(|| Ok(hopper_body_config::HopperConfig::default()))?;

    let mut zenoh_config = ZenohConfig::default();

    hopper_rust::configuration::apply_endpoints(&mut zenoh_config, &args.connect, &args.listen)?;

    let zenoh_session = zenoh::open(zenoh_config)
        .await
        .map_err(HopperError::ZenohError)?;
    // Session is cheaply cloneable in zenoh 1.x, but the rest of the code shares it as an Arc.
    let zenoh_session = std::sync::Arc::new(zenoh_session);

    let visualizer = motion_controller::visualizer::HopperVisualizer::new(args.ground);

    let motion_controller_rate_publisher = zenoh_session
        .declare_publisher(HOPPER_CONTROL_LOOP_RATE)
        .await
        .map_err(HopperError::ZenohError)?;

    let motion_controller_rate_reporter =
        RateTracker::new(Duration::from_secs(1), motion_controller_rate_publisher);

    let (_tx, rx) = channel(10);

    let mut motion_controller = motion_controller::MotionController::new(
        Box::new(visualizer),
        motion_controller_rate_reporter,
        rx,
        hopper_rust::imu::OrientationStatus::default(),
    )
    .await?;

    let mut gait = args.gait;
    motion_controller.set_gait(gait);
    motion_controller.set_gait_config(GaitConfig {
        balance: args.balance,
        swing_scale: args.swing_scale,
        vertical_lift: args.vertical_lift,
        ..Default::default()
    });

    // gamepad
    let mut gilrs = Gilrs::new().unwrap();
    loop {
        trace!("Read gamepad");
        while let Some(event) = gilrs.next_event() {
            if let gilrs::EventType::ButtonPressed(gilrs::Button::North, _) = event.event {
                gait = gait.next();
                info!("Switching gait to {:?}", gait);
                motion_controller.set_gait(gait);
            }
        }
        if let Some((_, gamepad)) = gilrs.gamepads().next() {
            if gamepad.is_connected() {
                let x = gamepad.value(gilrs::Axis::LeftStickY);
                let x = if x.abs() > 0.2 { x } else { 0.0 };
                // y direction needs to be inverted
                let y = -gamepad.value(gilrs::Axis::LeftStickX);
                let y = if y.abs() > 0.2 { y } else { 0.0 };

                let yaw = -gamepad.value(gilrs::Axis::RightStickX);
                let yaw = if yaw.abs() > 0.2 { yaw } else { 0.0 };

                if gamepad.is_pressed(gilrs::Button::South) {
                    info!("Settings desired state to Standing");
                    motion_controller.set_body_state(motion_controller::BodyState::Standing);
                }
                if gamepad.is_pressed(gilrs::Button::East) {
                    info!("Settings desired state to Grounded");
                    motion_controller.set_body_state(motion_controller::BodyState::Grounded);
                }

                let move_command =
                    MoveCommand::new(Vector2::new(0.06 * x, 0.06 * y), 10_f32.to_radians() * yaw);
                trace!("{:?}", move_command);
                motion_controller.set_command(move_command);
            }
        }
        sleep(Duration::from_millis(20));
    }
}
