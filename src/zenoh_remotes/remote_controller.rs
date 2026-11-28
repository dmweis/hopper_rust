use crate::body_controller::motor_controller::{HexapodCompliance, HexapodMotorSpeed};
use crate::error::HopperResult;
use crate::face_tracking::{LookAngles, LookReceiver};
use crate::hexapod::{HexapodTypes, LegFlags, TripodLegType};
use crate::ioc_container::IocContainer;
use crate::mapping_client::MappingClient;
use crate::motion_controller::gait::{GaitConfig, GaitType};
use crate::motion_controller::phoenix::PhoenixGaitTable;
use crate::motion_controller::walking::{
    DEFAULT_STEP_DISTANCE, DEFAULT_STEP_HEIGHT, DEFAULT_STEP_TIME, FAST_STEP_DISTANCE,
    FAST_STEP_TIME,
};
use crate::motion_controller::{self, SingleLegCommand};
use crate::navigation::{Navigation, NavigationPhase, NavigationUpdate, PlanReply};
use crate::sensors::Sensors;
use crate::speech::SpeechService;
use crate::web::protocol::{ControlStatus, Driver, DRIVE_TIMEOUT_MS};
use crate::web::{ControlCommand, ControlLink};
use crate::zenoh_remotes::topic_consts::{
    BODY_MOTOR_SPEED_SUBSCRIBER, COMPLIANCE_SLOPE_SUBSCRIBER, HOPPER_WALKING_CONFIG_PUBLISHER,
    REMOTE_CONTROL_SUBSCRIBER, STANCE_SUBSCRIBER, WALKING_CONFIG_SUBSCRIBER,
};
use crate::{error::HopperError, motion_controller::walking::MoveCommand};
use chrono::{DateTime, Utc};
#[cfg(feature = "gilrs")]
use gilrs::{GilrsBuilder, PowerInfo};
use nalgebra::{UnitQuaternion, Vector2, Vector3};
use serde::{Deserialize, Serialize};
use std::time::{Duration, Instant};
use std::{collections::BTreeMap, sync::Arc};
#[cfg(feature = "gilrs")]
use tokio::sync::mpsc::{channel, Receiver, Sender};
use tracing::*;

pub enum ScheduledCommand {
    MoveCommand(MoveCommand),
    WaitCommand(Duration),
}

pub struct MoveService {
    sender: tokio::sync::mpsc::Sender<MoveCommand>,
    scheduled_sender: tokio::sync::mpsc::Sender<ScheduledCommand>,
}

impl MoveService {
    pub fn new() -> (Self, tokio::sync::mpsc::Receiver<MoveCommand>) {
        let (sender, receiver) = tokio::sync::mpsc::channel(10);
        let (scheduled_sender, mut scheduled_receiver) = tokio::sync::mpsc::channel(10);

        tokio::spawn({
            let command_sender = sender.clone();
            async move {
                while let Some(command) = scheduled_receiver.recv().await {
                    match command {
                        ScheduledCommand::MoveCommand(move_command) => {
                            info!("Executing scheduled move command {:?}", move_command);
                            command_sender.send(move_command).await.unwrap();
                        }
                        ScheduledCommand::WaitCommand(time) => {
                            info!("Executing scheduled sleep {:?}", time);
                            tokio::time::sleep(time).await
                        }
                    }
                }
            }
        });

        (
            Self {
                sender,
                scheduled_sender,
            },
            receiver,
        )
    }

    pub async fn send_move(&self, command: MoveCommand) -> anyhow::Result<()> {
        self.sender.send(command).await?;
        Ok(())
    }

    pub async fn schedule_move(&self, command: ScheduledCommand) -> anyhow::Result<()> {
        self.scheduled_sender.send(command).await?;
        Ok(())
    }
}

/// Robot stops walking if the web remote is quiet for this long while driving
const WEB_DRIVE_TIMEOUT: Duration = Duration::from_millis(DRIVE_TIMEOUT_MS);
/// Web remote can't drive for this long after the Steam Controller moved the robot
const GAMEPAD_PRIORITY: Duration = Duration::from_secs(1);
/// Compliance slope and motor speed set in `bin/hopper.rs` at startup
pub const STARTUP_COMPLIANCE_SLOPE: u8 = 64;
pub const STARTUP_MOTOR_SPEED: u16 = 1023;

/// Remote control loop for the Steam Controller, zenoh topics and the web remote
pub async fn simple_zenoh_controller(
    motion_controller: &mut motion_controller::MotionController,
    zenoh_session: Arc<zenoh::Session>,
    mut move_command_receiver: tokio::sync::mpsc::Receiver<MoveCommand>,
    web_link: ControlLink,
    mapping: Option<MappingClient>,
    sensors: Sensors,
    mut face_look: LookReceiver,
) -> anyhow::Result<()> {
    let ControlLink {
        commands: mut web_commands,
        status: control_status,
    } = web_link;
    info!("Starting simple zenoh controller");
    let stance_subscriber = zenoh_session
        .declare_subscriber(STANCE_SUBSCRIBER)
        .await
        .map_err(HopperError::ZenohError)?;

    let gamepad_subscriber = zenoh_session
        .declare_subscriber(REMOTE_CONTROL_SUBSCRIBER)
        .await
        .map_err(HopperError::ZenohError)?;

    let walking_config_subscriber = zenoh_session
        .declare_subscriber(WALKING_CONFIG_SUBSCRIBER)
        .await
        .map_err(HopperError::ZenohError)?;

    let compliance_slope_subscriber = zenoh_session
        .declare_subscriber(COMPLIANCE_SLOPE_SUBSCRIBER)
        .await
        .map_err(HopperError::ZenohError)?;

    let body_motor_speed_subscriber = zenoh_session
        .declare_subscriber(BODY_MOTOR_SPEED_SUBSCRIBER)
        .await
        .map_err(HopperError::ZenohError)?;

    #[cfg(feature = "gilrs")]
    let mut controller_reader = start_controller_reader();

    let mut last_gamepad_message: Option<InputMessage> = None;

    let mut gamepad_controller = GamepadController::default();
    gamepad_controller
        .publish_walking_config(&zenoh_session)
        .await?;

    let motion_status = motion_controller.status_receiver();
    // plans come back from the mapping service while the loop keeps ticking
    let (plan_sender, mut plan_replies) = tokio::sync::mpsc::channel::<PlanReply>(4);
    let mut web_watchdog = tokio::time::interval(Duration::from_millis(50));
    web_watchdog.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);

    loop {
        tokio::select! {
            sample = stance_subscriber.recv_async() => {
                trace!("got new message");
                let sample = sample.map_err(HopperError::ZenohError)?;
                gamepad_controller.stop_navigation(motion_controller);
                handle_stance_command(sample, motion_controller).await?;
            }
            sample = compliance_slope_subscriber.recv_async() => {
                let sample = sample.map_err(HopperError::ZenohError)?;
                handle_compliance_slope_command(sample, motion_controller).await?;
            }
            sample = body_motor_speed_subscriber.recv_async() => {
                let sample = sample.map_err(HopperError::ZenohError)?;
                handle_body_motor_speed_command(sample, motion_controller).await?;
            }
            sample = walking_config_subscriber.recv_async() => {
                let sample = sample.map_err(HopperError::ZenohError)?;
                gamepad_controller.stop_navigation(motion_controller);
                gamepad_controller.handle_walking_config_update(sample).await?;
                gamepad_controller.apply_walking_config(motion_controller);
                gamepad_controller.publish_walking_config(&zenoh_session).await?;
            }
            Some(command) = web_commands.recv() => {
                if let ControlCommand::NavigationStart { target, browser } = command {
                    let now = Instant::now();
                    let ready = motion_status.borrow().navigation_ready
                        && !sensors.high_fives_active()
                        && gamepad_controller.web_last_command.is_none()
                        && !gamepad_controller.gamepad_has_priority()
                        && !motion_controller.get_command().should_move();
                    let observation = if sensors.lidar_active() {
                        mapping.as_ref().and_then(|mapping| mapping.navigation(now))
                    } else {
                        None
                    };
                    gamepad_controller.navigation.start(target, browser, observation, ready, now);
                    if gamepad_controller.navigation.active() && ready {
                        motion_controller.clear_single_leg_command();
                        motion_controller.set_transformation(gamepad_controller.neutral_translation(), Default::default());
                    }
                    request_plan(&mut gamepad_controller.navigation, mapping.as_ref(), &plan_sender, now);
                } else {
                    gamepad_controller.stop_navigation(motion_controller);
                    if gamepad_controller.handle_web_command(command, motion_controller) {
                        gamepad_controller.publish_walking_config(&zenoh_session).await?;
                    }
                }
            }
            _ = web_watchdog.tick() => {
                gamepad_controller.check_web_timeout(motion_controller);
                if gamepad_controller.navigation.active() {
                    let now = Instant::now();
                    let observation = if sensors.lidar_active() {
                        mapping.as_ref().and_then(|mapping| mapping.navigation(now))
                    } else {
                        None
                    };
                    let ready = motion_status.borrow().navigation_ready && !sensors.high_fives_active();
                    match gamepad_controller.navigation.tick(observation, ready, now) {
                        Some(NavigationUpdate::Walk(command, deadline)) => {
                            motion_controller.set_navigation_command(command, deadline);
                        }
                        Some(NavigationUpdate::Stop) => motion_controller.set_command(MoveCommand::default()),
                        None => {}
                    }
                    request_plan(&mut gamepad_controller.navigation, mapping.as_ref(), &plan_sender, now);
                }
            }
            Some(reply) = plan_replies.recv() => {
                if let Some(NavigationUpdate::Stop) = gamepad_controller.navigation.plan_reply(reply) {
                    motion_controller.set_command(MoveCommand::default());
                }
            }
            gamepad_message = gamepad_subscriber.recv_async() => {
                trace!("got new gamepad message");
                let gamepad_message = gamepad_message.map_err(HopperError::ZenohError)?;
                gamepad_controller.handle_gamepad_command_zenoh(gamepad_message, motion_controller, &mut last_gamepad_message).await?;
            }
            controller_message = async {
                #[cfg(feature = "gilrs")]
                { controller_reader.recv().await }
                #[cfg(not(feature = "gilrs"))]
                { std::future::pending::<Option<InputMessage>>().await }
            } => {
                trace!("got new controller message");
                if let Some(controller_message) = controller_message {
                    gamepad_controller.handle_gamepad_command(controller_message, motion_controller, &mut last_gamepad_message).await?;
                }
            }
            move_command = move_command_receiver.recv() => {
                if let Some(move_command) = move_command {
                    gamepad_controller.stop_navigation(motion_controller);
                    motion_controller.set_command(move_command);
                }
            }
            Some(()) = look_changed(&mut face_look) => {
                let look = *face_look.borrow_and_update();
                gamepad_controller.set_face_look(look, motion_controller);
            }
            _ = tokio::signal::ctrl_c() => {
                info!("Got ctrl-c");
                break;
            }
        }
        let status = gamepad_controller.control_status();
        control_status.send_if_modified(|current| {
            let changed = *current != status;
            if changed {
                *current = status;
            }
            changed
        });
    }
    info!("Exiting control loop");
    Ok(())
}

/// Send the plan query navigation wants, if any. The reply comes back through `replies`.
fn request_plan(
    navigation: &mut Navigation,
    mapping: Option<&MappingClient>,
    replies: &tokio::sync::mpsc::Sender<PlanReply>,
    now: Instant,
) {
    let Some(query) = navigation.plan_request(now) else {
        return;
    };
    let replies = replies.clone();
    let mapping = mapping.cloned();
    tokio::spawn(async move {
        let result = match mapping {
            Some(mapping) => mapping.plan(&query.request).await,
            None => Err(crate::mapping_client::MappingError {
                code: "unreachable".to_owned(),
                message: "the mapping client is disabled".to_owned(),
            }),
        };
        let _ = replies
            .send(PlanReply {
                id: query.id,
                result,
            })
            .await;
    });
}

/// Waits for face tracking to move the head, or forever once face tracking is gone
async fn look_changed(receiver: &mut LookReceiver) -> Option<()> {
    if receiver.changed().await.is_ok() {
        return Some(());
    }
    std::future::pending().await
}

async fn handle_stance_command(
    message: zenoh::sample::Sample,
    controller: &mut motion_controller::MotionController,
) -> anyhow::Result<()> {
    let command: String = message.payload().try_to_string()?.into_owned();
    if &command.to_lowercase() == "stand" {
        controller.set_body_state(motion_controller::BodyState::Standing);
    } else if &command.to_lowercase() == "ground" {
        controller.set_body_state(motion_controller::BodyState::Grounded);
    } else if &command.to_lowercase() == "folded" {
        controller.set_body_state(motion_controller::BodyState::Folded);
    } else if &command.to_lowercase() == "happy" {
        controller.start_sequence(motion_controller::DanceMove::HappyDance);
    } else if &command.to_lowercase() == "wave" {
        controller.start_sequence(motion_controller::DanceMove::WaveHi);
    } else if &command.to_lowercase() == "random" {
        controller.start_sequence(motion_controller::DanceMove::Random);
    } else if &command.to_lowercase() == "roar" {
        controller.start_sequence(motion_controller::DanceMove::Roar);
    } else if &command.to_lowercase() == "sad_emote" {
        controller.start_sequence(motion_controller::DanceMove::SadEmote);
    } else if &command.to_lowercase() == "combat_cry" {
        controller.start_sequence(motion_controller::DanceMove::CombatCry);
    } else if &command.to_lowercase() == "panic" {
        controller.start_sequence(motion_controller::DanceMove::PanicSquirm);
    } else {
        error!("Unknown command {}", command);
    }
    Ok(())
}

async fn handle_compliance_slope_command(
    message: zenoh::sample::Sample,
    controller: &mut motion_controller::MotionController,
) -> anyhow::Result<()> {
    let command: String = message.payload().try_to_string()?.into_owned();
    let command: HexapodCompliance = serde_json::from_str(&command)?;
    controller.set_body_compliance_slpe(command);
    Ok(())
}

async fn handle_body_motor_speed_command(
    message: zenoh::sample::Sample,
    controller: &mut motion_controller::MotionController,
) -> anyhow::Result<()> {
    let command: String = message.payload().try_to_string()?.into_owned();
    let command: HexapodMotorSpeed = serde_json::from_str(&command)?;
    controller.set_body_motor_speed(command);
    Ok(())
}

#[derive(Debug)]
struct GamepadController {
    walking_config: WalkingConfig,
    single_leg_foot: LegFlags,
    feet_iterator: std::iter::Cycle<std::vec::IntoIter<LegFlags>>,
    height_offset: f32,
    last_gamepad_event_time: DateTime<Utc>,
    fast_walking: bool,
    /// When the web remote last sent a drive or pose command, `None` while it isn't driving
    web_last_command: Option<Instant>,
    navigation: Navigation,
    /// When the Steam Controller last moved the robot
    gamepad_last_motion: Option<Instant>,
    compliance_slope: u8,
    motor_speed: u16,
    /// Where face tracking wants the body to look, `None` while it's off
    face_look: Option<LookAngles>,
    /// The web remote is posing the body, face tracking waits until it stops
    web_posing: bool,
    /// The Steam Controller is posing the body or moving a leg, face tracking waits until it stops
    gamepad_posing: bool,
}

impl Default for GamepadController {
    fn default() -> Self {
        let feet_iterator = vec![
            LegFlags::LEFT_FRONT,
            LegFlags::RIGHT_FRONT,
            LegFlags::LEFT_MIDDLE,
            LegFlags::RIGHT_MIDDLE,
            LegFlags::LEFT_REAR,
            LegFlags::RIGHT_REAR,
            LegFlags::MIDDLE,
            LegFlags::LRL_TRIPOD,
            LegFlags::RLR_TRIPOD,
        ]
        .into_iter()
        .cycle();

        Self {
            walking_config: WalkingConfig::default(),
            single_leg_foot: LegFlags::LEFT_FRONT,
            feet_iterator,
            height_offset: 0.0,
            last_gamepad_event_time: Utc::now(),
            fast_walking: false,
            web_last_command: None,
            navigation: Navigation::default(),
            gamepad_last_motion: None,
            compliance_slope: STARTUP_COMPLIANCE_SLOPE,
            motor_speed: STARTUP_MOTOR_SPEED,
            face_look: None,
            web_posing: false,
            gamepad_posing: false,
        }
    }
}

/// Status before the remote control loop starts, for [`crate::web::control_link`]
pub fn initial_control_status() -> ControlStatus {
    GamepadController::default().control_status()
}

impl GamepadController {
    fn control_status(&self) -> ControlStatus {
        let gamepad_moving = self
            .gamepad_last_motion
            .is_some_and(|time| time.elapsed() < GAMEPAD_PRIORITY);
        let driver = if self.navigation.active() {
            Driver::Navigation
        } else if self.web_last_command.is_some() {
            Driver::Web
        } else if gamepad_moving {
            Driver::Gamepad
        } else {
            Driver::Idle
        };
        ControlStatus {
            walking: self.walking_config.to_msg(),
            fast_walking: self.fast_walking,
            height_offset_m: self.height_offset,
            driver,
            navigation: self.navigation.status.clone(),
            compliance_slope: self.compliance_slope,
            motor_speed: self.motor_speed,
        }
    }

    fn gamepad_has_priority(&self) -> bool {
        self.gamepad_last_motion
            .is_some_and(|time| time.elapsed() < GAMEPAD_PRIORITY)
    }

    /// Send gait and gait config to the motion controller. Only sends changes.
    fn apply_walking_config(&self, controller: &mut motion_controller::MotionController) {
        controller.set_gait(self.walking_config.gait);
        controller.set_gait_config(self.walking_config.gait_config);
    }

    fn set_fast_walking(&mut self, fast: bool) {
        self.fast_walking = fast;
        if fast {
            self.walking_config.max_step_distance_m = FAST_STEP_DISTANCE;
            self.walking_config.step_time = FAST_STEP_TIME;
        } else {
            self.walking_config.max_step_distance_m = DEFAULT_STEP_DISTANCE;
            self.walking_config.step_time = DEFAULT_STEP_TIME;
        }
    }

    fn move_command(&self, x: f32, y: f32, yaw: f32) -> MoveCommand {
        MoveCommand::with_optional_fields(
            Vector2::new(x, y),
            yaw,
            self.walking_config.step_time,
            self.walking_config.step_height_m,
            self.walking_config.aggressive_leg_lift,
        )
    }

    /// Body translation for standing at the current height offset
    fn neutral_translation(&self) -> Vector3<f32> {
        Vector3::new(0.0, 0.0, -self.height_offset)
    }

    fn stop_navigation(&mut self, controller: &mut motion_controller::MotionController) {
        if self.navigation.stop(NavigationPhase::Stopped) {
            controller.set_command(MoveCommand::default());
        }
    }

    /// Body rotation while not posing: looking at a face, or straight ahead
    fn neutral_rotation(&self) -> UnitQuaternion<f32> {
        self.face_look
            .map(|look| look.body_rotation())
            .unwrap_or_default()
    }

    /// Face tracking moved the head
    fn set_face_look(
        &mut self,
        look: Option<LookAngles>,
        controller: &mut motion_controller::MotionController,
    ) {
        self.face_look = look;
        // remotes posing the body win over face tracking
        if !self.web_posing && !self.gamepad_posing {
            controller.set_transformation(self.neutral_translation(), self.neutral_rotation());
        }
    }

    /// Stop walking and go back to the neutral pose
    fn stop_web(&mut self, controller: &mut motion_controller::MotionController) {
        self.web_last_command = None;
        self.web_posing = false;
        controller.clear_single_leg_command();
        controller.set_transformation(self.neutral_translation(), self.neutral_rotation());
        controller.set_command(self.move_command(0.0, 0.0, 0.0));
    }

    /// Dead man's switch: stop if the web remote stopped sending while driving
    fn check_web_timeout(&mut self, controller: &mut motion_controller::MotionController) {
        if self
            .web_last_command
            .is_some_and(|time| time.elapsed() > WEB_DRIVE_TIMEOUT)
        {
            warn!("Web remote stopped sending drive commands. Stopping");
            self.stop_web(controller);
        }
    }

    /// Returns true if the walking config changed
    fn handle_web_command(
        &mut self,
        command: ControlCommand,
        controller: &mut motion_controller::MotionController,
    ) -> bool {
        // NaN and out of range stick values become 0 and the range limits
        fn stick(value: f32) -> f32 {
            if value.is_finite() {
                value.clamp(-1.0, 1.0)
            } else {
                0.0
            }
        }

        match command {
            ControlCommand::NavigationStart { .. } => unreachable!("handled by the control loop"),
            ControlCommand::Drive { x, y, yaw } => {
                if self.gamepad_has_priority() {
                    return false;
                }
                let step = self.walking_config.max_step_distance_m;
                let yaw_rate = self.walking_config.max_yaw_rate_deg.to_radians();
                if self.web_last_command.is_none() {
                    info!("Web remote driving");
                }
                controller.clear_single_leg_command();
                controller.set_transformation(self.neutral_translation(), self.neutral_rotation());
                self.web_posing = false;
                controller.set_command(self.move_command(
                    stick(x) * step,
                    stick(y) * step,
                    stick(yaw) * yaw_rate,
                ));
                self.web_last_command = Some(Instant::now());
            }
            ControlCommand::Pose {
                x,
                y,
                z,
                roll,
                pitch,
                yaw,
            } => {
                if self.gamepad_has_priority() {
                    return false;
                }
                // same ranges and directions as the Steam Controller pose modes
                // (the translation moves the feet, so it's opposite to the body)
                let translation = Vector3::new(-stick(x), -stick(y), -stick(z)) * 0.05
                    + self.neutral_translation();
                let rotation = UnitQuaternion::from_euler_angles(
                    (stick(roll) * 10.0).to_radians(),
                    -(stick(pitch) * 10.0).to_radians(),
                    (stick(yaw) * 10.0).to_radians(),
                );
                controller.clear_single_leg_command();
                controller.set_command(self.move_command(0.0, 0.0, 0.0));
                controller.set_transformation(translation, rotation);
                self.web_posing = true;
                self.web_last_command = Some(Instant::now());
            }
            ControlCommand::Stop => {
                info!("Web remote stop");
                self.stop_web(controller);
            }
            ControlCommand::BodyState(state) => {
                info!(?state, "Web remote setting body state");
                controller.set_body_state(state);
            }
            ControlCommand::WalkingConfig(config) => {
                let previous_gait = self.walking_config.gait;
                let previous_balance = self.walking_config.gait_config.balance;
                // the web server checks gait tables first and tells the browser
                for error in self.walking_config.update_from_msg(config) {
                    error!(%error, "Rejected walking config from web remote");
                }
                // speak like the Steam Controller does for the same changes
                let mut announcements = vec![];
                if self.walking_config.gait != previous_gait {
                    announcements.push(gait_announcement(self.walking_config.gait));
                }
                if self.walking_config.gait_config.balance != previous_balance {
                    announcements.push(balance_announcement(
                        self.walking_config.gait_config.balance,
                    ));
                }
                if !announcements.is_empty() {
                    announce(announcements.join(" "));
                }
                info!(
                    "Web remote updated walking config: {:?}",
                    self.walking_config
                );
                self.apply_walking_config(controller);
                return true;
            }
            ControlCommand::SpeedMode { fast } => {
                info!(fast, "Web remote setting walking speed");
                if fast != self.fast_walking {
                    announce(speed_announcement(fast));
                }
                self.set_fast_walking(fast);
                return true;
            }
            ControlCommand::HeightOffset(height_offset) => {
                self.set_height_offset(height_offset, controller);
                info!("Web remote set height offset to {}", self.height_offset);
            }
            ControlCommand::Dance(dance) => {
                info!(?dance, "Web remote starting dance");
                controller.start_sequence(dance);
            }
            ControlCommand::ComplianceSlope(slope) => {
                info!(slope, "Web remote setting compliance slope");
                self.set_compliance_slope(slope, controller);
            }
            ControlCommand::MotorSpeed(speed) => {
                info!(speed, "Web remote setting motor speed");
                self.set_motor_speed(speed, controller);
            }
            ControlCommand::ResetSettings => {
                info!("Web remote resetting settings to defaults");
                self.walking_config = WalkingConfig::default();
                self.fast_walking = false;
                self.apply_walking_config(controller);
                self.set_height_offset(0.0, controller);
                self.set_compliance_slope(STARTUP_COMPLIANCE_SLOPE, controller);
                self.set_motor_speed(STARTUP_MOTOR_SPEED, controller);
                return true;
            }
        }
        false
    }

    fn set_height_offset(
        &mut self,
        height_offset: f32,
        controller: &mut motion_controller::MotionController,
    ) {
        self.height_offset = height_offset.clamp(-0.03, 0.05);
        // while driving the next drive or pose command picks it up
        if self.web_last_command.is_none() && !self.gamepad_has_priority() {
            controller.set_transformation(self.neutral_translation(), self.neutral_rotation());
        }
    }

    fn set_compliance_slope(
        &mut self,
        slope: u8,
        controller: &mut motion_controller::MotionController,
    ) {
        self.compliance_slope = slope;
        let leg = TripodLegType::new(slope, slope, slope);
        controller.set_body_compliance_slpe(HexapodTypes::new(leg, leg, leg, leg, leg, leg));
    }

    fn set_motor_speed(
        &mut self,
        speed: u16,
        controller: &mut motion_controller::MotionController,
    ) {
        self.motor_speed = speed;
        let leg = TripodLegType::new(speed, speed, speed);
        controller.set_body_motor_speed(HexapodTypes::new(leg, leg, leg, leg, leg, leg));
    }

    async fn handle_walking_config_update(
        &mut self,
        message: zenoh::sample::Sample,
    ) -> anyhow::Result<()> {
        let message: String = message.payload().try_to_string()?.into_owned();
        let message: WalkingConfigMsg = serde_yaml::from_str(&message)?;
        for error in self.walking_config.update_from_msg(message) {
            error!(%error, "Rejected walking config update");
        }
        info!("Updated walking config: {:?}", self.walking_config);
        Ok(())
    }

    async fn publish_walking_config(&self, zenoh_session: &zenoh::Session) -> HopperResult<()> {
        let message = serde_yaml::to_string(&self.walking_config).unwrap();
        zenoh_session
            .put(HOPPER_WALKING_CONFIG_PUBLISHER, message)
            .await
            .map_err(HopperError::ZenohError)?;
        Ok(())
    }

    async fn handle_gamepad_command_zenoh(
        &mut self,
        gamepad_message: zenoh::sample::Sample,
        controller: &mut motion_controller::MotionController,
        last_gamepad_message: &mut Option<InputMessage>,
    ) -> anyhow::Result<()> {
        let gamepad_message: String = gamepad_message.payload().try_to_string()?.into_owned();
        let gamepad_message: InputMessage = serde_json::from_str(&gamepad_message)?;
        self.handle_gamepad_command(gamepad_message, controller, last_gamepad_message)
            .await
    }

    async fn handle_gamepad_command(
        &mut self,
        input_message: InputMessage,
        controller: &mut motion_controller::MotionController,
        last_input_message: &mut Option<InputMessage>,
    ) -> anyhow::Result<()> {
        let found = input_message
            .gamepads
            .iter()
            .max_by_key(|(_, gamepad)| gamepad.last_event_time);

        let (index, gamepad_message) = if let Some((index, gamepad_message)) = found {
            (index, gamepad_message)
        } else {
            return Ok(());
        };

        // skip outdated messages
        if gamepad_message.last_event_time <= self.last_gamepad_event_time {
            return Ok(());
        };
        self.last_gamepad_event_time = gamepad_message.last_event_time;

        let last_gamepad_message = last_input_message
            .as_ref()
            .and_then(|input_message| input_message.gamepads.get(index));

        let a_pressed = was_button_pressed_since_last_time(
            Button::South,
            gamepad_message,
            last_gamepad_message,
        );
        let b_pressed =
            was_button_pressed_since_last_time(Button::East, gamepad_message, last_gamepad_message);
        let y_pressed = was_button_pressed_since_last_time(
            Button::North,
            gamepad_message,
            last_gamepad_message,
        );
        let x_pressed =
            was_button_pressed_since_last_time(Button::West, gamepad_message, last_gamepad_message);
        let select_pressed = was_button_pressed_since_last_time(
            Button::Select,
            gamepad_message,
            last_gamepad_message,
        );
        let start_pressed = was_button_pressed_since_last_time(
            Button::Start,
            gamepad_message,
            last_gamepad_message,
        );
        let lt_pressed = was_button_pressed_since_last_time(
            Button::LeftTrigger2,
            gamepad_message,
            last_gamepad_message,
        );
        let left_paddle_pressed = was_button_pressed_since_last_time(
            Button::LeftPaddle,
            gamepad_message,
            last_gamepad_message,
        );
        let right_paddle_pressed = was_button_pressed_since_last_time(
            Button::RightPaddle,
            gamepad_message,
            last_gamepad_message,
        );
        let left_thumb_pressed = was_button_pressed_since_last_time(
            Button::LeftThumb,
            gamepad_message,
            last_gamepad_message,
        );
        let mode_pressed =
            was_button_pressed_since_last_time(Button::Mode, gamepad_message, last_gamepad_message);

        if lt_pressed {
            self.single_leg_foot = self.feet_iterator.next().unwrap();
            info!("Switching to single leg foot {:?}", self.single_leg_foot);
        }

        if was_button_pressed_since_last_time(Button::DPadUp, gamepad_message, last_gamepad_message)
        {
            self.height_offset += 0.01;
            info!("Increasing height offset to {}", self.height_offset);
        }
        if was_button_pressed_since_last_time(
            Button::DPadDown,
            gamepad_message,
            last_gamepad_message,
        ) {
            self.height_offset -= 0.01;
            info!("Decreased height offset to {}", self.height_offset);
        }
        if was_button_pressed_since_last_time(
            Button::DPadRight,
            gamepad_message,
            last_gamepad_message,
        ) {
            self.height_offset = 0.0;
            info!("Resetting height offset");
        }

        if was_button_pressed_since_last_time(
            Button::DPadLeft,
            gamepad_message,
            last_gamepad_message,
        ) {
            let sensors = IocContainer::global_instance().service::<Sensors>()?;
            let desired_state = !sensors.high_fives_active();
            info!("Toggling high five controller to {}", desired_state);
            sensors.set_high_fives_with_lidar(desired_state);
        }

        // clamp
        self.height_offset = self.height_offset.clamp(-0.03, 0.05);

        let lb_down = is_button_down(Button::LeftTrigger, gamepad_message);
        let rb_down = is_button_down(Button::RightTrigger, gamepad_message);
        let lt_down = is_button_down(Button::LeftTrigger2, gamepad_message);
        let rt_down = is_button_down(Button::RightTrigger2, gamepad_message);

        if lb_down
            || rb_down
            || lt_down
            || rt_down
            || a_pressed
            || b_pressed
            || x_pressed
            || y_pressed
            || select_pressed
            || start_pressed
        {
            self.stop_navigation(controller);
        }

        // the Steam Controller takes over from the web remote as soon as it moves the robot
        if lb_down || rb_down || lt_down || rt_down {
            self.gamepad_last_motion = Some(Instant::now());
            if self.web_last_command.take().is_some() {
                info!("Steam Controller took over from the web remote");
                self.web_posing = false;
            }
        }
        self.gamepad_posing = lb_down || rb_down || lt_down;

        if a_pressed {
            info!("Setting stance to standing");
            controller.set_body_state(motion_controller::BodyState::Standing);
        }
        if y_pressed {
            info!("Starting happy dance");
            controller.start_sequence(motion_controller::DanceMove::HappyDance);
        }
        if x_pressed {
            info!("Starting wave");
            controller.start_sequence(motion_controller::DanceMove::WaveHiWithSound);
        }
        if select_pressed {
            info!("Folding");
            controller.set_body_state(motion_controller::BodyState::Folded);
        }
        if start_pressed {
            info!("Grounding");
            controller.set_body_state(motion_controller::BodyState::Grounded);
        }
        if b_pressed {
            info!("Starting random dance");
            controller.start_sequence(motion_controller::DanceMove::Random);
        }
        // left paddle cycles walking speed
        if left_paddle_pressed {
            self.set_fast_walking(!self.fast_walking);
            announce(speed_announcement(self.fast_walking));
        }

        // right paddle cycles walking gaits
        if right_paddle_pressed {
            let gait = self.walking_config.gait.next();
            self.walking_config.gait = gait;
            info!("Switching gait to {:?}", gait);
            announce(gait_announcement(gait));
        }
        // left stick click toggles balance mode
        if left_thumb_pressed {
            let balance = !self.walking_config.gait_config.balance;
            self.walking_config.gait_config.balance = balance;
            announce(balance_announcement(balance));
        }

        // Steam button switches between the same gait on the phase based engine
        // and the Phoenix style engine, for comparing them
        if mode_pressed {
            let current = self.walking_config.gait;
            let announcement = match current.engine_counterpart() {
                Some(gait) => {
                    self.walking_config.gait = gait;
                    info!(
                        "Steam button: switching gait from {:?} to {:?}",
                        current, gait
                    );
                    gait_announcement(gait)
                }
                None => {
                    info!(
                        "Steam button: {:?} has no counterpart on the other engine",
                        current
                    );
                    format!("{} has no other version", current.display_name())
                }
            };
            announce(announcement);
        }

        // only sends updates if something changed
        self.apply_walking_config(controller);

        if lb_down {
            // translation mode
            let x = -get_axis(Axis::LeftStickY, gamepad_message) * 0.05;
            let y = get_axis(Axis::LeftStickX, gamepad_message) * 0.05;
            let pitch = -(get_axis(Axis::RightStickY, gamepad_message) * 10.0).to_radians();
            let yaw = (get_axis(Axis::RightStickX, gamepad_message) * 10.0).to_radians();

            let translation = Vector3::new(x, y, 0.0);
            let rotation = UnitQuaternion::from_euler_angles(0.0, pitch, yaw);
            controller.set_transformation(translation, rotation);
        } else if rb_down {
            // translation mode 2
            let x = -get_axis(Axis::LeftStickY, gamepad_message) * 0.05;
            let z = -get_axis(Axis::RightStickY, gamepad_message) * 0.05;
            let roll = (get_axis(Axis::LeftStickX, gamepad_message) * 10.0).to_radians();
            let yaw = (get_axis(Axis::RightStickX, gamepad_message) * 10.0).to_radians();

            let translation = Vector3::new(x, 0.0, z);
            let rotation = UnitQuaternion::from_euler_angles(roll, 0.0, yaw);
            controller.set_transformation(translation, rotation);
        } else if rt_down {
            // walking mode
            let x = get_axis(Axis::LeftStickY, gamepad_message)
                * self.walking_config.max_step_distance_m;
            let y = -get_axis(Axis::LeftStickX, gamepad_message)
                * self.walking_config.max_step_distance_m;
            let yaw = -get_axis(Axis::RightStickX, gamepad_message)
                * self.walking_config.max_yaw_rate_deg.to_radians();

            let move_command = MoveCommand::with_optional_fields(
                Vector2::new(x, y),
                yaw,
                self.walking_config.step_time,
                self.walking_config.step_height_m,
                self.walking_config.aggressive_leg_lift,
            );

            controller.set_transformation(self.neutral_translation(), self.neutral_rotation());
            controller.set_command(move_command);
        } else if lt_down {
            let x = get_axis(Axis::LeftStickY, gamepad_message) * 0.07;
            let y = -get_axis(Axis::LeftStickX, gamepad_message) * 0.07;
            let z = get_axis(Axis::RightStickY, gamepad_message) * 0.07;

            controller.set_single_leg_command(SingleLegCommand::new(
                self.single_leg_foot,
                Vector3::new(x, y, z),
            ));
        } else if self.web_last_command.is_none() && !self.navigation.active() {
            // Leave the movement command alone when the web remote or navigator owns it.
            controller.clear_single_leg_command();
            controller.set_transformation(self.neutral_translation(), self.neutral_rotation());
            controller.set_command(self.move_command(0.0, 0.0, 0.0));
        }

        *last_input_message = Some(input_message);
        Ok(())
    }
}

fn speed_announcement(fast: bool) -> String {
    if fast {
        "Fast walking mode"
    } else {
        "Regular walking mode"
    }
    .to_owned()
}

fn gait_announcement(gait: GaitType) -> String {
    format!("{} gait", gait.display_name())
}

fn balance_announcement(balance: bool) -> String {
    if balance { "Balance on" } else { "Balance off" }.to_owned()
}

/// Say something without blocking the control loop
fn announce(announcement: String) {
    info!(announcement);
    tokio::spawn(async move {
        match IocContainer::global_instance().service::<SpeechService>() {
            Ok(speech) => {
                if let Err(error) = speech.say_eleven_with_default_voice(&announcement).await {
                    warn!(%error, "Failed to announce");
                }
            }
            Err(error) => warn!(%error, "No speech service to announce with"),
        }
    });
}

/// Steam Controller buttons gilrs gets wrong, by gilrs event code (0x10000 + linux key code).
///
/// gilrs' Steam Controller mapping doesn't match the reworked hid-steam driver
/// (seen on 6.18): the left paddle showed up as DPadLeft and the D-pad came out
/// rotated (left/right acted as up/down). The kernel codes themselves are right,
/// so these buttons are matched by code instead of trusting the gilrs mapping.
#[cfg(any(feature = "gilrs", test))]
fn steam_controller_button(code: u32) -> Option<Button> {
    match code {
        // BTN_GEAR_DOWN, kernels before the hid-steam rework (e.g. 6.1)
        65872 => Some(Button::LeftPaddle),
        // BTN_GEAR_UP
        65873 => Some(Button::RightPaddle),
        // BTN_GRIPL, newer kernels
        66084 => Some(Button::LeftPaddle),
        // BTN_GRIPR
        66085 => Some(Button::RightPaddle),
        // BTN_DPAD_UP, BTN_DPAD_DOWN, BTN_DPAD_LEFT, BTN_DPAD_RIGHT
        66080 => Some(Button::DPadUp),
        66081 => Some(Button::DPadDown),
        66082 => Some(Button::DPadLeft),
        66083 => Some(Button::DPadRight),
        // BTN_THUMB: left trackpad click, sent along with every D-pad press
        65825 => Some(Button::Unknown),
        // BTN_MODE: Steam button
        65852 => Some(Button::Mode),
        // BTN_THUMBL: left stick click
        65853 => Some(Button::LeftThumb),
        // BTN_THUMBR: right trackpad click
        65854 => Some(Button::RightThumb),
        _ => None,
    }
}

fn was_button_pressed_since_last_time(
    button: Button,
    gamepad_message: &GamepadMessage,
    last_gamepad_message: Option<&GamepadMessage>,
) -> bool {
    let last_gamepad_message = match last_gamepad_message {
        Some(last_gamepad_message) => last_gamepad_message,
        None => return false,
    };
    let button_down_event_counter = gamepad_message
        .button_down_event_counter
        .get(&button)
        .cloned()
        .unwrap_or_default();
    let last_button_down_event_counter = last_gamepad_message
        .button_down_event_counter
        .get(&button)
        .cloned()
        .unwrap_or_default();
    button_down_event_counter > last_button_down_event_counter
}

fn get_axis(axis: Axis, gamepad_message: &GamepadMessage) -> f32 {
    gamepad_message
        .axis_state
        .get(&axis)
        .cloned()
        .unwrap_or_default()
}

fn is_button_down(button: Button, gamepad_message: &GamepadMessage) -> bool {
    gamepad_message
        .button_pressed
        .get(&button)
        .cloned()
        .unwrap_or_default()
}

#[derive(Debug, Deserialize, Serialize, Default, Clone)]
#[allow(unused)]
pub struct InputMessage {
    gamepads: BTreeMap<usize, GamepadMessage>,
    time: DateTime<Utc>,
}

#[derive(Debug, Deserialize, Serialize, Default, Clone)]
#[allow(unused)]
pub struct GamepadMessage {
    name: String,
    button_down_event_counter: BTreeMap<Button, usize>,
    button_up_event_counter: BTreeMap<Button, usize>,
    // zenoh-gamepad renamed this field to `button_down` in June 2024
    #[serde(alias = "button_down")]
    button_pressed: BTreeMap<Button, bool>,
    axis_state: BTreeMap<Axis, f32>,
    connected: bool,
    last_event_time: DateTime<Utc>,
}

#[derive(Debug, Deserialize, Serialize, PartialEq, Eq, Hash, PartialOrd, Ord, Clone, Copy)]
pub enum Button {
    South,
    East,
    North,
    West,
    C,
    Z,
    LeftTrigger,
    LeftTrigger2,
    RightTrigger,
    RightTrigger2,
    Select,
    Start,
    Mode,
    LeftThumb,
    RightThumb,
    DPadUp,
    DPadDown,
    DPadLeft,
    DPadRight,
    Unknown,
    LeftPaddle,
    RightPaddle,
}

#[cfg(feature = "gilrs")]
impl Button {
    pub fn all_gilrs_buttons() -> &'static [gilrs::ev::Button] {
        &[
            gilrs::ev::Button::South,
            gilrs::ev::Button::East,
            gilrs::ev::Button::North,
            gilrs::ev::Button::West,
            gilrs::ev::Button::C,
            gilrs::ev::Button::Z,
            gilrs::ev::Button::LeftTrigger,
            gilrs::ev::Button::LeftTrigger2,
            gilrs::ev::Button::RightTrigger,
            gilrs::ev::Button::RightTrigger2,
            gilrs::ev::Button::Select,
            gilrs::ev::Button::Start,
            gilrs::ev::Button::Mode,
            gilrs::ev::Button::LeftThumb,
            gilrs::ev::Button::RightThumb,
            gilrs::ev::Button::DPadUp,
            gilrs::ev::Button::DPadDown,
            gilrs::ev::Button::DPadLeft,
            gilrs::ev::Button::DPadRight,
        ]
    }
}

#[cfg(feature = "gilrs")]
impl From<gilrs::ev::Button> for Button {
    fn from(value: gilrs::ev::Button) -> Self {
        match value {
            gilrs::ev::Button::South => Button::South,
            gilrs::ev::Button::East => Button::East,
            gilrs::ev::Button::North => Button::North,
            gilrs::ev::Button::West => Button::West,
            gilrs::ev::Button::C => Button::C,
            gilrs::ev::Button::Z => Button::Z,
            gilrs::ev::Button::LeftTrigger => Button::LeftTrigger,
            gilrs::ev::Button::LeftTrigger2 => Button::LeftTrigger2,
            gilrs::ev::Button::RightTrigger => Button::RightTrigger,
            gilrs::ev::Button::RightTrigger2 => Button::RightTrigger2,
            gilrs::ev::Button::Select => Button::Select,
            gilrs::ev::Button::Start => Button::Start,
            gilrs::ev::Button::Mode => Button::Mode,
            gilrs::ev::Button::LeftThumb => Button::LeftThumb,
            gilrs::ev::Button::RightThumb => Button::RightThumb,
            gilrs::ev::Button::DPadUp => Button::DPadUp,
            gilrs::ev::Button::DPadDown => Button::DPadDown,
            gilrs::ev::Button::DPadLeft => Button::DPadLeft,
            gilrs::ev::Button::DPadRight => Button::DPadRight,
            gilrs::ev::Button::Unknown => Button::Unknown,
        }
    }
}

#[derive(Debug, Deserialize, Serialize, PartialEq, Eq, Hash, PartialOrd, Ord, Clone, Copy)]
pub enum Axis {
    LeftStickX,
    LeftStickY,
    LeftZ,
    RightStickX,
    RightStickY,
    RightZ,
    DPadX,
    DPadY,
    Unknown,
}

#[cfg(feature = "gilrs")]
impl From<gilrs::ev::Axis> for Axis {
    fn from(value: gilrs::ev::Axis) -> Self {
        match value {
            gilrs::ev::Axis::LeftStickX => Axis::LeftStickX,
            gilrs::ev::Axis::LeftStickY => Axis::LeftStickY,
            gilrs::ev::Axis::LeftZ => Axis::LeftZ,
            gilrs::ev::Axis::RightStickX => Axis::RightStickX,
            gilrs::ev::Axis::RightStickY => Axis::RightStickY,
            gilrs::ev::Axis::RightZ => Axis::RightZ,
            gilrs::ev::Axis::DPadX => Axis::DPadX,
            gilrs::ev::Axis::DPadY => Axis::DPadY,
            gilrs::ev::Axis::Unknown => Axis::Unknown,
        }
    }
}

#[derive(Debug, Deserialize, Serialize, Clone)]
pub struct WalkingConfig {
    max_step_distance_m: f32,
    step_time: Duration,
    step_height_m: f32,
    max_yaw_rate_deg: f32,
    aggressive_leg_lift: bool,
    #[serde(default)]
    gait: GaitType,
    #[serde(default)]
    gait_config: GaitConfig,
}

impl Default for WalkingConfig {
    fn default() -> Self {
        WalkingConfig {
            max_step_distance_m: DEFAULT_STEP_DISTANCE,
            step_time: DEFAULT_STEP_TIME,
            step_height_m: DEFAULT_STEP_HEIGHT,
            max_yaw_rate_deg: 15.0,
            aggressive_leg_lift: false,
            gait: GaitType::default(),
            gait_config: GaitConfig::default(),
        }
    }
}

impl WalkingConfig {
    /// Every field set
    pub fn to_msg(&self) -> WalkingConfigMsg {
        WalkingConfigMsg {
            max_step_distance_m: Some(self.max_step_distance_m),
            step_time_ms: Some(self.step_time.as_millis() as u32),
            step_height_m: Some(self.step_height_m),
            max_yaw_rate_deg: Some(self.max_yaw_rate_deg),
            aggressive_leg_lift: Some(self.aggressive_leg_lift),
            gait: Some(self.gait),
            balance: Some(self.gait_config.balance),
            balance_strength: Some(self.gait_config.balance_strength),
            swing_scale: Some(self.gait_config.swing_scale),
            vertical_lift: Some(self.gait_config.vertical_lift),
            lift_boost: Some(self.gait_config.lift_boost),
            max_balance_shift_m: Some(self.gait_config.max_balance_shift_m),
            balance_shift_speed_mps: Some(self.gait_config.balance_shift_speed_mps),
            balance_lookahead: Some(self.gait_config.balance_lookahead),
            max_balance_lookahead_s: Some(self.gait_config.max_balance_lookahead_s),
            balance_shift_penalty: Some(self.gait_config.balance_shift_penalty),
            direction_deceleration_m: Some(self.gait_config.direction_deceleration_m),
            rotation_deceleration_deg: Some(self.gait_config.rotation_deceleration_deg),
            phoenix_balance_center_height_m: Some(self.gait_config.phoenix_balance_center_height_m),
            phoenix_home_position_limit_m: Some(self.gait_config.phoenix_home_position_limit_m),
            phoenix_home_rotation_limit_deg: Some(self.gait_config.phoenix_home_rotation_limit_deg),
            phoenix_balance_delay: Some(self.gait_config.phoenix_balance_delay),
            phoenix_gait_tables: Some(self.gait_config.phoenix_gait_tables.to_map()),
            non_walk_step_height_m: Some(self.gait_config.non_walk_step_height_m),
            body_translation_step_m: Some(self.gait_config.body_translation_step_m),
            body_rotation_step_deg: Some(self.gait_config.body_rotation_step_deg),
        }
    }

    /// Apply every field that is set
    ///
    /// Gait tables that fail validation are left out, the errors say why.
    /// Everything else is still applied.
    #[must_use = "rejected gait tables should be reported"]
    pub fn update_from_msg(&mut self, msg: WalkingConfigMsg) -> Vec<String> {
        if let Some(max_step_distance_m) = msg.max_step_distance_m {
            self.max_step_distance_m = max_step_distance_m;
        }
        if let Some(step_time_ms) = msg.step_time_ms {
            self.step_time = Duration::from_millis(step_time_ms as u64);
        }
        if let Some(step_height_m) = msg.step_height_m {
            self.step_height_m = step_height_m;
        }
        if let Some(max_yaw_rate_deg) = msg.max_yaw_rate_deg {
            self.max_yaw_rate_deg = max_yaw_rate_deg;
        }
        if let Some(aggressive_leg_lift) = msg.aggressive_leg_lift {
            self.aggressive_leg_lift = aggressive_leg_lift;
        }
        if let Some(gait) = msg.gait {
            self.gait = gait;
        }
        if let Some(balance) = msg.balance {
            self.gait_config.balance = balance;
        }
        if let Some(balance_strength) = msg.balance_strength {
            self.gait_config.balance_strength = balance_strength;
        }
        if let Some(swing_scale) = msg.swing_scale {
            self.gait_config.swing_scale = swing_scale;
        }
        if let Some(vertical_lift) = msg.vertical_lift {
            self.gait_config.vertical_lift = vertical_lift;
        }
        if let Some(lift_boost) = msg.lift_boost {
            self.gait_config.lift_boost = lift_boost;
        }
        if let Some(max_balance_shift_m) = msg.max_balance_shift_m {
            self.gait_config.max_balance_shift_m = max_balance_shift_m;
        }
        if let Some(balance_shift_speed_mps) = msg.balance_shift_speed_mps {
            self.gait_config.balance_shift_speed_mps = balance_shift_speed_mps;
        }
        if let Some(balance_lookahead) = msg.balance_lookahead {
            self.gait_config.balance_lookahead = balance_lookahead;
        }
        if let Some(max_balance_lookahead_s) = msg.max_balance_lookahead_s {
            self.gait_config.max_balance_lookahead_s = max_balance_lookahead_s;
        }
        if let Some(balance_shift_penalty) = msg.balance_shift_penalty {
            self.gait_config.balance_shift_penalty = balance_shift_penalty;
        }
        if let Some(direction_deceleration_m) = msg.direction_deceleration_m {
            self.gait_config.direction_deceleration_m = direction_deceleration_m;
        }
        if let Some(rotation_deceleration_deg) = msg.rotation_deceleration_deg {
            self.gait_config.rotation_deceleration_deg = rotation_deceleration_deg;
        }
        if let Some(phoenix_balance_center_height_m) = msg.phoenix_balance_center_height_m {
            self.gait_config.phoenix_balance_center_height_m = phoenix_balance_center_height_m;
        }
        if let Some(phoenix_home_position_limit_m) = msg.phoenix_home_position_limit_m {
            self.gait_config.phoenix_home_position_limit_m = phoenix_home_position_limit_m;
        }
        if let Some(phoenix_home_rotation_limit_deg) = msg.phoenix_home_rotation_limit_deg {
            self.gait_config.phoenix_home_rotation_limit_deg = phoenix_home_rotation_limit_deg;
        }
        if let Some(phoenix_balance_delay) = msg.phoenix_balance_delay {
            self.gait_config.phoenix_balance_delay = phoenix_balance_delay;
        }
        if let Some(non_walk_step_height_m) = msg.non_walk_step_height_m {
            self.gait_config.non_walk_step_height_m = non_walk_step_height_m;
        }
        if let Some(body_translation_step_m) = msg.body_translation_step_m {
            self.gait_config.body_translation_step_m = body_translation_step_m;
        }
        if let Some(body_rotation_step_deg) = msg.body_rotation_step_deg {
            self.gait_config.body_rotation_step_deg = body_rotation_step_deg;
        }
        let mut errors = vec![];
        for (gait, table) in msg.phoenix_gait_tables.unwrap_or_default() {
            if let Err(error) = self.gait_config.phoenix_gait_tables.set(gait, table) {
                errors.push(error);
            }
        }
        errors
    }
}

/// Walking settings, fields left out stay as they are
#[derive(Debug, Deserialize, Serialize, Clone, Default, PartialEq)]
pub struct WalkingConfigMsg {
    #[serde(default)]
    pub max_step_distance_m: Option<f32>,
    #[serde(default)]
    pub step_time_ms: Option<u32>,
    #[serde(default)]
    pub step_height_m: Option<f32>,
    #[serde(default)]
    pub max_yaw_rate_deg: Option<f32>,
    #[serde(default)]
    pub aggressive_leg_lift: Option<bool>,
    #[serde(default)]
    pub gait: Option<GaitType>,
    #[serde(default)]
    pub balance: Option<bool>,
    #[serde(default)]
    pub balance_strength: Option<f32>,
    #[serde(default)]
    pub swing_scale: Option<f32>,
    #[serde(default)]
    pub vertical_lift: Option<f32>,
    #[serde(default)]
    pub lift_boost: Option<f32>,
    // Advanced settings, see GaitConfig for what they do
    #[serde(default)]
    pub max_balance_shift_m: Option<f32>,
    #[serde(default)]
    pub balance_shift_speed_mps: Option<f32>,
    #[serde(default)]
    pub balance_lookahead: Option<f32>,
    #[serde(default)]
    pub max_balance_lookahead_s: Option<f32>,
    #[serde(default)]
    pub balance_shift_penalty: Option<f32>,
    #[serde(default)]
    pub direction_deceleration_m: Option<f32>,
    #[serde(default)]
    pub rotation_deceleration_deg: Option<f32>,
    #[serde(default)]
    pub phoenix_balance_center_height_m: Option<f32>,
    #[serde(default)]
    pub phoenix_home_position_limit_m: Option<f32>,
    #[serde(default)]
    pub phoenix_home_rotation_limit_deg: Option<f32>,
    #[serde(default)]
    pub phoenix_balance_delay: Option<bool>,
    /// Gait tables of the Phoenix style gaits to replace, by gait.
    /// Tables that fail [`PhoenixGaitTable::validate`] are rejected.
    #[serde(default)]
    pub phoenix_gait_tables: Option<BTreeMap<GaitType, PhoenixGaitTable>>,
    #[serde(default)]
    pub non_walk_step_height_m: Option<f32>,
    #[serde(default)]
    pub body_translation_step_m: Option<f32>,
    #[serde(default)]
    pub body_rotation_step_deg: Option<f32>,
}

#[cfg(feature = "gilrs")]
fn start_controller_reader() -> Receiver<InputMessage> {
    let (tx, rx) = channel(10);
    std::thread::spawn(move || {
        let mut sender = tx;
        loop {
            if let Err(err) = controller_reader(&mut sender) {
                error!("Error in controller reader: {}", err);
            }
        }
    });
    rx
}

#[cfg(feature = "gilrs")]
fn controller_reader(sender: &mut Sender<InputMessage>) -> HopperResult<()> {
    info!("Starting gamepad reader");

    let mut gilrs = GilrsBuilder::new()
        .with_default_filters(true)
        .build()
        .map_err(|err| HopperError::GilrsError(err.to_string()))?;

    info!("{} gamepad(s) found", gilrs.gamepads().count());
    for (_id, gamepad) in gilrs.gamepads() {
        info!("{} is {:?}", gamepad.name(), gamepad.power_info());
    }

    let mut message_data = InputMessage {
        gamepads: BTreeMap::new(),
        time: std::time::SystemTime::now().into(),
    };

    loop {
        while let Some(gilrs_event) = gilrs.next_event() {
            let gamepad_id: usize = gilrs_event.id.into();
            let gamepad_data = message_data.gamepads.entry(gamepad_id).or_default();

            gamepad_data.last_event_time = std::time::SystemTime::now().into();
            match gilrs_event.event {
                gilrs::EventType::ButtonPressed(gilrs_button, code) => {
                    let button =
                        steam_controller_button(code.into_u32()).unwrap_or(gilrs_button.into());
                    // log every press so the mapping can be checked on the robot
                    info!(
                        ?button,
                        ?gilrs_button,
                        code = code.into_u32(),
                        "Gamepad button pressed"
                    );
                    *gamepad_data
                        .button_down_event_counter
                        .entry(button)
                        .or_default() += 1;
                }
                gilrs::EventType::ButtonReleased(button, code) => {
                    let button = steam_controller_button(code.into_u32()).unwrap_or(button.into());
                    *gamepad_data
                        .button_up_event_counter
                        .entry(button)
                        .or_default() += 1;
                }
                gilrs::EventType::AxisChanged(axis, value, _) => {
                    gamepad_data.axis_state.insert(axis.into(), value);
                }
                gilrs::EventType::Connected => {
                    gamepad_data.connected = true;
                    let power_info = gilrs
                        .connected_gamepad(gilrs_event.id)
                        .map(|gamepad| gamepad.power_info())
                        .unwrap_or(PowerInfo::Unknown);
                    info!(
                        "Gamepad {} - {} : {:?} connected",
                        gamepad_id, gamepad_data.name, power_info
                    )
                }
                gilrs::EventType::Disconnected => {
                    gamepad_data.connected = false;
                    warn!(
                        "Gamepad {} - {} disconnected",
                        gamepad_id, gamepad_data.name
                    )
                }
                _ => {}
            }
        }

        if let Some((gamepad_id, gamepad)) = gilrs.gamepads().next() {
            let gamepad_id: usize = gamepad_id.into();
            let gamepad_data = message_data.gamepads.entry(gamepad_id).or_default();

            gamepad_data.connected = gamepad.is_connected();
            gamepad_data.name = gamepad.name().to_string();

            // steam controller hack
            // Might need to do axis remapping for steam controller here
            // https://github.com/dmweis/Hopper_ROS/blob/229d373305078640cd88984f12a9368f8ddf2347/hopper_steamcontroller/src/controller_node.py#L37
            for (axis_code, axis_data) in gamepad.state().axes() {
                if axis_code.into_u32() == 196625 {
                    gamepad_data
                        .axis_state
                        .insert(Axis::DPadX, axis_data.value());
                }
                if axis_code.into_u32() == 196624 {
                    gamepad_data
                        .axis_state
                        .insert(Axis::DPadY, axis_data.value());
                }
            }

            if gamepad.is_connected() {
                for button in Button::all_gilrs_buttons() {
                    gamepad_data
                        .button_pressed
                        .insert(Button::from(*button), gamepad.is_pressed(*button));
                }

                // should we also get stick values here or use events?
                // let x = gamepad.value(gilrs::Axis::LeftStickY);
                // let x = if x.abs() > 0.2 { x } else { 0.0 };
            }
        }

        message_data.time = std::time::SystemTime::now().into();

        if !message_data.gamepads.is_empty() {
            match sender.try_send(message_data.clone()) {
                Ok(()) => (),
                Err(tokio::sync::mpsc::error::TrySendError::Full(_)) => {
                    warn!("Controller reader queue is full");
                }
                Err(tokio::sync::mpsc::error::TrySendError::Closed(_)) => {
                    error!("Controller reader queue is closed");
                    panic!("Controller reader queue is closed");
                }
            }
        }

        std::thread::sleep(Duration::from_millis(50));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn walking_config_rejects_bad_gait_tables_and_applies_the_rest() {
        use crate::motion_controller::phoenix::PhoenixGaitTables;
        let mut config = WalkingConfig::default();
        let mut bad = PhoenixGaitTables::default().phoenix_ripple12;
        bad.leg_numbers = [1; 6];
        let mut tables = BTreeMap::new();
        tables.insert(GaitType::PhoenixRipple12, bad);
        let errors = config.update_from_msg(WalkingConfigMsg {
            balance: Some(true),
            phoenix_gait_tables: Some(tables),
            ..Default::default()
        });
        assert_eq!(errors.len(), 1);
        assert!(
            errors[0].contains("feet stay on the ground"),
            "{}",
            errors[0]
        );
        assert!(config.gait_config.balance);
        assert_eq!(
            config.gait_config.phoenix_gait_tables,
            PhoenixGaitTables::default()
        );
    }

    #[test]
    fn walking_config_round_trips_through_yaml() {
        let mut config = WalkingConfig::default();
        config.gait_config.phoenix_balance_center_height_m = 0.1;
        let errors = config.update_from_msg(WalkingConfigMsg {
            max_balance_shift_m: Some(0.02),
            ..Default::default()
        });
        assert!(errors.is_empty());
        let yaml = serde_yaml::to_string(&config.to_msg()).unwrap();
        let msg: WalkingConfigMsg = serde_yaml::from_str(&yaml).unwrap();
        assert_eq!(msg, config.to_msg());
        let mut restored = WalkingConfig::default();
        assert!(restored.update_from_msg(msg).is_empty());
        assert_eq!(restored.gait_config, config.gait_config);
    }

    fn input_message_json(button_state_field: &str) -> String {
        format!(
            r#"{{"gamepads":{{"0":{{"name":"Steam Controller","connected":true,
            "last_event_time":"2026-11-28T02:42:15.098458386Z",
            "button_down_event_counter":{{"South":4}},"button_up_event_counter":{{"South":4}},
            "{button_state_field}":{{"South":true,"East":false}},
            "axis_state":{{"LeftStickX":0.0,"LeftStickY":0.0}}}}}},
            "time":"2026-11-28T02:42:42.388185908Z"}}"#
        )
    }

    #[test]
    fn parses_current_zenoh_gamepad_message() {
        let message: InputMessage =
            serde_json::from_str(&input_message_json("button_down")).unwrap();
        assert!(is_button_down(Button::South, &message.gamepads[&0]));
        assert!(!is_button_down(Button::East, &message.gamepads[&0]));
    }

    #[test]
    fn maps_steam_paddle_codes_from_old_and_new_kernels() {
        assert_eq!(steam_controller_button(65872), Some(Button::LeftPaddle));
        assert_eq!(steam_controller_button(65873), Some(Button::RightPaddle));
        assert_eq!(steam_controller_button(66084), Some(Button::LeftPaddle));
        assert_eq!(steam_controller_button(66085), Some(Button::RightPaddle));
    }

    #[test]
    fn maps_steam_dpad_by_kernel_code() {
        assert_eq!(steam_controller_button(66080), Some(Button::DPadUp));
        assert_eq!(steam_controller_button(65852), Some(Button::Mode));
        assert_eq!(steam_controller_button(65853), Some(Button::LeftThumb));
        assert_eq!(steam_controller_button(65854), Some(Button::RightThumb));
        assert_eq!(steam_controller_button(66081), Some(Button::DPadDown));
        assert_eq!(steam_controller_button(66082), Some(Button::DPadLeft));
        assert_eq!(steam_controller_button(66083), Some(Button::DPadRight));
        // trackpad click that accompanies D-pad presses is ignored
        assert_eq!(steam_controller_button(65825), Some(Button::Unknown));
        // A keeps the gilrs mapping
        assert_eq!(steam_controller_button(65840), None);
    }

    #[test]
    fn parses_legacy_zenoh_gamepad_message() {
        let message: InputMessage =
            serde_json::from_str(&input_message_json("button_pressed")).unwrap();
        assert!(is_button_down(Button::South, &message.gamepads[&0]));
    }
}
