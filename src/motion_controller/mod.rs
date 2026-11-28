mod choreographer;
pub mod folding;
pub mod gait;
mod gait_selector;
pub mod leg_odometry;
pub mod phoenix;
pub mod stance;
pub mod walking;

use crate::body_controller::motor_controller::{HexapodCompliance, HexapodMotorSpeed};
use crate::error::{HopperError, HopperResult};
use crate::face::FaceController;
use crate::hexapod::LegFlags;
use crate::high_five::{HighFiveCommand, HighFiveDetector};
use crate::ik_controller::{
    leg_positions::{LegPositions, MoveTowards},
    IkControllable,
};
use crate::imu::OrientationStatus;
use crate::ioc_container::IocContainer;
use crate::speech::SpeechService;
use crate::utilities::{MpscChannelHelper, RateTracker};

use nalgebra::{Point3, UnitQuaternion, Vector3};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use std::{
    collections::VecDeque,
    sync::mpsc,
    time::{Duration, Instant},
};
use tokio::{
    spawn,
    sync::{mpsc::Receiver, watch},
    task::JoinHandle,
    time,
};
use tracing::*;

use choreographer::Choreographer;
use folding::FoldingManager;
use gait::{GaitConfig, GaitType};
use gait_selector::GaitSelector;
use leg_odometry::{GaitOdometry, LegOdometry};
use walking::*;

pub use choreographer::{DanceMove, LiftedLeg};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "lowercase")]
pub enum BodyState {
    Standing = 0,
    /// Sitting on the floor
    Grounded = 1,
    Folded = 2,
}

/// What the control loop is doing, for showing on remotes
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct MotionStatus {
    pub body_state: BodyState,
    pub navigation_ready: bool,
    /// Mean servo voltage, read while not walking
    pub voltage: Option<f32>,
    /// Control loop ticks per second
    pub loop_rate_hz: Option<f32>,
}

impl Default for MotionStatus {
    fn default() -> Self {
        Self {
            body_state: BodyState::Grounded,
            navigation_ready: false,
            voltage: None,
            loop_rate_hz: None,
        }
    }
}

pub struct MotionController {
    command_sender: last_message_channel::Sender<MotionControllerCommand>,
    blocking_command_sender: mpsc::Sender<BlockingCommand>,
    command: MotionControllerCommand,
    status_receiver: watch::Receiver<MotionStatus>,
    odometry_receiver: watch::Receiver<GaitOdometry>,
    _handle: JoinHandle<anyhow::Result<()>>,
}

impl MotionController {
    pub async fn new(
        ik_controller: Box<dyn IkControllable>,
        control_loop_rate_tracker: RateTracker,
        high_five_receiver: Receiver<HighFiveCommand>,
        orientation_status: OrientationStatus,
    ) -> HopperResult<Self> {
        let (command_sender, receiver) = last_message_channel::latest_message_channel();
        let command = MotionControllerCommand::default();

        let (blocking_command_sender, blocking_command_receiver) = mpsc::channel();
        let (status_sender, status_receiver) = watch::channel(MotionStatus::default());

        let motion_controller_loop = MotionControllerLoop::new(
            ik_controller,
            receiver,
            blocking_command_receiver,
            control_loop_rate_tracker,
            high_five_receiver,
            orientation_status,
            status_sender,
        )
        .await?;
        let odometry_receiver = motion_controller_loop.odometry_sender.subscribe();

        let handle = spawn(motion_controller_loop.run());
        Ok(MotionController {
            command_sender,
            blocking_command_sender,
            command,
            status_receiver,
            odometry_receiver,
            _handle: handle,
        })
    }

    /// Body motion the gait executed, updated every control loop tick
    pub fn gait_odometry(&self) -> watch::Receiver<GaitOdometry> {
        self.odometry_receiver.clone()
    }

    /// Body state, voltage and loop rate reported by the control loop
    pub fn status_receiver(&self) -> watch::Receiver<MotionStatus> {
        self.status_receiver.clone()
    }

    pub fn set_command(&mut self, command: MoveCommand) {
        self.set_move_command(command, None);
    }

    pub(crate) fn set_navigation_command(&mut self, command: MoveCommand, deadline: Instant) {
        self.set_move_command(command, Some(deadline));
    }

    fn set_move_command(&mut self, command: MoveCommand, deadline: Option<Instant>) {
        self.command.move_command = command;
        self.command.move_deadline = deadline;
        self.command_sender.send(self.command.clone()).unwrap();
    }

    pub fn get_command(&self) -> MoveCommand {
        self.command.move_command
    }

    /// Select walking gait
    ///
    /// If the robot is walking it will come to a stop before switching
    pub fn set_gait(&mut self, gait: GaitType) {
        if self.command.gait != gait {
            info!("Setting gait to {:?}", gait);
            self.command.gait = gait;
            self.command_sender.send(self.command.clone()).unwrap();
        }
    }

    pub fn get_gait(&self) -> GaitType {
        self.command.gait
    }

    /// Tune the gaits and how the body moves. See [`GaitConfig`].
    pub fn set_gait_config(&mut self, config: GaitConfig) {
        if self.command.gait_config != config {
            info!(?config, "Setting gait config");
            self.command.gait_config = config;
            self.command_sender.send(self.command.clone()).unwrap();
        }
    }

    pub fn get_gait_config(&self) -> GaitConfig {
        self.command.gait_config
    }

    pub fn set_transformation(&mut self, translation: Vector3<f32>, rotation: UnitQuaternion<f32>) {
        self.command.linear_translation = translation;
        self.command.body_rotation = rotation;
        self.command_sender.send(self.command.clone()).unwrap()
    }

    pub fn set_transformation_euler(&mut self, translation: Vector3<f32>, rotation: Vector3<f32>) {
        self.set_transformation(
            translation,
            UnitQuaternion::from_euler_angles(rotation.x, rotation.y, rotation.z),
        )
    }

    pub fn set_body_state(&mut self, state: BodyState) {
        self.blocking_command_sender
            .send(BlockingCommand::SetBodyState(state))
            .unwrap();
    }

    pub fn set_body_compliance_slpe(&mut self, compliance: HexapodCompliance) {
        self.blocking_command_sender
            .send(BlockingCommand::SetCompliance(compliance))
            .unwrap();
    }

    pub fn set_body_motor_speed(&mut self, speed: HexapodMotorSpeed) {
        self.blocking_command_sender
            .send(BlockingCommand::SetMotorSpeed(speed))
            .unwrap();
    }

    pub fn start_sequence(&mut self, dance_move: DanceMove) {
        info!("Starting dance sequence");
        self.blocking_command_sender
            .send(BlockingCommand::Choreography(dance_move))
            .unwrap();
    }

    pub fn disable_motors(&mut self) {
        self.blocking_command_sender
            .send(BlockingCommand::DisableMotors)
            .unwrap();
    }

    pub fn set_single_leg_command(&mut self, single_leg_command: SingleLegCommand) {
        self.command.single_leg_mode_command = Some(single_leg_command);
        self.command_sender.send(self.command.clone()).unwrap();
    }

    pub fn clear_single_leg_command(&mut self) {
        self.command.single_leg_mode_command = None;
        self.command_sender.send(self.command.clone()).unwrap();
    }

    pub fn create_dance_service(&self) -> MotionControllerService {
        MotionControllerService {
            blocking_command_sender: self.blocking_command_sender.clone(),
        }
    }
}

impl Drop for MotionController {
    fn drop(&mut self) {
        self.blocking_command_sender
            .send(BlockingCommand::Terminate)
            .expect("Failed to send termination command");
    }
}

pub struct MotionControllerService {
    blocking_command_sender: mpsc::Sender<BlockingCommand>,
}

impl MotionControllerService {
    pub fn start_dance_sequence(&self, dance_move: DanceMove) {
        self.blocking_command_sender
            .send(BlockingCommand::Choreography(dance_move))
            .unwrap();
    }

    pub fn set_body_state(&self, state: BodyState) {
        self.blocking_command_sender
            .send(BlockingCommand::SetBodyState(state))
            .unwrap();
    }
}

#[derive(Debug, Clone, Default)]
struct MotionControllerCommand {
    move_command: MoveCommand,
    move_deadline: Option<Instant>,
    linear_translation: Vector3<f32>,
    body_rotation: UnitQuaternion<f32>,
    single_leg_mode_command: Option<SingleLegCommand>,
    gait: GaitType,
    gait_config: GaitConfig,
}

#[derive(Debug, Clone, Copy)]
pub struct SingleLegCommand {
    leg: LegFlags,
    translation: Vector3<f32>,
}

impl SingleLegCommand {
    pub fn new(leg: LegFlags, translation: Vector3<f32>) -> Self {
        Self { leg, translation }
    }
}

#[derive(Debug, Clone, Copy)]
enum BlockingCommand {
    Terminate,
    DisableMotors,
    Choreography(DanceMove),
    SetCompliance(HexapodCompliance),
    SetMotorSpeed(HexapodMotorSpeed),
    SetBodyState(BodyState),
}

const TICK_DURATION: Duration = Duration::from_millis(1000 / 50);
const MAX_MOVE: f32 = 0.001;
const GROUNDED_STEP_HEIGHT: f32 = -0.0;
const VOLTAGE_READ_PERIOD: Duration = Duration::from_millis(1000);
/// Longest the startup servo reads may take
///
/// Reading all 18 servos normally takes well under a second. Individual reads time out
/// in the dynamixel driver but writes don't, so a serial port that stops accepting
/// writes would otherwise hang startup forever.
const STARTUP_SERVO_READ_TIMEOUT: Duration = Duration::from_secs(5);
const SERVO_BUS_FAILURE_SOUND: &str =
    "premium_beat_sounds/sounds/PremiumBeat_0046_sci_fi_beep_electric_4.wav";
const HARDWARE_ERROR_SOUND_TIMEOUT: Duration = Duration::from_secs(30);
const ABDUCTION_SPEECH_TIMEOUT: Duration = Duration::from_secs(25);
const ABDUCTION_SOUND: &str = "hopper_sounds/take_your_paws.wav";
// const MOVE_DURATION: Duration = Duration::from_millis(400);
// TODO(David): this results in smoother motion
// Step time should probably be a function of time?
// const MOVE_DURATION: Duration = Duration::from_millis(700);

struct MotionControllerLoop {
    ik_controller: Box<dyn IkControllable>,
    command_receiver: last_message_channel::Receiver<MotionControllerCommand>,
    blocking_command_receiver: mpsc::Receiver<BlockingCommand>,
    command: MotionControllerCommand,
    current_body_state: BodyState,
    last_tripod: Tripod,
    last_written_pose: LegPositions,
    current_rotation: UnitQuaternion<f32>,
    current_translation: Vector3<f32>,
    base_relaxed: LegPositions,
    lrl_reset: bool,
    rlr_reset: bool,
    last_voltage_read: Instant,
    dance_moves: VecDeque<DanceMove>,
    control_loop_rate_tracker: RateTracker,
    was_single_leg_mode: bool,
    high_five_receiver: Receiver<HighFiveCommand>,
    last_hardware_error_sound_player: Instant,
    orientation_status: OrientationStatus,
    last_abduction_speech: Option<Instant>,
    gait_engine: GaitSelector,
    last_gait_tick: Instant,
    /// Gait engine stopped and the feet are still sliding to the idle pose
    settling_after_gait: bool,
    status_sender: watch::Sender<MotionStatus>,
    last_voltage: Option<f32>,
    last_loop_rate: Option<f32>,
    leg_odometry: LegOdometry,
    odometry_sender: watch::Sender<GaitOdometry>,
}

impl MotionControllerLoop {
    async fn new(
        mut ik_controller: Box<dyn IkControllable>,
        command_receiver: last_message_channel::Receiver<MotionControllerCommand>,
        blocking_command_receiver: mpsc::Receiver<BlockingCommand>,
        control_loop_rate_tracker: RateTracker,
        high_five_receiver: Receiver<HighFiveCommand>,
        orientation_status: OrientationStatus,
        status_sender: watch::Sender<MotionStatus>,
    ) -> HopperResult<Self> {
        let last_written_pose = with_timeout(
            STARTUP_SERVO_READ_TIMEOUT,
            ik_controller.read_leg_positions(),
        )
        .await?;
        Ok(Self {
            ik_controller,
            command_receiver,
            blocking_command_receiver,
            command: MotionControllerCommand::default(),
            current_body_state: BodyState::Grounded,
            last_tripod: Tripod::LRL,
            last_written_pose,
            current_rotation: UnitQuaternion::identity(),
            current_translation: Vector3::zeros(),
            base_relaxed: *stance::relaxed_stance(),
            lrl_reset: false,
            rlr_reset: false,
            last_voltage_read: Instant::now(),
            dance_moves: VecDeque::new(),
            control_loop_rate_tracker,
            was_single_leg_mode: false,
            high_five_receiver,
            last_hardware_error_sound_player: Instant::now(),
            orientation_status,
            last_abduction_speech: None,
            gait_engine: GaitSelector::new(GaitType::default()),
            last_gait_tick: Instant::now(),
            settling_after_gait: false,
            status_sender,
            last_voltage: None,
            last_loop_rate: None,
            leg_odometry: LegOdometry::default(),
            odometry_sender: watch::Sender::new(GaitOdometry::default()),
        })
    }

    /// Attempt to estimate current body state
    async fn estimate_current_body_state(&mut self) -> HopperResult<BodyState> {
        self.last_written_pose = self.ik_controller.read_leg_positions().await?;

        let z_heights: Vec<_> = self
            .last_written_pose
            .as_legs()
            .iter()
            .map(|position| position.z)
            .collect();

        // estimate based on height of legs
        let standing_z_position = stance::STANDING_LEG_HEIGHT;
        const TOLERANCE_DISTANCE: f32 = 0.015;

        // check if all legs are in standing height
        let standing = z_heights
            .iter()
            .all(|&z| (z - standing_z_position).abs() < TOLERANCE_DISTANCE);

        if standing {
            Ok(BodyState::Standing)
        } else {
            // if grounded check if we are likely folded
            let folded = FoldingManager::new(&mut self.ik_controller)
                .await?
                .check_if_folded();
            if folded {
                Ok(BodyState::Folded)
            } else {
                Ok(BodyState::Grounded)
            }
        }
    }

    async fn initialize_body_state(&mut self) -> HopperResult<()> {
        let estimate = self.estimate_current_body_state().await?;
        info!("Estimated body state to be {:?}", estimate);
        self.current_body_state = estimate;
        Ok(())
    }

    async fn read_current_pose(&mut self) -> HopperResult<()> {
        self.last_written_pose = self.ik_controller.read_leg_positions().await?;
        Ok(())
    }

    async fn run(mut self) -> anyhow::Result<()> {
        tracing::info!("Running motion controller");
        loop {
            match self.control_loop().await {
                Err(error) => {
                    error!("Control loop error {}", error);
                    match error {
                        HopperError::ServoBusTimeout(timeout) => {
                            // Retrying on the same serial port doesn't help, a fresh process
                            // opens it again. systemd restarts the service on failure.
                            error!(
                                ?timeout,
                                "Servo bus not responding. Exiting so the service restarts"
                            );
                            _ = IocContainer::global_instance()
                                .service::<SpeechService>()?
                                .play_sound(SERVO_BUS_FAILURE_SOUND)
                                .await;
                            std::process::exit(1);
                        }
                        HopperError::GenericIkError => {
                            warn!("Error is generic IK error. Restarting");

                            IocContainer::global_instance()
                                .service::<SpeechService>()?
                                .play_sound("hopper_sounds/ik_failure.wav")
                                .await?;

                            // Attempt recovery
                            self.command = MotionControllerCommand::default();
                            self.current_body_state = BodyState::Grounded;
                            self.ik_controller.disable_motors().await?;
                            tokio::time::sleep(Duration::from_millis(500)).await;
                            self.dance_moves.clear();
                            self.read_current_pose().await?;
                        }
                        error if error.is_recoverable_driver_error() => {
                            info!("Error is recoverable. Restarting controller");
                            self.play_hardware_error_sound().await?;
                            self.attempt_motor_recovery().await?;
                        }
                        error => {
                            error!("Error is not recoverable. Stopping controller");
                            IocContainer::global_instance()
                                .service::<SpeechService>()?
                                .say_eleven_with_default_voice(
                                    "Motion controller loop encountered an unrecoverable error",
                                )
                                .await?;
                            return Err(error.into());
                        }
                    }
                }
                Ok(()) => {
                    info!("Control loop exited cleanly. Stopping controller");
                    return Ok(());
                }
            }
        }
    }

    async fn attempt_motor_recovery(&mut self) -> HopperResult<()> {
        const MAX_ATTEMPTS: usize = 30;
        for attempts in 0..MAX_ATTEMPTS {
            warn!(attempts, "attempting  to recover motors");
            if let Ok(()) = self.attempt_motor_recovery_internal().await {
                return Ok(());
            }
            tokio::time::sleep(Duration::from_millis(200)).await;
        }
        error!("Failed to recover motors after {} attempts", MAX_ATTEMPTS);
        Ok(())
    }

    async fn attempt_motor_recovery_internal(&mut self) -> HopperResult<()> {
        warn!("Attempting motor recovery");
        self.clear_serial_io_buffers().await?;
        self.scan_motors().await?;
        self.read_current_pose().await?;
        Ok(())
    }

    async fn stand_up(&mut self) -> HopperResult<()> {
        self.read_current_pose().await?;
        self.transition_direct(
            &[&self.last_written_pose.clone(), stance::grounded_stance()],
            0.005,
        )
        .await?;
        self.transition_direct(
            &[stance::grounded_stance(), stance::relaxed_wide_stance()],
            0.003,
        )
        .await?;
        self.transition_step(&[stance::relaxed_wide_stance(), stance::relaxed_stance()])
            .await?;
        Ok(())
    }

    async fn sit_down(&mut self) -> HopperResult<()> {
        self.transition_step(&[stance::relaxed_stance(), stance::relaxed_wide_stance()])
            .await?;
        self.transition_direct(
            &[stance::relaxed_wide_stance(), stance::grounded_stance()],
            MAX_MOVE,
        )
        .await?;
        self.ik_controller.disable_motors().await?;
        Ok(())
    }

    /// Move over sequence of LegPositions using direct motions
    async fn transition_direct(
        &mut self,
        states: &[&LegPositions],
        stride: f32,
    ) -> HopperResult<()> {
        let mut interval = time::interval(TICK_DURATION);
        interval.set_missed_tick_behavior(time::MissedTickBehavior::Skip);
        for pose in states {
            for new_pose in self.last_written_pose.to_move_towards_iter(pose, stride) {
                self.ik_controller.move_to_positions(&new_pose).await?;
                self.last_written_pose = new_pose;
                interval.tick().await;
            }
        }
        Ok(())
    }

    /// Move over sequence of LegPositions using step transitions
    ///
    /// Uses the last tripod to alternate steps
    async fn transition_step(&mut self, states: &[&LegPositions]) -> HopperResult<()> {
        let step_height = self.command.gait_config.non_walk_step_height();
        let mut interval = time::interval(TICK_DURATION);
        interval.set_missed_tick_behavior(time::MissedTickBehavior::Skip);
        for pose in states {
            self.last_tripod.invert();
            let target = self
                .last_written_pose
                .merge_with(pose, self.last_tripod.as_flag());
            for new_pose in StepIterator::step(
                self.last_written_pose,
                target,
                MAX_MOVE,
                step_height,
                self.last_tripod,
                false,
            ) {
                self.ik_controller.move_to_positions(&new_pose).await?;
                self.last_written_pose = new_pose;
                interval.tick().await;
            }
            self.last_tripod.invert();
            let target = self
                .last_written_pose
                .merge_with(pose, self.last_tripod.as_flag());
            for new_pose in StepIterator::step(
                self.last_written_pose,
                target,
                MAX_MOVE,
                step_height,
                self.last_tripod,
                false,
            ) {
                self.ik_controller.move_to_positions(&new_pose).await?;
                self.last_written_pose = new_pose;
                interval.tick().await;
            }
        }
        Ok(())
    }

    /// shifts transformation towards desired pose
    fn shift_transformation(&mut self) {
        let (new_translation, _moved) = self.current_translation.move_towards(
            &self.command.linear_translation,
            &self.command.gait_config.body_translation_step(),
        );
        self.current_translation = new_translation;

        let (new_rotation, _moved) = self.current_rotation.rotate_towards(
            &self.command.body_rotation,
            self.command.gait_config.body_rotation_step(),
        );
        self.current_rotation = new_rotation;
    }

    fn transformed_relaxed(&self) -> LegPositions {
        self.base_relaxed
            .transform(self.current_translation, self.current_rotation)
    }

    fn should_reset_legs(&self) -> bool {
        !(self.lrl_reset && self.rlr_reset)
    }

    async fn scan_motors(&mut self) -> HopperResult<()> {
        self.ik_controller.scan_motors().await?;
        Ok(())
    }

    async fn clear_serial_io_buffers(&mut self) -> HopperResult<()> {
        self.ik_controller.clear_serial_io_buffers().await?;
        Ok(())
    }

    async fn handle_body_state_transition(
        &mut self,
        desired_body_state: BodyState,
    ) -> HopperResult<()> {
        if self.current_body_state != desired_body_state {
            info!(
                "Transitioning body state from {:?} to {:?}",
                self.current_body_state, desired_body_state
            );
        }
        match (self.current_body_state, desired_body_state) {
            (BodyState::Folded, BodyState::Grounded) => {
                IocContainer::global_instance()
                    .service::<FaceController>()?
                    .larson_scanner(crate::face::driver::PURPLE)?;
                FoldingManager::new(&mut self.ik_controller)
                    .await?
                    .unfold_on_ground()
                    .await?;
            }
            (BodyState::Folded, BodyState::Standing) => {
                IocContainer::global_instance()
                    .service::<FaceController>()?
                    .larson_scanner(crate::face::driver::PURPLE)?;
                FoldingManager::new(&mut self.ik_controller)
                    .await?
                    .unfold_on_ground()
                    .await?;
                self.stand_up().await?;
            }
            (BodyState::Grounded, BodyState::Standing) => {
                self.stand_up().await?;
            }
            (BodyState::Standing, BodyState::Grounded) => {
                self.sit_down().await?;
            }
            (BodyState::Standing, BodyState::Folded) => {
                self.sit_down().await?;
                FoldingManager::new(&mut self.ik_controller)
                    .await?
                    .fold_on_ground()
                    .await?;
                IocContainer::global_instance()
                    .service::<FaceController>()?
                    .off()?;
            }
            (BodyState::Grounded, BodyState::Folded) => {
                FoldingManager::new(&mut self.ik_controller)
                    .await?
                    .fold_on_ground()
                    .await?;
                IocContainer::global_instance()
                    .service::<FaceController>()?
                    .off()?;
            }
            (BodyState::Grounded, BodyState::Grounded) => {
                // do nothing
            }
            (BodyState::Standing, BodyState::Standing) => {
                // do nothing
            }
            (BodyState::Folded, BodyState::Folded) => {
                // do nothing
            }
        }
        self.current_body_state = desired_body_state;

        Ok(())
    }

    async fn control_loop(&mut self) -> HopperResult<()> {
        tracing::info!("Starting control loop");
        // try to estimate current body state
        with_timeout(STARTUP_SERVO_READ_TIMEOUT, self.initialize_body_state()).await?;

        let mut interval = time::interval(TICK_DURATION);
        interval.set_missed_tick_behavior(time::MissedTickBehavior::Skip);
        loop {
            self.publish_status(false);
            match self.command_receiver.try_recv() {
                Ok(Some(command)) => self.command = command,
                Err(_) => {
                    warn!("Motion command sender gone. Exiting control loop");
                    break;
                }
                _ => (),
            }

            let blocking_command = self.blocking_command_receiver.try_recv_optional().unwrap();
            if let Some(blocking_command) = blocking_command {
                match blocking_command {
                    BlockingCommand::Terminate => {
                        info!("Terminate command received. Exiting control loop");
                        break;
                    }
                    BlockingCommand::Choreography(dance_move) => {
                        self.dance_moves.push_back(dance_move);
                    }
                    BlockingCommand::DisableMotors => {
                        self.ik_controller.disable_motors().await?;
                        continue;
                    }
                    BlockingCommand::SetCompliance(compliance) => {
                        self.ik_controller
                            .set_body_compliance_slope(compliance)
                            .await?;
                        continue;
                    }
                    BlockingCommand::SetMotorSpeed(speed) => {
                        self.ik_controller.set_body_motor_speed(speed).await?;
                        continue;
                    }
                    BlockingCommand::SetBodyState(new_body_state) => {
                        self.publish_status(true);
                        self.handle_body_state_transition(new_body_state).await?;
                        continue;
                    }
                }
            }

            // panic if we are held upside down
            // folded is excluded so that hopper can be carried while folded
            if self.orientation_status.is_upside_down()
                && self.current_body_state != BodyState::Folded
            {
                self.handle_abduction_panic().await?;
                continue;
            }

            // measure voltage only if not walking
            if !self.command.move_command.should_move()
                && self.last_voltage_read.elapsed() > VOLTAGE_READ_PERIOD
            {
                self.last_voltage_read = Instant::now();
                match self.ik_controller.read_mean_voltage().await {
                    Ok(voltage) => {
                        // TODO(David): Figure out a better way to propagate this
                        tracing::debug!("Voltage is {}", voltage);
                        self.last_voltage = Some(voltage);
                    }
                    Err(error) => {
                        error!(?error, "Failed to read voltage: {:?}", error);
                        self.play_hardware_error_sound().await?;
                        warn!("Clearing driver io buffers");
                        self.ik_controller.clear_serial_io_buffers().await?;
                    }
                }
            }

            // only walk if standing
            if self.current_body_state == BodyState::Standing {
                // only do high fives if standing
                let high_five_command = self.high_five_receiver.try_recv();
                if let Ok(high_five_command) = high_five_command {
                    self.publish_status(true);
                    HighFiveDetector::execute_high_five(
                        &mut self.ik_controller,
                        self.base_relaxed.to_owned(),
                        high_five_command,
                    )
                    .await?;
                    continue;
                }

                if self
                    .command
                    .move_deadline
                    .is_some_and(|time| Instant::now() >= time)
                {
                    self.command.move_command = MoveCommand::default();
                    self.command.move_deadline = None;
                }

                if let Some(single_leg_command) = self.command.single_leg_mode_command {
                    // single leg mode
                    let new_position = single_leg_command_handler(
                        &mut self.ik_controller,
                        self.base_relaxed,
                        single_leg_command,
                    )
                    .await?;
                    self.last_written_pose = new_position;
                    interval.tick().await;
                    self.was_single_leg_mode = true;
                    continue;
                } else if self.was_single_leg_mode {
                    // recover from single leg mode
                    self.was_single_leg_mode = false;
                    let relaxed = self.transformed_relaxed();
                    self.transition_direct(&[&self.last_written_pose.clone(), &relaxed], 0.005)
                        .await?;
                    continue;
                }

                if self.gait_engine.requested_gait() != self.command.gait {
                    self.gait_engine.request_gait(self.command.gait);
                }
                let original_gait = self.gait_engine.gait().is_original();

                if !original_gait
                    && (self.command.move_command.should_move()
                        || self.gait_engine.is_active()
                        || self.should_reset_legs())
                {
                    self.gait_engine_tick().await?;
                    interval.tick().await;
                } else if original_gait
                    && (self.command.move_command.should_move() || self.should_reset_legs())
                {
                    self.last_tripod.invert();
                    let target = step_with_relaxed_transformation(
                        &self.last_written_pose,
                        &self.transformed_relaxed(),
                        &self.last_tripod,
                        self.command.move_command,
                    );
                    let grounded = leg_mask(!self.last_tripod.as_flag());
                    for new_pose in TimedStepIterator::step(
                        self.last_written_pose,
                        target,
                        self.command.move_command.step_time(),
                        self.command.move_command.step_height(),
                        GROUNDED_STEP_HEIGHT,
                        self.last_tripod,
                        self.command.move_command.aggressive_leg_lift(),
                    ) {
                        self.shift_transformation();
                        self.ik_controller.move_to_positions(&new_pose).await?;
                        self.record_motion(&new_pose, grounded, true);
                        self.last_written_pose = new_pose;
                        self.control_loop_rate_tracker.tick();
                        interval.tick().await;
                    }
                    match self.last_tripod {
                        Tripod::LRL => self.lrl_reset = true,
                        Tripod::RLR => self.rlr_reset = true,
                    }
                    if self.command.move_command.should_move() {
                        // invalidate legs if moving
                        self.lrl_reset = false;
                        self.rlr_reset = false;
                    }
                } else {
                    // shift transformation
                    self.shift_transformation();
                    // we can do transformations here
                    let transformed_pose = self.transformed_relaxed();
                    let (pose, settling) = idle_pose(
                        &self.last_written_pose,
                        &transformed_pose,
                        self.settling_after_gait,
                    );
                    self.settling_after_gait = settling;
                    if self.last_written_pose != pose {
                        self.ik_controller.move_to_positions(&pose).await?;
                        self.record_motion(&pose, [true; 6], false);
                        self.last_written_pose = pose;
                    } else if self.leg_odometry.pose().walking {
                        self.record_motion(&pose, [true; 6], false);
                    }
                    // dances start from the idle pose
                    let dance_move = if self.settling_after_gait {
                        None
                    } else {
                        self.dance_moves.pop_front()
                    };
                    if let Some(dance_move) = dance_move {
                        self.publish_status(true);
                        let transformed_relaxed = self.transformed_relaxed();
                        Choreographer::new(&mut self.ik_controller, transformed_relaxed)?
                            .execute_move(dance_move)
                            .await?;
                    }
                    // sleep if not walking
                    self.control_loop_rate_tracker.tick();
                    interval.tick().await;
                }
            } else {
                if self.leg_odometry.pose().walking {
                    self.leg_odometry.set_walking(false);
                    self.odometry_sender.send_replace(self.leg_odometry.pose());
                }
                // sleep if not standing
                self.control_loop_rate_tracker.tick();
                interval.tick().await;
            }
            if let Some(report) = self.control_loop_rate_tracker.report().await? {
                debug!(?report, "motor move rate");
                self.last_loop_rate = Some(report.fps);
            }
        }
        Ok(())
    }

    /// Integrate the body motion from the last written pose to `new_pose`
    /// and share it with [`MotionController::gait_odometry`]
    fn record_motion(&mut self, new_pose: &LegPositions, grounded: [bool; 6], walking: bool) {
        self.leg_odometry
            .step(&self.last_written_pose, new_pose, grounded);
        self.leg_odometry.set_walking(walking);
        self.odometry_sender.send_replace(self.leg_odometry.pose());
    }

    /// Share the current state with [`MotionController::status_receiver`]
    ///
    /// Only notifies receivers when something changed.
    fn publish_status(&self, busy: bool) {
        let status = MotionStatus {
            body_state: self.current_body_state,
            navigation_ready: self.current_body_state == BodyState::Standing
                && !busy
                && !self.orientation_status.is_upside_down(),
            voltage: self.last_voltage,
            loop_rate_hz: self.last_loop_rate,
        };
        self.status_sender.send_if_modified(|current| {
            if *current != status {
                *current = status;
                true
            } else {
                false
            }
        });
    }

    /// Advance the phase based gait engine by one tick
    async fn gait_engine_tick(&mut self) -> HopperResult<()> {
        self.gait_engine.set_config(self.command.gait_config);
        // something else moved the legs since the last gait tick
        // (high five, single leg mode, error recovery...). Pick up from there.
        let engine_out_of_sync =
            self.gait_engine.is_active() && self.gait_engine.positions() != self.last_written_pose;
        if !self.gait_engine.is_active() || engine_out_of_sync {
            info!("Starting {:?} gait", self.gait_engine.gait());
            self.settling_after_gait = false;
            self.gait_engine.start(&self.last_written_pose);
            self.last_gait_tick = Instant::now() - TICK_DURATION;
        }
        let dt = self.last_gait_tick.elapsed().as_secs_f32();
        self.last_gait_tick = Instant::now();

        self.shift_transformation();
        let grounded_before = self.gait_engine.grounded_legs();
        let new_pose =
            self.gait_engine
                .tick(dt, &self.transformed_relaxed(), &self.command.move_command);
        self.ik_controller.move_to_positions(&new_pose).await?;
        let grounded_after = self.gait_engine.grounded_legs();
        let grounded = leg_odometry::grounded_through(grounded_before, grounded_after);
        self.record_motion(&new_pose, grounded, self.gait_engine.is_active());
        self.last_written_pose = new_pose;
        self.control_loop_rate_tracker.tick();

        if !self.gait_engine.is_active() {
            info!("Gait engine stopped");
            // Legs are back in neutral, or within the home limits of the Phoenix gaits.
            // The idle code slides them the rest of the way.
            // Original tripod doesn't need to reset them.
            self.lrl_reset = true;
            self.rlr_reset = true;
            self.settling_after_gait = true;
        }
        Ok(())
    }

    /// Squirm in panic until righted again
    ///
    /// Triggered when the IMU reports that the robot is held upside down
    async fn handle_abduction_panic(&mut self) -> HopperResult<()> {
        warn!("Hopper held upside down. Panicking");
        self.play_abduction_sound().await?;
        self.read_current_pose().await?;
        let relaxed = *stance::relaxed_stance();
        self.transition_direct(&[&self.last_written_pose.clone(), &relaxed], 0.005)
            .await?;
        let orientation_status = self.orientation_status.clone();
        Choreographer::new(&mut self.ik_controller, relaxed)?
            .panic_squirm_while_upside_down(&orientation_status)
            .await?;
        self.last_written_pose = relaxed;
        // legs end up at standing height so the robot will be
        // standing when it's put back down
        self.current_body_state = BodyState::Standing;
        info!("Hopper righted again. Calming down");
        Ok(())
    }

    async fn play_abduction_sound(&mut self) -> HopperResult<()> {
        let should_play = self
            .last_abduction_speech
            .map(|last| last.elapsed() > ABDUCTION_SPEECH_TIMEOUT)
            .unwrap_or(true);
        if should_play {
            self.last_abduction_speech = Some(Instant::now());
            IocContainer::global_instance()
                .service::<SpeechService>()?
                .play_sound(ABDUCTION_SOUND)
                .await?;
        }
        Ok(())
    }

    async fn play_hardware_error_sound(&mut self) -> HopperResult<()> {
        if self.last_hardware_error_sound_player.elapsed() > HARDWARE_ERROR_SOUND_TIMEOUT {
            self.last_hardware_error_sound_player = Instant::now();
            IocContainer::global_instance()
                .service::<SpeechService>()?
                .play_sound(
                    "premium_beat_sounds/sounds/PremiumBeat_0046_sci_fi_beep_electric_4.wav",
                )
                .await?;
        }
        Ok(())
    }
}

/// Which legs are in `legs`, in [`LegPositions::as_legs`] order
pub(crate) fn leg_mask(legs: LegFlags) -> [bool; 6] {
    [
        LegFlags::LEFT_FRONT,
        LegFlags::RIGHT_FRONT,
        LegFlags::LEFT_MIDDLE,
        LegFlags::RIGHT_MIDDLE,
        LegFlags::LEFT_REAR,
        LegFlags::RIGHT_REAR,
    ]
    .map(|leg| legs.contains(leg))
}

/// Pose to write while standing still
///
/// Normally the transformed relaxed pose right away, it only changes as fast as
/// the body transformation does. Right after the gait engine stops the feet can be
/// a few millimeters off it, those slide there at [`MAX_MOVE`] per tick instead of jumping.
/// Returns the pose and whether the feet are still settling.
fn idle_pose(
    last_written: &LegPositions,
    target: &LegPositions,
    settling: bool,
) -> (LegPositions, bool) {
    if !settling {
        return (*target, false);
    }
    let (pose, _) = last_written.move_towards(target, &MAX_MOVE);
    (pose, pose != *target)
}

/// Fail with [`HopperError::ServoBusTimeout`] if `future` takes longer than `duration`
async fn with_timeout<T>(
    duration: Duration,
    future: impl std::future::Future<Output = HopperResult<T>>,
) -> HopperResult<T> {
    time::timeout(duration, future)
        .await
        .map_err(|_| HopperError::ServoBusTimeout(duration))?
}

pub trait RotateTowards {
    type Item;

    fn rotate_towards(&self, target: &Self, max_rotation: f32) -> (Self::Item, bool);
}

impl RotateTowards for UnitQuaternion<f32> {
    type Item = UnitQuaternion<f32>;

    fn rotate_towards(
        &self,
        target: &UnitQuaternion<f32>,
        max_rotation: f32,
    ) -> (UnitQuaternion<f32>, bool) {
        if self == target {
            return (*target, false);
        }
        let angle = self.angle_to(target);
        if angle <= max_rotation {
            return (*target, true);
        }
        (self.nlerp(target, max_rotation / angle), true)
    }
}

async fn single_leg_command_handler(
    ik_controller: &mut Box<dyn IkControllable>,
    relaxed_positions: LegPositions,
    single_leg_command: SingleLegCommand,
) -> HopperResult<LegPositions> {
    let selected_legs = relaxed_positions.selected_legs(single_leg_command.leg);

    let target_positions: Vec<_> = selected_legs
        .iter()
        .map(|leg_position| {
            Point3::new(
                leg_position.x * 1.3,
                leg_position.y * 1.3,
                leg_position.z + 0.05,
            ) + single_leg_command.translation
        })
        .collect();

    let selected_legs = relaxed_positions.selected_legs(single_leg_command.leg);
    // slightly rotate away from selected leg
    let (x, y) = if selected_legs.len() == 1 {
        selected_legs
            .first()
            .map(|point| point.coords.normalize())
            .map(|vector| (vector.x, vector.y))
            .unwrap_or_default()
    } else {
        (0.0, 0.0)
    };

    let rotation =
        UnitQuaternion::from_euler_angles(-3_f32.to_radians() * y, 3_f32.to_radians() * x, 0.0);

    let mut desired_position =
        relaxed_positions.transform(Vector3::new(0_f32, 0_f32, -0.03_f32), rotation);

    desired_position.updated_from_selected_legs(&target_positions, single_leg_command.leg)?;

    ik_controller.move_to_positions(&desired_position).await?;

    Ok(desired_position)
}

#[cfg(test)]
mod tests {
    use approx::assert_relative_eq;

    use super::*;

    #[tokio::test]
    async fn with_timeout_fails_on_hang() {
        let result: HopperResult<()> =
            with_timeout(Duration::from_millis(10), std::future::pending()).await;
        assert!(matches!(result, Err(HopperError::ServoBusTimeout(_))));
    }

    #[tokio::test]
    async fn with_timeout_passes_results_through() {
        let result = with_timeout(Duration::from_secs(1), async { Ok(5) }).await;
        assert_eq!(result.unwrap(), 5);
        let result: HopperResult<()> = with_timeout(Duration::from_secs(1), async {
            Err(HopperError::GenericIkError)
        })
        .await;
        assert!(matches!(result, Err(HopperError::GenericIkError)));
    }

    #[test]
    fn leg_mask_follows_as_legs_order() {
        let positions = *stance::relaxed_stance();
        let lrl = positions.selected_legs(LegFlags::LRL_TRIPOD);
        let masked: Vec<_> = positions
            .as_legs()
            .into_iter()
            .zip(leg_mask(LegFlags::LRL_TRIPOD))
            .filter(|(_, selected)| *selected)
            .map(|(position, _)| position)
            .collect();
        assert_eq!(masked.len(), 3);
        for position in masked {
            assert!(lrl.contains(&position));
        }
        assert_eq!(
            leg_mask(!LegFlags::LRL_TRIPOD),
            leg_mask(LegFlags::RLR_TRIPOD)
        );
    }

    #[test]
    fn idle_pose_follows_target_unless_settling() {
        let target = *stance::relaxed_stance();
        let off = target.transform(Vector3::new(0.01, 0.0, 0.0), UnitQuaternion::identity());
        assert_eq!(idle_pose(&off, &target, false), (target, false));
    }

    #[test]
    fn idle_pose_slides_feet_after_gait_stops() {
        let target = *stance::relaxed_stance();
        let mut pose = target.transform(
            Vector3::new(0.005, -0.003, 0.0),
            UnitQuaternion::from_euler_angles(0.0, 0.0, 5.0_f32.to_radians()),
        );
        let mut settling = true;
        let mut ticks = 0;
        while settling {
            let (next, still_settling) = idle_pose(&pose, &target, settling);
            assert!(next.longest_distance(&pose) <= MAX_MOVE + 1e-6);
            pose = next;
            settling = still_settling;
            ticks += 1;
            assert!(ticks < 100, "never settled");
        }
        assert!(ticks > 5);
        assert_eq!(pose, target);
    }

    #[test]
    fn rotate_towards_single_step() {
        let a = UnitQuaternion::<f32>::identity();
        let b = UnitQuaternion::from_euler_angles(std::f32::consts::PI, 0.0, 0.0);
        let (res, rotated) = a.rotate_towards(&b, std::f32::consts::PI);
        assert!(rotated);
        assert_relative_eq!(b, res);
    }

    #[test]
    fn rotate_towards_no_overshoot() {
        let a = UnitQuaternion::<f32>::identity();
        let b = UnitQuaternion::from_euler_angles(std::f32::consts::PI, 0.0, 0.0);
        let (res, rotated) = a.rotate_towards(&b, std::f32::consts::PI * 2.0);
        assert!(rotated);
        assert_relative_eq!(b, res);
    }

    #[test]
    fn rotate_towards_already_rotated() {
        let a = UnitQuaternion::<f32>::identity();
        let (res, rotated) = a.rotate_towards(&a, std::f32::consts::PI);
        assert!(!rotated);
        assert_relative_eq!(a, res);
    }

    #[test]
    fn rotate_towards_half_hardcoded() {
        let start = UnitQuaternion::<f32>::identity();
        let target =
            UnitQuaternion::from_axis_angle(&Vector3::y_axis(), std::f32::consts::PI * 0.5);
        let expected =
            UnitQuaternion::from_axis_angle(&Vector3::y_axis(), std::f32::consts::PI * 0.25);
        let (res, rotated) = start.rotate_towards(&target, std::f32::consts::PI * 0.25);
        assert!(rotated);
        assert_relative_eq!(expected, res);
    }

    #[test]
    fn rotate_towards_half_with_nlerp() {
        let start = UnitQuaternion::<f32>::identity();
        let target =
            UnitQuaternion::from_axis_angle(&Vector3::y_axis(), std::f32::consts::PI * 0.5);
        let expected = start.nlerp(&target, 0.5);
        let (res, rotated) = start.rotate_towards(&target, std::f32::consts::PI * 0.25);
        assert!(rotated);
        assert_relative_eq!(expected, res);
    }
}
