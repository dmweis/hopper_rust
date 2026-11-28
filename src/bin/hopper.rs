use anyhow::{Context, Result};
use clap::Parser;
#[cfg(target_os = "linux")]
use hopper_rust::camera::start_camera;
use hopper_rust::{
    body_controller::{self, BodyController},
    configuration::get_configuration,
    error::HopperError,
    face::FaceController,
    face_tracking,
    high_five::HighFiveDetector,
    hopper_body_config, ik_controller,
    imu::{imu_enabled_from_env, start_imu_driver, OrientationStatus, IMU_ENABLE_ENV_VAR},
    ioc_container::IocContainer,
    lidar::start_lidar_driver,
    logging,
    mapping_client::start_mapping_client,
    monitoring::start_monitoring_loop,
    motion_controller,
    odometry::start_odometry_publisher,
    openai::start_openai_controller,
    sensors::Sensors,
    speech::SpeechService,
    utilities::RateTracker,
    web,
    zenoh_remotes::{
        face_controller::start_face_controller,
        remote_controller::{
            simple_zenoh_controller, MoveService, STARTUP_COMPLIANCE_SLOPE, STARTUP_MOTOR_SPEED,
        },
        speech_controller::start_speech_controller,
        topic_consts::{HOPPER_CONTROL_LOOP_RATE, HOPPER_MOTOR_RATE, HOPPER_POSE_FRAMES},
    },
};
use std::{
    path::{Path, PathBuf},
    time::Duration,
};
use tracing::*;

/// Hopper body controller
#[derive(Parser)]
#[command(author, version)]
struct Args {
    /// Sets path to body config file (.yaml)
    /// If unset uses default value.
    #[arg(long)]
    body_config: Option<String>,
    /// application configuration
    #[arg(long)]
    config: Option<PathBuf>,

    /// Sets the level of verbosity
    #[arg(short, long, action = clap::ArgAction::Count)]
    verbose: u8,
}

#[tokio::main]
async fn main() -> Result<()> {
    let args: Args = Args::parse();
    logging::setup_tracing(args.verbose);
    info!("Started main controller");

    let app_config = get_configuration(&args.config)?;

    let zenoh_config = app_config.zenoh.get_zenoh_config()?;
    let zenoh_session = zenoh::open(zenoh_config)
        .await
        .map_err(HopperError::ZenohError)?;
    // Session is cheaply cloneable in zenoh 1.x, but the rest of the code shares it as an Arc.
    let zenoh_session = std::sync::Arc::new(zenoh_session);

    let imu_config = match (&app_config.imu, imu_enabled_from_env()) {
        (Some(config), true) => Some(config),
        (Some(_), false) => {
            info!("IMU disabled, set {IMU_ENABLE_ENV_VAR}=1 to enable it");
            None
        }
        (None, true) => {
            warn!("{IMU_ENABLE_ENV_VAR} is set but no IMU is configured");
            None
        }
        (None, false) => {
            info!("No IMU configured");
            None
        }
    };
    let face_port = &app_config.base.face_port;
    let (face_controller, orientation_status, imu_readings) = if let Some(config) = imu_config {
        let (face_controller, readings) = FaceController::open_with_imu(face_port)?;
        let orientation = start_imu_driver(config, readings.clone(), zenoh_session.clone()).await?;
        (face_controller, orientation, Some((config, readings)))
    } else {
        (
            FaceController::open(face_port)?,
            OrientationStatus::default(),
            None,
        )
    };
    let ioc_container = IocContainer::global_instance();
    ioc_container.register(zenoh_session.clone());

    ioc_container.register(face_controller);
    start_face_controller(
        ioc_container.service::<FaceController>()?,
        zenoh_session.clone(),
    )
    .await?;

    let (high_five_detector, high_five_receiver, high_five_service_controller) =
        HighFiveDetector::new();

    let lidar_service_controller =
        start_lidar_driver(zenoh_session.clone(), &app_config.lidar, high_five_detector).await?;

    let sensors = Sensors::new(lidar_service_controller, high_five_service_controller);
    sensors
        .listen_for_lidar_commands(zenoh_session.clone(), &app_config.lidar.state_topic)
        .await?;
    ioc_container.register(sensors.clone());

    let mapping_client = if app_config.mapping.enabled {
        match start_mapping_client(zenoh_session.clone(), &app_config.mapping, sensors.clone())
            .await
        {
            Ok(client) => Some(client),
            Err(error) => {
                error!(%error, "Failed to start the mapping service client");
                None
            }
        }
    } else {
        info!("Mapping service client disabled");
        None
    };

    start_monitoring_loop(zenoh_session.clone()).await?;

    let speech_service = SpeechService::new(
        app_config.tts_service_config.eleven_labs_api_key,
        app_config.tts_service_config.cache_dir_path,
        app_config.tts_service_config.audio_repository_path,
    )
    .await?;

    ioc_container.register(speech_service);

    start_speech_controller(
        ioc_container.service::<SpeechService>()?,
        zenoh_session.clone(),
    )
    .await?;

    let hopper_body_config = args
        .body_config
        .map(|path| hopper_body_config::HopperConfig::load(Path::new(&path)))
        .unwrap_or_else(|| Ok(hopper_body_config::HopperConfig::default()))?;

    let motor_rate_publisher = zenoh_session
        .declare_publisher(HOPPER_MOTOR_RATE)
        .await
        .map_err(HopperError::ZenohError)?;

    let body_controller = body_controller::AsyncBodyController::new(
        &app_config.base.dynamixel_port,
        hopper_body_config.legs.clone(),
        motor_rate_publisher,
    )?;

    let pose_publisher = zenoh_session
        .declare_publisher(HOPPER_POSE_FRAMES)
        .await
        .map_err(HopperError::ZenohError)?;

    let mut ik_controller = ik_controller::IkController::new(
        Box::new(body_controller),
        hopper_body_config,
        pose_publisher,
    );

    // TODO (David): Move to some settings system
    // also maybe tune...
    ik_controller
        .set_compliance_slope(STARTUP_COMPLIANCE_SLOPE)
        .await?;
    ik_controller.set_motor_speed(STARTUP_MOTOR_SPEED).await?;

    let motion_controller_rate_publisher = zenoh_session
        .declare_publisher(HOPPER_CONTROL_LOOP_RATE)
        .await
        .map_err(HopperError::ZenohError)?;

    let motion_controller_rate_reporter =
        RateTracker::new(Duration::from_secs(1), motion_controller_rate_publisher);

    let mut motion_controller = motion_controller::MotionController::new(
        ik_controller,
        motion_controller_rate_reporter,
        high_five_receiver,
        orientation_status,
    )
    .await?;

    if app_config.odometry.enabled {
        start_odometry_publisher(
            zenoh_session.clone(),
            &app_config.odometry,
            imu_readings,
            motion_controller.gait_odometry(),
        )
        .await?;
    } else {
        info!("Odometry disabled");
    }

    let dance_service = motion_controller.create_dance_service();
    ioc_container.register(dance_service);

    let (web_link, control_link) =
        web::control_link(hopper_rust::zenoh_remotes::remote_controller::initial_control_status());
    if app_config.web.enabled {
        web::start_web_server(
            &app_config.web,
            web_link,
            motion_controller.status_receiver(),
            zenoh_session.clone(),
            mapping_client.clone(),
            &app_config.openai.wakeword_topic_prefix,
        )
        .await;
    } else {
        info!("Web interface disabled");
    }

    let (face_look_sender, face_look_receiver) = face_tracking::look_channel();
    #[cfg(target_os = "linux")]
    {
        // off at startup, remotes find it in the IoC container once face tracking is running
        let face_tracking_service = face_tracking::FaceTrackingService::default();
        let camera_frames = start_camera(zenoh_session.clone(), &app_config.camera, {
            let face_tracking_service = face_tracking_service.clone();
            move || face_tracking_service.is_active()
        })
        .await?;
        #[cfg(feature = "face_tracking")]
        match face_tracking::start_face_tracking(
            camera_frames,
            face_look_sender,
            ioc_container.service::<FaceController>()?,
            face_tracking_service.clone(),
        ) {
            Ok(()) => ioc_container.register(face_tracking_service),
            Err(error) => error!("Failed to start face tracking: {error:#}"),
        }
        #[cfg(not(feature = "face_tracking"))]
        drop((camera_frames, face_look_sender, face_tracking_service));
    }
    #[cfg(not(target_os = "linux"))]
    drop(face_look_sender);

    let open_ai_service = start_openai_controller(
        &app_config.openai.api_key,
        &app_config.openai.wakeword_topic_prefix,
        zenoh_session.clone(),
    )
    .await?;

    ioc_container.register(open_ai_service);

    // audio is sent to us transcribed now
    // start_audio_transcribe_service(&app_config.openai.api_key, zenoh_session.clone()).await?;

    // hopper_rust::udp_remote::udp_controller_handler(&mut motion_controller)
    //     .await
    //     .unwrap();

    // announce that we are ready
    {
        let speech_service = ioc_container.service::<SpeechService>()?;

        // speech_service
        //     .play_sound("hopper_sounds/windows_startup.wav")
        //     .await
        //     .unwrap();
        // don't let a TTS failure keep the controller from starting
        match tokio::time::timeout(
            Duration::from_secs(15),
            speech_service.say_eleven_with_default_voice("Hopper ready"),
        )
        .await
        {
            Ok(Ok(())) => {}
            Ok(Err(error)) => warn!("Failed to announce ready: {error:#}"),
            Err(_) => warn!("Timed out announcing ready"),
        }
        // speech_service.say_home_speak("Hopper ready").await.unwrap();
    }

    let (move_service, receiver) = MoveService::new();
    ioc_container.register(move_service);

    simple_zenoh_controller(
        &mut motion_controller,
        zenoh_session.clone(),
        receiver,
        control_link,
        mapping_client,
        sensors,
        face_look_receiver,
    )
    .await
    .context("Controller reader failed")?;
    info!("Controller stopped");

    motion_controller.set_body_state(motion_controller::BodyState::Grounded);
    tokio::time::sleep(Duration::from_secs_f32(2.0)).await;
    motion_controller.disable_motors();
    drop(motion_controller);
    Ok(())
}
