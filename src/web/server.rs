use super::protocol::{self, ClientMessage, ServerMessage, Status};
use super::{assets, ControlCommand, WebLink};
use crate::configuration::WebConfig;
use crate::face_tracking::FaceTrackingService;
use crate::ioc_container::IocContainer;
use crate::mapping_client::MappingClient;
use crate::motion_controller::MotionStatus;
use crate::navigation::BROWSER_TIMEOUT;
use crate::sensors::Sensors;
use crate::zenoh_remotes::face_controller::RESET_FACE_COMMAND;
use crate::zenoh_remotes::topic_consts::{
    FACE_ANIMATION_SUBSCRIBER, FACE_COLOR_SUBSCRIBER, FACE_RANDOM_SUBSCRIBER,
    SPEECH_PLAY_SOUND_RANDOM_SUBSCRIBER, SPEECH_SAY_ASTROMECH_RANDOM_SUBSCRIBER,
    SPEECH_SAY_SUBSCRIBER,
};
use axum::{
    extract::{
        ws::{Message, WebSocket, WebSocketUpgrade},
        ConnectInfo, State,
    },
    http::{header, StatusCode, Uri},
    response::{IntoResponse, Response},
    routing::get,
    Router,
};
use serde::{Deserialize, Serialize};
use std::{
    net::SocketAddr,
    sync::Arc,
    time::{Duration, Instant},
};
use tokio::sync::{
    mpsc::{self, error::TrySendError},
    watch,
};
use tracing::*;

/// Number of random astromech sounds the Beeps button plays
const ASTROMECH_BEEP_COUNT: u32 = 6;

pub(super) struct AppState {
    link: WebLink,
    motion_status: watch::Receiver<MotionStatus>,
    zenoh_session: Arc<zenoh::Session>,
    pub(super) mapping: Option<MappingClient>,
    wake_word_privacy_topic: String,
    wake_word_listening: watch::Receiver<Option<bool>>,
}

#[derive(Deserialize, Serialize)]
struct WakeWordPrivacyCommand {
    privacy_mode: bool,
}

/// Serve the web interface
///
/// Failing to bind is logged and doesn't stop the robot, the Steam Controller still works.
pub async fn start_web_server(
    config: &WebConfig,
    link: WebLink,
    motion_status: watch::Receiver<MotionStatus>,
    zenoh_session: Arc<zenoh::Session>,
    mapping: Option<MappingClient>,
    wake_word_topic_prefix: &str,
) {
    let listener = match tokio::net::TcpListener::bind(&config.listen).await {
        Ok(listener) => listener,
        Err(error) => {
            error!(listen = %config.listen, %error, "Failed to start web interface");
            return;
        }
    };
    info!(listen = %config.listen, "Serving web interface");

    let wake_word_privacy_topic = format!("{wake_word_topic_prefix}/control/privacy_mode");
    let wake_word_listening =
        track_wake_word_listening(&zenoh_session, &wake_word_privacy_topic).await;
    let state = Arc::new(AppState {
        link,
        motion_status,
        zenoh_session,
        mapping,
        wake_word_privacy_topic,
        wake_word_listening,
    });
    let app = Router::new()
        .route("/ws", get(websocket_handler))
        .merge(super::api::routes())
        .fallback(static_handler)
        .with_state(state);

    tokio::spawn(async move {
        if let Err(error) = axum::serve(
            listener,
            app.into_make_service_with_connect_info::<SocketAddr>(),
        )
        .await
        {
            error!(%error, "Web interface stopped");
        }
    });
}

/// Wakeword accepts privacy commands without publishing its state. Track the last
/// command on the topic, including commands from outside the web interface.
async fn track_wake_word_listening(
    session: &zenoh::Session,
    topic: &str,
) -> watch::Receiver<Option<bool>> {
    let subscriber = match session.declare_subscriber(topic).await {
        Ok(subscriber) => subscriber,
        Err(error) => {
            warn!(%error, topic, "Failed to subscribe to Wakeword privacy commands");
            return watch::channel(None).1;
        }
    };
    let (status, receiver) = watch::channel(Some(true));
    tokio::spawn(async move {
        while let Ok(sample) = subscriber.recv_async().await {
            if let Ok(command) =
                serde_json::from_slice::<WakeWordPrivacyCommand>(&sample.payload().to_bytes())
            {
                status.send_replace(Some(!command.privacy_mode));
            }
        }
        status.send_replace(None);
    });
    receiver
}

async fn static_handler(uri: Uri) -> Response {
    let path = uri.path().trim_start_matches('/');
    let path = if path.is_empty() { "index.html" } else { path };
    match assets::get(path) {
        Some(contents) => {
            // Vite puts a content hash in everything under assets/
            let cache = if path.starts_with("assets/") {
                "public, max-age=31536000, immutable"
            } else {
                "no-cache"
            };
            (
                [
                    (header::CONTENT_TYPE, assets::content_type(path)),
                    (header::CACHE_CONTROL, cache),
                ],
                contents,
            )
                .into_response()
        }
        None => (StatusCode::NOT_FOUND, "Not found").into_response(),
    }
}

async fn websocket_handler(
    websocket: WebSocketUpgrade,
    ConnectInfo(address): ConnectInfo<SocketAddr>,
    State(state): State<Arc<AppState>>,
) -> Response {
    websocket.on_upgrade(move |socket| async move {
        info!(%address, "Web remote connected");
        if let Err(error) = handle_socket(socket, &state).await {
            warn!(%address, %error, "Web remote connection error");
        }
        info!(%address, "Web remote disconnected");
    })
}

async fn handle_socket(mut socket: WebSocket, state: &AppState) -> anyhow::Result<()> {
    let mut control_status = state.link.status.clone();
    let mut motion_status = state.motion_status.clone();
    let mut mapping_status = state.mapping.as_ref().map(MappingClient::status);
    let mut mapping_pose = state.mapping.as_ref().map(MappingClient::pose);
    let mut wake_word_listening = state.wake_word_listening.clone();
    let mut status_interval = tokio::time::interval(Duration::from_secs(1));
    // whether this browser is the one driving, so a disconnect only stops its own driving
    let mut driving = false;
    let mut navigation_lease: Option<watch::Sender<Instant>> = None;
    // mapping requests take a while, they answer through here so driving isn't held up
    let (replies, mut reply_receiver) = mpsc::channel::<ServerMessage>(16);

    send(
        &mut socket,
        &ServerMessage::Hello(Box::new(protocol::hello())),
    )
    .await?;

    let result = 'connection: loop {
        tokio::select! {
            message = socket.recv() => {
                let text = match message {
                    Some(Ok(Message::Text(text))) => text,
                    Some(Ok(Message::Close(_))) | None => break Ok(()),
                    Some(Ok(_)) => continue,
                    Some(Err(error)) => break Err(error.into()),
                };
                match serde_json::from_str::<ClientMessage>(&text) {
                    Ok(mut message) => {
                        if let ClientMessage::WalkingConfig(config) = &mut message {
                            for error in config.take_invalid_gait_tables() {
                                warn!(%error, "Web remote sent an invalid gait table");
                                let message = ServerMessage::Error { message: error };
                                if let Err(error) = send(&mut socket, &message).await {
                                    break 'connection Err(error);
                                }
                            }
                        }
                        match message {
                            ClientMessage::NavigationStart { target } => {
                                if navigation_lease.as_ref().is_some_and(|lease| !lease.is_closed()) {
                                    continue;
                                }
                                let (lease, browser) = watch::channel(Instant::now());
                                if state.link.commands.send(ControlCommand::NavigationStart { target, browser }).await.is_ok() {
                                    driving = false;
                                    navigation_lease = Some(lease);
                                }
                            }
                            ClientMessage::NavigationKeepalive => {
                                if let Some(lease) = &navigation_lease {
                                    if lease.borrow().elapsed() >= BROWSER_TIMEOUT {
                                        navigation_lease = None;
                                    } else {
                                        lease.send_replace(Instant::now());
                                    }
                                }
                            }
                            ClientMessage::NavigationRelease => navigation_lease = None,
                            message => {
                                match message {
                                    ClientMessage::Drive { .. } | ClientMessage::Pose { .. } => driving = true,
                                    ClientMessage::Stop => {
                                        driving = false;
                                        navigation_lease = None;
                                    }
                                    _ => (),
                                }
                                handle_message(message, state, &replies).await;
                            }
                        }
                    }
                    Err(error) => {
                        warn!(%error, "Bad message from web remote");
                        let message = ServerMessage::Error {
                            message: format!("Bad message: {error}"),
                        };
                        if let Err(error) = send(&mut socket, &message).await {
                            break Err(error);
                        }
                    }
                }
            }
            Ok(()) = control_status.changed() => {
                if let Err(error) = send_status(&mut socket, state).await {
                    break Err(error);
                }
            }
            Ok(()) = motion_status.changed() => {
                if let Err(error) = send_status(&mut socket, state).await {
                    break Err(error);
                }
            }
            Ok(()) = wake_word_listening.changed() => {
                if let Err(error) = send_status(&mut socket, state).await {
                    break Err(error);
                }
            }
            Some(()) = changed(&mut mapping_status) => {
                if let Err(error) = send_status(&mut socket, state).await {
                    break Err(error);
                }
            }
            Some(()) = changed(&mut mapping_pose) => {
                let pose = mapping_pose.as_mut().and_then(|pose| pose.borrow_and_update().clone());
                if let Some(pose) = pose {
                    let message = ServerMessage::MappingPose { pose: (*pose).clone() };
                    if let Err(error) = send(&mut socket, &message).await {
                        break Err(error);
                    }
                }
            }
            Some(message) = reply_receiver.recv() => {
                if let Err(error) = send(&mut socket, &message).await {
                    break Err(error);
                }
            }
            _ = status_interval.tick() => {
                if let Err(error) = send_status(&mut socket, state).await {
                    break Err(error);
                }
            }
        }
    };

    drop(navigation_lease);
    if driving {
        info!("Web remote that was driving left. Stopping");
        _ = state.link.commands.send(ControlCommand::Stop).await;
    }
    result
}

/// Waits for a change, or forever when there's no receiver or its sender is gone
async fn changed<T>(receiver: &mut Option<watch::Receiver<T>>) -> Option<()> {
    if let Some(receiver) = receiver {
        if receiver.changed().await.is_ok() {
            return Some(());
        }
    }
    std::future::pending().await
}

async fn send(socket: &mut WebSocket, message: &ServerMessage) -> anyhow::Result<()> {
    let json = serde_json::to_string(message)?;
    socket.send(Message::Text(json.into())).await?;
    Ok(())
}

async fn send_status(socket: &mut WebSocket, state: &AppState) -> anyhow::Result<()> {
    let sensors = IocContainer::global_instance().service::<Sensors>().ok();
    let status = Status {
        control: state.link.status.borrow().clone(),
        motion: *state.motion_status.borrow(),
        lidar_active: sensors.as_ref().map(|sensors| sensors.lidar_active()),
        high_fives_active: sensors.as_ref().map(|sensors| sensors.high_fives_active()),
        face_tracking_active: IocContainer::global_instance()
            .get::<FaceTrackingService>()
            .map(|face_tracking| face_tracking.is_active()),
        mapping: state
            .mapping
            .as_ref()
            .map(|mapping| mapping.status().borrow().clone()),
        wake_word_listening: *state.wake_word_listening.borrow(),
    };
    send(socket, &ServerMessage::Status(Box::new(status))).await
}

async fn handle_message(
    message: ClientMessage,
    state: &AppState,
    replies: &mpsc::Sender<ServerMessage>,
) {
    let command = match message {
        ClientMessage::Drive { x, y, yaw } => ControlCommand::Drive { x, y, yaw },
        ClientMessage::Pose {
            x,
            y,
            z,
            roll,
            pitch,
            yaw,
        } => ControlCommand::Pose {
            x,
            y,
            z,
            roll,
            pitch,
            yaw,
        },
        ClientMessage::Stop => ControlCommand::Stop,
        ClientMessage::NavigationStart { .. }
        | ClientMessage::NavigationKeepalive
        | ClientMessage::NavigationRelease => return,
        ClientMessage::BodyState { state } => ControlCommand::BodyState(state),
        ClientMessage::WalkingConfig(config) => ControlCommand::WalkingConfig(config.clamped()),
        ClientMessage::SpeedMode { fast } => ControlCommand::SpeedMode { fast },
        ClientMessage::HeightOffset { meters } => {
            let Some(meters) = protocol::LIMITS.height_offset_m.clamp(meters) else {
                return;
            };
            ControlCommand::HeightOffset(meters)
        }
        ClientMessage::Dance { dance } => ControlCommand::Dance(dance),
        ClientMessage::ComplianceSlope { value } => {
            let range = protocol::LIMITS.compliance_slope;
            ControlCommand::ComplianceSlope(value.clamp(range.min as u8, range.max as u8))
        }
        ClientMessage::MotorSpeed { value } => {
            let range = protocol::LIMITS.motor_speed;
            ControlCommand::MotorSpeed(value.clamp(range.min as u16, range.max as u16))
        }
        ClientMessage::ResetSettings => ControlCommand::ResetSettings,
        ClientMessage::FaceColor { color } => {
            return put(state, FACE_COLOR_SUBSCRIBER, color).await;
        }
        ClientMessage::FaceAnimation { animation } => {
            return put(state, FACE_ANIMATION_SUBSCRIBER, animation).await;
        }
        ClientMessage::FaceRandom => {
            return put(state, FACE_RANDOM_SUBSCRIBER, String::new()).await;
        }
        ClientMessage::FaceDefault => {
            return put(
                state,
                FACE_ANIMATION_SUBSCRIBER,
                RESET_FACE_COMMAND.to_owned(),
            )
            .await;
        }
        ClientMessage::Say { text } => {
            let text = text.trim();
            if text.is_empty() {
                return;
            }
            return put(state, SPEECH_SAY_SUBSCRIBER, text.to_owned()).await;
        }
        ClientMessage::RandomAstromech => {
            return put(
                state,
                SPEECH_SAY_ASTROMECH_RANDOM_SUBSCRIBER,
                ASTROMECH_BEEP_COUNT.to_string(),
            )
            .await;
        }
        ClientMessage::RandomSound => {
            return put(state, SPEECH_PLAY_SOUND_RANDOM_SUBSCRIBER, String::new()).await;
        }
        ClientMessage::SetLidar { active } => {
            info!(active, "Web remote setting lidar");
            match IocContainer::global_instance().service::<Sensors>() {
                Ok(sensors) => sensors.set_lidar(active),
                Err(_) => warn!("Lidar services not available"),
            }
            return;
        }
        ClientMessage::SetHighFives { active } => {
            info!(active, "Web remote setting high five detection");
            match IocContainer::global_instance().service::<Sensors>() {
                Ok(sensors) => sensors.set_high_fives(active),
                Err(_) => warn!("Lidar services not available"),
            }
            return;
        }
        ClientMessage::SetFaceTracking { active } => {
            info!(active, "Web remote setting face tracking");
            match IocContainer::global_instance().get::<FaceTrackingService>() {
                Some(face_tracking) => face_tracking.set_active(active),
                None => warn!("Face tracking not available"),
            }
            return;
        }
        ClientMessage::SetWakeWordListening { listening } => {
            let payload = serde_json::json!(WakeWordPrivacyCommand {
                privacy_mode: !listening,
            });
            return put(state, &state.wake_word_privacy_topic, payload.to_string()).await;
        }
        ClientMessage::Mapping { command } => {
            with_mapping(
                state,
                replies,
                command.op(),
                move |mapping, replies| async move {
                    let error = mapping.command(&command).await.err();
                    let refresh_maps = error.is_none() && command.changes_catalog();
                    let reply = ServerMessage::MappingReply {
                        op: command.op(),
                        error,
                    };
                    if replies.send(reply).await.is_ok() && refresh_maps {
                        send_maps(&mapping, &replies).await;
                    }
                },
            )
            .await;
            return;
        }
        ClientMessage::MappingListMaps => {
            with_mapping(state, replies, "list_maps", |mapping, replies| async move {
                send_maps(&mapping, &replies).await;
            })
            .await;
            return;
        }
        ClientMessage::MappingGetMap { map_id, request_id } => {
            with_mapping(state, replies, "get_map", |mapping, replies| async move {
                let message = match mapping.map_points(map_id.as_deref()).await {
                    Ok(map) => ServerMessage::MappingMap {
                        map_id,
                        request_id,
                        points: map.points,
                    },
                    Err(error) => ServerMessage::MappingReply {
                        op: "get_map",
                        error: Some(error),
                    },
                };
                _ = replies.send(message).await;
            })
            .await;
            return;
        }
    };

    // Drive and pose are repeated, dropping one is fine and better than waiting
    let repeated = matches!(
        command,
        ControlCommand::Drive { .. } | ControlCommand::Pose { .. }
    );
    if repeated {
        match state.link.commands.try_send(command) {
            Ok(()) | Err(TrySendError::Full(_)) => (),
            Err(TrySendError::Closed(_)) => error!("Remote control loop is gone"),
        }
    } else if state.link.commands.send(command).await.is_err() {
        error!("Remote control loop is gone");
    }
}

/// Run a mapping service request in the background and answer through `replies`
async fn with_mapping<F, Fut>(
    state: &AppState,
    replies: &mpsc::Sender<ServerMessage>,
    op: &'static str,
    request: F,
) where
    F: FnOnce(MappingClient, mpsc::Sender<ServerMessage>) -> Fut,
    Fut: std::future::Future<Output = ()> + Send + 'static,
{
    match &state.mapping {
        Some(mapping) => {
            tokio::spawn(request(mapping.clone(), replies.clone()));
        }
        None => {
            let message = ServerMessage::MappingReply {
                op,
                error: Some(crate::mapping_client::MappingError {
                    code: "disabled".to_owned(),
                    message: "The mapping client is turned off in Hopper's settings".to_owned(),
                }),
            };
            _ = replies.send(message).await;
        }
    }
}

async fn send_maps(mapping: &MappingClient, replies: &mpsc::Sender<ServerMessage>) {
    let message = match mapping.list_maps().await {
        Ok(maps) => ServerMessage::MappingMaps { maps },
        Err(error) => ServerMessage::MappingReply {
            op: "list_maps",
            error: Some(error),
        },
    };
    _ = replies.send(message).await;
}

/// Pass a command to a controller that listens on Zenoh.
async fn put(state: &AppState, topic: &str, payload: String) {
    if let Err(error) = state.zenoh_session.put(topic, payload).await {
        error!(%error, topic, "Failed to publish web remote command");
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::web::control_link;
    use crate::zenoh_remotes::remote_controller::initial_control_status;
    use tokio::time::timeout;

    #[tokio::test(flavor = "multi_thread", worker_threads = 1)]
    async fn publishes_wake_word_controls_and_face_reset() {
        let mut config = zenoh::Config::default();
        config
            .insert_json5("scouting/multicast/enabled", "false")
            .unwrap();
        config.insert_json5("listen/endpoints", "[]").unwrap();
        let session = Arc::new(zenoh::open(config).await.unwrap());
        let topic = "hopper_test_wakeword/control/privacy_mode";
        let privacy_commands = session.declare_subscriber(topic).await.unwrap();
        let face_commands = session
            .declare_subscriber(FACE_ANIMATION_SUBSCRIBER)
            .await
            .unwrap();
        let mut listening_status = track_wake_word_listening(&session, topic).await;
        let (link, _control_link) = control_link(initial_control_status());
        let (replies, _reply_receiver) = mpsc::channel(1);
        let state = AppState {
            link,
            motion_status: watch::channel(MotionStatus::default()).1,
            zenoh_session: session,
            mapping: None,
            wake_word_privacy_topic: topic.to_owned(),
            wake_word_listening: listening_status.clone(),
        };
        let wait = Duration::from_secs(2);
        assert_eq!(*listening_status.borrow(), Some(true));

        for listening in [false, true] {
            let message = serde_json::json!({
                "type": "set_wake_word_listening",
                "listening": listening,
            });
            handle_message(serde_json::from_value(message).unwrap(), &state, &replies).await;
            let sample = timeout(wait, privacy_commands.recv_async())
                .await
                .unwrap()
                .unwrap();
            let payload: serde_json::Value =
                serde_json::from_slice(&sample.payload().to_bytes()).unwrap();
            assert_eq!(payload, serde_json::json!({"privacy_mode": !listening}));
            timeout(wait, listening_status.changed())
                .await
                .unwrap()
                .unwrap();
            assert_eq!(*listening_status.borrow(), Some(listening));
        }

        let message = serde_json::from_str(r#"{"type":"face_default"}"#).unwrap();
        handle_message(message, &state, &replies).await;
        let sample = timeout(wait, face_commands.recv_async())
            .await
            .unwrap()
            .unwrap();
        assert_eq!(sample.payload().try_to_string().unwrap(), "default");
    }
}
