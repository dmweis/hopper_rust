use super::protocol::{self, ClientMessage, ServerMessage, Status};
use super::{assets, ControlCommand, WebLink};
use crate::configuration::WebConfig;
use crate::high_five::HighFiveServiceController;
use crate::ioc_container::IocContainer;
use crate::lidar::LidarServiceController;
use crate::motion_controller::MotionStatus;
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
use std::{net::SocketAddr, sync::Arc, time::Duration};
use tokio::sync::{mpsc::error::TrySendError, watch};
use tracing::*;

/// Number of random astromech sounds the Beeps button plays
const ASTROMECH_BEEP_COUNT: u32 = 6;

struct AppState {
    link: WebLink,
    motion_status: watch::Receiver<MotionStatus>,
    zenoh_session: Arc<zenoh::Session>,
}

/// Serve the web interface
///
/// Failing to bind is logged and doesn't stop the robot, the Steam Controller still works.
pub async fn start_web_server(
    config: &WebConfig,
    link: WebLink,
    motion_status: watch::Receiver<MotionStatus>,
    zenoh_session: Arc<zenoh::Session>,
) {
    let listener = match tokio::net::TcpListener::bind(&config.listen).await {
        Ok(listener) => listener,
        Err(error) => {
            error!(listen = %config.listen, %error, "Failed to start web interface");
            return;
        }
    };
    info!(listen = %config.listen, "Serving web interface");

    let state = Arc::new(AppState {
        link,
        motion_status,
        zenoh_session,
    });
    let app = Router::new()
        .route("/ws", get(websocket_handler))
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
    let mut status_interval = tokio::time::interval(Duration::from_secs(1));
    // whether this browser is the one driving, so a disconnect only stops its own driving
    let mut driving = false;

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
                            ClientMessage::Drive { .. } | ClientMessage::Pose { .. } => driving = true,
                            ClientMessage::Stop => driving = false,
                            _ => (),
                        }
                        handle_message(message, state).await;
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
            _ = status_interval.tick() => {
                if let Err(error) = send_status(&mut socket, state).await {
                    break Err(error);
                }
            }
        }
    };

    if driving {
        info!("Web remote that was driving left. Stopping");
        _ = state.link.commands.send(ControlCommand::Stop).await;
    }
    result
}

async fn send(socket: &mut WebSocket, message: &ServerMessage) -> anyhow::Result<()> {
    let json = serde_json::to_string(message)?;
    socket.send(Message::Text(json.into())).await?;
    Ok(())
}

async fn send_status(socket: &mut WebSocket, state: &AppState) -> anyhow::Result<()> {
    let lidar_active = IocContainer::global_instance()
        .service::<LidarServiceController>()
        .ok()
        .map(|lidar| lidar.is_active());
    let status = Status {
        control: state.link.status.borrow().clone(),
        motion: *state.motion_status.borrow(),
        lidar_active,
    };
    send(socket, &ServerMessage::Status(Box::new(status))).await
}

async fn handle_message(message: ClientMessage, state: &AppState) {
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
            // same as D-pad left on the Steam Controller
            info!(active, "Web remote setting lidar and high five detection");
            let ioc = IocContainer::global_instance();
            match (
                ioc.service::<HighFiveServiceController>(),
                ioc.service::<LidarServiceController>(),
            ) {
                (Ok(high_five), Ok(lidar)) => {
                    high_five.set_active(active);
                    lidar.set_active(active);
                }
                _ => warn!("Lidar services not available"),
            }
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

/// Pass a command to the face and speech controllers, which listen on zenoh
async fn put(state: &AppState, topic: &str, payload: String) {
    if let Err(error) = state.zenoh_session.put(topic, payload).await {
        error!(%error, topic, "Failed to publish web remote command");
    }
}
