//! Plain HTTP endpoints for scripts and AI agents, next to the WebSocket the page uses
//!
//! ```text
//! GET    /api/mapping/status               mapping service status
//! GET    /api/recordings                   recordings, newest first
//! POST   /api/recordings/start             optional body {"recording_id": "hall-loop"}
//! POST   /api/recordings/stop
//! GET    /api/recordings/<id>.hplidar      download the point clouds
//! GET    /api/recordings/<id>.poses.jsonl  download the poses sidecar
//! DELETE /api/recordings/<id>
//! ```
//!
//! Errors are `{"ok": false, "error": {"code": "...", "message": "..."}}`.

use super::server::AppState;
use crate::mapping_client::{MappingClient, MappingCommand, MappingError, RecordingFile};
use axum::{
    body::{Body, Bytes},
    extract::{Path, State},
    http::{header, StatusCode},
    response::{IntoResponse, Response},
    routing::{get, post},
    Json, Router,
};
use serde::Deserialize;
use serde_json::{json, Value};
use std::sync::Arc;
use tracing::*;

pub(super) fn routes() -> Router<Arc<AppState>> {
    Router::new()
        .route("/api/mapping/status", get(mapping_status))
        .route("/api/recordings", get(list_recordings))
        .route("/api/recordings/start", post(start_recording))
        .route("/api/recordings/stop", post(stop_recording))
        .route(
            "/api/recordings/{name}",
            get(download_recording).delete(delete_recording),
        )
}

fn error_response(status: StatusCode, code: &str, message: &str) -> Response {
    let body = json!({ "ok": false, "error": { "code": code, "message": message } });
    (status, Json(body)).into_response()
}

fn mapping_error(error: MappingError) -> Response {
    let status = match error.code.as_str() {
        "unreachable" => StatusCode::BAD_GATEWAY,
        "recording_not_found" | "map_not_found" => StatusCode::NOT_FOUND,
        "invalid_request" | "invalid_key" => StatusCode::BAD_REQUEST,
        "storage_error" => StatusCode::INTERNAL_SERVER_ERROR,
        _ => StatusCode::CONFLICT,
    };
    error_response(status, &error.code, &error.message)
}

fn disabled() -> Response {
    error_response(
        StatusCode::SERVICE_UNAVAILABLE,
        "disabled",
        "The mapping client is turned off in Hopper's settings",
    )
}

/// Same rules as the mapping service, checked here so nothing odd ends up in a zenoh key
fn valid_id(id: &str) -> bool {
    let mut bytes = id.bytes();
    let letter_or_digit = |byte: u8| byte.is_ascii_lowercase() || byte.is_ascii_digit();
    id.len() <= 64
        && bytes.next().is_some_and(letter_or_digit)
        && bytes.all(|byte| letter_or_digit(byte) || matches!(byte, b'-' | b'_'))
}

fn invalid_id() -> Response {
    error_response(
        StatusCode::BAD_REQUEST,
        "invalid_request",
        "recording IDs are 1-64 lowercase letters, digits, - and _, starting with a letter or digit",
    )
}

async fn mapping_status(State(state): State<Arc<AppState>>) -> Response {
    match state.mapping.as_ref() {
        Some(mapping) => Json(mapping.status().borrow().clone()).into_response(),
        None => disabled(),
    }
}

async fn list_recordings(State(state): State<Arc<AppState>>) -> Response {
    let Some(mapping) = state.mapping.as_ref() else {
        return disabled();
    };
    match mapping.list_recordings().await {
        Ok(recordings) => Json(json!({ "recordings": recordings })).into_response(),
        Err(error) => mapping_error(error),
    }
}

async fn command(state: &AppState, command: MappingCommand) -> Response {
    let Some(mapping) = state.mapping.as_ref() else {
        return disabled();
    };
    info!(op = command.op(), "HTTP API mapping command");
    match mapping.command(&command).await {
        Ok(reply) => Json::<Value>(reply).into_response(),
        Err(error) => mapping_error(error),
    }
}

async fn start_recording(State(state): State<Arc<AppState>>, body: Bytes) -> Response {
    #[derive(Deserialize)]
    struct Start {
        recording_id: Option<String>,
    }
    let recording_id = if body.iter().all(u8::is_ascii_whitespace) {
        None
    } else {
        match serde_json::from_slice::<Start>(&body) {
            Ok(start) => start.recording_id,
            Err(parse_error) => {
                return error_response(
                    StatusCode::BAD_REQUEST,
                    "invalid_request",
                    &parse_error.to_string(),
                )
            }
        }
    };
    if recording_id.as_deref().is_some_and(|id| !valid_id(id)) {
        return invalid_id();
    }
    command(&state, MappingCommand::StartRecording { recording_id }).await
}

async fn stop_recording(State(state): State<Arc<AppState>>) -> Response {
    command(&state, MappingCommand::StopRecording).await
}

async fn delete_recording(
    State(state): State<Arc<AppState>>,
    Path(name): Path<String>,
) -> Response {
    let id = RecordingFile::from_file_name(&name).map_or(name.as_str(), |(id, _)| id);
    if !valid_id(id) {
        return invalid_id();
    }
    let recording_id = id.to_owned();
    command(&state, MappingCommand::DeleteRecording { recording_id }).await
}

/// Streams the file in chunks from the mapping service. A running recording
/// downloads up to its latest scan.
async fn download_recording(
    State(state): State<Arc<AppState>>,
    Path(name): Path<String>,
) -> Response {
    let Some(mapping) = state.mapping.as_ref() else {
        return disabled();
    };
    let mapping = mapping.clone();
    let Some((id, file)) = RecordingFile::from_file_name(&name) else {
        return error_response(
            StatusCode::NOT_FOUND,
            "invalid_key",
            "download <id>.hplidar or <id>.poses.jsonl",
        );
    };
    if !valid_id(id) {
        return invalid_id();
    }
    // the first chunk decides between a download and an error
    let first = match mapping.recording_chunk(id, file, 0).await {
        Ok(chunk) => chunk,
        Err(error) => return mapping_error(error),
    };

    struct Download {
        mapping: MappingClient,
        id: String,
        file: RecordingFile,
        offset: u64,
        next: Option<Vec<u8>>,
        done: bool,
    }
    let download = Download {
        mapping,
        id: id.to_owned(),
        file,
        offset: 0,
        next: Some(first),
        done: false,
    };
    let chunks = futures::stream::unfold(download, |mut download| async move {
        if download.done {
            return None;
        }
        let chunk = match download.next.take() {
            Some(chunk) => chunk,
            None => match download
                .mapping
                .recording_chunk(&download.id, download.file, download.offset)
                .await
            {
                Ok(chunk) => chunk,
                Err(error) => {
                    warn!(id = %download.id, code = %error.code, "Recording download failed");
                    // the client sees a broken download rather than a short file
                    download.done = true;
                    return Some((Err(std::io::Error::other(error.message)), download));
                }
            },
        };
        if chunk.is_empty() {
            return None;
        }
        download.offset += chunk.len() as u64;
        Some((Ok::<_, std::io::Error>(Bytes::from(chunk)), download))
    });

    (
        [
            (header::CONTENT_TYPE, file.content_type().to_owned()),
            (
                header::CONTENT_DISPOSITION,
                format!("attachment; filename=\"{name}\""),
            ),
            (header::CACHE_CONTROL, "no-store".to_owned()),
        ],
        Body::from_stream(chunks),
    )
        .into_response()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn checks_recording_ids() {
        assert!(valid_id("rec-20261128-170405"));
        assert!(valid_id("hall_loop"));
        assert!(!valid_id(""));
        assert!(!valid_id("-hall"));
        assert!(!valid_id("Hall"));
        assert!(!valid_id("a/b"));
        assert!(!valid_id("**"));
        assert!(!valid_id(&"a".repeat(65)));
    }
}
