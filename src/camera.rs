use std::sync::{Arc, Condvar, Mutex};
use std::time::Duration;

use bytes::Bytes;
use prost::Message;
use prost_types::Timestamp;
use tracing::{error, info};
use v4l::buffer::Type;
use v4l::io::mmap::Stream;
use v4l::io::traits::CaptureStream;
use v4l::video::Capture;
use v4l::Device;
use v4l::FourCC;
use zenoh::{Session, Wait};

use crate::configuration::CameraConfig;
use crate::error::HopperError;
use crate::foxglove::CompressedImage;

pub fn scan_camera() -> anyhow::Result<()> {
    let dev = Device::new(0).expect("Failed to open device");

    let caps = dev.query_caps()?;
    info!("Device capabilities:\n{}", caps);

    let controls = dev.query_controls()?;
    info!("Device controls:");
    let mut max_name_len = 0;
    for ctrl in &controls {
        if ctrl.name.len() > max_name_len {
            max_name_len = ctrl.name.len();
        }
    }
    for ctrl in controls {
        info!(
            "{:indent$} : [{}, {}]",
            ctrl.name,
            ctrl.minimum,
            ctrl.maximum,
            indent = max_name_len
        );
    }

    Ok(())
}

/// JPEG frames from the camera, for code on the robot that wants to look at them
///
/// Holds only the newest frame, so a slow reader skips frames instead of falling behind.
#[derive(Clone, Default)]
pub struct CameraFrames {
    shared: Arc<(Mutex<LatestFrame>, Condvar)>,
}

#[derive(Default)]
struct LatestFrame {
    /// Counts up with every frame
    sequence: u64,
    jpeg: Option<Bytes>,
}

impl CameraFrames {
    fn publish(&self, jpeg: Bytes) {
        let (frame, new_frame) = &*self.shared;
        let mut frame = frame.lock().unwrap();
        frame.sequence += 1;
        frame.jpeg = Some(jpeg);
        new_frame.notify_all();
    }

    /// Wait for a frame newer than `last_sequence`, returns it with its sequence number
    ///
    /// Blocks the thread. Returns `None` on timeout.
    pub fn wait_newer(&self, last_sequence: u64, timeout: Duration) -> Option<(u64, Bytes)> {
        let (frame, new_frame) = &*self.shared;
        let frame = frame.lock().unwrap();
        let (frame, _) = new_frame
            .wait_timeout_while(frame, timeout, |frame| frame.sequence <= last_sequence)
            .unwrap();
        if frame.sequence > last_sequence {
            frame.jpeg.clone().map(|jpeg| (frame.sequence, jpeg))
        } else {
            None
        }
    }
}

/// Stream JPEG frames to zenoh, and to the returned [`CameraFrames`]
pub async fn start_camera(
    zenoh_session: Arc<Session>,
    config: &CameraConfig,
) -> anyhow::Result<CameraFrames> {
    let dev = Device::new(config.id).expect("Failed to open device");

    let image_publisher = zenoh_session
        .declare_publisher(config.image_topic.to_owned())
        .await
        .map_err(HopperError::ZenohError)?;

    let mut fmt = dev.format().expect("Failed to read format");
    fmt.width = config.image_width;
    fmt.height = config.image_height;
    fmt.fourcc = FourCC::new(b"MJPG");
    let fmt = dev.set_format(&fmt).expect("Failed to write format");
    info!("Format in use:\n{}", fmt);

    let mut stream =
        Stream::with_buffers(&dev, Type::VideoCapture, 4).expect("Failed to create buffer stream");

    let frames = CameraFrames::default();
    let camera_frames = frames.clone();

    // reading frames blocks, so the camera gets its own thread
    std::thread::Builder::new()
        .name("camera".to_string())
        .spawn(move || {
            let mut compressed_image = CompressedImage {
                frame_id: "hopper_camera".to_string(),
                format: "jpeg".to_string(),
                data: vec![],
                timestamp: Some(proto_timestamp_now()),
            };

            loop {
                let (buf, meta) = match stream.next() {
                    Ok(frame) => frame,
                    Err(error) => {
                        error!(%error, "Failed to read a camera frame, stopping the camera");
                        return;
                    }
                };
                // the JPEG is the used part of the buffer
                let used = (meta.bytesused as usize).min(buf.len());
                let jpeg = Bytes::copy_from_slice(&buf[..used]);
                camera_frames.publish(jpeg.clone());

                compressed_image.data = jpeg.to_vec();
                compressed_image.timestamp = Some(proto_timestamp_from_v4l(meta.timestamp));
                if let Err(error) = image_publisher.put(compressed_image.encode_to_vec()).wait() {
                    error!(%error, "Failed to publish a camera frame");
                }
            }
        })?;
    Ok(frames)
}

fn proto_timestamp_from_v4l(ts: v4l::Timestamp) -> Timestamp {
    Timestamp {
        seconds: ts.sec,
        nanos: ts.usec as i32 * 1000,
    }
}

fn proto_timestamp_now() -> Timestamp {
    let now = std::time::SystemTime::now();
    let duration = now.duration_since(std::time::UNIX_EPOCH).unwrap();
    Timestamp {
        seconds: duration.as_secs() as i64,
        nanos: duration.subsec_nanos() as i32,
    }
}
