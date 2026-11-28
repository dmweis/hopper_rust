use super::{
    tracker::{FaceTracker, GrayFrame, Observation, Stage},
    FaceFollower, FaceIndicator, FaceTrackingService, LookSender,
};
use crate::camera::CameraFrames;
use crate::face::{animations::Animation, FaceController};
use anyhow::{Context, Result};
use std::{
    sync::Arc,
    time::{Duration, Instant},
};
use tracing::*;
use zune_jpeg::{
    zune_core::{colorspace::ColorSpace, options::DecoderOptions},
    JpegDecoder,
};

/// How often to log how fast face tracking runs
const STATS_INTERVAL: Duration = Duration::from_secs(10);
/// How long to wait for a frame before checking whether tracking was turned off
const FRAME_TIMEOUT: Duration = Duration::from_millis(500);
/// Frames come 30 times a second, so failures are logged at most this often
const WARNING_INTERVAL: Duration = Duration::from_secs(5);

/// Start the face tracking thread. It processes frames while `service` is active.
///
/// The camera should run while `service` is active, see [`crate::camera::start_camera`].
pub fn start_face_tracking(
    frames: CameraFrames,
    look: LookSender,
    face_controller: Arc<FaceController>,
    service: FaceTrackingService,
) -> Result<()> {
    let tracker = FaceTracker::new()?;
    let runner = Runner {
        frames,
        look,
        face_controller,
        service,
        tracker,
        follower: FaceFollower::default(),
        indicator: None,
        stats: Stats::default(),
        failures: Failures::default(),
    };
    std::thread::Builder::new()
        .name("face_tracking".to_string())
        .spawn(move || runner.run())
        .context("Failed to start the face tracking thread")?;
    info!("Face tracking ready");
    Ok(())
}

struct Runner {
    frames: CameraFrames,
    look: LookSender,
    face_controller: Arc<FaceController>,
    service: FaceTrackingService,
    tracker: FaceTracker,
    follower: FaceFollower,
    /// What the eyes show, `None` while tracking is off
    indicator: Option<FaceIndicator>,
    stats: Stats,
    failures: Failures,
}

/// Frames that failed since the last warning
#[derive(Default)]
struct Failures {
    count: u32,
    last_warning: Option<Instant>,
}

impl Failures {
    fn add(&mut self, error: anyhow::Error) {
        self.count += 1;
        if self
            .last_warning
            .is_none_or(|time| time.elapsed() >= WARNING_INTERVAL)
        {
            warn!(
                failed_frames = self.count,
                "Face tracking failed on a frame: {error:#}"
            );
            self.count = 0;
            self.last_warning = Some(Instant::now());
        }
    }
}

impl Runner {
    fn run(mut self) {
        let mut last_sequence = 0;
        let mut was_active = false;
        loop {
            let frame = self.frames.wait_newer(last_sequence, FRAME_TIMEOUT);
            let active = self.service.is_active();
            if active != was_active {
                was_active = active;
                if active {
                    info!("Face tracking on");
                } else {
                    info!("Face tracking off");
                }
                self.reset();
            }
            let Some((sequence, jpeg)) = frame else {
                continue;
            };
            let skipped = sequence.saturating_sub(last_sequence + 1);
            last_sequence = sequence;
            if !active {
                continue;
            }
            // frames skipped while tracking was off don't count
            if self.tracker.has_previous_frame() {
                self.stats.skipped += skipped;
            }
            if let Err(error) = self.process(&jpeg) {
                self.failures.add(error);
            }
            self.stats.log_now_and_then(self.tracker.keypoint_count());
        }
    }

    /// Start over with the body looking straight ahead
    fn reset(&mut self) {
        self.tracker.reset();
        self.follower.reset();
        self.stats = Stats::default();
        self.look.send_replace(None);
        if self.indicator.take().is_some() {
            if let Err(error) = self.face_controller.clear_temporary_animation() {
                warn!(%error, "Failed to reset the eyes");
            }
        }
    }

    fn process(&mut self, jpeg: &[u8]) -> Result<()> {
        let start = Instant::now();
        let frame = decode_grayscale(jpeg)?;
        let decoded = Instant::now();
        let (stage, observation) = self.tracker.process(frame)?;
        let processed = Instant::now();
        self.stats.add(stage, decoded - start, processed - decoded);

        let indicator = match observation {
            Observation::NoFace => Some(FaceIndicator::NoFace),
            Observation::Face(face) => {
                self.look.send_replace(Some(self.follower.update(face)));
                Some(FaceIndicator::for_face(face))
            }
            // looks for the face again next frame, which sets the eyes
            Observation::Lost => None,
        };
        if let Some(indicator) = indicator {
            self.show(indicator);
        }
        Ok(())
    }

    fn show(&mut self, indicator: FaceIndicator) {
        if self.indicator == Some(indicator) {
            return;
        }
        self.indicator = Some(indicator);
        let animation = Animation::Breathing(indicator.color());
        if let Err(error) = self.face_controller.set_temporary_animation(animation) {
            warn!(%error, "Failed to set the eyes");
        }
    }
}

fn decode_grayscale(jpeg: &[u8]) -> Result<GrayFrame> {
    let options = DecoderOptions::default().jpeg_set_out_colorspace(ColorSpace::Luma);
    let jpeg = super::mark_motion_jpeg(jpeg);
    let mut decoder = JpegDecoder::new_with_options(&*jpeg, options);
    let pixels = decoder
        .decode()
        .map_err(|error| anyhow::anyhow!("Failed to decode camera frame: {error:?}"))?;
    let info = decoder.info().context("Decoded a JPEG without headers")?;
    Ok(GrayFrame {
        pixels,
        width: info.width as usize,
        height: info.height as usize,
    })
}

/// How fast face tracking runs, for checking it keeps up on the Raspberry Pi
struct Stats {
    since: Instant,
    frames: u64,
    /// Camera frames that came in while the previous one was being processed
    skipped: u64,
    decode: Duration,
    detect: (u32, Duration),
    track: (u32, Duration),
}

impl Default for Stats {
    fn default() -> Self {
        Self {
            since: Instant::now(),
            frames: 0,
            skipped: 0,
            decode: Duration::ZERO,
            detect: (0, Duration::ZERO),
            track: (0, Duration::ZERO),
        }
    }
}

impl Stats {
    fn add(&mut self, stage: Stage, decode: Duration, process: Duration) {
        self.frames += 1;
        self.decode += decode;
        let (count, total) = match stage {
            Stage::Detect => &mut self.detect,
            Stage::Track => &mut self.track,
        };
        *count += 1;
        *total += process;
    }

    fn log_now_and_then(&mut self, keypoints: usize) {
        let elapsed = self.since.elapsed();
        if elapsed < STATS_INTERVAL || self.frames == 0 {
            return;
        }
        let mean_ms = |(count, total): (u32, Duration)| {
            if count == 0 {
                0.0
            } else {
                total.as_secs_f32() * 1000.0 / count as f32
            }
        };
        info!(
            fps = format!("{:.1}", self.frames as f32 / elapsed.as_secs_f32()),
            skipped_frames = self.skipped,
            decode_ms = format!(
                "{:.1}",
                self.decode.as_secs_f32() * 1000.0 / self.frames as f32
            ),
            detect_frames = self.detect.0,
            detect_ms = format!("{:.1}", mean_ms(self.detect)),
            track_frames = self.track.0,
            track_ms = format!("{:.1}", mean_ms(self.track)),
            keypoints,
            "Face tracking rate"
        );
        *self = Self::default();
    }
}
