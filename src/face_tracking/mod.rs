//! Face tracking: Hopper finds a face with the camera and turns its body to look at it
//!
//! A port of `hopper_face_detection` from Hopper_ROS with the same parameters:
//! a Haar cascade finds a face, `goodFeaturesToTrack` picks points on it, and
//! Lucas-Kanade optical flow follows those points from frame to frame until all of
//! them are lost. Then the cascade looks for a face again.
//!
//! The body turns toward the center of the tracked points a little on every frame,
//! like the ROS `face_follower` node did.
//!
//! The image processing needs OpenCV, so it's behind the `face_tracking` feature
//! and only builds on Linux. Everything else here builds everywhere, so remotes can
//! always show the switch and the remote control loop always knows about head angles.

#[cfg(all(target_os = "linux", feature = "face_tracking"))]
mod runner;
#[cfg(all(target_os = "linux", feature = "face_tracking"))]
mod tracker;

#[cfg(all(target_os = "linux", feature = "face_tracking"))]
pub use runner::start_face_tracking;

use crate::face::driver::{BLUE, PURPLE, RED, RGB};
use nalgebra::UnitQuaternion;
use std::borrow::Cow;
use std::sync::{
    atomic::{AtomicBool, Ordering},
    Arc,
};

/// Mark camera frames without Huffman tables as Motion JPEG
///
/// USB webcams leave the Huffman tables out of MJPG frames, every decoder is meant
/// to use the standard ones from the JPEG spec. zune-jpeg only does that when the
/// frame has the AVI1 marker, which the LifeCam doesn't send, so this adds one.
pub fn mark_motion_jpeg(jpeg: &[u8]) -> Cow<'_, [u8]> {
    const SOI: [u8; 2] = [0xFF, 0xD8];
    const DHT: u8 = 0xC4;
    const SOS: u8 = 0xDA;
    /// APP0 segment with the AVI1 identifier, the length counts itself
    const AVI1: [u8; 9] = [0xFF, 0xE0, 0x00, 0x07, b'A', b'V', b'I', b'1', 0x00];

    if !jpeg.starts_with(&SOI) {
        return Cow::Borrowed(jpeg);
    }
    // walk the segments up to the image data
    let mut position = 2;
    while let [0xFF, marker, high, low, ..] = jpeg[position.min(jpeg.len())..] {
        match marker {
            DHT => return Cow::Borrowed(jpeg),
            SOS => break,
            _ => position += 2 + u16::from_be_bytes([high, low]) as usize,
        }
    }
    let mut marked = Vec::with_capacity(jpeg.len() + AVI1.len());
    marked.extend_from_slice(&SOI);
    marked.extend_from_slice(&AVI1);
    marked.extend_from_slice(&jpeg[2..]);
    Cow::Owned(marked)
}

/// Turns face tracking on and off, shared by every remote
#[derive(Clone, Debug, Default)]
pub struct FaceTrackingService {
    active: Arc<AtomicBool>,
}

impl FaceTrackingService {
    pub fn set_active(&self, active: bool) {
        self.active.store(active, Ordering::Relaxed);
    }

    pub fn is_active(&self) -> bool {
        self.active.load(Ordering::Relaxed)
    }
}

/// Where the body looks, set by face tracking. `None` while tracking is off.
pub type LookReceiver = tokio::sync::watch::Receiver<Option<LookAngles>>;
pub type LookSender = tokio::sync::watch::Sender<Option<LookAngles>>;

pub fn look_channel() -> (LookSender, LookReceiver) {
    tokio::sync::watch::channel(None)
}

/// Body angles in radians for looking at a face
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct LookAngles {
    /// Positive turns the body to the right
    pub right: f32,
    /// Positive tilts the front of the body down
    pub down: f32,
}

impl LookAngles {
    /// Rotation for [`crate::motion_controller::MotionController::set_transformation`]
    ///
    /// The motion controller rotates the feet, so the body turns the other way.
    /// Rotating the feet counter clockwise around z turns the body to the right,
    /// and rotating them by a negative angle around y tilts the front down.
    pub fn body_rotation(&self) -> UnitQuaternion<f32> {
        UnitQuaternion::from_euler_angles(0.0, -self.down, self.right)
    }
}

/// Where the face is in the image, from -1 to 1 on both axes
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FaceOffset {
    /// -1 is the left edge, 1 the right edge
    pub x: f32,
    /// -1 is the top edge, 1 the bottom edge
    pub y: f32,
}

impl FaceOffset {
    /// Map a point in an image to [-1, 1], like `map_linear` in Hopper_ROS
    pub fn from_pixel(x: f32, y: f32, width: f32, height: f32) -> Self {
        Self {
            x: x / width * 2.0 - 1.0,
            y: y / height * 2.0 - 1.0,
        }
    }

    /// Close enough to the middle of the image to show blue eyes
    fn is_centered(&self) -> bool {
        self.x.abs() + self.y.abs() < 0.2
    }
}

/// Turns the body a bit toward the face on every frame
///
/// Same gain and limits as `face_follower.py` in Hopper_ROS.
#[derive(Debug, Default)]
pub struct FaceFollower {
    look: LookAngles,
}

impl FaceFollower {
    /// Degrees the body turns per frame for a face at the edge of the image
    const GAIN_DEG: f32 = 2.0;
    const LIMIT_RIGHT_DEG: f32 = 18.0;
    /// Hopper is short, so it can look further up than down
    const LIMIT_UP_DEG: f32 = 20.0;
    const LIMIT_DOWN_DEG: f32 = 12.0;

    pub fn update(&mut self, face: FaceOffset) -> LookAngles {
        let right = self.look.right + (face.x * Self::GAIN_DEG).to_radians();
        let down = self.look.down + (face.y * Self::GAIN_DEG).to_radians();
        self.look = LookAngles {
            right: right.clamp(
                -Self::LIMIT_RIGHT_DEG.to_radians(),
                Self::LIMIT_RIGHT_DEG.to_radians(),
            ),
            down: down.clamp(
                -Self::LIMIT_UP_DEG.to_radians(),
                Self::LIMIT_DOWN_DEG.to_radians(),
            ),
        };
        self.look
    }

    pub fn reset(&mut self) {
        self.look = LookAngles::default();
    }
}

/// What the eyes show while face tracking is on, same colors as Hopper_ROS
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FaceIndicator {
    NoFace,
    Following,
    Centered,
}

impl FaceIndicator {
    pub fn for_face(face: FaceOffset) -> Self {
        if face.is_centered() {
            Self::Centered
        } else {
            Self::Following
        }
    }

    pub fn color(&self) -> RGB {
        match self {
            Self::NoFace => RED,
            Self::Following => PURPLE,
            Self::Centered => BLUE,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;
    use nalgebra::Point3;

    #[test]
    fn face_tracking_starts_off() {
        let service = FaceTrackingService::default();
        assert!(!service.is_active());
        service.set_active(true);
        assert!(service.clone().is_active());
    }

    #[test]
    fn maps_pixels_like_hopper_ros() {
        let center = FaceOffset::from_pixel(160.0, 120.0, 320.0, 240.0);
        assert_relative_eq!(center.x, 0.0);
        assert_relative_eq!(center.y, 0.0);
        let corner = FaceOffset::from_pixel(320.0, 0.0, 320.0, 240.0);
        assert_relative_eq!(corner.x, 1.0);
        assert_relative_eq!(corner.y, -1.0);
    }

    #[test]
    fn follower_turns_two_degrees_per_frame_at_the_edge() {
        let mut follower = FaceFollower::default();
        let look = follower.update(FaceOffset { x: 1.0, y: -0.5 });
        assert_relative_eq!(look.right, 2.0_f32.to_radians());
        assert_relative_eq!(look.down, -1.0_f32.to_radians());
        let look = follower.update(FaceOffset { x: 0.5, y: 0.0 });
        assert_relative_eq!(look.right, 3.0_f32.to_radians());
    }

    #[test]
    fn follower_stops_at_hopper_ros_limits() {
        let mut follower = FaceFollower::default();
        for _ in 0..100 {
            follower.update(FaceOffset { x: 1.0, y: 1.0 });
        }
        let look = follower.update(FaceOffset { x: 1.0, y: 1.0 });
        assert_relative_eq!(look.right, 18.0_f32.to_radians());
        assert_relative_eq!(look.down, 12.0_f32.to_radians());
        for _ in 0..100 {
            follower.update(FaceOffset { x: -1.0, y: -1.0 });
        }
        let look = follower.update(FaceOffset { x: -1.0, y: -1.0 });
        assert_relative_eq!(look.right, -18.0_f32.to_radians());
        assert_relative_eq!(look.down, -20.0_f32.to_radians());
        follower.reset();
        assert_eq!(
            follower.update(FaceOffset { x: 0.0, y: 0.0 }),
            LookAngles::default()
        );
    }

    #[test]
    fn looking_right_moves_the_front_feet_left_of_the_body() {
        let rotation = LookAngles {
            right: 10.0_f32.to_radians(),
            down: 0.0,
        }
        .body_rotation();
        let foot = rotation * Point3::new(0.2, 0.0, -0.1);
        // the body turned right, so a foot straight ahead is now on its left
        assert!(foot.y > 0.0);
    }

    #[test]
    fn looking_down_lifts_the_front_feet_toward_the_body() {
        let rotation = LookAngles {
            right: 0.0,
            down: 10.0_f32.to_radians(),
        }
        .body_rotation();
        let front_foot = rotation * Point3::new(0.2, 0.0, -0.1);
        let rear_foot = rotation * Point3::new(-0.2, 0.0, -0.1);
        // front of the body tilted down, so the front feet are closer to it
        assert!(front_foot.z > -0.1);
        assert!(rear_foot.z < -0.1);
    }

    /// SOI, an APP0, maybe a DHT, then SOS and some image data
    fn jpeg(with_tables: bool) -> Vec<u8> {
        let mut jpeg = vec![0xFF, 0xD8, 0xFF, 0xE0, 0x00, 0x04, 0x01, 0x02];
        if with_tables {
            jpeg.extend_from_slice(&[0xFF, 0xC4, 0x00, 0x03, 0x00]);
        }
        jpeg.extend_from_slice(&[0xFF, 0xDA, 0x00, 0x02, 0x12, 0x34, 0xFF, 0xD9]);
        jpeg
    }

    #[test]
    fn marks_frames_without_huffman_tables() {
        let frame = jpeg(false);
        let marked = mark_motion_jpeg(&frame);
        assert_eq!(&marked[..11], b"\xFF\xD8\xFF\xE0\x00\x07AVI1\x00");
        assert_eq!(&marked[11..], &frame[2..]);
    }

    #[test]
    fn leaves_frames_with_huffman_tables_alone() {
        let frame = jpeg(true);
        assert!(matches!(mark_motion_jpeg(&frame), Cow::Borrowed(_)));
    }

    #[test]
    fn leaves_truncated_and_non_jpeg_data_alone() {
        assert!(matches!(mark_motion_jpeg(b"not a jpeg"), Cow::Borrowed(_)));
        // runs off the end without finding the image data, still marks it, the decoder reports the error
        let truncated = [0xFF, 0xD8, 0xFF, 0xE0, 0x00];
        assert_eq!(mark_motion_jpeg(&truncated).len(), truncated.len() + 9);
    }

    #[test]
    fn eyes_turn_blue_near_the_center() {
        assert_eq!(
            FaceIndicator::for_face(FaceOffset { x: 0.1, y: -0.05 }),
            FaceIndicator::Centered
        );
        assert_eq!(
            FaceIndicator::for_face(FaceOffset { x: 0.15, y: 0.1 }),
            FaceIndicator::Following
        );
    }
}
