//! Finding and following a face, ported from `ros_faces.py` and `vision_utils.py` in Hopper_ROS
//!
//! Parameters are the same as Hopper_ROS. Two changes keep it from misbehaving:
//! Hopper_ROS reported a face in the top left corner when the last tracked points
//! were lost, and crashed when the face had no corners to track. Here both just
//! mean there's no face this frame.

use super::FaceOffset;
use anyhow::{bail, Context, Result};
use opencv::{
    boxed_ref::BoxedRef,
    core::{self, Mat, Point2f, Rect, Size, TermCriteria, Vector},
    imgproc, objdetect,
    prelude::*,
    video,
};

/// The same cascade file Hopper_ROS used, as shipped with OpenCV
const FACE_CASCADE: &str = include_str!("haarcascade_frontalface_default.xml");

// detect_faces: face_cascade.detectMultiScale(gray, 1.3, 3)
const SCALE_FACTOR: f64 = 1.3;
const MIN_NEIGHBORS: i32 = 3;

// find_features: cv.goodFeaturesToTrack(gray, 200, 0.02, 7, mask=face_mask)
const MAX_CORNERS: i32 = 200;
const CORNER_QUALITY: f64 = 0.02;
const CORNER_MIN_DISTANCE: f64 = 7.0;

// track_points_move: calcOpticalFlowPyrLK with winSize=(10, 10), maxLevel=2,
// criteria=(EPS | COUNT, 20, 0.01), then tracked back to the previous frame
const FLOW_WINDOW: i32 = 10;
const FLOW_MAX_LEVEL: i32 = 2;
const FLOW_MAX_ITERATIONS: i32 = 20;
const FLOW_EPSILON: f64 = 0.01;
/// Points that don't come back within this many pixels when tracked backwards are dropped
const MAX_BACK_TRACK_ERROR: f32 = 1.0;

/// What happened with one frame
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Observation {
    /// Looked for a face and didn't find one
    NoFace,
    /// Found a face, or kept following one, and the tracked points are centered here
    Face(FaceOffset),
    /// Found a face with no corners to track, or lost every tracked point.
    /// Looks for a face again on the next frame.
    Lost,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stage {
    /// Ran the face detector
    Detect,
    /// Followed points with optical flow
    Track,
}

pub struct FaceTracker {
    classifier: objdetect::CascadeClassifier,
    previous: Option<GrayFrame>,
    keypoints: Vector<Point2f>,
}

/// An 8 bit grayscale image
pub struct GrayFrame {
    pub pixels: Vec<u8>,
    pub width: usize,
    pub height: usize,
}

impl GrayFrame {
    fn as_mat(&self) -> Result<BoxedRef<'_, Mat>> {
        Ok(Mat::new_rows_cols_with_data(
            self.height as i32,
            self.width as i32,
            &self.pixels,
        )?)
    }
}

impl FaceTracker {
    pub fn new() -> Result<Self> {
        let storage = core::FileStorage::new_def(
            FACE_CASCADE,
            core::FileStorage_Mode::READ as i32 | core::FileStorage_Mode::MEMORY as i32,
        )
        .context("Failed to parse the face cascade")?;
        let mut classifier = objdetect::CascadeClassifier::default()?;
        if !classifier.read(&storage.get_first_top_level_node()?)? || classifier.empty()? {
            bail!("Failed to load the face cascade");
        }
        Ok(Self {
            classifier,
            previous: None,
            keypoints: Vector::new(),
        })
    }

    /// Forget the face, the next frame looks for one again
    pub fn reset(&mut self) {
        self.previous = None;
        self.keypoints.clear();
    }

    pub fn has_previous_frame(&self) -> bool {
        self.previous.is_some()
    }

    pub fn keypoint_count(&self) -> usize {
        self.keypoints.len()
    }

    pub fn process(&mut self, frame: GrayFrame) -> Result<(Stage, Observation)> {
        let same_size = self.previous.as_ref().is_some_and(|previous| {
            previous.width == frame.width && previous.height == frame.height
        });
        if !same_size {
            self.keypoints.clear();
        }

        let result = if self.keypoints.is_empty() {
            (Stage::Detect, self.detect(&frame)?)
        } else {
            // keypoints are only kept while there's a previous frame of the same size
            let previous = self.previous.as_ref().expect("keypoints without a frame");
            self.keypoints = track_points(previous, &frame, &self.keypoints)?;
            let observation = if self.keypoints.is_empty() {
                Observation::Lost
            } else {
                Observation::Face(center_of(&self.keypoints, &frame)?)
            };
            (Stage::Track, observation)
        };
        self.previous = Some(frame);
        Ok(result)
    }

    fn detect(&mut self, frame: &GrayFrame) -> Result<Observation> {
        let mut faces = Vector::<Rect>::new();
        self.classifier.detect_multi_scale(
            &frame.as_mat()?,
            &mut faces,
            SCALE_FACTOR,
            MIN_NEIGHBORS,
            0,
            Size::default(),
            Size::default(),
        )?;
        let Some(face) = biggest_face(&faces) else {
            return Ok(Observation::NoFace);
        };
        self.keypoints = find_features(frame, face)?;
        if self.keypoints.is_empty() {
            return Ok(Observation::Lost);
        }
        Ok(Observation::Face(center_of(&self.keypoints, frame)?))
    }
}

/// First of the largest faces, like sorting by area in Hopper_ROS
fn biggest_face(faces: &Vector<Rect>) -> Option<Rect> {
    faces
        .iter()
        .fold(None, |biggest: Option<Rect>, face| match biggest {
            Some(biggest) if biggest.area() >= face.area() => Some(biggest),
            _ => Some(face),
        })
}

/// Corners inside the face to follow
fn find_features(frame: &GrayFrame, face: Rect) -> Result<Vector<Point2f>> {
    // Hopper_ROS used the face height for both sides of the mask: face_mask[y:y+h, x:x+h].
    // Cascade detections are square, so that's the face rectangle.
    let mut mask = vec![0_u8; frame.width * frame.height];
    let top = face.y.max(0) as usize;
    let bottom = ((face.y + face.height).max(0) as usize).min(frame.height);
    let left = face.x.max(0) as usize;
    let right = ((face.x + face.height).max(0) as usize).min(frame.width);
    for row in top..bottom {
        mask[row * frame.width + left..row * frame.width + right].fill(255);
    }
    let mask = Mat::new_rows_cols_with_data(frame.height as i32, frame.width as i32, &mask)?;

    let mut corners = Vector::<Point2f>::new();
    imgproc::good_features_to_track(
        &frame.as_mat()?,
        &mut corners,
        MAX_CORNERS,
        CORNER_QUALITY,
        CORNER_MIN_DISTANCE,
        &mask,
        // OpenCV defaults, as in Hopper_ROS
        3,
        false,
        0.04,
    )?;
    // Hopper_ROS rounded the corners down to whole pixels with np.int0
    Ok(corners
        .iter()
        .map(|corner| Point2f::new(corner.x.floor(), corner.y.floor()))
        .collect())
}

/// Follow points into the next frame and keep the ones that track back to where they started
fn track_points(
    previous: &GrayFrame,
    frame: &GrayFrame,
    keypoints: &Vector<Point2f>,
) -> Result<Vector<Point2f>> {
    let previous = previous.as_mat()?;
    let frame = frame.as_mat()?;
    let criteria = TermCriteria::new(
        core::TermCriteria_Type::COUNT as i32 | core::TermCriteria_Type::EPS as i32,
        FLOW_MAX_ITERATIONS,
        FLOW_EPSILON,
    )?;
    type Image<'a> = BoxedRef<'a, Mat>;
    let flow = |from: &Image, to: &Image, points: &Vector<Point2f>| -> Result<Vector<Point2f>> {
        let mut moved = Vector::<Point2f>::new();
        // Hopper_ROS ignored the status and error and only used the backwards check
        let mut status = Vector::<u8>::new();
        let mut error = Vector::<f32>::new();
        video::calc_optical_flow_pyr_lk(
            from,
            to,
            points,
            &mut moved,
            &mut status,
            &mut error,
            Size::new(FLOW_WINDOW, FLOW_WINDOW),
            FLOW_MAX_LEVEL,
            criteria,
            // OpenCV defaults
            0,
            1e-4,
        )?;
        Ok(moved)
    };
    let moved = flow(&previous, &frame, keypoints)?;
    let moved_back = flow(&frame, &previous, &moved)?;

    Ok(keypoints
        .iter()
        .zip(moved_back.iter())
        .zip(moved.iter())
        .filter(|((start, back), _)| {
            (start.x - back.x).abs().max((start.y - back.y).abs()) < MAX_BACK_TRACK_ERROR
        })
        .map(|(_, moved)| moved)
        .collect())
}

/// Center of the bounding rectangle of the points, like find_bounding_rect in Hopper_ROS
fn center_of(keypoints: &Vector<Point2f>, frame: &GrayFrame) -> Result<FaceOffset> {
    let rect = imgproc::bounding_rect(keypoints)?;
    Ok(FaceOffset::from_pixel(
        rect.x as f32 + rect.width as f32 / 2.0,
        rect.y as f32 + rect.height as f32 / 2.0,
        frame.width as f32,
        frame.height as f32,
    ))
}
