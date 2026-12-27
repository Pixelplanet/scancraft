//! The frames a tracker is placed by, kept with their colour pictures while a capture runs, and the
//! scanner's place found on those pictures when the pass is continued (`scancraft_slam::PlaceFrame`,
//! [`scancraft_color::PictureMap`]).

use scancraft_color::places::{picture_features, MIN_PLACE_FEATURES};
use scancraft_color::PictureMap;
use scancraft_core::{DepthMap, SensorFrame, Transform};
use scancraft_slam::{Keyframe, KeyframeData, PictureFeature, PlaceFrame, Tracker, TrackingStatus};
use std::sync::{mpsc, Arc};

/// Two frames closer than this (mm, radians) show the same: one of them is kept.
const SPREAD_MM: f32 = 10.0;
const SPREAD_RAD: f32 = 5.0 * std::f32::consts::PI / 180.0;

/// The kept pictures of a pass, from all its captures.
pub(crate) struct Places {
    min_mm: f32,
    max_mm: f32,
    kept: Vec<Kept>,
    /// Those of a stretch that was discarded before this capture: no place is found on them, and they
    /// stay with the pass, whose frames may come back (Undo).
    discarded: Vec<PlaceFrame>,
    /// The pictures of the captures before, to find the place on.
    map: PictureMap,
    /// See [`PlaceFrame::stored`], for the frame at hand.
    pub(crate) stored: u64,
}

struct Kept {
    /// The id of the placing tracker's keyframe, and of the pass's stored frame ([`PlaceFrame::stored`]).
    keyframe: u64,
    stored: u64,
    pose: Transform,
    picture: Arc<[PictureFeature]>,
    /// The picture's features, while they are looked for beside the capture.
    coming: Option<mpsc::Receiver<Vec<PictureFeature>>>,
}

impl Places {
    pub(crate) fn new(min_mm: f32, max_mm: f32) -> Self {
        Self { min_mm, max_mm, kept: Vec::new(), discarded: Vec::new(), map: PictureMap::new(min_mm, max_mm), stored: 0 }
    }

    /// Forgets everything (the tracker started a new world).
    pub(crate) fn clear(&mut self) {
        *self = Self::new(self.min_mm, self.max_mm);
    }

    /// Takes over what `pass` kept of its captures before. Returns the frames to place the scanner by.
    pub(crate) fn go_on_from(&mut self, pass: &Tracker) -> Vec<KeyframeData> {
        let (frames, discarded) = pass.place_frames().iter().cloned().partition::<Vec<_>, _>(|f| pass.is_place(f));
        self.discarded = discarded;
        let mut keyframes = Vec::with_capacity(frames.len());
        for (id, mut f) in frames.into_iter().enumerate() {
            // Numbered anew: a stretch that came back has the numbers of the capture that ran without it.
            f.frame.id = id as u64;
            self.map.push(f.frame.pose, &f.picture);
            self.kept.push(Kept { keyframe: f.frame.id, stored: f.stored, pose: f.frame.pose, picture: f.picture, coming: None });
            keyframes.push(f.frame);
        }
        keyframes
    }

    /// Whether an earlier capture left pictures to find the place on.
    pub(crate) fn has_before(&self) -> bool {
        !self.map.is_empty()
    }

    /// Where the scanner stands, if the frame's picture shows a place the captures before have seen.
    pub(crate) fn find(&mut self, frame: &SensorFrame, depth: Option<&DepthMap>) -> Option<Transform> {
        self.map.find(frame.color.as_ref()?, depth)
    }

    /// Keeps the frame just registered if it became a keyframe and shows a new place. Its features are
    /// looked for on the frame pool: the capture does not wait for them.
    pub(crate) fn note(&mut self, frame: &SensorFrame, depth: Option<&DepthMap>, status: &TrackingStatus) {
        let (Some(keyframe), Some(color), Some(depth)) = (status.keyframe, frame.color.as_ref(), depth) else { return };
        let pose = status.current_pose;
        if self.kept.iter().any(|k| k.pose.translation.distance(pose.translation) < SPREAD_MM && k.pose.rotation.angle_between(pose.rotation) < SPREAD_RAD) {
            return;
        }
        let (send, coming) = mpsc::channel();
        let (color, depth, min_mm, max_mm) = (color.clone(), depth.clone(), self.min_mm, self.max_mm);
        rayon::spawn(move || {
            let _ = send.send(picture_features(&color, &depth, min_mm, max_mm));
        });
        self.kept.push(Kept { keyframe, stored: self.stored, pose, picture: Arc::new([]), coming: Some(coming) });
    }

    /// The kept frames of `tracker` (the one whose frames were noted) that a place can be found on, and
    /// those of the discarded stretches, in the order of the pass's stored frames.
    pub(crate) fn frames(&mut self, tracker: &Tracker) -> Vec<PlaceFrame> {
        let stored: std::collections::HashMap<u64, &Keyframe> = tracker.keyframes().iter().filter(|k| !k.discarded).map(|k| (k.id, k)).collect();
        let mut frames = self.discarded.clone();
        for kept in &mut self.kept {
            if let Some(coming) = kept.coming.take() {
                kept.picture = coming.recv().unwrap_or_default().into();
            }
            if let Some(k) = stored.get(&kept.keyframe).filter(|_| kept.picture.len() >= MIN_PLACE_FEATURES) {
                frames.push(PlaceFrame { stored: kept.stored, frame: k.without_points(), picture: kept.picture.clone() });
            }
        }
        frames.sort_by_key(|f| f.stored);
        frames
    }
}
