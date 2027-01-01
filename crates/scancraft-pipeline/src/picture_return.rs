//! The first answer is private to the search. Even after a good depth
//! check it never becomes a tracker hint or an input to the next solve.
use super::{FrameGeometry, SensorFrame, Tracker, TrackingState, TrackingStatus};
use scancraft_color::picture_return::{PictureSearch, Proposal};
use scancraft_core::Transform;
use scancraft_slam::PictureView;
use std::sync::Arc;

#[derive(Default)]
pub struct PictureReturn {
    /// Set only after a continued session has located in the kept model.
    pub continued: bool,
    pub search: PictureSearch,
    pub waiting: Option<Proposal>,
    /// [`Tracker::frames_revision`] when `waiting` was concluded.
    seen_revision: u64,
}

impl PictureReturn {
    /// What can be searched now: the pass's views, each where its frame is now.
    pub fn views(&self, tracker: &Tracker) -> Vec<(Arc<PictureView>, Transform)> {
        tracker.placed_views(tracker.picture_views())
    }

    pub fn clear(&mut self) {
        self.waiting = None;
        self.search.clear_queries();
    }

    pub fn ask(
        &mut self,
        frame: &SensorFrame,
        geometry: &FrameGeometry,
        tracker: &mut Tracker,
    ) -> Option<TrackingStatus> {
        let _span = scancraft_core::prof::span("color.picture_return");
        let color = frame.color.as_ref();
        // A discard, a restore or a take-back since the first answer: ask again.
        if std::mem::replace(&mut self.seen_revision, tracker.frames_revision()) != tracker.frames_revision() {
            self.waiting = None;
        }
        if self
            .waiting
            .as_ref()
            .is_some_and(|p| p.expired(color.map_or(frame.timestamp_ms, |f| f.timestamp_ms)))
        {
            self.waiting = None;
        }
        let views = self.views(tracker);
        let answer = self.search.find(color?, &views)?;
        let confirmed = self
            .waiting
            .as_ref()
            .is_some_and(|first| answer.confirms(first));
        let status = tracker.register_picture_return(
            &geometry.cloud,
            geometry.depth.as_ref(),
            Some(answer.pose),
            confirmed,
        );
        if status.state == TrackingState::Tracking {
            self.clear();
            return Some(status);
        }
        if status.relocalized && self.waiting.is_none() {
            self.waiting = Some(answer);
        }
        None
    }
}
