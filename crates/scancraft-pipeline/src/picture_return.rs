//! The first answer is private to the search. Even after a good depth
//! check it never becomes a tracker hint or an input to the next solve.
use super::{FrameGeometry, SensorFrame, Tracker, TrackingState, TrackingStatus};
use scancraft_color::picture_return::{PictureSearch, Proposal};

#[derive(Default)]
pub struct PictureReturn {
    pub search: PictureSearch,
    pub waiting: Option<Proposal>,
}

impl PictureReturn {
    pub fn ask(
        &mut self,
        frame: &SensorFrame,
        geometry: &FrameGeometry,
        tracker: &mut Tracker,
    ) -> TrackingStatus {
        let color = frame.color.as_ref();
        if self
            .waiting
            .as_ref()
            .is_some_and(|p| p.expired(color.map_or(frame.timestamp_ms, |f| f.timestamp_ms)))
        {
            self.waiting = None;
        }
        let answer = color.and_then(|c| self.search.find(c));
        let confirmed = answer
            .as_ref()
            .zip(self.waiting.as_ref())
            .is_some_and(|(now, first)| now.confirms(first));
        let status = tracker.register_picture_return(
            &geometry.cloud,
            geometry.depth.as_ref(),
            answer.as_ref().map(|p| p.pose),
            confirmed,
        );
        if status.state == TrackingState::Tracking {
            self.waiting = None;
            self.search.clear_queries();
        } else if status.relocalized && self.waiting.is_none() {
            self.waiting = answer;
        }
        status
    }
}
