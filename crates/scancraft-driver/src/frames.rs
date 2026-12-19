//! Live frame hand-off. Buffered sources (including replay) keep FIFO semantics.
//! A latency-sensitive source can atomically replace an outstanding frame.
use scancraft_core::SensorFrame;
use tokio::sync::mpsc;

#[derive(Debug)]
pub enum ScanFrames {
    Buffered(mpsc::Receiver<SensorFrame>),
    Latest(async_channel::Receiver<SensorFrame>),
}

impl From<mpsc::Receiver<SensorFrame>> for ScanFrames {
    fn from(rx: mpsc::Receiver<SensorFrame>) -> Self {
        Self::Buffered(rx)
    }
}

impl ScanFrames {
    pub fn blocking_recv(&mut self) -> Option<SensorFrame> {
        match self {
            Self::Buffered(rx) => rx.blocking_recv(),
            Self::Latest(rx) => rx.recv_blocking().ok(),
        }
    }

    pub async fn recv(&mut self) -> Option<SensorFrame> {
        match self {
            Self::Buffered(rx) => rx.recv().await,
            Self::Latest(rx) => rx.recv().await.ok(),
        }
    }

    pub fn try_recv(&mut self) -> Result<SensorFrame, mpsc::error::TryRecvError> {
        match self {
            Self::Buffered(rx) => rx.try_recv(),
            Self::Latest(rx) => rx.try_recv().map_err(|e| match e {
                async_channel::TryRecvError::Empty => mpsc::error::TryRecvError::Empty,
                async_channel::TryRecvError::Closed => mpsc::error::TryRecvError::Disconnected,
            }),
        }
    }
}

/// The producer returns false when the worker has disconnected.
pub fn latest_frames(
    drops: std::sync::Arc<crate::FrameDropCounters>,
) -> (impl Fn(SensorFrame) -> bool, ScanFrames) {
    let (tx, rx) = async_channel::bounded(1);
    let send = move |frame| match tx.force_send(frame) {
        Ok(old) => {
            if old.is_some() {
                drops.count_unsent();
            }
            true
        }
        Err(_) => false,
    };
    (send, ScanFrames::Latest(rx))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;

    #[test]
    fn search_keeps_only_the_latest_frame_and_counts_evictions() {
        let drops = Arc::new(crate::FrameDropCounters::default());
        let (send, mut rx) = latest_frames(drops.clone());
        for i in 1..=30 {
            assert!(send(SensorFrame::new(i, i * 47)));
        }
        assert_eq!(rx.try_recv().unwrap().frame_index, 30);
        assert_eq!(drops.snapshot().device_unsent, 29);
        drop(rx);
        assert!(!send(SensorFrame::new(31, 1457)));
    }
}
