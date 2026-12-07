use std::fmt;
use std::sync::atomic::{AtomicU64, Ordering};

#[derive(Debug, Default)]
pub(crate) struct DropCounters {
    packets: AtomicU64,
    frames: AtomicU64,
}

impl DropCounters {
    pub(crate) fn packet_dropped(&self) {
        self.packets.fetch_add(1, Ordering::Relaxed);
    }

    pub(crate) fn frame_dropped(&self) {
        self.frames.fetch_add(1, Ordering::Relaxed);
    }

    pub(crate) fn reset(&self) {
        self.packets.store(0, Ordering::Relaxed);
        self.frames.store(0, Ordering::Relaxed);
    }

    pub(crate) fn snapshot(&self) -> DropStats {
        DropStats {
            packets: self.packets.load(Ordering::Relaxed),
            frames: self.frames.load(Ordering::Relaxed),
        }
    }
}

/// How many packets and frames a stream dropped because the next stage was
/// still busy. Counts reset on each `start`.
#[derive(Debug, Clone, Copy)]
#[non_exhaustive]
pub struct DropStats {
    /// Complete JPEG packets dropped before decoding, because the decode
    /// thread was still busy with the previous one.
    pub packets: u64,
    /// Decoded frames dropped because the previous frame hadn't been taken
    /// from the [`FrameReceiver`](crate::FrameReceiver) yet.
    pub frames: u64,
}

impl fmt::Display for DropStats {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "packets dropped: {}, frames dropped: {}",
            self.packets, self.frames
        )
    }
}

#[derive(Debug, PartialEq, Clone, Copy)]
pub(crate) enum DropPolicy {
    Drop,
    Block,
}
