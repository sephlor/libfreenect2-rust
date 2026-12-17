use std::fmt;
use std::sync::atomic::{AtomicU64, Ordering};

#[derive(Debug, Default)]
pub(crate) struct StreamCounters {
    packets_completed: AtomicU64,
    packets_dropped: AtomicU64,
    frames_decoded: AtomicU64,
    frames_dropped: AtomicU64,
    // TODO: add packet and/or decode error fields also?
}

impl StreamCounters {
    pub(crate) fn packet_completed(&self) {
        self.packets_completed.fetch_add(1, Ordering::Relaxed);
    }

    pub(crate) fn packet_dropped(&self) {
        self.packets_dropped.fetch_add(1, Ordering::Relaxed);
    }

    pub(crate) fn frame_decoded(&self) {
        self.frames_decoded.fetch_add(1, Ordering::Relaxed);
    }

    pub(crate) fn frame_dropped(&self) {
        self.frames_dropped.fetch_add(1, Ordering::Relaxed);
    }

    pub(crate) fn snapshot(&self) -> StreamStats {
        StreamStats {
            packets_completed: self.packets_completed.load(Ordering::Relaxed),
            packets_dropped: self.packets_dropped.load(Ordering::Relaxed),
            frames_decoded: self.frames_decoded.load(Ordering::Relaxed),
            frames_dropped: self.frames_dropped.load(Ordering::Relaxed),
        }
    }
}

/// How many packets and frames a stream produced, and how many were replaced
/// by a newer one because the next stage was still busy. Counts reset on
/// each `start`.
#[derive(Default, Debug, Clone, Copy)]
#[non_exhaustive]
pub struct StreamStats {
    /// Complete packets (JPEG for color, raw measurements for depth) handed
    /// to the decoder or depth processor, including dropped ones.
    pub packets_completed: u64,
    /// Complete packets dropped before decoding or processing: that thread
    /// was busy, and a newer packet replaced this one while it waited.
    pub packets_dropped: u64,
    /// Frames the decoder or depth processor produced, including dropped
    /// ones.
    pub frames_decoded: u64,
    /// Frames dropped because a newer frame replaced them before they were
    /// taken from the [`FrameReceiver`](crate::FrameReceiver).
    pub frames_dropped: u64,
}

impl fmt::Display for StreamStats {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        writeln!(
            f,
            "  decode handoff: {:>6} of {} packets dropped (decoder busy)",
            self.packets_dropped, self.packets_completed
        )?;
        write!(
            f,
            "  frame handoff:  {:>6} of {} frames dropped (consumer busy)",
            self.frames_dropped, self.frames_decoded
        )
    }
}
