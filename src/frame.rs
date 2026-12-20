use std::fmt;
use std::time::{Duration, Instant};

use crate::pipeline::mailbox::Receiver;
use crate::rgb::JpegPacket;

/// When a frame passed each stage of the library. Taken from the same clock
/// as [`Instant::now`], so you can compare them with your own timestamps.
#[derive(Debug, Clone, Copy)]
#[non_exhaustive]
pub struct FrameTimings {
    /// The JPEG packet's footer was parsed and the packet was complete.
    pub packet_complete: Instant,
    /// The decode thread started on this packet.
    pub decode_start: Instant,
    /// The decoder's output was ready in its own memory: device memory for a
    /// GPU decoder, before the copy to host memory. The same as
    /// [`decode_end`](Self::decode_end) for a CPU decoder, which has no copy.
    pub processed: Instant,
    /// Decoding finished and the pixels were in host memory.
    pub decode_end: Instant,
    /// The app took the frame from the [`FrameReceiver`].
    pub taken: Instant,
}

/// A decoded color image with the camera metadata from its packet.
pub struct Frame {
    width: usize,
    height: usize,
    data: Vec<u8>,
    sequence: u32,
    timestamp: u32,
    exposure: f32,
    gain: f32,
    gamma: f32,
    timings: FrameTimings,
}

impl FrameTimings {
    /// How long a completed packet waits before decode thread picks it up.
    pub fn packet_wait(&self) -> Duration {
        self.decode_start - self.packet_complete
    }

    /// The whole decode: [`process`](Self::process) plus
    /// [`copy_to_host`](Self::copy_to_host).
    pub fn decode(&self) -> Duration {
        self.decode_end - self.decode_start
    }

    /// Decoding (JPEG) or depth processing alone, without the copy to host
    /// memory.
    pub fn process(&self) -> Duration {
        self.processed - self.decode_start
    }

    /// Copying the decoder's output from device to host memory, including
    /// allocating the host buffer. Zero for a CPU decoder.
    pub fn copy_to_host(&self) -> Duration {
        self.decode_end - self.processed
    }

    /// From packet complete to decode end, excluding time spent waiting in the [FrameReceiver](crate::FrameReceiver).
    pub fn latency(&self) -> Duration {
        self.decode_end - self.packet_complete
    }

    /// How long a decoded frame waited in the [`FrameReceiver`] before the app took it.
    pub fn frame_wait(&self) -> Duration {
        self.taken - self.decode_end
    }
}

impl Frame {
    /// Width in pixels.
    pub fn width(&self) -> usize {
        self.width
    }

    /// Height in pixels.
    pub fn height(&self) -> usize {
        self.height
    }

    /// Pixels as packed RGB, 3 bytes per pixel, rows top to bottom.
    pub fn data(&self) -> &[u8] {
        &self.data
    }

    /// Mutable access to the pixels, in the same layout as [`data`](Self::data).
    pub fn data_mut(&mut self) -> &mut [u8] {
        &mut self.data
    }

    /// Packet sequence number from the device.
    pub fn sequence(&self) -> u32 {
        self.sequence
    }

    /// Device timestamp in units of 0.125 ms. Usually increases by about 266
    /// per frame at 30 Hz, or 533 at 15 Hz.
    pub fn timestamp(&self) -> u32 {
        self.timestamp
    }

    /// Exposure, from about 0.5 (bright scene) to about 60 (lens covered).
    pub fn exposure(&self) -> f32 {
        self.exposure
    }

    /// Gain, from 1.0 (bright scene) to 1.5 (lens covered).
    pub fn gain(&self) -> f32 {
        self.gain
    }

    /// Gamma, from 1.0 (bright scene) to 6.4 (lens covered).
    pub fn gamma(&self) -> f32 {
        self.gamma
    }

    /// When this frame passed each stage of the library.
    pub fn timings(&self) -> FrameTimings {
        self.timings
    }

    pub(crate) fn new(
        packet: &JpegPacket,
        width: usize,
        height: usize,
        data: Vec<u8>,
        timings: FrameTimings,
    ) -> Self {
        Self {
            width,
            height,
            data,
            sequence: packet.sequence(),
            timestamp: packet.timestamp(),
            exposure: packet.exposure(),
            gain: packet.gain(),
            gamma: packet.gamma(),
            timings,
        }
    }

    /// Stamps [`FrameTimings::taken`] as the frame leaves the [`FrameReceiver`].
    fn mark_taken(mut self) -> Self {
        self.timings.taken = Instant::now();
        self
    }
}

impl fmt::Debug for Frame {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Frame")
            .field("width", &self.width)
            .field("height", &self.height)
            .field("data_len", &self.data.len())
            .field("sequence", &self.sequence)
            .field("timestamp", &self.timestamp)
            .field("exposure", &self.exposure)
            .field("gain", &self.gain)
            .field("gamma", &self.gamma)
            .field("timings", &self.timings)
            .finish()
    }
}

/// Why [`FrameReceiver`] didn't return a frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
#[non_exhaustive]
pub enum RecvError {
    /// No frame is ready yet (`try_recv`), or none arrived in time
    /// (`recv_timeout`).
    #[error("no frame ready")]
    Empty,

    /// The stream has ended and no more frames will arrive, for example after
    /// `stop`, if the device was unplugged, or after a replay's last frame.
    #[error("stream stopped")]
    Disconnected,
}

/// Receives frames from a stream started by
/// [`Kinect::start`](crate::Kinect::start) or
/// [`Kinect::start_streams`](crate::Kinect::start_streams): color [`Frame`]s
/// by default, or [`DepthFrame`](crate::DepthFrame)s as a
/// [`DepthFrameReceiver`](crate::DepthFrameReceiver).
///
/// Holds at most one frame. If it isn't taken before the next one is
/// ready, the newer frame replaces it, except in
/// [`ReplayMode::Benchmark`](crate::ReplayMode::Benchmark), where the decoder
/// waits instead.
///
/// Iterating (`for frame in &frames`) blocks like [`recv`](Self::recv) and
/// ends when the stream does.
#[derive(Debug)]
pub struct FrameReceiver<T = Frame> {
    frames: Receiver<T>,
    /// Stamps the frame's `taken` time as it leaves the receiver.
    mark_taken: fn(T) -> T,
}

impl FrameReceiver {
    pub(crate) fn new(frames: Receiver<Frame>) -> Self {
        Self::with_mark_taken(frames, Frame::mark_taken)
    }
}

impl<T> FrameReceiver<T> {
    pub(crate) fn with_mark_taken(frames: Receiver<T>, mark_taken: fn(T) -> T) -> Self {
        Self { frames, mark_taken }
    }

    /// Blocks until a frame arrives or the stream ends.
    pub fn recv(&self) -> Result<T, RecvError> {
        self.frames.recv().map(self.mark_taken)
    }

    /// Like [`recv`](Self::recv), but gives up after `timeout`.
    pub fn recv_timeout(&self, timeout: Duration) -> Result<T, RecvError> {
        self.frames.recv_timeout(timeout).map(self.mark_taken)
    }

    /// Returns a frame if one is ready, without blocking.
    pub fn try_recv(&self) -> Result<T, RecvError> {
        self.frames.try_recv().map(self.mark_taken)
    }

    /// Iterates over frames, blocking for each one, until the stream ends.
    pub fn iter(&self) -> FrameIter<'_, T> {
        FrameIter(self)
    }
}

impl<'a, T> IntoIterator for &'a FrameReceiver<T> {
    type Item = T;
    type IntoIter = FrameIter<'a, T>;

    fn into_iter(self) -> FrameIter<'a, T> {
        self.iter()
    }
}

impl<T> IntoIterator for FrameReceiver<T> {
    type Item = T;
    type IntoIter = FrameIntoIter<T>;

    fn into_iter(self) -> FrameIntoIter<T> {
        FrameIntoIter(self)
    }
}

/// Borrowing iterator over a [`FrameReceiver`], from
/// [`FrameReceiver::iter`]. Ends when the stream does.
#[derive(Debug)]
pub struct FrameIter<'a, T = Frame>(&'a FrameReceiver<T>);

impl<T> Iterator for FrameIter<'_, T> {
    type Item = T;

    fn next(&mut self) -> Option<T> {
        self.0.recv().ok()
    }
}

/// Owning iterator over a [`FrameReceiver`]. Ends when the stream does.
#[derive(Debug)]
pub struct FrameIntoIter<T = Frame>(FrameReceiver<T>);

impl<T> Iterator for FrameIntoIter<T> {
    type Item = T;

    fn next(&mut self) -> Option<T> {
        self.0.recv().ok()
    }
}
