use std::fmt;
use std::time::Instant;

use crate::depth::DepthPacket;
use crate::{FrameReceiver, FrameTimings};

/// IR and depth images from one depth packet, 512x424 each, with row 0 at
/// the top.
pub struct DepthFrame {
    width: usize,
    height: usize,
    ir: Vec<f32>,
    depth: Vec<f32>,
    sequence: u32,
    timestamp: u32,
    timings: FrameTimings,
}

impl DepthFrame {
    /// Width in pixels.
    pub fn width(&self) -> usize {
        self.width
    }

    /// Height in pixels.
    pub fn height(&self) -> usize {
        self.height
    }

    /// IR amplitude per pixel, from 0 to 65535.
    pub fn ir(&self) -> &[f32] {
        &self.ir
    }

    /// Distance per pixel in millimeters, along the camera's z axis. 0 where
    /// there's no valid measurement, or it's outside 0.5 to 4.5 m.
    pub fn depth(&self) -> &[f32] {
        &self.depth
    }

    /// Packet sequence number from the device.
    pub fn sequence(&self) -> u32 {
        self.sequence
    }

    /// Device timestamp in units of 0.125 ms. Usually increases by about 266
    /// per frame at 30 Hz.
    pub fn timestamp(&self) -> u32 {
        self.timestamp
    }

    /// When this frame passed each stage of the library. The decode times
    /// are the depth processing.
    pub fn timings(&self) -> FrameTimings {
        self.timings
    }

    pub(crate) fn new(
        packet: &DepthPacket,
        width: usize,
        height: usize,
        ir: Vec<f32>,
        depth: Vec<f32>,
        timings: FrameTimings,
    ) -> Self {
        Self {
            width,
            height,
            ir,
            depth,
            sequence: packet.sequence(),
            timestamp: packet.timestamp(),
            timings,
        }
    }

    /// Stamps [`FrameTimings::taken`] as the frame leaves the
    /// [`DepthFrameReceiver`].
    pub(crate) fn mark_taken(mut self) -> Self {
        self.timings.taken = Instant::now();
        self
    }
}

impl fmt::Debug for DepthFrame {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("DepthFrame")
            .field("width", &self.width)
            .field("height", &self.height)
            .field("ir_len", &self.ir.len())
            .field("depth_len", &self.depth.len())
            .field("sequence", &self.sequence)
            .field("timestamp", &self.timestamp)
            .field("timings", &self.timings)
            .finish()
    }
}

/// Receives depth frames from a stream started by
/// [`Kinect::start_streams`](crate::Kinect::start_streams). See [`FrameReceiver`].
pub type DepthFrameReceiver = FrameReceiver<DepthFrame>;
