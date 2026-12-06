use std::sync::Arc;
#[cfg(feature = "cuda")]
use std::sync::atomic::AtomicBool;
use std::sync::atomic::Ordering;
use std::sync::mpsc::{Receiver, RecvTimeoutError, SyncSender, TryRecvError, TrySendError};
use std::time::{Duration, Instant};
use std::{fmt, thread};

#[cfg(feature = "cuda")]
use cuda_core::{Context, DeviceBuffer};
use log::{debug, info, warn};
use zune_jpeg::JpegDecoder;
use zune_jpeg::zune_core::bytestream::ZCursor;
use zune_jpeg::zune_core::colorspace::ColorSpace;
use zune_jpeg::zune_core::options::DecoderOptions;

#[cfg(feature = "cuda")]
use crate::nvjpeg::{self, Handle, State};
use crate::rgb::JpegPacket;
use crate::{DropCounters, DropPolicy, error};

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
    decode_start: Instant,
    decode_end: Instant,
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

    /// When the decode thread started decoding this frame's JPEG.
    pub fn decode_start(&self) -> Instant {
        self.decode_start
    }

    /// When decoding finished and the pixels were in host memory.
    pub fn decode_end(&self) -> Instant {
        self.decode_end
    }

    /// Calculated decode duration for a frame.
    pub fn decode_duration(&self) -> Duration {
        self.decode_end - self.decode_start
    }

    pub(crate) fn new(
        packet: &JpegPacket,
        width: usize,
        height: usize,
        data: Vec<u8>,
        decode_start: Instant,
        decode_end: Instant,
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
            decode_start,
            decode_end,
        }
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
    /// `stop` or if the device was unplugged.
    #[error("stream stopped")]
    Disconnected,
}

/// Receives decoded frames from a stream started by
/// [`Kinect::start`](crate::Kinect::start).
///
/// Holds at most one frame. If it isn't taken before the next one is
/// decoded, the newer frame is dropped.
///
/// Iterating (`for frame in &frames`) blocks like [`recv`](Self::recv) and
/// ends when the stream does.
#[derive(Debug)]
pub struct FrameReceiver {
    frames: Receiver<Frame>,
}

impl FrameReceiver {
    pub(crate) fn new(frames: Receiver<Frame>) -> Self {
        Self { frames }
    }

    /// Blocks until a frame arrives or the stream ends.
    pub fn recv(&self) -> Result<Frame, RecvError> {
        self.frames.recv().map_err(|_| RecvError::Disconnected)
    }

    /// Like [`recv`](Self::recv), but gives up after `timeout`.
    pub fn recv_timeout(&self, timeout: Duration) -> Result<Frame, RecvError> {
        self.frames.recv_timeout(timeout).map_err(|e| match e {
            RecvTimeoutError::Timeout => RecvError::Empty,
            RecvTimeoutError::Disconnected => RecvError::Disconnected,
        })
    }

    /// Returns a frame if one is ready, without blocking.
    pub fn try_recv(&self) -> Result<Frame, RecvError> {
        self.frames.try_recv().map_err(|e| match e {
            TryRecvError::Empty => RecvError::Empty,
            TryRecvError::Disconnected => RecvError::Disconnected,
        })
    }

    /// Iterates over frames, blocking for each one, until the stream ends.
    pub fn iter(&self) -> FrameIter<'_> {
        FrameIter(self.frames.iter())
    }
}

impl<'a> IntoIterator for &'a FrameReceiver {
    type Item = Frame;
    type IntoIter = FrameIter<'a>;

    fn into_iter(self) -> FrameIter<'a> {
        self.iter()
    }
}

impl IntoIterator for FrameReceiver {
    type Item = Frame;
    type IntoIter = FrameIntoIter;

    fn into_iter(self) -> FrameIntoIter {
        FrameIntoIter(self.frames.into_iter())
    }
}

/// Borrowing iterator over a [`FrameReceiver`], from
/// [`FrameReceiver::iter`]. Ends when the stream does.
#[derive(Debug)]
pub struct FrameIter<'a>(std::sync::mpsc::Iter<'a, Frame>);

impl Iterator for FrameIter<'_> {
    type Item = Frame;

    fn next(&mut self) -> Option<Frame> {
        self.0.next()
    }
}

/// Owning iterator over a [`FrameReceiver`]. Ends when the stream does.
#[derive(Debug)]
pub struct FrameIntoIter(std::sync::mpsc::IntoIter<Frame>);

impl Iterator for FrameIntoIter {
    type Item = Frame;

    fn next(&mut self) -> Option<Frame> {
        self.0.next()
    }
}

/// Decodes on the GPU with nvJPEG.
///
/// Sends on `ready` once setup (CUDA context, nvJPEG handle and state)
/// succeeds. If setup fails, `ready` drops without sending, so
/// `Kinect::start` can fail before streaming begins.
#[cfg(feature = "cuda")]
pub(crate) fn run_gpu(
    packets: Receiver<JpegPacket>,
    frames: SyncSender<Frame>,
    ready: SyncSender<()>,
    policy: DropPolicy,
    drops: Arc<DropCounters>,
    running: Arc<AtomicBool>,
) -> error::Result<()> {
    // Retains device 0's primary context, the same one HostPool uses, so the
    // pinned packet buffers are valid here. nvJPEG and the copies share one
    // stream.
    let context = Context::new(0)?;
    let stream = context.new_stream()?;
    let handle = Handle::new()?;
    let mut state = State::new(&handle)?;
    let (major, minor, patch) = nvjpeg::version()?;
    let _ = ready.send(());

    // TODO: replace with a device pool eventually
    let mut output_buffer: Option<DeviceBuffer<u8>> = None;

    info!("decoding on the GPU (nvJPEG {major}.{minor}.{patch})");
    for packet in packets {
        let decode_start = Instant::now();

        let jpeg_bytes = packet.jpeg_data();
        let sequence = packet.sequence();

        let info = match handle.image_info(jpeg_bytes) {
            Ok(info) => info,
            Err(e) => {
                warn!("seq {sequence}: bad jpeg header: {e}");
                continue;
            }
        };
        let size = info.width * info.height * nvjpeg::RGB_BYTES_PER_PIXEL;

        // Reuse the buffer while the size stays the same.
        let output = match output_buffer.take() {
            Some(buffer) if buffer.len() == size => output_buffer.insert(buffer),
            _ => output_buffer.insert(DeviceBuffer::zeroed(&stream, size)?),
        };

        // decode_rgbi synchronizes, so nvJPEG is done reading the packet's
        // pinned buffer before the packet drops (and frees it on another stream).
        match state.decode_rgbi(jpeg_bytes, output, &stream) {
            Ok(_) => {}
            Err(error::Error::NvJpeg(status)) => {
                warn!("seq {sequence}: decode failed with nvJPEG status {status}");
                continue;
            }
            Err(e) => return Err(e),
        }

        // change this to a new pinned host buffer so we copy to pinned memory, or render from device
        let mut data = vec![0; size];
        output.copy_to_host(&stream, &mut data)?;

        let decode_end = Instant::now();
        let frame = Frame::new(
            &packet,
            info.width,
            info.height,
            data,
            decode_start,
            decode_end,
        );

        if !send_frame(&frames, frame, policy, &drops, &running) {
            break;
        }
    }
    debug!("decode thread done");
    Ok(())
}

/// Decodes on the CPU with zune-jpeg.
///
/// Has no setup that can fail, so it sends on `ready` straight away.
#[cfg_attr(feature = "cuda", allow(dead_code))]
pub(crate) fn run_cpu(
    packets: Receiver<JpegPacket>,
    frames: SyncSender<Frame>,
    ready: SyncSender<()>,
    policy: DropPolicy,
    drops: Arc<DropCounters>,
    running: Arc<AtomicBool>,
) -> error::Result<()> {
    let options = DecoderOptions::default().jpeg_set_out_colorspace(ColorSpace::RGB);
    let _ = ready.send(());

    info!("decoding on the CPU (zune-jpeg)");
    for packet in packets {
        let decode_start = Instant::now();
        let mut decoder = JpegDecoder::new_with_options(ZCursor::new(packet.jpeg_data()), options);

        if let Err(e) = decoder.decode_headers() {
            warn!("seq {}: bad jpeg header: {e}", packet.sequence());
            continue;
        }
        let info = decoder.info().expect("headers were decoded");
        let size = decoder.output_buffer_size().expect("headers were decoded");

        let mut pixels = vec![0; size];
        if let Err(e) = decoder.decode_into(&mut pixels) {
            warn!("seq {}: decode failed: {e}", packet.sequence());
            continue;
        }
        debug!(
            "seq {}: decoded in {:.1?}",
            packet.sequence(),
            decode_start.elapsed()
        );

        let decode_end = Instant::now();
        let frame = Frame::new(
            &packet,
            usize::from(info.width),
            usize::from(info.height),
            pixels,
            decode_start,
            decode_end,
        );

        if !send_frame(&frames, frame, policy, &drops, &running) {
            break;
        }
    }
    debug!("decode thread done");
    Ok(())
}

fn send_frame(
    frames: &SyncSender<Frame>,
    frame: Frame,
    policy: DropPolicy,
    drops: &DropCounters,
    running: &AtomicBool,
) -> bool {
    let mut frame = frame;
    loop {
        match frames.try_send(frame) {
            Ok(()) => return true,
            Err(TrySendError::Disconnected(_)) => {
                log::info!("receiver disconnected, stopping");
                return false;
            }
            Err(TrySendError::Full(f)) => {
                if policy == DropPolicy::Drop {
                    drops.frame_dropped();
                    return true;
                }
                if !running.load(Ordering::Relaxed) {
                    return false;
                }
                frame = f;
                thread::sleep(Duration::from_millis(1));
            }
        }
    }
}
