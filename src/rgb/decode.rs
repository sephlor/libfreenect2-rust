use std::sync::mpsc::SyncSender;
use std::time::Instant;

#[cfg(all(feature = "cuda", target_os = "linux"))]
use cuda_core::{Context, DeviceBuffer};
use log::{debug, info, warn};
use zune_jpeg::JpegDecoder;
use zune_jpeg::zune_core::bytestream::ZCursor;
use zune_jpeg::zune_core::colorspace::ColorSpace;
use zune_jpeg::zune_core::options::DecoderOptions;

use crate::frame::FrameTimings;
#[cfg(all(feature = "cuda", target_os = "linux"))]
use crate::nvjpeg::{self, Handle, State};
use crate::pipeline::mailbox::{Closed, Receiver, Sender};
use crate::rgb::JpegPacket;
use crate::{Frame, StreamCounters, error};

/// What [`run_gpu`] decodes with, for [`Kinect::color_decoder`](crate::Kinect::color_decoder).
#[cfg(all(feature = "cuda", target_os = "linux"))]
pub(crate) const GPU_NAME: &str = "GPU (nvJPEG)";

/// What [`run_cpu`] decodes with.
#[cfg_attr(all(feature = "cuda", target_os = "linux"), allow(dead_code))]
pub(crate) const CPU_NAME: &str = "CPU (zune-jpeg)";

/// Decodes on the GPU with nvJPEG.
///
/// Sends on `ready` once setup (CUDA context, nvJPEG handle and state)
/// succeeds. If setup fails, `ready` drops without sending, so
/// [`ColorPipeline::start`](crate::rgb::ColorPipeline::start) fails before
/// any packets are sent.
#[cfg(all(feature = "cuda", target_os = "linux"))]
pub(crate) fn run_gpu(
    packets: Receiver<JpegPacket>,
    frames: Sender<Frame>,
    counters: &StreamCounters,
    ready: SyncSender<()>,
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
    while let Ok(packet) = packets.recv() {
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
        // decode_rgbi synchronized, so the pixels are in device memory
        let processed = Instant::now();

        // change this to a new pinned host buffer so we copy to pinned memory, or render from device
        let mut data = vec![0; size];
        output.copy_to_host(&stream, &mut data)?;

        let decode_end = Instant::now();
        let timings = FrameTimings {
            packet_complete: packet.completed_at(),
            decode_start,
            processed,
            decode_end,
            // replaced when the app takes the frame from the FrameReceiver
            taken: decode_end,
        };

        let frame = Frame::new(&packet, info.width, info.height, data, timings);

        if send(&frames, counters, frame).is_err() {
            break;
        }
    }
    debug!("decode thread done");
    Ok(())
}

/// Decodes on the CPU with zune-jpeg.
///
/// Has no setup that can fail, so it sends on `ready` straight away.
#[cfg_attr(all(feature = "cuda", target_os = "linux"), allow(dead_code))]
pub(crate) fn run_cpu(
    packets: Receiver<JpegPacket>,
    frames: Sender<Frame>,
    counters: &StreamCounters,
    ready: SyncSender<()>,
) -> error::Result<()> {
    let options = DecoderOptions::default().jpeg_set_out_colorspace(ColorSpace::RGB);
    let _ = ready.send(());

    info!("decoding on the CPU (zune-jpeg)");
    while let Ok(packet) = packets.recv() {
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
        let timings = FrameTimings {
            packet_complete: packet.completed_at(),
            decode_start,
            // decoded straight into host memory, so there's no copy
            processed: decode_end,
            decode_end,
            // replaced when the app takes the frame from the FrameReceiver
            taken: decode_end,
        };

        let frame = Frame::new(
            &packet,
            usize::from(info.width),
            usize::from(info.height),
            pixels,
            timings,
        );

        if send(&frames, counters, frame).is_err() {
            break;
        }
    }
    debug!("decode thread done");
    Ok(())
}

/// Sends a decoded frame and counts it. `Err` means stop decoding: the
/// receiver is gone or the pipeline stopped.
fn send(frames: &Sender<Frame>, counters: &StreamCounters, frame: Frame) -> Result<(), Closed> {
    counters.frame_decoded();
    match frames.send(frame) {
        Ok(None) => Ok(()),
        Ok(Some(_replaced)) => {
            counters.frame_dropped();
            Ok(())
        }
        Err(closed) => {
            debug!("frame receiver disconnected or pipeline stopped, stopping decoder");
            Err(closed)
        }
    }
}
