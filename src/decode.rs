use std::sync::Arc;
#[cfg(feature = "cuda")]
use std::sync::atomic::AtomicBool;
use std::sync::atomic::Ordering;
use std::sync::mpsc::{Receiver, SyncSender, TrySendError};
use std::thread;
use std::time::{Duration, Instant};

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
use crate::{DropCounters, DropPolicy, Frame, error};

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
