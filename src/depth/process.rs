use std::sync::mpsc::SyncSender;
use std::time::Instant;

use log::{debug, info};

#[cfg(all(feature = "cuda", target_os = "linux"))]
use crate::depth::CudaDepthProcessor;
use crate::depth::{CpuDepthProcessor, DepthFrame, DepthPacket, DepthTables, HEIGHT, WIDTH};
use crate::frame::FrameTimings;
use crate::pipeline::mailbox::{Closed, Receiver, Sender};
use crate::{StreamCounters, error};

/// Processes depth packets on the GPU until the packet sender is gone or the
/// frame receiver stops taking frames.
///
/// Sends on `ready` once setup (CUDA context, kernels, tables) succeeds. If
/// setup fails, `ready` drops without sending, so
/// [`DepthPipeline::start`](crate::depth::DepthPipeline::start) fails before
/// any packets are sent.
#[cfg(all(feature = "cuda", target_os = "linux"))]
pub(crate) fn run_gpu(
    packets: Receiver<DepthPacket>,
    frames: Sender<DepthFrame>,
    counters: &StreamCounters,
    ready: SyncSender<()>,
    tables: DepthTables,
) -> error::Result<()> {
    let mut processor = CudaDepthProcessor::new(&tables)?;
    drop(tables);
    let _ = ready.send(());

    info!("processing depth on the GPU");
    while let Ok(packet) = packets.recv() {
        let decode_start = Instant::now();

        processor.run(packet.data())?;
        // run waits for the kernels, so the images are in device memory
        let processed = Instant::now();

        let mut ir = vec![0.0; WIDTH * HEIGHT];
        let mut depth = vec![0.0; WIDTH * HEIGHT];
        processor.copy_to_host(&mut ir, &mut depth)?;

        let decode_end = Instant::now();
        debug!(
            "seq {}: depth processed in {:.1?}, copied in {:.1?}",
            packet.sequence(),
            processed - decode_start,
            decode_end - processed
        );
        let timings = FrameTimings {
            packet_complete: packet.completed_at(),
            decode_start,
            processed,
            decode_end,
            // replaced when the app takes the frame from the DepthFrameReceiver
            taken: decode_end,
        };

        let frame = DepthFrame::new(&packet, WIDTH, HEIGHT, ir, depth, timings);

        if send(&frames, counters, frame).is_err() {
            break;
        }
    }
    debug!("depth thread done");
    Ok(())
}

/// Processes depth packets on the CPU until the packet sender is gone or the
/// frame receiver stops taking frames.
///
/// Has no setup that can fail, so it sends on `ready` straight away.
#[cfg_attr(all(feature = "cuda", target_os = "linux"), allow(dead_code))]
pub(crate) fn run_cpu(
    packets: Receiver<DepthPacket>,
    frames: Sender<DepthFrame>,
    counters: &StreamCounters,
    ready: SyncSender<()>,
    tables: DepthTables,
) -> error::Result<()> {
    let mut processor = CpuDepthProcessor::new(tables);
    let _ = ready.send(());

    info!("processing depth on the CPU");
    while let Ok(packet) = packets.recv() {
        let decode_start = Instant::now();

        let mut ir = vec![0.0; WIDTH * HEIGHT];
        let mut depth = vec![0.0; WIDTH * HEIGHT];
        processor.process(packet.data(), &mut ir, &mut depth);

        let decode_end = Instant::now();
        debug!(
            "seq {}: depth processed in {:.1?}",
            packet.sequence(),
            decode_end - decode_start
        );
        let timings = FrameTimings {
            packet_complete: packet.completed_at(),
            decode_start,
            // processed straight into host memory, so there's no copy
            processed: decode_end,
            decode_end,
            // replaced when the app takes the frame from the DepthFrameReceiver
            taken: decode_end,
        };

        let frame = DepthFrame::new(&packet, WIDTH, HEIGHT, ir, depth, timings);

        if send(&frames, counters, frame).is_err() {
            break;
        }
    }
    debug!("depth thread done");
    Ok(())
}

/// Sends a depth frame and counts it. `Err` means stop processing: the
/// receiver is gone or the pipeline stopped.
fn send(
    frames: &Sender<DepthFrame>,
    counters: &StreamCounters,
    frame: DepthFrame,
) -> Result<(), Closed> {
    counters.frame_decoded();
    match frames.send(frame) {
        Ok(None) => Ok(()),
        Ok(Some(_replaced)) => {
            counters.frame_dropped();
            Ok(())
        }
        Err(closed) => {
            debug!("depth frame receiver disconnected or pipeline stopped, stopping processor");
            Err(closed)
        }
    }
}
