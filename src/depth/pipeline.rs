//! The depth pipeline: a source thread and a depth thread, joined by
//! one-slot [mailboxes](crate::pipeline::mailbox), like the
//! [color pipeline](crate::rgb::ColorPipeline).
//!
//! ```text
//! PacketSource -> [depth-source thread] -> mailbox -> [depth thread] -> mailbox -> DepthFrameReceiver
//! ```

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, mpsc};
use std::thread::{self, JoinHandle};

#[cfg(not(all(feature = "cuda", target_os = "linux")))]
use crate::depth::CpuDepthProcessor;
#[cfg(all(feature = "cuda", target_os = "linux"))]
use crate::depth::CudaDepthProcessor;
use crate::depth::{DepthFrame, DepthPacket, DepthTables, process};
use crate::pipeline::mailbox::{self, Closer};
use crate::pipeline::{PacketSource, join, run_source};
use crate::{DepthFrameReceiver, Error, StreamCounters, StreamStats, error};

/// What [`DepthPipeline::start`] processes with: CUDA with the `cuda`
/// feature, the CPU without it.
#[cfg(all(feature = "cuda", target_os = "linux"))]
pub(crate) const PROCESSOR_NAME: &str = CudaDepthProcessor::NAME;
#[cfg(not(all(feature = "cuda", target_os = "linux")))]
pub(crate) const PROCESSOR_NAME: &str = CpuDepthProcessor::NAME;

/// Owns the source and depth threads of a depth stream.
///
/// [`stop`](Self::stop) or dropping it stops the source thread, then the
/// depth thread, and waits for both. Neither thread is ever detached.
#[derive(Debug)]
pub(crate) struct DepthPipeline {
    stop: Arc<AtomicBool>,
    counters: Arc<StreamCounters>,
    packets: Closer<DepthPacket>,
    frames: Closer<DepthFrame>,
    source: Option<JoinHandle<error::Result<()>>>,
    process: Option<JoinHandle<error::Result<()>>>,
}

impl DepthPipeline {
    /// Spawns the depth thread, which processes packets with `tables`, and
    /// waits until it's ready, then spawns the source thread to read packets
    /// from `source`.
    pub(crate) fn start(
        source: impl PacketSource<Packet = DepthPacket>,
        tables: DepthTables,
    ) -> error::Result<(Self, DepthFrameReceiver)> {
        let policy = source.policy();
        let stop = Arc::new(AtomicBool::new(false));
        let counters = Arc::new(StreamCounters::default());

        let (packet_tx, packet_rx) = mailbox::mailbox(policy);
        let (frame_tx, frame_rx) = mailbox::mailbox(policy);
        let (ready_tx, ready_rx) = mpsc::sync_channel(1);

        #[cfg(all(feature = "cuda", target_os = "linux"))]
        let process = process::run_gpu;
        #[cfg(not(all(feature = "cuda", target_os = "linux")))]
        let process = process::run_cpu;

        let mut pipeline = DepthPipeline {
            stop: stop.clone(),
            counters: counters.clone(),
            packets: packet_tx.closer(),
            frames: frame_tx.closer(),
            source: None,
            process: None,
        };

        // from here on, an early return drops the pipeline, which joins
        // whatever was spawned
        let process_counters = counters.clone();
        pipeline.process =
            Some(thread::Builder::new().name("depth".into()).spawn(move || {
                process(packet_rx, frame_tx, &process_counters, ready_tx, tables)
            })?);

        if ready_rx.recv().is_err() {
            // the depth thread has returned, so this gets its setup error
            pipeline.shutdown()?;
            return Err(Error::DepthProcessorSetup);
        }

        pipeline.source = Some(
            thread::Builder::new()
                .name("depth-source".into())
                .spawn(move || run_source(source, packet_tx, &counters, &stop))?,
        );

        Ok((
            pipeline,
            DepthFrameReceiver::with_mark_taken(frame_rx, DepthFrame::mark_taken),
        ))
    }

    pub(crate) fn stats(&self) -> StreamStats {
        self.counters.snapshot()
    }

    /// Stops both threads. Returns the final counts, and the first error
    /// either thread ended with.
    pub(crate) fn stop(mut self) -> (StreamStats, error::Result<()>) {
        let result = self.shutdown();
        (self.counters.snapshot(), result)
    }

    /// Stops the source thread, then the depth thread, and returns the
    /// first error. Every error is logged. Only the first call does anything.
    fn shutdown(&mut self) -> error::Result<()> {
        self.stop.store(true, Ordering::Relaxed);
        // closing wakes a thread blocked on a full slot
        self.packets.close();
        let source = join(self.source.take(), "depth-source");
        self.frames.close();
        let process = join(self.process.take(), "depth");
        source.and(process)
    }
}

impl Drop for DepthPipeline {
    fn drop(&mut self) {
        // errors are logged by shutdown
        let _ = self.shutdown();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::depth::{P0Tables, PACKET_SIZE};
    use crate::pipeline::{Next, Policy};
    use crate::{Error, IrCameraParams, RecvError};

    fn tables() -> DepthTables {
        let params = IrCameraParams {
            fx: 365.0,
            fy: 365.0,
            cx: 256.0,
            cy: 212.0,
            k1: 0.0,
            k2: 0.0,
            k3: 0.0,
            p1: 0.0,
            p2: 0.0,
        };
        let p0 = P0Tables::from_response(&vec![0; P0Tables::RESPONSE_SIZE]).unwrap();
        DepthTables::new(&params, &p0)
    }

    /// Sends `count` empty packets, then ends, with an error if `fail`.
    struct Packets {
        sent: u32,
        count: u32,
        fail: bool,
    }

    impl PacketSource for Packets {
        type Packet = DepthPacket;

        fn next_packet(&mut self) -> Next<DepthPacket> {
            if self.sent == self.count {
                return Next::Done(self.fail.then_some(Error::NoDevice));
            }
            self.sent += 1;
            let packet = DepthPacket::from_recording(self.sent, 0, vec![0; PACKET_SIZE]);
            Next::Packet(packet.expect("whole packet"))
        }

        fn policy(&self) -> Policy {
            Policy::Block
        }
    }

    #[test]
    fn block_delivers_every_packet_then_disconnects() {
        let source = Packets {
            sent: 0,
            count: 2,
            fail: false,
        };
        let (pipeline, frames) = DepthPipeline::start(source, tables()).unwrap();

        let sequences: Vec<u32> = frames.iter().map(|f| f.sequence()).collect();
        assert_eq!(sequences, [1, 2]);
        assert_eq!(frames.try_recv().unwrap_err(), RecvError::Disconnected);

        let (stats, result) = pipeline.stop();
        assert!(result.is_ok());
        assert_eq!(stats.packets_completed, 2);
        assert_eq!(stats.frames_decoded, 2);
        assert_eq!(stats.packets_dropped + stats.frames_dropped, 0);
    }

    #[test]
    fn stop_returns_the_source_error() {
        let source = Packets {
            sent: 0,
            count: 0,
            fail: true,
        };
        let (pipeline, frames) = DepthPipeline::start(source, tables()).unwrap();

        assert_eq!(frames.recv().unwrap_err(), RecvError::Disconnected);
        let (_, result) = pipeline.stop();
        assert!(matches!(result, Err(Error::NoDevice)));
    }
}
