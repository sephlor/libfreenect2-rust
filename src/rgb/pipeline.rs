use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, mpsc};
use std::thread::{self, JoinHandle};

use log::{debug, error};

use crate::rgb::{JpegPacket, Next, PacketSource, Policy, Sink, decode};
use crate::{Error, FrameReceiver, StreamCounters, StreamStats, error};

/// Owns the source and decode threads of a color stream.
///
/// [`stop`](Self::stop) or dropping it stops the source thread, then the
/// decode thread, and waits for both.
#[derive(Debug)]
pub(crate) struct ColorPipeline {
    running: Arc<AtomicBool>,
    counters: Arc<StreamCounters>,
    source: Option<JoinHandle<()>>,
    decode: Option<JoinHandle<()>>,
}

impl ColorPipeline {
    /// Spawns the decode thread and waits until it's ready, then spawns the
    /// source thread to read packets from `source`.
    pub(crate) fn start(source: impl PacketSource) -> error::Result<(Self, FrameReceiver)> {
        let policy = source.policy();
        let running = Arc::new(AtomicBool::new(true));
        let counters = Arc::new(StreamCounters::default());

        let (packet_tx, packet_rx) = mpsc::sync_channel::<JpegPacket>(1);
        let (frame_tx, frame_rx) = mpsc::sync_channel(1);
        let (ready_tx, ready_rx) = mpsc::sync_channel(1);

        #[cfg(feature = "cuda")]
        let decode = decode::run_gpu;
        #[cfg(not(feature = "cuda"))]
        let decode = decode::run_cpu;

        let packets = Sink::new(
            packet_tx,
            running.clone(),
            counters.clone(),
            StreamCounters::packet_completed,
            StreamCounters::packet_dropped,
        );
        let frames = Sink::new(
            frame_tx,
            running.clone(),
            counters.clone(),
            StreamCounters::frame_decoded,
            StreamCounters::frame_dropped,
        );

        let decode = thread::Builder::new()
            .name("decode".into())
            .spawn(move || {
                if let Err(e) = decode(packet_rx, frames, policy, ready_tx) {
                    error!("decode thread failed: {e}");
                }
            })?;

        // from here on, an early return drops the pipeline, which joins
        // whatever was spawned
        let mut pipeline = ColorPipeline {
            running: running.clone(),
            counters,
            source: None,
            decode: Some(decode),
        };

        if ready_rx.recv().is_err() {
            return Err(Error::DecoderSetup);
        }

        let source = thread::Builder::new()
            .name("source".into())
            .spawn(move || run_source(source, packets, policy, &running))?;
        pipeline.source = Some(source);

        Ok((pipeline, FrameReceiver::new(frame_rx)))
    }

    pub(crate) fn stats(&self) -> StreamStats {
        self.counters.snapshot()
    }

    /// Stops both threads and returns the final counts.
    pub(crate) fn stop(mut self) -> StreamStats {
        self.shutdown();
        self.counters.snapshot()
    }

    /// Stops the source thread, then the decode thread. Only the first call
    /// does anything.
    fn shutdown(&mut self) {
        self.running.store(false, Ordering::Relaxed);
        // the source thread drops its packet sender when it returns, which
        // ends the decode thread
        if let Some(source) = self.source.take()
            && source.join().is_err()
        {
            error!("source thread panicked");
        }
        if let Some(decode) = self.decode.take()
            && decode.join().is_err()
        {
            error!("decode thread panicked");
        }
    }
}

impl Drop for ColorPipeline {
    fn drop(&mut self) {
        self.shutdown();
    }
}

/// Sends packets from `source` until it's done, the decoder is gone, or the
/// pipeline stops.
fn run_source(
    mut source: impl PacketSource,
    packets: Sink<JpegPacket>,
    policy: Policy,
    running: &AtomicBool,
) {
    while running.load(Ordering::Relaxed) {
        match source.next_packet() {
            Next::Packet(packet) => {
                if packets.send(packet, policy).is_err() {
                    debug!("decoder gone, stopping source thread");
                    return;
                }
            }
            Next::Nothing => continue,
            Next::Done => {
                debug!("source done");
                return;
            }
        }
    }
    debug!("pipeline stopped, stopping source thread");
}
