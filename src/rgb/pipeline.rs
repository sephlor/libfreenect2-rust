use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, mpsc};
use std::thread::{self, JoinHandle};

use log::{debug, error};

use crate::rgb::mailbox::{self, Closer, Sender};
use crate::rgb::{JpegPacket, Next, PacketSource, decode};
use crate::{Error, Frame, FrameReceiver, StreamCounters, StreamStats, error};

/// Owns the source and decode threads of a color stream.
///
/// [`stop`](Self::stop) or dropping it stops the source thread, then the
/// decode thread, and waits for both.
#[derive(Debug)]
pub(crate) struct ColorPipeline {
    stop: Arc<AtomicBool>,
    counters: Arc<StreamCounters>,
    packets: Closer<JpegPacket>,
    frames: Closer<Frame>,
    source: Option<JoinHandle<()>>,
    decode: Option<JoinHandle<()>>,
}

impl ColorPipeline {
    /// Spawns the decode thread and waits until it's ready, then spawns the
    /// source thread to read packets from `source`.
    pub(crate) fn start(source: impl PacketSource) -> error::Result<(Self, FrameReceiver)> {
        let policy = source.policy();
        let stop = Arc::new(AtomicBool::new(false));
        let counters = Arc::new(StreamCounters::default());

        let (packet_tx, packet_rx) = mailbox::mailbox(policy);
        let (frame_tx, frame_rx) = mailbox::mailbox(policy);
        let (ready_tx, ready_rx) = mpsc::sync_channel(1);

        #[cfg(feature = "cuda")]
        let decode = decode::run_gpu;
        #[cfg(not(feature = "cuda"))]
        let decode = decode::run_cpu;

        let mut pipeline = ColorPipeline {
            stop: stop.clone(),
            counters: counters.clone(),
            packets: packet_tx.closer(),
            frames: frame_tx.closer(),
            source: None,
            decode: None,
        };

        // from here on, an early return drops the pipeline, which joins
        // whatever was spawned
        let decode_counters = counters.clone();
        pipeline.decode = Some(
            thread::Builder::new()
                .name("decode".into())
                .spawn(move || {
                    if let Err(e) = decode(packet_rx, frame_tx, &decode_counters, ready_tx) {
                        error!("decode thread failed: {e}");
                    }
                })?,
        );

        if ready_rx.recv().is_err() {
            return Err(Error::DecoderSetup);
        }

        pipeline.source = Some(
            thread::Builder::new()
                .name("source".into())
                .spawn(move || run_source(source, packet_tx, &counters, &stop))?,
        );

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
        self.stop.store(true, Ordering::Relaxed);
        // closing wakes a thread blocked on a full slot
        self.packets.close();
        if let Some(source) = self.source.take()
            && source.join().is_err()
        {
            error!("source thread panicked");
        }
        self.frames.close();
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

/// Sends packets from `source` until it's done, the decoder is gone, or
/// `stop` is set.
fn run_source(
    mut source: impl PacketSource,
    packets: Sender<JpegPacket>,
    counters: &StreamCounters,
    stop: &AtomicBool,
) {
    while !stop.load(Ordering::Relaxed) {
        match source.next_packet() {
            Next::Packet(packet) => {
                counters.packet_completed();
                match packets.send(packet) {
                    Ok(None) => {}
                    Ok(Some(_replaced)) => counters.packet_dropped(),
                    Err(_) => {
                        debug!("decoder gone, stopping source thread");
                        return;
                    }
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
