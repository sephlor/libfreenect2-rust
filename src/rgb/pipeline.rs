//! The color pipeline: a source thread and a decode thread, joined by
//! one-slot [mailboxes](super::mailbox).
//!
//! ```text
//! PacketSource -> [source thread] -> mailbox -> [decode thread] -> mailbox -> FrameReceiver
//! ```
//!
//! With [`Policy::Latest`](super::Policy::Latest) a full mailbox keeps the
//! newer item, so a slow stage never makes an earlier one wait. With
//! [`Policy::Block`](super::Policy::Block) the sender waits instead, so every
//! packet becomes a frame.
//!
//! Shutdown cascades: when the source thread returns, its sender drops, the
//! decode thread's `recv` fails and it returns, and its sender drops, so the
//! app's [`FrameReceiver`] reports `Disconnected` once it's empty.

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
/// decode thread, and waits for both. Neither thread is ever detached.
#[derive(Debug)]
pub(crate) struct ColorPipeline {
    stop: Arc<AtomicBool>,
    counters: Arc<StreamCounters>,
    packets: Closer<JpegPacket>,
    frames: Closer<Frame>,
    source: Option<JoinHandle<error::Result<()>>>,
    decode: Option<JoinHandle<error::Result<()>>>,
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

        #[cfg(all(feature = "cuda", target_os = "linux"))]
        let decode = decode::run_gpu;
        #[cfg(not(all(feature = "cuda", target_os = "linux")))]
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
                .spawn(move || decode(packet_rx, frame_tx, &decode_counters, ready_tx))?,
        );

        if ready_rx.recv().is_err() {
            // the decode thread has returned, so this gets its setup error
            pipeline.shutdown()?;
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

    /// Stops both threads. Returns the final counts, and the first error
    /// either thread ended with.
    pub(crate) fn stop(mut self) -> (StreamStats, error::Result<()>) {
        let result = self.shutdown();
        (self.counters.snapshot(), result)
    }

    /// Stops the source thread, then the decode thread, and returns the
    /// first error. Every error is logged. Only the first call does anything.
    fn shutdown(&mut self) -> error::Result<()> {
        self.stop.store(true, Ordering::Relaxed);
        // closing wakes a thread blocked on a full slot
        self.packets.close();
        let source = join(self.source.take(), "source");
        self.frames.close();
        let decode = join(self.decode.take(), "decode");
        source.and(decode)
    }
}

impl Drop for ColorPipeline {
    fn drop(&mut self) {
        // errors are logged by shutdown
        let _ = self.shutdown();
    }
}

/// Waits for a pipeline thread, if it's still there, and logs how it failed.
fn join(handle: Option<JoinHandle<error::Result<()>>>, name: &'static str) -> error::Result<()> {
    let Some(handle) = handle else {
        return Ok(());
    };
    let result = handle.join().unwrap_or(Err(Error::ThreadPanicked(name)));
    if let Err(e) = &result {
        error!("{name} thread failed: {e}");
    }
    result
}

/// Sends packets from `source` until it's done, the decoder is gone, or
/// `stop` is set. Returns the error the source ended with.
fn run_source(
    mut source: impl PacketSource,
    packets: Sender<JpegPacket>,
    counters: &StreamCounters,
    stop: &AtomicBool,
) -> error::Result<()> {
    while !stop.load(Ordering::Relaxed) {
        match source.next_packet() {
            Next::Packet(packet) => {
                counters.packet_completed();
                match packets.send(packet) {
                    Ok(None) => {}
                    Ok(Some(_replaced)) => counters.packet_dropped(),
                    Err(_) => {
                        debug!("decoder gone, stopping source thread");
                        return Ok(());
                    }
                }
            }
            Next::Nothing => continue,
            Next::Done(None) => {
                debug!("source done");
                return Ok(());
            }
            Next::Done(Some(e)) => return Err(e),
        }
    }
    debug!("pipeline stopped, stopping source thread");
    Ok(())
}
