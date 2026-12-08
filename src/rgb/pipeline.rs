use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, mpsc};
use std::thread::{self, JoinHandle};

use log::error;

use crate::rgb::{JpegPacket, Sink, decode};
use crate::{DropPolicy, Error, FrameReceiver, StreamCounters, StreamStats, error};

#[derive(Debug)]
pub(crate) struct ColorPipeline {
    running: Arc<AtomicBool>,
    counters: Arc<StreamCounters>,
    decoder: JoinHandle<()>,
}

impl ColorPipeline {
    /// Spawns the decoder and waits until it's ready. `frame_policy` decides
    /// what happens when a decoded frame is ready but the previous one hasn't
    /// been taken from the [`FrameReceiver`] yet.
    ///
    /// The packet source sends into the returned [`Sink`], choosing
    /// [`try_push`](Sink::try_push) or [`push`](Sink::push) itself.
    pub(crate) fn start(
        frame_policy: DropPolicy,
    ) -> error::Result<(Self, Sink<JpegPacket>, FrameReceiver)> {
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

        let decoder = thread::Builder::new()
            .name("decode".into())
            .spawn(move || {
                if let Err(e) = decode(packet_rx, frames, frame_policy, ready_tx) {
                    error!("decode thread failed: {e}");
                }
            })?;

        if ready_rx.recv().is_err() {
            let _ = decoder.join();
            return Err(Error::DecoderSetup);
        }

        Ok((
            ColorPipeline {
                running,
                counters,
                decoder,
            },
            packets,
            FrameReceiver::new(frame_rx),
        ))
    }

    pub(crate) fn stats(&self) -> StreamStats {
        self.counters.snapshot()
    }

    pub(crate) fn stop(self) -> StreamStats {
        self.running.store(false, Ordering::Relaxed);
        if self.decoder.join().is_err() {
            error!("decode thread panicked");
        }
        self.counters.snapshot()
    }
}
