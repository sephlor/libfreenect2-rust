use std::sync::Arc;
use std::sync::atomic::AtomicBool;
use std::sync::mpsc::{self, SyncSender};
use std::thread::{self, JoinHandle};

use log::error;

use crate::rgb::{JpegPacket, decode};
use crate::{DropCounters, DropPolicy, DropStats, Error, FrameReceiver, error};

#[derive(Debug)]
pub(crate) struct ColorPipeline {
    running: Arc<AtomicBool>,
    counters: Arc<DropCounters>,
    decoder: JoinHandle<()>,
}

impl ColorPipeline {
    pub(crate) fn start(
        policy: DropPolicy,
    ) -> error::Result<(Self, SyncSender<JpegPacket>, FrameReceiver)> {
        let running = Arc::new(AtomicBool::new(true));
        let counters = Arc::new(DropCounters::default());

        let (packet_tx, packet_rx) = mpsc::sync_channel::<JpegPacket>(1);
        let (frame_tx, frame_rx) = mpsc::sync_channel(1);
        let (ready_tx, ready_rx) = mpsc::sync_channel(1);

        #[cfg(feature = "cuda")]
        let decode = decode::run_gpu;
        #[cfg(not(feature = "cuda"))]
        let decode = decode::run_cpu;

        let decoder = thread::Builder::new().name("decode".into()).spawn({
            let running = running.clone();
            let counters = counters.clone();
            move || {
                if let Err(e) = decode(packet_rx, frame_tx, ready_tx, policy, counters, running) {
                    error!("decode thread failed: {e}");
                }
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
            packet_tx,
            FrameReceiver::new(frame_rx),
        ))
    }

    pub(crate) fn running(&self) -> Arc<AtomicBool> {
        self.running.clone()
    }

    pub(crate) fn counters(&self) -> Arc<DropCounters> {
        self.counters.clone()
    }

    pub(crate) fn stats(&self) -> DropStats {
        self.counters.snapshot()
    }

    pub(crate) fn stop(self) -> DropStats {
        self.running
            .store(false, std::sync::atomic::Ordering::Relaxed);
        if self.decoder.join().is_err() {
            error!("decode thread panicked");
        }
        self.counters.snapshot()
    }
}
