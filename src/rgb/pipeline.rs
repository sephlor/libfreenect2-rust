use std::sync::Arc;
use std::sync::atomic::AtomicBool;
use std::sync::mpsc::{self, SyncSender};
use std::thread::{self, JoinHandle};

use log::error;

use crate::rgb::{JpegPacket, decode};
use crate::{DropCounters, DropPolicy, Error, FrameReceiver, error};

#[derive(Debug)]
pub(crate) struct ColorPipeline {
    decoder: JoinHandle<()>,
}

impl ColorPipeline {
    pub(crate) fn start(
        policy: DropPolicy,
        stats: Arc<DropCounters>,
        running: Arc<AtomicBool>,
    ) -> error::Result<(Self, SyncSender<JpegPacket>, FrameReceiver)> {
        let (packet_tx, packet_rx) = mpsc::sync_channel::<JpegPacket>(1);
        let (frame_tx, frame_rx) = mpsc::sync_channel(1);
        let (ready_tx, ready_rx) = mpsc::sync_channel(1);

        #[cfg(feature = "cuda")]
        let decode = decode::run_gpu;
        #[cfg(not(feature = "cuda"))]
        let decode = decode::run_cpu;

        let decoder = thread::Builder::new().name("decode".into()).spawn({
            let stats = stats.clone();
            move || {
                if let Err(e) = decode(packet_rx, frame_tx, ready_tx, policy, stats, running) {
                    error!("decode thread failed: {e}");
                }
            }
        })?;

        if ready_rx.recv().is_err() {
            let _ = decoder.join();
            return Err(Error::DecoderSetup);
        }

        Ok((
            ColorPipeline { decoder },
            packet_tx,
            FrameReceiver::new(frame_rx),
        ))
    }

    pub(crate) fn stop(self) {
        if self.decoder.join().is_err() {
            error!("decode thread panicked");
        }
    }
}
