use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, SyncSender, TrySendError};
use std::thread::{self, JoinHandle, sleep};
use std::time::{Duration, Instant};
use std::{fs, io};

use log::{debug, error, info};

#[cfg(feature = "cuda")]
use crate::decode;
use crate::host_memory::HostPool;
use crate::rgb::JpegPacket;
use crate::{Error, FrameReceiver, error};

#[derive(Debug)]
pub struct Replay {
    running: Arc<AtomicBool>,
    pool: Option<HostPool>,
    decode_thread: Option<JoinHandle<()>>,
    stream_handle: Option<JoinHandle<()>>,
}

impl Default for Replay {
    fn default() -> Self {
        Self::new()
    }
}

impl Replay {
    pub fn new() -> Self {
        Replay {
            running: Arc::new(AtomicBool::new(false)),
            pool: None,
            decode_thread: None,
            stream_handle: None,
        }
    }

    pub fn start(&mut self) -> error::Result<FrameReceiver> {
        if self.running.load(Ordering::Relaxed) {
            return Err(Error::AlreadyStreaming);
        }

        let pool = match &self.pool {
            Some(pool) => pool.clone(),
            None => self.pool.insert(HostPool::new()?).clone(),
        };

        // TODO: count drops for packets and frames
        let (packet_tx, packet_rx) = mpsc::sync_channel::<JpegPacket>(1);
        let (frame_tx, frame_rx) = mpsc::sync_channel(1);
        let (ready_tx, ready_rx) = mpsc::sync_channel(1);

        #[cfg(feature = "cuda")]
        let decoder = decode::run_gpu;
        #[cfg(not(feature = "cuda"))]
        let decoder = decode::run_cpu;

        let decode_thread = thread::Builder::new()
            .name("decode".into())
            .spawn(move || {
                if let Err(e) = decoder(packet_rx, frame_tx, ready_tx) {
                    error!("decode thread failed: {e}");
                }
            })?;

        if ready_rx.recv().is_err() {
            let _ = decode_thread.join();
            return Err(Error::DecoderSetup);
        }
        self.decode_thread = Some(decode_thread);

        let entries = fs::read_dir("output/complete_packets/")?
            .map(|res| res.map(|f| f.path()))
            .collect::<Result<Vec<_>, io::Error>>()?;

        let mut paths: Vec<(u32, PathBuf)> = entries
            .into_iter()
            .filter_map(|path| {
                path.file_stem()?
                    .to_str()?
                    .strip_prefix("packet_")?
                    .parse()
                    .ok()
                    .map(|seq| (seq, path))
            })
            .collect();

        // works without zero padding in the file name
        paths.sort_by_key(|(seq, _)| *seq);

        self.running.store(true, Ordering::Relaxed);
        let running = self.running.clone();

        self.stream_handle = Some(thread::Builder::new().name("replay".into()).spawn(
            move || {
                if let Err(e) = Replay::run(pool, paths, packet_tx, running) {
                    error!("replay thread failed: {e}");
                }
            },
        )?);

        Ok(FrameReceiver::new(frame_rx))
    }

    fn run(
        pool: HostPool,
        paths: Vec<(u32, PathBuf)>,
        packets: SyncSender<JpegPacket>,
        running: Arc<AtomicBool>,
    ) -> error::Result<()> {
        let mut num_packets = 0;
        let mut window_start = Instant::now();

        for (sequence, path) in paths {
            if !running.load(Ordering::Relaxed) {
                break;
            }
            let jpeg_data = fs::read(path)?;
            let Some(packet) = JpegPacket::from_jpeg(&pool, sequence, &jpeg_data) else {
                break;
            };

            match packets.try_send(packet) {
                Err(TrySendError::Disconnected(_)) => {
                    error!("receiver disconnected, stopping");
                    break;
                }
                Err(TrySendError::Full(_)) => debug!("receiver full, dropping packet"),
                Ok(()) => {}
            }
            sleep(Duration::from_millis(33));
            num_packets += 1;

            let elapsed = window_start.elapsed();
            if elapsed >= Duration::from_secs(1) {
                let packets_per_s = num_packets as f64 / elapsed.as_secs_f64();
                info!("frame rate: {packets_per_s:.2} fps");
                num_packets = 0;
                window_start = Instant::now();
            };
        }
        Ok(())
    }

    pub fn stop(&mut self) {
        self.running.store(false, Ordering::Relaxed);
        if let Some(stream) = self.stream_handle.take()
            && stream.join().is_err()
        {
            error!("stream thread panicked")
        }
        if let Some(decode_thread) = self.decode_thread.take()
            && decode_thread.join().is_err()
        {
            error!("decode thread panicked");
        }
    }
}

impl Drop for Replay {
    fn drop(&mut self) {
        debug!("dropping Replay");
        self.stop()
    }
}
