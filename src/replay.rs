use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::SyncSender;
use std::thread::{self, JoinHandle, sleep};
use std::time::{Duration, Instant};
use std::{fs, io};

use log::{debug, error, info};

use crate::drop_counters::DropStats;
use crate::host_memory::HostPool;
use crate::rgb::{ColorPipeline, JpegPacket};
use crate::{DropCounters, DropPolicy, Error, FrameReceiver, error};

/// Plays back recorded color packets as if they came from a [`Kinect`](crate::Kinect).
///
/// Reads `packet_<sequence>.jpeg` files from `output/complete_packets/` in
/// sequence order and sends them through the same decoder as the live camera,
/// at 30 fps.
#[derive(Debug)]
pub struct Replay {
    running: Arc<AtomicBool>,
    pool: Option<HostPool>,
    color_pipeline: Option<ColorPipeline>,
    stream_handle: Option<JoinHandle<()>>,
    stats: Arc<DropCounters>,
}

impl Default for Replay {
    fn default() -> Self {
        Self::new()
    }
}

impl Replay {
    // TODO: replay doesn't drop by design, so refactor the Arc out of
    // the decode fns or make it a more generic counter of failures.
    const DROP_POLICY: DropPolicy = DropPolicy::Block;

    /// Creates a stopped replay. Nothing is read until [`start`](Self::start).
    pub fn new() -> Self {
        Replay {
            running: Arc::new(AtomicBool::new(false)),
            pool: None,
            color_pipeline: None,
            stream_handle: None,
            stats: Arc::new(DropCounters::default()),
        }
    }

    /// Starts the replay and returns the receiver for its frames.
    ///
    /// The receiver returns [`RecvError::Disconnected`](crate::RecvError::Disconnected)
    /// after the last recorded frame. Fails with [`Error::AlreadyStreaming`]
    /// if already started, or with an IO error if the recording directory
    /// can't be read.
    pub fn start(&mut self) -> error::Result<FrameReceiver> {
        if self.running.load(Ordering::Relaxed) {
            return Err(Error::AlreadyStreaming);
        }
        self.stats.reset();

        self.running.store(true, Ordering::Relaxed);

        let pool = match &self.pool {
            Some(pool) => pool.clone(),
            None => self.pool.insert(HostPool::new()?).clone(),
        };

        let (color_pipeline, packet_tx, frames) =
            ColorPipeline::start(Self::DROP_POLICY, self.stats.clone(), self.running.clone())?;

        self.color_pipeline = Some(color_pipeline);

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

        self.stream_handle = Some(thread::Builder::new().name("replay".into()).spawn({
            let running = self.running.clone();
            move || {
                if let Err(e) = Replay::run(pool, paths, packet_tx, running) {
                    error!("replay thread failed: {e}");
                }
            }
        })?);

        Ok(frames)
    }

    fn run(
        pool: HostPool,
        paths: Vec<(u32, PathBuf)>,
        packets: SyncSender<JpegPacket>,
        running: Arc<AtomicBool>,
    ) -> error::Result<()> {
        let target_fps = 30;
        let period = Duration::from_secs(1) / target_fps;
        let mut next = Instant::now();
        info!("replaying at {target_fps} fps");

        for (sequence, path) in paths {
            if !running.load(Ordering::Relaxed) {
                break;
            }
            let jpeg_data = fs::read(path)?;
            let Some(packet) = JpegPacket::from_jpeg(&pool, sequence, &jpeg_data) else {
                break;
            };

            // not dropping packets for replays
            if packets.send(packet).is_err() {
                info!("receiver disconnected, stopping");
                break;
            }

            next += period;
            if let Some(sleep_time) = next.checked_duration_since(Instant::now()) {
                debug!("sleeping for {sleep_time:?} to maintain {target_fps} fps");
                sleep(sleep_time)
            }
        }
        Ok(())
    }

    /// Stops the replay and waits for its threads to finish. Does nothing if
    /// not started. Also called on drop.
    pub fn stop(&mut self) -> error::Result<()> {
        self.running.store(false, Ordering::Relaxed);
        if let Some(stream) = self.stream_handle.take()
            && stream.join().is_err()
        {
            error!("stream thread panicked")
        }
        if let Some(color_pipeline) = self.color_pipeline.take() {
            color_pipeline.stop();
        }
        Ok(())
    }

    /// Drop counts for the current replay, or the last one if stopped.
    /// Always zero, because a replay blocks instead of dropping.
    pub fn stats(&self) -> DropStats {
        self.stats.snapshot()
    }
}

impl Drop for Replay {
    fn drop(&mut self) {
        debug!("dropping Replay");
        if let Err(e) = self.stop() {
            error!("stopping replay failed: {e}");
        }
    }
}
