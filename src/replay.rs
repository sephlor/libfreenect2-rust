use std::path::{Path, PathBuf};
use std::thread::{self, JoinHandle, sleep};
use std::time::{Duration, Instant};
use std::{fs, io};

use log::{debug, error, info, warn};

use crate::host_memory::HostPool;
use crate::rgb::{ColorPipeline, JpegPacket, Sink};
use crate::{DropPolicy, DropStats, Error, FrameReceiver, error};

/// Plays back recorded color packets as if they came from a [`Kinect`](crate::Kinect).
///
/// Reads `packet_<sequence>.jpeg` files from `output/complete_packets/` in
/// sequence order and sends them through the same decoder as the live camera,
/// at 30 fps.
#[derive(Debug)]
pub struct Replay {
    pool: Option<HostPool>,
    color_pipeline: Option<ColorPipeline>,
    color_source: Option<JoinHandle<()>>,
    last_stats: DropStats,
}

impl Default for Replay {
    fn default() -> Self {
        Self::new()
    }
}

impl Replay {
    const DROP_POLICY: DropPolicy = DropPolicy::Block;
    const DIR: &str = "output/complete_packets/";

    /// Creates a stopped replay. Nothing is read until [`start`](Self::start).
    pub fn new() -> Self {
        Replay {
            pool: None,
            color_pipeline: None,
            color_source: None,
            last_stats: DropStats::default(),
        }
    }

    /// Starts the replay and returns the receiver for its frames.
    ///
    /// The receiver returns [`RecvError::Disconnected`](crate::RecvError::Disconnected)
    /// after the last recorded frame. Fails with [`Error::AlreadyStreaming`]
    /// if already started, or with an IO error if the recording directory
    /// can't be read.
    pub fn start(&mut self) -> error::Result<FrameReceiver> {
        if self.color_pipeline.is_some() {
            return Err(Error::AlreadyStreaming);
        }

        let pool = match &self.pool {
            Some(pool) => pool.clone(),
            None => self.pool.insert(HostPool::new()?).clone(),
        };

        let paths = scan(Path::new(Self::DIR))?;
        if paths.is_empty() {
            warn!("no packet_<sequence>.jpeg files in {}", Self::DIR);
        }
        let (color_pipeline, packets, frames) = ColorPipeline::start(Self::DROP_POLICY)?;

        let source = spawn(paths, pool, packets)?;

        self.color_source = Some(source);

        self.color_pipeline = Some(color_pipeline);

        Ok(frames)
    }

    /// Stops the replay and waits for its threads to finish. Does nothing if
    /// not started. Also called on drop.
    pub fn stop(&mut self) -> error::Result<()> {
        let Some(color_pipeline) = self.color_pipeline.take() else {
            debug!("not replaying, nothing to stop");
            return Ok(());
        };
        self.last_stats = color_pipeline.stop();
        if let Some(source) = self.color_source.take()
            && source.join().is_err()
        {
            error!("replay thread panicked")
        }
        info!("replay stopped");

        Ok(())
    }

    /// Drop counts for the current replay, or the last one if stopped.
    /// Always zero, because a replay blocks instead of dropping.
    pub fn stats(&self) -> DropStats {
        self.color_pipeline
            .as_ref()
            .map_or(self.last_stats, ColorPipeline::stats)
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

/// Lists the `packet_<sequence>.jpeg` files in `dir`, sorted by sequence.
/// Other files are skipped.
fn scan(dir: &Path) -> error::Result<Vec<(u32, PathBuf)>> {
    let entries = fs::read_dir(dir)?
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
    Ok(paths)
}

/// Spawns the replay thread, which sends `paths` into `packets` at 30 fps.
///
/// The thread runs until the last file or until the pipeline that owns
/// `packets` stops, so stop the pipeline before joining the returned handle
/// or the join can block.
fn spawn(
    paths: Vec<(u32, PathBuf)>,
    pool: HostPool,
    packets: Sink<JpegPacket>,
) -> error::Result<JoinHandle<()>> {
    let handle = thread::Builder::new()
        .name("replay".into())
        .spawn(move || {
            if let Err(e) = run(paths, pool, packets) {
                error!("replay thread failed: {e}");
            }
        })?;
    Ok(handle)
}

fn run(paths: Vec<(u32, PathBuf)>, pool: HostPool, packets: Sink<JpegPacket>) -> error::Result<()> {
    let target_fps = 30;
    let period = Duration::from_secs(1) / target_fps;
    let mut next = Instant::now();
    info!("replaying {} packets at {target_fps} fps", paths.len());

    for (sequence, path) in paths {
        if !packets.is_running() {
            break;
        }
        let jpeg_data = fs::read(path)?;
        let Some(packet) = JpegPacket::from_jpeg(&pool, sequence, &jpeg_data) else {
            break;
        };

        // not dropping packets for replays
        if packets.push(packet).is_err() {
            debug!("pipeline stopped, stopping replay thread");
            break;
        }

        next += period;
        if let Some(sleep_time) = next.checked_duration_since(Instant::now()) {
            debug!("sleeping for {sleep_time:?} to maintain {target_fps} fps");
            sleep(sleep_time)
        }
    }
    debug!("replay thread done");
    Ok(())
}
