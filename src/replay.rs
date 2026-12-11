use std::path::{Path, PathBuf};
use std::thread::{self, JoinHandle, sleep};
use std::time::{Duration, Instant};
use std::{fs, io};

use log::{debug, error, info, warn};

use crate::host_memory::HostPool;
use crate::rgb::{ColorPipeline, JpegPacket, Sink};
use crate::{DropPolicy, Error, FrameReceiver, StreamStats, error};

/// How fast a [`Replay`] sends packets, and what it does when a later stage
/// is still busy.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum ReplayMode {
    /// Sends at 30 fps and drops packets and frames like a live
    /// [`Kinect`](crate::Kinect).
    #[default]
    Live,
    /// Sends as fast as possible and waits instead of dropping, so every
    /// packet is decoded and delivered. Use this to measure throughput and
    /// stage durations.
    Benchmark,
}

impl ReplayMode {
    fn policy(self) -> DropPolicy {
        match self {
            ReplayMode::Live => DropPolicy::Drop,
            ReplayMode::Benchmark => DropPolicy::Block,
        }
    }

    /// `None` means unpaced.
    fn fps(self) -> Option<u32> {
        match self {
            ReplayMode::Live => Some(30),
            ReplayMode::Benchmark => None,
        }
    }
}

/// Plays back recorded color packets as if they came from a [`Kinect`](crate::Kinect).
///
/// Reads `packet_<sequence>.jpeg` files from its directory (set with
/// [`with_dir`](Self::with_dir)) in sequence order and sends them through the
/// same decoder as the live camera, paced and buffered according to its
/// [`ReplayMode`].
#[derive(Debug)]
pub struct Replay {
    dir: PathBuf,
    mode: ReplayMode,
    pool: Option<HostPool>,
    color_pipeline: Option<ColorPipeline>,
    color_source: Option<JoinHandle<()>>,
    last_stats: StreamStats,
}

impl Default for Replay {
    fn default() -> Self {
        Self::new()
    }
}

impl Replay {
    const DEFAULT_DIR: &str = "output/complete_packets/";

    /// Creates a stopped replay of `output/complete_packets/` in
    /// [`ReplayMode::Live`]. Nothing is read until [`start`](Self::start).
    pub fn new() -> Self {
        Replay {
            dir: PathBuf::from(Self::DEFAULT_DIR),
            mode: ReplayMode::default(),
            pool: None,
            color_pipeline: None,
            color_source: None,
            last_stats: StreamStats::default(),
        }
    }

    /// Sets the directory to read packets from, such as a recording made
    /// with `Kinect::record_to`. Takes effect on the next
    /// [`start`](Self::start).
    pub fn with_dir(mut self, dir: impl Into<PathBuf>) -> Self {
        self.dir = dir.into();
        self
    }

    /// Sets the mode. Takes effect on the next [`start`](Self::start).
    pub fn with_mode(mut self, mode: ReplayMode) -> Self {
        self.mode = mode;
        self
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

        let paths = scan(&self.dir)?;
        if paths.is_empty() {
            warn!("no packet_<sequence>.jpeg files in {}", self.dir.display());
        }
        let (color_pipeline, packets, frames) = ColorPipeline::start(self.mode.policy())?;

        let source = spawn(paths, pool, packets, self.mode)?;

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

    /// Packet and frame counts for the current replay, including drops, or
    /// for the last one if stopped. The drop counts are always zero in
    /// [`ReplayMode::Benchmark`].
    pub fn stats(&self) -> StreamStats {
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

/// Spawns the replay thread, which sends `paths` into `packets` as `mode`
/// says.
///
/// The thread runs until the last file or until the pipeline that owns
/// `packets` stops, so stop the pipeline before joining the returned handle
/// or the join can block.
fn spawn(
    paths: Vec<(u32, PathBuf)>,
    pool: HostPool,
    packets: Sink<JpegPacket>,
    mode: ReplayMode,
) -> error::Result<JoinHandle<()>> {
    let handle = thread::Builder::new()
        .name("replay".into())
        .spawn(move || {
            if let Err(e) = run(paths, pool, packets, mode) {
                error!("replay thread failed: {e}");
            }
        })?;
    Ok(handle)
}

fn run(
    paths: Vec<(u32, PathBuf)>,
    pool: HostPool,
    packets: Sink<JpegPacket>,
    mode: ReplayMode,
) -> error::Result<()> {
    let period = mode.fps().map(|fps| Duration::from_secs(1) / fps);
    let mut next = Instant::now();
    info!("replaying {} packets in {mode:?} mode", paths.len());

    for (sequence, path) in paths {
        if !packets.is_running() {
            break;
        }
        let jpeg_data = fs::read(path)?;
        let Some(packet) = JpegPacket::from_jpeg(&pool, sequence, &jpeg_data) else {
            break;
        };

        if packets.send(packet, mode.policy()).is_err() {
            debug!("pipeline stopped, stopping replay thread");
            break;
        }

        if let Some(period) = period {
            next += period;
            if let Some(sleep_time) = next.checked_duration_since(Instant::now()) {
                debug!("sleeping for {sleep_time:?} to keep pace");
                sleep(sleep_time)
            }
        }
    }
    debug!("replay thread done");
    Ok(())
}
