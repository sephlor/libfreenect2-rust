use std::path::{Path, PathBuf};
use std::thread::sleep;
use std::time::{Duration, Instant};
use std::vec::IntoIter;
use std::{fs, io};

use log::{debug, error, info, warn};

use crate::host_memory::HostPool;
use crate::rgb::{ColorPipeline, JpegPacket, Next, PacketSource, Policy};
use crate::{Error, FrameReceiver, StreamStats, error};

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
    fn policy(self) -> Policy {
        match self {
            ReplayMode::Live => Policy::Latest,
            ReplayMode::Benchmark => Policy::Block,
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
        let source = ReplaySource::new(paths, pool, self.mode);
        let (color_pipeline, frames) = ColorPipeline::start(source)?;
        self.color_pipeline = Some(color_pipeline);

        Ok(frames)
    }

    /// Stops the replay and waits for its threads to finish. Does nothing if
    /// not started. Also called on drop.
    ///
    /// Returns the error that ended the replay early, such as a packet file
    /// that couldn't be read.
    pub fn stop(&mut self) -> error::Result<()> {
        let Some(color_pipeline) = self.color_pipeline.take() else {
            debug!("not replaying, nothing to stop");
            return Ok(());
        };
        let (stats, result) = color_pipeline.stop();
        self.last_stats = stats;
        info!("replay stopped");
        result
    }

    /// Drop counts for the current replay, or the last one if stopped.
    /// Always zero in [`ReplayMode::Benchmark`].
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

/// Reads the recorded packets in sequence order, paced as its
/// [`ReplayMode`] says.
struct ReplaySource {
    paths: IntoIter<(u32, PathBuf)>,
    pool: HostPool,
    mode: ReplayMode,
    /// When the next packet is due. `None` until the first one.
    next_due: Option<Instant>,
}

impl ReplaySource {
    fn new(paths: Vec<(u32, PathBuf)>, pool: HostPool, mode: ReplayMode) -> Self {
        info!("replaying {} packets in {mode:?} mode", paths.len());
        Self {
            paths: paths.into_iter(),
            pool,
            mode,
            next_due: None,
        }
    }

    /// Sleeps until the next packet is due, if the mode is paced.
    fn pace(&mut self) {
        let Some(fps) = self.mode.fps() else {
            return;
        };
        let now = Instant::now();
        let due = *self.next_due.get_or_insert(now);
        if let Some(sleep_time) = due.checked_duration_since(now) {
            debug!("sleeping for {sleep_time:?} to keep pace");
            sleep(sleep_time);
        }
        self.next_due = Some(due + Duration::from_secs(1) / fps);
    }
}

impl PacketSource for ReplaySource {
    fn next_packet(&mut self) -> Next {
        let Some((sequence, path)) = self.paths.next() else {
            debug!("replayed the last packet");
            return Next::Done(None);
        };
        // before reading, since the packet is stamped complete when it's made
        self.pace();
        let packet = fs::read(&path)
            .map_err(Error::from)
            .and_then(|data| JpegPacket::from_jpeg(&self.pool, sequence, &data));
        match packet {
            Ok(packet) => Next::Packet(packet),
            Err(e) => {
                error!("failed to replay {}: {e}", path.display());
                Next::Done(Some(e))
            }
        }
    }

    fn policy(&self) -> Policy {
        self.mode.policy()
    }
}
