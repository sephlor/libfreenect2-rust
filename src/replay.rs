use std::path::{Path, PathBuf};
use std::thread::sleep;
use std::time::{Duration, Instant};
use std::vec::IntoIter;
use std::{fs, io};

use log::{debug, error, info, warn};

use crate::host_memory::HostPool;
use crate::pipeline::{Next, PacketSource, Policy};
use crate::rgb::JpegPacket;
use crate::{Error, error};

/// How fast a replay from [`Kinect::replay`](crate::Kinect::replay) sends
/// packets, and what it does when a later stage is still busy.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum ReplayMode {
    /// Sends at 30 fps and, like a device, keeps only the newest packet and
    /// frame when a later stage is busy.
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

/// Reads recorded packets in sequence order, paced as its [`ReplayMode`]
/// says.
pub(crate) struct ReplaySource {
    paths: IntoIter<(u32, PathBuf)>,
    pool: HostPool,
    mode: ReplayMode,
    /// When the next packet is due. `None` until the first one.
    next_due: Option<Instant>,
}

impl ReplaySource {
    /// Lists the packets in `dir`. Fails if `dir` can't be read.
    pub(crate) fn new(dir: &Path, mode: ReplayMode, pool: HostPool) -> error::Result<Self> {
        let paths = scan(dir)?;
        if paths.is_empty() {
            warn!("no packet_<sequence>.jpeg files in {}", dir.display());
        }
        info!("replaying {} packets in {mode:?} mode", paths.len());
        Ok(Self {
            paths: paths.into_iter(),
            pool,
            mode,
            next_due: None,
        })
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
    type Packet = JpegPacket;

    fn next_packet(&mut self) -> Next<JpegPacket> {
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
