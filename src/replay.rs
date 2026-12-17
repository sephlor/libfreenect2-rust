use std::collections::HashMap;
use std::iter::Peekable;
use std::path::{Path, PathBuf};
use std::sync::{Arc, OnceLock};
use std::thread::sleep;
use std::time::{Duration, Instant};
use std::vec::IntoIter;
use std::{fs, io};

use log::{debug, error, info, warn};

use crate::depth::DepthPacket;
use crate::host_memory::HostPool;
use crate::pipeline::{Next, PacketSource, Policy};
use crate::rgb::JpegPacket;
use crate::usb::recorder::{
    COLOR_PARAMS, CalibrationResponses, INDEX, INDEX_HEADER, IR_PARAMS, P0_TABLES,
};
use crate::{Error, error};

/// How fast a replay from [`Kinect::replay`](crate::Kinect::replay) sends
/// packets, and what it does when a later stage is still busy.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum ReplayMode {
    /// Sends each packet when it arrived in the recording (at 30 fps for
    /// recordings without an index), so color and depth stay as far apart
    /// as they were. Like a device, keeps only the newest packet and frame
    /// when a later stage is busy.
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
}

/// The pace of a recording without an index.
const FRAME_PERIOD: Duration = Duration::from_nanos(1_000_000_000 / 30);

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
enum Stream {
    Color,
    Depth,
}

/// One recorded packet.
#[derive(Debug, PartialEq)]
pub(crate) struct Entry {
    stream: Stream,
    sequence: u32,
    /// Device timestamp, 0 when the recording has no index.
    timestamp: u32,
    /// When it arrived, since the recording started.
    at: Duration,
    path: PathBuf,
}

/// A recording's packets, each stream in the order they arrived.
#[derive(Debug)]
pub(crate) struct Recording {
    pub(crate) color: Vec<Entry>,
    pub(crate) depth: Vec<Entry>,
}

impl Recording {
    /// Lists the recorded packets in `dir`. Other files are skipped.
    ///
    /// With `index.csv`, packets get their timestamp and arrival time from
    /// it, and files it doesn't list are skipped. Without it (a recording
    /// made before there was one), each stream's packets are 1/30 s apart
    /// in sequence order.
    pub(crate) fn scan(dir: &Path) -> error::Result<Self> {
        let mut files: Vec<(Stream, u32, PathBuf)> = Vec::new();
        for entry in fs::read_dir(dir)? {
            let path = entry?.path();
            if let Some((stream, sequence)) = packet_file(&path) {
                files.push((stream, sequence, path));
            }
        }
        // works without zero padding in the file name
        files.sort_by_key(|&(stream, sequence, _)| (stream == Stream::Depth, sequence));

        let index = match fs::read_to_string(dir.join(INDEX)) {
            Ok(text) => Some(parse_index(&text)),
            Err(e) if e.kind() == io::ErrorKind::NotFound => None,
            Err(e) => return Err(e.into()),
        };

        let mut recording = Recording {
            color: Vec::new(),
            depth: Vec::new(),
        };
        let mut unlisted = 0;
        for (stream, sequence, path) in files {
            let entries = match stream {
                Stream::Color => &mut recording.color,
                Stream::Depth => &mut recording.depth,
            };
            let (timestamp, at) = match &index {
                Some(index) => match index.get(&(stream, sequence)) {
                    Some(&times) => times,
                    None => {
                        unlisted += 1;
                        continue;
                    }
                },
                None => (0, FRAME_PERIOD * entries.len() as u32),
            };
            entries.push(Entry {
                stream,
                sequence,
                timestamp,
                at,
                path,
            });
        }
        if unlisted > 0 {
            warn!("skipping {unlisted} packets {INDEX} doesn't list");
        }
        // stable, so sequence order breaks ties
        recording.color.sort_by_key(|e| e.at);
        recording.depth.sort_by_key(|e| e.at);
        Ok(recording)
    }
}

/// The stream and sequence of a `packet_<sequence>.jpeg` or
/// `depth_<sequence>.bin` file.
fn packet_file(path: &Path) -> Option<(Stream, u32)> {
    let stem = path.file_stem()?.to_str()?;
    let (stream, sequence) = match path.extension()?.to_str()? {
        "jpeg" => (Stream::Color, stem.strip_prefix("packet_")?),
        "bin" => (Stream::Depth, stem.strip_prefix("depth_")?),
        _ => return None,
    };
    Some((stream, sequence.parse().ok()?))
}

/// Whether `dir` has any depth packets, without reading the index.
pub(crate) fn has_depth_packets(dir: &Path) -> bool {
    fs::read_dir(dir).is_ok_and(|entries| {
        entries.filter_map(Result::ok).any(|entry| {
            packet_file(&entry.path()).is_some_and(|(stream, _)| stream == Stream::Depth)
        })
    })
}

/// The timestamp and arrival time of each packet in `index.csv`. Lines that
/// don't parse are skipped.
fn parse_index(text: &str) -> HashMap<(Stream, u32), (u32, Duration)> {
    let mut index = HashMap::new();
    for line in text.lines() {
        if line == INDEX_HEADER {
            continue;
        }
        let fields: Vec<&str> = line.split(',').collect();
        let [stream, sequence, timestamp, micros] = fields[..] else {
            warn!("skipping {INDEX} line {line:?}");
            continue;
        };
        let stream = match stream {
            "color" => Stream::Color,
            "depth" => Stream::Depth,
            _ => continue,
        };
        let (Ok(sequence), Ok(timestamp), Ok(micros)) =
            (sequence.parse(), timestamp.parse(), micros.parse())
        else {
            warn!("skipping {INDEX} line {line:?}");
            continue;
        };
        index.insert(
            (stream, sequence),
            (timestamp, Duration::from_micros(micros)),
        );
    }
    index
}

/// The raw calibration responses saved with the recording in `dir`, each
/// `None` if it isn't there.
pub(crate) fn read_calibration(dir: &Path) -> CalibrationResponses {
    let read = |name: &str| fs::read(dir.join(name)).ok();
    CalibrationResponses {
        ir_params: read(IR_PARAMS),
        p0_tables: read(P0_TABLES),
        color_params: read(COLOR_PARAMS),
    }
}

/// Makes a packet from a recorded file's bytes. `Ok(None)` skips the file.
type Load<P> = Box<dyn FnMut(&Entry, Vec<u8>) -> error::Result<Option<P>> + Send>;

/// Reads one stream's recorded packets in the order they arrived, paced as
/// its [`ReplayMode`] says.
pub(crate) struct ReplaySource<P> {
    entries: Peekable<IntoIter<Entry>>,
    mode: ReplayMode,
    /// When the replay started, shared with the other stream's source and
    /// set by whichever sends first, so the streams keep their recorded
    /// distance apart.
    start: Arc<OnceLock<Instant>>,
    load: Load<P>,
}

impl ReplaySource<JpegPacket> {
    /// Replays recorded color packets, copied into buffers from `pool`.
    pub(crate) fn color(
        entries: Vec<Entry>,
        mode: ReplayMode,
        start: Arc<OnceLock<Instant>>,
        pool: HostPool,
    ) -> Self {
        let load = move |entry: &Entry, data: Vec<u8>| {
            JpegPacket::from_jpeg(&pool, entry.sequence, entry.timestamp, &data).map(Some)
        };
        Self::new(entries, mode, start, Box::new(load))
    }
}

impl ReplaySource<DepthPacket> {
    /// Replays recorded depth packets.
    pub(crate) fn depth(
        entries: Vec<Entry>,
        mode: ReplayMode,
        start: Arc<OnceLock<Instant>>,
    ) -> Self {
        let load = |entry: &Entry, data: Vec<u8>| {
            let packet = DepthPacket::from_recording(entry.sequence, entry.timestamp, data);
            if packet.is_none() {
                warn!(
                    "{} isn't a whole depth packet, skipping",
                    entry.path.display()
                );
            }
            Ok(packet)
        };
        Self::new(entries, mode, start, Box::new(load))
    }
}

impl<P> ReplaySource<P> {
    /// The longest [`next_packet`](PacketSource::next_packet) sleeps before
    /// returning [`Next::Nothing`], so the pipeline can notice it's being
    /// stopped during a long gap in the recording.
    const POLL: Duration = Duration::from_millis(100);

    fn new(
        entries: Vec<Entry>,
        mode: ReplayMode,
        start: Arc<OnceLock<Instant>>,
        load: Load<P>,
    ) -> Self {
        Self {
            entries: entries.into_iter().peekable(),
            mode,
            start,
            load,
        }
    }

    /// How long until a packet that arrived `at` into the recording is due,
    /// or `None` if it's due now or the mode is unpaced.
    fn wait(&self, at: Duration) -> Option<Duration> {
        if self.mode != ReplayMode::Live {
            return None;
        }
        let start = *self.start.get_or_init(Instant::now);
        (start + at).checked_duration_since(Instant::now())
    }
}

impl<P: Send + 'static> PacketSource for ReplaySource<P> {
    type Packet = P;

    fn next_packet(&mut self) -> Next<P> {
        let Some(at) = self.entries.peek().map(|entry| entry.at) else {
            debug!("replayed the last packet");
            return Next::Done(None);
        };
        // before reading, since the packet is stamped complete when it's made
        if let Some(wait) = self.wait(at) {
            if wait > Self::POLL {
                sleep(Self::POLL);
                return Next::Nothing;
            }
            debug!("sleeping for {wait:?} to keep pace");
            sleep(wait);
        }

        let entry = self.entries.next().expect("peeked");
        let packet = fs::read(&entry.path)
            .map_err(Error::from)
            .and_then(|data| (self.load)(&entry, data));
        match packet {
            Ok(Some(packet)) => Next::Packet(packet),
            Ok(None) => Next::Nothing,
            Err(e) => {
                error!("failed to replay {}: {e}", entry.path.display());
                Next::Done(Some(e))
            }
        }
    }

    fn policy(&self) -> Policy {
        self.mode.policy()
    }
}

/// Logs what a replay is about to send.
pub(crate) fn log_start(recording: &Recording, color: bool, depth: bool, mode: ReplayMode) {
    for (asked, stream, entries) in [
        (color, "color", &recording.color),
        (depth, "depth", &recording.depth),
    ] {
        if asked {
            if entries.is_empty() {
                warn!("no {stream} packets to replay");
            }
            info!(
                "replaying {} {stream} packets in {mode:?} mode",
                entries.len()
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::depth::PACKET_SIZE;

    /// A fresh directory under the system temp directory with these files
    /// in it, each holding `contents`.
    fn recording(name: &str, files: &[&str], contents: &[u8]) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("replay-{name}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        for file in files {
            fs::write(dir.join(file), contents).unwrap();
        }
        dir
    }

    fn order(entries: &[Entry]) -> Vec<(u32, Duration)> {
        entries.iter().map(|e| (e.sequence, e.at)).collect()
    }

    #[test]
    fn without_an_index_color_plays_at_30_fps() {
        let dir = recording(
            "no-index",
            &["packet_10.jpeg", "packet_9.jpeg", "notes.txt"],
            &[],
        );
        let recording = Recording::scan(&dir).unwrap();
        assert_eq!(
            order(&recording.color),
            [(9, Duration::ZERO), (10, FRAME_PERIOD)]
        );
        assert!(recording.depth.is_empty());
        assert!(!has_depth_packets(&dir));
        fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn index_orders_each_stream_by_arrival() {
        let dir = recording(
            "index",
            &[
                "packet_1.jpeg",
                "packet_2.jpeg",
                "depth_7.bin",
                "depth_8.bin",
            ],
            &[],
        );
        let index = format!(
            "{INDEX_HEADER}\ncolor,2,366,33000\ndepth,7,90,20000\ncolor,1,100,0\n\
            garbage\ncolor,3,632,66000\n"
        );
        fs::write(dir.join(INDEX), index).unwrap();
        let recording = Recording::scan(&dir).unwrap();
        let ms = Duration::from_millis;
        assert_eq!(order(&recording.color), [(1, ms(0)), (2, ms(33))]);
        assert_eq!(
            order(&recording.depth),
            [(7, ms(20))],
            "depth_8 isn't in the index, and color 3 has no file"
        );
        assert_eq!(recording.depth[0].timestamp, 90);
        assert!(has_depth_packets(&dir));
        fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn live_waits_for_arrival_time_in_short_steps() {
        let dir = recording("pace", &["depth_1.bin"], &vec![0; PACKET_SIZE]);
        let entries = vec![Entry {
            stream: Stream::Depth,
            sequence: 1,
            timestamp: 5,
            at: Duration::from_millis(250),
            path: dir.join("depth_1.bin"),
        }];
        let start = Arc::new(OnceLock::new());
        let mut source = ReplaySource::depth(entries, ReplayMode::Live, start.clone());

        let begin = Instant::now();
        let mut polls = 0;
        let packet = loop {
            match source.next_packet() {
                Next::Packet(packet) => break packet,
                Next::Nothing => polls += 1,
                Next::Done(e) => panic!("ended early: {e:?}"),
            }
        };
        assert!(begin.elapsed() >= Duration::from_millis(250));
        assert!(polls >= 2, "each wait is at most 100 ms");
        assert_eq!((packet.sequence(), packet.timestamp()), (1, 5));
        assert!(
            start.get().is_some(),
            "the first send sets the shared start"
        );
        assert!(matches!(source.next_packet(), Next::Done(None)));
        fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn a_short_depth_file_is_skipped() {
        let dir = recording("short", &["depth_1.bin"], &[0; 10]);
        let entries = vec![Entry {
            stream: Stream::Depth,
            sequence: 1,
            timestamp: 0,
            at: Duration::ZERO,
            path: dir.join("depth_1.bin"),
        }];
        let mut source =
            ReplaySource::depth(entries, ReplayMode::Benchmark, Arc::new(OnceLock::new()));
        assert!(matches!(source.next_packet(), Next::Nothing));
        assert!(matches!(source.next_packet(), Next::Done(None)));
        fs::remove_dir_all(dir).unwrap();
    }
}
