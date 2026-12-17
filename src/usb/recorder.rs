use std::fs::{self, File};
use std::io::{self, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::mpsc::{self, SyncSender};
use std::thread::{self, JoinHandle};
use std::time::Instant;

use log::{error, info, warn};

use crate::depth::DepthPacket;
use crate::pipeline::{Next, PacketSource, Policy};
use crate::rgb::JpegPacket;

/// The index of a recording: one line per saved packet, in the order they
/// were saved.
pub(crate) const INDEX: &str = "index.csv";
/// The index's first line.
pub(crate) const INDEX_HEADER: &str = "stream,sequence,timestamp,micros";
/// The raw responses the device sent when it was opened, saved so a replay
/// can rebuild the depth tables and registration.
pub(crate) const IR_PARAMS: &str = "ir_params.bin";
pub(crate) const P0_TABLES: &str = "p0_tables.bin";
pub(crate) const COLOR_PARAMS: &str = "color_params.bin";

/// The raw responses of the calibration commands, each `None` if it couldn't
/// be read.
#[derive(Debug, Clone, Default)]
pub(crate) struct CalibrationResponses {
    pub(crate) ir_params: Option<Vec<u8>>,
    pub(crate) p0_tables: Option<Vec<u8>>,
    pub(crate) color_params: Option<Vec<u8>>,
}

/// A packet a [`Recorder`] can save.
pub(crate) trait Recordable {
    /// The stream's name in the index.
    const STREAM: &'static str;

    /// The packet's file name in the recording.
    fn file_name(&self) -> String;
    fn sequence(&self) -> u32;
    fn timestamp(&self) -> u32;
    fn completed_at(&self) -> Instant;
    /// What's saved: the packet as it came from the device.
    fn bytes(&self) -> &[u8];
}

impl Recordable for JpegPacket {
    const STREAM: &'static str = "color";

    fn file_name(&self) -> String {
        format!("packet_{}.jpeg", self.sequence())
    }
    fn sequence(&self) -> u32 {
        self.sequence()
    }
    fn timestamp(&self) -> u32 {
        self.timestamp()
    }
    fn completed_at(&self) -> Instant {
        self.completed_at()
    }
    fn bytes(&self) -> &[u8] {
        self.jpeg_data()
    }
}

/// All 10 subpackets, still encoded: about 3 MB, so recording depth writes
/// about 90 MB/s.
impl Recordable for DepthPacket {
    const STREAM: &'static str = "depth";

    fn file_name(&self) -> String {
        format!("depth_{}.bin", self.sequence())
    }
    fn sequence(&self) -> u32 {
        self.sequence()
    }
    fn timestamp(&self) -> u32 {
        self.timestamp()
    }
    fn completed_at(&self) -> Instant {
        self.completed_at()
    }
    fn bytes(&self) -> &[u8] {
        self.data()
    }
}

/// One packet to save.
struct Record {
    stream: &'static str,
    file: String,
    sequence: u32,
    timestamp: u32,
    micros: u128,
    bytes: Vec<u8>,
}

/// Writes packets to disk in the format
/// [`Kinect::replay`](crate::Kinect::replay) reads: color packets as
/// `packet_<sequence>.jpeg` and depth packets as `depth_<sequence>.bin` (all
/// 10 subpackets, still encoded), plus [`INDEX`], which lists each packet
/// with its device timestamp and when it arrived, in microseconds since the
/// recording started. The calibration responses are saved when it starts.
///
/// Writes happen on a separate thread so the sources never wait on disk.
/// The color and depth sources share it through an `Arc`, and dropping the
/// last one writes whatever is queued and joins the thread.
pub(crate) struct Recorder {
    tx: Option<SyncSender<Record>>,
    handle: Option<JoinHandle<()>>,
    start: Instant,
}

impl Recorder {
    /// Packets that can wait for the disk before new ones are dropped: about
    /// a quarter second of both streams.
    const QUEUE: usize = 16;

    /// Creates `dir`, saves the calibration responses and starts the writer
    /// thread. Fails if `dir` already has files, so recordings never mix.
    pub(crate) fn start(dir: PathBuf, calibration: &CalibrationResponses) -> io::Result<Self> {
        fs::create_dir_all(&dir)?;
        if fs::read_dir(&dir)?.next().is_some() {
            return Err(io::Error::new(
                io::ErrorKind::AlreadyExists,
                format!("recording directory {} is not empty", dir.display()),
            ));
        }
        info!("recording packets to {}", dir.display());

        for (name, bytes) in [
            (IR_PARAMS, &calibration.ir_params),
            (P0_TABLES, &calibration.p0_tables),
            (COLOR_PARAMS, &calibration.color_params),
        ] {
            if let Some(bytes) = bytes {
                fs::write(dir.join(name), bytes)?;
            }
        }
        let mut index = BufWriter::new(File::create(dir.join(INDEX))?);
        writeln!(index, "{INDEX_HEADER}")?;

        let (tx, rx) = mpsc::sync_channel::<Record>(Self::QUEUE);
        let handle = thread::Builder::new()
            .name("recorder".into())
            .spawn(move || {
                for record in rx {
                    write(&dir, &mut index, record);
                }
                if let Err(e) = index.flush() {
                    warn!("failed to write {INDEX}: {e}");
                }
            })?;

        Ok(Self {
            tx: Some(tx),
            handle: Some(handle),
            start: Instant::now(),
        })
    }

    /// Copies the packet and queues it for writing. Never blocks: if the
    /// disk is behind, the packet isn't saved and a warning is logged.
    pub(crate) fn save<P: Recordable>(&self, packet: &P) {
        self.queue(Record {
            stream: P::STREAM,
            file: packet.file_name(),
            sequence: packet.sequence(),
            timestamp: packet.timestamp(),
            micros: self.micros(packet.completed_at()),
            bytes: packet.bytes().to_vec(),
        });
    }

    fn micros(&self, at: Instant) -> u128 {
        at.saturating_duration_since(self.start).as_micros()
    }

    fn queue(&self, record: Record) {
        let (stream, sequence) = (record.stream, record.sequence);
        if let Some(tx) = &self.tx
            && tx.try_send(record).is_err()
        {
            warn!("recorder busy, {stream} packet {sequence} not saved");
        }
    }
}

/// Writes the packet's file, then its index line, so every packet in the
/// index has a file.
fn write(dir: &Path, index: &mut impl Write, record: Record) {
    let path = dir.join(&record.file);
    if let Err(e) = fs::write(&path, &record.bytes) {
        warn!("failed to write {}: {e}", path.display());
        return;
    }
    let Record {
        stream,
        sequence,
        timestamp,
        micros,
        ..
    } = record;
    if let Err(e) = writeln!(index, "{stream},{sequence},{timestamp},{micros}") {
        warn!("failed to write {INDEX}: {e}");
    }
}

impl Drop for Recorder {
    fn drop(&mut self) {
        // closing the channel lets the thread write what's queued, then exit
        drop(self.tx.take());
        if let Some(handle) = self.handle.take()
            && handle.join().is_err()
        {
            error!("recorder thread panicked");
        }
    }
}

/// Passes packets through from another source, saving each one with a
/// [`Recorder`] it may share with the other stream's source.
pub(crate) struct RecordingSource<S> {
    inner: S,
    recorder: Arc<Recorder>,
}

impl<S> RecordingSource<S>
where
    S: PacketSource,
    S::Packet: Recordable,
{
    pub(crate) fn new(inner: S, recorder: Arc<Recorder>) -> Self {
        Self { inner, recorder }
    }
}

impl<S> PacketSource for RecordingSource<S>
where
    S: PacketSource,
    S::Packet: Recordable,
{
    type Packet = S::Packet;

    fn next_packet(&mut self) -> Next<S::Packet> {
        let next = self.inner.next_packet();
        if let Next::Packet(packet) = &next {
            self.recorder.save(packet);
        }
        next
    }

    fn policy(&self) -> Policy {
        self.inner.policy()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A fresh, empty directory under the system temp directory.
    fn temp_dir(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("recorder-{name}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        dir
    }

    #[test]
    fn saves_calibration_and_index_header() {
        let dir = temp_dir("calibration");
        let calibration = CalibrationResponses {
            ir_params: Some(vec![1, 2, 3]),
            p0_tables: None,
            color_params: Some(vec![4]),
        };
        drop(Recorder::start(dir.clone(), &calibration).unwrap());
        assert_eq!(fs::read(dir.join(IR_PARAMS)).unwrap(), [1, 2, 3]);
        assert!(
            !dir.join(P0_TABLES).exists(),
            "unread responses aren't saved"
        );
        assert_eq!(fs::read(dir.join(COLOR_PARAMS)).unwrap(), [4]);
        let index = fs::read_to_string(dir.join(INDEX)).unwrap();
        assert_eq!(index, format!("{INDEX_HEADER}\n"));

        // a second recording into the same directory is refused
        assert!(Recorder::start(dir.clone(), &calibration).is_err());
        fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn index_lists_a_packet_after_its_file() {
        let dir = temp_dir("index");
        fs::create_dir_all(&dir).unwrap();
        let mut index = Vec::new();
        let record = Record {
            stream: "depth",
            file: "depth_7.bin".into(),
            sequence: 7,
            timestamp: 1234,
            micros: 5678,
            bytes: vec![9; 4],
        };
        write(&dir, &mut index, record);
        assert_eq!(fs::read(dir.join("depth_7.bin")).unwrap(), [9; 4]);
        assert_eq!(String::from_utf8(index).unwrap(), "depth,7,1234,5678\n");
        fs::remove_dir_all(dir).unwrap();
    }
}
