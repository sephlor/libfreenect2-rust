use std::path::PathBuf;
use std::sync::mpsc::{self, SyncSender};
use std::thread::{self, JoinHandle};
use std::{fs, io};

use log::{error, info, warn};

use crate::pipeline::{Next, PacketSource, Policy};
use crate::rgb::JpegPacket;

/// Writes color packets to disk as `packet_<sequence>.jpeg`, the format
/// [`Kinect::replay`](crate::Kinect::replay) reads.
///
/// Writes happen on a separate thread so the source never waits on disk.
/// Dropping it writes whatever is queued and joins the thread.
pub(crate) struct Recorder {
    tx: Option<SyncSender<(u32, Vec<u8>)>>,
    handle: Option<JoinHandle<()>>,
}

impl Recorder {
    /// Packets that can wait for the disk before new ones are dropped.
    const QUEUE: usize = 8;

    /// Creates `dir` and starts the writer thread. Fails if `dir` already
    /// has files, so recordings never mix.
    pub(crate) fn start(dir: PathBuf) -> io::Result<Self> {
        fs::create_dir_all(&dir)?;
        if fs::read_dir(&dir)?.next().is_some() {
            return Err(io::Error::new(
                io::ErrorKind::AlreadyExists,
                format!("recording directory {} is not empty", dir.display()),
            ));
        }
        info!("recording packets to {}", dir.display());

        let (tx, rx) = mpsc::sync_channel::<(u32, Vec<u8>)>(Self::QUEUE);
        let handle = thread::Builder::new()
            .name("recorder".into())
            .spawn(move || {
                for (sequence, bytes) in rx {
                    let path = dir.join(format!("packet_{sequence}.jpeg"));
                    if let Err(e) = fs::write(&path, bytes) {
                        warn!("failed to write {}: {e}", path.display());
                    }
                }
            })?;

        Ok(Self {
            tx: Some(tx),
            handle: Some(handle),
        })
    }

    /// Copies the packet and queues it for writing. Never blocks: if the
    /// disk is behind, the packet isn't saved and a warning is logged.
    pub(crate) fn save(&self, packet: &JpegPacket) {
        if let Some(tx) = &self.tx
            && tx
                .try_send((packet.sequence(), packet.jpeg_data().to_vec()))
                .is_err()
        {
            warn!("recorder busy, packet {} not saved", packet.sequence());
        }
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
/// [`Recorder`].
pub(crate) struct RecordingSource<S> {
    inner: S,
    recorder: Recorder,
}

impl<S: PacketSource<Packet = JpegPacket>> RecordingSource<S> {
    pub(crate) fn new(inner: S, recorder: Recorder) -> Self {
        Self { inner, recorder }
    }
}

impl<S: PacketSource<Packet = JpegPacket>> PacketSource for RecordingSource<S> {
    type Packet = JpegPacket;

    fn next_packet(&mut self) -> Next<JpegPacket> {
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
