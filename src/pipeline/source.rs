use std::sync::atomic::{AtomicBool, Ordering};

use log::debug;

use crate::StreamCounters;
use crate::error::{self, Error};
use crate::pipeline::mailbox::Sender;

/// What a handoff does when the next stage hasn't taken the previous item.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Policy {
    /// Replace the waiting item with the new one. Never blocks.
    Latest,
    /// Wait until the next stage takes the waiting item.
    Block,
}

/// What [`PacketSource::next_packet`] produced.
pub(crate) enum Next<P> {
    /// A complete packet.
    Packet(P),
    /// Nothing yet. Call again.
    Nothing,
    /// The source has ended, with the error that ended it if there was
    /// one. Don't call again.
    Done(Option<Error>),
}

/// Produces packets for a pipeline, which calls it from its own source
/// thread.
pub(crate) trait PacketSource: Send + 'static {
    /// The packets it produces: JPEG packets for color, depth packets for
    /// depth.
    type Packet: Send + 'static;

    /// Returns the next packet. May wait, but no longer than about 100 ms,
    /// so the pipeline can notice it's being stopped.
    fn next_packet(&mut self) -> Next<Self::Packet>;

    /// How packets and frames are handed to the next stage.
    fn policy(&self) -> Policy {
        Policy::Latest
    }
}

/// The source thread's loop: sends packets from `source` until it's done,
/// the next stage is gone, or `stop` is set. Returns the error the source
/// ended with.
pub(crate) fn run_source<S: PacketSource>(
    mut source: S,
    packets: Sender<S::Packet>,
    counters: &StreamCounters,
    stop: &AtomicBool,
) -> error::Result<()> {
    while !stop.load(Ordering::Relaxed) {
        match source.next_packet() {
            Next::Packet(packet) => {
                counters.packet_completed();
                match packets.send(packet) {
                    Ok(None) => {}
                    Ok(Some(_replaced)) => counters.packet_dropped(),
                    Err(_) => {
                        debug!("next stage gone, stopping source thread");
                        return Ok(());
                    }
                }
            }
            Next::Nothing => continue,
            Next::Done(None) => {
                debug!("source done");
                return Ok(());
            }
            Next::Done(Some(e)) => return Err(e),
        }
    }
    debug!("pipeline stopped, stopping source thread");
    Ok(())
}
