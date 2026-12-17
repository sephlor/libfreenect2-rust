use crate::error::Error;
use crate::rgb::JpegPacket;

/// What a handoff does when the next stage hasn't taken the previous item.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Policy {
    /// Replace the waiting item with the new one. Never blocks.
    Latest,
    /// Wait until the next stage takes the waiting item.
    Block,
}

/// What [`PacketSource::next_packet`] produced.
pub(crate) enum Next {
    /// A complete JPEG packet.
    Packet(JpegPacket),
    /// Nothing yet. Call again.
    Nothing,
    /// The source has ended, with the error that ended it if there was
    /// one. Don't call again.
    Done(Option<Error>),
}

/// Produces JPEG packets for a [`ColorPipeline`](crate::rgb::ColorPipeline),
/// which calls it from its own thread.
pub(crate) trait PacketSource: Send + 'static {
    /// Returns the next packet. May wait, but no longer than about 100 ms,
    /// so the pipeline can notice it's being stopped.
    fn next_packet(&mut self) -> Next;

    /// How packets and frames are handed to the next stage.
    fn policy(&self) -> Policy {
        Policy::Latest
    }
}
