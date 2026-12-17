//! Reassembles depth packets from the IR camera's isochronous stream.
//!
//! Output is the raw, still encoded measurements, not depth values.
//!
//! This is the same thing as DepthPacketStreamParser in libfreenect2.
use std::mem;
use std::time::Instant;

use log::{debug, trace};

use crate::protocol::read_u32_from_offset;

/// Bytes in one subpacket: one 512x424 image of 11-bit measurements.
pub(crate) const SUBPACKET_SIZE: usize = 512 * 424 * 11 / 8; // 298496
/// A depth packet has 10 subpackets: 3 phases at each of 3 frequencies, plus
/// one more that isn't used.
pub(crate) const SUBPACKETS: usize = 10;
pub(crate) const PACKET_SIZE: usize = SUBPACKETS * SUBPACKET_SIZE;

const FOOTER_SIZE: usize = size_of::<RawDepthSubPacketFooter>(); // 152
/// One bit per subsequence, set when that subpacket has arrived.
const ALL_SUBPACKETS: u32 = (1 << SUBPACKETS) - 1; // 0x3ff

/// Accumulates isochronous packets into subpackets, and subpackets into one
/// complete depth packet per sequence.
pub(crate) struct DepthStreamParser {
    /// The subpacket being filled, without its footer.
    work: Vec<u8>,
    /// The depth packet being filled, one slot per subsequence.
    packet: Vec<u8>,
    current_sequence: u32,
    current_timestamp: u32,
    /// Bitmask of the subsequences received for `current_sequence`.
    current_subsequences: u32,
}

#[repr(C)]
struct RawDepthSubPacketFooter {
    magic0: u32,
    magic1: u32,
    timestamp: u32,
    sequence: u32,
    subsequence: u32,
    length: u32,
    fields: [u32; 32],
}

pub(crate) struct DepthPacket {
    sequence: u32,
    timestamp: u32,
    data: Vec<u8>,
    completed_at: Instant,
}

impl DepthPacket {
    pub(crate) fn sequence(&self) -> u32 {
        self.sequence
    }

    pub(crate) fn timestamp(&self) -> u32 {
        self.timestamp
    }

    /// All 10 subpackets, [`PACKET_SIZE`] bytes.
    pub(crate) fn data(&self) -> &[u8] {
        &self.data
    }

    pub(crate) fn completed_at(&self) -> Instant {
        self.completed_at
    }

    /// A packet read back from a recording, completed now. `None` if `data`
    /// isn't [`PACKET_SIZE`] bytes.
    pub(crate) fn from_recording(sequence: u32, timestamp: u32, data: Vec<u8>) -> Option<Self> {
        (data.len() == PACKET_SIZE).then(|| Self {
            sequence,
            timestamp,
            data,
            completed_at: Instant::now(),
        })
    }
}

impl DepthStreamParser {
    pub(crate) fn new() -> Self {
        Self {
            work: Vec::with_capacity(SUBPACKET_SIZE),
            packet: vec![0; PACKET_SIZE],
            current_sequence: 0,
            current_timestamp: 0,
            current_subsequences: 0,
        }
    }

    /// Takes the data of one isochronous packet. Returns the previous depth
    /// packet once the first subpacket of the next one arrives, if all of
    /// its subpackets were received.
    pub(crate) fn parse_packets(&mut self, data: &[u8]) -> Option<DepthPacket> {
        // an empty iso packet marks a subpacket boundary
        if data.is_empty() {
            self.work.clear();
            return None;
        }

        let mut data = data;
        let mut footer = None;
        // the subpacket's last iso packet ends with the footer
        if self.work.len() + data.len() == SUBPACKET_SIZE + FOOTER_SIZE {
            let (image, footer_bytes) = data.split_at(data.len() - FOOTER_SIZE);
            data = image;
            footer = RawDepthSubPacketFooter::from_bytes(footer_bytes);
        }

        if self.work.len() + data.len() > SUBPACKET_SIZE {
            debug!("subpacket too large");
            self.work.clear();
            return None;
        }
        self.work.extend_from_slice(data);

        let footer = footer?;
        let packet = self.complete_subpacket(&footer);
        self.work.clear();
        packet
    }

    fn complete_subpacket(&mut self, footer: &RawDepthSubPacketFooter) -> Option<DepthPacket> {
        let length = footer.length as usize;
        if length != self.work.len() {
            debug!("image data too short");
            return None;
        }

        let mut packet = None;
        if footer.sequence != self.current_sequence {
            if self.current_subsequences == ALL_SUBPACKETS {
                packet = Some(self.take_packet());
            } else {
                debug!(
                    "seq {}: not all subsequences received {:#x}",
                    self.current_sequence, self.current_subsequences
                );
            }
            self.current_sequence = footer.sequence;
            // libfreenect2 stamps the packet with the next one's first
            // footer instead, one frame late
            self.current_timestamp = footer.timestamp;
            self.current_subsequences = 0;
        }

        let subsequence = footer.subsequence as usize;
        let start = subsequence * length;
        if subsequence >= SUBPACKETS || start + length > self.packet.len() {
            debug!("packet buffer too short, subsequence {subsequence}");
        } else {
            self.current_subsequences |= 1 << subsequence;
            self.packet[start..start + length].copy_from_slice(&self.work);
        }

        packet
    }

    fn take_packet(&mut self) -> DepthPacket {
        let data = mem::replace(&mut self.packet, vec![0; PACKET_SIZE]);
        trace!("found a depth packet! seq {}", self.current_sequence);
        DepthPacket {
            sequence: self.current_sequence,
            timestamp: self.current_timestamp,
            data,
            completed_at: Instant::now(),
        }
    }
}

impl RawDepthSubPacketFooter {
    fn from_bytes(bytes: &[u8]) -> Option<Self> {
        let word = |i: usize| read_u32_from_offset(bytes, i * 4);

        let mut fields = [0; 32];
        for (i, field) in fields.iter_mut().enumerate() {
            *field = word(6 + i)?;
        }

        Some(Self {
            magic0: word(0)?,
            magic1: word(1)?,
            timestamp: word(2)?,
            sequence: word(3)?,
            subsequence: word(4)?,
            length: word(5)?,
            fields,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The IR endpoint's iso packet size.
    const ISO_PACKET_SIZE: usize = 0x8400;

    /// One subpacket as the device sends it: image bytes filled with `fill`,
    /// then the footer, split into iso packets.
    fn subpacket(sequence: u32, subsequence: u32, fill: u8) -> Vec<Vec<u8>> {
        let mut bytes = vec![fill; SUBPACKET_SIZE];
        let footer = [
            0,
            0,
            1000 + sequence,
            sequence,
            subsequence,
            SUBPACKET_SIZE as u32,
        ];
        for word in footer.iter().chain(&[0; 32]) {
            bytes.extend_from_slice(&word.to_le_bytes());
        }
        bytes.chunks(ISO_PACKET_SIZE).map(<[u8]>::to_vec).collect()
    }

    fn feed(parser: &mut DepthStreamParser, chunks: Vec<Vec<u8>>) -> Option<DepthPacket> {
        let mut found = None;
        for chunk in chunks {
            if let Some(packet) = parser.parse_packets(&chunk) {
                assert!(found.is_none(), "more than one packet");
                found = Some(packet);
            }
        }
        found
    }

    #[test]
    fn complete_packet_on_next_sequence() {
        let mut parser = DepthStreamParser::new();
        for sub in 0..SUBPACKETS as u32 {
            assert!(feed(&mut parser, subpacket(1, sub, sub as u8)).is_none());
        }

        let packet = feed(&mut parser, subpacket(2, 0, 0xff)).expect("packet 1");

        assert_eq!(packet.sequence(), 1);
        assert_eq!(packet.timestamp(), 1001);
        assert_eq!(packet.data().len(), PACKET_SIZE);
        for (sub, image) in packet.data().chunks(SUBPACKET_SIZE).enumerate() {
            assert!(image.iter().all(|&b| b == sub as u8), "subpacket {sub}");
        }
    }

    #[test]
    fn missing_subpacket_drops_packet() {
        let mut parser = DepthStreamParser::new();
        for sub in (0..SUBPACKETS as u32).filter(|&sub| sub != 4) {
            assert!(feed(&mut parser, subpacket(1, sub, 0)).is_none());
        }

        assert!(feed(&mut parser, subpacket(2, 0, 0)).is_none());
    }

    #[test]
    fn empty_iso_packet_resyncs() {
        let mut parser = DepthStreamParser::new();
        // half a subpacket of junk, then a boundary
        assert!(parser.parse_packets(&[7; 1000]).is_none());
        assert!(parser.parse_packets(&[]).is_none());

        for sub in 0..SUBPACKETS as u32 {
            assert!(feed(&mut parser, subpacket(1, sub, 0)).is_none());
        }
        let packet = feed(&mut parser, subpacket(2, 0, 0)).expect("packet 1");
        assert_eq!(packet.sequence(), 1);
    }

    #[test]
    fn without_resync_junk_corrupts_subpacket() {
        let mut parser = DepthStreamParser::new();
        assert!(parser.parse_packets(&[7; 1000]).is_none());

        for sub in 0..SUBPACKETS as u32 {
            assert!(feed(&mut parser, subpacket(1, sub, 0)).is_none());
        }
        // subpacket 0 never lined up with its footer
        assert!(feed(&mut parser, subpacket(2, 0, 0)).is_none());
    }
}
