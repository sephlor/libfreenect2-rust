use std::time::{Duration, Instant};

use log::{debug, error, info, warn};
use nusb::transfer::{In, Isochronous, TransferError};
use nusb::{Endpoint, Interface};

use crate::depth::{DepthPacket, DepthStreamParser};
use crate::error;
use crate::pipeline::{Next, PacketSource};
use crate::usb::TIMEOUT;

const EP_IN: u8 = 0x84;
/// The iso packet size libfreenect2 expects from the IR endpoint.
const MIN_PACKET_SIZE: usize = 0x8400;
// Same as libfreenect2 on Linux. Try tuning these with env variables later.
const PACKETS_PER_XFER: usize = 8;
const NUM_XFERS: usize = 60;

/// The depth stream from the device's isochronous IR endpoint.
///
/// Dropping it cancels the transfers still in flight and waits for them.
pub(crate) struct IsoSource {
    endpoint: Endpoint<Isochronous, In>,
    parser: DepthStreamParser,
    /// Transfers in a row in which every packet failed.
    failed: usize,
    bytes: usize,
    window_start: Instant,
    last_data: Instant,
}

impl IsoSource {
    /// How long [`next_packet`](PacketSource::next_packet) waits for a
    /// transfer before returning [`Next::Nothing`].
    const POLL: Duration = Duration::from_millis(100);

    /// Claims the IR endpoint and queues transfers of 8 iso packets, each the
    /// endpoint's max bytes per interval (0x8400 on the Kinect).
    ///
    /// The IR interface must already be on its streaming alt setting, or the
    /// endpoint won't be found.
    pub(crate) fn new(interface: &Interface) -> error::Result<Self> {
        let mut endpoint = interface.endpoint::<Isochronous, In>(EP_IN)?;

        let packet_size = interface
            .descriptor()
            .into_iter()
            .flat_map(|alt| alt.endpoints())
            .find(|e| e.address() == EP_IN)
            .map_or(MIN_PACKET_SIZE, |e| e.max_bytes_per_interval());
        if packet_size < MIN_PACKET_SIZE {
            warn!(
                "max iso packet size {packet_size:#x} is smaller than expected {MIN_PACKET_SIZE:#x}"
            );
        }
        info!("ir transfers: {NUM_XFERS} * {PACKETS_PER_XFER} * {packet_size:#x}");

        // Each transfer is scheduled right after the previous one, so
        // allocate them all first: one submitted too late fails.
        let buffers: Vec<_> = (0..NUM_XFERS)
            .map(|_| endpoint.allocate(PACKETS_PER_XFER, packet_size))
            .collect();
        for buffer in buffers {
            endpoint.submit(buffer);
        }

        let now = Instant::now();
        Ok(Self {
            endpoint,
            parser: DepthStreamParser::new(),
            failed: 0,
            bytes: 0,
            window_start: now,
            last_data: now,
        })
    }

    fn log_rate(&mut self) {
        let elapsed = self.window_start.elapsed();
        if elapsed >= Duration::from_secs(1) {
            let mb_per_s = self.bytes as f64 / elapsed.as_secs_f64() / 1_000_000.0;
            info!("ir rate: {mb_per_s:.2} MB/s");
            self.bytes = 0;
            self.window_start = Instant::now();
        }
    }
}

impl PacketSource for IsoSource {
    type Packet = DepthPacket;

    fn next_packet(&mut self) -> Next<DepthPacket> {
        loop {
            let Some(completion) = self.endpoint.wait_next_complete(Self::POLL) else {
                if self.last_data.elapsed() >= TIMEOUT {
                    warn!("no ir data within {TIMEOUT:?}");
                    self.last_data = Instant::now();
                }
                return Next::Nothing;
            };

            match completion.status {
                Ok(()) => {}
                Err(TransferError::Cancelled) => {
                    debug!("ir transfer cancelled, stopping");
                    return Next::Done(None);
                }
                Err(e @ TransferError::Disconnected) => {
                    error!("device disconnected, stopping ir source");
                    return Next::Done(Some(e.into()));
                }
                // Submit errors are reported here too. This one means the OS
                // doesn't accept these transfers, so resubmitting can't help.
                Err(e @ TransferError::InvalidArgument) => {
                    error!("ir transfer rejected, stopping ir source");
                    return Next::Done(Some(e.into()));
                }
                Err(e) => debug!("ir transfer failed, resubmitting: {e}"),
            }

            // libfreenect2 skips failed iso packets, but passes empty ones on:
            // they mark subpacket boundaries. One transfer holds at most one
            // subpacket's end, so at most one depth packet.
            let mut packet = None;
            let mut any_succeeded = false;
            for data in completion.buffer.packets().flatten() {
                any_succeeded = true;
                self.bytes += data.len();
                if let Some(complete) = self.parser.parse_packets(data) {
                    packet = Some(complete);
                }
            }

            if any_succeeded {
                self.failed = 0;
                self.last_data = Instant::now();
            } else {
                self.failed += 1;
                // Once the queue has run dry, every transfer that follows is
                // scheduled in the past and fails, until a new stream begins.
                if self.failed >= NUM_XFERS {
                    warn!("the last {NUM_XFERS} ir transfers failed, restarting the stream");
                    self.endpoint.begin();
                    self.failed = 0;
                }
            }

            self.log_rate();
            self.endpoint.submit(completion.buffer);

            if let Some(packet) = packet {
                return Next::Packet(packet);
            }
        }
    }
}

impl Drop for IsoSource {
    fn drop(&mut self) {
        let endpoint = &mut self.endpoint;
        endpoint.cancel_all();

        while endpoint.pending() > 0 {
            if endpoint.wait_next_complete(TIMEOUT).is_none() {
                warn!(
                    "{} ir transfers still pending after cancel, giving up",
                    endpoint.pending()
                );
                return;
            }
        }
        debug!("all ir transfers returned");
    }
}
