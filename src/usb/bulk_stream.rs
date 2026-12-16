use std::time::{Duration, Instant};

use log::{debug, error, info, warn};
use nusb::transfer::{Bulk, In, TransferError};
use nusb::{Endpoint, Interface};

use crate::error;
use crate::host_memory::HostPool;
use crate::rgb::{Next, PacketSource, RgbStreamParser};
use crate::usb::TIMEOUT;
use crate::usb::recorder::Recorder;

const EP_IN: u8 = 0x83;
// Try tuning these with env variables later. Remember it must be a multiple of endpoint.max_packet_size()
const XFER_SIZE: usize = 0x4000;
const NUM_XFERS: usize = 20;

/// The color stream from the device's bulk endpoint.
///
/// Dropping it cancels the transfers still in flight and waits for them.
pub(crate) struct UsbSource {
    endpoint: Endpoint<Bulk, In>,
    parser: RgbStreamParser,
    recorder: Option<Recorder>,
    bytes: usize,
    window_start: Instant,
    last_data: Instant,
}

impl UsbSource {
    /// How long [`next_packet`](PacketSource::next_packet) waits for a
    /// transfer before returning [`Next::Nothing`].
    const POLL: Duration = Duration::from_millis(100);

    /// Claims the rgb endpoint and queues transfers. With a `recorder`,
    /// every packet is also saved to disk.
    pub(crate) fn new(
        interface: &Interface,
        pool: HostPool,
        recorder: Option<Recorder>,
    ) -> error::Result<Self> {
        let mut endpoint = interface.endpoint::<Bulk, In>(EP_IN)?;

        while endpoint.pending() < NUM_XFERS {
            let buffer = endpoint.allocate(XFER_SIZE);
            endpoint.submit(buffer);
        }

        let now = Instant::now();
        Ok(Self {
            endpoint,
            parser: RgbStreamParser::new(pool),
            recorder,
            bytes: 0,
            window_start: now,
            last_data: now,
        })
    }

    fn log_rate(&mut self) {
        let elapsed = self.window_start.elapsed();
        if elapsed >= Duration::from_secs(1) {
            let mb_per_s = self.bytes as f64 / elapsed.as_secs_f64() / 1_000_000.0;
            info!("rgb rate: {mb_per_s:.2} MB/s");
            self.bytes = 0;
            self.window_start = Instant::now();
        }
    }
}

impl PacketSource for UsbSource {
    fn next_packet(&mut self) -> Next {
        loop {
            let Some(completion) = self.endpoint.wait_next_complete(Self::POLL) else {
                if self.last_data.elapsed() >= TIMEOUT {
                    warn!("no data within {TIMEOUT:?}");
                    self.last_data = Instant::now();
                }
                return Next::Nothing;
            };

            let mut packet = None;
            match completion.status {
                Ok(()) => {
                    packet = self.parser.parse_packets(&completion.buffer);
                    if let (Some(recorder), Some(packet)) = (&self.recorder, &packet) {
                        recorder.save(packet);
                    }
                    self.bytes += completion.buffer.len();
                    self.last_data = Instant::now();
                }
                Err(TransferError::Cancelled) => {
                    debug!("transfer cancelled, stopping");
                    return Next::Done;
                }
                Err(TransferError::Disconnected) => {
                    error!("device disconnected, stopping usb source");
                    return Next::Done;
                }
                Err(e) => warn!("transfer failed, resubmitting: {e}"),
            }

            self.log_rate();
            self.endpoint.submit(completion.buffer);

            if let Some(packet) = packet {
                return Next::Packet(packet);
            }
        }
    }
}

impl Drop for UsbSource {
    fn drop(&mut self) {
        let endpoint = &mut self.endpoint;
        endpoint.cancel_all();

        while endpoint.pending() > 0 {
            if endpoint.wait_next_complete(TIMEOUT).is_none() {
                warn!(
                    "{} transfers still pending after cancel, giving up",
                    endpoint.pending()
                );
                return;
            }
        }
        debug!("all transfers returned");
    }
}
