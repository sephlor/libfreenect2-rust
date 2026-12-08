use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use log::{debug, error, info, warn};
use nusb::transfer::{Bulk, In, TransferError};
use nusb::{Endpoint, Interface};

use crate::error;
use crate::host_memory::HostPool;
use crate::rgb::{JpegPacket, RgbStreamParser, Sink};
use crate::usb::TIMEOUT;
use crate::usb::recorder::Recorder;

const EP_IN: u8 = 0x83;
// Try tuning these with env variables later. Remember it must be a multiple of endpoint.max_packet_size()
const XFER_SIZE: usize = 0x4000;
const NUM_XFERS: usize = 20;

/// Claims the rgb endpoint, queues transfers, and spawns the usb thread that
/// parses them into packets. With a `recorder`, every packet is also saved
/// to disk.
///
/// The thread runs until the pipeline that owns `packets` stops, so stop the
/// pipeline before joining the returned handle or the join blocks.
pub(crate) fn spawn(
    interface: &Interface,
    pool: HostPool,
    packets: Sink<JpegPacket>,
    recorder: Option<Recorder>,
) -> error::Result<JoinHandle<()>> {
    let parser = RgbStreamParser::new(pool);
    let mut endpoint = interface.endpoint::<Bulk, In>(EP_IN)?;

    while endpoint.pending() < NUM_XFERS {
        let buffer = endpoint.allocate(XFER_SIZE);
        endpoint.submit(buffer);
    }

    let handle = thread::Builder::new()
        .name("usb".into())
        .spawn(move || run(endpoint, parser, packets, recorder))?;

    Ok(handle)
}

/// `recorder` is dropped when this returns, which finishes its writes.
fn run(
    mut endpoint: Endpoint<Bulk, In>,
    mut parser: RgbStreamParser,
    packets: Sink<JpegPacket>,
    recorder: Option<Recorder>,
) {
    let mut bytes = 0;
    let mut window_start = Instant::now();

    while packets.is_running() {
        let Some(completion) = endpoint.wait_next_complete(TIMEOUT) else {
            warn!("no data within {TIMEOUT:?}");
            continue;
        };

        match completion.status {
            Ok(()) => {
                if let Some(packet) = parser.parse_packets(&completion.buffer) {
                    if let Some(recorder) = &recorder {
                        recorder.save(&packet);
                    }
                    // a live stream can't wait, so drop if the decoder is busy
                    if packets.try_push(packet).is_err() {
                        debug!("decoder disconnected, stopping usb thread");
                        break;
                    }
                }
                bytes += completion.buffer.len();
            }
            Err(TransferError::Cancelled) => {
                debug!("transfer cancelled, stopping");
                break;
            }
            Err(TransferError::Disconnected) => {
                error!("device disconnected, stopping usb thread");
                break;
            }
            Err(e) => warn!("transfer failed, resubmitting: {e}"),
        }

        let elapsed = window_start.elapsed();
        if elapsed >= Duration::from_secs(1) {
            let mb_per_s = bytes as f64 / elapsed.as_secs_f64() / 1_000_000.0;
            info!("rgb rate: {mb_per_s:.2} MB/s");
            bytes = 0;
            window_start = Instant::now();
        }

        endpoint.submit(completion.buffer);
    }

    drain(&mut endpoint);
}

fn drain(endpoint: &mut Endpoint<Bulk, In>) {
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
