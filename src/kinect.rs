use std::sync::Arc;
use std::sync::atomic::AtomicBool;
use std::sync::mpsc::{self, SyncSender};
use std::thread::{self, JoinHandle, sleep};
use std::time::Duration;

use log::{debug, error, info, warn};
use nusb::DeviceInfo;

use crate::camera_params::ColorCameraParams;
use crate::decode::{self, FrameReceiver};
use crate::drop_counters::DropStats;
use crate::error::{self, Error};
use crate::host_memory::HostPool;
use crate::protocol::{Command, CommandTransaction, response};
use crate::rgb::{JpegPacket, RgbStreamParser};
use crate::usb::bulk_stream::BulkStream;
use crate::usb::{self, DeviceHandle};
use crate::{DropCounters, DropPolicy};

/// A connected Kinect that hasn't been opened, from [`list_kinects`].
#[derive(Debug, Clone)]
pub struct KinectInfo {
    serial: String,
}

impl KinectInfo {
    /// USB serial number. Pass it to [`Kinect::open`].
    pub fn serial(&self) -> &str {
        &self.serial
    }
}

/// Lists connected Kinect v2 devices.
pub fn list_kinects() -> error::Result<Vec<KinectInfo>> {
    let kinects = usb::find_kinects()?;
    info!("found {} Kinect(s)", kinects.len());
    Ok(kinects
        .iter()
        .map(|info| KinectInfo {
            serial: info
                .serial_number()
                .expect("usb::find_kinects skips devices without a serial")
                .to_owned(),
        })
        .collect())
}

/// An open Kinect v2.
///
/// Dropping it closes the device, stopping the stream first if needed.
#[derive(Debug)]
pub struct Kinect {
    usb: DeviceHandle,
    tx: CommandTransaction,
    state: State,
    serial: String,
    firmware: Option<String>,
    rgb_stream: Option<BulkStream>,
    decode_thread: Option<JoinHandle<()>>,
    pool: Option<HostPool>,
    color_camera_params: Option<ColorCameraParams>,
    stats: Arc<DropCounters>,
}

impl Kinect {
    const STATUS_POLL_ATTEMPTS: u8 = 50;
    const STATUS_REGISTER: u32 = 0x090000;
    const STATUS_POLL_INTERVAL: Duration = Duration::from_millis(100);
    const DROP_POLICY: DropPolicy = DropPolicy::Drop;

    /// Serial number reported by the device.
    pub fn serial(&self) -> &str {
        &self.serial
    }

    /// Firmware version, or `None` if it couldn't be read.
    pub fn firmware(&self) -> Option<&str> {
        self.firmware.as_deref()
    }

    /// Color camera parameters, or `None` if they couldn't be read.
    pub fn color_camera_params(&self) -> Option<&ColorCameraParams> {
        self.color_camera_params.as_ref()
    }

    /// Opens the Kinect with this serial number (see [`list_kinects`]).
    ///
    /// Resets the USB device first, which takes about a second.
    pub fn open(serial: &str) -> error::Result<Self> {
        let kinects = usb::find_kinects()?;
        if kinects.is_empty() {
            return Err(Error::NoDevice);
        }
        let kinect_info = kinects
            .iter()
            .find(|dev| dev.serial_number() == Some(serial))
            .ok_or_else(|| Error::DeviceNotFound {
                serial: serial.to_owned(),
            })?;
        Self::open_info(kinect_info)
    }

    /// Opens the first Kinect found. Like [`open`](Self::open) otherwise.
    pub fn open_default() -> error::Result<Self> {
        let kinects = usb::find_kinects()?;
        info!("found {} Kinect(s)", kinects.len());
        let kinect_info = kinects.first().ok_or(Error::NoDevice)?;
        Self::open_info(kinect_info)
    }

    fn open_info(info: &DeviceInfo) -> error::Result<Self> {
        let device_serial = info
            .serial_number()
            .ok_or(Error::NoSerialNumber)?
            .to_owned();
        let usb = DeviceHandle::open(info)?;
        let mut tx = CommandTransaction::new(usb.control_and_rgb_interface())?;

        // enable video function to read from the device and store the values
        // then disable video function and handle any errors when parsing
        usb.set_video_function_enabled(true)?;
        let _ = tx.execute(&Command::read_hardware_info())?;
        let firmware_bytes = tx.execute(&Command::read_firmware_versions());
        let serial_bytes = tx.execute(&Command::read_serial_number());
        // TODO: ReadDepthCameraParametersCommand
        // TODO: setIrCameraParams (used for registration?)
        // TODO: ReadP0TablesCommand
        // TODO: something about getDepthPacketProcessor()->loadP0TablesFromCommandResponse
        let params_bytes = tx.execute(&Command::read_color_camera_params());
        usb.set_video_function_enabled(false)?;

        let firmware = response::parse_firmware(&firmware_bytes?);
        info!("firmware: {}", firmware.as_deref().unwrap_or("unknown"));
        let serial = response::parse_serial(&serial_bytes?);
        info!("serial number: {serial}");
        if serial != device_serial {
            warn!(
                "serial number reported by nusb {device_serial} differs \
                from serial number {serial} in device protocol"
            );
        }
        let color_camera_params = response::parse_color_camera_params(&params_bytes?);
        if color_camera_params.is_none() {
            warn!("failed to read color camera params");
        }

        Ok(Self {
            usb,
            tx,
            state: State::Open,
            serial,
            firmware,
            rgb_stream: None,
            decode_thread: None,
            pool: None,
            color_camera_params,
            stats: Arc::new(DropCounters::default()),
        })
    }

    /// Starts the color stream and returns the receiver for its frames.
    ///
    /// Decodes on the GPU with the `cuda` feature, otherwise on the CPU. On
    /// error nothing is left running.
    pub fn start(&mut self) -> error::Result<FrameReceiver> {
        match self.state {
            State::Closed => return Err(Error::DeviceClosed),
            State::Streaming => return Err(Error::AlreadyStreaming),
            State::Open => {}
        }
        self.stats.reset();

        let pool = match &self.pool {
            Some(pool) => pool.clone(),
            None => self.pool.insert(HostPool::new()?).clone(),
        };

        let parser = RgbStreamParser::new(pool);

        let (packet_tx, packet_rx) = mpsc::sync_channel::<JpegPacket>(1);
        let (frame_tx, frame_rx) = mpsc::sync_channel(1);
        let (ready_tx, ready_rx) = mpsc::sync_channel(1);

        #[cfg(feature = "cuda")]
        let decoder = decode::run_gpu;
        #[cfg(not(feature = "cuda"))]
        let decoder = decode::run_cpu;

        let decode_thread = thread::Builder::new().name("decode".into()).spawn({
            let drops = self.stats.clone();
            move || {
                if let Err(e) = decoder(
                    packet_rx,
                    frame_tx,
                    ready_tx,
                    Self::DROP_POLICY,
                    drops,
                    Arc::new(AtomicBool::new(true)),
                ) {
                    error!("decode thread failed: {e}");
                }
            }
        })?;

        if ready_rx.recv().is_err() {
            let _ = decode_thread.join();
            return Err(Error::DecoderSetup);
        }
        self.decode_thread = Some(decode_thread);

        // TODO: pass a closure to start_rgb instead?
        if let Err(start_err) = self.start_rgb(parser, packet_tx, self.stats.clone()) {
            if let Err(stop_err) = self.stop() {
                warn!("cleanup after failed start also failed: {stop_err}")
            }
            return Err(start_err);
        }

        Ok(FrameReceiver::new(frame_rx))
    }

    fn start_rgb(
        &mut self,
        parser: RgbStreamParser,
        packets: SyncSender<JpegPacket>,
        drops: Arc<DropCounters>,
    ) -> error::Result<()> {
        info!("starting");

        // means teardown required
        self.state = State::Streaming;

        self.usb.set_video_function_enabled(true)?;

        self.tx
            .execute(&Command::set_mode_enabled_with_param(0x00640064))?;
        self.tx.execute(&Command::set_mode_disabled())?;

        let mut ready = false;
        for _ in 0..Self::STATUS_POLL_ATTEMPTS {
            let status_bytes = self
                .tx
                .execute(&Command::read_status(Self::STATUS_REGISTER))?;
            let status = response::parse_status(&status_bytes);
            debug!("status: {:?}", status);
            if status.is_some_and(|s| (s & 1) == 1) {
                ready = true;
                break;
            }
            sleep(Self::STATUS_POLL_INTERVAL);
        }
        if !ready {
            warn!(
                "device status {:#x} not ready after {} attempts, continuing",
                Self::STATUS_REGISTER,
                Self::STATUS_POLL_ATTEMPTS
            );
        }

        self.tx.execute(&Command::init_streams())?;

        self.usb.set_ir_interface_enabled(true)?;

        let status_bytes = self
            .tx
            .execute(&Command::read_status(Self::STATUS_REGISTER))?;
        let status = response::parse_status(&status_bytes);
        debug!("status: {:?}", status);

        self.tx.execute(&Command::set_streaming_enabled())?;
        info!("streaming enabled");

        let stream =
            BulkStream::start(self.usb.control_and_rgb_interface(), parser, packets, drops)?;
        self.rgb_stream = Some(stream);

        Ok(())
    }

    /// Stops the stream. The receiver from [`start`](Self::start) then
    /// returns [`RecvError::Disconnected`](crate::RecvError::Disconnected).
    /// Does nothing if not streaming.
    pub fn stop(&mut self) -> error::Result<()> {
        if self.state == State::Streaming {
            info!("stopping stream");

            if let Some(stream) = self.rgb_stream.take() {
                stream.stop();
            }
            if let Some(decode_thread) = self.decode_thread.take()
                && decode_thread.join().is_err()
            {
                error!("decode thread panicked");
            }

            let mut result = self.usb.set_ir_interface_enabled(false);

            // send all and then report the first error
            let commands = [
                Command::set_mode_enabled_with_param(0x00640064),
                Command::set_mode_disabled(),
                Command::stop(),
                Command::set_streaming_disabled(),
                Command::set_mode_enabled(),
                Command::set_mode_disabled(),
                Command::set_mode_enabled(),
                Command::set_mode_disabled(),
            ];
            for command in &commands {
                let sent = self
                    .tx
                    .execute(command)
                    .map(drop)
                    .inspect_err(|e| warn!("{command:?} failed while stopping {e}"));
                result = result.and(sent);
            }

            result = result.and(self.usb.set_video_function_enabled(false));
            result?;

            self.state = State::Open;
            info!("streaming stopped");
        } else {
            info!("already stopped, doing nothing");
        }
        Ok(())
    }

    /// Stops the stream if needed and closes the device. Use this instead of
    /// dropping to see the error.
    pub fn close(mut self) -> error::Result<()> {
        self.close_inner()
    }

    fn close_inner(&mut self) -> error::Result<()> {
        match self.state {
            State::Closed => {
                debug!("already closed, doing nothing");
                return Ok(());
            }
            State::Streaming => {
                if let Err(e) = self.stop() {
                    warn!("stop failed while closing, continuing: {e}");
                }
            }
            State::Open => {}
        }
        info!("closing device");

        let mode_on = self
            .tx
            .execute(&Command::set_mode_enabled_with_param(0x00640064));
        let mode_off = self.tx.execute(&Command::set_mode_disabled());

        // MAYBE TODO: something about getRgbPacketProcessor()->setFrameListener(0)
        // MAYBE TODO: something about getDepthPacketProcessor()->setFrameListener(0)

        // MAYBE TODO: release usb interfaces

        // MAYBE TODO: deallocate rgb transfer pool
        // MAYBE TODO: deallocate ir transfer pool

        // MAYBE TODO: close usb device and handle

        self.state = State::Closed;
        info!("device closed");
        mode_on.and(mode_off).map(|_| ())
    }

    /// Drop counts for the current stream, or the last one if stopped.
    pub fn stats(&self) -> DropStats {
        self.stats.snapshot()
    }
}

impl Drop for Kinect {
    fn drop(&mut self) {
        debug!("dropping Kinect");
        if let Err(e) = self.close_inner() {
            error!("closing device failed: {e}");
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    Open,
    Streaming,
    Closed,
}
