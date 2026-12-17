use std::path::PathBuf;
use std::thread::sleep;
use std::time::Duration;

use log::{debug, error, info, warn};
use nusb::DeviceInfo;

use crate::camera_params::{ColorCameraParams, IrCameraParams};
use crate::error::{self, Error};
use crate::host_memory::HostPool;
use crate::pipeline::PacketSource;
use crate::protocol::{Command, CommandTransaction, response};
use crate::replay::ReplaySource;
use crate::rgb::{ColorPipeline, JpegPacket};
use crate::usb::bulk_stream::UsbSource;
use crate::usb::recorder::{Recorder, RecordingSource};
use crate::usb::{self, DeviceHandle};
use crate::{FrameReceiver, ReplayMode, StreamStats};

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

/// An open Kinect v2, or a replay of one recorded earlier.
///
/// While streaming, it owns two threads: `source`, which reads packets from
/// USB or the recording, and `decode`. [`stop`](Self::stop) waits for both
/// before sending the device its stop commands. Dropping it closes the
/// device, stopping the stream first if needed.
#[derive(Debug)]
pub struct Kinect {
    backend: Backend,
    state: State,
    color_pipeline: Option<ColorPipeline>,
    pool: Option<HostPool>,
    last_stats: StreamStats,
    record_dir: Option<PathBuf>,
}

/// Where a [`Kinect`]'s packets come from.
#[derive(Debug)]
enum Backend {
    Device(Box<Device>),
    Replay { dir: PathBuf, mode: ReplayMode },
}

/// An open device and what was read from it when it opened.
#[derive(Debug)]
struct Device {
    usb: DeviceHandle,
    tx: CommandTransaction,
    serial: String,
    firmware: Option<String>,
    color_camera_params: Option<ColorCameraParams>,
    ir_camera_params: Option<IrCameraParams>,
}

impl Kinect {
    fn new(backend: Backend) -> Self {
        Self {
            backend,
            state: State::Open,
            color_pipeline: None,
            pool: None,
            last_stats: StreamStats::default(),
            record_dir: None,
        }
    }

    fn device(&self) -> Option<&Device> {
        match &self.backend {
            Backend::Device(device) => Some(device),
            Backend::Replay { .. } => None,
        }
    }

    /// Serial number reported by the device, or `None` for a replay.
    pub fn serial(&self) -> Option<&str> {
        self.device().map(|device| device.serial.as_str())
    }

    /// Firmware version, or `None` if it couldn't be read or this is a
    /// replay.
    pub fn firmware(&self) -> Option<&str> {
        self.device()?.firmware.as_deref()
    }

    /// Color camera parameters, or `None` if they couldn't be read or this
    /// is a replay.
    pub fn color_camera_params(&self) -> Option<&ColorCameraParams> {
        self.device()?.color_camera_params.as_ref()
    }

    /// IR (depth) camera parameters, or `None` if they couldn't be read or
    /// this is a replay.
    pub fn ir_camera_params(&self) -> Option<&IrCameraParams> {
        self.device()?.ir_camera_params.as_ref()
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
        let ir_params_bytes = tx.execute(&Command::read_depth_camera_params());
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
        let ir_camera_params = response::parse_ir_camera_params(&ir_params_bytes?);
        if ir_camera_params.is_none() {
            warn!("failed to read IR camera params");
        }
        let color_camera_params = response::parse_color_camera_params(&params_bytes?);
        if color_camera_params.is_none() {
            warn!("failed to read color camera params");
        }

        let device = Device {
            usb,
            tx,
            serial,
            firmware,
            color_camera_params,
            ir_camera_params,
        };
        Ok(Self::new(Backend::Device(Box::new(device))))
    }

    /// Plays back packets recorded with `record_to` from `dir`, through the
    /// same pipeline as a device. Nothing is read until
    /// [`start`](Self::start), and the receiver it returns ends after the
    /// last recorded frame.
    pub fn replay(dir: impl Into<PathBuf>, mode: ReplayMode) -> Self {
        Self::new(Backend::Replay {
            dir: dir.into(),
            mode,
        })
    }

    /// Dev tool: saves the raw color packets of the next [`start`](Self::start)
    /// to `dir` for [`replay`](Self::replay). Applies to that one start only.
    /// The start fails if `dir` already has files.
    #[doc(hidden)]
    pub fn record_to(&mut self, dir: impl Into<PathBuf>) {
        self.record_dir = Some(dir.into());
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

        let pool = match &self.pool {
            Some(pool) => pool.clone(),
            None => self.pool.insert(HostPool::new()?).clone(),
        };

        // before the device starts, so a bad directory leaves nothing to tear down
        let recorder = self.record_dir.take().map(Recorder::start).transpose()?;

        match &mut self.backend {
            Backend::Replay { dir, mode } => {
                let source = ReplaySource::new(dir, *mode, pool)?;
                self.start_pipeline(source, recorder)
            }
            Backend::Device(device) => {
                // from here on a failure needs the stop commands
                self.state = State::Streaming;
                let started = device
                    .start_streaming()
                    .and_then(|()| UsbSource::new(device.usb.control_and_rgb_interface(), pool))
                    .and_then(|source| self.start_pipeline(source, recorder));
                if started.is_err()
                    && let Err(stop_err) = self.stop()
                {
                    warn!("cleanup after failed start also failed: {stop_err}")
                }
                started
            }
        }
    }

    fn start_pipeline(
        &mut self,
        source: impl PacketSource<Packet = JpegPacket>,
        recorder: Option<Recorder>,
    ) -> error::Result<FrameReceiver> {
        let (color_pipeline, frames) = match recorder {
            Some(recorder) => ColorPipeline::start(RecordingSource::new(source, recorder))?,
            None => ColorPipeline::start(source)?,
        };
        self.color_pipeline = Some(color_pipeline);
        self.state = State::Streaming;
        Ok(frames)
    }

    /// Stops the stream. The receiver from [`start`](Self::start) then
    /// returns [`RecvError::Disconnected`](crate::RecvError::Disconnected).
    /// Does nothing if not streaming.
    ///
    /// Returns the first error: the one that ended the stream early, such as
    /// the device being unplugged or a replay file that couldn't be read, or
    /// else one from the stop commands.
    pub fn stop(&mut self) -> error::Result<()> {
        if self.state != State::Streaming {
            debug!("not streaming, nothing to stop");
            return Ok(());
        }
        info!("stopping color stream");

        let mut stream_result = Ok(());
        if let Some(color_pipeline) = self.color_pipeline.take() {
            (self.last_stats, stream_result) = color_pipeline.stop();
        }

        // the pipeline has returned the usb transfers, so the device can stop
        let device_result = match &mut self.backend {
            Backend::Device(device) => device.stop_streaming(),
            Backend::Replay { .. } => Ok(()),
        };

        // only the device decides whether it's still streaming
        if device_result.is_ok() {
            self.state = State::Open;
            info!("color stream stopped");
        }
        stream_result.and(device_result)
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

        let result = match &mut self.backend {
            Backend::Device(device) => device.close(),
            Backend::Replay { .. } => Ok(()),
        };
        self.state = State::Closed;
        result
    }

    /// Packet and frame counts for the current stream, including drops, or
    /// for the last one if stopped.
    /// Zero before the first [`start`](Self::start), and reset on each start.
    pub fn stats(&self) -> StreamStats {
        self.color_pipeline
            .as_ref()
            .map_or(self.last_stats, ColorPipeline::stats)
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

impl Device {
    const STATUS_POLL_ATTEMPTS: u8 = 50;
    const STATUS_REGISTER: u32 = 0x090000;
    const STATUS_POLL_INTERVAL: Duration = Duration::from_millis(100);

    /// Sends the commands that start the color stream.
    fn start_streaming(&mut self) -> error::Result<()> {
        info!("starting color stream");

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
        info!("color stream started");

        Ok(())
    }

    /// Sends all the commands that stop the color stream, then reports the
    /// first error.
    fn stop_streaming(&mut self) -> error::Result<()> {
        let mut result = self
            .usb
            .set_ir_interface_enabled(false)
            .inspect_err(|e| warn!("disabling the ir interface failed while stopping: {e}"));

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
                .inspect_err(|e| warn!("{command:?} failed while stopping: {e}"));
            result = result.and(sent);
        }

        let disabled = self
            .usb
            .set_video_function_enabled(false)
            .inspect_err(|e| warn!("disabling the video function failed while stopping: {e}"));
        result = result.and(disabled);
        result
    }

    fn close(&mut self) -> error::Result<()> {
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

        info!("device closed");
        mode_on.and(mode_off).map(|_| ())
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    Open,
    Streaming,
    Closed,
}
