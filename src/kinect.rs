use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::thread::sleep;
use std::time::Duration;

use log::{debug, error, info, warn};
use nusb::DeviceInfo;

use crate::camera_params::{ColorCameraParams, IrCameraParams};
use crate::depth::{DepthPacket, DepthPipeline, DepthTables, P0Tables};
use crate::error::{self, Error};
use crate::host_memory::HostPool;
use crate::pipeline::PacketSource;
use crate::protocol::{Command, CommandTransaction, response};
use crate::registration::Registration;
use crate::replay::ReplaySource;
use crate::rgb::{ColorPipeline, JpegPacket};
use crate::usb::bulk_stream::UsbSource;
use crate::usb::iso_stream::IsoSource;
use crate::usb::recorder::{CalibrationResponses, Recorder, RecordingSource};
use crate::usb::{self, DeviceHandle};
use crate::{DepthFrameReceiver, FrameReceiver, ReplayMode, StreamStats};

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
/// While streaming, it owns a pipeline for each stream started, each with
/// two threads: one that reads packets from USB or the recording, and one
/// that decodes (color) or processes (depth) them. [`stop`](Self::stop)
/// waits for all of them before sending the device its stop commands.
/// Dropping it closes the device, stopping the streams first if needed.
#[derive(Debug)]
pub struct Kinect {
    backend: Backend,
    state: State,
    color_pipeline: Option<ColorPipeline>,
    depth_pipeline: Option<DepthPipeline>,
    pool: Option<HostPool>,
    last_stats: StreamStats,
    last_depth_stats: StreamStats,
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
    p0_tables: Option<P0Tables>,
    /// Saved with each recording, for [`Kinect::replay`].
    calibration: CalibrationResponses,
}

impl Kinect {
    fn new(backend: Backend) -> Self {
        Self {
            backend,
            state: State::Open,
            color_pipeline: None,
            depth_pipeline: None,
            pool: None,
            last_stats: StreamStats::default(),
            last_depth_stats: StreamStats::default(),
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

    /// A [`Registration`] between this Kinect's depth and color cameras, or
    /// `None` if either camera's parameters couldn't be read or this is a
    /// replay.
    pub fn registration(&self) -> Option<Registration> {
        Some(Registration::new(
            self.ir_camera_params()?,
            self.color_camera_params()?,
        ))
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
        let p0_bytes = tx.execute(&Command::read_p0_tables());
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
        let ir_params_bytes = ir_params_bytes?;
        let ir_camera_params = response::parse_ir_camera_params(&ir_params_bytes);
        if ir_camera_params.is_none() {
            warn!("failed to read IR camera params");
        }
        let p0_bytes = p0_bytes?;
        let p0_tables = P0Tables::from_response(&p0_bytes);
        if p0_tables.is_none() {
            warn!("failed to read P0 tables");
        }
        let params_bytes = params_bytes?;
        let color_camera_params = response::parse_color_camera_params(&params_bytes);
        if color_camera_params.is_none() {
            warn!("failed to read color camera params");
        }
        // only kept when they parsed, so a replay never gets one that doesn't
        let calibration = CalibrationResponses {
            ir_params: ir_camera_params.is_some().then_some(ir_params_bytes),
            p0_tables: p0_tables.is_some().then_some(p0_bytes),
            color_params: color_camera_params.is_some().then_some(params_bytes),
        };

        let device = Device {
            usb,
            tx,
            serial,
            firmware,
            color_camera_params,
            ir_camera_params,
            p0_tables,
            calibration,
        };
        Ok(Self::new(Backend::Device(Box::new(device))))
    }

    /// Plays back packets recorded with `record_to` from `dir`, through the
    /// same pipeline as a device. Nothing is read until
    /// [`start_streams`](Self::start_streams), and the receivers it returns
    /// end after the last recorded frame. Only color can be replayed.
    pub fn replay(dir: impl Into<PathBuf>, mode: ReplayMode) -> Self {
        Self::new(Backend::Replay {
            dir: dir.into(),
            mode,
        })
    }

    /// Dev tool: saves the raw packets of the streams the next
    /// [`start`](Self::start) or [`start_streams`](Self::start_streams)
    /// starts, with when each arrived and the camera calibration, to `dir`
    /// for [`replay`](Self::replay). Applies to that one start only. The
    /// start fails if `dir` already has files.
    #[doc(hidden)]
    pub fn record_to(&mut self, dir: impl Into<PathBuf>) {
        self.record_dir = Some(dir.into());
    }

    /// Starts the color and depth streams, like libfreenect2's `start`. Same
    /// as [`start_streams(true, true)`](Self::start_streams), so both of the
    /// returned [`Streams`] are `Some`.
    pub fn start(&mut self) -> error::Result<Streams> {
        self.start_streams(true, true)
    }

    /// Starts the color and/or depth streams, like libfreenect2's
    /// `startStreams`, and returns a receiver for each one started.
    ///
    /// Color decodes on the GPU with the `cuda` feature, otherwise on the
    /// CPU. Depth is processed on the CPU, and needs the IR camera params and
    /// P0 tables read at open. On error nothing is left running.
    pub fn start_streams(&mut self, color: bool, depth: bool) -> error::Result<Streams> {
        match self.state {
            State::Closed => return Err(Error::DeviceClosed),
            State::Streaming => return Err(Error::AlreadyStreaming),
            State::Open => {}
        }
        if !color && !depth {
            return Err(Error::NoStreams);
        }
        info!("starting streams: color {color}, depth {depth}");

        // Everything that can fail before the device starts, so a failure
        // here leaves nothing to tear down.
        let depth_tables = depth.then(|| self.depth_tables()).transpose()?;
        let pool = if color {
            Some(match &self.pool {
                Some(pool) => pool.clone(),
                None => self.pool.insert(HostPool::new()?).clone(),
            })
        } else {
            None
        };
        let recorder = match self.record_dir.take() {
            Some(dir) => Some(Arc::new(Recorder::start(
                dir,
                self.calibration_responses(),
            )?)),
            None => None,
        };

        // from here on a failure needs stop, for the device's stop commands
        self.state = State::Streaming;
        let started = match &mut self.backend {
            Backend::Replay { dir, mode } => start_replay(dir, *mode, pool, recorder),
            Backend::Device(device) => device.start_pipelines(pool, depth_tables, recorder),
        };
        match started {
            Ok(Pipelines { color, depth }) => {
                let (color_pipeline, color_frames) = color.unzip();
                let (depth_pipeline, depth_frames) = depth.unzip();
                self.color_pipeline = color_pipeline;
                self.depth_pipeline = depth_pipeline;
                Ok(Streams {
                    color: color_frames,
                    depth: depth_frames,
                })
            }
            Err(e) => {
                // any pipeline that did start has dropped, which stopped it
                if let Err(stop_err) = self.stop() {
                    warn!("cleanup after failed start also failed: {stop_err}")
                }
                Err(e)
            }
        }
    }

    /// The raw calibration responses read at open, saved with a recording.
    /// A replay has none.
    fn calibration_responses(&self) -> &CalibrationResponses {
        static NONE: CalibrationResponses = CalibrationResponses {
            ir_params: None,
            p0_tables: None,
            color_params: None,
        };
        self.device().map_or(&NONE, |device| &device.calibration)
    }

    /// The tables the depth processor needs, built from the calibration
    /// read at open.
    fn depth_tables(&self) -> error::Result<DepthTables> {
        let device = self.device().ok_or(Error::MissingDepthCalibration)?;
        let (Some(ir_params), Some(p0_tables)) = (&device.ir_camera_params, &device.p0_tables)
        else {
            return Err(Error::MissingDepthCalibration);
        };
        Ok(DepthTables::new(ir_params, p0_tables))
    }

    /// Stops the streams. The receivers from [`start`](Self::start) or
    /// [`start_streams`](Self::start_streams) then return
    /// [`RecvError::Disconnected`](crate::RecvError::Disconnected). Does
    /// nothing if not streaming.
    ///
    /// Returns the first error: one that ended a stream early, such as the
    /// device being unplugged or a replay file that couldn't be read, or
    /// else one from the stop commands.
    pub fn stop(&mut self) -> error::Result<()> {
        if self.state != State::Streaming {
            debug!("not streaming, nothing to stop");
            return Ok(());
        }
        info!("stopping streams");

        let mut stream_result = Ok(());
        if let Some(color_pipeline) = self.color_pipeline.take() {
            (self.last_stats, stream_result) = color_pipeline.stop();
        }
        if let Some(depth_pipeline) = self.depth_pipeline.take() {
            let depth_result;
            (self.last_depth_stats, depth_result) = depth_pipeline.stop();
            stream_result = stream_result.and(depth_result);
        }

        // the pipelines have returned the usb transfers, so the device can stop
        let device_result = match &mut self.backend {
            Backend::Device(device) => device.stop_streaming(),
            Backend::Replay { .. } => Ok(()),
        };

        // only the device decides whether it's still streaming
        if device_result.is_ok() {
            self.state = State::Open;
            info!("streams stopped");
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

    /// Like [`stats`](Self::stats), for the depth stream: packets from the
    /// IR endpoint, and frames from the depth processor.
    pub fn depth_stats(&self) -> StreamStats {
        self.depth_pipeline
            .as_ref()
            .map_or(self.last_depth_stats, DepthPipeline::stats)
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

    /// Sends the start commands, then starts a pipeline for each stream
    /// asked for: color if `pool` is given, depth if `depth_tables` is.
    ///
    /// Each source is made just before its pipeline starts, so its transfers
    /// are read from as soon as they're queued. IR transfers left unread
    /// through the color pipeline's CUDA setup make the IR interface fail to
    /// stop later.
    fn start_pipelines(
        &mut self,
        pool: Option<HostPool>,
        depth_tables: Option<DepthTables>,
        recorder: Option<Arc<Recorder>>,
    ) -> error::Result<Pipelines> {
        self.start_streaming()?;
        let color = pool
            .map(|pool| {
                let source = UsbSource::new(self.usb.control_and_rgb_interface(), pool)?;
                start_color(source, recorder.clone())
            })
            .transpose()?;
        // after start_streaming, which switches the IR interface to the alt
        // setting with the iso endpoint
        let depth = depth_tables
            .map(|tables| start_depth(IsoSource::new(self.usb.ir_interface())?, tables, recorder))
            .transpose()?;
        Ok(Pipelines { color, depth })
    }

    /// Sends the commands that start the color and depth streams.
    fn start_streaming(&mut self) -> error::Result<()> {
        info!("sending start commands");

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
        info!("start commands sent");

        Ok(())
    }

    /// Sends all the commands that stop the streams, then reports the first
    /// error.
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

/// The pipelines of the streams started, with their receivers.
struct Pipelines {
    color: Option<(ColorPipeline, FrameReceiver)>,
    depth: Option<(DepthPipeline, DepthFrameReceiver)>,
}

/// Starts the color pipeline on `source`, saving its packets with
/// `recorder` if there is one.
fn start_color(
    source: impl PacketSource<Packet = JpegPacket>,
    recorder: Option<Arc<Recorder>>,
) -> error::Result<(ColorPipeline, FrameReceiver)> {
    match recorder {
        Some(recorder) => ColorPipeline::start(RecordingSource::new(source, recorder)),
        None => ColorPipeline::start(source),
    }
}

/// Like [`start_color`], for the depth pipeline.
fn start_depth(
    source: impl PacketSource<Packet = DepthPacket>,
    tables: DepthTables,
    recorder: Option<Arc<Recorder>>,
) -> error::Result<(DepthPipeline, DepthFrameReceiver)> {
    match recorder {
        Some(recorder) => DepthPipeline::start(RecordingSource::new(source, recorder), tables),
        None => DepthPipeline::start(source, tables),
    }
}

/// Starts the color pipeline of a replay if `pool` is given. A replay has no
/// depth calibration, so no depth stream.
fn start_replay(
    dir: &Path,
    mode: ReplayMode,
    pool: Option<HostPool>,
    recorder: Option<Arc<Recorder>>,
) -> error::Result<Pipelines> {
    let color = pool
        .map(|pool| start_color(ReplaySource::new(dir, mode, pool)?, recorder))
        .transpose()?;
    Ok(Pipelines { color, depth: None })
}

/// The receivers for the streams started by [`Kinect::start_streams`],
/// `None` for a stream that wasn't asked for.
#[derive(Debug)]
#[non_exhaustive]
pub struct Streams {
    /// Color frames.
    pub color: Option<FrameReceiver>,
    /// IR and depth frames.
    pub depth: Option<DepthFrameReceiver>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    Open,
    Streaming,
    Closed,
}
