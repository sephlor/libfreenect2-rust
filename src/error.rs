/// Errors returned by this crate.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum Error {
    /// An OS-level IO error, such as failing to spawn a thread.
    #[error("IO error: {0}")]
    Io(#[from] std::io::Error),

    /// A USB call failed.
    #[error("USB error: {0}")]
    Usb(#[source] UsbError),

    /// A CUDA driver call failed.
    #[cfg(all(feature = "cuda", target_os = "linux"))]
    #[error("CUDA driver error: {0}")]
    CudaDriver(#[from] cuda_core::DriverError),

    /// CUDA device setup failed.
    #[cfg(all(feature = "cuda", target_os = "linux"))]
    #[error("CUDA device error: {0}")]
    CudaDevice(#[from] cuda_async::error::DeviceError),

    /// An nvJPEG call returned this non-success status.
    #[cfg(all(feature = "cuda", target_os = "linux"))]
    #[error("nvJPEG call failed with status {0}")]
    NvJpeg(std::ffi::c_int),

    /// The decode output buffer is smaller than the image.
    #[cfg(all(feature = "cuda", target_os = "linux"))]
    #[error("decode output buffer too small: need {needed} bytes, got {got}")]
    OutputTooSmall {
        /// Bytes the image needs.
        needed: usize,
        /// Bytes the buffer has.
        got: usize,
    },

    /// No Kinect is connected.
    #[error("no Kinect device found")]
    NoDevice,

    /// No connected Kinect has this serial number.
    #[error("no Kinect found with serial number {serial}")]
    DeviceNotFound {
        /// The serial number that was asked for.
        serial: String,
    },

    /// The Kinect didn't report a USB serial number.
    #[error("Kinect has no USB serial number")]
    NoSerialNumber,

    /// A command response was shorter than expected.
    #[error("response too short: expected at least {expected} bytes, got {got}")]
    ResponseTooShort {
        /// Minimum expected length.
        expected: usize,
        /// Length received.
        got: usize,
    },

    /// A command wasn't fully sent.
    #[error("short write: expected to send {expected} bytes, sent {got}")]
    ShortWrite {
        /// Bytes that should have been sent.
        expected: usize,
        /// Bytes actually sent.
        got: usize,
    },

    /// The device sent its completion message before the response data.
    #[error("received response complete before the response data")]
    PrematureResponseComplete,

    /// The device's completion message was missing or malformed.
    #[error("missing or malformed response complete")]
    MissingResponseComplete,

    /// The device has been closed.
    #[error("device closed")]
    DeviceClosed,

    /// `start` was called while already streaming.
    #[error("already streaming, if this is a mistake an earlier stop call may have failed")]
    AlreadyStreaming,

    /// [`Kinect::start_streams`](crate::Kinect::start_streams) was asked to
    /// start no streams.
    #[error("no streams to start, enable color or depth")]
    NoStreams,

    /// Starting the depth stream needs the IR camera params and P0 tables,
    /// and they couldn't be read when the device was opened, or a replayed
    /// recording doesn't have them.
    #[error("no depth calibration: not read at open (see the log) or not in the recording")]
    MissingDepthCalibration,

    /// A frame passed to [`Registration::apply`](crate::Registration::apply)
    /// has the wrong size.
    #[error("frame is {got:?}, expected {expected:?} (width, height)")]
    FrameSize {
        /// Expected width and height.
        expected: (usize, usize),
        /// Width and height of the frame.
        got: (usize, usize),
    },

    /// The decode thread stopped before it was ready.
    #[error("decoder setup failed")]
    DecoderSetup,

    /// The depth thread stopped before it was ready.
    #[error("depth processor setup failed")]
    DepthProcessorSetup,

    /// A pipeline thread panicked. The panic message is printed by the
    /// panic hook.
    #[error("{0} thread panicked")]
    ThreadPanicked(&'static str),
}

/// `Result` with this crate's [`Error`].
pub type Result<T> = std::result::Result<T, Error>;

/// A USB failure. Opaque so the USB library isn't part of the public API.
#[derive(Debug, thiserror::Error)]
#[error(transparent)]
pub struct UsbError(UsbErrorKind);

#[derive(Debug, thiserror::Error)]
enum UsbErrorKind {
    #[error(transparent)]
    Usb(#[from] nusb::Error),

    #[error("transfer failed: {0}")]
    Transfer(#[from] nusb::transfer::TransferError),
}

#[doc(hidden)]
impl From<nusb::Error> for Error {
    fn from(e: nusb::Error) -> Self {
        Error::Usb(UsbError(e.into()))
    }
}

#[doc(hidden)]
impl From<nusb::transfer::TransferError> for Error {
    fn from(e: nusb::transfer::TransferError) -> Self {
        Error::Usb(UsbError(e.into()))
    }
}
