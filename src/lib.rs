//! A Rust driver for the Kinect v2 color camera, modeled on libfreenect2.
//!
//! ```no_run
//! use libfreenect2_rust::Kinect;
//!
//! let mut kinect = Kinect::open_default()?;
//! let frames = kinect.start()?;
//! for frame in &frames {
//!     println!("{}x{} seq {}", frame.width(), frame.height(), frame.sequence());
//!     # break;
//! }
//! kinect.stop()?;
//! kinect.close()?;
//! # Ok::<(), libfreenect2_rust::Error>(())
//! ```
//!
//! [`Replay`] plays back recorded packets through the same pipeline without a
//! Kinect, and also returns a [`FrameReceiver`].
#![warn(missing_docs)]

mod camera_params;
mod drop_counters;
mod error;
mod frame;
mod host_memory;
mod kinect;
#[cfg(feature = "cuda")]
mod nvjpeg;
mod protocol;
mod replay;
mod rgb;
mod usb;

pub use camera_params::ColorCameraParams;
pub use drop_counters::StreamStats;
pub(crate) use drop_counters::{DropPolicy, StreamCounters};
pub use error::{Error, Result, UsbError};
pub use frame::{Frame, FrameIntoIter, FrameIter, FrameReceiver, FrameTimings, RecvError};
pub use kinect::{Kinect, KinectInfo, list_kinects};
pub use replay::{Replay, ReplayMode};
