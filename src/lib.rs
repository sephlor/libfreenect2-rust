//! A Rust driver for the Kinect v2 color and depth cameras, modeled on
//! libfreenect2.
//!
//! ```no_run
//! use libfreenect2_rust::Kinect;
//!
//! let mut kinect = Kinect::open_default()?;
//! // color only; `start()` starts color and depth
//! let streams = kinect.start_streams(true, false)?;
//! let frames = streams.color.expect("color was started");
//! for frame in &frames {
//!     println!("{}x{} seq {}", frame.width(), frame.height(), frame.sequence());
//!     # break;
//! }
//! kinect.stop()?;
//! kinect.close()?;
//! # Ok::<(), libfreenect2_rust::Error>(())
//! ```
//!
//! [`Kinect::replay`] plays back recorded packets through the same pipeline
//! without a device, and returns the same receivers.
#![warn(missing_docs)]

mod camera_params;
mod depth;
mod drop_counters;
mod error;
mod frame;
mod host_memory;
mod kinect;
#[cfg(all(feature = "cuda", target_os = "linux"))]
mod nvjpeg;
mod pipeline;
mod protocol;
mod registration;
mod replay;
mod rgb;
mod usb;

pub use camera_params::{ColorCameraParams, IrCameraParams};
pub use depth::{DepthFrame, DepthFrameReceiver};
pub(crate) use drop_counters::StreamCounters;
pub use drop_counters::StreamStats;
pub use error::{Error, Result, UsbError};
pub use frame::{Frame, FrameIntoIter, FrameIter, FrameReceiver, FrameTimings, RecvError};
pub use kinect::{Kinect, KinectInfo, Streams, list_kinects};
pub use registration::{Registered, Registration};
pub use replay::ReplayMode;
