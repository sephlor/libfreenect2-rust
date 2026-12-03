//! USB access to the Kinect: discovery, open/reset, and standard control requests.

pub(crate) mod bulk_stream;
mod bulk_stream_replay;
mod control;
mod device;

use std::time::Duration;

pub use bulk_stream_replay::Replay;
pub(crate) use device::{DeviceHandle, find_kinects};
pub(crate) const TIMEOUT: Duration = Duration::from_secs(1);
