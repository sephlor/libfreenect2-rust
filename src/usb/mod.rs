//! USB access to the Kinect: discovery, open/reset, standard control requests,
//! and the color (bulk) and IR (isochronous) streams.

pub(crate) mod bulk_stream;
mod control;
mod device;
#[allow(dead_code)] // wired into Kinect in a later commit
pub(crate) mod iso_stream;
pub(crate) mod recorder;

use std::time::Duration;

pub(crate) use device::{DeviceHandle, find_kinects};
pub(crate) const TIMEOUT: Duration = Duration::from_secs(1);
