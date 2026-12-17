// Built up over several commits and wired into Kinect at the end.
#![allow(dead_code, unused_imports)]

mod parser;
mod processor;
mod tables;

pub(crate) use parser::{DepthPacket, DepthStreamParser};
pub(crate) use processor::CpuDepthProcessor;
pub(crate) use tables::{DepthTables, P0Tables};

/// Width of the IR and depth images.
pub(crate) const WIDTH: usize = 512;
/// Height of the IR and depth images.
pub(crate) const HEIGHT: usize = 424;
