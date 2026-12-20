#[cfg(all(feature = "cuda", target_os = "linux"))]
mod cuda;
mod frame;
mod parser;
mod pipeline;
mod process;
mod processor;
mod tables;

#[cfg(all(feature = "cuda", target_os = "linux"))]
pub(crate) use cuda::CudaDepthProcessor;
pub use frame::{DepthFrame, DepthFrameReceiver};
#[cfg(test)]
pub(crate) use parser::PACKET_SIZE;
pub(crate) use parser::{DepthPacket, DepthStreamParser};
pub(crate) use pipeline::{DepthPipeline, PROCESSOR_NAME};
pub(crate) use processor::CpuDepthProcessor;
pub(crate) use tables::{DepthTables, P0Tables};

/// Width of the IR and depth images.
pub(crate) const WIDTH: usize = 512;
/// Height of the IR and depth images.
pub(crate) const HEIGHT: usize = 424;
