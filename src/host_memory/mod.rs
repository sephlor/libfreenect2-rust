//! Host memory for JPEG packets: pinned through CUDA when the `cuda` feature
//! is on, plain heap memory otherwise. Both backends expose the same API.
#[cfg(all(feature = "cuda", target_os = "linux"))]
mod cuda;
#[cfg(all(feature = "cuda", target_os = "linux"))]
pub(crate) use cuda::HostBuffer;
#[cfg(all(feature = "cuda", target_os = "linux"))]
pub(crate) use cuda::HostPool;

#[cfg(not(all(feature = "cuda", target_os = "linux")))]
mod heap;
#[cfg(not(all(feature = "cuda", target_os = "linux")))]
pub(crate) use heap::HostBuffer;
#[cfg(not(all(feature = "cuda", target_os = "linux")))]
pub(crate) use heap::HostPool;
