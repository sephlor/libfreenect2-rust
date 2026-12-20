//! Turns a depth packet's raw measurements into IR and depth images on the
//! GPU, with the kernels in kernels/depth.cu.
//!
//! The same processing as [`CpuDepthProcessor`](super::CpuDepthProcessor),
//! with the same tables and parameters.
use std::sync::Arc;

use cuda_core::{Context, DeviceBuffer, Module, Stream};

use crate::depth::DepthTables;
use crate::depth::processor::Parameters;
use crate::error;

/// kernels/depth.cu, compiled by build.rs.
static KERNELS: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/depth.cubin"));

/// Processes depth packets into IR and depth images on the GPU.
///
/// Holds the loaded kernels and the lookup tables in device memory.
pub(crate) struct CudaDepthProcessor {
    stream: Arc<Stream>,
    module: Arc<Module>,
    x_table: DeviceBuffer<f32>,
    z_table: DeviceBuffer<f32>,
    lut11to16: DeviceBuffer<i16>,
    trig_tables: [DeviceBuffer<[f32; 6]>; 3],
}

impl CudaDepthProcessor {
    /// What this processor runs on, for
    /// [`Kinect::depth_processor`](crate::Kinect::depth_processor).
    pub(crate) const NAME: &str = "GPU (CUDA)";

    /// Loads the kernels on device 0 and uploads `tables` and the default
    /// parameters.
    pub(crate) fn new(tables: &DepthTables) -> error::Result<Self> {
        // device 0's primary context, the one the color decoder uses
        let context = Context::new(0)?;
        let stream = context.new_stream()?;
        let module = context.load_module_from_image(KERNELS)?;

        upload_params(&module, &Parameters::default())?;

        let [trig0, trig1, trig2] = &tables.trig_tables;
        Ok(Self {
            x_table: DeviceBuffer::from_host(&stream, &tables.x_table)?,
            z_table: DeviceBuffer::from_host(&stream, &tables.z_table)?,
            lut11to16: DeviceBuffer::from_host(&stream, &tables.lut11to16)?,
            trig_tables: [
                DeviceBuffer::from_host(&stream, trig0)?,
                DeviceBuffer::from_host(&stream, trig1)?,
                DeviceBuffer::from_host(&stream, trig2)?,
            ],
            stream,
            module,
        })
    }
}

/// Copies `params` into the kernels' `params` constant.
fn upload_params(module: &Arc<Module>, params: &Parameters) -> error::Result<()> {
    let (ptr, size) = module.get_global("params")?;
    assert_eq!(
        size,
        size_of::<Parameters>(),
        "DepthParams in kernels/depth.cu doesn't match Parameters"
    );
    // SAFETY: ptr has `size` bytes, checked above to be the size of
    // Parameters, which is repr(C) and all f32s, like DepthParams.
    unsafe {
        module.copy_bytes_to_device_global_sync(
            ptr,
            std::ptr::from_ref(params).cast::<u8>(),
            size,
        )?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::IrCameraParams;
    use crate::depth::{HEIGHT, P0Tables, WIDTH};

    fn tables() -> DepthTables {
        let params = IrCameraParams {
            fx: 365.0,
            fy: 365.0,
            cx: 256.0,
            cy: 212.0,
            k1: 0.0,
            k2: 0.0,
            k3: 0.0,
            p1: 0.0,
            p2: 0.0,
        };
        let p0 = P0Tables::from_response(&vec![0; P0Tables::RESPONSE_SIZE]).unwrap();
        DepthTables::new(&params, &p0)
    }

    #[test]
    fn loads_kernels_and_uploads_tables() {
        let tables = tables();
        let processor = CudaDepthProcessor::new(&tables).unwrap();
        let stream = &processor.stream;

        assert_eq!(
            processor.x_table.to_host_vec(stream).unwrap(),
            tables.x_table
        );
        assert_eq!(
            processor.z_table.to_host_vec(stream).unwrap(),
            tables.z_table
        );
        assert_eq!(
            processor.lut11to16.to_host_vec(stream).unwrap(),
            tables.lut11to16
        );
        for (device, host) in processor.trig_tables.iter().zip(&tables.trig_tables) {
            assert_eq!(device.len(), WIDTH * HEIGHT);
            assert_eq!(&device.to_host_vec(stream).unwrap(), host);
        }
    }
}
