//! Turns a depth packet's raw measurements into IR and depth images on the
//! GPU, with the kernels in kernels/depth.cu.
//!
//! The same processing as [`CpuDepthProcessor`](super::CpuDepthProcessor),
//! with the same tables and parameters.
use std::ffi::c_void;
use std::sync::Arc;

use cuda_core::sys::CUdeviceptr;
use cuda_core::{Context, DeviceBuffer, Function, Module, Stream, launch_kernel_on_stream};

use crate::depth::parser::PACKET_SIZE;
use crate::depth::processor::Parameters;
use crate::depth::{DepthTables, HEIGHT, WIDTH};
use crate::error;

/// kernels/depth.cu, compiled by build.rs.
static KERNELS: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/depth.cubin"));

const PIXELS: usize = WIDTH * HEIGHT;
/// Threads per block, as in the C++. Each thread does one pixel.
const BLOCK_SIZE: u32 = 128;
const GRID_SIZE: u32 = PIXELS.div_ceil(BLOCK_SIZE as usize) as u32;

/// The kernels in kernels/depth.cu.
struct Kernels {
    stage1: Function,
    filter_stage1: Function,
    stage2: Function,
    stage2_for_edge_filter: Function,
    filter_stage2: Function,
}

impl Kernels {
    fn load(module: &Arc<Module>) -> error::Result<Self> {
        Ok(Self {
            stage1: module.load_function("stage1")?,
            filter_stage1: module.load_function("filter_stage1")?,
            stage2: module.load_function("stage2")?,
            stage2_for_edge_filter: module.load_function("stage2_for_edge_filter")?,
            filter_stage2: module.load_function("filter_stage2")?,
        })
    }
}

/// Processes depth packets into IR and depth images on the GPU.
///
/// Holds the loaded kernels, the lookup tables in device memory, and the
/// buffers it reuses between packets.
pub(crate) struct CudaDepthProcessor {
    enable_bilateral_filter: bool,
    enable_edge_filter: bool,
    stream: Arc<Stream>,
    /// Each kernel keeps the module loaded.
    kernels: Kernels,
    x_table: DeviceBuffer<f32>,
    z_table: DeviceBuffer<f32>,
    lut11to16: DeviceBuffer<i16>,
    trig_tables: [DeviceBuffer<[f32; 6]>; 3],
    /// The packet being processed.
    packet: DeviceBuffer<u8>,
    /// Per pixel, for each of the 3 frequencies: IR a, IR b, amplitude.
    m: DeviceBuffer<[f32; 9]>,
    /// `m` after the bilateral filter.
    m_filtered: DeviceBuffer<[f32; 9]>,
    /// Per pixel, false if the bilateral filter found an edge.
    max_edge_test: DeviceBuffer<bool>,
    /// Per pixel: raw depth, depth if it passed the max edge test, IR sum.
    depth_ir_sum: DeviceBuffer<[f32; 3]>,
    /// The output images.
    ir: DeviceBuffer<f32>,
    depth: DeviceBuffer<f32>,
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
            enable_bilateral_filter: true,
            enable_edge_filter: true,
            x_table: DeviceBuffer::from_host(&stream, &tables.x_table)?,
            z_table: DeviceBuffer::from_host(&stream, &tables.z_table)?,
            lut11to16: DeviceBuffer::from_host(&stream, &tables.lut11to16)?,
            trig_tables: [
                DeviceBuffer::from_host(&stream, trig0)?,
                DeviceBuffer::from_host(&stream, trig1)?,
                DeviceBuffer::from_host(&stream, trig2)?,
            ],
            packet: DeviceBuffer::zeroed(&stream, PACKET_SIZE)?,
            m: DeviceBuffer::zeroed(&stream, PIXELS)?,
            m_filtered: DeviceBuffer::zeroed(&stream, PIXELS)?,
            // all true, as without the bilateral filter
            max_edge_test: DeviceBuffer::from_host(&stream, &vec![true; PIXELS])?,
            depth_ir_sum: DeviceBuffer::zeroed(&stream, PIXELS)?,
            ir: DeviceBuffer::zeroed(&stream, PIXELS)?,
            depth: DeviceBuffer::zeroed(&stream, PIXELS)?,
            kernels: Kernels::load(&module)?,
            stream,
        })
    }

    /// `data` is a depth packet's 10 subpackets ([`PACKET_SIZE`] bytes).
    /// Writes IR amplitude and depth (mm, 0 where invalid), with row 0 at
    /// the top.
    #[cfg(test)]
    pub(crate) fn process(
        &mut self,
        data: &[u8],
        ir_out: &mut [f32],
        depth_out: &mut [f32],
    ) -> error::Result<()> {
        self.run(data)?;
        self.copy_to_host(ir_out, depth_out)
    }

    /// Processes `data`, a depth packet's 10 subpackets ([`PACKET_SIZE`]
    /// bytes), into IR and depth images in device memory, and waits until
    /// they're done. [`copy_to_host`](Self::copy_to_host) gets them.
    pub(crate) fn run(&mut self, data: &[u8]) -> error::Result<()> {
        self.stage1(data)?;

        let m = if self.enable_bilateral_filter {
            self.launch(
                &self.kernels.filter_stage1,
                [
                    self.m.cu_deviceptr(),
                    self.m_filtered.cu_deviceptr(),
                    self.max_edge_test.cu_deviceptr(),
                ],
            )?;
            &self.m_filtered
        } else {
            &self.m
        };

        if self.enable_edge_filter {
            self.launch(
                &self.kernels.stage2_for_edge_filter,
                [
                    m.cu_deviceptr(),
                    self.x_table.cu_deviceptr(),
                    self.z_table.cu_deviceptr(),
                    self.max_edge_test.cu_deviceptr(),
                    self.ir.cu_deviceptr(),
                    self.depth_ir_sum.cu_deviceptr(),
                ],
            )?;
            self.launch(
                &self.kernels.filter_stage2,
                [
                    self.depth_ir_sum.cu_deviceptr(),
                    self.max_edge_test.cu_deviceptr(),
                    self.depth.cu_deviceptr(),
                ],
            )?;
        } else {
            self.launch(
                &self.kernels.stage2,
                [
                    m.cu_deviceptr(),
                    self.x_table.cu_deviceptr(),
                    self.z_table.cu_deviceptr(),
                    self.ir.cu_deviceptr(),
                    self.depth.cu_deviceptr(),
                ],
            )?;
        }
        self.stream.synchronize()?;
        Ok(())
    }

    /// Copies the images from the last [`run`](Self::run) into `ir_out` and
    /// `depth_out`: IR amplitude and depth (mm, 0 where invalid), with row 0
    /// at the top.
    pub(crate) fn copy_to_host(
        &self,
        ir_out: &mut [f32],
        depth_out: &mut [f32],
    ) -> error::Result<()> {
        self.ir.copy_to_host(&self.stream, ir_out)?;
        self.depth.copy_to_host(&self.stream, depth_out)?;
        Ok(())
    }

    /// Uploads `data`, a depth packet's 10 subpackets ([`PACKET_SIZE`]
    /// bytes), and decodes its measurements into `m`.
    fn stage1(&mut self, data: &[u8]) -> error::Result<()> {
        self.packet.copy_from_host(&self.stream, data)?;
        let [trig0, trig1, trig2] = &self.trig_tables;
        self.launch(
            &self.kernels.stage1,
            [
                self.packet.cu_deviceptr(),
                self.lut11to16.cu_deviceptr(),
                self.z_table.cu_deviceptr(),
                trig0.cu_deviceptr(),
                trig1.cu_deviceptr(),
                trig2.cu_deviceptr(),
                self.m.cu_deviceptr(),
            ],
        )
    }

    /// Launches `kernel` on the stream with one thread per pixel. `args` are
    /// the kernel's parameters, all device pointers.
    fn launch<const N: usize>(
        &self,
        kernel: &Function,
        mut args: [CUdeviceptr; N],
    ) -> error::Result<()> {
        let mut params = args
            .each_mut()
            .map(|arg| std::ptr::from_mut(arg).cast::<c_void>());
        // SAFETY: every kernel takes only device pointers, and the callers
        // pass this processor's buffers in the kernel's parameter order.
        // Each kernel checks that its pixel index is in the image.
        unsafe {
            launch_kernel_on_stream(
                kernel,
                (GRID_SIZE, 1, 1),
                (BLOCK_SIZE, 1, 1),
                0,
                &self.stream,
                &mut params,
            )?;
        }
        Ok(())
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
    use std::path::PathBuf;
    use std::{env, fs};

    use super::*;
    use crate::depth::{CpuDepthProcessor, P0Tables};
    use crate::protocol::response::parse_ir_camera_params;
    use crate::{IrCameraParams, replay};

    /// Deterministic noise (xorshift32), so the tests see many different
    /// values.
    fn noise(len: usize, mut state: u32) -> Vec<u8> {
        (0..len)
            .map(|_| {
                state ^= state << 13;
                state ^= state >> 17;
                state ^= state << 5;
                state as u8
            })
            .collect()
    }

    /// Tables with lens distortion and noisy P0 tables.
    fn tables() -> DepthTables {
        let params = IrCameraParams {
            fx: 365.0,
            fy: 365.0,
            cx: 256.0,
            cy: 212.0,
            k1: 0.09,
            k2: -0.27,
            k3: 0.09,
            p1: 0.0,
            p2: 0.0,
        };
        let p0 = P0Tables::from_response(&noise(P0Tables::RESPONSE_SIZE, 1)).unwrap();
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
            assert_eq!(device.len(), PIXELS);
            assert_eq!(&device.to_host_vec(stream).unwrap(), host);
        }
    }

    /// Stage 1 does only exact arithmetic and correctly rounded sqrt, and
    /// build.rs turns off fused multiply-adds, so it matches the CPU bit
    /// for bit.
    #[test]
    fn stage1_matches_the_cpu() {
        let data = noise(PACKET_SIZE, 2);
        let cpu = CpuDepthProcessor::new(tables());
        let mut gpu = CudaDepthProcessor::new(&tables()).unwrap();

        gpu.stage1(&data).unwrap();
        let m = gpu.m.to_host_vec(&gpu.stream).unwrap();

        let mut saturated = 0;
        let mut mismatches = Vec::new();
        for y in 0..HEIGHT {
            for x in 0..WIDTH {
                let expected = cpu.process_pixel_stage1(x, y, &data);
                let got = m[y * WIDTH + x];
                if expected.map(f32::to_bits) != got.map(f32::to_bits) {
                    mismatches.push((x, y, expected, got));
                }
                saturated += expected.iter().filter(|&&v| v == 65535.0).count();
            }
        }
        assert!(
            mismatches.is_empty(),
            "{} pixels differ, first (x, y, cpu, gpu): {:?}",
            mismatches.len(),
            mismatches[0]
        );
        // the noise hits the saturated case too
        assert!(saturated > 0);
    }

    /// Runs both processors on `data` and checks they give the same images:
    /// IR exactly, depth within 0.01% (0.45 mm at 4.5 m), since CUDA's
    /// atan2f, logf and expf round differently from Rust's. Returns how many
    /// pixels have depth.
    fn assert_matches_cpu(
        cpu: &mut CpuDepthProcessor,
        gpu: &mut CudaDepthProcessor,
        data: &[u8],
    ) -> usize {
        let [mut cpu_ir, mut cpu_depth, mut gpu_ir, mut gpu_depth] =
            [(); 4].map(|_| vec![0.0; PIXELS]);
        cpu.process(data, &mut cpu_ir, &mut cpu_depth);
        gpu.process(data, &mut gpu_ir, &mut gpu_depth).unwrap();

        let ir_bits = |ir: &[f32]| ir.iter().map(|v| v.to_bits()).collect::<Vec<_>>();
        assert!(ir_bits(&cpu_ir) == ir_bits(&gpu_ir), "IR differs");

        let differ: Vec<_> = (0..PIXELS)
            .filter(|&i| {
                let (expected, got) = (cpu_depth[i], gpu_depth[i]);
                (expected - got).abs() > 1e-4 * expected.abs().max(1.0)
            })
            .map(|i| (i, cpu_depth[i], gpu_depth[i]))
            .collect();
        assert!(
            differ.is_empty(),
            "{} depth pixels differ, first few (index, cpu, gpu): {:?}",
            differ.len(),
            &differ[..differ.len().min(5)]
        );

        cpu_depth.iter().filter(|&&depth| depth > 0.0).count()
    }

    /// Every combination of (bilateral filter, edge filter).
    const FILTERS: [(bool, bool); 4] = [(false, false), (true, false), (false, true), (true, true)];

    /// Both processors, with the filters set as given.
    fn processors(
        tables: impl Fn() -> DepthTables,
        (bilateral, edge): (bool, bool),
    ) -> (CpuDepthProcessor, CudaDepthProcessor) {
        let cpu = CpuDepthProcessor::with_filters(tables(), bilateral, edge);
        let mut gpu = CudaDepthProcessor::new(&tables()).unwrap();
        gpu.enable_bilateral_filter = bilateral;
        gpu.enable_edge_filter = edge;
        (cpu, gpu)
    }

    #[test]
    fn process_matches_the_cpu() {
        let data = noise(PACKET_SIZE, 2);
        for filters in FILTERS {
            let (mut cpu, mut gpu) = processors(tables, filters);
            let with_depth = assert_matches_cpu(&mut cpu, &mut gpu, &data);
            // About 37k pixels get depth with no filters, 8k with only the
            // edge filter, but only about 65 with both: the bilateral filter
            // sees edges everywhere in noise, and the edge filter zeroes
            // them. process_matches_the_cpu_on_a_recording covers that case.
            assert!(with_depth > 0, "{filters:?}");
        }
    }

    /// Like [`process_matches_the_cpu`], on the first packets of the
    /// recording in the directory `DEPTH_RECORDING`.
    #[test]
    #[ignore = "needs a recording with depth: set DEPTH_RECORDING to its directory"]
    fn process_matches_the_cpu_on_a_recording() {
        let dir = PathBuf::from(env::var_os("DEPTH_RECORDING").expect("DEPTH_RECORDING"));
        let calibration = replay::read_calibration(&dir);
        let ir_params = calibration
            .ir_params
            .as_deref()
            .and_then(parse_ir_camera_params);
        let p0 = calibration
            .p0_tables
            .as_deref()
            .and_then(P0Tables::from_response);
        let (Some(ir_params), Some(p0)) = (ir_params, p0) else {
            panic!("{} has no depth calibration", dir.display());
        };

        let mut packets: Vec<PathBuf> = fs::read_dir(&dir)
            .unwrap()
            .map(|entry| entry.unwrap().path())
            .filter(|path| {
                path.file_name()
                    .and_then(|name| name.to_str())
                    .is_some_and(|name| name.starts_with("depth_") && name.ends_with(".bin"))
            })
            .collect();
        packets.sort();
        assert!(!packets.is_empty(), "no depth packets in {}", dir.display());

        for filters in FILTERS {
            let (mut cpu, mut gpu) = processors(|| DepthTables::new(&ir_params, &p0), filters);
            let mut with_depth = 0;
            for path in packets.iter().take(10) {
                let data = fs::read(path).unwrap();
                assert_eq!(data.len(), PACKET_SIZE, "{}", path.display());
                with_depth += assert_matches_cpu(&mut cpu, &mut gpu, &data);
            }
            assert!(with_depth > 0);
        }
    }
}
