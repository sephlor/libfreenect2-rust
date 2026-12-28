# libfreenect2-rust

[![CI](https://github.com/sephlor/libfreenect2-rust/actions/workflows/ci.yml/badge.svg?branch=depth-nusb-paroga-iso)](https://github.com/sephlor/libfreenect2-rust/actions/workflows/ci.yml)

A Rust driver for the Kinect v2, modeled on the C++ [libfreenect2](https://github.com/OpenKinect/libfreenect2). It speaks the device's USB protocol directly, decodes 1920×1080 video (on the GPU with nvJPEG on Linux, on the CPU on macOS), and hands out frames through a small, safe API. It also streams IR and depth from the time-of-flight sensor over isochronous USB, processed with CUDA on Linux and on the CPU on macOS. Like libfreenect2, `start()` runs both streams, `start_streams(color, depth)` picks, and `Registration` maps depth onto color.

> This is the `depth-nusb-paroga-iso` branch. [`main`](https://github.com/sephlor/libfreenect2-rust) is color only, because depth needs isochronous USB support that `nusb` hasn't released. Until it does, this branch uses [a fork](https://github.com/sephlor/nusb/tree/paroga-iso) that implements the API proposed in [PR #263](https://github.com/kevinmehall/nusb/pull/263).

![Pose skeletons drawn over live Kinect v2 color video](https://github.com/user-attachments/assets/df8f65c4-3f5b-4937-9e0c-4b8b4ef560cc)

*[Pose estimation example](examples/pose.rs) using ONNX Runtime, drawn over the live Kinect v2 color stream.*

## Highlights

- **USB protocol in Rust:** device discovery, reset and recovery, the command protocol, and continuous bulk streaming on top of [`nusb`](https://crates.io/crates/nusb).
- **GPU decode through hand-written FFI:** a minimal nvJPEG binding with a safe wrapper. Lifetimes stop a decoder state from outliving its library handle, and buffer sizes are checked before anything reaches C.
- **Pinned host memory from a CUDA memory pool:** compressed frames are assembled in page-locked buffers that return to the pool when dropped. This depends on a method in an [unmerged PR to NVIDIA's cuda-rust](https://github.com/NVIDIA/cuda-rust/pull/1803).
- **Depth on the GPU:** isochronous USB through [a fork of `nusb`](https://github.com/sephlor/nusb/tree/paroga-iso), and a port of libfreenect2's CPU depth processor whose output matches the C++ on live packets to float rounding. On Linux with the `cuda` feature, the same processing runs as CUDA kernels compiled at build time; they match the CPU port, IR exactly and depth within 0.01%.
- **Registration:** a port of libfreenect2's depth-to-color mapping that gives the color seen by each depth pixel and the depth under each color pixel, bit-identical to the C++ on live frames.
- **No frame backlog:** every handoff between threads holds at most one item, and a newer item replaces a waiting one. A slow consumer always gets the newest frame, without building up a queue or stalling USB.
- **Record and replay:** save a session's color and depth packets to disk, with when each arrived and the camera calibration, then play them back through the same decoder and depth processor without a Kinect, either at the recorded pace or as fast as possible for benchmarking.
- **Works without an NVIDIA GPU:** on macOS, or with the `cuda` feature off, it uses heap buffers and CPU decoding with [`zune-jpeg`](https://crates.io/crates/zune-jpeg) (works much faster in `--release` mode).
- **Small public API:** no USB, CUDA or channel types leak into it.

## Usage

```rust
use libfreenect2_rust::Kinect;

fn main() -> libfreenect2_rust::Result<()> {
    let mut kinect = Kinect::open_default()?;
    // color and depth; start_streams(true, false) for color only
    let streams = kinect.start()?;
    let frames = streams.color.expect("start() starts color");

    for frame in frames.iter().take(100) {
        println!("{}x{} seq {}", frame.width(), frame.height(), frame.sequence());
    }

    kinect.stop()?;
    kinect.close()
}
```

Frames are packed RGB and carry the device's timestamp, exposure, gain and gamma. `frame.timings()` returns a `FrameTimings` with the `Instant` the frame passed each stage (packet complete, decode start and end, taken by the app), plus helpers like `decode()`, `latency()` and `frame_wait()`. `FrameReceiver` also has `recv`, `recv_timeout` and `try_recv`. `streams.depth` is a `DepthFrameReceiver` (a `FrameReceiver<DepthFrame>`), whose frames carry 512×424 `f32` images: `ir()`, and `depth()` in millimeters with 0 where there's no valid measurement. `kinect.stats()` and `kinect.depth_stats()` return a `StreamStats` with how many packets and frames each stream produced and how many it dropped. Dropping a `Kinect` stops and closes it.

`kinect.registration()` returns a `Registration` built from both cameras' parameters. `registration.apply(&color_frame, &depth_frame)` pairs a color and a depth frame and returns a `Registered` with:

- `undistorted()`: depth with lens distortion removed, 512×424, mm.
- `registered()`: the color each depth pixel sees, 512×424 RGB, black where the color camera's view is blocked.
- `big_depth()`: depth projected onto the color image, 1920×1080, mm, infinity where there's none. A color pixel's depth, such as a pose keypoint's, is `big_depth()[y * 1920 + x]`.

`registration.point_xyz(undistorted, row, col)` turns an undistorted pixel into a 3D point in meters, and `color_pixel(x, y, z)` maps one depth pixel. The cameras aren't synchronized, so pair frames taken close together.

`Kinect::replay` plays back a recording through the same pipelines and returns the same receivers, which end after the last frame:

```rust
use libfreenect2_rust::{Kinect, ReplayMode};

let mut replay = Kinect::replay("output/recordings/1765000000", ReplayMode::Benchmark);
let streams = replay.start_streams(true, replay.has_depth())?;
let frames = streams.color.unwrap();
for frame in &frames {
    println!("seq {} decoded in {:?}", frame.sequence(), frame.timings().decode());
}
replay.stop()?;
println!("{}", replay.stats());
```

`replay.has_depth()` says whether the recording has depth: its calibration and depth packets. `registration()`, the camera params and `depth_stats()` work as on a device, from the recorded calibration.

`ReplayMode::Live` (the default) sends each packet when it arrived in the recording, so color and depth stay as far apart as they were, and like the device keeps only the newest packet and frame. Recordings from before depth was recorded play at 30 fps. `ReplayMode::Benchmark` sends as fast as possible and waits instead of dropping, so every frame is delivered and the drop counts stay at zero. Each stream is read by its own source thread, so a benchmark delivers every frame of a stream as long as that stream's receiver is drained, but an app that wants both should drain both at once.

A recording directory holds `packet_<sequence>.jpeg` for color, `depth_<sequence>.bin` for depth (the 10 raw subpackets, about 3 MB each, so about 90 MB/s), `index.csv` with each packet's stream, sequence, device timestamp and arrival time in microseconds since the recording started, and the raw calibration responses `ir_params.bin`, `p0_tables.bin` and `color_params.bin`.

## How it works

```mermaid
flowchart TD
    K["Kinect v2"] -->|"USB 3 bulk, 20 × 16 KiB transfers in flight"| U
    subgraph src["source thread"]
        U["Receive chunks"] --> P["Parse and reassemble JPEG<br/>in pinned host memory"]
    end
    P -->|"one slot, newest wins"| D
    subgraph dec["decode thread"]
        D["nvJPEG decode on the GPU<br/>(zune-jpeg without cuda)"] --> C["Copy RGB to host"]
    end
    C -->|"one slot, newest wins"| A["Application code with FrameReceiver"]
    K -->|"USB 3 isochronous, 60 × 8 packets in flight"| UI
    subgraph srcir["depth-source thread"]
        UI["Receive iso packets"] --> PI["Reassemble the 10 subpackets<br/>of a depth packet"]
    end
    PI -->|"one slot, newest wins"| DP
    subgraph depth["depth thread"]
        DP["CUDA depth processor:<br/>IR and depth images<br/>(CPU without cuda)"]
    end
    DP -->|"one slot, newest wins"| A2["Application code with DepthFrameReceiver"]
```

The source thread calls a `PacketSource`: the USB endpoint for a device, or the recorded files for a replay. With `record_to`, the color and depth source threads also hand each packet to one recorder thread that writes it to disk and skips packets if the disk falls behind, so they never wait on it. A replay's two sources pace themselves from a start time they share, set when the first packet of either is sent. In `ReplayMode::Benchmark` every slot waits instead of replacing.

The depth stream has its own pipeline of the same shape, fed by the IR endpoint's isochronous transfers. The two streams are independent after the start commands. On a GB10 the CUDA depth processor takes about 0.5 ms per frame, plus 0.1 ms to copy the images to the host, so depth keeps up with the sensor's 30 fps. The CPU processor takes about 42 ms in release, so without CUDA depth runs at about 22 fps and the depth handoff drops the packets in between.

`Kinect` owns a pipeline per stream, each with its two threads. `stop` stops each pipeline's source thread, then its decode or depth thread, waits for all of them, and returns the first error any one hit. Dropping the `Kinect` does the same, so no thread is left running. When the source ends by itself, such as at the end of a replay or when the device is unplugged, the threads finish in turn and the `FrameReceiver` reports `Disconnected` after its last frame.

| Module | Job |
|---|---|
| [`usb`](src/usb) | Find, reset and open the device; control requests; the bulk (color) and isochronous (depth) packet sources; recording packets to disk |
| [`protocol`](src/protocol) | Encode commands, run transactions, parse responses |
| [`rgb`](src/rgb) | Reassemble JPEG frames from bulk chunks ([packet format](docs/rgb-packet-format.md)); the color pipeline and the GPU and CPU decode loops |
| [`depth`](src/depth) | Reassemble depth packets from iso packets; lookup tables; the CPU and CUDA depth processors; the depth pipeline and `DepthFrame` |
| [`kernels`](kernels) | The CUDA depth kernels, compiled by `build.rs` |
| [`pipeline`](src/pipeline) | What pipelines share: the `PacketSource` trait and source thread loop, and the one-slot mailbox between threads |
| [`host_memory`](src/host_memory) | Pinned CUDA pool or plain heap, behind the same interface |
| [`nvjpeg`](src/nvjpeg) | Raw bindings and the safe wrapper |
| [`frame`](src/frame.rs) | `Frame`, `FrameTimings` and `FrameReceiver`, generic over the frame type |
| [`camera_params`](src/camera_params.rs) | `ColorCameraParams` and `IrCameraParams`, read from the device on open |
| [`drop_counters`](src/drop_counters.rs) | Packet and frame counters, and the public `StreamStats` |
| [`kinect`](src/kinect.rs) | Device and replay lifecycle, the public `Kinect` type, and the `Streams` that `start` returns |
| [`registration`](src/registration.rs) | The public `Registration`, mapping between the depth and color cameras |
| [`replay`](src/replay.rs) | Reading recorded packets, and the public `ReplayMode` |

## Design notes

- **Reset on open.** If a previous process died mid-transaction, the Kinect can ignore commands until it's replugged. Opening the device resets it, waits for it to re-enumerate, then finds it again by serial number. That costs about a second.
- **Each USB source starts right before its pipeline.** The IR endpoint's transfers are queued only once the color pipeline's CUDA setup is done, so they're read as soon as they complete. Left unread through that setup, the IR interface failed to stop later.
- **Setup errors surface early.** The USB endpoint is claimed, the decode thread reports that its CUDA context and nvJPEG handle are ready, and the depth thread that its kernels and tables are loaded, before `start` returns, so a source or decoder that can't start is an error from `start` instead of a stream with no frames.
- **Shutdown order matters.** The source thread stops first, and the USB transfers are cancelled and drained before the stop commands go out. If one stop command fails, the rest are still sent and the first error is returned.
- **The simple nvJPEG call is enough.** On a 1920×1080 Kinect frame (50 decodes, NVIDIA GB10, nvJPEG 13.3), `nvjpegDecode` takes about 1.9 ms per frame, the same as the more complex decoupled API at its fastest setting. The decoupled API's default takes about 6 ms.

## Getting started

You need a Kinect v2 with its USB/power adapter, a USB 3 port, and a recent stable Rust toolchain. Developed on Linux, and tested streaming color and depth together on both Linux and macOS (see [Tested on](#tested-on)).

**USB permissions** (Linux only). Create `/etc/udev/rules.d/90-kinect2.rules`, then replug the device:

```
SUBSYSTEM=="usb", ATTR{idVendor}=="045e", ATTR{idProduct}=="02c4", MODE="0666"
SUBSYSTEM=="usb", ATTR{idVendor}=="045e", ATTR{idProduct}=="02d8", MODE="0666"
```

**On Linux with an NVIDIA GPU** (the default). Needs CUDA 13 with nvJPEG and nvcc, and libclang. Set `CUDA_HOME` if CUDA isn't in `/usr/local/cuda`. The depth kernels are compiled for the GB10 (`sm_121`); set `CUDA_ARCH` for another GPU, such as `CUDA_ARCH=sm_89`.

```sh
cargo run --release --example view
```

**On macOS**, the same command works without CUDA: the `cuda` feature only takes effect on Linux.

**On Linux without an NVIDIA GPU:**

```sh
cargo run --release --no-default-features --example view
```

| Example | What it does |
|---|---|
| [`view`](examples/view.rs) | Color, IR, depth and the color registered to depth in one OpenGL window, laid out like libfreenect2's Protonect (Esc to exit). `--no-color` or `--no-depth` turns a stream off. `--record SECS` saves the packets of the streams shown to `output/recordings/<unix seconds>/` for `SECS` seconds, then stops. Use `--release`, especially without CUDA, where depth is processed on the CPU |
| [`info`](examples/info.rs) | Prints serial number, firmware version and color and IR camera parameters |
| [`pose`](examples/pose.rs) | Pose estimation with a YOLO pose model, drawn over the video. Runs ONNX Runtime directly, with hand-written preprocessing, decoding of the output and NMS. Uses the CUDA execution provider on Linux and CoreML on macOS, falling back to CPU. `pose [MODEL]`, defaulting to `~/dev/models/yolo26n-pose.onnx`. `--save-video [PATH]` also saves the annotated video as an MP4 through ffmpeg, using NVENC when available, to `output/saved_videos/<unix seconds>.mp4` by default. In a benchmark every frame is saved; otherwise frames are skipped while ffmpeg is busy |
| [`pose_ultralytics`](examples/pose_ultralytics.rs) | The same through the off-the-shelf [`ultralytics-inference`](https://crates.io/crates/ultralytics-inference) crate, for comparison. Same `[MODEL]` and `--save-video` arguments. AGPL-3.0, see [License](#license) |

`view`, `pose` and `pose_ultralytics` share these flags (`view` shows a recording's depth when it has some):

| Flag | Effect |
|---|---|
| `--replay [DIR]` | Play a recording instead of opening the Kinect, so no device is needed. Defaults to the newest directory in `output/recordings/` |
| `--benchmark` | With `--replay`, play as fast as possible and wait instead of dropping (`ReplayMode::Benchmark`). Without it, replays run at 30 fps like the device |
| `--headless` | Run without a window. A replay stops when the recording ends; the Kinect runs until Ctrl-C, or for `view --record SECS` |

For example, to record 30 seconds and then measure pose estimation throughput on it:

```sh
cargo run --release --example view -- --record 30
cargo run --release --example pose -- --replay --benchmark --headless
```

To try the examples without a Kinect, download [a demo recording with color and depth](https://github.com/sephlor/libfreenect2-rust/releases/tag/recording-20261228-depth) (about 15 seconds, 1.6 GB), extract it into `output/recordings/`, and run:

```sh
cargo run --release --example view -- --replay output/recordings/20261228-depth
```

A benchmark with a window is held back by the display's refresh rate, so its numbers aren't throughput; the examples warn about this when they start.

On exit, these examples print a summary: what was run (source, frame count, color decoder and depth processor as the library reports them, GPU, git commit, build profile, plus the pipeline, execution provider and model for the pose examples, and the saved video if there is one), the `StreamStats` drop counts, and a table of per-stage timings (decode, copy to host, library total, frame wait, the pose stages, and end to end) with mean, median, p99 and max. `view` prints the drop counts and timings for each stream it ran; "decode" is nvJPEG or zune-jpeg alone and "copy to host" the device-to-host copy after it (0 on the CPU); for depth, "decode" is the depth processing and "copy to host" the copy of its IR and depth images from the GPU (0 on the CPU); a "registration" row times the registration of each depth frame. `lost before parsing` counts gaps in the device's sequence numbers that neither handoff explains. These are usually frames the Kinect numbered but never sent, most often while the stream is starting.

### Tested on

Color and depth streamed together for about a minute on each, with the same Kinect v2 (firmware 4.0.3917.0), in release:

| | macOS | Linux |
|---|---|---|
| Machine | Apple M2 | NVIDIA GB10 |
| Color decode | CPU (zune-jpeg), 11.5 ms | GPU (nvJPEG), 2.8 ms, plus 0.2 ms copy to host |
| Depth processing | CPU, 44 ms | CUDA, 0.4 ms, plus 0.1 ms copy to host |
| Depth from the library | about 23 fps, 62 ms from packet to frame | 30 fps, 0.7 ms from packet to frame |
| Color from the library | 30 fps | 30 fps |
| USB throughput | IR 89.5 MB/s, color about 21 MB/s | the same |
| Packets lost before parsing | 0 | 0 |

The isochronous IR stream held a steady 89.5 MB/s with no lost packets on both. On macOS the depth processor drops about a quarter of the depth packets because it can't keep up; on Linux it drops none.

Set `RUST_LOG=debug` for per-frame logging. The repo also includes a [devcontainer](.devcontainer) with the CUDA and Rust toolchains, and ffmpeg for `--save-video`.

## Testing

```sh
cargo test --no-default-features   # no GPU or Kinect needed
cargo test                         # on Linux, adds the GPU tests, needs an NVIDIA GPU
```

The tests cover command encoding, response parsing, transaction validation, the one-slot handoff between pipeline threads, on the depth side the subpacket parser, the lookup tables, the 11-bit measurement decoding and the depth pipeline, for registration the per-pixel mapping and the occlusion filter, and for recordings the saved calibration and index, the replay order and the live pacing. The GPU tests also check malformed JPEG input, compare a full decode against both the source image and an independent CPU decoder, and compare the CUDA depth processor against the CPU one with each combination of filters, on noise and, with `DEPTH_RECORDING` set to a recording and `--ignored`, on recorded packets. The nvJPEG tests currently expect version 13.3.

CI checks formatting, then builds, lints and tests without CUDA, and builds with CUDA in NVIDIA's container. It has no GPU or Kinect, so the GPU tests and streaming are checked by hand.

## Limitations

- Registration pairs the latest frames rather than matching timestamps.
- Recording depth writes about 90 MB/s, since the packets are saved raw. Packets the disk can't keep up with are skipped and logged.
- The index is written as packets are saved and flushed when recording stops, so a crash loses the end of it, and a replay skips packets the index doesn't list.
- On macOS, JPEGs and depth are processed on the CPU. Depth runs at about 23 fps on an Apple Silicon Mac in release, short of the sensor's 30.
- Registration runs on the CPU on every platform.
- `nusb` comes from [a fork's branch](https://github.com/sephlor/nusb/tree/paroga-iso), which implements the API proposed in [PR #263](https://github.com/kevinmehall/nusb/pull/263), until isochronous support is released.
- Decoded frames are copied back to host memory, even when the next step is on the GPU.
- On Linux with the `cuda` feature on, `start` panics if there's no usable GPU. Build without the feature instead.
- On Linux with the `cuda` feature on, a thread can do the first `start` for only one `Kinect`, device or replay. If a second `Kinect` does its first `start` on that same thread, it panics because the CUDA context is already initialized there. Restarting the same `Kinect` is fine, and so is starting another `Kinect` from a different thread.
- The color packet parser has no unit tests yet.
- Use Esc to exit the examples. Ctrl-C skips the device's stop sequence, but the next open recovers with a reset.
- The `cuda` feature depends on a fork of cuda-rust until the pool API is merged upstream. See [this PR](https://github.com/NVIDIA/cuda-rust/pull/1803).
- Not published on crates.io, and the API may change.

## Roadmap

1. Depth processing on the GPU on macOS. On Linux it already runs with CUDA.
2. GPU JPEG decoding on macOS.
3. Registration on the GPU.
4. Fewer copies: keep decoded frames on the GPU, preprocess for the pose example in a CUDA kernel, and display through CUDA–OpenGL interop instead of a host copy.
5. Other performance improvements.
6. Cleanup: color packet parser tests using recorded packets, and tidier examples and rendering module.

Later: depth-aware pose, the depth and 3D position of each keypoint, using registration.

## Acknowledgments

The device protocol comes from the work of the [OpenKinect](https://github.com/OpenKinect) community on libfreenect2.

## License

[Apache 2.0](LICENSE.txt)

Two things the examples use are AGPL-3.0, and neither is part of the library:

- The `pose_ultralytics` example depends on [`ultralytics-inference`](https://github.com/ultralytics/inference), which is AGPL-3.0. It's a dev-dependency, so it never reaches crates that depend on this library, but a binary built from that example is covered by the AGPL.
- The default model for both pose examples, Ultralytics' YOLO pose weights, is AGPL-3.0 under [Ultralytics' licensing](https://www.ultralytics.com/license). The weights aren't in this repo. Ultralytics' position is that anything you ship that uses them falls under the AGPL unless you have an Ultralytics Enterprise License.
