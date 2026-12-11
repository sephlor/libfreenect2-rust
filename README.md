# libfreenect2-rust

[![CI](https://github.com/sephlor/libfreenect2-rust/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/sephlor/libfreenect2-rust/actions/workflows/ci.yml)

A from-scratch Rust driver for the Kinect v2, modeled on the C++ [libfreenect2](https://github.com/OpenKinect/libfreenect2). It speaks the device's USB protocol directly, decodes 1920×1080 video on the GPU with nvJPEG, and hands out frames through a small, safe API. Color camera only for now. Depth and IR, which both come from the time-of-flight sensor, are planned (see the [roadmap](#roadmap)).

![Pose skeletons drawn over live Kinect v2 color video](https://github.com/user-attachments/assets/df8f65c4-3f5b-4937-9e0c-4b8b4ef560cc)

*[Pose estimation example](examples/pose.rs) using ONNX Runtime, drawn over the live Kinect v2 color stream.*

## Highlights

- **USB protocol in Rust:** device discovery, reset and recovery, the command protocol, and continuous bulk streaming on top of [`nusb`](https://crates.io/crates/nusb).
- **GPU decode through hand-written FFI:** a minimal nvJPEG binding with a safe wrapper. Lifetimes stop a decoder state from outliving its library handle, and buffer sizes are checked before anything reaches C.
- **Pinned host memory from a CUDA memory pool:** compressed frames are assembled in page-locked buffers that return to the pool when dropped. This depends on a method in an [unmerged PR to NVIDIA's cuda-rust](https://github.com/NVIDIA/cuda-rust/pull/1803).
- **No frame backlog:** every handoff between threads holds at most one item. A slow consumer loses frames instead of building up a queue or stalling USB.
- **Record and replay:** save a session's compressed packets to disk, then play them back through the same decode pipeline without a Kinect, either live-paced or as fast as possible for benchmarking.
- **Works without a GPU:** turn off the `cuda` feature for heap buffers and CPU decoding with [`zune-jpeg`](https://crates.io/crates/zune-jpeg) (works much faster in `--release` mode).
- **Small public API:** no USB, CUDA or channel types leak into it.

## Usage

```rust
use libfreenect2_rust::Kinect;

fn main() -> libfreenect2_rust::Result<()> {
    let mut kinect = Kinect::open_default()?;
    let frames = kinect.start()?;

    for frame in frames.iter().take(100) {
        println!("{}x{} seq {}", frame.width(), frame.height(), frame.sequence());
    }

    kinect.stop()?;
    kinect.close()
}
```

Frames are packed RGB and carry the device's timestamp, exposure, gain and gamma. `frame.timings()` returns a `FrameTimings` with the `Instant` the frame passed each stage (packet complete, decode start and end, taken by the app), plus helpers like `decode()`, `latency()` and `frame_wait()`. `FrameReceiver` also has `recv`, `recv_timeout` and `try_recv`. `kinect.stats()` returns a `StreamStats` with how many packets and frames the stream produced and how many it dropped. Dropping a `Kinect` stops and closes it.

`Replay` plays back a recording through the same pipeline and returns the same `FrameReceiver`, which ends after the last frame:

```rust
use libfreenect2_rust::{Replay, ReplayMode};

let mut replay = Replay::new()
    .with_dir("output/recordings/1765000000")
    .with_mode(ReplayMode::Benchmark);
let frames = replay.start()?;
for frame in &frames {
    println!("seq {} decoded in {:?}", frame.sequence(), frame.timings().decode());
}
println!("{}", replay.stats());
```

`ReplayMode::Live` (the default) sends at 30 fps and drops packets and frames like the device. `ReplayMode::Benchmark` sends as fast as possible and waits instead of dropping, so every frame is delivered and the drop counts in `replay.stats()` stay at zero.

## How it works

```mermaid
flowchart TD
    K["Kinect v2"] -->|"USB 3 bulk, 20 × 16 KiB transfers in flight"| U
    subgraph usb["usb thread"]
        U["Receive chunks"] --> P["Parse and reassemble JPEG<br/>in pinned host memory"]
    end
    P -->|"channel of 1, drop if full"| D
    subgraph dec["decode thread"]
        D["nvJPEG decode on the GPU<br/>(zune-jpeg without cuda)"] --> C["Copy RGB to host"]
    end
    C -->|"channel of 1, drop if full"| A["Application code with FrameReceiver"]
```

A `Replay` swaps the usb thread for a replay thread that reads `packet_<sequence>.jpeg` files. The decode thread and `FrameReceiver` are the same. In `Benchmark` mode both channels wait instead of dropping.

| Module | Job |
|---|---|
| [`usb`](src/usb) | Find, reset and open the device; control requests; the bulk transfer loop; recording packets to disk |
| [`protocol`](src/protocol) | Encode commands, run transactions, parse responses |
| [`rgb`](src/rgb) | Reassemble JPEG frames from bulk chunks ([packet format](docs/rgb-packet-format.md)); the color pipeline with its GPU and CPU decode loops |
| [`host_memory`](src/host_memory) | Pinned CUDA pool or plain heap, behind the same interface |
| [`nvjpeg`](src/nvjpeg) | Raw bindings and the safe wrapper |
| [`frame`](src/frame.rs) | `Frame`, `FrameTimings` and `FrameReceiver` |
| [`camera_params`](src/camera_params.rs) | `ColorCameraParams`, read from the device on open |
| [`drop_counters`](src/drop_counters.rs) | Packet and frame counters, and the public `StreamStats` |
| [`kinect`](src/kinect.rs) | Device lifecycle and the public `Kinect` type |
| [`replay`](src/replay.rs) | Playback of recorded packets and the public `Replay` type |

## Design notes

- **Reset on open.** If a previous process died mid-transaction, the Kinect can ignore commands until it's replugged. Opening the device resets it, waits for it to re-enumerate, then finds it again by serial number. That costs about a second.
- **Setup errors surface early.** The decode thread reports that its CUDA context and nvJPEG handle are ready before `start` begins streaming, so a decoder that can't start is an error from `start` instead of a stream with no frames.
- **Shutdown order matters.** USB transfers are cancelled and drained before the stop commands go out. If one stop command fails, the rest are still sent and the first error is returned.
- **The simple nvJPEG call is enough.** Claude timed nvJPEG's backends on a 1920×1080 Kinect frame (50 decodes, NVIDIA GB10, nvJPEG 13.3). `nvjpegDecode` takes about 1.9 ms per frame, the same as the more complex decoupled API at its fastest setting. The decoupled API's default takes about 6 ms.

## Getting started

You need a Kinect v2 with its USB/power adapter, a USB 3 port, and a recent stable Rust toolchain. Developed on Linux, also tested on Mac with `--no-default-features`.

**USB permissions** (Linux only). Create `/etc/udev/rules.d/90-kinect2.rules`, then replug the device:

```
SUBSYSTEM=="usb", ATTR{idVendor}=="045e", ATTR{idProduct}=="02c4", MODE="0666"
SUBSYSTEM=="usb", ATTR{idVendor}=="045e", ATTR{idProduct}=="02d8", MODE="0666"
```

**With an NVIDIA GPU** (the default). Needs CUDA 13 with nvJPEG, and libclang. Set `CUDA_HOME` if CUDA isn't in `/usr/local/cuda`.

```sh
cargo run --release --example view_rgb
```

**Without a GPU:**

```sh
cargo run --release --no-default-features --example view_rgb
```

| Example | What it does |
|---|---|
| [`view_rgb`](examples/view_rgb.rs) | Live video in an OpenGL window (Esc to exit). `--record [SECS]` also saves the packets to `output/recordings/<unix seconds>/`, stopping after `SECS` if given |
| [`info`](examples/info.rs) | Prints serial number, firmware version and color camera parameters |
| [`pose`](examples/pose.rs) | Pose estimation with a YOLO pose model, drawn over the video. Runs ONNX Runtime directly, with hand-written preprocessing, decoding of the output and NMS. Uses the CUDA execution provider, falling back to CPU. `pose -- [MODEL]`, defaulting to `~/dev/models/yolo26n-pose.onnx` |
| [`pose_ultralytics`](examples/pose_ultralytics.rs) | The same through the off-the-shelf [`ultralytics-inference`](https://crates.io/crates/ultralytics-inference) crate, for comparison. Same `[MODEL]` argument. AGPL-3.0, so it's behind a feature: `cargo run --release --features ultralytics --example pose_ultralytics` (see [License](#license)) |

`view_rgb`, `pose` and `pose_ultralytics` share these flags:

| Flag | Effect |
|---|---|
| `--replay [DIR]` | Play a recording instead of opening the Kinect, so no device is needed. Defaults to the newest directory in `output/recordings/` |
| `--mode live\|benchmark` | With `--replay`, the `ReplayMode` to use. Defaults to `live` |
| `--headless [BOOL]` | With `--replay`, run without a window until the recording ends. Defaults to on in `benchmark` mode and off in `live` mode |

For example, to record 30 seconds and then benchmark pose estimation on it:

```sh
cargo run --release --example view_rgb -- --record 30
cargo run --release --example pose -- --replay --mode benchmark
```

On exit, these examples print a summary: what was run (source, frame count, decoder, GPU, git commit, build profile, plus the pipeline and model for the pose examples), the `StreamStats` drop counts, and a table of per-stage timings (decode, library total, frame wait, the pose stages, and end to end) with mean, median, p99 and max. A benchmark run with a window is limited by the display's refresh rate, and the summary says so.

Set `RUST_LOG=debug` for per-frame logging. The repo also includes a [devcontainer](.devcontainer) with the CUDA and Rust toolchains.

## Testing

```sh
cargo test --no-default-features   # no GPU or Kinect needed
cargo test                         # adds the nvJPEG tests, needs an NVIDIA GPU
```

The tests cover command encoding, response parsing, transaction validation, and the one-slot handoff between pipeline threads. The GPU tests also check malformed JPEG input, and compare a full decode against both the source image and an independent CPU decoder. The nvJPEG tests currently expect version 13.3.

CI checks formatting, then builds, lints and tests without CUDA, and builds with CUDA in NVIDIA's container. It has no GPU or Kinect, so the GPU tests and streaming are checked by hand.

## Limitations

- Color only: no depth, IR or registration.
- Decoded frames are copied back to host memory, even when the next step is on the GPU.
- With the `cuda` feature on, `start` panics if there's no usable GPU. Build without the feature instead.
- The packet parser has no unit tests yet.
- Use Esc to exit the examples. Ctrl-C skips the device's stop sequence, but the next open recovers with a reset.
- The `cuda` feature depends on a fork of cuda-rust until the pool API is merged upstream. See [this PR](https://github.com/NVIDIA/cuda-rust/pull/1803).
- Not published on crates.io, and the API may change.

## Roadmap

1. Depth packet parsing.
2. IR and depth processing.
3. Registration of depth onto color.

After that, smaller improvements that may or may not happen:

- Fewer copies: keeping decoded frames on the GPU, a CUDA kernel for the pose example's preprocessing, CUDA–OpenGL interop so frames display without a host copy.
- Parser tests, using recorded packets.
- Adjustments to the examples and their rendering module.

## Acknowledgments

The device protocol comes from the work of the [OpenKinect](https://github.com/OpenKinect) community on libfreenect2.

## License

[Apache 2.0](LICENSE.txt)

Two things the examples can use are AGPL-3.0, and neither is part of the library or the default build:

- The `pose_ultralytics` example depends on [`ultralytics-inference`](https://github.com/ultralytics/inference), which is AGPL-3.0. It only builds with `--features ultralytics`, and a binary built that way is covered by the AGPL.
- The default model for both pose examples, Ultralytics' YOLO pose weights, is AGPL-3.0 under [Ultralytics' licensing](https://www.ultralytics.com/license). The weights aren't in this repo. Ultralytics' position is that anything you ship that uses them falls under the AGPL unless you have an Ultralytics Enterprise License.
