# libfreenect2-rust

[![CI](https://github.com/sephlor/libfreenect2-rust/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/sephlor/libfreenect2-rust/actions/workflows/ci.yml)

A Rust driver for the Kinect v2, built from-scratch Rust implementation modeled on the C++ [libfreenect2](https://github.com/OpenKinect/libfreenect2). It speaks the device's USB protocol directly, decodes 1920×1080 video on the GPU with nvJPEG, and hands out frames through a small, safe API. Color camera only for now, but planning to add IR camera and depth at some point in the future.

## Highlights

- **USB protocol in Rust:** device discovery, reset and recovery, the command protocol, and continuous bulk streaming on top of [`nusb`](https://crates.io/crates/nusb).
- **GPU decode through hand-written FFI:** a minimal nvJPEG binding with a safe wrapper. Lifetimes stop a decoder state from outliving its library handle, and buffer sizes are checked before anything reaches C.
- **Pinned host memory from a CUDA memory pool:** compressed frames are assembled in page-locked buffers that return to the pool when dropped. This dependds on a method in an [unmerged PR to NVIDIA's cuda-rust](https://github.com/NVIDIA/cuda-rust/pull/1803).
- **No frame backlog:** every handoff between threads holds at most one item. A slow consumer loses frames instead of building up a queue or stalling USB.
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

Frames are packed RGB and carry the device's timestamp, exposure, gain and gamma. `FrameReceiver` also has `recv`, `recv_timeout` and `try_recv`. Dropping a `Kinect` stops and closes it.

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

| Module | Job |
|---|---|
| [`usb`](src/usb) | Find, reset and open the device; control requests; the bulk transfer loop |
| [`protocol`](src/protocol) | Encode commands, run transactions, parse responses |
| [`rgb`](src/rgb) | Reassemble JPEG frames from bulk chunks ([packet format](docs/rgb-packet-format.md)) |
| [`host_memory`](src/host_memory) | Pinned CUDA pool or plain heap, behind the same interface |
| [`nvjpeg`](src/nvjpeg) | Raw bindings and the safe wrapper |
| [`decode`](src/decode.rs) | GPU and CPU decode loops, `Frame`, `FrameReceiver` |
| [`kinect`](src/kinect.rs) | Device lifecycle and the public `Kinect` type |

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
| [`view_rgb`](examples/view_rgb.rs) | Live video in an OpenGL window (Esc to exit) |
| [`info`](examples/info.rs) | Prints serial number, firmware version and color camera parameters |

Set `RUST_LOG=debug` for per-frame logging. The repo also includes a [devcontainer](.devcontainer) with the CUDA and Rust toolchains.

## Testing

```sh
cargo test --no-default-features   # no GPU or Kinect needed
cargo test                         # adds the nvJPEG tests, needs an NVIDIA GPU
```

The tests cover command encoding, response parsing and transaction validation. The GPU tests also check malformed JPEG input, and compare a full decode against both the source image and an independent CPU decoder. The nvJPEG tests currently expect version 13.3.

CI checks formatting, then builds, lints and tests without CUDA, and builds with CUDA in NVIDIA's container. It has no GPU or Kinect, so the GPU tests and streaming are checked by hand.

## Limitations

- Color only: no depth, IR or registration.
- Decoded frames are copied back to host memory, even when the next step is on the GPU.
- With the `cuda` feature on, `start` panics if there's no usable GPU. Build without the feature instead.
- The packet parser has no unit tests yet.
- Use Esc to exit the example. Ctrl-C skips the device's stop sequence, but the next open recovers with a reset.
- The `cuda` feature depends on a fork of cuda-rust until the pool API is merged upstream. See [this PR](https://github.com/NVIDIA/cuda-rust/pull/1803)
- Not published on crates.io, and the API may change.

## Roadmap

1. Parser tests, and record/replay so the pipeline runs without a Kinect.
2. Per-stage latency measurements.
3. Example with real-time pose estimation with ONNX Runtime, keeping frames on the GPU from decode through inference. An early version using an off-the-shelf inference crate is on the [`draw-skeletons`](https://github.com/sephlor/libfreenect2-rust/tree/draw-skeletons) branch.
4. CUDA–OpenGL interop, so frames display without a host copy.

## Acknowledgments

The device protocol comes from the work of the [OpenKinect](https://github.com/OpenKinect) community on libfreenect2.

## License

[Apache 2.0](LICENSE.txt)
