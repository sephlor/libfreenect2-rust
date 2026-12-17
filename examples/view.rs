mod common;

use std::error::Error;
use std::ops::ControlFlow;
use std::path::PathBuf;
use std::process::ExitCode;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use clap::Parser;
use libfreenect2_rust::RecvError;
use log::{error, info, warn};

use crate::common::args::{ExampleArgs, RECORDINGS};
use crate::common::metrics::RunMetrics;
use crate::common::render::{self, Layout, PaneFormat, Panes};
use crate::common::run_info::RunInfo;

/// Protonect divides both IR and depth (mm) by 4500.
const IR_SCALE: f32 = 4500.0;
const DEPTH_SCALE: f32 = 4500.0;

/// Shows the Kinect's color, IR and depth streams like Protonect, or a
/// recording. Depth is processed on the CPU, so run with --release.
#[derive(Parser)]
struct Args {
    /// Don't start the color stream
    #[arg(long, conflicts_with = "no_depth")]
    no_color: bool,

    /// Don't start the depth stream. Always off when replaying, since
    /// recordings only have color
    #[arg(long)]
    no_depth: bool,

    /// Record the Kinect's color packets to output/recordings/<unix seconds>
    /// for SECS seconds, for replaying later without a device or for
    /// benchmarking
    #[arg(long, value_name = "SECS", conflicts_with = "replay")]
    record: Option<u64>,

    #[command(flatten)]
    example: ExampleArgs,
}

fn main() -> ExitCode {
    env_logger::Builder::new()
        .filter_level(log::LevelFilter::Info)
        .filter_module("nusb", log::LevelFilter::Info)
        .parse_env(env_logger::Env::default())
        .init();

    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            error!("{e}");
            ExitCode::FAILURE
        }
    }
}

fn run() -> Result<(), Box<dyn Error>> {
    let args = Args::parse();
    let (mut kinect, source) = args.example.open()?;

    let color = !args.no_color;
    let depth = !args.no_depth && !args.example.is_replay();
    if !args.no_depth && !depth {
        info!("recordings have no depth, depth is off");
    }

    let mut run_info = RunInfo::new();
    run_info.add("source", source);
    if depth {
        run_info.add("depth", "CPU processor");
    }
    if args.record.is_some() {
        kinect.record_to(new_recording_dir());
    }
    let mut color_metrics = RunMetrics::new();
    let mut depth_metrics = RunMetrics::new();

    let deadline = args
        .record
        .map(|secs| Instant::now() + Duration::from_secs(secs));
    let streams = kinect.start_streams(color, depth)?;
    let (color_frames, depth_frames) = (streams.color, streams.depth);

    let render_result = if args.example.headless {
        // until the deadline, or the recording ends, draining both streams
        // at once so neither waits on the other
        let past_deadline = || deadline.is_some_and(|d| Instant::now() >= d);
        std::thread::scope(|scope| {
            if let Some(frames) = &depth_frames {
                let depth_metrics = &mut depth_metrics;
                scope.spawn(move || {
                    for f in frames {
                        depth_metrics.record(f.sequence(), f.timings());
                        if past_deadline() {
                            break;
                        }
                    }
                });
            }
            if let Some(frames) = &color_frames {
                for f in frames {
                    color_metrics.record_frame(&f, None);
                    if past_deadline() {
                        break;
                    }
                }
            }
        });
        Ok(())
    } else {
        let ir_pane = usize::from(color);
        let depth_pane = ir_pane + 1;
        let update = |panes: &mut Panes| {
            let mut flow = ControlFlow::Continue(());
            if let Some(frames) = &color_frames {
                match frames.try_recv() {
                    Ok(f) => {
                        color_metrics.record_frame(&f, None);
                        panes.upload_rgb(0, &f);
                    }
                    Err(RecvError::Disconnected) => flow = disconnected("color"),
                    Err(_) => {}
                }
            }
            if let Some(frames) = &depth_frames {
                match frames.try_recv() {
                    Ok(f) => {
                        depth_metrics.record(f.sequence(), f.timings());
                        panes.upload_gray(ir_pane, f.width(), f.height(), f.ir());
                        panes.upload_gray(depth_pane, f.width(), f.height(), f.depth());
                    }
                    Err(RecvError::Disconnected) => flow = disconnected("depth"),
                    Err(_) => {}
                }
            }
            flow
        };
        render::run_grid(layout(color, depth), update, deadline)
    };

    kinect.stop()?;

    let mut fields = Vec::new();
    if color {
        fields.push(("color frames", color_metrics.frame_count().to_string()));
    }
    if depth {
        fields.push(("depth frames", depth_metrics.frame_count().to_string()));
    }
    run_info.print(&fields);
    if color {
        println!("color stream");
        color_metrics.print_summary(kinect.stats());
        println!();
    }
    if depth {
        println!("depth stream");
        depth_metrics.print_summary(kinect.depth_stats());
        println!();
    }
    kinect.close()?;

    render_result
}

/// Protonect's layout: color top left, IR top right, depth bottom left.
/// With one stream, just that stream's panes.
fn layout(color: bool, depth: bool) -> Layout {
    let ir_and_depth = [
        PaneFormat::Gray { scale: IR_SCALE },
        PaneFormat::Gray { scale: DEPTH_SCALE },
    ];
    match (color, depth) {
        (true, true) => Layout {
            title: "Kinect color, IR and depth - ESC to exit",
            size: (1280.0, 720.0),
            columns: 2,
            panes: [vec![PaneFormat::Rgb], ir_and_depth.to_vec()].concat(),
        },
        (true, false) => Layout {
            title: "Kinect color - ESC to exit",
            size: (960.0, 540.0),
            columns: 1,
            panes: vec![PaneFormat::Rgb],
        },
        (false, _) => Layout {
            title: "Kinect IR and depth - ESC to exit",
            size: (1024.0, 424.0),
            columns: 2,
            panes: ir_and_depth.to_vec(),
        },
    }
}

fn disconnected(stream: &str) -> ControlFlow<()> {
    warn!("{stream} stream disconnected, stopping");
    ControlFlow::Break(())
}

/// A new directory for a recording: `output/recordings/<unix seconds>`.
fn new_recording_dir() -> PathBuf {
    let secs = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .expect("system clock is before 1970")
        .as_secs();
    PathBuf::from(RECORDINGS).join(secs.to_string())
}
