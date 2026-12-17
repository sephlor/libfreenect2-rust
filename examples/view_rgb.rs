mod common;

use std::error::Error;
use std::path::PathBuf;
use std::process::ExitCode;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use clap::Parser;
use log::error;

use crate::common::args::{ExampleArgs, RECORDINGS, start_color};
use crate::common::metrics::RunMetrics;
use crate::common::render;
use crate::common::run_info::RunInfo;

/// Shows the Kinect's color stream, or a recording.
#[derive(Parser)]
struct Args {
    /// Record the Kinect's packets to output/recordings/<unix seconds> for
    /// SECS seconds, for replaying later without a device or for benchmarking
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
    let mut run_info = RunInfo::new();
    run_info.add("source", source);
    if args.record.is_some() {
        kinect.record_to(new_recording_dir());
    }
    let mut metrics = RunMetrics::new();

    let deadline = args
        .record
        .map(|secs| Instant::now() + Duration::from_secs(secs));
    let frames = start_color(&mut kinect)?;

    let render_result = if args.example.headless {
        // until the deadline, or the recording ends
        for f in &frames {
            metrics.record_frame(&f, None);
            if deadline.is_some_and(|d| Instant::now() >= d) {
                break;
            }
        }
        Ok(())
    } else {
        let next_frame = || {
            let f = frames.try_recv()?;
            metrics.record_frame(&f, None);
            Ok(f)
        };
        render::run(next_frame, deadline)
    };

    kinect.stop()?;

    run_info.print(&[("frames", metrics.frame_count().to_string())]);
    metrics.print_summary(kinect.stats());
    kinect.close()?;

    render_result
}

/// A new directory for a recording: `output/recordings/<unix seconds>`.
fn new_recording_dir() -> PathBuf {
    let secs = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .expect("system clock is before 1970")
        .as_secs();
    PathBuf::from(RECORDINGS).join(secs.to_string())
}
