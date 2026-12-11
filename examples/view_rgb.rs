mod common;

use std::error::Error;
use std::path::PathBuf;
use std::process::ExitCode;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use clap::Parser;
use log::error;

use crate::common::device::{Device, DeviceArgs, RECORDINGS};
use crate::common::metrics::RunMetrics;
use crate::common::render;
use crate::common::run_info::RunInfo;

/// Shows the Kinect's color stream, or a recording.
#[derive(Parser)]
struct Args {
    /// Record the Kinect's packets to output/recordings/<unix seconds>, for
    /// replaying later without a device or for benchmarking. Stops after SECS
    /// seconds if given. Example, records 30 seconds:
    /// cargo run --example view_rgb -- --record 30
    #[arg(long, value_name = "SECS", num_args = 0..=1, conflicts_with = "replay")]
    record: Option<Option<u64>>,
    #[command(flatten)]
    device: DeviceArgs,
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
    let mut device = Device::open(&args.device)?;

    let mut deadline = None;
    if let Some(secs) = args.record {
        // conflicts_with = "replay" means this is always the Kinect
        if let Device::Kinect(kinect) = &mut device {
            kinect.record_to(new_recording_dir());
        }
        deadline = secs.map(|s| Instant::now() + Duration::from_secs(s));
    }

    let mut metrics = RunMetrics::new();
    let run_info = RunInfo::new();

    let frames = device.start()?;

    let render_result = if args.device.headless() {
        // blocks for each frame until the recording ends
        for f in &frames {
            metrics.record_frame(&f, None);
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

    device.stop()?;

    device.print_summary(&metrics, &run_info);
    device.close()?;

    render_result
}

/// A new directory for this recording: `output/recordings/<unix seconds>`.
fn new_recording_dir() -> PathBuf {
    let secs = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .expect("system clock is before 1970")
        .as_secs();
    PathBuf::from(RECORDINGS).join(secs.to_string())
}
