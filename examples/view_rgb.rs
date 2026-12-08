mod common;

use std::error::Error;
use std::process::ExitCode;
use std::time::Instant;

use libfreenect2_rust::Kinect;
use log::error;

use crate::common::metrics::RunMetrics;
use crate::common::render;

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
    let mut kinect = Kinect::open_default()?;

    // Useful for recording frames for replay later without a device or for benchmarking.
    // Example usage, records 30 seconds:
    // cargo run --example view_rgb record 30
    let mut deadline = None;
    if let Some((dir, duration)) = common::record_args() {
        kinect.record_to(dir);
        deadline = duration.map(|d| Instant::now() + d);
    }

    let mut metrics = RunMetrics::new();

    let frames = kinect.start()?;

    let next_frame = || {
        let f = frames.try_recv()?;
        metrics.record_frame(&f, None);
        Ok(f)
    };

    let render_result = render::run(next_frame, deadline);

    kinect.stop()?;

    metrics.print_summary(kinect.stats());
    kinect.close()?;

    render_result
}
