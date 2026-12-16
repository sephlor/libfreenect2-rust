mod common;

use std::error::Error;
use std::fs;
use std::path::PathBuf;
use std::process::ExitCode;

use libfreenect2_rust::{Kinect, ReplayMode};
use log::{error, info};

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

const RECORDINGS: &str = "output/recordings";

/// Replays the directory given as the first argument, or the newest
/// recording in `output/recordings/` if there isn't one:
///
/// ```sh
/// cargo run --example replay
/// cargo run --example replay <path>
/// ```
fn run() -> Result<(), Box<dyn Error>> {
    let dir = match std::env::args().nth(1) {
        Some(dir) => PathBuf::from(dir),
        None => latest_recording()?,
    };
    info!("replaying {}", dir.display());

    let mut replay = Kinect::replay(dir, ReplayMode::Live);
    let mut metrics = RunMetrics::new();

    let frames = replay.start()?;

    let next_frame = || {
        let f = frames.try_recv()?;
        metrics.record_frame(&f, None);
        Ok(f)
    };

    let render_result = render::run(next_frame, None);

    metrics.print_summary(replay.stats());
    replay.stop()?;

    render_result
}

/// The most recently modified directory in `output/recordings/`, so folders
/// can be named anything. Renaming doesn't count as a modification.
fn latest_recording() -> Result<PathBuf, Box<dyn Error>> {
    fs::read_dir(RECORDINGS)
        .map_err(|e| format!("can't read {RECORDINGS}: {e}"))?
        .filter_map(|entry| entry.ok().map(|e| e.path()))
        .filter(|path| path.is_dir())
        .max_by_key(|path| fs::metadata(path).and_then(|m| m.modified()).ok())
        .ok_or_else(|| {
            format!(
                "no recordings in {RECORDINGS}, record one with \
                `cargo run --example view_rgb record`"
            )
            .into()
        })
}
