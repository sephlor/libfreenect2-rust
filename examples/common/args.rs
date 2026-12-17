//! Command-line flags shared by the examples: stream from the Kinect or a
//! recording, with or without a window.

use std::error::Error;
use std::fs;
use std::path::PathBuf;

use libfreenect2_rust::{FrameReceiver, Kinect, ReplayMode};
use log::{info, warn};

/// Where `view --record` saves recordings and `--replay` looks for them.
pub const RECORDINGS: &str = "output/recordings";

/// Add to an example's own arguments with `#[command(flatten)]`.
#[derive(clap::Args, Debug)]
pub struct ExampleArgs {
    /// Replay a recording instead of using the Kinect. Without DIR, replays
    /// the newest recording in output/recordings
    #[arg(long, value_name = "DIR", num_args = 0..=1)]
    replay: Option<Option<PathBuf>>,

    /// Replay as fast as possible without dropping frames, to measure
    /// throughput
    #[arg(long, requires = "replay")]
    pub benchmark: bool,

    /// Run without a window
    #[arg(long)]
    pub headless: bool,
}

impl ExampleArgs {
    /// Whether `--replay` was given.
    pub fn is_replay(&self) -> bool {
        self.replay.is_some()
    }

    /// Opens the Kinect, or a replay if `--replay` was given. Also returns
    /// what was opened, for the run summary.
    pub fn open(&self) -> Result<(Kinect, String), Box<dyn Error>> {
        let Some(dir) = &self.replay else {
            let kinect = Kinect::open_default()?;
            let source = format!("Kinect {}", kinect.serial().unwrap_or("unknown"));
            return Ok((kinect, source));
        };

        let dir = match dir {
            Some(dir) => dir.clone(),
            None => latest_recording()?,
        };
        let mode = if self.benchmark {
            ReplayMode::Benchmark
        } else {
            ReplayMode::Live
        };
        info!("replaying {} in {mode:?} mode", dir.display());
        if self.benchmark && !self.headless {
            warn!(
                "benchmark with a window: the display's refresh rate holds the pipeline \
                back, so the numbers aren't throughput. Add --headless for throughput."
            );
        }
        let source = format!("replay of {} in {mode:?} mode", dir.display());
        Ok((Kinect::replay(dir, mode), source))
    }
}

/// Starts the color stream only, for the examples that don't use depth.
pub fn start_color(kinect: &mut Kinect) -> libfreenect2_rust::Result<FrameReceiver> {
    let streams = kinect.start_streams(true, false)?;
    Ok(streams.color.expect("color was started"))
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
                `cargo run --example view -- --record 30`"
            )
            .into()
        })
}
