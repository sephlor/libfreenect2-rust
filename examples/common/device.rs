//! Lets an example stream from the Kinect or from a recording, chosen on the
//! command line with `--replay [DIR]`, `--mode` and `--headless`.

use std::error::Error;
use std::fs;
use std::path::PathBuf;

use libfreenect2_rust::{FrameReceiver, Kinect, Replay, ReplayMode, StreamStats};
use log::{info, warn};

use crate::common::metrics::RunMetrics;
use crate::common::run_info::RunInfo;

/// Where `view_rgb --record` saves recordings.
pub const RECORDINGS: &str = "output/recordings";

/// Command-line arguments for choosing the device. Add them to an example's
/// own arguments with `#[command(flatten)]`.
#[derive(clap::Args, Debug)]
pub struct DeviceArgs {
    /// Replay a recording instead of using the Kinect. Without DIR, replays
    /// the newest recording in output/recordings.
    #[arg(long, value_name = "DIR", num_args = 0..=1)]
    replay: Option<Option<PathBuf>>,

    /// How to play the recording back
    #[arg(long, value_enum, default_value_t = Mode::Live, requires = "replay")]
    mode: Mode,

    /// Run without a window, until the recording ends. Defaults to true in
    /// benchmark mode and false in live mode; `--headless false` shows the
    /// window during a benchmark.
    #[arg(
        long,
        value_name = "BOOL",
        num_args = 0..=1,
        default_missing_value = "true",
        requires = "replay"
    )]
    headless: Option<bool>,
}

/// Command-line names for [`ReplayMode`], which clap can't derive for since
/// it's defined in the library.
#[derive(Clone, Copy, Debug, clap::ValueEnum)]
enum Mode {
    /// 30 fps, dropping frames like the Kinect when a stage falls behind
    Live,
    /// As fast as possible, waiting instead of dropping, so every frame is
    /// processed. Measures throughput and stage durations
    Benchmark,
}

impl DeviceArgs {
    /// Whether to drain frames without a window instead of rendering them.
    pub fn headless(&self) -> bool {
        self.headless.unwrap_or(self.is_benchmark())
    }

    fn is_benchmark(&self) -> bool {
        self.replay.is_some() && matches!(self.mode, Mode::Benchmark)
    }

    /// A benchmark with a window: the display's refresh rate holds the
    /// pipeline back, so its numbers aren't throughput.
    fn is_display_limited(&self) -> bool {
        self.is_benchmark() && !self.headless()
    }
}

const DISPLAY_LIMITED_NOTE: &str = "benchmark with a window: the display's refresh rate \
    holds the pipeline back, so these numbers aren't throughput. Run headless for throughput.";

/// A live Kinect or a recording played back like one.
#[allow(clippy::large_enum_variant)] // one per run, so boxing Kinect gains nothing
pub enum Device {
    Kinect(Kinect),
    Replay {
        replay: Replay,
        dir: PathBuf,
        mode: ReplayMode,
        /// See [`DeviceArgs::is_display_limited`].
        display_limited: bool,
    },
}

impl Device {
    /// Opens the device `args` asks for. Only opens the Kinect when not
    /// replaying, so replays work without a camera plugged in.
    pub fn open(args: &DeviceArgs) -> Result<Self, Box<dyn Error>> {
        match &args.replay {
            None => Ok(Device::Kinect(Kinect::open_default()?)),
            Some(dir) => {
                let dir = match dir {
                    Some(dir) => dir.clone(),
                    None => latest_recording()?,
                };
                let mode = match args.mode {
                    Mode::Live => ReplayMode::Live,
                    Mode::Benchmark => ReplayMode::Benchmark,
                };
                info!("replaying {} in {mode:?} mode", dir.display());
                let display_limited = args.is_display_limited();
                if display_limited {
                    warn!("{DISPLAY_LIMITED_NOTE}");
                }
                Ok(Device::Replay {
                    replay: Replay::new().with_dir(&dir).with_mode(mode),
                    dir,
                    mode,
                    display_limited,
                })
            }
        }
    }

    pub fn start(&mut self) -> libfreenect2_rust::Result<FrameReceiver> {
        match self {
            Device::Kinect(kinect) => kinect.start(),
            Device::Replay { replay, .. } => replay.start(),
        }
    }

    pub fn stop(&mut self) -> libfreenect2_rust::Result<()> {
        match self {
            Device::Kinect(kinect) => kinect.stop(),
            Device::Replay { replay, .. } => replay.stop(),
        }
    }

    /// Prints what was run, then the run's metrics with this device's drop
    /// counts, plus a note when the numbers don't mean what they look like
    /// they mean.
    pub fn print_summary(&self, metrics: &RunMetrics, run_info: &RunInfo) {
        run_info.print(&[
            ("source", self.source()),
            ("frames", metrics.frame_count().to_string()),
        ]);
        metrics.print_summary(self.stats());
        if let Device::Replay {
            display_limited: true,
            ..
        } = self
        {
            println!("note: {DISPLAY_LIMITED_NOTE}");
        }
    }

    /// The Kinect's serial number, or the replayed directory and mode.
    fn source(&self) -> String {
        match self {
            Device::Kinect(kinect) => format!("Kinect {}", kinect.serial()),
            Device::Replay { dir, mode, .. } => {
                format!("replay of {} in {mode:?} mode", dir.display())
            }
        }
    }

    pub fn stats(&self) -> StreamStats {
        match self {
            Device::Kinect(kinect) => kinect.stats(),
            Device::Replay { replay, .. } => replay.stats(),
        }
    }

    /// Closes the Kinect. A replay has nothing to close beyond
    /// [`stop`](Self::stop), and dropping it cleans up the rest.
    pub fn close(self) -> libfreenect2_rust::Result<()> {
        match self {
            Device::Kinect(kinect) => kinect.close(),
            Device::Replay { .. } => Ok(()),
        }
    }
}

/// The most recently modified directory in `output/recordings/`, so folders
/// can be named anything. Renaming doesn't count as a modification.
pub fn latest_recording() -> Result<PathBuf, Box<dyn Error>> {
    fs::read_dir(RECORDINGS)
        .map_err(|e| format!("can't read {RECORDINGS}: {e}"))?
        .filter_map(|entry| entry.ok().map(|e| e.path()))
        .filter(|path| path.is_dir())
        .max_by_key(|path| fs::metadata(path).and_then(|m| m.modified()).ok())
        .ok_or_else(|| {
            format!(
                "no recordings in {RECORDINGS}, record one with \
                `cargo run --example view_rgb -- --record`"
            )
            .into()
        })
}
