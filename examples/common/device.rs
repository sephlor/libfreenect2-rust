//! Lets an example stream from the Kinect or from a recording, chosen on the
//! command line with `--replay [DIR]`.

use std::error::Error;
use std::fs;
use std::path::PathBuf;

use libfreenect2_rust::{FrameReceiver, Kinect, Replay, StreamStats};
use log::info;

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
}

/// A live Kinect or a recording played back like one.
#[allow(clippy::large_enum_variant)] // one per run, so boxing Kinect gains nothing
pub enum Device {
    Kinect(Kinect),
    Replay(Replay),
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
                info!("replaying {}", dir.display());
                Ok(Device::Replay(Replay::new().with_dir(dir)))
            }
        }
    }

    pub fn start(&mut self) -> libfreenect2_rust::Result<FrameReceiver> {
        match self {
            Device::Kinect(kinect) => kinect.start(),
            Device::Replay(replay) => replay.start(),
        }
    }

    pub fn stop(&mut self) -> libfreenect2_rust::Result<()> {
        match self {
            Device::Kinect(kinect) => kinect.stop(),
            Device::Replay(replay) => replay.stop(),
        }
    }

    pub fn stats(&self) -> StreamStats {
        match self {
            Device::Kinect(kinect) => kinect.stats(),
            Device::Replay(replay) => replay.stats(),
        }
    }

    /// Closes the Kinect. A replay has nothing to close beyond
    /// [`stop`](Self::stop), and dropping it cleans up the rest.
    pub fn close(self) -> libfreenect2_rust::Result<()> {
        match self {
            Device::Kinect(kinect) => kinect.close(),
            Device::Replay(_) => Ok(()),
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
