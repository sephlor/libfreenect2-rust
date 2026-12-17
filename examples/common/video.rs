//! Saves the frames an example shows as an MP4, by piping raw RGB to an
//! `ffmpeg` child process. Chosen on the command line with `--save-video`.

use std::error::Error;
use std::fs;
use std::io::{self, Write};
use std::path::PathBuf;
use std::process::{Child, Command, Stdio};
use std::sync::mpsc::{Receiver, SyncSender, TrySendError};
use std::thread::JoinHandle;
use std::time::{SystemTime, UNIX_EPOCH};

use libfreenect2_rust::Frame;
use log::{error, info};

/// Where videos go when `--save-video` isn't given a path.
const VIDEOS: &str = "output/saved_videos";
/// The Kinect's color frame rate, which the video plays back at.
const FPS: &str = "30";
/// Frames waiting for ffmpeg. Each is about 6 MB at 1920x1080.
const QUEUE: usize = 4;

/// Command-line arguments for saving video. Add them to an example's own
/// arguments with `#[command(flatten)]`.
#[derive(clap::Args, Debug)]
pub struct VideoArgs {
    /// Save the shown frames as an MP4 (needs ffmpeg). Without PATH, saves
    /// to output/saved_videos/<unix seconds>.mp4
    #[arg(long, value_name = "PATH", num_args = 0..=1)]
    save_video: Option<Option<PathBuf>>,
}

impl VideoArgs {
    /// A writer if `--save-video` was given. `wait` makes a full queue wait
    /// for ffmpeg instead of dropping the frame, for benchmark runs where
    /// every frame should be kept.
    pub fn open(&self, wait: bool) -> Result<Option<VideoWriter>, Box<dyn Error>> {
        let Some(path) = &self.save_video else {
            return Ok(None);
        };
        let path = match path {
            Some(path) => path.clone(),
            None => {
                let secs = SystemTime::now()
                    .duration_since(UNIX_EPOCH)
                    .expect("system clock is before 1970")
                    .as_secs();
                PathBuf::from(VIDEOS).join(format!("{secs}.mp4"))
            }
        };
        let encoder = pick_encoder()?;
        info!("saving video to {} with {encoder}", path.display());
        Ok(Some(VideoWriter {
            path,
            encoder,
            wait,
            queue: None,
            writer: None,
            written: 0,
            dropped: 0,
            failed: false,
        }))
    }
}

/// Feeds frames to ffmpeg on its own thread, so encoding never holds up the
/// caller beyond copying the frame.
pub struct VideoWriter {
    path: PathBuf,
    encoder: &'static str,
    wait: bool,
    /// Started with the first frame, once the frame size is known.
    queue: Option<SyncSender<Vec<u8>>>,
    writer: Option<JoinHandle<Result<(), String>>>,
    written: u64,
    dropped: u64,
    /// Set once ffmpeg can't take more frames; later frames are ignored.
    failed: bool,
}

impl VideoWriter {
    /// Queues a copy of the frame's pixels for the video.
    pub fn write(&mut self, frame: &Frame) {
        if self.failed {
            return;
        }
        if self.queue.is_none()
            && let Err(e) = self.start(frame.width(), frame.height())
        {
            error!("couldn't start ffmpeg, not saving video: {e}");
            self.failed = true;
            return;
        }
        let Some(queue) = &self.queue else { return };

        let data = frame.data().to_vec();
        let sent = if self.wait {
            queue.send(data).map_err(|_| ())
        } else {
            match queue.try_send(data) {
                Err(TrySendError::Full(_)) => {
                    self.dropped += 1;
                    return;
                }
                other => other.map_err(|_| ()),
            }
        };
        match sent {
            Ok(()) => self.written += 1,
            // The writer thread ended early; finish() reports why.
            Err(()) => self.failed = true,
        }
    }

    /// Starts ffmpeg and the thread that feeds it.
    fn start(&mut self, width: usize, height: usize) -> io::Result<()> {
        if let Some(dir) = self.path.parent() {
            fs::create_dir_all(dir)?;
        }
        let size = format!("{width}x{height}");
        let preset = if self.encoder == "h264_nvenc" {
            "p4"
        } else {
            "veryfast"
        };
        let child = Command::new("ffmpeg")
            .args(["-hide_banner", "-loglevel", "error", "-y"])
            .args(["-f", "rawvideo", "-pix_fmt", "rgb24", "-s", &size])
            .args(["-r", FPS, "-i", "-"])
            .args(["-c:v", self.encoder, "-preset", preset])
            // the widely playable pixel format
            .args(["-pix_fmt", "yuv420p"])
            .arg(&self.path)
            .stdin(Stdio::piped())
            .stdout(Stdio::null())
            .spawn()?;

        let (queue, frames) = std::sync::mpsc::sync_channel(QUEUE);
        self.queue = Some(queue);
        self.writer = Some(std::thread::spawn(move || feed(child, frames)));
        Ok(())
    }

    /// Waits for ffmpeg to finish the file, and describes the result for the
    /// run summary.
    pub fn finish(mut self) -> String {
        // closing the queue ends the writer thread, which closes ffmpeg's input
        drop(self.queue.take());
        let result = match self.writer.take() {
            None => Err("no frames were written".to_string()),
            Some(writer) => writer
                .join()
                .unwrap_or_else(|_| Err("video thread panicked".to_string())),
        };
        match result {
            Ok(()) => {
                let mut summary = format!(
                    "{} ({}, {} frames",
                    self.path.display(),
                    self.encoder,
                    self.written
                );
                if self.dropped > 0 {
                    summary += &format!(", {} dropped because ffmpeg was busy", self.dropped);
                }
                summary + ")"
            }
            Err(e) => {
                error!("saving video failed: {e}");
                format!("failed: {e}")
            }
        }
    }
}

/// Writes queued frames to ffmpeg until the queue closes, then waits for it
/// to finish the file.
fn feed(mut child: Child, frames: Receiver<Vec<u8>>) -> Result<(), String> {
    let mut stdin = child.stdin.take().expect("stdin is piped");
    let mut write_error = None;
    for frame in frames {
        if let Err(e) = stdin.write_all(&frame) {
            write_error = Some(e);
            break;
        }
    }
    // closing ffmpeg's input tells it the video has ended
    drop(stdin);
    let status = child.wait().map_err(|e| e.to_string())?;
    if !status.success() {
        return Err(format!("ffmpeg exited with {status}"));
    }
    match write_error {
        Some(e) => Err(format!("writing to ffmpeg: {e}")),
        None => Ok(()),
    }
}

/// NVENC if this machine's ffmpeg and GPU can use it, otherwise libx264.
/// Checks by encoding one blank frame, which also confirms ffmpeg exists.
fn pick_encoder() -> Result<&'static str, Box<dyn Error>> {
    let status = Command::new("ffmpeg")
        .args(["-hide_banner", "-loglevel", "error"])
        .args(["-f", "lavfi", "-i", "nullsrc=s=256x256", "-frames:v", "1"])
        .args(["-c:v", "h264_nvenc", "-f", "null", "-"])
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status();
    match status {
        Ok(status) if status.success() => Ok("h264_nvenc"),
        Ok(_) => Ok("libx264"),
        Err(e) if e.kind() == io::ErrorKind::NotFound => {
            Err("--save-video needs ffmpeg installed and on the PATH".into())
        }
        Err(e) => Err(format!("couldn't run ffmpeg: {e}").into()),
    }
}
