mod common;

use std::error::Error;
use std::process::ExitCode;
use std::time::{Duration, Instant};

use libfreenect2_rust::Kinect;
use log::error;

use crate::common::{StageTimes, render};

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
    let mut times = StageTimes::new();

    let frames = kinect.start()?;

    let next_frame = || {
        let f = frames.try_recv()?;
        times.record(&f);
        Ok(f)
    };

    let _deadline = Some(Instant::now() + Duration::new(30, 0));

    let render_result = render::run(next_frame, None);

    times.summary();
    kinect.stop()?;
    println!("stats: {}", kinect.stats());
    kinect.close()?;

    render_result
}
