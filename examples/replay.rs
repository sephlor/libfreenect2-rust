mod common;

use std::error::Error;
use std::process::ExitCode;

use libfreenect2_rust::Replay;
use log::error;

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
    let mut replay = Replay::new();

    let frames = replay.start()?;

    let render_result = render::run(frames, None);

    replay.stop();

    render_result
}
