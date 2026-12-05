mod common;

use std::error::Error;
use std::process::ExitCode;
use std::sync::mpsc::TryRecvError;
use std::time::{Duration, Instant};

use common::render;
use image::EncodableLayout;
use libfreenect2_rust::{Frame, Kinect, RecvError};
use log::{error, info};
use ultralytics_inference::YOLOModel;
use ultralytics_inference::annotate::AnnotateOptions;

use crate::common::StageTimes;

fn main() -> ExitCode {
    env_logger::Builder::new()
        .filter_level(log::LevelFilter::Info)
        .filter_module("nusb", log::LevelFilter::Info)
        .parse_env(env_logger::Env::default())
        .init();
    ultralytics_inference::logging::set_verbose(false);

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

    let model_path = match std::env::args_os().nth(1) {
        Some(path) => std::path::PathBuf::from(path),
        None => std::env::home_dir()
            .ok_or("could not determine home directory")?
            .join("dev/models/yolo26n-pose.onnx"),
    };
    let mut model = YOLOModel::load(&model_path)?;

    info!("inference on: {}", model.execution_provider());

    let (results_tx, results_rx) = std::sync::mpsc::sync_channel::<(Frame, Duration)>(1);

    let inference = std::thread::spawn({
        move || {
            for mut frame in frames {
                let inference_start = Instant::now();
                // Convert to DynamicImage
                let rgb = image::RgbImage::from_raw(
                    frame.width() as u32,
                    frame.height() as u32,
                    frame.data().to_vec(),
                )
                .unwrap();
                let dynimg = image::DynamicImage::ImageRgb8(rgb);

                // Run inference
                let results = model.predict_image(&dynimg, "".to_string()).unwrap();

                // add keypoints to the image
                let options = AnnotateOptions {
                    top_k: 5,
                    show_boxes: false,
                    ..AnnotateOptions::default()
                };
                let result = ultralytics_inference::annotate::annotate_image_with_options(
                    &dynimg,
                    &results[0],
                    &options,
                );
                let annotated = result.into_rgb8().into_raw();
                frame.data_mut().copy_from_slice(annotated.as_bytes());

                // TODO: actually includes drawing also
                let inference_time = inference_start.elapsed();

                // send on final images to render
                if results_tx.send((frame, inference_time)).is_err() {
                    break;
                }
            }
        }
    });

    let next_frame = {
        let times = &mut times;
        move || {
            let (f, infernce_time) = results_rx.try_recv().map_err(|e| match e {
                TryRecvError::Empty => RecvError::Empty,
                TryRecvError::Disconnected => RecvError::Disconnected,
            })?;
            // TODO: merge these
            times.record(&f);
            times.record_inference(infernce_time);
            Ok(f)
        }
    };

    let render_result = render::run(next_frame, None);

    times.summary();
    kinect.stop()?;

    let _ = inference.join();

    kinect.close()?;

    render_result
}
