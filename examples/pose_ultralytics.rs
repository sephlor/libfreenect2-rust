mod common;

use std::error::Error;
use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::mpsc::TryRecvError;
use std::time::{Duration, Instant};

use clap::Parser;
use common::render;
use image::EncodableLayout;
use libfreenect2_rust::{Frame, RecvError};
use log::{error, info};
use ultralytics_inference::YOLOModel;
use ultralytics_inference::annotate::AnnotateOptions;

use crate::common::args::{ExampleArgs, start_color};
use crate::common::metrics::{PoseStages, RunMetrics};
use crate::common::run_info::RunInfo;
use crate::common::video::VideoArgs;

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

/// Draws pose skeletons on the Kinect's color stream, or on a recording.
#[derive(Parser)]
struct Args {
    /// ONNX pose model [default: ~/dev/models/yolo26n-pose.onnx]
    model: Option<PathBuf>,
    #[command(flatten)]
    example: ExampleArgs,
    #[command(flatten)]
    video: VideoArgs,
}

fn run() -> Result<(), Box<dyn Error>> {
    let args = Args::parse();
    let (mut kinect, source) = args.example.open()?;
    let mut metrics = RunMetrics::new();

    let model_path = match args.model {
        Some(path) => path,
        None => std::env::home_dir()
            .ok_or("could not determine home directory")?
            .join("dev/models/yolo26n-pose.onnx"),
    };
    let mut model = YOLOModel::load(&model_path)?;

    info!("inference on: {}", model.execution_provider());

    let mut run_info = RunInfo::new(&kinect);
    run_info.add("pipeline", "ultralytics");
    run_info.add("execution provider", model.execution_provider());
    run_info.add("model", model_path.display());
    run_info.add("source", source);

    // benchmark runs keep every frame, so the video waits for ffmpeg too
    let mut video = args.video.open(args.example.benchmark)?;

    let frames = start_color(&mut kinect)?;

    let (results_tx, results_rx) = std::sync::mpsc::sync_channel::<(Frame, PoseStages)>(1);

    let inference = std::thread::spawn({
        move || {
            for mut frame in frames {
                let pose_start = Instant::now();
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

                // includes annotating also
                let pose_total = pose_start.elapsed();
                let speed = &results[0].speed;
                let pose = PoseStages::new(
                    ms_to_duration(speed.preprocess),
                    ms_to_duration(speed.inference),
                    ms_to_duration(speed.postprocess),
                    pose_total,
                );

                // send on final images to render
                if results_tx.send((frame, pose)).is_err() {
                    break;
                }
            }
        }
    });

    let render_result = if args.example.headless {
        // until the inference thread finishes
        for (f, pose) in results_rx {
            metrics.record_frame(&f, Some(pose));
            if let Some(video) = &mut video {
                video.write(&f);
            }
        }
        Ok(())
    } else {
        let next_frame = {
            let metrics = &mut metrics;
            let video = &mut video;
            move || {
                let (f, pose) = results_rx.try_recv().map_err(|e| match e {
                    TryRecvError::Empty => RecvError::Empty,
                    TryRecvError::Disconnected => RecvError::Disconnected,
                })?;
                metrics.record_frame(&f, Some(pose));
                if let Some(video) = video.as_mut() {
                    video.write(&f);
                }
                Ok(f)
            }
        };
        render::run(next_frame, None)
    };

    kinect.stop()?;

    if let Some(video) = video {
        run_info.add("video", video.finish());
    }
    run_info.print(&[("frames", metrics.frame_count().to_string())]);
    metrics.print_summary(kinect.stats());
    let _ = inference.join();

    kinect.close()?;

    render_result
}

fn ms_to_duration(ms: Option<f64>) -> Option<Duration> {
    ms.map(|ms| Duration::from_secs_f64(ms / 1000.0))
}
