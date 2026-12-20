mod common;

use std::error::Error;
use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::mpsc::TryRecvError;
use std::time::Instant;

use clap::Parser;
use common::render;
use image::{ImageBuffer, Rgb};
use imageproc::drawing::{Canvas, draw_filled_circle_mut, draw_line_segment_mut};
use libfreenect2_rust::{Frame, RecvError};
use log::{error, info, warn};
use ndarray::Axis;
use ort::ep::{self, ExecutionProvider};
use ort::session::Session;
use ort::session::builder::GraphOptimizationLevel;

use crate::common::args::{ExampleArgs, start_color};
use crate::common::metrics::{PoseStages, RunMetrics};
use crate::common::run_info::RunInfo;
use crate::common::video::VideoArgs;

/// Kinect color frame size.
const FRAME_WIDTH: usize = 1920;
const FRAME_HEIGHT: usize = 1080;

/// Square model input size: float32[1, 3, MODEL_SIZE, MODEL_SIZE].
const MODEL_SIZE: usize = 640;
/// Values in one channel plane of the model input.
const PLANE: usize = MODEL_SIZE * MODEL_SIZE;
/// Shrink factor from the frame to the model input (1920 / 640 = 3).
const SCALE_FACTOR: usize = FRAME_WIDTH / MODEL_SIZE;
/// Grey rows above (and below) the shrunk image to make it square ((640 - 360) / 2 = 140).
const PAD_OFFSET: usize = (MODEL_SIZE - FRAME_HEIGHT / SCALE_FACTOR) / 2;
/// Ultralytics' letterbox grey (114, 114, 114), normalized to 0..1.
const PAD_VALUE: f32 = 114.0 / 255.0;

/// COCO-Pose keypoints per person.
const NUM_KEYPOINTS: usize = 17;
/// Index of the first keypoint's x in a model output column
/// (cx, cy, w, h, conf, then NUM_KEYPOINTS * (x, y, visibility)).
const KPT_START: usize = 5;

/// One detected person, in original frame pixels.
struct Person {
    /// Box as center x, center y, width, height.
    bbox: [f32; 4],
    conf: f32,
    keypoints: [Keypoint; NUM_KEYPOINTS],
}

struct Keypoint {
    x: f32,
    y: f32,
    visibility: f32,
}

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

/// Runs pose detection on the Kinect's color stream, or on a recording.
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

    let env = ort::init().build()?;
    let mut builder = Session::builder(&env)?
        .with_optimization_level(GraphOptimizationLevel::Level3)?
        .with_intra_threads(4)?;
    // Registering directly (rather than with_execution_providers) returns the
    // error, so we know which provider the session actually runs on.
    // ort is built with CUDA on Linux and CoreML on macOS (see Cargo.toml).
    #[cfg(target_os = "linux")]
    let ep_name = match ep::CUDA::default().register(&mut builder) {
        Ok(()) => ep::CUDA::NAME,
        Err(e) => {
            warn!("CUDA unavailable, falling back to CPU: {e}");
            ep::CPU::NAME
        }
    };
    #[cfg(target_os = "macos")]
    let ep_name = match ep::CoreML::default().register(&mut builder) {
        Ok(()) => ep::CoreML::NAME,
        Err(e) => {
            warn!("CoreML unavailable, falling back to CPU: {e}");
            ep::CPU::NAME
        }
    };
    #[cfg(not(any(target_os = "linux", target_os = "macos")))]
    let ep_name = ep::CPU::NAME;
    let mut model = builder.commit_from_file(&model_path)?;

    info!("inference on: {ep_name}");

    let mut run_info = RunInfo::new(&kinect);
    run_info.add("pipeline", "custom");
    run_info.add("execution provider", ep_name);
    run_info.add("model", model_path.display());
    run_info.add("source", source);

    // Warm up
    let blank = vec![PAD_VALUE; 3 * PLANE];
    model.run(ort::inputs![ort::value::Tensor::from_array((
        [1usize, 3, MODEL_SIZE, MODEL_SIZE],
        blank,
    ))?])?;

    // benchmark runs keep every frame, so the video waits for ffmpeg too
    let mut video = args.video.open(args.example.benchmark)?;

    let frames = start_color(&mut kinect)?;

    let (results_tx, results_rx) = std::sync::mpsc::sync_channel::<(Frame, PoseStages)>(1);

    let inference_thread = std::thread::spawn(move || -> ort::Result<()> {
        for mut frame in frames {
            let pose_start = Instant::now();

            let input = preprocess(&frame, SCALE_FACTOR, PAD_OFFSET)?;

            let inference_start = Instant::now();

            let outputs = model.run(ort::inputs![input])?;

            let postprocess_start = Instant::now();

            let people = postprocess(&outputs, SCALE_FACTOR, PAD_OFFSET)?;

            let postprocess_time = Some(postprocess_start.elapsed());

            draw_skeletons(&mut frame, &people);

            let preprocess_time = Some(inference_start - pose_start);
            let inference_time = Some(postprocess_start - inference_start);
            let pose_total = pose_start.elapsed();
            let pose = PoseStages::new(
                preprocess_time,
                inference_time,
                postprocess_time,
                pose_total,
            );

            if results_tx.send((frame, pose)).is_err() {
                break;
            }
        }
        Ok(())
    });

    let render_result = if args.example.headless {
        // blocks for each result until the inference thread finishes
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
    match inference_thread.join() {
        Ok(Ok(())) => {}
        Ok(Err(e)) => error!("inference failed: {e}"),
        Err(_) => error!("inference thread panicked"),
    }

    kinect.close()?;

    render_result
}

/// Turns a decoded frame into the model's float32[1,3,640,640] input: shrinks by
/// `scale_factor`, splits interleaved RGB into planes, normalizes to 0..1, and
/// letterboxes with `pad_offset` rows of grey on top and bottom.
fn preprocess(
    frame: &Frame,
    scale_factor: usize,
    pad_offset: usize,
) -> ort::Result<ort::value::Tensor<f32>> {
    let mut input = vec![PAD_VALUE; 3 * PLANE];

    let interleaved = frame.data();

    let small_w = frame.width() / scale_factor; // 640
    let small_h = frame.height() / scale_factor; // 360

    // exact 3x area downscale
    let w = frame.width();
    // average (/ scale_factor²) and normalize (/ 255) in one divide
    let div = (scale_factor * scale_factor) as f32 * 255.0;
    for y in 0..small_h {
        for x in 0..small_w {
            let mut sum = [0u32; 3];
            for dy in 0..scale_factor {
                for dx in 0..scale_factor {
                    let src = ((y * scale_factor + dy) * w + (x * scale_factor + dx)) * 3;
                    sum[0] += interleaved[src] as u32;
                    sum[1] += interleaved[src + 1] as u32;
                    sum[2] += interleaved[src + 2] as u32;
                }
            }

            let dst = (y + pad_offset) * MODEL_SIZE + x;
            input[dst] = sum[0] as f32 / div;
            input[PLANE + dst] = sum[1] as f32 / div;
            input[2 * PLANE + dst] = sum[2] as f32 / div;
        }
    }

    ort::value::Tensor::from_array(([1usize, 3, MODEL_SIZE, MODEL_SIZE], input))
}

/// Turns the model's float32[1,56,8400] output into the confident predictions,
/// with boxes and keypoints mapped back to the original frame's pixels.
fn postprocess(
    outputs: &ort::session::SessionOutputs<'_>,
    scale_factor: usize,
    pad_offset: usize,
) -> ort::Result<Vec<Person>> {
    let predictions = outputs["output0"].try_extract_array::<f32>()?;

    let conf_threshold = 0.7;

    let s = scale_factor as f32;
    let pad = pad_offset as f32;

    // each column of the [56, 8400] batch item is one candidate
    let candidates = predictions
        .index_axis(Axis(0), 0)
        .axis_iter(Axis(1))
        .filter(|c| c[4] >= conf_threshold)
        .map(|c| Person {
            bbox: [c[0] * s, (c[1] - pad) * s, c[2] * s, c[3] * s],
            conf: c[4],
            keypoints: std::array::from_fn(|k| {
                let i = KPT_START + k * 3;
                Keypoint {
                    x: c[i] * s,
                    y: (c[i + 1] - pad) * s,
                    visibility: c[i + 2],
                }
            }),
        })
        .collect();

    Ok(nms(candidates, IOU_THRESHOLD))
}

/// Boxes overlapping a more confident box by more than this are duplicates.
/// 0.7 is Ultralytics' default.
const IOU_THRESHOLD: f32 = 0.7;

/// Greedy non-maximum suppression: keeps the most confident person, drops every
/// remaining one whose box overlaps it by more than `iou_threshold`, and repeats.
fn nms(mut candidates: Vec<Person>, iou_threshold: f32) -> Vec<Person> {
    candidates.sort_by(|a, b| b.conf.total_cmp(&a.conf));

    let mut kept: Vec<Person> = Vec::new();
    for candidate in candidates {
        if kept
            .iter()
            .all(|k| iou(&k.bbox, &candidate.bbox) <= iou_threshold)
        {
            kept.push(candidate);
        }
    }
    kept
}

/// Intersection over union of two (cx, cy, w, h) boxes.
fn iou(a: &[f32; 4], b: &[f32; 4]) -> f32 {
    let corners =
        |[cx, cy, w, h]: [f32; 4]| (cx - w / 2.0, cy - h / 2.0, cx + w / 2.0, cy + h / 2.0);
    let (ax1, ay1, ax2, ay2) = corners(*a);
    let (bx1, by1, bx2, by2) = corners(*b);

    let inter_w = (ax2.min(bx2) - ax1.max(bx1)).max(0.0);
    let inter_h = (ay2.min(by2) - ay1.max(by1)).max(0.0);
    let inter = inter_w * inter_h;

    let union = a[2] * a[3] + b[2] * b[3] - inter;
    if union > 0.0 { inter / union } else { 0.0 }
}

/// COCO keypoint skeleton: the limbs as pairs of 0-based keypoint indices,
/// from the COCO dataset's person keypoint annotations (https://cocodataset.org).
const SKELETON: [[usize; 2]; 19] = [
    [15, 13],
    [13, 11],
    [16, 14],
    [14, 12],
    [11, 12],
    [5, 11],
    [6, 12],
    [5, 6],
    [5, 7],
    [6, 8],
    [7, 9],
    [8, 10],
    [1, 2],
    [0, 1],
    [0, 2],
    [1, 3],
    [2, 4],
    [3, 5],
    [4, 6],
];
const KPT_VIS_THRESHOLD: f32 = 0.5;
/// Limb line width in pixels on the 1920x1080 frame.
const LIMB_WIDTH: f32 = 4.0;

/// Draws a line `width` pixels wide as 1-pixel lines side by side, offset along
/// the line's normal in half-pixel steps so diagonal lines don't leave gaps.
fn draw_thick_line<C: Canvas>(
    canvas: &mut C,
    start: (f32, f32),
    end: (f32, f32),
    width: f32,
    color: C::Pixel,
) {
    let (dx, dy) = (end.0 - start.0, end.1 - start.1);
    let len = dx.hypot(dy);
    if len == 0.0 {
        return;
    }
    // unit vector perpendicular to the line
    let (nx, ny) = (-dy / len, dx / len);

    let steps = (width * 2.0) as i32;
    for i in 0..=steps {
        let offset = i as f32 * 0.5 - width / 2.0;
        let (ox, oy) = (nx * offset, ny * offset);
        draw_line_segment_mut(
            canvas,
            (start.0 + ox, start.1 + oy),
            (end.0 + ox, end.1 + oy),
            color,
        );
    }
}

/// Draws keypoints and limbs for each person directly into the frame's pixels.
fn draw_skeletons(frame: &mut Frame, people: &[Person]) {
    let (w, h) = (frame.width() as u32, frame.height() as u32);
    // wraps the frame's bytes as an image without copying
    let Some(mut img) = ImageBuffer::<Rgb<u8>, &mut [u8]>::from_raw(w, h, frame.data_mut()) else {
        return;
    };

    let line_color = Rgb([0, 255, 0]);
    let point_color = Rgb([255, 0, 0]);

    for person in people {
        let kpts = &person.keypoints;

        // limbs first, so the points draw on top
        for [a, b] in SKELETON {
            let (a, b) = (&kpts[a], &kpts[b]);
            if a.visibility >= KPT_VIS_THRESHOLD && b.visibility >= KPT_VIS_THRESHOLD {
                draw_thick_line(&mut img, (a.x, a.y), (b.x, b.y), LIMB_WIDTH, line_color);
            }
        }

        for kpt in kpts {
            if kpt.visibility >= KPT_VIS_THRESHOLD {
                draw_filled_circle_mut(&mut img, (kpt.x as i32, kpt.y as i32), 5, point_color);
            }
        }
    }
}
