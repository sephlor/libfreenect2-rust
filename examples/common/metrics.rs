use std::time::{Duration, Instant};

use libfreenect2_rust::{Frame, StreamStats};

pub struct PoseStages {
    preprocess: Option<Duration>,
    inference: Option<Duration>,
    postprocess: Option<Duration>,
    total: Duration,
}

impl PoseStages {
    #[allow(dead_code)] // only the pose examples record pose stages
    pub fn new(
        preprocess: Option<Duration>,
        inference: Option<Duration>,
        postprocess: Option<Duration>,
        total: Duration,
    ) -> Self {
        Self {
            preprocess,
            inference,
            postprocess,
            total,
        }
    }
}

pub struct FrameRecord {
    sequence: u32,
    library_timings: libfreenect2_rust::FrameTimings,
    pose: Option<PoseStages>,
    received_at: Instant,
}

impl FrameRecord {
    pub fn new(frame: &Frame, pose: Option<PoseStages>) -> Self {
        Self {
            sequence: frame.sequence(),
            library_timings: frame.timings(),
            pose,
            received_at: Instant::now(),
        }
    }
}

#[derive(Default)]
pub struct RunMetrics {
    records: Vec<FrameRecord>,
}

impl RunMetrics {
    pub fn new() -> Self {
        Self {
            records: Vec::new(),
        }
    }
    pub fn record_frame(&mut self, frame: &Frame, pose: Option<PoseStages>) {
        self.records.push(FrameRecord::new(frame, pose));
    }

    pub fn print_summary(&self, stats: StreamStats) {
        println!("*** metrics summary: ***");

        println!("stream stats: {} ", stats);

        let missing: u64 = self
            .records
            .windows(2)
            .map(|w| u64::from(w[1].sequence.wrapping_sub(w[0].sequence).saturating_sub(1)))
            .sum();
        println!("  {:<20}{:>12}", "missing sequences:", missing);

        print_stages(&self.records);
    }
}

fn print_stages(rows: &[FrameRecord]) {
    let stage = |f: fn(&FrameRecord) -> Duration| -> Vec<Duration> { rows.iter().map(f).collect() };

    let optional_stage = |f: fn(&FrameRecord) -> Option<Duration>| -> Vec<Duration> {
        rows.iter().filter_map(f).collect()
    };

    print_stats(
        "library latency",
        &mut stage(|t| t.library_timings.latency()),
    );
    print_stats("decode stage", &mut stage(|t| t.library_timings.decode()));
    print_stats(
        "pose preprocess",
        &mut optional_stage(|t| t.pose.as_ref()?.preprocess),
    );
    print_stats(
        "pose inference",
        &mut optional_stage(|t| t.pose.as_ref()?.inference),
    );
    print_stats(
        "pose postprocess",
        &mut optional_stage(|t| t.pose.as_ref()?.postprocess),
    );
    print_stats(
        "pose stage totals",
        &mut optional_stage(|t| t.pose.as_ref().map(|p| p.total)),
    );
    print_stats(
        "e2e",
        &mut stage(|t| t.received_at - t.library_timings.packet_complete),
    );
}

fn print_stats(name: &str, times: &mut [Duration]) {
    if times.is_empty() {
        println!("{name}: no samples");
        return;
    }
    println!("{} metrics:", name);
    times.sort();
    let len = times.len();
    let mean = times.iter().sum::<Duration>() / len as u32;
    let median = times[len / 2];
    let max = times[len - 1];
    let p99 = times[(len as f64 * 0.99) as usize];

    let ms = |d: Duration| d.as_secs_f64() * 1000.0;

    println!("  {:<20}{:>12}", "samples:", len);
    println!("  {:<20}{:>9.2} ms", "max:", ms(max));
    println!("  {:<20}{:>9.2} ms", "p99:", ms(p99));
    println!("  {:<20}{:>9.2} ms", "median:", ms(median));
    println!("  {:<20}{:>9.2} ms", "mean:", ms(mean));
}
