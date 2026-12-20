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
    /// When the app finished with the frame and recorded it.
    recorded_at: Instant,
}

impl FrameRecord {
    pub fn new(frame: &Frame, pose: Option<PoseStages>) -> Self {
        Self {
            sequence: frame.sequence(),
            library_timings: frame.timings(),
            pose,
            recorded_at: Instant::now(),
        }
    }
}

#[derive(Default)]
pub struct RunMetrics {
    records: Vec<FrameRecord>,
    /// Stages the example times itself, printed after the others.
    extra_stages: Vec<(&'static str, Vec<Duration>)>,
}

impl RunMetrics {
    pub fn new() -> Self {
        Self {
            records: Vec::new(),
            extra_stages: Vec::new(),
        }
    }

    /// Records one sample of a stage the example times itself, such as
    /// registration. Printed as its own row in the summary.
    pub fn add_stage(&mut self, name: &'static str, duration: Duration) {
        match self.extra_stages.iter_mut().find(|(n, _)| *n == name) {
            Some((_, samples)) => samples.push(duration),
            None => self.extra_stages.push((name, vec![duration])),
        }
    }
    /// How many frames were recorded.
    pub fn frame_count(&self) -> usize {
        self.records.len()
    }

    pub fn record_frame(&mut self, frame: &Frame, pose: Option<PoseStages>) {
        self.records.push(FrameRecord::new(frame, pose));
    }

    /// Like [`record_frame`](Self::record_frame), for frames that aren't
    /// color [`Frame`]s, such as depth frames.
    pub fn record(&mut self, sequence: u32, timings: libfreenect2_rust::FrameTimings) {
        self.records.push(FrameRecord {
            sequence,
            library_timings: timings,
            pose: None,
            recorded_at: Instant::now(),
        });
    }

    pub fn print_summary(&self, stats: StreamStats) {
        println!("metrics summary:");

        println!("{stats}");

        let missing: u64 = self
            .records
            .windows(2)
            .map(|w| u64::from(w[1].sequence.wrapping_sub(w[0].sequence).saturating_sub(1)))
            .sum();
        // println!("missing sequences: {missing}");

        // Whatever the two handoffs don't explain never became a complete packet.
        let lost = missing
            .saturating_sub(stats.packets_dropped)
            .saturating_sub(stats.frames_dropped);
        println!("  lost before parsing: {lost}");
        println!();

        print_stages(&self.records);
        for (name, samples) in &self.extra_stages {
            print_stats(name, &mut samples.clone());
        }
    }
}

fn print_stages(rows: &[FrameRecord]) {
    let stage = |f: fn(&FrameRecord) -> Duration| -> Vec<Duration> { rows.iter().map(f).collect() };

    let optional_stage = |f: fn(&FrameRecord) -> Option<Duration>| -> Vec<Duration> {
        rows.iter().filter_map(f).collect()
    };

    println!(
        "  {:<20}{:>8}{:>9}{:>9}{:>9}{:>9}  (ms)",
        "stage", "samples", "mean", "median", "p99", "max"
    );
    // Should be close to zero anyway
    // print_stats(
    //     "packet wait",
    //     &mut stage(|t| t.library_timings.packet_wait()),
    // );
    print_stats("decode", &mut stage(|t| t.library_timings.process()));
    print_stats(
        "copy to host",
        &mut stage(|t| t.library_timings.copy_to_host()),
    );
    print_stats("library total", &mut stage(|t| t.library_timings.latency()));
    print_stats("frame wait", &mut stage(|t| t.library_timings.frame_wait()));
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
        "pose thread total",
        &mut optional_stage(|t| t.pose.as_ref().map(|p| p.total)),
    );
    print_stats(
        "e2e",
        &mut stage(|t| t.recorded_at - t.library_timings.packet_complete),
    );
}

/// Prints one table row for a stage; stages with no samples are skipped.
fn print_stats(name: &str, times: &mut [Duration]) {
    if times.is_empty() {
        return;
    }
    times.sort();
    let len = times.len();
    let mean = times.iter().sum::<Duration>() / len as u32;
    let median = times[len / 2];
    let max = times[len - 1];
    let p99 = times[(len as f64 * 0.99) as usize];

    let ms = |d: Duration| d.as_secs_f64() * 1000.0;

    println!(
        "  {:<20}{:>8}{:>9.2}{:>9.2}{:>9.2}{:>9.2}",
        name,
        len,
        ms(mean),
        ms(median),
        ms(p99),
        ms(max)
    );
}
