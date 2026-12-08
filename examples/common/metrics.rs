use std::time::{Duration, Instant};

use libfreenect2_rust::{Frame, StreamStats};

pub struct FrameRecord {
    sequence: u32,
    library_timings: libfreenect2_rust::FrameTimings,
    // time received by app to measure library pipeline latency
    received_at: Instant,
    // TODO: other timings from other examples like inference times
}

impl FrameRecord {
    pub fn new(frame: &Frame) -> Self {
        Self {
            sequence: frame.sequence(),
            library_timings: frame.timings(),
            received_at: Instant::now(),
        }
    }
}

pub struct RunMetrics {
    records: Vec<FrameRecord>,
}

impl Default for RunMetrics {
    fn default() -> Self {
        Self::new()
    }
}

impl RunMetrics {
    pub fn new() -> Self {
        Self {
            records: Vec::new(),
        }
    }
    pub fn record_frame(&mut self, frame: &Frame) {
        self.records.push(FrameRecord::new(frame));
    }

    pub fn print_summary(&mut self, drops: StreamStats) {
        println!("*** metrics summary: ***");

        // println!("  {:<20}{:>12}", "packets dropped:", drops.packets_dropped);
        // println!("  {:<20}{:>12}", "frames dropped:", drops.frames_dropped);
        println!("stream stats: {} ", drops);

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

    print_stats(
        "library latency",
        &mut stage(|t| t.library_timings.latency()),
    );
    print_stats("decode stage", &mut stage(|t| t.library_timings.decode()));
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
