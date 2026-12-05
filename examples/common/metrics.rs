use std::time::Duration;

use libfreenect2_rust::Frame;

pub struct StageTimes {
    pub decode_times: Vec<Duration>,
    pub inference_times: Vec<Duration>,
}

impl Default for StageTimes {
    fn default() -> Self {
        Self::new()
    }
}

impl StageTimes {
    pub fn new() -> Self {
        Self {
            decode_times: Vec::new(),
            inference_times: Vec::new(),
        }
    }
    pub fn record(&mut self, frame: &Frame) {
        self.decode_times.push(frame.decode_duration());
    }

    // TODO: merge these
    // Each example compiles its own copy of `common`, and only the inference
    // examples call this.
    #[allow(dead_code)]
    pub fn record_inference(&mut self, duration: Duration) {
        self.inference_times.push(duration);
    }

    pub fn summary(&mut self) {
        println!("***metrics report:***");

        print_stats("decode", &mut self.decode_times);
        print_stats("inference", &mut self.inference_times);
    }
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

    let fps = 30.0;
    let budget = Duration::from_secs_f64(1.0 / fps);
    let over_budget = times.iter().filter(|d| **d > budget).count();

    let ms = |d: Duration| d.as_secs_f64() * 1000.0;

    println!("  {:<20}{:>12}", "samples:", len);
    println!("  {:<20}{:>9.2} ms", "max:", ms(max));
    println!("  {:<20}{:>9.2} ms", "p99:", ms(p99));
    println!("  {:<20}{:>9.2} ms", "median:", ms(median));
    println!("  {:<20}{:>9.2} ms", "mean:", ms(mean));
    println!("  {:<20}{:>12}", "frames over budget:", over_budget);
}
