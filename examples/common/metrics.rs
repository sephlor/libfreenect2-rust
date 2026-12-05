use std::time::Duration;

use libfreenect2_rust::Frame;

pub struct StageTimes {
    pub decode_times: Vec<Duration>,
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
        }
    }
    pub fn record(&mut self, frame: &Frame) {
        self.decode_times.push(frame.decode_duration());
    }

    pub fn summary(&mut self) {
        if self.decode_times.is_empty() {
            println!("no samples");
            return;
        }
        println!("***decode metrics report:***");
        self.decode_times.sort();
        let len = self.decode_times.len();
        let mean = self.decode_times.iter().sum::<Duration>() / len as u32;
        let median = self.decode_times[len / 2];
        let max = self.decode_times[len - 1];
        let p99 = self.decode_times[(len as f64 * 0.99) as usize];

        let fps = 30.0;
        let budget = Duration::from_secs_f64(1.0 / fps);
        let over_budget = self.decode_times.iter().filter(|d| **d > budget).count();

        let ms = |d: Duration| d.as_secs_f64() * 1000.0;

        println!("{:<20}{:>12}", "samples:", len);
        println!("{:<20}{:>9.2} ms", "max:", ms(max));
        println!("{:<20}{:>9.2} ms", "p99:", ms(p99));
        println!("{:<20}{:>9.2} ms", "median:", ms(median));
        println!("{:<20}{:>9.2} ms", "mean:", ms(mean));
        println!("{:<20}{:>12}", "frames over budget:", over_budget);
    }
}
