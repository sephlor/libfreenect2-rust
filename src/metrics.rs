use std::time::Duration;

pub struct Metrics {
    pub decode_times: Vec<Duration>,
}

impl Default for Metrics {
    fn default() -> Self {
        Self::new()
    }
}

impl Metrics {
    pub fn new() -> Self {
        Self {
            decode_times: Vec::new(),
        }
    }

    pub fn print_report(&mut self) {
        println!("***deocode metrics report:***");
        self.decode_times.sort();
        let len = self.decode_times.len();
        let mean = self.decode_times.iter().sum::<Duration>() / len as u32;
        let median = self.decode_times[len / 2 - 1];
        let max = self.decode_times[len - 1];
        let p99 = self.decode_times[(len as f64 * 0.99) as usize];

        let fps = 30.0;
        let budget = Duration::from_secs_f64(1.0 / fps);
        let over_budget = self.decode_times.iter().filter(|d| **d > budget).count();

        let ms = |d: Duration| d.as_secs_f64() * 1000.0;

        println!("{:<12}{:>12}", "samples:", len);
        println!("{:<12}{:>9.2} ms", "max:", ms(max));
        println!("{:<12}{:>9.2} ms", "p99:", ms(p99));
        println!("{:<12}{:>9.2} ms", "median:", ms(median));
        println!("{:<12}{:>9.2} ms", "mean:", ms(mean));
        println!("{:<12}{:>12}", "frames over budget:", over_budget);
    }
}
