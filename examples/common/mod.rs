pub mod metrics;
pub mod render;

use std::path::PathBuf;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

pub use metrics::StageTimes;

/// If the example was run with `record` (`cargo run --example <name> record`),
/// a new directory for this run: `output/recordings/<unix seconds>`.
#[allow(dead_code)] // not every example records
pub fn record_args() -> Option<(PathBuf, Option<Duration>)> {
    let mut args = std::env::args().skip(1).skip_while(|a| a != "record");
    args.next()?;
    let duration = args
        .next()
        .and_then(|s| s.parse().ok())
        .map(Duration::from_secs);

    let secs = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .expect("system clock is before 1970")
        .as_secs();
    Some((PathBuf::from(format!("output/recordings/{secs}")), duration))
}
