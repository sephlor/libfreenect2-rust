//! Describes a run, printed above the metrics summary so results from
//! different machines, builds and pipelines can be compared.

use std::process::Command;

/// What was run and where. Examples add their own fields (pipeline, model,
/// ...); the build and machine details are filled in by [`new`](Self::new).
pub struct RunInfo {
    fields: Vec<(&'static str, String)>,
    environment: Vec<(&'static str, String)>,
}

impl RunInfo {
    /// Captures the build profile, decoder, GPU and git commit.
    pub fn new() -> Self {
        let profile = if cfg!(debug_assertions) {
            "debug"
        } else {
            "release"
        };
        // The library picks its decoder at compile time with the same feature.
        let decode = if cfg!(all(feature = "cuda", target_os = "linux")) {
            "GPU (nvJPEG)"
        } else {
            "CPU (zune-jpeg)"
        };
        Self {
            fields: Vec::new(),
            environment: vec![
                ("decode", decode.to_string()),
                ("GPU", gpu_name()),
                ("git commit", git_commit()),
                ("build profile", profile.to_string()),
            ],
        }
    }

    /// Adds a field the example knows about, such as the pipeline or model.
    pub fn add(&mut self, key: &'static str, value: impl ToString) {
        self.fields.push((key, value.to_string()));
    }

    /// Prints the example's fields, then `run_fields`, then the build and
    /// machine details.
    pub fn print(&self, run_fields: &[(&'static str, String)]) {
        println!("run:");
        let all = self
            .fields
            .iter()
            .chain(run_fields)
            .chain(&self.environment);
        for (key, value) in all {
            println!("  {key:<20}{value}");
        }
        println!();
    }
}

/// The GPU names `nvidia-smi` reports, or "unknown" if it can't be run.
fn gpu_name() -> String {
    run("nvidia-smi", &["--query-gpu=name", "--format=csv,noheader"])
        .map(|names| names.lines().collect::<Vec<_>>().join(", "))
        .unwrap_or_else(|| "unknown".into())
}

/// The checked-out commit, marked when tracked files have uncommitted
/// changes, or "unknown" outside a git checkout.
fn git_commit() -> String {
    let Some(hash) = run("git", &["rev-parse", "--short", "HEAD"]) else {
        return "unknown".into();
    };
    let dirty = run("git", &["status", "--porcelain", "--untracked-files=no"])
        .is_some_and(|status| !status.is_empty());
    if dirty {
        format!("{hash} (with uncommitted changes)")
    } else {
        hash
    }
}

/// Runs `program` in the repository and returns its trimmed output, or
/// `None` if it couldn't run or failed.
fn run(program: &str, args: &[&str]) -> Option<String> {
    let output = Command::new(program)
        .args(args)
        .current_dir(env!("CARGO_MANIFEST_DIR"))
        .output()
        .ok()
        .filter(|output| output.status.success())?;
    Some(String::from_utf8_lossy(&output.stdout).trim().to_string())
}
