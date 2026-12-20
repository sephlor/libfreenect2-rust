//! Links the CUDA libraries the `cuda` feature calls through hand-written FFI,
//! and compiles the depth kernels.

use std::env;
use std::path::PathBuf;
use std::process::Command;

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-env-changed=CUDA_HOME");

    // Cargo exposes enabled features to build scripts as CARGO_FEATURE_<NAME>.
    // The feature only takes effect on Linux, matching the cfgs in src/.
    if env::var_os("CARGO_FEATURE_CUDA").is_none()
        || env::var("CARGO_CFG_TARGET_OS").as_deref() != Ok("linux")
    {
        return;
    }

    let cuda_home = env::var("CUDA_HOME").unwrap_or_else(|_| "/usr/local/cuda".into());
    println!("cargo:rustc-link-search=native={cuda_home}/lib64");
    println!("cargo:rustc-link-lib=dylib=nvjpeg");

    compile_kernels(&cuda_home);
}

/// Compiles kernels/depth.cu to a cubin in OUT_DIR, for the architecture in
/// CUDA_ARCH (default sm_121, the GB10).
///
/// A cubin rather than PTX: a driver can only JIT PTX from a toolkit no newer
/// than itself, and the toolkit here can be newer than the driver.
///
/// `-fmad=false` stops nvcc fusing multiplies and adds, which Rust doesn't
/// do either, so the kernels round like the CPU processor.
fn compile_kernels(cuda_home: &str) {
    const SOURCE: &str = "kernels/depth.cu";
    println!("cargo:rerun-if-changed={SOURCE}");
    println!("cargo:rerun-if-env-changed=CUDA_ARCH");

    let arch = env::var("CUDA_ARCH").unwrap_or_else(|_| "sm_121".into());
    let out = PathBuf::from(env::var("OUT_DIR").unwrap()).join("depth.cubin");
    let nvcc = PathBuf::from(cuda_home).join("bin/nvcc");

    let status = Command::new(&nvcc)
        .args([
            "-cubin",
            "-O3",
            "-fmad=false",
            &format!("-arch={arch}"),
            "-o",
        ])
        .arg(&out)
        .arg(SOURCE)
        .status()
        .unwrap_or_else(|e| panic!("couldn't run {}: {e}", nvcc.display()));
    assert!(
        status.success(),
        "nvcc failed to compile {SOURCE}: {status}"
    );
}
