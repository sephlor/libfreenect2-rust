#[allow(dead_code)] // not every example uses every part
pub mod args;
#[allow(dead_code)] // view also records depth frames, the others only color frames
pub mod metrics;
#[allow(dead_code)] // view uses run_grid, the pose examples run
pub mod render;
pub mod run_info;
#[allow(dead_code)] // only the pose examples save video
pub mod video;
