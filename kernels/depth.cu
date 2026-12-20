// Depth processing kernels, ported from CpuDepthProcessor (src/depth/processor.rs)
// with libfreenect2's cuda_depth_packet_processor.cu as the guide to the kernel
// layout.
//
// Like the CPU processor, the kernels work bottom row first and use the same
// DepthTables, flipped P0 tables included. The C++ CUDA processor works top row
// first instead, so don't mix in its indexing.
//
// build.rs compiles this to a cubin for one GPU architecture.

// Mirrors `Parameters` in src/depth/processor.rs, field for field. The Rust
// side checks the size when it uploads it.
struct DepthParams {
    float ab_multiplier;
    float ab_multiplier_per_frq[3];
    float ab_output_multiplier;

    float joint_bilateral_ab_threshold;
    float joint_bilateral_max_edge;
    float joint_bilateral_exp;
    float gaussian_kernel[9];

    float phase_offset;
    float unambiguous_dist;
    float individual_ab_threshold;
    float ab_threshold;
    float ab_confidence_slope;
    float ab_confidence_offset;
    float min_dealias_confidence;
    float max_dealias_confidence;

    float edge_ab_avg_min_value;
    float edge_ab_std_dev_threshold;
    float edge_close_delta_threshold;
    float edge_far_delta_threshold;
    float edge_max_delta_threshold;
    float edge_avg_delta_threshold;

    // mm
    float min_depth;
    // mm
    float max_depth;
};

extern "C" {

__constant__ DepthParams params;

}
