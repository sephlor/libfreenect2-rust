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

#define WIDTH 512
#define HEIGHT 424
// 16-bit words in one row of a subpacket, and in a whole subpacket
#define ROW_WORDS 352
#define SUBPACKET_WORDS (ROW_WORDS * HEIGHT)

// Per pixel, for one frequency: cos of the 3 phases, then sin of their
// negatives. A `[f32; 6]` in DepthTables::trig_tables.
struct Trig {
    float v[6];
};

// Per pixel, for each of the 3 frequencies: IR a, IR b, amplitude. A
// `[f32; 9]`, like CpuDepthProcessor::m.
struct Measurements {
    float v[9];
};

extern "C" {

__constant__ DepthParams params;

}

// CpuDepthProcessor::decode_pixel_measurement: unpacks the 11-bit measurement
// of subpacket `sub` at (x, y) and decodes it to 16 bits.
static __device__ int decode_pixel_measurement(const unsigned short* __restrict__ data,
                                               const short* __restrict__ lut11to16,
                                               unsigned sub, unsigned x, unsigned y)
{
    if (x < 1 || x > 510) {
        return lut11to16[0];
    }

    unsigned r1zi = ((x >> 2) + ((x & 0x3) << 7)) * 11;

    unsigned row = y < 212 ? y + 212 : 423 - y;
    const unsigned short* words = data + sub * SUBPACKET_WORDS + ROW_WORDS * row;

    unsigned r1yi = r1zi >> 4;
    r1zi &= 15;

    // unsigned, so the shift can't overflow
    unsigned i1 = (unsigned)words[r1yi] >> r1zi;
    unsigned i2 = (unsigned)words[r1yi + 1] << (16 - r1zi);

    return lut11to16[(i1 | i2) & 2047];
}

// CpuDepthProcessor::process_measurement_triple: IR a, IR b and amplitude for
// one frequency, into out[0..3].
static __device__ void process_measurement_triple(float ab_multiplier_per_frq,
                                                  float z_multiplier, const Trig& trig,
                                                  int m0i, int m1i, int m2i, float* out)
{
    if (z_multiplier <= 0.0f) {
        // invalid pixel
        out[0] = 0.0f;
        out[1] = 0.0f;
        out[2] = 0.0f;
        return;
    }
    if (m0i == 32767 || m1i == 32767 || m2i == 32767) {
        // saturated pixel
        out[0] = 0.0f;
        out[1] = 0.0f;
        out[2] = 65535.0f;
        return;
    }

    float m0 = (float)m0i;
    float m1 = (float)m1i;
    float m2 = (float)m2i;

    // formula given in Patent US 8,587,771 B2
    float ir_image_a = trig.v[0] * m0 + trig.v[1] * m1 + trig.v[2] * m2;
    float ir_image_b = trig.v[3] * m0 + trig.v[4] * m1 + trig.v[5] * m2;

    ir_image_a *= ab_multiplier_per_frq;
    ir_image_b *= ab_multiplier_per_frq;

    float ir_amplitude =
        sqrtf(ir_image_a * ir_image_a + ir_image_b * ir_image_b) * params.ab_multiplier;

    out[0] = ir_image_a;
    out[1] = ir_image_b;
    out[2] = ir_amplitude;
}

extern "C" {

// CpuDepthProcessor::process_pixel_stage1, one thread per pixel: decodes the
// 9 measurements of pixel i and writes m[i].
__global__ void stage1(const unsigned short* __restrict__ data,
                       const short* __restrict__ lut11to16,
                       const float* __restrict__ z_table,
                       const Trig* __restrict__ trig0,
                       const Trig* __restrict__ trig1,
                       const Trig* __restrict__ trig2,
                       Measurements* __restrict__ m)
{
    unsigned i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= WIDTH * HEIGHT) {
        return;
    }
    unsigned x = i % WIDTH;
    unsigned y = i / WIDTH;

    float z_multiplier = z_table[i];
    const Trig* trig[3] = {&trig0[i], &trig1[i], &trig2[i]};

    Measurements out;
#pragma unroll
    for (unsigned frequency = 0; frequency < 3; ++frequency) {
        unsigned first = 3 * frequency;
        int m0 = decode_pixel_measurement(data, lut11to16, first, x, y);
        int m1 = decode_pixel_measurement(data, lut11to16, first + 1, x, y);
        int m2 = decode_pixel_measurement(data, lut11to16, first + 2, x, y);
        process_measurement_triple(params.ab_multiplier_per_frq[frequency], z_multiplier,
                                   *trig[frequency], m0, m1, m2, &out.v[first]);
    }
    m[i] = out;
}

}
