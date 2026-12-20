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

// TAU and the f32 log constants Rust's std uses.
#define TAU 6.283185307179586
#define LOG2_E 1.44269504088896340735992468100189214f
#define LOG10_2 0.301029995663981195213738894724493027f
#define LOG2_10 3.32192809488736234787031942948939018f

// nan_to_inf in processor.rs: the C++ uses `x == x` to catch NaN from
// 1/sqrt and replaces it with infinity.
static __device__ float nan_to_inf(float v)
{
    return isnan(v) ? INFINITY : v;
}

// CpuDepthProcessor::filter_pixel_stage1: joint bilateral filter over the 3x3
// neighbourhood of (x, y), into out. Returns false if the neighbourhood looked
// like an edge.
static __device__ bool filter_pixel_stage1(unsigned x, unsigned y,
                                           const Measurements* __restrict__ m,
                                           Measurements& out)
{
    const Measurements& center = m[y * WIDTH + x];
    bool bilateral_max_edge_test = true;

    if (x < 1 || y < 1 || x > 510 || y > 422) {
        out = center;
        return bilateral_max_edge_test;
    }

#pragma unroll
    for (unsigned offset = 0; offset < 9; offset += 3) {
        const float* m_ptr = &center.v[offset];
        float norm2 = m_ptr[0] * m_ptr[0] + m_ptr[1] * m_ptr[1];
        float inv_norm = nan_to_inf(1.0f / sqrtf(norm2));
        float m_normalized[2] = {m_ptr[0] * inv_norm, m_ptr[1] * inv_norm};

        float weight_acc = 0.0f;
        float weighted_m_acc[2] = {0.0f, 0.0f};

        float threshold = (params.joint_bilateral_ab_threshold * params.joint_bilateral_ab_threshold)
                          / (params.ab_multiplier * params.ab_multiplier);
        float joint_bilateral_exp = params.joint_bilateral_exp;

        if (norm2 < threshold) {
            threshold = 0.0f;
            joint_bilateral_exp = 0.0f;
        }

        float dist_acc = 0.0f;

        unsigned j = 0;
#pragma unroll
        for (int yi = -1; yi <= 1; ++yi) {
#pragma unroll
            for (int xi = -1; xi <= 1; ++xi) {
                float kernel = params.gaussian_kernel[j];
                ++j;

                if (yi == 0 && xi == 0) {
                    weight_acc += kernel;
                    weighted_m_acc[0] += kernel * m_ptr[0];
                    weighted_m_acc[1] += kernel * m_ptr[1];
                    continue;
                }

                unsigned neighbor = (unsigned)((int)y + yi) * WIDTH + (unsigned)((int)x + xi);
                const float* other = &m[neighbor].v[offset];
                float other_norm2 = other[0] * other[0] + other[1] * other[1];
                float other_inv_norm = nan_to_inf(1.0f / sqrtf(other_norm2));
                float other_normalized[2] = {other[0] * other_inv_norm,
                                             other[1] * other_inv_norm};

                float dist = -(other_normalized[0] * m_normalized[0]
                               + other_normalized[1] * m_normalized[1]);
                dist += 1.0f;
                dist *= 0.5f;

                float weight = 0.0f;
                if (other_norm2 >= threshold) {
                    weight = kernel * expf(-LOG2_E * joint_bilateral_exp * dist);
                    dist_acc += dist;
                }

                weighted_m_acc[0] += weight * other[0];
                weighted_m_acc[1] += weight * other[1];
                weight_acc += weight;
            }
        }

        bilateral_max_edge_test =
            bilateral_max_edge_test && dist_acc < params.joint_bilateral_max_edge;

        out.v[offset] = 0.0f < weight_acc ? weighted_m_acc[0] / weight_acc : 0.0f;
        out.v[offset + 1] = 0.0f < weight_acc ? weighted_m_acc[1] / weight_acc : 0.0f;
        out.v[offset + 2] = m_ptr[2];
    }

    return bilateral_max_edge_test;
}

// CpuDepthProcessor::transform_measurements: (a, b, amplitude) to (phase,
// filtered amplitude, amplitude).
static __device__ float3 transform_measurements(float a, float b, float amplitude)
{
    float phase = atan2f(b, a);
    if (phase < 0.0f) {
        phase = (float)((double)phase + TAU);
    }
    if (isnan(phase)) {
        phase = 0.0f;
    }
    float filtered = sqrtf(a * a + b * b) * params.ab_multiplier;
    return make_float3(phase, filtered, amplitude);
}

// CpuDepthProcessor::process_pixel_stage2: phase unwrapping across the 3
// frequencies, then phase to depth. Returns IR, depth and IR sum.
//
// Every literal is a float, as in the Rust, except where the Rust works in f64.
static __device__ float3 process_pixel_stage2(unsigned i, const Measurements& m,
                                              const float* __restrict__ x_table,
                                              const float* __restrict__ z_table)
{
    float3 m0 = transform_measurements(m.v[0], m.v[1], m.v[2]);
    float3 m1 = transform_measurements(m.v[3], m.v[4], m.v[5]);
    float3 m2 = transform_measurements(m.v[6], m.v[7], m.v[8]);

    float ir_sum = m0.y + m1.y + m2.y;

    float ir_min = fminf(fminf(m0.y, m1.y), m2.y);
    float phase;
    if (ir_min < params.individual_ab_threshold || ir_sum < params.ab_threshold) {
        phase = 0.0f;
    } else {
        // the C++ does these in double, through M_PI
        float t0 = (float)((double)m0.x / TAU * 3.0);
        float t1 = (float)((double)m1.x / TAU * 15.0);
        float t2 = (float)((double)m2.x / TAU * 2.0);

        float t5 = floorf((t1 - t0) * 0.333333f + 0.5f) * 3.0f + t0;
        float t3 = -t2 + t5;
        float t4 = t3 * 2.0f;

        bool c1 = t4 >= -t4; // true if t4 positive

        float f1 = c1 ? 2.0f : -2.0f;
        float f2 = c1 ? 0.5f : -0.5f;
        t3 *= f2;
        t3 = (t3 - floorf(t3)) * f1;

        bool c2 = 0.5f < fabsf(t3) && fabsf(t3) < 1.5f;

        float t6 = c2 ? t5 + 15.0f : t5;
        float t7 = c2 ? t1 + 15.0f : t1;

        float t8 = (floorf((-t2 + t6) * 0.5f + 0.5f) * 2.0f + t2) * 0.5f;

        t6 *= 0.333333f; // = / 3
        t7 *= 0.066667f; // = / 15

        // transformed phase measurements (they are transformed and divided
        // by the values the original values were multiplied with)
        float t9 = t8 + t6 + t7;
        float t10 = t9 * 0.333333f; // some avg

        t6 = (float)((double)t6 * TAU);
        t7 = (float)((double)t7 * TAU);
        t8 = (float)((double)t8 * TAU);

        // some cross product
        float t8_new = t7 * 0.826977f - t8 * 0.110264f;
        float t6_new = t8 * 0.551318f - t6 * 0.826977f;
        float t7_new = t6 * 0.110264f - t7 * 0.551318f;

        float norm = t8_new * t8_new + t6_new * t6_new + t7_new * t7_new;
        float mask = t9 >= 0.0f ? 1.0f : 0.0f;
        t10 *= mask;

        bool slope_positive = 0.0f < params.ab_confidence_slope;

        float ir_max = fmaxf(fmaxf(m0.y, m1.y), m2.y);
        float ir_x = slope_positive ? ir_min : ir_max;

        ir_x = logf(ir_x);
        ir_x = (ir_x * params.ab_confidence_slope * LOG10_2 + params.ab_confidence_offset)
               * LOG2_10;
        ir_x = expf(ir_x);
        ir_x = fminf(fmaxf(ir_x, params.min_dealias_confidence), params.max_dealias_confidence);
        ir_x *= ir_x;

        float mask2 = ir_x >= norm ? 1.0f : 0.0f;

        phase = t10 * mask2;
    }

    // this seems to be the phase to depth mapping :)
    float z_multiplier = z_table[i];
    float x_multiplier = x_table[i];

    if (0.0f < phase) {
        phase += params.phase_offset;
    }

    float depth_linear = z_multiplier * phase;
    float max_depth = phase * params.unambiguous_dist * 2.0f;

    bool cond1 = 0.0f < depth_linear && 0.0f < max_depth;

    x_multiplier =
        (float)(((double)x_multiplier * 90.0) / ((double)(max_depth * max_depth) * 8192.0));

    float depth_fit = fmaxf(depth_linear / (-depth_linear * x_multiplier + 1.0f), 0.0f);
    float depth = cond1 ? depth_fit : depth_linear;

    // ir avg
    float ir = fminf((m0.z + m1.z + m2.z) * 0.3333333f * params.ab_output_multiplier, 65535.0f);

    return make_float3(ir, depth, ir_sum);
}

// CpuDepthProcessor::filter_pixel_stage2: edge-aware filter, zeroes depth
// that's out of range or on an edge. depth_ir_sum is per pixel: raw depth,
// depth if it passed the max edge test, IR sum.
static __device__ float filter_pixel_stage2(unsigned x, unsigned y,
                                            const float3* __restrict__ depth_ir_sum,
                                            bool max_edge_test_ok)
{
    float3 center = depth_ir_sum[y * WIDTH + x];
    float raw_depth = center.x;
    float ir_sum = center.z;

    if (raw_depth < params.min_depth || raw_depth > params.max_depth) {
        return 0.0f;
    }
    if (x < 1 || y < 1 || x > 510 || y > 422) {
        return raw_depth;
    }

    float ir_sum_acc = ir_sum;
    float squared_ir_sum_acc = ir_sum * ir_sum;
    float min_depth = raw_depth;
    float max_depth = raw_depth;

#pragma unroll
    for (int yi = -1; yi <= 1; ++yi) {
#pragma unroll
        for (int xi = -1; xi <= 1; ++xi) {
            if (yi == 0 && xi == 0) {
                continue;
            }
            unsigned neighbor = (unsigned)((int)y + yi) * WIDTH + (unsigned)((int)x + xi);
            float3 other = depth_ir_sum[neighbor];

            ir_sum_acc += other.z;
            squared_ir_sum_acc += other.z * other.z;

            if (0.0f < other.y) {
                min_depth = fminf(min_depth, other.y);
                max_depth = fmaxf(max_depth, other.y);
            }
        }
    }

    float tmp0 = sqrtf(squared_ir_sum_acc * 9.0f - ir_sum_acc * ir_sum_acc) / 9.0f;
    float edge_avg = fmaxf(ir_sum_acc / 9.0f, params.edge_ab_avg_min_value);
    tmp0 /= edge_avg;

    float abs_min_diff = fabsf(raw_depth - min_depth);
    float abs_max_diff = fabsf(raw_depth - max_depth);

    float avg_diff = (abs_min_diff + abs_max_diff) * 0.5f;
    float max_abs_diff = fmaxf(abs_min_diff, abs_max_diff);

    bool cond0 = 0.0f < raw_depth
                 && tmp0 >= params.edge_ab_std_dev_threshold
                 && params.edge_close_delta_threshold < abs_min_diff
                 && params.edge_far_delta_threshold < abs_max_diff
                 && params.edge_max_delta_threshold < max_abs_diff
                 && params.edge_avg_delta_threshold < avg_diff;

    // The C++ also counts edges against max_edge_count, but its count is
    // always 0, so only the bilateral max edge test is left.
    return cond0 || !max_edge_test_ok ? 0.0f : raw_depth;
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

// The bilateral filter step of CpuDepthProcessor::process: filters m[i] into
// m_filtered[i], and sets max_edge_test[i] to false if pixel i looked like an
// edge.
__global__ void filter_stage1(const Measurements* __restrict__ m,
                              Measurements* __restrict__ m_filtered,
                              bool* __restrict__ max_edge_test)
{
    unsigned i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= WIDTH * HEIGHT) {
        return;
    }
    unsigned x = i % WIDTH;
    unsigned y = i / WIDTH;

    Measurements out;
    max_edge_test[i] = filter_pixel_stage1(x, y, m, out);
    m_filtered[i] = out;
}

// CpuDepthProcessor::process_pixel_stage2 with the edge filter off: IR and
// depth for pixel i, written with row 0 at the top.
__global__ void stage2(const Measurements* __restrict__ m,
                       const float* __restrict__ x_table,
                       const float* __restrict__ z_table,
                       float* __restrict__ ir_out,
                       float* __restrict__ depth_out)
{
    unsigned i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= WIDTH * HEIGHT) {
        return;
    }
    unsigned x = i % WIDTH;
    unsigned y = i / WIDTH;

    float3 out = process_pixel_stage2(i, m[i], x_table, z_table);

    // the measurements are bottom row first, the output top row first
    unsigned flipped = (HEIGHT - 1 - y) * WIDTH + x;
    ir_out[flipped] = out.x;
    depth_out[flipped] = out.y;
}

// CpuDepthProcessor::process_pixel_stage2 with the edge filter on: IR for
// pixel i, written with row 0 at the top, and what filter_stage2 needs in
// depth_ir_sum[i].
__global__ void stage2_for_edge_filter(const Measurements* __restrict__ m,
                                       const float* __restrict__ x_table,
                                       const float* __restrict__ z_table,
                                       const bool* __restrict__ max_edge_test,
                                       float* __restrict__ ir_out,
                                       float3* __restrict__ depth_ir_sum)
{
    unsigned i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= WIDTH * HEIGHT) {
        return;
    }
    unsigned x = i % WIDTH;
    unsigned y = i / WIDTH;

    float3 out = process_pixel_stage2(i, m[i], x_table, z_table);
    float ir = out.x;
    float raw_depth = out.y;
    float ir_sum = out.z;

    ir_out[(HEIGHT - 1 - y) * WIDTH + x] = ir;
    float edge_depth = max_edge_test[i] ? raw_depth : 0.0f;
    depth_ir_sum[i] = make_float3(raw_depth, edge_depth, ir_sum);
}

// The edge filter step of CpuDepthProcessor::process: depth for pixel i,
// written with row 0 at the top.
__global__ void filter_stage2(const float3* __restrict__ depth_ir_sum,
                              const bool* __restrict__ max_edge_test,
                              float* __restrict__ depth_out)
{
    unsigned i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= WIDTH * HEIGHT) {
        return;
    }
    unsigned x = i % WIDTH;
    unsigned y = i / WIDTH;

    depth_out[(HEIGHT - 1 - y) * WIDTH + x] =
        filter_pixel_stage2(x, y, depth_ir_sum, max_edge_test[i]);
}

}
