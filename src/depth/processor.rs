//! Turns a depth packet's raw measurements into IR and depth images on the
//! CPU.
//!
//! This is the same thing as CpuDepthPacketProcessor in libfreenect2
//! (cpu_depth_packet_processor.cpp), with its default configuration: depth
//! from 0.5 m to 4.5 m, bilateral and edge-aware filters on.
use std::f32::consts::{LOG2_10, LOG2_E, LOG10_2};
use std::f64::consts::TAU;

use crate::depth::parser::SUBPACKET_SIZE;
use crate::depth::{DepthTables, HEIGHT, WIDTH};

/// Tuning constants, from DepthPacketProcessor::Parameters
/// (depth_packet_processor.cpp). The KDE ones are left out.
///
/// `repr(C)` because the CUDA processor uploads it as is: `DepthParams` in
/// kernels/depth.cu mirrors it field for field.
#[repr(C)]
pub(super) struct Parameters {
    ab_multiplier: f32,
    ab_multiplier_per_frq: [f32; 3],
    ab_output_multiplier: f32,

    joint_bilateral_ab_threshold: f32,
    joint_bilateral_max_edge: f32,
    joint_bilateral_exp: f32,
    gaussian_kernel: [f32; 9],

    phase_offset: f32,
    unambiguous_dist: f32,
    individual_ab_threshold: f32,
    ab_threshold: f32,
    ab_confidence_slope: f32,
    ab_confidence_offset: f32,
    min_dealias_confidence: f32,
    max_dealias_confidence: f32,

    edge_ab_avg_min_value: f32,
    edge_ab_std_dev_threshold: f32,
    edge_close_delta_threshold: f32,
    edge_far_delta_threshold: f32,
    edge_max_delta_threshold: f32,
    edge_avg_delta_threshold: f32,

    /// mm
    min_depth: f32,
    /// mm
    max_depth: f32,
}

impl Default for Parameters {
    fn default() -> Self {
        Self {
            ab_multiplier: 0.6666667,
            ab_multiplier_per_frq: [1.322581, 1.0, 1.612903],
            ab_output_multiplier: 16.0,

            joint_bilateral_ab_threshold: 3.0,
            joint_bilateral_max_edge: 2.5,
            joint_bilateral_exp: 5.0,
            gaussian_kernel: [
                0.1069973, 0.1131098, 0.1069973, 0.1131098, 0.1195716, 0.1131098, 0.1069973,
                0.1131098, 0.1069973,
            ],

            phase_offset: 0.0,
            unambiguous_dist: 2083.333,
            individual_ab_threshold: 3.0,
            ab_threshold: 10.0,
            ab_confidence_slope: -0.5330578,
            ab_confidence_offset: 0.7694894,
            min_dealias_confidence: 0.3490659,
            max_dealias_confidence: 0.6108653,

            edge_ab_avg_min_value: 50.0,
            edge_ab_std_dev_threshold: 0.05,
            edge_close_delta_threshold: 50.0,
            edge_far_delta_threshold: 30.0,
            edge_max_delta_threshold: 100.0,
            edge_avg_delta_threshold: 0.0,

            min_depth: 500.0,
            max_depth: 4500.0,
        }
    }
}

/// Processes depth packets into IR and depth images, 512x424 `f32`s each.
///
/// Holds the lookup tables and the scratch images it reuses between
/// packets.
pub(crate) struct CpuDepthProcessor {
    tables: DepthTables,
    params: Parameters,
    enable_bilateral_filter: bool,
    enable_edge_filter: bool,
    /// Per pixel, for each of the 3 frequencies: IR a, IR b, amplitude.
    m: Vec<[f32; 9]>,
    m_filtered: Vec<[f32; 9]>,
    max_edge_test: Vec<bool>,
    /// Per pixel: raw depth, depth if it passed the max edge test, IR sum.
    depth_ir_sum: Vec<[f32; 3]>,
}

impl CpuDepthProcessor {
    /// What this processor runs on, for
    /// [`Kinect::depth_processor`](crate::Kinect::depth_processor).
    #[cfg_attr(all(feature = "cuda", target_os = "linux"), allow(dead_code))]
    pub(crate) const NAME: &str = "CPU";

    pub(crate) fn new(tables: DepthTables) -> Self {
        Self {
            tables,
            params: Parameters::default(),
            enable_bilateral_filter: true,
            enable_edge_filter: true,
            m: vec![[0.0; 9]; WIDTH * HEIGHT],
            m_filtered: vec![[0.0; 9]; WIDTH * HEIGHT],
            max_edge_test: vec![true; WIDTH * HEIGHT],
            depth_ir_sum: vec![[0.0; 3]; WIDTH * HEIGHT],
        }
    }

    /// With the filters on or off, for comparing against the CUDA processor.
    #[cfg(all(test, feature = "cuda", target_os = "linux"))]
    pub(super) fn with_filters(tables: DepthTables, bilateral: bool, edge: bool) -> Self {
        Self {
            enable_bilateral_filter: bilateral,
            enable_edge_filter: edge,
            ..Self::new(tables)
        }
    }

    /// `data` is a depth packet's 10 subpackets. Writes IR amplitude and
    /// depth (mm, 0 where invalid), with row 0 at the top.
    pub(crate) fn process(&mut self, data: &[u8], ir_out: &mut [f32], depth_out: &mut [f32]) {
        for y in 0..HEIGHT {
            for x in 0..WIDTH {
                self.m[y * WIDTH + x] = self.process_pixel_stage1(x, y, data);
            }
        }

        let m = if self.enable_bilateral_filter {
            for y in 0..HEIGHT {
                for x in 0..WIDTH {
                    let i = y * WIDTH + x;
                    (self.m_filtered[i], self.max_edge_test[i]) =
                        self.filter_pixel_stage1(x, y, &self.m);
                }
            }
            &self.m_filtered
        } else {
            &self.m
        };

        // the measurements are bottom row first, the output top row first
        let flipped = |x: usize, y: usize| (HEIGHT - 1 - y) * WIDTH + x;

        if self.enable_edge_filter {
            for y in 0..HEIGHT {
                for x in 0..WIDTH {
                    let i = y * WIDTH + x;
                    let (ir, raw_depth, ir_sum) = self.process_pixel_stage2(x, y, &m[i]);
                    ir_out[flipped(x, y)] = ir;
                    let edge_depth = if self.max_edge_test[i] {
                        raw_depth
                    } else {
                        0.0
                    };
                    self.depth_ir_sum[i] = [raw_depth, edge_depth, ir_sum];
                }
            }
            for y in 0..HEIGHT {
                for x in 0..WIDTH {
                    let max_edge_test_ok = self.max_edge_test[y * WIDTH + x];
                    depth_out[flipped(x, y)] = self.filter_pixel_stage2(x, y, max_edge_test_ok);
                }
            }
        } else {
            for y in 0..HEIGHT {
                for x in 0..WIDTH {
                    let (ir, depth, _) = self.process_pixel_stage2(x, y, &m[y * WIDTH + x]);
                    ir_out[flipped(x, y)] = ir;
                    depth_out[flipped(x, y)] = depth;
                }
            }
        }
    }

    /// Unpacks the 11-bit measurement of subpacket `sub` at (x, y) and
    /// decodes it to 16 bits.
    fn decode_pixel_measurement(&self, data: &[u8], sub: usize, x: usize, y: usize) -> i32 {
        let lut = &self.tables.lut11to16;
        if !(1..=510).contains(&x) || y > 423 {
            return i32::from(lut[0]);
        }

        let mut r1zi = (x >> 2) + ((x & 0x3) << 7); // range 1..510
        r1zi *= 11; // range 11..5610

        let row = if y < 212 { y + 212 } else { 423 - y };
        let row_start = sub * SUBPACKET_SIZE + 2 * 352 * row;
        let word = |i: usize| {
            let at = row_start + 2 * i;
            i32::from(u16::from_le_bytes([data[at], data[at + 1]]))
        };

        let r1yi = r1zi >> 4; // range 0..350
        let r1zi = r1zi & 15;

        let i1 = word(r1yi) >> r1zi;
        let i2 = word(r1yi + 1) << (16 - r1zi);

        i32::from(lut[((i1 | i2) & 2047) as usize])
    }

    pub(super) fn process_pixel_stage1(&self, x: usize, y: usize, data: &[u8]) -> [f32; 9] {
        let raw = |sub: usize| self.decode_pixel_measurement(data, sub, x, y);

        let mut m = [0.0; 9];
        for frequency in 0..3 {
            let first = 3 * frequency;
            let measurements = [raw(first), raw(first + 1), raw(first + 2)];
            let out = self.process_measurement_triple(frequency, x, y, measurements);
            m[first..first + 3].copy_from_slice(&out);
        }
        m
    }

    /// Returns IR a, IR b and amplitude for one frequency.
    fn process_measurement_triple(
        &self,
        frequency: usize,
        x: usize,
        y: usize,
        m: [i32; 3],
    ) -> [f32; 3] {
        let offset = y * WIDTH + x;
        let z_multiplier = self.tables.z_table[offset];
        if z_multiplier <= 0.0 {
            // invalid pixel
            return [0.0, 0.0, 0.0];
        }
        if m.contains(&32767) {
            // saturated pixel
            return [0.0, 0.0, 65535.0];
        }

        let trig = &self.tables.trig_tables[frequency][offset];
        let [m0, m1, m2] = m.map(|v| v as f32);

        // formula given in Patent US 8,587,771 B2
        let mut ir_image_a = trig[0] * m0 + trig[1] * m1 + trig[2] * m2;
        let mut ir_image_b = trig[3] * m0 + trig[4] * m1 + trig[5] * m2;

        ir_image_a *= self.params.ab_multiplier_per_frq[frequency];
        ir_image_b *= self.params.ab_multiplier_per_frq[frequency];

        let ir_amplitude =
            (ir_image_a * ir_image_a + ir_image_b * ir_image_b).sqrt() * self.params.ab_multiplier;

        [ir_image_a, ir_image_b, ir_amplitude]
    }

    /// Joint bilateral filter over the 3x3 neighborhood. The bool is false
    /// if the neighborhood looked like an edge.
    fn filter_pixel_stage1(&self, x: usize, y: usize, m: &[[f32; 9]]) -> ([f32; 9], bool) {
        let params = &self.params;
        let center = &m[y * WIDTH + x];
        let mut bilateral_max_edge_test = true;

        if x < 1 || y < 1 || x > 510 || y > 422 {
            return (*center, bilateral_max_edge_test);
        }

        let mut out = [0.0; 9];
        for offset in [0, 3, 6] {
            let m_ptr = &center[offset..offset + 3];
            let norm2 = m_ptr[0] * m_ptr[0] + m_ptr[1] * m_ptr[1];
            let inv_norm = nan_to_inf(1.0 / norm2.sqrt());
            let m_normalized = [m_ptr[0] * inv_norm, m_ptr[1] * inv_norm];

            let mut weight_acc = 0.0;
            let mut weighted_m_acc = [0.0, 0.0];

            let mut threshold = (params.joint_bilateral_ab_threshold
                * params.joint_bilateral_ab_threshold)
                / (params.ab_multiplier * params.ab_multiplier);
            let mut joint_bilateral_exp = params.joint_bilateral_exp;

            if norm2 < threshold {
                threshold = 0.0;
                joint_bilateral_exp = 0.0;
            }

            let mut dist_acc = 0.0;

            let mut j = 0;
            for yi in -1..=1_isize {
                for xi in -1..=1_isize {
                    let kernel = params.gaussian_kernel[j];
                    j += 1;

                    if yi == 0 && xi == 0 {
                        weight_acc += kernel;
                        weighted_m_acc[0] += kernel * m_ptr[0];
                        weighted_m_acc[1] += kernel * m_ptr[1];
                        continue;
                    }

                    let neighbor = (y as isize + yi) as usize * WIDTH + (x as isize + xi) as usize;
                    let other = &m[neighbor][offset..offset + 3];
                    let other_norm2 = other[0] * other[0] + other[1] * other[1];
                    let other_inv_norm = nan_to_inf(1.0 / other_norm2.sqrt());
                    let other_normalized = [other[0] * other_inv_norm, other[1] * other_inv_norm];

                    let mut dist = -(other_normalized[0] * m_normalized[0]
                        + other_normalized[1] * m_normalized[1]);
                    dist += 1.0;
                    dist *= 0.5;

                    let mut weight = 0.0;
                    if other_norm2 >= threshold {
                        weight = kernel * (-LOG2_E * joint_bilateral_exp * dist).exp();
                        dist_acc += dist;
                    }

                    weighted_m_acc[0] += weight * other[0];
                    weighted_m_acc[1] += weight * other[1];
                    weight_acc += weight;
                }
            }

            bilateral_max_edge_test =
                bilateral_max_edge_test && dist_acc < params.joint_bilateral_max_edge;

            out[offset] = if 0.0 < weight_acc {
                weighted_m_acc[0] / weight_acc
            } else {
                0.0
            };
            out[offset + 1] = if 0.0 < weight_acc {
                weighted_m_acc[1] / weight_acc
            } else {
                0.0
            };
            out[offset + 2] = m_ptr[2];
        }

        (out, bilateral_max_edge_test)
    }

    /// Phase unwrapping across the 3 frequencies, then phase to depth.
    /// Returns IR, depth and IR sum.
    fn process_pixel_stage2(&self, x: usize, y: usize, m: &[f32; 9]) -> (f32, f32, f32) {
        let params = &self.params;
        let m0 = self.transform_measurements([m[0], m[1], m[2]]);
        let m1 = self.transform_measurements([m[3], m[4], m[5]]);
        let m2 = self.transform_measurements([m[6], m[7], m[8]]);

        let ir_sum = m0[1] + m1[1] + m2[1];

        let ir_min = m0[1].min(m1[1]).min(m2[1]);
        let mut phase = if ir_min < params.individual_ab_threshold || ir_sum < params.ab_threshold {
            0.0
        } else {
            // the C++ does these in double, through M_PI
            let t0 = (f64::from(m0[0]) / TAU * 3.0) as f32;
            let t1 = (f64::from(m1[0]) / TAU * 15.0) as f32;
            let t2 = (f64::from(m2[0]) / TAU * 2.0) as f32;

            let t5 = ((t1 - t0) * 0.333333 + 0.5).floor() * 3.0 + t0;
            let mut t3 = -t2 + t5;
            let t4 = t3 * 2.0;

            let c1 = t4 >= -t4; // true if t4 positive

            let f1 = if c1 { 2.0 } else { -2.0 };
            let f2 = if c1 { 0.5 } else { -0.5 };
            t3 *= f2;
            t3 = (t3 - t3.floor()) * f1;

            let c2 = 0.5 < t3.abs() && t3.abs() < 1.5;

            let mut t6 = if c2 { t5 + 15.0 } else { t5 };
            let mut t7 = if c2 { t1 + 15.0 } else { t1 };

            let mut t8 = (((-t2 + t6) * 0.5 + 0.5).floor() * 2.0 + t2) * 0.5;

            t6 *= 0.333333; // = / 3
            t7 *= 0.066667; // = / 15

            // transformed phase measurements (they are transformed and divided
            // by the values the original values were multiplied with)
            let t9 = t8 + t6 + t7;
            let mut t10 = t9 * 0.333333; // some avg

            t6 = (f64::from(t6) * TAU) as f32;
            t7 = (f64::from(t7) * TAU) as f32;
            t8 = (f64::from(t8) * TAU) as f32;

            // some cross product
            let t8_new = t7 * 0.826977 - t8 * 0.110264;
            let t6_new = t8 * 0.551318 - t6 * 0.826977;
            let t7_new = t6 * 0.110264 - t7 * 0.551318;

            let norm = t8_new * t8_new + t6_new * t6_new + t7_new * t7_new;
            let mask = if t9 >= 0.0 { 1.0 } else { 0.0 };
            t10 *= mask;

            let slope_positive = 0.0 < params.ab_confidence_slope;

            let ir_max = m0[1].max(m1[1]).max(m2[1]);
            let mut ir_x = if slope_positive { ir_min } else { ir_max };

            ir_x = ir_x.ln();
            ir_x = (ir_x * params.ab_confidence_slope * LOG10_2 + params.ab_confidence_offset)
                * LOG2_10;
            ir_x = ir_x.exp();
            ir_x = ir_x
                .max(params.min_dealias_confidence)
                .min(params.max_dealias_confidence);
            ir_x *= ir_x;

            let mask2 = if ir_x >= norm { 1.0 } else { 0.0 };

            // the C++ also computes t10 masked by max_dealias_confidence, but
            // never uses it
            t10 * mask2
        };

        // this seems to be the phase to depth mapping :)
        let i = y * WIDTH + x;
        let z_multiplier = self.tables.z_table[i];
        let mut x_multiplier = self.tables.x_table[i];

        if 0.0 < phase {
            phase += params.phase_offset;
        }

        let depth_linear = z_multiplier * phase;
        let max_depth = phase * params.unambiguous_dist * 2.0;

        let cond1 = 0.0 < depth_linear && 0.0 < max_depth;

        x_multiplier =
            ((f64::from(x_multiplier) * 90.0) / (f64::from(max_depth * max_depth) * 8192.0)) as f32;

        let depth_fit = (depth_linear / (-depth_linear * x_multiplier + 1.0)).max(0.0);
        let depth = if cond1 { depth_fit } else { depth_linear };

        // ir avg
        let ir = ((m0[2] + m1[2] + m2[2]) * 0.3333333 * params.ab_output_multiplier).min(65535.0);

        (ir, depth, ir_sum)
    }

    /// (a, b, amplitude) to (phase, filtered amplitude, amplitude).
    fn transform_measurements(&self, m: [f32; 3]) -> [f32; 3] {
        let mut phase = m[1].atan2(m[0]);
        if phase < 0.0 {
            phase = (f64::from(phase) + TAU) as f32;
        }
        if phase.is_nan() {
            phase = 0.0;
        }
        let amplitude = (m[0] * m[0] + m[1] * m[1]).sqrt() * self.params.ab_multiplier;
        [phase, amplitude, m[2]]
    }

    /// Edge-aware filter: zeroes depth that's out of range or on an edge.
    fn filter_pixel_stage2(&self, x: usize, y: usize, max_edge_test_ok: bool) -> f32 {
        let params = &self.params;
        let [raw_depth, _, ir_sum] = self.depth_ir_sum[y * WIDTH + x];

        if raw_depth < params.min_depth || raw_depth > params.max_depth {
            return 0.0;
        }
        if x < 1 || y < 1 || x > 510 || y > 422 {
            return raw_depth;
        }

        let mut ir_sum_acc = ir_sum;
        let mut squared_ir_sum_acc = ir_sum * ir_sum;
        let mut min_depth = raw_depth;
        let mut max_depth = raw_depth;

        for yi in -1..=1_isize {
            for xi in -1..=1_isize {
                if yi == 0 && xi == 0 {
                    continue;
                }
                let neighbor = (y as isize + yi) as usize * WIDTH + (x as isize + xi) as usize;
                let other = &self.depth_ir_sum[neighbor];

                ir_sum_acc += other[2];
                squared_ir_sum_acc += other[2] * other[2];

                if 0.0 < other[1] {
                    min_depth = min_depth.min(other[1]);
                    max_depth = max_depth.max(other[1]);
                }
            }
        }

        let mut tmp0 = (squared_ir_sum_acc * 9.0 - ir_sum_acc * ir_sum_acc).sqrt() / 9.0;
        let edge_avg = (ir_sum_acc / 9.0).max(params.edge_ab_avg_min_value);
        tmp0 /= edge_avg;

        let abs_min_diff = (raw_depth - min_depth).abs();
        let abs_max_diff = (raw_depth - max_depth).abs();

        let avg_diff = (abs_min_diff + abs_max_diff) * 0.5;
        let max_abs_diff = abs_min_diff.max(abs_max_diff);

        let cond0 = 0.0 < raw_depth
            && tmp0 >= params.edge_ab_std_dev_threshold
            && params.edge_close_delta_threshold < abs_min_diff
            && params.edge_far_delta_threshold < abs_max_diff
            && params.edge_max_delta_threshold < max_abs_diff
            && params.edge_avg_delta_threshold < avg_diff;

        // The C++ also counts edges against max_edge_count, but its count is
        // always 0, so only the bilateral max edge test is left.
        if cond0 || !max_edge_test_ok {
            0.0
        } else {
            raw_depth
        }
    }
}

/// The C++ uses `x == x` to catch NaN from 1/sqrt and replaces it with
/// infinity.
fn nan_to_inf(v: f32) -> f32 {
    if v.is_nan() { f32::INFINITY } else { v }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::IrCameraParams;
    use crate::depth::P0Tables;
    use crate::depth::parser::PACKET_SIZE;

    fn processor() -> CpuDepthProcessor {
        let params = IrCameraParams {
            fx: 365.0,
            fy: 365.0,
            cx: 256.0,
            cy: 212.0,
            k1: 0.09,
            k2: -0.27,
            k3: 0.09,
            p1: 0.0,
            p2: 0.0,
        };
        let p0 = P0Tables::from_response(&vec![0; P0Tables::RESPONSE_SIZE]).unwrap();
        CpuDepthProcessor::new(DepthTables::new(&params, &p0))
    }

    #[test]
    fn decodes_11_bit_measurement() {
        let processor = processor();
        let mut data = vec![0; PACKET_SIZE];
        // x = 1 starts at bit 0 of word 88; y = 212 is stored in row 211
        let at = 2 * (352 * 211 + 88);
        data[at..at + 2].copy_from_slice(&5_u16.to_le_bytes());

        assert_eq!(processor.decode_pixel_measurement(&data, 0, 1, 212), 5);
        assert_eq!(processor.decode_pixel_measurement(&data, 1, 1, 212), 0);
        // the border columns aren't measured
        assert_eq!(processor.decode_pixel_measurement(&data, 0, 0, 212), 0);
    }

    #[test]
    fn empty_packet_gives_zero_depth() {
        let mut processor = processor();
        let data = vec![0; PACKET_SIZE];
        let mut ir = vec![1.0; WIDTH * HEIGHT];
        let mut depth = vec![1.0; WIDTH * HEIGHT];

        processor.process(&data, &mut ir, &mut depth);

        assert!(ir.iter().all(|&v| v == 0.0));
        assert!(depth.iter().all(|&v| v == 0.0));
    }
}
