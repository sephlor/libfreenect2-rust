//! Per-pixel tables the depth processor needs, built once per stream from
//! data the device sends at open.
//!
//! The C++ builds these in IrCameraTables (libfreenect2.cpp:103-205) and
//! CpuDepthPacketProcessor::loadP0TablesFromCommandResponse / fillTrigTable
//! (cpu_depth_packet_processor.cpp).
use std::f64::consts::PI;
use std::fmt;

use log::error;

use crate::IrCameraParams;
use crate::depth::{HEIGHT, WIDTH};

const TABLE_SIZE: usize = WIDTH * HEIGHT;
const LUT_SIZE: usize = 2048;

/// Phase offset of each of the 3 measurements at a frequency.
const PHASE_IN_RAD: [f32; 3] = [0.0, 2.094395, 4.18879];

/// The three "P0" phase offset tables from the device, one per modulation
/// frequency, in the device's row order.
pub(crate) struct P0Tables {
    tables: [Vec<u16>; 3],
}

impl P0Tables {
    // Layout of libfreenect2's P0TablesResponse (response.h:300-324): an
    // 8-word header, then each table between two unknown u16s.
    const HEADER_SIZE: usize = 8 * 4;
    const TABLE_BYTES: usize = TABLE_SIZE * 2;
    const STRIDE: usize = 2 + Self::TABLE_BYTES + 2;
    pub(crate) const RESPONSE_SIZE: usize = Self::HEADER_SIZE + 3 * Self::STRIDE; // 1302572

    pub(crate) fn from_response(bytes: &[u8]) -> Option<Self> {
        if bytes.len() < Self::RESPONSE_SIZE {
            return None;
        }
        let table = |i: usize| {
            let start = Self::HEADER_SIZE + i * Self::STRIDE + 2;
            bytes[start..start + Self::TABLE_BYTES]
                .as_chunks::<2>()
                .0
                .iter()
                .map(|&b| u16::from_le_bytes(b))
                .collect()
        };
        Some(Self {
            tables: [table(0), table(1), table(2)],
        })
    }
}

impl fmt::Debug for P0Tables {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("P0Tables")
            .field("table_len", &self.tables[0].len())
            .finish()
    }
}

/// Everything the processor looks up per pixel.
pub(crate) struct DepthTables {
    /// Scales the depth fit, from the undistorted x coordinate.
    pub(crate) x_table: Vec<f32>,
    /// Phase to depth, from the undistorted ray length. 0 marks an invalid
    /// pixel.
    pub(crate) z_table: Vec<f32>,
    /// Decodes an 11-bit measurement to a signed 16-bit value.
    pub(crate) lut11to16: [i16; LUT_SIZE],
    /// Per frequency, per pixel: cos of the 3 phases, then sin of their
    /// negatives.
    pub(crate) trig_tables: [Vec<[f32; 6]>; 3],
}

impl DepthTables {
    pub(crate) fn new(params: &IrCameraParams, p0: &P0Tables) -> Self {
        let (x_table, z_table) = xz_tables(params);
        Self {
            x_table,
            z_table,
            lut11to16: lut11to16(),
            trig_tables: p0.tables.each_ref().map(|t| trig_table(&flip_rows(t))),
        }
    }
}

fn xz_tables(params: &IrCameraParams) -> (Vec<f32>, Vec<f32>) {
    const SCALING_FACTOR: f64 = 8192.0;
    const UNAMBIGUOUS_DIST: f64 = 6250.0 / 3.0;

    let mut x_table = vec![0.0; TABLE_SIZE];
    let mut z_table = vec![0.0; TABLE_SIZE];
    let mut divergence = 0;
    for i in 0..TABLE_SIZE {
        let xi = (i % WIDTH) as f64;
        let yi = (i / WIDTH) as f64;
        let xd = (xi + 0.5 - f64::from(params.cx)) / f64::from(params.fx);
        let yd = (yi + 0.5 - f64::from(params.cy)) / f64::from(params.fy);
        let (xu, yu, converged) = undistort(params, xd, yd);
        if !converged {
            divergence += 1;
        }
        x_table[i] = (SCALING_FACTOR * xu) as f32;
        z_table[i] = (UNAMBIGUOUS_DIST / (xu * xu + yu * yu + 1.0).sqrt()) as f32;
    }
    if divergence > 0 {
        error!("{divergence} pixels in x/z table have incorrect undistortion");
    }
    (x_table, z_table)
}

/// x, y: undistorted, normalized coordinates. Returns distorted ones.
fn distort(params: &IrCameraParams, x: f64, y: f64) -> (f64, f64) {
    let (k1, k2, k3) = (
        f64::from(params.k1),
        f64::from(params.k2),
        f64::from(params.k3),
    );
    let (p1, p2) = (f64::from(params.p1), f64::from(params.p2));

    let x2 = x * x;
    let y2 = y * y;
    let r2 = x2 + y2;
    let xy = x * y;
    let kr = ((k3 * r2 + k2) * r2 + k1) * r2 + 1.0;
    (
        x * kr + p2 * (r2 + 2.0 * x2) + 2.0 * p1 * xy,
        y * kr + p1 * (r2 + 2.0 * y2) + 2.0 * p2 * xy,
    )
}

/// The inverse of [`distort`] with Newton's method. The bool is false if it
/// didn't converge.
fn undistort(params: &IrCameraParams, x0: f64, y0: f64) -> (f64, f64, bool) {
    const MAX_ITERATIONS: usize = 100;
    let (k1, k2, k3) = (
        f64::from(params.k1),
        f64::from(params.k2),
        f64::from(params.k3),
    );
    let (p1, p2) = (f64::from(params.p1), f64::from(params.p2));
    let eps = f64::EPSILON * 16.0;

    let (mut x, mut y) = (x0, y0);
    let (mut last_x, mut last_y) = (x, y);
    for _ in 0..MAX_ITERATIONS {
        let x2 = x * x;
        let y2 = y * y;
        let x2y2 = x2 + y2;
        let x2y22 = x2y2 * x2y2;
        let x2y23 = x2y2 * x2y22;

        // Jacobian matrix
        let ja = k3 * x2y23
            + (k2 + 6.0 * k3 * x2) * x2y22
            + (k1 + 4.0 * k2 * x2) * x2y2
            + 2.0 * k1 * x2
            + 6.0 * p2 * x
            + 2.0 * p1 * y
            + 1.0;
        let jb = 6.0 * k3 * x * y * x2y22
            + 4.0 * k2 * x * y * x2y2
            + 2.0 * k1 * x * y
            + 2.0 * p1 * x
            + 2.0 * p2 * y;
        let jc = jb;
        let jd = k3 * x2y23
            + (k2 + 6.0 * k3 * y2) * x2y22
            + (k1 + 4.0 * k2 * y2) * x2y2
            + 2.0 * k1 * y2
            + 2.0 * p2 * x
            + 6.0 * p1 * y
            + 1.0;

        // inverse Jacobian
        let jdet = 1.0 / (ja * jd - jb * jc);
        let a = jd * jdet;
        let b = -jb * jdet;
        let c = -jc * jdet;
        let d = ja * jdet;

        let (f, g) = distort(params, x, y);
        let (f, g) = (f - x0, g - y0);

        x -= a * f + b * g;
        y -= c * f + d * g;
        if (x - last_x).abs() <= eps && (y - last_y).abs() <= eps {
            return (x, y, true);
        }
        last_x = x;
        last_y = y;
    }
    (x, y, false)
}

fn lut11to16() -> [i16; LUT_SIZE] {
    let mut lut = [0; LUT_SIZE];
    let mut y: i16 = 0;
    for x in 0..1024 {
        let inc = 1 << (x / 128 - usize::from(x >= 128));
        lut[x] = y;
        lut[1024 + x] = -y;
        y += inc;
    }
    lut[1024] = 32767;
    lut
}

/// The processor works bottom row first, so the P0 tables are flipped
/// (`flip_ptables` in the C++, done by its misnamed `flipHorizontal`).
fn flip_rows(table: &[u16]) -> Vec<u16> {
    table.chunks(WIDTH).rev().flatten().copied().collect()
}

fn trig_table(p0_table: &[u16]) -> Vec<[f32; 6]> {
    p0_table
        .iter()
        .map(|&p0| {
            // in double, like the C++
            let p0 = (-f64::from(p0) * 0.000031 * PI) as f32;
            let [t0, t1, t2] = PHASE_IN_RAD.map(|phase| p0 + phase);
            [
                t0.cos(),
                t1.cos(),
                t2.cos(),
                (-t0).sin(),
                (-t1).sin(),
                (-t2).sin(),
            ]
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn params(k1: f32) -> IrCameraParams {
        IrCameraParams {
            fx: 365.0,
            fy: 365.0,
            cx: 256.0,
            cy: 212.0,
            k1,
            k2: -0.27,
            k3: 0.09,
            p1: 0.0,
            p2: 0.0,
        }
    }

    #[test]
    fn lut_values() {
        let lut = lut11to16();
        for (x, &value) in lut.iter().enumerate().take(130) {
            assert_eq!(value, x as i16);
        }
        assert_eq!(lut[257], 258); // step of 2 from 256
        assert_eq!(lut[1024], 32767);
        assert_eq!(lut[1025], -1);
        assert_eq!(lut[2047], -lut[1023]);
    }

    #[test]
    fn undistort_inverts_distort() {
        let params = params(0.09);
        let (xd, yd) = distort(&params, 0.3, -0.2);
        let (xu, yu, converged) = undistort(&params, xd, yd);
        assert!(converged);
        assert!((xu - 0.3).abs() < 1e-9 && (yu + 0.2).abs() < 1e-9);
    }

    #[test]
    fn xz_tables_without_distortion() {
        let params = IrCameraParams {
            k1: 0.0,
            k2: 0.0,
            k3: 0.0,
            ..params(0.0)
        };
        let (x_table, z_table) = xz_tables(&params);

        // pixel (256, 212) sits half a pixel off the principal point
        let i = 212 * WIDTH + 256;
        let xu: f64 = 0.5 / 365.0;
        assert!((x_table[i] - (8192.0 * xu) as f32).abs() < 1e-3);
        let z = 6250.0 / 3.0 / (2.0 * xu * xu + 1.0).sqrt();
        assert!((z_table[i] - z as f32).abs() < 1e-3);
    }

    #[test]
    fn p0_tables_from_response() {
        let mut bytes = vec![0; P0Tables::RESPONSE_SIZE];
        for t in 0..3 {
            let start = P0Tables::HEADER_SIZE + t * P0Tables::STRIDE + 2;
            // first and last value of each table
            bytes[start..start + 2].copy_from_slice(&(100 + t as u16).to_le_bytes());
            let last = start + P0Tables::TABLE_BYTES - 2;
            bytes[last..last + 2].copy_from_slice(&(200 + t as u16).to_le_bytes());
        }

        let p0 = P0Tables::from_response(&bytes).unwrap();

        for (t, table) in p0.tables.iter().enumerate() {
            assert_eq!(table.len(), TABLE_SIZE);
            assert_eq!(table[0], 100 + t as u16);
            assert_eq!(table[TABLE_SIZE - 1], 200 + t as u16);
        }
        assert!(P0Tables::from_response(&bytes[1..]).is_none());
    }

    #[test]
    fn flip_rows_reverses_rows() {
        let table: Vec<u16> = (0..TABLE_SIZE).map(|i| (i / WIDTH) as u16).collect();
        let flipped = flip_rows(&table);
        assert_eq!(flipped[0], (HEIGHT - 1) as u16);
        assert_eq!(flipped[TABLE_SIZE - 1], 0);
    }

    #[test]
    fn trig_table_at_zero_p0() {
        let [entry] = trig_table(&[0])[..] else {
            panic!("one entry");
        };
        assert_eq!(entry[0], 1.0);
        assert!((entry[1] - PHASE_IN_RAD[1].cos()).abs() < 1e-6);
        assert!((entry[4] + PHASE_IN_RAD[1].sin()).abs() < 1e-6);
    }
}
