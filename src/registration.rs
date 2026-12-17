//! Maps between the depth and color cameras.
//!
//! This is the same thing as Registration in libfreenect2
//! (registration.cpp). The mapping from depth to color is a polynomial in the
//! depth pixel plus a shift that depends on depth, with coefficients from
//! [`ColorCameraParams`]; see
//! <https://github.com/OpenKinect/libfreenect2/issues/41>.
use std::fmt;

use crate::depth::{HEIGHT, WIDTH};
use crate::{ColorCameraParams, DepthFrame, IrCameraParams};

/// Hardcoded in the original SDK, per libfreenect2.
const DEPTH_Q: f32 = 0.01;
const COLOR_Q: f32 = 0.002199;

const DEPTH_SIZE: usize = WIDTH * HEIGHT;

/// Maps depth pixels to color pixels and undistorts depth. Build one with
/// [`new`](Self::new) or [`Kinect::registration`](crate::Kinect::registration).
pub struct Registration {
    ir: IrCameraParams,
    color_fx: f32,
    color_cx: f32,
    color_shift_m: f32,
    /// Per undistorted depth pixel: the raw depth pixel it comes from, or
    /// `None` if that falls outside the image.
    distort_map: Vec<Option<usize>>,
    /// Per depth pixel: color x before the depth-dependent shift, in units
    /// of color fx.
    depth_to_color_map_x: Vec<f32>,
    /// Per depth pixel: color y, which doesn't depend on depth.
    depth_to_color_map_y: Vec<f32>,
}

impl Registration {
    /// Builds the per-pixel tables from the two cameras' parameters.
    pub fn new(ir: &IrCameraParams, color: &ColorCameraParams) -> Self {
        let mut distort_map = Vec::with_capacity(DEPTH_SIZE);
        let mut depth_to_color_map_x = Vec::with_capacity(DEPTH_SIZE);
        let mut depth_to_color_map_y = Vec::with_capacity(DEPTH_SIZE);

        for y in 0..HEIGHT {
            for x in 0..WIDTH {
                // the distorted coordinate of this pixel, rounded, if it's
                // inside the image
                let (mx, my) = distort(ir, x as f32, y as f32);
                let ix = (mx + 0.5) as i32;
                let iy = (my + 0.5) as i32;
                let inside = (0..WIDTH as i32).contains(&ix) && (0..HEIGHT as i32).contains(&iy);
                distort_map.push(inside.then(|| iy as usize * WIDTH + ix as usize));

                let (rx, ry) = depth_to_color(ir, color, x as f32, y as f32);
                depth_to_color_map_x.push(rx);
                depth_to_color_map_y.push(ry);
            }
        }

        Self {
            ir: *ir,
            color_fx: color.fx,
            color_cx: color.cx,
            color_shift_m: color.shift_m,
            distort_map,
            depth_to_color_map_x,
            depth_to_color_map_y,
        }
    }

    /// Where undistorted depth pixel (`x`, `y`) at depth `z` (mm) lands in
    /// the color image, in color pixels.
    pub fn color_pixel(&self, x: usize, y: usize, z: f32) -> (f32, f32) {
        let i = y * WIDTH + x;
        let rx = self.depth_to_color_map_x[i] + self.color_shift_m / z;
        (
            rx * self.color_fx + self.color_cx,
            self.depth_to_color_map_y[i],
        )
    }

    /// The depth image with lens distortion removed, 512x424, in mm. 0 where
    /// there's no value.
    pub fn undistort_depth(&self, depth: &DepthFrame) -> Vec<f32> {
        let depth = depth.depth();
        self.distort_map
            .iter()
            .map(|&index| index.map_or(0.0, |i| depth[i]))
            .collect()
    }

    /// The 3D point, in meters in the depth camera's frame, of pixel (`col`,
    /// `row`) of an undistorted depth image such as from
    /// [`undistort_depth`](Self::undistort_depth). `None` if the pixel has no
    /// valid depth.
    pub fn point_xyz(&self, undistorted: &[f32], row: usize, col: usize) -> Option<[f32; 3]> {
        // scaled so 1 is one meter
        let z = undistorted[row * WIDTH + col] / 1000.0;
        if z.is_nan() || z <= 0.001 {
            return None;
        }
        // the C++ does these in double
        let x = (col as f64 + 0.5 - f64::from(self.ir.cx)) * f64::from(1.0 / self.ir.fx);
        let y = (row as f64 + 0.5 - f64::from(self.ir.cy)) * f64::from(1.0 / self.ir.fy);
        Some([(x * f64::from(z)) as f32, (y * f64::from(z)) as f32, z])
    }
}

impl fmt::Debug for Registration {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Registration")
            .field("ir", &self.ir)
            .field("color_fx", &self.color_fx)
            .field("color_cx", &self.color_cx)
            .field("color_shift_m", &self.color_shift_m)
            .finish_non_exhaustive()
    }
}

/// Applies the IR lens distortion to pixel (`x`, `y`). See
/// <https://en.wikipedia.org/wiki/Distortion_(optics)>.
fn distort(ir: &IrCameraParams, x: f32, y: f32) -> (f32, f32) {
    let dx = (x - ir.cx) / ir.fx;
    let dy = (y - ir.cy) / ir.fy;
    let dx2 = dx * dx;
    let dy2 = dy * dy;
    let r2 = dx2 + dy2;
    let dxdy2 = 2.0 * dx * dy;
    let kr = 1.0 + ((ir.k3 * r2 + ir.k2) * r2 + ir.k1) * r2;
    (
        ir.fx * (dx * kr + ir.p2 * (r2 + 2.0 * dx2) + ir.p1 * dxdy2) + ir.cx,
        ir.fy * (dy * kr + ir.p1 * (r2 + 2.0 * dy2) + ir.p2 * dxdy2) + ir.cy,
    )
}

/// The depth-independent part of the mapping of depth pixel (`x`, `y`) to
/// color: x in units of color fx (before the depth shift), and y in pixels.
fn depth_to_color(ir: &IrCameraParams, color: &ColorCameraParams, x: f32, y: f32) -> (f32, f32) {
    let mx = (x - ir.cx) * DEPTH_Q;
    let my = (y - ir.cy) * DEPTH_Q;

    let wx = (mx * mx * mx * color.mx_x3y0)
        + (my * my * my * color.mx_x0y3)
        + (mx * mx * my * color.mx_x2y1)
        + (my * my * mx * color.mx_x1y2)
        + (mx * mx * color.mx_x2y0)
        + (my * my * color.mx_x0y2)
        + (mx * my * color.mx_x1y1)
        + (mx * color.mx_x1y0)
        + (my * color.mx_x0y1)
        + color.mx_x0y0;

    let wy = (mx * mx * mx * color.my_x3y0)
        + (my * my * my * color.my_x0y3)
        + (mx * mx * my * color.my_x2y1)
        + (my * my * mx * color.my_x1y2)
        + (mx * mx * color.my_x2y0)
        + (my * my * color.my_x0y2)
        + (mx * my * color.my_x1y1)
        + (mx * color.my_x1y0)
        + (my * color.my_x0y1)
        + color.my_x0y0;

    let rx = (wx / (color.fx * COLOR_Q)) - (color.shift_m / color.shift_d);
    let ry = (wy / COLOR_Q) + color.cy;
    (rx, ry)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ir_params() -> IrCameraParams {
        IrCameraParams {
            fx: 365.0,
            fy: 365.0,
            cx: 256.0,
            cy: 212.0,
            k1: 0.0,
            k2: 0.0,
            k3: 0.0,
            p1: 0.0,
            p2: 0.0,
        }
    }

    /// A color camera whose mapping is linear: color x and y follow depth x
    /// and y, with no other terms.
    fn color_params() -> ColorCameraParams {
        ColorCameraParams {
            fx: 1081.0,
            fy: 1081.0,
            cx: 959.5,
            cy: 539.5,
            shift_d: 863.0,
            shift_m: 52.0,
            mx_x3y0: 0.0,
            mx_x0y3: 0.0,
            mx_x2y1: 0.0,
            mx_x1y2: 0.0,
            mx_x2y0: 0.0,
            mx_x0y2: 0.0,
            mx_x1y1: 0.0,
            mx_x1y0: 0.6,
            mx_x0y1: 0.0,
            mx_x0y0: 0.0,
            my_x3y0: 0.0,
            my_x0y3: 0.0,
            my_x2y1: 0.0,
            my_x1y2: 0.0,
            my_x2y0: 0.0,
            my_x0y2: 0.0,
            my_x1y1: 0.0,
            my_x1y0: 0.0,
            my_x0y1: 0.6,
            my_x0y0: 0.0,
        }
    }

    #[test]
    fn no_distortion_maps_pixels_to_themselves() {
        let registration = Registration::new(&ir_params(), &color_params());
        for (i, index) in registration.distort_map.iter().enumerate() {
            assert_eq!(*index, Some(i));
        }
    }

    #[test]
    fn distortion_pushes_corners_outside() {
        let ir = IrCameraParams {
            k1: 0.5,
            ..ir_params()
        };
        let registration = Registration::new(&ir, &color_params());
        // barrel distortion pulls the corners in, pincushion (k1 > 0) out
        assert_eq!(registration.distort_map[0], None);
        let center = 212 * WIDTH + 256;
        assert_eq!(registration.distort_map[center], Some(center));
    }

    #[test]
    fn color_pixel_follows_the_polynomial() {
        let (ir, color) = (ir_params(), color_params());
        let registration = Registration::new(&ir, &color);
        let (x, y, z) = (300, 100, 1500.0);

        let mx = (x as f32 - ir.cx) * DEPTH_Q;
        let my = (y as f32 - ir.cy) * DEPTH_Q;
        let rx = 0.6 * mx / (color.fx * COLOR_Q) - color.shift_m / color.shift_d;
        let expected_x = (rx + color.shift_m / z) * color.fx + color.cx;
        let expected_y = 0.6 * my / COLOR_Q + color.cy;

        let (cx, cy) = registration.color_pixel(x, y, z);
        assert!((cx - expected_x).abs() < 1e-3, "{cx} vs {expected_x}");
        assert!((cy - expected_y).abs() < 1e-3, "{cy} vs {expected_y}");
    }

    #[test]
    fn point_xyz_back_projects() {
        let registration = Registration::new(&ir_params(), &color_params());
        let mut undistorted = vec![0.0; DEPTH_SIZE];
        undistorted[100 * WIDTH + 300] = 2000.0;

        let [x, y, z] = registration.point_xyz(&undistorted, 100, 300).unwrap();
        assert_eq!(z, 2.0);
        assert!((x - (300.5 - 256.0) / 365.0 * 2.0).abs() < 1e-6);
        assert!((y - (100.5 - 212.0) / 365.0 * 2.0).abs() < 1e-6);

        assert_eq!(registration.point_xyz(&undistorted, 0, 0), None);
    }
}
