//! Maps between the depth and color cameras.
//!
//! This is the same thing as Registration in libfreenect2
//! (registration.cpp). The mapping from depth to color is a polynomial in the
//! depth pixel plus a shift that depends on depth, with coefficients from
//! [`ColorCameraParams`]; see
//! <https://github.com/OpenKinect/libfreenect2/issues/41>.
use std::fmt;

use crate::depth::{HEIGHT, WIDTH};
use crate::error::{self, Error};
use crate::{ColorCameraParams, DepthFrame, Frame, IrCameraParams};

/// Hardcoded in the original SDK, per libfreenect2.
const DEPTH_Q: f32 = 0.01;
const COLOR_Q: f32 = 0.002199;

const DEPTH_SIZE: usize = WIDTH * HEIGHT;
const COLOR_WIDTH: usize = 1920;
const COLOR_HEIGHT: usize = 1080;
const COLOR_SIZE: usize = COLOR_WIDTH * COLOR_HEIGHT;
const RGB_BYTES_PER_PIXEL: usize = 3;

/// Half size of the window each depth pixel claims in the color image, for
/// the occlusion filter.
const FILTER_WIDTH_HALF: i32 = 2;
const FILTER_HEIGHT_HALF: i32 = 1;
/// How much farther than the nearest depth at a color pixel a depth pixel
/// can be, as a fraction, and still get its color.
const FILTER_TOLERANCE: f32 = 0.01;
/// Rows above and below the color image in the big depth buffer, so the
/// filter window never needs a bounds check at the top or bottom.
const BIG_DEPTH_BORDER: usize = COLOR_WIDTH * FILTER_HEIGHT_HALF as usize;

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
    /// `depth_to_color_map_y` rounded to a row.
    depth_to_color_map_yi: Vec<i32>,
}

impl Registration {
    /// Builds the per-pixel tables from the two cameras' parameters.
    pub fn new(ir: &IrCameraParams, color: &ColorCameraParams) -> Self {
        let mut distort_map = Vec::with_capacity(DEPTH_SIZE);
        let mut depth_to_color_map_x = Vec::with_capacity(DEPTH_SIZE);
        let mut depth_to_color_map_y = Vec::with_capacity(DEPTH_SIZE);
        let mut depth_to_color_map_yi = Vec::with_capacity(DEPTH_SIZE);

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
                depth_to_color_map_yi.push((ry + 0.5) as i32);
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
            depth_to_color_map_yi,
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

    /// Registers a color frame (1920x1080) with a depth frame (512x424):
    /// undistorts the depth, looks up the color each depth pixel sees, and
    /// projects the depth onto the color image.
    ///
    /// Pair frames taken close together; the cameras aren't synchronized,
    /// so moving objects won't line up exactly. Fails with
    /// [`Error::FrameSize`] if a frame has another size.
    pub fn apply(&self, color: &Frame, depth: &DepthFrame) -> error::Result<Registered> {
        check_size((color.width(), color.height()), (COLOR_WIDTH, COLOR_HEIGHT))?;
        check_size((depth.width(), depth.height()), (WIDTH, HEIGHT))?;
        let (undistorted, registered, big_depth) = self.register(color.data(), depth.depth());
        Ok(Registered {
            undistorted,
            registered,
            big_depth,
            color_sequence: color.sequence(),
            depth_sequence: depth.sequence(),
        })
    }

    /// [`apply`](Self::apply) on the raw images: packed RGB 1920x1080 and
    /// depth 512x424. Returns undistorted depth, registered color, and big
    /// depth with its border rows.
    fn register(&self, rgb: &[u8], depth: &[f32]) -> (Vec<f32>, Vec<u8>, Vec<f32>) {
        // 0.5 added for rounding by truncation later
        let color_cx = self.color_cx + 0.5;

        let mut undistorted = vec![0.0; DEPTH_SIZE];
        // the color pixel each depth pixel sees
        let mut color_offsets = vec![None; DEPTH_SIZE];
        // the nearest depth seen around each color pixel, with border rows
        let mut big_depth = vec![f32::INFINITY; COLOR_SIZE + 2 * BIG_DEPTH_BORDER];

        for i in 0..DEPTH_SIZE {
            // the distorted depth pixel, if it's inside the depth image
            let Some(index) = self.distort_map[i] else {
                continue;
            };
            let z = depth[index];
            undistorted[i] = z;
            if z <= 0.0 {
                continue;
            }

            let rx =
                (self.depth_to_color_map_x[i] + self.color_shift_m / z) * self.color_fx + color_cx;
            // same as round for positive numbers, since 0.5 was added
            let cx = rx as i32;
            let cy = self.depth_to_color_map_yi[i];
            let c_off = cx + cy * COLOR_WIDTH as i32;
            // only the offset needs checking: the color image is much wider
            // than the depth image
            if c_off < 0 || c_off >= COLOR_SIZE as i32 {
                continue;
            }
            color_offsets[i] = Some(c_off as usize);

            // claim a window around the color pixel at this depth
            for r in -FILTER_HEIGHT_HALF..=FILTER_HEIGHT_HALF {
                for c in -FILTER_WIDTH_HALF..=FILTER_WIDTH_HALF {
                    let at = BIG_DEPTH_BORDER as i32 + c_off + r * COLOR_WIDTH as i32 + c;
                    // only the first and last pixels can fall outside, at
                    // the image's corners; the C++ doesn't check
                    if let Some(nearest) = usize::try_from(at)
                        .ok()
                        .and_then(|at| big_depth.get_mut(at))
                        && z < *nearest
                    {
                        *nearest = z;
                    }
                }
            }
        }

        // drop color seen through a nearer object, since the two cameras
        // look from different places
        let mut registered = vec![0; DEPTH_SIZE * RGB_BYTES_PER_PIXEL];
        for (i, c_off) in color_offsets.into_iter().enumerate() {
            let Some(c_off) = c_off else {
                continue;
            };
            let min_z = big_depth[BIG_DEPTH_BORDER + c_off];
            let z = undistorted[i];
            if (z - min_z) / z > FILTER_TOLERANCE {
                continue;
            }
            let src = c_off * RGB_BYTES_PER_PIXEL;
            let dst = i * RGB_BYTES_PER_PIXEL;
            registered[dst..dst + RGB_BYTES_PER_PIXEL]
                .copy_from_slice(&rgb[src..src + RGB_BYTES_PER_PIXEL]);
        }

        (undistorted, registered, big_depth)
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

/// The images [`Registration::apply`] makes from one color and depth frame.
pub struct Registered {
    undistorted: Vec<f32>,
    registered: Vec<u8>,
    big_depth: Vec<f32>,
    color_sequence: u32,
    depth_sequence: u32,
}

impl Registered {
    /// Depth with lens distortion removed, 512x424, in mm. 0 where there's
    /// no value. Pass it to [`Registration::point_xyz`] for 3D points.
    pub fn undistorted(&self) -> &[f32] {
        &self.undistorted
    }

    /// The color each pixel of [`undistorted`](Self::undistorted) sees,
    /// 512x424 packed RGB. Black where there's no depth, or the color
    /// camera's view of that spot is blocked by something nearer.
    pub fn registered(&self) -> &[u8] {
        &self.registered
    }

    /// Depth projected onto the color image, 1920x1080, in mm: the nearest
    /// depth around each color pixel. Infinity where no depth pixel lands,
    /// which includes the color image's edges outside the depth camera's
    /// view.
    pub fn big_depth(&self) -> &[f32] {
        &self.big_depth[BIG_DEPTH_BORDER..BIG_DEPTH_BORDER + COLOR_SIZE]
    }

    /// Sequence number of the color frame used.
    pub fn color_sequence(&self) -> u32 {
        self.color_sequence
    }

    /// Sequence number of the depth frame used.
    pub fn depth_sequence(&self) -> u32 {
        self.depth_sequence
    }
}

impl fmt::Debug for Registered {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Registered")
            .field("color_sequence", &self.color_sequence)
            .field("depth_sequence", &self.depth_sequence)
            .finish_non_exhaustive()
    }
}

fn check_size(got: (usize, usize), expected: (usize, usize)) -> error::Result<()> {
    if got == expected {
        Ok(())
    } else {
        Err(Error::FrameSize { expected, got })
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

    /// The color pixel `register` should pick for depth pixel (x, y) at z.
    fn expected_color_offset(registration: &Registration, x: usize, y: usize, z: f32) -> usize {
        let (cx, _) = registration.color_pixel(x, y, z);
        let cy = registration.depth_to_color_map_yi[y * WIDTH + x];
        (cx + 0.5) as usize + cy as usize * COLOR_WIDTH
    }

    /// A color image where each pixel's bytes encode its offset.
    fn coded_rgb() -> Vec<u8> {
        (0..COLOR_SIZE)
            .flat_map(|i| [(i >> 16) as u8, (i >> 8) as u8, i as u8 | 1])
            .collect()
    }

    fn rgb_at(rgb: &[u8], i: usize) -> &[u8] {
        &rgb[i * RGB_BYTES_PER_PIXEL..(i + 1) * RGB_BYTES_PER_PIXEL]
    }

    #[test]
    fn flat_depth_picks_mapped_color() {
        let registration = Registration::new(&ir_params(), &color_params());
        let rgb = coded_rgb();
        let depth = vec![1500.0; DEPTH_SIZE];

        let (undistorted, registered, big_depth) = registration.register(&rgb, &depth);

        assert_eq!(undistorted, depth);
        for (x, y) in [(256, 212), (100, 50), (400, 380)] {
            let c_off = expected_color_offset(&registration, x, y, 1500.0);
            assert_eq!(
                rgb_at(&registered, y * WIDTH + x),
                rgb_at(&rgb, c_off),
                "({x}, {y})"
            );
            assert_eq!(big_depth[BIG_DEPTH_BORDER + c_off], 1500.0);
        }
        // the corners of the color image are outside the depth camera's view
        assert_eq!(big_depth[BIG_DEPTH_BORDER], f32::INFINITY);
    }

    #[test]
    fn nearer_pixel_hides_farther_one() {
        let registration = Registration::new(&ir_params(), &color_params());
        let rgb = coded_rgb();
        let (y, near_x, near_z, far_z) = (100, 300, 1000.0, 3000.0);
        let near = expected_color_offset(&registration, near_x, y, near_z);

        // a far pixel on the same row that lands on the same color pixel
        let far_x = (0..WIDTH)
            .find(|&x| {
                let far = expected_color_offset(&registration, x, y, far_z);
                far.abs_diff(near) <= FILTER_WIDTH_HALF as usize
            })
            .expect("a far pixel that lines up");
        let mut depth = vec![0.0; DEPTH_SIZE];
        depth[y * WIDTH + near_x] = near_z;
        depth[y * WIDTH + far_x] = far_z;

        let (_, registered, _) = registration.register(&rgb, &depth);

        assert_ne!(rgb_at(&registered, y * WIDTH + near_x), [0, 0, 0]);
        assert_eq!(rgb_at(&registered, y * WIDTH + far_x), [0, 0, 0]);

        // without the near pixel, the far one gets its color
        depth[y * WIDTH + near_x] = 0.0;
        let (_, registered, _) = registration.register(&rgb, &depth);
        assert_ne!(rgb_at(&registered, y * WIDTH + far_x), [0, 0, 0]);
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
