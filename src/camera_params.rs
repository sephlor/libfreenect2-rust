/// Color camera intrinsics and depth-to-color mapping coefficients, read from
/// the device when it's opened.
///
/// The `shift_*`, `mx_*` and `my_*` values feed
/// [a polynomial](https://github.com/OpenKinect/libfreenect2/issues/41#issuecomment-72022111)
/// that maps depth camera coordinates to the color camera. They can't be used
/// as a matrix transform. In the `mx_*` / `my_*` names, `xNyM` is the
/// coefficient of the x^N * y^M term.
#[derive(Debug)]
pub struct ColorCameraParams {
    /// Focal length x, in pixels.
    pub fx: f32,
    /// Focal length y, in pixels.
    pub fy: f32,
    /// Principal point x, in pixels.
    pub cx: f32,
    /// Principal point y, in pixels.
    pub cy: f32,

    /// Depth-to-color shift.
    pub shift_d: f32,
    /// Depth-to-color shift multiplier.
    pub shift_m: f32,

    /// x mapping, x^3 term.
    pub mx_x3y0: f32,
    /// x mapping, y^3 term.
    pub mx_x0y3: f32,
    /// x mapping, x^2 * y term.
    pub mx_x2y1: f32,
    /// x mapping, x * y^2 term.
    pub mx_x1y2: f32,
    /// x mapping, x^2 term.
    pub mx_x2y0: f32,
    /// x mapping, y^2 term.
    pub mx_x0y2: f32,
    /// x mapping, x * y term.
    pub mx_x1y1: f32,
    /// x mapping, x term.
    pub mx_x1y0: f32,
    /// x mapping, y term.
    pub mx_x0y1: f32,
    /// x mapping, constant term.
    pub mx_x0y0: f32,

    /// y mapping, x^3 term.
    pub my_x3y0: f32,
    /// y mapping, y^3 term.
    pub my_x0y3: f32,
    /// y mapping, x^2 * y term.
    pub my_x2y1: f32,
    /// y mapping, x * y^2 term.
    pub my_x1y2: f32,
    /// y mapping, x^2 term.
    pub my_x2y0: f32,
    /// y mapping, y^2 term.
    pub my_x0y2: f32,
    /// y mapping, x * y term.
    pub my_x1y1: f32,
    /// y mapping, x term.
    pub my_x1y0: f32,
    /// y mapping, y term.
    pub my_x0y1: f32,
    /// y mapping, constant term.
    pub my_x0y0: f32,
}

/// IR (depth) camera intrinsics and lens distortion, read from the device
/// when it's opened. The depth processor builds its lookup tables from these.
///
/// The distortion model is the usual Brown-Conrady one: radial `k1`, `k2`,
/// `k3` and tangential `p1`, `p2`, on normalized coordinates.
#[derive(Debug, Clone, Copy)]
pub struct IrCameraParams {
    /// Focal length x, in pixels.
    pub fx: f32,
    /// Focal length y, in pixels.
    pub fy: f32,
    /// Principal point x, in pixels.
    pub cx: f32,
    /// Principal point y, in pixels.
    pub cy: f32,
    /// Radial distortion, r^2 term.
    pub k1: f32,
    /// Radial distortion, r^4 term.
    pub k2: f32,
    /// Radial distortion, r^6 term.
    pub k3: f32,
    /// Tangential distortion. Always seen as zero so far.
    pub p1: f32,
    /// Tangential distortion. Always seen as zero so far.
    pub p2: f32,
}
