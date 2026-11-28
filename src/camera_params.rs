#[derive(Debug)]
pub struct ColorCameraParams {
    /** @name Intrinsic parameters */
    /// Focal length x (pixel)
    pub fx: f32,
    /// Focal length y (pixel)
    pub fy: f32,
    /// Principal point x (pixel)
    pub cx: f32,
    /// Principal point y (pixel)
    pub cy: f32,

    /** @name Extrinsic parameters
     * These parameters are used in [a formula](https://github.com/OpenKinect/libfreenect2/issues/41#issuecomment-72022111) to map coordinates in the
     * depth camera to the color camera.
     *
     * They cannot be used for matrix transformation.
     */
    pub shift_d: f32,
    pub shift_m: f32,

    pub mx_x3y0: f32, // xxx
    pub mx_x0y3: f32, // yyy
    pub mx_x2y1: f32, // xxy
    pub mx_x1y2: f32, // yyx
    pub mx_x2y0: f32, // xx
    pub mx_x0y2: f32, // yy
    pub mx_x1y1: f32, // xy
    pub mx_x1y0: f32, // x
    pub mx_x0y1: f32, // y
    pub mx_x0y0: f32, // 1

    pub my_x3y0: f32, // xxx
    pub my_x0y3: f32, // yyy
    pub my_x2y1: f32, // xxy
    pub my_x1y2: f32, // yyx
    pub my_x2y0: f32, // xx
    pub my_x0y2: f32, // yy
    pub my_x1y1: f32, // xy
    pub my_x1y0: f32, // x
    pub my_x0y1: f32, // y
    pub my_x0y0: f32, // 1
}
