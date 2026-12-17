//! Window and rendering on the main thread: winit for the window and events,
//! glutin for the GL context, glow for GL calls.
//!
//! The window is a grid of panes, each showing one image: packed RGB, or one
//! float channel drawn as gray. [`run`] is the one-pane color window;
//! [`run_grid`] lays out several.
//!
//! winit owns the loop: `run_app` takes over the main thread and calls the
//! `ApplicationHandler` methods on `App` as events arrive.
use std::error::Error;
use std::num::NonZeroU32;
use std::ops::ControlFlow;
use std::time::Instant;

use glow::HasContext;
use glutin::config::{Api, ConfigTemplateBuilder};
use glutin::context::{
    ContextApi, ContextAttributesBuilder, GlProfile, NotCurrentGlContext, PossiblyCurrentContext,
    Version,
};
use glutin::display::{GetGlDisplay, GlDisplay};
use glutin::surface::{GlSurface, Surface, SwapInterval, WindowSurface};
use glutin_winit::{DisplayBuilder, GlWindow};
use libfreenect2_rust::{Frame, RecvError};
use log::{debug, info, warn};
use winit::application::ApplicationHandler;
use winit::dpi::LogicalSize;
use winit::event::{ElementState, KeyEvent, WindowEvent};
use winit::event_loop::{ActiveEventLoop, EventLoop};
use winit::keyboard::{Key, NamedKey};
use winit::raw_window_handle::HasWindowHandle;
use winit::window::{Window, WindowId};

/// Covers the viewport with one oversized triangle, so no vertex buffer is
/// needed. V is flipped because image rows start at the top and GL's start at
/// the bottom.
const VERTEX_SHADER: &str = r#"#version 330 core
out vec2 uv;

void main() {
    vec2 position = vec2(gl_VertexID == 1 ? 3.0 : -1.0, gl_VertexID == 2 ? 3.0 : -1.0);
    uv = vec2((position.x + 1.0) / 2.0, 1.0 - (position.y + 1.0) / 2.0);
    gl_Position = vec4(position, 0.0, 1.0);
}
"#;

/// RGB as is, or the red channel divided by `scale` as gray (like
/// Protonect's gray shader).
const FRAGMENT_SHADER: &str = r#"#version 330 core
in vec2 uv;
out vec4 color;
uniform sampler2D image;
uniform bool gray;
uniform float scale;

void main() {
    if (gray) {
        color = vec4(vec3(texture(image, uv).r / scale), 1.0);
    } else {
        color = vec4(texture(image, uv).rgb, 1.0);
    }
}
"#;

const RGB_BYTES_PER_PIXEL: usize = 3;

/// What a pane shows.
#[derive(Clone, Copy, Debug)]
pub(crate) enum PaneFormat {
    /// Packed RGB, 3 bytes per pixel.
    Rgb,
    /// One `f32` per pixel, drawn as gray `value / scale`.
    Gray { scale: f32 },
}

/// The window: its title, starting size, and panes in rows of `columns`,
/// left to right, top to bottom.
pub(crate) struct Layout {
    pub title: &'static str,
    pub size: (f64, f64),
    pub columns: usize,
    pub panes: Vec<PaneFormat>,
}

struct App<F> {
    layout: Layout,
    renderer: Option<Renderer>,
    update: F,
    deadline: Option<Instant>,
}

struct Pane {
    format: PaneFormat,
    texture: glow::Texture,
    /// Allocated texture size, `None` until the first image arrives.
    image_size: Option<(i32, i32)>,
}

struct Renderer {
    gl: glow::Context,
    program: glow::Program,
    gray_location: Option<glow::UniformLocation>,
    scale_location: Option<glow::UniformLocation>,
    // Core profile requires a bound VAO to draw, even with no vertex data.
    vertex_array: glow::VertexArray,
    panes: Vec<Pane>,
    columns: usize,
    surface: Surface<WindowSurface>,
    context: PossiblyCurrentContext,
    // Drops last
    window: Window,
}

/// Handed to the update closure on each redraw, to upload new images.
pub(crate) struct Panes<'a> {
    renderer: &'a mut Renderer,
}

impl Panes<'_> {
    /// Shows a color frame in an [`PaneFormat::Rgb`] pane.
    pub(crate) fn upload_rgb(&mut self, pane: usize, frame: &Frame) {
        self.upload_rgb_bytes(pane, frame.width(), frame.height(), frame.data());
    }

    /// Shows packed RGB pixels in an [`PaneFormat::Rgb`] pane.
    pub(crate) fn upload_rgb_bytes(
        &mut self,
        pane: usize,
        width: usize,
        height: usize,
        data: &[u8],
    ) {
        let expected = width * height * RGB_BYTES_PER_PIXEL;
        if data.len() != expected {
            warn!(
                "expected {expected} bytes for {width}x{height}, got {}",
                data.len()
            );
            return;
        }
        self.renderer.upload(pane, width, height, data);
    }

    /// Shows one float per pixel in a [`PaneFormat::Gray`] pane.
    pub(crate) fn upload_gray(&mut self, pane: usize, width: usize, height: usize, data: &[f32]) {
        if data.len() != width * height {
            warn!(
                "expected {} values for {width}x{height}, got {}",
                width * height,
                data.len()
            );
            return;
        }
        // SAFETY: f32 has no padding and any byte is a valid u8, so the
        // floats can be viewed as their bytes for the upload.
        let bytes =
            unsafe { std::slice::from_raw_parts(data.as_ptr().cast::<u8>(), size_of_val(data)) };
        self.renderer.upload(pane, width, height, bytes);
    }
}

impl Renderer {
    fn new(event_loop: &ActiveEventLoop, layout: &Layout) -> Self {
        let attributes = Window::default_attributes()
            .with_title(layout.title)
            .with_inner_size(LogicalSize::new(layout.size.0, layout.size.1));

        let (window, config) = DisplayBuilder::new()
            .with_window_attributes(Some(attributes))
            .build(
                event_loop,
                ConfigTemplateBuilder::new().with_api(Api::OPENGL),
                |mut configs| configs.next().expect("no GL configs"),
            )
            .expect("failed to create GL display");
        let window = window.expect("window wasn't created");
        let display = config.display();

        let raw_handle = window.window_handle().ok().map(|h| h.as_raw());
        let context_attributes = ContextAttributesBuilder::new()
            .with_context_api(ContextApi::OpenGl(Some(Version::new(3, 3))))
            .with_profile(GlProfile::Core)
            .build(raw_handle);
        // SAFETY: context outlives the window
        let context = unsafe { display.create_context(&config, &context_attributes) }
            .expect("failed to create GL context");

        let surface_attributes = window
            .build_surface_attributes(Default::default())
            .expect("failed to get surface attributes");
        // SAFETY: as above, the window outlives the surface.
        let surface = unsafe { display.create_window_surface(&config, &surface_attributes) }
            .expect("failed to create GL surface");

        let context = context
            .make_current(&surface)
            .expect("failed to make GL context current");

        // Vsync: swap_buffers waits for the next display refresh.
        let one = NonZeroU32::new(1).expect("1 is not zero");
        if let Err(e) = surface.set_swap_interval(&context, SwapInterval::Wait(one)) {
            warn!("couldn't enable vsync: {e}");
        }

        // SAFETY: the context is current, so the loaded pointers belong to it.
        let gl = unsafe {
            glow::Context::from_loader_function_cstr(|name| display.get_proc_address(name))
        };
        // SAFETY: a plain query with a current context.
        let version = unsafe { gl.get_parameter_string(glow::VERSION) };
        info!("window opened, GL {version}");

        // SAFETY: the context is current on this thread.
        let (program, gray_location, scale_location, vertex_array, panes) = unsafe {
            let program = create_program(&gl);
            let gray_location = gl.get_uniform_location(program, "gray");
            let scale_location = gl.get_uniform_location(program, "scale");
            let vertex_array = gl
                .create_vertex_array()
                .expect("failed to create vertex array");

            gl.use_program(Some(program));
            gl.bind_vertex_array(Some(vertex_array));
            let panes = layout
                .panes
                .iter()
                .map(|&format| {
                    let texture = gl.create_texture().expect("failed to create texture");
                    gl.bind_texture(glow::TEXTURE_2D, Some(texture));
                    // Float textures aren't filterable everywhere, and
                    // Protonect shows raw depth texels too.
                    let filter = match format {
                        PaneFormat::Rgb => glow::LINEAR,
                        PaneFormat::Gray { .. } => glow::NEAREST,
                    };
                    for (parameter, value) in [
                        (glow::TEXTURE_MIN_FILTER, filter),
                        (glow::TEXTURE_MAG_FILTER, filter),
                        (glow::TEXTURE_WRAP_S, glow::CLAMP_TO_EDGE),
                        (glow::TEXTURE_WRAP_T, glow::CLAMP_TO_EDGE),
                    ] {
                        gl.tex_parameter_i32(glow::TEXTURE_2D, parameter, value as i32);
                    }
                    Pane {
                        format,
                        texture,
                        image_size: None,
                    }
                })
                .collect();
            // RGB rows aren't always a multiple of GL's default 4-byte alignment.
            gl.pixel_store_i32(glow::UNPACK_ALIGNMENT, 1);
            gl.clear_color(0.0, 0.0, 0.0, 1.0);

            (program, gray_location, scale_location, vertex_array, panes)
        };

        Self {
            gl,
            program,
            gray_location,
            scale_location,
            vertex_array,
            panes,
            columns: layout.columns.max(1),
            surface,
            context,
            window,
        }
    }

    /// `data` must hold exactly `width * height` pixels in the pane's format;
    /// the `Panes` methods check that.
    fn upload(&mut self, pane: usize, width: usize, height: usize, data: &[u8]) {
        let Some(pane) = self.panes.get_mut(pane) else {
            warn!("no pane {pane}");
            return;
        };
        let (Ok(width), Ok(height)) = (i32::try_from(width), i32::try_from(height)) else {
            warn!("image too large: {}x{}", width, height);
            return;
        };
        let (internal_format, format, data_type) = match pane.format {
            PaneFormat::Rgb => (glow::RGB8, glow::RGB, glow::UNSIGNED_BYTE),
            PaneFormat::Gray { .. } => (glow::R32F, glow::RED, glow::FLOAT),
        };

        // SAFETY: the context is current, and the caller checked that `data`
        // holds exactly width * height pixels in this format.
        unsafe {
            self.gl.bind_texture(glow::TEXTURE_2D, Some(pane.texture));
            if pane.image_size != Some((width, height)) {
                self.gl.tex_image_2d(
                    glow::TEXTURE_2D,
                    0,
                    internal_format as i32,
                    width,
                    height,
                    0,
                    format,
                    data_type,
                    glow::PixelUnpackData::Slice(None),
                );
                pane.image_size = Some((width, height));
            }
            self.gl.tex_sub_image_2d(
                glow::TEXTURE_2D,
                0,
                0,
                0,
                width,
                height,
                format,
                data_type,
                glow::PixelUnpackData::Slice(Some(data)),
            );
        }
    }

    fn resize(&self, width: u32, height: u32) {
        if let (Some(width), Some(height)) = (NonZeroU32::new(width), NonZeroU32::new(height)) {
            self.surface.resize(&self.context, width, height);
        }
    }

    fn draw(&self) {
        let window_size = self.window.inner_size();
        let (window_w, window_h) = (window_size.width as i32, window_size.height as i32);
        let rows = self.panes.len().div_ceil(self.columns).max(1);
        let cell_w = window_w / self.columns as i32;
        let cell_h = window_h / rows as i32;
        // SAFETY: the context is current on this thread (made so in `new`),
        // and the program and VAO stay bound.
        unsafe {
            self.gl.clear(glow::COLOR_BUFFER_BIT);
            for (i, pane) in self.panes.iter().enumerate() {
                let Some(image_size) = pane.image_size else {
                    continue;
                };
                let (column, row) = ((i % self.columns) as i32, (i / self.columns) as i32);
                // GL's y goes up from the bottom, rows go down from the top
                let cell_x = column * cell_w;
                let cell_y = window_h - (row + 1) * cell_h;
                let (x, y, width, height) = letterbox((cell_w, cell_h), image_size);
                self.gl.viewport(cell_x + x, cell_y + y, width, height);

                let (gray, scale) = match pane.format {
                    PaneFormat::Rgb => (false, 1.0),
                    PaneFormat::Gray { scale } => (true, scale),
                };
                self.gl
                    .uniform_1_i32(self.gray_location.as_ref(), i32::from(gray));
                self.gl.uniform_1_f32(self.scale_location.as_ref(), scale);
                self.gl.bind_texture(glow::TEXTURE_2D, Some(pane.texture));
                self.gl.draw_arrays(glow::TRIANGLES, 0, 3);
            }
        }
        // Show what we drew. With vsync this blocks until the next refresh,
        // which paces the whole loop.
        self.surface
            .swap_buffers(&self.context)
            .expect("swap_buffers failed");
    }
}

impl Drop for Renderer {
    fn drop(&mut self) {
        // SAFETY: the context is still current, and these objects aren't used
        // again.
        unsafe {
            for pane in &self.panes {
                self.gl.delete_texture(pane.texture);
            }
            self.gl.delete_vertex_array(self.vertex_array);
            self.gl.delete_program(self.program);
        }
    }
}

/// Largest centered viewport with the image's aspect ratio, as (x, y, w, h).
fn letterbox(window: (i32, i32), image: (i32, i32)) -> (i32, i32, i32, i32) {
    let (window_w, window_h) = (i64::from(window.0), i64::from(window.1));
    let (image_w, image_h) = (i64::from(image.0), i64::from(image.1));
    let (w, h) = if window_w * image_h > window_h * image_w {
        (window_h * image_w / image_h, window_h)
    } else {
        (window_w, window_w * image_h / image_w)
    };
    (
        ((window_w - w) / 2) as i32,
        ((window_h - h) / 2) as i32,
        w as i32,
        h as i32,
    )
}

/// # Safety
/// A GL context must be current on this thread.
unsafe fn create_program(gl: &glow::Context) -> glow::Program {
    // SAFETY: the caller guarantees a current context.
    unsafe {
        let program = gl.create_program().expect("failed to create GL program");
        let mut shaders = Vec::with_capacity(2);
        for (kind, source) in [
            (glow::VERTEX_SHADER, VERTEX_SHADER),
            (glow::FRAGMENT_SHADER, FRAGMENT_SHADER),
        ] {
            let shader = gl.create_shader(kind).expect("failed to create GL shader");
            gl.shader_source(shader, source);
            gl.compile_shader(shader);
            assert!(
                gl.get_shader_compile_status(shader),
                "shader compile failed: {}",
                gl.get_shader_info_log(shader)
            );
            gl.attach_shader(program, shader);
            shaders.push(shader);
        }
        gl.link_program(program);
        assert!(
            gl.get_program_link_status(program),
            "program link failed: {}",
            gl.get_program_info_log(program)
        );
        for shader in shaders {
            gl.detach_shader(program, shader);
            gl.delete_shader(shader);
        }
        program
    }
}

impl<F> ApplicationHandler for App<F>
where
    F: FnMut(&mut Panes) -> ControlFlow<()>,
{
    fn resumed(&mut self, event_loop: &ActiveEventLoop) {
        if self.renderer.is_none() {
            self.renderer = Some(Renderer::new(event_loop, &self.layout));
        }
    }

    fn window_event(&mut self, event_loop: &ActiveEventLoop, _id: WindowId, event: WindowEvent) {
        let Some(renderer) = &mut self.renderer else {
            return;
        };
        match event {
            WindowEvent::CloseRequested
            | WindowEvent::KeyboardInput {
                event:
                    KeyEvent {
                        logical_key: Key::Named(NamedKey::Escape),
                        state: ElementState::Pressed,
                        ..
                    },
                ..
            } => {
                info!("window closed");
                event_loop.exit();
            }
            WindowEvent::Resized(size) => renderer.resize(size.width, size.height),
            WindowEvent::RedrawRequested => {
                // Upload whatever new images are waiting, without blocking.
                // Panes without a new image draw their last one again.

                if self.deadline.is_some_and(|d| Instant::now() > d) {
                    info!("reached deadline, stopping");
                    event_loop.exit();
                }
                if (self.update)(&mut Panes { renderer }).is_break() {
                    event_loop.exit();
                }
                renderer.draw();
                // Ask for the next redraw right away; vsync in `draw` paces it.
                renderer.window.request_redraw();
            }
            _ => {}
        }
    }
}

/// Opens a window with `layout`'s panes and blocks until it's closed. Must
/// run on the main thread.
///
/// `update` is called on each redraw to upload new images, and must not
/// block. Returning `Break` closes the window.
pub(crate) fn run_grid(
    layout: Layout,
    update: impl FnMut(&mut Panes) -> ControlFlow<()>,
    deadline: Option<Instant>,
) -> Result<(), Box<dyn Error>> {
    let event_loop = EventLoop::new()?;
    let mut app = App {
        layout,
        renderer: None,
        update,
        deadline,
    };
    event_loop.run_app(&mut app)?;
    Ok(())
}

/// Opens the color window and blocks until it's closed. Must run on the main
/// thread.
///
/// `next_frame` is called on each redraw and must not block.
pub(crate) fn run(
    mut next_frame: impl FnMut() -> Result<Frame, RecvError>,
    deadline: Option<Instant>,
) -> Result<(), Box<dyn Error>> {
    let layout = Layout {
        title: "Kinect RGB - ESC to exit",
        size: (960.0, 540.0),
        columns: 1,
        panes: vec![PaneFormat::Rgb],
    };
    let update = move |panes: &mut Panes| {
        match next_frame() {
            Ok(frame) => {
                debug!(
                    "seq {}: {}x{}",
                    frame.sequence(),
                    frame.width(),
                    frame.height()
                );
                panes.upload_rgb(0, &frame);
            }
            Err(RecvError::Disconnected) => {
                warn!("stream disconnected, stopping");
                return ControlFlow::Break(());
            }
            Err(_) => {}
        }
        ControlFlow::Continue(())
    };
    run_grid(layout, update, deadline)
}
