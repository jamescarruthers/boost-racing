//! The wgpu renderer: sky, scenery, cars and blob shadows in one pass.
//!
//! Stays inside WebGL2 downlevel limits: one uniform buffer, per-instance
//! vertex attributes for the model matrices, no storage buffers or compute.

use bytemuck::{Pod, Zeroable};
use glam::{Mat4, Vec3};
use wgpu::util::DeviceExt;

pub use crate::glb::Vertex;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct Instance {
    pub model: [[f32; 4]; 4],
    /// Linear paint colour; w > 0.5 lights the brake lamps.
    pub tint: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable, Default)]
pub struct ShadowVertex {
    pub position: [f32; 3],
    pub uv: [f32; 2],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct Globals {
    view_proj: [[f32; 4]; 4],
    inv_view_proj: [[f32; 4]; 4],
    camera: [f32; 4],
    sun_dir: [f32; 4],
    sun_color: [f32; 4],
    horizon: [f32; 4],
    zenith: [f32; 4],
    ground: [f32; 4],
    /// x = 1: the target is not sRGB, so the shaders encode.
    output: [f32; 4],
}

/// The most cars drawn; extra cars are ignored.
pub const MAX_CARS: usize = 32;
const MAX_INSTANCES: usize = 1 + MAX_CARS * 5;
const DEPTH_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;

pub struct Mesh {
    pub vertex: wgpu::Buffer,
    pub index: wgpu::Buffer,
}

/// Index ranges of the car's parts inside the merged car mesh.
pub struct CarMesh {
    pub mesh: Mesh,
    /// body, FL, FR, RL, RR
    pub parts: [std::ops::Range<u32>; 5],
}

/// One car to draw this frame.
pub struct CarDraw {
    pub body: Mat4,
    pub wheels: [Mat4; 4],
    pub paint: [f32; 3],
    pub braking: bool,
    /// Ground-plane rectangle for the blob shadow: centre, forward (half
    /// length) and right (half width) vectors.
    pub shadow: Option<(Vec3, Vec3, Vec3)>,
}

pub struct Frame {
    pub view_proj: Mat4,
    pub camera: Vec3,
    pub draw_player: bool,
}

pub struct Renderer {
    surface: wgpu::Surface<'static>,
    device: wgpu::Device,
    queue: wgpu::Queue,
    config: wgpu::SurfaceConfiguration,
    view_format: wgpu::TextureFormat,
    sample_count: u32,
    msaa: Option<wgpu::TextureView>,
    depth: wgpu::TextureView,
    globals: wgpu::Buffer,
    globals_bg: wgpu::BindGroup,
    mesh_pipeline: wgpu::RenderPipeline,
    sky_pipeline: wgpu::RenderPipeline,
    shadow_pipeline: wgpu::RenderPipeline,
    scenery: Option<(Mesh, u32)>,
    car: Option<CarMesh>,
    instance_buf: wgpu::Buffer,
    instances: Vec<Instance>,
    shadow_buf: wgpu::Buffer,
    shadow_verts: Vec<ShadowVertex>,
    pub backend: String,
    encode_srgb: bool,
}

fn identity() -> [[f32; 4]; 4] {
    Mat4::IDENTITY.to_cols_array_2d()
}

impl Renderer {
    pub async fn new(
        canvas: web_sys::HtmlCanvasElement,
        allow_webgpu: bool,
    ) -> Result<Renderer, String> {
        let width = canvas.width().max(1);
        let height = canvas.height().max(1);
        let mut desc = wgpu::InstanceDescriptor::new_without_display_handle();
        desc.backends = if allow_webgpu {
            wgpu::Backends::BROWSER_WEBGPU | wgpu::Backends::GL
        } else {
            wgpu::Backends::GL
        };
        let instance = wgpu::util::new_instance_with_webgpu_detection(desc).await;
        let surface = instance
            .create_surface(wgpu::SurfaceTarget::Canvas(canvas))
            .map_err(|e| format!("create_surface: {e}"))?;
        let adapter = instance
            .request_adapter(&wgpu::RequestAdapterOptions {
                power_preference: wgpu::PowerPreference::HighPerformance,
                force_fallback_adapter: false,
                compatible_surface: Some(&surface),
                apply_limit_buckets: false,
            })
            .await
            .map_err(|e| format!("request_adapter: {e}"))?;
        let info = adapter.get_info();
        let backend = format!("{:?}", info.backend);
        let limits = wgpu::Limits::downlevel_webgl2_defaults().using_resolution(adapter.limits());
        let (device, queue) = adapter
            .request_device(&wgpu::DeviceDescriptor {
                label: Some("boost-racing"),
                required_features: wgpu::Features::empty(),
                required_limits: limits,
                ..Default::default()
            })
            .await
            .map_err(|e| format!("request_device: {e}"))?;

        let mut config = surface
            .get_default_config(&adapter, width, height)
            .ok_or("surface not supported by adapter")?;
        let caps = surface.get_capabilities(&adapter);
        // Prefer an sRGB surface format (WebGL2 offers one). WebGPU canvases
        // offer only plain formats; an sRGB view of them would do, but
        // resolving MSAA into such a view is unreliable (SwiftShader writes
        // linear values), so there the shaders encode sRGB themselves.
        if let Some(f) = caps.formats.iter().copied().find(|f| f.has_srgb_suffix()) {
            config.format = f;
        }
        let view_format = config.format;
        let encode_srgb = !view_format.has_srgb_suffix();
        config.alpha_mode = wgpu::CompositeAlphaMode::Auto;
        surface.configure(&device, &config);

        let sample_count = if adapter
            .get_texture_format_features(view_format)
            .flags
            .sample_count_supported(4)
            && adapter
                .get_texture_format_features(DEPTH_FORMAT)
                .flags
                .sample_count_supported(4)
        {
            4
        } else {
            1
        };

        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("shader"),
            source: wgpu::ShaderSource::Wgsl(include_str!("shader.wgsl").into()),
        });

        let globals = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("globals"),
            size: std::mem::size_of::<Globals>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("globals"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }],
        });
        let globals_bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("globals"),
            layout: &bgl,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: globals.as_entire_binding(),
            }],
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("layout"),
            bind_group_layouts: &[Some(&bgl)],
            immediate_size: 0,
        });

        let vertex_attrs =
            wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32x3, 3 => Float32];
        let instance_attrs = wgpu::vertex_attr_array![4 => Float32x4, 5 => Float32x4, 6 => Float32x4, 7 => Float32x4, 8 => Float32x4];
        let shadow_attrs = wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x2];
        let target = [Some(wgpu::ColorTargetState {
            format: view_format,
            blend: None,
            write_mask: wgpu::ColorWrites::ALL,
        })];
        let blend_target = [Some(wgpu::ColorTargetState {
            format: view_format,
            blend: Some(wgpu::BlendState::ALPHA_BLENDING),
            write_mask: wgpu::ColorWrites::ALL,
        })];
        let multisample = wgpu::MultisampleState {
            count: sample_count,
            mask: !0,
            alpha_to_coverage_enabled: false,
        };
        // Reversed Z: near is 1, far is 0, so compare with Greater.
        let depth = |write: bool| {
            Some(wgpu::DepthStencilState {
                format: DEPTH_FORMAT,
                depth_write_enabled: Some(write),
                depth_compare: Some(wgpu::CompareFunction::Greater),
                stencil: Default::default(),
                bias: Default::default(),
            })
        };

        let mesh_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("mesh"),
            layout: Some(&layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_mesh"),
                compilation_options: Default::default(),
                buffers: &[
                    Some(wgpu::VertexBufferLayout {
                        array_stride: std::mem::size_of::<Vertex>() as u64,
                        step_mode: wgpu::VertexStepMode::Vertex,
                        attributes: &vertex_attrs,
                    }),
                    Some(wgpu::VertexBufferLayout {
                        array_stride: std::mem::size_of::<Instance>() as u64,
                        step_mode: wgpu::VertexStepMode::Instance,
                        attributes: &instance_attrs,
                    }),
                ],
            },
            primitive: wgpu::PrimitiveState {
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: depth(true),
            multisample,
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_mesh"),
                compilation_options: Default::default(),
                targets: &target,
            }),
            multiview_mask: None,
            cache: None,
        });
        let sky_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("sky"),
            layout: Some(&layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_sky"),
                compilation_options: Default::default(),
                buffers: &[],
            },
            primitive: Default::default(),
            depth_stencil: Some(wgpu::DepthStencilState {
                format: DEPTH_FORMAT,
                depth_write_enabled: Some(false),
                depth_compare: Some(wgpu::CompareFunction::Always),
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample,
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_sky"),
                compilation_options: Default::default(),
                targets: &target,
            }),
            multiview_mask: None,
            cache: None,
        });
        let shadow_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("shadow"),
            layout: Some(&layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_shadow"),
                compilation_options: Default::default(),
                buffers: &[Some(wgpu::VertexBufferLayout {
                    array_stride: std::mem::size_of::<ShadowVertex>() as u64,
                    step_mode: wgpu::VertexStepMode::Vertex,
                    attributes: &shadow_attrs,
                })],
            },
            primitive: Default::default(),
            depth_stencil: depth(false),
            multisample,
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_shadow"),
                compilation_options: Default::default(),
                targets: &blend_target,
            }),
            multiview_mask: None,
            cache: None,
        });

        let instance_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("instances"),
            size: (MAX_INSTANCES * std::mem::size_of::<Instance>()) as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let shadow_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("shadows"),
            size: (MAX_CARS * 6 * std::mem::size_of::<ShadowVertex>()) as u64,
            usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });

        let (msaa, depth) = Self::targets(&device, &config, view_format, sample_count);
        Ok(Renderer {
            surface,
            device,
            queue,
            config,
            view_format,
            sample_count,
            msaa,
            depth,
            globals,
            globals_bg,
            mesh_pipeline,
            sky_pipeline,
            shadow_pipeline,
            scenery: None,
            car: None,
            instance_buf,
            instances: Vec::with_capacity(MAX_INSTANCES),
            shadow_buf,
            shadow_verts: Vec::with_capacity(MAX_CARS * 6),
            backend,
            encode_srgb,
        })
    }

    fn targets(
        device: &wgpu::Device,
        config: &wgpu::SurfaceConfiguration,
        view_format: wgpu::TextureFormat,
        sample_count: u32,
    ) -> (Option<wgpu::TextureView>, wgpu::TextureView) {
        let size = wgpu::Extent3d {
            width: config.width,
            height: config.height,
            depth_or_array_layers: 1,
        };
        let msaa = (sample_count > 1).then(|| {
            device
                .create_texture(&wgpu::TextureDescriptor {
                    label: Some("msaa"),
                    size,
                    mip_level_count: 1,
                    sample_count,
                    dimension: wgpu::TextureDimension::D2,
                    format: view_format,
                    usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
                    view_formats: &[],
                    texture_binding_view_dimension: None,
                })
                .create_view(&Default::default())
        });
        let depth = device
            .create_texture(&wgpu::TextureDescriptor {
                label: Some("depth"),
                size,
                mip_level_count: 1,
                sample_count,
                dimension: wgpu::TextureDimension::D2,
                format: DEPTH_FORMAT,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
                view_formats: &[],
                texture_binding_view_dimension: None,
            })
            .create_view(&Default::default());
        (msaa, depth)
    }

    pub fn sample_count(&self) -> u32 {
        self.sample_count
    }

    pub fn size(&self) -> (u32, u32) {
        (self.config.width, self.config.height)
    }

    pub fn resize(&mut self, width: u32, height: u32) {
        let max = self.device.limits().max_texture_dimension_2d;
        let (w, h) = (width.clamp(1, max), height.clamp(1, max));
        if (w, h) == (self.config.width, self.config.height) {
            return;
        }
        self.config.width = w;
        self.config.height = h;
        self.surface.configure(&self.device, &self.config);
        let (msaa, depth) = Self::targets(
            &self.device,
            &self.config,
            self.view_format,
            self.sample_count,
        );
        self.msaa = msaa;
        self.depth = depth;
    }

    fn upload(&self, label: &str, vertices: &[Vertex], indices: &[u32]) -> Mesh {
        Mesh {
            vertex: self
                .device
                .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                    label: Some(label),
                    contents: bytemuck::cast_slice(vertices),
                    usage: wgpu::BufferUsages::VERTEX,
                }),
            index: self
                .device
                .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                    label: Some(label),
                    contents: bytemuck::cast_slice(indices),
                    usage: wgpu::BufferUsages::INDEX,
                }),
        }
    }

    /// Uploads the static world once.
    pub fn set_scenery(&mut self, vertices: &[Vertex], indices: &[u32]) {
        self.scenery = if indices.is_empty() {
            None
        } else {
            Some((
                self.upload("scenery", vertices, indices),
                indices.len() as u32,
            ))
        };
    }

    /// Uploads the car: five parts (body, FL, FR, RL, RR) merged.
    pub fn set_car(&mut self, parts: [(&[Vertex], &[u32]); 5]) {
        let mut vertices = Vec::new();
        let mut indices = Vec::new();
        let mut ranges: [std::ops::Range<u32>; 5] = Default::default();
        for (i, (v, ix)) in parts.iter().enumerate() {
            let base = vertices.len() as u32;
            let start = indices.len() as u32;
            vertices.extend_from_slice(v);
            indices.extend(ix.iter().map(|&k| k + base));
            ranges[i] = start..indices.len() as u32;
        }
        if indices.is_empty() {
            self.car = None;
            return;
        }
        let mesh = self.upload("car", &vertices, &indices);
        self.car = Some(CarMesh {
            mesh,
            parts: ranges,
        });
    }

    pub fn render(&mut self, frame: &Frame, cars: &[CarDraw], sun: Vec3) {
        let surface_texture = match self.surface.get_current_texture() {
            wgpu::CurrentSurfaceTexture::Success(t)
            | wgpu::CurrentSurfaceTexture::Suboptimal(t) => t,
            wgpu::CurrentSurfaceTexture::Outdated | wgpu::CurrentSurfaceTexture::Lost => {
                self.surface.configure(&self.device, &self.config);
                return;
            }
            _ => return,
        };
        let view = surface_texture
            .texture
            .create_view(&wgpu::TextureViewDescriptor {
                format: Some(self.view_format),
                ..Default::default()
            });

        // Globals.
        let horizon = [0.70, 0.78, 0.86, 1.0];
        let zenith = [0.18, 0.36, 0.72, 1.0];
        let g = Globals {
            view_proj: frame.view_proj.to_cols_array_2d(),
            inv_view_proj: frame.view_proj.inverse().to_cols_array_2d(),
            camera: [frame.camera.x, frame.camera.y, frame.camera.z, 0.0],
            sun_dir: [sun.x, sun.y, sun.z, 1.0 / 1700.0],
            sun_color: [1.05, 0.98, 0.88, 1.0],
            horizon,
            zenith,
            ground: [0.30, 0.30, 0.24, 1.0],
            output: [if self.encode_srgb { 1.0 } else { 0.0 }, 0.0, 0.0, 0.0],
        };
        self.queue
            .write_buffer(&self.globals, 0, bytemuck::bytes_of(&g));

        // Instances: [scenery identity, bodies, FL, FR, RL, RR].
        let cars = &cars[..cars.len().min(MAX_CARS)];
        let n = cars.len();
        self.instances.clear();
        self.instances.push(Instance {
            model: identity(),
            tint: [1.0; 4],
        });
        for part in 0..5 {
            for car in cars {
                let m = if part == 0 {
                    car.body
                } else {
                    car.wheels[part - 1]
                };
                self.instances.push(Instance {
                    model: m.to_cols_array_2d(),
                    tint: [
                        car.paint[0],
                        car.paint[1],
                        car.paint[2],
                        if car.braking { 1.0 } else { 0.0 },
                    ],
                });
            }
        }
        self.queue
            .write_buffer(&self.instance_buf, 0, bytemuck::cast_slice(&self.instances));

        // Shadow quads.
        self.shadow_verts.clear();
        for (i, car) in cars.iter().enumerate() {
            if i == 0 && !frame.draw_player {
                continue;
            }
            let Some((c, f, r)) = car.shadow else {
                continue;
            };
            let corner = |sf: f32, sr: f32| ShadowVertex {
                position: (c + f * sf + r * sr).to_array(),
                uv: [sr, sf],
            };
            let (a, b, cc, d) = (
                corner(-1.0, -1.0),
                corner(-1.0, 1.0),
                corner(1.0, 1.0),
                corner(1.0, -1.0),
            );
            self.shadow_verts.extend_from_slice(&[a, b, cc, a, cc, d]);
        }
        if !self.shadow_verts.is_empty() {
            self.queue.write_buffer(
                &self.shadow_buf,
                0,
                bytemuck::cast_slice(&self.shadow_verts),
            );
        }

        let mut encoder = self.device.create_command_encoder(&Default::default());
        {
            let (color_view, resolve) = match &self.msaa {
                Some(m) => (m, Some(&view)),
                None => (&view, None),
            };
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("main"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: color_view,
                    depth_slice: None,
                    resolve_target: resolve,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color {
                            r: 0.7,
                            g: 0.78,
                            b: 0.86,
                            a: 1.0,
                        }),
                        store: if resolve.is_some() {
                            wgpu::StoreOp::Discard
                        } else {
                            wgpu::StoreOp::Store
                        },
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &self.depth,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(0.0),
                        store: wgpu::StoreOp::Discard,
                    }),
                    stencil_ops: None,
                }),
                ..Default::default()
            });
            pass.set_bind_group(0, &self.globals_bg, &[]);

            pass.set_pipeline(&self.sky_pipeline);
            pass.draw(0..3, 0..1);

            pass.set_pipeline(&self.mesh_pipeline);
            pass.set_vertex_buffer(1, self.instance_buf.slice(..));
            if let Some((mesh, count)) = &self.scenery {
                pass.set_vertex_buffer(0, mesh.vertex.slice(..));
                pass.set_index_buffer(mesh.index.slice(..), wgpu::IndexFormat::Uint32);
                pass.draw_indexed(0..*count, 0, 0..1);
            }

            if !self.shadow_verts.is_empty() {
                pass.set_pipeline(&self.shadow_pipeline);
                pass.set_vertex_buffer(0, self.shadow_buf.slice(..));
                pass.draw(0..self.shadow_verts.len() as u32, 0..1);
                pass.set_pipeline(&self.mesh_pipeline);
            }

            if let (Some(car), true) = (&self.car, n > 0) {
                pass.set_vertex_buffer(0, car.mesh.vertex.slice(..));
                pass.set_index_buffer(car.mesh.index.slice(..), wgpu::IndexFormat::Uint32);
                // Skip the player (instance 0 of each part) in the bonnet view.
                let first = if frame.draw_player { 0 } else { 1 };
                for (part, range) in car.parts.iter().enumerate() {
                    if range.is_empty() || first >= n {
                        continue;
                    }
                    let base = (1 + part * n) as u32;
                    pass.draw_indexed(range.clone(), 0, base + first as u32..base + n as u32);
                }
            }
        }
        self.queue.submit(Some(encoder.finish()));
        self.queue.present(surface_texture);
    }
}
