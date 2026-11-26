//! Rendu GPU (wgpu) dans une texture affichée par egui, avec MSAA et tampon de profondeur.

use crate::mesh::{Mesh, Texture};
use anyhow::{Result, bail};
use eframe::egui_wgpu::{self, wgpu};
use wgpu::util::DeviceExt;

pub const COLOR_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8UnormSrgb;
const DEPTH_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;

#[repr(C)]
#[derive(Clone, Copy, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
pub struct Uniforms {
    pub view_proj: [[f32; 4]; 4],
    pub model: [[f32; 4]; 4],
    pub cam_pos: [f32; 4],
    pub cam_fwd: [f32; 4],
    pub base_color: [f32; 4],
    pub key: [f32; 4],
    pub fill: [f32; 4],
    pub rim: [f32; 4],
    pub params: [f32; 4],
    pub grid: [f32; 4],
    pub grid2: [f32; 4],
    pub bg_top: [f32; 4],
    pub bg_bot: [f32; 4],
    pub grid_color: [f32; 4],
    pub edge_color: [f32; 4],
    /// Plan de coupe dans le repère du fichier : xyz normale (côté retiré), w décalage ; nul sans coupe.
    pub section: [f32; 4],
    pub section_color: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
struct Vertex {
    pos: [f32; 3],
    normal: [f32; 3],
    color: [u8; 4],
    uv: [f32; 2],
}

struct Target {
    texture: wgpu::Texture,
    size: [u32; 2],
    msaa: Option<wgpu::TextureView>,
    resolve: wgpu::TextureView,
    depth: wgpu::TextureView,
    tex_id: eframe::egui::TextureId,
}

struct GpuMesh {
    vbuf: wgpu::Buffer,
    ibuf: wgpu::Buffer,
    /// Plages d'indices et texture (indice dans `textures`) de chacune.
    parts: Vec<(std::ops::Range<u32>, Option<usize>)>,
    textures: Vec<wgpu::BindGroup>,
    edges: Option<(wgpu::Buffer, u32)>,
}

pub struct Renderer {
    samples: u32,
    bg: wgpu::RenderPipeline,
    mesh_pipe: wgpu::RenderPipeline,
    edge_pipe: wgpu::RenderPipeline,
    grid_pipe: wgpu::RenderPipeline,
    ubuf: wgpu::Buffer,
    bind: wgpu::BindGroup,
    tex_layout: wgpu::BindGroupLayout,
    sampler: wgpu::Sampler,
    /// Texture blanche pour les parties sans texture.
    white: wgpu::BindGroup,
    target: Option<Target>,
    mesh: Option<GpuMesh>,
    last: Option<(Uniforms, [u32; 2], bool, bool, u64)>,
    generation: u64,
    pub pt: crate::pathtrace::PathTracer,
}

pub struct DrawFlags {
    pub edges: bool,
    pub grid: bool,
}

impl Renderer {
    pub fn new(rs: &egui_wgpu::RenderState) -> Self {
        let device = &rs.device;
        let flags = rs.adapter.get_texture_format_features(COLOR_FORMAT).flags;
        let samples = if flags.sample_count_supported(4) {
            4
        } else {
            1
        };

        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("orbite"),
            source: wgpu::ShaderSource::Wgsl(include_str!("shader.wgsl").into()),
        });
        let ubuf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("uniformes"),
            size: std::mem::size_of::<Uniforms>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: None,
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
        let bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: None,
            layout: &layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: ubuf.as_entire_binding(),
            }],
        });
        let tex_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("texture"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });
        let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("texture"),
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: wgpu::AddressMode::Repeat,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Linear,
            anisotropy_clamp: 8,
            ..Default::default()
        });
        let white_tex = Texture {
            width: 1,
            height: 1,
            rgba: vec![255; 4],
            encoded: None,
            pbr: None,
        };
        let white = upload_texture(rs, &tex_layout, &sampler, &white_tex);
        let pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: None,
            bind_group_layouts: &[Some(&layout), Some(&tex_layout)],
            immediate_size: 0,
        });

        let vattrs = wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Unorm8x4, 3 => Float32x2];
        let vlayout = wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<Vertex>() as u64,
            step_mode: wgpu::VertexStepMode::Vertex,
            attributes: &vattrs,
        };

        let make = |vs: &str,
                    fs: &str,
                    buffers: &[Option<wgpu::VertexBufferLayout>],
                    topology: wgpu::PrimitiveTopology,
                    depth_write: bool,
                    compare: wgpu::CompareFunction,
                    blend: Option<wgpu::BlendState>| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(vs),
                layout: Some(&pl),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some(vs),
                    compilation_options: Default::default(),
                    buffers,
                },
                primitive: wgpu::PrimitiveState {
                    topology,
                    cull_mode: None,
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: DEPTH_FORMAT,
                    depth_write_enabled: Some(depth_write),
                    depth_compare: Some(compare),
                    stencil: Default::default(),
                    bias: Default::default(),
                }),
                multisample: wgpu::MultisampleState {
                    count: samples,
                    ..Default::default()
                },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some(fs),
                    compilation_options: Default::default(),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: COLOR_FORMAT,
                        blend,
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                }),
                multiview_mask: None,
                cache: None,
            })
        };
        use wgpu::CompareFunction as C;
        use wgpu::PrimitiveTopology as T;
        let alpha = Some(wgpu::BlendState::ALPHA_BLENDING);
        let bg = make(
            "vs_bg",
            "fs_bg",
            &[],
            T::TriangleList,
            false,
            C::Always,
            None,
        );
        let mesh_pipe = make(
            "vs_mesh",
            "fs_mesh",
            &[Some(vlayout.clone())],
            T::TriangleList,
            true,
            C::Less,
            None,
        );
        let edge_pipe = make(
            "vs_edge",
            "fs_edge",
            &[Some(vlayout)],
            T::LineList,
            false,
            C::LessEqual,
            alpha,
        );
        let grid_pipe = make(
            "vs_grid",
            "fs_grid",
            &[],
            T::TriangleList,
            false,
            C::Less,
            alpha,
        );

        Self {
            samples,
            bg,
            mesh_pipe,
            edge_pipe,
            grid_pipe,
            ubuf,
            bind,
            tex_layout,
            sampler,
            white,
            target: None,
            mesh: None,
            last: None,
            generation: 0,
            pt: crate::pathtrace::PathTracer::new(device, COLOR_FORMAT),
        }
    }

    pub fn set_mesh(&mut self, rs: &egui_wgpu::RenderState, mesh: &Mesh) -> Result<()> {
        let device = &rs.device;
        let max = device.limits().max_buffer_size;
        let vbytes = (mesh.positions.len() * std::mem::size_of::<Vertex>()) as u64;
        let ibytes = (mesh.indices.len() * 4) as u64;
        if vbytes > max || ibytes > max {
            bail!(
                "Modèle trop lourd pour la carte graphique ({} Mo, limite {} Mo)",
                vbytes.max(ibytes) >> 20,
                max >> 20
            );
        }
        let colors = mesh.colors.as_deref();
        let uvs = mesh.uvs.as_deref();
        let verts: Vec<Vertex> = mesh
            .positions
            .iter()
            .zip(&mesh.normals)
            .enumerate()
            .map(|(i, (p, n))| Vertex {
                pos: *p,
                normal: *n,
                color: colors.map(|c| c[i]).unwrap_or(crate::mesh::DEFAULT_COLOR),
                uv: uvs.map(|u| u[i]).unwrap_or_default(),
            })
            .collect();
        let vbuf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("sommets"),
            contents: bytemuck::cast_slice(&verts),
            usage: wgpu::BufferUsages::VERTEX,
        });
        let ibuf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("indices"),
            contents: bytemuck::cast_slice(&mesh.indices),
            usage: wgpu::BufferUsages::INDEX,
        });
        let textures = mesh
            .textures
            .iter()
            .map(|t| upload_texture(rs, &self.tex_layout, &self.sampler, t))
            .collect();
        let mut parts: Vec<_> = mesh
            .parts
            .iter()
            .map(|p| (p.first..p.first + p.count, p.texture))
            .collect();
        if parts.is_empty() {
            parts.push((0..mesh.indices.len() as u32, None));
        }
        self.pt.clear_scene();
        self.mesh = Some(GpuMesh {
            vbuf,
            ibuf,
            parts,
            textures,
            edges: None,
        });
        self.generation += 1;
        Ok(())
    }

    pub fn has_edges(&self) -> bool {
        self.mesh.as_ref().is_some_and(|m| m.edges.is_some())
    }

    pub fn set_edges(&mut self, rs: &egui_wgpu::RenderState, edges: &[u32]) {
        if let Some(m) = &mut self.mesh {
            if (edges.len() * 4) as u64 > rs.device.limits().max_buffer_size {
                return;
            }
            let buf = rs
                .device
                .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                    label: Some("arêtes"),
                    contents: bytemuck::cast_slice(edges),
                    usage: wgpu::BufferUsages::INDEX,
                });
            m.edges = Some((buf, edges.len() as u32));
            self.generation += 1;
        }
    }

    /// Dessine la scène si quelque chose a changé et renvoie la texture egui.
    pub fn render(
        &mut self,
        rs: &egui_wgpu::RenderState,
        size: [u32; 2],
        u: &Uniforms,
        flags: &DrawFlags,
    ) -> eframe::egui::TextureId {
        let size = [size[0].clamp(1, 8192), size[1].clamp(1, 8192)];
        self.ensure_target(rs, size);
        let target = self.target.as_ref().unwrap();
        let key = (*u, size, flags.edges, flags.grid, self.generation);
        if self.last.as_ref() == Some(&key) {
            return target.tex_id;
        }
        self.last = Some(key);

        rs.queue.write_buffer(&self.ubuf, 0, bytemuck::bytes_of(u));
        let mut enc = rs.device.create_command_encoder(&Default::default());
        {
            let (view, resolve) = match &target.msaa {
                Some(m) => (m, Some(&target.resolve)),
                None => (&target.resolve, None),
            };
            let mut pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("scène"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view,
                    depth_slice: None,
                    resolve_target: resolve,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                        // Sans MSAA, on dessine directement dans la texture affichée
                        store: if resolve.is_some() {
                            wgpu::StoreOp::Discard
                        } else {
                            wgpu::StoreOp::Store
                        },
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &target.depth,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Discard,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            pass.set_bind_group(0, &self.bind, &[]);
            pass.set_bind_group(1, &self.white, &[]);
            pass.set_pipeline(&self.bg);
            pass.draw(0..3, 0..1);
            if let Some(m) = &self.mesh {
                pass.set_pipeline(&self.mesh_pipe);
                pass.set_vertex_buffer(0, m.vbuf.slice(..));
                pass.set_index_buffer(m.ibuf.slice(..), wgpu::IndexFormat::Uint32);
                for (range, tex) in &m.parts {
                    let group = tex.and_then(|t| m.textures.get(t)).unwrap_or(&self.white);
                    pass.set_bind_group(1, group, &[]);
                    pass.draw_indexed(range.clone(), 0, 0..1);
                }
                pass.set_bind_group(1, &self.white, &[]);
                if flags.edges
                    && let Some((eb, n)) = &m.edges
                {
                    pass.set_pipeline(&self.edge_pipe);
                    pass.set_index_buffer(eb.slice(..), wgpu::IndexFormat::Uint32);
                    pass.draw_indexed(0..*n, 0, 0..1);
                }
            }
            if flags.grid {
                pass.set_pipeline(&self.grid_pipe);
                pass.draw(0..6, 0..1);
            }
        }
        rs.queue.submit([enc.finish()]);
        target.tex_id
    }

    /// Rendu réaliste : ajoute des échantillons et renvoie la texture egui, et vrai tant
    /// que l'image s'affine.
    pub fn render_real(
        &mut self,
        rs: &egui_wgpu::RenderState,
        p: &crate::pathtrace::Params,
        max: u32,
        budget_ms: f64,
    ) -> (eframe::egui::TextureId, bool) {
        let size = [p.frame[0].clamp(1, 8192), p.frame[1].clamp(1, 8192)];
        self.ensure_target(rs, size);
        // Le rendu rapide devra tout redessiner en revenant
        self.last = None;
        let target = self.target.as_ref().unwrap();
        let mut p = *p;
        p.frame[0] = size[0];
        p.frame[1] = size[1];
        let more = self.pt.render(&rs.device, &rs.queue, &target.resolve, &p, max, budget_ms);
        (target.tex_id, more)
    }

    /// Copie de l'image affichée (pour l'enregistrer en PNG).
    pub fn capture(&self, rs: &egui_wgpu::RenderState) -> Option<image::RgbaImage> {
        let t = self.target.as_ref()?;
        read_texture(&rs.device, &rs.queue, &t.texture, t.size)
    }

    fn ensure_target(&mut self, rs: &egui_wgpu::RenderState, size: [u32; 2]) {
        if self.target.as_ref().is_some_and(|t| t.size == size) {
            return;
        }
        let device = &rs.device;
        let extent = wgpu::Extent3d {
            width: size[0],
            height: size[1],
            depth_or_array_layers: 1,
        };
        let make = |format, samples, usage, view_formats: &[wgpu::TextureFormat]| {
            device.create_texture(&wgpu::TextureDescriptor {
                label: None,
                size: extent,
                mip_level_count: 1,
                sample_count: samples,
                dimension: wgpu::TextureDimension::D2,
                format,
                usage,
                view_formats,
            })
        };
        let tex = |format, samples, usage| {
            make(format, samples, usage, &[]).create_view(&Default::default())
        };
        let ra = wgpu::TextureUsages::RENDER_ATTACHMENT;
        let resolve_tex = make(
            COLOR_FORMAT,
            1,
            ra | wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_SRC,
            &[wgpu::TextureFormat::Rgba8Unorm],
        );
        let resolve = resolve_tex.create_view(&Default::default());
        // egui affiche les valeurs telles quelles : on lui donne la vue non-sRGB (déjà encodée)
        let display = resolve_tex.create_view(&wgpu::TextureViewDescriptor {
            format: Some(wgpu::TextureFormat::Rgba8Unorm),
            ..Default::default()
        });
        let msaa = (self.samples > 1).then(|| tex(COLOR_FORMAT, self.samples, ra));
        let depth = tex(DEPTH_FORMAT, self.samples, ra);
        let mut renderer = rs.renderer.write();
        let tex_id = match &self.target {
            Some(t) => {
                renderer.update_egui_texture_from_wgpu_texture(
                    device,
                    &display,
                    wgpu::FilterMode::Linear,
                    t.tex_id,
                );
                t.tex_id
            }
            None => renderer.register_native_texture(device, &display, wgpu::FilterMode::Linear),
        };
        self.target = Some(Target {
            texture: resolve_tex,
            size,
            msaa,
            resolve,
            depth,
            tex_id,
        });
        self.last = None;
    }
}

/// Envoie une texture sur la carte graphique, avec ses niveaux de mipmap calculés ici.
fn upload_texture(
    rs: &egui_wgpu::RenderState,
    layout: &wgpu::BindGroupLayout,
    sampler: &wgpu::Sampler,
    t: &Texture,
) -> wgpu::BindGroup {
    use image::{RgbaImage, imageops};
    let device = &rs.device;
    let max = device.limits().max_texture_dimension_2d;
    let mut img = RgbaImage::from_raw(t.width, t.height, t.rgba.clone())
        .filter(|_| t.width > 0 && t.height > 0)
        .unwrap_or_else(|| RgbaImage::from_pixel(1, 1, image::Rgba([255; 4])));
    if img.width() > max || img.height() > max {
        let k = max as f32 / img.width().max(img.height()) as f32;
        let (w, h) = ((img.width() as f32 * k) as u32, (img.height() as f32 * k) as u32);
        img = imageops::resize(&img, w.max(1), h.max(1), imageops::FilterType::Triangle);
    }
    let levels = 32 - img.width().max(img.height()).leading_zeros();
    let tex = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("texture du modèle"),
        size: wgpu::Extent3d {
            width: img.width(),
            height: img.height(),
            depth_or_array_layers: 1,
        },
        mip_level_count: levels,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Rgba8UnormSrgb,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    });
    for level in 0..levels {
        if level > 0 {
            let (w, h) = ((img.width() / 2).max(1), (img.height() / 2).max(1));
            img = imageops::resize(&img, w, h, imageops::FilterType::Triangle);
        }
        rs.queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &tex,
                mip_level: level,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            &img,
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(img.width() * 4),
                rows_per_image: Some(img.height()),
            },
            wgpu::Extent3d {
                width: img.width(),
                height: img.height(),
                depth_or_array_layers: 1,
            },
        );
    }
    let view = tex.create_view(&Default::default());
    device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("texture"),
        layout,
        entries: &[
            wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::TextureView(&view),
            },
            wgpu::BindGroupEntry {
                binding: 1,
                resource: wgpu::BindingResource::Sampler(sampler),
            },
        ],
    })
}

/// Copie d'une texture RGBA en mémoire.
pub fn read_texture(device: &wgpu::Device, queue: &wgpu::Queue, texture: &wgpu::Texture, [w, h]: [u32; 2]) -> Option<image::RgbaImage> {
    let row = (w * 4).div_ceil(256) * 256;
    let buf = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("capture"),
        size: row as u64 * h as u64,
        usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
        mapped_at_creation: false,
    });
    let mut enc = device.create_command_encoder(&Default::default());
    enc.copy_texture_to_buffer(
        texture.as_image_copy(),
        wgpu::TexelCopyBufferInfo {
            buffer: &buf,
            layout: wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(row),
                rows_per_image: Some(h),
            },
        },
        wgpu::Extent3d {
            width: w,
            height: h,
            depth_or_array_layers: 1,
        },
    );
    queue.submit([enc.finish()]);
    let slice = buf.slice(..);
    let (tx, rx) = std::sync::mpsc::channel();
    slice.map_async(wgpu::MapMode::Read, move |r| {
        let _ = tx.send(r);
    });
    device.poll(wgpu::PollType::wait_indefinitely()).ok()?;
    rx.recv().ok()?.ok()?;
    let data = slice.get_mapped_range().ok()?;
    let mut px = Vec::with_capacity((w * h * 4) as usize);
    for y in 0..h as usize {
        px.extend_from_slice(&data[y * row as usize..y * row as usize + w as usize * 4]);
    }
    image::RgbaImage::from_raw(w, h, px)
}
