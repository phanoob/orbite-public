//! Rendu réaliste : tracé de chemins sur la carte graphique (shader de calcul) dans un studio
//! photo (trois boîtes à lumière, sol qui se fond dans le fond), affiné image après image.

use crate::bvh::{Bvh, Node};
use crate::mesh::{DEFAULT_COLOR, Mesh, Texture};
use anyhow::{Result, bail};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use eframe::egui_wgpu::wgpu;
use wgpu::util::DeviceExt;

/// Côté maximal des textures envoyées au rendu réaliste.
const MAX_TEXTURE: u32 = 2048;
/// Au-delà, l'affichage réaliste dans la fenêtre se fait sur une copie simplifiée du modèle : la
/// carte graphique va plusieurs fois plus vite (lithophanie de 3 M triangles : 66 ms par passage
/// en 1600 × 1000, 16 ms une fois ramenée à 1 M) et l'écart ne se voit pas à l'écran. Le modèle
/// lui-même, exporté, réparé ou rendu en image, n'est pas touché.
pub const DISPLAY_TRIANGLES: usize = 1_000_000;

/// Scène à envoyer à la carte graphique, préparée dans un fil à part (la BVH prend du temps).
pub struct Scene {
    /// Position + u, normale + v.
    verts: Vec<[f32; 8]>,
    colors: Vec<u32>,
    /// Trois sommets et la texture (`u32::MAX` : aucune), dans l'ordre des feuilles de la BVH.
    tris: Vec<[u32; 4]>,
    nodes: Vec<Node>,
    texels: Vec<u32>,
    /// Début dans `texels`, largeur, hauteur, ligne de la matière (`u32::MAX` : aucune). La ligne
    /// d'une matière contient : carte métal/rugosité, carte de relief, métal, rugosité.
    tex_info: Vec<[u32; 4]>,
    /// Triangles affichés et triangles du modèle, quand l'affichage est allégé.
    pub lightened: Option<(usize, usize)>,
}

impl Scene {
    /// Scène pour la fenêtre : un modèle très lourd est d'abord simplifié (voir `DISPLAY_TRIANGLES`).
    pub fn for_display(mesh: &Mesh) -> Scene {
        let full = mesh.triangle_count();
        if full <= DISPLAY_TRIANGLES {
            return Scene::build(mesh);
        }
        let light = crate::remesh::simplify(mesh, DISPLAY_TRIANGLES);
        let mut s = Scene::build(&light);
        s.lightened = Some((light.triangle_count(), full));
        s
    }

    pub fn build(mesh: &Mesh) -> Scene {
        let bvh = Bvh::build(&mesh.positions, &mesh.indices);
        let uvs = mesh.uvs.as_deref();
        let mut tex_of = vec![u32::MAX; mesh.indices.len() / 3];
        if uvs.is_some() {
            for p in &mesh.parts {
                if let Some(t) = p.texture {
                    tex_of[(p.first / 3) as usize..((p.first + p.count) / 3) as usize].fill(t as u32);
                }
            }
        }
        let mut tris: Vec<[u32; 4]> = bvh
            .tris
            .iter()
            .map(|&t| {
                let i = t as usize * 3;
                let ix = &mesh.indices;
                [ix[i], ix[i + 1], ix[i + 2], tex_of[t as usize]]
            })
            .collect();
        let mut verts: Vec<[f32; 8]> = mesh
            .positions
            .iter()
            .zip(&mesh.normals)
            .enumerate()
            .map(|(i, (p, n))| {
                let uv = uvs.map_or([0.0; 2], |u| u[i]);
                [p[0], p[1], p[2], uv[0], n[0], n[1], n[2], uv[1]]
            })
            .collect();
        // Les tampons de la carte graphique ne peuvent pas être vides
        if tris.is_empty() {
            tris.push([0, 0, 0, u32::MAX]);
        }
        if verts.is_empty() {
            verts.push([0.0; 8]);
        }
        let colors = match &mesh.colors {
            Some(c) => c.iter().map(|c| u32::from_le_bytes(*c)).collect(),
            None => vec![u32::from_le_bytes(DEFAULT_COLOR)],
        };
        let mut texels = Vec::new();
        let mut tex_info = Vec::new();
        let add = |t: &Texture, texels: &mut Vec<u32>, tex_info: &mut Vec<[u32; 4]>| {
            use image::{RgbaImage, imageops};
            let mut img = RgbaImage::from_raw(t.width, t.height, t.rgba.clone())
                .filter(|_| t.width > 0 && t.height > 0)
                .unwrap_or_else(|| RgbaImage::from_pixel(1, 1, image::Rgba([255; 4])));
            if img.width().max(img.height()) > MAX_TEXTURE {
                let k = MAX_TEXTURE as f32 / img.width().max(img.height()) as f32;
                let (w, h) = ((img.width() as f32 * k) as u32, (img.height() as f32 * k) as u32);
                img = imageops::resize(&img, w.max(1), h.max(1), imageops::FilterType::Triangle);
            }
            tex_info.push([texels.len() as u32, img.width(), img.height(), u32::MAX]);
            texels.extend(img.pixels().map(|p| u32::from_le_bytes(p.0)));
            tex_info.len() as u32 - 1
        };
        for t in &mesh.textures {
            add(t, &mut texels, &mut tex_info);
        }
        // Les matières après les textures : l'indice d'une texture reste celui de `mesh.textures`
        for (i, t) in mesh.textures.iter().enumerate() {
            let Some(pbr) = &t.pbr else { continue };
            let mut row = |map: &Option<Arc<Texture>>| {
                map.as_ref().map_or(u32::MAX, |m| add(m, &mut texels, &mut tex_info))
            };
            let (mr, normal) = (row(&pbr.metal_rough), row(&pbr.normal));
            tex_info.push([mr, normal, pbr.metal.to_bits(), pbr.rough.to_bits()]);
            tex_info[i][3] = tex_info.len() as u32 - 1;
        }
        if texels.is_empty() {
            texels.push(u32::MAX);
            tex_info.push([0, 1, 1, u32::MAX]);
        }
        Scene {
            verts,
            colors,
            tris,
            nodes: bvh.nodes,
            texels,
            tex_info,
            lightened: None,
        }
    }
}

/// Paramètres du rendu, dans le repère monde (Y vers le haut).
#[repr(C)]
#[derive(Clone, Copy, PartialEq, bytemuck::Pod, bytemuck::Zeroable)]
pub struct Params {
    pub inv_view_proj: [[f32; 4]; 4],
    pub model: [[f32; 4]; 4],
    pub inv_model: [[f32; 4]; 4],
    /// w : 1 si orthographique.
    pub cam_pos: [f32; 4],
    /// Linéaire ; w : 1 pour les couleurs et textures du fichier.
    pub base_color: [f32; 4],
    /// x : facettes, y : brillance, z : exposition, w : albédo du sol.
    pub look: [f32; 4],
    /// x, z : centre ; y : hauteur du sol ; w : rayon du modèle.
    pub floor: [f32; 4],
    pub bg_top: [f32; 4],
    pub bg_bot: [f32; 4],
    /// Boîtes à lumière : direction (vers la lumière), w : éclairement.
    pub key: [f32; 4],
    pub fill: [f32; 4],
    pub rim: [f32; 4],
    /// Métal, translucidité, indice de réfraction, veines de bois.
    pub mat: [f32; 4],
    /// x : opacité par unité du modèle, y : axe du bois (0 X, 1 Y, 2 Z), z : matières du fichier.
    pub medium: [f32; 4],
    /// Contre-jour : direction de la lumière vue depuis la caméra, w : intensité (0 : aucun).
    pub back: [f32; 4],
    /// Largeur, hauteur, échantillons déjà faits, échantillons de ce passage.
    pub frame: [u32; 4],
    /// Première ligne et fin de la bande tracée, échelle de l'aperçu écrit (0 : image pleine) et
    /// échelle de l'aperçu montré sous les lignes pas encore tracées (0 : aucun). Rempli par
    /// `PathTracer::render` ; zéro ailleurs.
    pub tile: [u32; 4],
}

/// Travail confié à la carte graphique à chaque image de l'interface, en millisecondes. Entre deux
/// envois, Windows et les autres programmes reprennent la main : même un modèle très lourd ne
/// fige plus l'écran, il s'affine simplement plus lentement.
pub const BUDGET_MS: f64 = 10.0;
/// Coût supposé d'un échantillon pour un pixel (ms) tant que rien n'est mesuré : celui d'une
/// lithophanie lourde, pour que la toute première image tienne dans le budget.
const FIRST_COST: f64 = 5e-5;
/// Aperçu au plus 8 fois moins fin que l'écran.
const MAX_SCALE: u32 = 8;

pub struct PathTracer {
    trace: wgpu::ComputePipeline,
    blit: wgpu::RenderPipeline,
    layout: wgpu::BindGroupLayout,
    ubuf: wgpu::Buffer,
    scene: Option<Vec<wgpu::Buffer>>,
    /// Accumulation à pleine résolution, aperçu (même taille, lu en plus petit), et leur taille.
    accum: Option<(wgpu::Buffer, wgpu::Buffer, [u32; 2])>,
    bind: Option<wgpu::BindGroup>,
    last: Option<Params>,
    /// Échantillons accumulés par pixel (passages complets sur toute l'image).
    pub samples: u32,
    /// Ligne où reprend le passage en cours.
    row: u32,
    /// Échelle de l'aperçu montré là où le passage n'est pas encore arrivé.
    preview: u32,
    /// Coût moyen d'un échantillon pour un pixel, en millisecondes, mesuré sur toute l'image.
    cost: Option<f64>,
    /// Coût d'un échantillon pour chaque ligne de l'image pleine (ms ; négatif : pas encore
    /// mesuré). Le fond ne coûte presque rien, les lignes qui traversent le modèle beaucoup plus :
    /// les bandes sont taillées ligne par ligne pour tenir dans le budget.
    row_cost: Vec<f64>,
    gauge: Gauge,
    /// Triangles affichés et triangles du modèle, quand la scène est une copie allégée.
    pub lightened: Option<(usize, usize)>,
}

/// Contenu d'un envoi : lignes de l'image pleine (aucune pour un aperçu), échantillons par
/// pixel, pixels × échantillons, et durée prévue (ms).
struct Work {
    rows: std::ops::Range<u32>,
    batch: u32,
    units: f64,
    planned: f64,
}

enum Status {
    /// Le dernier envoi tourne encore sur la carte graphique.
    Busy,
    Idle,
    /// Il vient de finir : son contenu et sa durée (ms).
    Done(Work, f64),
}

/// Dernier envoi à la carte graphique : fini ou non, et combien de temps il a pris.
struct Gauge {
    pending: Option<(Work, std::time::Instant)>,
    done: Arc<std::sync::Mutex<Option<std::time::Instant>>>,
    /// Horodatage sur la carte elle-même, quand elle le permet : requêtes, tampon de résolution,
    /// tampon lu par le processeur, et drapeau « lu ».
    stamps: Option<(wgpu::QuerySet, wgpu::Buffer, wgpu::Buffer, Arc<AtomicBool>)>,
}

impl Gauge {
    fn new(device: &wgpu::Device) -> Self {
        let stamps = device.features().contains(wgpu::Features::TIMESTAMP_QUERY).then(|| {
            let set = device.create_query_set(&wgpu::QuerySetDescriptor {
                label: Some("durée du tracé"),
                ty: wgpu::QueryType::Timestamp,
                count: 2,
            });
            let buffer = |usage| {
                device.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("durée du tracé"),
                    size: 16,
                    usage,
                    mapped_at_creation: false,
                })
            };
            let resolve = buffer(wgpu::BufferUsages::QUERY_RESOLVE | wgpu::BufferUsages::COPY_SRC);
            let read = buffer(wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST);
            (set, resolve, read, Arc::new(AtomicBool::new(false)))
        });
        Self { pending: None, done: Default::default(), stamps }
    }

    fn status(&mut self, device: &wgpu::Device, queue: &wgpu::Queue) -> Status {
        if self.pending.is_none() {
            return Status::Idle;
        }
        let _ = device.poll(wgpu::PollType::Poll);
        let Some(end) = *self.done.lock().unwrap() else { return Status::Busy };
        let mut gpu_ms = None;
        if let Some((_, _, read, mapped)) = &self.stamps {
            if !mapped.load(Ordering::Acquire) {
                return Status::Busy;
            }
            if let Ok(data) = read.slice(..).get_mapped_range() {
                let t = |i: usize| u64::from_le_bytes(data[i * 8..i * 8 + 8].try_into().unwrap());
                let (a, b) = (t(0), t(1));
                gpu_ms = (b > a).then(|| (b - a) as f64 * queue.get_timestamp_period() as f64 * 1e-6);
            }
            read.unmap();
            mapped.store(false, Ordering::Release);
        }
        let (work, start) = self.pending.take().unwrap();
        let wall = (end - start).as_secs_f64() * 1e3;
        if std::env::var_os("ORBITE_TEMPS").is_some() {
            eprintln!(
                "envoi : {} lignes × {} échantillons, prévu {:.1} ms, carte {gpu_ms:.1?} ms, horloge {wall:.1} ms",
                work.rows.len(),
                work.batch,
                work.planned
            );
        }
        // Sans horodatage, l'horloge ne voit pas en dessous d'une image de l'écran : on ne croit
        // qu'un dépassement net, sinon on tente un peu plus de travail.
        let ms = gpu_ms.unwrap_or(if wall > 2.5 * BUDGET_MS { wall } else { 0.8 * work.planned });
        Status::Done(work, ms)
    }

    fn sent(&mut self, queue: &wgpu::Queue, work: Work) {
        *self.done.lock().unwrap() = None;
        let done = self.done.clone();
        queue.on_submitted_work_done(move || *done.lock().unwrap() = Some(std::time::Instant::now()));
        if let Some((_, _, read, mapped)) = &self.stamps {
            let mapped = mapped.clone();
            read.slice(..).map_async(wgpu::MapMode::Read, move |r| mapped.store(r.is_ok(), Ordering::Release));
        }
        self.pending = Some((work, std::time::Instant::now()));
    }
}

impl PathTracer {
    pub fn new(device: &wgpu::Device, color_format: wgpu::TextureFormat) -> Self {
        let shader = device.create_shader_module(wgpu::include_wgsl!("pathtrace.wgsl"));
        let storage = |binding, read_only| wgpu::BindGroupLayoutEntry {
            binding,
            visibility: wgpu::ShaderStages::COMPUTE | wgpu::ShaderStages::FRAGMENT,
            ty: wgpu::BindingType::Buffer {
                ty: wgpu::BufferBindingType::Storage { read_only },
                has_dynamic_offset: false,
                min_binding_size: None,
            },
            count: None,
        };
        let mut entries = vec![wgpu::BindGroupLayoutEntry {
            binding: 0,
            visibility: wgpu::ShaderStages::COMPUTE | wgpu::ShaderStages::FRAGMENT,
            ty: wgpu::BindingType::Buffer {
                ty: wgpu::BufferBindingType::Uniform,
                has_dynamic_offset: false,
                min_binding_size: None,
            },
            count: None,
        }];
        entries.extend((1..7).map(|b| storage(b, true)));
        entries.push(storage(7, false));
        entries.push(storage(8, false));
        let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("rendu réaliste"),
            entries: &entries,
        });
        let pipe_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: None,
            bind_group_layouts: &[Some(&layout)],
            immediate_size: 0,
        });
        let trace = device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some("tracé de chemins"),
            layout: Some(&pipe_layout),
            module: &shader,
            entry_point: Some("trace"),
            compilation_options: Default::default(),
            cache: None,
        });
        let blit = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("affichage du rendu réaliste"),
            layout: Some(&pipe_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_blit"),
                compilation_options: Default::default(),
                buffers: &[],
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_blit"),
                compilation_options: Default::default(),
                targets: &[Some(color_format.into())],
            }),
            primitive: Default::default(),
            depth_stencil: None,
            multisample: Default::default(),
            multiview_mask: None,
            cache: None,
        });
        let ubuf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("paramètres du rendu réaliste"),
            size: std::mem::size_of::<Params>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        Self {
            trace,
            blit,
            layout,
            ubuf,
            scene: None,
            accum: None,
            bind: None,
            last: None,
            samples: 0,
            row: 0,
            preview: 0,
            cost: None,
            row_cost: Vec::new(),
            gauge: Gauge::new(device),
            lightened: None,
        }
    }

    pub fn has_scene(&self) -> bool {
        self.scene.is_some()
    }

    pub fn clear_scene(&mut self) {
        self.scene = None;
        self.lightened = None;
        self.bind = None;
        self.last = None;
    }

    pub fn set_scene(&mut self, device: &wgpu::Device, s: &Scene) -> Result<()> {
        let limit = device.limits().max_storage_buffer_binding_size;
        let parts: [&[u8]; 6] = [
            bytemuck::cast_slice(&s.verts),
            bytemuck::cast_slice(&s.colors),
            bytemuck::cast_slice(&s.tris),
            bytemuck::cast_slice(&s.nodes),
            bytemuck::cast_slice(&s.texels),
            bytemuck::cast_slice(&s.tex_info),
        ];
        if let Some(big) = parts.iter().map(|p| p.len() as u64).find(|&n| n > limit) {
            bail!(
                "modèle trop lourd pour le rendu réaliste ({} Mo, limite {} Mo)",
                big >> 20,
                limit >> 20
            );
        }
        self.scene = Some(
            parts
                .iter()
                .map(|data| {
                    device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                        label: Some("scène du rendu réaliste"),
                        contents: data,
                        usage: wgpu::BufferUsages::STORAGE,
                    })
                })
                .collect(),
        );
        self.bind = None;
        self.last = None;
        self.lightened = s.lightened;
        self.row_cost.fill(-1.0);
        Ok(())
    }

    /// Ajoute des échantillons (jusqu'à `max`) et dessine l'image dans `target`, sans confier
    /// plus de `budget_ms` de travail à la carte graphique ni empiler les envois : tant que le
    /// précédent n'est pas fini, rien n'est envoyé. Après un changement de vue, un aperçu à
    /// résolution réduite s'affiche d'abord ; l'image pleine le remplace bande par bande.
    /// Renvoie vrai tant que l'image s'affine.
    pub fn render(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        target: &wgpu::TextureView,
        p: &Params,
        max: u32,
        budget_ms: f64,
    ) -> bool {
        if self.scene.is_none() {
            return false;
        }
        match self.gauge.status(device, queue) {
            Status::Busy => return true,
            Status::Idle => {}
            Status::Done(work, ms) => self.learn(work, ms),
        }
        let Some(scene) = &self.scene else { return false };
        let size = [p.frame[0], p.frame[1]];
        if self.accum.as_ref().is_none_or(|a| a.2 != size) {
            let buf = |label| {
                device.create_buffer(&wgpu::BufferDescriptor {
                    label: Some(label),
                    size: (size[0] as u64 * size[1] as u64 * 16).max(16),
                    usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                })
            };
            self.accum = Some((buf("accumulation"), buf("aperçu"), size));
            self.row_cost = vec![-1.0; size[1] as usize];
            self.bind = None;
            self.last = None;
        }
        let (accum, preview, _) = self.accum.as_ref().unwrap();
        if self.bind.is_none() {
            let mut entries = vec![wgpu::BindGroupEntry {
                binding: 0,
                resource: self.ubuf.as_entire_binding(),
            }];
            for (i, b) in scene.iter().enumerate() {
                entries.push(wgpu::BindGroupEntry {
                    binding: i as u32 + 1,
                    resource: b.as_entire_binding(),
                });
            }
            entries.push(wgpu::BindGroupEntry {
                binding: 7,
                resource: accum.as_entire_binding(),
            });
            entries.push(wgpu::BindGroupEntry {
                binding: 8,
                resource: preview.as_entire_binding(),
            });
            self.bind = Some(device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("rendu réaliste"),
                layout: &self.layout,
                entries: &entries,
            }));
        }
        let fresh = self.last.as_ref() != Some(p);
        if budget_ms <= 0.0 || (!fresh && self.samples >= max) {
            return false;
        }
        let [w, h] = size;
        let cost = self.cost.unwrap_or(FIRST_COST);
        let row_ms = |r: u32| match self.row_cost[r as usize] {
            c if c >= 0.0 => c,
            _ => w as f64 * cost,
        };
        let full_ms: f64 = (0..h).map(row_ms).sum();
        let mut enc = device.create_command_encoder(&Default::default());
        let mut u = *p;
        let (groups, work);
        if fresh {
            // Tout changement de vue ou de réglage repart de zéro, avec un aperçu qui tient dans
            // le budget : c'est lui qu'on voit pendant que la caméra bouge.
            self.last = Some(*p);
            self.samples = 0;
            self.row = 0;
            enc.clear_buffer(accum, 0, None);
            let s = ((full_ms / budget_ms).sqrt().ceil() as u32).clamp(1, MAX_SCALE);
            let (pw, ph) = (w.div_ceil(s), h.div_ceil(s));
            self.preview = s;
            u.frame = [w, h, 0, 1];
            u.tile = [0, ph, s, s];
            groups = [pw.div_ceil(8), ph.div_ceil(8)];
            let units = pw as f64 * ph as f64;
            work = Work { rows: 0..0, batch: 1, units, planned: full_ms / (s * s) as f64 };
        } else {
            // Plusieurs échantillons de toute l'image si le budget le permet, sinon une bande de
            // lignes dont le coût prévu tient dans le budget
            let batch = if self.row == 0 { ((budget_ms / full_ms) as u32).clamp(1, 16).min(max - self.samples) } else { 1 };
            let (start, mut end, mut planned) = (self.row, self.row, 0.0);
            while end < h {
                let c = row_ms(end) * batch as f64;
                if end > start && planned + c > budget_ms {
                    break;
                }
                planned += c;
                end += 1;
            }
            u.frame = [w, h, self.samples, batch];
            u.tile = [start, end, 0, self.preview];
            groups = [w.div_ceil(8), (end - start).div_ceil(8)];
            let units = w as f64 * (end - start) as f64 * batch as f64;
            work = Work { rows: start..end, batch, units, planned };
            self.row = end;
            if self.row >= h {
                self.row = 0;
                self.samples += batch;
            }
        }
        queue.write_buffer(&self.ubuf, 0, bytemuck::bytes_of(&u));
        let bind = self.bind.as_ref().unwrap();
        {
            let stamps = self.gauge.stamps.as_ref().map(|(set, ..)| wgpu::ComputePassTimestampWrites {
                query_set: set,
                beginning_of_pass_write_index: Some(0),
                end_of_pass_write_index: Some(1),
            });
            let mut pass = enc.begin_compute_pass(&wgpu::ComputePassDescriptor {
                label: Some("tracé de chemins"),
                timestamp_writes: stamps,
            });
            pass.set_pipeline(&self.trace);
            pass.set_bind_group(0, bind, &[]);
            pass.dispatch_workgroups(groups[0], groups[1], 1);
        }
        if let Some((set, resolve, read, _)) = &self.gauge.stamps {
            enc.resolve_query_set(set, 0..2, resolve, 0);
            enc.copy_buffer_to_buffer(resolve, 0, read, 0, 16);
        }
        {
            let mut pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("affichage du rendu réaliste"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: target,
                    depth_slice: None,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: None,
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            pass.set_pipeline(&self.blit);
            pass.set_bind_group(0, bind, &[]);
            pass.draw(0..3, 0..1);
        }
        queue.submit([enc.finish()]);
        self.gauge.sent(queue, work);
        self.samples < max
    }

    /// Retient la durée d'un envoi fini : coût moyen d'un pixel, et coût de chaque ligne tracée.
    fn learn(&mut self, work: Work, ms: f64) {
        let rows = work.rows.len();
        if rows == 0 || rows == self.row_cost.len() {
            let per = ms / work.units.max(1.0);
            self.cost = Some(self.cost.map_or(per, |c| 0.5 * (c + per)));
        }
        // L'aperçu dit si la nouvelle vue ou la nouvelle matière coûte plus ou moins que prévu :
        // les lignes déjà mesurées suivent dans la même proportion.
        if rows == 0 && work.planned > 0.0 {
            let k = ms / work.planned;
            self.row_cost.iter_mut().filter(|c| **c >= 0.0).for_each(|c| *c *= k);
        }
        if rows > 0 && work.rows.end as usize <= self.row_cost.len() {
            let per_row = ms / (work.batch as f64 * rows as f64);
            self.row_cost[work.rows.start as usize..work.rows.end as usize].fill(per_row);
        }
    }
}
