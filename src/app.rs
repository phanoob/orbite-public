//! Interface : barre d'outils, vue 3D, panneau de réglages, export.

use crate::camera::{Camera, View};
use crate::components::{Components, View as ComponentView};
use crate::diagnostics::{self, Kind};
use crate::export::{self, Format};
use crate::import;
use crate::lithophane;
use crate::showcase;
use crate::mesh::{Model, UpAxis};
use crate::measure::Measure;
use crate::pathtrace;
use crate::remesh;
use crate::repair;
use crate::render::{COLOR_FORMAT, DrawFlags, Renderer, Uniforms, read_texture};
use crate::theme;
use anyhow::Result;
use eframe::egui::{self, Align2, Color32, CornerRadius, RichText, Sense, Stroke, vec2};
use glam::{Mat4, Vec3};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::mpsc::{Receiver, channel};

mod batch;
mod hollow;
mod text;
mod laser;
mod leave;
mod slicer;
mod cleanup;
mod print;
mod cut;
mod unite;
#[cfg(test)]
mod tests;

#[derive(Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Shading {
    Auto,
    Smooth,
    Flat,
}

#[derive(Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Backdrop {
    Graphite,
    Studio,
    Light,
}

#[derive(Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Tab {
    Model,
    Retouch,
    Look,
    Lithophane,
    Laser,
    Cut,
    Print,
    Help,
}

#[derive(Clone, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct Settings {
    shading: Shading,
    edges: bool,
    grid: bool,
    ortho: bool,
    backdrop: Backdrop,
    color: [u8; 3],
    file_colors: bool,
    exposure: f32,
    gloss: f32,
    metal: f32,
    transmission: f32,
    ior: f32,
    /// Opacité d'une matière translucide, par millimètre traversé.
    density: f32,
    /// Lumière diffusée dans une matière translucide : 0 limpide comme le verre, 1 laiteuse comme
    /// une lithophanie.
    scatter: f32,
    wood: bool,
    backlit: bool,
    litho: lithophane::Params,
    /// Cadre (sa propre boîte) montré autour des lithophanies, jamais exporté.
    showcase: Option<PathBuf>,
    show_showcase: bool,
    up: Option<UpAxis>,
    quick_export: bool,
    last_format: Format,
    last_dir: Option<PathBuf>,
    show_info: bool,
    show_panel: bool,
    tab: Tab,
    realistic: bool,
    max_samples: u32,
    simplify_pct: f32,
    remesh_faces: usize,
    keep_sharp: bool,
    crease: f32,
    keep_ratio: bool,
    remove_small: bool,
    hollow: hollow::HollowSettings,
    text: text::TextSettings,
    laser: laser::LaserSettings,
    slicer: slicer::SlicerSettings,
    cleanup: crate::cleanup::Params,
    cut: crate::cut::Params,
    print: crate::cost::PrintSettings,
    /// Imprimante choisie dans la liste (son volume peut avoir été retouché ensuite).
    printer: String,
    /// Épaisseur minimale de la carte des parois (mm).
    thin_mm: f32,
    /// Écart entre les pièces rangées sur le plateau (mm).
    plate_gap_mm: f32,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            shading: Shading::Auto,
            edges: false,
            grid: true,
            ortho: false,
            backdrop: Backdrop::Graphite,
            color: [178, 183, 194],
            file_colors: true,
            exposure: 1.0,
            gloss: 0.45,
            metal: 0.0,
            transmission: 0.0,
            ior: 1.5,
            density: 0.0,
            scatter: 0.0,
            wood: false,
            backlit: false,
            litho: Default::default(),
            showcase: None,
            show_showcase: true,
            up: None,
            quick_export: false,
            last_format: Format::StlBinary,
            last_dir: None,
            show_info: true,
            show_panel: false,
            tab: Tab::Model,
            realistic: false,
            max_samples: 512,
            simplify_pct: 50.0,
            remesh_faces: 5000,
            keep_sharp: true,
            crease: 35.0,
            keep_ratio: true,
            remove_small: true,
            hollow: Default::default(),
            text: Default::default(),
            laser: Default::default(),
            slicer: Default::default(),
            cleanup: Default::default(),
            cut: Default::default(),
            print: Default::default(),
            printer: crate::printers::DEFAULT.to_string(),
            thin_mm: 0.8,
            plate_gap_mm: 5.0,
        }
    }
}

/// Cadrage d'un modèle : repère monde, centre, rayon, sol.
fn scene_of(m: &Model, up: UpAxis) -> Scene {
    scene_around(m.stats.min, m.stats.max, up)
}

/// Scène qui cadre une boîte (unités du fichier).
fn scene_around(mn: Vec3, mx: Vec3, up: UpAxis) -> Scene {
    let model_mat = match up {
        UpAxis::Y => Mat4::IDENTITY,
        UpAxis::Z => Mat4::from_rotation_x(-std::f32::consts::FRAC_PI_2),
    };
    let mut wmin = Vec3::splat(f32::MAX);
    let mut wmax = Vec3::splat(f32::MIN);
    for i in 0..8 {
        let c = Vec3::new(
            if i & 1 == 0 { mn.x } else { mx.x },
            if i & 2 == 0 { mn.y } else { mx.y },
            if i & 4 == 0 { mn.z } else { mx.z },
        );
        let w = model_mat.transform_point3(c);
        wmin = wmin.min(w);
        wmax = wmax.max(w);
    }
    let center = (wmin + wmax) * 0.5;
    let radius = ((wmax - wmin).length() * 0.5).max(1e-4);
    let raw = radius / 4.0;
    let p10 = 10f32.powf(raw.log10().floor());
    let cell = [1.0, 2.0, 5.0, 10.0]
        .iter()
        .map(|k| k * p10)
        .rfind(|v| *v <= raw)
        .unwrap_or(p10);
    Scene {
        model_mat,
        center,
        radius,
        floor: wmin.y,
        half: [(wmax.x - wmin.x) * 0.5, (wmax.z - wmin.z) * 0.5],
        cell,
    }
}

/// Ce qu'il faut pour cadrer et éclairer une image, avec ou sans fenêtre.
struct Stage<'a> {
    s: &'a Settings,
    camera: &'a Camera,
    scene: Option<Scene>,
    has_colors: bool,
    component_colors: bool,
    flat: bool,
    unit_mm: f32,
    /// Plan de coupe de l'affichage (voir `Uniforms::section`).
    section: [f32; 4],
}

impl Stage<'_> {
    fn uniforms(&self, aspect: f32) -> Uniforms {
        let cam = &self.camera;
        let view = cam.view();
        let proj = cam.proj(aspect);
        let (fwd, right, up) = cam.basis();
        let eye = cam.eye();
        let sc = self.scene.unwrap_or(Scene {
            model_mat: Mat4::IDENTITY,
            center: Vec3::ZERO,
            radius: 1.0,
            floor: 0.0,
            half: [0.5, 0.5],
            cell: 0.1,
        });
        let key = (-fwd * 0.55 + up * 0.75 - right * 0.45).normalize();
        let fill = (right * 0.85 - fwd * 0.35 - up * 0.15).normalize();
        let rim = (fwd * 0.9 + up * 0.45 + right * 0.2).normalize();
        let (bg_top, bg_bot, grid_col, grid_a, edge) = match self.s.backdrop {
            Backdrop::Graphite => (
                [0x2a, 0x2e, 0x37],
                [0x10, 0x12, 0x16],
                [0x9a, 0xa4, 0xb8],
                0.4,
                [10, 12, 16, 150],
            ),
            Backdrop::Studio => (
                [0x4a, 0x4f, 0x5c],
                [0x1d, 0x1f, 0x26],
                [0xc4, 0xcb, 0xd8],
                0.45,
                [12, 14, 20, 140],
            ),
            Backdrop::Light => (
                [0xf4, 0xf5, 0xf8],
                [0xc9, 0xcd, 0xd6],
                [0x55, 0x5d, 0x6e],
                0.55,
                [30, 34, 44, 130],
            ),
        };
        let has_colors = self.has_colors;
        let c = self.s.color;
        Uniforms {
            view_proj: (proj * view).to_cols_array_2d(),
            model: sc.model_mat.to_cols_array_2d(),
            cam_pos: [eye.x, eye.y, eye.z, if cam.ortho { 1.0 } else { 0.0 }],
            cam_fwd: [fwd.x, fwd.y, fwd.z, sc.radius],
            base_color: [lin(c[0]), lin(c[1]), lin(c[2]), 1.0],
            key: [key.x, key.y, key.z, 1.0],
            fill: [fill.x, fill.y, fill.z, 0.38],
            rim: [rim.x, rim.y, rim.z, 0.55],
            params: [
                if self.flat { 1.0 } else { 0.0 },
                if self.component_colors || (has_colors && self.s.file_colors) {
                    1.0
                } else {
                    0.0
                },
                self.s.exposure,
                self.s.gloss,
            ],
            grid: [sc.center.x, sc.floor, sc.center.z, sc.cell],
            grid2: [sc.radius * 5.0, grid_a, sc.half[0], sc.half[1]],
            bg_top: [lin(bg_top[0]), lin(bg_top[1]), lin(bg_top[2]), 1.0],
            bg_bot: [lin(bg_bot[0]), lin(bg_bot[1]), lin(bg_bot[2]), 1.0],
            grid_color: [lin(grid_col[0]), lin(grid_col[1]), lin(grid_col[2]), 1.0],
            edge_color: [
                lin(edge[0]),
                lin(edge[1]),
                lin(edge[2]),
                edge[3] as f32 / 255.0,
            ],
            section: self.section,
            section_color: [lin(214), lin(96), lin(78), 1.0],
        }
    }

    /// Paramètres du rendu réaliste : même caméra, studio éclairé depuis l'avant-gauche.
    fn pt_params(&self, aspect: f32, size: [u32; 2]) -> pathtrace::Params {
        let u = self.uniforms(aspect);
        let cam = &self.camera;
        let (fwd, _, _) = cam.basis();
        let flat_fwd = Vec3::new(fwd.x, 0.0, fwd.z).normalize_or(Vec3::NEG_Z);
        let side = flat_fwd.cross(Vec3::Y);
        let light = |v: Vec3, w: f32| {
            let v = v.normalize();
            [v.x, v.y, v.z, w]
        };
        let sc = self.scene;
        let model = sc.map_or(Mat4::IDENTITY, |s| s.model_mat);
        let floor_albedo = match self.s.backdrop {
            Backdrop::Graphite => 0.16,
            Backdrop::Studio => 0.3,
            Backdrop::Light => 0.75,
        };
        let has_colors = self.has_colors;
        let mut base = u.base_color;
        base[3] = if has_colors && self.s.file_colors { 1.0 } else { 0.0 };
        let view_proj = Mat4::from_cols_array_2d(&u.view_proj);
        // Contre-jour : le studio s'éteint, la lumière vient de derrière la pièce
        let (dim, back) = if self.s.backlit { (0.12, 3.0) } else { (1.0, 0.0) };
        let dark = |c: [f32; 4]| if self.s.backlit { [c[0] * 0.1, c[1] * 0.1, c[2] * 0.1, c[3]] } else { c };
        // Les fibres du bois suivent la plus grande longueur de la pièce
        let wood_axis = sc.map_or(1.0, |s| {
            let e = [s.half[0], s.center.y - s.floor, s.half[1]];
            (0..3).fold(0, |b, i| if e[i] > e[b] { i } else { b }) as f32
        });
        pathtrace::Params {
            inv_view_proj: view_proj.inverse().to_cols_array_2d(),
            model: model.to_cols_array_2d(),
            inv_model: model.inverse().to_cols_array_2d(),
            cam_pos: u.cam_pos,
            base_color: base,
            look: [u.params[0], self.s.gloss, self.s.exposure, floor_albedo],
            floor: [u.grid[0], u.grid[1], u.grid[2], u.cam_fwd[3]],
            bg_top: dark(u.bg_top),
            bg_bot: dark(u.bg_bot),
            key: light(-flat_fwd * 0.6 + Vec3::Y * 0.95 - side * 0.55, 2.8 * dim),
            fill: light(side * 0.9 - flat_fwd * 0.4 + Vec3::Y * 0.35, 0.9 * dim),
            rim: light(flat_fwd * 0.85 + Vec3::Y * 0.6 + side * 0.25, 1.6 * dim),
            mat: [self.s.metal, self.s.transmission, self.s.ior, if self.s.wood { 1.0 } else { 0.0 }],
            medium: [
                self.s.density * self.unit_mm,
                wood_axis,
                if self.s.file_colors { 1.0 } else { 0.0 },
                self.s.scatter,
            ],
            back: [fwd.x, fwd.y, fwd.z, back],
            frame: [size[0], size[1], 0, 0],
            tile: [0; 4],
        }
    }
}

/// Rendu réaliste sans fenêtre, pour la ligne de commande et le serveur MCP.
pub struct RenderJob {
    pub preset: Option<Preset>,
    pub samples: u32,
    pub size: [u32; 2],
    pub backlit: bool,
    pub view: View,
    /// Lacet et hauteur en radians, à la place de `view`.
    pub angles: Option<[f32; 2]>,
    /// Point à cadrer et rayon, dans les unités du fichier, à la place du modèle entier.
    pub focus: Option<(Vec3, f32)>,
}

pub fn render_file(model: &Model, job: &RenderJob) -> Result<image::RgbaImage> {
    use eframe::egui_wgpu::wgpu;
    let mut s = Settings { backdrop: Backdrop::Studio, ..Default::default() };
    if let Some(p) = job.preset {
        p.apply(&mut s);
        if p == Preset::Lithophane {
            s.density = litho_density(model);
        }
    }
    s.backlit |= job.backlit;
    let scene = scene_of(model, model.shown_up(s.up));
    let mut camera = Camera { radius: scene.radius, ..Default::default() };
    camera.frame(scene.center, scene.radius);
    camera.set_view(job.view);
    if let Some((point, radius)) = job.focus {
        camera.frame(scene.model_mat.transform_point3(point), radius);
    }
    if let Some([yaw, pitch]) = job.angles {
        camera.goal.yaw = yaw;
        camera.goal.pitch = pitch;
    }
    camera.cur = camera.goal;

    let instance = wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle());
    let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
        power_preference: wgpu::PowerPreference::HighPerformance,
        ..Default::default()
    }))?;
    let hw = adapter.limits();
    let (device, queue) = pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor {
        required_limits: wgpu::Limits {
            max_buffer_size: hw.max_buffer_size,
            max_storage_buffer_binding_size: hw.max_storage_buffer_binding_size,
            ..wgpu::Limits::default()
        },
        // Pour mesurer le temps de chaque envoi et en régler la taille
        required_features: adapter.features() & wgpu::Features::TIMESTAMP_QUERY,
        ..Default::default()
    }))?;
    let [w, h] = job.size;
    let target = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("rendu sans fenêtre"),
        size: wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: COLOR_FORMAT,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
        view_formats: &[],
    });
    let view = target.create_view(&Default::default());
    let timed = std::env::var_os("ORBITE_TEMPS").is_some();
    let mut pt = pathtrace::PathTracer::new(&device, COLOR_FORMAT);
    let t0 = std::time::Instant::now();
    let built = pathtrace::Scene::build(&model.mesh);
    let t1 = std::time::Instant::now();
    pt.set_scene(&device, &built)?;
    if timed {
        eprintln!("scène : {:.0} ms, envoi : {:.0} ms", (t1 - t0).as_secs_f64() * 1e3, t1.elapsed().as_secs_f64() * 1e3);
    }
    let stage = Stage {
        s: &s,
        camera: &camera,
        scene: Some(scene),
        has_colors: model.mesh.colors.is_some(),
        component_colors: false,
        flat: !model.smooth,
        unit_mm: model.unit_mm,
        section: [0.0; 4],
    };
    let p = stage.pt_params(w as f32 / h as f32, job.size);
    let mut longest = 0.0f64;
    let t2 = std::time::Instant::now();
    loop {
        let t = std::time::Instant::now();
        // Sans fenêtre, des envois plus longs suffisent à laisser respirer l'écran
        let more = pt.render(&device, &queue, &view, &p, job.samples, 4.0 * pathtrace::BUDGET_MS);
        // Une série à la fois : la carte graphique ne doit pas rester bloquée
        device.poll(wgpu::PollType::wait_indefinitely()).ok();
        longest = longest.max(t.elapsed().as_secs_f64());
        if !more {
            break;
        }
    }
    if timed {
        let all = t2.elapsed().as_secs_f64();
        eprintln!(
            "tracé : {} échantillons en {:.0} ms, {:.1} ms par échantillon, envoi le plus long {:.0} ms",
            pt.samples,
            all * 1e3,
            all * 1e3 / pt.samples.max(1) as f64,
            longest * 1e3
        );
    }
    read_texture(&device, &queue, &target, job.size).ok_or_else(|| anyhow::anyhow!("lecture de l'image impossible"))
}

/// Préréglages de matière.
#[derive(Clone, Copy, PartialEq)]
pub enum Preset {
    Plastic,
    Wood,
    Steel,
    Gold,
    Copper,
    Resin,
    Glass,
    Lithophane,
}

/// Opacité de la lithophanie, par mm : une plaque de 2,5 mm laisse passer environ huit fois plus
/// de lumière qu'une de 7 mm, comme une impression blanche en contre-jour.
const LITHO_DENSITY: f32 = 0.35;

/// Un fichier écrit en centimètres se lit dix fois trop mince, et la lumière traverserait tout :
/// une lithophanie reconnue sous 1,5 mm est rendue dix fois plus opaque.
fn litho_density(model: &Model) -> f32 {
    let thin = model.standing.is_some_and(|s| s.from_file && (model.stats.max - model.stats.min)[s.axis] * model.unit_mm < 1.5);
    if thin { LITHO_DENSITY * 10.0 } else { LITHO_DENSITY }
}

/// Couleur, brillance, métal, translucidité, réfraction, opacité par mm, diffusion, bois, contre-jour.
type Matter = ([u8; 3], f32, f32, f32, f32, f32, f32, bool, bool);

impl Preset {
    pub const ALL: [Preset; 8] = [
        Preset::Plastic,
        Preset::Wood,
        Preset::Steel,
        Preset::Gold,
        Preset::Copper,
        Preset::Resin,
        Preset::Glass,
        Preset::Lithophane,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Preset::Plastic => "Plastique",
            Preset::Wood => "Bois",
            Preset::Steel => "Acier",
            Preset::Gold => "Or",
            Preset::Copper => "Cuivre",
            Preset::Resin => "Résine",
            Preset::Glass => "Verre",
            Preset::Lithophane => "Lithophanie",
        }
    }

    pub fn from_name(name: &str) -> Option<Preset> {
        let name = name.to_lowercase().replace('é', "e");
        Preset::ALL.into_iter().find(|p| p.label().to_lowercase().replace('é', "e") == name)
    }

    fn matter(self) -> Matter {
        match self {
            Preset::Plastic => ([178, 183, 194], 0.45, 0.0, 0.0, 1.5, 0.0, 0.0, false, false),
            Preset::Wood => ([176, 122, 74], 0.35, 0.0, 0.0, 1.5, 0.0, 0.0, true, false),
            Preset::Steel => ([197, 198, 199], 0.75, 1.0, 0.0, 1.5, 0.0, 0.0, false, false),
            Preset::Gold => ([255, 226, 156], 0.8, 1.0, 0.0, 1.5, 0.0, 0.0, false, false),
            Preset::Copper => ([250, 208, 192], 0.75, 1.0, 0.0, 1.5, 0.0, 0.0, false, false),
            Preset::Resin => ([235, 170, 60], 0.95, 0.0, 1.0, 1.5, 0.015, 0.0, false, false),
            Preset::Glass => ([240, 250, 250], 1.0, 0.0, 1.0, 1.5, 0.01, 0.0, false, false),
            Preset::Lithophane => ([250, 245, 235], 0.25, 0.0, 1.0, 1.5, LITHO_DENSITY, 1.0, false, true),
        }
    }

    fn apply(self, s: &mut Settings) {
        let (color, gloss, metal, transmission, ior, density, scatter, wood, backlit) = self.matter();
        s.color = color;
        s.gloss = gloss;
        s.metal = metal;
        s.transmission = transmission;
        s.ior = ior;
        s.density = density;
        s.scatter = scatter;
        s.wood = wood;
        s.backlit = backlit;
        // La matière choisie remplace celle du fichier, sauf pour revenir au plastique d'origine
        s.file_colors = self == Preset::Plastic;
    }
}

/// Fichier écrit, taille en octets, durée en ms.
type ExportResult = Result<(PathBuf, u64, f64)>;

/// Résultat d'une retouche du modèle (calculée dans un fil à part).
struct Edit {
    model: Model,
    note: String,
    warning: Option<String>,
    refit: bool,
    measurement: Option<Measure>,
}

/// Retouche en cours : libellé, modèle de départ, résultat attendu.
type EditJob = (String, Arc<Model>, Receiver<Result<Edit>>);

struct ReportJob {
    source: Arc<Model>,
    progress: Option<Arc<repair::Progress>>,
    receiver: Receiver<repair::Inspection>,
}

/// Taille d'historique des retouches (Ctrl+Z).
pub const UNDO_STEPS: usize = 12;

struct Toast {
    text: String,
    error: bool,
    until: f64,
    reveal: Option<PathBuf>,
    /// Propose de montrer la lithophanie reconnue comme un modèle ordinaire.
    plain: bool,
}

/// Données géométriques de la scène dans le repère monde (Y vers le haut).
#[derive(Clone, Copy)]
struct Scene {
    model_mat: Mat4,
    center: Vec3,
    radius: f32,
    floor: f32,
    half: [f32; 2],
    cell: f32,
}

pub struct App {
    #[cfg(test)]
    test_viewport: Option<egui::Rect>,
    /// Taille de fenêtre mémorisée (voir `fenetre`).
    fenetre: crate::fenetre::Garde,
    s: Settings,
    renderer: Option<Renderer>,
    camera: Camera,
    model: Option<Arc<Model>>,
    scene: Option<Scene>,
    loading: Option<(String, Receiver<Result<Model>>)>,
    exporting: Option<(String, Receiver<ExportResult>)>,
    edges_job: Option<Receiver<Vec<u32>>>,
    editing: Option<EditJob>,
    /// Bilan d'impression du modèle affiché, calculé à la première ouverture de l'onglet Modèle.
    report: Option<repair::Report>,
    report_job: Option<ReportJob>,
    complete_analysis: bool,
    confirm_complete_analysis: bool,
    repair_after_analysis: bool,
    edit_progress: Option<Arc<repair::Progress>>,
    diagnostics: diagnostics::View,
    components: Option<Arc<Components>>,
    component_mesh: Option<Arc<crate::mesh::Mesh>>,
    component_ready_view: Option<ComponentView>,
    component_job: Option<(Arc<Model>, ComponentView, Receiver<crate::mesh::Mesh>)>,
    component_view: ComponentView,
    unite: unite::Panel,
    show_components: bool,
    /// Onglet Impression : carte des parois trop fines.
    thin: print::ThinWalls,
    /// Onglet Impression : coupe de l'affichage.
    section: print::Section,
    /// Onglet Impression : orientation conseillée.
    orientation: print::Orientation,
    /// Onglet Impression : rangement sur le plateau.
    plate: print::PlatePanel,
    measure: Measure,
    hollow_picks: hollow::HollowPicks,
    text_picks: text::TextPicks,
    slicer: slicer::SlicerState,
    rebuild_step_mm: f32,
    /// Versions précédentes du modèle, la plus récente à la fin.
    history: Vec<Arc<Model>>,
    /// Retouches non exportées.
    leave: leave::Guard,
    /// Scène du rendu réaliste en préparation.
    pt_job: Option<Receiver<pathtrace::Scene>>,
    pt_samples: u32,
    pt_busy: bool,
    /// Rendu réaliste arrêté tant que la fenêtre est en arrière-plan ou réduite.
    pt_paused: bool,
    /// Orbite associé aux fichiers 3D dans l'explorateur (vérifié à l'ouverture de l'onglet Aide).
    assoc: Option<bool>,
    assoc_job: Option<Receiver<(bool, Result<()>)>>,
    /// Dimensions en cours de saisie (mm) et modèle auquel elles se rapportent.
    dims: [f32; 3],
    dims_for: usize,
    /// Image choisie pour la lithophanie.
    litho_image: Option<PathBuf>,
    /// Cadre d'aperçu lu, lecture en cours, et lithophanie posée dedans (affichée à la place du
    /// modèle).
    frame: Option<Arc<showcase::Frame>>,
    frame_job: Option<Receiver<Result<showcase::Frame>>>,
    framed: Option<Arc<crate::mesh::Mesh>>,
    /// Le cadre a changé : l'affichage est à refaire.
    framed_dirty: bool,
    /// Onglet Laser.
    laser: laser::LaserPanel,
    /// Onglet Découpe.
    cut: cut::Panel,
    /// Onglet Modèle › Réparer un dossier.
    batch: batch::BatchPanel,
    toasts: Vec<Toast>,
}

impl App {
    pub fn new(cc: &eframe::CreationContext, open: Option<PathBuf>) -> Self {
        theme::apply(&cc.egui_ctx);
        let s: Settings = cc
            .storage
            .and_then(|st| eframe::get_value(st, eframe::APP_KEY))
            .unwrap_or_default();
        let renderer = cc.wgpu_render_state.as_ref().map(Renderer::new);
        let mut app = Self {
            #[cfg(test)]
            test_viewport: None,
            fenetre: crate::fenetre::Garde::new(cc.storage),
            s,
            renderer,
            camera: Camera::default(),
            model: None,
            scene: None,
            loading: None,
            exporting: None,
            edges_job: None,
            editing: None,
            report: None,
            report_job: None,
            complete_analysis: false,
            confirm_complete_analysis: false,
            repair_after_analysis: false,
            edit_progress: None,
            diagnostics: diagnostics::View::default(),
            components: None,
            component_mesh: None,
            component_ready_view: None,
            component_job: None,
            component_view: ComponentView::default(),
            unite: unite::Panel::default(),
            show_components: false,
            thin: Default::default(),
            section: Default::default(),
            orientation: Default::default(),
            plate: Default::default(),
            measure: Measure::default(),
            hollow_picks: Default::default(),
            text_picks: Default::default(),
            slicer: Default::default(),
            rebuild_step_mm: 0.0,
            history: Vec::new(),
            leave: Default::default(),
            pt_job: None,
            pt_samples: 0,
            pt_busy: false,
            pt_paused: false,
            assoc: None,
            assoc_job: None,
            dims: [0.0; 3],
            dims_for: 0,
            litho_image: None,
            frame: None,
            frame_job: None,
            framed: None,
            framed_dirty: false,
            laser: Default::default(),
            cut: Default::default(),
            batch: Default::default(),
            toasts: Vec::new(),
        };
        if let Some(path) = app.s.showcase.clone() {
            app.load_frame(&cc.egui_ctx, path);
        }
        if let Some(p) = open {
            app.open(&cc.egui_ctx, p);
        }
        app
    }

    fn now(ctx: &egui::Context) -> f64 {
        ctx.input(|i| i.time)
    }

    fn toast(
        &mut self,
        ctx: &egui::Context,
        text: impl Into<String>,
        error: bool,
        reveal: Option<PathBuf>,
    ) {
        let until = Self::now(ctx) + if error { 7.0 } else { 5.0 };
        self.toasts.push(Toast {
            text: text.into(),
            error,
            until,
            reveal,
            plain: false,
        });
        if self.toasts.len() > 3 {
            self.toasts.remove(0);
        }
    }

    fn open_dialog(&mut self, ctx: &egui::Context) {
        let mut d = rfd::FileDialog::new()
            .set_title("Ouvrir un modèle 3D")
            .add_filter("Modèles 3D", import::EXTENSIONS)
            .add_filter("Images (lithophanie)", lithophane::EXTENSIONS)
            .add_filter("Tous les fichiers", &["*"]);
        if let Some(dir) = &self.s.last_dir {
            d = d.set_directory(dir);
        }
        if let Some(p) = d.pick_file() {
            self.open(ctx, p);
        }
    }

    /// Fabrique la lithophanie de l'image choisie, comme l'ouverture d'un fichier.
    fn generate_lithophane(&mut self, ctx: &egui::Context) {
        let Some(path) = self.litho_image.clone() else { return };
        let params = self.s.litho;
        let (tx, rx) = channel();
        let ctx2 = ctx.clone();
        let name = path
            .file_name()
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_default();
        std::thread::spawn(move || {
            let _ = tx.send(import::guarded(|| lithophane::model(&path, &params)));
            ctx2.request_repaint();
        });
        self.loading = Some((name, rx));
    }

    /// Lit le cadre d'aperçu dans un fil à part.
    fn load_frame(&mut self, ctx: &egui::Context, path: PathBuf) {
        let (tx, rx) = channel();
        let ctx2 = ctx.clone();
        self.s.showcase = Some(path.clone());
        std::thread::spawn(move || {
            let _ = tx.send(import::guarded(|| showcase::load(&path)));
            ctx2.request_repaint();
        });
        self.frame_job = Some(rx);
    }

    /// La lithophanie posée dans le cadre d'aperçu, s'il est choisi et montré.
    fn framed_for(&self, model: &Model) -> Option<Arc<crate::mesh::Mesh>> {
        if !self.s.show_showcase {
            return None;
        }
        let frame = self.frame.as_ref()?;
        showcase::combine(model, frame).map(Arc::new)
    }

    fn open(&mut self, ctx: &egui::Context, path: PathBuf) {
        if !self.must_ask(leave::Leaving::Open(path.clone())) {
            self.open_now(ctx, path);
        }
    }

    fn open_now(&mut self, ctx: &egui::Context, path: PathBuf) {
        self.s.last_dir = path.parent().map(Path::to_path_buf);
        if lithophane::is_image(&path) {
            self.litho_image = Some(path);
            self.s.tab = Tab::Lithophane;
            self.s.show_panel = true;
            self.generate_lithophane(ctx);
            return;
        }
        let (tx, rx) = channel();
        let ctx2 = ctx.clone();
        let p = path.clone();
        std::thread::spawn(move || {
            let _ = tx.send(import::load(&p).map(Model::recognized));
            ctx2.request_repaint();
        });
        let name = path
            .file_name()
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_default();
        self.loading = Some((name, rx));
    }

    fn up(&self) -> UpAxis {
        self.s
            .up
            .or(self.model.as_ref().map(|m| m.up))
            .unwrap_or(UpAxis::Z)
    }

    fn rebuild_scene(&mut self) {
        let Some(m) = &self.model else {
            self.scene = None;
            return;
        };
        let up = m.shown_up(self.s.up);
        let scene = match &self.framed {
            Some(f) => {
                let st = f.stats();
                scene_around(st.min, st.max, up)
            }
            None => scene_of(m, up),
        };
        self.camera.radius = scene.radius;
        self.scene = Some(scene);
    }

    fn fit(&mut self) {
        if self.show_components && self.component_view.visible.contains(&false)
            && let Some(c) = &self.components
        {
            let (mut min, mut max) = (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY));
            for (i, p) in c.pieces.iter().enumerate() {
                if self.component_view.is_visible(i) { min = min.min(p.min); max = max.max(p.max); }
            }
            if min.is_finite() { self.frame_component_bounds(min, max); return; }
        }
        if let Some(sc) = self.scene {
            self.camera.frame(sc.center, sc.radius);
        }
    }

    fn on_loaded(&mut self, ctx: &egui::Context, frame: &eframe::Frame, model: Model) {
        let first = self.model.is_none();
        let standing = model.standing;
        let view = model.relief_view(None);
        let density = litho_density(&model);
        if standing.is_some() {
            // On garde les réglages déjà retouchés quand on la régénère
            if !self.s.backlit {
                Preset::Lithophane.apply(&mut self.s);
                self.s.density = density;
            }
            self.s.realistic = true;
            self.s.up = None;
        } else if self.s.backlit {
            // Le contre-jour ne suit pas d'un fichier à l'autre
            Preset::Plastic.apply(&mut self.s);
            self.s.realistic = false;
        }
        self.complete_analysis = false;
        self.thin.show = false;
        self.section.on = false;
        if !self.show_model(ctx, frame, Arc::new(model)) {
            return;
        }
        self.history.clear();
        // Arêtes vives à garder pour les pièces techniques (sans normales lisses), pas les sculptures
        self.s.keep_sharp = !self.model.as_ref().is_some_and(|m| m.smooth);
        self.camera.set_view(view.unwrap_or(View::Iso));
        self.fit();
        if standing.is_some_and(|s| s.from_file) {
            self.toast(ctx, "Lithophanie reconnue : montrée debout, éclairée par l'arrière", false, None);
            if let Some(t) = self.toasts.last_mut() {
                t.plain = true;
                t.until += 5.0;
            }
        }
        if first {
            // Petite entrée en douceur
            self.camera.cur = self.camera.goal;
            self.camera.cur.distance *= 1.7;
            self.camera.cur.yaw -= 0.6;
        }
    }

    /// Montre une lithophanie reconnue comme un modèle ordinaire, posée comme dans son fichier.
    fn show_plain(&mut self, ctx: &egui::Context, frame: &eframe::Frame) {
        let Some(old) = self.model.clone() else { return };
        let mut model = old.with_mesh(old.mesh.clone(), old.smooth);
        model.standing = None;
        Preset::Plastic.apply(&mut self.s);
        self.s.realistic = false;
        if self.show_model(ctx, frame, Arc::new(model)) {
            self.camera.set_view(View::Iso);
            self.fit();
        }
    }

    /// Affiche un modèle (ouvert ou retouché) ; faux si la carte graphique le refuse.
    fn show_model(&mut self, ctx: &egui::Context, frame: &eframe::Frame, model: Arc<Model>) -> bool {
        let framed = self.framed_for(&model);
        if let (Some(r), Some(rs)) = (&mut self.renderer, frame.wgpu_render_state())
            && let Err(e) = r.set_mesh(rs, framed.as_deref().unwrap_or(&model.mesh))
        {
            self.toast(ctx, e.to_string(), true, None);
            return false;
        }
        self.model = Some(model.clone());
        self.framed = framed;
        self.framed_dirty = false;
        self.edges_job = None;
        self.pt_job = None;
        self.report = None;
        if let Some(job) = &self.report_job && let Some(progress) = &job.progress { progress.cancel(); }
        self.report_job = None;
        self.confirm_complete_analysis = false;
        self.repair_after_analysis = false;
        if let Some(progress) = &self.edit_progress { progress.cancel(); }
        self.diagnostics = diagnostics::View::default();
        self.components = None;
        self.component_mesh = None;
        self.component_ready_view = None;
        self.component_job = None;
        self.component_view = ComponentView::default();
        self.unite.reset();
        self.show_components = false;
        self.thin.reset();
        if self.thin.show { self.start_thin(ctx); }
        self.measure = Measure::default();
        self.rebuild_step_mm = 0.0;
        self.rebuild_scene();
        if self.s.edges {
            self.start_edges(ctx);
        }
        ctx.send_viewport_cmd(egui::ViewportCommand::Title(format!(
            "{} — Orbite",
            model.name
        )));
        true
    }

    /// Lance une retouche du modèle dans un fil à part.
    fn edit(
        &mut self,
        ctx: &egui::Context,
        label: &str,
        f: impl FnOnce(&Model) -> Result<Edit> + Send + 'static,
    ) {
        let Some(m) = self.model.clone() else { return };
        if self.editing.is_some() {
            return;
        }
        if let Some(job) = &self.report_job && let Some(progress) = &job.progress { progress.cancel(); }
        let (tx, rx) = channel();
        let ctx2 = ctx.clone();
        let src = m.clone();
        std::thread::spawn(move || {
            // Un calcul qui plante ne doit pas laisser l'interface bloquée sur « en cours ».
            let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| f(&src)))
                .unwrap_or_else(|_| Err(anyhow::anyhow!("le calcul s'est arrêté sur une erreur interne ; le modèle est conservé")));
            let _ = tx.send(result);
            ctx2.request_repaint();
        });
        self.editing = Some((label.to_string(), m, rx));
    }

    fn scale(&mut self, ctx: &egui::Context, f: [f32; 3]) {
        if f.iter().any(|k| !k.is_finite() || *k == 0.0) || f == [1.0; 3] {
            return;
        }
        let measurement = self.measure.enabled.then(|| self.measure.scaled(f));
        self.edit(ctx, "Redimensionnement", move |m| {
            let mesh = m.mesh.scaled(f);
            anyhow::ensure!(mesh.positions.iter().flatten().all(|v| v.is_finite()), "La taille demandée dépasse la précision du modèle");
            let model = m.with_mesh(mesh, m.smooth);
            let d = model.stats_mm();
            let d = d.max - d.min;
            Ok(Edit {
                note: format!("Nouvelles dimensions : {} × {} × {} mm", num(d.x), num(d.y), num(d.z)),
                model,
                warning: None,
                refit: true,
                measurement,
            })
        });
    }

    fn simplify(&mut self, ctx: &egui::Context, target: usize) {
        self.edit(ctx, "Simplification", move |m| {
            let t0 = std::time::Instant::now();
            let mesh = remesh::simplify(&m.mesh, target);
            let note = format!(
                "Simplifié : {} → {} triangles en {}",
                group(m.mesh.triangle_count()),
                group(mesh.triangle_count()),
                fmt_ms(t0.elapsed().as_secs_f64() * 1000.0)
            );
            Ok(Edit {
                model: m.with_mesh(mesh, m.smooth),
                note,
                warning: None,
                refit: false,
                measurement: None,
            })
        });
    }

    fn quad_remesh(&mut self, ctx: &egui::Context) {
        let target = self.s.remesh_faces;
        let crease = self.s.keep_sharp.then_some(self.s.crease);
        self.edit(ctx, "Remaillage en quads", move |m| {
            let t0 = std::time::Instant::now();
            let mesh = remesh::quad_remesh(&m.mesh, target, crease)?;
            let note = format!(
                "Remaillé : {} quads en {}",
                group(mesh.quad_count()),
                fmt_ms(t0.elapsed().as_secs_f64() * 1000.0)
            );
            // Avec les arêtes vives gardées, l'ombrage par facette les montre mieux
            let model = m.with_mesh(mesh, m.smooth || crease.is_none());
            let (before, after) = (m.stats.volume.abs(), model.stats.volume.abs());
            let warning = (before > 0.0 && (after / before - 1.0).abs() > 0.1).then(|| {
                format!(
                    "Le volume a changé de {} % : des parties fines ont pu disparaître. Essayez plus de faces.",
                    ((after / before - 1.0) * 100.0).round()
                )
            });
            Ok(Edit {
                model,
                note,
                warning,
                refit: false,
                measurement: None,
            })
        });
    }

    fn repair(&mut self, ctx: &egui::Context) {
        if self.editing.is_some() || self.model.is_none() { return; }
        let Some(before)=self.report else { return };
        if !before.has_defects() { return; }
        if before.intersections_limited {
            self.confirm_complete_analysis=true;
            self.repair_after_analysis=true;
            return;
        }
        let remove_small=self.s.remove_small;
        let complete=self.complete_analysis;
        let progress=Some(Arc::new(repair::Progress::default()));
        let control=progress.clone();
        self.edit(ctx,"Réparation",move |m| {
            let start=std::time::Instant::now();
            let analysis=control.as_ref().map_or(repair::Analysis::Quick,|p|if complete { repair::Analysis::Complete(p) } else { repair::Analysis::QuickWith(p) });
            let fixed=repair::automatic::repair(&m.mesh,before,remove_small,m.unit_mm,analysis)?;
            let partial=fixed.report.remaining(remove_small)>0;
            let warning=partial.then(|| {
                if fixed.report.intersections_limited { "Le nettoyage est terminé ; une analyse complète est nécessaire pour poursuivre.".to_string() }
                else { format!("{} Restent : {}. Ctrl+Z pour revenir à l'original.",fixed.verdict(before,remove_small),fixed.report.rows().into_iter().filter(|r|r.2).map(|r|format!("{} : {}",r.0.to_lowercase(),r.1)).collect::<Vec<_>>().join(", ")+&fixed.refused.iter().map(|r|format!(" {r}.")).collect::<String>()) }
            });
            let warning=warning.or_else(|| fixed.shape.caution().map(|c| format!("{c} Ctrl+Z pour revenir à l'original.")));
            let note=if fixed.steps.is_empty() { "Aucune correction supplémentaire applicable".to_owned() }
                else { format!("{} en {} : {}",if fixed.report.printable() { "Réparé" } else { "Non récupéré" },fmt_ms(start.elapsed().as_secs_f64()*1000.0),format!("{} ; {}",fixed.steps.join(" ; "),fixed.shape.summary(m.unit_mm))) };
            Ok(Edit { model:m.with_mesh(fixed.mesh,m.smooth),note,warning,refit:false,measurement:None })
        });
        self.edit_progress=progress;
    }
    fn start_report(&mut self, ctx: &egui::Context) {
        if self.report.is_some() || self.report_job.is_some() {
            return;
        }
        self.launch_report(ctx, self.complete_analysis);
    }

    fn launch_report(&mut self, ctx: &egui::Context, complete: bool) {
        if self.report_job.is_some() || self.editing.is_some() { return; }
        let Some(m) = self.model.clone() else { return };
        let (tx, rx) = channel();
        let ctx2 = ctx.clone();
        let source = m.clone();
        let progress = complete.then(|| Arc::new(repair::Progress::default()));
        let control = progress.clone();
        std::thread::spawn(move || {
            let inspection = if let Some(control) = &control {
                repair::inspect_with(&m.mesh, repair::Analysis::Complete(control))
            } else { repair::inspect(&m.mesh) };
            let _ = tx.send(inspection);
            ctx2.request_repaint();
        });
        self.report_job = Some(ReportJob { source, progress, receiver: rx });
        self.confirm_complete_analysis = false;
    }

    fn correct_intersections(&mut self, ctx: &egui::Context) {
        let step_mm = self.rebuild_step_mm;
        self.edit(ctx, "Correction des croisements", move |m| {
            let start = std::time::Instant::now();
            let fixed = repair::volume::reconstruct(&m.mesh, f64::from(step_mm / m.unit_mm))?;
            let after = m.with_mesh(fixed.mesh, true);
            let change = if m.stats.volume.abs() > 0.0 { (after.stats.volume.abs() / m.stats.volume.abs() - 1.0).abs() } else { 0.0 };
            Ok(Edit {
                note: format!("Croisements corrigés : {} restant, pas {:.3} mm, {} petits volumes parasites retirés, {}", fixed.report.intersections, fixed.step * f64::from(m.unit_mm), fixed.small_removed, fmt_ms(start.elapsed().as_secs_f64()*1000.0)),
                model: after, refit: true, measurement: None,
                warning: (change > 0.1).then(|| format!("Le volume a changé d'environ {:.0} %. Vérifier les détails fins ; Ctrl+Z permet d'annuler.",change*100.0)),
            })
        });
    }

    fn resize_from_measure(&mut self, ctx: &egui::Context) {
        let Some(model) = &self.model else { return };
        match self.measure.factor(model.unit_mm) {
            Ok(factor) => self.scale(ctx, [factor;3]),
            Err(error) => self.toast(ctx, error.to_string(), true, None),
        }
    }

    fn undo(&mut self, ctx: &egui::Context, frame: &eframe::Frame) {
        if self.editing.is_some() {
            return;
        }
        if self.show_components && self.put_piece_back(ctx) {
            self.toast(ctx, "Morceau remis à sa place", false, None);
            return;
        }
        if let Some(prev) = self.history.pop()
            && self.show_model(ctx, frame, prev)
        {
            self.fit();
            self.toast(ctx, "Retouche annulée", false, None);
        }
    }

    fn start_pt(&mut self, ctx: &egui::Context) {
        let ready = self.renderer.as_ref().is_some_and(|r| r.pt.has_scene());
        if ready || self.pt_job.is_some() {
            return;
        }
        let Some(m) = self.model.clone() else { return };
        let colored = self.display_override().or_else(|| self.framed.clone());
        let (tx, rx) = channel();
        let ctx2 = ctx.clone();
        std::thread::spawn(move || {
            let _ = tx.send(pathtrace::Scene::for_display(colored.as_deref().unwrap_or(&m.mesh)));
            ctx2.request_repaint();
        });
        self.pt_job = Some(rx);
    }

    fn save_render(&mut self, ctx: &egui::Context, frame: &eframe::Frame) {
        let (Some(r), Some(rs), Some(m)) = (&self.renderer, frame.wgpu_render_state(), &self.model)
        else {
            return;
        };
        let stem = m
            .path
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_else(|| "modele".into());
        let mut d = rfd::FileDialog::new()
            .set_title("Enregistrer l'image")
            .set_file_name(format!("{stem}-rendu.png"))
            .add_filter("Image PNG", &["png"]);
        if let Some(dir) = m.path.parent() {
            d = d.set_directory(dir);
        }
        let Some(path) = d.save_file() else { return };
        let r = r
            .capture(rs)
            .ok_or_else(|| anyhow::anyhow!("lecture de l'image impossible"))
            .and_then(|img| {
                let mut png = std::io::Cursor::new(Vec::new());
                img.write_to(&mut png, image::ImageFormat::Png)?;
                export::write_file(&path, png.get_ref())
            });
        match r {
            Ok(()) => self.toast(ctx, "Image enregistrée", false, Some(path)),
            Err(e) => self.toast(ctx, format!("Échec de l'enregistrement : {e}"), true, None),
        }
    }

    fn start_edges(&mut self, ctx: &egui::Context) {
        let has = self.renderer.as_ref().is_some_and(|r| r.has_edges());
        if has || self.edges_job.is_some() {
            return;
        }
        let Some(m) = self.model.clone() else { return };
        let colored = self.display_override().or_else(|| self.framed.clone());
        let (tx, rx) = channel();
        let ctx2 = ctx.clone();
        std::thread::spawn(move || {
            let _ = tx.send(colored.as_deref().unwrap_or(&m.mesh).edges());
            ctx2.request_repaint();
        });
        self.edges_job = Some(rx);
    }

    fn export(&mut self, ctx: &egui::Context, format: Format) {
        self.export_piece(ctx, format, None);
    }

    fn export_piece(&mut self, ctx: &egui::Context, format: Format, piece: Option<usize>) {
        let Some(model) = self.model.clone() else {
            return;
        };
        if self.exporting.is_some() {
            return;
        }
        self.s.last_format = format;
        let mut stem = model
            .path
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_else(|| "modele".into());
        let components = if let Some(piece) = piece {
            let Some(c) = self.components.clone().filter(|c| piece < c.pieces.len()) else { return };
            stem += &format!("-morceau-{}", piece + 1);
            Some(c)
        } else { None };
        let dir = model.path.parent().map(Path::to_path_buf);
        let path = if self.s.quick_export
            && let Some(dir) = &dir
        {
            let mut p = dir.join(format!("{stem}.{}", format.ext()));
            let mut k = 1;
            while p.exists() {
                let suffix = if k == 1 {
                    String::new()
                } else {
                    format!("-{k}")
                };
                p = dir.join(format!("{stem}-converti{suffix}.{}", format.ext()));
                k += 1;
            }
            Some(p)
        } else {
            let mut d = rfd::FileDialog::new()
                .set_title(format!("Exporter en {}", format.label()))
                .set_file_name(format!("{stem}.{}", format.ext()))
                .add_filter(format.label(), &[format.ext()]);
            if let Some(dir) = &dir {
                d = d.set_directory(dir);
            }
            d.save_file()
        };
        let Some(path) = path else { return };
        let total = components.as_ref().map_or(0, |c| c.pieces.len());
        self.export_started(&model, piece.map(|index| leave::Piece { index, total }));
        let up = self.up();
        let (tx, rx) = channel();
        let ctx2 = ctx.clone();
        std::thread::spawn(move || {
            let t0 = std::time::Instant::now();
            let extracted = components.zip(piece).map(|(c, piece)| c.extract(&model.mesh, piece, true));
            let mesh = extracted.as_ref().unwrap_or(&model.mesh);
            let r = export::save(mesh, up, model.unit_mm, format, &path).map(|_| {
                let size = std::fs::metadata(&path).map(|m| m.len()).unwrap_or(0);
                (path, size, t0.elapsed().as_secs_f64() * 1000.0)
            });
            let _ = tx.send(r);
            ctx2.request_repaint();
        });
        self.exporting = Some((format.label().to_string(), rx));
    }

    fn poll_jobs(&mut self, ctx: &egui::Context, frame: &eframe::Frame) {
        if let Some((name, rx)) = &self.loading
            && let Ok(r) = rx.try_recv()
        {
            let name = name.clone();
            self.loading = None;
            match r {
                Ok(m) => self.on_loaded(ctx, frame, m),
                Err(e) => self.toast(ctx, format!("Impossible d'ouvrir {name} : {e}"), true, None),
            }
        }
        self.poll_slicer(ctx);
        if let Some((_, rx)) = &self.exporting
            && let Ok(r) = rx.try_recv()
        {
            self.exporting = None;
            self.export_ended(r.is_ok());
            match r {
                Ok((p, size, ms)) => {
                    let name = p
                        .file_name()
                        .map(|n| n.to_string_lossy().into_owned())
                        .unwrap_or_default();
                    self.toast(
                        ctx,
                        format!("Enregistré : {name} · {} · {}", fmt_size(size), fmt_ms(ms)),
                        false,
                        Some(p),
                    );
                }
                Err(e) => self.toast(ctx, format!("Échec de l'export : {e}"), true, None),
            }
        }
        if let Some(rx) = &self.frame_job
            && let Ok(r) = rx.try_recv()
        {
            self.frame_job = None;
            match r {
                Ok(f) => {
                    self.frame = Some(Arc::new(f));
                    self.framed_dirty = true;
                }
                Err(e) => {
                    self.toast(ctx, format!("Cadre illisible : {e}"), true, None);
                    self.s.showcase = None;
                }
            }
        }
        if self.framed_dirty {
            self.framed_dirty = false;
            if let Some(m) = self.model.clone() {
                self.framed = self.framed_for(&m);
                self.rebuild_scene();
                self.fit();
                self.refresh_display_mesh(ctx, frame);
            }
        }
        if let Some((_, src, rx)) = &self.editing
            && let Ok(r) = rx.try_recv()
        {
            let src = src.clone();
            self.editing = None;
            let cancelled=self.edit_progress.take().is_some_and(|p| p.cancelled());
            if cancelled { self.toast(ctx,"Calcul annulé ; le modèle est conservé",false,None); }
            else { match r {
                // Le fichier a changé entre-temps : la retouche ne s'applique plus
                Ok(_) if !self.model.as_ref().is_some_and(|m| Arc::ptr_eq(m, &src)) => {}
                Ok(e) => {
                    if self.show_model(ctx, frame, Arc::new(e.model)) {
                        if let Some(measurement) = e.measurement { self.measure = measurement; }
                        self.history.push(src);
                        if self.history.len() > UNDO_STEPS {
                            self.history.remove(0);
                        }
                        if e.refit {
                            self.fit();
                        }
                        self.toast(ctx, e.note, false, None);
                        if let Some(w) = e.warning {
                            self.toast(ctx, w, true, None);
                        }
                    }
                }
                Err(e) => self.toast(ctx, format!("Échec : {e}"), true, None),
            } }
        }
        if let Some(job) = &self.report_job
            && let Ok(inspection) = job.receiver.try_recv()
        {
            let job=self.report_job.take().unwrap();
            let cancelled=job.progress.as_ref().is_some_and(|p|p.cancelled());
            let current=self.model.as_ref().is_some_and(|m|Arc::ptr_eq(m,&job.source));
            if current && !cancelled {
                self.complete_analysis=job.progress.is_some();
                self.report = Some(inspection.report);
                self.diagnostics.markers = inspection.markers;
                self.diagnostics.selected=0;
                if self.component_view.visible.len()!=inspection.components.pieces.len() {
                    self.component_view = ComponentView::new(inspection.components.pieces.len());
                }
                self.components = Some(Arc::new(inspection.components));
                let repair_after=self.repair_after_analysis && job.progress.is_some();
                self.repair_after_analysis=false;
                if repair_after { self.repair(ctx); }
            } else if current && cancelled {
                self.repair_after_analysis=false;
                if self.report.is_none() && self.editing.is_none() { self.complete_analysis=false; }
                self.toast(ctx,"Analyse annulée ; le bilan précédent est conservé",false,None);
            }
        }
        self.poll_thin(ctx, frame);
        self.poll_orientation();
        self.poll_approach(ctx);
        if let Some((source, view, rx)) = &self.component_job
            && let Ok(mesh) = rx.try_recv()
        {
            let current = self.model.as_ref().is_some_and(|m| Arc::ptr_eq(m, source));
            let latest = self.component_view == *view;
            self.component_job = None;
            if current && latest {
                self.component_mesh = Some(Arc::new(mesh));
                self.component_ready_view = Some(self.component_view.clone());
                if self.show_components { self.refresh_display_mesh(ctx, frame); }
            } else if current && self.show_components {
                self.start_component_mesh(ctx);
            }
        }
        if let Some(rx) = &self.pt_job
            && let Ok(scene) = rx.try_recv()
        {
            self.pt_job = None;
            if let (Some(r), Some(rs)) = (&mut self.renderer, frame.wgpu_render_state())
                && let Err(e) = r.pt.set_scene(&rs.device, &scene)
            {
                self.s.realistic = false;
                self.toast(ctx, format!("Rendu réaliste impossible : {e}"), true, None);
            }
        }
        if let Some(rx) = &self.edges_job
            && let Ok(edges) = rx.try_recv()
        {
            self.edges_job = None;
            if let (Some(r), Some(rs)) = (&mut self.renderer, frame.wgpu_render_state()) {
                r.set_edges(rs, &edges);
            }
        }
    }

    fn shortcuts(&mut self, ctx: &egui::Context) {
        use egui::{Key, Modifiers};
        if ctx.input_mut(|i| i.consume_key(Modifiers::COMMAND, Key::O)) {
            self.open_dialog(ctx);
        }
        if ctx.input_mut(|i| i.consume_key(Modifiers::COMMAND, Key::S)) {
            let f = self.s.last_format;
            self.export(ctx, f);
        }
        if ctx.egui_wants_keyboard_input() {
            return;
        }
        let pressed = |k: Key| ctx.input(|i| i.key_pressed(k) && i.modifiers.is_none());
        let views = [
            (Key::Num1, View::Front),
            (Key::Num2, View::Top),
            (Key::Num3, View::Right),
            (Key::Num4, View::Left),
            (Key::Num5, View::Back),
            (Key::Num6, View::Bottom),
            (Key::Num0, View::Iso),
        ];
        for (k, v) in views {
            if pressed(k) {
                self.camera.set_view(v);
            }
        }
        if pressed(Key::F) {
            self.fit();
        }
        if pressed(Key::W) {
            self.s.edges = !self.s.edges;
        }
        if pressed(Key::G) {
            self.s.grid = !self.s.grid;
        }
        if pressed(Key::O) {
            self.s.ortho = !self.s.ortho;
        }
        if pressed(Key::I) {
            self.s.show_info = !self.s.show_info;
        }
        if pressed(Key::R) {
            self.s.realistic = !self.s.realistic;
        }
        if pressed(Key::L) {
            self.s.shading = match self.flat() {
                true => Shading::Smooth,
                false => Shading::Flat,
            };
        }
    }

    fn flat(&self) -> bool {
        match self.s.shading {
            Shading::Flat => true,
            Shading::Smooth => false,
            Shading::Auto => !self.model.as_ref().is_some_and(|m| m.smooth),
        }
    }

    // ------------------------------------------------------------ barre d'outils

    fn toolbar(&mut self, ui: &mut egui::Ui, frame: &eframe::Frame) {
        let ctx = ui.ctx().clone();
        egui::Panel::top("barre")
            .exact_size(52.0)
            .frame(
                egui::Frame::new()
                    .fill(theme::PANEL)
                    .inner_margin(egui::Margin::symmetric(14, 0))
                    .stroke(Stroke::new(1.0, theme::LINE)),
            )
            .show(ui, |ui| {
                ui.horizontal_centered(|ui| {
                    theme::logo(ui);
                    ui.add_space(4.0);
                    ui.label(RichText::new("Orbite").size(17.0).strong().color(theme::TEXT));
                    ui.add_space(14.0);

                    if theme::button(ui, "📂  Ouvrir", true).on_hover_text("Ouvrir un modèle (Ctrl+O)").clicked() {
                        self.open_dialog(&ctx);
                    }
                    let has = self.model.is_some();
                    ui.add_enabled_ui(has, |ui| {
                        let r = ui.menu_button(RichText::new("💾  Exporter ⏷").color(theme::TEXT), |ui| {
                            ui.set_min_width(250.0);
                            ui.label(RichText::new("Enregistrer sous…").small().color(theme::WEAK));
                            for f in Format::ALL {
                                let text = RichText::new(f.label()).color(theme::TEXT);
                                let resp = ui.add(egui::Button::new(text).right_text(
                                    RichText::new(f.hint()).small().color(theme::WEAK),
                                ));
                                if resp.clicked() {
                                    ui.close();
                                    self.export(&ctx, f);
                                }
                            }
                            ui.separator();
                            ui.checkbox(&mut self.s.quick_export, "Export express (à côté de l'original)")
                                .on_hover_text("Enregistre directement dans le dossier du fichier ouvert, sans fenêtre");
                        });
                        r.response.on_hover_text(format!(
                            "Ctrl+S : {} à nouveau",
                            self.s.last_format.label()
                        ));
                    });

                    ui.add_space(6.0);
                    theme::vsep(ui);
                    ui.add_space(6.0);
                    self.display_menu(ui);
                    self.view_menu(ui);
                    if ui.add_enabled(has && self.editing.is_none(), egui::Button::new("Mesurer").selected(self.measure.enabled))
                        .on_hover_text("Mesurer deux points et redimensionner tout le modèle à une longueur cible").clicked() {
                        self.measure.enabled = !self.measure.enabled;
                        if self.measure.enabled { self.s.show_panel = true; self.s.tab = Tab::Retouch; self.start_report(&ctx); }
                    }

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if theme::chip(ui, "⚙  Outils", self.s.show_panel)
                            .on_hover_text("Dimensions, maillage, apparence")
                            .clicked()
                        {
                            self.s.show_panel = !self.s.show_panel;
                        }
                        ui.add_space(4.0);
                        if theme::chip(ui, "✨ Réaliste", self.s.realistic)
                            .on_hover_text("Rendu réaliste par lancer de rayons (R)")
                            .clicked()
                        {
                            self.s.realistic = !self.s.realistic;
                        }
                        ui.add_space(4.0);
                        let moved = self.show_components && self.component_view.moved.is_some();
                        let can_undo = (moved || !self.history.is_empty()) && self.editing.is_none();
                        if ui
                            .add_enabled(can_undo, egui::Button::new(RichText::new("↶").size(16.0)).frame(false))
                            .on_hover_text("Annuler la dernière retouche (Ctrl+Z)")
                            .clicked()
                        {
                            self.undo(&ctx, frame);
                        }
                    });
                });
            });
    }

    /// Menu Affichage : ombrage, arêtes, grille, projection, fiche.
    fn display_menu(&mut self, ui: &mut egui::Ui) {
        ui.menu_button(RichText::new("Affichage ⏷").color(theme::TEXT), |ui| {
            ui.set_min_width(220.0);
            let flat = self.flat();
            let item = |ui: &mut egui::Ui, on: bool, text: &str, key: &str| {
                ui.add(
                    egui::Button::selectable(on, RichText::new(text).color(theme::TEXT))
                        .right_text(RichText::new(key).small().color(theme::WEAK)),
                )
                .clicked()
            };
            ui.label(RichText::new("Ombrage").small().color(theme::WEAK));
            if item(ui, !flat, "Lisse", "L") {
                self.s.shading = Shading::Smooth;
            }
            if item(ui, flat, "Facettes", "L") {
                self.s.shading = Shading::Flat;
            }
            ui.separator();
            if item(ui, self.s.edges, "Arêtes du maillage", "W") {
                self.s.edges = !self.s.edges;
            }
            if item(ui, self.s.grid, "Sol et grille", "G") {
                self.s.grid = !self.s.grid;
            }
            if item(ui, self.s.ortho, "Vue orthographique", "O") {
                self.s.ortho = !self.s.ortho;
            }
            if item(ui, self.s.show_info, "Fiche du modèle", "I") {
                self.s.show_info = !self.s.show_info;
            }
        });
    }

    /// Menu Vue : vues standard et recadrage.
    fn view_menu(&mut self, ui: &mut egui::Ui) {
        ui.menu_button(RichText::new("Vue ⏷").color(theme::TEXT), |ui| {
            ui.set_min_width(180.0);
            let views = [
                ("Face", View::Front, "1"),
                ("Dessus", View::Top, "2"),
                ("Droite", View::Right, "3"),
                ("Gauche", View::Left, "4"),
                ("Arrière", View::Back, "5"),
                ("Dessous", View::Bottom, "6"),
                ("Perspective", View::Iso, "0"),
            ];
            for (label, v, key) in views {
                let b = egui::Button::new(RichText::new(label).color(theme::TEXT))
                    .right_text(RichText::new(key).small().color(theme::WEAK));
                if ui.add(b).clicked() {
                    self.camera.set_view(v);
                }
            }
            ui.separator();
            let b = egui::Button::new(RichText::new("Recadrer").color(theme::TEXT))
                .right_text(RichText::new("F").small().color(theme::WEAK));
            if ui.add(b).clicked() {
                self.fit();
            }
        });
    }

    fn side_panel(&mut self, ui: &mut egui::Ui, frame: &eframe::Frame) {
        if !self.s.show_panel {
            return;
        }
        egui::Panel::right("reglages")
            .exact_size(290.0)
            .frame(
                egui::Frame::new()
                    .fill(theme::PANEL)
                    .inner_margin(egui::Margin::same(16))
                    .stroke(Stroke::new(1.0, theme::LINE)),
            )
            .show(ui, |ui| {
                ui.horizontal_wrapped(|ui| {
                    for (t, l) in [
                        (Tab::Model, "Modèle"),
                        (Tab::Retouch, "Retouche"),
                        (Tab::Look, "Apparence"),
                        (Tab::Lithophane, "Lithophanie"),
                        (Tab::Laser, "Laser"),
                        (Tab::Cut, "Découpe"),
                        (Tab::Print, "Impression"),
                        (Tab::Help, "Aide"),
                    ] {
                        if theme::chip(ui, l, self.s.tab == t).clicked() {
                            self.s.tab = t;
                        }
                    }
                });
                ui.add_space(10.0);
                egui::ScrollArea::vertical().show(ui, |ui| {
                    ui.spacing_mut().item_spacing.y = 8.0;
                    match self.s.tab {
                        Tab::Model => self.model_tab(ui, frame),
                        Tab::Retouch => self.retouch_tab(ui, frame),
                        Tab::Look => self.look_tab(ui, frame),
                        Tab::Lithophane => self.lithophane_tab(ui),
                        Tab::Laser => self.laser_tab(ui),
                        Tab::Cut => self.cut_tab(ui, frame),
                        Tab::Print => self.print_tab(ui, frame),
                        Tab::Help => self.help_tab(ui),
                    }
                });
            });
    }

    fn retouch_tab(&mut self, ui: &mut egui::Ui, frame: &eframe::Frame) {
        let ctx = ui.ctx().clone();
        let Some(m) = self.model.clone() else {
            ui.label(RichText::new("Ouvrez un modèle pour le redimensionner ou le remailler.").color(theme::WEAK));
            return;
        };
        let busy = self.editing.is_some();
        let st = m.stats_mm();
        let size = [st.max.x - st.min.x, st.max.y - st.min.y, st.max.z - st.min.z];
        let key = Arc::as_ptr(&m) as usize;
        if self.dims_for != key {
            self.dims_for = key;
            self.dims = size;
        }

        theme::heading(ui, "Dimensions");
        let before = self.dims;
        egui::Grid::new("dims").num_columns(2).spacing(vec2(10.0, 6.0)).show(ui, |ui| {
            for (i, axis) in ["X", "Y", "Z"].iter().enumerate() {
                ui.label(RichText::new(*axis).strong().color(theme::WEAK));
                ui.add(
                    egui::DragValue::new(&mut self.dims[i])
                        .speed((size[i] * 0.002).max(0.01))
                        .range(0.0001..=1.0e7)
                        .min_decimals(1)
                        .max_decimals(2)
                        .suffix(" mm"),
                );
                ui.end_row();
            }
        });
        // Proportions gardées : l'axe modifié entraîne les autres
        if self.s.keep_ratio
            && let Some(i) = (0..3).find(|&i| self.dims[i] != before[i])
            && before[i] > 0.0
        {
            let k = self.dims[i] / before[i];
            for j in (0..3).filter(|&j| j != i) {
                self.dims[j] = before[j] * k;
            }
        }
        ui.horizontal(|ui| {
            ui.checkbox(&mut self.s.keep_ratio, "Garder les proportions");
        });
        let mut pct = if size[0] > 0.0 { self.dims[0] / size[0] * 100.0 } else { 100.0 };
        ui.horizontal(|ui| {
            ui.label(RichText::new("Échelle").color(theme::WEAK));
            if ui
                .add(egui::DragValue::new(&mut pct).speed(0.5).range(0.01..=100000.0).max_decimals(2).suffix(" %"))
                .changed()
            {
                self.dims = size.map(|v| v * pct / 100.0);
            }
        });
        let factor = |dims: [f32; 3]| -> [f32; 3] {
            std::array::from_fn(|i| if size[i] > 0.0 { dims[i] / size[i] } else { 1.0 })
        };
        let pending = factor(self.dims).iter().any(|k| (k - 1.0).abs() > 1e-5);
        ui.add_enabled_ui(!busy, |ui| {
            ui.horizontal_wrapped(|ui| {
                for (label, k, tip) in [
                    ("×½", 0.5, "Moitié de la taille"),
                    ("×2", 2.0, "Double de la taille"),
                    ("po → mm", 25.4, "Le fichier était en pouces : convertir en millimètres"),
                    ("mm → po", 1.0 / 25.4, "Convertir des millimètres en pouces"),
                ] {
                    if theme::chip(ui, label, false).on_hover_text(tip).clicked() {
                        self.scale(&ctx, [k; 3]);
                    }
                }
            });
            if pending {
                ui.horizontal(|ui| {
                    if theme::button(ui, "Appliquer", true).clicked() {
                        let f = factor(self.dims);
                        self.scale(&ctx, f);
                    }
                    if theme::button(ui, "Rétablir", false).clicked() {
                        self.dims = size;
                    }
                });
            }
        });

        ui.add_space(8.0);
        self.measure_controls(ui);
        theme::heading(ui, "Maillage");
        let tris = m.mesh.triangle_count();
        let quads = m.mesh.quad_count();
        let summary = if quads > 0 {
            format!("{} polygones, dont {} quads", group(m.mesh.polygon_count()), group(quads))
        } else {
            format!("{} triangles", group(tris))
        };
        ui.label(RichText::new(summary).color(theme::TEXT));
        ui.add_enabled_ui(!busy, |ui| {
            ui.label(RichText::new("Simplifier").strong().color(theme::TEXT));
            ui.add(
                egui::Slider::new(&mut self.s.simplify_pct, 1.0..=95.0)
                    .logarithmic(true)
                    .max_decimals(1)
                    .suffix(" %"),
            );
            let target = ((tris as f32 * self.s.simplify_pct / 100.0).round() as usize).max(4);
            ui.horizontal(|ui| {
                ui.label(RichText::new(format!("→ {} triangles", group(target))).small().color(theme::WEAK));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if theme::button(ui, "Simplifier", false)
                        .on_hover_text("Réduit le nombre de triangles en gardant la forme et les textures")
                        .clicked()
                    {
                        self.simplify(&ctx, target);
                    }
                });
            });

            ui.add_space(4.0);
            ui.label(RichText::new("Remailler en quads").strong().color(theme::TEXT));
            ui.horizontal(|ui| {
                ui.label(RichText::new("Faces visées").color(theme::WEAK));
                ui.add(
                    egui::DragValue::new(&mut self.s.remesh_faces)
                        .speed(20.0)
                        .range(100..=200_000),
                );
            });
            ui.checkbox(&mut self.s.keep_sharp, "Garder les arêtes vives")
                .on_hover_text("Les arêtes plus marquées que l'angle choisi guident les quads (pièces mécaniques)");
            if self.s.keep_sharp {
                ui.add(egui::Slider::new(&mut self.s.crease, 10.0..=90.0).max_decimals(0).suffix("°"));
            }
            ui.horizontal(|ui| {
                ui.label(RichText::new("Quads réguliers alignés sur la forme").small().color(theme::WEAK));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if theme::button(ui, "Remailler", false).clicked() {
                        self.quad_remesh(&ctx);
                    }
                });
            });
        });

        ui.add_space(8.0);
        self.hollow_controls(ui, busy);

        ui.add_space(8.0);
        self.text_controls(ui, busy);

        ui.add_space(8.0);
        ui.collapsing("Reconstruction globale (voxel, secours)", |ui| {
            self.volume_controls(ui, busy);
        });
        self.undo_controls(ui, frame);
    }

    fn model_tab(&mut self, ui: &mut egui::Ui, frame: &eframe::Frame) {
        if self.model.is_none() {
            ui.label("Ouvrez un modèle pour l'inspecter.");
            ui.add_space(8.0);
            self.batch_controls(ui);
            return;
        }
        self.print_section(ui, frame, self.editing.is_some() || self.report_job.is_some());
        ui.add_space(8.0);
        self.cleanup_controls(ui, self.editing.is_some());
        if ui.button("Dimensions, mesure et maillage → Retouche").clicked() { self.s.tab = Tab::Retouch; }
        if ui.button("Coût, parois fines, coupe et plateau → Impression").clicked() { self.s.tab = Tab::Print; }

        ui.add_space(8.0);
        theme::heading(ui, "Orientation");
        ui.label(RichText::new("Axe vertical du fichier").color(theme::WEAK));
        let before = self.s.up;
        ui.horizontal(|ui| {
            for (v, l) in [(None, "Auto"), (Some(UpAxis::Z), "Z (impression)"), (Some(UpAxis::Y), "Y")] {
                if theme::chip(ui, l, self.s.up == v).clicked() {
                    self.s.up = v;
                }
            }
        });
        if before != self.s.up {
            self.rebuild_scene();
            self.fit();
        }
        self.undo_controls(ui, frame);
        ui.add_space(8.0);
        self.batch_controls(ui);
    }

    fn undo_controls(&mut self, ui: &mut egui::Ui, frame: &eframe::Frame) {
        let ctx = ui.ctx().clone();
        let busy = self.editing.is_some();
        if !self.history.is_empty() {
            ui.add_space(8.0);
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(format!("{} retouche(s)", self.history.len()))
                        .small()
                        .color(theme::WEAK),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.add_enabled(!busy, egui::Button::new("↶  Annuler")).clicked() {
                        self.undo(&ctx, frame);
                    }
                });
            });
        }
    }

    fn measure_controls(&mut self, ui: &mut egui::Ui) {
        let ctx = ui.ctx().clone();
        let busy = self.editing.is_some();
        theme::heading(ui, "Mesure et taille cible");
        ui.add_enabled_ui(!busy, |ui| {
            if ui.checkbox(&mut self.measure.enabled,"Mesurer un segment").changed() && self.measure.enabled { self.start_report(&ctx); }
            if !self.measure.enabled { return; }
            ui.checkbox(&mut self.measure.snap,"Accrocher aux sommets");
            ui.label(RichText::new("Cliquer deux points sur la pièce. Glisser pour tourner la vue.").small().color(theme::WEAK));
            if self.components.is_none() { ui.horizontal(|ui| { ui.spinner(); ui.label("Préparation de la sélection…"); }); }
            let unit = self.model.as_ref().map_or(1.0,|m| m.unit_mm);
            if let Some(length) = self.measure.length_mm(unit) {
                ui.label(RichText::new(format!("Segment A–B : {:.3} mm",length).replace('.',",")).strong());
                ui.horizontal(|ui| {
                    ui.label("Longueur cible");
                    ui.add(egui::DragValue::new(&mut self.measure.target_mm).speed(0.01).range(0.000001..=1e7).max_decimals(3).suffix(" mm"));
                });
                if let Ok(factor) = self.measure.factor(unit) {
                    ui.label(RichText::new(format!("Tout le modèle × {:.6} ({:.2} %)",factor,factor*100.0)).small().color(theme::WEAK));
                    if ui.button("Redimensionner à cette mesure").clicked() { self.resize_from_measure(&ctx); }
                } else { ui.label(RichText::new("Choisir deux points distincts et une cible positive.").small().color(theme::DANGER)); }
            } else { ui.label(if self.measure.points.is_empty() { "Choisir le point A." } else { "Choisir le point B." }); }
            if ui.button("Recommencer la mesure").clicked() { self.measure.points.clear(); }
            ui.label(RichText::new("Échelle uniforme sur tous les axes, pour le modèle entier. Ctrl+Z annule le redimensionnement.").small().color(theme::WEAK));
        });
        ui.add_space(8.0);
    }

    /// Bilan de contrôle pour l'impression 3D et bouton de réparation.
    fn print_section(&mut self, ui: &mut egui::Ui, frame: &eframe::Frame, busy: bool) {
        let ctx = ui.ctx().clone();
        theme::heading(ui, "Impression 3D");
        self.start_report(&ctx);
        let Some(r) = self.report else {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label(RichText::new("Contrôle du maillage…").small().color(theme::WEAK));
            });
            return;
        };
        let (icon, text, col) = if r.intersections_limited {
            ("⚠", "Contrôle des croisements incomplet", theme::DANGER)
        } else if r.printable() {
            ("✔", "Étanche, prêt à imprimer", theme::SUCCESS)
        } else {
            ("⚠", "À réparer avant d'imprimer", theme::DANGER)
        };
        ui.label(RichText::new(format!("{icon}  {text}")).strong().color(col));
        // Une valeur longue ne doit pas agrandir le panneau fixe et déplacer la vue 3D.
        let column_width = (ui.available_width() - 12.0) * 0.5;
        egui::Grid::new("controle").num_columns(2).max_col_width(column_width).spacing(vec2(12.0, 3.0)).show(ui, |ui| {
            for (i, (label, value, bad)) in r.rows().into_iter().enumerate() {
                let kind = Kind::ALL[i];
                if kind == Kind::SmallShell && r.shells > 0 {
                    if ui.selectable_label(self.show_components, RichText::new(label).small())
                        .on_hover_text("Afficher chaque morceau avec une couleur différente ; cliquer à nouveau pour retrouver les matières.")
                        .clicked()
                    {
                        self.set_component_colors(&ctx, frame, !self.show_components);
                    }
                } else if self.diagnostics.markers.total(kind) > 0 {
                    let active = self.diagnostics.visible && self.diagnostics.filter == Some(kind);
                    if ui.selectable_label(active, RichText::new(label).small())
                        .on_hover_text("Afficher ces défauts sur la pièce").clicked()
                    {
                        if self.show_components { self.set_component_colors(&ctx, frame, false); }
                        self.diagnostics.select_filter(Some(kind));
                        self.diagnostics.visible = true;
                    }
                } else {
                    ui.label(RichText::new(label).small().color(if bad { theme::TEXT } else { theme::WEAK }));
                }
                ui.label(RichText::new(value).small().color(if bad { theme::DANGER } else { theme::WEAK }));
                ui.end_row();
            }
        });
        self.component_controls(ui, frame);
        self.inspection_controls(ui);
        if r.intersections > 0 {
            ui.label(RichText::new("Paires de triangles qui se croisent ou se recouvrent.").small().color(theme::WEAK));
        }
        if r.intersections_limited {
            ui.label(RichText::new("La limite de calcul des croisements a été atteinte. Le total est partiel ; ce modèle ne peut pas être déclaré prêt à imprimer.").small().color(theme::DANGER));
            if !self.confirm_complete_analysis {
                if ui.add_enabled(!busy,egui::Button::new("Analyse complète…")).clicked() { self.confirm_complete_analysis=true; self.repair_after_analysis=false; }
            } else {
                ui.label(RichText::new("L'analyse complète peut durer plusieurs minutes et solliciter fortement le processeur et la mémoire sur un gros modèle. Elle est annulable et ne modifie pas le maillage.").small().color(theme::DANGER));
                let label=if self.repair_after_analysis { "Analyser complètement et réparer" } else { "Lancer l'analyse complète" };
                if ui.add_enabled(!busy,egui::Button::new(label)).clicked() { self.launch_report(&ctx,true); }
                if ui.button("Rester en contrôle rapide").clicked() { self.confirm_complete_analysis=false; self.repair_after_analysis=false; }
            }
        } else if self.complete_analysis {
            ui.label(RichText::new("Contrôle complet des croisements terminé").small().color(theme::WEAK));
        }
        if r.has_defects() {
            ui.add_enabled(!busy,egui::Checkbox::new(&mut self.s.remove_small, "Retirer les petits morceaux"))
                .on_hover_text("Retire les morceaux sous 0,02 % de la surface principale, y compris ceux révélés par la réparation. Décocher pour conserver ces détails isolés.");
        }
        let needed=!r.printable() || r.degenerate>0 || r.duplicate_vertices>0 || (self.s.remove_small && (r.small_shells>0 || r.attached_shells>0));
        {
            ui.add_enabled_ui(!busy && needed, |ui| {
                ui.horizontal(|ui| {
                    ui.label(RichText::new("Annulable avec Ctrl+Z").small().color(theme::WEAK));
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if theme::button(ui, "Réparer", true)
                            .on_hover_text("Nettoie le maillage, traite les contacts et corrige les croisements localement, dans l'ordre nécessaire")
                            .clicked()
                        {
                            self.repair(&ctx);
                        }
                    });
                });
            });
        }
        ui.label(RichText::new("Nettoyage, contacts et croisements sont traités dans l'ordre nécessaire. Une seule annulation avec Ctrl+Z.").small().color(theme::WEAK));
    }

    /// Coût et durée d'impression en résine, la pièce posée sur l'axe vertical choisi.
    fn print_estimate(&self, m: &Model) -> crate::cost::Estimate {
        let st = m.stats_mm();
        let size = st.max - st.min;
        let size = match self.up() {
            UpAxis::Z => [size.x, size.y, size.z],
            UpAxis::Y => [size.x, size.z, size.y],
        };
        crate::cost::estimate(st.volume, size, &self.s.print)
    }

    /// Liste des imprimantes : en choisir une reprend son volume d'impression et sa vitesse.
    fn printer_choice(&mut self, ui: &mut egui::Ui) {
        let current = crate::printers::find(&self.s.printer);
        let edited = current.is_none_or(|p| !p.matches(&self.s.print));
        let text = match current {
            Some(p) if !edited => p.name.to_string(),
            Some(p) => format!("{} (volume modifié)", p.name),
            None => "Personnalisée".to_string(),
        };
        ui.horizontal(|ui| {
            ui.label(RichText::new("Imprimante").color(theme::WEAK));
            egui::ComboBox::from_id_salt("imprimante").selected_text(text).width((ui.available_width() - 4.0).max(80.0)).show_ui(ui, |ui| {
                for p in crate::printers::PRINTERS {
                    let chosen = !edited && current.is_some_and(|c| std::ptr::eq(c, p));
                    if ui.selectable_label(chosen, p.name).clicked() {
                        p.apply(&mut self.s.print);
                        self.s.printer = p.name.to_string();
                    }
                }
            })
            .response
            .on_hover_text("Volume d'impression d'après la fiche du fabricant. Une autre machine : choisir la plus proche puis régler son volume dans « Réglages résine et imprimante ».");
        });
    }

    fn cost_section(&mut self, ui: &mut egui::Ui) {
        let Some(m) = self.model.clone() else { return };
        ui.add_space(8.0);
        theme::heading(ui, "Coût d'impression (résine)");
        self.printer_choice(ui);
        let e = self.print_estimate(&m);
        egui::Grid::new("cout").num_columns(2).spacing(vec2(12.0, 3.0)).show(ui, |ui| {
            let row = |ui: &mut egui::Ui, k: &str, v: String| {
                ui.label(RichText::new(k).color(theme::WEAK));
                ui.label(RichText::new(v).color(theme::TEXT));
                ui.end_row();
            };
            row(ui, "Pièce", format!("{} ml", decimal(e.part_ml, 1)));
            row(ui, "Résine", format!("{} ml · {} g", decimal(e.resin_ml, 1), decimal(e.grams, 0)));
            row(ui, "Coût matière", euros(e.euros));
            row(ui, "Hauteur", format!("{} mm · {} couches", decimal(e.height_mm, 1), group(e.layers as usize)));
            row(ui, "Durée", format!("≈ {}", crate::cost::duration(e.seconds)));
        });
        let [w, d, h] = self.s.print.build_mm;
        if e.fits {
            ui.label(RichText::new("✔  Tient sur le plateau").small().color(theme::SUCCESS));
        } else {
            ui.label(
                RichText::new(format!("⚠  Trop grand pour le plateau ({} × {} × {} mm) : réduire ou découper", num(w), num(d), num(h)))
                    .small()
                    .color(theme::DANGER),
            );
        }
        if self.report.is_some_and(|r| !r.printable()) {
            ui.label(RichText::new("Volume approximatif : le modèle n'est pas étanche, le réparer d'abord.").small().color(theme::DANGER));
        }
        ui.collapsing("Réglages résine et imprimante", |ui| {
            let p = &mut self.s.print;
            egui::Grid::new("reglages_resine").num_columns(2).spacing(vec2(10.0, 4.0)).show(ui, |ui| {
                let field = |ui: &mut egui::Ui, label: &str, tip: &str, value: &mut f32, speed: f64, range: std::ops::RangeInclusive<f32>, decimals: usize, suffix: &str| {
                    ui.label(RichText::new(label).color(theme::WEAK)).on_hover_text(tip);
                    ui.add(egui::DragValue::new(value).speed(speed).range(range).max_decimals(decimals).suffix(suffix));
                    ui.end_row();
                };
                field(ui, "Prix", "Prix de la résine au litre", &mut p.price_per_l, 0.1, 0.0..=1000.0, 2, " €/L");
                field(ui, "Supports", "Résine en plus de la pièce : supports, radeau, pertes", &mut p.supports_pct, 0.5, 0.0..=300.0, 0, " %");
                field(ui, "Masse volumique", "Grammes par millilitre de résine (environ 1,1)", &mut p.density, 0.01, 0.5..=3.0, 2, " g/ml");
                field(ui, "Couche", "Épaisseur d'une couche", &mut p.layer_mm, 0.005, 0.01..=0.3, 3, " mm");
                field(ui, "Temps par couche", "Exposition, levée et retour compris", &mut p.layer_s, 0.1, 0.1..=120.0, 1, " s");
                ui.label(RichText::new("Premières couches").color(theme::WEAK)).on_hover_text("Couches de base, plus longues pour coller au plateau");
                ui.add(egui::DragValue::new(&mut p.bottom_layers).speed(0.2).range(0..=100));
                ui.end_row();
                field(ui, "Leur durée", "Durée d'une couche de base", &mut p.bottom_s, 0.5, 0.0..=600.0, 1, " s");
                field(ui, "Supports sous la pièce", "Hauteur ajoutée par les supports", &mut p.lift_mm, 0.5, 0.0..=100.0, 1, " mm");
                for (i, axis) in ["Plateau largeur", "Plateau profondeur", "Hauteur maximale"].into_iter().enumerate() {
                    field(ui, axis, "Volume d'impression de l'imprimante", &mut p.build_mm[i], 0.5, 1.0..=2000.0, 2, " mm");
                }
            });
            if ui.button("Remettre les valeurs par défaut").on_hover_text("Résine à 15 €/L, couches de 0,05 mm, volume et vitesse de l'imprimante choisie").clicked() {
                *p = crate::cost::PrintSettings::default();
                if let Some(printer) = crate::printers::find(&self.s.printer) {
                    printer.apply(p);
                }
            }
            ui.label(RichText::new("La durée ne dépend que de la hauteur : plusieurs pièces côte à côte prennent le même temps. Pour caler le temps par couche, comparer une fois avec la durée donnée par le trancheur.").small().color(theme::WEAK));
        });
    }

    fn volume_controls(&mut self, ui: &mut egui::Ui, busy: bool) {
        let ctx = ui.ctx().clone();
        ui.add_enabled_ui(!busy, |ui| {
                if self.rebuild_step_mm <= 0.0 && let Some(model) = &self.model {
                    self.rebuild_step_mm = ((model.stats.max - model.stats.min).max_element() * model.unit_mm / 320.0).max(0.0001);
                }
                ui.horizontal(|ui| {
                    ui.label("Pas de reconstruction");
                    ui.add(egui::DragValue::new(&mut self.rebuild_step_mm).speed(0.005).range(0.0001..=100000.0).max_decimals(3).suffix(" mm"));
                });
                if let Some(model) = &self.model && let Ok(plan) = repair::volume::Plan::new(&model.mesh,f64::from(self.rebuild_step_mm / model.unit_mm)) {
                    ui.label(RichText::new(format!("Pas utilisé : {:.3} mm · {:.1} M de points",plan.step*f64::from(model.unit_mm),plan.points() as f64/1e6)).small().color(theme::WEAK));
                }
                ui.label(RichText::new("Reconstruit et fusionne le volume. Les détails plus fins que le pas et les fragments minuscules peuvent disparaître. Les textures sont converties en couleurs. Annulable avec Ctrl+Z.").small().color(theme::WEAK));
                if ui.button("Reconstruire tout le volume").clicked() { self.correct_intersections(&ctx); }
            });
    }

    fn set_component_colors(&mut self, ctx: &egui::Context, frame: &eframe::Frame, visible: bool) {
        if visible && !self.show_components { self.fit(); }
        self.show_components = visible;
        if visible { self.diagnostics.visible = false; self.thin.show = false; }
        if !visible || (self.component_mesh.is_some() && self.component_ready_view.as_ref() == Some(&self.component_view)) {
            self.refresh_display_mesh(ctx, frame);
            return;
        }
        self.start_component_mesh(ctx);
    }

    fn start_component_mesh(&mut self, ctx: &egui::Context) {
        if self.component_job.is_some() { return; }
        let (Some(model), Some(components)) = (self.model.clone(), self.components.clone()) else {
            self.show_components = false;
            return;
        };
        let source = model.clone();
        let view = self.component_view.clone();
        let requested = view.clone();
        let (tx, rx) = channel();
        let ctx2 = ctx.clone();
        std::thread::spawn(move || {
            let _ = tx.send(components.display_mesh(&source.mesh, &requested));
            ctx2.request_repaint();
        });
        self.component_job = Some((model, view, rx));
    }

    fn frame_component_bounds(&mut self, min: Vec3, max: Vec3) {
        let Some(scene) = self.scene else { return };
        let (mut lo, mut hi) = (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY));
        for k in 0..8 {
            let p = Vec3::new(if k & 1 == 0 { min.x } else { max.x }, if k & 2 == 0 { min.y } else { max.y }, if k & 4 == 0 { min.z } else { max.z });
            let p = scene.model_mat.transform_point3(p);
            lo = lo.min(p); hi = hi.max(p);
        }
        self.camera.frame((lo + hi) * 0.5, (hi - lo).length() * 0.5);
    }

    fn frame_piece(&mut self, piece: usize) {
        if let Some((min, max)) = self.components.as_ref().and_then(|c| c.bounds(piece)) {
            let by = self.component_view.offset(piece);
            self.frame_component_bounds(min + by, max + by);
        }
    }

    fn delete_piece(&mut self, ctx: &egui::Context, piece: usize) {
        let Some(components) = self.components.clone().filter(|c| c.pieces.len() > 1 && piece < c.pieces.len()) else { return };
        self.edit(ctx, "Suppression d'un morceau", move |m| {
            let mesh = components.extract(&m.mesh, piece, false);
            anyhow::ensure!(!mesh.indices.is_empty(), "Le dernier morceau ne peut pas être supprimé");
            Ok(Edit { model: m.with_mesh(mesh, m.smooth), note: format!("Morceau {} supprimé · Ctrl+Z pour annuler", piece + 1), warning: None, refit: true, measurement: None })
        });
    }

    /// Maillage coloré affiché à la place du modèle (carte des parois ou morceaux).
    fn display_override(&self) -> Option<Arc<crate::mesh::Mesh>> {
        if self.thin.show && let Some(m) = &self.thin.mesh {
            return Some(m.clone());
        }
        self.show_components.then(|| self.component_mesh.clone()).flatten()
    }

    fn refresh_display_mesh(&mut self, ctx: &egui::Context, frame: &eframe::Frame) {
        let Some(model) = self.model.clone() else { return };
        let colored = self.display_override().or_else(|| self.framed.clone());
        if let (Some(renderer), Some(rs)) = (&mut self.renderer, frame.wgpu_render_state())
            && let Err(error) = renderer.set_mesh(rs, colored.as_deref().unwrap_or(&model.mesh))
        {
            self.show_components = false;
            self.thin.show = false;
            self.toast(ctx, format!("Coloration impossible : {error}"), true, None);
            return;
        }
        self.pt_job = None;
        self.edges_job = None;
        if self.s.edges { self.start_edges(ctx); }
        ctx.request_repaint();
    }

    fn component_controls(&mut self, ui: &mut egui::Ui, frame: &eframe::Frame) {
        let Some(components) = self.components.clone().filter(|c| !c.pieces.is_empty()) else { return };
        let ctx = ui.ctx().clone();
        let mut visible = self.show_components;
        if ui.checkbox(&mut visible, "Gérer les morceaux").changed() {
            self.set_component_colors(&ctx, frame, visible);
        }
        if !self.show_components { return; }
        if self.component_job.is_some() { ui.horizontal(|ui| { ui.spinner(); ui.label("Préparation de la vue…"); }); }
        ui.label(RichText::new("Cliquer sur la pièce ou dans la liste pour sélectionner. Sélection en jaune.").small().color(theme::WEAK));
        let before = self.component_view.clone();
        let busy = self.editing.is_some();
        let mut delete = None;
        let mut export = None;
        ui.add_enabled_ui(!busy, |ui| {
            if let Some(piece) = self.component_view.selected {
                ui.label(RichText::new(format!("Morceau {} sélectionné", piece + 1)).strong());
                ui.horizontal_wrapped(|ui| {
                    if ui.button("Cadrer").clicked() { self.frame_piece(piece); }
                    if ui.button("Isoler").clicked() { self.component_view.isolate(piece); self.frame_piece(piece); }
                    let can_hide = self.component_view.visible.iter().filter(|&&v| v).count() > 1 || !self.component_view.is_visible(piece);
                    let label = if self.component_view.is_visible(piece) { "Masquer" } else { "Afficher" };
                    if ui.add_enabled(can_hide, egui::Button::new(label)).clicked() { self.component_view.set_visible(piece, !self.component_view.is_visible(piece)); }
                });
                ui.horizontal_wrapped(|ui| {
                    ui.add_enabled_ui(self.exporting.is_none(), |ui| {
                        ui.menu_button("Exporter ce morceau…", |ui| {
                            for f in Format::ALL { if ui.button(f.label()).clicked() { ui.close(); export = Some((piece, f)); } }
                        });
                    });
                    if ui.add_enabled(components.pieces.len() > 1, egui::Button::new("Supprimer"))
                        .on_hover_text("Retire uniquement ce morceau du modèle. Annulable avec Ctrl+Z.").clicked() { delete = Some(piece); }
                });
                self.unite_controls(ui, piece, components.pieces.len());
            }
            ui.horizontal(|ui| {
                if ui.button("Tout afficher").clicked() { self.component_view.show_all(); self.fit(); }
                if ui.add_enabled(self.component_view.selected.is_some(), egui::Button::new("Désélectionner")).clicked() { self.component_view.selected = None; }
            });
            ui.label(RichText::new("Masquer et isoler changent la vue. Le menu Exporter du haut garde le modèle entier.").small().color(theme::WEAK));
            egui::CollapsingHeader::new("Liste des morceaux").default_open(true).show(ui, |ui| {
                let row_height = ui.text_style_height(&egui::TextStyle::Body) + 8.0;
                egui::ScrollArea::vertical().id_salt("liste_morceaux").max_height(190.0)
                    .show_rows(ui, row_height, components.pieces.len(), |ui, range| {
                        let visible_count = self.component_view.visible.iter().filter(|&&v| v).count();
                        for i in range {
                            let piece = &components.pieces[i];
                            ui.horizontal(|ui| {
                                let mut on = self.component_view.is_visible(i);
                                if ui.add_enabled(!on || visible_count > 1, egui::Checkbox::without_text(&mut on))
                                    .on_hover_text("Visible dans la vue 3D").changed() { self.component_view.set_visible(i, on); }
                                let c = piece.color;
                                ui.colored_label(Color32::from_rgb(c[0], c[1], c[2]), "■");
                                if ui.selectable_label(self.component_view.selected == Some(i), format!("{} · {} triangles", i + 1, group(piece.triangles))).clicked() { self.component_view.selected = Some(i); }
                            });
                        }
                    });
            });
        });
        if before != self.component_view { self.start_component_mesh(&ctx); }
        if let Some(piece) = delete { self.delete_piece(&ctx, piece); }
        if let Some((piece, format)) = export { self.export_piece(&ctx, format, Some(piece)); }
    }

    fn inspection_controls(&mut self, ui: &mut egui::Ui) {
        if self.diagnostics.markers.len(None) == 0 {
            return;
        }
        ui.checkbox(&mut self.diagnostics.visible, "Montrer les défauts")
            .on_hover_text("Repères visibles à travers la pièce ; le modèle reste inchangé");
        if !self.diagnostics.visible {
            return;
        }
        let mut filter = self.diagnostics.filter;
        egui::ComboBox::from_id_salt("filtre_defauts")
            .selected_text(filter.map_or("Tous les défauts", Kind::label))
            .width(ui.available_width() - 8.0)
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut filter, None, "Tous les défauts");
                for kind in Kind::ALL {
                    let total = self.diagnostics.markers.total(kind);
                    if total > 0 {
                        ui.selectable_value(&mut filter, Some(kind), format!("{} ({total})", kind.label()));
                    }
                }
            });
        self.diagnostics.select_filter(filter);
        let count = self.diagnostics.markers.len(filter);
        let total = self.diagnostics.markers.total_for(filter);
        ui.horizontal(|ui| {
            if ui.button("←").on_hover_text("Repère précédent et cadrage").clicked() {
                self.diagnostics.step(false);
                self.frame_diagnostic(false);
            }
            ui.label(format!("Repère {} / {}", self.diagnostics.selected + 1, group(count)));
            if ui.button("→").on_hover_text("Repère suivant et cadrage").clicked() {
                self.diagnostics.step(true);
                self.frame_diagnostic(false);
            }
        });
        ui.horizontal(|ui| {
            if ui.button("Cadrer ce repère").clicked() {
                self.frame_diagnostic(false);
            }
            if ui.button("Vue d'ensemble").on_hover_text("Cadrer tous les repères du filtre").clicked() {
                self.frame_diagnostic(true);
            }
        });
        if let Some((kind, _)) = self.diagnostics.markers.entries(filter).nth(self.diagnostics.selected) {
            ui.label(RichText::new(kind.label()).small().color(kind.color()));
        }
        ui.label(RichText::new("Repères à travers la pièce. Un cercle signale le repère actif, même minuscule.").small().color(theme::WEAK));
        if count < total {
            ui.label(RichText::new(format!("Affichage limité : {} repères sur {}. Le bilan reste complet.", group(count), group(total)))
                .small().color(theme::WEAK));
        }
    }

    fn frame_diagnostic(&mut self, all: bool) {
        let Some(scene) = self.scene else { return };
        if let Some((min, max)) = self.diagnostics.bounds(scene.model_mat, all) {
            let radius = ((max - min).length() * 0.65).max(scene.radius * 0.015);
            self.camera.frame((min + max) * 0.5, radius);
            // Garder les plans de coupe du modèle entier en examinant un détail.
            self.camera.radius = scene.radius;
        }
    }

    fn look_tab(&mut self, ui: &mut egui::Ui, frame: &eframe::Frame) {
        let ctx = ui.ctx().clone();
        theme::heading(ui, "Fond");
        ui.horizontal(|ui| {
            for (b, l) in [
                (Backdrop::Graphite, "Graphite"),
                (Backdrop::Studio, "Studio"),
                (Backdrop::Light, "Clair"),
            ] {
                if theme::chip(ui, l, self.s.backdrop == b).clicked() {
                    self.s.backdrop = b;
                }
            }
        });
        ui.add_space(4.0);
        theme::heading(ui, "Matière");
        ui.horizontal(|ui| {
            ui.label("Couleur du modèle");
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.color_edit_button_srgb(&mut self.s.color);
            });
        });
        ui.horizontal_wrapped(|ui| {
            for c in theme::SWATCHES {
                let (r, resp) = ui.allocate_exact_size(vec2(22.0, 22.0), Sense::click());
                let sel = self.s.color == c;
                ui.painter().circle_filled(r.center(), 9.0, Color32::from_rgb(c[0], c[1], c[2]));
                if sel || resp.hovered() {
                    ui.painter().circle_stroke(r.center(), 10.5, Stroke::new(1.5, theme::ACCENT));
                }
                if resp.clicked() {
                    self.s.color = c;
                }
            }
        });
        let has_colors = self.model.as_ref().is_some_and(|m| m.mesh.colors.is_some());
        ui.add_enabled(has_colors, egui::Checkbox::new(&mut self.s.file_colors, "Couleurs et textures du fichier"));
        ui.label(RichText::new("Exposition").color(theme::WEAK));
        ui.add(egui::Slider::new(&mut self.s.exposure, 0.4..=2.0).show_value(false));
        ui.label(RichText::new("Brillance").color(theme::WEAK));
        ui.add(egui::Slider::new(&mut self.s.gloss, 0.0..=1.0).show_value(false));

        ui.add_space(8.0);
        theme::heading(ui, "Rendu réaliste");
        ui.horizontal_wrapped(|ui| {
            let now = (
                self.s.color,
                self.s.gloss,
                self.s.metal,
                self.s.transmission,
                self.s.ior,
                self.s.density,
                self.s.scatter,
                self.s.wood,
                self.s.backlit,
            );
            for p in Preset::ALL {
                if theme::chip(ui, p.label(), now == p.matter()).clicked() {
                    p.apply(&mut self.s);
                    self.s.realistic = true;
                }
            }
        });
        ui.label(RichText::new("Métal").color(theme::WEAK));
        ui.add(egui::Slider::new(&mut self.s.metal, 0.0..=1.0).show_value(false));
        ui.label(RichText::new("Translucidité").color(theme::WEAK));
        ui.add(egui::Slider::new(&mut self.s.transmission, 0.0..=1.0).show_value(false));
        ui.add_enabled_ui(self.s.transmission > 0.0, |ui| {
            ui.label(RichText::new("Opacité (par mm)").color(theme::WEAK));
            ui.add(egui::Slider::new(&mut self.s.density, 0.0..=4.0).logarithmic(true).smallest_positive(0.001));
            ui.label(RichText::new("Diffusion").color(theme::WEAK))
                .on_hover_text("0 : limpide comme le verre ; 1 : laiteuse, la lumière s'étale en traversant, comme dans une lithophanie");
            ui.add(egui::Slider::new(&mut self.s.scatter, 0.0..=1.0).show_value(false));
        });
        ui.checkbox(&mut self.s.wood, "Veines de bois");
        ui.checkbox(&mut self.s.backlit, "Éclairé par l'arrière")
            .on_hover_text("Un panneau lumineux derrière la pièce, comme une boîte lumineuse");
        ui.checkbox(&mut self.s.realistic, "Lancer de rayons (R)")
            .on_hover_text("Ombres douces, reflets et lumière indirecte, calculés par la carte graphique");
        ui.label(RichText::new("Qualité (échantillons par pixel)").color(theme::WEAK));
        ui.add(egui::Slider::new(&mut self.s.max_samples, 32..=4096).logarithmic(true));
        let ready = self.s.realistic && self.renderer.as_ref().is_some_and(|r| r.pt.has_scene());
        if ui
            .add_enabled(ready, egui::Button::new("📷  Enregistrer l'image…"))
            .on_hover_text("Image PNG à la taille de la vue")
            .clicked()
        {
            self.save_render(&ctx, frame);
        }
    }

    fn lithophane_tab(&mut self, ui: &mut egui::Ui) {
        let ctx = ui.ctx().clone();
        let busy = self.loading.is_some();
        theme::heading(ui, "Image");
        if ui.add_enabled(!busy, egui::Button::new("Choisir une image…")).clicked() {
            let mut d = rfd::FileDialog::new()
                .set_title("Image pour la lithophanie")
                .add_filter("Images", lithophane::EXTENSIONS);
            if let Some(dir) = &self.s.last_dir {
                d = d.set_directory(dir);
            }
            if let Some(p) = d.pick_file() {
                self.open(&ctx, p);
            }
        }
        match self.litho_image.as_ref().and_then(|p| p.file_name()) {
            Some(n) => ui.label(n.to_string_lossy()),
            None => ui.label(
                RichText::new("PNG, JPEG ou WebP, à choisir ici ou à glisser dans la fenêtre. Clair = fin, sombre = épais.")
                    .color(theme::WEAK),
            ),
        };
        ui.add_space(4.0);
        theme::heading(ui, "Plaque");
        let p = &mut self.s.litho;
        egui::Grid::new("litho").num_columns(2).spacing(vec2(10.0, 6.0)).show(ui, |ui| {
            let rows: [(&str, &mut f32, f32, f32, &str); 7] = [
                ("Largeur image", &mut p.image_w_mm, 5.0, 1000.0, "Sans le cadre"),
                ("Hauteur image", &mut p.image_h_mm, 5.0, 1000.0, "Sans le cadre"),
                ("Cadre (marge)", &mut p.frame_mm, 0.0, 30.0, "Largeur du cadre autour de l'image"),
                ("Profondeur cadre", &mut p.frame_depth_mm, 0.2, 20.0, "Épaisseur du cadre"),
                ("Épaisseur mini", &mut p.min_mm, 0.2, 5.0, "Zones les plus claires"),
                ("Épaisseur maxi", &mut p.max_mm, 0.4, 20.0, "Zones les plus sombres"),
                ("Détail", &mut p.step_mm, 0.05, 1.0, "Distance entre deux points du relief"),
            ];
            for (label, v, min, max, hint) in rows {
                ui.label(RichText::new(label).color(theme::WEAK)).on_hover_text(hint);
                ui.add(egui::DragValue::new(v).speed(0.05).range(min..=max).max_decimals(2).suffix(" mm"));
                ui.end_row();
            }
        });
        p.max_mm = p.max_mm.max(p.min_mm);
        if ui.button("Échanger largeur et hauteur").clicked() {
            std::mem::swap(&mut p.image_w_mm, &mut p.image_h_mm);
        }
        ui.label(format!("Plaque totale : {:.1} × {:.1} mm", p.image_w_mm + 2.0 * p.frame_mm, p.image_h_mm + 2.0 * p.frame_mm));
        ui.add_space(4.0);
        let ready = self.litho_image.is_some() && !busy;
        if ui.add_enabled_ui(ready, |ui| theme::button(ui, "Générer", true)).inner.clicked() && !self.must_ask(leave::Leaving::Lithophane) {
            self.generate_lithophane(&ctx);
        }
        ui.label(
            RichText::new("Une image d'autres proportions est recadrée au centre, sans déformation. Le résultat s'exporte en STL par le menu Exporter ; l'image se lit à l'endroit côté relief.")
                .color(theme::WEAK),
        );
        ui.add_space(8.0);
        self.showcase_section(ui);
    }

    /// Cadre d'aperçu : sa propre boîte montrée autour de la plaque.
    fn showcase_section(&mut self, ui: &mut egui::Ui) {
        let ctx = ui.ctx().clone();
        theme::heading(ui, "Cadre d'aperçu");
        let loading = self.frame_job.is_some();
        ui.horizontal(|ui| {
            if ui.add_enabled(!loading, egui::Button::new("Choisir le cadre…")).clicked() {
                let mut d = rfd::FileDialog::new()
                    .set_title("Cadre ou boîte autour de la lithophanie")
                    .add_filter("Modèles 3D", import::EXTENSIONS);
                if let Some(dir) = &self.s.last_dir {
                    d = d.set_directory(dir);
                }
                if let Some(p) = d.pick_file() {
                    self.load_frame(&ctx, p);
                }
            }
            if self.frame.is_some() && ui.button("Retirer le cadre").clicked() {
                self.frame = None;
                self.s.showcase = None;
                self.framed_dirty = true;
            }
            if loading {
                ui.spinner();
            }
        });
        match &self.frame {
            Some(f) => {
                ui.label(&f.name);
                if ui.checkbox(&mut self.s.show_showcase, "Montrer la plaque dans le cadre").changed() {
                    self.framed_dirty = true;
                }
                if let Some(m) = &self.model
                    && m.standing.is_some()
                    && showcase::mismatch(m, f).is_some_and(|e| e > 0.03)
                {
                    let [w, h] = f.slot();
                    ui.label(
                        RichText::new(format!(
                            "La plaque n'a pas les proportions de la place prévue dans le cadre ({:.2} : 1) : le cadre suit sa largeur.",
                            w / h
                        ))
                        .color(theme::WEAK),
                    );
                }
            }
            None => {
                ui.label(
                    RichText::new("Ton cadre ou ta boîte (GLB, OBJ, 3MF…), montré autour de la plaque pour voir le résultat ; il n'est jamais exporté. Un rectangle seul dans le modèle marque la place de l'image.")
                        .color(theme::WEAK),
                );
            }
        }
    }

    fn help_tab(&mut self, ui: &mut egui::Ui) {
        theme::heading(ui, "Export");
        ui.checkbox(&mut self.s.quick_export, "Export express")
            .on_hover_text("Enregistre à côté de l'original, sans fenêtre de dialogue");
        ui.label(
            RichText::new("L'axe vertical est converti automatiquement : Z pour STL et 3MF, Y pour OBJ, GLB, FBX et USDZ. Les retouches (taille, maillage) sont incluses.")
                .small()
                .color(theme::WEAK),
        );

        #[cfg(windows)]
        {
            ui.add_space(8.0);
            theme::heading(ui, "Explorateur Windows");
            let on = *self.assoc.get_or_insert_with(crate::assoc::is_registered);
            ui.label(
                RichText::new(if on {
                    "Les fichiers 3D ont un aperçu et s'ouvrent avec Orbite (« Ouvrir avec »)."
                } else {
                    "Aperçu des modèles dans l'explorateur et ouverture par double-clic, pour tous les formats lus."
                })
                .small()
                .color(theme::WEAK),
            );
            let (label, run): (&str, fn() -> Result<()>) = if on {
                ("Retirer l'association", crate::assoc::unregister)
            } else {
                ("Associer les fichiers 3D", crate::assoc::register)
            };
            let ctx = ui.ctx().clone();
            if let Some(rx) = &self.assoc_job {
                ui.horizontal(|ui| {
                    ui.spinner();
                    ui.label(RichText::new("Mise à jour du registre…").small().color(theme::WEAK));
                });
                if let Ok((was_on, r)) = rx.try_recv() {
                    self.assoc_job = None;
                    self.assoc = None;
                    match r {
                        Ok(()) if was_on => self.toast(&ctx, "Association retirée", false, None),
                        Ok(()) => self.toast(
                            &ctx,
                            "Fichiers associés. Pour le double-clic : clic droit › Ouvrir avec › Orbite › Toujours",
                            false,
                            None,
                        ),
                        Err(e) => self.toast(&ctx, format!("Échec : {e}"), true, None),
                    }
                }
            } else if ui.button(label).clicked() {
                let (tx, rx) = channel();
                std::thread::spawn(move || {
                    let _ = tx.send((on, run()));
                    ctx.request_repaint();
                });
                self.assoc_job = Some(rx);
            }
        }

        ui.add_space(8.0);
        theme::heading(ui, "Raccourcis");
        for (k, d) in [
            ("Clic gauche", "Orbiter"),
            ("Clic droit / milieu", "Déplacer"),
            ("Maj + clic gauche", "Déplacer"),
            ("Molette", "Zoom"),
            ("Double-clic / F", "Recadrer"),
            ("1 2 3 4 5 6 0", "Vues"),
            ("W  G  O  L  I", "Arêtes, grille, ortho, lisse, infos"),
            ("R", "Rendu réaliste"),
            ("Ctrl+Z", "Annuler une retouche"),
            ("Ctrl+O / Ctrl+S", "Ouvrir / exporter"),
        ] {
            ui.horizontal(|ui| {
                ui.label(RichText::new(k).monospace().small().color(theme::TEXT));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.label(RichText::new(d).small().color(theme::WEAK));
                });
            });
        }
    }

    // ------------------------------------------------------------ vue 3D

    fn viewport(&mut self, ui: &mut egui::Ui, frame: &eframe::Frame) {
        let ctx = ui.ctx().clone();
        egui::CentralPanel::no_frame().show(ui, |ui| {
            let rect = ui.max_rect();
            #[cfg(test)]
            { self.test_viewport = Some(rect); }
            let resp = ui.allocate_rect(rect, Sense::click_and_drag());

            // Navigation
            if self.model.is_some() {
                let shift = ui.input(|i| i.modifiers.shift);
                let d = resp.drag_delta();
                // Le gizmo du plan de coupe prend la souris avant la caméra
                if self.cut_gizmo(&resp, &ctx) || self.unite_gizmo(&resp, &ctx) {
                } else if resp.dragged_by(egui::PointerButton::Primary) && !shift {
                    self.camera.orbit(d.x, d.y);
                } else if resp.dragged_by(egui::PointerButton::Secondary)
                    || resp.dragged_by(egui::PointerButton::Middle)
                    || (resp.dragged_by(egui::PointerButton::Primary) && shift)
                {
                    self.camera.pan(d.x, d.y, rect.height());
                }
                if resp.hovered() {
                    let (scroll, pinch) = ui.input(|i| (i.smooth_scroll_delta.y, i.zoom_delta()));
                    if scroll != 0.0 {
                        self.camera.zoom(scroll);
                    }
                    if pinch != 1.0 {
                        self.camera.goal.distance /= pinch;
                    }
                }
                if resp.double_clicked() && !self.measure.enabled && !self.hollow_picks.placing && !self.text_picks.placing {
                    self.fit();
                }
                if resp.dragged() {
                    ctx.set_cursor_icon(egui::CursorIcon::Grabbing);
                }
            } else if resp.clicked() && self.loading.is_none() {
                self.open_dialog(&ctx);
            }

            let dt = ui.input(|i| i.stable_dt).min(0.05);
            if self.camera.update(dt) {
                ctx.request_repaint();
            }

            // Rendu GPU
            let ppp = ctx.pixels_per_point();
            let size = [
                (rect.width() * ppp).round() as u32,
                (rect.height() * ppp).round() as u32,
            ];
            self.camera.ortho = self.s.ortho;
            let aspect = rect.width() / rect.height().max(1.0);
            let u = self.uniforms(aspect);
            let mvp = Mat4::from_cols_array_2d(&u.view_proj) * Mat4::from_cols_array_2d(&u.model);
            let mut measure_hover = None;
            let mut hole_hover = None;
            let mut text_hover = None;
            let picking = self.measure.enabled || self.hollow_picks.placing || self.text_picks.placing;
            if (self.show_components || picking) && self.component_job.is_none() && self.editing.is_none()
                && ((picking && resp.hovered()) || resp.clicked_by(egui::PointerButton::Primary))
                && let Some(pos) = resp.hover_pos().or_else(|| resp.interact_pointer_pos())
                && let (Some(model), Some(components)) = (&self.model, &self.components)
            {
                let inverse = mvp.inverse();
                let x = (pos.x - rect.left()) / rect.width() * 2.0 - 1.0;
                let y = 1.0 - (pos.y - rect.top()) / rect.height() * 2.0;
                let near = inverse.project_point3(Vec3::new(x, y, 0.0));
                let far = inverse.project_point3(Vec3::new(x, y, 1.0));
                let hit = components.hit(&model.mesh, self.show_components.then_some(&self.component_view), near, (far - near).normalize_or_zero(), near.distance(far));
                if self.text_picks.placing && !self.measure.enabled {
                    if let Some(hit) = &hit {
                        let t = &model.mesh.indices[hit.triangle * 3..hit.triangle * 3 + 3];
                        let [a, b, c] = [t[0], t[1], t[2]].map(|i| Vec3::from(model.mesh.positions[i as usize]));
                        let normal = (b - a).cross(c - a);
                        // Haut de l'écran, dans le repère du fichier.
                        let up = Mat4::from_cols_array_2d(&u.model).inverse().transform_vector3(self.camera.basis().2);
                        let toward = (far - near).normalize_or_zero();
                        text_hover = self.text_placement(hit.point, normal, toward, up);
                        if resp.clicked_by(egui::PointerButton::Primary) { self.text_click(hit.point, normal, toward, up); ctx.request_repaint(); }
                    }
                } else if self.hollow_picks.placing && !self.measure.enabled {
                    if let Some(hit) = &hit {
                        hole_hover = Some(hit.point);
                        if resp.clicked_by(egui::PointerButton::Primary) { self.hollow_click(hit.point); ctx.request_repaint(); }
                    }
                } else if self.measure.enabled {
                    if let Some(hit) = hit {
                        let point = if self.measure.snap {
                            model.mesh.indices[hit.triangle*3..hit.triangle*3+3].iter().map(|&i| Vec3::from(model.mesh.positions[i as usize]))
                                .filter_map(|point| { let p=mvp*point.extend(1.0); diagnostics::clip_segment(p,p).map(|_| (point,diagnostics::screen(p,rect).distance_sq(pos))) })
                                .min_by(|a,b| a.1.total_cmp(&b.1)).map_or(hit.point,|v| v.0)
                        } else { hit.point };
                        measure_hover = Some(point);
                        if resp.clicked_by(egui::PointerButton::Primary) { self.measure.add(point,model.unit_mm); ctx.request_repaint(); }
                    }
                } else if resp.clicked_by(egui::PointerButton::Primary) && !self.placing_piece() {
                    let selected = hit.map(|h| h.piece);
                    if selected != self.component_view.selected { self.component_view.selected=selected; self.start_component_mesh(&ctx); }
                    if resp.double_clicked() && let Some(piece)=selected { self.frame_piece(piece); }
                }
            }
            // Le rendu réaliste ne sait pas couper : la coupe passe avant.
            let pt = (self.s.realistic && !self.section.on).then(|| self.pt_params(aspect, size));
            self.pt_busy = false;
            // Fenêtre en arrière-plan ou réduite : la carte graphique est laissée aux autres
            // programmes ; le rendu reprend où il en était au retour.
            self.pt_paused = ctx.input(|i| i.viewport().focused == Some(false) || i.viewport().minimized == Some(true));
            let budget = if self.pt_paused { 0.0 } else { pathtrace::BUDGET_MS };
            if let (Some(r), Some(rs)) = (&mut self.renderer, frame.wgpu_render_state()) {
                let flags = DrawFlags {
                    edges: self.s.edges && self.model.is_some(),
                    grid: self.s.grid && self.scene.is_some(),
                };
                let tex = match pt {
                    Some(p) if r.pt.has_scene() && self.model.is_some() => {
                        let (tex, more) = r.render_real(rs, &p, self.s.max_samples, budget);
                        self.pt_samples = r.pt.samples;
                        self.pt_busy = more;
                        if more {
                            ctx.request_repaint();
                        }
                        tex
                    }
                    _ => r.render(rs, size, &u, &flags),
                };
                ui.painter().image(
                    tex,
                    rect,
                    egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)),
                    Color32::WHITE,
                );
            } else {
                ui.painter().rect_filled(rect, 0.0, theme::BG);
                ui.painter().text(
                    rect.center(),
                    Align2::CENTER_CENTER,
                    "Accélération graphique indisponible",
                    egui::FontId::proportional(16.0),
                    theme::TEXT,
                );
            }

            if self.model.is_none() && self.loading.is_none() {
                self.empty_state(ui, rect, resp.hovered());
            }
            let mvp = Mat4::from_cols_array_2d(&u.view_proj) * Mat4::from_cols_array_2d(&u.model);
            self.diagnostics.paint(ui.painter(), rect, mvp);
            self.measure.paint(ui.painter(),rect,mvp,self.model.as_ref().map_or(1.0,|m| m.unit_mm),measure_hover);
            self.paint_hollow_picks(ui.painter(),rect,mvp,hole_hover);
            if self.s.tab == Tab::Retouch { self.paint_text_preview(ui.painter(), rect, mvp, text_hover); }
            self.paint_cut(ui.painter(), rect, mvp);
            self.paint_unite(ui.painter(), rect, mvp);
            self.paint_plate(ui.painter(), rect, mvp);
            self.overlays(ui, frame, rect);
        });
    }

    fn stage(&self) -> Stage<'_> {
        Stage {
            s: &self.s,
            camera: &self.camera,
            scene: self.scene,
            has_colors: self.model.as_ref().is_some_and(|m| m.mesh.colors.is_some()),
            component_colors: self.display_override().is_some(),
            flat: self.flat(),
            unit_mm: self.model.as_ref().map_or(1.0, |m| m.unit_mm),
            section: self.section_plane(),
        }
    }

    fn uniforms(&self, aspect: f32) -> Uniforms {
        self.stage().uniforms(aspect)
    }

    fn pt_params(&self, aspect: f32, size: [u32; 2]) -> pathtrace::Params {
        let mut p = self.stage().pt_params(aspect, size);
        if self.display_override().is_some() {
            p.base_color[3] = 1.0;
            p.mat = [0.0, 0.0, 1.5, 0.0];
            p.medium[0] = 0.0;
            p.medium[2] = 0.0;
            p.back[3] = 0.0;
        }
        p
    }

    fn empty_state(&self, ui: &egui::Ui, rect: egui::Rect, hovered: bool) {
        let p = ui.painter();
        let c = rect.center();
        let card = egui::Rect::from_center_size(c, vec2(420.0, 230.0));
        let accent = if hovered {
            theme::ACCENT
        } else {
            theme::LINE_STRONG
        };
        p.rect(
            card,
            CornerRadius::same(18),
            Color32::from_black_alpha(60),
            Stroke::new(1.5, accent),
            egui::StrokeKind::Inside,
        );
        theme::paint_logo(p, c - vec2(0.0, 58.0), 30.0, theme::ACCENT);
        p.text(
            c + vec2(0.0, 6.0),
            Align2::CENTER_CENTER,
            "Déposez un fichier 3D ici",
            egui::FontId::proportional(21.0),
            theme::TEXT,
        );
        p.text(
            c + vec2(0.0, 36.0),
            Align2::CENTER_CENTER,
            "ou cliquez pour parcourir · Ctrl+O",
            egui::FontId::proportional(14.0),
            theme::WEAK,
        );
    }

    fn overlays(&mut self, ui: &mut egui::Ui, frame: &eframe::Frame, rect: egui::Rect) {
        let ctx = ui.ctx().clone();
        let now = Self::now(&ctx);

        let thin_legend = self.thin_legend(&ctx, rect);
        if !thin_legend && self.show_components && self.component_mesh.is_some() {
            let count = self.components.as_ref().map_or(0, |c| c.pieces.len());
            egui::Area::new(egui::Id::unique("legende_morceaux"))
                .pivot(Align2::LEFT_TOP)
                .fixed_pos(rect.left_top() + vec2(16.0, 16.0))
                .interactable(false)
                .show(&ctx, |ui| {
                    theme::card().show(ui, |ui| {
                        ui.label(RichText::new(format!("{} morceaux en couleurs", group(count))).strong());
                        let text = self.component_view.selected.map_or_else(|| "Cliquer sur un morceau pour le sélectionner".to_string(), |i| format!("Morceau {} sélectionné · actions dans Modèle", i + 1));
                        ui.label(RichText::new(text).small().color(theme::WEAK));
                    });
                });
        }

        if self.diagnostics.visible && self.diagnostics.markers.len(self.diagnostics.filter) > 0 {
            egui::Area::new(egui::Id::unique("legende_defauts"))
                .pivot(Align2::LEFT_TOP)
                .fixed_pos(rect.left_top() + vec2(16.0, if self.show_components || thin_legend { 78.0 } else { 16.0 }))
                .interactable(false)
                .show(&ctx, |ui| {
                    theme::card().show(ui, |ui| {
                        ui.label(RichText::new("Inspection des défauts").strong());
                        ui.label(RichText::new("Repères visibles à travers la pièce").small().color(theme::WEAK));
                    });
                });
        }

        // Fichier glissé au-dessus de la fenêtre
        if ctx.input(|i| !i.raw.hovered_files.is_empty()) {
            let p = ui.painter();
            p.rect_filled(rect, 0.0, Color32::from_rgba_unmultiplied(15, 18, 24, 170));
            p.rect_stroke(
                rect.shrink(14.0),
                CornerRadius::same(16),
                Stroke::new(2.0, theme::ACCENT),
                egui::StrokeKind::Inside,
            );
            p.text(
                rect.center(),
                Align2::CENTER_CENTER,
                "Relâchez pour ouvrir",
                egui::FontId::proportional(24.0),
                theme::TEXT,
            );
        }

        // Chargement / export en cours
        let busy = self
            .loading
            .as_ref()
            .map(|(n, _)| format!("Chargement de {n}…"))
            .or(self.exporting.as_ref().map(|(f, _)| format!("Export {f}…")))
            .or(self.editing.as_ref().map(|(l, _, _)| format!("{l}…")))
            .or(self.report_job.as_ref().filter(|j|j.progress.is_some()).map(|_|"Analyse complète des croisements…".to_string()));
        let progress=self.edit_progress.as_ref().or(self.report_job.as_ref().and_then(|j|j.progress.as_ref())).cloned();
        if let Some(text) = busy {
            egui::Area::new(egui::Id::unique("busy"))
                .pivot(Align2::CENTER_CENTER)
                .fixed_pos(rect.center())
                .show(&ctx, |ui| {
                    theme::card().show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.spinner();
                            ui.label(RichText::new(text).color(theme::TEXT));
                        });
                        if let Some(progress)=&progress {
                            let status=progress.snapshot();
                            if !status.phase.is_empty() { ui.label(&status.phase); }
                            if !status.detail.is_empty() { ui.label(RichText::new(&status.detail).small()); }
                            ui.label(format!("Recherche n°{} · {:.1} M de calculs · {} croisements",status.searches,status.work as f64/1e6,group(status.intersections)));
                            ui.label(RichText::new(format!("Total cumulé : {:.1} M de calculs",status.total_work as f64/1e6)).small());
                            if ui.add_enabled(!progress.cancelled(),egui::Button::new("Annuler le calcul")).clicked() { progress.cancel(); }
                            if progress.cancelled() { ui.label("Annulation en cours…"); }
                        }
                    });
                });
            ctx.request_repaint_after(std::time::Duration::from_millis(30));
        }

        // État du rendu réaliste
        if self.s.realistic && self.model.is_some() && !self.section.on {
            let ready = self.renderer.as_ref().is_some_and(|r| r.pt.has_scene());
            let lightened = self.renderer.as_ref().and_then(|r| r.pt.lightened);
            let paused = self.pt_paused && self.pt_samples < self.s.max_samples;
            egui::Area::new(egui::Id::unique("realiste"))
                .pivot(Align2::CENTER_TOP)
                .fixed_pos(rect.center_top() + vec2(0.0, 14.0))
                .interactable(false)
                .show(&ctx, |ui| {
                    theme::card().show(ui, |ui| {
                        ui.horizontal(|ui| {
                            if paused {
                                ui.label(RichText::new("✨").color(theme::WEAK));
                            } else if !ready || self.pt_busy {
                                ui.spinner();
                            } else {
                                ui.label(RichText::new("✨").color(theme::ACCENT));
                            }
                            let text = if !ready {
                                "Préparation du rendu réaliste…".to_string()
                            } else if paused {
                                format!("Rendu réaliste en pause (fenêtre en arrière-plan) · {} / {}", self.pt_samples, self.s.max_samples)
                            } else {
                                format!("Rendu réaliste · {} / {}", self.pt_samples, self.s.max_samples)
                            };
                            ui.label(RichText::new(text).color(theme::TEXT));
                            if ready && let Some((shown, full)) = lightened {
                                ui.label(RichText::new(format!("· affichage allégé ({:.1} M triangles sur {:.1} M)", shown as f64 / 1e6, full as f64 / 1e6)).small().color(theme::WEAK));
                            }
                        });
                    });
                });
            if !ready {
                ctx.request_repaint_after(std::time::Duration::from_millis(60));
            }
        }

        // Fiche du modèle
        if self.s.show_info
            && let Some(m) = &self.model
        {
            let st = m.stats_mm();
            let size = st.max - st.min;
            let cell = self.scene.map(|s| s.cell).unwrap_or(0.0) * m.unit_mm;
            let edited = !self.history.is_empty();
            egui::Area::new(egui::Id::unique("infos"))
                .pivot(Align2::LEFT_BOTTOM)
                .fixed_pos(rect.left_bottom() + vec2(16.0, -16.0))
                .interactable(false)
                .show(&ctx, |ui| {
                    theme::card().show(ui, |ui| {
                        ui.set_max_width(320.0);
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new(&m.name)
                                    .strong()
                                    .size(15.0)
                                    .color(theme::TEXT),
                            );
                            theme::badge(ui, m.format);
                            if edited {
                                ui.label(RichText::new("modifié").small().color(theme::ACCENT));
                            }
                        });
                        ui.add_space(4.0);
                        egui::Grid::new("stats")
                            .num_columns(2)
                            .spacing(vec2(18.0, 3.0))
                            .show(ui, |ui| {
                                let row = |ui: &mut egui::Ui, k: &str, v: String| {
                                    ui.label(RichText::new(k).color(theme::WEAK));
                                    ui.label(RichText::new(v).color(theme::TEXT));
                                    ui.end_row();
                                };
                                row(
                                    ui,
                                    "Dimensions",
                                    format!(
                                        "{} × {} × {} mm",
                                        num(size.x),
                                        num(size.y),
                                        num(size.z)
                                    ),
                                );
                                row(ui, "Triangles", group(st.triangles));
                                let quads = m.mesh.quad_count();
                                if quads > 0 {
                                    row(ui, "Quads", group(quads));
                                }
                                row(ui, "Sommets", group(st.vertices));
                                if let Some(t) = m.mesh.textures.first() {
                                    let n = m.mesh.textures.len();
                                    let v = if n == 1 {
                                        format!("{} × {}", t.width, t.height)
                                    } else {
                                        format!("{n} ({} × {}…)", t.width, t.height)
                                    };
                                    row(ui, "Textures", v);
                                }
                                row(
                                    ui,
                                    "Volume",
                                    format!("{} cm³", num((st.volume / 1000.0) as f32)),
                                );
                                row(
                                    ui,
                                    "Surface",
                                    format!("{} cm²", num((st.area / 100.0) as f32)),
                                );
                                let e = self.print_estimate(&m);
                                row(ui, "Résine", format!("{} ml · {}", decimal(e.resin_ml, 1), euros(e.euros)));
                                if self.s.grid {
                                    row(ui, "Case de grille", format!("{} mm", num(cell)));
                                }
                                if let Some(r) = &self.report {
                                    row(ui, "Impression", if r.printable() { "✔ étanche" } else { "⚠ à réparer" }.to_string());
                                }
                                row(ui, "Ouvert en", fmt_ms(m.load_ms));
                            });
                    });
                });
        }

        // Notifications
        self.toasts.retain(|t| t.until > now);
        let mut y = rect.bottom() - 16.0;
        let mut reveal = None;
        let mut close = None;
        let mut plain = false;
        for (i, t) in self.toasts.iter().enumerate().rev() {
            let r = egui::Area::new(egui::Id::unique(("toast", i)))
                .pivot(Align2::CENTER_BOTTOM)
                .fixed_pos(egui::pos2(rect.center().x, y))
                .show(&ctx, |ui| {
                    theme::card()
                        .stroke(Stroke::new(
                            1.0,
                            if t.error {
                                theme::DANGER
                            } else {
                                theme::LINE_STRONG
                            },
                        ))
                        .show(ui, |ui| {
                            ui.horizontal(|ui| {
                                let (icon, col) = if t.error {
                                    ("⚠", theme::DANGER)
                                } else {
                                    ("✔", theme::SUCCESS)
                                };
                                ui.label(RichText::new(icon).color(col));
                                ui.label(RichText::new(&t.text).color(theme::TEXT));
                                if t.reveal.is_some()
                                    && theme::button(ui, "Afficher", false).clicked()
                                {
                                    reveal = t.reveal.clone();
                                }
                                if t.plain && theme::button(ui, "Afficher normalement", false).clicked() {
                                    plain = true;
                                    close = Some(i);
                                }
                                if ui
                                    .add(
                                        egui::Button::new(RichText::new("✕").color(theme::WEAK))
                                            .frame(false),
                                    )
                                    .clicked()
                                {
                                    close = Some(i);
                                }
                            });
                        });
                });
            y -= r.response.rect.height() + 8.0;
        }
        if let Some(i) = close {
            self.toasts.remove(i);
        }
        if plain {
            self.show_plain(&ctx, frame);
        }
        if let Some(p) = reveal {
            reveal_in_explorer(&p);
        }
        if !self.toasts.is_empty() {
            ctx.request_repaint_after(std::time::Duration::from_millis(250));
        }

        // Aide discrète
        if self.model.is_some() && !self.s.show_panel {
            ui.painter().text(
                rect.right_bottom() + vec2(-16.0, -14.0),
                Align2::RIGHT_BOTTOM,
                "Glisser : orbiter · Clic droit : déplacer · Molette : zoom · Double-clic : recadrer",
                egui::FontId::proportional(12.0),
                theme::hint_color(self.s.backdrop == Backdrop::Light),
            );
        }
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        self.fenetre.premiere_image(&ctx);
        self.poll_jobs(&ctx, frame);

        let dropped: Option<PathBuf> = ctx.input(|i| {
            i.raw
                .dropped_files
                .iter()
                .map(|f| f.path())
                .find(|p| !p.as_os_str().is_empty())
                .map(Path::to_path_buf)
        });
        if let Some(p) = dropped {
            self.open(&ctx, p);
        }
        self.watch_closing(&ctx);
        if !self.asking() {
            self.shortcuts(&ctx);
            if ctx.input_mut(|i| i.consume_key(egui::Modifiers::COMMAND, egui::Key::Z)) {
                self.undo(&ctx, frame);
            }
        }
        self.toolbar(ui, frame);
        self.side_panel(ui, frame);
        if self.s.edges {
            self.start_edges(&ctx);
        }
        if self.s.realistic {
            self.start_pt(&ctx);
        }
        self.viewport(ui, frame);
        self.leave_question(&ctx);
    }

    fn save(&mut self, storage: &mut dyn eframe::Storage) {
        eframe::set_value(storage, eframe::APP_KEY, &self.s);
        self.fenetre.enregistrer(storage);
    }
}

fn lin(c: u8) -> f32 {
    let c = c as f32 / 255.0;
    if c <= 0.04045 {
        c / 12.92
    } else {
        ((c + 0.055) / 1.055).powf(2.4)
    }
}

fn num(v: f32) -> String {
    let s = if v.abs() >= 100.0 {
        format!("{v:.1}")
    } else if v.abs() >= 1.0 {
        format!("{v:.2}")
    } else {
        format!("{v:.3}")
    };
    s.replace('.', ",")
}

/// Un nombre à la française avec ce nombre de décimales.
fn decimal(v: f64, decimals: usize) -> String {
    format!("{v:.decimals$}").replace('.', ",")
}

/// Un prix : au centime, et au moins « 0,01 € » pour une pièce qui coûte quelque chose.
fn euros(v: f64) -> String {
    if v > 0.0 && v < 0.005 { "< 0,01 €".to_owned() } else { format!("{} €", decimal(v, 2)) }
}

fn group(n: usize) -> String {
    let s = n.to_string();
    let mut out = String::new();
    for (i, ch) in s.chars().enumerate() {
        if i > 0 && (s.len() - i).is_multiple_of(3) {
            out.push('\u{202F}');
        }
        out.push(ch);
    }
    out
}

fn fmt_size(b: u64) -> String {
    if b >= 1 << 20 {
        format!("{} Mo", num(b as f32 / 1048576.0))
    } else {
        format!("{} Ko", num(b as f32 / 1024.0))
    }
}

fn fmt_ms(ms: f64) -> String {
    if ms >= 1000.0 {
        format!("{} s", num((ms / 1000.0) as f32))
    } else {
        format!("{} ms", ms.round())
    }
}

/// Montre le fichier dans le gestionnaire de fichiers (sélectionné sous Windows et sur Mac).
fn reveal_in_explorer(p: &Path) {
    #[cfg(windows)]
    {
        let _ = std::process::Command::new("explorer")
            .arg(format!("/select,{}", p.display()))
            .spawn();
    }
    #[cfg(target_os = "macos")]
    {
        let _ = std::process::Command::new("open").arg("-R").arg(p).spawn();
    }
    #[cfg(all(not(windows), not(target_os = "macos")))]
    {
        if let Some(d) = p.parent() {
            let _ = std::process::Command::new("xdg-open").arg(d).spawn();
        }
    }
}

/// Ouvre un dossier dans le gestionnaire de fichiers.
pub(crate) fn open_folder(dir: &Path) {
    let program = if cfg!(windows) {
        "explorer"
    } else if cfg!(target_os = "macos") {
        "open"
    } else {
        "xdg-open"
    };
    let _ = std::process::Command::new(program).arg(dir).spawn();
}
