//! Texte en relief ou gravé : réglages du panneau Retouche, police, et pose d'un clic dans la vue.

use super::{App, Edit};
use crate::text3d::{self, Placement, Style};
use crate::theme;
use eframe::egui::{self, Color32, Rect, RichText, Stroke};
use glam::{DVec2, DVec3, Mat4, Vec3};
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::mpsc::{Receiver, channel};

const BUILTIN_NAME: &str = "Ubuntu Light (intégrée)";
/// Valeur de `font` pour la police intégrée.
const BUILTIN_KEY: &str = "-";

/// Réglages gardés d'une session à l'autre.
#[derive(Clone, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct TextSettings {
    pub(super) text: String,
    /// Nom de la police choisie ; vide : la police proposée d'abord.
    pub(super) font: String,
    /// Hauteur des majuscules, en mm.
    size_mm: f32,
    pub(super) engraved: bool,
    /// Hauteur du relief ou profondeur de la gravure, en mm.
    depth_mm: f32,
    angle_deg: f32,
    /// Les lettres épousent la surface au lieu de rester dans un plan.
    pub(super) follow: bool,
}

impl Default for TextSettings {
    fn default() -> Self {
        Self { text: "Texte".into(), font: String::new(), size_mm: 8.0, engraved: false, depth_mm: 1.0, angle_deg: 0.0, follow: true }
    }
}

impl TextSettings {
    fn style(&self, unit_mm: f32) -> Style {
        let d = f64::from(self.depth_mm / unit_mm.max(1e-9));
        if self.engraved { Style::Engraved(d) } else { Style::Raised(d) }
    }
}

/// État de la pose du texte sur le modèle affiché.
#[derive(Default)]
pub struct TextPicks {
    /// Un clic dans la vue pose le texte.
    pub placing: bool,
    /// Centre du texte sur la surface, en unités du fichier.
    pub(super) at: Option<Placement>,
    model: usize,
    fonts: Option<Vec<(String, PathBuf)>>,
    fonts_job: Option<Receiver<Vec<(String, PathBuf)>>>,
    /// Fichier de police déjà lu.
    data: Option<(PathBuf, Arc<Vec<u8>>)>,
    /// Contours des lettres en mm pour les réglages en cours, ou l'erreur.
    preview: Option<(String, Result<Arc<Vec<Vec<DVec2>>>, String>)>,
    /// Surfaces dépliées de l'aperçu (texte posé, texte sous la souris), par réglages.
    surfaces: Vec<(String, Option<Arc<text3d::Surface>>)>,
}

impl App {
    /// Liste des polices lue une fois, en arrière-plan.
    pub(super) fn poll_fonts(&mut self, ctx: &egui::Context) {
        if self.text_picks.fonts.is_none() && self.text_picks.fonts_job.is_none() {
            let (tx, rx) = channel();
            let ctx2 = ctx.clone();
            std::thread::spawn(move || {
                let _ = tx.send(text3d::system_fonts());
                ctx2.request_repaint();
            });
            self.text_picks.fonts_job = Some(rx);
        }
        if let Some(rx) = &self.text_picks.fonts_job
            && let Ok(fonts) = rx.try_recv()
        {
            self.text_picks.fonts = Some(fonts);
            self.text_picks.fonts_job = None;
        }
    }

    /// Choix de la police (partagée par le texte en relief et l'onglet Laser).
    pub(super) fn font_combo(&mut self, ui: &mut egui::Ui, current: &str) {
                egui::ComboBox::from_id_salt("police").selected_text(current).width((ui.available_width() - 4.0).clamp(80.0, 210.0)).height(320.0).show_ui(ui, |ui| {
                    match &self.text_picks.fonts {
                        None => {
                            ui.label("Lecture des polices…");
                        }
                        Some(fonts) => {
                            if ui.selectable_label(current == BUILTIN_NAME, BUILTIN_NAME).clicked() {
                                self.s.text.font = BUILTIN_KEY.into();
                            }
                            for (name, _) in fonts {
                                if ui.selectable_label(*name == *current, name).clicked() {
                                    self.s.text.font = name.clone();
                                }
                            }
                        }
                    }
                });
    }

    /// Police à utiliser : celle choisie, sinon une police grasse du système, sinon celle d'Orbite.
    pub(super) fn text_font(&mut self) -> (String, Option<PathBuf>) {
        let wanted = &self.s.text.font;
        let Some(fonts) = self.text_picks.fonts.as_ref().filter(|_| wanted != BUILTIN_KEY) else { return (BUILTIN_NAME.into(), None) };
        let index = fonts.iter().position(|(name, _)| !wanted.is_empty() && name == wanted).or_else(|| text3d::preferred(fonts));
        match index {
            Some(i) => (fonts[i].0.clone(), Some(fonts[i].1.clone())),
            None => (BUILTIN_NAME.into(), None),
        }
    }

    pub(super) fn font_data(&mut self, path: Option<PathBuf>) -> Result<Arc<Vec<u8>>, String> {
        let Some(path) = path else { return Ok(Arc::new(text3d::BUILTIN.to_vec())) };
        if let Some((p, data)) = &self.text_picks.data
            && *p == path
        {
            return Ok(data.clone());
        }
        let data = Arc::new(std::fs::read(&path).map_err(|e| format!("Police illisible : {e}"))?);
        self.text_picks.data = Some((path, data.clone()));
        Ok(data)
    }

    /// Contours en mm pour les réglages en cours, recalculés seulement quand ils changent.
    fn text_outline(&mut self) -> Result<Arc<Vec<Vec<DVec2>>>, String> {
        let (name, path) = self.text_font();
        let s = &self.s.text;
        let key = format!("{name}\u{1}{}\u{1}{}", s.text, s.size_mm);
        if let Some((k, r)) = &self.text_picks.preview
            && *k == key
        {
            return r.clone();
        }
        let (text, size) = (s.text.clone(), f64::from(s.size_mm));
        let result = self.font_data(path).and_then(|data| {
            if text.trim().is_empty() {
                return Err("Taper un texte.".into());
            }
            text3d::outline(&data, &text, size, 1.0).map(Arc::new).map_err(|e| e.to_string())
        });
        self.text_picks.preview = Some((key, result.clone()));
        result
    }

    pub(super) fn text_controls(&mut self, ui: &mut egui::Ui, busy: bool) {
        let ctx = ui.ctx().clone();
        let Some(m) = self.model.clone() else { return };
        let key = Arc::as_ptr(&m) as usize;
        if self.text_picks.model != key {
            self.text_picks.at = None;
            self.text_picks.model = key;
        }
        self.poll_fonts(&ctx);

        theme::heading(ui, "Texte en relief ou gravé");
        ui.label(
            RichText::new("Un prénom, une date ou une signature : taper le texte, puis cliquer sur le modèle à l'endroit où le poser.")
                .small()
                .color(theme::WEAK),
        );
        ui.add_enabled_ui(!busy, |ui| {
            ui.add(egui::TextEdit::multiline(&mut self.s.text.text).desired_rows(1).desired_width(f32::INFINITY).hint_text("Texte à poser"));
            let (current, _) = self.text_font();
            egui::Grid::new("texte").num_columns(2).spacing(egui::vec2(10.0, 6.0)).show(ui, |ui| {
                ui.label(RichText::new("Police").color(theme::WEAK));
                self.font_combo(ui, &current);
                ui.end_row();
                ui.label(RichText::new("Taille").color(theme::WEAK));
                ui.add(egui::Slider::new(&mut self.s.text.size_mm, 2.0..=60.0).step_by(0.5).max_decimals(1).suffix(" mm"))
                    .on_hover_text("Hauteur des majuscules");
                ui.end_row();
                ui.label(RichText::new("Forme").color(theme::WEAK));
                ui.horizontal(|ui| {
                    if theme::chip(ui, "En relief", !self.s.text.engraved).clicked() {
                        self.s.text.engraved = false;
                    }
                    if theme::chip(ui, "Gravé", self.s.text.engraved).clicked() {
                        self.s.text.engraved = true;
                    }
                });
                ui.end_row();
                ui.label(RichText::new(if self.s.text.engraved { "Profondeur" } else { "Hauteur" }).color(theme::WEAK));
                ui.add(egui::Slider::new(&mut self.s.text.depth_mm, 0.2..=10.0).step_by(0.1).max_decimals(1).suffix(" mm"))
                    .on_hover_text("0,6 mm au moins pour que les lettres se lisent après impression");
                ui.end_row();
                ui.label(RichText::new("Rotation").color(theme::WEAK));
                ui.add(egui::Slider::new(&mut self.s.text.angle_deg, -180.0..=180.0).step_by(1.0).max_decimals(0).suffix("°"));
                ui.end_row();
            });
            ui.checkbox(&mut self.s.text.follow, "Épouser la surface")
                .on_hover_text("Les lettres suivent les courbes du modèle (bras, cylindre, socle bombé) et gardent partout la même hauteur. Décoché : elles restent dans un plan.");
            let outline = self.text_outline();
            match &outline {
                Ok(polys) => {
                    let (lo, hi) = text3d::bounds(polys);
                    ui.label(RichText::new(format!("Texte de {:.1} × {:.1} mm", hi.x - lo.x, hi.y - lo.y)).small().color(theme::WEAK));
                }
                Err(e) => {
                    ui.label(RichText::new(e).small().color(theme::DANGER));
                }
            }
            if ui
                .checkbox(&mut self.text_picks.placing, "Placer sur le modèle")
                .on_hover_text("Cliquer sur la surface : le texte s'y pose, lisible depuis la vue actuelle. Recliquer pour le déplacer.")
                .changed()
                && self.text_picks.placing
            {
                self.hollow_picks.placing = false;
                self.measure.enabled = false;
                // Le clic dans la vue passe par l'analyse des morceaux.
                self.start_report(&ctx);
            }
            if self.text_picks.placing && self.text_picks.at.is_none() {
                ui.label(RichText::new("Cliquer sur le modèle pour poser le texte.").small().color(theme::WEAK));
            }
            ui.horizontal(|ui| {
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let ready = self.text_picks.at.is_some() && outline.is_ok();
                    let label = if self.s.text.engraved { "Graver le texte" } else { "Ajouter le texte" };
                    if ui
                        .add_enabled(ready, egui::Button::new(label))
                        .on_hover_text(if ready { "Ctrl+Z pour revenir en arrière" } else { "Placer d'abord le texte sur le modèle" })
                        .clicked()
                        && let Ok(polys) = outline
                    {
                        self.apply_text(&ctx, polys);
                    }
                });
            });
        });
    }

    fn apply_text(&mut self, ctx: &egui::Context, polys_mm: Arc<Vec<Vec<DVec2>>>) {
        let Some(mut at) = self.text_picks.at else { return };
        if self.editing.is_some() || self.model.is_none() {
            return;
        }
        at.angle_deg = f64::from(self.s.text.angle_deg);
        let s = self.s.text.clone();
        let label = if s.engraved { "Gravure du texte" } else { "Texte en relief" };
        self.edit(ctx, label, move |m| {
            let start = std::time::Instant::now();
            let unit = f64::from(m.unit_mm.max(1e-9));
            let polys: Vec<Vec<DVec2>> = polys_mm.iter().map(|p| p.iter().map(|q| *q / unit).collect()).collect();
            let style = s.style(m.unit_mm);
            let tree = crate::bvh::Bvh::build(&m.mesh.positions, &m.mesh.indices);
            let letters = text3d::solid(&m.mesh, &tree, &polys, style, &at, s.follow)?;
            let (mesh, merged) = text3d::apply(&m.mesh, &letters.mesh, style)?;
            let mut warnings = Vec::new();
            if letters.overhang {
                warnings.push("une partie du texte dépasse du bord du modèle".to_string());
            }
            if letters.flattened {
                warnings.push("la surface est trop accidentée sous le texte (pli ou arête vive) pour que les lettres l'épousent : elles sont posées à plat".to_string());
            }
            let depth = f64::from(s.depth_mm) / unit;
            if letters.relief > depth.max(1e-9) * 2.0 {
                warnings.push(if s.follow && !letters.flattened {
                    format!("la surface est très irrégulière sous le texte ({:.1} mm de creux et de bosses) : les lettres risquent d'être mal lisibles", letters.relief * unit)
                } else {
                    format!(
                        "la surface est bombée sous le texte ({:.1} mm d'écart) : les lettres n'ont pas la même {} partout ; cocher « Épouser la surface »",
                        letters.relief * unit,
                        if s.engraved { "profondeur" } else { "hauteur" }
                    )
                });
            }
            if !merged {
                warnings.push("les lettres sont posées dans la matière sans être fusionnées (le modèle a des défauts) : le trancheur les imprime quand même, Réparer les fusionne".to_string());
            }
            let warning = (!warnings.is_empty()).then(|| {
                let mut w = warnings.join(" ; ");
                w[..1].make_ascii_uppercase();
                w + "."
            });
            let note = format!(
                "{} en {} · Ctrl+Z pour annuler",
                if s.engraved { "Texte gravé" } else { "Texte ajouté" },
                super::fmt_ms(start.elapsed().as_secs_f64() * 1000.0)
            );
            Ok(Edit { model: m.with_mesh(mesh, m.smooth), note, warning, refit: false, measurement: None })
        });
        self.text_picks.placing = false;
    }

    /// Un clic sur le modèle pendant la pose du texte : `normal` est celle de la face touchée,
    /// `toward` la direction du regard et `up` le haut de l'écran, dans le repère du fichier.
    pub(super) fn text_click(&mut self, point: Vec3, normal: Vec3, toward: Vec3, up: Vec3) {
        if let Some(at) = self.text_placement(point, normal, toward, up) {
            self.text_picks.at = Some(at);
        }
    }

    pub(super) fn text_placement(&self, point: Vec3, normal: Vec3, toward: Vec3, up: Vec3) -> Option<Placement> {
        if !point.is_finite() || normal.length_squared() < 1e-20 {
            return None;
        }
        // La face vue de l'écran, même si le maillage est retourné.
        let n = if normal.dot(toward) > 0.0 { -normal } else { normal };
        Some(Placement {
            origin: point.as_dvec3(),
            normal: n.normalize().as_dvec3(),
            up: up.as_dvec3(),
            angle_deg: f64::from(self.s.text.angle_deg),
        })
    }

    pub(super) fn paint_text_preview(&mut self, painter: &egui::Painter, rect: Rect, mvp: Mat4, hover: Option<Placement>) {
        let placed = self.text_picks.at.map(|mut at| {
            at.angle_deg = f64::from(self.s.text.angle_deg);
            at
        });
        if placed.is_none() && hover.is_none() {
            return;
        }
        let Ok(polys) = self.text_outline() else { return };
        let unit = f64::from(self.model.as_ref().map_or(1.0, |m| m.unit_mm).max(1e-9));
        let p = painter.with_clip_rect(rect);
        let color = Color32::from_rgb(255, 150, 70);
        let (lo, hi) = text3d::bounds(&polys);
        for (at, strong) in placed.map(|a| (a, true)).into_iter().chain(hover.map(|a| (a, false))) {
            let Some((r, u, n)) = at.frame() else { continue };
            // Juste au-dessus de la surface pour rester visible.
            let lift = 0.05 / unit;
            let surface = if self.s.text.follow { self.preview_surface(&at, lo / unit, hi / unit) } else { None };
            let place = |q: DVec2| -> DVec3 {
                match &surface {
                    Some(s) => s.place(q / unit, lift),
                    None => at.origin + n * lift + (r * q.x + u * q.y) / unit,
                }
            };
            // Sur une surface courbe, les longs traits droits sont recoupés pour la suivre.
            let piece = surface.as_ref().map_or(f64::INFINITY, |s| s.step() * unit);
            let to_screen = |w: DVec3| -> glam::Vec4 { mvp * w.as_vec3().extend(1.0) };
            let stroke = if strong { Stroke::new(1.6, color) } else { Stroke::new(1.0, color.gamma_multiply(0.55)) };
            for poly in polys.iter() {
                for k in 0..poly.len() {
                    let (a, b) = (poly[k], poly[(k + 1) % poly.len()]);
                    let n = ((a.distance(b) / piece).ceil() as usize).clamp(1, 200);
                    let mut prev = place(a);
                    for i in 1..=n {
                        let next = place(a.lerp(b, i as f64 / n as f64));
                        if let Some((x, y)) = crate::diagnostics::clip_segment(to_screen(prev), to_screen(next)) {
                            p.line_segment([crate::diagnostics::screen(x, rect), crate::diagnostics::screen(y, rect)], stroke);
                        }
                        prev = next;
                    }
                }
            }
        }
    }

    /// Surface dépliée sous le texte pour l'aperçu (en unités du fichier), gardée tant que la pose
    /// et les lettres ne changent pas.
    fn preview_surface(&mut self, at: &Placement, lo: DVec2, hi: DVec2) -> Option<Arc<text3d::Surface>> {
        let (model, components) = (self.model.as_ref()?, self.components.as_ref()?);
        let key = format!("{:?}{:?}{:?}{}{:?}{:?}{}", at.origin, at.normal, at.up, at.angle_deg, lo, hi, Arc::as_ptr(model) as usize);
        if let Some((_, s)) = self.text_picks.surfaces.iter().find(|(k, _)| *k == key) {
            return s.clone();
        }
        let mesh = &model.mesh;
        let cast = |o: DVec3, d: DVec3, reach: f64| {
            let hit = components.hit(mesh, None, o.as_vec3(), d.as_vec3(), reach as f32)?;
            let t = &mesh.indices[hit.triangle * 3..hit.triangle * 3 + 3];
            let [a, b, c] = [t[0], t[1], t[2]].map(|v| Vec3::from(mesh.positions[v as usize]).as_dvec3());
            Some((hit.point.as_dvec3().distance(o), (b - a).cross(c - a)))
        };
        let surface = text3d::Surface::unroll(at, lo, hi, text3d::unroll_step(lo, hi, false), cast).map(Arc::new);
        // La pose et le survol : deux surfaces suffisent.
        if self.text_picks.surfaces.len() >= 2 {
            self.text_picks.surfaces.remove(0);
        }
        self.text_picks.surfaces.push((key, surface.clone()));
        surface
    }
}
