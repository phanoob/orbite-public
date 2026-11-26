//! Onglet Impression : coût, parois trop fines, vue en coupe, orientation, plateau et trancheur.

use super::{App, Edit, decimal, group};
use crate::mesh::{Mesh, Model};
use crate::orient::{self, Goal, Pose};
use crate::plate;
use crate::theme;
use crate::thickness;
use eframe::egui::{self, Align2, Color32, RichText, vec2};
use glam::Vec3;
use std::sync::Arc;
use std::sync::mpsc::{Receiver, channel};

/// Carte des épaisseurs du modèle affiché.
#[derive(Default)]
pub struct ThinWalls {
    /// La carte remplace les couleurs du modèle dans la vue.
    pub show: bool,
    /// Épaisseur par sommet (unités du fichier) et modèle mesuré.
    values: Option<(Arc<Model>, Arc<thickness::Thickness>)>,
    job: Option<(Arc<Model>, Receiver<thickness::Thickness>)>,
    /// Maillage coloré prêt à afficher, et seuil (unités du fichier) qui l'a coloré.
    pub mesh: Option<Arc<Mesh>>,
    mesh_min: f32,
    pub(super) summary: Option<thickness::Summary>,
}

impl ThinWalls {
    /// Le modèle a changé : tout est à refaire.
    pub fn reset(&mut self) {
        self.values = None;
        self.job = None;
        self.mesh = None;
        self.summary = None;
    }

    pub fn busy(&self) -> bool {
        self.job.is_some()
    }
}

/// Recherche de l'orientation conseillée.
pub struct Orientation {
    /// Garder propre le côté tourné vers l'écran au moment de la recherche.
    pub clean_side: bool,
    job: Option<(Arc<Model>, Receiver<orient::Suggestions>)>,
    pub(super) result: Option<(Arc<Model>, orient::Suggestions)>,
}

impl Default for Orientation {
    fn default() -> Self {
        Self { clean_side: true, job: None, result: None }
    }
}

impl Orientation {
    pub fn busy(&self) -> bool {
        self.job.is_some()
    }
}

/// Coupe de l'affichage seulement : le modèle n'est pas touché.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Section {
    pub on: bool,
    /// Axe du fichier coupé (0 : X, 1 : Y, 2 : Z).
    pub axis: usize,
    /// Position du plan dans la boîte du modèle, de 0 à 1.
    pub at: f32,
    /// Garde le côté haut de l'axe au lieu du côté bas.
    pub flip: bool,
}

impl Default for Section {
    fn default() -> Self {
        Self { on: false, axis: 0, at: 0.5, flip: false }
    }
}

impl Section {
    /// Plan pour le shader : normale côté retiré et décalage, dans le repère du fichier.
    pub fn plane(&self, min: Vec3, max: Vec3) -> [f32; 4] {
        if !self.on {
            return [0.0; 4];
        }
        let a = self.axis.min(2);
        let w = min[a] + (max[a] - min[a]) * self.at.clamp(0.0, 1.0);
        let mut n = [0.0; 4];
        n[a] = if self.flip { -1.0 } else { 1.0 };
        n[3] = if self.flip { -w } else { w };
        n
    }
}

impl App {
    pub(super) fn section_plane(&self) -> [f32; 4] {
        self.model.as_ref().map_or([0.0; 4], |m| self.section.plane(m.stats.min, m.stats.max))
    }

    /// Tourne la vue vers la face coupée, un peu de biais pour voir les épaisseurs.
    fn face_section(&mut self) {
        let (Some(scene), true) = (self.scene, self.section.on) else { return };
        let p = self.section_plane();
        let n = scene.model_mat.transform_vector3(Vec3::new(p[0], p[1], p[2]));
        let side = if n.y.abs() > 0.9 { Vec3::X } else { Vec3::Y };
        self.camera.look_from(n + side * 0.35 + n.cross(side) * 0.3);
    }

    fn section_controls(&mut self, ui: &mut egui::Ui) {
        let Some(m) = self.model.clone() else { return };
        theme::heading(ui, "Vue en coupe");
        ui.label(
            RichText::new("Coupe seulement l'affichage pour voir l'intérieur : parois d'un évidage, creux, tenons. La matière tranchée apparaît hachurée.")
                .small()
                .color(theme::WEAK),
        );
        let before = self.section;
        ui.checkbox(&mut self.section.on, "Couper l'affichage");
        if !self.section.on {
            return;
        }
        let unit = f64::from(m.unit_mm);
        egui::Grid::new("coupe").num_columns(2).spacing(vec2(10.0, 6.0)).show(ui, |ui| {
            ui.label(RichText::new("Axe").color(theme::WEAK));
            ui.horizontal(|ui| {
                for (a, l) in ["X", "Y", "Z"].iter().enumerate() {
                    if theme::chip(ui, l, self.section.axis == a).clicked() {
                        self.section.axis = a;
                    }
                }
                ui.checkbox(&mut self.section.flip, "Inverser").on_hover_text("Garder l'autre côté");
            });
            ui.end_row();
            ui.label(RichText::new("Position").color(theme::WEAK));
            let a = self.section.axis;
            let (lo, hi) = (f64::from(m.stats.min[a]) * unit, f64::from(m.stats.max[a]) * unit);
            let mut at_mm = lo + (hi - lo) * f64::from(self.section.at);
            if ui
                .add(egui::Slider::new(&mut at_mm, lo..=hi).max_decimals(1).suffix(" mm"))
                .on_hover_text("Position du plan le long de l'axe, dans les coordonnées du fichier")
                .changed()
                && hi > lo
            {
                self.section.at = ((at_mm - lo) / (hi - lo)) as f32;
            }
            ui.end_row();
        });
        if ui.button("Regarder la coupe").clicked() {
            self.face_section();
        }
        if self.s.realistic {
            ui.label(RichText::new("Le rendu réaliste reprend quand la coupe est retirée.").small().color(theme::WEAK));
        }
        if self.section != before {
            ui.ctx().request_repaint();
        }
    }

    pub(super) fn print_tab(&mut self, ui: &mut egui::Ui, frame: &eframe::Frame) {
        if self.model.is_none() {
            ui.label("Ouvrez un modèle pour préparer son impression.");
            return;
        }
        self.cost_section(ui);
        ui.add_space(8.0);
        self.thin_controls(ui, frame);
        ui.add_space(8.0);
        self.section_controls(ui);
        ui.add_space(8.0);
        self.orientation_controls(ui);
        ui.add_space(8.0);
        self.plate_controls(ui);
        ui.add_space(8.0);
        self.slicer_controls(ui);
        self.undo_controls(ui, frame);
    }

    /// Seuil de la carte, en unités du fichier.
    fn thin_min_units(&self) -> f32 {
        let unit = self.model.as_ref().map_or(1.0, |m| m.unit_mm).max(1e-9);
        self.s.thin_mm / unit
    }

    fn thin_controls(&mut self, ui: &mut egui::Ui, frame: &eframe::Frame) {
        let ctx = ui.ctx().clone();
        theme::heading(ui, "Parois trop fines");
        ui.label(
            RichText::new("Colore la pièce selon l'épaisseur de matière : rouge sous le minimum, vert au double et au-delà. À regarder avant d'imprimer, surtout après un évidage.")
                .small()
                .color(theme::WEAK),
        );
        let mut show = self.thin.show;
        if ui.checkbox(&mut show, "Afficher la carte des épaisseurs").changed() {
            self.set_thin_map(&ctx, frame, show);
        }
        ui.horizontal(|ui| {
            ui.label(RichText::new("Minimum").color(theme::WEAK));
            let r = ui
                .add(egui::Slider::new(&mut self.s.thin_mm, 0.3..=3.0).step_by(0.1).max_decimals(1).suffix(" mm"))
                .on_hover_text("Épaisseur sous laquelle une paroi risque de casser ou de mal sortir (0,8 mm pour une résine standard)");
            // Recolorer pendant qu'on fait glisser serait lourd sur les gros modèles.
            if r.drag_stopped() || (r.changed() && !r.dragged()) {
                self.recolor_thin(&ctx, frame);
            }
        });
        if !self.thin.show {
            return;
        }
        if self.thin.busy() {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label("Mesure des épaisseurs…");
            });
            return;
        }
        let Some(s) = self.thin.summary else { return };
        let unit = self.model.as_ref().map_or(1.0, |m| m.unit_mm);
        egui::Grid::new("parois").num_columns(2).spacing(vec2(12.0, 3.0)).show(ui, |ui| {
            let row = |ui: &mut egui::Ui, k: &str, v: String, c: Color32| {
                ui.label(RichText::new(k).color(theme::WEAK));
                ui.label(RichText::new(v).color(c));
                ui.end_row();
            };
            let pct = s.thin_share * 100.0;
            let color = if s.thin_share > 0.0005 { theme::DANGER } else { theme::SUCCESS };
            row(ui, "Trop fin", format!("{} % de la surface", decimal(pct, if pct < 10.0 { 1 } else { 0 })), color);
            if let Some(t) = s.thinnest {
                row(ui, "Plus fine", format!("{} mm", decimal(f64::from(t * unit), 2)), theme::TEXT);
            }
            if s.unknown_share > 0.005 {
                row(ui, "Non mesuré", format!("{} %", decimal(s.unknown_share * 100.0, 0)), theme::WEAK);
            }
        });
        if s.unknown_share > 0.2 {
            ui.label(
                RichText::new("Une bonne partie n'a pas pu être mesurée (gris) : pièce ouverte, retournée, ou parois plus épaisses que 25 mm.")
                    .small()
                    .color(theme::WEAK),
            );
        }
    }

    /// Montre ou cache la carte ; la mesure se lance au premier affichage.
    pub(super) fn set_thin_map(&mut self, ctx: &egui::Context, frame: &eframe::Frame, show: bool) {
        self.thin.show = show;
        if show {
            let had_components = std::mem::take(&mut self.show_components);
            self.diagnostics.visible = false;
            let current = self.model.as_ref().is_some_and(|m| self.thin.values.as_ref().is_some_and(|(of, _)| Arc::ptr_eq(of, m)));
            if !current {
                if had_components {
                    self.refresh_display_mesh(ctx, frame);
                }
                self.start_thin(ctx);
                return;
            }
            self.recolor_thin(ctx, frame);
            return;
        }
        self.refresh_display_mesh(ctx, frame);
    }

    pub(super) fn start_thin(&mut self, ctx: &egui::Context) {
        let Some(model) = self.model.clone() else { return };
        if self.thin.job.as_ref().is_some_and(|(of, _)| Arc::ptr_eq(of, &model)) {
            return;
        }
        let source = model.clone();
        let (tx, rx) = channel();
        let ctx2 = ctx.clone();
        std::thread::spawn(move || {
            let reach = thickness::REACH_MM / f64::from(source.unit_mm.max(1e-9));
            let _ = tx.send(thickness::measure(&source.mesh, reach));
            ctx2.request_repaint();
        });
        self.thin.job = Some((model, rx));
    }

    /// Reçoit la mesure terminée.
    pub(super) fn poll_thin(&mut self, ctx: &egui::Context, frame: &eframe::Frame) {
        let Some((of, rx)) = &self.thin.job else { return };
        let Ok(values) = rx.try_recv() else { return };
        let of = of.clone();
        self.thin.job = None;
        if !self.model.as_ref().is_some_and(|m| Arc::ptr_eq(m, &of)) {
            if self.thin.show {
                self.start_thin(ctx);
            }
            return;
        }
        self.thin.values = Some((of, Arc::new(values)));
        self.thin.mesh = None;
        if self.thin.show {
            self.recolor_thin(ctx, frame);
        }
    }

    /// Colore la pièce avec le seuil actuel.
    pub(super) fn recolor_thin(&mut self, ctx: &egui::Context, frame: &eframe::Frame) {
        let Some(model) = self.model.clone() else { return };
        let Some((of, values)) = self.thin.values.clone() else { return };
        if !Arc::ptr_eq(&of, &model) {
            return;
        }
        let min = self.thin_min_units();
        self.thin.summary = Some(thickness::summary(&model.mesh, &values, min));
        if !self.thin.show {
            return;
        }
        if self.thin.mesh.is_none() || self.thin.mesh_min != min {
            self.thin.mesh = Some(Arc::new(thickness::display_mesh(&model.mesh, &values, min)));
            self.thin.mesh_min = min;
        }
        self.refresh_display_mesh(ctx, frame);
    }

    /// Légende de la carte, en haut à gauche de la vue.
    pub(super) fn thin_legend(&self, ctx: &egui::Context, rect: egui::Rect) -> bool {
        if !self.thin.show || self.thin.mesh.is_none() {
            return false;
        }
        let min = self.s.thin_mm;
        egui::Area::new(egui::Id::unique("legende_parois"))
            .pivot(Align2::LEFT_TOP)
            .fixed_pos(rect.left_top() + vec2(16.0, 16.0))
            .interactable(false)
            .show(ctx, |ui| {
                theme::card().show(ui, |ui| {
                    ui.label(RichText::new("Épaisseur des parois").strong());
                    if let Some(s) = self.thin.summary {
                        let pct = s.thin_share * 100.0;
                        ui.label(
                            RichText::new(format!("{} % sous {} mm", decimal(pct, if pct < 10.0 { 1 } else { 0 }), decimal(f64::from(min), 1)))
                                .small()
                                .color(if s.thin_share > 0.0005 { theme::DANGER } else { theme::SUCCESS }),
                        );
                    }
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 4.0;
                        let swatch = |ui: &mut egui::Ui, c: [u8; 4], text: String| {
                            let (r, _) = ui.allocate_exact_size(vec2(10.0, 10.0), egui::Sense::hover());
                            ui.painter().rect_filled(r, 2.0, Color32::from_rgb(c[0], c[1], c[2]));
                            ui.label(RichText::new(text).small().color(theme::WEAK));
                            ui.add_space(4.0);
                        };
                        swatch(ui, thickness::color(Some(0.0), 1.0), format!("< {}", decimal(f64::from(min), 1)));
                        swatch(ui, thickness::color(Some(1.5), 1.0), decimal(f64::from(min * 1.5), 1));
                        swatch(ui, thickness::color(Some(2.0), 1.0), format!("≥ {} mm", decimal(f64::from(min * 2.0), 1)));
                        swatch(ui, thickness::color(None, 1.0), "?".into());
                    });
                });
            });
        true
    }
}

impl App {
    fn orientation_controls(&mut self, ui: &mut egui::Ui) {
        let ctx = ui.ctx().clone();
        let Some(m) = self.model.clone() else { return };
        theme::heading(ui, "Orientation conseillée");
        ui.label(
            RichText::new("Cherche la pose qui demande le moins de supports. Tournez d'abord la vue vers le côté à garder sans marques.")
                .small()
                .color(theme::WEAK),
        );
        ui.checkbox(&mut self.orientation.clean_side, "Garder propre le côté face à moi");
        let busy = self.editing.is_some() || self.orientation.busy();
        ui.horizontal(|ui| {
            if ui.add_enabled(!busy, egui::Button::new("Chercher")).clicked() {
                self.start_orientation(&ctx);
            }
            if self.orientation.busy() {
                ui.spinner();
                ui.label(RichText::new("Recherche…").small().color(theme::WEAK));
            }
        });
        let Some((of, found)) = self.orientation.result.clone() else { return };
        if !Arc::ptr_eq(&of, &m) {
            return;
        }
        let up = m.shown_up(self.s.up);
        let mut apply = None;
        egui::Grid::new("orientation").num_columns(2).spacing(vec2(10.0, 6.0)).show(ui, |ui| {
            ui.label(RichText::new("Actuelle").color(theme::WEAK));
            ui.label(RichText::new(self.pose_line(&m, &found, &found.current)).small().color(theme::WEAK));
            ui.end_row();
            for (goal, pose) in &found.best {
                let same = pose.down.dot(found.current.down) > 0.999;
                ui.vertical(|ui| {
                    ui.label(RichText::new(goal.label()).color(theme::TEXT));
                    if same {
                        ui.label(RichText::new("déjà ainsi").small().color(theme::SUCCESS));
                    } else if ui.add_enabled(!busy, egui::Button::new("Appliquer").small()).clicked() {
                        apply = Some((*goal, *pose));
                    }
                });
                ui.label(RichText::new(self.pose_line(&m, &found, pose)).small().color(theme::TEXT));
                ui.end_row();
            }
        });
        if let Some((goal, pose)) = apply {
            self.apply_orientation(&ctx, goal, pose, up);
        }
    }

    /// Supports, hauteur, durée et place sur le plateau d'une pose.
    fn pose_line(&self, m: &Model, found: &orient::Suggestions, pose: &Pose) -> String {
        let u = f64::from(m.unit_mm);
        let size = [(pose.footprint[0] * u) as f32, (pose.footprint[1] * u) as f32, (pose.height * u) as f32];
        let e = crate::cost::estimate(m.stats_mm().volume, size, &self.s.print);
        let cm2 = |v: f64| {
            let v = v * u * u / 100.0;
            decimal(v, if v < 10.0 { 1 } else { 0 })
        };
        let mut text = format!(
            "Supports {} cm²\nHauteur {} mm · ≈ {}",
            cm2(pose.support),
            group(size[2].round() as usize),
            crate::cost::duration(e.seconds)
        );
        if found.best.iter().any(|b| b.0 == Goal::CleanSide) {
            text += &format!("\nCôté propre touché : {} cm²", cm2(pose.visible));
        }
        if !e.fits {
            text += "\nNe tient pas sur le plateau";
        }
        text
    }

    pub(super) fn start_orientation(&mut self, ctx: &egui::Context) {
        let Some(model) = self.model.clone() else { return };
        let up = model.shown_up(self.s.up);
        // Côté tourné vers l'écran, dans le repère du fichier
        let clean = self.orientation.clean_side.then(|| {
            let toward = -self.camera.basis().0;
            let inverse = self.scene.map_or(glam::Mat4::IDENTITY, |s| s.model_mat.inverse());
            inverse.transform_vector3(toward).normalize_or_zero()
        });
        let tolerance = 0.1 / model.unit_mm.max(1e-9);
        let source = model.clone();
        let (tx, rx) = channel();
        let ctx2 = ctx.clone();
        std::thread::spawn(move || {
            let _ = tx.send(orient::suggest(&source.mesh, up, clean, tolerance));
            ctx2.request_repaint();
        });
        self.orientation.job = Some((model, rx));
    }

    pub(super) fn poll_orientation(&mut self) {
        let Some((of, rx)) = &self.orientation.job else { return };
        let Ok(found) = rx.try_recv() else { return };
        let of = of.clone();
        self.orientation.job = None;
        self.orientation.result = Some((of, found));
    }

    pub(super) fn apply_orientation(&mut self, ctx: &egui::Context, goal: Goal, pose: Pose, up: crate::mesh::UpAxis) {
        self.edit(ctx, "Orientation", move |m| {
            let mesh = orient::apply(&m.mesh, &pose, up);
            Ok(Edit {
                model: m.with_mesh(mesh, m.smooth),
                note: format!("Pièce tournée : {} · Ctrl+Z pour annuler", goal.label().to_lowercase()),
                warning: None,
                refit: true,
                measurement: None,
            })
        });
    }
}

/// Réglages du rangement qui ne se gardent pas d'une session à l'autre.
pub struct PlatePanel {
    pub copies: usize,
    pub fill: bool,
}

impl Default for PlatePanel {
    fn default() -> Self {
        Self { copies: 1, fill: false }
    }
}

impl App {
    /// Plateau de l'imprimante et espacement, en unités du fichier.
    fn plate_units(&self, unit_mm: f32) -> ([f32; 3], f32) {
        let u = unit_mm.max(1e-9);
        let b = self.s.print.build_mm;
        ([b[0].max(b[1]) / u, b[0].min(b[1]) / u, b[2] / u], self.s.plate_gap_mm / u)
    }

    fn plate_controls(&mut self, ui: &mut egui::Ui) {
        let ctx = ui.ctx().clone();
        theme::heading(ui, "Ranger sur le plateau");
        ui.label(
            RichText::new("Pose côte à côte les morceaux séparés (pièces découpées, modèles ajoutés) sur le plateau, avec des exemplaires en plus si besoin. Le cadre bleu montre le plateau. Exporter ensuite en 3MF.")
                .small()
                .color(theme::WEAK),
        );
        let busy = self.editing.is_some();
        ui.add_enabled_ui(!busy, |ui| {
            egui::Grid::new("plateau").num_columns(2).spacing(vec2(10.0, 6.0)).show(ui, |ui| {
                ui.label(RichText::new("Exemplaires").color(theme::WEAK));
                ui.horizontal(|ui| {
                    ui.add_enabled(!self.plate.fill, egui::DragValue::new(&mut self.plate.copies).range(1..=50).speed(0.1))
                        .on_hover_text("Nombre de fois que chaque pièce est posée");
                    ui.checkbox(&mut self.plate.fill, "Remplir le plateau");
                });
                ui.end_row();
                ui.label(RichText::new("Espacement").color(theme::WEAK));
                ui.add(egui::Slider::new(&mut self.s.plate_gap_mm, 1.0..=20.0).step_by(0.5).max_decimals(1).suffix(" mm"));
                ui.end_row();
            });
            ui.horizontal(|ui| {
                if ui.button("Ranger").on_hover_text("Ctrl+Z pour revenir").clicked() {
                    self.arrange_plate(&ctx, None);
                }
                if ui.button("Ajouter un modèle…").on_hover_text("Ouvre un autre fichier et le range avec celui-ci").clicked() {
                    let mut d = rfd::FileDialog::new()
                        .set_title("Ajouter un modèle sur le plateau")
                        .add_filter("Modèles 3D", crate::import::EXTENSIONS);
                    if let Some(dir) = &self.s.last_dir {
                        d = d.set_directory(dir);
                    }
                    if let Some(path) = d.pick_file() {
                        self.arrange_plate(&ctx, Some(path));
                    }
                }
            });
        });
    }

    /// Range les pièces (après avoir ajouté le modèle `add`, s'il y en a un).
    pub(super) fn arrange_plate(&mut self, ctx: &egui::Context, add: Option<std::path::PathBuf>) {
        let Some(m) = self.model.clone() else { return };
        let up = m.shown_up(self.s.up);
        let (plate, gap) = self.plate_units(m.unit_mm);
        let copies = if self.plate.fill { plate::Copies::Fill } else { plate::Copies::Each(self.plate.copies.max(1)) };
        let label = if add.is_some() { "Ajout d'un modèle" } else { "Rangement sur le plateau" };
        self.edit(ctx, label, move |m| {
            let mut source = std::borrow::Cow::Borrowed(&m.mesh);
            let mut added = None;
            if let Some(path) = &add {
                anyhow::ensure!(!crate::lithophane::is_image(path), "C'est une image : l'ouvrir pour en faire une lithophanie");
                let other = crate::import::load(path)?;
                let mesh = other.mesh.transformed(other.shown_up(None), up, other.unit_mm / m.unit_mm.max(1e-9));
                source = std::borrow::Cow::Owned(plate::combine(&m.mesh, &mesh));
                added = Some(other.name);
            }
            let layout = plate::arrange(&source, up, plate, gap, copies);
            let mut note = match layout.placed {
                0 => "Aucune pièce ne tient sur le plateau".to_string(),
                1 => "1 pièce sur le plateau".to_string(),
                n => format!("{n} pièces rangées sur le plateau"),
            };
            if let Some(name) = added {
                note = format!("{name} ajouté · {note}");
            }
            let mut warnings = Vec::new();
            if layout.overflow > 0 {
                warnings.push(format!("{} hors du plateau, posée(s) derrière", layout.overflow));
            }
            if layout.too_tall > 0 {
                warnings.push(format!("{} plus haute(s) que le volume d'impression", layout.too_tall));
            }
            Ok(Edit {
                model: m.with_mesh(layout.mesh, m.smooth),
                note: format!("{note} · Ctrl+Z pour annuler"),
                warning: (!warnings.is_empty()).then(|| warnings.join(" · ")),
                refit: true,
                measurement: None,
            })
        });
    }

    /// Cadre du plateau sous le modèle, quand l'onglet Impression est ouvert.
    pub(super) fn paint_plate(&self, painter: &egui::Painter, rect: egui::Rect, mvp: glam::Mat4) {
        if !self.s.show_panel || self.s.tab != super::Tab::Print {
            return;
        }
        let Some(m) = &self.model else { return };
        let up = m.shown_up(self.s.up);
        let (plate, _) = self.plate_units(m.unit_mm);
        let (x, y, z) = match up {
            crate::mesh::UpAxis::Y => (Vec3::X, Vec3::Z, Vec3::Y),
            crate::mesh::UpAxis::Z => (Vec3::X, Vec3::Y, Vec3::Z),
        };
        let center = (m.stats.min + m.stats.max) * 0.5;
        let base = x * center.dot(x) + y * center.dot(y) + z * m.stats.min.dot(z);
        let (hx, hy) = (x * plate[0] * 0.5, y * plate[1] * 0.5);
        let corners = [base - hx - hy, base + hx - hy, base + hx + hy, base - hx + hy];
        let clip = corners.map(|c| mvp * c.extend(1.0));
        let p = painter.with_clip_rect(rect);
        let color = theme::ACCENT;
        if clip.iter().all(|c| c.w > 1e-6) {
            let pts: Vec<egui::Pos2> = clip.iter().map(|c| crate::diagnostics::screen(*c, rect)).collect();
            p.add(egui::Shape::convex_polygon(pts, Color32::from_rgba_unmultiplied(color.r(), color.g(), color.b(), 14), egui::Stroke::NONE));
        }
        for i in 0..4 {
            if let Some((a, b)) = crate::diagnostics::clip_segment(clip[i], clip[(i + 1) % 4]) {
                p.line_segment([crate::diagnostics::screen(a, rect), crate::diagnostics::screen(b, rect)], egui::Stroke::new(1.5, color));
            }
        }
    }
}
