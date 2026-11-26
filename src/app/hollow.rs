//! Évidage pour la résine : réglages du panneau Retouche et trous placés à la main dans la vue.

use super::{App, Edit};
use crate::mesh::UpAxis;
use crate::repair::{self, hollow::{self, Quality}};
use crate::theme;
use eframe::egui::{self, Color32, Rect, RichText, Stroke};
use glam::{Mat4, Vec3};
use std::sync::Arc;

/// Réglages gardés d'une session à l'autre.
#[derive(Clone, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct HollowSettings {
    wall_mm: f32,
    quality: Quality,
    holes: usize,
    hole_mm: f32,
}

impl Default for HollowSettings {
    fn default() -> Self {
        let p = hollow::Params::default();
        Self { wall_mm: p.wall_mm as f32, quality: p.quality, holes: p.holes, hole_mm: p.hole_mm as f32 }
    }
}

/// Trous choisis à la main sur le modèle affiché, en unités du fichier.
#[derive(Default)]
pub struct HollowPicks {
    /// Un clic dans la vue pose un trou.
    pub placing: bool,
    pub(super) points: Vec<Vec3>,
    /// Modèle sur lequel les points ont été posés.
    model: usize,
}

impl App {
    pub(super) fn hollow_controls(&mut self, ui: &mut egui::Ui, busy: bool) {
        let ctx = ui.ctx().clone();
        let Some(m) = self.model.clone() else { return };
        let key = Arc::as_ptr(&m) as usize;
        if self.hollow_picks.model != key {
            self.hollow_picks.points.clear();
            self.hollow_picks.model = key;
        }
        theme::heading(ui, "Évider pour la résine");
        ui.label(
            RichText::new("Creuse l'intérieur sous une paroi d'épaisseur choisie et perce des trous pour que la résine s'écoule. Les parties trop fines restent pleines.")
                .small()
                .color(theme::WEAK),
        );
        ui.add_enabled_ui(!busy, |ui| {
            let s = &mut self.s.hollow;
            egui::Grid::new("hollow").num_columns(2).spacing(egui::vec2(10.0, 6.0)).show(ui, |ui| {
                ui.label(RichText::new("Paroi").color(theme::WEAK));
                ui.add(egui::Slider::new(&mut s.wall_mm, 0.8..=5.0).step_by(0.1).max_decimals(1).suffix(" mm"))
                    .on_hover_text("Épaisseur de matière gardée sous la surface (2 mm convient à la plupart des résines)");
                ui.end_row();
                ui.label(RichText::new("Finesse").color(theme::WEAK));
                ui.horizontal(|ui| {
                    for q in Quality::ALL {
                        if theme::chip(ui, q.label(), s.quality == q).clicked() {
                            s.quality = q;
                        }
                    }
                })
                .response
                .on_hover_text("Plus fin : creux plus fidèle à la forme, calcul plus long");
                ui.end_row();
                ui.label(RichText::new("Trous").color(theme::WEAK));
                ui.add_enabled(!self.hollow_picks.placing, egui::DragValue::new(&mut s.holes).range(0..=12).speed(0.1))
                    .on_hover_text("Placés automatiquement aux points bas, côté plateau ; au moins un par creux. 0 : aucun trou");
                ui.end_row();
                ui.label(RichText::new("Diamètre").color(theme::WEAK));
                ui.add(egui::Slider::new(&mut s.hole_mm, 1.0..=8.0).step_by(0.5).max_decimals(1).suffix(" mm"));
                ui.end_row();
            });
            if ui
                .checkbox(&mut self.hollow_picks.placing, "Placer les trous à la main")
                .on_hover_text("Cliquer sur le modèle pour poser chaque trou")
                .changed()
                && self.hollow_picks.placing
            {
                self.text_picks.placing = false;
                // Le clic dans la vue passe par l'analyse des morceaux.
                self.start_report(&ctx);
            }
            if self.hollow_picks.placing {
                ui.horizontal(|ui| {
                    let n = self.hollow_picks.points.len();
                    ui.label(
                        RichText::new(match n {
                            0 => "Cliquer sur le modèle pour poser un trou.".to_string(),
                            1 => "1 trou posé.".to_string(),
                            n => format!("{n} trous posés."),
                        })
                        .small()
                        .color(theme::WEAK),
                    );
                    if n > 0 && ui.small_button("Effacer").clicked() {
                        self.hollow_picks.points.clear();
                    }
                });
            }
            ui.horizontal(|ui| {
                let size = m.stats_mm();
                let volume = size.volume / 1000.0;
                ui.label(RichText::new(format!("Volume actuel : {volume:.1} ml")).small().color(theme::WEAK));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let ready = !self.hollow_picks.placing || !self.hollow_picks.points.is_empty();
                    if ui.add_enabled(ready, egui::Button::new("Évider")).on_hover_text("Ctrl+Z pour revenir à la pièce pleine").clicked() {
                        self.hollow(&ctx);
                    }
                });
            });
        });
    }

    fn hollow(&mut self, ctx: &egui::Context) {
        if self.editing.is_some() || self.model.is_none() {
            return;
        }
        let s = self.s.hollow.clone();
        let params = hollow::Params {
            wall_mm: f64::from(s.wall_mm),
            quality: s.quality,
            holes: s.holes,
            hole_mm: f64::from(s.hole_mm),
            up: match self.up() {
                UpAxis::Z => Vec3::Z,
                UpAxis::Y => Vec3::Y,
            },
            manual: if self.hollow_picks.placing { self.hollow_picks.points.clone() } else { Vec::new() },
        };
        let progress = Some(Arc::new(repair::Progress::default()));
        let control = progress.clone();
        self.edit(ctx, "Évidage", move |m| {
            let start = std::time::Instant::now();
            let analysis = control.as_ref().map_or(repair::Analysis::Quick, |p| repair::Analysis::QuickWith(p));
            let done = hollow::hollow(&m.mesh, m.unit_mm, &params, analysis)?;
            let note = format!(
                "Évidé en {} : {} · Ctrl+Z pour annuler",
                super::fmt_ms(start.elapsed().as_secs_f64() * 1000.0),
                done.summary()
            );
            let warning = (done.missed_holes > 0 && !done.holes.is_empty()).then(|| {
                format!(
                    "{} trou(s) n'ont pas pu être percés (aucun endroit assez plat et assez mince) : essayez un diamètre plus petit ou placez-les à la main.",
                    done.missed_holes
                )
            });
            Ok(Edit { model: m.with_mesh(done.mesh, m.smooth), note, warning, refit: false, measurement: None })
        });
        self.edit_progress = progress;
        self.hollow_picks.placing = false;
    }

    /// Un clic sur le modèle pendant la pose des trous.
    pub(super) fn hollow_click(&mut self, point: Vec3) {
        if point.is_finite() {
            self.hollow_picks.points.push(point);
        }
    }

    pub(super) fn paint_hollow_picks(&self, painter: &egui::Painter, rect: Rect, mvp: Mat4, hover: Option<Vec3>) {
        if !self.hollow_picks.placing {
            return;
        }
        let p = painter.with_clip_rect(rect);
        let unit = self.model.as_ref().map_or(1.0, |m| m.unit_mm);
        // Rayon à l'écran : le diamètre du trou projeté au point posé.
        let radius = |point: Vec3| {
            let r = self.s.hollow.hole_mm / 2.0 / unit;
            let a = mvp * point.extend(1.0);
            let side = (mvp.inverse() * glam::Vec4::new(1.0, 0.0, 0.0, 0.0)).truncate().normalize_or_zero();
            let b = mvp * (point + side * r).extend(1.0);
            let (a, b) = (crate::diagnostics::clip_segment(a, a), crate::diagnostics::clip_segment(b, b));
            match (a, b) {
                (Some((a, _)), Some((b, _))) => {
                    crate::diagnostics::screen(a, rect).distance(crate::diagnostics::screen(b, rect)).clamp(3.0, 60.0)
                }
                _ => 4.0,
            }
        };
        let color = Color32::from_rgb(255, 150, 70);
        for (point, placed) in self.hollow_picks.points.iter().map(|q| (*q, true)).chain(hover.map(|q| (q, false))) {
            let clip = mvp * point.extend(1.0);
            let Some((c, _)) = crate::diagnostics::clip_segment(clip, clip) else { continue };
            let center = crate::diagnostics::screen(c, rect);
            let r = radius(point);
            p.circle_stroke(center, r, Stroke::new(4.0, Color32::from_black_alpha(160)));
            p.circle_stroke(center, r, Stroke::new(2.0, if placed { color } else { color.gamma_multiply(0.6) }));
        }
    }
}
