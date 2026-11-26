//! Nettoyage en un clic des modèles générés par IA, sous la réparation de l'onglet Modèle.

use super::{App, Edit, fmt_ms};
use crate::cleanup;
use crate::repair;
use crate::theme;
use eframe::egui::{self, RichText};
use std::sync::Arc;

impl App {
    pub(super) fn cleanup_controls(&mut self, ui: &mut egui::Ui, busy: bool) {
        let ctx = ui.ctx().clone();
        if self.model.is_none() {
            return;
        }
        theme::heading(ui, "Modèle généré par IA");
        ui.label(
            RichText::new("Retire les débris qui flottent autour, les coques en double cachées dans la matière et les doubles parois presque collées, puis répare.")
                .small()
                .color(theme::WEAK),
        );
        ui.add_enabled_ui(!busy, |ui| {
            egui::CollapsingHeader::new("Réglages du nettoyage").id_salt("reglages_nettoyage").show(ui, |ui| {
                let p = &mut self.s.cleanup;
                egui::Grid::new("nettoyage").num_columns(2).spacing(egui::vec2(10.0, 6.0)).show(ui, |ui| {
                    ui.label(RichText::new("Débris").color(theme::WEAK));
                    ui.add(egui::Slider::new(&mut p.debris_mm, 0.2..=10.0).step_by(0.1).max_decimals(1).prefix("< ").suffix(" mm"))
                        .on_hover_text("Un morceau séparé plus petit que cela est retiré. Le plus gros morceau n'est jamais touché.");
                    ui.end_row();
                    ui.label(RichText::new("Pellicules").color(theme::WEAK));
                    ui.add(egui::Slider::new(&mut p.film_mm, 0.05..=1.0).step_by(0.05).max_decimals(2).prefix("< ").suffix(" mm"))
                        .on_hover_text("Épaisseur sous laquelle un morceau plat est retiré, et sous laquelle un creux collé à la surface (double paroi) est rempli. Un évidage plus épais est gardé.");
                    ui.end_row();
                });
            });
            ui.horizontal(|ui| {
                ui.label(RichText::new("Annulable avec Ctrl+Z").small().color(theme::WEAK));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if theme::button(ui, "Nettoyer", false).clicked() {
                        self.clean_ai_model(&ctx);
                    }
                });
            });
        });
    }

    fn clean_ai_model(&mut self, ctx: &egui::Context) {
        if self.editing.is_some() || self.model.is_none() {
            return;
        }
        let params = self.s.cleanup;
        let complete = self.complete_analysis;
        let progress = Some(Arc::new(repair::Progress::default()));
        let control = progress.clone();
        self.edit(ctx, "Nettoyage du modèle IA", move |m| {
            let start = std::time::Instant::now();
            let analysis = control.as_ref().map_or(repair::Analysis::Quick, |p| if complete { repair::Analysis::Complete(p) } else { repair::Analysis::QuickWith(p) });
            let cleaned = cleanup::clean(&m.mesh, m.unit_mm, &params);
            let before = repair::check_with(&cleaned.mesh, analysis);
            let mut warning = None;
            let (mesh, repaired) = if before.has_defects() {
                let fixed = repair::automatic::repair(&cleaned.mesh, before, true, m.unit_mm, analysis)?;
                if fixed.report.remaining(true) > 0 {
                    warning = Some(format!("{} Ctrl+Z pour revenir à l'original.", fixed.verdict(before, true)));
                } else if let Some(c) = fixed.shape.caution() {
                    warning = Some(format!("{c} Ctrl+Z pour revenir à l'original."));
                }
                let what = if fixed.report.printable() { "réparé" } else { "réparation partielle" };
                (fixed.mesh, Some(what))
            } else {
                (cleaned.mesh.clone(), None)
            };
            anyhow::ensure!(cleaned.removed() > 0 || repaired.is_some(), "Rien à nettoyer : ni débris, ni double paroi, ni défaut");
            let note = format!(
                "Nettoyé en {} : {}{} · Ctrl+Z pour annuler",
                fmt_ms(start.elapsed().as_secs_f64() * 1000.0),
                cleaned.summary(),
                repaired.map(|r| format!(", puis {r}")).unwrap_or_default()
            );
            Ok(Edit { model: m.with_mesh(mesh, m.smooth), note, warning, refit: false, measurement: None })
        });
        self.edit_progress = progress;
    }
}
