//! Unir un morceau au reste du modèle : le rapprocher, le déplacer à la main, puis le souder.

use super::cut::{Arrows, OnScreen, paint_value};
use super::{App, Edit, fmt_ms, num};
use crate::repair::{self, Analysis};
use crate::{theme, unite};
use eframe::egui::{self, Color32, RichText, Stroke};
use glam::{Mat4, Vec3};
use std::sync::Arc;
use std::sync::mpsc::{Receiver, channel};

/// Triangles dessinés pendant le glissement.
const SAMPLE: usize = 1200;

pub(super) struct Panel {
    pub(super) depth_mm: f32,
    /// Morceau dont les flèches sont affichées.
    pub(super) moving: Option<usize>,
    approach: Option<(usize, Receiver<anyhow::Result<unite::Approach>>)>,
    view: Option<(egui::Rect, Mat4)>,
    hover: Option<usize>,
    drag: Option<Drag>,
    sample: Vec<[Vec3; 3]>,
}

struct Drag {
    axis: usize,
    start: egui::Pos2,
    rate: egui::Vec2,
    from: Vec3,
    offset: Vec3,
}

impl Default for Panel {
    fn default() -> Self {
        Self { depth_mm: unite::DEPTH_MM, moving: None, approach: None, view: None, hover: None, drag: None, sample: Vec::new() }
    }
}

impl Panel {
    /// Un autre modèle est affiché : seul le réglage reste.
    pub(super) fn reset(&mut self) {
        *self = Self { depth_mm: self.depth_mm, ..Self::default() };
    }

    #[cfg(test)]
    pub(super) fn busy(&self) -> bool {
        self.approach.is_some()
    }
}

impl App {
    pub(super) fn unite_controls(&mut self, ui: &mut egui::Ui, piece: usize, count: usize) {
        if count < 2 {
            return;
        }
        let ctx = ui.ctx().clone();
        let unit = self.model.as_ref().map_or(1.0, |m| m.unit_mm);
        ui.add_space(4.0);
        ui.label(RichText::new("Unir au reste du modèle").strong());
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(self.unite.approach.is_none(), egui::Button::new("Rapprocher"))
                .on_hover_text("Amène le morceau au contact du reste, par le plus court chemin, et l'enfonce un peu")
                .clicked()
            {
                self.start_approach(&ctx, piece);
            }
            let moving = self.unite.moving == Some(piece);
            if ui.selectable_label(moving, "Déplacer").on_hover_text("Flèches X, Y et Z dans la vue. Ctrl : pas de 1 mm.").clicked() {
                self.unite.moving = (!moving).then_some(piece);
            }
            if ui.button("Unir").on_hover_text("Soude le morceau au reste, là où il est. Annulable avec Ctrl+Z.").clicked() {
                self.start_unite(&ctx, piece);
            }
            if self.unite.approach.is_some() {
                ui.spinner();
            }
        });
        ui.horizontal(|ui| {
            ui.label("Enfoncement");
            ui.add(egui::DragValue::new(&mut self.unite.depth_mm).speed(0.02).range(0.01..=50.0).max_decimals(2).suffix(" mm"))
                .on_hover_text("Profondeur à laquelle « Rapprocher » enfonce le morceau");
        });
        let mut offset = self.component_view.offset(piece) * unit;
        if self.unite.moving == Some(piece) || offset != Vec3::ZERO {
            let before = offset;
            ui.horizontal_wrapped(|ui| {
                for (axis, value) in ["X", "Y", "Z"].into_iter().zip([&mut offset.x, &mut offset.y, &mut offset.z]) {
                    ui.label(axis);
                    ui.add(egui::DragValue::new(value).speed(0.05).max_decimals(3).suffix(" mm"));
                }
            });
            if offset != before {
                self.component_view.moved = Some((piece, offset / unit));
            }
            if ui.add_enabled(offset != Vec3::ZERO, egui::Button::new("Remettre en place")).clicked() {
                self.component_view.moved = None;
            }
        }
        ui.label(RichText::new("Le morceau ne bouge que dans la vue tant qu'il n'est pas uni. Le fichier d'origine n'est pas touché.").small().color(theme::WEAK));
    }

    /// Un morceau est en cours de placement : un clic dans la vue ne change pas la sélection.
    pub(super) fn placing_piece(&self) -> bool {
        self.component_view.selected.is_some_and(|p| self.unite.moving == Some(p) || self.component_view.offset(p) != Vec3::ZERO)
    }

    /// Remet le morceau déplacé à sa place ; faux s'il n'y en a pas.
    pub(super) fn put_piece_back(&mut self, ctx: &egui::Context) -> bool {
        let moved = self.component_view.moved.take().is_some();
        if moved {
            self.unite.drag = None;
            self.start_component_mesh(ctx);
        }
        moved
    }

    fn start_approach(&mut self, ctx: &egui::Context, piece: usize) {
        let (Some(model), Some(components)) = (self.model.clone(), self.components.clone()) else { return };
        let offset = self.component_view.offset(piece);
        let depth = self.unite.depth_mm / model.unit_mm;
        let (tx, rx) = channel();
        let ctx = ctx.clone();
        std::thread::spawn(move || {
            let found = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| unite::approach(&model.mesh, &components, piece, offset, depth)))
                .unwrap_or_else(|_| Err(anyhow::anyhow!("le calcul s'est arrêté sur une erreur interne")));
            let _ = tx.send(found);
            ctx.request_repaint();
        });
        self.unite.approach = Some((piece, rx));
    }

    pub(super) fn poll_approach(&mut self, ctx: &egui::Context) {
        let Some((piece, found)) = self.unite.approach.as_ref().and_then(|(piece, rx)| Some((*piece, rx.try_recv().ok()?))) else { return };
        self.unite.approach = None;
        if self.editing.is_some() {
            return;
        }
        match found {
            Ok(a) => {
                let unit = self.model.as_ref().map_or(1.0, |m| m.unit_mm);
                self.component_view.moved = Some((piece, a.offset));
                self.start_component_mesh(ctx);
                self.toast(ctx, format!("Écart trouvé : {} mm. Le morceau est enfoncé de {} mm : cliquer sur Unir.", num(a.gap * unit), num(self.unite.depth_mm)), false, None);
            }
            Err(e) => self.toast(ctx, format!("Rapprochement impossible : {e}"), true, None),
        }
    }

    fn start_unite(&mut self, ctx: &egui::Context, piece: usize) {
        let Some(components) = self.components.clone() else { return };
        let offset = self.component_view.offset(piece);
        self.unite.moving = None;
        let progress = Arc::new(repair::Progress::default());
        let control = progress.clone();
        self.edit(ctx, "Union du morceau", move |m| {
            let start = std::time::Instant::now();
            let united = unite::unite(&m.mesh, &components, piece, offset, m.smooth, Analysis::Complete(&control))?;
            let rest = if united.pieces == 1 { "le modèle est d'un seul tenant".to_string() } else { format!("il reste {} morceaux", united.pieces) };
            Ok(Edit {
                model: m.with_mesh(united.mesh, m.smooth),
                note: format!("Morceau {} uni en {} : {rest} · Ctrl+Z pour annuler", piece + 1, fmt_ms(start.elapsed().as_secs_f64() * 1000.0)),
                warning: None,
                refit: false,
                measurement: None,
            })
        });
        self.edit_progress = Some(progress);
    }

    /// Morceau à déplacer avec les flèches, si elles sont affichées.
    fn piece_in_hand(&self) -> Option<usize> {
        let piece = self.unite.moving?;
        let shown = self.s.show_panel
            && self.s.tab == super::Tab::Model
            && self.show_components
            && self.editing.is_none()
            && self.component_view.selected == Some(piece)
            && self.component_view.is_visible(piece);
        shown.then_some(piece)
    }

    pub(super) fn unite_arrows(&self) -> Option<Arrows> {
        let piece = self.piece_in_hand()?;
        let (rect, mvp) = self.unite.view?;
        let m = self.model.as_ref()?;
        let (lo, hi) = self.components.as_ref()?.bounds(piece)?;
        let offset = self.unite.drag.as_ref().map_or(self.component_view.offset(piece), |d| d.offset);
        let diag = f64::from((m.stats.max - m.stats.min).length()).max(1e-9);
        Arrows::at(OnScreen { rect, mvp, diag }, ((lo + hi) * 0.5 + offset).as_dvec3(), m.unit_mm)
    }

    /// Souris sur les flèches. Vrai quand elles la prennent : la vue ne doit alors pas tourner.
    pub(super) fn unite_gizmo(&mut self, resp: &egui::Response, ctx: &egui::Context) -> bool {
        let Some(piece) = self.piece_in_hand() else {
            self.unite.hover = None;
            self.unite.view = None;
            return self.unite.drag.take().is_some();
        };
        let Some(arrows) = self.unite_arrows() else { return self.unite.drag.take().is_some() };
        let primary = egui::PointerButton::Primary;
        if self.unite.drag.is_none() {
            self.unite.hover = resp.hover_pos().and_then(|p| arrows.pick(p)).map(|h| h.0);
            if self.unite.hover.is_some() {
                ctx.set_cursor_icon(egui::CursorIcon::Grab);
            }
            let shift = ctx.input(|i| i.modifiers.shift);
            let Some((axis, rate, start)) = (resp.drag_started_by(primary) && !shift)
                .then(|| ctx.input(|i| i.pointer.press_origin()))
                .flatten()
                .and_then(|origin| arrows.pick(origin).map(|(axis, rate)| (axis, rate, origin)))
            else {
                return false;
            };
            let from = self.component_view.offset(piece);
            if let (Some(m), Some(c)) = (&self.model, &self.components) {
                self.unite.sample = c.sample(&m.mesh, piece, SAMPLE);
            }
            self.unite.drag = Some(Drag { axis, start, rate, from, offset: from });
        }
        let unit = self.model.as_ref().map_or(1.0, |m| m.unit_mm);
        let snap = ctx.input(|i| i.modifiers.ctrl || i.modifiers.command);
        let Some(d) = &mut self.unite.drag else { return false };
        let Some(pos) = resp.interact_pointer_pos().filter(|_| resp.dragged_by(primary)) else {
            // Relâché : le morceau reste là, la vue est refaite avec lui
            let offset = d.offset;
            self.unite.drag = None;
            self.component_view.moved = Some((piece, offset));
            self.start_component_mesh(ctx);
            return true;
        };
        let mut mm = d.from[d.axis] * unit + (pos - d.start).dot(d.rate) / d.rate.length_sq();
        if snap {
            mm = mm.round();
        }
        d.offset = d.from;
        d.offset[d.axis] = mm / unit;
        ctx.request_repaint();
        true
    }

    /// Flèches, et le morceau en traits pendant qu'on le déplace.
    pub(super) fn paint_unite(&mut self, painter: &egui::Painter, rect: egui::Rect, mvp: Mat4) {
        if self.piece_in_hand().is_none() {
            self.unite.view = None;
            return;
        }
        self.unite.view = Some((rect, mvp));
        let p = painter.with_clip_rect(rect);
        if let Some(d) = &self.unite.drag {
            let stroke = Stroke::new(1.0, Color32::from_rgb(255, 225, 100));
            for t in &self.unite.sample {
                let q = t.map(|v| mvp * (v + d.offset).extend(1.0));
                for k in 0..3 {
                    if let Some((a, b)) = crate::diagnostics::clip_segment(q[k], q[(k + 1) % 3]) {
                        p.line_segment([crate::diagnostics::screen(a, rect), crate::diagnostics::screen(b, rect)], stroke);
                    }
                }
            }
        }
        let Some(arrows) = self.unite_arrows() else { return };
        arrows.paint(&p, self.unite.drag.as_ref().map(|d| d.axis).or(self.unite.hover));
        if let Some(d) = &self.unite.drag
            && let Some(pos) = painter.ctx().pointer_latest_pos()
        {
            let unit = self.model.as_ref().map_or(1.0, |m| m.unit_mm);
            paint_value(&p, pos, format!("{} : {} mm", ["X", "Y", "Z"][d.axis], num(d.offset[d.axis] * unit)));
        }
    }
}
