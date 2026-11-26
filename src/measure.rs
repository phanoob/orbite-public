//! Deux points du maillage source, en unités du fichier. La cible est toujours
//! en millimètres ; le facteur s'applique uniformément à tout le modèle.

use anyhow::{Result, ensure};
use eframe::egui::{self, Align2, Color32, FontId, Rect, Stroke};
use glam::{Mat4, Vec3};

#[derive(Clone)]
pub struct Measure {
    pub enabled: bool,
    pub snap: bool,
    pub points: Vec<Vec3>,
    pub target_mm: f32,
}

impl Default for Measure {
    fn default() -> Self {
        Self {
            enabled: false,
            snap: true,
            points: Vec::new(),
            target_mm: 3.0,
        }
    }
}

impl Measure {
    pub fn add(&mut self, point: Vec3, unit_mm: f32) {
        if !point.is_finite() {
            return;
        }
        if self.points.len() == 2 {
            self.points.clear();
        }
        self.points.push(point);
        if let Some(distance) = self.length_mm(unit_mm) {
            self.target_mm = distance;
        }
    }

    pub fn length_mm(&self, unit_mm: f32) -> Option<f32> {
        (self.points.len() == 2).then(|| self.points[0].distance(self.points[1]) * unit_mm)
    }

    pub fn factor(&self, unit_mm: f32) -> Result<f32> {
        let length = self
            .length_mm(unit_mm)
            .ok_or_else(|| anyhow::anyhow!("Choisir deux points sur le modèle"))?;
        ensure!(
            length.is_finite() && length > 0.0,
            "Les deux points doivent être distincts"
        );
        ensure!(
            self.target_mm.is_finite() && self.target_mm > 0.0,
            "La longueur cible doit être positive"
        );
        let factor = self.target_mm / length;
        ensure!(
            factor.is_finite() && (1e-6..=1e6).contains(&factor),
            "Facteur de redimensionnement hors limites"
        );
        Ok(factor)
    }

    pub fn scaled(&self, factors: [f32; 3]) -> Self {
        let mut out = self.clone();
        for point in &mut out.points {
            *point *= Vec3::from(factors);
        }
        out
    }

    pub fn paint(
        &self,
        painter: &egui::Painter,
        rect: Rect,
        mvp: Mat4,
        unit_mm: f32,
        hover: Option<Vec3>,
    ) {
        if !self.enabled {
            return;
        }
        let p = painter.with_clip_rect(rect);
        let color = Color32::from_rgb(255, 220, 95);
        let project = |point: Vec3| mvp * point.extend(1.0);
        let points: Vec<_> = self
            .points
            .iter()
            .copied()
            .chain(hover.filter(|_| self.points.len() < 2))
            .collect();
        if points.len() == 2
            && let Some((a, b)) =
                crate::diagnostics::clip_segment(project(points[0]), project(points[1]))
        {
            let a = crate::diagnostics::screen(a, rect);
            let b = crate::diagnostics::screen(b, rect);
            p.line_segment([a, b], Stroke::new(5.0, Color32::from_black_alpha(180)));
            p.line_segment([a, b], Stroke::new(2.0, color));
            let label =
                format!("{:.3} mm", points[0].distance(points[1]) * unit_mm).replace('.', ",");
            let middle = a.lerp(b, 0.5) - egui::vec2(0.0, 14.0);
            p.text(
                middle + egui::vec2(1.0, 1.0),
                Align2::CENTER_CENTER,
                &label,
                FontId::proportional(16.0),
                Color32::BLACK,
            );
            p.text(
                middle,
                Align2::CENTER_CENTER,
                label,
                FontId::proportional(16.0),
                color,
            );
        }
        for (i, point) in points.iter().enumerate() {
            let clip = project(*point);
            if crate::diagnostics::clip_segment(clip, clip).is_none() {
                continue;
            }
            let pos = crate::diagnostics::screen(clip, rect);
            p.circle_filled(pos, 6.0, Color32::BLACK);
            p.circle_filled(pos, 4.0, color);
            p.text(
                pos + egui::vec2(10.0, -10.0),
                Align2::LEFT_BOTTOM,
                if i == 0 { "A" } else { "B" },
                FontId::proportional(14.0),
                color,
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn target_length_scales_every_axis_and_respects_source_units() {
        for unit in [1.0, 1000.0] {
            let mut m = Measure::default();
            m.add(Vec3::ZERO, unit);
            m.add(Vec3::new(2.0 / unit, 0.0, 0.0), unit);
            m.target_mm = 3.0;
            let k = m.factor(unit).unwrap();
            assert!((k - 1.5).abs() < 1e-6);
            assert!((m.scaled([k; 3]).length_mm(unit).unwrap() - 3.0).abs() < 1e-5);
        }
    }
    #[test]
    fn invalid_points_and_targets_do_not_produce_a_scale() {
        let mut m = Measure::default();
        assert!(m.factor(1.0).is_err());
        m.add(Vec3::ZERO, 1.0);
        m.add(Vec3::ZERO, 1.0);
        m.target_mm = 3.0;
        assert!(m.factor(1.0).is_err());
        m.add(Vec3::ZERO, 1.0);
        m.add(Vec3::X, 1.0);
        m.target_mm = f32::NAN;
        assert!(m.factor(1.0).is_err());
    }
}
