//! Repères de contrôle, indépendants du maillage et visibles à travers la pièce.

use eframe::egui::{self, Color32, Pos2, Rect, Stroke};
use glam::{Mat4, Vec3, Vec4};

/// Le bilan reste complet ; seuls les repères affichés sont plafonnés par catégorie.
const MAX_MARKERS: usize = 2000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    OpenEdge,
    NonManifold,
    Flipped,
    Degenerate,
    DuplicateFace,
    DuplicateVertex,
    SmallShell,
    VertexContact,
    Intersection,
}

impl Kind {
    pub const ALL: [Self; 9] = [
        Self::OpenEdge,
        Self::NonManifold,
        Self::Flipped,
        Self::Degenerate,
        Self::DuplicateFace,
        Self::DuplicateVertex,
        Self::SmallShell,
        Self::VertexContact,
        Self::Intersection,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::OpenEdge => "Bords ouverts",
            Self::NonManifold => "Arêtes non-manifold",
            Self::Flipped => "Faces mal orientées",
            Self::Degenerate => "Faces dégénérées",
            Self::DuplicateFace => "Faces en double",
            Self::DuplicateVertex => "Sommets en double",
            Self::SmallShell => "Petits morceaux et microvolumes",
            Self::VertexContact => "Contacts par un sommet",
            Self::Intersection => "Surfaces qui se croisent",
        }
    }

    pub fn color(self) -> Color32 {
        match self {
            Self::OpenEdge => Color32::from_rgb(255, 174, 80),
            Self::NonManifold => Color32::from_rgb(255, 92, 88),
            Self::Flipped => Color32::from_rgb(250, 110, 190),
            Self::Degenerate => Color32::from_rgb(246, 216, 80),
            Self::DuplicateFace => Color32::from_rgb(185, 145, 255),
            Self::DuplicateVertex => Color32::from_rgb(90, 210, 255),
            Self::SmallShell => Color32::from_rgb(110, 225, 160),
            Self::VertexContact => Color32::from_rgb(255, 125, 75),
            Self::Intersection => Color32::from_rgb(255, 75, 210),
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Marker {
    points: [Vec3; 3],
    len: usize,
}

impl Marker {
    fn new(points: &[Vec3]) -> Self {
        assert!((1..=3).contains(&points.len()));
        let mut marker = Self {
            points: [Vec3::ZERO; 3],
            len: points.len(),
        };
        marker.points[..points.len()].copy_from_slice(points);
        marker
    }

    pub fn points(&self) -> &[Vec3] {
        &self.points[..self.len]
    }
}

#[derive(Default)]
pub struct Markers {
    groups: [Vec<Marker>; 9],
    totals: [usize; 9],
}

impl Markers {
    pub fn add(&mut self, kind: Kind, points: &[Vec3]) {
        let k = kind as usize;
        self.totals[k] += 1;
        if self.groups[k].len() < MAX_MARKERS {
            self.groups[k].push(Marker::new(points));
        }
    }

    pub fn total(&self, kind: Kind) -> usize {
        self.totals[kind as usize]
    }

    pub fn entries(&self, filter: Option<Kind>) -> impl Iterator<Item = (Kind, &Marker)> {
        Kind::ALL
            .into_iter()
            .filter(move |&k| filter.is_none_or(|f| f == k))
            .flat_map(|k| self.groups[k as usize].iter().map(move |m| (k, m)))
    }

    pub fn len(&self, filter: Option<Kind>) -> usize {
        Kind::ALL
            .into_iter()
            .filter(|&k| filter.is_none_or(|f| f == k))
            .map(|k| self.groups[k as usize].len())
            .sum()
    }

    pub fn total_for(&self, filter: Option<Kind>) -> usize {
        Kind::ALL
            .into_iter()
            .filter(|&k| filter.is_none_or(|f| f == k))
            .map(|k| self.total(k))
            .sum()
    }
}

#[derive(Default)]
pub struct View {
    pub markers: Markers,
    pub visible: bool,
    pub filter: Option<Kind>,
    pub selected: usize,
}

impl View {
    pub fn select_filter(&mut self, filter: Option<Kind>) {
        if self.filter != filter {
            self.filter = filter;
            self.selected = 0;
        }
    }

    pub fn step(&mut self, forward: bool) {
        let n = self.markers.len(self.filter);
        if n > 0 {
            self.selected = if forward {
                (self.selected + 1) % n
            } else {
                (self.selected + n - 1) % n
            };
        }
    }

    pub fn bounds(&self, model: Mat4, all: bool) -> Option<(Vec3, Vec3)> {
        let mut min = Vec3::splat(f32::INFINITY);
        let mut max = Vec3::splat(f32::NEG_INFINITY);
        for (i, (_, marker)) in self.markers.entries(self.filter).enumerate() {
            if !all && i != self.selected {
                continue;
            }
            for &point in marker.points() {
                let point = model.transform_point3(point);
                min = min.min(point);
                max = max.max(point);
            }
        }
        min.is_finite().then_some((min, max))
    }

    pub fn paint(&self, painter: &egui::Painter, rect: Rect, mvp: Mat4) {
        if !self.visible {
            return;
        }
        let painter = painter.with_clip_rect(rect);
        // Le repère actif est dessiné en dernier pour rester reconnaissable.
        for (i, (kind, marker)) in self.markers.entries(self.filter).enumerate() {
            if i != self.selected {
                paint_marker(&painter, rect, mvp, marker, kind.color(), false);
            }
        }
        if let Some((kind, marker)) = self.markers.entries(self.filter).nth(self.selected) {
            paint_marker(&painter, rect, mvp, marker, kind.color(), true);
        }
    }
}

pub(crate) fn screen(p: Vec4, rect: Rect) -> Pos2 {
    let p = p.truncate() / p.w;
    egui::pos2(
        rect.left() + (p.x + 1.0) * rect.width() * 0.5,
        rect.top() + (1.0 - p.y) * rect.height() * 0.5,
    )
}

fn planes(p: Vec4) -> [f32; 7] {
    [
        p.w + p.x,
        p.w - p.x,
        p.w + p.y,
        p.w - p.y,
        p.z,
        p.w - p.z,
        p.w - 1e-7,
    ]
}

/// Découpe avant la division perspective : aucun trait ne traverse l'écran si un
/// sommet passe derrière la caméra ou devant le plan proche (profondeur DirectX 0..1).
pub(crate) fn clip_segment(a: Vec4, b: Vec4) -> Option<(Vec4, Vec4)> {
    if !a.is_finite() || !b.is_finite() {
        return None;
    }
    let (mut enter, mut exit) = (0.0f32, 1.0f32);
    for (fa, fb) in planes(a).into_iter().zip(planes(b)) {
        if fa < 0.0 && fb < 0.0 {
            return None;
        }
        if (fa < 0.0) != (fb < 0.0) {
            let t = fa / (fa - fb);
            if fa < 0.0 {
                enter = enter.max(t);
            } else {
                exit = exit.min(t);
            }
        }
    }
    (enter <= exit).then(|| (a.lerp(b, enter), a.lerp(b, exit)))
}

fn paint_marker(
    painter: &egui::Painter,
    rect: Rect,
    mvp: Mat4,
    marker: &Marker,
    color: Color32,
    active: bool,
) {
    let points: Vec<Vec4> = marker
        .points()
        .iter()
        .map(|p| mvp * p.extend(1.0))
        .collect();
    let mut min = Pos2::new(f32::INFINITY, f32::INFINITY);
    let mut max = Pos2::new(f32::NEG_INFINITY, f32::NEG_INFINITY);
    let mut include = |p: Pos2| {
        min = min.min(p);
        max = max.max(p);
    };
    let count = if points.len() == 3 {
        3
    } else {
        points.len() - 1
    };
    for i in 0..count {
        if let Some((a, b)) = clip_segment(points[i], points[(i + 1) % points.len()]) {
            let line = [screen(a, rect), screen(b, rect)];
            include(line[0]);
            include(line[1]);
            painter.line_segment(
                line,
                Stroke::new(
                    if active { 5.0 } else { 3.0 },
                    Color32::from_black_alpha(190),
                ),
            );
            painter.line_segment(line, Stroke::new(if active { 2.5 } else { 1.5 }, color));
        }
    }
    if points.len() == 1 && points[0].is_finite() && planes(points[0]).into_iter().all(|f| f >= 0.0)
    {
        include(screen(points[0], rect));
    }
    if min.x.is_finite() {
        let center = min + (max - min) * 0.5;
        if active || min.distance(max) < 5.0 {
            let radius = if active { 8.0 } else { 3.0 };
            painter.circle_stroke(
                center,
                radius,
                Stroke::new(4.0, Color32::from_black_alpha(190)),
            );
            painter.circle_stroke(center, radius, Stroke::new(2.0, color));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clipping_rejects_behind_camera_and_clips_near_plane() {
        assert!(
            clip_segment(
                Vec4::new(0.0, 0.0, -2.0, -1.0),
                Vec4::new(1.0, 0.0, -2.0, -1.0)
            )
            .is_none()
        );
        let (a, b) = clip_segment(
            Vec4::new(0.0, 0.0, -1.0, 1.0),
            Vec4::new(0.5, 0.0, 0.5, 1.0),
        )
        .unwrap();
        assert!(a.z.abs() < 1e-6);
        assert!((b.z - 0.5).abs() < 1e-6);
    }

    #[test]
    fn clipping_bounds_side_planes_and_rejects_nonfinite_points() {
        let (a, b) = clip_segment(
            Vec4::new(-2.0, 0.0, 0.5, 1.0),
            Vec4::new(2.0, 0.0, 0.5, 1.0),
        )
        .unwrap();
        assert!((a.x + 1.0).abs() < 1e-6 && (b.x - 1.0).abs() < 1e-6);
        assert!(clip_segment(Vec4::splat(f32::NAN), Vec4::ONE).is_none());
    }

    #[test]
    fn cap_keeps_complete_totals_and_navigation_respects_filter() {
        let mut view = View::default();
        for _ in 0..MAX_MARKERS + 5 {
            view.markers.add(Kind::OpenEdge, &[Vec3::ZERO, Vec3::X]);
        }
        view.markers.add(Kind::NonManifold, &[Vec3::Y, Vec3::Z]);
        assert_eq!(view.markers.len(None), MAX_MARKERS + 1);
        assert_eq!(view.markers.total_for(None), MAX_MARKERS + 6);
        view.step(false);
        assert_eq!(view.selected, MAX_MARKERS);
        view.select_filter(Some(Kind::NonManifold));
        assert_eq!(view.selected, 0);
        assert_eq!(view.markers.len(view.filter), 1);
        view.step(true);
        assert_eq!(view.selected, 0);
        let (min, max) = view
            .bounds(Mat4::from_rotation_x(-std::f32::consts::FRAC_PI_2), false)
            .unwrap();
        assert!((min - Vec3::new(0.0, 0.0, -1.0)).length() < 1e-6);
        assert!((max - Vec3::new(0.0, 1.0, 0.0)).length() < 1e-6);
        view.select_filter(Some(Kind::Degenerate));
        view.step(false);
        assert!(view.bounds(Mat4::IDENTITY, false).is_none());
    }
}
