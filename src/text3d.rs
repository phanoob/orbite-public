//! Texte en relief ou gravé : contours des lettres d'une police, découpés en triangles, extrudés
//! puis posés sur la surface du modèle et fusionnés avec lui par la découpe locale. Les lettres
//! restent dans un plan, ou épousent la surface : elle est alors « dépliée » pas à pas depuis le
//! point cliqué, et chaque lettre se dresse selon la normale locale.

use crate::bvh::Bvh;
use crate::mesh::Mesh;
use anyhow::{Context, Result, ensure};
use glam::{DVec2, DVec3, Vec3};
use skrifa::instance::{LocationRef, Size};
use skrifa::outline::{DrawSettings, OutlinePen};
use skrifa::string::StringId;
use skrifa::{FontRef, MetadataProvider};
use spade::{AngleLimit, ConstrainedDelaunayTriangulation, Point2, RefinementParameters, Triangulation};
use std::path::{Path, PathBuf};

/// Police livrée avec Orbite, si aucune police du système ne convient.
pub const BUILTIN: &[u8] = epaint_default_fonts::UBUNTU_LIGHT;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Style {
    /// Lettres qui dépassent de la surface, de cette hauteur.
    Raised(f64),
    /// Lettres creusées dans la matière, de cette profondeur.
    Engraved(f64),
}

/// Contours des lettres, en mm, centrés sur l'origine : chaque contour est fermé (le dernier point
/// rejoint le premier sans le répéter), le plein suit la règle du nombre d'enroulements non nul.
pub fn outline(font: &[u8], text: &str, cap_mm: f64, spacing: f64) -> Result<Vec<Vec<DVec2>>> {
    let font = FontRef::from_index(font, 0).context("Police illisible")?;
    let metrics = font.metrics(Size::unscaled(), LocationRef::default());
    let upem = f64::from(metrics.units_per_em.max(1));
    let charmap = font.charmap();
    let glyphs = font.outline_glyphs();
    let advances = font.glyph_metrics(Size::unscaled(), LocationRef::default());
    let cap = metrics.cap_height.map(f64::from).filter(|c| *c > 0.0).unwrap_or(upem * 0.7);
    let scale = cap_mm / cap;
    let line_gap = (f64::from(metrics.ascent - metrics.descent + metrics.leading)).max(upem) * 1.1;
    let lines: Vec<&str> = text.lines().map(str::trim_end).collect();
    let mut polys = Vec::new();
    for (row, line) in lines.iter().enumerate() {
        let mut pen = Pen { tolerance: upem / 600.0, ..Pen::default() };
        let mut x = 0.0;
        for ch in line.chars() {
            let Some(gid) = charmap.map(ch) else { continue };
            pen.offset = DVec2::new(x, -(row as f64) * line_gap * spacing.max(0.5));
            if let Some(glyph) = glyphs.get(gid) {
                glyph.draw(DrawSettings::unhinted(Size::unscaled(), LocationRef::default()), &mut pen).ok();
                pen.finish();
            }
            x += f64::from(advances.advance_width(gid).unwrap_or(upem as f32 * 0.5));
        }
        // Chaque ligne centrée
        let width = x;
        for mut p in pen.polys {
            for q in &mut p {
                q.x -= width / 2.0;
            }
            polys.push(p);
        }
    }
    ensure!(!polys.is_empty(), "Aucune lettre à graver avec cette police");
    let (lo, hi) = bounds(&polys);
    let center = (lo + hi) / 2.0;
    for p in &mut polys {
        for q in p.iter_mut() {
            *q = (*q - center) * scale;
        }
    }
    Ok(polys)
}

pub fn bounds(polys: &[Vec<DVec2>]) -> (DVec2, DVec2) {
    polys.iter().flatten().fold((DVec2::splat(f64::INFINITY), DVec2::splat(f64::NEG_INFINITY)), |(lo, hi), p| (lo.min(*p), hi.max(*p)))
}

#[derive(Default)]
struct Pen {
    tolerance: f64,
    offset: DVec2,
    current: Vec<DVec2>,
    polys: Vec<Vec<DVec2>>,
}

impl Pen {
    fn last(&self) -> DVec2 {
        self.current.last().copied().unwrap_or(self.offset)
    }
    fn push(&mut self, p: DVec2) {
        if self.current.last().is_none_or(|q| q.distance(p) > 1e-9) {
            self.current.push(p);
        }
    }
    fn at(&self, x: f32, y: f32) -> DVec2 {
        self.offset + DVec2::new(f64::from(x), f64::from(y))
    }
    fn finish(&mut self) {
        let mut p = std::mem::take(&mut self.current);
        if p.len() >= 2 && p[0].distance(p[p.len() - 1]) <= 1e-9 {
            p.pop();
        }
        if p.len() >= 3 {
            self.polys.push(p);
        }
    }
    fn steps(&self, length: f64) -> usize {
        ((length / (self.tolerance * 8.0)).sqrt().ceil() as usize).clamp(1, 64)
    }
}

impl OutlinePen for Pen {
    fn move_to(&mut self, x: f32, y: f32) {
        self.finish();
        let p = self.at(x, y);
        self.push(p);
    }
    fn line_to(&mut self, x: f32, y: f32) {
        let p = self.at(x, y);
        self.push(p);
    }
    fn quad_to(&mut self, cx0: f32, cy0: f32, x: f32, y: f32) {
        let (a, c, b) = (self.last(), self.at(cx0, cy0), self.at(x, y));
        let n = self.steps(a.distance(c) + c.distance(b));
        for i in 1..=n {
            let t = i as f64 / n as f64;
            self.push(a * (1.0 - t) * (1.0 - t) + c * 2.0 * t * (1.0 - t) + b * t * t);
        }
    }
    fn curve_to(&mut self, cx0: f32, cy0: f32, cx1: f32, cy1: f32, x: f32, y: f32) {
        let (a, c0, c1, b) = (self.last(), self.at(cx0, cy0), self.at(cx1, cy1), self.at(x, y));
        let n = self.steps(a.distance(c0) + c0.distance(c1) + c1.distance(b));
        for i in 1..=n {
            let t = i as f64 / n as f64;
            let u = 1.0 - t;
            self.push(a * u * u * u + c0 * 3.0 * u * u * t + c1 * 3.0 * u * t * t + b * t * t * t);
        }
    }
    fn close(&mut self) {
        self.finish();
    }
}

/// Nombre d'enroulements des contours autour de `q`.
fn winding(polys: &[Vec<DVec2>], q: DVec2) -> i32 {
    let mut w = 0;
    for p in polys {
        for i in 0..p.len() {
            let (a, b) = (p[i], p[(i + 1) % p.len()]);
            let side = (b - a).perp_dot(q - a);
            if a.y <= q.y {
                if b.y > q.y && side > 0.0 {
                    w += 1;
                }
            } else if b.y <= q.y && side < 0.0 {
                w -= 1;
            }
        }
    }
    w
}

/// Le plein des lettres en triangles (sens direct) : triangulation contrainte par les contours,
/// dont on garde les triangles à l'intérieur.
pub fn fill(polys: &[Vec<DVec2>]) -> Result<(Vec<DVec2>, Vec<[usize; 3]>)> {
    triangulate(polys, None)
}

/// Le plein des lettres en triangles d'au plus `step` environ, pour que le dessus des lettres suive
/// une surface courbe : la triangulation est raffinée (bords recoupés, points ajoutés à l'intérieur).
pub fn fill_fine(polys: &[Vec<DVec2>], step: f64) -> Result<(Vec<DVec2>, Vec<[usize; 3]>)> {
    triangulate(polys, Some(step.max(1e-9)))
}

fn triangulate(polys: &[Vec<DVec2>], refine: Option<f64>) -> Result<(Vec<DVec2>, Vec<[usize; 3]>)> {
    let mut cdt = ConstrainedDelaunayTriangulation::<Point2<f64>>::new();
    for p in polys {
        let handles: Vec<_> = p.iter().map(|q| cdt.insert(Point2::new(q.x, q.y))).collect::<Result<_, _>>().context("Contour de lettre illisible")?;
        for i in 0..handles.len() {
            let (a, b) = (handles[i], handles[(i + 1) % handles.len()]);
            if a != b {
                cdt.add_constraint_and_split(a, b, |p| p);
            }
        }
    }
    if let Some(step) = refine {
        let area = step * step * 0.43;
        let (lo, hi) = bounds(polys);
        let budget = ((hi - lo).x * (hi - lo).y / area * 4.0) as usize + 10 * cdt.num_vertices();
        cdt.refine(
            RefinementParameters::new()
                .with_max_allowed_area(area)
                .with_min_required_area(area * 0.01)
                .with_angle_limit(AngleLimit::from_deg(20.0))
                .with_max_additional_vertices(budget.min(2_000_000)),
        );
    }
    let points: Vec<DVec2> = cdt.vertices().map(|v| DVec2::new(v.position().x, v.position().y)).collect();
    let mut tris = Vec::new();
    for f in cdt.inner_faces() {
        let v = f.vertices().map(|v| v.fix().index());
        let c = (points[v[0]] + points[v[1]] + points[v[2]]) / 3.0;
        if winding(polys, c) != 0 {
            let area = (points[v[1]] - points[v[0]]).perp_dot(points[v[2]] - points[v[0]]);
            if area.abs() > 1e-18 {
                tris.push(if area > 0.0 { v } else { [v[0], v[2], v[1]] });
            }
        }
    }
    ensure!(!tris.is_empty(), "Les lettres n'ont pas de surface");
    Ok((points, tris))
}

/// Les lettres extrudées de `z0` à `z1` (repère local, z vers l'extérieur), faces vers l'extérieur.
pub fn prism(points: &[DVec2], tris: &[[usize; 3]], z0: f64, z1: f64) -> (Vec<DVec3>, Vec<[u32; 3]>) {
    let mut used = vec![u32::MAX; points.len()];
    let mut pos: Vec<DVec3> = Vec::new();
    for t in tris {
        for &v in t {
            if used[v] == u32::MAX {
                used[v] = (pos.len() / 2) as u32;
                pos.push(points[v].extend(z0));
                pos.push(points[v].extend(z1));
            }
        }
    }
    let lo = |v: usize| used[v] * 2;
    let hi = |v: usize| used[v] * 2 + 1;
    let mut out = Vec::with_capacity(tris.len() * 4);
    let mut edges = std::collections::HashSet::new();
    for t in tris {
        out.push([hi(t[0]), hi(t[1]), hi(t[2])]);
        out.push([lo(t[0]), lo(t[2]), lo(t[1])]);
        for i in 0..3 {
            edges.insert((t[i], t[(i + 1) % 3]));
        }
    }
    for &(a, b) in &edges {
        if !edges.contains(&(b, a)) {
            // Bord du plein : le plein est à gauche de a→b, la paroi regarde à droite.
            out.push([lo(a), lo(b), hi(b)]);
            out.push([lo(a), hi(b), hi(a)]);
        }
    }
    (pos, out)
}

/// Où et comment poser le texte, en unités du modèle.
#[derive(Clone, Copy, Debug)]
pub struct Placement {
    /// Point de la surface au centre du texte, et sa normale extérieure.
    pub origin: DVec3,
    pub normal: DVec3,
    /// Direction approximative du haut des lettres (celle de l'écran au moment du clic).
    pub up: DVec3,
    pub angle_deg: f64,
}

impl Placement {
    /// Droite, haut et normale du texte.
    pub fn frame(&self) -> Option<(DVec3, DVec3, DVec3)> {
        let n = self.normal.try_normalize()?;
        let up = (self.up - n * self.up.dot(n)).try_normalize().unwrap_or_else(|| n.any_orthonormal_vector());
        let (s, c) = self.angle_deg.to_radians().sin_cos();
        let up = up * c + n.cross(up) * s;
        Some((up.cross(n), up, n))
    }
}

/// La surface sous le texte, dépliée : pour un point (x, y) du plan des lettres, le point atteint
/// en marchant sur le modèle de x le long de la ligne du texte, puis de y vers le haut des lettres.
/// Un quadrillage de pas `step`, centré sur le point cliqué ; les longueurs sont gardées, donc un
/// texte enroulé autour d'un cylindre n'est pas étiré. La ligne reste dans le plan perpendiculaire
/// au haut des lettres (à niveau autour d'un socle bombé), chaque colonne dans le plan de sa normale.
pub struct Surface {
    step: f64,
    kx: usize,
    ky: usize,
    points: Vec<DVec3>,
    normals: Vec<DVec3>,
    /// La marche n'a plus trouvé la surface (bord du modèle, arête vive) et a continué tout droit.
    missed: Vec<bool>,
}

impl Surface {
    /// `cast(origine, direction, portée)` : distance du premier point touché et normale de sa face.
    pub fn unroll(at: &Placement, lo: DVec2, hi: DVec2, step: f64, cast: impl Fn(DVec3, DVec3, f64) -> Option<(f64, DVec3)>) -> Option<Surface> {
        let (r, u, n) = at.frame()?;
        // Plan de la ligne : perpendiculaire au vrai haut (écran ou axe vertical), tourné comme le
        // texte ; il contient la normale, pas seulement le haut ramené sur la surface.
        let (sin, cos) = at.angle_deg.to_radians().sin_cos();
        let raw = at.up;
        let turned = raw * cos + n.cross(raw) * sin + n * (n.dot(raw) * (1.0 - cos));
        let level = (turned - r * turned.dot(r)).try_normalize().unwrap_or(u);
        let reach = lo.abs().max(hi.abs());
        // Au plus 200 pas de chaque côté
        let step = step.max(reach.max_element() / 200.0).max(1e-9);
        let kx = (reach.x / step).ceil() as usize + 1;
        let ky = (reach.y / step).ceil() as usize + 1;
        let w = 2 * kx + 1;
        let mut points = vec![at.origin; w * (2 * ky + 1)];
        let mut normals = vec![n; points.len()];
        let mut missed = vec![false; points.len()];
        let id = |i: i64, j: i64| (j + ky as i64) as usize * w + (i + kx as i64) as usize;
        // Sens des faces : le maillage peut être retourné.
        let probe = step * 4.0;
        let orient = cast(at.origin + n * probe, -n, probe * 2.0).map_or(1.0, |(_, f)| if f.dot(n) < 0.0 { -1.0 } else { 1.0 });
        // Un pas sur la surface, sans quitter le plan de normale `plane` : la ligne du texte reste
        // à niveau sur un socle bombé au lieu de dériver, et chaque colonne suit le profil.
        let walk = |p: DVec3, nn: DVec3, previous: DVec3, plane: DVec3| -> (DVec3, DVec3, DVec3, bool) {
            let np = (nn - plane * nn.dot(plane)).try_normalize().unwrap_or(nn);
            let mut d = plane.cross(np).try_normalize().unwrap_or(previous);
            if d.dot(previous) < 0.0 {
                d = -d;
            }
            let q = p + d * step;
            let lift = step * 3.0;
            if let Some((t, f)) = cast(q + np * lift, -np, lift * 2.0)
                && let Some(f) = (f * orient).try_normalize()
                && f.dot(np) > 0.3
            {
                return (q + np * (lift - t), f, d, true);
            }
            (q, nn, d, false)
        };
        // La ligne du texte, puis chaque colonne depuis elle.
        let mut tangent = vec![r; w];
        for sign in [1.0, -1.0] {
            let (mut p, mut nn, mut d) = (at.origin, n, r * sign);
            for i in 1..=kx as i64 {
                let ok;
                (p, nn, d, ok) = walk(p, nn, d, level);
                let i = if sign > 0.0 { i } else { -i };
                let k = id(i, 0);
                (points[k], normals[k], missed[k]) = (p, nn, !ok);
                tangent[(i + kx as i64) as usize] = d * sign;
            }
        }
        for i in -(kx as i64)..=kx as i64 {
            let base = id(i, 0);
            let along = tangent[(i + kx as i64) as usize];
            let up = normals[base].cross(along).try_normalize().unwrap_or(u);
            for sign in [1.0, -1.0] {
                let (mut p, mut nn, mut d) = (points[base], normals[base], up * sign);
                for j in 1..=ky as i64 {
                    let ok;
                    (p, nn, d, ok) = walk(p, nn, d, along);
                    let k = id(i, if sign > 0.0 { j } else { -j });
                    (points[k], normals[k], missed[k]) = (p, nn, !ok || missed[base]);
                }
            }
        }
        // Normales adoucies : les facettes d'un maillage grossier ne font pas onduler les lettres.
        let h = 2 * ky + 1;
        for _ in 0..2 {
            let prev = normals.clone();
            for j in 0..h {
                for i in 0..w {
                    let mut sum = DVec3::ZERO;
                    for (dj, di) in [(-1i64, 0i64), (1, 0), (0, -1), (0, 1), (0, 0)] {
                        let (a, b) = (j as i64 + dj, i as i64 + di);
                        if (0..h as i64).contains(&a) && (0..w as i64).contains(&b) {
                            sum += prev[a as usize * w + b as usize];
                        }
                    }
                    normals[j * w + i] = sum.try_normalize().unwrap_or(prev[j * w + i]);
                }
            }
        }
        Some(Surface { step, kx, ky, points, normals, missed })
    }

    fn cell(&self, q: DVec2) -> (usize, usize, f64, f64) {
        let (w, h) = (2 * self.kx + 1, 2 * self.ky + 1);
        let gx = (q.x / self.step + self.kx as f64).clamp(0.0, (w - 1) as f64);
        let gy = (q.y / self.step + self.ky as f64).clamp(0.0, (h - 1) as f64);
        let (i, j) = ((gx.floor() as usize).min(w - 2), (gy.floor() as usize).min(h - 2));
        (i, j, gx - i as f64, gy - j as f64)
    }

    /// Le point du plan des lettres posé sur la surface, puis décalé de `z` le long de la normale.
    pub fn place(&self, q: DVec2, z: f64) -> DVec3 {
        let (i, j, fx, fy) = self.cell(q);
        let w = 2 * self.kx + 1;
        let mix = |v: &[DVec3]| {
            let (a, b, c, d) = (v[j * w + i], v[j * w + i + 1], v[(j + 1) * w + i], v[(j + 1) * w + i + 1]);
            a * ((1.0 - fx) * (1.0 - fy)) + b * (fx * (1.0 - fy)) + c * ((1.0 - fx) * fy) + d * (fx * fy)
        };
        let n = mix(&self.normals).try_normalize().unwrap_or(DVec3::Z);
        mix(&self.points) + n * z
    }

    /// La surface n'a pas été trouvée près de ce point.
    pub fn missed(&self, q: DVec2) -> bool {
        let (i, j, fx, fy) = self.cell(q);
        let w = 2 * self.kx + 1;
        self.missed[(j + usize::from(fy > 0.5)) * w + i + usize::from(fx > 0.5)]
    }

    pub fn step(&self) -> f64 {
        self.step
    }
}

pub struct Built {
    pub mesh: Mesh,
    /// Les lettres dépassent du bord du modèle.
    pub overhang: bool,
    /// Écart de hauteur de la surface sous le texte, en unités du modèle.
    pub relief: f64,
    /// Les lettres devaient épouser la surface, mais elle est trop accidentée (un pli, une arête
    /// vive) : elles s'y seraient repliées sur elles-mêmes, elles sont posées à plat.
    pub flattened: bool,
}

/// Les lettres seules, posées sur la surface : la base s'enfonce sous la surface la plus basse
/// sous le texte (relief), ou le haut dépasse la surface la plus haute (gravure : c'est le gabarit
/// à retirer).
pub fn solid(model: &Mesh, tree: &Bvh, polys_model: &[Vec<DVec2>], style: Style, at: &Placement, follow: bool) -> Result<Built> {
    if follow {
        let built = solid_on_surface(model, tree, polys_model, style, at)?;
        if crate::repair::check(&built.mesh).intersections == 0 {
            return Ok(built);
        }
        return Ok(Built { flattened: true, ..solid(model, tree, polys_model, style, at, false)? });
    }
    let (r, u, n) = at.frame().context("Normale de surface inconnue")?;
    let (points, tris) = fill(polys_model)?;
    let (lo, hi) = bounds(polys_model);
    let span = (hi - lo).length().max(1e-9);
    // Hauteur de la surface au-dessus du plan du texte, sous ses contours et sur une grille.
    let mut samples: Vec<DVec2> = polys_model.iter().flatten().copied().collect();
    let step = samples.len().div_ceil(1500).max(1);
    samples = samples.into_iter().step_by(step).collect();
    for i in 0..=12 {
        for j in 0..=12 {
            let q = lo + (hi - lo) * DVec2::new(i as f64 / 12.0, j as f64 / 12.0);
            if winding(polys_model, q) != 0 {
                samples.push(q);
            }
        }
    }
    let (mut low, mut high, mut missed) = (0.0f64, 0.0f64, 0usize);
    for q in &samples {
        let start = at.origin + r * q.x + u * q.y + n * span;
        match first_hit(model, tree, start, -n, span * 3.0) {
            Some(t) => {
                let h = span - t;
                low = low.min(h);
                high = high.max(h);
            }
            None => missed += 1,
        }
    }
    let margin = span * 0.01;
    let (z0, z1) = match style {
        Style::Raised(height) => (low - margin.max(height * 0.25), height),
        Style::Engraved(depth) => (-depth, high + margin.max(depth * 0.25)),
    };
    let (local, faces) = prism(&points, &tris, z0, z1);
    let mut mesh = Mesh {
        positions: local.iter().map(|p| (at.origin + r * p.x + u * p.y + n * p.z).as_vec3().to_array()).collect(),
        indices: faces.iter().flatten().copied().collect(),
        ..Default::default()
    };
    mesh.recompute_normals();
    Ok(Built { mesh, overhang: missed * 20 > samples.len(), relief: high - low, flattened: false })
}

/// Points où mesurer l'écart entre les lettres et la surface : quelques points des contours, et
/// une grille à l'intérieur des lettres.
fn samples(polys: &[Vec<DVec2>]) -> Vec<DVec2> {
    let (lo, hi) = bounds(polys);
    let mut samples: Vec<DVec2> = polys.iter().flatten().copied().collect();
    let step = samples.len().div_ceil(1500).max(1);
    samples = samples.into_iter().step_by(step).collect();
    for i in 0..=24 {
        for j in 0..=24 {
            let q = lo + (hi - lo) * DVec2::new(i as f64 / 24.0, j as f64 / 24.0);
            if winding(polys, q) != 0 {
                samples.push(q);
            }
        }
    }
    samples
}

/// Pas du quadrillage de la surface dépliée pour ces lettres.
pub fn unroll_step(lo: DVec2, hi: DVec2, fine: bool) -> f64 {
    (hi - lo).length().max(1e-9) / if fine { 80.0 } else { 30.0 }
}

/// Les lettres épousent la surface : chaque point est posé sur la surface dépliée et les lettres se
/// dressent le long de la normale locale ; la base s'enfonce sous les creux qui restent entre les
/// points du quadrillage (ou le haut dépasse des bosses, pour une gravure).
fn solid_on_surface(model: &Mesh, tree: &Bvh, polys_model: &[Vec<DVec2>], style: Style, at: &Placement) -> Result<Built> {
    let (lo, hi) = bounds(polys_model);
    let span = (hi - lo).length().max(1e-9);
    let cast = |o: DVec3, d: DVec3, reach: f64| first_hit_triangle(model, tree, o, d, reach).map(|(t, tri)| (t, face_normal(model, tri)));
    let surface = Surface::unroll(at, lo, hi, unroll_step(lo, hi, true), cast).context("Normale de surface inconnue")?;
    let (points, tris) = fill_fine(polys_model, surface.step())?;
    let thick = match style {
        Style::Raised(h) | Style::Engraved(h) => h,
    };
    let probe = (surface.step() * 4.0).max(thick * 2.0);
    let samples = samples(polys_model);
    let (mut low, mut high, mut missed) = (0.0f64, 0.0f64, 0usize);
    for q in &samples {
        if surface.missed(*q) {
            missed += 1;
            continue;
        }
        let base = surface.place(*q, 0.0);
        let n = (surface.place(*q, 1.0) - base).normalize_or_zero();
        match first_hit(model, tree, base + n * probe, -n, probe * 2.0) {
            Some(t) => {
                let h = probe - t;
                low = low.min(h);
                high = high.max(h);
            }
            None => missed += 1,
        }
    }
    let margin = span * 0.005;
    let (z0, z1) = match style {
        Style::Raised(height) => (low - margin.max(height * 0.25), height),
        Style::Engraved(depth) => (-depth, high + margin.max(depth * 0.25)),
    };
    let (local, faces) = prism(&points, &tris, z0, z1);
    let mut mesh = Mesh {
        positions: local.iter().map(|p| surface.place(p.truncate(), p.z).as_vec3().to_array()).collect(),
        indices: faces.iter().flatten().copied().collect(),
        ..Default::default()
    };
    mesh.recompute_normals();
    Ok(Built { mesh, overhang: missed * 20 > samples.len(), relief: high - low, flattened: false })
}

fn face_normal(mesh: &Mesh, tri: usize) -> DVec3 {
    let t = &mesh.indices[tri * 3..tri * 3 + 3];
    let [a, b, c] = [t[0], t[1], t[2]].map(|v| Vec3::from(mesh.positions[v as usize]).as_dvec3());
    (b - a).cross(c - a)
}

/// Point de la surface vu depuis le côté `normal` : le premier touché par un rayon qui arrive de
/// loin par ce côté et passe par `near`.
pub fn land(model: &Mesh, tree: &Bvh, near: DVec3, normal: DVec3) -> Option<DVec3> {
    let n = normal.try_normalize()?;
    let s = model.stats();
    let reach = f64::from((s.max - s.min).length()).max(1e-9) * 4.0;
    let start = near + n * reach;
    first_hit(model, tree, start, -n, reach * 2.0).map(|t| start - n * t)
}

/// Distance jusqu'à la surface la plus proche le long du rayon.
fn first_hit(mesh: &Mesh, tree: &Bvh, o: DVec3, d: DVec3, reach: f64) -> Option<f64> {
    first_hit_triangle(mesh, tree, o, d, reach).map(|(t, _)| t)
}

/// Distance jusqu'à la surface la plus proche le long du rayon, et la face touchée.
fn first_hit_triangle(mesh: &Mesh, tree: &Bvh, o: DVec3, d: DVec3, reach: f64) -> Option<(f64, usize)> {
    let mut best: Option<(f64, usize)> = None;
    let mut stack = vec![0usize];
    while let Some(index) = stack.pop() {
        let node = &tree.nodes[index];
        if !crate::thickness::box_hit(o, d, node, best.map_or(reach, |b| b.0)) {
            continue;
        }
        if node.count > 0 {
            for &tri in &tree.tris[node.left_first as usize..(node.left_first + node.count) as usize] {
                let t = &mesh.indices[tri as usize * 3..tri as usize * 3 + 3];
                let p = [t[0], t[1], t[2]].map(|v| Vec3::from(mesh.positions[v as usize]).as_dvec3());
                if let Some(d) = crate::thickness::ray_triangle(o, d, p)
                    && d > 0.0
                    && d < best.map_or(reach, |b| b.0)
                {
                    best = Some((d, tri as usize));
                }
            }
        } else {
            stack.extend([node.left_first as usize, node.left_first as usize + 1]);
        }
    }
    best
}

/// Ajoute les lettres au modèle (union ou retrait) : la découpe locale coupe les surfaces sur leurs
/// lignes de rencontre et retire ce qui se retrouve à l'intérieur.
pub fn apply(model: &Mesh, letters: &Mesh, style: Style) -> Result<(Mesh, bool)> {
    match style {
        Style::Raised(_) => {
            let mut joined = crate::plate::combine(model, letters);
            joined.recompute_normals();
            match crate::repair::local::repair(&joined) {
                Ok(fixed) if fixed.report.intersections == 0 => Ok((fixed.mesh, true)),
                // Lettres simplement posées dans la matière : un trancheur les imprime quand même.
                _ => Ok((joined, false)),
            }
        }
        Style::Engraved(_) => {
            let fixed = crate::repair::local::subtract(model, letters).map_err(|e| anyhow::anyhow!("Le texte n'a pas pu être creusé dans ce modèle : {e}"))?;
            ensure!(fixed.report.intersections == 0 && fixed.report.open_edges == 0, "Le texte n'a pas pu être creusé proprement dans ce modèle : le réparer d'abord, ou essayer en relief");
            Ok((fixed.mesh, true))
        }
    }
}

/// Polices installées : nom affiché et fichier, triées par nom.
pub fn system_fonts() -> Vec<(String, PathBuf)> {
    let mut dirs: Vec<PathBuf> = Vec::new();
    if let Some(windir) = std::env::var_os("WINDIR") {
        dirs.push(Path::new(&windir).join("Fonts"));
    }
    if let Some(local) = std::env::var_os("LOCALAPPDATA") {
        dirs.push(Path::new(&local).join("Microsoft").join("Windows").join("Fonts"));
    }
    if let Some(home) = std::env::var_os("HOME") {
        dirs.push(Path::new(&home).join(".local/share/fonts"));
        dirs.push(Path::new(&home).join("Library/Fonts"));
    }
    for d in ["/usr/share/fonts", "/usr/local/share/fonts", "/Library/Fonts", "/System/Library/Fonts"] {
        dirs.push(PathBuf::from(d));
    }
    let mut files = Vec::new();
    let mut stack = dirs;
    while let Some(dir) = stack.pop() {
        let Ok(entries) = std::fs::read_dir(&dir) else { continue };
        for e in entries.flatten() {
            let path = e.path();
            if path.is_dir() {
                stack.push(path);
            } else if path.extension().and_then(|x| x.to_str()).is_some_and(|x| matches!(x.to_ascii_lowercase().as_str(), "ttf" | "otf"))
                && e.metadata().is_ok_and(|m| m.len() < 40_000_000)
            {
                files.push(path);
            }
        }
    }
    let mut fonts: Vec<(String, PathBuf)> = files
        .into_iter()
        .filter_map(|path| {
            let data = std::fs::read(&path).ok()?;
            let font = FontRef::from_index(&data, 0).ok()?;
            // Les polices de symboles n'ont pas de lettres latines.
            font.charmap().map('A')?;
            let name = font.localized_strings(StringId::FULL_NAME).english_or_first()?.to_string();
            Some((name, path))
        })
        .collect();
    fonts.sort_by(|a, b| a.0.to_lowercase().cmp(&b.0.to_lowercase()));
    fonts.dedup_by(|a, b| a.0 == b.0);
    fonts
}

/// La police proposée d'abord : une police grasse et lisible si le système en a une.
pub fn preferred(fonts: &[(String, PathBuf)]) -> Option<usize> {
    ["Arial Black", "Arial Bold", "Segoe UI Bold", "DejaVu Sans Bold", "Helvetica Bold", "Arial"]
        .iter()
        .find_map(|want| fonts.iter().position(|(name, _)| name.eq_ignore_ascii_case(want)))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn area(points: &[DVec2], tris: &[[usize; 3]]) -> f64 {
        tris.iter().map(|t| (points[t[1]] - points[t[0]]).perp_dot(points[t[2]] - points[t[0]]) / 2.0).sum()
    }

    #[test]
    fn letters_keep_their_holes() {
        // « O » : un anneau, le trou n'est pas rempli
        let polys = outline(BUILTIN, "O", 10.0, 1.0).unwrap();
        assert_eq!(polys.len(), 2);
        let (points, tris) = fill(&polys).unwrap();
        let (lo, hi) = bounds(&polys);
        assert!(((hi - lo).y - 10.0).abs() < 1.5, "{:?}", hi - lo);
        let filled = area(&points, &tris);
        assert!(filled > 0.0 && filled < (hi - lo).x * (hi - lo).y * 0.6, "{filled}");
        // Le centre de la lettre est vide
        assert_eq!(winding(&polys, (lo + hi) / 2.0), 0);
    }

    #[test]
    fn the_extruded_word_is_a_closed_solid_of_the_right_volume() {
        let polys = outline(BUILTIN, "Ab 8", 8.0, 1.0).unwrap();
        let (points, tris) = fill(&polys).unwrap();
        let (pos, faces) = prism(&points, &tris, -1.0, 2.0);
        let mesh = Mesh {
            positions: pos.iter().map(|p| p.as_vec3().to_array()).collect(),
            indices: faces.iter().flatten().copied().collect(),
            ..Default::default()
        };
        let volume = mesh.stats().volume;
        assert!((volume - area(&points, &tris) * 3.0).abs() < 1e-3 * volume, "{volume}");
        let report = crate::repair::check(&mesh);
        assert_eq!((report.holes, report.nonmanifold), (0, 0));
    }

    #[test]
    fn several_lines_are_stacked_and_centered() {
        let one = outline(BUILTIN, "AB", 5.0, 1.0).unwrap();
        let two = outline(BUILTIN, "AB\nAB", 5.0, 1.0).unwrap();
        let (lo1, hi1) = bounds(&one);
        let (lo2, hi2) = bounds(&two);
        assert!(((hi1 - lo1).x - (hi2 - lo2).x).abs() < 1e-6);
        assert!((hi2 - lo2).y > (hi1 - lo1).y * 2.0);
        assert!(lo2.x.abs() - hi2.x.abs() < 1e-6);
    }

    fn block(min: [f32; 3], size: [f32; 3]) -> Mesh {
        let [x, y, z] = size;
        let c = |a: [f32; 3]| [min[0] + a[0], min[1] + a[1], min[2] + a[2]];
        let positions = vec![c([0.0, 0.0, 0.0]), c([x, 0.0, 0.0]), c([x, y, 0.0]), c([0.0, y, 0.0]), c([0.0, 0.0, z]), c([x, 0.0, z]), c([x, y, z]), c([0.0, y, z])];
        let indices = vec![0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7];
        let mut m = Mesh { positions, indices, ..Default::default() };
        m.recompute_normals();
        m
    }

    fn on_top(model: &Mesh, style: Style) -> (Mesh, f64) {
        let tree = Bvh::build(&model.positions, &model.indices);
        let polys = outline(BUILTIN, "HI", 10.0, 1.0).unwrap();
        let (points, tris) = fill(&polys).unwrap();
        let at = Placement { origin: DVec3::new(30.0, 20.0, 10.0), normal: DVec3::Z, up: DVec3::Y, angle_deg: 0.0 };
        let letters = solid(model, &tree, &polys, style, &at, false).unwrap();
        assert!(!letters.overhang);
        let (mesh, merged) = apply(model, &letters.mesh, style).unwrap();
        assert!(merged);
        (mesh, area(&points, &tris))
    }

    #[test]
    fn raised_text_is_merged_into_one_clean_solid() {
        let model = block([0.0; 3], [60.0, 40.0, 10.0]);
        let (mesh, area) = on_top(&model, Style::Raised(1.5));
        let report = crate::repair::check(&mesh);
        assert_eq!((report.holes, report.nonmanifold, report.intersections), (0, 0, 0));
        let added = mesh.stats().volume - model.stats().volume;
        assert!((added - area * 1.5).abs() < area * 0.02, "{added} vs {}", area * 1.5);
        assert!((mesh.stats().max.z - 11.5).abs() < 1e-4);
    }

    #[test]
    fn engraved_text_is_carved_out_of_the_model() {
        let model = block([0.0; 3], [60.0, 40.0, 10.0]);
        let (mesh, area) = on_top(&model, Style::Engraved(1.0));
        let report = crate::repair::check(&mesh);
        assert_eq!((report.holes, report.nonmanifold, report.intersections), (0, 0, 0));
        let removed = model.stats().volume - mesh.stats().volume;
        assert!((removed - area).abs() < area * 0.02, "{removed} vs {area}");
        assert!((mesh.stats().max.z - 10.0).abs() < 1e-4);
    }

    #[test]
    fn engraving_leaves_alone_faces_that_touch_away_from_the_text() {
        // Un second bloc posé à plat contre le dessous : ses faces frôlent celles du premier, loin
        // des lettres. La gravure ne doit pas les recouper.
        let model = crate::plate::combine(&block([0.0; 3], [60.0, 40.0, 10.0]), &block([20.0, 10.0, -10.0], [20.0, 20.0, 10.0]));
        let before = crate::repair::check(&model);
        let (mesh, area) = on_top(&model, Style::Engraved(1.0));
        let report = crate::repair::check(&mesh);
        assert_eq!((report.holes, report.nonmanifold, report.intersections, report.shells), (before.holes, before.nonmanifold, before.intersections, before.shells));
        let removed = model.stats().volume - mesh.stats().volume;
        assert!((removed - area).abs() < area * 0.02, "{removed} vs {area}");
    }

    /// Bloc de 60 × 40 mm dont le dessus, sous le texte, est hérissé de dents de 2 mm de pas et de
    /// 2 mm de haut.
    fn toothed_block() -> Mesh {
        let mut top = vec![DVec2::new(0.0, 10.0), DVec2::new(15.0, 10.0)];
        let mut x = 15.0;
        while x < 45.0 {
            top.push(DVec2::new(x + 1.0, 12.0));
            x += 2.0;
            top.push(DVec2::new(x, 10.0));
        }
        top.push(DVec2::new(60.0, 10.0));
        let mut profile = vec![DVec2::new(0.0, 0.0), DVec2::new(60.0, 0.0)];
        profile.extend(top.iter().rev());
        let (points, tris) = fill(&[profile]).unwrap();
        let (pos, faces) = prism(&points, &tris, 0.0, 40.0);
        // Le profil est dans le plan XZ, poussé le long de Y : l'échange des axes retourne les faces.
        let mut m = Mesh {
            positions: pos.iter().map(|p| [p.x as f32, p.z as f32, p.y as f32]).collect(),
            indices: faces.iter().flat_map(|f| [f[0], f[2], f[1]]).collect(),
            ..Default::default()
        };
        m.recompute_normals();
        m
    }

    #[test]
    fn letters_that_would_fold_over_sharp_teeth_are_laid_flat() {
        let model = toothed_block();
        assert!(crate::repair::check(&model).printable() && model.stats().volume > 0.0);
        let tree = Bvh::build(&model.positions, &model.indices);
        let polys = outline(BUILTIN, "HI", 10.0, 1.0).unwrap();
        let origin = land(&model, &tree, DVec3::new(30.0, 20.0, 30.0), DVec3::Z).unwrap();
        let at = Placement { origin, normal: DVec3::Z, up: DVec3::Y, angle_deg: 0.0 };
        // 1,5 mm sous des flancs de dents plus rapprochés que ça, le fond des lettres se croise.
        assert!(crate::repair::check(&solid_on_surface(&model, &tree, &polys, Style::Engraved(1.5), &at).unwrap().mesh).intersections > 0);
        let letters = solid(&model, &tree, &polys, Style::Engraved(1.5), &at, true).unwrap();
        assert!(letters.flattened);
        assert_eq!(crate::repair::check(&letters.mesh).intersections, 0);
        let (mesh, merged) = apply(&model, &letters.mesh, Style::Engraved(1.5)).unwrap();
        assert!(merged && crate::repair::check(&mesh).printable());
    }

    #[test]
    fn letters_on_a_flat_top_are_the_same_whether_they_follow_or_not() {
        let model = block([0.0; 3], [60.0, 40.0, 10.0]);
        let tree = Bvh::build(&model.positions, &model.indices);
        let polys = outline(BUILTIN, "HI", 10.0, 1.0).unwrap();
        let at = Placement { origin: DVec3::new(30.0, 20.0, 10.0), normal: DVec3::Z, up: DVec3::Y, angle_deg: 0.0 };
        let flat = solid(&model, &tree, &polys, Style::Raised(1.5), &at, false).unwrap();
        let follow = solid(&model, &tree, &polys, Style::Raised(1.5), &at, true).unwrap();
        assert!(!follow.overhang);
        let (a, b) = (flat.mesh.stats(), follow.mesh.stats());
        assert!(a.min.distance(b.min) < 1e-3 && a.max.distance(b.max) < 1e-3, "{:?} {:?} / {:?} {:?}", a.min, a.max, b.min, b.max);
        assert!((a.volume - b.volume).abs() < a.volume * 1e-3);
        let (mesh, merged) = apply(&model, &follow.mesh, Style::Raised(1.5)).unwrap();
        assert!(merged && crate::repair::check(&mesh).printable());
    }

    /// Cylindre couché le long de Y, de rayon `r`, centré sur l'origine.
    fn cylinder(r: f32, length: f32, sides: u32) -> Mesh {
        let mut positions = Vec::new();
        for k in 0..sides {
            let a = k as f32 / sides as f32 * std::f32::consts::TAU;
            positions.push([r * a.cos(), -length / 2.0, r * a.sin()]);
            positions.push([r * a.cos(), length / 2.0, r * a.sin()]);
        }
        positions.push([0.0, -length / 2.0, 0.0]);
        positions.push([0.0, length / 2.0, 0.0]);
        let (c0, c1) = (2 * sides, 2 * sides + 1);
        let mut indices = Vec::new();
        for k in 0..sides {
            let (a0, a1, b0, b1) = (2 * k, 2 * k + 1, 2 * ((k + 1) % sides), 2 * ((k + 1) % sides) + 1);
            indices.extend([a0, b1, b0, a0, a1, b1, c0, a0, b0, c1, b1, a1]);
        }
        let mut m = Mesh { positions, indices, ..Default::default() };
        m.recompute_normals();
        assert!(m.stats().volume > 0.0);
        m
    }

    #[test]
    fn text_wraps_around_a_cylinder_at_the_same_height_everywhere() {
        let (radius, height) = (12.0, 1.2);
        let model = cylinder(radius as f32, 60.0, 256);
        let tree = Bvh::build(&model.positions, &model.indices);
        // Le texte fait le tour sur 30 mm, soit environ 140° : un plan ne pourrait pas le porter.
        let polys = outline(BUILTIN, "ABCDE", 8.0, 1.0).unwrap();
        let (lo, hi) = bounds(&polys);
        let width = hi.x - lo.x;
        assert!(width > 25.0, "{width}");
        let at = Placement { origin: DVec3::new(0.0, 0.0, radius), normal: DVec3::Z, up: DVec3::Y, angle_deg: 0.0 };
        let letters = solid(&model, &tree, &polys, Style::Raised(height), &at, true).unwrap();
        assert!(!letters.overhang);
        let alone = crate::repair::check(&letters.mesh);
        assert_eq!((alone.holes, alone.nonmanifold, alone.intersections), (0, 0, 0));
        // Le dessus des lettres (un sommet sur deux) est partout à la même distance de l'axe.
        let mut widest = 0.0f64;
        for (i, p) in letters.mesh.positions.iter().enumerate().filter(|(i, _)| i % 2 == 1) {
            let d = (f64::from(p[0]).powi(2) + f64::from(p[2]).powi(2)).sqrt();
            assert!((d - (radius + height)).abs() < 0.03, "sommet {i} : {d}");
            widest = widest.max(f64::from(p[0]).atan2(f64::from(p[2])).abs());
        }
        // Les longueurs sont gardées : l'angle couvert est celui de la demi-largeur sur le rayon.
        let expected = (width / 2.0 / radius).max(hi.x.max(-lo.x) / radius);
        assert!((widest - expected).abs() < 0.05, "{widest} vs {expected}");
        let (mesh, merged) = apply(&model, &letters.mesh, Style::Raised(height)).unwrap();
        assert!(merged);
        let report = crate::repair::check(&mesh);
        assert_eq!((report.holes, report.nonmanifold, report.intersections), (0, 0, 0));
    }

    #[test]
    fn the_line_of_text_stays_level_around_a_bulging_shape() {
        // Sur une boule, au-dessus de l'équateur : une marche « tout droit » descendrait vers
        // l'équateur ; la ligne du texte doit rester à la même hauteur.
        let radius = 20.0;
        let cast = |o: DVec3, d: DVec3, reach: f64| {
            let b = o.dot(d);
            let disc = b * b - (o.length_squared() - radius * radius);
            if disc < 0.0 {
                return None;
            }
            let t = [-b - disc.sqrt(), -b + disc.sqrt()].into_iter().find(|t| *t > 0.0 && *t < reach)?;
            Some((t, o + d * t))
        };
        let lat = 30f64.to_radians();
        let n = DVec3::new(0.0, -lat.cos(), lat.sin());
        let at = Placement { origin: n * radius, normal: n, up: DVec3::Z, angle_deg: 0.0 };
        let surface = Surface::unroll(&at, DVec2::new(-15.0, -3.0), DVec2::new(15.0, 3.0), 0.3, cast).unwrap();
        let ring = radius * lat.cos();
        for x in [-15.0, -7.0, 4.0, 15.0] {
            let p = surface.place(DVec2::new(x, 0.0), 0.0);
            assert!((p.z - at.origin.z).abs() < 0.01, "x = {x} : z = {} au lieu de {}", p.z, at.origin.z);
            // Les longueurs sont gardées le long du cercle
            let angle = p.x.atan2(-p.y);
            assert!((angle * ring - x).abs() < 0.05, "x = {x} : {}", angle * ring);
            assert!((p.length() - radius).abs() < 0.01);
        }
        for y in [-3.0, 2.0] {
            let p = surface.place(DVec2::new(0.0, y), 0.0);
            assert!(p.x.abs() < 1e-6, "la colonne reste dans son plan : {p}");
            let angle = p.z.atan2(-p.y) - lat;
            assert!((angle * radius - y).abs() < 0.05, "y = {y} : {}", angle * radius);
        }
    }

    #[test]
    fn text_is_engraved_around_a_cylinder() {
        let radius = 12.0;
        let model = cylinder(radius as f32, 60.0, 256);
        let tree = Bvh::build(&model.positions, &model.indices);
        let polys = outline(BUILTIN, "ABCDE", 8.0, 1.0).unwrap();
        let at = Placement { origin: DVec3::new(0.0, 0.0, radius), normal: DVec3::Z, up: DVec3::Y, angle_deg: 0.0 };
        let letters = solid(&model, &tree, &polys, Style::Engraved(0.8), &at, true).unwrap();
        // Le fond des lettres (un sommet sur deux) est partout à 0,8 mm sous la surface.
        for p in letters.mesh.positions.iter().step_by(2) {
            let d = (f64::from(p[0]).powi(2) + f64::from(p[2]).powi(2)).sqrt();
            assert!((d - (radius - 0.8)).abs() < 0.03, "{d}");
        }
        let (mesh, merged) = apply(&model, &letters.mesh, Style::Engraved(0.8)).unwrap();
        assert!(merged && crate::repair::check(&mesh).printable());
        assert!(mesh.stats().volume < model.stats().volume);
    }

    #[test]
    fn the_frame_follows_the_screen_up_and_the_angle() {
        let at = Placement { origin: DVec3::ZERO, normal: DVec3::Z, up: DVec3::new(0.0, 1.0, 0.3), angle_deg: 0.0 };
        let (r, u, n) = at.frame().unwrap();
        assert!(r.distance(DVec3::X) < 1e-9 && u.distance(DVec3::Y) < 1e-9 && n == DVec3::Z);
        let (r, _, _) = Placement { angle_deg: 90.0, ..at }.frame().unwrap();
        assert!(r.distance(DVec3::Y) < 1e-9, "{r}");
    }
}
