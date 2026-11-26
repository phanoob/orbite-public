//! Évidage pour l'impression résine : une paroi d'épaisseur choisie sous la surface, qui reste
//! telle quelle, et des trous de drainage qui relient le creux à l'extérieur.
//!
//! Le creux sort d'une grille de distance à la surface : est creux ce qui est à plus de l'épaisseur
//! de la paroi de toute face, là où une boule de la largeur minimale d'un creux passe encore. Une
//! partie trop fine (bras, doigt) reste donc pleine. Un trou est percé dans le maillage même : les
//! faces qu'il touche sur la paroi extérieure et sur celle du creux sont retirées, l'anneau autour
//! de chaque bord est retriangulé et un tube à facettes relie les deux bords.

use super::volume::{self, Plan};
use super::{Analysis, Report};
use crate::bvh::Bvh;
use crate::mesh::{DEFAULT_COLOR, Mesh, Part};
use anyhow::{Result, bail, ensure};
use glam::{DVec2, DVec3, Vec3};
use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation};
use std::collections::HashMap;
use std::f64::consts::{PI, TAU};

/// Largeur minimale d'un creux, en millimètres : plus étroit, la résine n'en sortirait pas.
const MIN_CAVITY_MM: f64 = 2.0;
/// Un creux plus petit que cette part du creux total reste plein : il demanderait son propre trou.
const MIN_CAVITY_SHARE: f64 = 0.02;
/// Volume minimal d'un creux gardé, en millimètres cubes.
const MIN_CAVITY_MM3: f64 = 30.0;
/// Résolution du champ, par pas de grille.
const FIELD_SCALE: f32 = 64.0;
/// Une face de la zone percée doit faire face à l'axe du trou au moins sous cet angle (cosinus).
const MIN_FACING: f64 = 0.2;
/// Longueur visée d'une facette du tube, en millimètres.
const SIDE_MM: f64 = 0.3;
/// Emplacements essayés pour chaque trou placé automatiquement.
const TRIES: usize = 40;
/// Un trou ne cherche le creux qu'à cette profondeur, en épaisseurs de paroi.
const REACH_WALLS: f64 = 3.0;

/// Finesse de la grille qui calcule le creux.
#[derive(Clone, Copy, PartialEq, Eq, Debug, serde::Serialize, serde::Deserialize)]
pub enum Quality {
    Fast,
    Normal,
    Fine,
}

impl Quality {
    pub const ALL: [Quality; 3] = [Quality::Fast, Quality::Normal, Quality::Fine];

    pub fn label(self) -> &'static str {
        match self {
            Quality::Fast => "Rapide",
            Quality::Normal => "Normale",
            Quality::Fine => "Fine",
        }
    }

    pub fn parse(s: &str) -> Option<Self> {
        match s.to_lowercase().as_str() {
            "rapide" | "fast" => Some(Quality::Fast),
            "normale" | "normal" => Some(Quality::Normal),
            "fine" => Some(Quality::Fine),
            _ => None,
        }
    }

    /// Points de grille dans l'épaisseur de la paroi.
    fn per_wall(self) -> f64 {
        match self {
            Quality::Fast => 2.5,
            Quality::Normal => 4.0,
            Quality::Fine => 6.0,
        }
    }
}

pub struct Params {
    /// Épaisseur de la paroi, en millimètres.
    pub wall_mm: f64,
    pub quality: Quality,
    /// Nombre de trous placés automatiquement (au moins un par creux).
    pub holes: usize,
    /// Diamètre des trous, en millimètres.
    pub hole_mm: f64,
    /// Haut de la pièce telle qu'elle sera imprimée : les trous vont aux points bas, près du plateau.
    pub up: Vec3,
    /// Points de la surface choisis à la main (unités du maillage) ; remplacent le placement automatique.
    pub manual: Vec<Vec3>,
}

impl Default for Params {
    fn default() -> Self {
        Self { wall_mm: 2.0, quality: Quality::Normal, holes: 2, hole_mm: 3.0, up: Vec3::Z, manual: Vec::new() }
    }
}

/// Un trou percé : son entrée sur la surface et son axe, vers l'intérieur.
#[derive(Clone, Copy, Debug)]
pub struct Hole {
    pub entry: Vec3,
    pub direction: Vec3,
}

pub struct Hollowed {
    pub mesh: Mesh,
    /// Volumes de matière en millimètres cubes.
    pub volume_before: f64,
    pub volume_after: f64,
    /// Creux gardés, et creux trop petits laissés pleins.
    pub cavities: usize,
    pub left_full: usize,
    /// Creux qu'aucun trou n'a pu atteindre, remplis pour que la résine n'y reste pas enfermée.
    pub undrained: usize,
    pub holes: Vec<Hole>,
    /// Trous demandés qui n'ont pu être percés nulle part.
    pub missed_holes: usize,
    pub step_mm: f64,
    /// Paroi mesurée : distance la plus courte entre le creux et la surface, en millimètres.
    pub wall_min_mm: f64,
    pub report: Report,
}

impl Hollowed {
    /// Part de la matière économisée.
    pub fn saving(&self) -> f64 {
        if self.volume_before > 0.0 { 1.0 - self.volume_after / self.volume_before } else { 0.0 }
    }

    pub fn summary(&self) -> String {
        let mut s = format!(
            "Résine : {} → {} ({:.0} % de moins) ; paroi d'au moins {:.2} mm ; {} creux",
            ml(self.volume_before),
            ml(self.volume_after),
            self.saving() * 100.0,
            self.wall_min_mm,
            self.cavities
        );
        if self.left_full > 0 {
            s += &format!(" ({} trop petit(s) laissé(s) plein(s))", self.left_full);
        }
        if self.undrained > 0 {
            s += &format!(" ; {} creux sans trou possible rempli(s)", self.undrained);
        }
        s += &match self.holes.len() {
            0 => " ; aucun trou : percez-en avant d'imprimer, sinon la résine reste enfermée".to_string(),
            1 => " ; 1 trou".to_string(),
            n => format!(" ; {n} trous"),
        };
        s
    }
}

/// Un volume en millimètres cubes, lisible.
pub fn ml(mm3: f64) -> String {
    if mm3 >= 1000.0 { format!("{:.1} ml", mm3 / 1000.0) } else { format!("{:.0} mm³", mm3) }
}

/// Évide la pièce et perce ses trous de drainage. Le maillage d'origine est gardé tel quel ;
/// le résultat n'est rendu qu'après un contrôle complet.
pub fn hollow(source: &Mesh, unit_mm: f32, p: &Params, analysis: Analysis<'_>) -> Result<Hollowed> {
    let unit = f64::from(unit_mm);
    ensure!(p.wall_mm.is_finite() && p.wall_mm > 0.0, "L'épaisseur de paroi doit être positive");
    ensure!(p.hole_mm.is_finite() && p.hole_mm > 0.0, "Le diamètre des trous doit être positif");
    analysis.detail("Contrôle du modèle");
    let before = super::check_with(source, analysis);
    analysis.ensure_active()?;
    ensure!(
        before.open_edges == 0 && before.nonmanifold == 0 && before.flipped == 0 && before.intersections == 0,
        "Le modèle doit être un solide fermé sans défaut pour être évidé : réparez-le d'abord"
    );
    let wall = p.wall_mm / unit;
    let plan = Plan::new(source, wall / p.quality.per_wall())?;
    let step = plan.step;
    ensure!(
        step <= wall / 1.5,
        "Pièce trop grande pour une paroi de {} mm : la grille serait trop grossière ({:.2} mm). Augmentez l'épaisseur",
        p.wall_mm,
        step * unit
    );

    analysis.detail("Intérieur de la pièce");
    let inside = volume::fill(source, &plan)?;
    analysis.ensure_active()?;
    analysis.detail("Distance à la surface");
    let mut distance = super::envelope::distance_to_surface(source, &plan);
    analysis.ensure_active()?;
    let wall_steps = (wall / step) as f32;
    let radius = ((MIN_CAVITY_MM / 2.0 / unit) / step).max(1.5) as f32;
    // La propagation ne donne la distance qu'à un pas près, toujours trop courte : dans l'épaisseur
    // de la paroi et du cœur, elle est remplacée par la distance exacte à la surface.
    let outer = Bvh::build(&source.positions, &source.indices);
    let band: Vec<usize> = (0..distance.len()).filter(|&i| inside[i] < 0 && distance[i] < wall_steps + radius + 3.0).collect();
    exact_distances(source, &outer, &plan, &band, &mut distance);
    analysis.ensure_active()?;
    // Le cœur : là où une boule de la largeur minimale tient sans entamer la paroi.
    let seeds: Vec<f32> = inside
        .iter()
        .zip(&distance)
        .map(|(&s, &d)| if s < 0 && d > wall_steps + radius { 0.0 } else { f32::INFINITY })
        .collect();
    let thin = || anyhow::anyhow!("La pièce est trop fine pour être évidée avec une paroi de {} mm", p.wall_mm);
    if !seeds.contains(&0.0) {
        return Err(thin());
    }
    analysis.detail("Forme du creux");
    let core = super::envelope::propagate(seeds, plan.dims);
    analysis.ensure_active()?;
    // Négatif dans le creux. Contre une paroi, c'est la distance exacte à la surface qui le borne,
    // lisse ; la boule ne décide que là où la pièce s'amincit (une maille de marge pour cela).
    let field: Vec<i8> = (0..inside.len())
        .map(|i| {
            if inside[i] >= 0 {
                return 127;
            }
            let g = (wall_steps - distance[i]).max(core[i] - radius - 1.0);
            let v = (g * FIELD_SCALE).round();
            if v >= 0.0 { v.clamp(1.0, 127.0) as i8 } else { v.clamp(-127.0, -1.0) as i8 }
        })
        .collect();
    drop((core, distance, inside));
    analysis.detail("Surface du creux");
    let mut raw = volume::surface(&plan, &field)?;
    drop(field);
    if raw.indices.is_empty() {
        return Err(thin());
    }
    raw.recompute_normals();
    let (raw, _) = super::repair_with_analysis(&raw, true, false, false, analysis);
    analysis.ensure_active()?;
    let (cavity, labels, groups, left_full) = keep_large_cavities(&raw, unit);
    drop(raw);
    if groups.is_empty() {
        return Err(thin());
    }

    analysis.detail("Trous de drainage");
    let drilling = Drilling {
        source,
        outer: &outer,
        cavity: &cavity,
        labels: &labels,
        groups: &groups,
        wall,
        radius: p.hole_mm / 2.0 / unit,
        unit,
        reach: wall * REACH_WALLS + step * 2.0,
    };
    // Un creux sans trou garderait sa résine : celui qu'aucun trou n'atteint est rempli, et les trous
    // sont repercés dans la pièce sans lui.
    let wanted = !p.manual.is_empty() || p.holes > 0;
    let mut active = vec![true; groups.len()];
    let (mesh, holes, missed) = loop {
        let hollowed = with_cavities(source, &cavity, &labels, &active);
        let (mesh, holes, missed, drained) = if !p.manual.is_empty() {
            drilling.manual(&hollowed, &p.manual, &active, analysis)?
        } else {
            drilling.automatic(&hollowed, p.holes, p.up, &active, analysis)?
        };
        let undrained: Vec<usize> = (0..groups.len()).filter(|&g| active[g] && !drained[g]).collect();
        if !wanted || undrained.is_empty() {
            break (mesh, holes, missed);
        }
        for g in undrained {
            active[g] = false;
        }
        ensure!(
            active.contains(&true),
            "Aucun trou de drainage n'a pu être percé : essayez un diamètre plus petit{}",
            if p.manual.is_empty() { "" } else { " ou un autre endroit" }
        );
    };
    let filled = active.iter().filter(|a| !**a).count();
    analysis.detail("Mesure de la paroi");
    let kept: Vec<[f32; 3]> =
        groups.iter().zip(&active).filter(|(_, a)| **a).flat_map(|(g, _)| g.iter().map(|q| q.as_vec3().to_array())).collect();
    let wall_min = thinnest(source, &outer, &kept) * unit;

    analysis.detail("Contrôle du résultat");
    let report = super::check_with(&mesh, analysis);
    analysis.ensure_active()?;
    ensure!(
        clean(&report),
        "Le résultat n'a pas passé le contrôle ({} croisements, {} arêtes ouvertes, {} faces retournées) : essayez une autre épaisseur, une autre finesse ou un autre diamètre",
        report.intersections,
        report.open_edges,
        report.flipped
    );
    let cube = unit.powi(3);
    Ok(Hollowed {
        volume_before: source.stats().volume * cube,
        volume_after: mesh.stats().volume * cube,
        mesh,
        cavities: groups.len() - filled,
        left_full,
        undrained: filled,
        holes,
        missed_holes: missed,
        step_mm: step * unit,
        wall_min_mm: wall_min,
        report,
    })
}

fn clean(r: &Report) -> bool {
    r.printable() && r.degenerate == 0 && r.duplicate_faces == 0
}

/// Les creux assez grands pour valoir un trou ; les autres restent pleins. Rend le maillage des
/// creux gardés, le creux de chacune de ses faces, les points de chacun et le nombre de creux écartés.
fn keep_large_cavities(raw: &Mesh, unit: f64) -> (Mesh, Vec<usize>, Vec<Vec<DVec3>>, usize) {
    let w = super::weld(raw);
    let mut parent: Vec<u32> = (0..w.pos.len() as u32).collect();
    fn root(parent: &mut [u32], mut i: u32) -> u32 {
        while parent[i as usize] != i {
            parent[i as usize] = parent[parent[i as usize] as usize];
            i = parent[i as usize];
        }
        i
    }
    for t in raw.indices.chunks_exact(3) {
        let a = root(&mut parent, w.id[t[0] as usize]);
        for &v in &t[1..] {
            let b = root(&mut parent, w.id[v as usize]);
            if a != b {
                parent[b as usize] = a;
            }
        }
    }
    let mut volume: HashMap<u32, f64> = HashMap::new();
    let labels: Vec<u32> = raw
        .indices
        .chunks_exact(3)
        .map(|t| {
            let label = root(&mut parent, w.id[t[0] as usize]);
            let [a, b, c] = [t[0], t[1], t[2]].map(|v| Vec3::from(raw.positions[v as usize]).as_dvec3());
            *volume.entry(label).or_default() += a.dot(b.cross(c)) / 6.0;
            label
        })
        .collect();
    let total: f64 = volume.values().map(|v| v.abs()).sum();
    let cube = unit.powi(3);
    let kept: HashMap<u32, usize> = {
        let mut kept: Vec<(u32, f64)> = volume
            .iter()
            .filter(|(_, v)| v.abs() >= total * MIN_CAVITY_SHARE && v.abs() * cube >= MIN_CAVITY_MM3)
            .map(|(&l, &v)| (l, v.abs()))
            .collect();
        kept.sort_by(|a, b| b.1.total_cmp(&a.1));
        kept.into_iter().enumerate().map(|(k, (l, _))| (l, k)).collect()
    };
    let left_full = volume.len() - kept.len();
    let mut out = Mesh::default();
    let mut groups = vec![Vec::new(); kept.len()];
    let mut faces = Vec::new();
    let mut map = vec![u32::MAX; raw.positions.len()];
    for (t, &label) in raw.indices.chunks_exact(3).zip(&labels) {
        let Some(&group) = kept.get(&label) else { continue };
        faces.push(group);
        for &v in t {
            if map[v as usize] == u32::MAX {
                map[v as usize] = out.positions.len() as u32;
                out.positions.push(raw.positions[v as usize]);
                groups[group].push(Vec3::from(raw.positions[v as usize]).as_dvec3());
            }
            out.indices.push(map[v as usize]);
        }
    }
    out.recompute_normals();
    (out, faces, groups, left_full)
}

/// Les faces des creux choisis, avec le creux de chacune.
fn cavity_subset(cavity: &Mesh, labels: &[usize], active: &[bool]) -> (Mesh, Vec<usize>) {
    let mut out = Mesh::default();
    let mut faces = Vec::new();
    let mut map = vec![u32::MAX; cavity.positions.len()];
    for (t, &g) in cavity.indices.chunks_exact(3).zip(labels) {
        if !active[g] {
            continue;
        }
        faces.push(g);
        for &v in t {
            if map[v as usize] == u32::MAX {
                map[v as usize] = out.positions.len() as u32;
                out.positions.push(cavity.positions[v as usize]);
            }
            out.indices.push(map[v as usize]);
        }
    }
    (out, faces)
}

/// La pièce avec les creux choisis, retournés : leurs faces regardent le vide.
fn with_cavities(source: &Mesh, cavity: &Mesh, labels: &[usize], active: &[bool]) -> Mesh {
    let (cavity, _) = cavity_subset(cavity, labels, active);
    let base = source.positions.len() as u32;
    let flipped: Vec<[u32; 3]> = cavity.indices.chunks_exact(3).map(|t| [t[0] + base, t[2] + base, t[1] + base]).collect();
    assemble(source, &vec![false; source.triangle_count()], &cavity.positions, DEFAULT_COLOR, &flipped)
}

/// Ce qu'il faut pour percer les trous de drainage d'une pièce évidée.
struct Drilling<'a> {
    source: &'a Mesh,
    outer: &'a Bvh,
    cavity: &'a Mesh,
    labels: &'a [usize],
    groups: &'a [Vec<DVec3>],
    wall: f64,
    radius: f64,
    unit: f64,
    reach: f64,
}

/// La pièce percée, ses trous, les trous manqués et, pour chaque creux, s'il a au moins un trou.
type Drilled = (Mesh, Vec<Hole>, usize, Vec<bool>);

impl Drilling<'_> {
    /// `count` trous aux points bas, répartis entre les creux, au moins un chacun.
    fn automatic(&self, hollowed: &Mesh, count: usize, up: Vec3, active: &[bool], analysis: Analysis<'_>) -> Result<Drilled> {
        let up = up.as_dvec3().normalize_or(DVec3::Z);
        let open: Vec<usize> = (0..self.groups.len()).filter(|&g| active[g]).collect();
        let wanted = if count == 0 || open.is_empty() { 0 } else { count.max(open.len()) };
        let mut counts = vec![0usize; self.groups.len()];
        for k in 0..wanted {
            counts[open[k % open.len()]] += 1;
        }
        let spacing = self.radius * 4.0 + self.wall;
        let mut mesh = hollowed.clone();
        let mut holes = Vec::new();
        let mut missed = 0;
        let mut drained = vec![false; self.groups.len()];
        for (g, group) in self.groups.iter().enumerate() {
            let mut placed: Vec<DVec3> = Vec::new();
            for _ in 0..counts[g] {
                match place_hole(&mesh, group, self.outer, self.source, up, &placed, spacing, self.radius, self.unit, self.reach) {
                    Some((next, hole, at)) => {
                        mesh = next;
                        holes.push(hole);
                        placed.push(at);
                        drained[g] = true;
                    }
                    None => missed += 1,
                }
                analysis.ensure_active()?;
            }
        }
        Ok((mesh, holes, missed, drained))
    }

    /// Un trou à chaque point choisi, vers le creux le plus proche.
    fn manual(&self, hollowed: &Mesh, points: &[Vec3], active: &[bool], analysis: Analysis<'_>) -> Result<Drilled> {
        let (inner, faces) = cavity_subset(self.cavity, self.labels, active);
        let tree = Bvh::build(&inner.positions, &inner.indices);
        let mut mesh = hollowed.clone();
        let mut holes = Vec::new();
        let mut missed = 0;
        let mut drained = vec![false; self.groups.len()];
        for &m in points {
            let (tri, q) = tree.closest_triangle(&inner.positions, &inner.indices, m);
            let direction = (q - m).normalize_or_zero();
            if direction == Vec3::ZERO {
                missed += 1;
                continue;
            }
            match drill(&mesh, m, direction, self.radius, self.unit, Some(self.reach)) {
                Ok(next) => {
                    mesh = next;
                    holes.push(Hole { entry: m, direction });
                    drained[faces[tri as usize]] = true;
                }
                Err(_) => missed += 1,
            }
            analysis.ensure_active()?;
        }
        Ok((mesh, holes, missed, drained))
    }
}

/// Distance exacte à la surface, en pas, des points `band` de la grille.
fn exact_distances(source: &Mesh, tree: &Bvh, plan: &Plan, band: &[usize], distance: &mut [f32]) {
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).min(32);
    let size = band.len().div_ceil(threads).max(1);
    let exact: Vec<f32> = std::thread::scope(|scope| {
        let handles: Vec<_> = band
            .chunks(size)
            .map(|chunk| {
                scope.spawn(move || {
                    chunk
                        .iter()
                        .map(|&i| {
                            let p = plan.position(i);
                            let q = tree.closest_point(&source.positions, &source.indices, p.as_vec3()).as_dvec3();
                            (q.distance(p) / plan.step) as f32
                        })
                        .collect::<Vec<f32>>()
                })
            })
            .collect();
        handles.into_iter().flat_map(|h| h.join().unwrap()).collect()
    });
    for (&i, d) in band.iter().zip(exact) {
        distance[i] = d;
    }
}

/// Distance la plus courte entre ces points et la surface.
fn thinnest(source: &Mesh, tree: &Bvh, points: &[[f32; 3]]) -> f64 {
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).min(32);
    let size = points.len().div_ceil(threads).max(1);
    std::thread::scope(|scope| {
        let handles: Vec<_> = points
            .chunks(size)
            .map(|chunk| {
                scope.spawn(move || {
                    chunk
                        .iter()
                        .map(|&p| {
                            let p = Vec3::from(p);
                            f64::from(tree.closest_point(&source.positions, &source.indices, p).distance(p))
                        })
                        .fold(f64::INFINITY, f64::min)
                })
            })
            .collect();
        handles.into_iter().map(|h| h.join().unwrap()).fold(f64::INFINITY, f64::min)
    })
}

/// Un trou au point le plus bas possible de ce creux, assez loin de ceux déjà percés.
#[allow(clippy::too_many_arguments)]
fn place_hole(
    mesh: &Mesh,
    group: &[DVec3],
    outer: &Bvh,
    source: &Mesh,
    up: DVec3,
    placed: &[DVec3],
    spacing: f64,
    radius: f64,
    unit: f64,
    reach: f64,
) -> Option<(Mesh, Hole, DVec3)> {
    let heights: Vec<f64> = group.iter().map(|p| p.dot(up)).collect();
    let (low, high) = heights.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), &h| (a.min(h), b.max(h)));
    // Près du plateau d'abord : le bas du creux, sur une bande assez haute pour écarter deux trous.
    // Si rien n'y convient (pièce posée sur un socle, surface trop tourmentée), tout le creux, du
    // plus bas au plus haut, avec des essais plus espacés : un trou plus haut vaut mieux qu'un creux
    // rempli.
    let band = ((high - low) * 0.15).max(radius * 8.0);
    let mut tried: Vec<DVec3> = Vec::new();
    for (top, apart_tries, tries) in [(low + band, radius, TRIES), (f64::INFINITY, radius * 3.0, TRIES * 2)] {
        let mut candidates: Vec<(f64, usize)> = heights
            .iter()
            .enumerate()
            .filter(|(_, h)| **h <= top)
            .filter_map(|(i, &h)| {
                let apart = placed.iter().map(|q| q.distance(group[i])).fold(f64::INFINITY, f64::min);
                (apart >= spacing).then(|| {
                    // Le premier trou au plus bas ; les suivants le plus loin possible des autres.
                    let score = if placed.is_empty() { h } else { -apart + (h - low) * 0.5 };
                    (score, i)
                })
            })
            .collect();
        candidates.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut count = 0;
        for (_, i) in candidates {
            if count >= tries {
                break;
            }
            let q = group[i];
            if tried.iter().any(|t| t.distance(q) < apart_tries) {
                continue;
            }
            tried.push(q);
            count += 1;
            let entry = outer.closest_point(&source.positions, &source.indices, q.as_vec3());
            let direction = (q.as_vec3() - entry).normalize_or_zero();
            if direction == Vec3::ZERO {
                continue;
            }
            if let Ok(next) = drill(mesh, entry, direction, radius, unit, Some(reach)) {
                return Some((next, Hole { entry, direction }, q));
            }
        }
    }
    None
}

/// Coin d'une nouvelle face : un sommet soudé du maillage ou un point du bord du trou.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
enum Corner {
    Mesh(u32),
    Rim(usize),
}

/// Une face touchée par le trou, vue le long de son axe.
struct Touched {
    tri: usize,
    ids: [u32; 3],
    flat: [DVec2; 3],
    depth: [f64; 3],
    facing: f64,
}

impl Touched {
    /// Profondeur de la surface au point `q` vu le long de l'axe, s'il tombe dans la face.
    fn depth_at(&self, q: DVec2, slack: f64) -> Option<f64> {
        let b = barycentric(q, self.flat)?;
        b.iter().all(|&x| x >= -slack).then(|| b[0] * self.depth[0] + b[1] * self.depth[1] + b[2] * self.depth[2])
    }
}

fn barycentric(q: DVec2, [a, b, c]: [DVec2; 3]) -> Option<[f64; 3]> {
    let area = (b - a).perp_dot(c - a);
    if area.abs() < 1e-300 {
        return None;
    }
    let l1 = (c - b).perp_dot(q - b) / area;
    let l2 = (a - c).perp_dot(q - c) / area;
    Some([l1, l2, 1.0 - l1 - l2])
}

/// Distance de l'origine au triangle, dans le plan.
fn distance_to_origin(t: [DVec2; 3]) -> f64 {
    if barycentric(DVec2::ZERO, t).is_some_and(|b| b.iter().all(|&x| x >= 0.0)) {
        return 0.0;
    }
    (0..3)
        .map(|k| {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            let d = b - a;
            let s = if d.length_squared() > 0.0 { (-a.dot(d) / d.length_squared()).clamp(0.0, 1.0) } else { 0.0 };
            (a + d * s).length()
        })
        .fold(f64::INFINITY, f64::min)
}

/// Perce un trou cylindrique de rayon `radius` depuis `entry`, point de la surface, dans la direction
/// `direction` (vers la matière), jusqu'à la première surface où l'on ressort de la matière : le creux
/// d'une pièce évidée, ou l'autre face d'une plaque. `reach` borne cette profondeur.
pub fn drill(mesh: &Mesh, entry: Vec3, direction: Vec3, radius: f64, unit: f64, reach: Option<f64>) -> Result<Mesh> {
    let n = direction.as_dvec3().normalize_or_zero();
    ensure!(n != DVec3::ZERO && radius > 0.0, "Direction ou diamètre du trou invalide");
    let o = entry.as_dvec3();
    let u = n.any_orthonormal_vector();
    let v = n.cross(u);
    let sides = ((TAU * radius * unit / SIDE_MM).ceil() as usize).clamp(16, 64);
    // Polygone circonscrit : le trou n'est nulle part plus étroit que demandé. Un coin tourné d'un angle
    // quelconque ne tombe pas pile sur une arête du maillage.
    let corner_radius = radius / (PI / sides as f64).cos();
    let corners: Vec<DVec2> = (0..sides)
        .map(|k| {
            let a = 0.37 + TAU * k as f64 / sides as f64;
            DVec2::new(a.cos(), a.sin()) * corner_radius
        })
        .collect();
    let select = corner_radius * 1.05;

    let w = super::weld(mesh);
    let flat = |p: DVec3| {
        let d = p - o;
        DVec2::new(d.dot(u), d.dot(v))
    };
    let mut touched = Vec::new();
    for (tri, t) in mesh.indices.chunks_exact(3).enumerate() {
        let ids = [t[0], t[1], t[2]].map(|i| w.id[i as usize]);
        let p = ids.map(|i| w.pos[i as usize]);
        let f = p.map(flat);
        if distance_to_origin(f) > select {
            continue;
        }
        let normal = (p[1] - p[0]).cross(p[2] - p[0]).normalize_or_zero();
        touched.push(Touched { tri, ids, flat: f, depth: p.map(|q| (q - o).dot(n)), facing: normal.dot(n) });
    }
    // Faces voisines par leurs arêtes, parmi les faces touchées.
    let mut by_edge: HashMap<u64, Vec<usize>> = HashMap::new();
    for (k, t) in touched.iter().enumerate() {
        for e in 0..3 {
            by_edge.entry(super::edge_key(t.ids[e], t.ids[(e + 1) % 3])).or_default().push(k);
        }
    }
    let on_axis: Vec<(usize, f64)> = touched.iter().enumerate().filter_map(|(k, t)| t.depth_at(DVec2::ZERO, 1e-9).map(|h| (k, h))).collect();
    let (entry_seed, entry_depth) = on_axis
        .iter()
        .filter(|(k, _)| touched[*k].facing < -MIN_FACING)
        .min_by(|a, b| a.1.abs().total_cmp(&b.1.abs()))
        .copied()
        .ok_or_else(|| anyhow::anyhow!("Le trou ne part pas d'une surface tournée vers l'extérieur"))?;
    ensure!(entry_depth.abs() <= radius, "Le point de départ du trou n'est pas sur la surface");
    let entry_patch = patch(&touched, &by_edge, entry_seed, |f| f < -MIN_FACING)?;
    let (exit_seed, exit_depth) = on_axis
        .iter()
        .filter(|(k, h)| *h > entry_depth && !entry_patch.contains(k))
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .copied()
        .ok_or_else(|| anyhow::anyhow!("Le trou ne débouche nulle part"))?;
    ensure!(touched[exit_seed].facing > MIN_FACING, "Une autre paroi est sur le passage du trou");
    if let Some(reach) = reach {
        ensure!(exit_depth - entry_depth <= reach, "Aucun creux assez près de la surface à cet endroit");
    }
    let exit_patch = patch(&touched, &by_edge, exit_seed, |f| f > MIN_FACING)?;
    ensure!(entry_patch.iter().all(|k| !exit_patch.contains(k)), "Paroi trop mince ou trop tourmentée à cet endroit");
    let range = |set: &[usize]| {
        set.iter().flat_map(|&k| touched[k].depth).fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), h| (a.min(h), b.max(h)))
    };
    let (entry_low, entry_high) = range(&entry_patch);
    let (exit_low, exit_high) = range(&exit_patch);
    ensure!(entry_high < exit_low, "La paroi est trop mince ou trop inclinée pour ce diamètre de trou");
    // Rien d'autre ne doit croiser le tube.
    for (k, t) in touched.iter().enumerate() {
        if entry_patch.contains(&k) || exit_patch.contains(&k) {
            continue;
        }
        let (low, high) = t.depth.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), &h| (a.min(h), b.max(h)));
        ensure!(high < entry_low || low > exit_high, "Une autre partie de la pièce est sur le passage du trou");
    }
    let rim = |set: &[usize]| -> Result<Vec<f64>> {
        corners
            .iter()
            .map(|&c| {
                set.iter()
                    .find_map(|&k| touched[k].depth_at(c, 1e-9))
                    .ok_or_else(|| anyhow::anyhow!("Le bord du trou sort de la zone percée"))
            })
            .collect()
    };
    let entry_rim = rim(&entry_patch)?;
    let exit_rim = rim(&exit_patch)?;
    ensure!(
        entry_rim.iter().zip(&exit_rim).all(|(a, b)| b - a > radius * 0.05),
        "La paroi est trop mince pour ce diamètre de trou"
    );

    let base = mesh.positions.len() as u32;
    let point = |c: DVec2, h: f64| (o + u * c.x + v * c.y + n * h).as_vec3().to_array();
    let mut added: Vec<[f32; 3]> = corners.iter().zip(&entry_rim).map(|(&c, &h)| point(c, h)).collect();
    added.extend(corners.iter().zip(&exit_rim).map(|(&c, &h)| point(c, h)));
    let vertex = |corner: Corner, exit: bool| match corner {
        Corner::Mesh(id) => w.rep[id as usize],
        Corner::Rim(k) => base + k as u32 + if exit { sides as u32 } else { 0 },
    };
    let mut tris: Vec<[u32; 3]> = Vec::new();
    for (set, exit) in [(&entry_patch, false), (&exit_patch, true)] {
        let ring = boundary(&touched, set)?;
        for mut t in annulus(&ring, &w.pos, flat, &corners)? {
            // Spade rend des faces dans le sens direct du plan : leur normale suit l'axe. À l'entrée,
            // la surface regarde vers l'extérieur, contre l'axe.
            if !exit {
                t.swap(1, 2);
            }
            tris.push(t.map(|c| vertex(c, exit)));
        }
    }
    for k in 0..sides {
        let k1 = (k + 1) % sides;
        let [e0, e1] = [k, k1].map(|i| base + i as u32);
        let [x0, x1] = [k, k1].map(|i| base + (sides + i) as u32);
        let middle = (corners[k] + corners[k1]) * 0.5;
        let outward = u * middle.x + v * middle.y;
        for mut t in [[e0, e1, x1], [e0, x1, x0]] {
            let [a, b, c] = t.map(|i| {
                let i = i - base;
                Vec3::from(added[i as usize]).as_dvec3()
            });
            if (b - a).cross(c - a).dot(outward) > 0.0 {
                t.swap(1, 2);
            }
            tris.push(t);
        }
    }
    let mut removed = vec![false; mesh.triangle_count()];
    for &k in entry_patch.iter().chain(&exit_patch) {
        removed[touched[k].tri] = true;
    }
    ensure!(sealed(mesh, &w, &removed, base, &tris, radius), "Le trou ne se raccorde pas proprement à la surface à cet endroit");
    let color = mesh.colors.as_ref().map_or(DEFAULT_COLOR, |c| c[mesh.indices[touched[entry_seed].tri * 3] as usize]);
    Ok(assemble(mesh, &removed, &added, color, &tris))
}

/// Le trou se raccorde sans fente ni pli : autour des faces ajoutées, chaque arête est partagée par
/// exactement deux faces, et aucune face ajoutée n'est plate. Une zone percée dont le bord frôle le
/// polygone du trou (au coin d'un creux, par exemple) donnerait sinon une arête coupée d'un seul côté.
fn sealed(mesh: &Mesh, w: &super::Welded, removed: &[bool], base: u32, tris: &[[u32; 3]], radius: f64) -> bool {
    let fresh = w.pos.len() as u32;
    let id = |v: u32| if v >= base { fresh + (v - base) } else { w.id[v as usize] };
    let position = |v: u32| if v >= base { None } else { Some(w.pos[w.id[v as usize] as usize]) };
    let near: std::collections::HashSet<u32> = tris.iter().flatten().map(|&v| id(v)).collect();
    let mut count: HashMap<u64, usize> = HashMap::new();
    let mut add = |t: [u32; 3]| {
        for e in 0..3 {
            let (a, b) = (t[e], t[(e + 1) % 3]);
            if near.contains(&a) || near.contains(&b) {
                *count.entry(super::edge_key(a, b)).or_default() += 1;
            }
        }
    };
    for (k, t) in mesh.indices.chunks_exact(3).enumerate() {
        let t = [t[0], t[1], t[2]].map(|v| w.id[v as usize]);
        if !removed[k] && t.iter().any(|v| near.contains(v)) {
            add(t);
        }
    }
    for t in tris {
        let ids = t.map(id);
        if ids[0] == ids[1] || ids[1] == ids[2] || ids[0] == ids[2] {
            return false;
        }
        add(ids);
    }
    let flat = tris.iter().any(|t| {
        let [a, b, c] = t.map(position);
        // Les sommets ajoutés sont sur le polygone du trou : seules les faces faites de sommets
        // existants peuvent s'aplatir le long du bord de la zone.
        matches!((a, b, c), (Some(a), Some(b), Some(c)) if (b - a).cross(c - a).length() < (radius * 1e-4).powi(2))
    });
    !flat && count.values().all(|&c| c == 2)
}

/// Les faces touchées reliées à `seed` par leurs arêtes. Toutes doivent regarder du bon côté :
/// la zone percée est alors vue de face le long de l'axe, sans repli.
fn patch(touched: &[Touched], by_edge: &HashMap<u64, Vec<usize>>, seed: usize, facing: impl Fn(f64) -> bool) -> Result<Vec<usize>> {
    let mut inside = vec![false; touched.len()];
    let mut stack = vec![seed];
    let mut out = Vec::new();
    inside[seed] = true;
    while let Some(k) = stack.pop() {
        ensure!(facing(touched[k].facing), "La surface est trop inclinée ou trop accidentée à cet endroit");
        out.push(k);
        let ids = touched[k].ids;
        for e in 0..3 {
            for &next in &by_edge[&super::edge_key(ids[e], ids[(e + 1) % 3])] {
                if !inside[next] {
                    inside[next] = true;
                    stack.push(next);
                }
            }
        }
    }
    Ok(out)
}

/// Le bord de la zone percée, dans le sens des faces retirées : un seul tour.
fn boundary(touched: &[Touched], set: &[usize]) -> Result<Vec<u32>> {
    let mut count: HashMap<u64, usize> = HashMap::new();
    for &k in set {
        let ids = touched[k].ids;
        for e in 0..3 {
            *count.entry(super::edge_key(ids[e], ids[(e + 1) % 3])).or_default() += 1;
        }
    }
    let mut next: HashMap<u32, u32> = HashMap::new();
    for &k in set {
        let ids = touched[k].ids;
        for e in 0..3 {
            let (a, b) = (ids[e], ids[(e + 1) % 3]);
            if count[&super::edge_key(a, b)] == 1 {
                ensure!(next.insert(a, b).is_none(), "Surface mal raccordée à l'endroit du trou");
            }
        }
    }
    let Some(&start) = next.keys().next() else { bail!("Zone percée sans bord") };
    let mut ring = vec![start];
    let mut at = next[&start];
    while at != start {
        ensure!(ring.len() <= next.len(), "Bord de la zone percée mal fermé");
        ring.push(at);
        at = *next.get(&at).ok_or_else(|| anyhow::anyhow!("Bord de la zone percée ouvert"))?;
    }
    ensure!(ring.len() == next.len(), "La zone percée a plusieurs bords");
    Ok(ring)
}

/// Faces entre le bord de la zone retirée et le polygone du trou, vues le long de l'axe, dans le
/// sens direct du plan.
fn annulus(ring: &[u32], pos: &[DVec3], flat: impl Fn(DVec3) -> DVec2, corners: &[DVec2]) -> Result<Vec<[Corner; 3]>> {
    let outer: Vec<DVec2> = ring.iter().map(|&id| flat(pos[id as usize])).collect();
    let mut cdt = ConstrainedDelaunayTriangulation::<Point2<f64>>::new();
    let mut owner = HashMap::new();
    let mut handles = Vec::new();
    for (k, q) in outer.iter().enumerate() {
        let h = cdt.insert(Point2::new(q.x, q.y))?;
        handles.push(h);
        owner.insert(h, Corner::Mesh(ring[k]));
    }
    let mut rim = Vec::new();
    for (k, q) in corners.iter().enumerate() {
        let h = cdt.insert(Point2::new(q.x, q.y))?;
        rim.push(h);
        owner.insert(h, Corner::Rim(k));
    }
    ensure!(owner.len() == outer.len() + corners.len(), "Sommets confondus autour du trou");
    for loop_ in [&handles, &rim] {
        for k in 0..loop_.len() {
            let (a, b) = (loop_[k], loop_[(k + 1) % loop_.len()]);
            ensure!(cdt.can_add_constraint(a, b), "Le bord de la zone percée se recoupe");
            cdt.add_constraint(a, b);
        }
    }
    let inside_ring = |q: DVec2| {
        let mut inside = false;
        for k in 0..outer.len() {
            let (a, b) = (outer[k], outer[(k + 1) % outer.len()]);
            if (a.y > q.y) != (b.y > q.y) && q.x < a.x + (q.y - a.y) / (b.y - a.y) * (b.x - a.x) {
                inside = !inside;
            }
        }
        inside
    };
    // Les coins tournent dans le sens direct : dedans, le point est à gauche de chaque côté.
    let inside_hole = |q: DVec2| (0..corners.len()).all(|k| (corners[(k + 1) % corners.len()] - corners[k]).perp_dot(q - corners[k]) > 0.0);
    let mut out = Vec::new();
    for face in cdt.inner_faces() {
        let vs = face.vertices();
        let q = vs.map(|h| {
            let p = h.position();
            DVec2::new(p.x, p.y)
        });
        let center = (q[0] + q[1] + q[2]) / 3.0;
        if inside_ring(center) && !inside_hole(center) {
            out.push(vs.map(|h| owner[&h.fix()]));
        }
    }
    Ok(out)
}

/// Le maillage sans les faces `removed`, avec les sommets `added` (à la suite des siens) et les faces
/// `tris`, qui pointent dans l'ensemble. Les nouvelles faces forment une partie sans texture.
fn assemble(mesh: &Mesh, removed: &[bool], added: &[[f32; 3]], color: [u8; 4], tris: &[[u32; 3]]) -> Mesh {
    let mut out = Mesh {
        positions: mesh.positions.clone(),
        normals: mesh.normals.clone(),
        colors: mesh.colors.clone(),
        uvs: mesh.uvs.clone(),
        textures: mesh.textures.clone(),
        ..Default::default()
    };
    let fresh_normals = out.normals.len() != out.positions.len();
    out.positions.extend_from_slice(added);
    if let Some(c) = &mut out.colors {
        c.extend(std::iter::repeat_n(color, added.len()));
    }
    if let Some(uv) = &mut out.uvs {
        uv.extend(std::iter::repeat_n([0.0; 2], added.len()));
    }
    let kept = |range: std::ops::Range<usize>, out: &mut Vec<u32>| {
        for t in range {
            if !removed[t] {
                out.extend_from_slice(&mesh.indices[t * 3..t * 3 + 3]);
            }
        }
    };
    if mesh.parts.is_empty() {
        kept(0..mesh.triangle_count(), &mut out.indices);
    } else {
        for p in &mesh.parts {
            let first = out.indices.len() as u32;
            kept(p.first as usize / 3..(p.first + p.count) as usize / 3, &mut out.indices);
            let count = out.indices.len() as u32 - first;
            if count > 0 {
                out.parts.push(Part { first, count, ..*p });
            }
        }
    }
    let first = out.indices.len() as u32;
    out.indices.extend(tris.iter().flatten());
    if !mesh.parts.is_empty() && !tris.is_empty() {
        out.parts.push(Part { first, count: out.indices.len() as u32 - first, texture: None });
    }
    if fresh_normals {
        out.recompute_normals();
    } else {
        out.normals.extend(std::iter::repeat_n([0.0; 3], added.len()));
        out.fill_missing_normals();
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Sphère à facettes (icosaèdre subdivisé), centrée en `center`.
    fn sphere(radius: f32, center: Vec3, levels: usize) -> Mesh {
        let t = (1.0 + 5f32.sqrt()) / 2.0;
        let mut pos: Vec<Vec3> = [
            [-1.0, t, 0.0], [1.0, t, 0.0], [-1.0, -t, 0.0], [1.0, -t, 0.0],
            [0.0, -1.0, t], [0.0, 1.0, t], [0.0, -1.0, -t], [0.0, 1.0, -t],
            [t, 0.0, -1.0], [t, 0.0, 1.0], [-t, 0.0, -1.0], [-t, 0.0, 1.0],
        ]
        .map(|p| Vec3::from(p).normalize())
        .to_vec();
        let mut faces: Vec<[u32; 3]> = vec![
            [0, 11, 5], [0, 5, 1], [0, 1, 7], [0, 7, 10], [0, 10, 11],
            [1, 5, 9], [5, 11, 4], [11, 10, 2], [10, 7, 6], [7, 1, 8],
            [3, 9, 4], [3, 4, 2], [3, 2, 6], [3, 6, 8], [3, 8, 9],
            [4, 9, 5], [2, 4, 11], [6, 2, 10], [8, 6, 7], [9, 8, 1],
        ];
        for _ in 0..levels {
            let mut middle = HashMap::new();
            let mut mid = |a: u32, b: u32, pos: &mut Vec<Vec3>| {
                *middle.entry((a.min(b), a.max(b))).or_insert_with(|| {
                    pos.push(((pos[a as usize] + pos[b as usize]) * 0.5).normalize());
                    pos.len() as u32 - 1
                })
            };
            let mut next = Vec::new();
            for [a, b, c] in faces {
                let (ab, bc, ca) = (mid(a, b, &mut pos), mid(b, c, &mut pos), mid(c, a, &mut pos));
                next.extend([[a, ab, ca], [b, bc, ab], [c, ca, bc], [ab, bc, ca]]);
            }
            faces = next;
        }
        let mut mesh = Mesh {
            positions: pos.iter().map(|p| (*p * radius + center).to_array()).collect(),
            indices: faces.into_iter().flatten().collect(),
            ..Default::default()
        };
        mesh.recompute_normals();
        mesh
    }

    /// Pavé fermé, faces vers l'extérieur.
    fn cuboid(size: Vec3) -> Mesh {
        let corners: Vec<[f32; 3]> = (0..8).map(|i| [(i & 1) as f32 * size.x, ((i >> 1) & 1) as f32 * size.y, ((i >> 2) & 1) as f32 * size.z]).collect();
        let quads = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
        let mut mesh = Mesh { positions: corners, ..Default::default() };
        for [a, b, c, d] in quads {
            mesh.indices.extend([a, b, c, a, c, d]);
        }
        mesh.recompute_normals();
        mesh
    }

    /// Le point est-il dans la matière ? Parité des traversées d'un rayon de biais.
    fn solid_at(mesh: &Mesh, p: DVec3) -> bool {
        let d = DVec3::new(0.3123, 0.5871, 0.7471).normalize();
        let mut hits = 0;
        for t in mesh.indices.chunks_exact(3) {
            let [a, b, c] = [t[0], t[1], t[2]].map(|v| Vec3::from(mesh.positions[v as usize]).as_dvec3());
            let (e1, e2) = (b - a, c - a);
            let h = d.cross(e2);
            let det = e1.dot(h);
            if det.abs() < 1e-14 {
                continue;
            }
            let s = p - a;
            let x = s.dot(h) / det;
            let q = s.cross(e1);
            let y = d.dot(q) / det;
            if x < 0.0 || y < 0.0 || x + y > 1.0 {
                continue;
            }
            if e2.dot(q) / det > 0.0 {
                hits += 1;
            }
        }
        hits % 2 == 1
    }

    #[test]
    fn hollow_sphere_keeps_the_wall() {
        let source = sphere(20.0, Vec3::new(5.0, -3.0, 25.0), 5);
        let params = Params { holes: 0, ..Default::default() };
        let done = hollow(&source, 1.0, &params, Analysis::Quick).unwrap();
        assert!(clean(&done.report), "{:?}", done.report);
        assert_eq!(done.cavities, 1);
        assert!(done.holes.is_empty());
        // Le creux attendu : la sphère de 18 mm, à la facette près.
        let outer = source.stats().volume;
        let expected = outer - 4.0 / 3.0 * PI * 18f64.powi(3);
        assert!((done.volume_after - expected).abs() < expected * 0.02, "{} au lieu de {}", done.volume_after, expected);
        assert!(done.wall_min_mm > 1.95 && done.wall_min_mm < 2.05, "paroi de {}", done.wall_min_mm);
        // La paroi la plus épaisse ne dépasse pas non plus la demande.
        let tree = Bvh::build(&source.positions, &source.indices);
        let base = source.positions.len();
        let thickest = done.mesh.positions[base..]
            .iter()
            .map(|&p| tree.closest_point(&source.positions, &source.indices, Vec3::from(p)).distance(Vec3::from(p)))
            .fold(0.0f32, f32::max);
        assert!(thickest < 2.1, "paroi jusqu'à {thickest}");
        // La surface extérieure n'a pas bougé.
        assert_eq!(&done.mesh.positions[..base], &source.positions[..]);
        assert!(!solid_at(&done.mesh, DVec3::new(5.0, -3.0, 25.0)));
        assert!(solid_at(&done.mesh, DVec3::new(5.0, -3.0, 25.0 + 19.0)));
    }

    #[test]
    fn drain_hole_opens_into_the_cavity() {
        let source = sphere(20.0, Vec3::new(0.0, 0.0, 20.0), 5);
        let params = Params { holes: 1, ..Default::default() };
        let done = hollow(&source, 1.0, &params, Analysis::Quick).unwrap();
        assert!(clean(&done.report), "{:?}", done.report);
        assert_eq!(done.holes.len(), 1);
        assert_eq!(done.missed_holes, 0);
        // Une seule surface : le creux communique avec l'extérieur.
        assert_eq!(done.report.shells, 1);
        let hole = done.holes[0];
        // Au plus bas, près du plateau.
        assert!(hole.entry.z < 1.0, "trou à z = {}", hole.entry.z);
        let (entry, axis) = (hole.entry.as_dvec3(), hole.direction.as_dvec3());
        let side = axis.any_orthonormal_vector();
        assert!(!solid_at(&done.mesh, entry + axis * 1.0));
        assert!(solid_at(&done.mesh, entry + axis * 1.0 + side * 2.5));
        let without = hollow(&source, 1.0, &Params { holes: 0, ..Default::default() }, Analysis::Quick).unwrap();
        let tube = without.volume_after - done.volume_after;
        let expected = PI * 1.5f64.powi(2) * 2.0;
        assert!(tube > expected * 0.7 && tube < expected * 1.5, "tube de {tube} mm³");
    }

    #[test]
    fn several_holes_are_spread_out() {
        let source = sphere(20.0, Vec3::new(0.0, 0.0, 20.0), 5);
        let params = Params { holes: 3, ..Default::default() };
        let done = hollow(&source, 1.0, &params, Analysis::Quick).unwrap();
        assert!(clean(&done.report), "{:?}", done.report);
        assert_eq!(done.holes.len(), 3);
        for (i, a) in done.holes.iter().enumerate() {
            for b in &done.holes[i + 1..] {
                assert!(a.entry.distance(b.entry) > 6.0);
            }
        }
    }

    #[test]
    fn thin_piece_stays_full() {
        let plate = cuboid(Vec3::new(30.0, 30.0, 4.0));
        let error = hollow(&plate, 1.0, &Params::default(), Analysis::Quick).err().unwrap();
        assert!(error.to_string().contains("trop fine"), "{error}");
    }

    #[test]
    fn thin_arm_is_left_full() {
        // Une grosse boule et un bras de 3 mm qui la traverse : seul le corps est creusé.
        let mut mesh = sphere(15.0, Vec3::ZERO, 4);
        let arm = cuboid(Vec3::new(40.0, 3.0, 3.0));
        let base = mesh.positions.len() as u32;
        mesh.positions.extend(arm.positions.iter().map(|p| [p[0] + 14.0, p[1] - 1.5, p[2] - 1.5]));
        mesh.indices.extend(arm.indices.iter().map(|i| i + base));
        mesh.recompute_normals();
        let merged = crate::repair::volume::reconstruct(&mesh, 0.3).unwrap().mesh;
        let done = hollow(&merged, 1.0, &Params { holes: 0, ..Default::default() }, Analysis::Quick).unwrap();
        assert!(clean(&done.report), "{:?}", done.report);
        assert_eq!(done.cavities, 1);
        // Le bras, loin de la boule, reste plein.
        assert!(solid_at(&done.mesh, DVec3::new(45.0, 0.0, 0.0)));
        assert!(!solid_at(&done.mesh, DVec3::ZERO));
    }

    #[test]
    fn every_cavity_gets_a_hole_or_is_filled() {
        // Deux boules séparées : deux creux.
        let mut mesh = sphere(10.0, Vec3::ZERO, 4);
        let other = sphere(10.0, Vec3::new(30.0, 0.0, 0.0), 4);
        let base = mesh.positions.len() as u32;
        mesh.positions.extend(&other.positions);
        mesh.indices.extend(other.indices.iter().map(|i| i + base));
        mesh.recompute_normals();
        // Un seul trou demandé : chaque creux en reçoit quand même un.
        let auto = hollow(&mesh, 1.0, &Params { holes: 1, ..Default::default() }, Analysis::Quick).unwrap();
        assert!(clean(&auto.report), "{:?}", auto.report);
        assert_eq!((auto.cavities, auto.holes.len(), auto.undrained), (2, 2, 0));
        // Un trou à la main sur la première seulement : la seconde est remplie plutôt que fermée.
        let p = Params { manual: vec![Vec3::new(0.0, 0.0, -10.0)], ..Default::default() };
        let manual = hollow(&mesh, 1.0, &p, Analysis::Quick).unwrap();
        assert!(clean(&manual.report), "{:?}", manual.report);
        assert_eq!((manual.cavities, manual.holes.len(), manual.undrained), (1, 1, 1));
        assert!(!solid_at(&manual.mesh, DVec3::ZERO));
        assert!(solid_at(&manual.mesh, DVec3::new(30.0, 0.0, 0.0)));
    }

    #[test]
    fn holes_at_the_corner_of_a_cavity_stay_sealed() {
        // Un cube de 12 faces : les trous s'écartent jusqu'au coin du creux, où le bord de la zone
        // percée frôle le polygone du trou. Un tel endroit est écarté, jamais raccordé de travers.
        let mesh = cuboid(Vec3::splat(30.0));
        for up in [Vec3::X, Vec3::Y, Vec3::NEG_Y, Vec3::Z] {
            let done = hollow(&mesh, 1.0, &Params { up, holes: 3, ..Default::default() }, Analysis::Quick).unwrap();
            assert!(clean(&done.report), "{up:?} : {:?}", done.report);
            assert_eq!((done.holes.len(), done.missed_holes), (3, 0), "{up:?}");
        }
    }

    #[test]
    fn drill_through_a_plate() {
        let plate = cuboid(Vec3::new(20.0, 20.0, 4.0));
        let holed = drill(&plate, Vec3::new(10.0, 10.0, 4.0), Vec3::NEG_Z, 2.0, 1.0, None).unwrap();
        let report = crate::repair::check(&holed);
        assert!(clean(&report), "{report:?}");
        assert!(!solid_at(&holed, DVec3::new(10.0, 10.0, 2.0)));
        assert!(solid_at(&holed, DVec3::new(10.0, 13.0, 2.0)));
        let removed = plate.stats().volume - holed.stats().volume;
        assert!((removed - PI * 4.0 * 4.0).abs() < PI * 4.0 * 4.0 * 0.05, "{removed}");
    }
}
