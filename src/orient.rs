//! Orientation conseillée pour l'impression résine : quelle face tourner vers le plateau.
//!
//! Chaque direction candidate est notée par la surface à soutenir (faces tournées vers le bas,
//! projetées sur le plateau), la part de cette surface sur le côté qu'on veut garder propre, et la
//! hauteur d'impression, qui fait la durée. Les faces posées à plat sur le plateau ne comptent pas.

use crate::mesh::{Mesh, UpAxis};
use glam::{Quat, Vec3};

/// Une face dont la normale est à moins de 60° de la verticale descendante doit être soutenue.
const OVERHANG_COS: f32 = 0.5;
/// Au-delà, on note un échantillon de faces et de sommets (les trois finalistes sont recalculés en entier).
const MAX_TRIANGLES: usize = 250_000;
const MAX_POINTS: usize = 120_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Goal {
    FewestSupports,
    CleanSide,
    Fastest,
}

impl Goal {
    pub fn label(self) -> &'static str {
        match self {
            Goal::FewestSupports => "Moins de supports",
            Goal::CleanSide => "Côté visible propre",
            Goal::Fastest => "Plus rapide",
        }
    }

    pub fn key(self) -> &'static str {
        match self {
            Goal::FewestSupports => "fewest_supports",
            Goal::CleanSide => "clean_side",
            Goal::Fastest => "fastest",
        }
    }
}

/// Une pose notée, en unités du fichier.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    /// Direction du fichier tournée vers le plateau.
    pub down: Vec3,
    /// Surface à soutenir, projetée sur le plateau.
    pub support: f64,
    /// Partie de cette surface sur le côté à garder propre.
    pub visible: f64,
    /// Hauteur d'impression.
    pub height: f64,
    /// Emprise au sol après le meilleur quart de tour : grand côté, petit côté.
    pub footprint: [f64; 2],
    /// Quart de tour autour de la verticale qui donne cette emprise, en radians.
    pub yaw: f32,
}

/// Ce que donne la recherche : la pose actuelle et les meilleures selon chaque but.
#[derive(Clone, Debug)]
pub struct Suggestions {
    pub current: Pose,
    pub best: Vec<(Goal, Pose)>,
}

/// Faces et sommets (échantillonnés sur les gros modèles) prêts à noter.
struct Sample<'a> {
    mesh: &'a Mesh,
    normals: Vec<Vec3>,
    areas: Vec<f32>,
    tris: Vec<usize>,
    points: Vec<Vec3>,
    /// Compense l'échantillonnage des faces.
    weight: f64,
}

impl<'a> Sample<'a> {
    fn new(mesh: &'a Mesh, full: bool) -> Self {
        let count = mesh.indices.len() / 3;
        let step = if full { 1 } else { count.div_ceil(MAX_TRIANGLES).max(1) };
        let tris: Vec<usize> = (0..count).step_by(step).collect();
        let (mut normals, mut areas) = (Vec::with_capacity(tris.len()), Vec::with_capacity(tris.len()));
        for &t in &tris {
            let [a, b, c] = corners(mesh, t);
            let n = (b - a).cross(c - a);
            areas.push(n.length() * 0.5);
            normals.push(n.normalize_or_zero());
        }
        let pstep = if full { 1 } else { mesh.positions.len().div_ceil(MAX_POINTS).max(1) };
        let points = mesh.positions.iter().step_by(pstep).map(|&p| Vec3::from(p)).collect();
        Self { mesh, normals, areas, tris, points, weight: step as f64 }
    }

    /// Note la pose `down` ; `clean` : direction du côté à garder propre.
    fn score(&self, down: Vec3, clean: Option<Vec3>, tolerance: f32) -> Pose {
        let (mut lo, mut hi) = (f32::INFINITY, f32::NEG_INFINITY);
        for p in &self.points {
            let h = p.dot(down);
            lo = lo.min(h);
            hi = hi.max(h);
        }
        let (mut support, mut visible) = (0.0f64, 0.0f64);
        for (k, (&n, &area)) in self.normals.iter().zip(&self.areas).enumerate() {
            let c = n.dot(down);
            if c <= OVERHANG_COS {
                continue;
            }
            let shadow = f64::from(area * c);
            if clean.is_some_and(|v| n.dot(v) > 0.25) {
                // Posé sur le plateau ou soutenu, le côté propre garde des marques
                visible += shadow;
            }
            // Posée à plat sur le plateau : rien à soutenir
            if c > 0.98 && corners(self.mesh, self.tris[k]).iter().all(|p| p.dot(down) >= hi - tolerance) {
                continue;
            }
            support += shadow;
        }
        Pose {
            down,
            support: support * self.weight,
            visible: visible * self.weight,
            height: f64::from(hi - lo),
            footprint: [0.0; 2],
            yaw: 0.0,
        }
    }

    /// Emprise la plus petite en tournant la pièce autour de la verticale ; le grand côté suit le
    /// grand côté du plateau.
    fn footprint(&self, pose: &mut Pose, up: UpAxis) {
        let r = tilt(pose.down, up);
        let (x, y) = horizontal(up);
        let flat: Vec<(f32, f32)> = self.points.iter().map(|&p| {
            let q = r * p;
            (q.dot(x), q.dot(y))
        }).collect();
        let mut best = (f64::INFINITY, [0.0; 2], 0.0f32);
        for step in 0..30 {
            let angle = step as f32 * std::f32::consts::FRAC_PI_2 / 30.0;
            let (s, c) = angle.sin_cos();
            let (mut lo, mut hi) = ([f32::INFINITY; 2], [f32::NEG_INFINITY; 2]);
            for &(a, b) in &flat {
                let (u, v) = (a * c - b * s, a * s + b * c);
                lo = [lo[0].min(u), lo[1].min(v)];
                hi = [hi[0].max(u), hi[1].max(v)];
            }
            let size = [f64::from(hi[0] - lo[0]), f64::from(hi[1] - lo[1])];
            if size[0] * size[1] < best.0 - 1e-9 {
                best = (size[0] * size[1], size, angle);
            }
        }
        let (_, size, mut angle) = best;
        if size[0] < size[1] {
            angle += std::f32::consts::FRAC_PI_2;
        }
        pose.footprint = [size[0].max(size[1]), size[0].min(size[1])];
        pose.yaw = angle;
    }
}

fn corners(mesh: &Mesh, t: usize) -> [Vec3; 3] {
    let i = &mesh.indices[t * 3..t * 3 + 3];
    [i[0], i[1], i[2]].map(|v| Vec3::from(mesh.positions[v as usize]))
}

/// Verticale montante du fichier.
pub fn up_vector(up: UpAxis) -> Vec3 {
    match up {
        UpAxis::Y => Vec3::Y,
        UpAxis::Z => Vec3::Z,
    }
}

/// Axes du plateau dans le repère du fichier : grand côté, petit côté.
fn horizontal(up: UpAxis) -> (Vec3, Vec3) {
    match up {
        UpAxis::Y => (Vec3::X, Vec3::Z),
        UpAxis::Z => (Vec3::X, Vec3::Y),
    }
}

/// Rotation qui tourne `down` vers le bas du fichier.
fn tilt(down: Vec3, up: UpAxis) -> Quat {
    Quat::from_rotation_arc(down.normalize_or(-up_vector(up)), -up_vector(up))
}

/// Rotation complète de la pose : bascule puis quart de tour autour de la verticale.
pub fn rotation(pose: &Pose, up: UpAxis) -> Quat {
    // Même sens que dans `footprint` : du grand côté vers le petit
    let (x, y) = horizontal(up);
    Quat::from_axis_angle(x.cross(y), pose.yaw) * tilt(pose.down, up)
}

/// Directions réparties à peu près également sur la sphère.
fn fibonacci(count: usize) -> impl Iterator<Item = Vec3> {
    let golden = std::f32::consts::PI * (3.0 - 5f32.sqrt());
    (0..count).map(move |i| {
        let y = 1.0 - 2.0 * (i as f32 + 0.5) / count as f32;
        let r = (1.0 - y * y).max(0.0).sqrt();
        let a = golden * i as f32;
        Vec3::new(r * a.cos(), y, r * a.sin())
    })
}

/// Les grandes faces planes : poser l'une d'elles à plat est souvent le bon choix.
fn flat_sides(sample: &Sample, count: usize) -> Vec<Vec3> {
    const LAT: usize = 48;
    const LON: usize = 96;
    let mut bins = vec![(0.0f64, Vec3::ZERO); LAT * LON];
    for (&n, &a) in sample.normals.iter().zip(&sample.areas) {
        if n == Vec3::ZERO {
            continue;
        }
        let lat = ((n.z.clamp(-1.0, 1.0).acos() / std::f32::consts::PI) * LAT as f32).min(LAT as f32 - 1.0) as usize;
        let lon = (((n.y.atan2(n.x) / std::f32::consts::TAU) + 0.5) * LON as f32).min(LON as f32 - 1.0) as usize;
        let bin = &mut bins[lat * LON + lon];
        bin.0 += f64::from(a);
        bin.1 += n * a;
    }
    bins.sort_by(|a, b| b.0.total_cmp(&a.0));
    bins.iter().take(count).filter(|b| b.0 > 0.0).map(|b| b.1.normalize_or_zero()).filter(|n| *n != Vec3::ZERO).collect()
}

/// Cherche les meilleures poses. `clean` : direction (repère du fichier) du côté à garder propre ;
/// `tolerance` : épaisseur sous laquelle une face touche le plateau, en unités du fichier.
pub fn suggest(mesh: &Mesh, up: UpAxis, clean: Option<Vec3>, tolerance: f32) -> Suggestions {
    let sample = Sample::new(mesh, false);
    let current_down = -up_vector(up);
    let mut candidates: Vec<Vec3> = fibonacci(400).collect();
    candidates.extend([Vec3::X, -Vec3::X, Vec3::Y, -Vec3::Y, Vec3::Z, -Vec3::Z]);
    candidates.extend(flat_sides(&sample, 12));
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).min(16);
    let size = candidates.len().div_ceil(threads).max(1);
    let poses: Vec<Pose> = std::thread::scope(|scope| {
        let handles: Vec<_> = candidates
            .chunks(size)
            .map(|chunk| {
                let sample = &sample;
                scope.spawn(move || chunk.iter().map(|&d| sample.score(d, clean, tolerance)).collect::<Vec<_>>())
            })
            .collect();
        handles.into_iter().flat_map(|h| h.join().unwrap()).collect()
    });
    let area: f64 = sample.areas.iter().map(|&a| f64::from(a)).sum::<f64>() * sample.weight;
    let slack = area * 0.005;
    // Le meilleur selon `key`, départagé par `then` parmi ceux qui en sont tout près
    let pick = |key: &dyn Fn(&Pose) -> f64, close: f64, then: &dyn Fn(&Pose) -> f64| -> Pose {
        let min = poses.iter().map(key).fold(f64::INFINITY, f64::min);
        *poses
            .iter()
            .filter(|p| key(p) <= min + close)
            .min_by(|a, b| then(a).total_cmp(&then(b)).then(a.height.total_cmp(&b.height)))
            .expect("au moins une direction")
    };
    let full = Sample::new(mesh, true);
    let finish = |p: Pose| {
        let mut p = full.score(p.down, clean, tolerance);
        full.footprint(&mut p, up);
        p
    };
    let min_height = poses.iter().map(|p| p.height).fold(f64::INFINITY, f64::min);
    let mut best = vec![(Goal::FewestSupports, finish(pick(&|p| p.support, slack, &|p| p.height)))];
    if clean.is_some() {
        best.push((Goal::CleanSide, finish(pick(&|p| p.visible, slack, &|p| p.support))));
    }
    best.push((Goal::Fastest, finish(pick(&|p| p.height, min_height * 0.03, &|p| p.support))));
    let mut current = full.score(current_down, clean, tolerance);
    full.footprint(&mut current, up);
    // La pose actuelle reste à son quart de tour : on ne la tourne pas sans le dire
    current.yaw = 0.0;
    Suggestions { current, best }
}

/// Note une pose choisie à la main (`down` : direction du fichier tournée vers le plateau).
pub fn pose(mesh: &Mesh, up: UpAxis, down: Vec3, tolerance: f32) -> Pose {
    let full = Sample::new(mesh, true);
    let mut p = full.score(down.normalize_or(-up_vector(up)), None, tolerance);
    full.footprint(&mut p, up);
    p
}

/// Tourne le modèle dans la pose donnée, en gardant le centre de sa boîte et le bas à la même hauteur.
pub fn apply(mesh: &Mesh, pose: &Pose, up: UpAxis) -> Mesh {
    let r = rotation(pose, up);
    let stats = mesh.stats();
    let center = (stats.min + stats.max) * 0.5;
    let upv = up_vector(up);
    let mut out = mesh.clone();
    for p in &mut out.positions {
        *p = (r * (Vec3::from(*p) - center) + center).into();
    }
    for n in &mut out.normals {
        *n = (r * Vec3::from(*n)).into();
    }
    let after = out.stats();
    let shift = upv * (stats.min.dot(upv) - after.min.dot(upv));
    let centered = (center - (after.min + after.max) * 0.5) * (Vec3::ONE - upv);
    for p in &mut out.positions {
        *p = (Vec3::from(*p) + shift + centered).into();
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn block(size: [f32; 3]) -> Mesh {
        let [x, y, z] = size;
        let positions = vec![[0.0, 0.0, 0.0], [x, 0.0, 0.0], [x, y, 0.0], [0.0, y, 0.0], [0.0, 0.0, z], [x, 0.0, z], [x, y, z], [0.0, y, z]];
        let indices = vec![0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7];
        let mut m = Mesh { positions, indices, ..Default::default() };
        m.recompute_normals();
        m
    }

    /// Un « T » renversé à plat : pied large en bas, barre fine en haut qui déborde.
    fn mushroom() -> Mesh {
        let mut m = block([10.0, 10.0, 20.0]);
        let mut top = block([40.0, 40.0, 2.0]);
        for p in &mut top.positions {
            *p = [p[0] - 15.0, p[1] - 15.0, p[2] + 20.0];
        }
        let base = m.positions.len() as u32;
        m.positions.extend(top.positions);
        m.normals.extend(top.normals);
        m.indices.extend(top.indices.iter().map(|i| i + base));
        m
    }

    #[test]
    fn a_flat_plate_lies_down_and_a_mushroom_stands_on_its_cap() {
        // Plaque debout (haute selon Z) : à plat, plus rien à soutenir et bien plus basse.
        let plate = block([40.0, 2.0, 30.0]);
        let s = suggest(&plate, UpAxis::Z, None, 0.1);
        let fewest = s.best.iter().find(|b| b.0 == Goal::FewestSupports).unwrap().1;
        assert!(fewest.support < 1.0, "{fewest:?}");
        assert!(fewest.down.y.abs() > 0.99, "{fewest:?}");
        let fastest = s.best.iter().find(|b| b.0 == Goal::Fastest).unwrap().1;
        assert!((fastest.height - 2.0).abs() < 0.05, "{fastest:?}");
        assert_eq!(fastest.footprint.map(|v| v.round()), [40.0, 30.0]);

        // Champignon : le chapeau déborde de 15 mm tout autour ; retourné, il porte tout.
        let m = mushroom();
        let s = suggest(&m, UpAxis::Z, None, 0.1);
        assert!(s.current.support > 1000.0, "{:?}", s.current);
        let fewest = s.best.iter().find(|b| b.0 == Goal::FewestSupports).unwrap().1;
        assert!(fewest.down.z > 0.99, "{fewest:?}");
        // Reste le dessus du pied, collé sous le chapeau (deux blocs qui se touchent)
        assert!(fewest.support < 150.0, "{fewest:?}");
    }

    #[test]
    fn the_clean_side_gets_no_supports() {
        let plate = block([40.0, 2.0, 30.0]);
        // Garder propre la face +Y : il faut la tourner vers le haut, donc -Y en bas.
        let s = suggest(&plate, UpAxis::Z, Some(Vec3::Y), 0.1);
        let clean = s.best.iter().find(|b| b.0 == Goal::CleanSide).unwrap().1;
        assert!(clean.visible < 1.0, "{clean:?}");
        assert!(clean.down.dot(-Vec3::Y) > 0.9, "{clean:?}");
    }

    #[test]
    fn applying_a_pose_keeps_the_part_and_lays_it_down() {
        let plate = block([40.0, 2.0, 30.0]);
        let s = suggest(&plate, UpAxis::Z, None, 0.1);
        let pose = s.best.iter().find(|b| b.0 == Goal::Fastest).unwrap().1;
        let laid = apply(&plate, &pose, UpAxis::Z);
        let (a, b) = (plate.stats(), laid.stats());
        assert!((a.volume - b.volume).abs() < 1e-3);
        let size = b.max - b.min;
        assert!((size.z - 2.0).abs() < 1e-3, "{size}");
        assert!((size.x - 40.0).abs() < 1e-3, "{size}");
        // Même bas, même centre au sol
        assert!((b.min.z - a.min.z).abs() < 1e-4);
        assert!(((a.min + a.max) * 0.5 - (b.min + b.max) * 0.5).truncate().length() < 1e-3);
        // Toujours fermé et bien orienté
        assert!(laid.stats().volume > 0.0);
    }
}
