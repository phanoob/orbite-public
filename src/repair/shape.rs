//! Écart de forme entre deux surfaces, mesuré sur la vraie surface : le nombre de défauts
//! dit si un modèle est valide, pas s'il ressemble encore à l'original.

use crate::bvh::Bvh;
use crate::mesh::Mesh;
use glam::{DVec3, Vec3};

const SAMPLES: usize = 200_000;

/// Au-delà de cette part de la taille de l'original, une surface n'est plus au même endroit.
const FAR: f64 = 1e-3;
/// Part de surface inventée ou perdue à partir de laquelle le verdict le dit.
const NOTABLE: f64 = 0.01;

/// Finesse de référence : un écart se juge à la taille du détail d'une surface de ce nombre de faces.
const REFERENCE_TRIANGLES: usize = 200_000;

/// La forme à respecter pendant toute la réparation : le fichier reçu, et l'écart qu'aucune étape ne
/// peut dépasser. Chaque étape qui touche la forme se mesure à lui, pas à l'étape d'avant : des écarts
/// tolérés un à un s'additionneraient d'étape en étape.
#[derive(Clone, Copy)]
pub(super) struct Reference<'a> {
    pub original: &'a Mesh,
    pub tolerance: f64,
}

impl<'a> Reference<'a> {
    pub fn of(original: &'a Mesh) -> Self {
        Self { original, tolerance: tolerance(original) }
    }

    pub fn gap(&self, mesh: &Mesh) -> f64 {
        deviation(self.original, mesh).worst()
    }

    pub fn keeps(&self, mesh: &Mesh) -> bool {
        self.gap(mesh) <= self.tolerance
    }

    /// L'écart que `mesh` aura encore au moins une fois chacun de ses sommets déplacé d'au plus `reach`,
    /// sans changer ses faces. Le centre de chaque face bouge d'au plus `reach`, sa distance à l'original
    /// aussi. Un point de l'original se rapproche du résultat d'au plus `reach` ; s'il en est plus loin,
    /// la surface ne passe jamais sur lui en bougeant et il reste du même côté, enfermé ou non. Chaque
    /// distance baisse donc d'au plus `reach`, et leur rang 99,9 % aussi. La marge couvre le seuil sous
    /// lequel l'enfermement n'est pas cherché, qui suit la taille du résultat, et les arrondis.
    pub fn least_gap_after_moves(&self, mesh: &Mesh, reach: f64) -> f64 {
        let (low, high) = mesh.positions.iter().fold((Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)), |(low, high), p| (low.min(Vec3::from(*p)), high.max(Vec3::from(*p))));
        let size = if mesh.positions.is_empty() { 0.0 } else { f64::from((high - low).length()) };
        (self.gap(mesh) - reach - size * 1e-3).max(0.0)
    }
}

/// Écart toléré, le même pour toutes les étapes : deux pas de la grille qui retracerait le fichier
/// avec `REFERENCE_TRIANGLES` faces. Il suit la taille du détail plutôt que celle de la boîte
/// englobante : une planche longue et mince n'a pas droit à un écart d'un centième de sa longueur.
pub(super) fn tolerance(original: &Mesh) -> f64 {
    2.0 * super::volume::step_for(original, REFERENCE_TRIANGLES)
}

/// Écart dans les deux sens, dans l'unité du maillage. `added` mesure la surface apparue loin de
/// l'original, `lost` la surface d'origine disparue. Une surface d'origine enfermée dans le résultat ne compte
/// pas : elle ne se voyait pas et ne s'imprime pas (parois internes retirées).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Deviation {
    pub added: f64,
    pub added_max: f64,
    pub lost: f64,
    pub lost_max: f64,
    /// Part de la surface du résultat qui n'existait pas dans l'original (bouchages, surface
    /// retracée ailleurs) : à plus d'un millième de sa taille.
    pub invented: f64,
    /// Part de la surface visible de l'original qui n'est plus dans le résultat.
    pub gone: f64,
}

impl Deviation {
    /// Le pire écart courant, celui que 99,9 % des points ne dépassent pas : le maximum seul dépend
    /// d'un seul point, et un petit morceau retiré à la demande de l'utilisateur ne doit pas passer
    /// pour une perte de forme.
    pub fn worst(&self) -> f64 {
        self.added.max(self.lost)
    }

    /// Ce qu'il faut dire d'un résultat valide dont la forme n'est plus celle du fichier.
    pub fn caution(&self) -> Option<String> {
        let share = |x: f64| format!("{:.0} %", (x * 100.0).max(1.0));
        let what = match (self.invented >= NOTABLE, self.gone >= NOTABLE) {
            (false, false) => return None,
            (true, false) => format!("{} de la surface a été inventée (trous bouchés, parties retracées)", share(self.invented)),
            (false, true) => format!("{} de la surface d'origine a disparu", share(self.gone)),
            (true, true) => format!("{} de la surface a été inventée et {} de celle d'origine a disparu", share(self.invented), share(self.gone)),
        };
        Some(format!("Attention : {what}. Comparer avec l'original avant d'imprimer."))
    }

    pub fn summary(&self, unit_mm: f32) -> String {
        let unit = f64::from(unit_mm);
        let mut text = format!("écart de forme {:.3} mm (pointe {:.3} mm)", self.worst() * unit, self.added_max.max(self.lost_max) * unit);
        if self.invented >= NOTABLE / 20.0 {
            text += &format!(", {:.1} % de surface inventée", self.invented * 100.0);
        }
        if self.gone >= NOTABLE / 20.0 {
            text += &format!(", {:.1} % de surface d'origine perdue", self.gone * 100.0);
        }
        text
    }
}

/// Point de la surface le plus proche de chaque point, sur tous les cœurs.
pub(super) fn closest_points(surface: &Mesh, tree: &Bvh, points: &[[f32; 3]]) -> Vec<Vec3> {
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).min(32);
    let mut out = vec![Vec3::ZERO; points.len()];
    if points.is_empty() {
        return out;
    }
    let size = points.len().div_ceil(threads);
    std::thread::scope(|scope| {
        for (chunk, slots) in points.chunks(size).zip(out.chunks_mut(size)) {
            scope.spawn(move || {
                for (p, slot) in chunk.iter().zip(slots) {
                    *slot = tree.closest_point(&surface.positions, &surface.indices, Vec3::from(*p));
                }
            });
        }
    });
    out
}

/// Points d'une surface, avec le poids de chacun : environ `SAMPLES` en tout, au moins un par face
/// retenue (une face sur n quand il y en a davantage). `by_area` les répartit selon l'aire, chacun
/// pesant l'aire qu'il représente ; sinon c'est le centre de chaque face, toutes au même poids.
fn samples(mesh: &Mesh, by_area: bool) -> (Vec<[f32; 3]>, Vec<f32>) {
    let stride = mesh.triangle_count().div_ceil(SAMPLES).max(1);
    let corners = |t: &[u32]| [t[0], t[1], t[2]].map(|v| Vec3::from(mesh.positions[v as usize]).as_dvec3());
    if !by_area {
        let points: Vec<[f32; 3]> = mesh
            .indices
            .chunks_exact(3)
            .step_by(stride)
            .map(|t| {
                let [a, b, c] = [t[0], t[1], t[2]].map(|v| Vec3::from(mesh.positions[v as usize]));
                ((a + b + c) / 3.0).into()
            })
            .collect();
        let weights = vec![1.0; points.len()];
        return (points, weights);
    }
    let area = |p: [DVec3; 3]| (p[1] - p[0]).cross(p[2] - p[0]).length() / 2.0;
    let total: f64 = mesh.indices.chunks_exact(3).step_by(stride).map(|t| area(corners(t))).sum();
    let share = total / SAMPLES as f64;
    let (mut points, mut weights) = (Vec::new(), Vec::new());
    for t in mesh.indices.chunks_exact(3).step_by(stride) {
        let p = corners(t);
        let a = area(p);
        // La face est partagée en m² triangles semblables : leurs centres la couvrent régulièrement.
        // Arrondi au plus proche : un maillage régulier garde un point par face, comme le total visé.
        let m = if share > 0.0 { ((a / share).sqrt().round() as usize).clamp(1, 512) } else { 1 };
        let weight = (a / (m * m) as f64) as f32;
        let (u, v) = ((p[1] - p[0]) / m as f64, (p[2] - p[0]) / m as f64);
        for i in 0..m {
            for j in 0..m - i {
                let corner = p[0] + u * i as f64 + v * j as f64;
                points.push((corner + (u + v) / 3.0).as_vec3().into());
                weights.push(weight);
                if i + j + 1 < m {
                    points.push((corner + (u + v) * (2.0 / 3.0)).as_vec3().into());
                    weights.push(weight);
                }
            }
        }
    }
    (points, weights)
}

/// Parité des traversées d'un rayon de direction quelconque : ne dépend pas de l'orientation.
fn inside(surface: &Mesh, tree: &Bvh, p: Vec3) -> bool {
    const DIR: DVec3 = DVec3::new(0.537_7, 0.623_1, 0.568_3);
    let origin = p.as_dvec3();
    let inverse = DIR.recip();
    let mut crossings = 0usize;
    let mut stack = vec![0usize];
    while let Some(i) = stack.pop() {
        let node = &tree.nodes[i];
        let low = (Vec3::from(node.min).as_dvec3() - origin) * inverse;
        let high = (Vec3::from(node.max).as_dvec3() - origin) * inverse;
        if low.min(high).max_element() > low.max(high).min_element() || low.max(high).min_element() < 0.0 {
            continue;
        }
        if node.count == 0 {
            stack.extend([node.left_first as usize, node.left_first as usize + 1]);
            continue;
        }
        let first = node.left_first as usize;
        for &t in &tree.tris[first..first + node.count as usize] {
            let v = &surface.indices[t as usize * 3..t as usize * 3 + 3];
            let [a, b, c] = [v[0], v[1], v[2]].map(|v| Vec3::from(surface.positions[v as usize]).as_dvec3());
            let (e1, e2) = (b - a, c - a);
            let q = DIR.cross(e2);
            let det = e1.dot(q);
            if det == 0.0 {
                continue;
            }
            let r = origin - a;
            let u = r.dot(q) / det;
            let w = r.cross(e1);
            let v = DIR.dot(w) / det;
            if u >= 0.0 && v >= 0.0 && u + v <= 1.0 && e2.dot(w) / det > 0.0 {
                crossings += 1;
            }
        }
    }
    crossings % 2 == 1
}

/// De `from` vers `to` : la distance que 99,9 % des points ne dépassent pas, la plus grande, et la
/// part des points à plus de `far`, chacun compté pour son poids.
fn one_way(from: &Mesh, to: &Mesh, ignore_enclosed: bool, far: f64, by_area: bool) -> (f64, f64, f64) {
    let (points, weights) = samples(from, by_area);
    if points.is_empty() || to.indices.is_empty() {
        return (0.0, 0.0, 0.0);
    }
    let tree = Bvh::build(&to.positions, &to.indices);
    let closest = closest_points(to, &tree, &points);
    let size = (Vec3::from(tree.nodes[0].max) - Vec3::from(tree.nodes[0].min)).length();
    let mut distances: Vec<(f32, f32)> = points
        .iter()
        .zip(&closest)
        .zip(&weights)
        .map(|((p, c), weight)| {
            let distance = (Vec3::from(*p) - *c).length();
            // Tout près de la surface, la parité ne veut rien dire et l'écart est négligeable.
            (if ignore_enclosed && distance > size * 1e-4 && inside(to, &tree, Vec3::from(*p)) { 0.0 } else { distance }, *weight)
        })
        .collect();
    distances.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
    let total: f64 = distances.iter().map(|d| f64::from(d.1)).sum();
    let longest = f64::from(distances[distances.len() - 1].0);
    if total <= 0.0 {
        return (longest, longest, 0.0);
    }
    let (mut seen, mut high, mut beyond) = (0.0, None, 0.0);
    for &(distance, weight) in &distances {
        seen += f64::from(weight);
        if high.is_none() && seen >= total * 0.999 {
            high = Some(f64::from(distance));
        }
        if f64::from(distance) > far {
            beyond += f64::from(weight);
        }
    }
    if !by_area {
        // Poids égaux : le rang se lit directement, sans dépendre de l'arrondi d'une somme.
        high = Some(f64::from(distances[(distances.len() - 1) * 999 / 1000].0));
    }
    (high.unwrap_or(longest), longest, beyond / total)
}

fn measure(original: &Mesh, result: &Mesh, by_area: bool) -> Deviation {
    let (low, high) = original.positions.iter().fold((Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)), |(low, high), p| (low.min(Vec3::from(*p)), high.max(Vec3::from(*p))));
    let far = if original.positions.is_empty() { 0.0 } else { f64::from((high - low).length()) * FAR };
    let (added, added_max, invented) = one_way(result, original, false, far, by_area);
    let (lost, lost_max, gone) = one_way(original, result, true, far, by_area);
    Deviation { added, added_max, lost, lost_max, invented, gone }
}

/// L'écart qui sert de garde-fou aux étapes de la réparation, compté par face. Un trou du fichier
/// bouché par quelques grandes faces y pèse peu : ce bouchage est voulu, il ne doit pas faire
/// refuser l'étape qui le pose.
pub fn deviation(original: &Mesh, result: &Mesh) -> Deviation {
    measure(original, result, false)
}

/// L'écart annoncé à l'utilisateur, pesé par l'aire : mille petites faces n'y comptent pas plus
/// qu'une grande de même surface, et un grand bouchage plat ne passe pas inaperçu parce qu'il
/// tient en trois triangles.
pub fn change(original: &Mesh, result: &Mesh) -> Deviation {
    measure(original, result, true)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tetra(center: Vec3, size: f32) -> Mesh {
        let corners = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];
        let mut mesh = Mesh {
            positions: corners.iter().map(|c| (center + *c * size).into()).collect(),
            indices: vec![0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3],
            ..Default::default()
        };
        mesh.recompute_normals();
        mesh
    }

    fn with_inner_wall() -> Mesh {
        let mut mesh = tetra(Vec3::ZERO, 10.0);
        let inner = tetra(Vec3::splat(2.0), 1.0);
        mesh.positions.extend(inner.positions);
        mesh.normals.extend(inner.normals);
        mesh.indices.extend(inner.indices.iter().map(|i| i + 4));
        mesh
    }

    #[test]
    fn moving_each_vertex_by_at_most_reach_never_brings_the_gap_under_the_bound() {
        let original = with_inner_wall();
        let mut seed = 12345u64;
        let mut random = move || {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (seed >> 11) as f32 / (1u64 << 53) as f32 * 2.0 - 1.0
        };
        let reference = Reference::of(&original);
        let reach = 0.4;
        for shift in [0.0, 0.5, 2.0, 4.0] {
            let result = tetra(Vec3::new(shift, 0.0, 0.0), 10.0);
            let least = reference.least_gap_after_moves(&result, f64::from(reach));
            if shift >= 2.0 {
                assert!(least > 0.2, "{shift} : {least}");
            }
            for _ in 0..200 {
                let mut moved = result.clone();
                for p in &mut moved.positions {
                    let step = Vec3::new(random(), random(), random()).clamp_length_max(1.0) * reach;
                    *p = (Vec3::from(*p) + step).into();
                }
                moved.recompute_normals();
                assert!(reference.gap(&moved) >= least, "{shift} : {} < {least}", reference.gap(&moved));
            }
        }
    }

    #[test]
    fn identical_surfaces_have_no_gap() {
        assert!(deviation(&tetra(Vec3::ZERO, 10.0), &tetra(Vec3::ZERO, 10.0)).worst() < 1e-5);
    }

    #[test]
    fn a_vanished_outside_surface_counts_but_an_enclosed_wall_does_not() {
        let solid = tetra(Vec3::ZERO, 10.0);
        let hidden = deviation(&with_inner_wall(), &solid);
        assert!(hidden.lost < 1e-5, "{hidden:?}");
        let smaller = deviation(&solid, &tetra(Vec3::ZERO, 5.0));
        assert!(smaller.lost > 1.0, "{smaller:?}");
    }

    #[test]
    fn two_large_faces_weigh_as_much_as_the_thousand_small_ones_beside_them() {
        // Une plaque finement maillée, et un grand bouchage de même surface, loin d'elle, en deux
        // triangles : compté par face, il pèserait deux millièmes et passerait inaperçu.
        let mut fine = Mesh::default();
        const N: u32 = 24;
        for j in 0..=N {
            for i in 0..=N {
                fine.positions.push([i as f32 * 10.0 / N as f32, j as f32 * 10.0 / N as f32, 0.0]);
            }
        }
        for j in 0..N {
            for i in 0..N {
                let a = j * (N + 1) + i;
                fine.indices.extend([a, a + 1, a + N + 2, a, a + N + 2, a + N + 1]);
            }
        }
        fine.recompute_normals();
        let mut result = fine.clone();
        let offset = result.positions.len() as u32;
        result.positions.extend([[0., 0., 5.], [10., 0., 5.], [10., 10., 5.], [0., 10., 5.]]);
        result.indices.extend([0, 1, 2, 0, 2, 3].map(|i| i + offset));
        result.recompute_normals();
        assert!(deviation(&fine, &result).invented < 0.01);
        let shape = change(&fine, &result);
        assert!((shape.invented - 0.5).abs() < 0.02, "{shape:?}");
        assert!(shape.added > 4.9, "{shape:?}");
        assert!(shape.gone == 0.0 && shape.lost < 1e-5, "{shape:?}");
        assert!(shape.caution().is_some_and(|c| c.contains("50 %")), "{:?}", shape.caution());
        assert!(change(&fine, &fine).caution().is_none());
    }

    #[test]
    fn a_new_surface_away_from_the_original_counts() {
        let invented = deviation(&tetra(Vec3::ZERO, 10.0), &with_inner_wall());
        assert!(invented.added_max > 1.0, "{invented:?}");
    }
}
