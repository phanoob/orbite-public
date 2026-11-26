//! Épaisseur de matière sous la surface, pour repérer avant d'imprimer les parois trop fines.
//!
//! Depuis le centre de chaque face, quelques rayons partent vers l'intérieur (un droit, quatre en cône autour)
//! jusqu'à la paroi d'en face ; l'épaisseur est la médiane de leurs longueurs ramenées sur la
//! normale. Un rayon qui ressort par une face tournée vers lui (modèle ouvert ou retourné) ne compte pas.

use crate::bvh::{Bvh, Node};
use crate::mesh::Mesh;
use glam::{DVec3, Vec3};

/// Demi-angle du cône de rayons.
const CONE_DEG: f64 = 20.0;
/// Au-delà, l'épaisseur n'intéresse plus : les rayons s'arrêtent là (en mm).
pub const REACH_MM: f64 = 25.0;

/// Épaisseur mesurée au centre de chaque face, et reportée sur les sommets (la plus fine des faces
/// voisines), en unités du maillage ; `None` quand aucun rayon ne trouve la paroi d'en face, ou
/// qu'elle est plus loin que `reach`.
#[derive(Clone, Debug, Default)]
pub struct Thickness {
    pub faces: Vec<Option<f32>>,
    pub vertices: Vec<Option<f32>>,
}

/// Mesure au centre des faces : un maillage aux grandes faces plates (pièce technique) n'a de
/// sommets qu'aux arêtes, où les rayons partent en biais.
pub fn measure(mesh: &Mesh, reach: f64) -> Thickness {
    let triangles = mesh.indices.len() / 3;
    if triangles == 0 {
        return Thickness { faces: Vec::new(), vertices: vec![None; mesh.positions.len()] };
    }
    let tree = Bvh::build(&mesh.positions, &mesh.indices);
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).min(32);
    let size = triangles.div_ceil(threads).max(1);
    let faces: Vec<Option<f32>> = std::thread::scope(|scope| {
        let handles: Vec<_> = mesh
            .indices
            .chunks(size * 3)
            .map(|chunk| {
                let tree = &tree;
                scope.spawn(move || {
                    chunk
                        .chunks_exact(3)
                        .map(|t| {
                            let [a, b, c] = [t[0], t[1], t[2]].map(|v| Vec3::from(mesh.positions[v as usize]).as_dvec3());
                            let n = (b - a).cross(c - a);
                            at(tree, mesh, (a + b + c) / 3.0, n, reach).map(|t| t as f32)
                        })
                        .collect::<Vec<_>>()
                })
            })
            .collect();
        handles.into_iter().flat_map(|h| h.join().unwrap()).collect()
    });
    let mut vertices: Vec<Option<f32>> = vec![None; mesh.positions.len()];
    for (t, &value) in mesh.indices.chunks_exact(3).zip(&faces) {
        let Some(value) = value else { continue };
        for &v in t {
            let slot = &mut vertices[v as usize];
            *slot = Some(slot.map_or(value, |old| old.min(value)));
        }
    }
    Thickness { faces, vertices }
}

/// Épaisseur sous le point `p` de normale extérieure `n`.
pub fn at(tree: &Bvh, mesh: &Mesh, p: DVec3, n: DVec3, reach: f64) -> Option<f64> {
    let n = n.try_normalize()?;
    // n : normale extérieure de la face de départ
    let inward = -n;
    let (t, b) = inward.any_orthonormal_pair();
    let (sin, cos) = CONE_DEG.to_radians().sin_cos();
    // Pas de départ : assez pour ne pas toucher les faces du sommet lui-même, ni les plis du
    // maillage (petits triangles retournés) qui donneraient une paroi de zéro.
    let start = (1e-6 * (1.0 + p.abs().max_element())).max(reach * 1e-3);
    let mut found: Vec<f64> = [inward, inward * cos + t * sin, inward * cos - t * sin, inward * cos + b * sin, inward * cos - b * sin]
        .into_iter()
        .enumerate()
        .filter_map(|(k, d)| {
            let along = if k == 0 { 1.0 } else { cos };
            cast(tree, mesh, p, n, d, start, reach / along).map(|hit| hit * along)
        })
        .collect();
    if found.is_empty() {
        return None;
    }
    found.sort_by(f64::total_cmp);
    Some(found[(found.len() - 1) / 2])
}

/// Distance jusqu'à la première face, si c'est bien la paroi d'en face : vue de l'intérieur, et
/// tournée à l'opposé de la face de départ `n`. Un rayon qui ressort par une face voisine (au fond
/// d'un creux) ou qui rencontre une face de l'extérieur ne donne pas de réponse.
fn cast(tree: &Bvh, mesh: &Mesh, o: DVec3, n: DVec3, d: DVec3, start: f64, reach: f64) -> Option<f64> {
    let mut best: Option<(f64, DVec3)> = None;
    let mut limit = reach;
    let mut stack = vec![0usize];
    while let Some(index) = stack.pop() {
        let node = &tree.nodes[index];
        if !box_hit(o, d, node, limit) {
            continue;
        }
        if node.count > 0 {
            for &tri in &tree.tris[node.left_first as usize..(node.left_first + node.count) as usize] {
                let t = &mesh.indices[tri as usize * 3..tri as usize * 3 + 3];
                let p = [t[0], t[1], t[2]].map(|v| Vec3::from(mesh.positions[v as usize]).as_dvec3());
                if let Some(distance) = ray_triangle(o, d, p)
                    && distance > start
                    && distance < limit
                {
                    best = Some((distance, (p[1] - p[0]).cross(p[2] - p[0])));
                    limit = distance;
                }
            }
        } else {
            stack.extend([node.left_first as usize, node.left_first as usize + 1]);
        }
    }
    let (distance, normal) = best?;
    let normal = normal.try_normalize()?;
    (normal.dot(d) > 0.0 && normal.dot(n) < 0.1).then_some(distance)
}

pub(crate) fn ray_triangle(origin: DVec3, direction: DVec3, p: [DVec3; 3]) -> Option<f64> {
    let (a, b) = (p[1] - p[0], p[2] - p[0]);
    let h = direction.cross(b);
    let det = a.dot(h);
    if det.abs() <= a.length() * b.length() * 1e-12 {
        return None;
    }
    let s = origin - p[0];
    let u = s.dot(h) / det;
    let q = s.cross(a);
    let v = direction.dot(q) / det;
    let t = b.dot(q) / det;
    (u >= -1e-9 && v >= -1e-9 && u + v <= 1.0 + 1e-9).then_some(t)
}

pub(crate) fn box_hit(o: DVec3, d: DVec3, n: &Node, limit: f64) -> bool {
    let (mut lo, mut hi) = (0.0f64, limit);
    for k in 0..3 {
        let (a, b) = (f64::from(n.min[k]), f64::from(n.max[k]));
        if d[k].abs() < 1e-30 {
            if o[k] < a || o[k] > b {
                return false;
            }
        } else {
            let (a, b) = ((a - o[k]) / d[k], (b - o[k]) / d[k]);
            lo = lo.max(a.min(b));
            hi = hi.min(a.max(b));
            if lo > hi {
                return false;
            }
        }
    }
    true
}

/// Rouge sous l'épaisseur minimale, puis orange, jaune et vert au double ; gris là où on ne sait pas.
pub fn color(thickness: Option<f32>, min: f32) -> [u8; 4] {
    let Some(t) = thickness else { return [150, 150, 155, 255] };
    if t < min {
        return [215, 45, 40, 255];
    }
    let k = ((t / min - 1.0).clamp(0.0, 1.0)).powf(0.8);
    let stops: [[f32; 3]; 3] = [[245.0, 140.0, 35.0], [235.0, 210.0, 60.0], [80.0, 175.0, 95.0]];
    let (a, b, f) = if k < 0.5 { (stops[0], stops[1], k * 2.0) } else { (stops[1], stops[2], k * 2.0 - 1.0) };
    let c = [0, 1, 2].map(|i| (a[i] + (b[i] - a[i]) * f).round() as u8);
    [c[0], c[1], c[2], 255]
}

/// Le maillage à afficher : les couleurs de l'épaisseur, sans texture.
pub fn display_mesh(mesh: &Mesh, thickness: &Thickness, min: f32) -> Mesh {
    let mut out = mesh.clone();
    out.colors = Some(thickness.vertices.iter().map(|&t| color(t, min)).collect());
    out.textures.clear();
    out.parts.clear();
    out.uvs = None;
    out
}

/// Ce que montre la carte, pour le bilan.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Summary {
    /// Part de la surface sous l'épaisseur minimale, de 0 à 1.
    pub thin_share: f64,
    /// Aire concernée, en unités².
    pub thin_area: f64,
    /// Paroi la plus fine trouvée, en unités.
    pub thinnest: Option<f32>,
    /// Part de la surface dont l'épaisseur n'a pas pu être lue.
    pub unknown_share: f64,
}

pub fn summary(mesh: &Mesh, thickness: &Thickness, min: f32) -> Summary {
    let (mut total, mut thin, mut unknown) = (0.0, 0.0, 0.0);
    for (t, value) in mesh.indices.chunks_exact(3).zip(&thickness.faces) {
        let [a, b, c] = [t[0], t[1], t[2]].map(|v| Vec3::from(mesh.positions[v as usize]).as_dvec3());
        let area = (b - a).cross(c - a).length() * 0.5;
        total += area;
        match value {
            None => unknown += area,
            Some(v) if *v < min => thin += area,
            Some(_) => {}
        }
    }
    let share = |x: f64| if total > 0.0 { x / total } else { 0.0 };
    Summary {
        thin_share: share(thin),
        thin_area: thin,
        thinnest: thickness.faces.iter().flatten().copied().reduce(f32::min),
        unknown_share: share(unknown),
    }
}

/// Les endroits les plus fins, chacun à au moins `apart` des autres : (point, épaisseur).
pub fn spots(mesh: &Mesh, thickness: &Thickness, min: f32, apart: f32, count: usize) -> Vec<(Vec3, f32)> {
    let mut thin: Vec<(usize, f32)> = thickness.faces.iter().enumerate().filter_map(|(i, t)| t.filter(|&t| t < min).map(|t| (i, t))).collect();
    thin.sort_by(|a, b| a.1.total_cmp(&b.1));
    let mut out: Vec<(Vec3, f32)> = Vec::new();
    for (i, t) in thin {
        let p = mesh.indices[i * 3..i * 3 + 3].iter().map(|&v| Vec3::from(mesh.positions[v as usize])).sum::<Vec3>() / 3.0;
        if out.iter().all(|(q, _)| q.distance(p) >= apart) {
            out.push((p, t));
            if out.len() == count {
                break;
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Pavé fermé, faces tournées vers l'extérieur.
    fn block(size: [f32; 3]) -> Mesh {
        let [x, y, z] = size;
        let positions = vec![[0.0, 0.0, 0.0], [x, 0.0, 0.0], [x, y, 0.0], [0.0, y, 0.0], [0.0, 0.0, z], [x, 0.0, z], [x, y, z], [0.0, y, z]];
        let indices = vec![0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7];
        let mut m = Mesh { positions, indices, ..Default::default() };
        m.recompute_normals();
        m
    }

    #[test]
    fn a_plate_reads_its_own_thickness() {
        let m = block([20.0, 20.0, 1.0]);
        let tree = Bvh::build(&m.positions, &m.indices);
        let t = at(&tree, &m, DVec3::new(10.0, 10.0, 1.0), DVec3::Z, 25.0).unwrap();
        assert!((t - 1.0).abs() < 1e-6, "{t}");
        let t = at(&tree, &m, DVec3::new(10.0, 0.0, 0.5), -DVec3::Y, 25.0).unwrap();
        assert!((t - 20.0).abs() < 1e-6, "{t}");
        // Paroi d'en face hors de portée : seuls les rayons en biais trouvent le dessus et le
        // dessous, et la tranche d'une plaque fine reste fine.
        let t = at(&tree, &m, DVec3::new(10.0, 0.0, 0.5), -DVec3::Y, 5.0).unwrap();
        assert!(t < 2.0, "{t}");
        // Bloc épais vu de côté, rien à portée : pas de mesure.
        let thick = {
            let mut b = m.clone();
            for p in &mut b.positions {
                p[2] *= 30.0;
            }
            b
        };
        let tree = Bvh::build(&thick.positions, &thick.indices);
        assert!(at(&tree, &thick, DVec3::new(10.0, 0.0, 15.0), -DVec3::Y, 5.0).is_none());
    }

    #[test]
    fn a_reversed_model_gives_no_thickness() {
        let mut m = block([20.0, 20.0, 1.0]);
        for t in m.indices.chunks_exact_mut(3) {
            t.swap(1, 2);
        }
        let tree = Bvh::build(&m.positions, &m.indices);
        assert!(at(&tree, &m, DVec3::new(10.0, 10.0, 1.0), DVec3::Z, 25.0).is_none());
    }

    #[test]
    fn thin_plate_is_flagged_and_colored() {
        let m = block([20.0, 20.0, 0.5]);
        let t = measure(&m, 25.0);
        // Dessus et dessous : 0,5 ; les chants mesurent la plaque dans sa largeur.
        assert!(t.faces[..4].iter().all(|t| t.is_some_and(|t| (t - 0.5).abs() < 1e-4)), "{t:?}");
        assert!(t.vertices.iter().all(|t| t.is_some_and(|t| t < 1.0)), "{t:?}");
        let s = summary(&m, &t, 0.8);
        assert!(s.thin_share > 0.9, "{s:?}");
        assert_eq!(color(Some(0.5), 0.8), [215, 45, 40, 255]);
        assert_eq!(color(Some(2.0), 0.8), [80, 175, 95, 255]);
        let shown = display_mesh(&m, &t, 0.8);
        assert!(shown.colors.unwrap().iter().all(|&c| c == [215, 45, 40, 255]));
        let s = summary(&m, &t, 0.3);
        assert!(s.thin_share < 0.01);
        assert!(spots(&m, &t, 0.8, 5.0, 3).len() >= 2);
    }

    #[test]
    fn a_ray_leaving_through_the_next_face_of_a_crease_does_not_count() {
        // Marche d'escalier : 20 × 20 × 10 surmonté de 10 × 20 × 10 ; au pied de la contremarche,
        // un rayon en biais ressort aussitôt par la contremarche, ce n'est pas une paroi fine.
        let mut m = block([20.0, 20.0, 10.0]);
        let mut step = block([10.0, 20.0, 10.0]);
        for p in &mut step.positions {
            p[2] += 10.0;
        }
        let base = m.positions.len() as u32;
        m.positions.extend(step.positions);
        m.indices.extend(step.indices.iter().map(|i| i + base));
        let tree = Bvh::build(&m.positions, &m.indices);
        // Sur le palier, tout près de la contremarche (x = 10)
        let t = at(&tree, &m, DVec3::new(10.05, 10.0, 10.0), DVec3::Z, 25.0).unwrap();
        assert!(t > 5.0, "{t}");
    }

    #[test]
    fn big_flat_faces_are_measured_at_their_center() {
        // Boîte creuse : paroi de 2 mm, faces faites de deux grands triangles chacune.
        let mut m = block([30.0, 30.0, 30.0]);
        let mut inner = block([26.0, 26.0, 26.0]);
        for p in &mut inner.positions {
            *p = [p[0] + 2.0, p[1] + 2.0, p[2] + 2.0];
        }
        inner.flip_winding();
        let base = m.positions.len() as u32;
        m.positions.extend(inner.positions);
        m.indices.extend(inner.indices.iter().map(|i| i + base));
        m.recompute_normals();
        let t = measure(&m, 25.0);
        assert!(t.faces.iter().all(|t| t.is_some_and(|t| (t - 2.0).abs() < 0.05)), "{:?}", t.faces);
        assert!(t.vertices.iter().all(|t| t.is_some_and(|t| (t - 2.0).abs() < 0.05)), "{:?}", t.vertices);
        assert!(summary(&m, &t, 3.0).thin_share > 0.99);
    }
}
