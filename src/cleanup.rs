//! Nettoyage des modèles générés par IA : débris qui flottent autour, coques en double cachées
//! à l'intérieur, et doubles parois presque collées qui laissent une peau creuse impossible à imprimer.

use crate::bvh::Bvh;
use crate::mesh::Mesh;
use crate::plate;
use glam::{DVec3, Vec3};

#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct Params {
    /// Une coque séparée plus petite que cela (diagonale de sa boîte, en mm) est un débris.
    pub debris_mm: f64,
    /// Épaisseur sous laquelle une coque plate est une pellicule, et un creux sous la surface une
    /// double paroi à remplir (mm).
    pub film_mm: f64,
}

impl Default for Params {
    fn default() -> Self {
        Self { debris_mm: 1.5, film_mm: 0.2 }
    }
}

#[derive(Default)]
pub struct Cleaned {
    pub mesh: Mesh,
    pub debris: usize,
    pub films: usize,
    /// Coques entièrement dans la matière d'une autre : en double, invisibles.
    pub inner: usize,
    /// Doubles parois : creux à peine sous la surface, remplis.
    pub double_walls: usize,
    pub kept: usize,
}

impl std::fmt::Debug for Cleaned {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "débris {}, pellicules {}, cachées {}, doubles parois {}, gardées {}", self.debris, self.films, self.inner, self.double_walls, self.kept)
    }
}

impl Cleaned {
    pub fn removed(&self) -> usize {
        self.debris + self.films + self.inner + self.double_walls
    }

    pub fn summary(&self) -> String {
        let mut parts = Vec::new();
        let plural = |n: usize, one: &str, many: &str| if n == 1 { format!("1 {one}") } else { format!("{n} {many}") };
        if self.debris > 0 {
            parts.push(plural(self.debris, "débris retiré", "débris retirés"));
        }
        if self.films > 0 {
            parts.push(plural(self.films, "pellicule retirée", "pellicules retirées"));
        }
        if self.inner > 0 {
            parts.push(plural(self.inner, "coque cachée retirée", "coques cachées retirées"));
        }
        if self.double_walls > 0 {
            parts.push(plural(self.double_walls, "double paroi remplie", "doubles parois remplies"));
        }
        if parts.is_empty() { "aucun débris ni double paroi".into() } else { parts.join(", ") }
    }
}

struct Shell {
    lo: Vec3,
    hi: Vec3,
    area: f64,
    /// Volume orienté : négatif pour un creux (faces tournées vers l'intérieur).
    volume: f64,
}

/// Retire débris, pellicules, coques cachées et doubles parois. La plus grosse coque est toujours
/// gardée ; le reste du modèle n'est pas touché.
pub fn clean(mesh: &Mesh, unit_mm: f32, p: &Params) -> Cleaned {
    let unit = f64::from(unit_mm.max(1e-9));
    let (labels, boxes) = plate::shells(mesh);
    let count = boxes.len();
    if count <= 1 {
        return Cleaned { mesh: mesh.clone(), kept: count, ..Default::default() };
    }
    let mut tris: Vec<Vec<u32>> = vec![Vec::new(); count];
    for (t, &k) in mesh.indices.chunks_exact(3).zip(&labels) {
        tris[k as usize].extend_from_slice(t);
    }
    let pos = |v: u32| Vec3::from(mesh.positions[v as usize]).as_dvec3();
    let shells: Vec<Shell> = (0..count)
        .map(|k| {
            let (lo, hi) = boxes[k];
            let c = ((lo + hi) / 2.0).as_dvec3();
            let (mut area, mut volume) = (0.0, 0.0);
            for t in tris[k].chunks_exact(3) {
                let (a, b, d) = (pos(t[0]) - c, pos(t[1]) - c, pos(t[2]) - c);
                let n = (b - a).cross(d - a);
                area += n.length() / 2.0;
                volume += a.dot(b.cross(d)) / 6.0;
            }
            Shell { lo, hi, area, volume }
        })
        .collect();
    let main = (0..count).max_by(|&a, &b| shells[a].volume.abs().total_cmp(&shells[b].volume.abs())).unwrap_or(0);
    let mut gone = vec![false; count];
    let mut out = Cleaned::default();
    for (k, s) in shells.iter().enumerate() {
        if k == main {
            continue;
        }
        let size = f64::from((s.hi - s.lo).length()) * unit;
        if size < p.debris_mm {
            gone[k] = true;
            out.debris += 1;
        } else if 2.0 * s.volume.abs() / s.area.max(1e-30) * unit < p.film_mm {
            gone[k] = true;
            out.films += 1;
        }
    }
    // Coques dans le volume d'une autre : on cherche la plus petite qui l'enferme.
    let mut trees: Vec<Option<Bvh>> = (0..count).map(|_| None).collect();
    for k in 0..count {
        if gone[k] || k == main {
            continue;
        }
        let s = &shells[k];
        let container = (0..count)
            .filter(|&j| j != k && !gone[j] && shells[j].volume > 0.0)
            .filter(|&j| shells[j].lo.cmple(s.lo).all() && shells[j].hi.cmpge(s.hi).all())
            .filter(|&j| shells[j].volume.abs() > s.volume.abs())
            .filter(|&j| enclosed(mesh, &tris, &mut trees, k, j))
            .min_by(|&a, &b| shells[a].volume.total_cmp(&shells[b].volume));
        let Some(j) = container else { continue };
        if s.volume > 0.0 {
            // De la matière dans la matière : en double.
            gone[k] = true;
            out.inner += 1;
        } else {
            // Un creux : voulu (évidage) si la paroi autour est épaisse, sinon double paroi.
            let tree = trees[j].get_or_insert_with(|| Bvh::build(&mesh.positions, &tris[j]));
            let mut gaps: Vec<f64> = tris[k]
                .iter()
                .step_by((tris[k].len() / 200).max(1))
                .map(|&v| {
                    let q = Vec3::from(mesh.positions[v as usize]);
                    f64::from(tree.closest_point(&mesh.positions, &tris[j], q).distance(q))
                })
                .collect();
            gaps.sort_by(f64::total_cmp);
            let typical = gaps.get(gaps.len() * 3 / 4).copied().unwrap_or(f64::INFINITY);
            if typical * unit < p.film_mm {
                gone[k] = true;
                out.double_walls += 1;
            }
        }
    }
    out.kept = gone.iter().filter(|g| !**g).count();
    if out.removed() == 0 {
        out.mesh = mesh.clone();
        return out;
    }
    let keep: Vec<u32> = labels.iter().map(|&k| u32::from(gone[k as usize])).collect();
    out.mesh = plate::extract(mesh, &keep, 0);
    out
}

/// La coque `a` est-elle entièrement dans le volume de `b` ? Parité des traversées de rayons sur
/// quelques sommets, dans trois directions à la majorité.
fn enclosed(mesh: &Mesh, tris: &[Vec<u32>], trees: &mut [Option<Bvh>], a: usize, b: usize) -> bool {
    const SAMPLES: usize = 24;
    let tree = trees[b].get_or_insert_with(|| Bvh::build(&mesh.positions, &tris[b]));
    let step = (tris[a].len() / SAMPLES).max(1);
    let (mut tested, mut inside) = (0usize, 0usize);
    for &v in tris[a].iter().step_by(step) {
        let p = Vec3::from(mesh.positions[v as usize]).as_dvec3();
        tested += 1;
        let odd = [DVec3::new(0.5377, 0.6123, 0.5794), DVec3::new(-0.3117, 0.7219, -0.6177), DVec3::new(0.8291, -0.4107, 0.3793)]
            .into_iter()
            .filter(|d| crossings(tree, &mesh.positions, &tris[b], p, d.normalize()) % 2 == 1)
            .count();
        if odd >= 2 {
            inside += 1;
        }
    }
    tested > 0 && inside * 10 >= tested * 9
}

/// Surfaces traversées par la demi-droite `o + t d` : un rayon qui passe sur une arête commune
/// touche deux triangles au même endroit, compté une fois.
fn crossings(tree: &Bvh, positions: &[[f32; 3]], indices: &[u32], o: DVec3, d: DVec3) -> usize {
    let mut hits = Vec::new();
    let mut stack = vec![0usize];
    while let Some(index) = stack.pop() {
        let node = &tree.nodes[index];
        if !crate::thickness::box_hit(o, d, node, f64::INFINITY) {
            continue;
        }
        if node.count > 0 {
            for &tri in &tree.tris[node.left_first as usize..(node.left_first + node.count) as usize] {
                let t = &indices[tri as usize * 3..tri as usize * 3 + 3];
                let p = [t[0], t[1], t[2]].map(|v| Vec3::from(positions[v as usize]).as_dvec3());
                if let Some(t) = crate::thickness::ray_triangle(o, d, p).filter(|t| *t > 0.0) {
                    hits.push(t);
                }
            }
        } else {
            stack.extend([node.left_first as usize, node.left_first as usize + 1]);
        }
    }
    hits.sort_by(f64::total_cmp);
    let eps = 1e-7 * (1.0 + hits.last().copied().unwrap_or(0.0));
    hits.dedup_by(|a, b| (*a - *b).abs() <= eps);
    hits.len()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn block(min: [f32; 3], size: [f32; 3]) -> Mesh {
        let (o, s) = (Vec3::from(min), Vec3::from(size));
        let c = |x: f32, y: f32, z: f32| (o + s * Vec3::new(x, y, z)).to_array();
        let positions = vec![c(0., 0., 0.), c(1., 0., 0.), c(1., 1., 0.), c(0., 1., 0.), c(0., 0., 1.), c(1., 0., 1.), c(1., 1., 1.), c(0., 1., 1.)];
        let indices = vec![0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7];
        let mut m = Mesh { positions, indices, ..Default::default() };
        m.recompute_normals();
        m
    }

    fn flipped(mut m: Mesh) -> Mesh {
        for t in m.indices.chunks_exact_mut(3) {
            t.swap(1, 2);
        }
        m
    }

    fn join(parts: &[Mesh]) -> Mesh {
        parts[1..].iter().fold(parts[0].clone(), |acc, m| plate::combine(&acc, m))
    }

    #[test]
    fn floating_debris_and_films_are_removed_but_real_parts_stay() {
        let body = block([0.0; 3], [40.0, 40.0, 40.0]);
        let crumb = block([60.0, 0.0, 0.0], [0.3, 0.3, 0.3]);
        let film = block([60.0, 20.0, 0.0], [10.0, 10.0, 0.05]);
        let base = block([60.0, 40.0, 0.0], [10.0, 10.0, 3.0]);
        let m = join(&[body, crumb, film, base]);
        let out = clean(&m, 1.0, &Params::default());
        assert_eq!((out.debris, out.films, out.inner, out.double_walls, out.kept), (1, 1, 0, 0, 2), "{out:?}");
        assert_eq!(out.mesh.indices.len(), 2 * 36);
    }

    #[test]
    fn a_hidden_copy_and_a_thin_double_wall_go_but_a_real_hollow_stays() {
        let body = block([0.0; 3], [40.0, 40.0, 40.0]);
        // Copie cachée dans la matière
        let copy = block([5.0; 3], [5.0, 5.0, 5.0]);
        let m = join(&[body.clone(), copy]);
        let out = clean(&m, 1.0, &Params::default());
        assert_eq!((out.inner, out.kept), (1, 1), "{out:?}");

        // Peau creuse : creux à 0,05 mm sous la surface
        let skin = flipped(block([0.05; 3], [39.9, 39.9, 39.9]));
        let out = clean(&join(&[body.clone(), skin]), 1.0, &Params::default());
        assert_eq!((out.double_walls, out.kept), (1, 1), "{out:?}");
        assert!((out.mesh.stats().volume - 64000.0).abs() < 1.0);

        // Évidage voulu, paroi de 2 mm
        let hollow = flipped(block([2.0; 3], [36.0, 36.0, 36.0]));
        let out = clean(&join(&[body, hollow]), 1.0, &Params::default());
        assert_eq!((out.removed(), out.kept), (0, 2), "{out:?}");
    }

    #[test]
    fn sizes_follow_the_file_unit() {
        // Fichier en cm : une coque de 0,05 unité de côté fait moins de 1 mm, c'est un débris.
        let m = join(&[block([0.0; 3], [4.0, 4.0, 4.0]), block([6.0, 0.0, 0.0], [0.05, 0.05, 0.05])]);
        assert_eq!(clean(&m, 10.0, &Params::default()).debris, 1);
        assert_eq!(clean(&m, 100.0, &Params::default()).debris, 0);
    }
}
