//! Sélection, visibilité et extraction des composantes connexes.

use crate::mesh::{FxHasher, Mesh};
use glam::{DVec3, Vec3};
use std::collections::HashMap;
use std::hash::BuildHasherDefault;

#[derive(Default)]
pub struct Components {
    labels: Vec<u32>,
    pub pieces: Vec<Piece>,
    bvh: Option<crate::bvh::Bvh>,
}

pub struct Piece {
    pub triangles: usize,
    pub color: [u8; 4],
    pub min: Vec3,
    pub max: Vec3,
}

pub struct Hit {
    pub piece: usize,
    pub triangle: usize,
    pub point: Vec3,
}

/// État d'affichage uniquement : masquer ou isoler n'est pas une retouche.
#[derive(Clone, Default, PartialEq)]
pub struct View {
    pub selected: Option<usize>,
    pub visible: Vec<bool>,
    /// Morceau montré ailleurs qu'à sa place, en attendant d'être uni au reste.
    pub moved: Option<(usize, Vec3)>,
}

impl View {
    pub fn new(count: usize) -> Self {
        Self {
            selected: None,
            visible: vec![true; count],
            moved: None,
        }
    }
    pub fn is_visible(&self, piece: usize) -> bool {
        self.visible.get(piece).copied().unwrap_or(true)
    }
    /// Déplacement en attente d'un morceau.
    pub fn offset(&self, piece: usize) -> Vec3 {
        self.moved.filter(|m| m.0 == piece).map_or(Vec3::ZERO, |m| m.1)
    }
    pub fn show_all(&mut self) {
        self.visible.fill(true);
    }
    pub fn set_visible(&mut self, piece: usize, visible: bool) {
        if piece < self.visible.len()
            && (visible || self.visible.iter().filter(|&&v| v).count() > 1)
        {
            self.visible[piece] = visible;
        }
    }
    pub fn isolate(&mut self, piece: usize) {
        if piece < self.visible.len() {
            self.visible.fill(false);
            self.visible[piece] = true;
            self.selected = Some(piece);
        }
    }
}

impl Components {
    /// `sources` associe chaque triangle analysé à son triangle d'origine. Les
    /// faces ignorées au contrôle reprennent la couleur de leur voisinage soudé.
    pub fn from_partition(
        mesh: &Mesh,
        welded: &[u32],
        sources: &[u32],
        shells: &[u32],
        count: usize,
    ) -> Self {
        if count == 0 {
            return Self::default();
        }
        let mut labels = vec![u32::MAX; mesh.triangle_count()];
        let mut owner = vec![u32::MAX; mesh.positions.len()];
        for (&source, &shell) in sources.iter().zip(shells) {
            labels[source as usize] = shell;
            for &v in &mesh.indices[source as usize * 3..source as usize * 3 + 3] {
                owner[welded[v as usize] as usize] = shell;
            }
        }
        for (i, t) in mesh.indices.as_chunks::<3>().0.iter().enumerate() {
            if labels[i] == u32::MAX {
                let nearby = t.map(|v| owner[welded[v as usize] as usize]);
                labels[i] = if nearby[1] == nearby[2] && nearby[1] != u32::MAX {
                    nearby[1]
                } else {
                    nearby.into_iter().find(|&v| v != u32::MAX).unwrap_or(0)
                };
            }
        }
        let mut area = vec![0.0f64; count];
        let mut triangles = vec![0usize; count];
        let mut min = vec![Vec3::splat(f32::INFINITY); count];
        let mut max = vec![Vec3::splat(f32::NEG_INFINITY); count];
        for (t, &label) in mesh.indices.as_chunks::<3>().0.iter().zip(&labels) {
            let [a, b, c] = t.map(|v| Vec3::from(mesh.positions[v as usize]).as_dvec3());
            area[label as usize] += (b - a).cross(c - a).length();
            triangles[label as usize] += 1;
            for &v in t {
                let p = Vec3::from(mesh.positions[v as usize]);
                min[label as usize] = min[label as usize].min(p);
                max[label as usize] = max[label as usize].max(p);
            }
        }
        let mut order: Vec<usize> = (0..count).collect();
        order.sort_by(|&a, &b| area[b].total_cmp(&area[a]).then(a.cmp(&b)));
        let mut rank = vec![0u32; count];
        let pieces = order
            .iter()
            .enumerate()
            .map(|(i, &old)| {
                rank[old] = i as u32;
                Piece {
                    triangles: triangles[old],
                    color: color(i),
                    min: min[old],
                    max: max[old],
                }
            })
            .collect();
        for label in &mut labels {
            *label = rank[*label as usize];
        }
        Self {
            labels,
            pieces,
            bvh: None,
        }
    }

    pub(crate) fn set_bvh(&mut self, tree: crate::bvh::Bvh) {
        self.bvh = Some(tree);
    }

    pub fn bounds(&self, piece: usize) -> Option<(Vec3, Vec3)> {
        let p = self.pieces.get(piece)?;
        p.min.is_finite().then_some((p.min, p.max))
    }

    /// Les sommets communs à deux morceaux qui ne se touchent que par un point
    /// sont dupliqués pour éviter une interpolation entre leurs couleurs.
    #[cfg(test)]
    pub fn colored_mesh(&self, source: &Mesh) -> Mesh {
        self.display_mesh(source, &View::new(self.pieces.len()))
    }

    pub fn display_mesh(&self, source: &Mesh, view: &View) -> Mesh {
        let mut mesh = Mesh {
            faces: retained_faces(source, |t| view.is_visible(self.labels[t] as usize)),
            colors: Some(Vec::new()),
            ..Default::default()
        };
        mesh.positions.reserve(source.positions.len());
        mesh.normals.reserve(source.normals.len());
        mesh.indices.reserve(source.indices.len());
        let mut first = vec![(u32::MAX, u32::MAX); source.positions.len()];
        let mut shared: HashMap<(u32, u32), u32, BuildHasherDefault<FxHasher>> = HashMap::default();
        for (t, &label) in source.indices.as_chunks::<3>().0.iter().zip(&self.labels) {
            if !view.is_visible(label as usize) {
                continue;
            }
            for &v in t {
                let entry = first[v as usize];
                let existing = if entry.0 == label {
                    Some(entry.1)
                } else if entry.0 == u32::MAX {
                    None
                } else {
                    shared.get(&(v, label)).copied()
                };
                let i = existing.unwrap_or_else(|| {
                    let i = mesh.positions.len() as u32;
                    let p = source.positions[v as usize];
                    mesh.positions.push(match view.moved {
                        Some((piece, by)) if piece == label as usize => (Vec3::from(p) + by).to_array(),
                        _ => p,
                    });
                    mesh.normals.push(source.normals[v as usize]);
                    mesh.colors
                        .as_mut()
                        .unwrap()
                        .push(if view.selected == Some(label as usize) {
                            [255, 225, 100, 255]
                        } else {
                            self.pieces[label as usize].color
                        });
                    if entry.0 == u32::MAX {
                        first[v as usize] = (label, i);
                    } else {
                        shared.insert((v, label), i);
                    }
                    i
                });
                mesh.indices.push(i);
            }
        }
        mesh
    }

    /// Copie compacte avec attributs d'origine, matières réindexées et quads gardés.
    /// `keep = false` retire le morceau ; les coordonnées ne sont pas recentrées.
    pub fn extract(&self, source: &Mesh, piece: usize, keep: bool) -> Mesh {
        self.retained(source, |label| (label == piece) == keep)
    }

    /// Copie compacte sans les morceaux choisis.
    pub fn without(&self, source: &Mesh, drop: impl Fn(usize) -> bool) -> Mesh {
        let dropped: Vec<bool> = (0..self.pieces.len()).map(drop).collect();
        self.retained(source, |label| !dropped[label])
    }

    /// Quelques triangles du morceau, répartis sur toute sa surface, pour le montrer pendant qu'on le déplace.
    pub fn sample(&self, source: &Mesh, piece: usize, count: usize) -> Vec<[Vec3; 3]> {
        let Some(p) = self.pieces.get(piece) else { return Vec::new() };
        let step = p.triangles.div_ceil(count.max(1)).max(1);
        (self.labels.iter().zip(source.indices.as_chunks::<3>().0))
            .filter(|(label, _)| **label as usize == piece)
            .step_by(step)
            .map(|(_, t)| t.map(|v| Vec3::from(source.positions[v as usize])))
            .collect()
    }

    fn retained(&self, source: &Mesh, keep: impl Fn(usize) -> bool) -> Mesh {
        let retain = |t: usize| keep(self.labels[t] as usize);
        let mut mesh = Mesh {
            colors: source.colors.as_ref().map(|_| Vec::new()),
            uvs: source.uvs.as_ref().map(|_| Vec::new()),
            faces: retained_faces(source, retain),
            ..Default::default()
        };
        let mut remap = vec![u32::MAX; source.positions.len()];
        let mut textures = vec![None; source.textures.len()];
        let mut part = 0;
        for (tri, t) in source.indices.chunks_exact(3).enumerate() {
            if !retain(tri) {
                continue;
            }
            let src_index = tri as u64 * 3;
            while part + 1 < source.parts.len()
                && src_index
                    >= u64::from(source.parts[part].first) + u64::from(source.parts[part].count)
            {
                part += 1;
            }
            let texture = source
                .parts
                .get(part)
                .filter(|p| {
                    src_index >= u64::from(p.first)
                        && src_index < u64::from(p.first) + u64::from(p.count)
                })
                .and_then(|p| p.texture)
                .map(|old| {
                    *textures[old].get_or_insert_with(|| {
                        mesh.textures.push(source.textures[old].clone());
                        mesh.textures.len() - 1
                    })
                });
            match mesh.parts.last_mut() {
                Some(p) if p.texture == texture => p.count += 3,
                _ => mesh.parts.push(crate::mesh::Part {
                    first: mesh.indices.len() as u32,
                    count: 3,
                    texture,
                }),
            }
            for &v in t {
                let next = &mut remap[v as usize];
                if *next == u32::MAX {
                    *next = mesh.positions.len() as u32;
                    mesh.positions.push(source.positions[v as usize]);
                    if let Some(n) = source.normals.get(v as usize) {
                        mesh.normals.push(*n);
                    }
                    if let (Some(dst), Some(src)) = (&mut mesh.colors, &source.colors) {
                        dst.push(src[v as usize]);
                    }
                    if let (Some(dst), Some(src)) = (&mut mesh.uvs, &source.uvs) {
                        dst.push(src[v as usize]);
                    }
                }
                mesh.indices.push(*next);
            }
        }
        mesh
    }

    /// Premier triangle visible rencontré, y compris ses faces arrière. Le rayon
    /// est dans le repère du maillage, après inversion de la projection/caméra.
    #[cfg(test)]
    pub fn pick(
        &self,
        source: &Mesh,
        view: &View,
        origin: Vec3,
        direction: Vec3,
        max_distance: f32,
    ) -> Option<usize> {
        self.hit(source, Some(view), origin, direction, max_distance)
            .map(|hit| hit.piece)
    }

    pub fn hit(
        &self,
        source: &Mesh,
        view: Option<&View>,
        origin: Vec3,
        direction: Vec3,
        max_distance: f32,
    ) -> Option<Hit> {
        let (origin, direction) = (origin.as_dvec3(), direction.as_dvec3());
        if !origin.is_finite() || !direction.is_finite() || direction.length_squared() == 0.0 {
            return None;
        }
        let mut best = (f64::from(max_distance), None);
        let mut test = |tri: usize| {
            let piece = self.labels[tri] as usize;
            if view.is_some_and(|view| !view.is_visible(piece)) {
                return;
            }
            let t = &source.indices[tri * 3..tri * 3 + 3];
            let p = [t[0], t[1], t[2]].map(|v| Vec3::from(source.positions[v as usize]).as_dvec3());
            if let Some(distance) = ray_triangle(origin, direction, p)
                && distance < best.0
            {
                best = (distance, Some(tri));
            }
        };
        if let Some(tree) = &self.bvh {
            if source.indices.is_empty() {
                return None;
            }
            let mut stack = vec![0usize];
            while let Some(index) = stack.pop() {
                let n = &tree.nodes[index];
                if !ray_box(origin, direction, n) {
                    continue;
                }
                if n.count > 0 {
                    for &tri in &tree.tris[n.left_first as usize..(n.left_first + n.count) as usize]
                    {
                        test(tri as usize);
                    }
                } else {
                    stack.extend([n.left_first as usize, n.left_first as usize + 1]);
                }
            }
        } else {
            for tri in 0..source.triangle_count() {
                test(tri);
            }
        }
        let triangle = best.1?;
        Some(Hit {
            triangle,
            piece: self.labels[triangle] as usize,
            point: (origin + direction * best.0).as_vec3(),
        })
    }
}

fn retained_faces(source: &Mesh, retain: impl Fn(usize) -> bool) -> Option<Vec<u8>> {
    source.faces.as_ref()?;
    let mut faces = Vec::new();
    for p in source.polygons() {
        let n = p.verts().len() - 2;
        let kept = (p.tri..p.tri + n).filter(|&t| retain(t)).count();
        if kept == n {
            faces.push((n + 2) as u8);
        } else {
            faces.extend(std::iter::repeat_n(3, kept));
        }
    }
    Some(faces)
}

fn ray_triangle(origin: DVec3, direction: DVec3, p: [DVec3; 3]) -> Option<f64> {
    let (a, b) = (p[1] - p[0], p[2] - p[0]);
    let h = direction.cross(b);
    let det = a.dot(h);
    if det.abs() <= a.length() * b.length() * direction.length() * 1e-12 {
        return None;
    }
    let s = origin - p[0];
    let u = s.dot(h) / det;
    let q = s.cross(a);
    let v = direction.dot(q) / det;
    let t = b.dot(q) / det;
    (u >= -1e-10 && v >= -1e-10 && u + v <= 1.0 + 1e-10 && t >= 0.0).then_some(t)
}

fn ray_box(origin: DVec3, direction: DVec3, n: &crate::bvh::Node) -> bool {
    let (mut lo, mut hi) = (0.0f64, f64::INFINITY);
    for k in 0..3 {
        let (a, b) = (f64::from(n.min[k]), f64::from(n.max[k]));
        if direction[k].abs() < 1e-30 {
            if origin[k] < a || origin[k] > b {
                return false;
            }
        } else {
            let (a, b) = (
                (a - origin[k]) / direction[k],
                (b - origin[k]) / direction[k],
            );
            lo = lo.max(a.min(b));
            hi = hi.min(a.max(b));
            if lo > hi {
                return false;
            }
        }
    }
    true
}

/// Espacement des teintes par le nombre d'or, pour garder les voisins distincts.
fn color(i: usize) -> [u8; 4] {
    let hue = (0.58 + i as f64 * 0.6180339887498949).fract() * 6.0;
    let (value, chroma) = (0.95, 0.95 * 0.68);
    let x = chroma * (1.0 - (hue % 2.0 - 1.0).abs());
    let rgb = match hue as u32 {
        0 => [chroma, x, 0.0],
        1 => [x, chroma, 0.0],
        2 => [0.0, chroma, x],
        3 => [0.0, x, chroma],
        4 => [x, 0.0, chroma],
        _ => [chroma, 0.0, x],
    };
    let mut out = [0u8; 4];
    for k in 0..3 {
        out[k] = ((rgb[k] + value - chroma) * 255.0).round() as u8;
    }
    out[3] = 255;
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::repair;

    fn two_textured_quads() -> Mesh {
        use crate::mesh::{Part, Texture};
        use std::sync::Arc;
        let mut mesh = Mesh {
            positions: vec![
                [0., 0., 0.],
                [4., 0., 0.],
                [4., 4., 0.],
                [0., 4., 0.],
                [1., 1., 2.],
                [3., 1., 2.],
                [3., 3., 2.],
                [1., 3., 2.],
            ],
            indices: vec![0, 1, 2, 0, 2, 3, 4, 5, 6, 4, 6, 7],
            faces: Some(vec![4, 4]),
            uvs: Some(vec![
                [0., 1.],
                [1., 1.],
                [1., 0.],
                [0., 0.],
                [0., 1.],
                [1., 1.],
                [1., 0.],
                [0., 0.],
            ]),
            colors: Some(vec![[30, 50, 70, 255]; 8]),
            parts: vec![
                Part {
                    first: 0,
                    count: 6,
                    texture: Some(1),
                },
                Part {
                    first: 6,
                    count: 6,
                    texture: Some(0),
                },
            ],
            textures: [[255, 0, 0, 255], [0, 255, 0, 255]]
                .into_iter()
                .map(|color| {
                    Arc::new(Texture {
                        width: 1,
                        height: 1,
                        rgba: color.to_vec(),
                        encoded: None,
                        pbr: None,
                    })
                })
                .collect(),
            ..Default::default()
        };
        mesh.recompute_normals();
        mesh
    }

    #[test]
    fn extraction_and_deletion_keep_attributes_quads_and_source_coordinates() {
        let source = two_textured_quads();
        let c = repair::inspect(&source).components;
        assert_eq!(c.pieces.len(), 2);
        for piece in 0..2 {
            let kept = c.extract(&source, piece, true);
            let removed = c.extract(&source, 1 - piece, false);
            assert_eq!(kept.positions, removed.positions);
            assert_eq!(kept.indices, removed.indices);
            assert_eq!(kept.quad_count(), 1);
            assert_eq!(kept.triangle_count(), 2);
            assert_eq!(kept.textures.len(), 1);
            assert_eq!(
                kept.parts[0],
                crate::mesh::Part {
                    first: 0,
                    count: 6,
                    texture: Some(0)
                }
            );
            assert!(std::sync::Arc::ptr_eq(
                &kept.textures[0],
                &source.textures[1 - piece]
            ));
            for (i, p) in kept.positions.iter().enumerate() {
                let old = source.positions.iter().position(|q| p == q).unwrap();
                assert_eq!(kept.normals[i], source.normals[old]);
                assert_eq!(
                    kept.uvs.as_ref().unwrap()[i],
                    source.uvs.as_ref().unwrap()[old]
                );
                assert_eq!(
                    kept.colors.as_ref().unwrap()[i],
                    source.colors.as_ref().unwrap()[old]
                );
            }
        }
        assert_eq!(source.triangle_count(), 4);
        assert_eq!(source.quad_count(), 2);
    }

    #[test]
    fn picking_chooses_nearest_visible_piece_and_isolation_changes_only_display() {
        let source = two_textured_quads();
        let c = repair::inspect(&source).components;
        let mut view = View::new(c.pieces.len());
        let origin = Vec3::new(2., 2., -2.);
        assert_eq!(
            c.pick(&source, &view, origin, Vec3::Z, f32::INFINITY),
            Some(0)
        );
        assert_eq!(c.pick(&source, &view, origin, Vec3::Z, 1.0), None);
        view.set_visible(0, false);
        assert_eq!(
            c.pick(&source, &view, origin, Vec3::Z, f32::INFINITY),
            Some(1)
        );
        assert_eq!(
            c.pick(
                &source,
                &view,
                Vec3::new(10., 10., -2.),
                Vec3::Z,
                f32::INFINITY
            ),
            None
        );
        view.isolate(1);
        view.set_visible(1, false);
        assert!(view.is_visible(1)); // Toujours au moins un morceau visible.
        let display = c.display_mesh(&source, &view);
        assert_eq!(display.quad_count(), 1);
        assert_eq!(display.triangle_count(), 2);
        assert!(
            display
                .colors
                .as_ref()
                .unwrap()
                .iter()
                .all(|&color| color == [255, 225, 100, 255])
        );
        assert_eq!(source.colors.as_ref().unwrap()[0], [30, 50, 70, 255]);
        assert_eq!(source.textures.len(), 2);
        view.show_all();
        assert_eq!(
            c.display_mesh(&source, &view).triangle_count(),
            source.triangle_count()
        );
    }

    #[test]
    fn vertex_contacts_get_uniform_separate_colors_without_changing_source() {
        let mut mesh = Mesh {
            positions: vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [-1.0, 0.0, 0.0],
                [0.0, -1.0, 0.0],
            ],
            indices: vec![0, 1, 2, 0, 3, 4],
            colors: Some(vec![[12, 34, 56, 255]; 5]),
            uvs: Some(vec![[0.2, 0.3]; 5]),
            ..Default::default()
        };
        mesh.recompute_normals();
        let before = mesh.clone();
        let inspection = repair::inspect(&mesh);
        assert_eq!(inspection.report.shells, 2);
        assert_eq!(inspection.components.pieces.len(), 2);
        let colored = inspection.components.colored_mesh(&mesh);
        assert_eq!(colored.positions.len(), 6);
        let colors = colored.colors.as_ref().unwrap();
        let a = colors[colored.indices[0] as usize];
        let b = colors[colored.indices[3] as usize];
        assert_ne!(a, b);
        for (t, source) in colored
            .indices
            .chunks_exact(3)
            .zip(mesh.indices.chunks_exact(3))
        {
            let color = colors[t[0] as usize];
            for (&v, &s) in t.iter().zip(source) {
                assert_eq!(colors[v as usize], color);
                assert_eq!(colored.positions[v as usize], mesh.positions[s as usize]);
            }
        }
        assert_eq!(mesh.positions, before.positions);
        assert_eq!(mesh.indices, before.indices);
        assert_eq!(mesh.colors, before.colors);
        assert_eq!(mesh.uvs, before.uvs);
    }

    #[test]
    fn attribute_seams_and_duplicate_faces_use_the_same_component() {
        let mut mesh = Mesh {
            positions: vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            indices: vec![0, 1, 2, 3, 4, 5, 0, 1, 2],
            ..Default::default()
        };
        mesh.recompute_normals();
        let inspection = repair::inspect(&mesh);
        assert_eq!(inspection.report.duplicate_faces, 1);
        assert_eq!(inspection.components.pieces.len(), 1);
        let colored = inspection.components.colored_mesh(&mesh);
        assert_eq!(colored.triangle_count(), mesh.triangle_count());
        assert!(colored.colors.unwrap().iter().all(|c| *c == color(0)));
    }

    #[test]
    fn palette_keeps_sixty_four_pieces_distinct() {
        let colors: std::collections::HashSet<_> = (0..64).map(color).collect();
        assert_eq!(colors.len(), 64);
        assert!(
            colors
                .iter()
                .all(|c| c[3] == 255 && c[..3].iter().all(|&v| v >= 70))
        );
    }
}
