//! Rangement des pièces sur le plateau de l'imprimante : morceaux séparés (pièces découpées,
//! modèles ajoutés) posés côte à côte, en rangées, avec des exemplaires en plus si on veut.

use crate::bvh::Bvh;
use crate::mesh::{DEFAULT_COLOR, Mesh, Part, UpAxis};
use glam::{DVec3, Quat, Vec3};
use std::collections::HashMap;

/// Combien d'exemplaires poser.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Copies {
    /// Chaque pièce ce nombre de fois.
    Each(usize),
    /// Autant de séries complètes que le plateau en prend.
    Fill,
}

/// Au-delà, « Remplir le plateau » s'arrête.
const MAX_PIECES: usize = 400;

pub struct Layout {
    pub mesh: Mesh,
    /// Pièces distinctes trouvées dans le modèle.
    pub pieces: usize,
    /// Pièces posées sur le plateau, et pièces qui n'y tiennent pas (posées à côté).
    pub placed: usize,
    pub overflow: usize,
    /// Pièces plus hautes que le volume d'impression.
    pub too_tall: usize,
}

/// Axes du plateau dans le repère du fichier : grand côté, petit côté, verticale.
fn axes(up: UpAxis) -> (Vec3, Vec3, Vec3) {
    match up {
        UpAxis::Y => (Vec3::X, Vec3::Z, Vec3::Y),
        UpAxis::Z => (Vec3::X, Vec3::Y, Vec3::Z),
    }
}

fn find(parent: &mut [u32], mut i: u32) -> u32 {
    while parent[i as usize] != i {
        parent[i as usize] = parent[parent[i as usize] as usize];
        i = parent[i as usize];
    }
    i
}

fn union(parent: &mut [u32], a: u32, b: u32) {
    let (a, b) = (find(parent, a), find(parent, b));
    if a != b {
        parent[a.max(b) as usize] = a.min(b);
    }
}

/// Numéro de pièce de chaque triangle. Les sommets confondus sont soudés ; une pièce dont une partie
/// est dans le volume d'une autre (creux d'un évidage, yeux d'une tête, coquilles qui se croisent)
/// reste avec elle. Des pièces qui se touchent seulement (modèle découpé) restent séparées.
pub fn pieces(mesh: &Mesh) -> (Vec<u32>, usize) {
    let (mut labels, boxes) = shells(mesh);
    // Regroupe les pièces imbriquées
    let count = boxes.len();
    let mut group: Vec<u32> = (0..count as u32).collect();
    if count <= 4000 {
        let mut tris: Vec<Vec<u32>> = vec![Vec::new(); count];
        for (t, &k) in mesh.indices.chunks_exact(3).zip(&labels) {
            tris[k as usize].extend_from_slice(t);
        }
        let mut trees: Vec<Option<Bvh>> = (0..count).map(|_| None).collect();
        for i in 0..count {
            for j in i + 1..count {
                let (a, b) = (boxes[i], boxes[j]);
                if (a.1.min(b.1) - a.0.max(b.0)).min_element() <= 0.0 || find(&mut group, i as u32) == find(&mut group, j as u32) {
                    continue;
                }
                if partly_inside(mesh, &tris, &mut trees, &boxes, i, j) || partly_inside(mesh, &tris, &mut trees, &boxes, j, i) {
                    union(&mut group, i as u32, j as u32);
                }
            }
        }
    }
    let mut final_id: HashMap<u32, u32> = HashMap::new();
    let remap: Vec<u32> = (0..count as u32)
        .map(|i| {
            let root = find(&mut group, i);
            let next = final_id.len() as u32;
            *final_id.entry(root).or_insert(next)
        })
        .collect();
    for l in &mut labels {
        *l = remap[*l as usize];
    }
    (labels, final_id.len())
}

/// Coques reliées par leurs triangles (sommets confondus soudés) : numéro de chaque triangle et boîte
/// de chaque coque.
pub(crate) fn shells(mesh: &Mesh) -> (Vec<u32>, Vec<(Vec3, Vec3)>) {
    let n = mesh.positions.len();
    let mut parent: Vec<u32> = (0..n as u32).collect();
    let mut seen: HashMap<[u32; 3], u32> = HashMap::with_capacity(n);
    for (i, p) in mesh.positions.iter().enumerate() {
        let key = p.map(|c| (c + 0.0).to_bits());
        let first = *seen.entry(key).or_insert(i as u32);
        union(&mut parent, first, i as u32);
    }
    for t in mesh.indices.chunks_exact(3) {
        union(&mut parent, t[0], t[1]);
        union(&mut parent, t[0], t[2]);
    }
    // Pièces brutes et leurs boîtes
    let mut id: HashMap<u32, u32> = HashMap::new();
    let mut boxes: Vec<(Vec3, Vec3)> = Vec::new();
    let mut labels: Vec<u32> = Vec::with_capacity(mesh.indices.len() / 3);
    for t in mesh.indices.chunks_exact(3) {
        let root = find(&mut parent, t[0]);
        let next = id.len() as u32;
        let k = *id.entry(root).or_insert(next);
        if k as usize == boxes.len() {
            boxes.push((Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY)));
        }
        for &v in t {
            let p = Vec3::from(mesh.positions[v as usize]);
            let b = &mut boxes[k as usize];
            *b = (b.0.min(p), b.1.max(p));
        }
        labels.push(k);
    }
    (labels, boxes)
}

/// Une partie des sommets de la pièce `a` est-elle dans le volume de la pièce `b` ? Quelques sommets
/// pris dans la boîte de `b` sont testés par la parité des traversées de rayons (trois directions, à la
/// majorité) ; un sommet posé sur la surface de `b` (pièces qui se touchent) ne compte pas.
fn partly_inside(mesh: &Mesh, tris: &[Vec<u32>], trees: &mut [Option<Bvh>], boxes: &[(Vec3, Vec3)], a: usize, b: usize) -> bool {
    const SAMPLES: usize = 48;
    let (lo, hi) = boxes[b];
    let size = (hi - lo).max_element().max(1e-9);
    let near = size * 1e-3;
    let candidates: Vec<u32> = tris[a]
        .iter()
        .copied()
        .filter(|&v| {
            let p = Vec3::from(mesh.positions[v as usize]);
            p.cmpgt(lo + near).all() && p.cmplt(hi - near).all()
        })
        .collect();
    if candidates.is_empty() {
        return false;
    }
    let tree = trees[b].get_or_insert_with(|| Bvh::build(&mesh.positions, &tris[b]));
    let step = candidates.len().div_ceil(SAMPLES).max(1);
    let (mut tested, mut inside) = (0usize, 0usize);
    for &v in candidates.iter().step_by(step) {
        let p = Vec3::from(mesh.positions[v as usize]);
        tested += 1;
        if tree.closest_point(&mesh.positions, &tris[b], p).distance(p) <= near {
            continue;
        }
        let odd = [DVec3::new(0.577, 0.577, 0.578), DVec3::new(-0.31, 0.72, -0.62), DVec3::new(0.83, -0.41, 0.38)]
            .into_iter()
            .filter(|d| crossings(tree, &mesh.positions, &tris[b], p.as_dvec3(), d.normalize()) % 2 == 1)
            .count();
        if odd >= 2 {
            inside += 1;
        }
    }
    inside >= 2.min(tested) && inside * 20 >= tested
}

/// Nombre de triangles traversés par la demi-droite `o + t d`.
pub(crate) fn crossings(tree: &Bvh, positions: &[[f32; 3]], indices: &[u32], o: DVec3, d: DVec3) -> usize {
    let mut count = 0;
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
                if crate::thickness::ray_triangle(o, d, p).is_some_and(|t| t > 0.0) {
                    count += 1;
                }
            }
        } else {
            stack.extend([node.left_first as usize, node.left_first as usize + 1]);
        }
    }
    count
}

/// Les triangles d'une pièce, avec leurs couleurs, coordonnées de texture et textures (indices
/// de textures inchangés).
pub(crate) fn extract(mesh: &Mesh, labels: &[u32], piece: u32) -> Mesh {
    let mut out = Mesh {
        colors: mesh.colors.as_ref().map(|_| Vec::new()),
        uvs: mesh.uvs.as_ref().map(|_| Vec::new()),
        ..Default::default()
    };
    let mut remap = vec![u32::MAX; mesh.positions.len()];
    let mut part = 0;
    for (tri, t) in mesh.indices.chunks_exact(3).enumerate() {
        if labels[tri] != piece {
            continue;
        }
        let at = tri as u32 * 3;
        while part + 1 < mesh.parts.len() && at >= mesh.parts[part].first + mesh.parts[part].count {
            part += 1;
        }
        let texture = mesh.parts.get(part).filter(|p| at >= p.first && at < p.first + p.count).and_then(|p| p.texture);
        match out.parts.last_mut() {
            Some(p) if p.texture == texture => p.count += 3,
            _ => out.parts.push(Part { first: out.indices.len() as u32, count: 3, texture }),
        }
        for &v in t {
            let slot = &mut remap[v as usize];
            if *slot == u32::MAX {
                *slot = out.positions.len() as u32;
                out.positions.push(mesh.positions[v as usize]);
                out.normals.push(mesh.normals.get(v as usize).copied().unwrap_or([0.0; 3]));
                if let (Some(dst), Some(src)) = (&mut out.colors, &mesh.colors) {
                    dst.push(src[v as usize]);
                }
                if let (Some(dst), Some(src)) = (&mut out.uvs, &mesh.uvs) {
                    dst.push(src[v as usize]);
                }
            }
            out.indices.push(*slot);
        }
    }
    out
}

/// Ajoute `piece` à `out`, tournée puis déplacée ; `texture_offset` décale ses indices de texture.
fn put(out: &mut Mesh, piece: &Mesh, rotation: Quat, shift: Vec3, texture_offset: usize) {
    let base = out.positions.len() as u32;
    let first = out.indices.len() as u32;
    let n = piece.positions.len();
    out.positions.extend(piece.positions.iter().map(|&p| (rotation * Vec3::from(p) + shift).to_array()));
    out.normals.extend((0..n).map(|i| piece.normals.get(i).map_or([0.0; 3], |&v| (rotation * Vec3::from(v)).to_array())));
    match (&mut out.colors, &piece.colors) {
        (Some(dst), Some(src)) => dst.extend_from_slice(src),
        (Some(dst), None) => dst.extend(std::iter::repeat_n(DEFAULT_COLOR, n)),
        (dst @ None, Some(src)) => {
            let mut c = vec![DEFAULT_COLOR; base as usize];
            c.extend_from_slice(src);
            *dst = Some(c);
        }
        (None, None) => {}
    }
    match (&mut out.uvs, &piece.uvs) {
        (Some(dst), Some(src)) => dst.extend_from_slice(src),
        (Some(dst), None) => dst.extend(std::iter::repeat_n([0.0; 2], n)),
        (dst @ None, Some(src)) => {
            let mut u = vec![[0.0; 2]; base as usize];
            u.extend_from_slice(src);
            *dst = Some(u);
        }
        (None, None) => {}
    }
    out.indices.extend(piece.indices.iter().map(|i| i + base));
    let parts: Vec<Part> = if piece.parts.is_empty() {
        vec![Part { first: 0, count: piece.indices.len() as u32, texture: None }]
    } else {
        piece.parts.clone()
    };
    for p in parts {
        let texture = p.texture.map(|t| t + texture_offset);
        match out.parts.last_mut() {
            Some(last) if last.texture == texture && last.first + last.count == first + p.first => last.count += p.count,
            _ => out.parts.push(Part { first: first + p.first, count: p.count, texture }),
        }
    }
    out.faces = None;
}

/// Réunit deux modèles en un seul maillage, sans les déplacer.
pub fn combine(a: &Mesh, b: &Mesh) -> Mesh {
    let mut out = Mesh::default();
    out.textures = a.textures.clone();
    put(&mut out, a, Quat::IDENTITY, Vec3::ZERO, 0);
    out.textures.extend(b.textures.iter().cloned());
    put(&mut out, b, Quat::IDENTITY, Vec3::ZERO, a.textures.len());
    out
}

/// Une pièce prête à poser : son maillage, son quart de tour et son emprise.
struct Item {
    piece: usize,
    rotation: Quat,
    /// Emprise sur le grand côté, le petit côté, et hauteur.
    size: Vec3,
    /// Coin bas de la boîte après rotation.
    min: Vec3,
}

/// Range les pièces du modèle sur un plateau de `plate` (unités du fichier : grand côté, petit côté,
/// hauteur), espacées de `gap`. Le plateau est centré sur l'origine, les pièces posées à hauteur 0.
pub fn arrange(mesh: &Mesh, up: UpAxis, plate: [f32; 3], gap: f32, copies: Copies) -> Layout {
    let (x, y, z) = axes(up);
    let (labels, count) = pieces(mesh);
    let parts: Vec<Mesh> = (0..count as u32).map(|k| extract(mesh, &labels, k)).collect();
    // Chaque pièce tournée pour mettre son grand côté sur le grand côté du plateau
    let quarter = Quat::from_axis_angle(z, std::f32::consts::FRAC_PI_2);
    let bounds = |m: &Mesh, r: Quat| {
        let (mut lo, mut hi) = (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY));
        for &p in &m.positions {
            let q = r * Vec3::from(p);
            let q = Vec3::new(q.dot(x), q.dot(y), q.dot(z));
            lo = lo.min(q);
            hi = hi.max(q);
        }
        (lo, hi)
    };
    let items: Vec<Item> = parts
        .iter()
        .enumerate()
        .map(|(k, m)| {
            let (lo, hi) = bounds(m, Quat::IDENTITY);
            let size = hi - lo;
            let turn = size.y > size.x + 1e-6 || (size.x > plate[0] && size.x <= plate[1] && size.y <= plate[0]);
            let rotation = if turn { quarter } else { Quat::IDENTITY };
            let (lo, hi) = if turn { bounds(m, rotation) } else { (lo, hi) };
            Item { piece: k, rotation, size: hi - lo, min: lo }
        })
        .collect();
    let series = |n: usize| -> Vec<usize> { (0..n).flat_map(|_| 0..items.len()).collect() };
    let order = match copies {
        Copies::Each(n) => series(n.max(1)),
        Copies::Fill => {
            let mut n = 1;
            while (n + 1) * items.len() <= MAX_PIECES && shelves(&items, &series(n + 1), plate, gap).1.is_empty() {
                n += 1;
            }
            series(n)
        }
    };
    let (placed, overflow) = shelves(&items, &order, plate, gap);
    // Le bloc posé est centré sur le plateau ; ce qui déborde va derrière, sur une bande à part
    let (mut lo, mut hi) = (glam::Vec2::splat(f32::INFINITY), glam::Vec2::splat(f32::NEG_INFINITY));
    for &(i, at) in &placed {
        lo = lo.min(at);
        hi = hi.max(at + items[i].size.truncate());
    }
    let center = if placed.is_empty() { glam::Vec2::ZERO } else { (lo + hi) * 0.5 };
    let behind: Vec<usize> = overflow.clone();
    let (spill, _) = shelves(&items, &behind, [plate[0], f32::INFINITY, plate[2]], gap);
    let mut out = Mesh { textures: mesh.textures.clone(), ..Default::default() };
    let mut place = |item: &Item, at: glam::Vec2| {
        let target = x * at.x + y * at.y;
        let corner = x * item.min.x + y * item.min.y + z * item.min.z;
        put(&mut out, &parts[item.piece], item.rotation, target - corner, 0);
    };
    for &(i, at) in &placed {
        place(&items[i], at - center);
    }
    let start = glam::Vec2::new(-plate[0] * 0.5, plate[1] * 0.5 + gap * 4.0);
    for &(i, at) in &spill {
        place(&items[i], start + at);
    }
    if out.normals.iter().any(|n| *n == [0.0; 3]) {
        out.recompute_normals();
    }
    Layout {
        mesh: out,
        pieces: count,
        placed: placed.len(),
        overflow: overflow.len(),
        too_tall: order.iter().filter(|&&i| items[i].size.z > plate[2]).count(),
    }
}

/// Rangées de gauche à droite puis d'avant en arrière, les plus profondes d'abord. Rend les pièces
/// posées (coin bas, en partant de 0) et celles qui ne tiennent pas.
fn shelves(items: &[Item], order: &[usize], plate: [f32; 3], gap: f32) -> (Vec<(usize, glam::Vec2)>, Vec<usize>) {
    let mut sorted: Vec<usize> = order.to_vec();
    sorted.sort_by(|&a, &b| items[b].size.y.total_cmp(&items[a].size.y).then(items[b].size.x.total_cmp(&items[a].size.x)));
    let (mut placed, mut overflow) = (Vec::new(), Vec::new());
    let (mut x, mut row, mut depth) = (0.0f32, 0.0f32, 0.0f32);
    for i in sorted {
        let s = items[i].size;
        if s.x > plate[0] || s.y > plate[1] {
            overflow.push(i);
            continue;
        }
        if x > 0.0 && x + s.x > plate[0] {
            row += depth + gap;
            x = 0.0;
            depth = 0.0;
        }
        if row + s.y > plate[1] {
            overflow.push(i);
            continue;
        }
        placed.push((i, glam::Vec2::new(x, row)));
        x += s.x + gap;
        depth = depth.max(s.y);
    }
    (placed, overflow)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn block(min: [f32; 3], size: [f32; 3]) -> Mesh {
        let [a, b, c] = min;
        let [x, y, z] = size;
        let positions = vec![[a, b, c], [a + x, b, c], [a + x, b + y, c], [a, b + y, c], [a, b, c + z], [a + x, b, c + z], [a + x, b + y, c + z], [a, b + y, c + z]];
        let indices = vec![0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7];
        let mut m = Mesh { positions, indices, ..Default::default() };
        m.recompute_normals();
        m
    }

    const PLATE: [f32; 3] = [153.36, 77.76, 165.0];

    fn boxes_of(m: &Mesh) -> Vec<(Vec3, Vec3)> {
        let (labels, count) = pieces(m);
        (0..count as u32)
            .map(|k| {
                let p = extract(m, &labels, k);
                let s = p.stats();
                (s.min, s.max)
            })
            .collect()
    }

    #[test]
    fn nested_and_overlapping_shells_stay_together() {
        let mut m = block([0.0; 3], [20.0; 3]);
        let inner = block([5.0; 3], [10.0; 3]);
        let far = block([100.0, 0.0, 0.0], [10.0; 3]);
        m = combine(&combine(&m, &inner), &far);
        assert_eq!(pieces(&m).1, 2);
    }

    #[test]
    fn pieces_in_the_box_of_another_but_outside_its_volume_stay_apart() {
        // Un L : barre couchée et montant soudés
        let mut m = combine(&block([0.0; 3], [40.0, 5.0, 5.0]), &block([0.0, 0.0, 5.0], [5.0, 5.0, 30.0]));
        assert_eq!(pieces(&m).1, 1);
        // Dans la boîte du L sans toucher sa matière, puis posé dessus
        m = combine(&m, &block([20.0, 0.0, 20.0], [10.0, 5.0, 10.0]));
        m = combine(&m, &block([20.0, 0.0, 5.0], [10.0, 5.0, 10.0]));
        assert_eq!(pieces(&m).1, 3);
        // Deux cubes qui s'interpénètrent restent ensemble
        m = combine(&m, &block([100.0, 0.0, 0.0], [10.0; 3]));
        m = combine(&m, &block([105.0, 2.0, 2.0], [10.0; 3]));
        assert_eq!(pieces(&m).1, 4);
    }

    #[test]
    fn pieces_are_laid_on_the_plate_without_touching() {
        // Trois pièces empilées en hauteur : rangées à plat, à 5 mm les unes des autres.
        let mut m = block([0.0, 0.0, 0.0], [30.0, 20.0, 10.0]);
        m = combine(&m, &block([0.0, 0.0, 40.0], [10.0, 40.0, 10.0]));
        m = combine(&m, &block([0.0, 0.0, 80.0], [25.0, 25.0, 25.0]));
        let volume = m.stats().volume;
        let layout = arrange(&m, UpAxis::Z, PLATE, 5.0, Copies::Each(1));
        assert_eq!((layout.pieces, layout.placed, layout.overflow), (3, 3, 0));
        assert!((layout.mesh.stats().volume - volume).abs() < 1e-3);
        let boxes = boxes_of(&layout.mesh);
        assert_eq!(boxes.len(), 3);
        for (i, a) in boxes.iter().enumerate() {
            // Posées à 0, dans le plateau centré
            assert!(a.0.z.abs() < 1e-4, "{a:?}");
            assert!(a.0.x >= -PLATE[0] / 2.0 - 1e-3 && a.1.x <= PLATE[0] / 2.0 + 1e-3, "{a:?}");
            assert!(a.0.y >= -PLATE[1] / 2.0 - 1e-3 && a.1.y <= PLATE[1] / 2.0 + 1e-3, "{a:?}");
            for b in &boxes[i + 1..] {
                let apart = (b.0.x - a.1.x).max(a.0.x - b.1.x).max((b.0.y - a.1.y).max(a.0.y - b.1.y));
                assert!(apart >= 5.0 - 1e-3, "{a:?} {b:?}");
            }
        }
        // La pièce plus profonde que large est tournée d'un quart de tour
        assert!(boxes.iter().any(|b| ((b.1 - b.0).x - 40.0).abs() < 1e-3));
    }

    #[test]
    fn filling_the_plate_and_overflow() {
        let m = block([0.0; 3], [20.0, 20.0, 5.0]);
        // 153 / 25 → 6 par rangée, 77 / 25 → 3 rangées
        let layout = arrange(&m, UpAxis::Z, PLATE, 5.0, Copies::Fill);
        assert_eq!((layout.placed, layout.overflow), (18, 0));
        let layout = arrange(&m, UpAxis::Z, PLATE, 5.0, Copies::Each(20));
        assert_eq!((layout.placed, layout.overflow), (18, 2));
        // Ce qui déborde est posé derrière le plateau
        let boxes = boxes_of(&layout.mesh);
        assert_eq!(boxes.iter().filter(|b| b.0.y > PLATE[1] / 2.0).count(), 2);
        // Trop grande pour le plateau : à côté, signalée
        let big = block([0.0; 3], [200.0, 10.0, 200.0]);
        let layout = arrange(&big, UpAxis::Z, PLATE, 5.0, Copies::Each(1));
        assert_eq!((layout.placed, layout.overflow, layout.too_tall), (0, 1, 1));
    }

    #[test]
    fn y_up_files_are_laid_on_their_own_floor() {
        let mut m = block([0.0; 3], [10.0, 10.0, 10.0]);
        m = combine(&m, &block([0.0, 50.0, 0.0], [10.0, 10.0, 10.0]));
        let layout = arrange(&m, UpAxis::Y, PLATE, 5.0, Copies::Each(1));
        let s = layout.mesh.stats();
        assert!(s.min.y.abs() < 1e-4 && (s.max.y - 10.0).abs() < 1e-4, "{:?} {:?}", s.min, s.max);
        assert!((s.max.x - s.min.x - 25.0).abs() < 1e-3, "{:?} {:?}", s.min, s.max);
    }
}
