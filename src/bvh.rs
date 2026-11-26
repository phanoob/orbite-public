//! Hiérarchie de volumes englobants (BVH) sur les triangles : point le plus proche pour le
//! remaillage, et lancer de rayons sur la carte graphique pour le rendu réaliste.

use glam::Vec3;

/// Nœud au format attendu par le shader (32 octets).
/// Feuille : `count` > 0 triangles à partir de `left_first` dans `Bvh::tris`.
/// Nœud interne : enfants `left_first` et `left_first + 1`.
#[repr(C)]
#[derive(Clone, Copy, Default, bytemuck::Pod, bytemuck::Zeroable)]
pub struct Node {
    pub min: [f32; 3],
    pub left_first: u32,
    pub max: [f32; 3],
    pub count: u32,
}

pub struct Bvh {
    pub nodes: Vec<Node>,
    /// Indices des triangles dans l'ordre des feuilles.
    pub tris: Vec<u32>,
}

#[derive(Clone, Copy)]
struct Aabb {
    min: Vec3,
    max: Vec3,
}

impl Aabb {
    const EMPTY: Aabb = Aabb {
        min: Vec3::splat(f32::MAX),
        max: Vec3::splat(f32::MIN),
    };
    fn grow(&mut self, p: Vec3) {
        self.min = self.min.min(p);
        self.max = self.max.max(p);
    }
    fn merge(&mut self, o: &Aabb) {
        self.min = self.min.min(o.min);
        self.max = self.max.max(o.max);
    }
    fn area(&self) -> f32 {
        let e = (self.max - self.min).max(Vec3::ZERO);
        e.x * e.y + e.y * e.z + e.z * e.x
    }
}

const BINS: usize = 12;
const LEAF: u32 = 4;

impl Bvh {
    /// Construction par SAH avec regroupement en cases (rapide, bonne qualité). Les gros modèles
    /// répartissent les sous-arbres sur les cœurs ; l'arbre rendu est le même, nœud pour nœud.
    pub fn build(positions: &[[f32; 3]], indices: &[u32]) -> Bvh {
        let n = indices.len() / 3;
        let threads = if n < PARALLEL { 1 } else { std::thread::available_parallelism().map_or(1, |n| n.get()).min(32) };
        let p = |i: u32| Vec3::from(positions[i as usize]);
        let boxes: Vec<Aabb> = in_parts(n, threads, |r| {
            r.map(|t| {
                let mut b = Aabb::EMPTY;
                for &i in &indices[t * 3..t * 3 + 3] {
                    b.grow(p(i));
                }
                b
            })
            .collect::<Vec<_>>()
        })
        .concat();
        let centers: Vec<Vec3> = boxes.iter().map(|b| (b.min + b.max) * 0.5).collect();
        let mut tris: Vec<u32> = (0..n as u32).collect();
        // Le haut de l'arbre sur un cœur, jusqu'à des parts assez petites pour être réparties.
        let alone = if threads == 1 { usize::MAX } else { (n / (threads * 8)).max(PARALLEL / 8) };
        let mut raw = vec![Raw { first: 0, count: n, bounds: Aabb::EMPTY, children: None }];
        let mut stack = vec![0usize];
        let mut deferred = Vec::new();
        while let Some(r) = stack.pop() {
            let (first, count) = (raw[r].first, raw[r].count);
            if count > alone {
                let (bounds, mid) = split(&mut tris[first..first + count], &boxes, &centers, threads);
                raw[r].bounds = bounds;
                if let Some(mid) = mid {
                    let left = raw.len();
                    raw.push(Raw { first, count: mid, bounds: Aabb::EMPTY, children: None });
                    raw.push(Raw { first: first + mid, count: count - mid, bounds: Aabb::EMPTY, children: None });
                    raw[r].children = Some((left, left + 1));
                    stack.push(left);
                    stack.push(left + 1);
                }
            } else {
                deferred.push(r);
            }
        }
        // Les parts restantes ont des faces disjointes : chacune bâtit son sous-arbre à part.
        deferred.sort_unstable_by_key(|&r| raw[r].first);
        let mut jobs = Vec::with_capacity(deferred.len());
        let mut rest: &mut [u32] = &mut tris;
        let mut at = 0;
        for &r in &deferred {
            let (first, count) = (raw[r].first, raw[r].count);
            let (_, tail) = std::mem::take(&mut rest).split_at_mut(first - at);
            let (part, tail) = tail.split_at_mut(count);
            rest = tail;
            at = first + count;
            jobs.push((r, first, part));
        }
        let queue = std::sync::Mutex::new(jobs);
        let built: Vec<(usize, Vec<Raw>)> = std::thread::scope(|scope| {
            let workers: Vec<_> = (0..threads)
                .map(|_| {
                    scope.spawn(|| {
                        let mut done = Vec::new();
                        loop {
                            let Some((r, first, part)) = queue.lock().unwrap().pop() else { break };
                            done.push((r, subtree(part, first, &boxes, &centers)));
                        }
                        done
                    })
                })
                .collect();
            workers.into_iter().flat_map(|w| w.join().unwrap()).collect()
        });
        for (r, local) in built {
            let base = raw.len();
            let shift = |c: Option<(usize, usize)>| c.map(|(a, b)| (base + a - 1, base + b - 1));
            raw[r] = Raw { children: shift(local[0].children), ..local[0] };
            raw.extend(local[1..].iter().map(|l| Raw { children: shift(l.children), ..*l }));
        }
        // Les nœuds numérotés comme les numérote la construction sur un seul cœur : la pile y
        // traite le fils droit avant le gauche, et les fils prennent les places suivantes.
        let leaf = |r: &Raw| Node { min: r.bounds.min.into(), left_first: r.first as u32, max: r.bounds.max.into(), count: r.count as u32 };
        let mut nodes = Vec::with_capacity(raw.len());
        nodes.push(leaf(&raw[0]));
        let mut stack = vec![(0usize, 0usize)];
        while let Some((ni, r)) = stack.pop() {
            if let Some((a, b)) = raw[r].children {
                let left = nodes.len();
                nodes.push(leaf(&raw[a]));
                nodes.push(leaf(&raw[b]));
                nodes[ni].left_first = left as u32;
                nodes[ni].count = 0;
                stack.push((left, a));
                stack.push((left + 1, b));
            }
        }
        Bvh { nodes, tris }
    }

    /// Point de la surface le plus proche de `q`.
    pub fn closest_point(&self, positions: &[[f32; 3]], indices: &[u32], q: Vec3) -> Vec3 {
        self.closest_triangle(positions, indices, q).1
    }

    /// Triangle et point les plus proches, pour transférer les attributs après reconstruction.
    pub fn closest_triangle(&self, positions: &[[f32; 3]], indices: &[u32], q: Vec3) -> (u32, Vec3) {
        if self.tris.is_empty() { return (u32::MAX, q); }
        let p = |i: u32| Vec3::from(positions[i as usize]);
        let mut best = (f32::MAX, q);
        let mut triangle = u32::MAX;
        let mut stack = vec![0usize];
        while let Some(ni) = stack.pop() {
            let node = &self.nodes[ni];
            let d = q.clamp(Vec3::from(node.min), Vec3::from(node.max)) - q;
            if d.length_squared() >= best.0 {
                continue;
            }
            if node.count > 0 {
                let first = node.left_first as usize;
                for &t in &self.tris[first..first + node.count as usize] {
                    let t = t as usize * 3;
                    let c = closest_on_triangle(q, p(indices[t]), p(indices[t + 1]), p(indices[t + 2]));
                    let d = c.distance_squared(q);
                    if d < best.0 {
                        best = (d, c);
                        triangle = (t / 3) as u32;
                    }
                }
            } else {
                // Le fils le plus proche en dernier : il sera visité d'abord
                let (a, b) = (node.left_first as usize, node.left_first as usize + 1);
                let da = box_distance(&self.nodes[a], q);
                let db = box_distance(&self.nodes[b], q);
                if da < db {
                    stack.push(b);
                    stack.push(a);
                } else {
                    stack.push(a);
                    stack.push(b);
                }
            }
        }
        (triangle, best.1)
    }
}

/// En dessous, un seul cœur bâtit l'arbre : le lancement des fils coûterait plus qu'il ne rapporte.
const PARALLEL: usize = 200_000;

/// Un nœud en construction, numéroté dans l'ordre où il est créé.
#[derive(Clone, Copy)]
struct Raw {
    first: usize,
    count: usize,
    bounds: Aabb,
    children: Option<(usize, usize)>,
}

/// `f` sur des tranches consécutives de `0..n`, une par fil ; les résultats dans l'ordre.
fn in_parts<T: Send>(n: usize, threads: usize, f: impl Fn(std::ops::Range<usize>) -> T + Sync) -> Vec<T> {
    if threads <= 1 {
        return vec![f(0..n)];
    }
    let size = n.div_ceil(threads);
    std::thread::scope(|scope| {
        let f = &f;
        let workers: Vec<_> = (0..threads).map(|k| scope.spawn(move || f((k * size).min(n)..((k + 1) * size).min(n)))).collect();
        workers.into_iter().map(|w| w.join().unwrap()).collect()
    })
}

/// Le sous-arbre de `tris` (qui commencent à `first` dans la liste complète), bâti comme sur un
/// seul cœur ; sa racine en tête, ses fils à leur place dans la liste rendue.
fn subtree(tris: &mut [u32], first: usize, boxes: &[Aabb], centers: &[Vec3]) -> Vec<Raw> {
    let mut raw = vec![Raw { first, count: tris.len(), bounds: Aabb::EMPTY, children: None }];
    let mut stack = vec![0usize];
    while let Some(r) = stack.pop() {
        let (start, count) = (raw[r].first, raw[r].count);
        let (bounds, mid) = split(&mut tris[start - first..start - first + count], boxes, centers, 1);
        raw[r].bounds = bounds;
        if let Some(mid) = mid {
            let left = raw.len();
            raw.push(Raw { first: start, count: mid, bounds: Aabb::EMPTY, children: None });
            raw.push(Raw { first: start + mid, count: count - mid, bounds: Aabb::EMPTY, children: None });
            raw[r].children = Some((left, left + 1));
            stack.push(left);
            stack.push(left + 1);
        }
    }
    raw
}

/// La boîte d'un nœud et, s'il se coupe, la place de la coupe dans `tris`, rangés de part et
/// d'autre.
#[allow(clippy::needless_range_loop)] // l'axe indexe plusieurs vecteurs à la fois
fn split(tris: &mut [u32], boxes: &[Aabb], centers: &[Vec3], threads: usize) -> (Aabb, Option<usize>) {
    let count = tris.len();
    // Un gros nœud répartit ses boîtes et ses cases entre les fils : des minimums, des maximums et
    // des comptes, le même résultat dans n'importe quel ordre.
    let threads = if count < PARALLEL { 1 } else { threads };
    let (bounds, cbounds) = in_parts(count, threads, |r| {
        let mut bounds = Aabb::EMPTY;
        let mut cbounds = Aabb::EMPTY;
        for &t in &tris[r] {
            bounds.merge(&boxes[t as usize]);
            cbounds.grow(centers[t as usize]);
        }
        (bounds, cbounds)
    })
    .into_iter()
    .fold((Aabb::EMPTY, Aabb::EMPTY), |(mut a, mut b), (c, d)| {
        a.merge(&c);
        b.merge(&d);
        (a, b)
    });
    if count as u32 <= LEAF {
        return (bounds, None);
    }
    // Meilleure coupe sur les trois axes
    let mut best = (f32::MAX, 0usize, 0.0f32);
    for axis in 0..3 {
        let (lo, hi) = (cbounds.min[axis], cbounds.max[axis]);
        if hi - lo <= 1e-12 {
            continue;
        }
        let k = BINS as f32 / (hi - lo);
        let mut bins = [(Aabb::EMPTY, 0u32); BINS];
        for part in in_parts(count, threads, |r| {
            let mut bins = [(Aabb::EMPTY, 0u32); BINS];
            for &t in &tris[r] {
                let b = (((centers[t as usize][axis] - lo) * k) as usize).min(BINS - 1);
                bins[b].0.merge(&boxes[t as usize]);
                bins[b].1 += 1;
            }
            bins
        }) {
            for (bin, (b, c)) in bins.iter_mut().zip(part) {
                bin.0.merge(&b);
                bin.1 += c;
            }
        }
        let mut left_area = [0.0f32; BINS - 1];
        let mut left_count = [0u32; BINS - 1];
        let (mut acc, mut c) = (Aabb::EMPTY, 0);
        for i in 0..BINS - 1 {
            acc.merge(&bins[i].0);
            c += bins[i].1;
            left_area[i] = acc.area();
            left_count[i] = c;
        }
        let (mut acc, mut c) = (Aabb::EMPTY, 0);
        for i in (1..BINS).rev() {
            acc.merge(&bins[i].0);
            c += bins[i].1;
            let cost = left_count[i - 1] as f32 * left_area[i - 1] + c as f32 * acc.area();
            if cost < best.0 && left_count[i - 1] > 0 && c > 0 {
                best = (cost, axis, lo + i as f32 / k);
            }
        }
    }
    let leaf_cost = count as f32 * bounds.area();
    if best.0 >= leaf_cost && count <= 16 {
        return (bounds, None);
    }
    let mid = if best.0 < f32::MAX {
        let (axis, split) = (best.1, best.2);
        let mut i = 0;
        let mut j = tris.len();
        while i < j {
            if centers[tris[i] as usize][axis] < split {
                i += 1;
            } else {
                j -= 1;
                tris.swap(i, j);
            }
        }
        i
    } else {
        // Tous les centres confondus : coupe au milieu de la liste
        count / 2
    };
    (bounds, (mid != 0 && mid != count).then_some(mid))
}

fn box_distance(n: &Node, q: Vec3) -> f32 {
    (q.clamp(Vec3::from(n.min), Vec3::from(n.max)) - q).length_squared()
}

/// Point le plus proche sur un triangle (Ericson, « Real-Time Collision Detection »).
pub(crate) fn closest_on_triangle(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> Vec3 {
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }
    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return a + ab * (d1 / (d1 - d3));
    }
    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return a + ac * (d2 / (d2 - d6));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
    }
    let denom = 1.0 / (va + vb + vc);
    a + ab * (vb * denom) + ac * (vc * denom)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// La construction d'avant, sur un seul cœur.
    fn build_sequential(positions: &[[f32; 3]], indices: &[u32]) -> Bvh {
        let n = indices.len() / 3;
        let p = |i: u32| Vec3::from(positions[i as usize]);
        let mut boxes = Vec::with_capacity(n);
        let mut centers = Vec::with_capacity(n);
        for t in indices.as_chunks::<3>().0 {
            let mut b = Aabb::EMPTY;
            for &i in t {
                b.grow(p(i));
            }
            centers.push((b.min + b.max) * 0.5);
            boxes.push(b);
        }
        let mut tris: Vec<u32> = (0..n as u32).collect();
        let mut nodes = Vec::with_capacity((2 * n).max(1));
        nodes.push(Node {
            count: n as u32,
            ..Default::default()
        });
        let mut stack = vec![0usize];
        while let Some(ni) = stack.pop() {
            let (first, count) = (nodes[ni].left_first as usize, nodes[ni].count as usize);
            let range = first..first + count;
            let mut bounds = Aabb::EMPTY;
            let mut cbounds = Aabb::EMPTY;
            for &t in &tris[range.clone()] {
                bounds.merge(&boxes[t as usize]);
                cbounds.grow(centers[t as usize]);
            }
            nodes[ni].min = bounds.min.into();
            nodes[ni].max = bounds.max.into();
            if count as u32 <= LEAF {
                continue;
            }
            // Meilleure coupe sur les trois axes
            let mut best = (f32::MAX, 0usize, 0.0f32);
            for axis in 0..3 {
                let (lo, hi) = (cbounds.min[axis], cbounds.max[axis]);
                if hi - lo <= 1e-12 {
                    continue;
                }
                let k = BINS as f32 / (hi - lo);
                let mut bins = [(Aabb::EMPTY, 0u32); BINS];
                for &t in &tris[range.clone()] {
                    let b = (((centers[t as usize][axis] - lo) * k) as usize).min(BINS - 1);
                    bins[b].0.merge(&boxes[t as usize]);
                    bins[b].1 += 1;
                }
                let mut left_area = [0.0f32; BINS - 1];
                let mut left_count = [0u32; BINS - 1];
                let (mut acc, mut c) = (Aabb::EMPTY, 0);
                for i in 0..BINS - 1 {
                    acc.merge(&bins[i].0);
                    c += bins[i].1;
                    left_area[i] = acc.area();
                    left_count[i] = c;
                }
                let (mut acc, mut c) = (Aabb::EMPTY, 0);
                for i in (1..BINS).rev() {
                    acc.merge(&bins[i].0);
                    c += bins[i].1;
                    let cost = left_count[i - 1] as f32 * left_area[i - 1] + c as f32 * acc.area();
                    if cost < best.0 && left_count[i - 1] > 0 && c > 0 {
                        best = (cost, axis, lo + i as f32 / k);
                    }
                }
            }
            let leaf_cost = count as f32 * bounds.area();
            if best.0 >= leaf_cost && count <= 16 {
                continue;
            }
            let (axis, split) = if best.0 < f32::MAX {
                (best.1, best.2)
            } else {
                // Tous les centres confondus : coupe au milieu de la liste
                (usize::MAX, 0.0)
            };
            let mid = if axis == usize::MAX {
                first + count / 2
            } else {
                let s = &mut tris[range];
                let mut i = 0;
                let mut j = s.len();
                while i < j {
                    if centers[s[i] as usize][axis] < split {
                        i += 1;
                    } else {
                        j -= 1;
                        s.swap(i, j);
                    }
                }
                first + i
            };
            if mid == first || mid == first + count {
                continue;
            }
            let left = nodes.len();
            nodes.push(Node {
                left_first: first as u32,
                count: (mid - first) as u32,
                ..Default::default()
            });
            nodes.push(Node {
                left_first: mid as u32,
                count: (first + count - mid) as u32,
                ..Default::default()
            });
            nodes[ni].left_first = left as u32;
            nodes[ni].count = 0;
            stack.push(left);
            stack.push(left + 1);
        }
        Bvh { nodes, tris }
    }

    #[test]
    fn parallel_build_matches_the_sequential_one() {
        let mut seed = 5u32;
        let mut next = || {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            (seed >> 8) as f32 / (1u32 << 24) as f32
        };
        // Une surface ondulée, des faces en double et quelques centres confondus.
        let mut positions = Vec::new();
        let side = 400usize;
        for y in 0..side {
            for x in 0..side {
                positions.push([x as f32, y as f32, (x as f32 * 0.1).sin() * 3.0 + next()]);
            }
        }
        let mut indices = Vec::new();
        for y in 0..side - 1 {
            for x in 0..side - 1 {
                let v = (y * side + x) as u32;
                indices.extend([v, v + 1, v + side as u32, v + 1, v + side as u32 + 1, v + side as u32]);
            }
        }
        indices.extend_from_within(..30_000);
        for _ in 0..200 {
            indices.extend([0, 1, 2]);
        }
        assert!(indices.len() / 3 > PARALLEL);
        let (a, b) = (Bvh::build(&positions, &indices), build_sequential(&positions, &indices));
        assert_eq!(a.tris, b.tris);
        assert_eq!(bytemuck::cast_slice::<Node, u8>(&a.nodes), bytemuck::cast_slice::<Node, u8>(&b.nodes));
        let small = &indices[..3000];
        let (a, b) = (Bvh::build(&positions, small), build_sequential(&positions, small));
        assert_eq!(a.tris, b.tris);
        assert_eq!(bytemuck::cast_slice::<Node, u8>(&a.nodes), bytemuck::cast_slice::<Node, u8>(&b.nodes));
        let none = Bvh::build(&positions, &[]);
        let before = build_sequential(&positions, &[]);
        assert_eq!(bytemuck::cast_slice::<Node, u8>(&none.nodes), bytemuck::cast_slice::<Node, u8>(&before.nodes));
    }
}
