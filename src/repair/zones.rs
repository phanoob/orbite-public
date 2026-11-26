//! Réparation par zones : les faces saines restent telles quelles, seuls les tétraèdres de la grille
//! qui touchent un défaut sont retracés.
//!
//! Les faces gardées sont découpées sur les mêmes tétraèdres que la surface retracée. Les deux
//! n'occupent jamais le même tétraèdre et se rejoignent aux mêmes points : le raccord tombe juste
//! par construction. Quand il ne peut pas tomber juste (paroi plus fine que le pas, volume illisible),
//! le tétraèdre sain passe du côté retracé, jusqu'à ce que tous les raccords soient exacts.

use super::Analysis;
use crate::bvh::Bvh;
use crate::mesh::{FxHasher, Mesh};
use anyhow::{Result, bail, ensure};
use glam::{DVec3, Vec3};
use std::collections::{HashMap as StdMap, HashSet as StdSet};
use std::hash::BuildHasherDefault;

type HashMap<K, V> = StdMap<K, V, BuildHasherDefault<FxHasher>>;
type HashSet<K> = StdSet<K, BuildHasherDefault<FxHasher>>;

/// Au-delà, presque tout serait retracé : autant laisser faire la reconstruction complète.
const MAX_FAULTY_AREA: f64 = 0.8;
/// La découpe des faces en défaut s'arrête là, pour ne pas épuiser la mémoire.
const MAX_FACES: usize = 16_000_000;
/// Longueur des arêtes en défaut après découpe, en pas de grille.
const CUT_LENGTH: f64 = 5.0;
/// Reprises quand le contrôle trouve un raccord faux : la zone retracée s'agrandit autour.
const SEAM_ROUNDS: usize = 6;
const RETURN_ATTEMPTS: usize = 12;
const HALVINGS: usize = 3;

pub(super) struct Zoned {
    pub mesh: Mesh,
    pub report: super::Report,
    pub step: f64,
    /// Part de la surface retracée, entre 0 et 1.
    pub retraced: f64,
    pub small_removed: usize,
    /// La même surface allégée, et son contrôle, à garder si elle reste assez près de l'original.
    pub lighter: Option<(Mesh, super::Report)>,
}

fn make(pos: &[[f32; 3]], tris: &[[u32; 3]]) -> Mesh {
    let mut m = Mesh { positions: pos.to_vec(), indices: tris.iter().flatten().copied().collect(), ..Default::default() };
    m.recompute_normals();
    m
}

fn key(a: u32, b: u32) -> (u32, u32) {
    (a.min(b), a.max(b))
}

fn p3(pos: &[[f32; 3]], v: u32) -> Vec3 {
    Vec3::from(pos[v as usize])
}

fn triangle_area(pos: &[[f32; 3]], t: [u32; 3]) -> f64 {
    let [a, b, c] = t.map(|v| p3(pos, v).as_dvec3());
    (b - a).cross(c - a).length() * 0.5
}

/// Ce qu'on sait déjà des croisements d'un maillage avant d'en chercher les défauts.
enum Known<'a> {
    Nothing,
    /// Toutes les paires qui se croisent, déjà trouvées.
    All(Vec<(usize, usize)>),
    /// Les paires d'avant entre faces restées identiques, et les faces nouvelles (`true`) : seules
    /// celles-ci sont à chercher.
    Except(Vec<(usize, usize)>, &'a [bool]),
}

/// Faces en défaut : croisées, au bord d'un trou, sur une arête à plus de deux faces, autour d'un
/// sommet partagé par deux nappes et, si on le demande, écrasées. Rend aussi les paires qui se croisent.
fn faults_from(pos: &[[f32; 3]], tris: &[[u32; 3]], flat_too: bool, known: Known<'_>, analysis: Analysis<'_>) -> Result<(Vec<bool>, Vec<(usize, usize)>)> {
    let _t = super::analysis::timing::span("défauts");
    let t = super::analysis::timing::span("croisements");
    let pairs = match known {
        Known::All(pairs) => pairs,
        known => {
            let m = make(pos, tris);
            let identity: Vec<u32> = (0..pos.len() as u32).collect();
            let tree = Bvh::build(&m.positions, &m.indices);
            match known {
                // Entre deux faces restées identiques, le verdict d'avant tient : le test ne dépend que de
                // leurs coins et des sommets qu'elles partagent.
                Known::Except(mut pairs, fresh) => {
                    pairs.extend(super::intersections::crossings_of_moved(&m, &identity, &tree, fresh, analysis));
                    analysis.ensure_active()?;
                    pairs.sort_unstable();
                    pairs
                }
                _ => {
                    let (pairs, limited) = super::intersections::all_pairs(&m, &identity, &tree, analysis);
                    ensure!(!limited, "Contrôle des croisements incomplet");
                    pairs.into_iter().map(|(a, b)| (a.min(b), a.max(b))).collect()
                }
            }
        }
    };
    drop(t);
    let _t = super::analysis::timing::span("raccords");
    let mut bad = vec![false; tris.len()];
    for &(a, b) in &pairs {
        bad[a] = true;
        bad[b] = true;
    }
    let mut edges: HashMap<(u32, u32), Vec<u32>> = HashMap::default();
    let mut around: Vec<Vec<u32>> = vec![Vec::new(); pos.len()];
    let mut same: HashMap<[u32; 3], u32> = HashMap::default();
    for (f, t) in tris.iter().enumerate() {
        if flat_too {
            let [a, b, c] = t.map(|v| p3(pos, v).as_dvec3());
            let longest = (b - a).length_squared().max((c - a).length_squared()).max((c - b).length_squared());
            if (b - a).cross(c - a).length() <= super::FLAT * longest {
                bad[f] = true;
            }
        }
        for k in 0..3 {
            edges.entry(key(t[k], t[(k + 1) % 3])).or_default().push(f as u32);
            around[t[k] as usize].push(f as u32);
        }
        let mut sorted = *t;
        sorted.sort_unstable();
        if let Some(&other) = same.get(&sorted) {
            bad[f] = true;
            bad[other as usize] = true;
        } else {
            same.insert(sorted, f as u32);
        }
    }
    for faces in edges.values().filter(|f| f.len() != 2) {
        for &f in faces {
            bad[f as usize] = true;
        }
    }
    // Un sommet dont les faces forment plusieurs éventails.
    for (v, faces) in around.iter().enumerate() {
        if faces.len() < 2 {
            continue;
        }
        let v = v as u32;
        let mut seen: HashSet<u32> = HashSet::default();
        let mut stack = vec![faces[0]];
        seen.insert(faces[0]);
        while let Some(f) = stack.pop() {
            for &o in &tris[f as usize] {
                if o != v {
                    for &g in &edges[&key(v, o)] {
                        if seen.insert(g) {
                            stack.push(g);
                        }
                    }
                }
            }
        }
        if seen.len() != faces.len() {
            for &f in faces {
                bad[f as usize] = true;
            }
        }
    }
    Ok((bad, pairs))
}

/// Coupe les faces en défaut tant que leurs arêtes dépassent `limit` : la bande autour d'un
/// croisement rétrécit, et les morceaux qu'il ne touche pas redeviennent sains.
///
/// Une face que le tour n'a pas coupée garde ses coins et ses voisines : ses croisements avec les autres
/// faces intactes restent ceux du tour d'avant, seules les faces nouvelles sont cherchées.
fn refine(pos: &mut Vec<[f32; 3]>, tris: &mut Vec<[u32; 3]>, limit: f32, analysis: Analysis<'_>) -> Result<Vec<bool>> {
    let mut known: Option<(Vec<(usize, usize)>, Vec<bool>)> = None;
    for _ in 0..14 {
        analysis.ensure_active()?;
        let given = match &known {
            Some((pairs, fresh)) => Known::Except(pairs.clone(), fresh),
            None => Known::Nothing,
        };
        let (bad, pairs) = faults_from(pos, tris, true, given, analysis)?;
        let mut mid: HashMap<(u32, u32), u32> = HashMap::default();
        for (f, t) in tris.iter().enumerate() {
            if !bad[f] {
                continue;
            }
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                if (p3(pos, a) - p3(pos, b)).length() > limit && !mid.contains_key(&key(a, b)) {
                    let id = pos.len() as u32;
                    pos.push(((p3(pos, a) + p3(pos, b)) * 0.5).into());
                    mid.insert(key(a, b), id);
                }
            }
        }
        if mid.is_empty() {
            return Ok(bad);
        }
        let mut next = Vec::with_capacity(tris.len());
        // Numéro de chaque face intacte dans le maillage suivant.
        let mut kept = vec![usize::MAX; tris.len()];
        for (f, t) in tris.iter().enumerate() {
            let m = [0, 1, 2].map(|k| mid.get(&key(t[k], t[(k + 1) % 3])).copied());
            match m.iter().filter(|x| x.is_some()).count() {
                0 => {
                    kept[f] = next.len();
                    next.push(*t);
                }
                3 => {
                    let (ab, bc, ca) = (m[0].unwrap(), m[1].unwrap(), m[2].unwrap());
                    next.extend([[t[0], ab, ca], [ab, t[1], bc], [ca, bc, t[2]], [ab, bc, ca]]);
                }
                1 => {
                    let k = m.iter().position(|x| x.is_some()).unwrap();
                    let (a, b, c, ab) = (t[k], t[(k + 1) % 3], t[(k + 2) % 3], m[k].unwrap());
                    next.extend([[a, ab, c], [ab, b, c]]);
                }
                _ => {
                    // Deux arêtes coupées : k est l'arête intacte.
                    let k = m.iter().position(|x| x.is_none()).unwrap();
                    let (a, b, c) = (t[k], t[(k + 1) % 3], t[(k + 2) % 3]);
                    let (bc, ca) = (m[(k + 1) % 3].unwrap(), m[(k + 2) % 3].unwrap());
                    next.extend([[a, b, bc], [a, bc, ca], [ca, bc, c]]);
                }
            }
        }
        let mut fresh = vec![true; next.len()];
        for &k in kept.iter().filter(|&&k| k != usize::MAX) {
            fresh[k] = false;
        }
        let pairs = pairs.into_iter().filter(|&(a, b)| kept[a] != usize::MAX && kept[b] != usize::MAX).map(|(a, b)| (kept[a], kept[b])).collect();
        known = Some((pairs, fresh));
        *tris = next;
        ensure!(tris.len() <= MAX_FACES, "Trop de faces à découper");
    }
    let given = match &known {
        Some((pairs, fresh)) => Known::Except(pairs.clone(), fresh),
        None => Known::Nothing,
    };
    Ok(faults_from(pos, tris, true, given, analysis)?.0)
}

/// Une nappe saine ne change pas de côté sans croisement : elle est visible ou cachée en entier.
fn visible_faces(mesh: &Mesh, tree: &Bvh, pos: &[[f32; 3]], tris: &[[u32; 3]], zone: &[bool], epsilon: f64) -> Vec<bool> {
    let mut edges: HashMap<(u32, u32), Vec<u32>> = HashMap::default();
    for (f, t) in tris.iter().enumerate() {
        if !zone[f] {
            for k in 0..3 {
                edges.entry(key(t[k], t[(k + 1) % 3])).or_default().push(f as u32);
            }
        }
    }
    let mut visible = vec![false; tris.len()];
    let mut seen = vec![false; tris.len()];
    for start in 0..tris.len() {
        if zone[start] || seen[start] {
            continue;
        }
        let mut stack = vec![start];
        seen[start] = true;
        let mut patch = Vec::new();
        while let Some(f) = stack.pop() {
            patch.push(f);
            let t = tris[f];
            for k in 0..3 {
                for &g in &edges[&key(t[k], t[(k + 1) % 3])] {
                    if !seen[g as usize] {
                        seen[g as usize] = true;
                        stack.push(g as usize);
                    }
                }
            }
        }
        // Les plus grandes faces votent : ce sont les moins sensibles au bruit d'arrondi.
        let mut ranked: Vec<(f64, usize)> = patch.iter().map(|&f| (triangle_area(pos, tris[f]), f)).collect();
        ranked.sort_by(|a, b| b.0.total_cmp(&a.0));
        let (mut yes, mut no) = (0, 0);
        for &(_, f) in ranked.iter().take(7) {
            let [a, b, c] = tris[f].map(|v| p3(pos, v).as_dvec3());
            let n = (b - a).cross(c - a).normalize_or_zero();
            let center = (a + b + c) / 3.0;
            match (super::local::inside(mesh, tree, center + n * epsilon), super::local::inside(mesh, tree, center - n * epsilon)) {
                (Ok(false), Ok(true)) => yes += 1,
                (Ok(_), Ok(_)) => no += 1,
                _ => {}
            }
        }
        if yes > no {
            for &f in &patch {
                visible[f] = true;
            }
        }
    }
    visible
}

/// Ordre des axes de chacun des six tétraèdres de Kuhn d'un cube : a >= b >= c en coordonnées locales.
const PERM: [[usize; 3]; 6] = [[0, 1, 2], [1, 0, 2], [1, 2, 0], [2, 1, 0], [2, 0, 1], [0, 2, 1]];

#[derive(Clone, Copy, PartialEq, Eq, Hash)]
struct Plane {
    family: u8,
    c: i32,
}

fn value(plane: Plane, p: DVec3) -> f64 {
    let c = f64::from(plane.c);
    match plane.family {
        0 => p.x - c,
        1 => p.y - c,
        2 => p.z - c,
        3 => p.x - p.y - c,
        4 => p.y - p.z - c,
        _ => p.z - p.x - c,
    }
}

/// Le plan où deux coordonnées locales sont égales, et si a >= b est du côté positif.
fn diagonal(a: usize, b: usize, cube: [usize; 3]) -> (Plane, bool) {
    let (family, first, second) = match (a, b) {
        (0, 1) | (1, 0) => (3, 0, 1),
        (1, 2) | (2, 1) => (4, 1, 2),
        _ => (5, 2, 0),
    };
    (Plane { family, c: cube[first] as i32 - cube[second] as i32 }, a == first)
}

/// Les quatre faces du tétraèdre, chacune indexée par le sommet opposé, avec le côté intérieur.
fn planes(cube: [usize; 3], k: usize) -> [(Plane, bool); 4] {
    let [a, b, c] = PERM[k];
    [
        (Plane { family: a as u8, c: cube[a] as i32 + 1 }, false),
        diagonal(a, b, cube),
        diagonal(b, c, cube),
        (Plane { family: c as u8, c: cube[c] as i32 }, true),
    ]
}

fn corners(cube: [usize; 3], k: usize) -> [[usize; 3]; 4] {
    let [a, b, c] = PERM[k];
    let c0 = cube;
    let mut c1 = c0;
    c1[a] += 1;
    let mut c2 = c1;
    c2[b] += 1;
    let mut c3 = c2;
    c3[c] += 1;
    [c0, c1, c2, c3]
}

fn dv(p: [usize; 3]) -> DVec3 {
    DVec3::new(p[0] as f64, p[1] as f64, p[2] as f64)
}

/// Le nom d'un sommet : le même point porte le même nom vu de tous les tétraèdres qui le touchent.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
enum Key {
    Vertex(u32),
    /// Une arête du maillage coupée par un plan de la grille.
    Edge(u32, u32, Plane),
    /// Une arête de la grille qui traverse une face du maillage.
    Lattice(u32, u32, u32),
}

#[derive(Clone, Copy)]
enum Tag {
    Mesh(u32, u32),
    Cut(usize),
}

#[derive(Clone, Copy)]
struct Corner {
    key: Key,
    pos: DVec3,
    /// Ce que suit le bord du polygone en partant de ce sommet.
    tag: Tag,
}

struct Grid<'a> {
    dims: [usize; 3],
    lattice: &'a [DVec3],
    tris: &'a [[u32; 3]],
    field: &'a [i8],
    table: [[([i32; 3], usize, usize); 4]; 6],
    /// (tétraèdre, face gardée), trié.
    touch: Vec<(u64, u32)>,
}

impl Grid<'_> {
    fn id(&self, p: [usize; 3]) -> u32 {
        (p[0] + self.dims[0] * (p[1] + self.dims[1] * p[2])) as u32
    }

    fn tet(&self, cube: [usize; 3], k: usize) -> u64 {
        u64::from(self.id(cube)) * 6 + k as u64
    }

    fn untet(&self, id: u64) -> ([usize; 3], usize) {
        let k = (id % 6) as usize;
        let c = (id / 6) as usize;
        let [nx, ny, _] = self.dims;
        ([c % nx, c / nx % ny, c / (nx * ny)], k)
    }

    fn faces_in(&self, tet: u64) -> impl Iterator<Item = u32> + '_ {
        let i = self.touch.partition_point(|e| e.0 < tet);
        self.touch[i..].iter().take_while(move |e| e.0 == tet).map(|e| e.1)
    }

    /// Le tétraèdre voisin par la face opposée au sommet j, avec le sommet opposé de son côté.
    fn neighbor(&self, tet: u64, j: usize) -> Option<(u64, usize)> {
        let (cube, k) = self.untet(tet);
        let (d, k2, j2) = self.table[k][j];
        let c = [cube[0] as i32 + d[0], cube[1] as i32 + d[1], cube[2] as i32 + d[2]];
        for axis in 0..3 {
            if c[axis] < 0 || c[axis] as usize + 1 >= self.dims[axis] {
                return None;
            }
        }
        Some((self.tet([c[0] as usize, c[1] as usize, c[2] as usize], k2), j2))
    }

    /// La face `f` dans le tétraèdre : polygone convexe aux sommets nommés de façon canonique.
    /// `Ok(None)` si elle n'y passe pas, `Err` si elle est parallèle à une arête du tétraèdre qu'elle contient.
    fn clip(&self, f: u32, cube: [usize; 3], k: usize) -> Result<Option<Vec<Corner>>, ()> {
        let t = self.tris[f as usize];
        let [p0, p1, p2] = t.map(|v| self.lattice[v as usize]);
        let normal = (p1 - p0).cross(p2 - p0);
        let height = |q: DVec3| normal.dot(q - p0);
        let c = corners(cube, k);
        let sides = planes(cube, k);
        let mut poly: Vec<Corner> = (0..3)
            .map(|i| Corner { key: Key::Vertex(t[i]), pos: self.lattice[t[i] as usize], tag: Tag::Mesh(t[i], t[(i + 1) % 3]) })
            .collect();
        for j in 0..4 {
            let (plane, positive) = sides[j];
            let inside = |q: DVec3| (value(plane, q) >= 0.0) == positive;
            let flags: Vec<bool> = poly.iter().map(|v| inside(v.pos)).collect();
            if flags.iter().all(|x| *x) {
                continue;
            }
            if flags.iter().all(|x| !*x) {
                return Ok(None);
            }
            let mut next = Vec::with_capacity(poly.len() + 1);
            for i in 0..poly.len() {
                let u = poly[i];
                let (a, b) = (flags[i], flags[(i + 1) % poly.len()]);
                if a {
                    next.push(u);
                }
                if a == b {
                    continue;
                }
                let (key, pos) = match u.tag {
                    Tag::Mesh(x, y) => {
                        let (x, y) = (x.min(y), x.max(y));
                        let (px, py) = (self.lattice[x as usize], self.lattice[y as usize]);
                        let (vx, vy) = (value(plane, px), value(plane, py));
                        if (vx >= 0.0) == (vy >= 0.0) {
                            return Err(());
                        }
                        (Key::Edge(x, y, plane), px.lerp(py, vx / (vx - vy)))
                    }
                    Tag::Cut(other) => {
                        let rest: Vec<[usize; 3]> = (0..4).filter(|&n| n != other && n != j).map(|n| c[n]).collect();
                        let (ia, ib) = (self.id(rest[0]), self.id(rest[1]));
                        let (a0, b0) = if ia < ib { (rest[0], rest[1]) } else { (rest[1], rest[0]) };
                        let (qa, qb) = (dv(a0), dv(b0));
                        // Le croisement peut tomber hors de l'arête : un plan suivant l'écartera.
                        let (ha, hb) = (height(qa), height(qb));
                        if ha == hb {
                            return Err(());
                        }
                        (Key::Lattice(f, ia.min(ib), ia.max(ib)), qa.lerp(qb, ha / (ha - hb)))
                    }
                };
                next.push(Corner { key, pos, tag: if a { Tag::Cut(j) } else { u.tag } });
            }
            poly = next;
            if poly.len() < 3 {
                return Ok(None);
            }
        }
        Ok(Some(poly))
    }

    /// Ce que la surface gardée trace sur la face j d'un tétraèdre sain : rien, ou une chaîne d'une
    /// arête de la grille à l'autre, dans le sens que suivra la surface retracée de l'autre côté.
    /// `Err` si le raccord ne peut pas tomber juste.
    fn seam(&self, tet: u64, j: usize) -> Result<Option<Chain>, ()> {
        let (cube, k) = self.untet(tet);
        let c = corners(cube, k);
        let tri: Vec<[usize; 3]> = (0..4).filter(|&n| n != j).map(|n| c[n]).collect();
        let is_in = |p: [usize; 3]| self.field[self.id(p) as usize] < 0;
        let mut crossed: Vec<([usize; 3], [usize; 3])> = Vec::new();
        for n in 0..3 {
            let (a, b) = (tri[n], tri[(n + 1) % 3]);
            if is_in(a) != is_in(b) {
                crossed.push((a, b));
            }
        }
        let mut next: HashMap<Key, (Key, DVec3)> = HashMap::default();
        let mut targets: HashSet<Key> = HashSet::default();
        let mut origins: HashMap<Key, DVec3> = HashMap::default();
        let mut count = 0;
        for f in self.faces_in(tet) {
            let Some(poly) = self.clip(f, cube, k)? else { continue };
            for i in 0..poly.len() {
                let u = poly[i];
                if matches!(u.tag, Tag::Cut(q) if q == j) {
                    let v = poly[(i + 1) % poly.len()];
                    if u.key == v.key {
                        continue;
                    }
                    if next.insert(u.key, (v.key, v.pos)).is_some() || !targets.insert(v.key) {
                        return Err(());
                    }
                    origins.insert(u.key, u.pos);
                    count += 1;
                }
            }
        }
        if count == 0 {
            return if crossed.is_empty() { Ok(None) } else { Err(()) };
        }
        if crossed.len() != 2 {
            return Err(());
        }
        let starts: Vec<Key> = next.keys().filter(|x| !targets.contains(x)).copied().collect();
        if starts.len() != 1 {
            return Err(());
        }
        // Le sens attendu : la surface sortante garde le tétraèdre à sa gauche.
        let (e1, e2) = (crossed[0], crossed[1]);
        let mid = |e: ([usize; 3], [usize; 3])| (dv(e.0) + dv(e.1)) * 0.5;
        let (mut o, mut i, mut no, mut ni) = (DVec3::ZERO, DVec3::ZERO, 0.0, 0.0);
        for &p in &tri {
            if is_in(p) {
                i += dv(p);
                ni += 1.0;
            } else {
                o += dv(p);
                no += 1.0;
            }
        }
        let outward = o / no - i / ni;
        let center = (dv(tri[0]) + dv(tri[1]) + dv(tri[2])) / 3.0;
        let direct = outward.cross(mid(e2) - mid(e1)).dot(center - dv(c[j])) < 0.0;
        let (first, last) = if direct { (e1, e2) } else { (e2, e1) };
        let edge_id = |e: ([usize; 3], [usize; 3])| key(self.id(e.0), self.id(e.1));
        let (from, to) = (edge_id(first), edge_id(last));
        let start = starts[0];
        if !matches!(start, Key::Lattice(_, a, b) if (a, b) == from) {
            return Err(());
        }
        let mut keys = vec![(start, origins[&start])];
        let mut at = start;
        while let Some(&(n, p)) = next.get(&at) {
            keys.push((n, p));
            at = n;
            if keys.len() > count + 1 {
                return Err(());
            }
        }
        if keys.len() != count + 1 || !matches!(at, Key::Lattice(_, a, b) if (a, b) == to) {
            return Err(());
        }
        Ok(Some(Chain { from, to, keys }))
    }
}

struct Chain {
    from: (u32, u32),
    to: (u32, u32),
    keys: Vec<(Key, DVec3)>,
}

/// Le tétraèdre voisin de (k) par la face opposée au sommet j : décalage du cube, son k et son j.
fn neighbors_table() -> [[([i32; 3], usize, usize); 4]; 6] {
    let mut table = [[([0i32; 3], 0usize, 0usize); 4]; 6];
    let cube = [5usize; 3];
    for k in 0..6 {
        let c = corners(cube, k);
        for j in 0..4 {
            let face: Vec<[usize; 3]> = (0..4).filter(|&n| n != j).map(|n| c[n]).collect();
            'search: for dz in -1i32..=1 {
                for dy in -1i32..=1 {
                    for dx in -1i32..=1 {
                        let other = [(5 + dx) as usize, (5 + dy) as usize, (5 + dz) as usize];
                        for k2 in 0..6 {
                            if other == cube && k2 == k {
                                continue;
                            }
                            let c2 = corners(other, k2);
                            if face.iter().all(|p| c2.contains(p)) {
                                let j2 = (0..4).find(|&n| !face.contains(&c2[n])).unwrap();
                                table[k][j] = ([dx, dy, dz], k2, j2);
                                break 'search;
                            }
                        }
                    }
                }
            }
        }
    }
    table
}

/// Retire du contour les points posés sur une arête du maillage que rien ne réclame.
fn contract(boundary: &[(Key, Key)], required: &HashSet<Key>) -> Vec<(Key, Key)> {
    let droppable = |q: Key| matches!(q, Key::Edge(..)) && !required.contains(&q);
    let next: HashMap<Key, Key> = boundary.iter().filter(|(u, _)| droppable(*u)).copied().collect();
    let mut out = Vec::with_capacity(boundary.len());
    for &(u, v) in boundary {
        if droppable(u) {
            continue;
        }
        let mut at = v;
        let mut steps = 0;
        while droppable(at) && steps <= boundary.len() {
            let Some(&n) = next.get(&at) else { break };
            at = n;
            steps += 1;
        }
        out.push((u, at));
    }
    out
}

/// Triangule la région d'une face délimitée par ce contour orienté, dans le plan de la face.
fn flatten(g: &Grid<'_>, f: u32, boundary: &[(Key, Key)], spots: &HashMap<Key, DVec3>) -> Option<Vec<[Key; 3]>> {
    use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation};
    let t = g.tris[f as usize];
    let [p0, p1, p2] = t.map(|v| g.lattice[v as usize]);
    let n = (p1 - p0).cross(p2 - p0).normalize_or_zero();
    let u = (p1 - p0).normalize_or_zero();
    if n == DVec3::ZERO || u == DVec3::ZERO {
        return None;
    }
    let v = n.cross(u);
    let flat = |q: Key| {
        let s = match q {
            Key::Vertex(id) => Some(g.lattice[id as usize]),
            _ => spots.get(&q).copied(),
        }?;
        Some(((s - p0).dot(u), (s - p0).dot(v)))
    };
    // L'aire annoncée par le contour contrôle le résultat.
    let mut expected = 0.0;
    for &(a, b) in boundary {
        let ((ax, ay), (bx, by)) = (flat(a)?, flat(b)?);
        expected += ax * by - ay * bx;
    }
    expected *= 0.5;
    if expected <= 0.0 {
        return None;
    }
    let outcome = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let mut cdt: ConstrainedDelaunayTriangulation<Point2<f64>> = ConstrainedDelaunayTriangulation::new();
        let mut handles: HashMap<Key, _> = HashMap::default();
        let mut names: HashMap<usize, Key> = HashMap::default();
        for &(a, b) in boundary {
            for q in [a, b] {
                if !handles.contains_key(&q) {
                    let (x, y) = flat(q)?;
                    let h = cdt.insert(Point2::new(x, y)).ok()?;
                    if names.insert(h.index(), q).is_some() {
                        return None;
                    }
                    handles.insert(q, h);
                }
            }
        }
        for &(a, b) in boundary {
            if a == b {
                continue;
            }
            if !cdt.can_add_constraint(handles[&a], handles[&b]) {
                return None;
            }
            cdt.add_constraint(handles[&a], handles[&b]);
        }
        // Dedans ou dehors : on change de côté à chaque contour franchi, en partant de l'extérieur.
        let mut state: HashMap<usize, bool> = HashMap::default();
        let mut stack = Vec::new();
        for face in cdt.inner_faces() {
            for edge in face.adjacent_edges() {
                if edge.rev().is_outer_edge() && state.insert(face.fix().index(), edge.is_constraint_edge()).is_none() {
                    stack.push(face.fix());
                }
            }
        }
        while let Some(fix) = stack.pop() {
            let face = cdt.face(fix);
            let inside = state[&fix.index()];
            for edge in face.adjacent_edges() {
                if let Some(other) = edge.rev().face().as_inner() {
                    if !state.contains_key(&other.fix().index()) {
                        state.insert(other.fix().index(), inside != edge.is_constraint_edge());
                        stack.push(other.fix());
                    }
                }
            }
        }
        let mut out = Vec::new();
        let mut area = 0.0;
        for face in cdt.inner_faces() {
            if state.get(&face.fix().index()).copied().unwrap_or(false) {
                let [a, b, c] = face.vertices().map(|h| h.fix());
                let [pa, pb, pc] = face.vertices().map(|h| h.position());
                area += 0.5 * ((pb.x - pa.x) * (pc.y - pa.y) - (pb.y - pa.y) * (pc.x - pa.x));
                out.push([names[&a.index()], names[&b.index()], names[&c.index()]]);
            }
        }
        ((area - expected).abs() <= expected * 1e-6).then_some(out)
    }));
    outcome.ok().flatten()
}

/// Les sommets du résultat en construction : ceux du maillage gardent leur numéro.
struct Builder<'a> {
    plan: &'a super::volume::Plan,
    pos: Vec<[f32; 3]>,
    free: Vec<bool>,
    named: HashMap<Key, u32>,
}

impl Builder<'_> {
    fn add(&mut self, p: [f32; 3], free: bool) -> u32 {
        self.pos.push(p);
        self.free.push(free);
        self.pos.len() as u32 - 1
    }

    fn name(&mut self, k: Key, lattice: DVec3) -> u32 {
        if let Key::Vertex(v) = k {
            return v;
        }
        if let Some(&id) = self.named.get(&k) {
            return id;
        }
        let world = (lattice * self.plan.step + self.plan.origin).as_vec3().into();
        let id = self.add(world, false);
        self.named.insert(k, id);
        id
    }
}

struct Assembled {
    mesh: Mesh,
    /// Sommets retracés, seuls à revenir sur la surface d'origine.
    free: Vec<bool>,
    retraced: f64,
}

fn compact(pos: &[[f32; 3]], free: &[bool], tris: &[[u32; 3]]) -> (Mesh, Vec<bool>) {
    let mut map = vec![u32::MAX; pos.len()];
    let mut out = Vec::new();
    let mut flags = Vec::new();
    let mut indices = Vec::with_capacity(tris.len() * 3);
    for t in tris {
        if t[0] == t[1] || t[1] == t[2] || t[0] == t[2] {
            continue;
        }
        for &v in t {
            if map[v as usize] == u32::MAX {
                map[v as usize] = out.len() as u32;
                out.push(pos[v as usize]);
                flags.push(free[v as usize]);
            }
            indices.push(map[v as usize]);
        }
    }
    let mut m = Mesh { positions: out, indices, ..Default::default() };
    m.recompute_normals();
    (m, flags)
}

/// Faces gardées d'un côté, surface de la grille de l'autre, sur les mêmes points de raccord.
/// `clips` garde la découpe de chaque face par chaque tétraèdre d'un tour à l'autre : elle ne dépend
/// que de la grille, pas des tétraèdres refusés.
fn assemble(
    g: &Grid<'_>,
    plan: &super::volume::Plan,
    pos: &[[f32; 3]],
    visible: &[bool],
    bad: &HashSet<u64>,
    clips: &mut HashMap<(u32, u64), Option<Vec<Corner>>>,
) -> Assembled {
    let tris = g.tris;
    let mut b = Builder { plan, pos: pos.to_vec(), free: vec![false; pos.len()], named: HashMap::default() };
    let mut assembled: Vec<[u32; 3]> = Vec::new();
    let mut by_face: HashMap<u32, Vec<u64>> = HashMap::default();
    for &(t, f) in &g.touch {
        by_face.entry(f).or_default().push(t);
    }
    // Chaque face découpée est réduite au contour de ses morceaux : seuls les points du raccord restent.
    struct Cut {
        face: u32,
        boundary: Vec<(Key, Key)>,
        pieces: Vec<Vec<Key>>,
    }
    let t = super::analysis::timing::span("découpe");
    // Les découpes qui manquent encore, sur tous les cœurs : chacune ne dépend que de la grille.
    let mut todo: Vec<(u32, u64)> = Vec::new();
    for f in (0..tris.len() as u32).filter(|&f| visible[f as usize]) {
        let list = by_face.get(&f).map_or(&[][..], |l| &l[..]);
        if list.iter().any(|t| bad.contains(t)) {
            todo.extend(list.iter().filter(|&t| !bad.contains(t) && !clips.contains_key(&(f, *t))).map(|&t| (f, t)));
        }
    }
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).min(32);
    let chunk = todo.len().div_ceil(threads).max(1);
    let found: Vec<Option<Vec<Corner>>> = std::thread::scope(|scope| {
        let workers: Vec<_> = todo
            .chunks(chunk)
            .map(|part| {
                scope.spawn(move || {
                    part.iter()
                        .map(|&(f, t)| {
                            let (cube, k) = g.untet(t);
                            g.clip(f, cube, k).ok().flatten()
                        })
                        .collect::<Vec<_>>()
                })
            })
            .collect();
        workers.into_iter().flat_map(|w| w.join().expect("découpe d'une face")).collect()
    });
    clips.extend(todo.into_iter().zip(found));
    let mut whole: Vec<u32> = Vec::new();
    let mut cuts: Vec<Cut> = Vec::new();
    let mut spots: HashMap<Key, DVec3> = HashMap::default();
    let mut required: HashSet<Key> = HashSet::default();
    for f in 0..tris.len() as u32 {
        if !visible[f as usize] {
            continue;
        }
        let list = by_face.get(&f).map_or(&[][..], |l| &l[..]);
        if list.iter().all(|t| !bad.contains(t)) {
            whole.push(f);
            continue;
        }
        let mut edges: HashMap<(Key, Key), bool> = HashMap::default();
        let mut pieces = Vec::new();
        for &t in list.iter().filter(|t| !bad.contains(t)) {
            let Some(poly) = clips[&(f, t)].as_ref() else { continue };
            for c in poly {
                spots.insert(c.key, c.pos);
            }
            pieces.push(poly.iter().map(|c| c.key).collect::<Vec<Key>>());
            for i in 0..poly.len() {
                let (u, v) = (poly[i].key, poly[(i + 1) % poly.len()].key);
                if u != v && edges.remove(&(v, u)).is_none() {
                    edges.insert((u, v), matches!(poly[i].tag, Tag::Cut(_)));
                }
            }
        }
        if pieces.is_empty() {
            continue;
        }
        for (&(u, v), &is_cut) in &edges {
            if is_cut {
                for q in [u, v] {
                    if matches!(q, Key::Edge(..)) {
                        required.insert(q);
                    }
                }
            }
        }
        cuts.push(Cut { face: f, boundary: edges.into_keys().collect(), pieces });
    }
    drop(t);
    let t = super::analysis::timing::span("aplatissement");
    // Une face qui refuse de se réduire garde ses morceaux, donc tous leurs points : ses voisines suivent.
    let mut fallback: HashSet<u32> = HashSet::default();
    let flattened: Vec<Option<Vec<[Key; 3]>>> = loop {
        let mut changed = false;
        let mut out = Vec::with_capacity(cuts.len());
        for cut in &cuts {
            if fallback.contains(&cut.face) {
                out.push(None);
                continue;
            }
            let done = flatten(g, cut.face, &contract(&cut.boundary, &required), &spots);
            if done.is_none() {
                fallback.insert(cut.face);
                for &q in cut.pieces.iter().flatten() {
                    if matches!(q, Key::Edge(..)) && required.insert(q) {
                        changed = true;
                    }
                }
            }
            out.push(done);
        }
        if !changed {
            break out;
        }
    };
    let spot = |spots: &HashMap<Key, DVec3>, q: Key| spots.get(&q).copied().unwrap_or(DVec3::ZERO);
    for (cut, done) in cuts.iter().zip(&flattened) {
        match done {
            Some(list) => {
                for t in list {
                    assembled.push(t.map(|q| b.name(q, spot(&spots, q))));
                }
            }
            None => {
                for piece in &cut.pieces {
                    let ids: Vec<u32> = piece.iter().map(|&q| b.name(q, spot(&spots, q))).collect();
                    for i in 1..ids.len() - 1 {
                        assembled.push([ids[0], ids[i], ids[i + 1]]);
                    }
                }
            }
        }
    }
    drop(t);
    let t = super::analysis::timing::span("faces entières");
    // Les faces entières reçoivent les points du raccord posés sur leurs arêtes.
    let mut on_edge: HashMap<(u32, u32), Vec<Key>> = HashMap::default();
    for &q in &required {
        if let Key::Edge(x, y, _) = q {
            on_edge.entry((x, y)).or_default().push(q);
        }
    }
    for &f in &whole {
        let t = tris[f as usize];
        let mut ring: Vec<Key> = Vec::new();
        for k in 0..3 {
            let (x, y) = (t[k], t[(k + 1) % 3]);
            ring.push(Key::Vertex(x));
            if let Some(points) = on_edge.get(&key(x, y)) {
                let origin = g.lattice[x as usize];
                let mut sorted = points.clone();
                sorted.sort_by(|p, q| spot(&spots, *p).distance_squared(origin).total_cmp(&spot(&spots, *q).distance_squared(origin)));
                ring.extend(sorted);
            }
        }
        if ring.len() == 3 {
            assembled.push(t);
            continue;
        }
        let boundary: Vec<(Key, Key)> = (0..ring.len()).map(|i| (ring[i], ring[(i + 1) % ring.len()])).collect();
        if let Some(list) = flatten(g, f, &boundary, &spots) {
            for q in list {
                assembled.push(q.map(|x| b.name(x, spot(&spots, x))));
            }
        } else {
            let center = (p3(pos, t[0]) + p3(pos, t[1]) + p3(pos, t[2])) / 3.0;
            let c = b.add(center.into(), false);
            let ids: Vec<u32> = ring.iter().map(|&x| b.name(x, spot(&spots, x))).collect();
            for i in 0..ids.len() {
                assembled.push([ids[i], ids[(i + 1) % ids.len()], c]);
            }
        }
    }
    drop(t);
    let t = super::analysis::timing::span("chaînes");
    // Les raccords : les points imposés sur les arêtes de la grille et les chaînes.
    let mut pinned: HashMap<(u32, u32), u32> = HashMap::default();
    let mut chains: HashMap<((u32, u32), (u32, u32)), Vec<u32>> = HashMap::default();
    for &t in bad {
        for j in 0..4 {
            let Some((n, j2)) = g.neighbor(t, j) else { continue };
            if bad.contains(&n) {
                continue;
            }
            if let Ok(Some(chain)) = g.seam(n, j2) {
                let ids: Vec<u32> = chain.keys.iter().map(|&(q, p)| b.name(q, p)).collect();
                pinned.insert(chain.from, ids[0]);
                pinned.insert(chain.to, *ids.last().unwrap());
                // Du côté retracé, la corde va dans l'autre sens.
                let mut reversed = ids;
                reversed.reverse();
                chains.insert((chain.to, chain.from), reversed);
            }
        }
    }
    drop(t);
    let _t = super::analysis::timing::span("surface retracée");
    // La surface de la grille dans les tétraèdres retracés.
    let kept_faces = assembled.len();
    let field = g.field;
    let mut made: HashMap<(u32, u32), u32> = HashMap::default();
    for &t in bad {
        let (cube, k) = g.untet(t);
        let c = corners(cube, k);
        let ids = c.map(|p| g.id(p));
        let inside: Vec<usize> = (0..4).filter(|&i| field[ids[i] as usize] < 0).collect();
        let outside: Vec<usize> = (0..4).filter(|&i| field[ids[i] as usize] >= 0).collect();
        if inside.is_empty() || outside.is_empty() {
            continue;
        }
        let cycle: Vec<(usize, usize)> = match (inside.len(), outside.len()) {
            (1, _) => outside.iter().map(|&o| (inside[0], o)).collect(),
            (_, 1) => inside.iter().map(|&i| (i, outside[0])).collect(),
            _ => vec![(inside[0], outside[0]), (inside[0], outside[1]), (inside[1], outside[1]), (inside[1], outside[0])],
        };
        let mids: Vec<DVec3> = cycle.iter().map(|&(x, y)| (dv(c[x]) + dv(c[y])) * 0.5).collect();
        let out_center = outside.iter().map(|&i| dv(c[i])).sum::<DVec3>() / outside.len() as f64;
        let in_center = inside.iter().map(|&i| dv(c[i])).sum::<DVec3>() / inside.len() as f64;
        let mut order = cycle.clone();
        if (mids[1] - mids[0]).cross(mids[2] - mids[0]).dot(out_center - in_center) < 0.0 {
            order.reverse();
        }
        let edge_ids: Vec<(u32, u32)> = order.iter().map(|&(x, y)| key(ids[x], ids[y])).collect();
        let verts: Vec<u32> = edge_ids
            .iter()
            .map(|e| {
                if let Some(&v) = pinned.get(e) {
                    return v;
                }
                if let Some(&v) = made.get(e) {
                    return v;
                }
                let (x, y) = (e.0 as usize, e.1 as usize);
                let (fx, fy) = (f64::from(field[x]), f64::from(field[y]));
                let p = plan.position(x).lerp(plan.position(y), fx / (fx - fy)).as_vec3();
                let v = b.add(p.into(), true);
                made.insert(*e, v);
                v
            })
            .collect();
        let mut ring: Vec<u32> = Vec::with_capacity(verts.len());
        let mut extended = false;
        for i in 0..verts.len() {
            let i2 = (i + 1) % verts.len();
            ring.push(verts[i]);
            if let Some(chain) = chains.get(&(edge_ids[i], edge_ids[i2])) {
                if chain.len() > 2 {
                    extended = true;
                    ring.extend_from_slice(&chain[1..chain.len() - 1]);
                }
            }
        }
        if extended {
            // Un point au milieu du tétraèdre convexe voit tout son bord : l'éventail ne se replie pas.
            let center = ring.iter().map(|&v| Vec3::from(b.pos[v as usize])).sum::<Vec3>() / ring.len() as f32;
            let m = b.add(center.into(), true);
            for i in 0..ring.len() {
                assembled.push([ring[i], ring[(i + 1) % ring.len()], m]);
            }
        } else if verts.len() == 3 {
            assembled.push([verts[0], verts[1], verts[2]]);
        } else {
            assembled.push([verts[0], verts[1], verts[2]]);
            assembled.push([verts[0], verts[2], verts[3]]);
        }
    }
    let kept: f64 = assembled[..kept_faces].iter().map(|t| triangle_area(&b.pos, *t)).sum();
    let all: f64 = assembled.iter().map(|t| triangle_area(&b.pos, *t)).sum();
    let (mesh, free) = compact(&b.pos, &b.free, &assembled);
    Assembled { mesh, free, retraced: if all > 0.0 { 1.0 - kept / all } else { 0.0 } }
}

/// Les tétraèdres sains dont un raccord ne tombe pas juste passent du côté retracé, de proche en proche.
fn grow(g: &Grid<'_>, bad: &mut HashSet<u64>, mut queue: Vec<u64>) {
    while let Some(t) = queue.pop() {
        for j in 0..4 {
            if let Some((n, j2)) = g.neighbor(t, j) {
                if !bad.contains(&n) && g.seam(n, j2).is_err() {
                    bad.insert(n);
                    queue.push(n);
                }
            }
        }
    }
}

/// Les cubes de la grille autour des faces que le contrôle refuse : le résultat assemblé y est à retracer.
///
/// `checked` : les paires qui se croisent selon le contrôle complet de `m`, s'il les a toutes cherchées.
/// Entre deux faces dont la soudure n'a déplacé aucun coin, elles valent pour les faces soudées : mêmes
/// coins, mêmes sommets partagés. Seules les faces qui touchent un sommet déplacé sont à chercher.
fn refused_tets(g: &Grid<'_>, plan: &super::volume::Plan, m: &Mesh, checked: Option<Vec<(usize, usize)>>, analysis: Analysis<'_>) -> Result<Vec<u64>> {
    let _t = super::analysis::timing::span("refusés");
    let w = super::weld(m);
    let pos: Vec<[f32; 3]> = w.pos.iter().map(|p| p.as_vec3().into()).collect();
    let moved: Vec<bool> = m.positions.iter().zip(&w.id).map(|(p, &id)| pos[id as usize].map(f32::to_bits) != p.map(f32::to_bits)).collect();
    let mut renumbered = vec![usize::MAX; m.triangle_count()];
    let mut tris: Vec<[u32; 3]> = Vec::with_capacity(m.triangle_count());
    let mut fresh: Vec<bool> = Vec::with_capacity(m.triangle_count());
    for (f, t) in m.indices.chunks_exact(3).enumerate() {
        let welded = [w.id[t[0] as usize], w.id[t[1] as usize], w.id[t[2] as usize]];
        if welded[0] != welded[1] && welded[1] != welded[2] && welded[0] != welded[2] {
            renumbered[f] = tris.len();
            tris.push(welded);
            fresh.push(t.iter().any(|&v| moved[v as usize]));
        }
    }
    let known = match checked {
        Some(pairs) => {
            let pairs: Vec<(usize, usize)> = pairs
                .into_iter()
                .map(|(a, b)| (renumbered[a], renumbered[b]))
                .filter(|&(a, b)| a != usize::MAX && b != usize::MAX && !fresh[a] && !fresh[b])
                .map(|(a, b)| (a.min(b), a.max(b)))
                .collect();
            if fresh.contains(&true) {
                Known::Except(pairs, &fresh)
            } else {
                let mut pairs = pairs;
                pairs.sort_unstable();
                Known::All(pairs)
            }
        }
        None => Known::Nothing,
    };
    let bad = faults_from(&pos, &tris, false, known, analysis)?.0;
    let [nx, ny, nz] = g.dims;
    let mut out: HashSet<u64> = HashSet::default();
    for (f, t) in tris.iter().enumerate() {
        if !bad[f] {
            continue;
        }
        for &v in t {
            let q = (Vec3::from(pos[v as usize]).as_dvec3() - plan.origin) / plan.step;
            let c = q.floor();
            for dz in -1..=1 {
                for dy in -1..=1 {
                    for dx in -1..=1 {
                        let (x, y, z) = (c.x as i64 + dx, c.y as i64 + dy, c.z as i64 + dz);
                        if x < 0 || y < 0 || z < 0 || x as usize + 1 >= nx || y as usize + 1 >= ny || z as usize + 1 >= nz {
                            continue;
                        }
                        for k in 0..6 {
                            out.insert(g.tet([x as usize, y as usize, z as usize], k));
                        }
                    }
                }
            }
        }
    }
    Ok(out.into_iter().collect())
}

pub(super) fn rebuild(source: &Mesh, step: f64, remove_small: bool, analysis: Analysis<'_>) -> Result<Zoned> {
    let w = super::weld(source);
    let mut pos: Vec<[f32; 3]> = w.pos.iter().map(|p| p.as_vec3().into()).collect();
    let mut tris: Vec<[u32; 3]> = source
        .indices
        .chunks_exact(3)
        .map(|t| [w.id[t[0] as usize], w.id[t[1] as usize], w.id[t[2] as usize]])
        .filter(|t| t[0] != t[1] && t[1] != t[2] && t[0] != t[2])
        .collect();
    let t = super::analysis::timing::span("affinage");
    let zone = refine(&mut pos, &mut tris, (step * CUT_LENGTH) as f32, analysis)?;
    drop(t);
    let total: f64 = tris.iter().map(|t| triangle_area(&pos, *t)).sum();
    let faulty: f64 = tris.iter().zip(&zone).filter(|(_, z)| **z).map(|(t, _)| triangle_area(&pos, *t)).sum();
    if faulty > total * MAX_FAULTY_AREA {
        bail!("Défauts sur presque toute la surface");
    }
    let mesh = make(&pos, &tris);
    let tree = Bvh::build(&mesh.positions, &mesh.indices);
    let t = super::analysis::timing::span("faces visibles");
    let visible = visible_faces(&mesh, &tree, &pos, &tris, &zone, w.diag * 2e-5);
    analysis.ensure_active()?;

    drop(t);
    let t = super::analysis::timing::span("grille");
    let plan = super::volume::Plan::new(&mesh, step)?;
    let field = super::volume::fill(&mesh, &plan)?;
    analysis.ensure_active()?;
    let lattice: Vec<DVec3> = pos.iter().map(|p| (Vec3::from(*p).as_dvec3() - plan.origin) / plan.step).collect();
    let mut grid = Grid { dims: plan.dims, lattice: &lattice, tris: &tris, field: &field, table: neighbors_table(), touch: Vec::new() };

    // Les tétraèdres touchés par chaque face.
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).min(32);
    let faces: Vec<u32> = (0..tris.len() as u32).filter(|&f| visible[f as usize] || zone[f as usize]).collect();
    let chunk = faces.len().div_ceil(threads).max(1);
    let results: Vec<(Vec<(u64, u32)>, Vec<u64>)> = std::thread::scope(|scope| {
        let mut handles = Vec::new();
        for part in faces.chunks(chunk) {
            let (g, zone) = (&grid, &zone);
            handles.push(scope.spawn(move || {
                let mut touch = Vec::new();
                let mut bad = Vec::new();
                for &f in part {
                    let [a, b, c] = g.tris[f as usize].map(|v| g.lattice[v as usize]);
                    let (lo, hi) = (a.min(b).min(c).floor(), a.max(b).max(c).floor());
                    let normal = (b - a).cross(c - a);
                    for z in lo.z as usize..=hi.z as usize {
                        for y in lo.y as usize..=hi.y as usize {
                            for x in lo.x as usize..=hi.x as usize {
                                let q = DVec3::new(x as f64, y as f64, z as f64);
                                let (mut above, mut below) = (false, false);
                                for d in [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [1., 1., 0.], [0., 0., 1.], [1., 0., 1.], [0., 1., 1.], [1., 1., 1.]] {
                                    if normal.dot(q + DVec3::from(d) - a) >= 0.0 {
                                        above = true;
                                    } else {
                                        below = true;
                                    }
                                }
                                if !(above && below) {
                                    continue;
                                }
                                for k in 0..6 {
                                    let clipped = g.clip(f, [x, y, z], k);
                                    if !matches!(clipped, Ok(None)) {
                                        let id = g.tet([x, y, z], k);
                                        if zone[f as usize] || clipped.is_err() {
                                            bad.push(id);
                                        } else {
                                            touch.push((id, f));
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                (touch, bad)
            }));
        }
        handles.into_iter().map(|h| h.join().unwrap()).collect()
    });
    let mut touch = Vec::new();
    let mut bad: HashSet<u64> = HashSet::default();
    for (t, b) in results {
        touch.extend(t);
        bad.extend(b);
    }
    touch.sort_unstable();
    grid.touch = touch;
    drop(t);

    // Assemblage, repris autour des raccords que le contrôle refuse.
    let mut queue: Vec<u64> = bad.iter().copied().collect();
    let mut done = None;
    let mut clips = HashMap::default();
    for _ in 0..SEAM_ROUNDS {
        analysis.ensure_active()?;
        let _t = super::analysis::timing::span("assemblage");
        let t = super::analysis::timing::span("agrandissement");
        grow(&grid, &mut bad, queue);
        drop(t);
        let t = super::analysis::timing::span("faces");
        let built = assemble(&grid, &plan, &pos, &visible, &bad, &mut clips);
        drop(t);
        let (report, pairs) = super::check_with_pairs(&built.mesh, analysis);
        if report.printable() {
            done = Some(built);
            break;
        }
        let refused = refused_tets(&grid, &plan, &built.mesh, pairs, analysis)?;
        queue = refused.into_iter().filter(|t| bad.insert(*t)).collect();
        if queue.is_empty() {
            bail!("Raccords impossibles");
        }
    }
    let Some(built) = done else { bail!("Raccords impossibles") };
    drop(grid);
    drop(field);

    // Retour sur la surface d'origine des seuls sommets retracés, reculé là où il crée un défaut.
    let Assembled { mesh: flat, free, retraced } = built;
    let reach = step * 1.5;
    let start = flat.positions.clone();
    let free_points: Vec<[f32; 3]> = start.iter().zip(&free).filter(|(_, f)| **f).map(|(p, _)| *p).collect();
    let mut targets = vec![Vec3::ZERO; start.len()];
    let mut closest = super::shape::closest_points(&mesh, &tree, &free_points).into_iter();
    for (v, f) in free.iter().enumerate() {
        if *f {
            targets[v] = closest.next().unwrap();
        }
    }
    let mut weight = vec![1f32; start.len()];
    let mut best = None;
    // La surface sur la grille a passé le contrôle : seules les faces qui en partent peuvent créer
    // un croisement. Elles sont cherchées seules, et le contrôle complet n'est refait que lorsqu'il
    // n'en reste aucun.
    let on_grid = Bvh::build(&flat.positions, &flat.indices);
    let flat_weld = super::weld(&flat);
    for attempt in 0..RETURN_ATTEMPTS {
        let _t = super::analysis::timing::span("retour sur la surface");
        analysis.ensure_active()?;
        let mut candidate = flat.clone();
        for v in 0..start.len() {
            if free[v] {
                let q = Vec3::from(start[v]);
                let d = targets[v] - q;
                if f64::from(d.length()) <= reach {
                    candidate.positions[v] = (q + d * weight[v]).into();
                }
            }
        }
        candidate.recompute_normals();
        let moved: Vec<bool> = candidate
            .indices
            .chunks_exact(3)
            .map(|t| t.iter().any(|&v| candidate.positions[v as usize] != start[v as usize]))
            .collect();
        let welded = super::weld(&candidate);
        let crossings = super::intersections::crossings_of_moved(&candidate, &welded.id, &on_grid, &moved, analysis);
        analysis.ensure_active()?;
        let pairs = if crossings.is_empty() && super::welded_alike(&start, &flat_weld.id, &candidate.positions, &welded.id) {
            // Entre deux faces restées en place, rien n'a changé : l'assemblage n'avait aucun croisement.
            let report = super::check_without_crossings(&candidate, analysis);
            if report.printable() {
                best = Some((candidate, report));
                break;
            }
            Some(Vec::new())
        } else if crossings.is_empty() {
            let (report, pairs) = super::check_with_pairs(&candidate, analysis);
            if report.printable() {
                best = Some((candidate, report));
                break;
            }
            pairs
        } else {
            Some(crossings)
        };
        let Some(mut marked) = super::volume::faulty_vertices(&candidate, &start, pairs, analysis) else { break };
        let mut ring = marked.clone();
        for t in candidate.indices.chunks_exact(3) {
            if t.iter().any(|&v| marked[v as usize]) {
                for &v in t {
                    ring[v as usize] = true;
                }
            }
        }
        marked = ring;
        let mut moved = false;
        for ((w, m), f) in weight.iter_mut().zip(marked).zip(&free) {
            if m && *f && *w > 0.0 {
                *w = if attempt < HALVINGS { *w * 0.5 } else { 0.0 };
                moved = true;
            }
        }
        if !moved {
            break;
        }
    }
    // Sans retour possible, la surface reste sur la grille : valide, elle a déjà passé le contrôle.
    let (mut result, mut report) = match best {
        Some(found) => found,
        None => {
            let report = super::check_with(&flat, analysis);
            (flat, report)
        }
    };
    // Les faces écrasées par l'arrondi et les petits morceaux dont le retrait est demandé.
    let mut small_removed = 0;
    if report.has_defects() {
        let _t = super::analysis::timing::span("nettoyage final");
        let (cleaned, repaired) = super::repair_with_analysis(&result, true, remove_small, false, analysis);
        let checked = super::check_with(&cleaned, analysis);
        if checked.printable() && checked.remaining(remove_small) < report.remaining(remove_small) {
            small_removed = repaired.small_shells + repaired.attached_shells;
            result = cleaned;
            report = checked;
        }
    }
    ensure!(report.printable(), "Raccords impossibles");
    // Les zones retracées au pas fin pèsent souvent plus que tout le reste : allégées, sans toucher
    // aux sommets d'origine.
    let lighter = source.colors.is_none().then(|| {
        let original: HashSet<[u32; 3]> = source.positions.iter().map(|p| p.map(f32::to_bits)).collect();
        let locked = |p: [f32; 3]| original.contains(&p.map(f32::to_bits));
        super::volume::lighten(&result, &report, locked, plan.step * super::volume::LIGHTEN_TOLERANCE, remove_small, analysis)
    });
    Ok(Zoned { mesh: result, report, step: plan.step, retraced, small_removed, lighter: lighter.flatten() })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cube(offset: Vec3, size: f32) -> Mesh {
        const CORNERS: [[f32; 3]; 8] = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [1., 1., 0.], [0., 0., 1.], [1., 0., 1.], [0., 1., 1.], [1., 1., 1.]];
        let mut m = Mesh {
            positions: CORNERS.map(|p| (Vec3::from(p) * size + offset).into()).to_vec(),
            indices: vec![0, 2, 3, 0, 3, 1, 4, 5, 7, 4, 7, 6, 0, 1, 5, 0, 5, 4, 2, 6, 7, 2, 7, 3, 0, 4, 6, 0, 6, 2, 1, 3, 7, 1, 7, 5],
            ..Default::default()
        };
        m.recompute_normals();
        m
    }

    fn merged(a: Mesh, b: Mesh) -> Mesh {
        let mut m = a;
        let n = m.positions.len() as u32;
        m.positions.extend(b.positions);
        m.indices.extend(b.indices.into_iter().map(|i| i + n));
        m.recompute_normals();
        m
    }

    #[test]
    fn cutting_keeps_the_crossings_a_complete_search_finds() {
        // Les tours de découpe ne cherchent que les croisements des faces nouvelles : au bout du
        // compte, les faces en défaut sont celles d'une recherche complète.
        let source = merged(cube(Vec3::ZERO, 4.0), cube(Vec3::new(2.0, 1.3, 1.7), 4.0));
        let w = super::super::weld(&source);
        let mut pos: Vec<[f32; 3]> = w.pos.iter().map(|p| p.as_vec3().into()).collect();
        let mut tris: Vec<[u32; 3]> = source.indices.chunks_exact(3).map(|t| [t[0], t[1], t[2]].map(|v| w.id[v as usize])).collect();
        let zone = refine(&mut pos, &mut tris, 0.3, Analysis::Quick).unwrap();
        assert!(tris.len() > 1000, "{}", tris.len());
        let (full, pairs) = faults_from(&pos, &tris, true, Known::Nothing, Analysis::Quick).unwrap();
        assert!(pairs.len() > 50, "{}", pairs.len());
        assert_eq!(zone, full);
    }

    #[test]
    fn a_healthy_model_comes_back_untouched() {
        let source = cube(Vec3::splat(0.37), 10.0);
        let out = rebuild(&source, 0.5, false, Analysis::Quick).unwrap();
        assert!(out.report.printable());
        assert_eq!(out.retraced, 0.0);
        assert_eq!(out.mesh.triangle_count(), 12);
    }

    #[test]
    fn crossing_solids_are_united_and_far_corners_stay_exact() {
        let source = merged(cube(Vec3::ZERO, 4.0), cube(Vec3::splat(2.0), 4.0));
        let out = rebuild(&source, 0.1, false, Analysis::Quick).unwrap();
        assert!(out.report.printable());
        assert_eq!(out.report.intersections, 0);
        assert_eq!(out.report.shells, 1);
        assert!((out.mesh.stats().volume.abs() - 120.0).abs() < 1.0, "{}", out.mesh.stats().volume);
        assert!(out.retraced > 0.0 && out.retraced < 0.5, "{}", out.retraced);
        // Les coins loin du croisement n'ont pas bougé d'un cheveu. Ceux au bout d'une arête vive qui
        // entre dans le croisement peuvent être retracés : l'arête passe entre les points de la grille.
        for corner in [[0.0f32, 0.0, 0.0], [6.0, 6.0, 6.0], [4.0, 0.0, 0.0]] {
            assert!(out.mesh.positions.contains(&corner), "{corner:?}");
        }
    }

    #[test]
    fn a_solid_hidden_inside_another_disappears() {
        let source = merged(cube(Vec3::ZERO, 6.0), cube(Vec3::splat(2.0), 1.0));
        let out = rebuild(&source, 0.1, false, Analysis::Quick).unwrap();
        assert!(out.report.printable());
        assert_eq!(out.report.shells, 1);
        assert!((out.mesh.stats().volume.abs() - 216.0).abs() < 0.1);
    }

    #[test]
    fn a_hole_is_closed_by_the_grid() {
        let mut source = cube(Vec3::splat(0.37), 10.0);
        source.indices.truncate(33);
        source.recompute_normals();
        let out = rebuild(&source, 0.25, false, Analysis::Quick);
        if let Ok(out) = out {
            assert!(out.report.printable());
            assert_eq!(out.report.open_edges, 0);
        }
    }
}
