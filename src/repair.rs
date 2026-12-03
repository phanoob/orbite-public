//! Contrôle et réparation pour l'impression 3D : trous, arêtes non-manifold, faces mal orientées,
//! dégénérées ou en double, morceaux isolés. L'analyse se fait sur les positions soudées : une
//! couture de texture n'est pas un trou.

use crate::diagnostics::{Kind, Markers};
use crate::mesh::{FxHasher, Mesh, Part};
use glam::DVec3;
use std::collections::HashMap;
use std::hash::BuildHasherDefault;

mod contacts;
mod intersections;
mod analysis;
pub use analysis::{Analysis, Progress, timing};
pub mod volume;
mod envelope;
mod pose;
pub mod local;
pub mod automatic;
mod surgery;
mod zones;
pub mod shape;
pub mod hollow;

type FxMap<K, V> = HashMap<K, V, BuildHasherDefault<FxHasher>>;

const NONE: u32 = u32::MAX;
/// Un morceau est « minuscule » sous cette fraction de la surface du plus grand.
const SMALL_SHELL: f64 = 2e-4;
/// Sous ce nombre de faces, un morceau minuscule planté dans le modèle est un éclat, pas un détail.
const DETAIL_FACES: usize = 64;
/// Une face est dégénérée si sa hauteur est sous cette fraction de son plus grand côté.
const FLAT: f64 = 1e-6;
/// Une face plate dont le petit côté est sous cette fraction de la diagonale du modèle : une aiguille.
const NEEDLE: f64 = 1e-5;
/// Un pas de flottant 32 bits, en part de la coordonnée : la précision des fichiers 3D.
const STORAGE: f64 = f32::EPSILON as f64;
/// Trous remplis par programmation dynamique (aire minimale) ; au-delà, découpe en oreilles.
const DP_MAX: usize = 256;
/// Calculs de rayons permis (les morceaux emboîtés sont rares, un modèle lourd ne doit pas traîner).
const RAY_BUDGET: u64 = 1 << 30;

/// Bilan du contrôle.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Report {
    pub holes: usize,
    pub open_edges: usize,
    pub nonmanifold: usize,
    pub flipped: usize,
    pub degenerate: usize,
    pub duplicate_faces: usize,
    pub duplicate_vertices: usize,
    pub shells: usize,
    pub small_shells: usize,
    pub attached_shells: usize,
    pub vertex_contacts: usize,
    /// Paires de triangles qui se croisent ou se recouvrent hors de leurs bords communs.
    pub intersections: usize,
    /// Le contrôle a atteint sa borne de travail : le total est une borne inférieure.
    pub intersections_limited: bool,
}

/// Ligne du bilan : libellé, valeur, vrai si c'est un défaut.
pub type Row = (&'static str, String, bool);

/// Même bilan que `check`, accompagné de repères dans le repère d'origine du modèle.
pub struct Inspection {
    pub report: Report,
    pub markers: Markers,
    pub components: crate::components::Components,
}

impl Report {
    /// Nombre de défauts restant à traiter, sans compter deux fois les trous.
    /// Les morceaux ne sont comptés que si leur retrait a été demandé.
    pub fn remaining(&self, remove_small: bool) -> usize {
        let counts = [self.open_edges, self.nonmanifold, self.flipped,
            self.degenerate, self.duplicate_faces, self.duplicate_vertices,
            self.vertex_contacts, self.intersections,
            if remove_small { self.small_shells.saturating_add(self.attached_shells) } else { 0 }];
        counts.into_iter().fold(0, usize::saturating_add)
    }

    /// Mieux par sorte, pas seulement en total : aucune sorte grave ne doit augmenter. Sinon
    /// retirer des doublons, sans conséquence, « paierait » des croisements créés, que seules la
    /// découpe ou une reconstruction savent traiter.
    pub(super) fn improves(&self, before: Self, remove_small: bool) -> bool {
        !self.intersections_limited && !before.intersections_limited
            && (!before.printable() || self.printable())
            && self.grave().into_iter().zip(before.grave()).all(|(after, before)| after <= before)
            && self.remaining(remove_small) < before.remaining(remove_small)
    }

    /// La découpe a un seul but : ôter des croisements. Elle les échange contre des raccords que la
    /// chirurgie reprend juste après, à côté de la trace ; elle est donc jugée sur les croisements
    /// qu'elle ôte, et sur le total, sans exiger qu'aucune autre sorte grave n'augmente.
    pub(super) fn cut_improves(&self, before: Self, remove_small: bool) -> bool {
        !self.intersections_limited && !before.intersections_limited
            && (!before.printable() || self.printable())
            && self.intersections < before.intersections
            && self.remaining(remove_small) < before.remaining(remove_small)
    }

    /// Les sortes de défauts qui ne se réparent qu'en touchant la forme, chacune à part : un trou se
    /// bouche d'une surface inventée, une arête à trois faces se retire avec son voisinage, un
    /// croisement se découpe ou se retrace. Une face retournée, un doublon, une face plate ou un
    /// contact par un sommet se corrigent sans rien déplacer : sur une surface non orientable, le
    /// nombre de faces retournées dépend même seulement de l'endroit où l'on fait la couture.
    fn grave(&self) -> [usize; 3] {
        [self.open_edges, self.nonmanifold, self.intersections]
    }

    /// Une découpe volumique locale suppose une surface déjà fermée et orientée.
    pub fn local_ready(&self) -> bool {
        self.open_edges==0 && self.flipped==0 && self.degenerate==0 && self.duplicate_faces==0
    }
    /// Étanche et cohérent : un trancheur le lira sans surprise. Une face plate dans une surface
    /// fermée n'a pas d'aire et ne le gêne pas : elle reste signalée, sans changer le verdict.
    pub fn printable(&self) -> bool {
        self.open_edges == 0 && self.nonmanifold == 0 && self.flipped == 0 && self.duplicate_faces == 0 && self.vertex_contacts == 0 && self.intersections == 0 && !self.intersections_limited
    }

    /// Il reste quelque chose que `repair` peut traiter.
    pub fn has_defects(&self) -> bool {
        !self.printable() || self.degenerate > 0 || self.duplicate_vertices > 0 || self.small_shells > 0 || self.attached_shells > 0
    }

    pub fn rows(&self) -> Vec<Row> {
        let holes = if self.open_edges > 0 {
            format!("{} ({} arêtes ouvertes)", self.holes, self.open_edges)
        } else {
            "0".to_string()
        };
        let mut shells = if self.small_shells > 0 {
            format!("{} dont {} minuscules", self.shells, self.small_shells)
        } else {
            self.shells.to_string()
        };
        if self.attached_shells > 0 {
            shells += &format!(" (+{} microvolumes attachés)", self.attached_shells);
        }
        vec![
            ("Trous", holes, self.open_edges > 0),
            ("Arêtes non-manifold", self.nonmanifold.to_string(), self.nonmanifold > 0),
            ("Faces mal orientées", self.flipped.to_string(), self.flipped > 0),
            ("Faces dégénérées", self.degenerate.to_string(), self.degenerate > 0),
            ("Faces en double", self.duplicate_faces.to_string(), self.duplicate_faces > 0),
            ("Sommets en double", self.duplicate_vertices.to_string(), self.duplicate_vertices > 0),
            ("Morceaux", shells, self.small_shells > 0 || self.attached_shells > 0),
            ("Contacts par un sommet", self.vertex_contacts.to_string(), self.vertex_contacts > 0),
            ("Surfaces qui se croisent", if self.intersections_limited { format!("≥ {} (partiel)", self.intersections) } else { self.intersections.to_string() }, self.intersections > 0 || self.intersections_limited),
        ]
    }
}

/// Ce que la réparation a fait.
#[derive(Clone, Copy, Default)]
pub struct Repaired {
    pub holes_filled: usize,
    pub faces_added: usize,
    pub flipped: usize,
    pub degenerate: usize,
    pub duplicates: usize,
    pub stray_faces: usize,
    pub small_shells: usize,
    pub attached_shells: usize,
    pub contacts_split: usize,
    pub vertices_split: usize,
    pub max_contact_offset: f64,
    pub welded_vertices: usize,
}

impl Repaired {
    pub fn summary(&self) -> String {
        let mut p = Vec::new();
        let mut add = |n: usize, one: &str, many: &str| {
            if n > 0 {
                p.push(format!("{n} {}", if n == 1 { one } else { many }));
            }
        };
        add(self.holes_filled, "trou bouché", "trous bouchés");
        add(self.flipped, "face retournée", "faces retournées");
        add(self.degenerate, "face dégénérée retirée", "faces dégénérées retirées");
        add(self.duplicates, "doublon retiré", "doublons retirés");
        add(self.stray_faces, "face parasite retirée", "faces parasites retirées");
        add(self.small_shells, "morceau minuscule retiré", "morceaux minuscules retirés");
        add(self.attached_shells, "microvolume attaché retiré", "microvolumes attachés retirés");
        add(self.contacts_split, "contact par arête séparé", "contacts par arête séparés");
        add(self.vertices_split, "contact par sommet séparé", "contacts par sommet séparés");
        add(self.welded_vertices, "sommet fusionné", "sommets fusionnés");
        if p.is_empty() {
            "aucune correction applicable".to_string()
        } else {
            p.join(", ")
        }
    }
}

// ---------------------------------------------------------------- soudure

struct Welded {
    /// Sommet soudé de chaque sommet du maillage.
    id: Vec<u32>,
    pos: Vec<DVec3>,
    /// Un sommet du maillage pour chaque sommet soudé.
    rep: Vec<u32>,
    diag: f64,
}

fn weld(mesh: &Mesh) -> Welded {
    let s = mesh.stats();
    // Grille centrée sur le modèle, et diagonale calculée sans dépendre de l'ordre des axes : les
    // retourner ou les échanger, comme le fait l'export vers le STL, ne déplace aucune case. Sinon
    // d'autres sommets seraient soudés après l'export, et le contrôle du fichier ne dirait plus la
    // même chose que celui du modèle.
    let (low, high) = (s.min.as_dvec3(), s.max.as_dvec3());
    let center = (low + high) / 2.0;
    let mut extent = (high - low).to_array();
    extent.sort_by(f64::total_cmp);
    let diag = extent.iter().map(|e| e * e).sum::<f64>().sqrt();
    let tol = (diag * 1e-6).max(1e-30);
    let mut map: FxMap<[i32; 3], u32> = HashMap::with_capacity_and_hasher(mesh.positions.len(), Default::default());
    let mut w = Welded {
        id: Vec::with_capacity(mesh.positions.len()),
        pos: Vec::new(),
        rep: Vec::new(),
        diag,
    };
    for (i, p) in mesh.positions.iter().enumerate() {
        let q = |k: usize| ((p[k] as f64 - center[k]) / tol).round() as i32;
        let next = w.pos.len() as u32;
        let id = *map.entry([q(0), q(1), q(2)]).or_insert(next);
        if id == next {
            w.pos.push(DVec3::new(p[0] as f64, p[1] as f64, p[2] as f64));
            w.rep.push(i as u32);
        }
        w.id.push(id);
    }
    w
}

/// Triangle sur les sommets soudés, avec les sommets d'origine pour garder les attributs.
#[derive(Clone, Copy)]
struct Tri {
    v: [u32; 3],
    /// Sommets du maillage de départ ; `NONE` : face ajoutée.
    c: [u32; 3],
    part: u32,
    flip: bool,
}

impl Tri {
    fn flip(&mut self) {
        self.v.swap(1, 2);
        self.c.swap(1, 2);
        self.flip = !self.flip;
    }

    fn area2(&self, pos: &[DVec3]) -> f64 {
        let [a, b, c] = self.v.map(|i| pos[i as usize]);
        (b - a).cross(c - a).length()
    }

    fn degenerate(&self, pos: &[DVec3]) -> bool {
        let [a, b, c] = self.v.map(|i| pos[i as usize]);
        let l2 = (b - a).length_squared().max((c - b).length_squared()).max((a - c).length_squared());
        (b - a).cross(c - a).length() <= FLAT * l2
    }

    /// Plus mince qu'un pas de flottant 32 bits de ses coordonnées : le fichier ne peut pas stocker
    /// cet écart, ses trois sommets sont alignés dans le modèle. Loin de l'origine, ce pas grandit,
    /// et une face assez longue y échappe à la règle relative de `degenerate`.
    fn thinner_than_storage(&self, pos: &[DVec3]) -> bool {
        let [a, b, c] = self.v.map(|i| pos[i as usize]);
        let l2 = (b - a).length_squared().max((c - b).length_squared()).max((a - c).length_squared());
        let reach = a.abs().max(b.abs()).max(c.abs()).max_element();
        (b - a).cross(c - a).length() <= reach * STORAGE * l2.sqrt()
    }
}

fn edge_key(a: u32, b: u32) -> u64 {
    let (lo, hi) = if a < b { (a, b) } else { (b, a) };
    ((lo as u64) << 32) | hi as u64
}

/// Triangles du maillage sans les faces écrasées par la soudure et sans les doublons.
/// Renvoie aussi le nombre de faces écrasées et de doublons.
fn clean_tris(mesh: &Mesh, w: &Welded, markers: Option<&mut Markers>) -> (Vec<Tri>, usize, usize) {
    clean_tris_tracked(mesh, w, markers, None)
}

fn clean_tris_tracked(mesh: &Mesh, w: &Welded, mut markers: Option<&mut Markers>, mut sources: Option<&mut Vec<u32>>) -> (Vec<Tri>, usize, usize) {
    let mut tris = Vec::with_capacity(mesh.triangle_count());
    let mut crushed = 0;
    let all = Part { first: 0, count: mesh.indices.len() as u32, texture: None };
    let parts = if mesh.parts.is_empty() { std::slice::from_ref(&all) } else { &mesh.parts[..] };
    for (k, p) in parts.iter().enumerate() {
        for (face, c) in mesh.indices[p.first as usize..(p.first + p.count) as usize].as_chunks::<3>().0.iter().enumerate() {
            let v = c.map(|i| w.id[i as usize]);
            if v[0] == v[1] || v[1] == v[2] || v[0] == v[2] {
                crushed += 1;
                if let Some(m) = markers.as_deref_mut() {
                    m.add(Kind::Degenerate, &c.map(|i| mesh.positions[i as usize].into()));
                }
            } else {
                tris.push(Tri { v, c: *c, part: k as u32, flip: false });
                if let Some(sources) = sources.as_deref_mut() { sources.push(p.first / 3 + face as u32); }
            }
        }
    }
    // Doublons : mêmes trois sommets, dans n'importe quel ordre
    let mut order: Vec<([u32; 3], u32)> = tris
        .iter()
        .enumerate()
        .map(|(i, t)| {
            let mut k = t.v;
            k.sort_unstable();
            (k, i as u32)
        })
        .collect();
    order.sort_unstable();
    let mut keep = vec![true; tris.len()];
    let mut dups = 0;
    let mut opposite = Vec::new();
    for g in order.chunk_by(|a, b| a.0 == b.0).filter(|g| g.len() > 1) {
        dups += g.len() - 1;
        for e in &g[1..] {
            keep[e.1 as usize] = false;
        }
        let dir = |t: &Tri| {
            let i = t.v.iter().position(|&x| x == g[0].0[0]).unwrap_or(0);
            t.v[(i + 1) % 3] < t.v[(i + 2) % 3]
        };
        let first = dir(&tris[g[0].1 as usize]);
        if g.iter().any(|e| dir(&tris[e.1 as usize]) != first) {
            opposite.push(g[0].1);
        }
    }
    // Deux faces opposées : une cloison entre deux volumes si d'autres faces touchent ses arêtes
    if !opposite.is_empty() {
        let mut count: FxMap<u64, u32> = HashMap::default();
        for &o in &opposite {
            let v = tris[o as usize].v;
            for k in 0..3 {
                count.insert(edge_key(v[k], v[(k + 1) % 3]), 0);
            }
        }
        for t in tris.iter().zip(&keep).filter(|(_, k)| **k).map(|(t, _)| t) {
            for k in 0..3 {
                if let Some(n) = count.get_mut(&edge_key(t.v[k], t.v[(k + 1) % 3])) {
                    *n += 1;
                }
            }
        }
        for &o in &opposite {
            let v = tris[o as usize].v;
            if (0..3).any(|k| count[&edge_key(v[k], v[(k + 1) % 3])] > 2) {
                keep[o as usize] = false;
                dups += 1;
            }
        }
    }
    if let Some(m) = markers {
        for (t, &kept) in tris.iter().zip(&keep) {
            if !kept {
                m.add(Kind::DuplicateFace, &t.c.map(|i| mesh.positions[i as usize].into()));
            }
        }
    }
    if let Some(sources) = sources {
        let mut it = keep.iter();
        sources.retain(|_| *it.next().unwrap_or(&true));
    }
    let mut it = keep.iter();
    tris.retain(|_| *it.next().unwrap_or(&true));
    (tris, crushed, dups)
}

// ---------------------------------------------------------------- voisinage

/// Voisinage des triangles.
struct Graph {
    /// Voisin par chaque côté à travers une arête manifold (`NONE` sinon).
    adj: Vec<[u32; 3]>,
    /// Les deux faces parcourent l'arête commune dans le même sens (orientation incohérente).
    same: Vec<[bool; 3]>,
    open_edges: usize,
    /// Arêtes à plus de deux faces : leurs triangles.
    nonmanifold: Vec<Vec<u32>>,
    /// Sommets qui participent déjà à une arête non-manifold.
    contact_vertices: Vec<u32>,
    /// Morceau de chaque triangle (reliés par n'importe quelle arête).
    shell: Vec<u32>,
    shells: usize,
    /// Triangles ayant une arête ouverte.
    has_open: Vec<bool>,
}

impl Graph {
    fn new(tris: &[Tri]) -> Graph {
        Self::with_edges(tris, |_, _| {})
    }

    fn with_edges(tris: &[Tri], mut edge: impl FnMut(u64, usize)) -> Graph {
        let n = tris.len();
        // Clé d'arête ; triangle, côté, sens
        let mut refs: Vec<(u64, u32)> = Vec::with_capacity(n * 3);
        for (i, t) in tris.iter().enumerate() {
            for k in 0..3 {
                let (a, b) = (t.v[k], t.v[(k + 1) % 3]);
                refs.push((edge_key(a, b), ((i as u32) << 3) | ((k as u32) << 1) | (a > b) as u32));
            }
        }
        refs.sort_unstable();
        let mut g = Graph {
            adj: vec![[NONE; 3]; n],
            same: vec![[false; 3]; n],
            open_edges: 0,
            nonmanifold: Vec::new(),
            contact_vertices: Vec::new(),
            shell: (0..n as u32).collect(),
            shells: 0,
            has_open: vec![false; n],
        };
        fn find(p: &mut [u32], mut x: u32) -> u32 {
            while p[x as usize] != x {
                let up = p[p[x as usize] as usize];
                p[x as usize] = up;
                x = up;
            }
            x
        }
        for group in refs.chunk_by(|a, b| a.0 == b.0) {
            if group.len() != 2 {
                edge(group[0].0, group.len());
            }
            let tri = |r: u32| r >> 3;
            let first = find(&mut g.shell, tri(group[0].1));
            for r in &group[1..] {
                let o = find(&mut g.shell, tri(r.1));
                g.shell[o as usize] = first;
            }
            match group {
                [r] => {
                    g.open_edges += 1;
                    g.has_open[tri(r.1) as usize] = true;
                }
                [a, b] => {
                    let (ra, rb) = (a.1, b.1);
                    let (ta, ka) = (tri(ra) as usize, ((ra >> 1) & 3) as usize);
                    let (tb, kb) = (tri(rb) as usize, ((rb >> 1) & 3) as usize);
                    let same = (ra & 1) == (rb & 1);
                    g.adj[ta][ka] = tb as u32;
                    g.same[ta][ka] = same;
                    g.adj[tb][kb] = ta as u32;
                    g.same[tb][kb] = same;
                }
                _ => {
                    g.nonmanifold.push(group.iter().map(|r| tri(r.1)).collect());
                    g.contact_vertices.extend([(group[0].0 >> 32) as u32, group[0].0 as u32]);
                }
            }
        }
        // Morceaux numérotés de 0 à shells - 1
        let mut number = vec![NONE; n];
        for i in 0..n as u32 {
            let root = find(&mut g.shell, i);
            if number[root as usize] == NONE {
                number[root as usize] = g.shells as u32;
                g.shells += 1;
            }
            g.shell[i as usize] = root;
        }
        for s in &mut g.shell {
            *s = number[*s as usize];
        }
        g.contact_vertices.sort_unstable();
        g.contact_vertices.dedup();
        g
    }

    /// Groupes de faces reliées par des arêtes manifold, orientables d'un seul tenant.
    /// Renvoie le groupe de chaque face, le nombre de groupes et la face à retourner ou non
    /// pour que le groupe soit cohérent (par rapport à sa première face).
    fn patches(&self) -> (Vec<u32>, usize, Vec<bool>) {
        let n = self.adj.len();
        let mut patch = vec![NONE; n];
        let mut flip = vec![false; n];
        let mut count = 0u32;
        let mut stack = Vec::new();
        for seed in 0..n {
            if patch[seed] != NONE {
                continue;
            }
            patch[seed] = count;
            stack.push(seed);
            while let Some(t) = stack.pop() {
                for k in 0..3 {
                    let o = self.adj[t][k];
                    if o != NONE && patch[o as usize] == NONE {
                        patch[o as usize] = count;
                        flip[o as usize] = flip[t] ^ self.same[t][k];
                        stack.push(o as usize);
                    }
                }
            }
            count += 1;
        }
        (patch, count as usize, flip)
    }

    /// Groupes qui forment une surface fermée à eux seuls.
    fn closed_patches(&self, patch: &[u32], count: usize) -> Vec<bool> {
        let mut closed = vec![true; count];
        for (i, open) in self.has_open.iter().enumerate() {
            if *open {
                closed[patch[i] as usize] = false;
            }
        }
        for group in &self.nonmanifold {
            let mut own: Vec<u32> = group.iter().map(|&t| patch[t as usize]).collect();
            own.sort_unstable();
            for g in own.chunk_by(|a, b| a == b) {
                if g.len() % 2 == 1 {
                    closed[g[0] as usize] = false;
                }
            }
        }
        closed
    }
}

/// Les nappes orientables d'un graphe (voir `Graph::patches`) et celles qui sont fermées.
struct Patches {
    patch: Vec<u32>,
    count: usize,
    flip: Vec<bool>,
    closed: Vec<bool>,
}

impl Patches {
    fn of(g: &Graph) -> Self {
        let (patch, count, flip) = g.patches();
        let closed = g.closed_patches(&patch, count);
        Self { patch, count, flip, closed }
    }
}

/// Nombre d'intersections d'une demi-droite avec des triangles (pair : dehors).
fn crossings(p: DVec3, tris: impl Iterator<Item = [DVec3; 3]>) -> usize {
    // Direction oblique : évite de passer exactement par les arêtes des pièces alignées sur les axes
    let d = DVec3::new(0.5773, 0.3137, 0.7539);
    let mut n = 0;
    for [a, b, c] in tris {
        let (e1, e2) = (b - a, c - a);
        let pv = d.cross(e2);
        let det = e1.dot(pv);
        if det.abs() < 1e-30 {
            continue;
        }
        let id = 1.0 / det;
        let tv = p - a;
        let u = tv.dot(pv) * id;
        if !(0.0..=1.0).contains(&u) {
            continue;
        }
        let q = tv.cross(e1);
        let v = d.dot(q) * id;
        if v < 0.0 || u + v > 1.0 {
            continue;
        }
        if e2.dot(q) * id > 0.0 {
            n += 1;
        }
    }
    n
}

/// Rend chaque groupe de faces cohérent et tourné vers l'extérieur. Les volumes intérieurs déjà
/// tournés vers le dedans restent tels quels : ce sont des cavités.
fn orient(tris: &mut [Tri], pos: &[DVec3]) {
    let g = Graph::new(tris);
    let patches = Patches::of(&g);
    orient_with(tris, pos, patches);
}

/// `orient` sur un graphe et des nappes déjà calculés pour ces mêmes faces.
fn orient_with(tris: &mut [Tri], pos: &[DVec3], patches: Patches) {
    let Patches { patch, count, mut flip, closed } = patches;
    let mut volume = vec![0f64; count];
    let mut flips = vec![0usize; count];
    let mut size = vec![0usize; count];
    let mut bbox = vec![(DVec3::splat(f64::MAX), DVec3::splat(f64::MIN)); count];
    let mut first = vec![NONE; count];
    for (i, t) in tris.iter().enumerate() {
        let k = patch[i] as usize;
        let [a, b, c] = t.v.map(|v| pos[v as usize]);
        // Autour du premier sommet du groupe : plus précis loin de l'origine
        if first[k] == NONE {
            first[k] = t.v[0];
        }
        let o = pos[first[k] as usize];
        let v = (a - o).dot((b - o).cross(c - o)) / 6.0;
        volume[k] += if flip[i] { -v } else { v };
        flips[k] += flip[i] as usize;
        size[k] += 1;
        for p in [a, b, c] {
            bbox[k].0 = bbox[k].0.min(p);
            bbox[k].1 = bbox[k].1.max(p);
        }
    }
    let mut budget = RAY_BUDGET;
    // Les faces de chaque groupe, rangées une seule fois et seulement s'il faut chercher une cavité.
    let mut members: Option<Vec<Vec<u32>>> = None;
    let invert: Vec<bool> = (0..count)
        .map(|k| {
            let e = bbox[k].1 - bbox[k].0;
            let tiny = (e.x * e.y * e.z).abs() * 1e-9;
            if !closed[k] || volume[k].abs() <= tiny {
                // Surface ouverte : l'orientation de la majorité
                return flips[k] * 2 > size[k];
            }
            volume[k] < 0.0 && !is_cavity(k, tris, pos, members.get_or_insert_with(|| {
                let mut members = vec![Vec::new(); count];
                for (i, &p) in patch.iter().enumerate() {
                    members[p as usize].push(i as u32);
                }
                members
            }), &closed, &bbox, &mut budget)
        })
        .collect();
    for (i, f) in flip.iter_mut().enumerate() {
        *f ^= invert[patch[i] as usize];
    }
    for (t, f) in tris.iter_mut().zip(&flip) {
        if *f {
            t.flip();
        }
    }
}

/// Tous les points échantillonnés du groupe sont à l'intérieur d'un autre volume fermé.
/// `members` : les faces de chaque groupe, dans l'ordre.
fn is_cavity(k: usize, tris: &[Tri], pos: &[DVec3], members: &[Vec<u32>], closed: &[bool], bbox: &[(DVec3, DVec3)], budget: &mut u64) -> bool {
    let inside_box = |o: usize| o != k && closed[o] && bbox[o].0.cmple(bbox[k].0).all() && bbox[o].1.cmpge(bbox[k].1).all();
    let enclosing: Vec<usize> = (0..closed.len()).filter(|&o| inside_box(o)).collect();
    let candidates: u64 = enclosing.iter().map(|&o| members[o].len() as u64).sum();
    const SAMPLES: usize = 8;
    let cost = candidates * SAMPLES as u64;
    if candidates == 0 || cost > *budget {
        return false;
    }
    *budget -= cost;
    let step = (members[k].len() / SAMPLES).max(1);
    let others: Vec<[DVec3; 3]> = enclosing.iter().flat_map(|&o| &members[o]).map(|&j| tris[j as usize].v.map(|v| pos[v as usize])).collect();
    members[k].iter().step_by(step).all(|&i| crossings_split(pos[tris[i as usize].v[0] as usize], &others) % 2 == 1)
}

/// `crossings` réparti sur les cœurs quand les faces sont nombreuses : même compte exact.
fn crossings_split(p: DVec3, tris: &[[DVec3; 3]]) -> usize {
    const ALONE: usize = 1 << 16;
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).min(tris.len() / ALONE);
    if threads <= 1 {
        return crossings(p, tris.iter().copied());
    }
    let chunk = tris.len().div_ceil(threads);
    std::thread::scope(|scope| {
        let parts: Vec<_> = tris.chunks(chunk).map(|part| scope.spawn(move || crossings(p, part.iter().copied()))).collect();
        parts.into_iter().map(|h| h.join().unwrap_or_else(|e| std::panic::resume_unwind(e))).sum()
    })
}

// ---------------------------------------------------------------- contrôle

/// Pour chaque morceau, s’il est minuscule.
fn small_shells(tris: &[Tri], pos: &[DVec3], g: &Graph) -> Vec<bool> {
    let mut area = vec![0f64; g.shells];
    for (i, t) in tris.iter().enumerate() {
        area[g.shell[i] as usize] += t.area2(pos);
    }
    let biggest = area.iter().cloned().fold(0.0, f64::max);
    area.iter().map(|&a| a < biggest * SMALL_SHELL).collect()
}

struct SmallPieces {
    shells: usize,
    attached: usize,
    faces: Vec<bool>,
}

/// Un microvolume fermé peut être accroché au modèle par une arête : le simple
/// comptage des composantes connexes le confond alors avec la grande surface. Un petit volume
/// détaillé et planté dans le modèle (une dent dans sa gencive) n'est pas un débris : il reste.
fn small_pieces(tris: &[Tri], pos: &[DVec3], g: &Graph, patches: &Patches) -> SmallPieces {
    let mut small = small_shells(tris, pos, g);
    let Patches { patch, count, closed, .. } = patches;
    let count = *count;
    let mut area = vec![0.0f64; count];
    let mut attached = vec![false; count];
    let mut independent_small = vec![false; count];
    for (i, t) in tris.iter().enumerate() {
        let k = patch[i] as usize;
        area[k] += t.area2(pos);
        independent_small[k] |= small[g.shell[i] as usize];
    }
    for group in &g.nonmanifold {
        for &t in group { attached[patch[t as usize] as usize] = true; }
    }
    let largest = area.iter().copied().fold(0.0f64, f64::max);
    let mut tiny: Vec<bool> = (0..count).map(|k| {
        attached[k] && closed[k] && !independent_small[k] && area[k] < largest * SMALL_SHELL
    }).collect();
    keep_planted(tris, pos, g, patches, &mut small, &mut tiny);
    SmallPieces {
        shells: small.iter().filter(|&&x| x).count(),
        attached: tiny.iter().filter(|&&x| x).count(),
        faces: (0..tris.len()).map(|i| small[g.shell[i] as usize] || tiny[patch[i] as usize]).collect(),
    }
}

/// Retire de `small` (morceaux) et de `tiny` (nappes attachées) les volumes fermés et détaillés qui
/// croisent le reste du modèle.
fn keep_planted(tris: &[Tri], pos: &[DVec3], g: &Graph, patches: &Patches, small: &mut [bool], tiny: &mut [bool]) {
    // Un numéro par candidat : les morceaux d'abord, puis les nappes attachées.
    let group = |i: usize| {
        let (shell, patch) = (g.shell[i] as usize, patches.patch[i] as usize);
        if small[shell] { Some(shell) } else { tiny[patch].then_some(small.len() + patch) }
    };
    if !small.contains(&true) && !tiny.contains(&true) {
        return;
    }
    let mut faces = vec![0usize; small.len() + tiny.len()];
    let mut open = vec![false; faces.len()];
    for i in 0..tris.len() {
        if let Some(k) = group(i) {
            faces[k] += 1;
            open[k] |= !patches.closed[patches.patch[i] as usize];
        }
    }
    let mut planted = vec![false; faces.len()];
    let detail: Vec<u32> = (0..tris.len() as u32)
        .filter(|&i| group(i as usize).is_some_and(|k| faces[k] >= DETAIL_FACES && !open[k]))
        .collect();
    if detail.is_empty() {
        return;
    }
    let corners = |i: usize| tris[i].v.map(|v| pos[v as usize]);
    let points: Vec<[f32; 3]> = detail.iter().flat_map(|&i| corners(i as usize).map(|p| p.as_vec3().to_array())).collect();
    let indices: Vec<u32> = (0..points.len() as u32).collect();
    let tree = crate::bvh::Bvh::build(&points, &indices);
    for i in (0..tris.len()).filter(|&i| group(i).is_none()) {
        let a = corners(i);
        // Les boîtes de l'arbre sont arrondies à 32 bits : une marge du même ordre.
        let (lo, hi) = (a[0].min(a[1]).min(a[2]).as_vec3(), a[0].max(a[1]).max(a[2]).as_vec3());
        let margin = lo.abs().max(hi.abs()) * f32::EPSILON;
        intersections::each_overlap(&tree, lo - margin, hi + margin, |f| {
            let j = detail[f] as usize;
            let Some(k) = group(j) else { return };
            if !planted[k] {
                let shared = tris[i].v.iter().filter(|v| tris[j].v.contains(v)).count();
                planted[k] = shared < 3 && intersections::intersection(a, corners(j), shared).is_some();
            }
        });
    }
    let shells = small.len();
    for k in (0..planted.len()).filter(|&k| planted[k]) {
        if k < shells { small[k] = false } else { tiny[k - shells] = false }
    }
}

fn remove_small_pieces(tris: &mut Vec<Tri>, pos: &[DVec3]) -> (usize, usize) {
    let g = Graph::new(tris);
    let pieces = small_pieces(tris, pos, &g, &Patches::of(&g));
    let mut flags = pieces.faces.into_iter();
    tris.retain(|_| !flags.next().unwrap_or(false));
    (pieces.shells, pieces.attached)
}

struct VertexFans {
    vertex: u32,
    /// Indices des coins (triangle × 3 + côté) de chaque nappe autour du sommet.
    groups: Vec<Vec<usize>>,
}

/// Deux nappes peuvent ne se toucher que par un sommet, même si toutes les arêtes
/// ont deux faces. Les coutures d'attributs ont déjà été soudées géométriquement.
fn vertex_fans(tris: &[Tri], g: &Graph, vertices: usize) -> Vec<VertexFans> {
    let mut heads = vec![NONE; vertices];
    let mut next = vec![NONE; tris.len() * 3];
    for (i, t) in tris.iter().enumerate() {
        for k in 0..3 {
            let corner = i * 3 + k;
            next[corner] = heads[t.v[k] as usize];
            heads[t.v[k] as usize] = corner as u32;
        }
    }
    let mut seen = vec![false; next.len()];
    let mut out = Vec::new();
    let (mut stack, mut flat, mut ranges) = (Vec::new(), Vec::new(), Vec::new());
    for (v, &head) in heads.iter().enumerate() {
        // Ces sommets sont déjà signalés avec leur arête ; les séparer attend
        // d'avoir traité l'arête pour éviter de créer des bords ouverts.
        if g.contact_vertices.binary_search(&(v as u32)).is_ok() { continue; }
        flat.clear();
        ranges.clear();
        let mut seed = head;
        while seed != NONE {
            if !seen[seed as usize] {
                let start = flat.len();
                stack.push(seed as usize);
                seen[seed as usize] = true;
                while let Some(corner) = stack.pop() {
                    flat.push(corner);
                    let (t, k) = (corner / 3, corner % 3);
                    for edge in [k, (k + 2) % 3] {
                        let other = g.adj[t][edge];
                        if other == NONE { continue; }
                        let other = other as usize;
                        if let Some(k) = tris[other].v.iter().position(|&x| x as usize == v) {
                            let c = other * 3 + k;
                            if !seen[c] { seen[c] = true; stack.push(c); }
                        }
                    }
                }
                ranges.push(start..flat.len());
            }
            seed = next[seed as usize];
        }
        if ranges.len() > 1 {
            ranges.sort_by_key(|r| std::cmp::Reverse(r.len()));
            out.push(VertexFans { vertex: v as u32, groups: ranges.iter().map(|r| flat[r.clone()].to_vec()).collect() });
        }
    }
    out
}

/// Compte les sommets strictement identiques (position et attributs).
fn duplicate_vertices(mesh: &Mesh, w: &Welded, mut markers: Option<&mut Markers>) -> usize {
    if w.pos.len() == mesh.positions.len() {
        return 0;
    }
    let mut seen: FxMap<[u32; 8], ()> = HashMap::with_capacity_and_hasher(mesh.positions.len(), Default::default());
    let mut count = 0;
    for i in 0..mesh.positions.len() {
        if seen.insert(vertex_key(mesh, i, w.id[i], 0, false, true), ()).is_some() {
            count += 1;
            if let Some(m) = markers.as_deref_mut() {
                m.add(Kind::DuplicateVertex, &[mesh.positions[i].into()]);
            }
        }
    }
    count
}

/// Identité d'un sommet : position soudée, partie, attributs.
fn vertex_key(mesh: &Mesh, i: usize, id: u32, part: u32, flip: bool, keep_normal: bool) -> [u32; 8] {
    let uv = mesh.uvs.as_ref().map_or([0.0; 2], |u| u[i]);
    let color = mesh.colors.as_ref().map_or([0; 4], |c| c[i]);
    let n = if keep_normal { mesh.normals[i] } else { [0.0; 3] };
    let s = if flip { -1.0 } else { 1.0 };
    [
        id,
        part,
        uv[0].to_bits(),
        uv[1].to_bits(),
        u32::from_le_bytes(color),
        (n[0] * s + 0.0).to_bits(),
        (n[1] * s + 0.0).to_bits(),
        (n[2] * s + 0.0).to_bits(),
    ]
}

#[cfg(test)]
mod inspection_tests {
    use super::*;

    #[test]
    fn a_far_vertex_that_moves_can_weld_two_still_ones_together() {
        // La soudure se règle sur la boîte du modèle : un coin qui bouge déplace ses cases, et deux
        // sommets immobiles tout proches peuvent se retrouver dans la même.
        let still = [[0.0, 0.0, 0.0], [5.0, 1.0, 0.0], [5.000_006, 1.0, 0.0]];
        let before = Mesh { positions: [still.as_slice(), &[[10.0, 0.0, 0.0]]].concat(), ..Default::default() };
        let after = Mesh { positions: [still.as_slice(), &[[10.000_006, 0.0, 0.0]]].concat(), ..Default::default() };
        let (wb, wa) = (weld(&before), weld(&after));
        assert_ne!(wb.id[1] == wb.id[2], wa.id[1] == wa.id[2]);
        assert!(!welded_alike(&before.positions, &wb.id, &after.positions, &wa.id));
        assert!(welded_alike(&before.positions, &wb.id, &before.positions, &wb.id));
        // Un sommet qui bouge sans toucher à la boîte ne change rien pour les autres.
        let mut nudged = before.clone();
        nudged.positions[1] = [5.0, 1.5, 0.0];
        assert!(welded_alike(&before.positions, &wb.id, &nudged.positions, &weld(&nudged).id));
    }

    #[test]
    fn removing_duplicates_does_not_pay_for_new_crossings() {
        // Une étape qui retire 5 faces en double et crée 2 croisements fait baisser le total
        // (7 → 6), mais laisse un modèle plus difficile : la découpe ou une reconstruction devront
        // traiter ces croisements, alors que les doublons se retiraient sans rien toucher.
        let before = Report { duplicate_faces: 5, intersections: 2, ..Default::default() };
        let after = Report { intersections: 4, ..Default::default() };
        assert!(after.remaining(false) < before.remaining(false));
        assert!(!after.improves(before, false));
        // Moins de croisements, au prix de faces plates qui ne gênent pas l'impression : un progrès.
        let cut = Report { duplicate_faces: 3, intersections: 1, degenerate: 2, ..Default::default() };
        assert!(cut.improves(before, false));
        // La découpe échange des croisements contre une arête que la chirurgie reprend juste après :
        // c'est son but, elle se juge sur les croisements ôtés et sur le total.
        let traded = Report { intersections: 1, nonmanifold: 1, ..Default::default() };
        let crossed = Report { intersections: 4, ..Default::default() };
        assert!(!traded.improves(crossed, false));
        assert!(traded.cut_improves(crossed, false));
        assert!(!Report { intersections: 4, nonmanifold: 1, ..Default::default() }.cut_improves(crossed, false));
    }

    #[test]
    fn a_face_thinner_than_a_float_step_of_its_coordinates_is_flat() {
        // Quatre sommets d'un texte en relief, alignés au pas de flottant près, loin de l'origine :
        // la face entre eux n'a pas d'épaisseur que le fichier puisse stocker.
        let pos = [
            DVec3::new(594.098876953125, 2334.23486328125, -5238.10107421875),
            DVec3::new(594.098876953125, 2332.96142578125, -5246.439453125),
            DVec3::new(594.098876953125, 2331.352783203125, -5256.9716796875),
        ];
        let tri = Tri { v: [2, 1, 0], c: [NONE; 3], part: 0, flip: false };
        assert!(tri.thinner_than_storage(&pos));
        // La même face près de l'origine : là, le fichier stocke cet écart, c'est une vraie face.
        let near = pos.map(|p| p - pos[0]);
        assert!(!tri.thinner_than_storage(&near));
    }

    fn tetrahedron() -> Mesh {
        let mut mesh = Mesh {
            positions: vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 10.0]],
            indices: vec![0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3],
            ..Default::default()
        };
        mesh.recompute_normals();
        mesh
    }

    #[test]
    fn identical_vertices_are_merged_but_a_different_normal_or_part_is_kept() {
        let mut mesh = tetrahedron();
        mesh.normals = vec![[0.0, 0.0, 1.0]; 4];
        // Les sommets 4, 5 et 6 copient le sommet 0 ; 5 a une autre normale, 6 une autre partie
        mesh.positions.extend([[0.0; 3]; 3]);
        mesh.normals.extend([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
        mesh.indices[0] = 4;
        mesh.indices[3] = 5;
        mesh.indices[6] = 6;
        merge_identical_vertices(&mut mesh, &[0, 0, 0, 0, 0, 0, 1]);
        assert_eq!(mesh.positions.len(), 6);
        assert_eq!(mesh.normals.len(), 6);
        assert_eq!(&mesh.indices[..9], &[0, 2, 1, 4, 1, 3, 5, 3, 2]);
    }

    fn verified_inspection(mesh: &Mesh) -> Inspection {
        let (positions, indices, normals) = (mesh.positions.clone(), mesh.indices.clone(), mesh.normals.clone());
        let inspection = inspect(mesh);
        assert_eq!(inspection.report, check(mesh));
        assert_eq!(mesh.positions, positions);
        assert_eq!(mesh.indices, indices);
        assert_eq!(mesh.normals, normals);
        for (kind, count) in [
            (Kind::OpenEdge, inspection.report.open_edges),
            (Kind::NonManifold, inspection.report.nonmanifold),
            (Kind::Flipped, inspection.report.flipped),
            (Kind::Degenerate, inspection.report.degenerate),
            (Kind::DuplicateFace, inspection.report.duplicate_faces),
            (Kind::DuplicateVertex, inspection.report.duplicate_vertices),
            (Kind::VertexContact, inspection.report.vertex_contacts),
            (Kind::Intersection, inspection.report.intersections),
        ] {
            assert_eq!(inspection.markers.total(kind), count, "{kind:?}");
        }
        inspection
    }

    /// Des petits tétraèdres fermés avec une arête de l'ordre d'une case : la grille décide de leur sort.
    fn tetrahedra_with_short_edges() -> Mesh {
        let mut mesh = Mesh::default();
        for i in 0..1000 {
            let c = [(i % 10) as f32 * 7.3 - 20.0, (i / 10 % 10) as f32 * 6.1 + 3.0, (i / 100) as f32 * 5.7 - 41.0];
            let at = |x: f32, y: f32, z: f32| [c[0] + x, c[1] + y, c[2] + z];
            let (gap, base) = (4e-5 + i as f32 * 2e-8, mesh.positions.len() as u32);
            mesh.positions.extend([at(0.0, 0.0, 0.0), at(gap, gap, -gap), at(3.0, 0.0, 0.0), at(0.0, 3.0, 0.0), at(0.0, 0.0, 3.0)]);
            // Deux tétraèdres accolés par la face (2, 3, 4), sommets 0 et 1 presque confondus
            mesh.indices.extend([0, 3, 2, 0, 2, 4, 0, 4, 3, 1, 2, 3, 1, 4, 2, 1, 3, 4].map(|k| base + k));
        }
        mesh.recompute_normals();
        mesh
    }

    #[test]
    fn the_report_does_not_depend_on_the_vertical_axis() {
        use crate::mesh::UpAxis;
        let mesh = tetrahedra_with_short_edges();
        let report = check(&mesh);
        let welded = weld(&mesh).pos.len();
        assert!(welded < mesh.positions.len() && welded > 4 * 1000, "la grille doit trancher : {welded} sommets soudés");
        assert_eq!(check(&mesh.transformed(UpAxis::Y, UpAxis::Z, 1.0)), report);
        assert_eq!(check(&mesh.transformed(UpAxis::Z, UpAxis::Y, 1.0)), report);
    }

    #[test]
    fn a_real_gap_stays_visible_whatever_the_vertical_axis() {
        use crate::mesh::UpAxis;
        // Un tétraèdre dont une face ne touche pas ses voisines : un écart de mille cases
        let mut mesh = tetrahedron();
        let gap = 10.0 * 3f32.sqrt() * 1e-6 * 1000.0;
        mesh.positions.push([gap, gap, gap]);
        mesh.normals.push([0.0, 0.0, 1.0]);
        mesh.indices[0] = 4;
        let report = check(&mesh);
        assert!(report.open_edges > 0 && !report.printable(), "{report:?}");
        assert_eq!(check(&mesh.transformed(UpAxis::Y, UpAxis::Z, 1.0)), report);
    }

    #[test]
    fn a_model_far_from_the_origin_keeps_its_vertices() {
        // Un millier de cases par unité, dix millions d'unités : une grille calée sur l'origine en
        // i32 déborderait et mettrait tous les sommets dans la même case.
        let mut mesh = tetrahedron();
        for p in &mut mesh.positions {
            *p = [p[0] + 1e7, p[1] - 1e7, p[2] + 1e7];
        }
        assert_eq!(weld(&mesh).pos.len(), 4);
        assert!(check(&mesh).printable());
    }

    #[test]
    fn closed_surface_has_no_markers_even_across_attribute_seams() {
        let tetra = tetrahedron();
        let mut seams = Mesh::default();
        for (i, t) in tetra.indices.chunks_exact(3).enumerate() {
            let base = seams.positions.len() as u32;
            seams.positions.extend(t.iter().map(|&v| tetra.positions[v as usize]));
            seams.indices.extend([base, base + 1, base + 2]);
            seams.colors.get_or_insert_default().extend([[i as u8, 0, 0, 255]; 3]);
        }
        seams.recompute_normals();
        let inspection = verified_inspection(&seams);
        assert!(inspection.report.printable());
        assert_eq!(inspection.markers.len(None), 0);
    }

    #[test]
    fn crossing_closed_shells_are_not_declared_printable() {
        let mut mesh = tetrahedron();
        let shifted = tetrahedron();
        let offset = mesh.positions.len() as u32;
        mesh.positions.extend(shifted.positions.iter().map(|p| [p[0] + 2.0, p[1] + 2.0, p[2] + 2.0]));
        mesh.indices.extend(shifted.indices.iter().map(|&i| i + offset));
        mesh.recompute_normals();
        let inspection = verified_inspection(&mesh);
        assert_eq!(inspection.report.open_edges, 0);
        assert!(inspection.report.intersections > 0);
        assert!(!inspection.report.printable());
        assert!(!Report { intersections_limited: true, ..Default::default() }.printable());
        assert!(inspection.markers.entries(Some(Kind::Intersection)).all(|(_, m)| m.points().iter().all(|p| p.is_finite())));
    }

    #[test]
    fn missing_face_marks_exactly_its_three_boundary_edges() {
        let mut mesh = tetrahedron();
        mesh.indices.truncate(9);
        let inspection = verified_inspection(&mesh);
        assert_eq!(inspection.report.holes, 1);
        assert_eq!(inspection.report.open_edges, 3);
        for (_, marker) in inspection.markers.entries(Some(Kind::OpenEdge)) {
            for point in marker.points() {
                assert!((point.element_sum() - 10.0).abs() < 1e-5);
            }
        }
    }

    #[test]
    fn shared_edge_and_flipped_face_are_localized() {
        let mut mesh = tetrahedron();
        mesh.positions.push([0.0, -5.0, 5.0]);
        mesh.indices.extend([0, 1, 4]);
        mesh.recompute_normals();
        let inspection = verified_inspection(&mesh);
        assert_eq!(inspection.report.nonmanifold, 1);
        let marker = inspection.markers.entries(Some(Kind::NonManifold)).next().unwrap().1;
        assert_eq!(marker.points(), &[glam::Vec3::ZERO, glam::Vec3::new(10.0, 0.0, 0.0)]);

        let mut flipped = tetrahedron();
        flipped.indices.swap(1, 2);
        let inspection = verified_inspection(&flipped);
        assert!(inspection.report.flipped > 0);
    }

    #[test]
    fn duplicates_and_collapsed_faces_have_original_coordinates() {
        let mut mesh = tetrahedron();
        mesh.indices.extend([0, 2, 1, 0, 0, 1]);
        mesh.positions.push(mesh.positions[0]);
        mesh.normals.push(mesh.normals[0]);
        let inspection = verified_inspection(&mesh);
        assert_eq!(inspection.report.duplicate_faces, 1);
        assert_eq!(inspection.report.degenerate, 1);
        assert_eq!(inspection.report.duplicate_vertices, 1);
        let point = inspection.markers.entries(Some(Kind::DuplicateVertex)).next().unwrap().1;
        assert_eq!(point.points(), &[glam::Vec3::ZERO]);
    }

    /// Ajoute une petite boule fermée de 168 faces.
    fn add_ball(mesh: &mut Mesh, center: [f32; 3], radius: f32) {
        let (rings, around) = (8u32, 12u32);
        let base = mesh.positions.len() as u32;
        mesh.positions.push([center[0], center[1], center[2] + radius]);
        for r in 1..rings {
            let a = std::f32::consts::PI * r as f32 / rings as f32;
            for k in 0..around {
                let b = std::f32::consts::TAU * (k as f32 + 0.3) / around as f32;
                mesh.positions.push([center[0] + radius * a.sin() * b.cos(), center[1] + radius * a.sin() * b.sin(), center[2] + radius * a.cos()]);
            }
        }
        let last = mesh.positions.len() as u32;
        mesh.positions.push([center[0], center[1], center[2] - radius]);
        let at = |r: u32, k: u32| base + 1 + (r - 1) * around + k % around;
        for k in 0..around {
            mesh.indices.extend([base, at(1, k), at(1, k + 1), last, at(rings - 1, k + 1), at(rings - 1, k)]);
            for r in 1..rings - 1 {
                mesh.indices.extend([at(r, k), at(r + 1, k), at(r + 1, k + 1), at(r, k), at(r + 1, k + 1), at(r, k + 1)]);
            }
        }
        mesh.recompute_normals();
    }

    #[test]
    fn a_small_detail_planted_in_the_model_is_kept_but_floating_debris_goes() {
        let mut floating = tetrahedron();
        add_ball(&mut floating, [2.0, 2.0, -1.0], 0.05);
        assert_eq!(check(&floating).small_shells, 1);
        assert_eq!(repair(&floating, true, true).1.small_shells, 1);

        let mut planted = tetrahedron();
        add_ball(&mut planted, [2.0, 2.0, 0.01], 0.05);
        let before = check(&planted);
        assert_eq!((before.shells, before.small_shells), (2, 0), "{before:?}");
        let (kept, done) = repair(&planted, true, true);
        assert_eq!(done.small_shells, 0);
        assert_eq!(check(&kept).shells, 2);
    }

    #[test]
    fn a_planted_crumb_without_detail_is_still_debris() {
        let mut mesh = tetrahedron();
        let base = mesh.positions.len() as u32;
        let tiny = tetrahedron();
        mesh.positions.extend(tiny.positions.iter().map(|p| [2.0 + p[0] * 0.001, 2.0 + p[1] * 0.001, p[2] * 0.001 - 0.002]));
        mesh.indices.extend(tiny.indices.iter().map(|i| i + base));
        mesh.recompute_normals();
        assert_eq!(repair(&mesh, true, true).1.small_shells, 1);
    }

    #[test]
    fn tiny_shell_marks_its_faces_and_repaired_mesh_has_fresh_diagnostics() {
        let mut mesh = tetrahedron();
        let tiny = tetrahedron();
        let base = mesh.positions.len() as u32;
        mesh.positions.extend(tiny.positions.iter().map(|p| [p[0] * 0.001 + 20.0, p[1] * 0.001, p[2] * 0.001]));
        mesh.indices.extend(tiny.indices.iter().map(|i| i + base));
        mesh.recompute_normals();
        let inspection = verified_inspection(&mesh);
        assert_eq!(inspection.report.small_shells, 1);
        assert_eq!(inspection.markers.total(Kind::SmallShell), 4);
        let (fixed, _) = repair(&mesh, false, true);
        assert_eq!(verified_inspection(&fixed).markers.len(None), 0);
        let (kept, _) = repair(&mesh, false, false);
        assert_eq!(verified_inspection(&kept).report.small_shells, 1);
    }

    /// Octaèdre : 6 sommets, 8 faces toutes orientées vers l'extérieur.
    fn octahedron() -> Mesh {
        let mut mesh = Mesh {
            positions: vec![[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]],
            indices: vec![0, 1, 2, 1, 0, 5, 2, 1, 3, 0, 2, 4, 3, 1, 5, 4, 2, 3, 5, 0, 4, 3, 5, 4],
            ..Default::default()
        };
        mesh.recompute_normals();
        mesh
    }

    /// Les mêmes faces, avec d'autres numéros de sommets.
    fn renumbered(mesh: &Mesh, numbers: &[u32]) -> Mesh {
        let mut positions = mesh.positions.clone();
        for (old, &new) in numbers.iter().enumerate() {
            positions[new as usize] = mesh.positions[old];
        }
        let indices = mesh.indices.iter().map(|&v| numbers[v as usize]).collect();
        let mut other = Mesh { positions, indices, ..Default::default() };
        other.recompute_normals();
        other
    }

    fn all_orders(n: u32) -> Vec<Vec<u32>> {
        fn extend(start: &mut Vec<u32>, n: u32, out: &mut Vec<Vec<u32>>) {
            if start.len() == n as usize {
                out.push(start.clone());
            }
            for v in 0..n {
                if !start.contains(&v) {
                    start.push(v);
                    extend(start, n, out);
                    start.pop();
                }
            }
        }
        let mut out = Vec::new();
        extend(&mut Vec::new(), n, &mut out);
        out
    }

    fn loops_followed(mesh: &Mesh) -> usize {
        let w = weld(mesh);
        let (mut tris, _, _) = clean_tris_tracked(mesh, &w, None, None);
        orient(&mut tris, &w.pos);
        boundary_loops(&tris).len()
    }

    #[test]
    fn holes_do_not_depend_on_the_vertex_numbering() {
        // Trois feuillets sur l'arête 4-1, et un triangle posé sur deux d'entre eux : selon le
        // sommet où elle part, la marche le long des bords s'arrête sur une arête multiple
        let mut mesh = Mesh {
            positions: octahedron().positions,
            indices: vec![4, 1, 5, 2, 3, 0, 4, 1, 3, 4, 1, 0],
            ..Default::default()
        };
        mesh.recompute_normals();
        let mut followed = std::collections::BTreeSet::new();
        for numbers in all_orders(6) {
            let other = renumbered(&mesh, &numbers);
            followed.insert(loops_followed(&other));
            let report = check(&other);
            assert_eq!((report.holes, report.open_edges), (1, 9), "{numbers:?}");
        }
        assert!(followed.len() > 1, "ce maillage doit garder le cas qui faisait varier le compte : {followed:?}");
    }

    #[test]
    fn holes_touching_at_several_vertices_do_not_depend_on_the_face_order() {
        // La face (0, 1, 2) perd ses trois voisines : trois trous qui se touchent deux à deux, et
        // qu'on peut suivre en deux ou en trois boucles
        let mesh = octahedron();
        let faces: Vec<&[u32]> = mesh.indices.chunks_exact(3).enumerate().filter(|(i, _)| ![1, 2, 3].contains(i)).map(|(_, f)| f).collect();
        let mut followed = std::collections::BTreeSet::new();
        for order in all_orders(faces.len() as u32) {
            let indices = order.iter().flat_map(|&f| faces[f as usize].iter().copied()).collect();
            let mut other = Mesh { positions: mesh.positions.clone(), indices, ..Default::default() };
            other.recompute_normals();
            followed.insert(loops_followed(&other));
            let report = check(&other);
            assert_eq!((report.holes, report.open_edges), (1, 9), "{order:?}");
        }
        assert_eq!(followed.into_iter().collect::<Vec<_>>(), [2, 3]);
    }

    #[test]
    fn holes_touching_at_one_vertex_stay_two_holes() {
        // Deux faces retirées qui ne partagent que le sommet 2 : un bord en huit
        let mut mesh = octahedron();
        let kept: Vec<u32> = mesh.indices.chunks_exact(3).enumerate().filter(|(i, _)| ![0, 5].contains(i)).flat_map(|(_, f)| f.iter().copied()).collect();
        mesh.indices = kept;
        for numbers in all_orders(6) {
            let other = renumbered(&mesh, &numbers);
            assert_eq!(loops_followed(&other), 2, "{numbers:?}");
            assert_eq!(check(&other).holes, 2, "{numbers:?}");
        }
    }

    #[test]
    fn a_closed_border_counts_even_when_its_faces_disagree() {
        // Trois feuillets sur une même arête : leurs bords se referment, mais aucune marche dans le
        // sens des faces ne peut en faire le tour
        let mut mesh = Mesh {
            positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0]],
            indices: vec![0, 1, 2, 0, 1, 3, 0, 1, 4],
            ..Default::default()
        };
        mesh.recompute_normals();
        assert_eq!(loops_followed(&mesh), 0);
        let report = check(&mesh);
        assert_eq!((report.holes, report.open_edges, report.nonmanifold), (1, 6, 1));
    }

    #[test]
    fn heavily_damaged_mesh_keeps_full_counts_with_bounded_markers() {
        let mut mesh = Mesh::default();
        for i in 0..2100 {
            let x = i as f32 * 3.0;
            let base = mesh.positions.len() as u32;
            mesh.positions.extend([[x, 0.0, 0.0], [x + 1.0, 0.0, 0.0], [x, 1.0, 0.0]]);
            mesh.indices.extend([base, base + 1, base + 2]);
        }
        mesh.recompute_normals();
        let inspection = verified_inspection(&mesh);
        assert_eq!(inspection.report.open_edges, 6300);
        assert_eq!(inspection.report.holes, 2100);
        assert_eq!(inspection.markers.len(Some(Kind::OpenEdge)), 2000);
        assert_eq!(inspection.markers.total(Kind::OpenEdge), 6300);
    }
}

/// Analyse le maillage sans le modifier.
/// La reconstruction par l'extérieur seule, sans le reste du parcours de réparation.
pub fn rebuild_from_outside(mesh: &Mesh, remove_small: bool, unit_mm: f32, analysis: Analysis<'_>) -> anyhow::Result<volume::Rebuilt> {
    envelope::rebuild(mesh, remove_small, unit_mm, analysis)
}

pub fn check(mesh: &Mesh) -> Report {
    check_with(mesh, Analysis::Quick)
}

pub fn check_with(mesh: &Mesh, analysis: Analysis<'_>) -> Report {
    analyze(mesh, None, None, None, true, analysis)
}

/// Vrai si les sommets restés en place sont soudés entre eux comme avant le déplacement des autres :
/// deux faces immobiles partagent alors les mêmes sommets, et leur croisement se juge comme avant.
pub(super) fn welded_alike(before: &[[f32; 3]], ids_before: &[u32], after: &[[f32; 3]], ids_after: &[u32]) -> bool {
    let size = |ids: &[u32]| ids.iter().max().map_or(0, |m| *m as usize + 1);
    let (mut forward, mut backward) = (vec![u32::MAX; size(ids_before)], vec![u32::MAX; size(ids_after)]);
    for v in 0..before.len().min(after.len()) {
        if before[v] != after[v] {
            continue;
        }
        let (a, b) = (ids_before[v], ids_after[v]);
        let (f, g) = (&mut forward[a as usize], &mut backward[b as usize]);
        if *f == u32::MAX && *g == u32::MAX {
            (*f, *g) = (b, a);
        } else if *f != b || *g != a {
            return false;
        }
    }
    before.len() == after.len()
}

/// Le contrôle d'un maillage dont on sait déjà qu'aucune face n'en croise une autre : tout le reste
/// est contrôlé comme d'habitude, sans refaire la recherche des croisements.
pub(super) fn check_without_crossings(mesh: &Mesh, analysis: Analysis<'_>) -> Report {
    analyze(mesh, None, None, None, false, analysis)
}

/// Le contrôle d'un maillage tiré de celui que `known` décrit : les croisements ne sont cherchés
/// qu'autour des faces nouvelles quand c'est sûr, sinon partout. Même bilan dans les deux cas.
fn check_from(mesh: &Mesh, known: &intersections::Known<'_>, analysis: Analysis<'_>) -> Report {
    let crossings = {
        let _t = analysis::timing::span("croisements connus");
        known.crossings(mesh, &weld(mesh).id, analysis)
    };
    match crossings {
        Some(pairs) => {
            let mut report = analyze(mesh, None, None, None, false, analysis);
            report.intersections = pairs.len();
            report
        }
        None => check_with(mesh, analysis),
    }
}

/// Le contrôle, avec les paires de faces qui se croisent ; `None` si la recherche a été limitée.
/// Évite de refaire la recherche quand on veut ensuite savoir où sont les croisements.
pub(super) fn check_with_pairs(mesh: &Mesh, analysis: Analysis<'_>) -> (Report, Option<Vec<(usize, usize)>>) {
    let mut pairs = Vec::new();
    let report = analyze(mesh, None, None, Some(&mut pairs), true, analysis);
    (report, (!report.intersections_limited).then_some(pairs))
}

/// Analyse et localise les défauts sans modifier la géométrie ni ses attributs.
pub fn inspect(mesh: &Mesh) -> Inspection {
    inspect_with(mesh, Analysis::Quick)
}

pub fn inspect_with(mesh: &Mesh, analysis: Analysis<'_>) -> Inspection {
    let mut markers = Markers::default();
    let mut components = crate::components::Components::default();
    let report = analyze(mesh, Some(&mut markers), Some(&mut components), None, true, analysis);
    Inspection { report, markers, components }
}

fn analyze(mesh: &Mesh, mut markers: Option<&mut Markers>, components: Option<&mut crate::components::Components>, pairs: Option<&mut Vec<(usize, usize)>>, scan_crossings: bool, analysis: Analysis<'_>) -> Report {
    let cancelled = || Report { intersections_limited: true, ..Default::default() };
    let _t = analysis::timing::span("contrôle");
    if analysis.cancelled() { return cancelled(); }
    analysis.detail("Soudure des sommets pour le contrôle");
    let t = analysis::timing::span("soudure");
    let w = weld(mesh);
    drop(t);
    if analysis.cancelled() { return cancelled(); }
    let (intersections, intersections_limited, tree) = if scan_crossings {
        analysis.detail("Préparation de la recherche");
        let t = analysis::timing::span("arbre");
        let tree = crate::bvh::Bvh::build(&mesh.positions, &mesh.indices);
        drop(t);
        if analysis.cancelled() { return cancelled(); }
        let t = analysis::timing::span("croisements");
        let (intersections, limited) = intersections::scan(mesh, &w.id, &tree, markers.as_deref_mut(), pairs, analysis);
        drop(t);
        (intersections, limited, Some(tree))
    } else {
        (0, false, None)
    };
    let _t = analysis::timing::span("raccords et orientation");
    if analysis.cancelled() { return cancelled(); }
    analysis.detail("Contrôle des raccords et de l'orientation");
    let mut sources = Vec::new();
    let tracked = components.as_ref().map(|_| &mut sources);
    let t = analysis::timing::span("faces");
    let (mut tris, crushed, duplicate_faces) = clean_tris_tracked(mesh, &w, markers.as_deref_mut(), tracked);
    drop(t);
    let t = analysis::timing::span("graphe");
    let degenerate = crushed + tris.iter().filter(|t| t.degenerate(&w.pos)).count();
    let g = Graph::with_edges(&tris, |key, count| {
        if let Some(m) = markers.as_deref_mut() {
            let kind = if count == 1 { Kind::OpenEdge } else { Kind::NonManifold };
            m.add(kind, &[w.pos[(key >> 32) as usize].as_vec3(), w.pos[(key as u32) as usize].as_vec3()]);
        }
    });
    if let Some(components) = components {
        *components = crate::components::Components::from_partition(mesh, &w.id, &sources, &g.shell, g.shells);
        if let Some(tree) = tree {
            components.set_bvh(tree);
        }
    }
    let patches = Patches::of(&g);
    drop(t);
    let t = analysis::timing::span("morceaux");
    let pieces = small_pieces(&tris, &w.pos, &g, &patches);
    drop(t);
    let t = analysis::timing::span("éventails");
    let fans = vertex_fans(&tris, &g, w.pos.len());
    drop(t);
    let t = analysis::timing::span("sommets en double");
    let report = Report {
        holes: 0,
        open_edges: g.open_edges,
        nonmanifold: g.nonmanifold.len(),
        flipped: 0,
        degenerate,
        duplicate_faces,
        duplicate_vertices: duplicate_vertices(mesh, &w, markers.as_deref_mut()),
        shells: g.shells,
        small_shells: pieces.shells,
        attached_shells: pieces.attached,
        vertex_contacts: fans.len(),
        intersections,
        intersections_limited,
    };
    if let Some(m) = markers.as_deref_mut() {
        for (i, t) in tris.iter().enumerate() {
            let points = t.v.map(|v| w.pos[v as usize].as_vec3());
            if t.degenerate(&w.pos) { m.add(Kind::Degenerate, &points); }
            if pieces.faces[i] { m.add(Kind::SmallShell, &points); }
        }
        for fan in &fans { m.add(Kind::VertexContact, &[w.pos[fan.vertex as usize].as_vec3()]); }
    }
    drop(t);
    // Mêmes faces que pour le graphe : ses nappes servent aussi à l'orientation.
    let t = analysis::timing::span("orientation");
    orient_with(&mut tris, &w.pos, patches);
    drop(t);
    let _t = analysis::timing::span("trous");
    if let Some(m) = markers {
        for t in tris.iter().filter(|t| t.flip) {
            m.add(Kind::Flipped, &t.v.map(|v| w.pos[v as usize].as_vec3()));
        }
    }
    Report {
        holes: count_holes(&tris),
        flipped: tris.iter().filter(|t| t.flip).count(),
        ..report
    }
}

// ---------------------------------------------------------------- réparation

/// Boucles au bord des trous, dans le sens où les faces de remplissage doivent les parcourir,
/// avec la partie d'une face voisine.
fn boundary_loops(tris: &[Tri]) -> Vec<(Vec<u32>, u32)> {
    let mut count: FxMap<u64, u32> = HashMap::with_capacity_and_hasher(tris.len(), Default::default());
    for t in tris {
        for k in 0..3 {
            *count.entry(edge_key(t.v[k], t.v[(k + 1) % 3])).or_insert(0) += 1;
        }
    }
    let mut out: FxMap<u32, Vec<(u32, u32)>> = HashMap::default();
    for t in tris {
        for k in 0..3 {
            let (a, b) = (t.v[k], t.v[(k + 1) % 3]);
            if count[&edge_key(a, b)] == 1 {
                out.entry(b).or_default().push((a, t.part));
            }
        }
    }
    let mut starts: Vec<u32> = out.keys().copied().collect();
    starts.sort_unstable();
    let mut loops = Vec::new();
    for s in starts {
        while let Some((first, part)) = out.get_mut(&s).and_then(Vec::pop) {
            // Marche le long du bord ; un sommet déjà vu referme une boucle (bords en huit compris)
            let mut path = vec![s];
            let mut on_path: FxMap<u32, usize> = HashMap::default();
            on_path.insert(s, 0);
            let mut cur = first;
            loop {
                if let Some(&k) = on_path.get(&cur) {
                    if path.len() - k >= 3 {
                        loops.push((path[k..].to_vec(), part));
                    }
                    for v in path.drain(k + 1..) {
                        on_path.remove(&v);
                    }
                } else {
                    on_path.insert(cur, path.len());
                    path.push(cur);
                }
                let tail = path[path.len() - 1];
                match out.get_mut(&tail).and_then(Vec::pop) {
                    Some((next, _)) => cur = next,
                    None => break,
                }
            }
        }
    }
    loops
}

/// Nombre de trous du bilan, qui ne dépend ni de l'ordre des sommets ni de celui des faces : les
/// arêtes ouvertes sont vues comme un graphe, et chaque bloc de ce graphe qui contient une boucle
/// compte pour un trou (deux blocs n'ont qu'un sommet en commun : un bord en huit fait deux trous).
/// `boundary_loops` ne convient pas ici : sa marche suit le sens des faces, et là où des bords se
/// touchent, le sommet de départ et l'ordre des faces décident quel bout suit quel bout, donc combien
/// de boucles sortent. Elle ne referme pas non plus un bord dont les faces se contredisent, qui reste
/// pourtant un contour ouvert. Ici, des bords qui se touchent en plusieurs sommets comptent pour un
/// seul trou. Un bout de bord qui ne referme rien (accroché à une arête multiple) ne compte pas : il
/// reste dans les arêtes ouvertes.
fn count_holes(tris: &[Tri]) -> usize {
    let mut count: FxMap<u64, u32> = HashMap::with_capacity_and_hasher(tris.len(), Default::default());
    for t in tris {
        for k in 0..3 {
            *count.entry(edge_key(t.v[k], t.v[(k + 1) % 3])).or_insert(0) += 1;
        }
    }
    let mut ids: FxMap<u32, u32> = HashMap::default();
    let mut around: Vec<Vec<u32>> = Vec::new();
    for (&key, _) in count.iter().filter(|(_, n)| **n == 1) {
        let [a, b] = [(key >> 32) as u32, key as u32].map(|v| {
            *ids.entry(v).or_insert_with(|| {
                around.push(Vec::new());
                around.len() as u32 - 1
            })
        });
        around[a as usize].push(b);
        around[b as usize].push(a);
    }
    // Parcours en profondeur, sans récursion : un bord peut compter des millions d'arêtes.
    // `first` : rang de visite d'un sommet ; `low` : le plus ancien sommet que ses descendants rejoignent.
    let mut first = vec![0u32; around.len()];
    let mut low = vec![0u32; around.len()];
    let mut visited = 0;
    let mut holes = 0;
    for root in 0..around.len() as u32 {
        if first[root as usize] != 0 {
            continue;
        }
        visited += 1;
        first[root as usize] = visited;
        low[root as usize] = visited;
        let mut stack = vec![(root, NONE, 0usize)];
        while let Some(top) = stack.last_mut() {
            let (v, parent) = (top.0 as usize, top.1);
            if let Some(&next) = around[v].get(top.2) {
                top.2 += 1;
                if next == parent {
                    continue;
                }
                if first[next as usize] == 0 {
                    visited += 1;
                    first[next as usize] = visited;
                    low[next as usize] = visited;
                    stack.push((next, v as u32, 0));
                } else {
                    low[v] = low[v].min(first[next as usize]);
                }
            } else {
                stack.pop();
                if let Some(&(up, ..)) = stack.last() {
                    let up = up as usize;
                    low[up] = low[up].min(low[v]);
                    // Ce sous-arbre revient juste à `up` : un bloc se ferme, et il contient une boucle.
                    // S'il ne revient même pas à `up`, l'arête est un simple bout de bord.
                    if low[v] == first[up] {
                        holes += 1;
                    }
                }
            }
        }
    }
    holes
}

/// Triangulation d'aire minimale : la meilleure pour un petit trou, plat ou non.
fn fill_dp(l: &[u32], pos: &[DVec3], diag: f64) -> Vec<[u32; 3]> {
    fill_dp_avoiding(l, pos, diag, &FxMap::default()).expect("sans arête interdite, une triangulation existe toujours")
}

/// Même triangulation sans réutiliser une arête de `taken` : sur une pièce fine (un poil, une
/// nervure), deux points du contour peuvent déjà être reliés de l'autre côté, et cette arête
/// aurait alors trois faces. `None` si le contour ne peut pas être bouché ainsi.
fn fill_dp_avoiding(l: &[u32], pos: &[DVec3], diag: f64, taken: &FxMap<u64, ()>) -> Option<Vec<[u32; 3]>> {
    let n = l.len();
    let p = |i: usize| pos[l[i] as usize];
    let at = |i: usize, j: usize| i * n + j;
    let mut cost = vec![0f64; n * n];
    let mut best = vec![0u16; n * n];
    // Une face plate oblige à recouper une voisine : à éviter si possible
    let weight = |a: usize, b: usize, c: usize| {
        let (pa, pb, pc) = (p(a), p(b), p(c));
        let area = (pb - pa).cross(pc - pa).length() * 0.5;
        let l2 = (pb - pa).length_squared().max((pc - pb).length_squared()).max((pa - pc).length_squared());
        area + if area * 2.0 <= FLAT * l2 { diag * diag } else { 0.0 }
    };
    for len in 2..n {
        for i in 0..n - len {
            let j = i + len;
            let (mut low, mut arg) = (f64::INFINITY, i + 1);
            let is_chord = len < n - 1;
            if !(is_chord && taken.contains_key(&edge_key(l[i], l[j]))) {
                for k in i + 1..j {
                    let c = cost[at(i, k)] + cost[at(k, j)] + weight(i, k, j);
                    if c < low {
                        low = c;
                        arg = k;
                    }
                }
            }
            cost[at(i, j)] = low;
            best[at(i, j)] = arg as u16;
        }
    }
    if !cost[at(0, n - 1)].is_finite() {
        return None;
    }
    let mut out = Vec::with_capacity(n - 2);
    let mut stack = vec![(0, n - 1)];
    while let Some((i, j)) = stack.pop() {
        if j - i >= 2 {
            let k = best[at(i, j)] as usize;
            out.push([l[i], l[k], l[j]]);
            stack.push((i, k));
            stack.push((k, j));
        }
    }
    Some(out)
}

/// Découpe en oreilles dans le plan moyen, pour les grands trous (coupes franches, bases ouvertes).
fn fill_ears(l: &[u32], pos: &[DVec3]) -> Vec<[u32; 3]> {
    let n = l.len();
    let p = |i: usize| pos[l[i] as usize];
    let mut normal = DVec3::ZERO;
    for i in 0..n {
        normal += p(i).cross(p((i + 1) % n));
    }
    let normal = normal.normalize_or(DVec3::Z);
    let (u, v) = normal.any_orthonormal_pair();
    let pts: Vec<[f64; 2]> = (0..n).map(|i| [p(i).dot(u), p(i).dot(v)]).collect();
    let cross = |a: [f64; 2], b: [f64; 2], c: [f64; 2]| (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    let mut ring: Vec<usize> = (0..n).collect();
    let mut out = Vec::with_capacity(n - 2);
    let (mut i, mut stuck) = (0, 0);
    while ring.len() > 3 {
        let m = ring.len();
        let (ia, ib, ic) = (ring[(i + m - 1) % m], ring[i % m], ring[(i + 1) % m]);
        let (a, b, c) = (pts[ia], pts[ib], pts[ic]);
        let convex = cross(a, b, c) > 0.0;
        let ear = convex
            && !ring.iter().any(|&o| {
                o != ia && o != ib && o != ic && cross(a, b, pts[o]) >= 0.0 && cross(b, c, pts[o]) >= 0.0 && cross(c, a, pts[o]) >= 0.0
            });
        // Aucune oreille (bord tordu) : on en force une pour finir quand même
        if ear || stuck > m {
            out.push([l[ia], l[ib], l[ic]]);
            ring.remove(i % m);
            i = (i + m - 1) % (m - 1);
            stuck = 0;
        } else {
            i = (i + 1) % m;
            stuck += 1;
        }
    }
    out.push([l[ring[0]], l[ring[1]], l[ring[2]]]);
    out
}

/// Recoud les jonctions en T : un sommet du bord posé sur une arête ouverte recoupe la face de
/// cette arête. Les fissures se ferment sans ajouter de matière, avant de chercher les vrais trous.
fn fix_t_junctions(tris: &mut Vec<Tri>, pos: &[DVec3], diag: f64) {
    let tol = diag * 2e-6;
    for _ in 0..4 {
        let mut count: FxMap<u64, u32> = HashMap::with_capacity_and_hasher(tris.len(), Default::default());
        for t in tris.iter() {
            for k in 0..3 {
                *count.entry(edge_key(t.v[k], t.v[(k + 1) % 3])).or_insert(0) += 1;
            }
        }
        let open = |t: &Tri, k: usize| count[&edge_key(t.v[k], t.v[(k + 1) % 3])] == 1;
        let mut border: Vec<u32> = Vec::new();
        for t in tris.iter() {
            for k in 0..3 {
                if open(t, k) {
                    border.extend([t.v[k], t.v[(k + 1) % 3]]);
                }
            }
        }
        if border.is_empty() {
            return;
        }
        border.sort_unstable();
        border.dedup();
        border.sort_by(|&a, &b| pos[a as usize].x.total_cmp(&pos[b as usize].x));
        let xs: Vec<f64> = border.iter().map(|&v| pos[v as usize].x).collect();
        let mut extra = Vec::new();
        let mut split = vec![false; tris.len()];
        for (i, t) in tris.iter().enumerate() {
            let Some(k) = (0..3).find(|&k| open(t, k)).filter(|_| !t.degenerate(pos)) else { continue };
            let (a, c, x) = (t.v[k], t.v[(k + 1) % 3], t.v[(k + 2) % 3]);
            let (pa, pc) = (pos[a as usize], pos[c as usize]);
            let dir = pc - pa;
            let len2 = dir.length_squared();
            let (lo, hi) = (pa.x.min(pc.x) - tol, pa.x.max(pc.x) + tol);
            let from = xs.partition_point(|&v| v < lo);
            let to = xs.partition_point(|&v| v <= hi);
            let mut on: Vec<(f64, u32)> = border[from..to]
                .iter()
                .filter(|&&b| b != a && b != c && b != x)
                .filter_map(|&b| {
                    let p = pos[b as usize] - pa;
                    let s = p.dot(dir) / len2;
                    let dist = (p - dir * s).length();
                    (s > 0.0 && s < 1.0 && dist <= tol).then_some((s, b))
                })
                .collect();
            if on.is_empty() {
                continue;
            }
            on.sort_by(|p, q| p.0.total_cmp(&q.0));
            split[i] = true;
            let chain: Vec<u32> = std::iter::once(a).chain(on.iter().map(|o| o.1)).chain([c]).collect();
            let (ca, cc, cx) = (t.c[k], t.c[(k + 1) % 3], t.c[(k + 2) % 3]);
            for w in chain.windows(2) {
                let c0 = if w[0] == a { ca } else { NONE };
                let c1 = if w[1] == c { cc } else { NONE };
                extra.push(Tri { v: [w[0], w[1], x], c: [c0, c1, cx], ..*t });
            }
        }
        if extra.is_empty() {
            return;
        }
        let mut it = split.iter();
        tris.retain(|_| !*it.next().unwrap_or(&false));
        tris.extend(extra);
    }
}

fn fill_loop(l: &[u32], pos: &[DVec3], diag: f64) -> Vec<[u32; 3]> {
    if l.len() == 3 {
        vec![[l[0], l[1], l[2]]]
    } else if l.len() <= DP_MAX {
        fill_dp(l, pos, diag)
    } else {
        fill_ears(l, pos)
    }
}

/// Arêtes présentes dans ces faces.
fn edge_set(tris: &[Tri]) -> FxMap<u64, ()> {
    let mut edges = FxMap::with_capacity_and_hasher(tris.len() * 2, Default::default());
    for t in tris {
        for k in 0..3 {
            edges.insert(edge_key(t.v[k], t.v[(k + 1) % 3]), ());
        }
    }
    edges
}

/// Bouche un contour sans créer d'arête à trois faces ; `None` si c'est impossible tel quel.
/// Les arêtes ajoutées sont inscrites dans `taken`, pour le contour suivant.
fn fill_loop_avoiding(l: &[u32], pos: &[DVec3], diag: f64, taken: &mut FxMap<u64, ()>) -> Option<Vec<[u32; 3]>> {
    let faces = if l.len() == 3 {
        vec![[l[0], l[1], l[2]]]
    } else if l.len() <= DP_MAX {
        fill_dp_avoiding(l, pos, diag, taken)?
    } else {
        let faces = fill_ears(l, pos);
        let on_loop = |a: u32, b: u32| (0..l.len()).any(|i| edge_key(l[i], l[(i + 1) % l.len()]) == edge_key(a, b));
        let reused = faces.iter().flat_map(|f| [(f[0], f[1]), (f[1], f[2]), (f[2], f[0])]).any(|(a, b)| !on_loop(a, b) && taken.contains_key(&edge_key(a, b)));
        if reused {
            return None;
        }
        faces
    };
    for f in &faces {
        for k in 0..3 {
            taken.insert(edge_key(f[k], f[(k + 1) % 3]), ());
        }
    }
    Some(faces)
}

/// Bouche les trous ; renvoie le nombre de trous et de faces ajoutées.
fn fill_holes(tris: &mut Vec<Tri>, w: &Welded) -> (usize, usize) {
    let loops = boundary_loops(tris);
    if loops.is_empty() {
        return (0, 0);
    }
    let mut taken = edge_set(tris);
    let mut added = 0;
    for (l, part) in &loops {
        // Fermer reste prioritaire ici : la chirurgie reprend une arête en trop, pas un trou masqué.
        let faces = fill_loop_avoiding(l, &w.pos, w.diag, &mut taken).unwrap_or_else(|| fill_loop(l, &w.pos, w.diag));
        added += faces.len();
        tris.extend(faces.into_iter().map(|v| Tri { v, c: [NONE; 3], part: *part, flip: false }));
    }
    (loops.len(), added)
}

/// Retire les faces plates. Un sommet posé au milieu d'un côté (jonction en T) recoupe la voisine
/// le long de ce côté, pour que la surface reste fermée sans bouger de géométrie.
/// Renvoie le nombre de faces plates traitées et, parmi elles, celles qui viennent du fichier.
fn fix_degenerate(tris: &mut Vec<Tri>, pos: &[DVec3], diag: f64, analysis: Analysis<'_>) -> (usize, usize) {
    fix_flat(tris, pos, diag, analysis, Tri::degenerate)
}

/// `f` sur des tranches consécutives de `0..n`, réparties sur les cœurs ; les résultats dans
/// l'ordre des tranches, donc le même que sur un seul cœur.
fn in_slices<T: Send>(n: usize, f: impl Fn(std::ops::Range<usize>) -> T + Sync) -> Vec<T> {
    const SLICE: usize = 50_000;
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).min(32).min(n / SLICE).max(1);
    if threads == 1 {
        return vec![f(0..n)];
    }
    let size = n.div_ceil(threads);
    std::thread::scope(|scope| {
        let f = &f;
        let workers: Vec<_> = (0..threads).map(|k| scope.spawn(move || f(k * size..((k + 1) * size).min(n)))).collect();
        workers.into_iter().map(|w| w.join().unwrap()).collect()
    })
}

fn fix_flat(tris: &mut Vec<Tri>, pos: &[DVec3], diag: f64, analysis: Analysis<'_>, is_flat: impl Fn(&Tri, &[DVec3]) -> bool + Sync) -> (usize, usize) {
    let (mut removed, mut from_file) = (0, 0);
    // Recouper une voisine peut créer une autre aiguille : le nombre de passages est borné
    for pass in 0..32 {
        if analysis.cancelled() { break; }
        let flat: Vec<usize> = in_slices(tris.len(), |r| r.filter(|&i| is_flat(&tris[i], pos)).collect::<Vec<_>>()).concat();
        if flat.is_empty() {
            break;
        }
        // Seules les arêtes d'une face plate sont consultées ci-dessous. Ne pas
        // allouer une liste pour les millions d'arêtes saines du modèle.
        let mut owners: FxMap<u64, Vec<u32>> = HashMap::with_capacity_and_hasher(flat.len()*3, Default::default());
        // Une arête ne peut être celle d'une face plate que si ses deux bouts en touchent une.
        let mut marked = vec![false; pos.len()];
        for &i in &flat {
            for k in 0..3 {
                owners.entry(edge_key(tris[i].v[k], tris[i].v[(k + 1) % 3])).or_default();
                marked[tris[i].v[k] as usize] = true;
            }
        }
        let found = in_slices(tris.len(), |r| {
            let mut found = Vec::new();
            for i in r {
                if i & 4095 == 0 && analysis.cancelled() {
                    break;
                }
                let t = &tris[i];
                for k in 0..3 {
                    let (a, b) = (t.v[k], t.v[(k + 1) % 3]);
                    if marked[a as usize] && marked[b as usize] && owners.contains_key(&edge_key(a, b)) {
                        found.push((edge_key(a, b), i as u32));
                    }
                }
            }
            found
        });
        if analysis.cancelled() { return (removed,from_file); }
        for (key, i) in found.into_iter().flatten() {
            if let Some(owners) = owners.get_mut(&key) { owners.push(i); }
        }
        let mut drop = vec![false; tris.len()];
        let mut touched = vec![false; tris.len()];
        let mut extra = Vec::new();
        let mut progress = false;
        let mut remap: FxMap<u32, u32> = HashMap::default();
        for &d in &flat {
            if touched[d] {
                continue;
            }
            let v = tris[d].v;
            // Le plus grand côté, et le sommet qui se trouve dessus
            let k = (0..3)
                .max_by(|&a, &b| {
                    let len = |k: usize| (pos[v[k] as usize] - pos[v[(k + 1) % 3] as usize]).length_squared();
                    len(a).total_cmp(&len(b))
                })
                .unwrap_or(0);
            let (a, c, b) = (v[k], v[(k + 1) % 3], v[(k + 2) % 3]);
            // Aiguille : son petit côté est négligeable, ses deux bouts se confondent
            let (to_a, to_c) = ((pos[b as usize] - pos[a as usize]).length(), (pos[b as usize] - pos[c as usize]).length());
            if to_a.min(to_c) <= diag * NEEDLE {
                let target = if to_a <= to_c { a } else { c };
                if !remap.contains_key(&target) && !remap.values().any(|&t| t == b) {
                    remap.entry(b).or_insert(target);
                    progress = true;
                }
                continue;
            }
            let side = owners.get(&edge_key(a, c)).map(Vec::as_slice).unwrap_or(&[]);
            let found = side.iter().map(|&o| o as usize).find(|&o| {
                o != d && !touched[o] && !is_flat(&tris[o], pos)
            });
            // Son voisin est lui aussi plat ou déjà recoupé : il faut attendre le passage suivant
            if found.is_none() && side.iter().any(|&o| o as usize != d) {
                continue;
            }
            drop[d] = true;
            touched[d] = true;
            progress = true;
            removed += 1;
            from_file += tris[d].c.iter().all(|&c| c != NONE) as usize;
            if let Some(o) = found {
                let t = tris[o];
                let m = (0..3)
                    .find(|&m| edge_key(t.v[m], t.v[(m + 1) % 3]) == edge_key(a, c))
                    .unwrap_or(0);
                let (p, q, x) = (t.v[m], t.v[(m + 1) % 3], t.v[(m + 2) % 3]);
                let (cp, cq, cx) = (t.c[m], t.c[(m + 1) % 3], t.c[(m + 2) % 3]);
                touched[o] = true;
                drop[o] = true;
                extra.push(Tri { v: [p, b, x], c: [cp, NONE, cx], ..t });
                extra.push(Tri { v: [b, q, x], c: [NONE, cq, cx], ..t });
            }
        }
        // Plus rien ne bouge : ce qui reste ne peut que disparaître
        if !progress || pass == 31 {
            for &d in &flat {
                if !drop[d] {
                    drop[d] = true;
                    removed += 1;
                    from_file += tris[d].c.iter().all(|&c| c != NONE) as usize;
                }
            }
        }
        let mut it = drop.iter();
        tris.retain(|_| !*it.next().unwrap_or(&false));
        tris.extend(extra);
        if !remap.is_empty() {
            for t in tris.iter_mut() {
                for v in &mut t.v {
                    if let Some(&to) = remap.get(v) {
                        *v = to;
                    }
                }
            }
            tris.retain(|t| {
                let alive = t.v[0] != t.v[1] && t.v[1] != t.v[2] && t.v[0] != t.v[2];
                if !alive {
                    removed += 1;
                    from_file += t.c.iter().all(|&c| c != NONE) as usize;
                }
                alive
            });
        }
    }
    (removed, from_file)
}

/// Retire les faces posées sur les mêmes trois sommets : deux faces opposées s'annulent (une
/// épaisseur nulle), les autres n'en gardent qu'une. Renvoie le nombre de faces du fichier retirées.
fn remove_twins(tris: &mut Vec<Tri>) -> usize {
    let mut order: Vec<([u32; 3], u32)> = tris
        .iter()
        .enumerate()
        .map(|(i, t)| {
            let mut k = t.v;
            k.sort_unstable();
            (k, i as u32)
        })
        .collect();
    order.sort_unstable();
    let mut keep = vec![true; tris.len()];
    let mut removed = 0;
    for g in order.chunk_by(|a, b| a.0 == b.0).filter(|g| g.len() > 1) {
        let forward = |t: &Tri| {
            let i = t.v.iter().position(|&x| x == g[0].0[0]).unwrap_or(0);
            t.v[(i + 1) % 3] < t.v[(i + 2) % 3]
        };
        let ahead = g.iter().filter(|e| forward(&tris[e.1 as usize])).count();
        // Celle qui reste, s'il y a plus de faces dans un sens que dans l'autre
        let survivor = (ahead * 2 != g.len()).then(|| {
            let major = ahead * 2 > g.len();
            g.iter().find(|e| forward(&tris[e.1 as usize]) == major).map_or(NONE, |e| e.1)
        });
        for e in g {
            if survivor != Some(e.1) {
                keep[e.1 as usize] = false;
                removed += tris[e.1 as usize].c.iter().all(|&c| c != NONE) as usize;
            }
        }
    }
    let mut it = keep.iter();
    tris.retain(|_| *it.next().unwrap_or(&true));
    removed
}

/// Retire les faces qui forment des ailettes (feuille accrochée par une arête non-manifold) et
/// les cloisons internes. Deux volumes qui se touchent par une arête ne sont pas concernés.
fn remove_stray(tris: &mut Vec<Tri>, pos: &[DVec3], diag: f64) -> usize {
    let mut removed = 0;
    let mut budget = RAY_BUDGET / 4;
    for _ in 0..3 {
        let g = Graph::new(tris);
        if g.nonmanifold.is_empty() {
            break;
        }
        let Patches { patch, count, closed, .. } = Patches::of(&g);
        let mut touches = vec![false; count];
        for group in &g.nonmanifold {
            for &t in group {
                touches[patch[t as usize] as usize] = true;
            }
        }
        let mut area = vec![0f64; count];
        let mut open = vec![false; count];
        // Sa plus grande face, pour le test « dedans des deux côtés »
        let mut sample = vec![(0f64, 0usize); count];
        for (i, t) in tris.iter().enumerate() {
            let k = patch[i] as usize;
            let a = t.area2(pos);
            area[k] += a;
            open[k] |= g.has_open[i];
            if a >= sample[k].0 {
                sample[k] = (a, i);
            }
        }
        let total: f64 = area.iter().sum();
        let mut remove = vec![false; count];
        for k in 0..count {
            if !touches[k] || closed[k] {
                continue;
            }
            if open[k] {
                remove[k] = area[k] < total * 0.1;
                continue;
            }
            let cost = tris.len() as u64 * 2;
            if cost > budget {
                continue;
            }
            budget -= cost;
            let t = &tris[sample[k].1];
            let [a, b, c] = t.v.map(|v| pos[v as usize]);
            let center = (a + b + c) / 3.0;
            let n = (b - a).cross(c - a).normalize_or_zero() * diag * 1e-4;
            let inside = |p: DVec3| {
                let others = tris
                    .iter()
                    .enumerate()
                    .filter(|(i, _)| patch[*i] as usize != k)
                    .map(|(_, t)| t.v.map(|v| pos[v as usize]));
                crossings(p, others) % 2 == 1
            };
            remove[k] = inside(center + n) && inside(center - n);
        }
        if !remove.iter().any(|r| *r) {
            break;
        }
        let before = tris.len();
        let mut it = patch.iter();
        tris.retain(|_| !it.next().is_some_and(|&p| remove[p as usize]));
        removed += before - tris.len();
    }
    removed
}

/// Répare le maillage pour l'impression. `smooth` : garder les normales du fichier ;
/// `remove_small` : retirer les morceaux minuscules. Les quads redeviennent des triangles.
pub fn repair(mesh: &Mesh, smooth: bool, remove_small: bool) -> (Mesh, Repaired) {
    repair_with_contacts(mesh, smooth, remove_small, false)
}

/// La séparation des contacts est explicite : elle peut modifier la jonction
/// entre deux pièces tangentes, avec un ajustement local de 0,001 % de la diagonale.
pub fn repair_with_contacts(mesh: &Mesh, smooth: bool, remove_small: bool, split_contacts: bool) -> (Mesh, Repaired) {
    repair_with_analysis(mesh, smooth, remove_small, split_contacts, Analysis::Quick)
}

pub(super) fn repair_with_analysis(mesh: &Mesh, smooth: bool, remove_small: bool, split_contacts: bool, analysis: Analysis<'_>) -> (Mesh, Repaired) {
    repair_steps(mesh,smooth,remove_small,split_contacts,analysis,false,true)
}

/// Le même nettoyage, trous laissés ouverts : pour garder le reste quand un bouchage crée un défaut.
pub(super) fn repair_without_filling(mesh: &Mesh, remove_small: bool, analysis: Analysis<'_>) -> (Mesh, Repaired) {
    repair_steps(mesh,true,remove_small,false,analysis,false,false)
}

pub(super) fn repair_surface(mesh: &Mesh, smooth: bool, remove_small: bool, analysis: Analysis<'_>) -> (Mesh, Repaired) {
    repair_steps(mesh,smooth,remove_small,false,analysis,true,true)
}

fn repair_steps(mesh: &Mesh, smooth: bool, remove_small: bool, split_contacts: bool, analysis: Analysis<'_>, preserve_surface: bool, fill: bool) -> (Mesh, Repaired) {
    let _t = analysis::timing::span("nettoyage standard");
    let t = analysis::timing::span("préparation");
    let w = weld(mesh);
    let (mut tris, crushed, duplicates) = clean_tris(mesh, &w, None);
    let mut done = Repaired {
        degenerate: crushed,
        duplicates,
        stray_faces: if preserve_surface {0} else {remove_stray(&mut tris, &w.pos, w.diag)},
        welded_vertices: duplicate_vertices(mesh, &w, None),
        ..Default::default()
    };
    if remove_small {
        (done.small_shells, done.attached_shells) = remove_small_pieces(&mut tris, &w.pos);
    }
    drop(t);
    // Boucher peut laisser une face plate ou une face opposée à une autre (un bout de surface qui
    // se referme sur lui-même) : les retirer rouvre parfois un petit trou, d'où plusieurs passages
    let mut first_holes = None;
    for _ in 0..8 {
        if analysis.cancelled() { break; }
        // Les faces plates d'abord : ouvertes ou non, les fissures se recousent ensuite d'un coup
        let t = analysis::timing::span("faces plates");
        let (fixed, from_file) = fix_degenerate(&mut tris, &w.pos, w.diag, analysis);
        done.degenerate += from_file;
        drop(t);
        let t = analysis::timing::span("jonctions en T");
        fix_t_junctions(&mut tris, &w.pos, w.diag);
        drop(t);
        let t = analysis::timing::span("orientation");
        orient(&mut tris, &w.pos);
        drop(t);
        let t = analysis::timing::span("bouchage");
        let (holes, added) = if fill { fill_holes(&mut tris, &w) } else { (0, 0) };
        drop(t);
        first_holes.get_or_insert(holes);
        done.faces_added += added;
        let twins = tris.len();
        let t = analysis::timing::span("faces jumelles");
        done.duplicates += remove_twins(&mut tris);
        drop(t);
        if holes == 0 && fixed == 0 && twins == tris.len() {
            break;
        }
    }
    let t = analysis::timing::span("fin");
    orient(&mut tris, &w.pos);
    done.holes_filled = first_holes.unwrap_or(0).saturating_sub(boundary_loops(&tris).len());
    if remove_small {
        let (small, attached) = remove_small_pieces(&mut tris, &w.pos);
        done.small_shells += small;
        done.attached_shells += attached;
    }
    done.flipped = tris.iter().filter(|t| t.flip && t.c.iter().any(|&c| c != NONE)).count();
    let result = rebuild(mesh, &w, tris, smooth);
    drop(t);
    if split_contacts {
        let (result, separated) = match analysis {
            Analysis::Quick => contacts::separate(result, smooth),
            _ => contacts::separate_with(result, smooth, analysis),
        };
        done.contacts_split = separated.edges;
        done.vertices_split = separated.vertices;
        done.max_contact_offset = separated.max_offset;
        done.holes_filled += separated.holes;
        done.faces_added += separated.faces_added;
        (result, done)
    } else {
        (result, done)
    }
}

/// Avant une découpe locale : recoud les faces plus minces que ce que le fichier peut stocker. La
/// découpe raisonne en plans et en côtés ; une bande sans épaisseur entre deux bords alignés (deux
/// lettres d'un texte en relief qui se touchent) disparaîtrait sans que ses voisines se rejoignent.
/// Chaque voisine est recoupée au sommet qui touche son côté : aucune géométrie ne bouge.
pub(super) fn zip_unstored_faces(mesh: &Mesh, analysis: Analysis<'_>) -> Option<Mesh> {
    let w = weld(mesh);
    let (mut tris, _, _) = clean_tris(mesh, &w, None);
    if !tris.iter().any(|t| t.thinner_than_storage(&w.pos)) {
        return None;
    }
    let (fixed, _) = fix_flat(&mut tris, &w.pos, w.diag, analysis, Tri::thinner_than_storage);
    (fixed > 0).then(|| rebuild(mesh, &w, tris, true))
}

/// Remet les faces sous forme de maillage, un sommet par combinaison position + attributs.
fn rebuild(mesh: &Mesh, w: &Welded, mut tris: Vec<Tri>, smooth: bool) -> Mesh {
    tris.sort_by_key(|t| t.part);
    let mut out = Mesh {
        textures: mesh.textures.clone(),
        colors: mesh.colors.as_ref().map(|_| Vec::new()),
        uvs: mesh.uvs.as_ref().map(|_| Vec::new()),
        ..Default::default()
    };
    let mut map: FxMap<[u32; 8], u32> = HashMap::with_capacity_and_hasher(mesh.positions.len(), Default::default());
    out.indices.reserve(tris.len() * 3);
    let mut groups = Vec::with_capacity(mesh.positions.len());
    for t in &tris {
        let part = mesh.parts.get(t.part as usize).filter(|p| p.texture.is_some()).map_or(0, |_| t.part + 1);
        for k in 0..3 {
            let id = t.v[k];
            // Une face ajoutée prend les attributs du sommet, mais sa normale se calcule à part
            let added = t.c[k] == NONE;
            let src = if added { w.rep[id as usize] } else { t.c[k] } as usize;
            let mut key = vertex_key(mesh, src, id, part, t.flip, smooth && !added);
            if added && smooth {
                key[5] = 1;
            }
            let next = out.positions.len() as u32;
            let i = *map.entry(key).or_insert(next);
            if i == next {
                // La position soudée : deux sommets au même endroit sont exactement confondus
                out.positions.push(w.pos[id as usize].as_vec3().into());
                let n = mesh.normals[src];
                let s = if t.flip { -1.0 } else { 1.0 };
                out.normals.push(if smooth && !added { [n[0] * s, n[1] * s, n[2] * s] } else { [0.0; 3] });
                if let (Some(c), Some(all)) = (&mut out.colors, &mesh.colors) {
                    c.push(all[src]);
                }
                if let (Some(u), Some(all)) = (&mut out.uvs, &mesh.uvs) {
                    u.push(all[src]);
                }
            }
            out.indices.push(i);
            if i == next {
                groups.push(part);
            }
        }
    }
    // Plages d'indices par partie
    for g in tris.chunk_by(|a, b| a.part == b.part) {
        let first = out.parts.last().map_or(0, |p: &Part| p.first + p.count);
        out.parts.push(Part {
            first,
            count: g.len() as u32 * 3,
            texture: mesh.parts.get(g[0].part as usize).and_then(|p| p.texture),
        });
    }
    out.fill_missing_normals();
    merge_identical_vertices(&mut out, &groups);
    out
}

/// Un sommet ajouté (coin d'une face recousue) reçoit sa normale après coup : si elle tombe
/// exactement sur celle d'un sommet du fichier au même endroit, les deux ne font plus qu'un,
/// sinon le contrôle les compterait comme sommets en double.
fn merge_identical_vertices(mesh: &mut Mesh, groups: &[u32]) {
    let mut map: FxMap<[u32; 10], u32> = HashMap::with_capacity_and_hasher(mesh.positions.len(), Default::default());
    let mut remap = Vec::with_capacity(mesh.positions.len());
    let mut kept = Vec::with_capacity(mesh.positions.len());
    for i in 0..mesh.positions.len() {
        let (p, n) = (mesh.positions[i], mesh.normals[i]);
        let uv = mesh.uvs.as_ref().map_or([0.0; 2], |u| u[i]);
        let color = mesh.colors.as_ref().map_or([0; 4], |c| c[i]);
        let key = [
            p[0].to_bits(), p[1].to_bits(), p[2].to_bits(),
            groups[i],
            uv[0].to_bits(), uv[1].to_bits(),
            u32::from_le_bytes(color),
            n[0].to_bits(), n[1].to_bits(), n[2].to_bits(),
        ];
        let next = kept.len() as u32;
        let id = *map.entry(key).or_insert(next);
        if id == next {
            kept.push(i);
        }
        remap.push(id);
    }
    if kept.len() == mesh.positions.len() {
        return;
    }
    for i in &mut mesh.indices {
        *i = remap[*i as usize];
    }
    mesh.positions = kept.iter().map(|&i| mesh.positions[i]).collect();
    mesh.normals = kept.iter().map(|&i| mesh.normals[i]).collect();
    if let Some(u) = &mut mesh.uvs {
        *u = kept.iter().map(|&i| u[i]).collect();
    }
    if let Some(c) = &mut mesh.colors {
        *c = kept.iter().map(|&i| c[i]).collect();
    }
}
