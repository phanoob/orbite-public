//! Coupe d'un modèle en deux selon un plan, avec des tenons d'assemblage : pour imprimer en
//! plusieurs morceaux une pièce plus grande que le plateau.
//!
//! Chaque triangle traversé par le plan est partagé en deux ; la face de coupe de chaque moitié
//! est bouchée par une triangulation de Delaunay contrainte des contours de la section (plusieurs
//! îlots et des trous sont permis). Les tenons sortent de la face de coupe d'une moitié, les trous
//! correspondants s'enfoncent dans l'autre, élargis et approfondis du jeu d'assemblage.

use crate::bvh::Bvh;
use crate::mesh::{DEFAULT_COLOR, Mesh, Part};
use anyhow::{Result, bail};
use glam::{DQuat, DVec2, DVec3, Vec3};
use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation};
use std::collections::HashMap;

#[derive(Clone, Copy, PartialEq, Eq, Debug, serde::Serialize, serde::Deserialize)]
pub enum Axis {
    X,
    Y,
    Z,
}

impl Axis {
    pub const ALL: [Axis; 3] = [Axis::X, Axis::Y, Axis::Z];

    pub fn index(self) -> usize {
        self as usize
    }

    pub fn label(self) -> &'static str {
        ["X", "Y", "Z"][self.index()]
    }

    pub fn parse(s: &str) -> Option<Axis> {
        match s.trim().to_ascii_lowercase().as_str() {
            "x" => Some(Axis::X),
            "y" => Some(Axis::Y),
            "z" => Some(Axis::Z),
            _ => None,
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug, serde::Serialize, serde::Deserialize)]
pub enum Shape {
    Round,
    Square,
}

/// Réglages de la coupe. Les longueurs sont en millimètres, dans les axes du fichier.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct Params {
    pub axis: Axis,
    /// Coordonnée du plan sur l'axe choisi.
    pub position_mm: f32,
    /// Inclinaison du plan, en degrés, autour des deux autres axes (dans l'ordre X→Y→Z→X).
    pub tilt_deg: [f32; 2],
    /// Décalage du centre du plan (point autour duquel il s'incline) sur les deux autres axes, même ordre.
    pub offset_mm: [f32; 2],
    pub pins: bool,
    /// Tenons par îlot de coupe ; `None` : selon la surface.
    pub count: Option<usize>,
    pub diameter_mm: f32,
    pub height_mm: f32,
    pub shape: Shape,
    /// Jeu de chaque côté du tenon, ajouté aux trous (rayon et profondeur).
    pub clearance_mm: f32,
    /// Tenons sur la moitié du côté positif de l'axe (sinon sur l'autre).
    pub pins_on_positive: bool,
    /// Écart entre les deux moitiés dans le résultat, pour les voir et les exporter à part.
    pub gap_mm: f32,
}

impl Default for Params {
    fn default() -> Self {
        Self {
            axis: Axis::Z,
            position_mm: 0.0,
            tilt_deg: [0.0; 2],
            offset_mm: [0.0; 2],
            pins: true,
            count: None,
            diameter_mm: 5.0,
            height_mm: 6.0,
            shape: Shape::Round,
            clearance_mm: 0.2,
            pins_on_positive: false,
            gap_mm: 10.0,
        }
    }
}

/// Plan de coupe dans les coordonnées du maillage.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plane {
    pub origin: DVec3,
    /// Unitaire, vers la moitié « positive ».
    pub normal: DVec3,
}

impl Plane {
    /// Deux directions unitaires du plan, avec `u × v = normal`.
    pub fn frame(&self) -> (DVec3, DVec3) {
        let n = self.normal;
        let a = n.abs();
        let e = if a.x <= a.y && a.x <= a.z {
            DVec3::X
        } else if a.y <= a.z {
            DVec3::Y
        } else {
            DVec3::Z
        };
        let u = (e - n * n.dot(e)).normalize();
        (u, n.cross(u))
    }

    pub fn distance(&self, p: DVec3) -> f64 {
        (p - self.origin).dot(self.normal)
    }
}

impl Params {
    /// Plan correspondant pour un maillage de boîte `min`–`max` (unités du maillage).
    pub fn plane(&self, min: Vec3, max: Vec3, unit_mm: f32) -> Plane {
        let k = self.axis.index();
        let mut origin = ((min + max) * 0.5).as_dvec3();
        origin[k] = f64::from(self.position_mm / unit_mm);
        for i in 0..2 {
            origin[(k + 1 + i) % 3] += f64::from(self.offset_mm[i] / unit_mm);
        }
        let mut axes = [DVec3::X, DVec3::Y, DVec3::Z];
        let normal = axes[k];
        axes.rotate_left(k);
        let rot = DQuat::from_axis_angle(axes[2], f64::from(self.tilt_deg[1]).to_radians())
            * DQuat::from_axis_angle(axes[1], f64::from(self.tilt_deg[0]).to_radians());
        Plane { origin, normal: (rot * normal).normalize() }
    }

    /// Les mêmes réglages pour `plane`, exprimé sur l'axe le plus proche de sa normale (l'axe
    /// actuel en cas d'égalité) : position, centre et inclinaison (au plus 45° chacune) donnent
    /// ce plan, et les tenons restent du même côté de la matière.
    pub fn on_nearest_axis(&self, plane: Plane, min: Vec3, max: Vec3, unit_mm: f32) -> Params {
        let n = plane.normal;
        let mut k = self.axis.index();
        for j in 0..3 {
            if n[j].abs() > n[k].abs() {
                k = j;
            }
        }
        // Normale tournée vers le côté positif du nouvel axe : les tenons changent alors de côté nommé
        let flip = n[k] < 0.0;
        let n = if flip { -n } else { n };
        let (b, c) = ((k + 1) % 3, (k + 2) % 3);
        // Inverse de `plane` : n = cos t0 (cos t1 a + sin t1 b) − sin t0 c
        let t0 = (-n[c]).clamp(-1.0, 1.0).asin();
        let t1 = n[b].atan2(n[k]);
        let center = ((min + max) * 0.5).as_dvec3();
        let mm = f64::from(unit_mm);
        Params {
            axis: Axis::ALL[k],
            position_mm: (plane.origin[k] * mm) as f32,
            offset_mm: [((plane.origin[b] - center[b]) * mm) as f32, ((plane.origin[c] - center[c]) * mm) as f32],
            tilt_deg: [t0.to_degrees() as f32, t1.to_degrees() as f32],
            pins_on_positive: self.pins_on_positive ^ flip,
            ..*self
        }
    }

    /// Nombre de tenons pour un îlot de cette aire (mm²).
    fn pins_for(&self, area_mm2: f64) -> usize {
        match self.count {
            Some(n) => n,
            None => ((area_mm2.max(0.0).sqrt() / (4.0 * f64::from(self.diameter_mm))).round() as usize).clamp(1, 6),
        }
    }
}

/// Résultat d'une coupe.
pub struct Outcome {
    /// Les deux moitiés réunies, celle du côté positif écartée de `gap_mm`.
    pub mesh: Mesh,
    /// Moitiés à leur place d'origine : [côté négatif, côté positif].
    pub halves: [Mesh; 2],
    pub plane: Plane,
    /// Îlots coupés, et îlots de toute la section.
    pub islands: usize,
    pub islands_total: usize,
    pub pins: usize,
    /// Îlots trop petits ou trop minces pour recevoir un tenon.
    pub islands_without_pins: usize,
    /// Centres des tenons sur le plan (unités du maillage).
    pub pin_centers: Vec<DVec3>,
    /// Morceau de chaque triangle de `mesh` : ceux d'avant la coupe gardent leur numéro, la partie
    /// positive d'un morceau coupé en prend un nouveau.
    pub pieces: Pieces,
}

/// Triangle d'un tenon ou d'un trou (`Pieces::role`).
pub const PIN: u8 = 1;
pub const HOLE: u8 = 2;

/// Morceaux d'un modèle coupé une ou plusieurs fois : numéro et rôle de chaque triangle.
#[derive(Clone, Default, Debug)]
pub struct Pieces {
    pub of: Vec<u32>,
    /// `PIN`, `HOLE` ou 0.
    pub role: Vec<u8>,
}

impl Pieces {
    pub fn count(&self) -> usize {
        self.of.iter().max().map_or(0, |&m| m as usize + 1)
    }

    /// Par morceau : `PIN` s'il porte des tenons, `HOLE` s'il a des trous (ou les deux).
    pub fn roles(&self) -> Vec<u8> {
        let mut out = vec![0; self.count()];
        for (&k, &r) in self.of.iter().zip(&self.role) {
            out[k as usize] |= r;
        }
        out
    }

    /// Un morceau seul, prêt à exporter.
    pub fn mesh(&self, mesh: &Mesh, k: usize) -> Mesh {
        let tris: Vec<usize> = (0..self.of.len().min(mesh.triangle_count())).filter(|&t| self.of[t] as usize == k).collect();
        sub_mesh(mesh, &tris)
    }
}

/// Numéro de morceau pas encore connu : celui des triangles d'origine auxquels il se raccroche.
const UNKNOWN: u32 = u32::MAX;

impl Outcome {
    pub fn summary(&self, p: &Params) -> String {
        let islands = match (self.islands, self.islands < self.islands_total) {
            (1, false) => "1 îlot de coupe".to_string(),
            (n, false) => format!("{n} îlots de coupe"),
            (1, true) => format!("1 îlot de coupe choisi sur {}", self.islands_total),
            (n, true) => format!("{n} îlots de coupe choisis sur {}", self.islands_total),
        };
        let pins = if !p.pins {
            "sans tenons".to_string()
        } else {
            format!(
                "{} {} {} de {} mm, jeu {} mm",
                if self.pins == 0 { "aucun".to_string() } else { self.pins.to_string() },
                if self.pins > 1 { "tenons" } else { "tenon" },
                match (p.shape, self.pins > 1) { (Shape::Round, true) => "ronds", (Shape::Round, false) => "rond", (Shape::Square, true) => "carrés", (Shape::Square, false) => "carré" },
                fmt(p.diameter_mm),
                fmt(p.clearance_mm)
            )
        };
        format!("Coupé en deux : {islands}, {pins}")
    }

    pub fn warning(&self, p: &Params) -> Option<String> {
        if !p.pins {
            return None;
        }
        if self.pins == 0 {
            return Some("Pas de place pour un tenon : la coupe est trop petite ou trop mince. Essayez un diamètre plus petit.".into());
        }
        (self.islands_without_pins > 0).then(|| {
            format!("{} îlot(s) trop petit(s) ou trop mince(s) sans tenon.", self.islands_without_pins)
        })
    }
}

fn fmt(v: f32) -> String {
    let s = format!("{:.2}", v);
    let s = s.trim_end_matches('0').trim_end_matches('.');
    s.replace('.', ",")
}

/// Sommet d'un morceau de triangle : sommet d'origine ou point de coupe.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
enum V {
    Src(u32),
    Cut(u32),
    New(u32),
}

/// Point où le plan traverse une arête.
struct CutPoint {
    pos: DVec3,
    a: u32,
    b: u32,
    t: f32,
}

/// Une moitié en construction.
struct Half<'a> {
    src: &'a Mesh,
    positions: Vec<[f32; 3]>,
    colors: Option<Vec<[u8; 4]>>,
    uvs: Option<Vec<[f32; 2]>>,
    map: HashMap<V, u32>,
    /// Triangles par partie d'origine ; la dernière liste reçoit faces de coupe et tenons.
    tris: Vec<Vec<[u32; 3]>>,
    /// Morceau et rôle de chaque triangle de `tris`, et ceux des prochains ajoutés.
    meta: Vec<Vec<(u32, u8)>>,
    cur: (u32, u8),
}

impl<'a> Half<'a> {
    fn new(src: &'a Mesh, parts: usize) -> Self {
        Self {
            src,
            positions: Vec::new(),
            colors: src.colors.as_ref().map(|_| Vec::new()),
            uvs: src.uvs.as_ref().map(|_| Vec::new()),
            map: HashMap::new(),
            tris: vec![Vec::new(); parts + 1],
            meta: vec![Vec::new(); parts + 1],
            cur: (UNKNOWN, 0),
        }
    }

    fn vertex(&mut self, v: V, cuts: &[CutPoint], extra: &[DVec3]) -> u32 {
        if let Some(&i) = self.map.get(&v) {
            return i;
        }
        let i = self.positions.len() as u32;
        let src = self.src;
        match v {
            V::Src(s) => {
                let s = s as usize;
                self.positions.push(src.positions[s]);
                if let (Some(c), Some(sc)) = (&mut self.colors, &src.colors) {
                    c.push(sc[s]);
                }
                if let (Some(u), Some(su)) = (&mut self.uvs, &src.uvs) {
                    u.push(su[s]);
                }
            }
            V::Cut(k) => {
                let cp = &cuts[k as usize];
                let (a, b, t) = (cp.a as usize, cp.b as usize, cp.t);
                self.positions.push(cp.pos.as_vec3().into());
                if let (Some(c), Some(sc)) = (&mut self.colors, &src.colors) {
                    c.push(std::array::from_fn(|j| {
                        (f32::from(sc[a][j]) + (f32::from(sc[b][j]) - f32::from(sc[a][j])) * t).round() as u8
                    }));
                }
                if let (Some(u), Some(su)) = (&mut self.uvs, &src.uvs) {
                    u.push(std::array::from_fn(|j| su[a][j] + (su[b][j] - su[a][j]) * t));
                }
            }
            V::New(k) => {
                self.positions.push(extra[k as usize].as_vec3().into());
                if let Some(c) = &mut self.colors {
                    c.push(DEFAULT_COLOR);
                }
                if let Some(u) = &mut self.uvs {
                    u.push([0.0; 2]);
                }
            }
        }
        self.map.insert(v, i);
        i
    }

    fn push(&mut self, part: usize, t: [V; 3], cuts: &[CutPoint], extra: &[DVec3]) {
        let t = t.map(|v| self.vertex(v, cuts, extra));
        self.tris[part].push(t);
        self.meta[part].push(self.cur);
    }

    /// Ajoute un polygone convexe (3 ou 4 sommets) en triangles, par la plus courte diagonale.
    fn push_poly(&mut self, part: usize, poly: &[V], cuts: &[CutPoint]) {
        match poly.len() {
            3 => self.push(part, [poly[0], poly[1], poly[2]], cuts, &[]),
            4 => {
                let p = |v: V| match v {
                    V::Src(s) => Vec3::from(self.src.positions[s as usize]).as_dvec3(),
                    V::Cut(k) => cuts[k as usize].pos,
                    V::New(_) => unreachable!(),
                };
                if p(poly[0]).distance_squared(p(poly[2])) <= p(poly[1]).distance_squared(p(poly[3])) {
                    self.push(part, [poly[0], poly[1], poly[2]], cuts, &[]);
                    self.push(part, [poly[0], poly[2], poly[3]], cuts, &[]);
                } else {
                    self.push(part, [poly[1], poly[2], poly[3]], cuts, &[]);
                    self.push(part, [poly[1], poly[3], poly[0]], cuts, &[]);
                }
            }
            _ => {}
        }
    }

    fn walls(&self) -> (Vec<[f32; 3]>, Vec<u32>) {
        let idx = self.tris[..self.tris.len() - 1].iter().flatten().flatten().copied().collect();
        (self.positions.clone(), idx)
    }

    /// Maillage de la moitié, avec le morceau et le rôle de chaque triangle.
    fn finish(self) -> (Mesh, Pieces) {
        let src = self.src;
        let mut indices = Vec::new();
        let mut parts = Vec::new();
        let n = self.tris.len();
        let meta: Vec<(u32, u8)> = self.meta.into_iter().flatten().collect();
        for (k, tris) in self.tris.into_iter().enumerate() {
            if tris.is_empty() {
                continue;
            }
            let texture = if k + 1 < n { src.parts.get(k).and_then(|p| p.texture) } else { None };
            let first = indices.len() as u32;
            indices.extend(tris.into_iter().flatten());
            let count = indices.len() as u32 - first;
            match parts.last_mut() {
                Some(Part { first: f, count: c, texture: t }) if *t == texture && *f + *c == first => *c += count,
                _ => parts.push(Part { first, count, texture }),
            }
        }
        let mut m = Mesh {
            normals: vec![[0.0; 3]; self.positions.len()],
            positions: self.positions,
            colors: self.colors,
            uvs: self.uvs,
            indices,
            textures: src.textures.clone(),
            parts,
            faces: None,
        };
        m.fill_missing_normals();
        // Faces de coupe, tenons et trous : morceau des triangles d'origine qu'ils touchent
        let mut parent: Vec<u32> = (0..m.positions.len() as u32).collect();
        for t in m.indices.as_chunks::<3>().0 {
            Groups::union(&mut parent, t[0], t[1]);
            Groups::union(&mut parent, t[0], t[2]);
        }
        let mut label = vec![UNKNOWN; parent.len()];
        for (t, &(k, _)) in m.indices.as_chunks::<3>().0.iter().zip(&meta) {
            if k != UNKNOWN {
                label[Groups::find(&mut parent, t[0]) as usize] = k;
            }
        }
        let of = m.indices.as_chunks::<3>().0.iter().zip(&meta)
            .map(|(t, &(k, _))| if k != UNKNOWN { k } else { label[Groups::find(&mut parent, t[0]) as usize] })
            .map(|k| if k == UNKNOWN { 0 } else { k })
            .collect();
        (m, Pieces { of, role: meta.iter().map(|m| m.1).collect() })
    }
}

/// Coupe le maillage en deux. Il doit être fermé là où le plan le traverse.
#[cfg(test)]
pub fn cut(mesh: &Mesh, p: &Params, unit_mm: f32) -> Result<Outcome> {
    cut_picked(mesh, p, unit_mm, &[])
}

/// Comme [`cut`], mais seulement les îlots de la section qui contiennent ces points (projetés sur
/// le plan) ; les autres parties traversées restent entières. Sans point : tous les îlots.
pub fn cut_picked(mesh: &Mesh, p: &Params, unit_mm: f32, picks: &[DVec3]) -> Result<Outcome> {
    recut(mesh, p, unit_mm, picks, None)
}

/// Comme [`cut_picked`], sur un modèle déjà coupé en `pieces` : ils gardent leur numéro.
pub fn recut(mesh: &Mesh, p: &Params, unit_mm: f32, picks: &[DVec3], pieces: Option<&Pieces>) -> Result<Outcome> {
    let stats = mesh.stats();
    let plane = p.plane(stats.min, stats.max, unit_mm);
    cut_with_plane(mesh, p, plane, unit_mm, picks, pieces)
}

/// Numéro de chaque sommet après soudure par position : deux faces voisines partagent ainsi
/// leurs points de coupe même si le fichier répète les sommets.
pub fn weld_ids(mesh: &Mesh) -> Vec<u32> {
    let mut weld: HashMap<[u32; 3], u32> = HashMap::with_capacity(mesh.positions.len());
    mesh.positions
        .iter()
        .enumerate()
        .map(|(i, q)| *weld.entry(q.map(|c| (c + 0.0).to_bits())).or_insert(i as u32))
        .collect()
}

/// Plan éloigné d'un rien des sommets qui tombent dessus, et distance de chaque sommet au plan.
fn nudge(mesh: &Mesh, plane: Plane, diag: f64) -> (Plane, Vec<f64>) {
    let mut plane = plane;
    let raw: Vec<f64> = mesh.positions.iter().map(|q| plane.distance(Vec3::from(*q).as_dvec3())).collect();
    let offset = clear_offset(&raw, diag);
    plane.origin += plane.normal * offset;
    (plane, raw.iter().map(|d| d - offset).collect())
}

/// Triangle traversé par le plan, partagé en un morceau négatif et un positif.
fn split_triangle(mesh: &Mesh, t: [u32; 3], side: [bool; 3], wid: &[u32], dist: &[f64], cuts: &mut Vec<CutPoint>, cut_of: &mut HashMap<(u32, u32), u32>) -> [Vec<V>; 2] {
    let pos = |i: u32| Vec3::from(mesh.positions[i as usize]).as_dvec3();
    let mut polys: [Vec<V>; 2] = [Vec::with_capacity(4), Vec::with_capacity(4)];
    for k in 0..3 {
        let (a, b) = (t[k], t[(k + 1) % 3]);
        polys[side[k] as usize].push(V::Src(a));
        if side[k] != side[(k + 1) % 3] {
            let key = if wid[a as usize] < wid[b as usize] { (wid[a as usize], wid[b as usize]) } else { (wid[b as usize], wid[a as usize]) };
            let id = *cut_of.entry(key).or_insert_with(|| {
                // Toujours calculé dans le même sens : le point est le même pour les deux faces
                let (a, b) = if wid[a as usize] < wid[b as usize] { (a, b) } else { (b, a) };
                let (da, db) = (dist[a as usize], dist[b as usize]);
                let s = da / (da - db);
                cuts.push(CutPoint { pos: pos(a) + (pos(b) - pos(a)) * s, a, b, t: s as f32 });
                (cuts.len() - 1) as u32
            });
            polys[0].push(V::Cut(id));
            polys[1].push(V::Cut(id));
        }
    }
    polys
}

/// Dans le morceau négatif, les deux points de coupe se suivent : x → y ; la face de coupe
/// parcourt cette arête à l'envers.
fn cut_edge(neg: &[V]) -> Option<(u32, u32)> {
    let n = neg.len();
    (0..n).find_map(|k| match (neg[k], neg[(k + 1) % n]) {
        (V::Cut(x), V::Cut(y)) => Some((x, y)),
        _ => None,
    })
}

fn degenerate(t: &[u32; 3]) -> bool {
    t[0] == t[1] || t[1] == t[2] || t[0] == t[2]
}

/// Section du maillage par un plan : ses contours fermés et ses îlots (un contour extérieur et
/// ses trous), pour choisir ceux à couper.
pub struct Section {
    /// Plan éloigné d'un rien des sommets.
    pub plane: Plane,
    dist: Vec<f64>,
    cuts: Vec<CutPoint>,
    cut_of: HashMap<(u32, u32), u32>,
    loops: Vec<Vec<u32>>,
    pts: Vec<DVec2>,
    islands: Vec<Island>,
    frame: (DVec3, DVec3),
}

impl Section {
    /// `wid` : [`weld_ids`] du maillage.
    pub fn new(mesh: &Mesh, plane: Plane, wid: &[u32]) -> Result<Section> {
        let stats = mesh.stats();
        let diag = f64::from((stats.max - stats.min).length()).max(1e-9);
        let (plane, dist) = nudge(mesh, plane, diag);
        Self::traced(mesh, plane, dist, wid)
    }

    fn traced(mesh: &Mesh, plane: Plane, dist: Vec<f64>, wid: &[u32]) -> Result<Section> {
        let mut cuts: Vec<CutPoint> = Vec::new();
        let mut cut_of: HashMap<(u32, u32), u32> = HashMap::new();
        // Arêtes de la face de coupe de la moitié négative (normale +n), point suivant de chaque point
        let mut next: HashMap<u32, u32> = HashMap::new();
        for t in mesh.indices.as_chunks::<3>().0 {
            if degenerate(t) {
                continue;
            }
            let side = t.map(|i| dist[i as usize] > 0.0);
            if side.iter().all(|&s| s == side[0]) {
                continue;
            }
            let polys = split_triangle(mesh, *t, side, wid, &dist, &mut cuts, &mut cut_of);
            if let Some((x, y)) = cut_edge(&polys[0])
                && next.insert(y, x).is_some_and(|old| old != x)
            {
                bail!("La coupe passe par une arête partagée par plus de deux faces : réparez le modèle d'abord");
            }
        }
        let frame = plane.frame();
        let (u, v) = frame;
        let loops = loops(&next, cuts.len())?;
        let pts: Vec<DVec2> = cuts.iter().map(|c| DVec2::new((c.pos - plane.origin).dot(u), (c.pos - plane.origin).dot(v))).collect();
        let islands = islands(&loops, &pts);
        Ok(Section { plane, dist, cuts, cut_of, loops, pts, islands, frame })
    }

    fn flat(&self, q: DVec3) -> DVec2 {
        let (u, v) = self.frame;
        DVec2::new((q - self.plane.origin).dot(u), (q - self.plane.origin).dot(v))
    }

    /// Nombre d'îlots.
    pub fn count(&self) -> usize {
        self.islands.len()
    }

    /// Îlot qui contient ce point, projeté sur le plan (le plus petit si plusieurs s'emboîtent).
    pub fn island_at(&self, q: DVec3) -> Option<usize> {
        let f = self.flat(q);
        (0..self.islands.len())
            .filter(|&i| {
                let isl = &self.islands[i];
                f.cmpge(isl.min).all()
                    && f.cmple(isl.max).all()
                    && inside(&self.loops[isl.outer], &self.pts, f)
                    && !isl.holes.iter().any(|&h| inside(&self.loops[h], &self.pts, f))
            })
            .min_by(|&a, &b| self.islands[a].area.total_cmp(&self.islands[b].area))
    }

    /// Contours d'un îlot (extérieur puis trous), en points du maillage.
    pub fn outline(&self, i: usize) -> Vec<Vec<Vec3>> {
        let isl = &self.islands[i];
        std::iter::once(&isl.outer)
            .chain(&isl.holes)
            .map(|&l| self.loops[l].iter().map(|&c| self.cuts[c as usize].pos.as_vec3()).collect())
            .collect()
    }
}

/// Morceaux connexes du maillage une fois les îlots choisis coupés : de quel côté va chacun.
struct Groups {
    parent: Vec<u32>,
    /// Par racine : 1 touche la face de coupe négative, 2 la positive.
    touch: Vec<u8>,
    /// Par racine : somme des distances au plan, pour les morceaux qui ne touchent aucune coupe.
    balance: Vec<f64>,
}

impl Groups {
    fn find(parent: &mut [u32], mut x: u32) -> u32 {
        while parent[x as usize] != x {
            parent[x as usize] = parent[parent[x as usize] as usize];
            x = parent[x as usize];
        }
        x
    }

    fn union(parent: &mut [u32], a: u32, b: u32) {
        let (a, b) = (Self::find(parent, a), Self::find(parent, b));
        if a != b {
            parent[a as usize] = b;
        }
    }

    /// Moitié d'un sommet (numéro soudé) d'un triangle gardé entier.
    fn half(&mut self, w: u32) -> usize {
        let r = Self::find(&mut self.parent, w) as usize;
        match self.touch[r] {
            1 => 0,
            2 => 1,
            _ => (self.balance[r] > 0.0) as usize,
        }
    }
}

pub fn cut_with_plane(mesh: &Mesh, p: &Params, plane: Plane, unit_mm: f32, picks: &[DVec3], pieces: Option<&Pieces>) -> Result<Outcome> {
    if mesh.indices.is_empty() {
        bail!("Le modèle est vide");
    }
    let mm = |v: f32| f64::from(v / unit_mm);
    let stats = mesh.stats();
    let diag = f64::from((stats.max - stats.min).length()).max(1e-9);

    // Aucun sommet ne doit tomber sur le plan : on le décale d'un rien s'il le faut.
    let (plane, dist) = nudge(mesh, plane, diag);
    let used = used_vertices(mesh);
    // Une moitié plus mince qu'un millième du modèle : le plan ne fait qu'effleurer une face
    let (lo, hi) = used.iter().fold((0.0f64, 0.0f64), |(lo, hi), &i| (lo.min(dist[i as usize]), hi.max(dist[i as usize])));
    if -lo < diag * 1e-3 || hi < diag * 1e-3 {
        bail!("Le plan ne traverse pas le modèle : déplacez-le");
    }

    let wid = weld_ids(mesh);
    let mut sec = Section::traced(mesh, plane, dist, &wid)?;
    let total = sec.islands.len();

    // Îlots à couper : ceux qui contiennent un point choisi, ou tous
    let chosen: Vec<usize> = if picks.is_empty() {
        (0..total).collect()
    } else {
        let mut c: Vec<usize> = picks.iter().filter_map(|&q| sec.island_at(q)).collect();
        c.sort_unstable();
        c.dedup();
        if c.is_empty() {
            bail!("Les sections choisies ne sont plus sur le plan : cliquez de nouveau sur celles à couper");
        }
        c
    };
    let partial = chosen.len() < total;
    let cut_loops: Vec<usize> = if partial {
        chosen.iter().flat_map(|&i| std::iter::once(sec.islands[i].outer).chain(sec.islands[i].holes.iter().copied())).collect()
    } else {
        (0..sec.loops.len()).collect()
    };
    // Points de coupe des contours coupés
    let mut on = vec![!partial; sec.cuts.len()];
    for &l in &cut_loops {
        for &c in &sec.loops[l] {
            on[c as usize] = true;
        }
    }

    // Partie d'origine de chaque triangle
    let tri_count = mesh.triangle_count();
    let mut tri_part = vec![0usize; tri_count];
    let parts = mesh.parts.len().max(1);
    for (k, part) in mesh.parts.iter().enumerate() {
        for t in (part.first / 3) as usize..((part.first + part.count) / 3) as usize {
            if t < tri_count {
                tri_part[t] = k;
            }
        }
    }
    let tris = mesh.indices.as_chunks::<3>().0;
    let pieces = pieces.filter(|s| s.of.len() == tri_count && s.role.len() == tri_count);
    let meta = |t: usize| pieces.map_or((0, 0), |s| (s.of[t], s.role[t]));

    // Coupe partielle : les morceaux restent d'un côté ou de l'autre selon ce qui les relie aux
    // faces de coupe, pas selon le côté du plan où ils se trouvent.
    let n = mesh.positions.len() as u32;
    let key = |v: V, s: usize| match v {
        V::Src(i) => wid[i as usize],
        V::Cut(c) => n + 2 * c + s as u32,
        V::New(_) => unreachable!(),
    };
    let mut groups = None;
    if partial {
        let mut parent: Vec<u32> = (0..n + 2 * sec.cuts.len() as u32).collect();
        for t in tris {
            if degenerate(t) {
                continue;
            }
            let side = t.map(|i| sec.dist[i as usize] > 0.0);
            if !side.iter().all(|&s| s == side[0]) {
                let polys = split_triangle(mesh, *t, side, &wid, &sec.dist, &mut sec.cuts, &mut sec.cut_of);
                if cut_edge(&polys[0]).is_some_and(|(x, _)| on[x as usize]) {
                    for (s, poly) in polys.iter().enumerate() {
                        for w in poly.windows(2) {
                            Groups::union(&mut parent, key(w[0], s), key(w[1], s));
                        }
                    }
                    continue;
                }
            }
            Groups::union(&mut parent, wid[t[0] as usize], wid[t[1] as usize]);
            Groups::union(&mut parent, wid[t[0] as usize], wid[t[2] as usize]);
        }
        let mut touch = vec![0u8; parent.len()];
        for c in 0..sec.cuts.len() as u32 {
            if on[c as usize] {
                for s in 0..2 {
                    let r = Groups::find(&mut parent, n + 2 * c + s);
                    touch[r as usize] |= 1 << s;
                }
            }
        }
        if touch.contains(&3) {
            bail!("Cette coupe ne détache rien : les deux côtés restent reliés ailleurs. Choisissez aussi les autres sections qui les relient");
        }
        let mut balance = vec![0.0; parent.len()];
        for &i in &used {
            let r = Groups::find(&mut parent, wid[i as usize]);
            balance[r as usize] += sec.dist[i as usize];
        }
        groups = Some(Groups { parent, touch, balance });
    }

    let mut halves = [Half::new(mesh, parts), Half::new(mesh, parts)];
    for (ti, t) in tris.iter().enumerate() {
        if degenerate(t) {
            continue;
        }
        let side = t.map(|i| sec.dist[i as usize] > 0.0);
        let part = tri_part[ti];
        for h in &mut halves {
            h.cur = meta(ti);
        }
        if !side.iter().all(|&s| s == side[0]) {
            let polys = split_triangle(mesh, *t, side, &wid, &sec.dist, &mut sec.cuts, &mut sec.cut_of);
            if cut_edge(&polys[0]).is_some_and(|(x, _)| on[x as usize]) {
                for (s, poly) in polys.iter().enumerate() {
                    halves[s].push_poly(part, poly, &sec.cuts);
                }
                continue;
            }
        }
        let h = match &mut groups {
            Some(g) => g.half(wid[t[0] as usize]),
            None => side[0] as usize,
        };
        halves[h].push(part, t.map(V::Src), &sec.cuts, &[]);
    }

    // Contours coupés
    let (u, v) = sec.frame;
    let plane = sec.plane;
    let flat = |q: DVec3| DVec2::new((q - plane.origin).dot(u), (q - plane.origin).dot(v));
    let (loops, pts) = (&sec.loops, &sec.pts);
    let cut_lps: Vec<Vec<u32>> = cut_loops.iter().map(|&l| loops[l].clone()).collect();

    // Tenons
    let pin_half = p.pins_on_positive as usize;
    let hole_half = 1 - pin_half;
    let dir = if p.pins_on_positive { -plane.normal } else { plane.normal };
    let mut centers: Vec<DVec2> = Vec::new();
    let mut without = 0;
    let size = mm(p.diameter_mm * 0.5).max(1e-6);
    let tol = mm(p.clearance_mm.max(0.0));
    if p.pins && p.diameter_mm > 0.0 && p.height_mm > 0.0 {
        let (wp, wi) = halves[hole_half].walls();
        let bvh = Bvh::build(&wp, &wi);
        let circum = if p.shape == Shape::Round { size + tol } else { (size + tol) * std::f64::consts::SQRT_2 };
        let wall = mm((p.diameter_mm * 0.3).max(1.0));
        let depth = mm(p.height_mm) + tol;
        let reach = circum + wall;
        let material = |c: DVec2| {
            if wi.is_empty() {
                return false;
            }
            let base = plane.origin + u * c.x + v * c.y;
            let steps = ((depth / (wall * 0.5)).ceil() as usize).max(1);
            (0..=steps).all(|k| {
                let q = base + dir * (depth * k as f64 / steps as f64);
                let hit = bvh.closest_point(&wp, &wi, q.as_vec3()).as_dvec3();
                hit.distance(q) >= reach
            })
        };
        for &i in &chosen {
            let island = &sec.islands[i];
            let area_mm2 = island.area * f64::from(unit_mm).powi(2);
            let want = p.pins_for(area_mm2);
            if want == 0 {
                continue;
            }
            let found = place(island, loops, pts, reach, want, &material);
            if found.is_empty() {
                without += 1;
            }
            centers.extend(found);
        }
    }

    // Géométrie des tenons et des trous, puis faces de coupe
    let cuts = &sec.cuts;
    let mut extra: Vec<DVec3> = Vec::new();
    let e1 = u;
    let e2 = dir.cross(u);
    let ring = |extra: &mut Vec<DVec3>, c: DVec2, s: f64, h: f64| -> Vec<u32> {
        let base = plane.origin + u * c.x + v * c.y + dir * h;
        footprint(p.shape, size)
            .into_iter()
            .map(|o| {
                extra.push(base + (e1 * o.x + e2 * o.y) * (s / size));
                (extra.len() - 1) as u32
            })
            .collect()
    };
    let mut rings: [Vec<Vec<u32>>; 2] = [Vec::new(), Vec::new()];
    let last = parts;
    for &c in &centers {
        // Tenon : base, haut du fût, sommet chanfreiné
        let h = mm(p.height_mm);
        let ch = mm(0.4).min(size * 0.25).min(h * 0.5);
        let base = ring(&mut extra, c, size, 0.0);
        let mid = ring(&mut extra, c, size, h - ch);
        let top = ring(&mut extra, c, size - ch, h);
        extra.push(plane.origin + u * c.x + v * c.y + dir * h);
        let apex = (extra.len() - 1) as u32;
        let half = &mut halves[pin_half];
        half.cur = (UNKNOWN, PIN);
        for (lo, hi) in [(&base, &mid), (&mid, &top)] {
            band(half, last, lo, hi, false, cuts, &extra);
        }
        fan(half, last, apex, &top, false, cuts, &extra);
        rings[pin_half].push(base);
        // Trou : élargi et approfondi du jeu
        let depth = h + tol;
        let base = ring(&mut extra, c, size + tol, 0.0);
        let bottom = ring(&mut extra, c, size + tol, depth);
        extra.push(plane.origin + u * c.x + v * c.y + dir * depth);
        let floor = (extra.len() - 1) as u32;
        let half = &mut halves[hole_half];
        half.cur = (UNKNOWN, HOLE);
        band(half, last, &base, &bottom, true, cuts, &extra);
        fan(half, last, floor, &bottom, true, cuts, &extra);
        rings[hole_half].push(base);
    }
    for s in 0..2 {
        // Moitié négative : face de coupe tournée vers +n, donc dans le sens direct de (u, v)
        let ccw = s == 0;
        let tris = cap(&cut_lps, pts, &rings[s], &extra, |q| flat(q))?;
        let half = &mut halves[s];
        half.cur = (UNKNOWN, 0);
        for t in tris {
            let [a, b, c] = t.map(|(_, q)| q);
            let area = (b - a).perp_dot(c - a);
            let t = t.map(|(v, _)| v);
            let t = if (area > 0.0) == ccw { t } else { [t[0], t[2], t[1]] };
            half.push(last, t, cuts, &extra);
        }
    }

    let [neg, posh] = halves;
    let [(neg, mut of0), (posh, of1)] = [neg.finish(), posh.finish()];
    // Côté positif d'un morceau coupé : nouveau numéro, à la suite
    let mut next = of0.of.iter().chain(&of1.of).max().map_or(0, |&m| m + 1);
    let mut renamed: HashMap<u32, u32> = HashMap::new();
    let on_neg: std::collections::HashSet<u32> = of0.of.iter().copied().collect();
    for &k in &of1.of {
        let k = if on_neg.contains(&k) {
            *renamed.entry(k).or_insert_with(|| {
                next += 1;
                next - 1
            })
        } else {
            k
        };
        of0.of.push(k);
    }
    of0.role.extend(of1.role);
    // Numéros sans trou, dans le même ordre
    let mut used: Vec<u32> = of0.of.clone();
    used.sort_unstable();
    used.dedup();
    for k in &mut of0.of {
        *k = used.binary_search(k).unwrap() as u32;
    }
    let halves = [neg, posh];
    let shift = plane.normal * mm(p.gap_mm.max(0.0));
    let mut moved = halves[1].clone();
    for q in &mut moved.positions {
        *q = (Vec3::from(*q).as_dvec3() + shift).as_vec3().into();
    }
    let mut mesh = halves[0].clone();
    append(&mut mesh, &moved);
    Ok(Outcome {
        mesh,
        halves,
        plane,
        islands: chosen.len(),
        islands_total: total,
        pins: centers.len(),
        islands_without_pins: without,
        pin_centers: centers.iter().map(|c| plane.origin + u * c.x + v * c.y).collect(),
        pieces: of0,
    })
}

fn used_vertices(mesh: &Mesh) -> Vec<u32> {
    let mut used = mesh.indices.clone();
    used.sort_unstable();
    used.dedup();
    used.retain(|&i| (i as usize) < mesh.positions.len());
    used
}

/// Petit décalage du plan qui l'éloigne de tous les sommets : sans cela, un sommet posé sur le
/// plan donnerait des faces plates.
fn clear_offset(dist: &[f64], diag: f64) -> f64 {
    let eps = diag * 1e-5;
    if dist.iter().all(|d| d.abs() >= eps) {
        return 0.0;
    }
    let window = diag * 2e-3;
    let mut near: Vec<f64> = dist.iter().copied().filter(|d| d.abs() <= window + eps).collect();
    near.push(-window - eps);
    near.push(window + eps);
    near.sort_by(f64::total_cmp);
    // Le plus petit décalage qui laisse `eps` de chaque côté ; à défaut, le milieu du plus grand vide
    let mut best: Option<f64> = None;
    let mut widest = (0.0, 0.0);
    for w in near.windows(2) {
        let half = (w[1] - w[0]) * 0.5;
        if half > widest.1 {
            widest = ((w[0] + w[1]) * 0.5, half);
        }
        if half >= eps {
            let c = 0.0f64.clamp(w[0] + eps, w[1] - eps);
            if best.is_none_or(|b| c.abs() < b.abs()) {
                best = Some(c);
            }
        }
    }
    best.unwrap_or(widest.0)
}

/// Contours fermés de la section, à partir du point suivant de chaque point.
fn loops(next: &HashMap<u32, u32>, count: usize) -> Result<Vec<Vec<u32>>> {
    if next.len() != count {
        bail!("La coupe ne forme pas des contours fermés : le modèle a des trous à cet endroit. Réparez-le d'abord");
    }
    let mut seen = vec![false; count];
    let mut out = Vec::new();
    for start in 0..count as u32 {
        if seen[start as usize] {
            continue;
        }
        let mut lp = Vec::new();
        let mut cur = start;
        loop {
            if seen[cur as usize] {
                if cur != start {
                    bail!("Les contours de coupe se touchent : réparez le modèle d'abord");
                }
                break;
            }
            seen[cur as usize] = true;
            lp.push(cur);
            let Some(&n) = next.get(&cur) else {
                bail!("La coupe ne forme pas des contours fermés : le modèle a des trous à cet endroit. Réparez-le d'abord");
            };
            cur = n;
        }
        if lp.len() >= 3 {
            out.push(lp);
        }
    }
    Ok(out)
}

/// Îlot de coupe : un contour extérieur et ses trous.
struct Island {
    outer: usize,
    holes: Vec<usize>,
    area: f64,
    centroid: DVec2,
    min: DVec2,
    max: DVec2,
}

fn signed_area(lp: &[u32], pts: &[DVec2]) -> (f64, DVec2) {
    let (mut a, mut c) = (0.0, DVec2::ZERO);
    for k in 0..lp.len() {
        let (p, q) = (pts[lp[k] as usize], pts[lp[(k + 1) % lp.len()] as usize]);
        let cr = p.perp_dot(q);
        a += cr;
        c += (p + q) * cr;
    }
    (a * 0.5, c / 3.0)
}

fn inside(lp: &[u32], pts: &[DVec2], q: DVec2) -> bool {
    let mut odd = false;
    for k in 0..lp.len() {
        let (a, b) = (pts[lp[k] as usize], pts[lp[(k + 1) % lp.len()] as usize]);
        if (a.y > q.y) != (b.y > q.y) && q.x < a.x + (q.y - a.y) / (b.y - a.y) * (b.x - a.x) {
            odd = !odd;
        }
    }
    odd
}

fn islands(loops: &[Vec<u32>], pts: &[DVec2]) -> Vec<Island> {
    let areas: Vec<(f64, DVec2)> = loops.iter().map(|l| signed_area(l, pts)).collect();
    let mut out: Vec<Island> = Vec::new();
    for (k, &(a, c)) in areas.iter().enumerate() {
        if a > 0.0 {
            let (mut min, mut max) = (DVec2::splat(f64::MAX), DVec2::splat(f64::MIN));
            for &i in &loops[k] {
                min = min.min(pts[i as usize]);
                max = max.max(pts[i as usize]);
            }
            out.push(Island { outer: k, holes: Vec::new(), area: a, centroid: c, min, max });
        }
    }
    for (k, &(a, c)) in areas.iter().enumerate() {
        if a >= 0.0 {
            continue;
        }
        let probe = pts[loops[k][0] as usize];
        let owner = (0..out.len())
            .filter(|&i| out[i].area > -a && inside(&loops[out[i].outer], pts, probe))
            .min_by(|&i, &j| out[i].area.total_cmp(&out[j].area));
        if let Some(i) = owner {
            out[i].holes.push(k);
            out[i].area += a;
            out[i].centroid += c;
        }
    }
    for isl in &mut out {
        if isl.area > 0.0 {
            isl.centroid /= isl.area;
        }
    }
    out
}

fn segment_distance(q: DVec2, a: DVec2, b: DVec2) -> f64 {
    let ab = b - a;
    let t = ((q - a).dot(ab) / ab.length_squared().max(1e-300)).clamp(0.0, 1.0);
    q.distance(a + ab * t)
}

/// Places des tenons dans un îlot : à `reach` au moins du bord, avec de la matière derrière,
/// réparties sur la surface.
fn place(island: &Island, loops: &[Vec<u32>], pts: &[DVec2], reach: f64, want: usize, material: &dyn Fn(DVec2) -> bool) -> Vec<DVec2> {
    let span = island.max - island.min;
    if span.x < 2.0 * reach || span.y < 2.0 * reach {
        return Vec::new();
    }
    let own: Vec<&Vec<u32>> = std::iter::once(&loops[island.outer]).chain(island.holes.iter().map(|&h| &loops[h])).collect();
    let step = (span.max_element() / 60.0).max(reach / 4.0);
    let (nx, ny) = ((span.x / step) as usize + 1, (span.y / step) as usize + 1);
    let mut cand: Vec<DVec2> = Vec::new();
    for j in 0..ny {
        for i in 0..nx {
            let q = island.min + DVec2::new((i as f64 + 0.5) * span.x / nx as f64, (j as f64 + 0.5) * span.y / ny as f64);
            let odd = own.iter().filter(|l| inside(l, pts, q)).count() % 2 == 1;
            if !odd {
                continue;
            }
            let clear = own.iter().all(|l| {
                (0..l.len()).all(|k| segment_distance(q, pts[l[k] as usize], pts[l[(k + 1) % l.len()] as usize]) >= reach)
            });
            if clear && material(q) {
                cand.push(q);
            }
        }
    }
    if cand.is_empty() {
        return Vec::new();
    }
    let nearest = |c: DVec2, taken: &[DVec2]| {
        cand.iter()
            .copied()
            .filter(|q| taken.iter().all(|t| t.distance(*q) >= 2.0 * reach))
            .min_by(|a, b| a.distance_squared(c).total_cmp(&b.distance_squared(c)))
    };
    if want == 1 {
        return nearest(island.centroid, &[]).into_iter().collect();
    }
    // Départ par points les plus éloignés, puis quelques tours de k-moyennes
    let mut centers = vec![cand.iter().copied().max_by(|a, b| a.distance_squared(island.centroid).total_cmp(&b.distance_squared(island.centroid))).unwrap()];
    while centers.len() < want.min(cand.len()) {
        let far = cand
            .iter()
            .copied()
            .max_by(|a, b| {
                let da = centers.iter().map(|c| c.distance_squared(*a)).fold(f64::MAX, f64::min);
                let db = centers.iter().map(|c| c.distance_squared(*b)).fold(f64::MAX, f64::min);
                da.total_cmp(&db)
            })
            .unwrap();
        centers.push(far);
    }
    for _ in 0..12 {
        let mut sum = vec![(DVec2::ZERO, 0usize); centers.len()];
        for q in &cand {
            let k = (0..centers.len()).min_by(|&a, &b| centers[a].distance_squared(*q).total_cmp(&centers[b].distance_squared(*q))).unwrap();
            sum[k].0 += *q;
            sum[k].1 += 1;
        }
        for (c, (s, n)) in centers.iter_mut().zip(sum) {
            if n > 0 {
                *c = s / n as f64;
            }
        }
    }
    let mut chosen: Vec<DVec2> = Vec::new();
    for c in centers {
        if let Some(q) = nearest(c, &chosen) {
            chosen.push(q);
        }
    }
    chosen
}

/// Contour d'un tenon de demi-largeur `size`, dans le sens direct.
fn footprint(shape: Shape, size: f64) -> Vec<DVec2> {
    match shape {
        Shape::Square => [(1.0, -1.0), (1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0)].map(|(x, y)| DVec2::new(x, y) * size).to_vec(),
        Shape::Round => {
            let n = 32;
            (0..n)
                .map(|k| {
                    let a = std::f64::consts::TAU * k as f64 / n as f64;
                    DVec2::new(a.cos(), a.sin()) * size
                })
                .collect()
        }
    }
}

/// Paroi entre deux anneaux (dans le sens direct autour de la direction de sortie).
/// `inward` : normales vers l'axe (paroi d'un trou).
fn band(half: &mut Half, part: usize, lo: &[u32], hi: &[u32], inward: bool, cuts: &[CutPoint], extra: &[DVec3]) {
    let n = lo.len();
    for k in 0..n {
        let (a, b, c, d) = (lo[k], lo[(k + 1) % n], hi[(k + 1) % n], hi[k]);
        for t in [[a, b, c], [a, c, d]] {
            let t = if inward { [t[0], t[2], t[1]] } else { t };
            half.push(part, t.map(V::New), cuts, extra);
        }
    }
}

/// Disque fermant un anneau ; `inward` : normale vers l'arrière (fond d'un trou).
fn fan(half: &mut Half, part: usize, center: u32, ring: &[u32], inward: bool, cuts: &[CutPoint], extra: &[DVec3]) {
    let n = ring.len();
    for k in 0..n {
        let t = [center, ring[k], ring[(k + 1) % n]];
        let t = if inward { [t[0], t[2], t[1]] } else { t };
        half.push(part, t.map(V::New), cuts, extra);
    }
}

/// Triangles de la face de coupe : la section, moins les pieds des tenons ou les trous.
fn cap(loops: &[Vec<u32>], pts: &[DVec2], rings: &[Vec<u32>], extra: &[DVec3], flat: impl Fn(DVec3) -> DVec2) -> Result<Vec<[(V, DVec2); 3]>> {
    let mut cdt: ConstrainedDelaunayTriangulation<Point2<f64>> = ConstrainedDelaunayTriangulation::new();
    let mut names: HashMap<usize, (V, DVec2)> = HashMap::new();
    let overlap = || anyhow::anyhow!("La section se recoupe (surfaces qui se croisent à cet endroit) : réparez le modèle d'abord ou déplacez le plan");
    let mut add_loop = |cdt: &mut ConstrainedDelaunayTriangulation<Point2<f64>>, verts: Vec<(V, DVec2)>| -> Result<()> {
        let mut handles = Vec::with_capacity(verts.len());
        for (v, q) in verts {
            let h = cdt.insert(Point2::new(q.x, q.y)).map_err(|_| overlap())?;
            if names.insert(h.index(), (v, q)).is_some_and(|(old, _)| old != v) {
                return Err(overlap());
            }
            handles.push(h);
        }
        for k in 0..handles.len() {
            let (a, b) = (handles[k], handles[(k + 1) % handles.len()]);
            if a == b || !cdt.can_add_constraint(a, b) {
                return Err(overlap());
            }
            cdt.add_constraint(a, b);
        }
        Ok(())
    };
    for lp in loops {
        add_loop(&mut cdt, lp.iter().map(|&i| (V::Cut(i), pts[i as usize])).collect())?;
    }
    for r in rings {
        add_loop(&mut cdt, r.iter().map(|&i| (V::New(i), flat(extra[i as usize]))).collect())?;
    }
    // Dedans ou dehors : on change de côté à chaque contour franchi, en partant de l'extérieur.
    let mut state: HashMap<usize, bool> = HashMap::new();
    let mut stack = Vec::new();
    for face in cdt.inner_faces() {
        for edge in face.adjacent_edges() {
            if edge.rev().is_outer_edge() && !state.contains_key(&face.fix().index()) {
                state.insert(face.fix().index(), edge.is_constraint_edge());
                stack.push(face.fix());
            }
        }
    }
    while let Some(fix) = stack.pop() {
        let face = cdt.face(fix);
        let inside = state[&fix.index()];
        for edge in face.adjacent_edges() {
            if let Some(other) = edge.rev().face().as_inner()
                && !state.contains_key(&other.fix().index())
            {
                state.insert(other.fix().index(), inside != edge.is_constraint_edge());
                stack.push(other.fix());
            }
        }
    }
    let mut out = Vec::new();
    for face in cdt.inner_faces() {
        if state.get(&face.fix().index()).copied().unwrap_or(false) {
            let vs = face.vertices().map(|h| names.get(&h.fix().index()).copied());
            let [Some(a), Some(b), Some(c)] = vs else { return Err(overlap()) };
            out.push([a, b, c]);
        }
    }
    Ok(out)
}

/// Ajoute un maillage à un autre (mêmes textures).
fn append(dst: &mut Mesh, src: &Mesh) {
    let base = dst.positions.len() as u32;
    let first = dst.indices.len() as u32;
    dst.positions.extend_from_slice(&src.positions);
    dst.normals.extend_from_slice(&src.normals);
    if let (Some(a), Some(b)) = (&mut dst.colors, &src.colors) {
        a.extend_from_slice(b);
    }
    if let (Some(a), Some(b)) = (&mut dst.uvs, &src.uvs) {
        a.extend_from_slice(b);
    }
    dst.indices.extend(src.indices.iter().map(|i| i + base));
    dst.parts.extend(src.parts.iter().map(|p| Part { first: p.first + first, ..*p }));
}

/// Les deux moitiés d'un modèle coupé : ses `first` premiers triangles (moitié négative,
/// `Outcome::halves[0]`), puis les autres.
#[cfg(test)]
pub fn split_at(mesh: &Mesh, first: usize) -> [Mesh; 2] {
    let n = mesh.triangle_count();
    let first = first.min(n);
    [sub_mesh(mesh, &(0..first).collect::<Vec<_>>()), sub_mesh(mesh, &(first..n).collect::<Vec<_>>())]
}

/// Maillage réduit à certains triangles (sommets inutilisés retirés, textures gardées).
fn sub_mesh(mesh: &Mesh, tris: &[usize]) -> Mesh {
    let mut texture_of = vec![None; mesh.triangle_count()];
    for p in &mesh.parts {
        for t in (p.first / 3)..((p.first + p.count) / 3) {
            if let Some(s) = texture_of.get_mut(t as usize) {
                *s = p.texture;
            }
        }
    }
    let mut map: HashMap<u32, u32> = HashMap::new();
    let mut src_of: Vec<u32> = Vec::new();
    let mut by_tex: Vec<(Option<usize>, Vec<u32>)> = Vec::new();
    for &k in tris {
        let tex = texture_of[k];
        let mapped: [u32; 3] = std::array::from_fn(|j| {
            let i = mesh.indices[k * 3 + j];
            *map.entry(i).or_insert_with(|| {
                src_of.push(i);
                (src_of.len() - 1) as u32
            })
        });
        match by_tex.iter_mut().find(|(x, _)| *x == tex) {
            Some((_, v)) => v.extend_from_slice(&mapped),
            None => by_tex.push((tex, mapped.to_vec())),
        }
    }
    let pick = |i: &u32| *i as usize;
    let mut out = Mesh {
        positions: src_of.iter().map(|i| mesh.positions[pick(i)]).collect(),
        normals: src_of.iter().map(|i| mesh.normals.get(pick(i)).copied().unwrap_or([0.0; 3])).collect(),
        colors: mesh.colors.as_ref().map(|c| src_of.iter().map(|i| c[pick(i)]).collect()),
        uvs: mesh.uvs.as_ref().map(|c| src_of.iter().map(|i| c[pick(i)]).collect()),
        textures: mesh.textures.clone(),
        ..Default::default()
    };
    for (texture, idx) in by_tex {
        let first = out.indices.len() as u32;
        out.indices.extend(idx);
        out.parts.push(Part { first, count: out.indices.len() as u32 - first, texture });
    }
    out.fill_missing_normals();
    out
}

/// Traits de la section du maillage par le plan, pour l'aperçu.
pub fn section_segments(mesh: &Mesh, plane: &Plane) -> Vec<[Vec3; 2]> {
    let d: Vec<f64> = mesh.positions.iter().map(|q| plane.distance(Vec3::from(*q).as_dvec3())).collect();
    let mut out = Vec::new();
    for t in mesh.indices.as_chunks::<3>().0 {
        let mut pts = [Vec3::ZERO; 2];
        let mut n = 0;
        for k in 0..3 {
            let (a, b) = (t[k] as usize, t[(k + 1) % 3] as usize);
            if (d[a] > 0.0) != (d[b] > 0.0) && n < 2 {
                let s = (d[a] / (d[a] - d[b])) as f32;
                let (pa, pb) = (Vec3::from(mesh.positions[a]), Vec3::from(mesh.positions[b]));
                pts[n] = pa + (pb - pa) * s;
                n += 1;
            }
        }
        if n == 2 {
            out.push(pts);
        }
    }
    out
}

/// Milieu du modèle sur un axe, en mm : position par défaut du plan.
pub fn middle_mm(model: &crate::mesh::Model, axis: Axis) -> f32 {
    let s = model.stats_mm();
    (s.min[axis.index()] + s.max[axis.index()]) * 0.5
}

/// Fichiers des deux moitiés : `nom-1.ext` (côté négatif) et `nom-2.ext`.
pub fn half_paths(output: &std::path::Path) -> [std::path::PathBuf; 2] {
    let stem = output.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_else(|| "morceau".into());
    let ext = output.extension().map(|e| format!(".{}", e.to_string_lossy())).unwrap_or_default();
    [1, 2].map(|k| output.with_file_name(format!("{stem}-{k}{ext}")))
}

/// `--cut <entrée> <sortie> [options]` : écrit les deux moitiés à côté de la sortie.
pub fn cli(args: &[std::ffi::OsString], model: &crate::mesh::Model) -> i32 {
    let opt = |name: &str| {
        let i = args.iter().position(|a| a == name)?;
        args.get(i + 1)?.to_str().map(str::to_owned)
    };
    let flag = |name: &str| args.iter().any(|a| a == name);
    let num = |name: &str| -> Result<Option<f32>> {
        opt(name)
            .map(|v| v.replace(',', ".").parse::<f32>().map_err(|_| anyhow::anyhow!("{name} attend un nombre")))
            .transpose()
    };
    let parsed = (|| -> Result<(Params, Vec<DVec3>)> {
        let mut p = Params::default();
        if let Some(a) = opt("--axe") {
            p.axis = Axis::parse(&a).ok_or_else(|| anyhow::anyhow!("--axe attend x, y ou z"))?;
        }
        p.position_mm = num("--position")?.unwrap_or_else(|| middle_mm(model, p.axis));
        if let Some(t) = opt("--inclinaison") {
            let v: Vec<f32> = t.split(['/', ';']).map(|x| x.trim().replace(',', ".").parse()).collect::<Result<_, _>>().map_err(|_| anyhow::anyhow!("--inclinaison attend deux angles, par exemple 10/0"))?;
            p.tilt_deg = [v.first().copied().unwrap_or(0.0), v.get(1).copied().unwrap_or(0.0)];
        }
        match opt("--tenons").as_deref() {
            None | Some("auto") => {}
            Some("aucun" | "0") => p.pins = false,
            Some(n) => p.count = Some(n.parse().map_err(|_| anyhow::anyhow!("--tenons attend auto, aucun ou un nombre par îlot"))?),
        }
        p.diameter_mm = num("--diametre")?.unwrap_or(p.diameter_mm);
        p.height_mm = num("--hauteur")?.unwrap_or(p.height_mm);
        p.clearance_mm = num("--jeu")?.unwrap_or(p.clearance_mm);
        p.gap_mm = num("--ecart")?.unwrap_or(p.gap_mm);
        if flag("--carre") {
            p.shape = Shape::Square;
        }
        p.pins_on_positive = flag("--tenons-cote-positif");
        // --sections "x,y,z;x,y,z" : points en mm dans les îlots à couper
        let mut picks = Vec::new();
        if let Some(list) = opt("--sections") {
            for q in list.split(';').filter(|q| !q.trim().is_empty()) {
                let v: Vec<f64> = q.split(',').map(|x| x.trim().parse()).collect::<Result<_, _>>().map_err(|_| anyhow::anyhow!("--sections attend des points x,y,z séparés par ; (en mm, point décimal)"))?;
                let [x, y, z] = v[..] else { bail!("--sections attend des points x,y,z séparés par ;") };
                picks.push(DVec3::new(x, y, z) / f64::from(model.unit_mm));
            }
        }
        Ok((p, picks))
    })();
    let (p, picks) = match parsed {
        Ok(p) => p,
        Err(e) => {
            eprintln!("Erreur : {e}");
            return 1;
        }
    };
    let Some(output) = args.get(2).map(std::path::PathBuf::from) else {
        eprintln!("Il manque le fichier de sortie");
        return 1;
    };
    let Some(format) = crate::export::Format::for_path(&output, flag("--ascii")) else {
        eprintln!("Format de sortie « {} » non pris en charge", output.display());
        return 1;
    };
    let t0 = std::time::Instant::now();
    let out = match cut_picked(&model.mesh, &p, model.unit_mm, &picks) {
        Ok(o) => o,
        Err(e) => {
            eprintln!("Coupe impossible : {e}");
            return 1;
        }
    };
    println!("{} en {:.0} ms (plan {} = {} mm)", out.summary(&p), t0.elapsed().as_secs_f64() * 1000.0, p.axis.label(), fmt(p.position_mm));
    if let Some(w) = out.warning(&p) {
        println!("Attention : {w}");
    }
    let names = ["côté négatif", "côté positif"];
    for (k, path) in half_paths(&output).iter().enumerate() {
        let half = &out.halves[k];
        let r = crate::repair::check(half);
        let role = if !p.pins || out.pins == 0 { "" } else if (k == 1) == p.pins_on_positive { ", avec les tenons" } else { ", avec les trous" };
        println!("Moitié {} ({}{role}) : {} triangles, contrôle : {}", k + 1, names[k], half.triangle_count(), if r.printable() { "prête à imprimer" } else { "à vérifier" });
        if let Err(e) = crate::export::save(half, model.up, model.unit_mm, format, path) {
            eprintln!("Erreur : {e}");
            return 1;
        }
        println!("Écrit {}", path.display());
    }
    0
}

#[cfg(test)]
mod tests;
