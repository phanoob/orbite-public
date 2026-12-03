//! Maillage commun à tous les formats : sommets indexés, normales, couleurs optionnelles.

use glam::Vec3;
use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};
use std::sync::Arc;

pub const DEFAULT_COLOR: [u8; 4] = [200, 203, 210, 255];

/// Axe vertical d'origine du fichier (STL/3MF : Z, glTF/OBJ : Y).
#[derive(Clone, Copy, PartialEq, Eq, Debug, serde::Serialize, serde::Deserialize)]
pub enum UpAxis {
    Y,
    Z,
}

#[derive(Default, Clone)]
pub struct Mesh {
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub colors: Option<Vec<[u8; 4]>>,
    /// Coordonnées de texture (origine en haut à gauche, comme le glTF).
    pub uvs: Option<Vec<[f32; 2]>>,
    pub indices: Vec<u32>,
    pub textures: Vec<Arc<Texture>>,
    /// Plages d'indices qui partagent la même texture, dans l'ordre.
    pub parts: Vec<Part>,
    /// Nombre de sommets (3 ou 4) de chaque polygone d'origine, triangulé en éventail
    /// dans `indices` ; `None` : que des triangles.
    pub faces: Option<Vec<u8>>,
}

/// Polygone d'origine : triangle ou quad.
#[derive(Clone, Copy)]
pub struct Poly {
    v: [u32; 4],
    n: usize,
    /// Indice de son premier triangle.
    pub tri: usize,
}

impl Poly {
    pub fn verts(&self) -> &[u32] {
        &self.v[..self.n]
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Part {
    pub first: u32,
    pub count: u32,
    pub texture: Option<usize>,
}

/// Image RGBA (sRGB), avec si possible le fichier d'origine pour le réexporter sans perte.
pub struct Texture {
    pub width: u32,
    pub height: u32,
    pub rgba: Vec<u8>,
    /// Octets encodés et extension (« png », « jpg »…).
    pub encoded: Option<(Vec<u8>, &'static str)>,
    /// Matière du fichier, pour le rendu réaliste.
    pub pbr: Option<Arc<PbrMaps>>,
}

/// Matière métal/rugosité d'une texture (glTF).
pub struct PbrMaps {
    /// Vert : rugosité, bleu : métal.
    pub metal_rough: Option<Arc<Texture>>,
    /// Carte de relief (normales).
    pub normal: Option<Arc<Texture>>,
    pub metal: f32,
    pub rough: f32,
}

impl Texture {
    pub fn from_encoded(bytes: Vec<u8>) -> Option<Texture> {
        let format = image::guess_format(&bytes).ok()?;
        let img = image::load_from_memory_with_format(&bytes, format).ok()?.to_rgba8();
        let ext = match format {
            image::ImageFormat::Png => Some("png"),
            image::ImageFormat::Jpeg => Some("jpg"),
            _ => None,
        };
        Some(Texture {
            width: img.width(),
            height: img.height(),
            rgba: img.into_raw(),
            encoded: ext.map(|e| (bytes, e)),
            pbr: None,
        })
    }

    /// Fichier PNG ou JPEG prêt à écrire (réencodé en PNG si besoin, ex. WebP).
    pub fn file_bytes(&self) -> anyhow::Result<(std::borrow::Cow<'_, [u8]>, &'static str)> {
        if let Some((b, ext)) = &self.encoded {
            return Ok((std::borrow::Cow::Borrowed(b), ext));
        }
        let mut out = Vec::new();
        image::write_buffer_with_format(
            &mut std::io::Cursor::new(&mut out),
            &self.rgba,
            self.width,
            self.height,
            image::ExtendedColorType::Rgba8,
            image::ImageFormat::Png,
        )?;
        Ok((std::borrow::Cow::Owned(out), "png"))
    }

    /// Couleur au point (u, v), en répétant la texture.
    pub fn sample(&self, uv: [f32; 2]) -> [u8; 4] {
        let (w, h) = (self.width as usize, self.height as usize);
        if w == 0 || h == 0 || self.rgba.len() < w * h * 4 {
            return [255; 4];
        }
        let x = (((uv[0] - uv[0].floor()) * w as f32) as usize).min(w - 1);
        let y = (((uv[1] - uv[1].floor()) * h as f32) as usize).min(h - 1);
        let o = (y * w + x) * 4;
        [self.rgba[o], self.rgba[o + 1], self.rgba[o + 2], self.rgba[o + 3]]
    }
}

pub struct Model {
    pub name: String,
    pub path: std::path::PathBuf,
    pub format: &'static str,
    pub mesh: Mesh,
    pub up: UpAxis,
    /// Le fichier fournissait de vraies normales lisses.
    pub smooth: bool,
    /// Millimètres par unité du maillage (1 après une lecture, qui convertit tout en millimètres).
    pub unit_mm: f32,
    pub stats: Stats,
    pub load_ms: f64,
    /// Plaque à montrer debout (lithophanie), même si elle s'exporte à plat.
    pub standing: Option<Standing>,
}

/// Lithophanie : de quel côté du fichier est le relief.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Standing {
    /// Axe de l'épaisseur : 0, 1 ou 2 pour X, Y ou Z.
    pub axis: usize,
    /// Le relief regarde les valeurs croissantes de cet axe.
    pub positive: bool,
    /// Reconnue dans un fichier : l'impression garde l'axe vertical du fichier.
    pub from_file: bool,
}

impl Model {
    /// Même modèle avec un nouveau maillage (après une retouche).
    pub fn with_mesh(&self, mesh: Mesh, smooth: bool) -> Model {
        Model {
            name: self.name.clone(),
            path: self.path.clone(),
            format: self.format,
            stats: mesh.stats(),
            mesh,
            up: self.up,
            smooth,
            unit_mm: self.unit_mm,
            load_ms: self.load_ms,
            standing: self.standing,
        }
    }

    /// Marque une lithophanie rouverte depuis un fichier, pour la montrer comme à sa création.
    pub fn recognized(mut self) -> Model {
        if self.standing.is_none() && self.format != "Lithophanie" {
            self.standing = crate::lithophane::recognize(&self.mesh);
        }
        self
    }

    /// Axe vertical à l'écran, sauf si l'utilisateur en impose un.
    pub fn shown_up(&self, forced: Option<UpAxis>) -> UpAxis {
        forced.unwrap_or(match (self.standing, self.up) {
            (Some(s), UpAxis::Z) if s.axis == 2 => UpAxis::Y,
            (Some(s), UpAxis::Y) if s.axis == 1 => UpAxis::Z,
            _ => self.up,
        })
    }

    /// Axe vertical pour l'impression. Un fichier rouvert garde le sien : c'est dans cette pose
    /// qu'il sera exporté et envoyé au trancheur.
    pub fn print_up(&self, forced: Option<UpAxis>) -> UpAxis {
        match self.standing {
            Some(s) if s.from_file => forced.unwrap_or(self.up),
            _ => self.shown_up(forced),
        }
    }

    /// Vue qui montre le relief d'une plaque debout.
    pub fn relief_view(&self, forced: Option<UpAxis>) -> Option<crate::camera::View> {
        use crate::camera::View;
        let s = self.standing?;
        // Vers l'écran, l'axe vertical du fichier devient Y
        let (axis, positive) = match (self.shown_up(forced), s.axis) {
            (UpAxis::Z, 1) => (2, !s.positive),
            (UpAxis::Z, 2) => (1, s.positive),
            (_, axis) => (axis, s.positive),
        };
        Some(match (axis, positive) {
            (0, true) => View::Right,
            (0, false) => View::Left,
            (1, true) => View::Top,
            (1, false) => View::Bottom,
            (_, true) => View::Front,
            (_, false) => View::Back,
        })
    }

    /// Statistiques converties en millimètres.
    pub fn stats_mm(&self) -> Stats {
        let u = self.unit_mm;
        let s = self.stats;
        Stats {
            min: s.min * u,
            max: s.max * u,
            area: s.area * (u as f64).powi(2),
            volume: s.volume * (u as f64).powi(3),
            ..s
        }
    }
}

#[derive(Clone, Copy, Default)]
pub struct Stats {
    pub triangles: usize,
    pub vertices: usize,
    pub min: Vec3,
    pub max: Vec3,
    pub area: f64,
    pub volume: f64,
}

/// Couleur d'une partie ajoutée au maillage.
pub enum PartColor {
    None,
    Uniform([u8; 4]),
    PerVertex(Vec<[u8; 4]>),
}

impl Mesh {
    pub fn triangle_count(&self) -> usize {
        self.indices.len() / 3
    }

    /// Ajoute une partie (sommets déjà transformés). Les normales absentes sont calculées à la fin.
    pub fn append(
        &mut self,
        positions: &[[f32; 3]],
        normals: Option<&[[f32; 3]]>,
        color: PartColor,
        indices: &[u32],
    ) {
        self.append_textured(positions, normals, color, indices, None, None);
    }

    /// Comme `append`, avec des coordonnées de texture et l'indice d'une texture de `textures`.
    pub fn append_textured(
        &mut self,
        positions: &[[f32; 3]],
        normals: Option<&[[f32; 3]]>,
        color: PartColor,
        indices: &[u32],
        uvs: Option<&[[f32; 2]]>,
        texture: Option<usize>,
    ) {
        let base = self.positions.len() as u32;
        let n = positions.len();
        let uvs = uvs.filter(|u| u.len() == n);
        let texture = texture.filter(|_| uvs.is_some());
        match (uvs, &mut self.uvs) {
            (Some(u), Some(all)) => all.extend_from_slice(u),
            (Some(u), all @ None) => {
                let mut v = vec![[0.0; 2]; base as usize];
                v.extend_from_slice(u);
                *all = Some(v);
            }
            (None, Some(all)) => all.extend(std::iter::repeat_n([0.0; 2], n)),
            (None, None) => {}
        }
        let first = self.indices.len() as u32;
        let count = indices.len() as u32;
        match self.parts.last_mut() {
            Some(p) if p.texture == texture && p.first + p.count == first => p.count += count,
            _ => self.parts.push(Part { first, count, texture }),
        }
        self.positions.extend_from_slice(positions);
        match normals {
            Some(ns) if ns.len() == n => self.normals.extend_from_slice(ns),
            _ => self.normals.extend(std::iter::repeat_n([0.0; 3], n)),
        }
        match color {
            PartColor::None => {
                if let Some(c) = &mut self.colors {
                    c.extend(std::iter::repeat_n(DEFAULT_COLOR, n));
                }
            }
            PartColor::Uniform(col) => {
                self.colors_mut(base as usize)
                    .extend(std::iter::repeat_n(col, n));
            }
            PartColor::PerVertex(v) => {
                let c = self.colors_mut(base as usize);
                if v.len() == n {
                    c.extend_from_slice(&v);
                } else {
                    c.extend(std::iter::repeat_n(DEFAULT_COLOR, n));
                }
            }
        }
        self.indices.extend(indices.iter().map(|i| i + base));
        self.faces = None;
    }

    fn colors_mut(&mut self, filled: usize) -> &mut Vec<[u8; 4]> {
        self.colors
            .get_or_insert_with(|| vec![DEFAULT_COLOR; filled])
    }

    /// Calcule les normales (pondérées par l'aire) des sommets qui n'en ont pas.
    pub fn fill_missing_normals(&mut self) {
        let missing: Vec<bool> = self.normals.iter().map(|n| *n == [0.0; 3]).collect();
        if !missing.iter().any(|m| *m) {
            return;
        }
        let mut acc = vec![Vec3::ZERO; self.positions.len()];
        for t in self.indices.as_chunks::<3>().0 {
            let (a, b, c) = (t[0] as usize, t[1] as usize, t[2] as usize);
            let pa = Vec3::from(self.positions[a]);
            let fnrm =
                (Vec3::from(self.positions[b]) - pa).cross(Vec3::from(self.positions[c]) - pa);
            acc[a] += fnrm;
            acc[b] += fnrm;
            acc[c] += fnrm;
        }
        for (i, m) in missing.iter().enumerate() {
            if *m {
                self.normals[i] = acc[i].normalize_or(Vec3::Y).into();
            }
        }
    }

    /// Retire les indices hors limites et les triangles dégénérés par indices.
    pub fn sanitize(&mut self) {
        let n = self.positions.len() as u32;
        let mut out = Vec::with_capacity(self.indices.len());
        let mut parts = Vec::with_capacity(self.parts.len());
        for p in &self.parts {
            let first = out.len() as u32;
            let range = &self.indices[p.first as usize..(p.first + p.count) as usize];
            for t in range.as_chunks::<3>().0 {
                if t.iter().all(|&i| i < n) && t[0] != t[1] && t[1] != t[2] && t[0] != t[2] {
                    out.extend_from_slice(t);
                }
            }
            let count = out.len() as u32 - first;
            if count > 0 {
                parts.push(Part { first, count, ..*p });
            }
        }
        // Les polygones ne restent valides que si aucun triangle n'a été retiré
        if out.len() != self.indices.len() {
            self.faces = None;
        }
        self.indices = out;
        self.parts = parts;
    }

    /// Recalcule toutes les normales (lisses, pondérées par l'aire).
    pub fn recompute_normals(&mut self) {
        self.normals = vec![[0.0; 3]; self.positions.len()];
        self.fill_missing_normals();
    }

    /// Polygones dans l'ordre des indices (des triangles si `faces` est absent).
    pub fn polygons(&self) -> impl Iterator<Item = Poly> + '_ {
        let tris = self.indices.as_chunks::<3>().0;
        let mut tri = 0;
        let mut sizes = self.faces.as_deref().unwrap_or(&[]).iter();
        let quads = self.faces.is_some();
        std::iter::from_fn(move || {
            let t = tris.get(tri)?;
            let n = if quads { *sizes.next()? as usize } else { 3 };
            let poly = if n == 4 && tri + 1 < tris.len() {
                Poly { v: [t[0], t[1], t[2], tris[tri + 1][2]], n: 4, tri }
            } else {
                Poly { v: [t[0], t[1], t[2], 0], n: 3, tri }
            };
            tri += poly.n - 2;
            Some(poly)
        })
    }

    pub fn polygon_count(&self) -> usize {
        self.faces.as_ref().map_or(self.triangle_count(), Vec::len)
    }

    pub fn quad_count(&self) -> usize {
        self.faces.as_ref().map_or(0, |f| f.iter().filter(|&&n| n == 4).count())
    }

    /// Copie mise à l'échelle sur chaque axe (normales corrigées si l'échelle n'est pas uniforme).
    pub fn scaled(&self, f: [f32; 3]) -> Mesh {
        let mut m = self.clone();
        for p in &mut m.positions {
            *p = [p[0] * f[0], p[1] * f[1], p[2] * f[2]];
        }
        if f[0] != f[1] || f[1] != f[2] {
            let inv = Vec3::new(1.0 / f[0], 1.0 / f[1], 1.0 / f[2]);
            for n in &mut m.normals {
                *n = (Vec3::from(*n) * inv).normalize_or(Vec3::Y).into();
            }
        }
        // Une échelle négative retourne les faces : on remet l'ordre des sommets à l'endroit
        if f[0] * f[1] * f[2] < 0.0 {
            m.flip_winding();
        }
        m
    }

    /// Inverse l'ordre des sommets de chaque face, quads compris.
    pub fn flip_winding(&mut self) {
        let polys: Vec<(usize, usize)> = self.polygons().map(|p| (p.tri, p.n)).collect();
        for (tri, n) in polys {
            let t = &mut self.indices[tri * 3..(tri + n - 2) * 3];
            if n == 4 {
                // (a, b, c, d) devient (a, d, c, b)
                let (a, b, c, d) = (t[0], t[1], t[2], t[5]);
                t.copy_from_slice(&[a, d, c, a, c, b]);
            } else {
                t.swap(1, 2);
            }
        }
    }

    /// Couleurs de sommets avec les textures « cuites » dedans (pour les formats sans texture).
    pub fn baked_colors(&self) -> Option<Vec<[u8; 4]>> {
        let uvs = self.uvs.as_ref().filter(|_| !self.textures.is_empty());
        let Some(uvs) = uvs else { return self.colors.clone() };
        let mut out = self.colors.clone().unwrap_or_else(|| vec![DEFAULT_COLOR; self.positions.len()]);
        let mut done = vec![false; self.positions.len()];
        for p in &self.parts {
            let Some(tex) = p.texture.and_then(|t| self.textures.get(t)) else { continue };
            for &i in &self.indices[p.first as usize..(p.first + p.count) as usize] {
                let i = i as usize;
                if !std::mem::replace(&mut done[i], true) {
                    let s = tex.sample(uvs[i]);
                    let c = out[i];
                    out[i] = [0, 1, 2, 3].map(|k| ((s[k] as u32 * c[k] as u32) / 255) as u8);
                }
            }
        }
        Some(out)
    }

    pub fn stats(&self) -> Stats {
        let mut min = Vec3::splat(f32::MAX);
        let mut max = Vec3::splat(f32::MIN);
        for p in &self.positions {
            let v = Vec3::from(*p);
            min = min.min(v);
            max = max.max(v);
        }
        if self.positions.is_empty() {
            min = Vec3::ZERO;
            max = Vec3::ZERO;
        }
        let (mut area, mut volume) = (0.0f64, 0.0f64);
        for t in self.indices.as_chunks::<3>().0 {
            let a = Vec3::from(self.positions[t[0] as usize]).as_dvec3();
            let b = Vec3::from(self.positions[t[1] as usize]).as_dvec3();
            let c = Vec3::from(self.positions[t[2] as usize]).as_dvec3();
            area += (b - a).cross(c - a).length() * 0.5;
            volume += a.dot(b.cross(c)) / 6.0;
        }
        Stats {
            triangles: self.triangle_count(),
            vertices: self.positions.len(),
            min,
            max,
            area,
            volume: volume.abs(),
        }
    }

    /// Liste des arêtes uniques (paires d'indices) pour l'affichage filaire.
    /// Avec des quads, leurs diagonales ne sont pas affichées.
    pub fn edges(&self) -> Vec<u32> {
        let mut e: Vec<u64> = Vec::with_capacity(self.indices.len());
        for poly in self.polygons() {
            let v = poly.verts();
            for k in 0..v.len() {
                let (a, b) = (v[k], v[(k + 1) % v.len()]);
                let (lo, hi) = if a < b { (a, b) } else { (b, a) };
                e.push(((lo as u64) << 32) | hi as u64);
            }
        }
        e.sort_unstable();
        e.dedup();
        let mut out = Vec::with_capacity(e.len() * 2);
        for k in e {
            out.push((k >> 32) as u32);
            out.push(k as u32);
        }
        out
    }

    /// Copie du maillage convertie vers un autre axe vertical et une autre échelle.
    pub fn transformed(&self, from: UpAxis, to: UpAxis, scale: f32) -> std::borrow::Cow<'_, Mesh> {
        if from == to && scale == 1.0 {
            return std::borrow::Cow::Borrowed(self);
        }
        // Y-up -> Z-up : (x, y, z) -> (x, -z, y) ; Z-up -> Y-up : (x, y, z) -> (x, z, -y)
        let f = |p: [f32; 3]| match (from == to, to) {
            (true, _) => p,
            (false, UpAxis::Z) => [p[0], -p[2], p[1]],
            (false, UpAxis::Y) => [p[0], p[2], -p[1]],
        };
        let mut m = self.clone();
        m.positions.iter_mut().for_each(|p| {
            let q = f(*p);
            *p = [q[0] * scale, q[1] * scale, q[2] * scale];
        });
        m.normals.iter_mut().for_each(|n| *n = f(*n));
        std::borrow::Cow::Owned(m)
    }
}

/// Fusionne les sommets identiques (STL, 3MF triangulés à plat).
pub struct Welder {
    map: HashMap<[u32; 3], u32, BuildHasherDefault<FxHasher>>,
    pub positions: Vec<[f32; 3]>,
    pub indices: Vec<u32>,
}

impl Welder {
    pub fn with_capacity(tris: usize) -> Self {
        Self {
            map: HashMap::with_capacity_and_hasher(tris / 2 + 16, Default::default()),
            positions: Vec::with_capacity(tris / 2 + 16),
            indices: Vec::with_capacity(tris * 3),
        }
    }

    #[inline]
    pub fn push(&mut self, p: [f32; 3]) {
        // +0.0 et -0.0 doivent donner le même sommet
        let key = [
            (p[0] + 0.0).to_bits(),
            (p[1] + 0.0).to_bits(),
            (p[2] + 0.0).to_bits(),
        ];
        let next = self.positions.len() as u32;
        let idx = *self.map.entry(key).or_insert(next);
        if idx == next {
            self.positions.push(p);
        }
        self.indices.push(idx);
    }
}

/// Hachage rapide (type FxHash) pour la fusion de sommets.
#[derive(Default)]
pub struct FxHasher(u64);

impl Hasher for FxHasher {
    #[inline]
    fn write(&mut self, bytes: &[u8]) {
        for b in bytes {
            self.write_u64(*b as u64);
        }
    }
    #[inline]
    fn write_u32(&mut self, i: u32) {
        self.write_u64(i as u64);
    }
    #[inline]
    fn write_u64(&mut self, i: u64) {
        self.0 = (self.0.rotate_left(5) ^ i).wrapping_mul(0x51_7c_c1_b7_27_22_0a_95);
    }
    #[inline]
    fn write_usize(&mut self, i: usize) {
        self.write_u64(i as u64);
    }
    #[inline]
    fn finish(&self) -> u64 {
        self.0
    }
}
