//! Fichiers pour graveuse laser (bois, contreplaqué, cuir…) : texte ou image en tracés SVG / DXF,
//! ou image en niveaux de gris (PNG avec sa résolution, pour garder la taille réelle).
//!
//! Conventions retenues (celles de LightBurn et LaserGRBL) :
//! - noir = pleine puissance, blanc = laser éteint ; le transparent compte comme du blanc ;
//! - tracés en millimètres, origine en bas à gauche du dessin, rien n'est déformé ;
//! - en SVG, le remplissage noir veut dire « graver la surface », le contour rouge fin
//!   « suivre le trait » (découpe ou marquage) : le logiciel du laser en fait deux calques ;
//! - le DXF (R12, le plus lu) ne porte que des contours fermés : au logiciel de choisir
//!   remplissage ou découpe.

use crate::lithophane;
use crate::text3d;
use anyhow::{Context, Result, bail, ensure};
use glam::DVec2;
use image::{DynamicImage, GrayImage, Luma, imageops};
use std::collections::HashMap;
use std::fmt::Write as _;
use std::path::Path;

/// Fichier à écrire, d'après son extension.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Output {
    Svg,
    Dxf,
    Png,
}

impl Output {
    pub fn for_path(path: &Path) -> Option<Output> {
        let ext = path.extension()?.to_str()?.to_ascii_lowercase();
        Some(match ext.as_str() {
            "svg" => Output::Svg,
            "dxf" => Output::Dxf,
            "png" => Output::Png,
            _ => return None,
        })
    }
}

/// Ce que le laser fait des tracés (SVG seulement).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default, serde::Serialize, serde::Deserialize)]
pub enum Stroke {
    /// Surfaces pleines, à graver en balayage.
    #[default]
    Fill,
    /// Contours seuls, à suivre au trait (découpe, marquage).
    Line,
}

/// Rendu d'une image en points du laser.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default, serde::Serialize, serde::Deserialize)]
pub enum Shading {
    /// 256 niveaux de gris : la puissance suit la teinte (laser à puissance variable).
    #[default]
    Gray,
    /// Points noirs ou blancs répartis pour donner l'illusion des gris (Floyd-Steinberg).
    Dither,
    /// Noir ou blanc selon le seuil : logos, dessins au trait.
    Threshold,
}

impl Shading {
    pub fn parse(s: &str) -> Option<Shading> {
        Some(match s.to_ascii_lowercase().as_str() {
            "gris" | "gray" | "grayscale" => Shading::Gray,
            "tramage" | "dither" => Shading::Dither,
            "seuil" | "threshold" => Shading::Threshold,
            _ => return None,
        })
    }

    pub fn label(self) -> &'static str {
        match self {
            Shading::Gray => "Niveaux de gris",
            Shading::Dither => "Tramage",
            Shading::Threshold => "Noir et blanc",
        }
    }
}

/// Réglages d'une image pour le laser.
#[derive(Clone, Copy, PartialEq, Debug, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct ImageParams {
    /// Largeur gravée.
    pub width_mm: f32,
    /// Hauteur gravée ; 0 : celle que donnent les proportions. Sinon l'image est recadrée au
    /// centre, jamais déformée.
    pub height_mm: f32,
    /// Points par pouce : 254 donne un point tous les 0,1 mm.
    pub dpi: f32,
    pub shading: Shading,
    /// Seuil du noir et blanc et du tracé, de 0 (tout blanc) à 1 (tout noir).
    pub threshold: f32,
    /// Au-dessus de 1, les gris moyens foncissent ; en dessous, ils s'éclaircissent.
    pub gamma: f32,
    /// Échange clair et sombre (gravure sur ardoise, bois teinté, tampon).
    pub invert: bool,
}

impl Default for ImageParams {
    fn default() -> Self {
        Self { width_mm: 100.0, height_mm: 0.0, dpi: 254.0, shading: Shading::Gray, threshold: 0.5, gamma: 1.0, invert: false }
    }
}

impl ImageParams {
    fn check(&self) -> Result<()> {
        ensure!(self.width_mm > 0.0 && self.width_mm <= 5000.0, "Largeur impossible (de 0 à 5 000 mm)");
        ensure!(self.height_mm >= 0.0 && self.height_mm <= 5000.0, "Hauteur impossible (de 0 à 5 000 mm)");
        ensure!(self.dpi >= 25.0 && self.dpi <= 1500.0, "Résolution impossible (de 25 à 1 500 points par pouce)");
        ensure!(self.gamma > 0.05 && self.gamma < 20.0, "Gamma impossible");
        ensure!((0.0..=1.0).contains(&self.threshold), "Le seuil va de 0 à 1");
        Ok(())
    }
}

// ---------------------------------------------------------------------------------------------
// Image en niveaux de gris

/// Luminosité de 0 (noir) à 1 (blanc), le transparent posé sur du blanc.
fn lightness(img: &DynamicImage) -> (u32, u32, Vec<f32>) {
    let rgba = img.to_rgba8();
    let v = rgba
        .pixels()
        .map(|p| {
            let [r, g, b, a] = p.0.map(|c| f32::from(c) / 255.0);
            let l = 0.2126 * r + 0.7152 * g + 0.0722 * b;
            l * a + (1.0 - a)
        })
        .collect();
    (rgba.width(), rgba.height(), v)
}

/// Image recadrée au centre aux proportions voulues, puis mise à `w` × `h` points.
fn fit(img: &DynamicImage, w: u32, h: u32, filter: imageops::FilterType) -> GrayImage {
    let (iw, ih, v) = lightness(img);
    let gray = GrayImage::from_fn(iw, ih, |x, y| Luma([(v[(y * iw + x) as usize] * 255.0).round() as u8]));
    let want = w as f64 / h as f64;
    let have = iw as f64 / ih as f64;
    let (cw, ch) = if have > want { (((ih as f64) * want).round().max(1.0) as u32, ih) } else { (iw, ((iw as f64) / want).round().max(1.0) as u32) };
    let cropped = imageops::crop_imm(&gray, (iw - cw) / 2, (ih - ch) / 2, cw, ch).to_image();
    imageops::resize(&cropped, w, h, filter)
}

/// Taille en points d'une image gravée, et hauteur gravée en mm.
pub fn raster_size(img_w: u32, img_h: u32, p: &ImageParams) -> (u32, u32, f32) {
    let h_mm = if p.height_mm > 0.0 { p.height_mm } else { p.width_mm * img_h as f32 / img_w.max(1) as f32 };
    let px = |mm: f32| ((mm / 25.4 * p.dpi).round() as u32).max(1);
    (px(p.width_mm), px(h_mm), h_mm)
}

/// Image prête pour le laser : noir = pleine puissance.
pub fn raster(img: &DynamicImage, p: &ImageParams) -> Result<GrayImage> {
    p.check()?;
    let (w, h, _) = raster_size(img.width(), img.height(), p);
    ensure!(u64::from(w) * u64::from(h) <= 200_000_000, "Image trop grande à cette résolution ({w} × {h} points) : baisser la résolution ou la taille");
    let mut out = fit(img, w, h, imageops::FilterType::Lanczos3);
    let mut v: Vec<f32> = out
        .pixels()
        .map(|px| {
            let mut l = f32::from(px.0[0]) / 255.0;
            if p.invert {
                l = 1.0 - l;
            }
            l.powf(p.gamma)
        })
        .collect();
    match p.shading {
        Shading::Gray => {}
        Shading::Threshold => {
            for l in &mut v {
                *l = if *l < p.threshold { 0.0 } else { 1.0 };
            }
        }
        Shading::Dither => dither(&mut v, w as usize, h as usize),
    }
    for (px, l) in out.pixels_mut().zip(v) {
        px.0[0] = (l.clamp(0.0, 1.0) * 255.0).round() as u8;
    }
    Ok(out)
}

/// Floyd-Steinberg en serpentin (évite les traînées en biais).
fn dither(v: &mut [f32], w: usize, h: usize) {
    for y in 0..h {
        let ltr = y % 2 == 0;
        for i in 0..w {
            let x = if ltr { i } else { w - 1 - i };
            let k = y * w + x;
            let old = v[k];
            let new = if old < 0.5 { 0.0 } else { 1.0 };
            v[k] = new;
            let err = old - new;
            let dx: isize = if ltr { 1 } else { -1 };
            let mut spread = |xx: isize, yy: usize, f: f32| {
                if xx >= 0 && (xx as usize) < w && yy < h {
                    v[yy * w + xx as usize] += err * f;
                }
            };
            spread(x as isize + dx, y, 7.0 / 16.0);
            spread(x as isize - dx, y + 1, 3.0 / 16.0);
            spread(x as isize, y + 1, 5.0 / 16.0);
            spread(x as isize + dx, y + 1, 1.0 / 16.0);
        }
    }
}

fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = !0u32;
    for &b in bytes {
        crc ^= u32::from(b);
        for _ in 0..8 {
            crc = if crc & 1 != 0 { (crc >> 1) ^ 0xEDB8_8320 } else { crc >> 1 };
        }
    }
    !crc
}

/// PNG en niveaux de gris avec sa résolution (bloc pHYs) : LightBurn et LaserGRBL le posent
/// directement à la bonne taille.
pub fn png_bytes(img: &GrayImage, dpi: f32) -> Result<Vec<u8>> {
    let mut png = Vec::new();
    image::codecs::png::PngEncoder::new(&mut png).write_image(img.as_raw(), img.width(), img.height(), image::ExtendedColorType::L8)?;
    use image::ImageEncoder as _;
    // Signature (8) + bloc IHDR (4 + 4 + 13 + 4) : le pHYs vient juste après.
    ensure!(png.len() > 33 && &png[12..16] == b"IHDR", "PNG inattendu");
    let per_meter = (f64::from(dpi) / 0.0254).round() as u32;
    let mut chunk = Vec::with_capacity(21);
    chunk.extend_from_slice(&9u32.to_be_bytes());
    chunk.extend_from_slice(b"pHYs");
    chunk.extend_from_slice(&per_meter.to_be_bytes());
    chunk.extend_from_slice(&per_meter.to_be_bytes());
    chunk.push(1); // unité : le mètre
    let crc = crc32(&chunk[4..]);
    chunk.extend_from_slice(&crc.to_be_bytes());
    png.splice(33..33, chunk);
    Ok(png)
}

// ---------------------------------------------------------------------------------------------
// Image en tracés

/// Cadre d'une image tracée, en mm.
pub fn trace_frame(img: &DynamicImage, p: &ImageParams) -> DVec2 {
    let w = f64::from(p.width_mm);
    DVec2::new(w, if p.height_mm > 0.0 { f64::from(p.height_mm) } else { w * f64::from(img.height()) / f64::from(img.width().max(1)) })
}

/// Points du tracé par mm : 0,1 mm, la finesse d'un faisceau de diode.
const TRACE_PER_MM: f64 = 10.0;

/// Contours des zones sombres de l'image (claires avec `invert`), en mm, y vers le haut.
/// Chaque contour est fermé ; les trous tournent en sens inverse de leur contour extérieur.
pub fn trace(img: &DynamicImage, p: &ImageParams) -> Result<Vec<Vec<DVec2>>> {
    p.check()?;
    let h_mm = trace_frame(img, p).y;
    let per_mm = TRACE_PER_MM.min(4000.0 / f64::from(p.width_mm).max(h_mm));
    let w = ((f64::from(p.width_mm) * per_mm).round() as u32).max(2);
    let h = ((h_mm * per_mm).round() as u32).max(2);
    // Sans rebond (contrairement à Lanczos) : pas de liseré parasite au bord de deux teintes.
    let gray = fit(img, w, h, imageops::FilterType::Triangle);
    let cut = p.threshold * 255.0;
    let mask: Vec<bool> = gray
        .pixels()
        .map(|px| {
            let dark = (f32::from(px.0[0]) / 255.0).powf(p.gamma) * 255.0 < cut;
            dark != p.invert
        })
        .collect();
    let loops = contours(&mask, w as i32, h as i32);
    let scale = f64::from(p.width_mm) / f64::from(w);
    let out: Vec<Vec<DVec2>> = loops
        .into_iter()
        .map(|l| {
            let mut poly: Vec<DVec2> = l.into_iter().map(|q| DVec2::new(q.x * scale, (f64::from(h) - q.y) * scale)).collect();
            poly.push(poly[0]);
            poly
        })
        .collect();
    ensure!(!out.is_empty(), "Rien à tracer : l'image est vide à ce seuil");
    Ok(out)
}

/// Bords des pixels pleins, enchaînés en boucles (y vers le bas, en pixels), adoucis puis
/// allégés. Les poussières de moins de 3 pixels sont oubliées.
fn contours(mask: &[bool], w: i32, h: i32) -> Vec<Vec<DVec2>> {
    let inside = |x: i32, y: i32| x >= 0 && y >= 0 && x < w && y < h && mask[(y * w + x) as usize];
    // Arêtes orientées, plein toujours du même côté.
    let mut edges: Vec<([i32; 2], [i32; 2])> = Vec::new();
    for y in 0..h {
        for x in 0..w {
            if !inside(x, y) {
                continue;
            }
            if !inside(x, y - 1) {
                edges.push(([x + 1, y], [x, y]));
            }
            if !inside(x - 1, y) {
                edges.push(([x, y], [x, y + 1]));
            }
            if !inside(x, y + 1) {
                edges.push(([x, y + 1], [x + 1, y + 1]));
            }
            if !inside(x + 1, y) {
                edges.push(([x + 1, y + 1], [x + 1, y]));
            }
        }
    }
    let mut from: HashMap<[i32; 2], Vec<usize>> = HashMap::with_capacity(edges.len());
    for (i, e) in edges.iter().enumerate() {
        from.entry(e.0).or_default().push(i);
    }
    let mut used = vec![false; edges.len()];
    let mut loops = Vec::new();
    for first in 0..edges.len() {
        if used[first] {
            continue;
        }
        let mut corners = Vec::new();
        let mut e = first;
        loop {
            used[e] = true;
            corners.push(edges[e].0);
            let (a, b) = edges[e];
            let d = [b[0] - a[0], b[1] - a[1]];
            let next = &from[&b];
            // Deux pixels en diagonale : toujours tourner du même côté, ce qui les sépare.
            let n = if next.len() == 1 {
                next[0]
            } else {
                *next
                    .iter()
                    .find(|&&k| {
                        let (c, f) = edges[k];
                        d[0] * (f[1] - c[1]) - d[1] * (f[0] - c[0]) < 0
                    })
                    .unwrap_or(&next[0])
            };
            if n == first || used[n] {
                break;
            }
            e = n;
        }
        let area = corners.iter().zip(corners.iter().cycle().skip(1)).map(|(p, q)| f64::from(p[0] * q[1] - q[0] * p[1])).sum::<f64>() / 2.0;
        if area.abs() < 3.0 {
            continue;
        }
        // Milieux des arêtes : les escaliers deviennent des pentes, puis on allège.
        let n = corners.len();
        let mids: Vec<DVec2> = (0..n)
            .map(|i| {
                let (p, q) = (corners[i], corners[(i + 1) % n]);
                DVec2::new(f64::from(p[0] + q[0]) / 2.0, f64::from(p[1] + q[1]) / 2.0)
            })
            .collect();
        let simple = simplify_closed(&mids, 0.6);
        if simple.len() >= 3 {
            loops.push(simple);
        }
    }
    loops
}

/// Douglas-Peucker sur une boucle : coupée en deux au point le plus loin du premier.
fn simplify_closed(pts: &[DVec2], tol: f64) -> Vec<DVec2> {
    if pts.len() < 4 {
        return pts.to_vec();
    }
    let far = (1..pts.len()).max_by(|&a, &b| pts[a].distance_squared(pts[0]).total_cmp(&pts[b].distance_squared(pts[0]))).unwrap();
    let mut keep = vec![false; pts.len()];
    keep[0] = true;
    keep[far] = true;
    dp(pts, 0, far, tol, &mut keep);
    let mut tail: Vec<DVec2> = pts[far..].to_vec();
    tail.push(pts[0]);
    let mut keep_tail = vec![false; tail.len()];
    dp(&tail, 0, tail.len() - 1, tol, &mut keep_tail);
    for (i, k) in keep_tail.into_iter().enumerate().take(tail.len() - 1) {
        if k {
            keep[far + i] = true;
        }
    }
    pts.iter().zip(keep).filter(|(_, k)| *k).map(|(p, _)| *p).collect()
}

fn dp(pts: &[DVec2], a: usize, b: usize, tol: f64, keep: &mut [bool]) {
    if b <= a + 1 {
        return;
    }
    let (p, q) = (pts[a], pts[b]);
    let d = q - p;
    let len = d.length();
    let (mut worst, mut at) = (0.0, a);
    for (i, r) in pts.iter().enumerate().take(b).skip(a + 1) {
        let dist = if len < 1e-12 { r.distance(p) } else { (d.perp_dot(*r - p)).abs() / len };
        if dist > worst {
            worst = dist;
            at = i;
        }
    }
    if worst > tol {
        keep[at] = true;
        dp(pts, a, at, tol, keep);
        dp(pts, at, b, tol, keep);
    }
}

// ---------------------------------------------------------------------------------------------
// Texte

/// Police par nom (celles du système) ou par chemin de fichier ; sans nom, une police grasse du
/// système, sinon celle d'Orbite.
pub fn font(wanted: Option<&str>) -> Result<(String, Vec<u8>)> {
    if let Some(w) = wanted {
        let path = Path::new(w);
        if path.is_file() {
            return Ok((path.file_stem().map_or_else(|| w.to_string(), |s| s.to_string_lossy().into_owned()), std::fs::read(path)?));
        }
    }
    let fonts = text3d::system_fonts();
    match wanted {
        Some(wanted) => {
            let w = wanted.to_lowercase();
            let (name, path) = fonts
                .iter()
                .find(|(n, _)| n.to_lowercase() == w)
                .or_else(|| fonts.iter().find(|(n, _)| n.to_lowercase().contains(&w)))
                .with_context(|| format!("Police introuvable : {wanted}"))?;
            Ok((name.clone(), std::fs::read(path)?))
        }
        None => match text3d::preferred(&fonts) {
            Some(i) => Ok((fonts[i].0.clone(), std::fs::read(&fonts[i].1)?)),
            None => Ok(("Ubuntu Light (intégrée)".into(), text3d::BUILTIN.to_vec())),
        },
    }
}

/// Contours du texte en mm (hauteur des majuscules `cap_mm`), lignes centrées.
pub fn text(font: &[u8], text: &str, cap_mm: f64) -> Result<Vec<Vec<DVec2>>> {
    ensure!(!text.trim().is_empty(), "Aucun texte à graver");
    ensure!(cap_mm > 0.0, "La taille du texte doit être positive");
    text3d::outline(font, text, cap_mm, 1.0)
}

// ---------------------------------------------------------------------------------------------
// Écriture des tracés

/// Contours ouverts (sans le point de fermeture répété), décalés pour que le dessin commence en
/// (0, 0), et sa taille. Avec `frame`, le dessin garde ce cadre (de 0 à `frame`) : une image
/// tracée garde la place de chaque forme dans l'image.
fn normalized(polys: &[Vec<DVec2>], frame: Option<DVec2>) -> (Vec<Vec<DVec2>>, DVec2) {
    let (lo, hi) = match frame {
        Some(f) => (DVec2::ZERO, f),
        None => text3d::bounds(polys),
    };
    let out = polys
        .iter()
        .map(|p| {
            let mut p: Vec<DVec2> = p.iter().map(|q| *q - lo).collect();
            if p.len() > 1 && p.first() == p.last() {
                p.pop();
            }
            p
        })
        .filter(|p| p.len() >= 2)
        .collect();
    (out, hi - lo)
}

/// Taille du dessin en mm.
pub fn size(polys: &[Vec<DVec2>]) -> DVec2 {
    let (lo, hi) = text3d::bounds(polys);
    hi - lo
}

pub fn svg(polys: &[Vec<DVec2>], stroke: Stroke, frame: Option<DVec2>) -> String {
    let (polys, size) = normalized(polys, frame);
    let mut d = String::new();
    for p in &polys {
        for (i, q) in p.iter().enumerate() {
            let _ = write!(d, "{}{:.3} {:.3} ", if i == 0 { "M" } else { "L" }, q.x, size.y - q.y);
        }
        d.push_str("Z ");
    }
    let style = match stroke {
        Stroke::Fill => r##"fill="#000000" fill-rule="nonzero" stroke="none""##,
        Stroke::Line => r##"fill="none" stroke="#FF0000" stroke-width="0.1""##,
    };
    format!(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<!-- Orbite : 1 unité = 1 mm -->\n<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{w:.3}mm\" height=\"{h:.3}mm\" viewBox=\"0 0 {w:.3} {h:.3}\">\n<path {style} d=\"{d}\"/>\n</svg>\n",
        w = size.x,
        h = size.y,
        d = d.trim_end(),
    )
}

/// DXF R12 en mm : une polyligne fermée par contour, sur le calque « GRAVURE ».
pub fn dxf(polys: &[Vec<DVec2>], frame: Option<DVec2>) -> String {
    let (polys, size) = normalized(polys, frame);
    let mut s = String::new();
    let mut pair = |code: i32, value: &str| {
        let _ = writeln!(s, "{code:>3}\n{value}");
    };
    pair(0, "SECTION");
    pair(2, "HEADER");
    pair(9, "$ACADVER");
    pair(1, "AC1009");
    // Unités en mm (lu par les logiciels récents, ignoré sans dommage par les autres).
    pair(9, "$INSUNITS");
    pair(70, "4");
    pair(9, "$EXTMIN");
    pair(10, "0.0");
    pair(20, "0.0");
    pair(9, "$EXTMAX");
    pair(10, &format!("{:.4}", size.x));
    pair(20, &format!("{:.4}", size.y));
    pair(0, "ENDSEC");
    pair(0, "SECTION");
    pair(2, "ENTITIES");
    for p in &polys {
        pair(0, "POLYLINE");
        pair(8, "GRAVURE");
        pair(66, "1");
        pair(70, "1");
        pair(10, "0.0");
        pair(20, "0.0");
        pair(30, "0.0");
        for q in p {
            pair(0, "VERTEX");
            pair(8, "GRAVURE");
            pair(10, &format!("{:.4}", q.x));
            pair(20, &format!("{:.4}", q.y));
            pair(30, "0.0");
        }
        pair(0, "SEQEND");
        pair(8, "GRAVURE");
    }
    pair(0, "ENDSEC");
    pair(0, "EOF");
    s
}

/// Écrit des tracés en SVG ou DXF selon l'extension ; renvoie la taille en mm.
pub fn save_vector(polys: &[Vec<DVec2>], stroke: Stroke, frame: Option<DVec2>, path: &Path) -> Result<DVec2> {
    let data = match Output::for_path(path) {
        Some(Output::Svg) => svg(polys, stroke, frame),
        Some(Output::Dxf) => dxf(polys, frame),
        Some(Output::Png) => bail!("Le texte s'enregistre en SVG ou DXF : le logiciel du laser le remplit lui-même"),
        None => bail!("Extension inconnue : .svg ou .dxf"),
    };
    crate::export::write_file(path, data.as_bytes()).with_context(|| format!("Écriture impossible : {}", path.display()))?;
    Ok(frame.unwrap_or_else(|| size(polys)))
}

/// Ce qu'une image a donné.
pub struct ImageResult {
    pub width_mm: f64,
    pub height_mm: f64,
    /// Points de l'image en PNG ; contours en SVG / DXF.
    pub pixels: Option<(u32, u32)>,
    pub contours: Option<usize>,
}

/// Image vers PNG (niveaux de gris, tramage, noir et blanc) ou SVG / DXF (contours tracés).
pub fn save_image(input: &Path, p: &ImageParams, stroke: Stroke, out: &Path) -> Result<ImageResult> {
    let img = lithophane::load_image(input).with_context(|| format!("Image illisible : {}", input.display()))?;
    match Output::for_path(out) {
        Some(Output::Png) => {
            let g = raster(&img, p)?;
            crate::export::write_file(out, &png_bytes(&g, p.dpi)?).with_context(|| format!("Écriture impossible : {}", out.display()))?;
            let mm = |px: u32| f64::from(px) * 25.4 / f64::from(p.dpi);
            Ok(ImageResult { width_mm: mm(g.width()), height_mm: mm(g.height()), pixels: Some((g.width(), g.height())), contours: None })
        }
        Some(_) => {
            let polys = trace(&img, p)?;
            let s = save_vector(&polys, stroke, Some(trace_frame(&img, p)), out)?;
            Ok(ImageResult { width_mm: s.x, height_mm: s.y, pixels: None, contours: Some(polys.len()) })
        }
        None => bail!("Extension inconnue : .png, .svg ou .dxf"),
    }
}

// ---------------------------------------------------------------------------------------------
// Ligne de commande

pub const USAGE: &str = "  orbite --laser <image> <sortie.png|.svg|.dxf>  image pour graveuse laser (--largeur 100, --hauteur mm, --dpi 254, --rendu gris|tramage|seuil, --seuil 50, --gamma 1, --inverser, --contour) ; en SVG/DXF l'image est tracée en contours\n  orbite --laser-texte <texte> <sortie.svg|.dxf>  texte pour graveuse laser (--taille 10 mm de majuscules, --police nom|fichier, --contour : trait rouge au lieu du remplissage)";

pub fn cli(args: &[std::ffi::OsString]) -> i32 {
    match run_cli(args) {
        Ok(msg) => {
            println!("{msg}");
            0
        }
        Err(e) => {
            eprintln!("Erreur : {e:#}");
            1
        }
    }
}

fn run_cli(args: &[std::ffi::OsString]) -> Result<String> {
    let opt = |name: &str| {
        let i = args.iter().position(|a| a == name)?;
        args.get(i + 1)?.to_str()
    };
    let flag = |name: &str| args.iter().any(|a| a == name);
    let number = |name: &str| -> Result<Option<f32>> {
        opt(name).map(|v| v.replace(',', ".").parse::<f32>().ok().filter(|n| n.is_finite()).with_context(|| format!("{name} attend un nombre"))).transpose()
    };
    let (Some(input), Some(out)) = (args.get(1), args.get(2)) else { bail!("Il manque l'entrée et le fichier à écrire\n{USAGE}") };
    let out = Path::new(out);
    let stroke = if flag("--contour") { Stroke::Line } else { Stroke::Fill };
    if args[0] == "--laser-texte" {
        let (name, data) = font(opt("--police"))?;
        let polys = text(&data, &input.to_string_lossy(), f64::from(number("--taille")?.unwrap_or(10.0)))?;
        let s = save_vector(&polys, stroke, None, out)?;
        return Ok(format!("Texte en {name} : {:.1} × {:.1} mm, {} contours → {}", s.x, s.y, polys.len(), out.display()));
    }
    let d = ImageParams::default();
    let p = ImageParams {
        width_mm: number("--largeur")?.unwrap_or(d.width_mm),
        height_mm: number("--hauteur")?.unwrap_or(0.0),
        dpi: number("--dpi")?.unwrap_or(d.dpi),
        shading: match opt("--rendu") {
            None => d.shading,
            Some(s) => Shading::parse(s).with_context(|| format!("Rendu inconnu : {s} (gris, tramage ou seuil)"))?,
        },
        threshold: number("--seuil")?.map_or(d.threshold, |s| s / 100.0),
        gamma: number("--gamma")?.unwrap_or(d.gamma),
        invert: flag("--inverser"),
    };
    let r = save_image(Path::new(input), &p, stroke, out)?;
    Ok(match (r.pixels, r.contours) {
        (Some((w, h)), _) => format!("{} : {:.1} × {:.1} mm, {w} × {h} points à {} dpi → {}", p.shading.label(), r.width_mm, r.height_mm, p.dpi, out.display()),
        (_, Some(n)) => format!("Tracé : {:.1} × {:.1} mm, {n} contours → {}", r.width_mm, r.height_mm, out.display()),
        _ => String::new(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn disc_with_hole(n: u32) -> DynamicImage {
        let c = n as f32 / 2.0;
        DynamicImage::ImageLuma8(GrayImage::from_fn(n, n, |x, y| {
            let r = ((x as f32 + 0.5 - c).powi(2) + (y as f32 + 0.5 - c).powi(2)).sqrt();
            Luma([if r < c * 0.8 && r > c * 0.4 { 0 } else { 255 }])
        }))
    }

    #[test]
    fn trace_gives_ring_with_hole_at_size() {
        let p = ImageParams { width_mm: 50.0, ..Default::default() };
        let polys = trace(&disc_with_hole(200), &p).unwrap();
        assert_eq!(polys.len(), 2, "un anneau : contour extérieur et trou");
        let s = size(&polys);
        assert!((s.x - 40.0).abs() < 0.5 && (s.y - 40.0).abs() < 0.5, "{s:?}");
        let area = |p: &Vec<DVec2>| p.windows(2).map(|w| w[0].perp_dot(w[1])).sum::<f64>() / 2.0;
        let (a, b) = (area(&polys[0]), area(&polys[1]));
        assert!(a * b < 0.0, "le trou tourne à l'envers");
        let expected = std::f64::consts::PI * (20.0f64.powi(2) - 10.0f64.powi(2));
        assert!(((a + b).abs() - expected).abs() / expected < 0.03, "{} vs {expected}", (a + b).abs());
    }

    #[test]
    fn diagonal_pixels_stay_closed_loops() {
        let mask = [true, false, false, true];
        let loops = contours(&mask, 2, 2);
        // Trop petits pour rester (poussières), mais le chaînage ne doit pas boucler sans fin.
        assert!(loops.is_empty(), "{loops:?}");
        let big: Vec<bool> = (0..64).map(|i| ((i % 8) < 4) == ((i / 8) < 4)).collect();
        let loops = contours(&big, 8, 8);
        assert_eq!(loops.len(), 2, "{loops:?}");
    }

    #[test]
    fn raster_size_and_png_resolution() {
        let img = DynamicImage::ImageLuma8(GrayImage::from_fn(300, 150, |x, _| Luma([(x % 256) as u8])));
        let p = ImageParams { width_mm: 50.8, dpi: 100.0, ..Default::default() };
        let g = raster(&img, &p).unwrap();
        assert_eq!((g.width(), g.height()), (200, 100));
        let png = png_bytes(&g, p.dpi).unwrap();
        assert_eq!(&png[37..41], b"pHYs");
        assert_eq!(u32::from_be_bytes(png[41..45].try_into().unwrap()), 3937);
        let back = image::load_from_memory(&png).unwrap();
        assert_eq!(back.width(), 200);
    }

    #[test]
    fn dither_and_threshold_are_black_and_white() {
        let img = DynamicImage::ImageLuma8(GrayImage::from_fn(64, 64, |x, _| Luma([(x * 4) as u8])));
        for shading in [Shading::Dither, Shading::Threshold] {
            let p = ImageParams { width_mm: 25.4, dpi: 64.0, shading, ..Default::default() };
            let g = raster(&img, &p).unwrap();
            assert!(g.pixels().all(|px| px.0[0] == 0 || px.0[0] == 255));
            let black = g.pixels().filter(|px| px.0[0] == 0).count() as f64 / (64.0 * 64.0);
            assert!((black - 0.5).abs() < 0.08, "{shading:?} {black}");
        }
    }

    #[test]
    fn transparent_is_white_and_invert_swaps() {
        let img = DynamicImage::ImageRgba8(image::RgbaImage::from_pixel(10, 10, image::Rgba([0, 0, 0, 0])));
        let p = ImageParams { width_mm: 2.54, dpi: 100.0, ..Default::default() };
        assert!(raster(&img, &p).unwrap().pixels().all(|px| px.0[0] == 255));
        let p = ImageParams { invert: true, ..p };
        assert!(raster(&img, &p).unwrap().pixels().all(|px| px.0[0] == 0));
    }

    #[test]
    fn text_svg_and_dxf() {
        let polys = text(text3d::BUILTIN, "Bois", 10.0).unwrap();
        let s = size(&polys);
        assert!(s.y > 9.0 && s.y < 14.0 && s.x > 15.0, "{s:?}");
        let filled = svg(&polys, Stroke::Fill, None);
        assert!(filled.contains("mm\" height=") && filled.contains("fill=\"#000000\""));
        let d = dxf(&polys, None);
        assert_eq!(d.matches("POLYLINE").count(), polys.len());
        assert!(d.trim_end().ends_with("EOF"));
        assert!(svg(&polys, Stroke::Line, None).contains("stroke=\"#FF0000\""));
    }
}
