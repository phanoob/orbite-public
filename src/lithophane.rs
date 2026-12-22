//! Lithophanie : une plaque dont l'épaisseur suit la luminosité d'une image (clair = fin),
//! à regarder éclairée par l'arrière.

use crate::mesh::{Mesh, Model, Standing, UpAxis};
use anyhow::{Result, bail};
use image::{DynamicImage, ImageBuffer, ImageDecoder, ImageReader, Luma, imageops};
use std::path::Path;

pub const EXTENSIONS: &[&str] = &["png", "jpg", "jpeg", "webp"];

/// Au-delà, le fichier devient trop lourd pour un trancheur : le détail est réduit.
const MAX_POINTS: f32 = 4e6;

#[derive(Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct Params {
    /// Largeur de l'image, sans le cadre.
    pub image_w_mm: f32,
    /// Hauteur de l'image, sans le cadre ; 0 : celle que donnent les proportions de l'image.
    pub image_h_mm: f32,
    /// Largeur du cadre autour de l'image.
    pub frame_mm: f32,
    /// Épaisseur du cadre.
    pub frame_depth_mm: f32,
    /// Épaisseur des zones claires.
    pub min_mm: f32,
    /// Épaisseur des zones sombres.
    pub max_mm: f32,
    /// Distance entre deux points du relief.
    pub step_mm: f32,
}

impl Default for Params {
    fn default() -> Self {
        Self {
            image_w_mm: 68.0,
            image_h_mm: 87.0,
            frame_mm: 2.0,
            frame_depth_mm: 2.0,
            min_mm: 2.5,
            max_mm: 7.0,
            step_mm: 0.05,
        }
    }
}

pub fn is_image(path: &Path) -> bool {
    path.extension()
        .and_then(|e| e.to_str())
        .is_some_and(|e| EXTENSIONS.contains(&e.to_ascii_lowercase().as_str()))
}

pub(crate) fn load_image(path: &Path) -> Result<DynamicImage> {
    let mut decoder = ImageReader::open(path)?.with_guessed_format()?.into_decoder()?;
    // Les photos de téléphone sont souvent enregistrées couchées
    let orientation = decoder.orientation()?;
    let mut img = DynamicImage::from_decoder(decoder)?;
    img.apply_orientation(orientation);
    Ok(img)
}

/// Dos à z = 0, relief vers +Z, image à l'endroit vue de +Z. Une image d'autres proportions est
/// recadrée au centre, jamais déformée.
pub fn build(img: &DynamicImage, p: &Params) -> Result<Mesh> {
    if !(p.image_w_mm > 0.0 && p.image_h_mm >= 0.0 && p.min_mm > 0.0 && p.max_mm >= p.min_mm && p.step_mm > 0.0) {
        bail!("Réglages de lithophanie impossibles");
    }
    if p.frame_mm < 0.0 || (p.frame_mm > 0.0 && p.frame_depth_mm <= 0.0) {
        bail!("Réglages du cadre impossibles");
    }
    let (iw, ih) = (img.width(), img.height());
    let (w, h) = (p.image_w_mm, if p.image_h_mm > 0.0 { p.image_h_mm } else { p.image_w_mm * ih as f32 / iw as f32 });
    let (cw, ch) = if iw as f32 * h > ih as f32 * w {
        (((ih as f32 * w / h).round() as u32).clamp(1, iw), ih)
    } else {
        (iw, ((iw as f32 * h / w).round() as u32).clamp(1, ih))
    };
    let (ox, oy) = ((iw - cw) / 2, (ih - ch) / 2);
    if cw < 2 || ch < 2 {
        bail!("Image trop petite");
    }
    // Pas plus de points que l'image n'a de pixels
    let step = p
        .step_mm
        .max((w * h / MAX_POINTS).sqrt())
        .max(w / (cw - 1) as f32)
        .max(h / (ch - 1) as f32);
    let (nx, ny) = (((w / step).round() as u32).max(1), ((h / step).round() as u32).max(1));

    // Luminosité telle qu'on la voit : l'épaisseur atténue la lumière de façon exponentielle,
    // une échelle sRGB donne donc des dégradés réguliers. Le transparent compte comme du blanc.
    let rgba = img.to_rgba16();
    let unit = |v: u16| v as f32 / 65535.0;
    let gray = ImageBuffer::<Luma<u16>, Vec<u16>>::from_fn(cw, ch, |x, y| {
        let [r, g, b, a] = rgba.get_pixel(x + ox, y + oy).0;
        let luma = 0.2126 * unit(r) + 0.7152 * unit(g) + 0.0722 * unit(b);
        let a = unit(a);
        Luma([((luma * a + 1.0 - a) * 65535.0) as u16])
    });
    drop(rgba);
    let gray = imageops::resize(&gray, nx + 1, ny + 1, imageops::FilterType::Lanczos3);

    // Une seule rangée de carrés pour le cadre, plat : les dimensions tombent juste
    let framed = p.frame_mm > 0.0;
    let border = framed as u32;
    let axis = |n: u32, size: f32| -> Vec<f32> {
        let half = size * 0.5;
        let mut a: Vec<f32> = (0..=n).map(|i| i as f32 * size / n as f32 - half).collect();
        if framed {
            a.insert(0, -half - p.frame_mm);
            a.push(half + p.frame_mm);
        }
        a
    };
    let (xs, ys) = (axis(nx, w), axis(ny, h));
    let (cols, rows) = (xs.len() as u32 - 1, ys.len() as u32 - 1);

    let at = |col: u32, row: u32| row * (cols + 1) + col;
    let mut positions = Vec::with_capacity(((cols + 1) * (rows + 1)) as usize + 2 * (cols + rows) as usize + 1);
    // Sur le cadre, bord intérieur compris
    let on_frame = |col: u32, row: u32| framed && (col <= border || col >= cols - border || row <= border || row >= rows - border);
    for row in 0..=rows {
        for col in 0..=cols {
            let z = if on_frame(col, row) {
                p.frame_depth_mm
            } else {
                // Le haut de l'image va vers les y croissants
                let v = gray.get_pixel(col - border, ny - (row - border)).0[0];
                p.max_mm - (p.max_mm - p.min_mm) * unit(v)
            };
            positions.push([xs[col as usize], ys[row as usize], z]);
        }
    }

    // Relief : chaque carré est coupé le long de la diagonale la moins pentue
    let mut indices = Vec::with_capacity((cols * rows * 6 + 12 * (cols + rows)) as usize);
    for row in 0..rows {
        for col in 0..cols {
            let (a, b, c, d) = (at(col, row), at(col + 1, row), at(col + 1, row + 1), at(col, row + 1));
            let z = |i: u32| positions[i as usize][2];
            if (z(a) - z(c)).abs() <= (z(b) - z(d)).abs() {
                indices.extend([a, b, c, a, c, d]);
            } else {
                indices.extend([a, b, d, b, c, d]);
            }
        }
    }

    // Tour de la plaque, dans le sens direct vu de +Z
    let bottom = (0..cols).map(|c| at(c, 0));
    let right = (0..rows).map(|r| at(cols, r));
    let top = (1..=cols).rev().map(|c| at(c, rows));
    let left = (1..=rows).rev().map(|r| at(0, r));
    let rim: Vec<u32> = bottom.chain(right).chain(top).chain(left).collect();

    // Parois, et dos plat en éventail : il ne porte aucun détail
    let first_back = positions.len() as u32;
    for &f in &rim {
        let [x, y, _] = positions[f as usize];
        positions.push([x, y, 0.0]);
    }
    let center = positions.len() as u32;
    positions.push([0.0, 0.0, 0.0]);
    let n = rim.len();
    for i in 0..n {
        let j = (i + 1) % n;
        let (fi, fj) = (rim[i], rim[j]);
        let (bi, bj) = (first_back + i as u32, first_back + j as u32);
        indices.extend([bi, bj, fj, bi, fj, fi, center, bj, bi]);
    }

    let mut mesh = Mesh { positions, indices, ..Default::default() };
    mesh.recompute_normals();
    // Le cadre reste plat et les arêtes du tour nettes : la lumière ne doit pas être déviée par
    // un dos arrondi
    for row in 0..=rows {
        for col in 0..=cols {
            if on_frame(col, row) {
                mesh.normals[at(col, row) as usize] = [0.0, 0.0, 1.0];
            }
        }
    }
    for &f in &rim {
        mesh.normals[f as usize] = [0.0, 0.0, 1.0];
    }
    for v in first_back..=center {
        mesh.normals[v as usize] = [0.0, 0.0, -1.0];
    }
    Ok(mesh)
}

/// Tranches d'épaisseur pour compter les hauteurs du relief.
const BINS: usize = 64;

/// Reconnaît une lithophanie rouverte : plaque rectangulaire mince, dos plat, et de l'autre côté
/// un relief fin réparti sur beaucoup de hauteurs (une plaque gravée n'en a que quelques-unes).
/// Seuils mesurés sur un millier de vrais STL, dont environ 70 lithophanies.
pub fn recognize(mesh: &Mesh) -> Option<Standing> {
    let stats = mesh.stats();
    let size = (stats.max - stats.min).to_array();
    let axis = (0..3).min_by(|&a, &b| size[a].total_cmp(&size[b]))?;
    let thickness = size[axis];
    let (w, h) = (size[(axis + 1) % 3], size[(axis + 2) % 3]);
    if !(thickness > 0.0) || w.min(h) < 5.0 * thickness {
        return None;
    }
    let low = stats.min.to_array()[axis];
    let sides = [true, false].map(|positive| Side::measure(mesh, axis, positive, low, thickness));
    let rectangle = w as f64 * h as f64;
    let (positive, side) = if sides[0].back >= sides[1].back { (true, &sides[0]) } else { (false, &sides[1]) };
    let full_back = (0.95..=1.05).contains(&(side.back / rectangle));
    // Quelques surplombs sont permis (retouches, lettres), pas une pièce ouvragée des deux côtés
    let simple_back = side.back >= 0.5 * side.down;
    let total: f64 = side.heights.iter().sum();
    let levels = side.heights.iter().filter(|&&a| a > 0.001 * total).count();
    let fine = (levels >= 24 && side.front >= 20_000) || (levels >= 16 && side.front >= 500_000);
    (full_back && simple_back && fine).then_some(Standing { axis, positive, from_file: true })
}

/// Une plaque vue avec le relief d'un côté donné.
struct Side {
    /// Aire plate du dos.
    back: f64,
    /// Aire projetée de tout ce qui regarde vers le dos.
    down: f64,
    /// Nombre de triangles du relief.
    front: usize,
    /// Aire projetée du relief, par tranche d'épaisseur.
    heights: [f64; BINS],
}

impl Side {
    fn measure(mesh: &Mesh, axis: usize, positive: bool, low: f32, thickness: f32) -> Side {
        let mut side = Side { back: 0.0, down: 0.0, front: 0, heights: [0.0; BINS] };
        let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
        for t in mesh.indices.as_chunks::<3>().0 {
            let [a, b, c] = t.map(|i| mesh.positions[i as usize]);
            let d = |p: [f32; 3], k: usize| (p[k] - a[k]) as f64;
            let turned = (d(b, u) * d(c, v) - d(b, v) * d(c, u)) * 0.5;
            let area = if positive { turned } else { -turned };
            let z = [a, b, c].map(|p| {
                let z = p[axis] - low;
                if positive { z } else { thickness - z }
            });
            let on_back = z.iter().all(|&z| z < 0.02 * thickness);
            if area < 0.0 {
                side.down -= area;
                if on_back {
                    side.back -= area;
                }
            } else if area > 0.0 && !on_back {
                let mean = (z[0] + z[1] + z[2]) / (3.0 * thickness);
                side.heights[((mean * BINS as f32) as usize).min(BINS - 1)] += area;
                side.front += 1;
            }
        }
        side
    }
}

pub fn model(path: &Path, p: &Params) -> Result<Model> {
    let t0 = std::time::Instant::now();
    let mesh = build(&load_image(path)?, p)?;
    let stem = path.file_stem().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
    Ok(Model {
        name: format!("{stem} (lithophanie)"),
        path: path.to_path_buf(),
        format: "Lithophanie",
        stats: mesh.stats(),
        mesh,
        up: UpAxis::Z,
        smooth: true,
        unit_mm: 1.0,
        load_ms: t0.elapsed().as_secs_f64() * 1000.0,
        standing: Some(Standing { axis: 2, positive: true, from_file: false }),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::View;

    fn params() -> Params {
        Params { image_w_mm: 60.0, image_h_mm: 40.0, step_mm: 0.2, ..Default::default() }
    }

    /// Photo factice : beaucoup de gris différents.
    fn photo() -> DynamicImage {
        DynamicImage::ImageLuma8(ImageBuffer::from_fn(400, 300, |x, y| {
            let v = (x as f32 * 0.05).sin() * (y as f32 * 0.04).cos() * 100.0 + 127.0;
            Luma([v as u8])
        }))
    }

    fn reopened(mut mesh: Mesh, place: impl Fn([f32; 3]) -> [f32; 3]) -> Model {
        for p in &mut mesh.positions {
            *p = place(*p);
        }
        Model {
            name: "plaque.stl".into(),
            path: "plaque.stl".into(),
            format: "STL",
            stats: mesh.stats(),
            standing: recognize(&mesh),
            mesh,
            up: UpAxis::Z,
            smooth: false,
            unit_mm: 1.0,
            load_ms: 0.0,
        }
    }

    #[test]
    fn a_reopened_lithophane_is_shown_from_its_relief_side_however_it_lies() {
        let mesh = build(&photo(), &params()).unwrap();
        // Rotations seulement : le relief ne doit pas être vu en miroir
        let cases: [(fn([f32; 3]) -> [f32; 3], UpAxis, View); 5] = [
            (|p| p, UpAxis::Y, View::Front),
            (|[x, y, z]| [-x, y, -z], UpAxis::Y, View::Back),
            (|[x, y, z]| [x, -z, y], UpAxis::Z, View::Front),
            (|[x, y, z]| [-x, z, y], UpAxis::Z, View::Back),
            (|[x, y, z]| [z, x, y], UpAxis::Z, View::Right),
        ];
        for (i, (place, up, view)) in cases.into_iter().enumerate() {
            let model = reopened(mesh.clone(), place);
            assert!(model.standing.is_some(), "pose {i} non reconnue");
            assert!(model.shown_up(None) == up, "pose {i}");
            assert_eq!(model.relief_view(None), Some(view), "pose {i}");
            // L'impression et l'export gardent la pose du fichier
            assert!(model.print_up(None) == UpAxis::Z, "pose {i}");
        }
    }

    #[test]
    fn a_small_unframed_lithophane_survives_the_stl_round_trip() {
        let mesh = build(&photo(), &Params { frame_mm: 0.0, ..params() }).unwrap();
        let path = std::env::temp_dir().join(format!("orbite-litho-{}.stl", std::process::id()));
        crate::export::save(&mesh, UpAxis::Z, 1.0, crate::export::Format::for_path(&path, false).unwrap(), &path).unwrap();
        let read = crate::import::load(&path);
        std::fs::remove_file(&path).ok();
        assert!(recognize(&read.unwrap().mesh).is_some());
    }

    #[test]
    fn engraved_flat_round_and_thick_plates_are_not_lithophanes() {
        // Deux hauteurs seulement, comme un texte gravé aux bords nets
        let mut text = build(&photo(), &params()).unwrap();
        for p in &mut text.positions {
            if p[2] > 2.1 {
                p[2] = if p[2] > 4.75 { 7.0 } else { 2.5 };
            }
        }
        assert!(recognize(&text).is_none());
        // Plate
        let blank = DynamicImage::ImageLuma8(ImageBuffer::from_pixel(400, 300, Luma([90])));
        assert!(recognize(&build(&blank, &params()).unwrap()).is_none());
        // Bloc épais
        let thick = Params { image_w_mm: 30.0, image_h_mm: 30.0, step_mm: 0.1, max_mm: 12.0, ..params() };
        assert!(recognize(&build(&photo(), &thick).unwrap()).is_none());
        // Socle rond au relief fin
        let mut round = build(&photo(), &params()).unwrap();
        for p in &mut round.positions {
            let (u, v) = (p[0] / 32.0, p[1] / 22.0);
            p[0] = 32.0 * u * (1.0 - v * v / 2.0).sqrt();
            p[1] = 22.0 * v * (1.0 - u * u / 2.0).sqrt();
        }
        assert!(recognize(&round).is_none());
        // Sans faces
        assert!(recognize(&Mesh::default()).is_none());
    }
}
