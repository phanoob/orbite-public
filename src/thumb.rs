//! Miniatures pour l'explorateur Windows : rendu logiciel (sans carte graphique)
//! du modèle en vue iso, fond transparent. La DLL `orbite_thumbs` lit le résultat.

use crate::mesh::{Model, UpAxis};
use glam::Vec3;

/// Image BGRA prémultipliée (format attendu par l'explorateur), lignes de haut en bas.
pub fn render(model: &Model, size: u32) -> Vec<u8> {
    const SS: usize = 2; // suréchantillonnage pour lisser les bords
    let n = size.clamp(16, 1024) as usize;
    let w = n * SS;
    let mesh = &model.mesh;
    let to_y = |p: [f32; 3]| match model.up {
        UpAxis::Y => Vec3::from(p),
        UpAxis::Z => Vec3::new(p[0], p[2], -p[1]),
    };

    // Vue iso : de face, à droite et au-dessus
    let dir = Vec3::new(0.62, 0.55, 0.78).normalize();
    let right = Vec3::Y.cross(dir).normalize();
    let up = dir.cross(right);
    let pts: Vec<Vec3> = mesh
        .positions
        .iter()
        .map(|&p| {
            let p = to_y(p);
            Vec3::new(p.dot(right), p.dot(up), p.dot(dir))
        })
        .collect();
    let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
    for &i in &mesh.indices {
        let p = pts[i as usize];
        lo = lo.min(p);
        hi = hi.max(p);
    }
    let span = (hi - lo).truncate().max_element();
    if !span.is_finite() || span <= 0.0 {
        return vec![0; n * n * 4];
    }
    let scale = w as f32 * 0.9 / span;
    let center = (lo + hi) * 0.5;
    let screen: Vec<Vec3> = pts
        .iter()
        .map(|p| {
            Vec3::new(
                (p.x - center.x) * scale + w as f32 * 0.5,
                (center.y - p.y) * scale + w as f32 * 0.5,
                p.z,
            )
        })
        .collect();

    let normals = (mesh.normals.len() == mesh.positions.len()).then_some(&mesh.normals);
    let mut depth = vec![f32::MIN; w * w];
    let mut color = vec![[0f32; 3]; w * w];
    let key = Vec3::new(-0.45, 0.8, 0.55).normalize();
    let fill = Vec3::new(0.7, 0.2, 0.4).normalize();
    let base = Vec3::new(0.48, 0.52, 0.6); // couleur par défaut d'Orbite, en linéaire
    let lin = |c: u8| (c as f32 / 255.0).powf(2.2);

    let mut parts: Vec<(usize, usize, Option<usize>)> =
        mesh.parts.iter().map(|p| (p.first as usize, (p.first + p.count) as usize, p.texture)).collect();
    if parts.is_empty() {
        parts.push((0, mesh.indices.len(), None));
    }
    for (first, end, tex) in parts {
        let tex = tex.and_then(|t| mesh.textures.get(t)).filter(|_| mesh.uvs.is_some());
        for tri in mesh.indices[first..end.min(mesh.indices.len())].as_chunks::<3>().0 {
            let [a, b, c] = [tri[0] as usize, tri[1] as usize, tri[2] as usize];
            let (pa, pb, pc) = (screen[a], screen[b], screen[c]);
            let area = (pb.x - pa.x) * (pc.y - pa.y) - (pb.y - pa.y) * (pc.x - pa.x);
            if area.abs() < 1e-12 {
                continue;
            }
            let face_n = {
                let n = (to_y(mesh.positions[b]) - to_y(mesh.positions[a]))
                    .cross(to_y(mesh.positions[c]) - to_y(mesh.positions[a]));
                n.normalize_or_zero()
            };
            let x0 = pa.x.min(pb.x).min(pc.x).floor().max(0.0) as usize;
            let y0 = pa.y.min(pb.y).min(pc.y).floor().max(0.0) as usize;
            let x1 = (pa.x.max(pb.x).max(pc.x).ceil() as usize).min(w - 1);
            let y1 = (pa.y.max(pb.y).max(pc.y).ceil() as usize).min(w - 1);
            for y in y0..=y1 {
                let py = y as f32 + 0.5;
                for x in x0..=x1 {
                    let px = x as f32 + 0.5;
                    let w0 = ((pb.x - px) * (pc.y - py) - (pb.y - py) * (pc.x - px)) / area;
                    let w1 = ((pc.x - px) * (pa.y - py) - (pc.y - py) * (pa.x - px)) / area;
                    let w2 = 1.0 - w0 - w1;
                    if w0 < 0.0 || w1 < 0.0 || w2 < 0.0 {
                        continue;
                    }
                    let z = w0 * pa.z + w1 * pb.z + w2 * pc.z;
                    let o = y * w + x;
                    if z <= depth[o] {
                        continue;
                    }
                    depth[o] = z;
                    let mut nrm = match normals {
                        Some(ns) if model.smooth => {
                            (to_y(ns[a]) * w0 + to_y(ns[b]) * w1 + to_y(ns[c]) * w2).normalize_or(face_n)
                        }
                        _ => face_n,
                    };
                    if nrm.dot(dir) < 0.0 {
                        nrm = -nrm; // faces vues de dos
                    }
                    let albedo = if let (Some(t), Some(uv)) = (tex, &mesh.uvs) {
                        let (ua, ub, uc) = (uv[a], uv[b], uv[c]);
                        let s = t.sample([
                            w0 * ua[0] + w1 * ub[0] + w2 * uc[0],
                            w0 * ua[1] + w1 * ub[1] + w2 * uc[1],
                        ]);
                        Vec3::new(lin(s[0]), lin(s[1]), lin(s[2]))
                    } else if let Some(cols) = &mesh.colors {
                        let k = |i: usize| Vec3::new(lin(cols[i][0]), lin(cols[i][1]), lin(cols[i][2]));
                        k(a) * w0 + k(b) * w1 + k(c) * w2
                    } else {
                        base
                    };
                    let half = (key + dir).normalize();
                    let diffuse = nrm.dot(key).max(0.0) * 0.95
                        + nrm.dot(fill).max(0.0) * 0.3
                        + (0.5 + 0.5 * nrm.y) * 0.28;
                    let spec = nrm.dot(half).max(0.0).powf(40.0) * 0.25;
                    let c = albedo * diffuse + Vec3::splat(spec);
                    color[o] = c.into();
                }
            }
        }
    }

    // Réduction 2×2, encodage sRGB, alpha prémultiplié
    let srgb = |v: f32| (v.clamp(0.0, 1.0).powf(1.0 / 2.2) * 255.0 + 0.5) as u8;
    let mut out = vec![0u8; n * n * 4];
    for y in 0..n {
        for x in 0..n {
            let (mut sum, mut cover) = (Vec3::ZERO, 0.0);
            for sy in 0..SS {
                for sx in 0..SS {
                    let o = (y * SS + sy) * w + x * SS + sx;
                    if depth[o] > f32::MIN {
                        sum += Vec3::from(color[o]);
                        cover += 1.0;
                    }
                }
            }
            if cover == 0.0 {
                continue;
            }
            let alpha = cover / (SS * SS) as f32;
            let c = sum / cover;
            let o = (y * n + x) * 4;
            // Les couleurs sont prémultipliées après l'encodage sRGB, comme l'attend GDI
            out[o] = (srgb(c.z) as f32 * alpha) as u8;
            out[o + 1] = (srgb(c.y) as f32 * alpha) as u8;
            out[o + 2] = (srgb(c.x) as f32 * alpha) as u8;
            out[o + 3] = (alpha * 255.0 + 0.5) as u8;
        }
    }
    out
}

/// Écrit la miniature : largeur et hauteur (u32 petit-boutiste) puis les pixels BGRA.
pub fn write(model: &Model, size: u32, out: &std::path::Path) -> std::io::Result<()> {
    let n = size.clamp(16, 1024);
    let mut bytes = Vec::with_capacity(8 + (n * n * 4) as usize);
    bytes.extend_from_slice(&n.to_le_bytes());
    bytes.extend_from_slice(&n.to_le_bytes());
    bytes.extend_from_slice(&render(model, size));
    std::fs::write(out, bytes)
}
