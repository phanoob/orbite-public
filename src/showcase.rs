//! Cadre d'aperçu : le modèle de sa propre boîte ou de son cadre (avec ses textures), montré autour
//! d'une lithophanie pour voir le résultat final. Il n'est jamais exporté ni retouché.
//!
//! Le fichier du cadre marque la place de la plaque par un rectangle seul (deux triangles qui ne
//! touchent rien), comme l'image posée dans un modèle Blender. La plaque prend cette place : le
//! cadre est mis à son échelle, et le côté du rectangle le plus proche du bord du cadre est l'avant.

use crate::mesh::{Mesh, Model, Part, UpAxis};
use anyhow::{Result, bail, ensure};
use glam::Vec3;
use std::collections::HashMap;
use std::path::Path;

/// Alpha des sommets du décor : les shaders le montrent opaque, avec sa couleur et sa texture, et
/// un chemin qui a traversé la plaque ne le voit plus (la lampe est dans la boîte).
pub const DECOR_ALPHA: u8 = 1;

/// Repère d'un rectangle : centre, axes (u vers la droite, v vers le haut, t vers le spectateur),
/// dimensions selon u et v.
#[derive(Clone, Copy, Debug)]
struct Place {
    center: Vec3,
    u: Vec3,
    v: Vec3,
    t: Vec3,
    size: [f32; 2],
}

pub struct Frame {
    pub name: String,
    /// Le cadre sans le rectangle repère, dans les unités du fichier.
    mesh: Mesh,
    place: Place,
    /// Distance du rectangle à la face avant du cadre, le long de t.
    front: f32,
}

impl Frame {
    /// Dimensions de l'emplacement, dans les unités du fichier.
    pub fn slot(&self) -> [f32; 2] {
        self.place.size
    }
}

fn find(parent: &mut [u32], mut i: u32) -> u32 {
    while parent[i as usize] != i {
        parent[i as usize] = parent[parent[i as usize] as usize];
        i = parent[i as usize];
    }
    i
}

/// Îlots de triangles, sommets confondus soudés : numéro d'îlot de chaque triangle.
fn islands(mesh: &Mesh) -> Vec<u32> {
    let n = mesh.positions.len();
    let mut parent: Vec<u32> = (0..n as u32).collect();
    let mut same: HashMap<[u32; 3], u32> = HashMap::new();
    for (i, p) in mesh.positions.iter().enumerate() {
        let first = *same.entry(p.map(f32::to_bits)).or_insert(i as u32);
        let (a, b) = (find(&mut parent, first), find(&mut parent, i as u32));
        parent[a.max(b) as usize] = a.min(b);
    }
    for t in mesh.indices.chunks_exact(3) {
        for k in 1..3 {
            let (a, b) = (find(&mut parent, t[0]), find(&mut parent, t[k]));
            parent[a.max(b) as usize] = a.min(b);
        }
    }
    mesh.indices.chunks_exact(3).map(|t| find(&mut parent, t[0])).collect()
}

/// Le plus grand rectangle seul du modèle, et les triangles qui restent.
fn split(mesh: &Mesh, up: Vec3) -> Option<(Place, Vec<bool>)> {
    let labels = islands(mesh);
    let mut tris: HashMap<u32, Vec<usize>> = HashMap::new();
    for (t, &l) in labels.iter().enumerate() {
        tris.entry(l).or_default().push(t);
    }
    let corner = |t: usize, k: usize| Vec3::from(mesh.positions[mesh.indices[3 * t + k] as usize]);
    let mut best: Option<(f32, Place, u32)> = None;
    for (&label, ts) in &tris {
        if ts.len() != 2 {
            continue;
        }
        let mut pts: Vec<Vec3> = Vec::new();
        for &t in ts {
            for k in 0..3 {
                let p = corner(t, k);
                if !pts.iter().any(|q| q.distance(p) < 1e-5 * (1.0 + p.length())) {
                    pts.push(p);
                }
            }
        }
        if pts.len() != 4 {
            continue;
        }
        let n = (corner(ts[0], 1) - corner(ts[0], 0)).cross(corner(ts[0], 2) - corner(ts[0], 0)).normalize_or_zero();
        if n == Vec3::ZERO {
            continue;
        }
        // Le haut du cadre dans le plan du rectangle, sinon son plus long côté
        let mut v = (up - n * up.dot(n)).normalize_or_zero();
        if v.length_squared() < 0.5 {
            v = (pts[1] - pts[0]).normalize();
        }
        let u = v.cross(n);
        let center = pts.iter().copied().sum::<Vec3>() / 4.0;
        let span = |a: Vec3| {
            let d: Vec<f32> = pts.iter().map(|p| (*p - center).dot(a)).collect();
            d.iter().copied().fold(f32::MIN, f32::max) - d.iter().copied().fold(f32::MAX, f32::min)
        };
        let size = [span(u), span(v)];
        // Un rectangle : ses quatre coins sont à la même distance du centre, dans son plan
        let r: Vec<f32> = pts.iter().map(|p| p.distance(center)).collect();
        let flat = pts.iter().all(|p| (*p - center).dot(n).abs() < 1e-3 * (size[0] + size[1]));
        if !flat || r.iter().any(|x| (x - r[0]).abs() > 1e-2 * r[0]) {
            continue;
        }
        let area = size[0] * size[1];
        if best.as_ref().is_none_or(|b| area > b.0) {
            best = Some((area, Place { center, u, v, t: n, size }, label));
        }
    }
    let (_, place, label) = best?;
    Some((place, labels.iter().map(|&l| l != label).collect()))
}

/// Le maillage sans les triangles écartés ; les sommets restent, les plages de texture suivent.
fn keep_triangles(mesh: &Mesh, keep: &[bool]) -> Mesh {
    let parts = if mesh.parts.is_empty() {
        vec![Part { first: 0, count: mesh.indices.len() as u32, texture: None }]
    } else {
        mesh.parts.clone()
    };
    let mut out = Mesh { indices: Vec::new(), parts: Vec::new(), faces: None, ..mesh.clone() };
    for p in parts {
        let first = out.indices.len() as u32;
        for t in (p.first / 3)..((p.first + p.count) / 3) {
            if keep[t as usize] {
                out.indices.extend_from_slice(&mesh.indices[3 * t as usize..3 * t as usize + 3]);
            }
        }
        let count = out.indices.len() as u32 - first;
        if count > 0 {
            out.parts.push(Part { first, count, texture: p.texture });
        }
    }
    out
}

/// Lit le cadre et trouve la place de la plaque.
pub fn load(path: &Path) -> Result<Frame> {
    let model = crate::import::load(path)?;
    let up = match model.up {
        UpAxis::Y => Vec3::Y,
        UpAxis::Z => Vec3::Z,
    };
    let Some((mut place, keep)) = split(&model.mesh, up) else {
        bail!("Aucune place pour la plaque : le cadre doit contenir un rectangle seul (deux triangles qui ne touchent rien) là où va l'image");
    };
    let mesh = keep_triangles(&model.mesh, &keep);
    ensure!(!mesh.indices.is_empty(), "Le cadre ne contient que le rectangle de la plaque");
    // L'avant est le côté du rectangle le plus proche du bord du cadre
    let along: Vec<f32> = mesh.positions.iter().map(|p| (Vec3::from(*p) - place.center).dot(place.t)).collect();
    let (lo, hi) = (along.iter().copied().fold(f32::MAX, f32::min), along.iter().copied().fold(f32::MIN, f32::max));
    let front = if hi.abs() <= lo.abs() {
        hi.max(0.0)
    } else {
        place.t = -place.t;
        place.u = place.v.cross(place.t);
        (-lo).max(0.0)
    };
    let name = path.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
    Ok(Frame { name, mesh, place, front })
}

/// Repère de la plaque dans son fichier : axes et étendues (dans les unités du fichier) le long
/// de u (droite de l'image), v (haut) et t (vers le relief, le dos plat au minimum).
fn plate_place(model: &Model) -> Option<(Place, f32)> {
    let s = model.standing?;
    let unit = |k: usize| Vec3::from_array(std::array::from_fn(|i| (i == k) as u8 as f32));
    let t = if s.positive { unit(s.axis) } else { -unit(s.axis) };
    // Le haut de l'image est le haut de l'écran quand on la montre debout
    let mut up = match model.shown_up(None) {
        UpAxis::Y => 1,
        UpAxis::Z => 2,
    };
    if up == s.axis {
        up = (s.axis + 1) % 3;
    }
    let v = unit(up);
    let u = v.cross(t);
    let (mut min, mut max) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
    for p in &model.mesh.positions {
        let p = Vec3::from(*p);
        let q = Vec3::new(p.dot(u), p.dot(v), p.dot(t));
        min = min.min(q);
        max = max.max(q);
    }
    if min.x > max.x {
        return None;
    }
    let size = max - min;
    // Centre du rectangle de la plaque, sur son dos
    let center = u * (min.x + 0.5 * size.x) + v * (min.y + 0.5 * size.y) + t * min.z;
    Some((Place { center, u, v, t, size: [size.x, size.y] }, size.z))
}

/// Écart relatif entre les proportions de la plaque et celles de l'emplacement du cadre.
pub fn mismatch(model: &Model, frame: &Frame) -> Option<f32> {
    let (plate, _) = plate_place(model)?;
    let r = |s: [f32; 2]| s[0] / s[1];
    Some((r(plate.size) / r(frame.place.size) - 1.0).abs())
}

/// La lithophanie posée dans le cadre : ses sommets d'abord, inchangés, puis le cadre à son échelle,
/// marqué comme décor. `None` si le modèle n'est pas une lithophanie.
pub fn combine(model: &Model, frame: &Frame) -> Option<Mesh> {
    let (plate, thickness) = plate_place(model)?;
    let f = &frame.place;
    // À l'échelle de la plaque, en largeur
    let k = plate.size[0] / f.size[0];
    if !(k.is_finite() && k > 0.0) {
        return None;
    }
    // Le dos de la plaque sur le rectangle, mais le relief ne dépasse pas devant le cadre : le
    // cadre avance d'autant
    let ahead = (thickness - frame.front * k).max(0.0);
    let to_plate = |q: Vec3| {
        let d = q - f.center;
        plate.center + plate.u * (d.dot(f.u) * k) + plate.v * (d.dot(f.v) * k) + plate.t * (d.dot(f.t) * k + ahead)
    };
    let turn = |n: Vec3| plate.u * n.dot(f.u) + plate.v * n.dot(f.v) + plate.t * n.dot(f.t);

    let litho = &model.mesh;
    let decor = &frame.mesh;
    let first = litho.positions.len();
    let mut out = Mesh {
        positions: litho.positions.clone(),
        normals: litho.normals.clone(),
        indices: litho.indices.clone(),
        ..Default::default()
    };
    out.positions.extend(decor.positions.iter().map(|&p| to_plate(Vec3::from(p)).to_array()));
    out.normals.resize(first, [0.0, 0.0, 1.0]);
    if decor.normals.len() == decor.positions.len() {
        out.normals.extend(decor.normals.iter().map(|&n| turn(Vec3::from(n)).to_array()));
    } else {
        out.normals.extend(std::iter::repeat_n([0.0, 0.0, 1.0], decor.positions.len()));
    }
    let mut colors = litho.colors.clone().unwrap_or_else(|| vec![crate::mesh::DEFAULT_COLOR; first]);
    colors.extend((0..decor.positions.len()).map(|i| {
        let c = decor.colors.as_ref().map_or([255; 4], |c| c[i]);
        [c[0], c[1], c[2], DECOR_ALPHA]
    }));
    // La plaque elle-même garde son alpha (ses sommets ne sont jamais du décor)
    for c in &mut colors[..first] {
        if c[3] == DECOR_ALPHA {
            c[3] = 255;
        }
    }
    out.colors = Some(colors);
    let mut uvs = litho.uvs.clone().unwrap_or_else(|| vec![[0.0; 2]; first]);
    uvs.extend(decor.uvs.as_ref().map_or_else(|| vec![[0.0; 2]; decor.positions.len()], |u| u.clone()));
    out.uvs = Some(uvs);
    let shift = litho.indices.len() as u32;
    out.indices.extend(decor.indices.iter().map(|&i| i + first as u32));
    // Textures : celles de la plaque puis celles du cadre
    out.textures = litho.textures.clone();
    let offset = out.textures.len();
    out.textures.extend(decor.textures.iter().cloned());
    let whole = |count: usize| Part { first: 0, count: count as u32, texture: None };
    out.parts = if litho.parts.is_empty() { vec![whole(litho.indices.len())] } else { litho.parts.clone() };
    let decor_parts = if decor.parts.is_empty() { vec![whole(decor.indices.len())] } else { decor.parts.clone() };
    out.parts.extend(decor_parts.into_iter().map(|p| Part {
        first: p.first + shift,
        count: p.count,
        texture: p.texture.map(|t| t + offset),
    }));
    out.faces = None;
    Some(out)
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::lithophane;
    use crate::mesh::Standing;
    use image::{DynamicImage, ImageBuffer, Luma};

    fn litho() -> Model {
        let img = DynamicImage::ImageLuma8(ImageBuffer::from_fn(200, 150, |x, y| {
            Luma([((x as f32 * 0.07).sin() * (y as f32 * 0.05).cos() * 100.0 + 127.0) as u8])
        }));
        let params = lithophane::Params { image_w_mm: 87.0, image_h_mm: 68.0, step_mm: 0.5, ..Default::default() };
        let mesh = lithophane::build(&img, &params).unwrap();
        Model {
            name: "photo (lithophanie)".into(),
            path: "photo.png".into(),
            format: "Lithophanie",
            stats: mesh.stats(),
            mesh,
            up: UpAxis::Z,
            smooth: true,
            unit_mm: 1.0,
            load_ms: 0.0,
            standing: Some(Standing { axis: 2, positive: true, from_file: false }),
        }
    }

    /// Boîte creuse comme un modèle Blender en centimètres (Y en haut, avant vers -X), avec le
    /// rectangle de l'image à 0,19 de la face avant.
    /// Un fichier différent à chaque appel : les tests tournent en parallèle et l'effacent.
    pub(crate) fn frame_file() -> std::path::PathBuf {
        static NEXT: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
        let number = NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let mut obj = String::new();
        let mut n = 0;
        let mut quad = |obj: &mut String, p: [[f32; 3]; 4]| {
            for v in p {
                obj.push_str(&format!("v {} {} {}\n", v[0], v[1], v[2]));
            }
            obj.push_str(&format!("f {} {} {} {}\n", n + 1, n + 2, n + 3, n + 4));
            n += 4;
        };
        // Dos, dessus, dessous (sans avant : la plaque se voit)
        quad(&mut obj, [[1.5, 0.0, -5.15], [1.5, 0.0, 5.15], [1.5, 8.5, 5.15], [1.5, 8.5, -5.15]]);
        quad(&mut obj, [[-1.5, 8.5, -5.15], [1.5, 8.5, -5.15], [1.5, 8.5, 5.15], [-1.5, 8.5, 5.15]]);
        quad(&mut obj, [[-1.5, 0.0, -5.15], [-1.5, 0.0, 5.15], [1.5, 0.0, 5.15], [1.5, 0.0, -5.15]]);
        // L'image : 9,16 × 7,2
        quad(&mut obj, [[-1.31, 0.65, -4.58], [-1.31, 0.65, 4.58], [-1.31, 7.85, 4.58], [-1.31, 7.85, -4.58]]);
        let path = std::env::temp_dir().join(format!("orbite-cadre-{}-{number}.obj", std::process::id()));
        std::fs::write(&path, obj).unwrap();
        path
    }

    #[test]
    fn the_plate_takes_the_place_of_the_picture_in_the_frame() {
        let path = frame_file();
        let frame = load(&path).unwrap();
        std::fs::remove_file(&path).ok();
        let [w, h] = frame.slot();
        assert!((w / h - 9.16 / 7.2).abs() < 1e-3, "{w} × {h}");
        // L'avant est du côté de la face ouverte la plus proche
        assert!(frame.front > 0.0 && frame.front < 0.5 * frame.slot()[0], "{}", frame.front);

        let model = litho();
        let combined = combine(&model, &frame).unwrap();
        let first = model.mesh.positions.len();
        // La plaque n'a pas bougé, le cadre l'entoure à son échelle (91 mm de large → 103 de cadre)
        assert_eq!(&combined.positions[..first], &model.mesh.positions[..]);
        let decor = Mesh { positions: combined.positions[first..].to_vec(), ..Default::default() }.stats();
        let size = decor.max - decor.min;
        assert!((size.x - 91.0 * 10.3 / 9.16).abs() < 0.5, "{size}");
        assert!((size.y - 8.5 * 91.0 / 9.16).abs() < 0.5, "{size}");
        // Le fond du cadre derrière la plaque (dos à z = 0), sa face avant au ras du relief
        assert!(decor.min.z < -10.0, "{:?} {:?}", decor.min, decor.max);
        assert!((decor.max.z - model.stats.max.z).abs() < 0.01, "{:?} {:?}", decor.min, decor.max);
        assert!(combined.colors.as_ref().unwrap()[first..].iter().all(|c| c[3] == DECOR_ALPHA));
        assert!(combined.colors.as_ref().unwrap()[..first].iter().all(|c| c[3] != DECOR_ALPHA));
        let parts: u32 = combined.parts.iter().map(|p| p.count).sum();
        assert_eq!(parts as usize, combined.indices.len());
        assert!(mismatch(&model, &frame).unwrap() < 0.01);
    }

    #[test]
    fn a_frame_without_a_picture_place_is_refused_and_a_plain_model_is_not_framed() {
        let path = std::env::temp_dir().join(format!("orbite-cadre-vide-{}.obj", std::process::id()));
        std::fs::write(&path, "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 3 2\nf 1 2 4\nf 2 3 4\nf 1 4 3\n").unwrap();
        let error = load(&path).err().map(|e| e.to_string()).unwrap_or_default();
        std::fs::remove_file(&path).ok();
        assert!(error.contains("rectangle seul"), "{error}");
        let file = frame_file();
        let frame = load(&file).unwrap();
        std::fs::remove_file(&file).ok();
        assert!(combine(&Model { standing: None, ..litho() }, &frame).is_none());
    }
}
