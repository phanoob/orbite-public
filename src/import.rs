//! Lecture des formats 3D : STL, OBJ, glTF/GLB, PLY, 3MF, OFF, STEP.

use crate::mesh::{Mesh, Model, PartColor, PbrMaps, Texture, UpAxis, Welder};
use anyhow::{Context, Result, anyhow, bail};
use glam::{DVec3, Mat3, Mat4, Vec3};
use std::collections::HashMap;
use std::io::Read;
use std::path::Path;
use std::sync::Arc;
use std::time::Instant;

pub const EXTENSIONS: &[&str] = &[
    "stl", "obj", "glb", "gltf", "fbx", "usd", "usda", "usdc", "usdz", "ply", "3mf", "off", "step", "stp",
];

/// Lit un modèle. Un fichier abîmé peut faire planter une des bibliothèques de lecture : c'est
/// alors une erreur comme une autre, pas la fin du programme ni un chargement sans fin.
pub fn load(path: &Path) -> Result<Model> {
    guarded(|| read(path))
}

/// Lance `work` ; un plantage devient une erreur.
pub fn guarded<T>(work: impl FnOnce() -> Result<T>) -> Result<T> {
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(work))
        .unwrap_or_else(|_| Err(anyhow!("le fichier est abîmé ou contient un cas imprévu")))
}

fn read(path: &Path) -> Result<Model> {
    let t0 = Instant::now();
    let ext = path
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    let mut unit_mm = 1.0;
    let (mut mesh, format, up, smooth) = match ext.as_str() {
        "stl" => (load_stl(&std::fs::read(path)?)?, "STL", UpAxis::Z, false),
        "obj" => {
            let (m, smooth) = load_obj(path)?;
            (m, "OBJ", UpAxis::Y, smooth)
        }
        "glb" | "gltf" => {
            let (m, u) = load_gltf(path)?;
            unit_mm = u;
            (
                m,
                if ext == "glb" { "GLB" } else { "glTF" },
                UpAxis::Y,
                true,
            )
        }
        "ply" => {
            let (m, smooth) = load_ply(&std::fs::read(path)?)?;
            (m, "PLY", UpAxis::Z, smooth)
        }
        "3mf" => {
            let (m, u) = load_3mf(path)?;
            unit_mm = u;
            (m, "3MF", UpAxis::Z, false)
        }
        "fbx" => {
            let (m, smooth) = load_fbx(path)?;
            (m, "FBX", UpAxis::Y, smooth)
        }
        "usd" | "usda" | "usdc" | "usdz" => {
            let (m, smooth, up, u) = load_usd(path)?;
            unit_mm = u;
            (m, "USD", up, smooth)
        }
        "off" => (
            load_off(&decoded(&std::fs::read(path)?))?,
            "OFF",
            UpAxis::Z,
            false,
        ),
        "step" | "stp" => (crate::step::load(&std::fs::read(path)?)?, "STEP", UpAxis::Z, false),
        _ => bail!("Format « .{ext} » non pris en charge"),
    };
    // Tout passe en millimètres dès la lecture. L'arrondi de cette conversion peut retourner une
    // face très fine : il doit arriver avant le contrôle et la réparation, pas en écrivant un STL.
    if unit_mm != 1.0 {
        for p in &mut mesh.positions {
            *p = p.map(|c| c * unit_mm);
        }
    }
    mesh.sanitize();
    if mesh.indices.is_empty() {
        bail!("Le fichier ne contient aucun triangle");
    }
    mesh.fill_missing_normals();
    let stats = mesh.stats();
    Ok(Model {
        name: path
            .file_name()
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_default(),
        path: path.to_path_buf(),
        format,
        mesh,
        up,
        smooth,
        unit_mm: 1.0,
        stats,
        load_ms: t0.elapsed().as_secs_f64() * 1000.0,
        standing: None,
    })
}

/// Texte d'un fichier, même enregistré par un ancien logiciel : s'il n'est pas en UTF-8, ses
/// accents sont lus en Latin-1 (les noms seuls en contiennent, jamais les nombres).
fn decoded(data: &[u8]) -> std::borrow::Cow<'_, str> {
    match std::str::from_utf8(data) {
        Ok(text) => text.into(),
        Err(_) => data.iter().map(|&b| b as char).collect::<String>().into(),
    }
}

// ---------------------------------------------------------------- STL

/// STL en texte ? Beaucoup de STL binaires commencent aussi par « solid » : il faut en plus y
/// trouver la première facette, ou la fin d'un modèle vide.
fn is_ascii_stl(data: &[u8]) -> bool {
    let start = data.trim_ascii_start();
    let start = start[..start.len().min(4096)].to_ascii_lowercase();
    let has = |word: &[u8]| start.windows(word.len()).any(|w| w == word);
    start.starts_with(b"solid") && (has(b"facet") || has(b"endsolid"))
}

fn load_stl(data: &[u8]) -> Result<Mesh> {
    let binary = data.len() >= 84 && {
        let n = u32::from_le_bytes(data[80..84].try_into().unwrap()) as usize;
        84 + n * 50 == data.len()
    };
    let mut w;
    if binary || !is_ascii_stl(data) {
        if data.len() < 84 {
            bail!("Fichier STL trop court");
        }
        let n = u32::from_le_bytes(data[80..84].try_into().unwrap()) as usize;
        let n = n.min((data.len() - 84) / 50);
        w = Welder::with_capacity(n);
        for tri in data[84..84 + n * 50].as_chunks::<50>().0 {
            for v in 0..3 {
                let o = 12 + v * 12;
                let f = |k: usize| {
                    f32::from_le_bytes(tri[o + k * 4..o + k * 4 + 4].try_into().unwrap())
                };
                w.push([f(0), f(1), f(2)]);
            }
        }
    } else {
        let text = decoded(data);
        w = Welder::with_capacity(data.len() / 200);
        let mut it = text.split_ascii_whitespace();
        while let Some(tok) = it.next() {
            if tok.eq_ignore_ascii_case("vertex") {
                let mut p = [0.0f32; 3];
                for c in &mut p {
                    *c = it
                        .next()
                        .and_then(|s| s.parse().ok())
                        .ok_or_else(|| anyhow!("Sommet STL invalide"))?;
                }
                w.push(p);
            }
        }
        w.indices.truncate(w.indices.len() / 3 * 3);
    }
    let mut m = Mesh::default();
    m.append(&w.positions, None, PartColor::None, &w.indices);
    Ok(m)
}

// ---------------------------------------------------------------- OBJ

fn load_obj(path: &Path) -> Result<(Mesh, bool)> {
    // Triangulation faite ici pour garder la trace des quads
    let opts = tobj::LoadOptions {
        triangulate: false,
        single_index: true,
        ignore_points: true,
        ignore_lines: true,
    };
    let dir = path.parent().unwrap_or(Path::new("."));
    let load_mtl = |name: &Path| {
        let data = std::fs::read(dir.join(name)).map_err(|_| tobj::LoadError::OpenFileFailed)?;
        tobj::load_mtl_buf(&mut decoded(&data).as_bytes())
    };
    let file = std::fs::File::open(path)?;
    let read = match tobj::load_obj_buf(&mut std::io::BufReader::new(file), &opts, load_mtl) {
        // Une ligne n'est pas en UTF-8 : relire tout le fichier avec ses accents convertis.
        Err(tobj::LoadError::ReadError) => {
            tobj::load_obj_buf(&mut decoded(&std::fs::read(path)?).as_bytes(), &opts, load_mtl)
        }
        read => read,
    };
    let (models, materials) = read.map_err(|e| anyhow!("OBJ illisible : {e}"))?;
    let materials = materials.unwrap_or_default();
    // Textures des matériaux (map_Kd), décodées en parallèle
    let files: Vec<Option<std::path::PathBuf>> = materials
        .iter()
        .map(|m| m.diffuse_texture.as_deref().and_then(|t| obj_texture_path(dir, t)))
        .collect();
    let decoded: Vec<Option<Arc<Texture>>> = std::thread::scope(|s| {
        let jobs: Vec<_> = files
            .iter()
            .map(|f| {
                s.spawn(move || {
                    let f = f.as_ref()?;
                    Texture::from_encoded(std::fs::read(f).ok()?).map(Arc::new)
                })
            })
            .collect();
        jobs.into_iter().map(|j| j.join().ok().flatten()).collect()
    });
    let mut mesh = Mesh::default();
    let mut used: HashMap<usize, usize> = HashMap::new();
    let mut smooth = true;
    let mut faces = Vec::new();
    for m in &models {
        let mm = &m.mesh;
        let pos: Vec<[f32; 3]> = mm
            .positions
            .as_chunks::<3>()
            .0
            .iter()
            .map(|c| [c[0], c[1], c[2]])
            .collect();
        let indices = triangulate(&pos, &mm.indices, &mm.face_arities, &mut faces);
        let nrm: Vec<[f32; 3]> = mm
            .normals
            .as_chunks::<3>()
            .0
            .iter()
            .map(|c| [c[0], c[1], c[2]])
            .collect();
        if nrm.len() != pos.len() {
            smooth = false;
        }
        let mat = mm.material_id.and_then(|i| materials.get(i).map(|m| (i, m)));
        let mut uvs = None;
        let mut texture = None;
        if let Some((i, _)) = mat
            && let Some(Some(tex)) = decoded.get(i)
            && mm.texcoords.len() / 2 == pos.len()
        {
            // L'OBJ a son origine en bas à gauche : on retourne v
            uvs = Some(
                mm.texcoords
                    .as_chunks::<2>()
                    .0
                    .iter()
                    .map(|c| [c[0], 1.0 - c[1]])
                    .collect::<Vec<_>>(),
            );
            let next = mesh.textures.len();
            let t = *used.entry(i).or_insert(next);
            if t == next {
                mesh.textures.push(tex.clone());
            }
            texture = Some(t);
        }
        let diffuse = mat.and_then(|(_, m)| m.diffuse);
        let color = if mm.vertex_color.len() == mm.positions.len() && !mm.vertex_color.is_empty() {
            PartColor::PerVertex(
                mm.vertex_color
                    .as_chunks::<3>()
                    .0
                    .iter()
                    .map(|c| [to_u8(c[0]), to_u8(c[1]), to_u8(c[2]), 255])
                    .collect(),
            )
        } else if texture.is_some() {
            // Avec une texture, Kd la teinte ; beaucoup d'exports mettent un Kd gris par défaut,
            // on l'ignore pour ne pas assombrir la texture.
            PartColor::Uniform([255; 4])
        } else if let Some(d) = diffuse {
            PartColor::Uniform([to_u8(d[0]), to_u8(d[1]), to_u8(d[2]), 255])
        } else {
            PartColor::None
        };
        mesh.append_textured(
            &pos,
            (nrm.len() == pos.len()).then_some(&nrm[..]),
            color,
            &indices,
            uvs.as_deref(),
            texture,
        );
    }
    if faces.contains(&4) {
        mesh.faces = Some(faces);
    }
    Ok((mesh, smooth))
}

/// Découpe les polygones en triangles ; note la taille des quads et triangles
/// dans `sizes` (un polygone plus grand compte pour plusieurs triangles).
fn triangulate(pos: &[[f32; 3]], indices: &[u32], arities: &[u32], sizes: &mut Vec<u8>) -> Vec<u32> {
    if arities.is_empty() {
        sizes.extend(std::iter::repeat_n(3, indices.len() / 3));
        return indices[..indices.len() / 3 * 3].to_vec();
    }
    let mut out = Vec::with_capacity(indices.len() * 2);
    let mut at = 0usize;
    for &n in arities {
        let n = n as usize;
        let Some(f) = indices.get(at..at + n) else { break };
        at += n;
        if n < 3 {
            continue;
        }
        push_polygon(pos, f, &mut out);
        if n == 4 {
            sizes.push(4);
        } else {
            sizes.extend(std::iter::repeat_n(3, n - 2));
        }
    }
    out
}

/// Ajoute les `f.len() - 2` triangles d'un polygone. L'éventail depuis le premier sommet suffit
/// presque toujours ; sur une face creuse (en U, en L…) il sortirait de la face ou se replierait,
/// il faut alors la découper autrement. Un quad reste toujours un éventail, au besoin depuis son
/// deuxième sommet : `Mesh::polygons` compte dessus.
fn push_polygon(pos: &[[f32; 3]], f: &[u32], out: &mut Vec<u32>) {
    let n = f.len();
    let fan = |out: &mut Vec<u32>, start: usize| {
        for k in 1..n.saturating_sub(1) {
            out.extend_from_slice(&[f[start], f[(start + k) % n], f[(start + k + 1) % n]]);
        }
    };
    // Un sommet absent du fichier : ces triangles seront écartés par `sanitize`.
    if n <= 3 || f.iter().any(|&i| i as usize >= pos.len()) {
        return fan(out, 0);
    }
    let at = |i: usize| Vec3::from(pos[f[i % n] as usize]).as_dvec3();
    let cross = |a: usize, b: usize, c: usize| (at(b) - at(a)).cross(at(c) - at(a));
    // Normale moyenne de la face, et surface en dessous de laquelle un triangle est plat
    let normal: DVec3 = (1..n - 1).map(|k| cross(0, k, k + 1)).sum();
    let Some(normal) = normal.try_normalize() else { return fan(out, 0) };
    let eps = (1..n).map(|k| (at(k) - at(0)).length_squared()).fold(0.0, f64::max) * 1e-10;
    let fan_fits = |s: usize| (1..n - 1).all(|k| cross(s, s + k, s + k + 1).dot(normal) > eps);
    if fan_fits(0) {
        fan(out, 0);
    } else if n == 4 {
        fan(out, usize::from(fan_fits(1)));
    } else {
        let u = normal.any_orthonormal_vector();
        let v = normal.cross(u);
        let flat: Vec<[f64; 2]> = (0..n).map(|k| at(k) - at(0)).map(|q| [q.dot(u), q.dot(v)]).collect();
        cut_ears(&flat, f, eps, out);
    }
}

/// Deux fois l'aire signée du triangle `abc`, positive dans le sens du polygone.
fn turn(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

/// Découpe un polygone creux « oreille » par « oreille » : un coin saillant dont le triangle ne
/// contient aucun autre sommet. Un coin plat attend, pour ne pas donner un triangle sans surface.
fn cut_ears(p: &[[f64; 2]], f: &[u32], eps: f64, out: &mut Vec<u32>) {
    let mut left: Vec<usize> = (0..p.len()).collect();
    // Limite de travail : seul un fichier abîmé, à la face démesurée, peut l'atteindre.
    let mut work = 200_000_000usize;
    let mut i = 0;
    while left.len() > 3 {
        let n = left.len();
        let corner = |i: usize| [left[(i + n - 1) % n], left[i % n], left[(i + 1) % n]];
        let ear = (i..i + n).find(|&i| {
            let [a, b, c] = corner(i).map(|k| p[k]);
            if turn(a, b, c) <= eps || work == 0 {
                return false;
            }
            work = work.saturating_sub(n);
            // Un sommet posé au même endroit qu'un coin (pont vers un trou) ne gêne pas.
            !left.iter().map(|&k| p[k]).any(|q| {
                q != a && q != b && q != c
                    && turn(a, b, q) >= -eps && turn(b, c, q) >= -eps && turn(c, a, q) >= -eps
            })
        });
        // Polygone qui se croise lui-même : retirer un coin quand même, le bilan le signalera.
        let at = ear.unwrap_or(i) % n;
        out.extend(corner(at).map(|k| f[k]));
        left.remove(at);
        // Sauter un coin évite de tout découper en pointes depuis le même sommet.
        i = (at + 1) % left.len();
    }
    out.extend(left.iter().map(|&k| f[k]));
}

/// Chemin du fichier d'une ligne « map_Kd » (qui peut contenir des options comme « -bm 1 »).
fn obj_texture_path(dir: &Path, spec: &str) -> Option<std::path::PathBuf> {
    let spec = spec.trim().replace('\\', "/");
    let mut candidates = vec![spec.clone()];
    if let Some(last) = spec.split_whitespace().last() {
        candidates.push(last.to_string());
    }
    candidates
        .into_iter()
        .flat_map(|c| {
            let name = Path::new(&c).file_name().map(|n| dir.join(n));
            [Some(dir.join(&c)), name]
        })
        .flatten()
        .find(|p| p.is_file())
}

fn to_u8(f: f32) -> u8 {
    (f.clamp(0.0, 1.0) * 255.0 + 0.5) as u8
}

// ---------------------------------------------------------------- glTF / GLB

struct GltfCtx<'a> {
    buffers: &'a [gltf::buffer::Data],
    images: Vec<Option<Arc<Texture>>>,
    /// Image du fichier et matière s'il en a une -> indice dans `Mesh::textures`.
    used: HashMap<(usize, Option<usize>), usize>,
}

/// Le maillage et ses millimètres par unité (le glTF est en mètres).
fn load_gltf(path: &Path) -> Result<(Mesh, f32)> {
    let gltf::Gltf {
        document: doc,
        blob,
    } = gltf::Gltf::open(path).map_err(|e| anyhow!("glTF illisible : {e}"))?;
    let base = path.parent();
    let buffers = gltf::import_buffers(&doc, base, blob)
        .map_err(|e| anyhow!("glTF : données manquantes ({e})"))?;
    // Décodage des images en parallèle ; une image illisible n'empêche pas d'ouvrir le modèle.
    let sources: Vec<_> = doc.images().map(|i| i.source()).collect();
    let images = std::thread::scope(|s| {
        let jobs: Vec<_> = sources
            .iter()
            .map(|src| s.spawn(|| gltf_image(src, base, &buffers).map(Arc::new)))
            .collect();
        jobs.into_iter()
            .map(|j| j.join().ok().flatten())
            .collect()
    });
    let mut ctx = GltfCtx {
        buffers: &buffers,
        images,
        used: HashMap::new(),
    };
    let mut mesh = Mesh::default();
    let mut unit_mm = 1000.0;
    let scene = doc.default_scene().or_else(|| doc.scenes().next());
    match scene {
        Some(s) => {
            let mut roots = s.nodes();
            let only_root = roots.next().filter(|_| roots.next().is_none());
            if let Some((root, scale)) = only_root.and_then(|n| gltf_unit_scale(&n).map(|s| (n, s))) {
                // L'échelle du fichier devient son unité : les coordonnées restent exactes.
                unit_mm = (f64::from(scale) * 1000.0) as f32;
                if let Some(m) = root.mesh() {
                    gltf_mesh(&m, Mat4::IDENTITY, &mut ctx, &mut mesh);
                }
                for c in root.children() {
                    gltf_node(&c, Mat4::IDENTITY, &mut ctx, &mut mesh);
                }
            } else {
                for node in s.nodes() {
                    gltf_node(&node, Mat4::IDENTITY, &mut ctx, &mut mesh);
                }
            }
        }
        None => {
            for m in doc.meshes() {
                gltf_mesh(&m, Mat4::IDENTITY, &mut ctx, &mut mesh);
            }
        }
    }
    Ok((mesh, unit_mm))
}

/// L'échelle d'un nœud qui ne fait que changer d'unité (ni déplacement, ni rotation, ni déformation).
fn gltf_unit_scale(node: &gltf::Node) -> Option<f32> {
    let gltf::scene::Transform::Decomposed { translation, rotation, scale: [x, y, z] } = node.transform() else {
        return None;
    };
    (translation == [0.0; 3] && rotation == [0.0, 0.0, 0.0, 1.0] && x == y && y == z && x.is_normal() && x > 0.0).then_some(x)
}

fn gltf_image(src: &gltf::image::Source, base: Option<&Path>, buffers: &[gltf::buffer::Data]) -> Option<Texture> {
    use gltf::image::Source;
    match src {
        Source::View { view, .. } => {
            let buf = buffers.get(view.buffer().index())?;
            let bytes = buf.0.get(view.offset()..view.offset() + view.length())?;
            Texture::from_encoded(bytes.to_vec())
        }
        Source::Uri { uri, .. } if !uri.starts_with("data:") => {
            let file = base.unwrap_or(Path::new(".")).join(percent_decode(uri));
            Texture::from_encoded(std::fs::read(file).ok()?)
        }
        // Image intégrée en base64 : on laisse la bibliothèque glTF la décoder.
        _ => {
            let d = gltf::image::Data::from_source(src.clone(), base, buffers).ok()?;
            texture_from_pixels(d)
        }
    }
}

fn texture_from_pixels(d: gltf::image::Data) -> Option<Texture> {
    use gltf::image::Format;
    let rgba: Vec<u8> = match d.format {
        Format::R8 => d.pixels.iter().flat_map(|&g| [g, g, g, 255]).collect(),
        Format::R8G8 => d.pixels.as_chunks::<2>().0.iter().flat_map(|p| [p[0], p[0], p[0], p[1]]).collect(),
        Format::R8G8B8 => d.pixels.as_chunks::<3>().0.iter().flat_map(|p| [p[0], p[1], p[2], 255]).collect(),
        Format::R8G8B8A8 => d.pixels,
        _ => return None,
    };
    Some(Texture {
        width: d.width,
        height: d.height,
        rgba,
        encoded: None,
        pbr: None,
    })
}

fn percent_decode(s: &str) -> String {
    let b = s.as_bytes();
    let mut out = Vec::with_capacity(b.len());
    let mut i = 0;
    while i < b.len() {
        if b[i] == b'%'
            && let Some(v) = s.get(i + 1..i + 3).and_then(|h| u8::from_str_radix(h, 16).ok())
        {
            out.push(v);
            i += 3;
        } else {
            out.push(b[i]);
            i += 1;
        }
    }
    String::from_utf8_lossy(&out).into_owned()
}

fn gltf_node(node: &gltf::Node, parent: Mat4, ctx: &mut GltfCtx, out: &mut Mesh) {
    let mat = parent * Mat4::from_cols_array_2d(&node.transform().matrix());
    if let Some(m) = node.mesh() {
        gltf_mesh(&m, mat, ctx, out);
    }
    for c in node.children() {
        gltf_node(&c, mat, ctx, out);
    }
}

fn gltf_mesh(m: &gltf::Mesh, mat: Mat4, ctx: &mut GltfCtx, out: &mut Mesh) {
    let nmat = Mat3::from_mat4(mat).inverse().transpose();
    let flip = mat.determinant() < 0.0;
    let buffers = ctx.buffers;
    for prim in m.primitives() {
        if prim.mode() != gltf::mesh::Mode::Triangles {
            continue;
        }
        let r = prim.reader(|b| buffers.get(b.index()).map(|d| &d.0[..]));
        let Some(pos) = r.read_positions() else {
            continue;
        };
        let pos: Vec<[f32; 3]> = pos
            .map(|p| mat.transform_point3(Vec3::from(p)).into())
            .collect();
        let nrm: Option<Vec<[f32; 3]>> = r.read_normals().map(|it| {
            it.map(|n| {
                // Une normale presque unitaire reste exacte (un OBJ les arrondit à 4 décimales) : la
                // renormaliser confondrait deux sommets voisins, comptés ensuite comme des doublons.
                let n = nmat * Vec3::from(n);
                if (n.length_squared() - 1.0).abs() < 1e-2 { n.into() } else { n.normalize_or_zero().into() }
            })
            .collect()
        });
        let mut idx: Vec<u32> = match r.read_indices() {
            Some(i) => i.into_u32().collect(),
            None => (0..pos.len() as u32).collect(),
        };
        if flip {
            idx.as_chunks_mut::<3>()
                .0
                .iter_mut()
                .for_each(|t| t.swap(1, 2));
        }
        let material = prim.material();
        let pbr = material.pbr_metallic_roughness();
        let f = pbr.base_color_factor();
        // Cartes métal/rugosité et de relief ; un métal uni compte aussi, mais pas la matière par
        // défaut du glTF (métal = 1), que le fichier n'a pas demandée.
        let map = |t: gltf::texture::Texture| ctx.images.get(t.source().index()).cloned().flatten();
        let metal_rough = pbr.metallic_roughness_texture().and_then(|i| map(i.texture()));
        let normal = material.normal_texture().and_then(|i| map(i.texture()));
        let maps = (metal_rough.is_some() || normal.is_some() || (material.index().is_some() && pbr.metallic_factor() > 0.5))
            .then(|| {
                Arc::new(PbrMaps {
                    metal_rough,
                    normal,
                    metal: pbr.metallic_factor(),
                    rough: pbr.roughness_factor(),
                })
            });
        let key = maps.as_ref().and(material.index());
        // Texture de couleur : l'image décodée et les coordonnées UV
        let mut uvs = None;
        let mut texture = None;
        if let Some(info) = pbr.base_color_texture() {
            let img = info.texture().source().index();
            if let Some(Some(tex)) = ctx.images.get(img)
                && let Some(uv) = r.read_tex_coords(info.tex_coord())
            {
                let uv: Vec<[f32; 2]> = uv.into_f32().collect();
                if uv.len() == pos.len() {
                    let next = out.textures.len();
                    let t = *ctx.used.entry((img, key)).or_insert(next);
                    if t == next {
                        out.textures.push(match &maps {
                            Some(m) => Arc::new(Texture {
                                width: tex.width,
                                height: tex.height,
                                rgba: tex.rgba.clone(),
                                encoded: tex.encoded.clone(),
                                pbr: Some(m.clone()),
                            }),
                            None => tex.clone(),
                        });
                    }
                    uvs = Some(uv);
                    texture = Some(t);
                }
            }
        }
        // Une matière sans image de couleur : un pixel blanc pour la porter
        if let (None, Some(m)) = (texture, &maps) {
            let next = out.textures.len();
            let t = *ctx.used.entry((usize::MAX, key)).or_insert(next);
            if t == next {
                out.textures.push(Arc::new(Texture {
                    width: 1,
                    height: 1,
                    rgba: vec![255; 4],
                    encoded: None,
                    pbr: Some(m.clone()),
                }));
            }
            let uv: Option<Vec<[f32; 2]>> = r.read_tex_coords(0).map(|u| u.into_f32().collect());
            uvs = Some(uv.filter(|u| u.len() == pos.len()).unwrap_or_else(|| vec![[0.0; 2]; pos.len()]));
            texture = Some(t);
        }
        let srgb = |c: [f32; 4]| [lin_to_srgb(c[0]), lin_to_srgb(c[1]), lin_to_srgb(c[2]), 255];
        let color = if let Some(cols) = r.read_colors(0) {
            PartColor::PerVertex(
                cols.into_rgba_f32()
                    .map(|c| srgb([c[0] * f[0], c[1] * f[1], c[2] * f[2], 1.0]))
                    .collect(),
            )
        } else if texture.is_some() {
            // La couleur du sommet teinte la texture : blanc = texture telle quelle
            PartColor::Uniform(srgb(f))
        } else if material.index().is_none() || f == [1.0, 1.0, 1.0, 1.0] {
            PartColor::None
        } else {
            PartColor::Uniform(srgb(f))
        };
        out.append_textured(&pos, nrm.as_deref(), color, &idx, uvs.as_deref(), texture);
    }
}

fn lin_to_srgb(c: f32) -> u8 {
    let c = c.clamp(0.0, 1.0);
    let s = if c <= 0.003_130_8 {
        c * 12.92
    } else {
        1.055 * c.powf(1.0 / 2.4) - 0.055
    };
    to_u8(s)
}

// ---------------------------------------------------------------- FBX

fn load_fbx(path: &Path) -> Result<(Mesh, bool)> {
    use ufbx::{CoordinateAxes, CoordinateAxis as A};
    let opts = ufbx::LoadOpts {
        // Converti par ufbx en Y vers le haut, en millimètres
        target_axes: CoordinateAxes {
            right: A::PositiveX,
            up: A::PositiveY,
            front: A::PositiveZ,
        },
        target_unit_meters: 0.001,
        generate_missing_normals: true,
        ..Default::default()
    };
    let name = path.to_str().ok_or_else(|| anyhow!("Chemin FBX invalide"))?;
    let scene = ufbx::load_file(name, opts)
        .map_err(|e| anyhow!("FBX illisible : {}", e.description.as_ref() as &str))?;
    let dir = path.parent().unwrap_or(Path::new("."));

    // Textures de couleur des matériaux, décodées en parallèle (intégrées ou fichiers à côté)
    let mut wanted: Vec<(u32, Vec<u8>)> = Vec::new();
    let mut alias: HashMap<u32, u32> = HashMap::new();
    for mat in scene.materials.iter() {
        if let Some(t) = fbx_color_texture(mat)
            && !wanted.iter().any(|(id, _)| *id == t.element.element_id)
            && !alias.contains_key(&t.element.element_id)
        {
            let bytes = if !t.content.is_empty() {
                Some(t.content.to_vec())
            } else {
                let rel: &str = t.relative_filename.as_ref();
                let abs: &str = t.absolute_filename.as_ref();
                obj_texture_path(dir, rel)
                    .or_else(|| obj_texture_path(dir, abs))
                    .or_else(|| Some(Path::new(abs).to_path_buf()).filter(|p| p.is_file()))
                    .and_then(|p| std::fs::read(p).ok())
            };
            if let Some(b) = bytes {
                // Plusieurs textures FBX pointent souvent vers la même image
                match wanted.iter().find(|(_, w)| *w == b) {
                    Some((same, _)) => {
                        alias.insert(t.element.element_id, *same);
                    }
                    None => wanted.push((t.element.element_id, b)),
                }
            }
        }
    }
    let decoded: HashMap<u32, Arc<Texture>> = std::thread::scope(|s| {
        let jobs: Vec<_> = wanted
            .into_iter()
            .map(|(id, b)| s.spawn(move || (id, Texture::from_encoded(b).map(Arc::new))))
            .collect();
        jobs.into_iter()
            .filter_map(|j| j.join().ok())
            .filter_map(|(id, t)| t.map(|t| (id, t)))
            .collect()
    });

    let mut mesh = Mesh::default();
    let mut used: HashMap<u32, usize> = HashMap::new();
    let mut smooth = true;
    let mut tri = Vec::new();
    for node in scene.nodes.iter() {
        let Some(fm) = &node.mesh else { continue };
        let mat = &node.geometry_to_world;
        let nmat = ufbx::matrix_for_normals(mat);
        let m4 = |m: &ufbx::Matrix| {
            Mat3::from_cols(
                Vec3::new(m.m00 as f32, m.m10 as f32, m.m20 as f32),
                Vec3::new(m.m01 as f32, m.m11 as f32, m.m21 as f32),
                Vec3::new(m.m02 as f32, m.m12 as f32, m.m22 as f32),
            )
        };
        let flip = m4(mat).determinant() < 0.0;
        let has_n = fm.vertex_normal.exists;
        let has_uv = fm.vertex_uv.exists;
        let has_c = fm.vertex_color.exists;
        if fm.generated_normals {
            smooth = false;
        }
        for part in fm.material_parts.iter() {
            if part.num_triangles == 0 {
                continue;
            }
            let material = fm.materials.get(part.index as usize);
            let tex = material
                .and_then(|m| fbx_color_texture(m))
                .map(|t| t.element.element_id)
                .map(|id| alias.get(&id).copied().unwrap_or(id))
                .and_then(|id| decoded.get(&id).map(|d| (id, d)));
            // Un sommet par combinaison unique (position, normale, UV, couleur)
            let mut map: HashMap<[u32; 4], u32> = HashMap::new();
            let (mut pos, mut nrm, mut uvs, mut cols, mut idx) =
                (Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::new());
            for &fi in part.face_indices.iter() {
                let face = fm.faces[fi as usize];
                tri.resize(face.num_indices.saturating_sub(2) as usize * 3, 0);
                let n = ufbx::triangulate_face(&mut tri, fm, face) as usize;
                for t in tri[..n * 3].as_chunks::<3>().0 {
                    let order = if flip { [t[0], t[2], t[1]] } else { [t[0], t[1], t[2]] };
                    for ix in order {
                        let ix = ix as usize;
                        let key = [
                            fm.vertex_position.indices[ix],
                            if has_n { fm.vertex_normal.indices[ix] } else { 0 },
                            if has_uv { fm.vertex_uv.indices[ix] } else { 0 },
                            if has_c { fm.vertex_color.indices[ix] } else { 0 },
                        ];
                        let next = pos.len() as u32;
                        let v = *map.entry(key).or_insert(next);
                        if v == next {
                            let p = ufbx::transform_position(mat, fm.vertex_position[ix]);
                            pos.push([p.x as f32, p.y as f32, p.z as f32]);
                            if has_n {
                                let q = ufbx::transform_direction(&nmat, fm.vertex_normal[ix]);
                                let q = Vec3::new(q.x as f32, q.y as f32, q.z as f32).normalize_or_zero();
                                nrm.push(q.into());
                            }
                            if has_uv {
                                let u = fm.vertex_uv[ix];
                                uvs.push([u.x as f32, 1.0 - u.y as f32]);
                            }
                            if has_c {
                                let c = fm.vertex_color[ix];
                                cols.push([to_u8(c.x as f32), to_u8(c.y as f32), to_u8(c.z as f32), 255]);
                            }
                        }
                        idx.push(v);
                    }
                }
            }
            let mut texture = None;
            if let Some((id, t)) = tex
                && has_uv
            {
                let next = mesh.textures.len();
                let k = *used.entry(id).or_insert(next);
                if k == next {
                    mesh.textures.push(t.clone());
                }
                texture = Some(k);
            }
            let color = if has_c {
                PartColor::PerVertex(cols)
            } else if texture.is_some() {
                PartColor::Uniform([255; 4])
            } else if let Some(m) = material
                && m.fbx.diffuse_color.has_value
            {
                let c = m.fbx.diffuse_color.value_vec4;
                PartColor::Uniform([to_u8(c.x as f32), to_u8(c.y as f32), to_u8(c.z as f32), 255])
            } else {
                PartColor::None
            };
            mesh.append_textured(
                &pos,
                has_n.then_some(&nrm[..]),
                color,
                &idx,
                has_uv.then_some(&uvs[..]),
                texture,
            );
        }
    }
    Ok((mesh, smooth))
}

/// Texture de couleur d'un matériau FBX (PBR ou classique).
fn fbx_color_texture(m: &ufbx::Material) -> Option<&ufbx::Texture> {
    [&m.pbr.base_color, &m.fbx.diffuse_color]
        .into_iter()
        .find_map(|map| map.texture.as_deref())
}

// ---------------------------------------------------------------- USD

/// Lecture USD (.usda, .usdc, .usdz) : maillages, transformations, matériaux UsdPreviewSurface.
fn load_usd(path: &Path) -> Result<(Mesh, bool, UpAxis, f32)> {
    use openusd::{sdf, usd};
    let name = path.to_str().ok_or_else(|| anyhow!("Chemin USD invalide"))?;
    let stage = usd::Stage::open(name).map_err(|e| anyhow!("USD illisible : {e}"))?;
    let meta = |k: &str| stage.stage_metadata(k).ok().flatten();
    let up = match meta("upAxis") {
        Some(sdf::Value::Token(t)) if t.as_str() == "Z" => UpAxis::Z,
        _ => UpAxis::Y,
    };
    let meters = match meta("metersPerUnit") {
        Some(sdf::Value::Double(d)) => d as f32,
        Some(sdf::Value::Float(f)) => f,
        _ => 0.01,
    };
    let mut ctx = UsdCtx {
        stage: &stage,
        file: path,
        textures: HashMap::new(),
        list: Vec::new(),
        smooth: true,
    };
    let mut mesh = Mesh::default();
    let root = stage.prim(sdf::Path::abs_root()).map_err(|e| anyhow!("USD : {e}"))?;
    usd_walk(&mut ctx, &root, Mat4::IDENTITY, &mut mesh)?;
    let smooth = ctx.smooth;
    mesh.textures = ctx.list;
    Ok((mesh, smooth, up, meters * 1000.0))
}

struct UsdCtx<'a> {
    stage: &'a openusd::usd::Stage,
    file: &'a Path,
    /// Chemin de l'image -> indice dans `Mesh::textures` (None : illisible).
    textures: HashMap<String, Option<usize>>,
    /// Textures lues, dans l'ordre des indices.
    list: Vec<Arc<Texture>>,
    smooth: bool,
}

fn usd_value(prim: &openusd::usd::Prim, name: &str) -> Option<openusd::sdf::Value> {
    prim.attribute(name).get::<openusd::sdf::Value>().ok().flatten()
}

fn usd_vec3(v: Option<openusd::sdf::Value>) -> Option<Vec<[f32; 3]>> {
    use openusd::sdf::Value as V;
    Some(match v? {
        V::Vec3fVec(a) => a.iter().map(|p| [p.x, p.y, p.z]).collect(),
        V::Vec3dVec(a) => a.iter().map(|p| [p.x as f32, p.y as f32, p.z as f32]).collect(),
        V::Vec3hVec(a) => a.iter().map(|p| [p.x.to_f32(), p.y.to_f32(), p.z.to_f32()]).collect(),
        _ => return None,
    })
}

fn usd_vec2(v: Option<openusd::sdf::Value>) -> Option<Vec<[f32; 2]>> {
    use openusd::sdf::Value as V;
    Some(match v? {
        V::Vec2fVec(a) => a.iter().map(|p| [p.x, p.y]).collect(),
        V::Vec2dVec(a) => a.iter().map(|p| [p.x as f32, p.y as f32]).collect(),
        V::Vec2hVec(a) => a.iter().map(|p| [p.x.to_f32(), p.y.to_f32()]).collect(),
        _ => return None,
    })
}

fn usd_ints(v: Option<openusd::sdf::Value>) -> Option<Vec<i32>> {
    match v? {
        openusd::sdf::Value::IntVec(a) => Some(a),
        _ => None,
    }
}

fn usd_token(v: Option<openusd::sdf::Value>) -> Option<String> {
    match v? {
        openusd::sdf::Value::Token(t) => Some(t.as_str().to_string()),
        openusd::sdf::Value::String(s) => Some(s),
        _ => None,
    }
}

fn usd_interp(prim: &openusd::usd::Prim, name: &str) -> String {
    let v = prim
        .attribute(name)
        .get_metadata::<openusd::sdf::Value>("interpolation")
        .ok()
        .flatten();
    usd_token(v).unwrap_or_else(|| "vertex".into())
}

/// Matrice locale d'un prim à partir de ses `xformOp` (None : le prim remet la pile à zéro).
fn usd_local(prim: &openusd::usd::Prim) -> (Mat4, bool) {
    use openusd::sdf::Value as V;
    let order = match usd_value(prim, "xformOpOrder") {
        Some(V::TokenVec(t)) => t.iter().map(|t| t.as_str().to_string()).collect(),
        _ => Vec::new(),
    };
    let mut m = Mat4::IDENTITY;
    let mut reset = false;
    let v3 = |v: &V| -> Option<Vec3> {
        Some(match v {
            V::Vec3f(p) => Vec3::new(p.x, p.y, p.z),
            V::Vec3d(p) => Vec3::new(p.x as f32, p.y as f32, p.z as f32),
            V::Vec3h(p) => Vec3::new(p.x.to_f32(), p.y.to_f32(), p.z.to_f32()),
            V::Float(f) => Vec3::splat(*f),
            V::Double(d) => Vec3::splat(*d as f32),
            _ => return None,
        })
    };
    let scalar = |v: &V| -> Option<f32> {
        match v {
            V::Float(f) => Some(*f),
            V::Double(d) => Some(*d as f32),
            _ => None,
        }
    };
    for op in order {
        if op == "!resetXformStack!" {
            reset = true;
            m = Mat4::IDENTITY;
            continue;
        }
        let (invert, name) = match op.strip_prefix("!invert!") {
            Some(n) => (true, n.to_string()),
            None => (false, op.clone()),
        };
        let Some(val) = usd_value(prim, &name) else { continue };
        let kind = name.split(':').nth(1).unwrap_or("");
        let rot = |axis: char, deg: f32| match axis {
            'X' => Mat4::from_rotation_x(deg.to_radians()),
            'Y' => Mat4::from_rotation_y(deg.to_radians()),
            _ => Mat4::from_rotation_z(deg.to_radians()),
        };
        let op_m = match kind {
            "translate" => v3(&val).map(Mat4::from_translation),
            "scale" => v3(&val).map(Mat4::from_scale),
            "rotateX" | "rotateY" | "rotateZ" => {
                scalar(&val).map(|d| rot(kind.chars().last().unwrap(), d))
            }
            k if k.starts_with("rotate") && k.len() == 9 => v3(&val).map(|a| {
                // rotateXYZ : X d'abord, puis Y, puis Z
                let axes: Vec<char> = k[6..].chars().collect();
                let ang = |c: char| match c {
                    'X' => a.x,
                    'Y' => a.y,
                    _ => a.z,
                };
                rot(axes[2], ang(axes[2])) * rot(axes[1], ang(axes[1])) * rot(axes[0], ang(axes[0]))
            }),
            "orient" => match val {
                V::Quatf(q) => Some(Mat4::from_quat(glam::Quat::from_xyzw(q.x, q.y, q.z, q.w))),
                V::Quatd(q) => Some(Mat4::from_quat(glam::Quat::from_xyzw(
                    q.x as f32, q.y as f32, q.z as f32, q.w as f32,
                ))),
                _ => None,
            },
            "transform" => match val {
                V::Matrix4d(t) => Some(Mat4::from_cols_array(&t.0.map(|x| x as f32))),
                _ => None,
            },
            _ => None,
        };
        if let Some(o) = op_m {
            m *= if invert { o.inverse() } else { o };
        }
    }
    (m, reset)
}

fn usd_walk(ctx: &mut UsdCtx, prim: &openusd::usd::Prim, parent: Mat4, out: &mut Mesh) -> Result<()> {
    let ty = prim
        .type_name()
        .ok()
        .flatten()
        .map(|t| t.as_str().to_string())
        .unwrap_or_default();
    if prim.is_active().ok() == Some(false) || ty == "Material" || ty == "Shader" {
        return Ok(());
    }
    let (local, reset) = usd_local(prim);
    let world = if reset { local } else { parent * local };
    if ty == "Mesh" {
        usd_mesh(ctx, prim, world, out);
    }
    for c in prim.children().map_err(|e| anyhow!("USD : {e}"))? {
        usd_walk(ctx, &c, world, out)?;
    }
    Ok(())
}

fn usd_mesh(ctx: &mut UsdCtx, prim: &openusd::usd::Prim, mat: Mat4, out: &mut Mesh) {
    let Some(points) = usd_vec3(usd_value(prim, "points")) else { return };
    let (Some(counts), Some(fidx)) = (
        usd_ints(usd_value(prim, "faceVertexCounts")),
        usd_ints(usd_value(prim, "faceVertexIndices")),
    ) else {
        return;
    };
    let left = usd_token(usd_value(prim, "orientation")).as_deref() == Some("leftHanded");
    let flip = (mat.determinant() < 0.0) != left;
    let nmat = Mat3::from_mat4(mat).inverse().transpose();

    // Attributs « primvar » : par sommet, par coin de face ou par face, avec indices optionnels
    let normals_name = if prim.attribute("primvars:normals").get::<openusd::sdf::Value>().ok().flatten().is_some() {
        "primvars:normals"
    } else {
        "normals"
    };
    let normals = usd_vec3(usd_value(prim, normals_name));
    let n_interp = usd_interp(prim, normals_name);
    let n_idx = usd_ints(usd_value(prim, &format!("{normals_name}:indices")));
    let material = usd_material(ctx, prim);
    let st_name = material.as_ref().map(|m| format!("primvars:{}", m.st)).unwrap_or_else(|| "primvars:st".into());
    let uvs = usd_vec2(usd_value(prim, &st_name));
    let uv_interp = usd_interp(prim, &st_name);
    let uv_idx = usd_ints(usd_value(prim, &format!("{st_name}:indices")));
    let colors = usd_vec3(usd_value(prim, "primvars:displayColor"));
    let c_interp = usd_interp(prim, "primvars:displayColor");
    let c_idx = usd_ints(usd_value(prim, "primvars:displayColor:indices"));
    if normals.is_none() {
        ctx.smooth = false;
    }

    // Valeur d'un primvar pour (face, coin global, sommet)
    fn pick<T: Copy>(
        vals: &Option<Vec<T>>,
        interp: &str,
        idx: &Option<Vec<i32>>,
        face: usize,
        corner: usize,
        vertex: usize,
    ) -> Option<T> {
        let v = vals.as_ref()?;
        let i = match interp {
            "constant" => 0,
            "uniform" => face,
            "faceVarying" => corner,
            _ => vertex,
        };
        let i = match idx {
            Some(ix) => *ix.get(i)? as usize,
            None => i,
        };
        v.get(i).copied()
    }

    // Faces regroupées par matériau (GeomSubset « materialBind »)
    let mut face_mat: Vec<Option<usize>> = vec![None; counts.len()];
    let mut subset_mats: Vec<Option<UsdMaterial>> = vec![material];
    if let Ok(children) = prim.children() {
        for c in children {
            let is_subset = c.type_name().ok().flatten().is_some_and(|t| t.as_str() == "GeomSubset");
            if !is_subset || usd_token(usd_value(&c, "familyName")).as_deref() != Some("materialBind") {
                continue;
            }
            let Some(ids) = usd_ints(usd_value(&c, "indices")) else { continue };
            subset_mats.push(usd_material(ctx, &c));
            let k = subset_mats.len() - 1;
            for f in ids {
                if let Some(slot) = face_mat.get_mut(f as usize) {
                    *slot = Some(k);
                }
            }
        }
    }

    // Construction par groupe de matériau, sommets dédupliqués par combinaison d'indices
    for (k, m) in subset_mats.iter().enumerate() {
        let tex = m.as_ref().and_then(|m| m.texture);
        let mut map: HashMap<[u32; 4], u32> = HashMap::new();
        let (mut pos, mut nrm, mut uv, mut col, mut idx) =
            (Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::new());
        let mut corner = 0usize;
        for (f, &n) in counts.iter().enumerate() {
            let n = n.max(0) as usize;
            let this = face_mat[f].unwrap_or(0);
            if this == k && n >= 3 && corner + n <= fidx.len() {
                let mut face_vs = Vec::with_capacity(n);
                for j in 0..n {
                    let c = corner + j;
                    let v = fidx[c].max(0) as usize;
                    if v >= points.len() {
                        continue;
                    }
                    let key = |interp: &str, ix: &Option<Vec<i32>>| -> u32 {
                        let i = match interp {
                            "constant" => 0,
                            "uniform" => f,
                            "faceVarying" => c,
                            _ => v,
                        };
                        ix.as_ref().and_then(|x| x.get(i)).map(|&x| x as u32).unwrap_or(i as u32)
                    };
                    let key = [
                        v as u32,
                        if normals.is_some() { key(&n_interp, &n_idx) } else { 0 },
                        if uvs.is_some() { key(&uv_interp, &uv_idx) } else { 0 },
                        if colors.is_some() { key(&c_interp, &c_idx) } else { 0 },
                    ];
                    let next = pos.len() as u32;
                    let id = *map.entry(key).or_insert(next);
                    if id == next {
                        pos.push(mat.transform_point3(Vec3::from(points[v])).into());
                        if normals.is_some() {
                            let nn = pick(&normals, &n_interp, &n_idx, f, c, v).unwrap_or([0.0; 3]);
                            nrm.push((nmat * Vec3::from(nn)).normalize_or_zero().into());
                        }
                        if uvs.is_some() {
                            let t = pick(&uvs, &uv_interp, &uv_idx, f, c, v).unwrap_or([0.0; 2]);
                            uv.push([t[0], 1.0 - t[1]]);
                        }
                        if colors.is_some() {
                            let cc = pick(&colors, &c_interp, &c_idx, f, c, v).unwrap_or([0.8; 3]);
                            col.push(cc.map(lin_to_srgb));
                        }
                    }
                    face_vs.push(id);
                }
                let first = idx.len();
                push_polygon(&pos, &face_vs, &mut idx);
                if flip {
                    for t in idx[first..].as_chunks_mut::<3>().0 {
                        t.swap(1, 2);
                    }
                }
            }
            corner += n;
        }
        if idx.is_empty() {
            continue;
        }
        let diffuse = m.as_ref().and_then(|m| m.color);
        let color = if tex.is_some() {
            PartColor::Uniform([255; 4])
        } else if let Some(d) = diffuse {
            PartColor::Uniform([lin_to_srgb(d[0]), lin_to_srgb(d[1]), lin_to_srgb(d[2]), 255])
        } else if colors.is_some() {
            PartColor::PerVertex(col.into_iter().map(|c| [c[0], c[1], c[2], 255]).collect())
        } else {
            PartColor::None
        };
        out.append_textured(
            &pos,
            normals.is_some().then_some(&nrm[..]),
            color,
            &idx,
            uvs.is_some().then_some(&uv[..]),
            tex,
        );
    }
}

#[derive(Clone)]
struct UsdMaterial {
    color: Option<[f32; 3]>,
    texture: Option<usize>,
    /// Nom du primvar des coordonnées de texture (souvent « st »).
    st: String,
}

/// Matériau lié à un prim (ou à un de ses parents) : couleur ou texture du UsdPreviewSurface.
fn usd_material(ctx: &mut UsdCtx, prim: &openusd::usd::Prim) -> Option<UsdMaterial> {
    let stage = ctx.stage;
    let mut cur = Some(prim.clone());
    let mut target = None;
    while let Some(p) = cur {
        if let Ok(t) = p.relationship("material:binding").targets()
            && let Some(first) = t.into_iter().next()
        {
            target = Some(first);
            break;
        }
        cur = p.parent();
    }
    let mat = stage.prim(target?).ok()?;
    // outputs:surface -> shader UsdPreviewSurface
    let surf = mat.attribute("outputs:surface").connections().ok()?.into_iter().next()?;
    let shader = stage.prim(surf.prim_path()).ok()?;
    let diffuse = shader.attribute("inputs:diffuseColor");
    let mut m = UsdMaterial {
        color: None,
        texture: None,
        st: "st".into(),
    };
    if let Some(src) = diffuse.connections().ok().and_then(|c| c.into_iter().next()) {
        let tex = stage.prim(src.prim_path()).ok()?;
        if let Some(openusd::sdf::Value::AssetPath(a)) = usd_value(&tex, "inputs:file") {
            m.texture = usd_texture(ctx, &a);
        }
        // Lecteur de primvar branché sur inputs:st
        if let Some(st_src) = tex.attribute("inputs:st").connections().ok().and_then(|c| c.into_iter().next())
            && let Ok(reader) = stage.prim(st_src.prim_path())
            && let Some(v) = usd_token(usd_value(&reader, "inputs:varname"))
        {
            m.st = v;
        }
    } else if let Some(openusd::sdf::Value::Vec3f(c)) = diffuse.get::<openusd::sdf::Value>().ok().flatten() {
        m.color = Some([c.x, c.y, c.z]);
    }
    Some(m)
}

fn usd_texture(ctx: &mut UsdCtx, a: &openusd::sdf::AssetPath) -> Option<usize> {
    let key = a.resolved_path().unwrap_or(a.as_str()).to_string();
    if let Some(k) = ctx.textures.get(&key) {
        return *k;
    }
    let bytes = usd_asset_bytes(ctx.file, a);
    let tex = bytes.and_then(Texture::from_encoded).map(Arc::new);
    let k = tex.map(|t| {
        ctx.list.push(t);
        ctx.list.len() - 1
    });
    ctx.textures.insert(key, k);
    k
}

/// Octets d'une image référencée par un USD : dans l'archive .usdz ou à côté du fichier.
fn usd_asset_bytes(file: &Path, a: &openusd::sdf::AssetPath) -> Option<Vec<u8>> {
    let resolved = a.resolved_path().unwrap_or("");
    // Forme « paquet.usdz[chemin/image.png] »
    if let Some(open) = resolved.rfind('[')
        && resolved.ends_with(']')
    {
        let pkg = &resolved[..open];
        let inner = resolved[open + 1..resolved.len() - 1].replace('\\', "/");
        let mut zip = zip::ZipArchive::new(std::fs::File::open(pkg).ok()?).ok()?;
        let mut f = zip.by_name(&inner).ok()?;
        let mut buf = Vec::new();
        f.read_to_end(&mut buf).ok()?;
        return Some(buf);
    }
    if !resolved.is_empty() && Path::new(resolved).is_file() {
        return std::fs::read(resolved).ok();
    }
    let rel = a.as_str().trim_start_matches("./").replace('\\', "/");
    if file.extension().is_some_and(|e| e.eq_ignore_ascii_case("usdz")) {
        let mut zip = zip::ZipArchive::new(std::fs::File::open(file).ok()?).ok()?;
        let mut f = zip.by_name(&rel).ok()?;
        let mut buf = Vec::new();
        f.read_to_end(&mut buf).ok()?;
        return Some(buf);
    }
    std::fs::read(file.parent()?.join(rel)).ok()
}

// ---------------------------------------------------------------- PLY

#[derive(Clone, Copy)]
enum PlyType {
    I8,
    U8,
    I16,
    U16,
    I32,
    U32,
    F32,
    F64,
}

impl PlyType {
    fn parse(s: &str) -> Result<Self> {
        Ok(match s {
            "char" | "int8" => Self::I8,
            "uchar" | "uint8" => Self::U8,
            "short" | "int16" => Self::I16,
            "ushort" | "uint16" => Self::U16,
            "int" | "int32" => Self::I32,
            "uint" | "uint32" => Self::U32,
            "float" | "float32" => Self::F32,
            "double" | "float64" => Self::F64,
            _ => bail!("Type PLY inconnu : {s}"),
        })
    }
    fn size(self) -> usize {
        match self {
            Self::I8 | Self::U8 => 1,
            Self::I16 | Self::U16 => 2,
            Self::I32 | Self::U32 | Self::F32 => 4,
            Self::F64 => 8,
        }
    }
}

struct PlyProp {
    name: String,
    ty: PlyType,
    list: Option<PlyType>,
}

struct PlyElem {
    name: String,
    count: usize,
    props: Vec<PlyProp>,
}

enum PlyFmt {
    Ascii,
    Le,
    Be,
}

struct PlyReader<'a> {
    data: &'a [u8],
    pos: usize,
    fmt: PlyFmt,
    tokens: std::str::SplitAsciiWhitespace<'a>,
}

impl PlyReader<'_> {
    fn read(&mut self, ty: PlyType) -> Result<f64> {
        if let PlyFmt::Ascii = self.fmt {
            return self
                .tokens
                .next()
                .and_then(|t| t.parse::<f64>().ok())
                .ok_or_else(|| anyhow!("PLY tronqué"));
        }
        let n = ty.size();
        let b = self
            .data
            .get(self.pos..self.pos + n)
            .ok_or_else(|| anyhow!("PLY tronqué"))?;
        self.pos += n;
        let mut a = [0u8; 8];
        a[..n].copy_from_slice(b);
        if let PlyFmt::Be = self.fmt {
            a[..n].reverse();
        }
        Ok(match ty {
            PlyType::I8 => a[0] as i8 as f64,
            PlyType::U8 => a[0] as f64,
            PlyType::I16 => i16::from_le_bytes([a[0], a[1]]) as f64,
            PlyType::U16 => u16::from_le_bytes([a[0], a[1]]) as f64,
            PlyType::I32 => i32::from_le_bytes([a[0], a[1], a[2], a[3]]) as f64,
            PlyType::U32 => u32::from_le_bytes([a[0], a[1], a[2], a[3]]) as f64,
            PlyType::F32 => f32::from_le_bytes([a[0], a[1], a[2], a[3]]) as f64,
            PlyType::F64 => f64::from_le_bytes(a),
        })
    }
}

fn load_ply(data: &[u8]) -> Result<(Mesh, bool)> {
    let end = data
        .windows(10)
        .position(|w| w == b"end_header")
        .ok_or_else(|| anyhow!("En-tête PLY absent"))?;
    let header = decoded(&data[..end]);
    let mut body = end + 10;
    while body < data.len() && (data[body] == b'\r' || data[body] == b'\n' || data[body] == b' ') {
        body += 1;
        if data[body - 1] == b'\n' {
            break;
        }
    }
    let mut fmt = PlyFmt::Ascii;
    let mut elems: Vec<PlyElem> = Vec::new();
    for line in header.lines() {
        let t: Vec<&str> = line.split_whitespace().collect();
        match t.as_slice() {
            ["format", f, ..] => {
                fmt = match *f {
                    "ascii" => PlyFmt::Ascii,
                    "binary_little_endian" => PlyFmt::Le,
                    "binary_big_endian" => PlyFmt::Be,
                    _ => bail!("Format PLY inconnu"),
                }
            }
            ["element", name, count] => elems.push(PlyElem {
                name: name.to_string(),
                count: count.parse()?,
                props: Vec::new(),
            }),
            ["property", "list", ct, it, name] => {
                if let Some(e) = elems.last_mut() {
                    e.props.push(PlyProp {
                        name: name.to_string(),
                        ty: PlyType::parse(it)?,
                        list: Some(PlyType::parse(ct)?),
                    });
                }
            }
            ["property", ty, name] => {
                if let Some(e) = elems.last_mut() {
                    e.props.push(PlyProp {
                        name: name.to_string(),
                        ty: PlyType::parse(ty)?,
                        list: None,
                    });
                }
            }
            _ => {}
        }
    }
    let ascii_text = if let PlyFmt::Ascii = fmt {
        decoded(&data[body..])
    } else {
        "".into()
    };
    let mut r = PlyReader {
        data,
        pos: body,
        fmt,
        tokens: ascii_text.split_ascii_whitespace(),
    };
    let mut pos = Vec::new();
    let mut nrm = Vec::new();
    let mut col = Vec::new();
    // Découpées à la fin : rien n'oblige les sommets à venir avant les faces.
    let (mut corners, mut arities) = (Vec::new(), Vec::new());
    for e in &elems {
        let find = |n: &str| e.props.iter().position(|p| p.name == n);
        let (xi, yi, zi) = (find("x"), find("y"), find("z"));
        let (nxi, nyi, nzi) = (find("nx"), find("ny"), find("nz"));
        let ci = [
            find("red").or(find("r")),
            find("green").or(find("g")),
            find("blue").or(find("b")),
        ];
        let fi = find("vertex_indices").or(find("vertex_index"));
        let mut vals = vec![0.0f64; e.props.len()];
        let mut list = Vec::new();
        for _ in 0..e.count {
            list.clear();
            for (k, p) in e.props.iter().enumerate() {
                if let Some(ct) = p.list {
                    let n = r.read(ct)? as usize;
                    for _ in 0..n {
                        let v = r.read(p.ty)?;
                        if Some(k) == fi {
                            list.push(v as u32);
                        }
                    }
                } else {
                    vals[k] = r.read(p.ty)?;
                }
            }
            if e.name == "vertex" {
                let g = |i: Option<usize>| i.map(|i| vals[i] as f32).unwrap_or(0.0);
                pos.push([g(xi), g(yi), g(zi)]);
                if nxi.is_some() {
                    nrm.push([g(nxi), g(nyi), g(nzi)]);
                }
                if let [Some(r_), Some(g_), Some(b_)] = ci {
                    let is_float = matches!(e.props[r_].ty, PlyType::F32 | PlyType::F64);
                    let c = |v: f64| {
                        if is_float {
                            to_u8(v as f32)
                        } else {
                            v.clamp(0.0, 255.0) as u8
                        }
                    };
                    col.push([c(vals[r_]), c(vals[g_]), c(vals[b_]), 255]);
                }
            } else if e.name == "face" && list.len() >= 3 {
                corners.extend_from_slice(&list);
                arities.push(list.len() as u32);
            }
        }
    }
    let idx = triangulate(&pos, &corners, &arities, &mut Vec::new());
    let smooth = nrm.len() == pos.len();
    let mut m = Mesh::default();
    let color = if col.len() == pos.len() && !col.is_empty() {
        PartColor::PerVertex(col)
    } else {
        PartColor::None
    };
    m.append(&pos, smooth.then_some(&nrm[..]), color, &idx);
    Ok((m, smooth))
}

// ---------------------------------------------------------------- 3MF

#[derive(Default)]
struct TmfObject {
    positions: Vec<[f32; 3]>,
    indices: Vec<u32>,
    color: Option<[u8; 4]>,
    components: Vec<(Option<String>, String, Mat4)>,
}

#[derive(Default)]
struct TmfFile {
    unit_mm: f32,
    objects: HashMap<String, TmfObject>,
    items: Vec<(Option<String>, String, Mat4)>,
}

fn load_3mf(path: &Path) -> Result<(Mesh, f32)> {
    let file = std::fs::File::open(path)?;
    let mut zip = zip::ZipArchive::new(file).context("Archive 3MF illisible")?;
    let mut files: HashMap<String, TmfFile> = HashMap::new();
    let names: Vec<String> = zip
        .file_names()
        .filter_map(|s| s.ok().map(|s| s.into_owned()))
        .collect();
    for name in names
        .iter()
        .filter(|n| n.to_ascii_lowercase().ends_with(".model"))
    {
        let mut xml = String::new();
        zip.by_name(name)?.read_to_string(&mut xml)?;
        files.insert(
            format!("/{}", name.trim_start_matches('/')),
            parse_3mf_model(&xml)?,
        );
    }
    let main = files
        .keys()
        .find(|k| k.eq_ignore_ascii_case("/3D/3dmodel.model"))
        .or_else(|| files.keys().next())
        .cloned()
        .ok_or_else(|| anyhow!("Aucun modèle dans le 3MF"))?;
    let mut mesh = Mesh::default();
    let items = std::mem::take(&mut files.get_mut(&main).unwrap().items);
    for (p, id, m) in &items {
        add_3mf_object(&files, p.as_deref().unwrap_or(&main), id, *m, &mut mesh, 0);
    }
    if mesh.indices.is_empty() {
        // Pas de « build » : on affiche tous les objets du fichier principal.
        let ids: Vec<String> = files[&main].objects.keys().cloned().collect();
        for id in ids {
            add_3mf_object(&files, &main, &id, Mat4::IDENTITY, &mut mesh, 0);
        }
    }
    Ok((mesh, files[&main].unit_mm))
}

fn add_3mf_object(
    files: &HashMap<String, TmfFile>,
    file: &str,
    id: &str,
    m: Mat4,
    out: &mut Mesh,
    depth: u32,
) {
    if depth > 16 {
        return;
    }
    let Some(obj) = files.get(file).and_then(|f| f.objects.get(id)) else {
        return;
    };
    if !obj.indices.is_empty() {
        let pos: Vec<[f32; 3]> = obj
            .positions
            .iter()
            .map(|p| m.transform_point3(Vec3::from(*p)).into())
            .collect();
        let mut idx = obj.indices.clone();
        if m.determinant() < 0.0 {
            idx.as_chunks_mut::<3>()
                .0
                .iter_mut()
                .for_each(|t| t.swap(1, 2));
        }
        let color = obj.color.map(PartColor::Uniform).unwrap_or(PartColor::None);
        out.append(&pos, None, color, &idx);
    }
    for (p, cid, cm) in &obj.components {
        add_3mf_object(
            files,
            p.as_deref().unwrap_or(file),
            cid,
            m * *cm,
            out,
            depth + 1,
        );
    }
}

fn parse_3mf_transform(s: &str) -> Mat4 {
    let v: Vec<f32> = s
        .split_whitespace()
        .filter_map(|t| t.parse().ok())
        .collect();
    if v.len() != 12 {
        return Mat4::IDENTITY;
    }
    Mat4::from_cols_array(&[
        v[0], v[1], v[2], 0.0, v[3], v[4], v[5], 0.0, v[6], v[7], v[8], 0.0, v[9], v[10], v[11],
        1.0,
    ])
}

fn parse_hex_color(s: &str) -> Option<[u8; 4]> {
    let h = s.trim_start_matches('#');
    let b = |i: usize| u8::from_str_radix(h.get(i..i + 2)?, 16).ok();
    Some([b(0)?, b(2)?, b(4)?, if h.len() >= 8 { b(6)? } else { 255 }])
}

fn parse_3mf_model(xml: &str) -> Result<TmfFile> {
    use quick_xml::events::Event;
    let mut reader = quick_xml::Reader::from_str(xml);
    let mut out = TmfFile {
        unit_mm: 1.0,
        ..Default::default()
    };
    let mut materials: HashMap<String, Vec<[u8; 4]>> = HashMap::new();
    let mut cur_group: Option<String> = None;
    let mut cur: Option<(String, TmfObject)> = None;
    let mut first_tri_color: Option<(String, usize)> = None;
    loop {
        let ev = reader
            .read_event()
            .map_err(|e| anyhow!("XML 3MF invalide : {e}"))?;
        let (e, is_empty) = match &ev {
            Event::Start(e) => (e, false),
            Event::Empty(e) => (e, true),
            Event::End(e) => {
                match e.local_name().as_ref().as_bytes() {
                    b"object" => {
                        if let Some((id, mut o)) = cur.take() {
                            if o.color.is_none()
                                && let Some((pid, pi)) = first_tri_color.take()
                            {
                                o.color = materials.get(&pid).and_then(|m| m.get(pi)).copied();
                            }
                            out.objects.insert(id, o);
                        }
                        first_tri_color = None;
                    }
                    b"basematerials" => cur_group = None,
                    _ => {}
                }
                continue;
            }
            Event::Eof => break,
            _ => continue,
        };
        // Chemin rapide, sans allocation, pour les millions de sommets et de triangles
        let tag = e.local_name();
        if tag.as_ref() == "vertex" {
            if let Some((_, o)) = &mut cur {
                let mut p = [0f32; 3];
                for a in e.attributes().flatten() {
                    let k = match a.key.local_name().as_ref() {
                        "x" => 0,
                        "y" => 1,
                        "z" => 2,
                        _ => continue,
                    };
                    p[k] = a.value.trim().parse().ok().unwrap_or(0.0);
                }
                o.positions.push(p);
            }
            continue;
        }
        // La couleur du premier triangle est lue par le chemin complet, les suivants ici
        if tag.as_ref() == "triangle" && first_tri_color.is_some() {
            if let Some((_, o)) = &mut cur {
                let mut t = [0u32; 3];
                for a in e.attributes().flatten() {
                    let k = match a.key.local_name().as_ref() {
                        "v1" => 0,
                        "v2" => 1,
                        "v3" => 2,
                        _ => continue,
                    };
                    t[k] = a.value.trim().parse().ok().unwrap_or(0);
                }
                o.indices.extend_from_slice(&t);
            }
            continue;
        }
        let mut attrs: HashMap<Vec<u8>, String> = HashMap::new();
        for a in e.attributes().flatten() {
            let key = a.key.local_name().as_ref().as_bytes().to_vec();
            let full = a.key.as_ref().as_bytes().to_vec();
            let val = a
                .normalized_value(quick_xml::XmlVersion::Implicit1_0)
                .map(|v| v.into_owned())
                .unwrap_or_default();
            // « p:path » (extension production) est gardé sous le nom « path »
            if full.ends_with(b":path") || key == b"path" {
                attrs.insert(b"path".to_vec(), val);
            } else {
                attrs.insert(key, val);
            }
        }
        let get = |k: &[u8]| attrs.get(k).map(|s| s.as_str());
        let f = |k: &[u8]| get(k).and_then(|s| s.parse::<f32>().ok()).unwrap_or(0.0);
        match e.local_name().as_ref().as_bytes() {
            b"model" => {
                out.unit_mm = match get(b"unit").unwrap_or("millimeter") {
                    "micron" => 0.001,
                    "centimeter" => 10.0,
                    "inch" => 25.4,
                    "foot" => 304.8,
                    "meter" => 1000.0,
                    _ => 1.0,
                };
            }
            b"basematerials" => {
                if let Some(id) = get(b"id") {
                    cur_group = Some(id.to_string());
                    materials.entry(id.to_string()).or_default();
                }
                if is_empty {
                    cur_group = None;
                }
            }
            b"base" => {
                if let (Some(g), Some(c)) =
                    (&cur_group, get(b"displaycolor").and_then(parse_hex_color))
                {
                    materials.entry(g.clone()).or_default().push(c);
                }
            }
            b"object" => {
                let mut o = TmfObject::default();
                if let (Some(pid), Some(pi)) = (
                    get(b"pid"),
                    get(b"pindex").and_then(|s| s.parse::<usize>().ok()),
                ) {
                    o.color = materials.get(pid).and_then(|m| m.get(pi)).copied();
                }
                cur = Some((get(b"id").unwrap_or("").to_string(), o));
                first_tri_color = None;
                if is_empty && let Some((id, o)) = cur.take() {
                    out.objects.insert(id, o);
                }
            }
            b"vertex" => {
                if let Some((_, o)) = &mut cur {
                    o.positions.push([f(b"x"), f(b"y"), f(b"z")]);
                }
            }
            b"triangle" => {
                if let Some((_, o)) = &mut cur {
                    let i = |k: &[u8]| get(k).and_then(|s| s.parse::<u32>().ok()).unwrap_or(0);
                    o.indices.extend_from_slice(&[i(b"v1"), i(b"v2"), i(b"v3")]);
                    if first_tri_color.is_none() {
                        first_tri_color = Some(
                            match (get(b"pid"), get(b"p1").and_then(|s| s.parse().ok())) {
                                (Some(pid), Some(p1)) => (pid.to_string(), p1),
                                _ => (String::new(), usize::MAX),
                            },
                        );
                    }
                }
            }
            b"component" => {
                if let Some((_, o)) = &mut cur {
                    o.components.push((
                        get(b"path").map(str::to_string),
                        get(b"objectid").unwrap_or("").to_string(),
                        get(b"transform")
                            .map(parse_3mf_transform)
                            .unwrap_or(Mat4::IDENTITY),
                    ));
                }
            }
            b"item" => out.items.push((
                get(b"path").map(str::to_string),
                get(b"objectid").unwrap_or("").to_string(),
                get(b"transform")
                    .map(parse_3mf_transform)
                    .unwrap_or(Mat4::IDENTITY),
            )),
            _ => {}
        }
    }
    Ok(out)
}

// ---------------------------------------------------------------- OFF

fn load_off(text: &str) -> Result<Mesh> {
    let mut lines = text
        .lines()
        .map(|l| l.split('#').next().unwrap_or("").trim())
        .filter(|l| !l.is_empty());
    let first = lines.next().ok_or_else(|| anyhow!("Fichier OFF vide"))?;
    let counts_line = if first.ends_with("OFF") {
        lines.next().ok_or_else(|| anyhow!("OFF tronqué"))?
    } else {
        first.trim_start_matches("OFF").trim()
    };
    let c: Vec<usize> = counts_line
        .split_whitespace()
        .filter_map(|t| t.parse().ok())
        .collect();
    if c.len() < 2 {
        bail!("En-tête OFF invalide");
    }
    let mut pos = Vec::with_capacity(c[0]);
    let mut col = Vec::new();
    for _ in 0..c[0] {
        let v: Vec<f32> = lines
            .next()
            .ok_or_else(|| anyhow!("OFF tronqué"))?
            .split_whitespace()
            .filter_map(|t| t.parse().ok())
            .collect();
        if v.len() < 3 {
            bail!("Sommet OFF invalide");
        }
        pos.push([v[0], v[1], v[2]]);
    }
    let mut idx = Vec::new();
    for _ in 0..c[1] {
        let Some(l) = lines.next() else { break };
        let v: Vec<f32> = l
            .split_whitespace()
            .filter_map(|t| t.parse().ok())
            .collect();
        let n = v.first().copied().unwrap_or(0.0) as usize;
        if v.len() < n + 1 || n < 3 {
            continue;
        }
        let f: Vec<u32> = v[1..=n].iter().map(|x| *x as u32).collect();
        push_polygon(&pos, &f, &mut idx);
        if v.len() >= n + 4 {
            let s = if v[n + 1..n + 4].iter().any(|x| *x > 1.0) {
                1.0
            } else {
                255.0
            };
            let cc = [
                (v[n + 1] * s) as u8,
                (v[n + 2] * s) as u8,
                (v[n + 3] * s) as u8,
                255,
            ];
            col.push((f.clone(), cc));
        }
    }
    let mut m = Mesh::default();
    let color = if col.is_empty() {
        PartColor::None
    } else {
        let mut vc = vec![crate::mesh::DEFAULT_COLOR; pos.len()];
        for (f, c) in col {
            for i in f {
                if let Some(v) = vc.get_mut(i as usize) {
                    *v = c;
                }
            }
        }
        PartColor::PerVertex(vc)
    };
    m.append(&pos, None, color, &idx);
    Ok(m)
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// Dossier d'essai vide, propre à chaque test.
    fn folder(name: &str) -> std::path::PathBuf {
        let dir = std::env::temp_dir().join(format!("orbite-import-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    fn open(dir: &Path, name: &str, data: impl AsRef<[u8]>) -> Result<Model> {
        std::fs::write(dir.join(name), data).unwrap();
        load(&dir.join(name))
    }

    /// Triangles d'un polygone plat, avec la somme de leurs aires (négatives si à l'envers).
    fn cut(p: &[[f32; 2]]) -> (Vec<[u32; 3]>, Vec<f64>) {
        let pos: Vec<[f32; 3]> = p.iter().map(|c| [c[0], c[1], 7.0]).collect();
        let f: Vec<u32> = (0..p.len() as u32).collect();
        let mut out = Vec::new();
        push_polygon(&pos, &f, &mut out);
        let at = |i: u32| p[i as usize].map(f64::from);
        let tris = out.as_chunks::<3>().0.to_vec();
        let areas = tris.iter().map(|t| turn(at(t[0]), at(t[1]), at(t[2])) / 2.0).collect();
        (tris, areas)
    }

    const U: [[f32; 2]; 8] = [[0., 0.], [30., 0.], [30., 30.], [20., 30.], [20., 10.], [10., 10.], [10., 30.], [0., 30.]];

    #[test]
    fn hollow_faces_are_cut_inside_their_outline() {
        // Un U depuis chacun de ses sommets
        for start in 0..U.len() {
            let mut p = U;
            p.rotate_left(start);
            let (tris, areas) = cut(&p);
            assert_eq!(tris.len(), 6);
            assert!(areas.iter().all(|&a| a > 0.0), "{start} : {areas:?}");
            assert!((areas.iter().sum::<f64>() - 700.0).abs() < 1e-6, "{start} : {areas:?}");
        }
        // Quad en pointe de flèche : deux triangles à l'endroit, quel que soit le départ
        for start in 0..4 {
            let mut p = [[0., 0.], [10., 5.], [0., 10.], [3., 5.]];
            p.rotate_left(start);
            let (tris, areas) = cut(&p);
            assert_eq!(tris.len(), 2);
            assert!(areas.iter().all(|&a| a > 0.0), "{start} : {areas:?}");
            assert_eq!((tris[0][0], tris[0][2]), (tris[1][0], tris[1][1]), "toujours un éventail");
        }
        // Un milieu d'arête : aucun triangle plat
        let (_, areas) = cut(&[[0., 0.], [5., 0.], [10., 0.], [10., 10.], [0., 10.]]);
        assert!(areas.iter().all(|&a| a > 1.0), "{areas:?}");
        // Un trou carré relié au bord par un pont (deux sommets posés au même endroit)
        let ring = [
            [0., 0.], [30., 0.], [30., 30.], [0., 30.], [0., 0.],
            [10., 10.], [10., 20.], [20., 20.], [20., 10.], [10., 10.],
        ];
        let (tris, areas) = cut(&ring);
        assert_eq!(tris.len(), 8);
        assert!(areas.iter().all(|&a| a >= 0.0), "{areas:?}");
        assert!((areas.iter().sum::<f64>() - 800.0).abs() < 1e-6, "{areas:?}");
    }

    #[test]
    fn ordinary_faces_keep_the_same_triangles() {
        let hexagon: Vec<[f32; 2]> = (0..6).map(|k| (k as f32).to_radians() * 60.0).map(|a| [a.cos(), a.sin()]).collect();
        assert_eq!(cut(&hexagon).0, [[0, 1, 2], [0, 2, 3], [0, 3, 4], [0, 4, 5]]);
        assert_eq!(cut(&[[0., 0.], [2., 0.], [2., 1.], [0., 1.]]).0, [[0, 1, 2], [0, 2, 3]]);
        // Sommet absent, ou face sans surface : rien ne plante, le compte reste juste
        let mut out = Vec::new();
        push_polygon(&[[0.0; 3]; 4], &[0, 1, 2, 3, 9], &mut out);
        push_polygon(&[[0.0; 3]; 5], &[0, 1, 2, 3, 4], &mut out);
        assert_eq!(out.len(), 18);
    }

    /// La pièce en U de 10 mm de haut : (sommets, faces).
    fn u_part() -> (Vec<[f32; 3]>, Vec<Vec<usize>>) {
        let n = U.len();
        let points = [0.0, 10.0].iter().flat_map(|&z| U.iter().map(move |p| [p[0], p[1], z])).collect();
        let mut faces = vec![(0..n).rev().collect::<Vec<_>>(), (n..2 * n).collect()];
        faces.extend((0..n).map(|k| vec![k, (k + 1) % n, (k + 1) % n + n, k + n]));
        (points, faces)
    }

    #[test]
    fn a_hollow_part_stays_healthy_in_every_format() {
        let dir = folder("creux");
        let (points, faces) = u_part();
        let xyz: String = points.iter().map(|p| format!("{} {} {}\n", p[0], p[1], p[2])).collect();
        let row = |f: &Vec<usize>| f.iter().map(|i| i.to_string()).collect::<Vec<_>>();
        let rows: String = faces.iter().map(|f| format!("{} {}\n", f.len(), row(f).join(" "))).collect();
        let obj: String = points.iter().map(|p| format!("v {} {} {}\n", p[0], p[1], p[2]))
            .chain(faces.iter().map(|f| format!("f {}\n", f.iter().map(|i| (i + 1).to_string()).collect::<Vec<_>>().join(" "))))
            .collect();
        let ply = format!("ply\nformat ascii 1.0\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\nelement face {}\nproperty list uchar int vertex_indices\nend_header\n{xyz}{rows}", points.len(), faces.len());
        let off = format!("OFF\n{} {} 0\n{xyz}{rows}", points.len(), faces.len());
        let usda = |more: &str| format!(
            "#usda 1.0\n(\n    metersPerUnit = 0.001\n    upAxis = \"Z\"\n)\ndef Mesh \"U\"\n{{\n    point3f[] points = [{}]\n    int[] faceVertexCounts = [{}]\n    int[] faceVertexIndices = [{}]\n{more}}}\n",
            points.iter().map(|p| format!("({}, {}, {})", p[0], p[1], p[2])).collect::<Vec<_>>().join(", "),
            faces.iter().map(|f| f.len().to_string()).collect::<Vec<_>>().join(", "),
            faces.iter().flat_map(row).collect::<Vec<_>>().join(", "),
        );
        for (name, text) in [("u.obj", obj), ("u.ply", ply), ("u.off", off), ("u.usda", usda(""))] {
            let model = open(&dir, name, text).unwrap();
            let report = crate::repair::check(&model.mesh);
            assert!(report.printable(), "{name} : {report:?}");
            assert_eq!(model.mesh.triangle_count(), 28, "{name}");
        }
        // Faces notées dans l'autre sens : retournées à la lecture, triangle par triangle
        let turned = open(&dir, "gauche.usda", usda("    uniform token orientation = \"leftHanded\"\n")).unwrap();
        let right = load(&dir.join("u.usda")).unwrap();
        for (a, b) in turned.mesh.indices.as_chunks::<3>().0.iter().zip(right.mesh.indices.as_chunks::<3>().0) {
            assert_eq!(*a, [b[0], b[2], b[1]]);
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    const TRIANGLE: &str = "facet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 10 0 0\nvertex 0 10 0\nendloop\nendfacet\n";

    /// « é » enregistré sur un seul octet, comme le faisaient les anciens logiciels.
    fn latin1(text: &str) -> Vec<u8> {
        text.chars().map(|c| c as u8).collect()
    }

    #[test]
    fn old_accents_are_read() {
        let dir = folder("accents");
        let stl = format!("solid pièce\n{TRIANGLE}endsolid pièce\n");
        for (name, data) in [("ancien.stl", latin1(&stl)), ("recent.stl", stl.clone().into_bytes()), ("majuscules.stl", stl.to_ascii_uppercase().into_bytes())] {
            assert_eq!(open(&dir, name, data).unwrap().mesh.triangle_count(), 1, "{name}");
        }
        let ply = "ply\nformat ascii 1.0\ncomment pièce\nelement vertex 3\nproperty float x\nproperty float y\nproperty float z\nelement face 1\nproperty list uchar int vertex_indices\nend_header\n0 0 0\n10 0 0\n0 10 0\n3 0 1 2\n";
        assert_eq!(open(&dir, "ancien.ply", latin1(ply)).unwrap().mesh.triangle_count(), 1);

        // Les couleurs suivent : le nom accentué relie l'OBJ à son fichier de matières
        std::fs::write(dir.join("matières.mtl"), latin1("newmtl doré\nKd 1 0 0\n")).unwrap();
        let obj = "# pièce\nmtllib matières.mtl\nv 0 0 0\nv 10 0 0\nv 0 10 0\nusemtl doré\nf 1 2 3\n";
        let old = open(&dir, "ancien.obj", latin1(obj)).unwrap();
        assert_eq!(old.mesh.triangle_count(), 1);
        std::fs::write(dir.join("matières.mtl"), "newmtl doré\nKd 1 0 0\n").unwrap();
        let new = open(&dir, "recent.obj", obj).unwrap();
        assert_eq!(old.mesh.colors, new.mesh.colors);
        assert_eq!(new.mesh.colors.unwrap()[0], [255, 0, 0, 255]);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn binary_stl_named_solid_is_not_text() {
        let dir = folder("solid");
        let mut data = b"solid export".to_vec();
        data.resize(80, b' ');
        data.extend(1u32.to_le_bytes());
        for c in [0., 0., 1., 0., 0., 0., 10., 0., 0., 0., 10., 0.0f32] {
            data.extend(c.to_le_bytes());
        }
        data.extend([0, 0]);
        for extra in [0, 2, 40] {
            let mut data = data.clone();
            data.resize(data.len() + extra, 0);
            assert_eq!(open(&dir, "piece.stl", data).unwrap().mesh.triangle_count(), 1, "{extra} octets en trop");
        }
        assert!(open(&dir, "vide.stl", "solid vide\nendsolid vide\n").is_err());
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Ce glTF désigne des sommets qui n'existent pas : la bibliothèque de lecture plante dessus.
    pub(crate) const CRASHING_GLTF: &str = r#"{"asset":{"version":"2.0"},"meshes":[{"primitives":[{"attributes":{"POSITION":9}}]}]}"#;

    #[test]
    fn a_crash_while_reading_is_an_error() {
        let dir = folder("plantage");
        std::fs::write(dir.join("a.gltf"), CRASHING_GLTF).unwrap();
        assert!(std::panic::catch_unwind(|| read(&dir.join("a.gltf"))).is_err(), "ce fichier ne fait plus planter la lecture : en trouver un autre");
        let error = load(&dir.join("a.gltf")).err().unwrap().to_string();
        assert!(error.contains("abîmé"), "{error}");
        let _ = std::fs::remove_dir_all(&dir);
    }
}
