//! Écriture des formats 3D : STL (binaire/ASCII), OBJ, GLB, FBX, PLY, 3MF, USDZ, OFF.
//! OBJ, FBX, PLY et OFF gardent les quads ; les autres formats sont triangulés.

mod fbx;

use crate::mesh::{Mesh, Part, UpAxis};
use anyhow::{Context, Result};
use std::collections::HashSet;
use std::fmt::Write as _;
use std::fs::File;
use std::io::{BufWriter, Read, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, Ordering};

#[derive(Clone, Copy, PartialEq, Eq, Debug, serde::Serialize, serde::Deserialize)]
pub enum Format {
    StlBinary,
    StlAscii,
    Obj,
    Glb,
    Fbx,
    Ply,
    ThreeMf,
    Usdz,
    Off,
}

impl Format {
    pub const ALL: [Format; 9] = [
        Format::StlBinary,
        Format::ThreeMf,
        Format::Obj,
        Format::Glb,
        Format::Fbx,
        Format::Usdz,
        Format::Ply,
        Format::StlAscii,
        Format::Off,
    ];

    /// Format d'un fichier à écrire, d'après son extension.
    pub fn for_path(path: &Path, ascii: bool) -> Option<Format> {
        let ext = path.extension()?.to_str()?.to_ascii_lowercase();
        Some(match ext.as_str() {
            "stl" if ascii => Format::StlAscii,
            "stl" => Format::StlBinary,
            "obj" => Format::Obj,
            "glb" => Format::Glb,
            "fbx" => Format::Fbx,
            "ply" => Format::Ply,
            "3mf" => Format::ThreeMf,
            "usdz" => Format::Usdz,
            "off" => Format::Off,
            _ => return None,
        })
    }

    pub fn label(self) -> &'static str {
        match self {
            Format::StlBinary => "STL binaire",
            Format::StlAscii => "STL texte (ASCII)",
            Format::Obj => "OBJ",
            Format::Glb => "GLB (glTF binaire)",
            Format::Fbx => "FBX binaire",
            Format::Ply => "PLY binaire",
            Format::ThreeMf => "3MF",
            Format::Usdz => "USDZ",
            Format::Off => "OFF",
        }
    }

    pub fn hint(self) -> &'static str {
        match self {
            Format::StlBinary => "Impression 3D, compact",
            Format::StlAscii => "Lisible, volumineux",
            Format::Obj => "Universel, textures (.mtl)",
            Format::Glb => "Web, Blender, textures",
            Format::Fbx => "Blender, moteurs 3D, textures intégrées",
            Format::Ply => "Scan 3D, couleurs (textures cuites)",
            Format::ThreeMf => "Trancheurs modernes",
            Format::Usdz => "Apple, réalité augmentée, textures",
            Format::Off => "Format géométrique simple",
        }
    }

    pub fn ext(self) -> &'static str {
        match self {
            Format::StlBinary | Format::StlAscii => "stl",
            Format::Obj => "obj",
            Format::Glb => "glb",
            Format::Fbx => "fbx",
            Format::Ply => "ply",
            Format::ThreeMf => "3mf",
            Format::Usdz => "usdz",
            Format::Off => "off",
        }
    }

    /// Axe vertical attendu par le format (None : on garde celui du fichier).
    fn up(self) -> Option<UpAxis> {
        match self {
            Format::StlBinary | Format::StlAscii | Format::ThreeMf => Some(UpAxis::Z),
            Format::Obj | Format::Glb | Format::Fbx | Format::Usdz => Some(UpAxis::Y),
            Format::Ply | Format::Off => None,
        }
    }
}

/// `unit_mm` : millimètres par unité du maillage source.
pub fn save(mesh: &Mesh, up: UpAxis, unit_mm: f32, format: Format, path: &Path) -> Result<()> {
    // Les formats sont en millimètres, sauf le glTF en mètres. Convertir les coordonnées du GLB
    // les arrondirait (jusqu'à 2 pas de flottant, assez pour retourner une face très fine) :
    // elles restent telles quelles et l'échelle est posée sur son nœud.
    let scale = if format == Format::Glb { 1.0 } else { unit_mm };
    let mesh = mesh.transformed(up, format.up().unwrap_or(up), scale);
    let mesh = &*mesh;
    // Fichiers écrits à côté d'un OBJ (matières, images), mis en place juste avant lui.
    let mut beside = Vec::new();
    let mut draft = Draft::new(path)?;
    let mut w = BufWriter::with_capacity(1 << 20, &mut draft.file);
    match format {
        Format::StlBinary => stl_binary(mesh, &mut w)?,
        Format::StlAscii => stl_ascii(mesh, &mut w)?,
        Format::Obj => beside = obj(mesh, &mut w, path)?,
        Format::Glb => glb(mesh, f64::from(unit_mm) / 1000.0, &mut w)?,
        Format::Fbx => fbx::save(mesh, &mut w, path)?,
        Format::Ply => ply(mesh, &mut w)?,
        Format::ThreeMf => three_mf(mesh, &mut w)?,
        Format::Usdz => usdz(mesh, &mut w)?,
        Format::Off => off(mesh, &mut w)?,
    }
    w.flush()?;
    drop(w);
    for file in beside {
        file.finish()?;
    }
    draft.finish()
}

/// Écrit un fichier d'un coup : l'ancien reste entier si l'écriture échoue.
pub fn write_file(path: &Path, bytes: &[u8]) -> Result<()> {
    let mut draft = Draft::new(path)?;
    draft.file.write_all(bytes)?;
    draft.finish()
}

/// Fichier en cours d'écriture, à côté de sa destination. Il ne la remplace qu'une fois complet :
/// disque plein ou coupure, l'ancien fichier est toujours là.
struct Draft {
    file: File,
    /// Vide une fois le fichier en place.
    temporary: Option<PathBuf>,
    path: PathBuf,
}

impl Draft {
    fn new(path: &Path) -> Result<Draft> {
        static COUNT: AtomicU32 = AtomicU32::new(0);
        let mut name = path.file_name().context("nom de fichier manquant")?.to_owned();
        name.push(format!(".orbite-{}-{}.tmp", std::process::id(), COUNT.fetch_add(1, Ordering::Relaxed)));
        let temporary = path.with_file_name(name);
        let file = File::create_new(&temporary)?;
        Ok(Draft { file, temporary: Some(temporary), path: path.to_owned() })
    }

    fn finish(mut self) -> Result<()> {
        // Les données d'abord sur le disque : le nom ne doit jamais désigner un fichier vide.
        self.file.sync_all()?;
        if let Some(temporary) = &self.temporary {
            std::fs::rename(temporary, &self.path)?;
        }
        self.temporary = None;
        Ok(())
    }
}

impl Drop for Draft {
    fn drop(&mut self) {
        if let Some(temporary) = &self.temporary {
            let _ = std::fs::remove_file(temporary);
        }
    }
}

fn face_normal(m: &Mesh, t: &[u32]) -> [f32; 3] {
    let p = |i: u32| glam::Vec3::from(m.positions[i as usize]);
    (p(t[1]) - p(t[0]))
        .cross(p(t[2]) - p(t[0]))
        .normalize_or_zero()
        .into()
}

fn stl_binary(m: &Mesh, w: &mut impl Write) -> Result<()> {
    let mut header = [0u8; 80];
    let tag = b"Orbite - visualiseur 3D";
    header[..tag.len()].copy_from_slice(tag);
    w.write_all(&header)?;
    w.write_all(&(m.triangle_count() as u32).to_le_bytes())?;
    let mut buf = [0u8; 50];
    for t in m.indices.as_chunks::<3>().0 {
        let n = face_normal(m, t);
        let mut o = 0;
        for v in std::iter::once(n).chain(t.iter().map(|&i| m.positions[i as usize])) {
            for c in v {
                buf[o..o + 4].copy_from_slice(&c.to_le_bytes());
                o += 4;
            }
        }
        w.write_all(&buf)?;
    }
    Ok(())
}

fn stl_ascii(m: &Mesh, w: &mut impl Write) -> Result<()> {
    writeln!(w, "solid orbite")?;
    for t in m.indices.as_chunks::<3>().0 {
        let n = face_normal(m, t);
        writeln!(
            w,
            "  facet normal {:e} {:e} {:e}\n    outer loop",
            n[0], n[1], n[2]
        )?;
        for &i in t {
            let p = m.positions[i as usize];
            writeln!(w, "      vertex {:e} {:e} {:e}", p[0], p[1], p[2])?;
        }
        writeln!(w, "    endloop\n  endfacet")?;
    }
    writeln!(w, "endsolid orbite")?;
    Ok(())
}

/// Parties du maillage (une seule si l'import n'en a pas défini).
fn parts(m: &Mesh) -> Vec<Part> {
    if m.parts.is_empty() {
        vec![Part {
            first: 0,
            count: m.indices.len() as u32,
            texture: None,
        }]
    } else {
        m.parts.clone()
    }
}

fn textured(m: &Mesh) -> bool {
    m.uvs.is_some() && m.parts.iter().any(|p| p.texture.is_some())
}

const OBJ_HEADER: &str = "# Exporté par Orbite";

/// Fichiers qu'un OBJ d'Orbite, sur le point d'être remplacé, a écrits à côté de lui : son `.mtl`
/// et ses images (en minuscules). Eux seuls peuvent être remplacés avec lui.
fn own_companions(path: &Path) -> HashSet<String> {
    let read = |p: &Path| {
        let mut start = Vec::new();
        File::open(p).ok()?.take(1 << 20).read_to_end(&mut start).ok()?;
        let text = String::from_utf8_lossy(&start).into_owned();
        text.starts_with(OBJ_HEADER).then_some(text)
    };
    let after = |text: &str, key: &str| -> Vec<String> { text.lines().filter_map(|l| Some(l.strip_prefix(key)?.trim().to_owned())).collect() };
    let mut own = HashSet::new();
    let Some(name) = read(path).and_then(|obj| after(&obj, "mtllib ").into_iter().next()) else { return own };
    if let Some(mtl) = read(&path.with_file_name(&name)) {
        own.extend(after(&mtl, "map_Kd ").iter().map(|n| n.to_lowercase()));
        own.insert(name.to_lowercase());
    }
    own
}

/// Nom de base du `.mtl` et des images : celui de l'OBJ, ou « nom-2 », « nom-3 »… si un fichier
/// qui n'est pas à lui porte déjà un de ces noms.
fn companion_stem(path: &Path, extensions: &[&str]) -> String {
    let stem = path.file_stem().unwrap_or_default().to_string_lossy();
    let own = own_companions(path);
    let free = |name: String| own.contains(&name.to_lowercase()) || !path.with_file_name(name).exists();
    let mut n = 1;
    loop {
        let s = if n == 1 { stem.to_string() } else { format!("{stem}-{n}") };
        if free(format!("{s}.mtl")) && extensions.iter().enumerate().all(|(k, ext)| free(format!("{s}_texture{k}.{ext}"))) {
            return s;
        }
        n += 1;
    }
}

/// Renvoie les fichiers à mettre en place à côté de l'OBJ.
fn obj(m: &Mesh, w: &mut impl Write, path: &Path) -> Result<Vec<Draft>> {
    let mut beside = Vec::new();
    writeln!(w, "{OBJ_HEADER}")?;
    // Avec des textures : fichier .mtl et images écrits à côté
    let tex = textured(m);
    if tex {
        let images = m.textures.iter().map(|t| t.file_bytes()).collect::<Result<Vec<_>>>()?;
        let stem = companion_stem(path, &images.iter().map(|(_, ext)| *ext).collect::<Vec<_>>());
        let mut add = |name: &str, bytes: &[u8]| -> Result<()> {
            let mut draft = Draft::new(&path.with_file_name(name))?;
            draft.file.write_all(bytes)?;
            beside.push(draft);
            Ok(())
        };
        let mut mtl = format!("{OBJ_HEADER}\n");
        mtl += "newmtl sans_texture\nKd 1 1 1\n";
        for (k, (bytes, ext)) in images.iter().enumerate() {
            let name = format!("{stem}_texture{k}.{ext}");
            add(&name, bytes)?;
            writeln!(mtl, "\nnewmtl texture{k}\nKd 1 1 1\nmap_Kd {name}")?;
        }
        let mtl_name = format!("{stem}.mtl");
        add(&mtl_name, mtl.as_bytes())?;
        writeln!(w, "mtllib {mtl_name}")?;
    }
    let mut line = String::with_capacity(96);
    for (i, p) in m.positions.iter().enumerate() {
        line.clear();
        write!(line, "v {} {} {}", p[0], p[1], p[2])?;
        if let Some(c) = &m.colors {
            let c = c[i];
            write!(
                line,
                " {:.4} {:.4} {:.4}",
                c[0] as f32 / 255.0,
                c[1] as f32 / 255.0,
                c[2] as f32 / 255.0
            )?;
        }
        line.push('\n');
        w.write_all(line.as_bytes())?;
    }
    if tex && let Some(uvs) = &m.uvs {
        for uv in uvs {
            // L'OBJ a son origine en bas à gauche
            writeln!(w, "vt {} {}", uv[0], 1.0 - uv[1])?;
        }
    }
    for n in &m.normals {
        writeln!(w, "vn {:.5} {:.5} {:.5}", n[0], n[1], n[2])?;
    }
    for p in parts(m) {
        if tex {
            match p.texture {
                Some(k) => writeln!(w, "usemtl texture{k}")?,
                None => writeln!(w, "usemtl sans_texture")?,
            }
        }
        let tris = p.first as usize / 3..(p.first + p.count) as usize / 3;
        for poly in m.polygons().filter(|q| tris.contains(&q.tri)) {
            line.clear();
            line.push('f');
            for &i in poly.verts() {
                let a = i + 1;
                if tex {
                    write!(line, " {a}/{a}/{a}")?;
                } else {
                    write!(line, " {a}//{a}")?;
                }
            }
            line.push('\n');
            w.write_all(line.as_bytes())?;
        }
    }
    Ok(beside)
}

fn srgb_to_linear(c: u8) -> u16 {
    let c = f32::from(c) / 255.0;
    let linear = if c <= 0.040_45 { c / 12.92 } else { ((c + 0.055) / 1.055).powf(2.4) };
    (linear * 65535.0).round() as u16
}

fn ply(m: &Mesh, w: &mut impl Write) -> Result<()> {
    let baked = m.baked_colors();
    let colors = baked.as_ref();
    let mut h = String::new();
    h += "ply\nformat binary_little_endian 1.0\ncomment Exporte par Orbite\n";
    writeln!(h, "element vertex {}", m.positions.len())?;
    h += "property float x\nproperty float y\nproperty float z\n";
    h += "property float nx\nproperty float ny\nproperty float nz\n";
    if colors.is_some() {
        h += "property uchar red\nproperty uchar green\nproperty uchar blue\n";
    }
    writeln!(h, "element face {}", m.polygon_count())?;
    h += "property list uchar int vertex_indices\nend_header\n";
    w.write_all(h.as_bytes())?;
    for (i, (p, n)) in m.positions.iter().zip(&m.normals).enumerate() {
        w.write_all(bytemuck::cast_slice(p))?;
        w.write_all(bytemuck::cast_slice(n))?;
        if let Some(c) = colors {
            w.write_all(&c[i][..3])?;
        }
    }
    for poly in m.polygons() {
        let v = poly.verts();
        w.write_all(&[v.len() as u8])?;
        w.write_all(bytemuck::cast_slice(v))?;
    }
    Ok(())
}

fn off(m: &Mesh, w: &mut impl Write) -> Result<()> {
    writeln!(w, "OFF\n{} {} 0", m.positions.len(), m.polygon_count())?;
    for p in &m.positions {
        writeln!(w, "{} {} {}", p[0], p[1], p[2])?;
    }
    for poly in m.polygons() {
        let v = poly.verts();
        write!(w, "{}", v.len())?;
        for i in v {
            write!(w, " {i}")?;
        }
        writeln!(w)?;
    }
    Ok(())
}

/// `meters` : mètres par unité du maillage, porté par le nœud.
fn glb(m: &Mesh, meters: f64, w: &mut impl Write) -> Result<()> {
    use serde_json::json;
    let s = m.stats();
    let nv = m.positions.len();
    let tex = textured(m);
    let mut bin: Vec<u8> = Vec::with_capacity(nv * 32 + m.indices.len() * 4);
    let mut views = Vec::new();
    // Ajoute un bloc au tampon binaire (aligné sur 4 octets) et renvoie sa vue
    let mut push = |bin: &mut Vec<u8>, data: &[u8], target: Option<u32>| {
        while !bin.len().is_multiple_of(4) {
            bin.push(0);
        }
        let mut v = json!({"buffer":0,"byteOffset":bin.len(),"byteLength":data.len()});
        if let Some(t) = target {
            v["target"] = json!(t);
        }
        bin.extend_from_slice(data);
        views.push(v);
        views.len() - 1
    };
    let mut accessors = Vec::new();
    let v = push(&mut bin, bytemuck::cast_slice(&m.positions), Some(34962));
    accessors.push(json!({"bufferView":v,"componentType":5126,"count":nv,"type":"VEC3",
        "min":[s.min.x,s.min.y,s.min.z],"max":[s.max.x,s.max.y,s.max.z]}));
    let v = push(&mut bin, bytemuck::cast_slice(&m.normals), Some(34962));
    accessors.push(json!({"bufferView":v,"componentType":5126,"count":nv,"type":"VEC3"}));
    let mut attributes = json!({"POSITION":0,"NORMAL":1});
    if let Some(c) = &m.colors {
        // Les couleurs sont gardées en sRGB, le glTF les veut linéaires ; 16 bits pour ne pas perdre les sombres.
        let linear: Vec<[u16; 4]> = c.iter().map(|&[r, g, b, a]| [srgb_to_linear(r), srgb_to_linear(g), srgb_to_linear(b), u16::from(a) * 257]).collect();
        let v = push(&mut bin, bytemuck::cast_slice(&linear), Some(34962));
        accessors.push(json!({"bufferView":v,"componentType":5123,"normalized":true,"count":nv,"type":"VEC4"}));
        attributes["COLOR_0"] = json!(accessors.len() - 1);
    }
    if tex && let Some(uvs) = &m.uvs {
        let v = push(&mut bin, bytemuck::cast_slice(uvs), Some(34962));
        accessors.push(json!({"bufferView":v,"componentType":5126,"count":nv,"type":"VEC2"}));
        attributes["TEXCOORD_0"] = json!(accessors.len() - 1);
    }
    // Tous les indices dans une vue, un accesseur par partie
    let iv = push(&mut bin, bytemuck::cast_slice(&m.indices), Some(34963));
    let mut primitives = Vec::new();
    for p in parts(m) {
        accessors.push(json!({"bufferView":iv,"byteOffset":p.first as usize * 4,
            "componentType":5125,"count":p.count,"type":"SCALAR"}));
        let material = match p.texture {
            Some(k) if tex => k + 1,
            _ => 0,
        };
        primitives.push(json!({"attributes":attributes,"indices":accessors.len()-1,"material":material}));
    }
    let pbr = |extra: Option<usize>| {
        let mut p = json!({"baseColorFactor":[1,1,1,1],"metallicFactor":0.0,"roughnessFactor":0.6});
        if let Some(k) = extra {
            p["baseColorTexture"] = json!({"index":k});
        }
        json!({"pbrMetallicRoughness":p})
    };
    let mut materials = vec![pbr(None)];
    let mut images = Vec::new();
    let mut textures = Vec::new();
    if tex {
        let mut add_texture = |t: &crate::mesh::Texture| -> Result<usize> {
            let (bytes, ext) = t.file_bytes()?;
            let v = push(&mut bin, &bytes, None);
            let mime = if ext == "jpg" { "image/jpeg" } else { "image/png" };
            let k = images.len();
            images.push(json!({"bufferView":v,"mimeType":mime}));
            textures.push(json!({"source":k,"sampler":0}));
            Ok(k)
        };
        for t in &m.textures {
            let mut material = pbr(Some(add_texture(t)?));
            if let Some(maps) = &t.pbr {
                let p = &mut material["pbrMetallicRoughness"];
                p["metallicFactor"] = json!(maps.metal);
                p["roughnessFactor"] = json!(maps.rough);
                if let Some(map) = &maps.metal_rough {
                    p["metallicRoughnessTexture"] = json!({"index":add_texture(map)?});
                }
                if let Some(map) = &maps.normal {
                    material["normalTexture"] = json!({"index":add_texture(map)?});
                }
            }
            materials.push(material);
        }
    }
    while !bin.len().is_multiple_of(4) {
        bin.push(0);
    }
    let mut node = json!({"mesh":0,"name":"Orbite"});
    if meters != 1.0 {
        node["scale"] = json!([meters, meters, meters]);
    }
    let mut json = json!({
        "asset": {"version":"2.0","generator":"Orbite"},
        "scene": 0,
        "scenes": [{"nodes":[0]}],
        "nodes": [node],
        "materials": materials,
        "meshes": [{"primitives":primitives}],
        "buffers": [{"byteLength":bin.len()}],
        "bufferViews": views,
        "accessors": accessors,
    });
    if tex {
        json["images"] = json!(images);
        json["textures"] = json!(textures);
        json["samplers"] = json!([{"magFilter":9729,"minFilter":9987,"wrapS":10497,"wrapT":10497}]);
    }
    let mut js = serde_json::to_vec(&json)?;
    while js.len() % 4 != 0 {
        js.push(b' ');
    }
    let total = 12 + 8 + js.len() + 8 + bin.len();
    w.write_all(b"glTF")?;
    w.write_all(&2u32.to_le_bytes())?;
    w.write_all(&(total as u32).to_le_bytes())?;
    w.write_all(&(js.len() as u32).to_le_bytes())?;
    w.write_all(b"JSON")?;
    w.write_all(&js)?;
    w.write_all(&(bin.len() as u32).to_le_bytes())?;
    w.write_all(b"BIN\0")?;
    w.write_all(&bin)?;
    Ok(())
}

fn three_mf(m: &Mesh, w: &mut (impl Write + std::io::Seek)) -> Result<()> {
    let mut zip = zip::ZipWriter::new(w);
    let opts = zip::write::SimpleFileOptions::default()
        .compression_method(zip::CompressionMethod::Deflated)
        .compression_level(Some(1));
    zip.start_file("[Content_Types].xml", opts)?;
    zip.write_all(
        br#"<?xml version="1.0" encoding="UTF-8"?>
<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
  <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
  <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>
</Types>"#,
    )?;
    zip.start_file("_rels/.rels", opts)?;
    zip.write_all(
        br#"<?xml version="1.0" encoding="UTF-8"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>
</Relationships>"#,
    )?;
    zip.start_file("3D/3dmodel.model", opts)?;
    // Les trancheurs lisent les indices : une couture de texture ne doit pas ouvrir la surface
    let mut weld = crate::mesh::Welder::with_capacity(m.triangle_count());
    for &i in &m.indices {
        weld.push(m.positions[i as usize]);
    }
    let mut s = String::with_capacity(weld.positions.len() * 48 + m.indices.len() * 12);
    s += r#"<?xml version="1.0" encoding="UTF-8"?>
<model unit="millimeter" xml:lang="fr-FR" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
 <metadata name="Application">Orbite</metadata>
 <resources>
  <object id="1" type="model">
   <mesh>
    <vertices>
"#;
    for p in &weld.positions {
        writeln!(
            s,
            "     <vertex x=\"{}\" y=\"{}\" z=\"{}\"/>",
            p[0], p[1], p[2]
        )?;
    }
    s += "    </vertices>\n    <triangles>\n";
    for t in weld.indices.as_chunks::<3>().0 {
        writeln!(
            s,
            "     <triangle v1=\"{}\" v2=\"{}\" v3=\"{}\"/>",
            t[0], t[1], t[2]
        )?;
    }
    s += "    </triangles>\n   </mesh>\n  </object>\n </resources>\n <build>\n  <item objectid=\"1\"/>\n </build>\n</model>\n";
    zip.write_all(s.as_bytes())?;
    zip.finish()?;
    Ok(())
}

/// USDZ : une couche USDA (en millimètres, Y vers le haut) et les images, dans une archive alignée.
fn usdz(m: &Mesh, w: &mut (impl Write + std::io::Seek)) -> Result<()> {
    let tex = textured(m);
    let parts = parts(m);
    let mut s = String::with_capacity(m.positions.len() * 80 + m.indices.len() * 8);
    s += "#usda 1.0\n(\n    defaultPrim = \"Orbite\"\n    metersPerUnit = 0.001\n    upAxis = \"Y\"\n)\n\n";
    s += "def Xform \"Orbite\" (\n    kind = \"component\"\n)\n{\n";
    s += "    def Mesh \"Modele\" (\n        prepend apiSchemas = [\"MaterialBindingAPI\"]\n    )\n    {\n";
    let list = |s: &mut String, items: &mut dyn Iterator<Item = String>| {
        let mut first = true;
        s.push('[');
        for it in items {
            if !first {
                s.push_str(", ");
            }
            first = false;
            s.push_str(&it);
        }
        s.push(']');
    };
    s += "        uniform token subdivisionScheme = \"none\"\n";
    s += "        point3f[] points = ";
    list(&mut s, &mut m.positions.iter().map(|p| format!("({}, {}, {})", p[0], p[1], p[2])));
    s += "\n        normal3f[] normals = ";
    list(&mut s, &mut m.normals.iter().map(|n| format!("({:.5}, {:.5}, {:.5})", n[0], n[1], n[2])));
    s += " (\n            interpolation = \"vertex\"\n        )\n";
    s += "        int[] faceVertexCounts = ";
    list(&mut s, &mut std::iter::repeat_n("3".to_string(), m.triangle_count()));
    s += "\n        int[] faceVertexIndices = ";
    list(&mut s, &mut m.indices.iter().map(|i| i.to_string()));
    s += "\n";
    if tex && let Some(uvs) = &m.uvs {
        s += "        texCoord2f[] primvars:st = ";
        // Le USD a son origine en bas à gauche
        list(&mut s, &mut uvs.iter().map(|u| format!("({}, {})", u[0], 1.0 - u[1])));
        s += " (\n            interpolation = \"vertex\"\n        )\n";
    }
    if let Some(c) = &m.colors {
        s += "        color3f[] primvars:displayColor = ";
        let lin = |v: u8| {
            let c = v as f32 / 255.0;
            if c <= 0.04045 { c / 12.92 } else { ((c + 0.055) / 1.055).powf(2.4) }
        };
        list(&mut s, &mut c.iter().map(|c| format!("({:.4}, {:.4}, {:.4})", lin(c[0]), lin(c[1]), lin(c[2]))));
        s += " (\n            interpolation = \"vertex\"\n        )\n";
    }
    let mat_name = |t: Option<usize>| match t {
        Some(k) if tex => format!("Texture{k}"),
        _ => "Couleur".to_string(),
    };
    if parts.len() == 1 {
        writeln!(s, "        rel material:binding = </Orbite/Materiaux/{}>", mat_name(parts[0].texture))?;
    } else {
        s += "        uniform token subsetFamily:materialBind:familyType = \"partition\"\n";
        for (i, p) in parts.iter().enumerate() {
            writeln!(
                s,
                "\n        def GeomSubset \"Partie{i}\" (\n            prepend apiSchemas = [\"MaterialBindingAPI\"]\n        )\n        {{\n            uniform token elementType = \"face\"\n            uniform token familyName = \"materialBind\""
            )?;
            s += "            int[] indices = ";
            list(&mut s, &mut (p.first / 3..(p.first + p.count) / 3).map(|f| f.to_string()));
            writeln!(s, "\n            rel material:binding = </Orbite/Materiaux/{}>\n        }}", mat_name(p.texture))?;
        }
    }
    s += "    }\n\n    def Scope \"Materiaux\"\n    {\n";
    // Matériau sans texture : couleur des sommets, sinon gris clair
    s += "        def Material \"Couleur\"\n        {\n            token outputs:surface.connect = </Orbite/Materiaux/Couleur/Surface.outputs:surface>\n";
    s += "            def Shader \"Surface\"\n            {\n                uniform token info:id = \"UsdPreviewSurface\"\n                float inputs:roughness = 0.6\n                float inputs:metallic = 0\n";
    if m.colors.is_some() {
        s += "                color3f inputs:diffuseColor.connect = </Orbite/Materiaux/Couleur/Sommets.outputs:result>\n                token outputs:surface\n            }\n";
        s += "            def Shader \"Sommets\"\n            {\n                uniform token info:id = \"UsdPrimvarReader_float3\"\n                string inputs:varname = \"displayColor\"\n                float3 outputs:result\n            }\n";
    } else {
        s += "                color3f inputs:diffuseColor = (0.6, 0.6, 0.6)\n                token outputs:surface\n            }\n";
    }
    s += "        }\n";
    let mut images = Vec::new();
    if tex {
        for (k, t) in m.textures.iter().enumerate() {
            let (bytes, ext) = t.file_bytes()?;
            let file = format!("textures/texture{k}.{ext}");
            let base = format!("/Orbite/Materiaux/Texture{k}");
            write!(
                s,
                r#"
        def Material "Texture{k}"
        {{
            token outputs:surface.connect = <{base}/Surface.outputs:surface>
            def Shader "Surface"
            {{
                uniform token info:id = "UsdPreviewSurface"
                color3f inputs:diffuseColor.connect = <{base}/Image.outputs:rgb>
                float inputs:roughness = 0.6
                float inputs:metallic = 0
                token outputs:surface
            }}
            def Shader "Image"
            {{
                uniform token info:id = "UsdUVTexture"
                asset inputs:file = @{file}@
                float2 inputs:st.connect = <{base}/Coordonnees.outputs:result>
                token inputs:wrapS = "repeat"
                token inputs:wrapT = "repeat"
                float3 outputs:rgb
            }}
            def Shader "Coordonnees"
            {{
                uniform token info:id = "UsdPrimvarReader_float2"
                string inputs:varname = "st"
                float2 outputs:result
            }}
        }}
"#
            )?;
            images.push((file, bytes.into_owned()));
        }
    }
    s += "    }\n}\n";
    let mut zip = openusd::usdz::ArchiveWriter::new(w);
    zip.add_layer("modele.usda", s.as_bytes())?;
    for (name, bytes) in &images {
        zip.add_layer(name, bytes)?;
    }
    zip.finish()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::repair::check;

    fn folder(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("orbite-export-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    fn names(dir: &Path) -> Vec<String> {
        let mut names: Vec<_> = std::fs::read_dir(dir).unwrap().map(|e| e.unwrap().file_name().to_string_lossy().into_owned()).collect();
        names.sort();
        names
    }

    /// Un triangle avec une image d'un point.
    fn textured_triangle(gray: u8) -> Mesh {
        let mut m = Mesh { positions: vec![[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]], indices: vec![0, 1, 2], uvs: Some(vec![[0., 0.], [1., 0.], [0., 1.]]), ..Default::default() };
        m.recompute_normals();
        m.textures = vec![std::sync::Arc::new(crate::mesh::Texture { width: 1, height: 1, rgba: vec![gray, gray, gray, 255], encoded: None, pbr: None })];
        m.parts = vec![Part { first: 0, count: 3, texture: Some(0) }];
        m
    }

    #[test]
    fn obj_never_replaces_files_that_are_not_its_own() {
        let dir = folder("voisins");
        let path = dir.join("piece.obj");
        let export = |gray| save(&textured_triangle(gray), UpAxis::Y, 1.0, Format::Obj, &path).unwrap();
        std::fs::write(dir.join("piece.mtl"), "newmtl blender").unwrap();
        std::fs::write(dir.join("piece-2_texture0.png"), "photo").unwrap();
        // L'OBJ d'un autre logiciel : on accepte de le remplacer, pas ses matières
        std::fs::write(&path, "mtllib piece.mtl\n").unwrap();
        export(10);
        assert_eq!(std::fs::read(dir.join("piece.mtl")).unwrap(), b"newmtl blender");
        assert_eq!(std::fs::read(dir.join("piece-2_texture0.png")).unwrap(), b"photo");
        let expected = ["piece-2_texture0.png", "piece-3.mtl", "piece-3_texture0.png", "piece.mtl", "piece.obj"];
        assert_eq!(names(&dir), expected);
        let color = || crate::import::load(&path).unwrap().mesh.textures[0].rgba[0];
        assert_eq!(color(), 10);
        // Un deuxième export remplace ses propres fichiers, sans en ajouter
        export(200);
        assert_eq!(names(&dir), expected);
        assert_eq!(color(), 200);
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn a_failed_export_keeps_the_old_file() {
        let dir = folder("echec");
        let path = dir.join("piece.stl");
        std::fs::write(&path, b"ancien").unwrap();
        // Coupure en pleine écriture
        let mut draft = Draft::new(&path).unwrap();
        draft.file.write_all(b"moitie").unwrap();
        assert_eq!(std::fs::read(&path).unwrap(), b"ancien");
        drop(draft);
        assert_eq!((names(&dir), std::fs::read(&path).unwrap()), (vec!["piece.stl".into()], b"ancien".to_vec()));
        // Erreur en cours de route : une image impossible à écrire arrête l'OBJ et tout ce qui va avec
        let mut broken = textured_triangle(1);
        broken.textures = vec![std::sync::Arc::new(crate::mesh::Texture { width: 2, height: 2, rgba: vec![0; 3], encoded: None, pbr: None })];
        let obj = dir.join("piece.obj");
        std::fs::write(&obj, b"ancien").unwrap();
        let failed = crate::import::guarded(|| save(&broken, UpAxis::Y, 1.0, Format::Obj, &obj));
        assert!(failed.is_err());
        assert_eq!((names(&dir), std::fs::read(&obj).unwrap()), (vec!["piece.obj".into(), "piece.stl".into()], b"ancien".to_vec()));
        // Et un export réussi remplace bien l'ancien
        save(&textured_triangle(1), UpAxis::Z, 1.0, Format::StlBinary, &path).unwrap();
        assert_eq!(std::fs::metadata(&path).unwrap().len(), 84 + 50);
        std::fs::remove_dir_all(dir).unwrap();
    }

    /// Quinze faces très fines de TP_4056.stp réparé, en mm (Z vers le haut).
    const THIN_FACES: [[[f32; 3]; 3]; 15] = [
        [[1.0904657e+01, -6.480907e+00, -7.0120645e+00], [1.0906244e+01, -6.5070024e+00, -6.9728827e+00], [1.0920274e+01, -6.506906e+00, -6.9769144e+00]],
        [[1.0948586e+01, -6.521425e+00, -6.985087e+00], [1.0920274e+01, -6.506906e+00, -6.9769144e+00], [1.0924265e+01, -6.5220575e+00, -6.978424e+00]],
        [[1.0870998e+01, -6.480907e+00, -6.978405e+00], [1.0902214e+01, -6.506667e+00, -6.971716e+00], [1.0906244e+01, -6.5070024e+00, -6.9728827e+00]],
        [[1.0865682e+01, -6.522585e+00, -6.955009e+00], [1.0902118e+01, -6.521847e+00, -6.972051e+00], [1.0902214e+01, -6.506667e+00, -6.971716e+00]],
        [[1.0924265e+01, -6.5220575e+00, -6.978424e+00], [1.0920274e+01, -6.506906e+00, -6.9769144e+00], [1.0916244e+01, -6.506571e+00, -6.975747e+00]],
        [[1.0920274e+01, -6.506906e+00, -6.9769144e+00], [1.0906244e+01, -6.5070024e+00, -6.9728827e+00], [1.0916244e+01, -6.506571e+00, -6.975747e+00]],
        [[1.0906244e+01, -6.5070024e+00, -6.9728827e+00], [1.0902214e+01, -6.506667e+00, -6.971716e+00], [1.0916244e+01, -6.506571e+00, -6.975747e+00]],
        [[1.0902214e+01, -6.506667e+00, -6.971716e+00], [1.0902118e+01, -6.521847e+00, -6.972051e+00], [1.0916244e+01, -6.506571e+00, -6.975747e+00]],
        [[1.0902118e+01, -6.521847e+00, -6.972051e+00], [1.0916146e+01, -6.5217505e+00, -6.9760823e+00], [1.0916244e+01, -6.506571e+00, -6.975747e+00]],
        [[1.0916146e+01, -6.5217505e+00, -6.9760823e+00], [1.0924265e+01, -6.5220575e+00, -6.978424e+00], [1.0916244e+01, -6.506571e+00, -6.975747e+00]],
        [[-4.911834e+00, -6.387421e+00, -6.103216e+00], [-4.9118557e+00, -6.384384e+00, -6.1031647e+00], [-4.912949e+00, -6.384384e+00, -6.100592e+00]],
        [[-4.9118557e+00, -6.384384e+00, -6.1031647e+00], [-4.91232e+00, -6.384384e+00, -6.102072e+00], [-4.912949e+00, -6.384384e+00, -6.100592e+00]],
        [[-4.91232e+00, -6.384384e+00, -6.102072e+00], [-4.913413e+00, -6.384384e+00, -6.099499e+00], [-4.912949e+00, -6.384384e+00, -6.100592e+00]],
        [[-4.913413e+00, -6.384384e+00, -6.099499e+00], [-4.915012e+00, -6.387421e+00, -6.0957355e+00], [-4.912949e+00, -6.384384e+00, -6.100592e+00]],
        [[-4.912949e+00, -6.387421e+00, -6.100592e+00], [-4.911834e+00, -6.387421e+00, -6.103216e+00], [-4.912949e+00, -6.384384e+00, -6.100592e+00]],
    ];

    /// Seize faces très fines d'un GLB réparé, en mètres (Y vers le haut) : saines en mètres seulement.
    const THIN_FACES_METRES: [[[f32; 3]; 3]; 16] = [
        [[-5.0638355e-03, -5.847474e-03, 6.4075054e-03], [-5.073834e-03, -5.8383597e-03, 6.4075054e-03], [-5.062865e-03, -5.848359e-03, 6.4075054e-03]],
        [[-5.0638355e-03, -5.847474e-03, 6.4075054e-03], [-5.062865e-03, -5.848359e-03, 6.4075054e-03], [-5.052866e-03, -5.8574732e-03, 6.4075054e-03]],
        [[-1.1657723e-02, -3.00707e-03, 7.476443e-03], [-1.1644976e-02, -3.0084508e-03, 7.4643753e-03], [-1.1646019e-02, -3.0081435e-03, 7.4764313e-03]],
        [[-1.1657723e-02, -3.00707e-03, 7.476443e-03], [-1.1657711e-02, -3.0069393e-03, 7.464642e-03], [-1.1644976e-02, -3.0084508e-03, 7.4643753e-03]],
        [[-1.1657723e-02, -3.00707e-03, 7.476443e-03], [-1.16612725e-02, -3.006611e-03, 7.464514e-03], [-1.1657711e-02, -3.0069393e-03, 7.464642e-03]],
        [[-1.1657723e-02, -3.00707e-03, 7.476443e-03], [-1.1658797e-02, -3.0069698e-03, 7.4763126e-03], [-1.16612725e-02, -3.006611e-03, 7.464514e-03]],
        [[-1.1657723e-02, -3.00707e-03, 7.476443e-03], [-1.1647092e-02, -3.0080436e-03, 7.4763005e-03], [-1.1658797e-02, -3.0069698e-03, 7.4763126e-03]],
        [[-1.1657723e-02, -3.00707e-03, 7.476443e-03], [-1.1646019e-02, -3.0081435e-03, 7.4764313e-03], [-1.1647092e-02, -3.0080436e-03, 7.4763005e-03]],
        [[-1.1646019e-02, -3.0081435e-03, 7.4764313e-03], [-1.1644976e-02, -3.0084508e-03, 7.4643753e-03], [-1.1607108e-02, -3.018739e-03, 7.4649383e-03]],
        [[-1.1646019e-02, -3.0081435e-03, 7.4764313e-03], [-1.1613303e-02, -3.0066276e-03, 7.4809073e-03], [-1.1647092e-02, -3.0080436e-03, 7.4763005e-03]],
        [[-1.1657711e-02, -3.0069393e-03, 7.464642e-03], [-1.16612725e-02, -3.006611e-03, 7.464514e-03], [-1.1659059e-02, -3.0064136e-03, 7.4093323e-03]],
        [[-1.1658797e-02, -3.0069698e-03, 7.4763126e-03], [-1.1647092e-02, -3.0080436e-03, 7.4763005e-03], [-1.1646963e-02, -2.9729684e-03, 7.4809073e-03]],
        [[-1.1658797e-02, -3.0069698e-03, 7.4763126e-03], [-1.1646963e-02, -2.9729684e-03, 7.4809073e-03], [-1.1680622e-02, -2.9729684e-03, 7.4809073e-03]],
        [[-1.1658797e-02, -3.0069698e-03, 7.4763126e-03], [-1.1684625e-02, -2.976972e-03, 7.4809073e-03], [-1.16612725e-02, -3.006611e-03, 7.464514e-03]],
        [[-1.1658797e-02, -3.0069698e-03, 7.4763126e-03], [-1.1680622e-02, -2.9729684e-03, 7.4809073e-03], [-1.1684625e-02, -2.976972e-03, 7.4809073e-03]],
        [[-1.1684625e-02, -2.976972e-03, 7.4809073e-03], [-1.1687097e-02, -3.0039079e-03, 7.4345577e-03], [-1.16612725e-02, -3.006611e-03, 7.464514e-03]],
    ];

    fn triangles(faces: &[[[f32; 3]; 3]]) -> Mesh {
        let mut mesh = Mesh {
            positions: faces.iter().flatten().copied().collect(),
            indices: (0..faces.len() as u32 * 3).collect(),
            ..Default::default()
        };
        mesh.recompute_normals();
        mesh
    }

    fn glb_path(name: &str) -> std::path::PathBuf {
        std::env::temp_dir().join(format!("orbite-{name}-{}.glb", std::process::id()))
    }

    #[test]
    fn dividing_thin_faces_by_1000_invents_defects() {
        let mesh = welded(&THIN_FACES);
        let report = check(&mesh);
        assert_eq!((report.degenerate, report.intersections), (0, 0));
        let rounded = mesh.transformed(UpAxis::Z, UpAxis::Z, 1.0 / 1000.0);
        let report = check(&rounded);
        assert_eq!((report.degenerate, report.intersections), (1, 3));
    }

    /// Les sommets communs doivent être partagés, comme à la lecture d'un fichier.
    fn welded(faces: &[[[f32; 3]; 3]]) -> Mesh {
        let mut welder = crate::mesh::Welder::with_capacity(faces.len());
        faces.iter().flatten().for_each(|&p| welder.push(p));
        let mut mesh = Mesh { positions: welder.positions, indices: welder.indices, ..Default::default() };
        mesh.recompute_normals();
        mesh
    }

    #[test]
    fn glb_keeps_millimetre_coordinates_exact() {
        let mesh = welded(&THIN_FACES);
        let path = glb_path("exact");
        save(&mesh, UpAxis::Z, 1.0, Format::Glb, &path).unwrap();
        let (doc, _, _) = gltf::import(&path).unwrap();
        let loaded = crate::import::load(&path);
        std::fs::remove_file(&path).unwrap();
        // Les autres logiciels voient des mètres, par l'échelle du nœud.
        let node = doc.default_scene().unwrap().nodes().next().unwrap();
        let gltf::scene::Transform::Decomposed { scale, .. } = node.transform() else { panic!("échelle attendue") };
        assert_eq!(scale, [0.001; 3]);
        // Orbite retrouve les millimètres, sans le moindre arrondi (seuls les axes changent).
        let loaded = loaded.unwrap();
        assert_eq!(loaded.unit_mm, 1.0);
        let wanted: Vec<[f32; 3]> = mesh.positions.iter().map(|p| [p[0], p[2], -p[1]]).collect();
        assert_eq!(loaded.mesh.positions, wanted);
        let report = check(&loaded.mesh);
        assert_eq!((report.degenerate, report.intersections), (0, 0));
    }

    #[test]
    fn a_glb_in_metres_is_checked_as_the_stl_it_will_become() {
        let metres = welded(&THIN_FACES_METRES);
        let report = check(&metres);
        assert_eq!((report.degenerate, report.intersections), (0, 0));
        let glb = glb_path("vers-stl");
        save(&metres, UpAxis::Y, 1000.0, Format::Glb, &glb).unwrap();
        let opened = crate::import::load(&glb);
        std::fs::remove_file(&glb).unwrap();
        let opened = opened.unwrap();
        assert_eq!(opened.unit_mm, 1.0);
        // Le contrôle voit dès l'ouverture ce que le STL contiendra, et une réparation le traitera.
        let report = check(&opened.mesh);
        assert_eq!((report.degenerate, report.intersections), (2, 4));
        let stl = glb_path("vers-stl").with_extension("stl");
        save(&opened.mesh, opened.up, opened.unit_mm, Format::StlBinary, &stl).unwrap();
        let written = crate::import::load(&stl);
        std::fs::remove_file(&stl).unwrap();
        let written = written.unwrap();
        let report = check(&written.mesh);
        assert_eq!((report.degenerate, report.intersections), (2, 4));
        let corners = |m: &Mesh| -> Vec<[f32; 3]> { m.indices.iter().map(|&i| m.positions[i as usize]).collect() };
        let wanted: Vec<[f32; 3]> = corners(&opened.mesh).iter().map(|p| [p[0], -p[2], p[1]]).collect();
        assert_eq!(corners(&written.mesh), wanted);
    }

    #[test]
    fn glb_and_stl_give_the_same_report_for_the_same_mesh() {
        // Sommets au même endroit, normales presque égales, relevées sur des modèles réparés : un
        // dernier chiffre d'écart (bichon), 4 décimales d'un OBJ et leur version unitaire (crâne).
        let mut mesh = Mesh {
            positions: vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 10.0], [0.0, 0.0, 0.0], [10.0, 0.0, 0.0]],
            indices: vec![0, 2, 1, 4, 1, 3, 0, 3, 2, 5, 2, 3],
            ..Default::default()
        };
        mesh.recompute_normals();
        mesh.normals[0] = [-0.070_633_46, 0.997_486_2, -0.005_663_38];
        mesh.normals[4] = [-0.070_633_46, 0.997_486_3, -0.005_663_38];
        mesh.normals[1] = [0.3793, -0.2196, -0.8988];
        mesh.normals[5] = [0.379_312_52, -0.219_607_26, -0.898_829_7];
        let report = check(&mesh);
        assert_eq!(report.duplicate_vertices, 0);

        let glb = glb_path("meme-bilan");
        save(&mesh, UpAxis::Y, 1.0, Format::Glb, &glb).unwrap();
        let from_glb = crate::import::load(&glb);
        std::fs::remove_file(&glb).unwrap();
        let from_glb = from_glb.unwrap();
        assert_eq!(from_glb.mesh.normals, mesh.normals, "les normales du fichier restent exactes");
        assert_eq!(check(&from_glb.mesh), report);

        let stl = glb_path("meme-bilan").with_extension("stl");
        save(&from_glb.mesh, from_glb.up, from_glb.unit_mm, Format::StlBinary, &stl).unwrap();
        let from_stl = crate::import::load(&stl);
        std::fs::remove_file(&stl).unwrap();
        assert_eq!(check(&from_stl.unwrap().mesh), report);
    }

    #[test]
    fn glb_round_trip_still_shows_real_crossings() {
        let crossing = [
            [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0]],
            [[2.0, 2.0, -5.0], [2.0, 2.0, 5.0], [6.0, 3.0, 5.0]],
        ];
        let path = glb_path("croisement");
        save(&triangles(&crossing), UpAxis::Z, 1.0, Format::Glb, &path).unwrap();
        let loaded = crate::import::load(&path);
        std::fs::remove_file(&path).unwrap();
        assert_eq!(check(&loaded.unwrap().mesh).intersections, 1);
    }

    #[test]
    fn glb_size_survives_every_unit() {
        let face = [[[0.0, 0.0, 0.0], [3.0, 0.0, 0.0], [0.0, 2.0, 1.0]]];
        for unit_mm in [1.0_f32, 10.0, 25.4, 1000.0] {
            let path = glb_path("unite");
            save(&triangles(&face), UpAxis::Y, unit_mm, Format::Glb, &path).unwrap();
            let loaded = crate::import::load(&path);
            std::fs::remove_file(&path).unwrap();
            let loaded = loaded.unwrap();
            let width = (loaded.stats.max.x - loaded.stats.min.x) * loaded.unit_mm;
            assert!((width / unit_mm - 3.0).abs() < 1e-5, "{unit_mm} mm par unité : largeur {width}");
        }
    }

    #[test]
    fn glb_in_metres_opens_in_millimetres() {
        let face = [[[0.0, 0.0, 0.0], [0.003, 0.0, 0.0], [0.0, 0.002, 0.001]]];
        let path = glb_path("metres");
        save(&triangles(&face), UpAxis::Y, 1000.0, Format::Glb, &path).unwrap();
        let (doc, _, _) = gltf::import(&path).unwrap();
        let loaded = crate::import::load(&path);
        std::fs::remove_file(&path).unwrap();
        let node = doc.default_scene().unwrap().nodes().next().unwrap();
        let gltf::scene::Transform::Decomposed { scale, .. } = node.transform() else { panic!("échelle attendue") };
        assert_eq!(scale, [1.0; 3]);
        let loaded = loaded.unwrap();
        assert_eq!(loaded.unit_mm, 1.0);
        let wanted: Vec<[f32; 3]> = face.concat().iter().map(|p| p.map(|c| c * 1000.0)).collect();
        assert_eq!(loaded.mesh.positions, wanted);
    }

    #[test]
    fn glb_colors_survive_a_round_trip() {
        let colors = vec![[3, 40, 128, 255], [90, 160, 200, 255], [250, 7, 66, 255]];
        let mut mesh = Mesh { positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], indices: vec![0, 1, 2], colors: Some(colors.clone()), ..Default::default() };
        mesh.recompute_normals();
        let path = std::env::temp_dir().join(format!("orbite-couleurs-{}.glb", std::process::id()));
        save(&mesh, UpAxis::Y, 1000.0, Format::Glb, &path).unwrap();
        let loaded = crate::import::load(&path);
        std::fs::remove_file(&path).unwrap();
        let read = loaded.unwrap().mesh.colors.unwrap();
        for (found, wanted) in read.iter().zip(&colors) {
            for (a, b) in found.iter().zip(wanted) {
                assert!(a.abs_diff(*b) <= 1, "{found:?} au lieu de {wanted:?}");
            }
        }
    }
}
