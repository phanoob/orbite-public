//! Export FBX 7.4 binaire, statique et autonome (sans SDK ni programme externe).
//! Encodage : https://code.blender.org/2013/08/fbx-binary-file-format-specification/
//! Les tableaux sont écrits en flux pour ne pas dupliquer les gros maillages.

use crate::mesh::Mesh;
use anyhow::{Result, ensure};
use std::io::{Seek, SeekFrom, Write};
use std::path::Path;

const VERSION: u32 = 7400;
const GEOMETRY: i64 = 1000;
const MODEL: i64 = 1001;
const MATERIAL: i64 = 2000;
const TEXTURE: i64 = 2001;
const VIDEO: i64 = 2002;

enum P<'a> {
    I(i32),
    L(i64),
    D(f64),
    S(&'a str),
    R(&'a [u8]),
}
use P::{D, I, L, R, S};

struct Binary<W>(W);

fn u32_len(n: u64) -> Result<u32> {
    Ok(u32::try_from(n).map_err(|_| anyhow::anyhow!("Le FBX 7.4 dépasse la limite de 4 Go"))?)
}

impl<W: Write + Seek> Binary<W> {
    fn prop(&mut self, p: &P<'_>) -> Result<()> {
        match p {
            I(v) => {
                self.0.write_all(b"I")?;
                self.0.write_all(&v.to_le_bytes())?;
            }
            L(v) => {
                self.0.write_all(b"L")?;
                self.0.write_all(&v.to_le_bytes())?;
            }
            D(v) => {
                self.0.write_all(b"D")?;
                self.0.write_all(&v.to_le_bytes())?;
            }
            S(v) => self.bytes(b'S', v.as_bytes())?,
            R(v) => self.bytes(b'R', v)?,
        }
        Ok(())
    }

    fn bytes(&mut self, tag: u8, b: &[u8]) -> Result<()> {
        let len = u32_len(b.len() as u64)?;
        self.0.write_all(&[tag])?;
        self.0.write_all(&len.to_le_bytes())?;
        self.0.write_all(b)?;
        Ok(())
    }

    fn begin(&mut self, name: &str) -> Result<u64> {
        let len = u8::try_from(name.len())?;
        let start = self.0.stream_position()?;
        self.0.write_all(&[0; 12])?;
        self.0.write_all(&[len])?;
        self.0.write_all(name.as_bytes())?;
        Ok(start)
    }

    fn end(&mut self, start: u64, count: usize, prop_len: u64) -> Result<()> {
        let end = self.0.stream_position()?;
        let offset = u32_len(end)?;
        let count = u32_len(count as u64)?;
        let prop_len = u32_len(prop_len)?;
        self.0.seek(SeekFrom::Start(start))?;
        self.0.write_all(&offset.to_le_bytes())?;
        self.0.write_all(&count.to_le_bytes())?;
        self.0.write_all(&prop_len.to_le_bytes())?;
        self.0.seek(SeekFrom::Start(end))?;
        Ok(())
    }

    fn leaf(&mut self, name: &str, props: &[P<'_>]) -> Result<()> {
        let start = self.begin(name)?;
        let before = self.0.stream_position()?;
        for p in props {
            self.prop(p)?;
        }
        let len = self.0.stream_position()? - before;
        self.end(start, props.len(), len)
    }

    fn node(
        &mut self,
        name: &str,
        props: &[P<'_>],
        children: impl FnOnce(&mut Self) -> Result<()>,
    ) -> Result<()> {
        let start = self.begin(name)?;
        let before = self.0.stream_position()?;
        for p in props {
            self.prop(p)?;
        }
        let len = self.0.stream_position()? - before;
        children(self)?;
        self.0.write_all(&[0; 13])?;
        self.end(start, props.len(), len)
    }

    fn array(
        &mut self,
        name: &str,
        tag: u8,
        count: usize,
        size: usize,
        values: impl FnOnce(&mut W) -> Result<()>,
    ) -> Result<()> {
        let count = u32_len(count as u64)?;
        let bytes = u32_len(u64::from(count) * size as u64)?;
        let start = self.begin(name)?;
        self.0.write_all(&[tag])?;
        self.0.write_all(&count.to_le_bytes())?;
        self.0.write_all(&0u32.to_le_bytes())?; // tableaux non compressés
        self.0.write_all(&bytes.to_le_bytes())?;
        values(&mut self.0)?;
        self.end(start, 1, 13 + u64::from(bytes))
    }

    fn doubles(
        &mut self,
        name: &str,
        count: usize,
        values: impl IntoIterator<Item = f64>,
    ) -> Result<()> {
        self.array(name, b'd', count, 8, |w| {
            for v in values {
                w.write_all(&v.to_le_bytes())?;
            }
            Ok(())
        })
    }

    fn ints(
        &mut self,
        name: &str,
        count: usize,
        values: impl IntoIterator<Item = i32>,
    ) -> Result<()> {
        self.array(name, b'i', count, 4, |w| {
            for v in values {
                w.write_all(&v.to_le_bytes())?;
            }
            Ok(())
        })
    }

    fn setting(&mut self, name: &str, kind: &str, values: &[P<'_>]) -> Result<()> {
        let subtype = match kind {
            "int" => "Integer",
            "double" => "Number",
            _ => "",
        };
        let mut props = vec![S(name), S(kind), S(subtype), S("")];
        props.extend(values.iter().map(|p| match p {
            I(v) => I(*v),
            L(v) => L(*v),
            D(v) => D(*v),
            S(v) => S(v),
            R(v) => R(v),
        }));
        self.leaf("P", &props)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::{Part, Texture, UpAxis};
    use std::io::Cursor;
    use std::sync::Arc;

    fn fixture() -> Mesh {
        Mesh {
            positions: vec![
                [1.0, 2.0, 3.0],
                [11.0, 2.0, 3.0],
                [11.0, 22.0, 3.0],
                [1.0, 22.0, 3.0],
                [1.0, 2.0, 33.0],
            ],
            indices: vec![0, 1, 2, 0, 2, 3, 0, 4, 1],
            normals: vec![[0.0, 0.0, 1.0]; 5],
            faces: Some(vec![4, 3]),
            ..Default::default()
        }
    }

    fn roundtrip(m: &Mesh) -> ufbx::SceneRoot {
        let mut out = Cursor::new(Vec::new());
        save(m, &mut out, Path::new("Pièce été.fbx")).unwrap();
        ufbx::load_memory(
            out.get_ref(),
            ufbx::LoadOpts {
                strict: true,
                ..Default::default()
            },
        )
        .unwrap()
    }

    #[test]
    fn fbx_preserves_quads_normals_axes_and_physical_size() {
        let source = fixture();
        let scene = roundtrip(&source);
        assert_eq!(scene.meshes.len(), 1);
        let m = &scene.meshes[0];
        assert_eq!((m.num_vertices, m.num_faces, m.num_triangles), (5, 2, 3));
        assert_eq!(m.faces[0].num_indices, 4);
        assert_eq!(scene.settings.axes.up, ufbx::CoordinateAxis::PositiveY);
        assert_eq!(scene.settings.axes.right, ufbx::CoordinateAxis::PositiveX);
        assert_eq!(scene.settings.axes.front, ufbx::CoordinateAxis::PositiveZ);
        assert!((scene.settings.unit_meters - 0.001).abs() < 1e-12);
        assert!(!m.generated_normals);
        for (i, p) in source.positions.iter().enumerate() {
            let q = m.vertices[i];
            assert_eq!([q.x, q.y, q.z], p.map(f64::from));
        }
        assert_eq!(m.vertex_normal[0].z, 1.0);
        assert_eq!(
            scene
                .nodes
                .iter()
                .filter(|n| n.mesh.is_some())
                .next()
                .unwrap()
                .element
                .name
                .as_ref() as &str,
            "Pièce été"
        );
    }

    #[test]
    fn fbx_embeds_images_and_preserves_uv_colors_and_material_assignment() {
        let mut source = fixture();
        source.uvs = Some(vec![
            [0.1, 0.2],
            [0.8, 0.2],
            [0.8, 0.9],
            [0.1, 0.9],
            [0.5, 0.5],
        ]);
        source.colors = Some(vec![[20, 100, 240, 128]; 5]);
        source.textures = vec![Arc::new(Texture {
            width: 1,
            height: 1,
            rgba: vec![255, 0, 0, 255],
            encoded: None,
            pbr: None,
        })];
        source.parts = vec![
            Part {
                first: 0,
                count: 6,
                texture: Some(0),
            },
            Part {
                first: 6,
                count: 3,
                texture: None,
            },
        ];
        let scene = roundtrip(&source);
        let m = &scene.meshes[0];
        assert_eq!(m.face_material.as_ref(), &[1, 0]);
        assert!((m.vertex_uv[0].x - 0.1).abs() < 1e-6);
        assert!((m.vertex_uv[0].y - 0.8).abs() < 1e-6);
        assert!((m.vertex_color[0].y - 100.0 / 255.0).abs() < 1e-6);
        assert!((m.vertex_color[0].w - 128.0 / 255.0).abs() < 1e-6);
        let texture = scene.materials[1]
            .fbx
            .diffuse_color
            .texture
            .as_ref()
            .unwrap();
        let decoded = image::load_from_memory(&texture.content)
            .unwrap()
            .to_rgba8();
        assert_eq!(decoded.into_raw(), vec![255, 0, 0, 255]);
        assert!(scene.materials[0].fbx.diffuse_color.texture.is_none());
    }

    #[test]
    fn fbx_export_applies_source_units_and_z_up_conversion() {
        // Même conversion que le point d'entrée d'export : cm, Z haut -> mm, Y haut.
        let m = fixture()
            .transformed(UpAxis::Z, super::super::Format::Fbx.up().unwrap(), 10.0)
            .into_owned();
        let scene = roundtrip(&m);
        let p = scene.meshes[0].vertices[4];
        assert_eq!([p.x, p.y, p.z], [10.0, 330.0, -20.0]);
        assert!((p.y * scene.settings.unit_meters - 0.33).abs() < 1e-10);
    }

    #[test]
    fn fbx_without_optional_attributes_and_empty_mesh_is_readable() {
        let mut m = fixture();
        m.normals.clear();
        m.faces = None;
        assert_eq!(roundtrip(&m).meshes[0].num_faces, 3);
        assert_eq!(roundtrip(&Mesh::default()).meshes[0].num_faces, 0);
    }
}

fn named(name: &str, class: &str) -> String {
    format!("{name}\0\u{1}{class}")
}

pub(super) fn save(mesh: &Mesh, w: &mut (impl Write + Seek), path: &Path) -> Result<()> {
    ensure!(
        mesh.positions.len() <= i32::MAX as usize,
        "Trop de sommets pour le FBX"
    );
    let mut b = Binary(w);
    b.0.write_all(b"Kaydara FBX Binary  \0\x1a\0")?;
    b.0.write_all(&VERSION.to_le_bytes())?;
    let name = path.file_stem().unwrap_or_default().to_string_lossy();
    // La première matière est neutre ; les suivantes correspondent aux textures utilisées.
    let parts = super::parts(mesh);
    let mut textures = Vec::new();
    let materials: Vec<usize> = parts
        .iter()
        .map(|p| {
            let Some(t) = p
                .texture
                .filter(|&t| mesh.uvs.is_some() && t < mesh.textures.len())
            else {
                return 0;
            };
            let index = textures.iter().position(|&k| k == t).unwrap_or_else(|| {
                textures.push(t);
                textures.len() - 1
            });
            index + 1
        })
        .collect();

    b.node("FBXHeaderExtension", &[], |b| {
        b.leaf("FBXHeaderVersion", &[I(1003)])?;
        b.leaf("FBXVersion", &[I(VERSION as i32)])?;
        b.leaf("Creator", &[S("Orbite")])
    })?;
    b.node("GlobalSettings", &[], |b| {
        b.leaf("Version", &[I(1000)])?;
        b.node("Properties70", &[], |b| {
            // Repère droit : X à droite, Y en haut, Z vers l'observateur.
            for (key, value) in [
                ("UpAxis", 1),
                ("UpAxisSign", 1),
                ("FrontAxis", 2),
                ("FrontAxisSign", 1),
                ("CoordAxis", 0),
                ("CoordAxisSign", 1),
            ] {
                b.setting(key, "int", &[I(value)])?;
            }
            // FBX exprime son unité en centimètres : 0,1 cm = 1 mm.
            b.setting("UnitScaleFactor", "double", &[D(0.1)])?;
            b.setting("OriginalUnitScaleFactor", "double", &[D(0.1)])
        })
    })?;
    b.node("Documents", &[], |b| {
        b.leaf("Count", &[I(1)])?;
        b.node("Document", &[L(1), S(&name), S("Scene")], |b| {
            b.node("Properties70", &[], |_| Ok(()))?;
            b.leaf("RootNode", &[L(0)])
        })
    })?;
    b.node("References", &[], |_| Ok(()))?;
    b.node("Definitions", &[], |b| {
        b.leaf("Version", &[I(100)])?;
        b.leaf("Count", &[I((4 + 3 * textures.len()) as i32)])?;
        for (kind, count) in [
            ("GlobalSettings", 1),
            ("Model", 1),
            ("Geometry", 1),
            ("Material", 1 + textures.len()),
            ("Texture", textures.len()),
            ("Video", textures.len()),
        ] {
            if count > 0 {
                b.node("ObjectType", &[S(kind)], |b| {
                    b.leaf("Count", &[I(count as i32)])
                })?;
            }
        }
        Ok(())
    })?;
    b.node("Objects", &[], |b| {
        geometry(b, mesh, &name, &parts, &materials)?;
        b.node(
            "Model",
            &[L(MODEL), S(&named(&name, "Model")), S("Mesh")],
            |b| {
                b.leaf("Version", &[I(232)])?;
                b.node("Properties70", &[], |b| {
                    b.setting(
                        "Lcl Translation",
                        "Lcl Translation",
                        &[D(0.0), D(0.0), D(0.0)],
                    )?;
                    b.setting("Lcl Rotation", "Lcl Rotation", &[D(0.0), D(0.0), D(0.0)])?;
                    b.setting("Lcl Scaling", "Lcl Scaling", &[D(1.0), D(1.0), D(1.0)])
                })?;
                b.leaf("Culling", &[S("CullingOff")])
            },
        )?;
        for k in 0..=textures.len() {
            b.node(
                "Material",
                &[
                    L(MATERIAL + 3 * k as i64),
                    S(&named(&format!("Matiere{k}"), "Material")),
                    S(""),
                ],
                |b| {
                    b.leaf("Version", &[I(102)])?;
                    b.leaf("ShadingModel", &[S("phong")])?;
                    b.leaf("MultiLayer", &[I(0)])?;
                    b.node("Properties70", &[], |b| {
                        b.setting("DiffuseColor", "Color", &[D(1.0), D(1.0), D(1.0)])?;
                        b.setting("DiffuseFactor", "Number", &[D(1.0)])?;
                        b.setting("SpecularFactor", "Number", &[D(0.0)])?;
                        b.setting("TransparencyFactor", "Number", &[D(0.0)])
                    })
                },
            )?;
        }
        for (k, &t) in textures.iter().enumerate() {
            let (bytes, ext) = mesh.textures[t].file_bytes()?;
            let filename = format!("texture{k}.{ext}");
            let tex_name = named(&format!("Texture{k}"), "Texture");
            let vid_name = named(&filename, "Video");
            b.node(
                "Video",
                &[L(VIDEO + 3 * k as i64), S(&vid_name), S("Clip")],
                |b| {
                    b.leaf("Type", &[S("Clip")])?;
                    b.node("Properties70", &[], |b| {
                        b.setting("Path", "KString", &[S(&filename)])
                    })?;
                    b.leaf("UseMipMap", &[I(0)])?;
                    b.leaf("Filename", &[S(&filename)])?;
                    b.leaf("RelativeFilename", &[S(&filename)])?;
                    b.leaf("Content", &[R(&bytes)])
                },
            )?;
            b.node(
                "Texture",
                &[L(TEXTURE + 3 * k as i64), S(&tex_name), S("")],
                |b| {
                    b.leaf("Type", &[S("TextureVideoClip")])?;
                    b.leaf("Version", &[I(202)])?;
                    b.leaf("TextureName", &[S(&tex_name)])?;
                    b.leaf("Media", &[S(&vid_name)])?;
                    b.leaf("FileName", &[S(&filename)])?;
                    b.leaf("RelativeFilename", &[S(&filename)])?;
                    b.node("Properties70", &[], |b| {
                        b.setting("UVSet", "KString", &[S("UVMap")])
                    })?;
                    b.leaf("ModelUVTranslation", &[D(0.0), D(0.0)])?;
                    b.leaf("ModelUVScaling", &[D(1.0), D(1.0)])?;
                    b.leaf("Cropping", &[I(0), I(0), I(0), I(0)])
                },
            )?;
        }
        Ok(())
    })?;
    b.node("Connections", &[], |b| {
        b.leaf("C", &[S("OO"), L(MODEL), L(0)])?;
        b.leaf("C", &[S("OO"), L(GEOMETRY), L(MODEL)])?;
        for k in 0..=textures.len() {
            b.leaf("C", &[S("OO"), L(MATERIAL + 3 * k as i64), L(MODEL)])?;
        }
        for k in 0..textures.len() {
            b.leaf(
                "C",
                &[S("OO"), L(VIDEO + 3 * k as i64), L(TEXTURE + 3 * k as i64)],
            )?;
            b.leaf(
                "C",
                &[
                    S("OP"),
                    L(TEXTURE + 3 * k as i64),
                    L(MATERIAL + 3 * (k as i64 + 1)),
                    S("DiffuseColor"),
                ],
            )?;
        }
        Ok(())
    })?;
    b.node("Takes", &[], |b| b.leaf("Current", &[S("")]))?;
    b.0.write_all(&[0; 13])?;
    b.0.write_all(&[
        0xfa, 0xbc, 0xab, 0x09, 0xd0, 0xc8, 0xd4, 0x66, 0xb1, 0x76, 0xfb, 0x83, 0x1c, 0xf7, 0x26,
        0x7e,
    ])?;
    b.0.write_all(&[0; 4])?;
    let padding = 16 - b.0.stream_position()? as usize % 16;
    b.0.write_all(&[0; 16][..padding])?;
    b.0.write_all(&VERSION.to_le_bytes())?;
    b.0.write_all(&[0; 120])?;
    b.0.write_all(&[
        0xf8, 0x5a, 0x8c, 0x6a, 0xde, 0xf5, 0xd9, 0x7e, 0xec, 0xe9, 0x0c, 0xe3, 0x75, 0x8f, 0x29,
        0x0b,
    ])?;
    u32_len(b.0.stream_position()?)?;
    Ok(())
}

fn layer<W: Write + Seek>(
    b: &mut Binary<W>,
    name: &str,
    mapping: &str,
    reference: &str,
    data: impl FnOnce(&mut Binary<W>) -> Result<()>,
) -> Result<()> {
    b.node(name, &[I(0)], |b| {
        b.leaf("Version", &[I(101)])?;
        b.leaf(
            "Name",
            &[S(if name == "LayerElementUV" {
                "UVMap"
            } else {
                ""
            })],
        )?;
        b.leaf("MappingInformationType", &[S(mapping)])?;
        b.leaf("ReferenceInformationType", &[S(reference)])?;
        data(b)
    })
}

fn geometry<W: Write + Seek>(
    b: &mut Binary<W>,
    m: &Mesh,
    name: &str,
    parts: &[crate::mesh::Part],
    materials: &[usize],
) -> Result<()> {
    b.node(
        "Geometry",
        &[L(GEOMETRY), S(&named(name, "Geometry")), S("Mesh")],
        |b| {
            b.leaf("GeometryVersion", &[I(124)])?;
            b.doubles(
                "Vertices",
                m.positions.len() * 3,
                m.positions.iter().flatten().map(|&v| f64::from(v)),
            )?;
            let corners = m.polygons().map(|p| p.verts().len()).sum();
            b.ints(
                "PolygonVertexIndex",
                corners,
                m.polygons().flat_map(|p| {
                    let n = p.verts().len();
                    let mut indices = [0; 4];
                    for (k, &i) in p.verts().iter().enumerate() {
                        indices[k] = if k + 1 == n { !(i as i32) } else { i as i32 };
                    }
                    indices.into_iter().take(n)
                }),
            )?;
            let normals = m.normals.len() == m.positions.len();
            if normals {
                layer(b, "LayerElementNormal", "ByVertice", "Direct", |b| {
                    b.doubles(
                        "Normals",
                        m.normals.len() * 3,
                        m.normals.iter().flatten().map(|&v| f64::from(v)),
                    )
                })?;
            }
            if let Some(uvs) = &m.uvs {
                layer(b, "LayerElementUV", "ByVertice", "Direct", |b| {
                    b.doubles(
                        "UV",
                        uvs.len() * 2,
                        uvs.iter()
                            .flat_map(|&[u, v]| [f64::from(u), 1.0 - f64::from(v)]),
                    )
                })?;
            }
            if let Some(colors) = &m.colors {
                layer(b, "LayerElementColor", "ByVertice", "Direct", |b| {
                    b.doubles(
                        "Colors",
                        colors.len() * 4,
                        colors.iter().flatten().map(|&v| f64::from(v) / 255.0),
                    )
                })?;
            }
            layer(
                b,
                "LayerElementMaterial",
                "ByPolygon",
                "IndexToDirect",
                |b| {
                    let mut part = 0;
                    b.ints(
                        "Materials",
                        m.polygon_count(),
                        m.polygons().map(|p| {
                            let index = p.tri as u64 * 3;
                            while part + 1 < parts.len()
                                && index
                                    >= u64::from(parts[part].first) + u64::from(parts[part].count)
                            {
                                part += 1;
                            }
                            if index >= u64::from(parts[part].first)
                                && index
                                    < u64::from(parts[part].first) + u64::from(parts[part].count)
                            {
                                materials[part] as i32
                            } else {
                                0
                            }
                        }),
                    )
                },
            )?;
            b.node("Layer", &[I(0)], |b| {
                b.leaf("Version", &[I(100)])?;
                for (kind, present) in [
                    ("LayerElementNormal", normals),
                    ("LayerElementUV", m.uvs.is_some()),
                    ("LayerElementColor", m.colors.is_some()),
                    ("LayerElementMaterial", true),
                ] {
                    if present {
                        b.node("LayerElement", &[], |b| {
                            b.leaf("Type", &[S(kind)])?;
                            b.leaf("TypedIndex", &[I(0)])
                        })?;
                    }
                }
                Ok(())
            })
        },
    )
}
