//! Retouches du maillage : simplification (textures gardées) et remaillage en quads.

use crate::mesh::{FxHasher, Mesh, Part};
use anyhow::{Result, bail};
use glam::Vec3;
use std::collections::HashMap;
use std::hash::BuildHasherDefault;

type FxMap<K, V> = HashMap<K, V, BuildHasherDefault<FxHasher>>;

/// Réduit le maillage à environ `target` triangles en gardant la forme, les coutures
/// de texture et les parties.
pub fn simplify(mesh: &Mesh, target: usize) -> Mesh {
    let target = target.max(4);
    if target >= mesh.triangle_count() {
        return mesh.clone();
    }
    let adapter = meshopt::VertexDataAdapter::new(
        bytemuck::cast_slice(&mesh.positions),
        std::mem::size_of::<[f32; 3]>(),
        0,
    )
    .expect("sommets alignés");
    let kept = meshopt::simplify(
        &mesh.indices,
        &adapter,
        target * 3,
        1.0,
        meshopt::SimplifyOptions::None,
        None,
    );

    // Partie de chaque sommet (les parties n'en partagent pas)
    let mut part_of = vec![0u32; mesh.positions.len()];
    for (k, p) in mesh.parts.iter().enumerate() {
        for &i in &mesh.indices[p.first as usize..(p.first + p.count) as usize] {
            part_of[i as usize] = k as u32;
        }
    }
    let nparts = mesh.parts.len().max(1);
    let mut buckets: Vec<Vec<u32>> = vec![Vec::new(); nparts];
    for t in kept.as_chunks::<3>().0 {
        buckets[part_of[t[0] as usize] as usize].extend_from_slice(t);
    }
    let mut indices = Vec::with_capacity(kept.len());
    let mut parts = Vec::new();
    for (k, b) in buckets.into_iter().enumerate() {
        if b.is_empty() {
            continue;
        }
        parts.push(Part {
            first: indices.len() as u32,
            count: b.len() as u32,
            texture: mesh.parts.get(k).and_then(|p| p.texture),
        });
        indices.extend(b);
    }
    compact(mesh, indices, parts, None)
}

/// Garde uniquement les sommets utilisés par `indices`, avec leurs attributs.
fn compact(mesh: &Mesh, mut indices: Vec<u32>, parts: Vec<Part>, faces: Option<Vec<u8>>) -> Mesh {
    let mut remap = vec![u32::MAX; mesh.positions.len()];
    let mut order = Vec::new();
    for i in &mut indices {
        let r = &mut remap[*i as usize];
        if *r == u32::MAX {
            *r = order.len() as u32;
            order.push(*i as usize);
        }
        *i = *r;
    }
    Mesh {
        positions: order.iter().map(|&i| mesh.positions[i]).collect(),
        normals: order.iter().map(|&i| mesh.normals[i]).collect(),
        colors: mesh.colors.as_ref().map(|c| order.iter().map(|&i| c[i]).collect()),
        uvs: mesh.uvs.as_ref().map(|u| order.iter().map(|&i| u[i]).collect()),
        indices,
        textures: mesh.textures.clone(),
        parts,
        faces,
    }
}

/// Positions fusionnées (les coutures de texture séparent des sommets au même endroit).
fn welded(mesh: &Mesh) -> (Vec<[f32; 3]>, Vec<u32>) {
    let mut map: FxMap<[u32; 3], u32> = FxMap::default();
    let mut remap = Vec::with_capacity(mesh.positions.len());
    let mut positions = Vec::new();
    for p in &mesh.positions {
        let key = p.map(|c| (c + 0.0).to_bits());
        let next = positions.len() as u32;
        let i = *map.entry(key).or_insert(next);
        if i == next {
            positions.push(*p);
        }
        remap.push(i);
    }
    let mut indices = Vec::with_capacity(mesh.indices.len());
    for t in mesh.indices.as_chunks::<3>().0 {
        let t = t.map(|i| remap[i as usize]);
        if t[0] != t[1] && t[1] != t[2] && t[0] != t[2] {
            indices.extend_from_slice(&t);
        }
    }
    (positions, indices)
}

/// Remaille la surface en quads réguliers alignés sur la forme (méthode Instant Meshes).
/// `target` : nombre de faces visé ; `crease` : angle (degrés) au-delà duquel une arête est
/// gardée vive. Les couleurs et textures sont reportées sur les sommets.
pub fn quad_remesh(mesh: &Mesh, target: usize, crease: Option<f32>) -> Result<Mesh> {
    let target = target.max(8);
    let (mut positions, mut indices) = welded(mesh);
    if indices.is_empty() {
        bail!("le modèle n'a pas de surface");
    }
    // Un maillage très dense est d'abord allégé : le champ n'a pas besoin de plus de détail
    let enough = target * 12;
    if indices.len() / 3 > enough {
        let light = simplify(
            &Mesh {
                normals: vec![[0.0; 3]; positions.len()],
                positions,
                indices,
                ..Default::default()
            },
            enough,
        );
        positions = light.positions;
        indices = light.indices;
    }
    let input = quadrs::Mesh {
        vertices: positions
            .iter()
            .map(|p| quadrs::Vec3::new(p[0] as f64, p[1] as f64, p[2] as f64))
            .collect(),
        faces: indices
            .as_chunks::<3>()
            .0
            .iter()
            .map(|t| t.iter().map(|&i| i as usize).collect())
            .collect(),
    };
    // L'extraction en quads purs subdivise chaque face en 4 : on vise donc 4 fois moins
    let mut options = quadrs::RemeshOptions::new(quadrs::RemeshTarget::FaceCount(target.div_ceil(4)));
    options.seed = Some(1337);
    options.crease_angle = crease.map(f64::from);
    let result = quadrs::remesh(&input, &options).map_err(|e| anyhow::anyhow!("{e}"))?;
    let out = result.mesh;
    if out.faces.is_empty() {
        bail!("aucune face produite (modèle trop petit pour ce nombre de faces ?)");
    }

    // Les sommets extraits sont des moyennes : on les recolle sur la surface d'origine,
    // et sur les arêtes vives et les coins quand ils en sont tout près
    let raw: Vec<Vec3> = out
        .vertices
        .iter()
        .map(|v| Vec3::new(v.x as f32, v.y as f32, v.z as f32))
        .collect();
    let h = mean_edge_length(&raw, &out.faces);
    let features = crease.map(|a| Features::find(&positions, &indices, a, h));
    let bvh = crate::bvh::Bvh::build(&positions, &indices);
    let mut m = Mesh {
        positions: raw
            .iter()
            .map(|&q| {
                features
                    .as_ref()
                    .and_then(|f| f.snap(q, h))
                    .unwrap_or_else(|| bvh.closest_point(&positions, &indices, q))
                    .into()
            })
            .collect(),
        ..Default::default()
    };
    let mut faces = Vec::with_capacity(out.faces.len());
    for f in &out.faces {
        if f.len() < 3 {
            continue;
        }
        let f: Vec<u32> = f.iter().map(|&i| i as u32).collect();
        if f.len() == 4 {
            m.indices.extend_from_slice(&[f[0], f[1], f[2], f[0], f[2], f[3]]);
            faces.push(4);
        } else {
            for k in 1..f.len() - 1 {
                m.indices.extend_from_slice(&[f[0], f[k], f[k + 1]]);
                faces.push(3);
            }
        }
    }
    m.faces = Some(faces);
    // Même orientation que l'original (normales vers l'extérieur pour l'impression)
    if signed_volume(&m.positions, &m.indices) * signed_volume(&positions, &indices) < 0.0 {
        m.flip_winding();
    }
    m.recompute_normals();
    m.colors = transfer_colors(mesh, &m.positions);
    Ok(m)
}

fn mean_edge_length(positions: &[Vec3], faces: &[Vec<usize>]) -> f32 {
    let (mut sum, mut n) = (0.0f32, 0usize);
    for f in faces {
        for k in 0..f.len() {
            sum += positions[f[k]].distance(positions[f[(k + 1) % f.len()]]);
            n += 1;
        }
    }
    if n == 0 { 1.0 } else { sum / n as f32 }
}

/// Arêtes vives (angle entre faces au-delà de la limite) et coins où elles se croisent.
struct Features {
    segments: Vec<[Vec3; 2]>,
    corners: Vec<Vec3>,
    grid: FxMap<glam::IVec3, Vec<u32>>,
    cell: f32,
}

impl Features {
    fn find(positions: &[[f32; 3]], indices: &[u32], angle: f32, h: f32) -> Features {
        let p = |i: u32| Vec3::from(positions[i as usize]);
        let normal = |t: usize| {
            let i = &indices[t * 3..t * 3 + 3];
            (p(i[1]) - p(i[0])).cross(p(i[2]) - p(i[0])).normalize_or_zero()
        };
        // Faces de part et d'autre de chaque arête
        let mut sides: FxMap<(u32, u32), Vec<usize>> = FxMap::default();
        for (t, tri) in indices.as_chunks::<3>().0.iter().enumerate() {
            for k in 0..3 {
                let (a, b) = (tri[k], tri[(k + 1) % 3]);
                sides.entry((a.min(b), a.max(b))).or_default().push(t);
            }
        }
        let limit = angle.to_radians().cos();
        let mut segments = Vec::new();
        let mut dirs: FxMap<u32, Vec<Vec3>> = FxMap::default();
        for (&(a, b), ts) in &sides {
            // Bord ouvert, arête vive, ou arête partagée par plus de deux faces
            let sharp = ts.len() != 2 || normal(ts[0]).dot(normal(ts[1])) < limit;
            if !sharp || p(a) == p(b) {
                continue;
            }
            segments.push([p(a), p(b)]);
            let d = (p(b) - p(a)).normalize();
            dirs.entry(a).or_default().push(d);
            dirs.entry(b).or_default().push(d);
        }
        let corners = dirs
            .iter()
            .filter(|(_, d)| d.len() > 2 || d.iter().any(|x| x.dot(d[0]).abs() < 0.94))
            .map(|(&i, _)| p(i))
            .collect();
        let cell = h.max(1e-9);
        let mut grid: FxMap<glam::IVec3, Vec<u32>> = FxMap::default();
        for (k, [a, b]) in segments.iter().enumerate() {
            let (lo, hi) = (cell_of(a.min(*b), cell), cell_of(a.max(*b), cell));
            for z in lo.z..=hi.z {
                for y in lo.y..=hi.y {
                    for x in lo.x..=hi.x {
                        grid.entry(glam::IVec3::new(x, y, z)).or_default().push(k as u32);
                    }
                }
            }
        }
        Features { segments, corners, grid, cell }
    }

    /// Point de recollage : coin à moins de 0,4 h, sinon arête vive à moins de 0,3 h.
    fn snap(&self, q: Vec3, h: f32) -> Option<Vec3> {
        let c = cell_of(q, self.cell);
        let mut best_seg = (f32::MAX, q);
        for z in -1..=1 {
            for y in -1..=1 {
                for x in -1..=1 {
                    let Some(list) = self.grid.get(&(c + glam::IVec3::new(x, y, z))) else {
                        continue;
                    };
                    for &k in list {
                        let [a, b] = self.segments[k as usize];
                        let ab = b - a;
                        let t = ((q - a).dot(ab) / ab.length_squared()).clamp(0.0, 1.0);
                        let pt = a + ab * t;
                        let d = pt.distance_squared(q);
                        if d < best_seg.0 {
                            best_seg = (d, pt);
                        }
                    }
                }
            }
        }
        if best_seg.0 > (0.4 * h).powi(2) {
            return None;
        }
        let corner = self
            .corners
            .iter()
            .map(|&k| (k.distance_squared(q), k))
            .filter(|(d, _)| *d < (0.4 * h).powi(2))
            .min_by(|a, b| a.0.total_cmp(&b.0));
        match corner {
            Some((_, k)) => Some(k),
            None if best_seg.0 < (0.3 * h).powi(2) => Some(best_seg.1),
            None => None,
        }
    }
}

fn cell_of(p: Vec3, cell: f32) -> glam::IVec3 {
    (p / cell).floor().as_ivec3()
}

fn signed_volume(positions: &[[f32; 3]], indices: &[u32]) -> f64 {
    let p = |i: u32| Vec3::from(positions[i as usize]).as_dvec3();
    indices
        .as_chunks::<3>()
        .0
        .iter()
        .map(|t| p(t[0]).dot(p(t[1]).cross(p(t[2]))))
        .sum()
}

/// Couleur du sommet d'origine le plus proche (textures comprises) pour chaque nouveau sommet.
fn transfer_colors(src: &Mesh, dst: &[[f32; 3]]) -> Option<Vec<[u8; 4]>> {
    let colors = src.baked_colors()?;
    let (mut min, mut max) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
    for p in &src.positions {
        min = min.min(Vec3::from(*p));
        max = max.max(Vec3::from(*p));
    }
    // Grille d'environ 8 sommets par case
    let n = src.positions.len().max(1) as f32;
    let ext = (max - min).max(Vec3::splat(1e-9));
    let cell = (ext.x * ext.y * ext.z / n * 8.0).cbrt().max(ext.max_element() / 2048.0);
    let key = |p: Vec3| ((p - min) / cell).floor().as_ivec3();
    let mut grid: FxMap<glam::IVec3, Vec<u32>> = FxMap::default();
    for (i, p) in src.positions.iter().enumerate() {
        grid.entry(key(Vec3::from(*p))).or_default().push(i as u32);
    }
    let nearest = |p: Vec3| -> usize {
        let c = key(p);
        let mut best = (f32::MAX, 0usize);
        for r in 1..64 {
            for dz in -r..=r {
                for dy in -r..=r {
                    for dx in -r..=r {
                        let Some(list) = grid.get(&(c + glam::IVec3::new(dx, dy, dz))) else {
                            continue;
                        };
                        for &i in list {
                            let d = p.distance_squared(Vec3::from(src.positions[i as usize]));
                            if d < best.0 {
                                best = (d, i as usize);
                            }
                        }
                    }
                }
            }
            // Au-delà de r cases, rien ne peut être plus proche
            if best.0 <= (r as f32 * cell).powi(2) {
                break;
            }
        }
        best.1
    };
    Some(dst.iter().map(|p| colors[nearest(Vec3::from(*p))]).collect())
}
