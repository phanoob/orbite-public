//! Régulariser les contacts ponctuels de l'arrangement, y compris une étoile
//! concave. Chaque déplacement est testé contre les triangles du voisinage.

use super::*;
use crate::repair::{FLAT, Graph, clean_tris_tracked, vertex_fans, weld};

pub(super) fn detach(mut mesh: Mesh, analysis: Analysis<'_>) -> Mesh {
    let w = weld(&mesh);
    let mut sources = Vec::new();
    let (tris, _, _) = clean_tris_tracked(&mesh, &w, None, Some(&mut sources));
    let mut graph = Graph::new(&tris);
    // Ici on sépare aussi les chaînes de nappes aux extrémités des arêtes
    // non-manifold. Le contrôle ordinaire les réserve à leur catégorie d'arêtes.
    graph.contact_vertices.clear();
    let fans = vertex_fans(&tris, &graph, w.pos.len());
    if fans.is_empty() {
        return mesh;
    }
    let tree = Bvh::build(&mesh.positions, &mesh.indices);
    let tol = (w.diag * 1e-6).max(1e-30);
    let mut geo = w.id.clone();
    let mut next_geo = w.pos.len() as u32;
    let mut space = Registry {
        points: Vec::new(),
        grid: HashMap::default(),
        origin: w.pos[0],
        tol: tol * 3.0,
    };
    for &p in &w.pos {
        let key = space.key(p);
        let id = space.points.len() as u32;
        space.points.push(p);
        space.grid.entry(key).or_default().push(id);
    }
    for fan in fans {
        if analysis.cancelled() {
            return mesh;
        }
        let base = w.pos[fan.vertex as usize];
        for corners in fan.groups.iter().skip(1) {
            let mut changed: Vec<usize> =
                corners.iter().map(|&c| sources[c / 3] as usize).collect();
            changed.sort_unstable();
            changed.dedup();
            let mut neighborhood = DVec3::ZERO;
            for &i in &changed {
                for &v in &mesh.indices[i * 3..i * 3 + 3] {
                    if geo[v as usize] != fan.vertex {
                        neighborhood += Vec3::from(mesh.positions[v as usize]).as_dvec3() - base;
                    }
                }
            }
            let preferred = neighborhood.normalize_or(DVec3::X);
            let mut directions = vec![preferred, -preferred];
            for i in 0..96 {
                let z = 1.0 - 2.0 * (i as f64 + 0.5) / 96.0;
                let angle = i as f64 * 2.399963229728653;
                let r = (1.0 - z * z).sqrt();
                directions.push(DVec3::new(r * angle.cos(), r * angle.sin(), z));
            }
            let mut chosen = None;
            'search: for radius in [4.0, 6.0, 9.0] {
                for &direction in &directions {
                    let p = (base + direction * (tol * radius)).as_vec3().as_dvec3();
                    if p.distance(base) < tol * 3.1 {
                        continue;
                    }
                    let key = space.key(p);
                    let mut occupied = false;
                    for x in -1..=1 {
                        for y in -1..=1 {
                            for z in -1..=1 {
                                if let Some(ids) =
                                    space.grid.get(&[key[0] + x, key[1] + y, key[2] + z])
                                {
                                    if ids.iter().any(|&id| {
                                        space.points[id as usize].distance(p) < tol * 3.0
                                    }) {
                                        occupied = true;
                                    }
                                }
                            }
                        }
                    }
                    if occupied {
                        continue;
                    }
                    let mut moved = Vec::new();
                    let mut valid = true;
                    for &tri in &changed {
                        let ids = &mesh.indices[tri * 3..tri * 3 + 3];
                        let old = points(&mesh, tri);
                        let new = [0, 1, 2].map(|k| {
                            if geo[ids[k] as usize] == fan.vertex {
                                p
                            } else {
                                old[k]
                            }
                        });
                        let normal = (new[1] - new[0]).cross(new[2] - new[0]);
                        let reference = (old[1] - old[0]).cross(old[2] - old[0]);
                        let longest = (new[1] - new[0])
                            .length_squared()
                            .max((new[2] - new[0]).length_squared())
                            .max((new[2] - new[1]).length_squared());
                        if normal.dot(reference) <= 0.0 || normal.length() <= FLAT * longest {
                            valid = false;
                            break;
                        }
                        let gids = [0, 1, 2].map(|k| {
                            if geo[ids[k] as usize] == fan.vertex {
                                next_geo
                            } else {
                                geo[ids[k] as usize]
                            }
                        });
                        moved.push((new, gids));
                    }
                    if !valid {
                        continue;
                    }
                    for i in 0..moved.len() {
                        for j in i + 1..moved.len() {
                            let shared = moved[i]
                                .1
                                .iter()
                                .filter(|&&v| moved[j].1.contains(&v))
                                .count();
                            if crate::repair::intersections::intersection(
                                moved[i].0, moved[j].0, shared,
                            )
                            .is_some()
                            {
                                valid = false;
                            }
                        }
                    }
                    if !valid {
                        continue;
                    }
                    for &(new, gids) in &moved {
                        let min = new
                            .into_iter()
                            .fold(DVec3::splat(f64::INFINITY), DVec3::min)
                            - DVec3::splat(tol * 10.0);
                        let max = new
                            .into_iter()
                            .fold(DVec3::splat(f64::NEG_INFINITY), DVec3::max)
                            + DVec3::splat(tol * 10.0);
                        let mut stack = vec![0usize];
                        while let Some(index) = stack.pop() {
                            let node = &tree.nodes[index];
                            if (0..3).any(|k| {
                                f64::from(node.max[k]) < min[k] || f64::from(node.min[k]) > max[k]
                            }) {
                                continue;
                            }
                            if node.count == 0 {
                                stack.extend([
                                    node.left_first as usize,
                                    node.left_first as usize + 1,
                                ]);
                                continue;
                            }
                            for &tri in &tree.tris
                                [node.left_first as usize..(node.left_first + node.count) as usize]
                            {
                                let tri = tri as usize;
                                if changed.binary_search(&tri).is_ok() {
                                    continue;
                                }
                                let ids = &mesh.indices[tri * 3..tri * 3 + 3];
                                let other = [
                                    geo[ids[0] as usize],
                                    geo[ids[1] as usize],
                                    geo[ids[2] as usize],
                                ];
                                let shared = gids.iter().filter(|&&v| other.contains(&v)).count();
                                if crate::repair::intersections::intersection(
                                    new,
                                    points(&mesh, tri),
                                    shared,
                                )
                                .is_some()
                                {
                                    valid = false;
                                    break;
                                }
                            }
                            if !valid {
                                break;
                            }
                        }
                        if !valid {
                            break;
                        }
                    }
                    if valid {
                        chosen = Some(p);
                        break 'search;
                    }
                }
            }
            if let Some(p) = chosen {
                let mut duplicates: FxMap<u32, u32> = HashMap::default();
                for &tri in &changed {
                    for k in 0..3 {
                        let offset = tri * 3 + k;
                        let old = mesh.indices[offset];
                        if geo[old as usize] != fan.vertex {
                            continue;
                        }
                        let v = *duplicates.entry(old).or_insert_with(|| {
                            let id = mesh.positions.len() as u32;
                            mesh.positions.push(p.as_vec3().into());
                            mesh.normals.push(mesh.normals[old as usize]);
                            if let Some(u) = &mut mesh.uvs {
                                u.push(u[old as usize]);
                            }
                            if let Some(c) = &mut mesh.colors {
                                c.push(c[old as usize]);
                            }
                            geo.push(next_geo);
                            id
                        });
                        mesh.indices[offset] = v;
                    }
                }
                next_geo += 1;
                let key = space.key(p);
                let id = space.points.len() as u32;
                space.points.push(p);
                space.grid.entry(key).or_default().push(id);
            }
        }
    }
    mesh
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn a_point_contact_is_detached_without_changing_the_other_vertices() {
        let mut mesh = Mesh {
            positions: vec![
                [0., 0., 0.],
                [10., 0., 0.],
                [0., 10., 0.],
                [0., 0., 10.],
                [-10., 0., 0.],
                [0., -10., 0.],
                [0., 0., -10.],
            ],
            indices: vec![0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3],
            ..Default::default()
        };
        let map = [0, 4, 5, 6];
        let triangles = mesh.indices.clone();
        for t in triangles.chunks_exact(3) {
            mesh.indices
                .extend([map[t[0] as usize], map[t[2] as usize], map[t[1] as usize]]);
        }
        mesh.recompute_normals();
        let positions = mesh.positions.clone();
        assert_eq!(crate::repair::check(&mesh).vertex_contacts, 1);
        let out = detach(mesh, Analysis::Quick);
        assert_eq!(&out.positions[..positions.len()], positions.as_slice());
        let report = crate::repair::check(&out);
        assert!(report.printable(), "{report:?}");
        assert_eq!(out.triangle_count(), 8);
    }

    #[test]
    fn two_closed_sheets_sharing_an_edge_can_be_detached_locally() {
        let mut mesh = Mesh {
            positions: vec![
                [0., 0., 0.],
                [10., 0., 0.],
                [0., 10., 0.],
                [0., 0., 10.],
                [0., -10., 0.],
                [0., 0., -10.],
            ],
            indices: vec![0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3],
            ..Default::default()
        };
        let map = [0, 1, 4, 5];
        let tris = mesh.indices.clone();
        for t in tris.chunks_exact(3) {
            mesh.indices.extend(t.iter().map(|&i| map[i as usize]));
        }
        mesh.recompute_normals();
        assert_eq!(crate::repair::check(&mesh).nonmanifold, 1);
        let out = detach(mesh, Analysis::Quick);
        let report = crate::repair::check(&out);
        assert!(report.printable(), "{report:?}");
        assert_eq!(out.triangle_count(), 8);
    }
}
