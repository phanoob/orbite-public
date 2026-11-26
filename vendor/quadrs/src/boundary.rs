use crate::field::BoundaryConstraint;
use crate::hierarchy::HierarchyLevel;
use crate::meshio::Vec3;
use crate::rotational_symmetry::rotate_vector_into_plane;
use crate::topology::{DirectedEdges, TriMesh, INVALID};

fn face_normal(mesh: &TriMesh, face: usize) -> Vec3 {
    let [a, b, c] = mesh.faces[face];
    let v = &mesh.vertices;
    (v[b] - v[a]).cross(v[c] - v[a]).normalize_or_zero()
}

/// Constraints along open boundaries and, when `crease_angle` (degrees) is set, along sharp
/// edges whose dihedral angle exceeds it. Vertices where several feature lines meet become
/// corners: their lattice origin is pinned to the vertex.
pub fn build_boundary_constraints(
    mesh: &TriMesh,
    dedges: &DirectedEdges,
    normals: &[Vec3],
    crease_angle: Option<f64>,
) -> Vec<Option<BoundaryConstraint>> {
    let cos_limit = crease_angle.map(|a| a.to_radians().cos());
    let mut directions: Vec<Vec<Vec3>> = vec![Vec::new(); mesh.vertices.len()];
    for edge in 0..dedges.e2e.len() {
        let twin = dedges.e2e[edge];
        let sharp = if twin == INVALID {
            true
        } else if let Some(limit) = cos_limit {
            // Each interior edge is seen from both sides: keep one
            twin > edge && face_normal(mesh, edge / 3).dot(face_normal(mesh, twin / 3)) < limit
        } else {
            false
        };
        if !sharp {
            continue;
        }
        let face = mesh.faces[edge / 3];
        let i0 = face[edge % 3];
        let i1 = face[(edge + 1) % 3];
        let direction = mesh.vertices[i1] - mesh.vertices[i0];
        if direction.length_squared() <= 1e-24 {
            continue;
        }
        let direction = direction.normalize();
        directions[i0].push(direction);
        directions[i1].push(direction);
    }

    directions
        .iter()
        .enumerate()
        .map(|(i, dirs)| {
            let first = *dirs.first()?;
            // Two collinear feature edges continue a line; anything else is a corner
            let corner = dirs.len() > 2 || dirs.iter().any(|d| d.dot(first).abs() < 0.94);
            let n = normals[i];
            let mut tangent = first - n * n.dot(first);
            if tangent.length_squared() <= 1e-12 {
                tangent = crate::field::coordinate_system(n).0;
            }
            Some(BoundaryConstraint {
                origin: mesh.vertices[i],
                tangent: tangent.normalize(),
                weight: 1.0,
                corner,
            })
        })
        .collect()
}

pub fn build_boundary_hierarchy(
    levels: &[HierarchyLevel],
    fine_boundary: Vec<Option<BoundaryConstraint>>,
) -> Vec<Vec<Option<BoundaryConstraint>>> {
    let mut hierarchy = Vec::with_capacity(levels.len());
    hierarchy.push(fine_boundary);
    for level_idx in 0..levels.len().saturating_sub(1) {
        let fine = &levels[level_idx];
        let coarse = &levels[level_idx + 1];
        let to_coarser = fine.to_coarser.as_ref().unwrap();
        let mut origins = vec![Vec3::ZERO; coarse.positions.len()];
        let mut tangents = vec![Vec3::ZERO; coarse.positions.len()];
        let mut weights = vec![0.0; coarse.positions.len()];
        let mut corners = vec![(Vec3::ZERO, 0.0); coarse.positions.len()];
        for (i, constraint) in hierarchy[level_idx].iter().enumerate() {
            let Some(constraint) = constraint else {
                continue;
            };
            let parent = to_coarser[i];
            let weight = fine.areas[i].max(1e-12) * constraint.weight.max(1e-12);
            origins[parent] += constraint.origin * weight;
            tangents[parent] += rotate_vector_into_plane(
                constraint.tangent,
                fine.normals[i],
                coarse.normals[parent],
            ) * weight;
            weights[parent] += weight;
            if constraint.corner {
                corners[parent].0 += constraint.origin * weight;
                corners[parent].1 += weight;
            }
        }

        let mut coarse_boundary = vec![None; coarse.positions.len()];
        for i in 0..coarse.positions.len() {
            if weights[i] == 0.0 {
                continue;
            }
            let normal = coarse.normals[i];
            let position = coarse.positions[i];
            let corner = corners[i].1 > 0.0;
            let mut origin = if corner {
                corners[i].0 / corners[i].1
            } else {
                origins[i] / weights[i]
            };
            origin -= normal * normal.dot(origin - position);
            let mut tangent = tangents[i];
            tangent -= normal * normal.dot(tangent);
            if tangent.length_squared() <= 1e-12 {
                if !corner {
                    continue;
                }
                tangent = crate::field::coordinate_system(normal).0;
            }
            coarse_boundary[i] = Some(BoundaryConstraint {
                origin,
                tangent: tangent.normalize(),
                weight: 1.0,
                corner,
            });
        }
        hierarchy.push(coarse_boundary);
    }
    hierarchy
}
