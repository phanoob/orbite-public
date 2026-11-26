//! Séparation locale des nappes tangentes, demandée explicitement par l'utilisateur.
//! Les faces sont subdivisées et les contacts décalés d'environ 0,001 % de la diagonale.

use super::*;
use glam::Vec3;

#[derive(Default)]
pub(super) struct Separated {
    pub checked: Option<Report>,
    pub edges: usize,
    pub vertices: usize,
    pub max_offset: f64,
    pub holes: usize,
    pub faces_added: usize,
}

fn normal(t: &Tri, pos: &[DVec3]) -> DVec3 {
    let [a, b, c] = t.v.map(|v| pos[v as usize]);
    (b - a).cross(c - a)
}

fn outward(t: &Tri, pos: &[DVec3]) -> DVec3 {
    normal(t, pos).normalize_or_zero() * if t.flip { -1.0 } else { 1.0 }
}

fn valid_triangle(p: [DVec3; 3], reference: DVec3) -> bool {
    let [a, b, c] = p;
    let n = (b - a).cross(c - a);
    let longest = (b - a)
        .length_squared()
        .max((c - a).length_squared())
        .max((c - b).length_squared());
    n.is_finite() && n.length() > FLAT * longest && n.dot(reference) > 0.0
}

struct ShiftSpace {
    min: DVec3,
    max: DVec3,
    tol: f64,
    radius: f64,
    occupied: FxMap<[i64; 3], ()>,
}

impl ShiftSpace {
    fn key(&self, p: DVec3) -> [i64; 3] {
        let q = (p - self.min) / self.tol;
        [q.x.round() as i64, q.y.round() as i64, q.z.round() as i64]
    }

    fn find(
        &self,
        base: DVec3,
        preferred: DVec3,
        axis: Option<DVec3>,
        pending: &[DVec3],
        valid: impl Fn(DVec3) -> bool,
    ) -> Option<DVec3> {
        let u = preferred.normalize_or(DVec3::Z);
        let axis = axis.unwrap_or_else(|| u.any_orthonormal_pair().0);
        let v = axis.cross(u).normalize_or(u.any_orthonormal_pair().0);
        for angle in [
            0.0f64,
            0.35,
            -0.35,
            0.7,
            -0.7,
            1.05,
            -1.05,
            1.57,
            -1.57,
            2.1,
            -2.1,
            2.8,
            -2.8,
            std::f64::consts::PI,
        ] {
            // Valider les valeurs réellement conservées dans le Mesh f32, aussi
            // pour les fichiers très éloignés de l'origine où la précision manque.
            let p = (base + (u * angle.cos() + v * angle.sin()) * self.radius)
                .as_vec3()
                .as_dvec3();
            let distance = p.distance(base);
            if !p.is_finite()
                || !p.cmpge(self.min).all()
                || !p.cmple(self.max).all()
                || distance < self.tol * 3.0
                || distance > self.radius * 1.1
            {
                continue;
            }
            let key = self.key(p);
            if self.occupied.contains_key(&key) || pending.iter().any(|&q| self.key(q) == key) {
                continue;
            }
            if valid(p) {
                return Some(p);
            }
        }
        None
    }

    fn insert(&mut self, p: DVec3) {
        self.occupied.insert(self.key(p), ());
    }
}

fn source_corner(t: &Tri, k: usize, w: &Welded) -> usize {
    (if t.c[k] == NONE {
        w.rep[t.v[k] as usize]
    } else {
        t.c[k]
    }) as usize
}

/// Un coin par face conserve les coutures de matière/UV. Les attributs du milieu
/// sont interpolés ; ils ne sont pas copiés depuis un bout de l'arête.
fn midpoint_corner(source: &mut Mesh, p: DVec3, a: usize, b: usize) -> u32 {
    let i = source.positions.len() as u32;
    source.positions.push(p.as_vec3().into());
    let n = (Vec3::from(source.normals[a]) + Vec3::from(source.normals[b])).normalize_or_zero();
    source.normals.push(n.into());
    if let Some(colors) = &mut source.colors {
        colors.push(std::array::from_fn(|k| {
            ((colors[a][k] as u16 + colors[b][k] as u16 + 1) / 2) as u8
        }));
    }
    if let Some(uvs) = &mut source.uvs {
        uvs.push([(uvs[a][0] + uvs[b][0]) * 0.5, (uvs[a][1] + uvs[b][1]) * 0.5]);
    }
    i
}

fn truncate_source(source: &mut Mesh, n: usize) {
    source.positions.truncate(n);
    source.normals.truncate(n);
    if let Some(colors) = &mut source.colors {
        colors.truncate(n);
    }
    if let Some(uvs) = &mut source.uvs {
        uvs.truncate(n);
    }
}

pub(super) fn separate(source: Mesh, smooth: bool) -> (Mesh, Separated) {
    separate_with(source, smooth, Analysis::Quick)
}

pub(super) fn separate_with(
    source: Mesh,
    smooth: bool,
    analysis: Analysis<'_>,
) -> (Mesh, Separated) {
    separate_impl(source, smooth, false, analysis, None, None)
}

/// Étape provisoire du solveur local : les croisements éventuellement créés
/// seront découpés avant tout remplacement du modèle et tout export.
pub(super) fn prepare_arrangement(
    source: Mesh,
    before: Report,
    analysis: Analysis<'_>,
) -> (Mesh, Separated) {
    separate_impl(source, true, true, analysis, Some(before), None)
}

/// `check` remplace le contrôle complet du résultat quand l'appelant en a un plus rapide.
pub(super) fn separate_checked(
    source: Mesh,
    before: Report,
    analysis: Analysis<'_>,
    check: Option<&dyn Fn(&Mesh) -> Report>,
) -> (Mesh, Separated) {
    separate_impl(source, true, false, analysis, Some(before), check)
}

fn separate_impl(
    mut source: Mesh,
    smooth: bool,
    arranging: bool,
    analysis: Analysis<'_>,
    known: Option<Report>,
    check: Option<&dyn Fn(&Mesh) -> Report>,
) -> (Mesh, Separated) {
    let before = known.unwrap_or_else(|| check_with(&source, analysis));
    if analysis.cancelled() {
        return (source, Separated::default());
    }
    if before.nonmanifold == 0 && before.vertex_contacts == 0 {
        return (source, Separated::default());
    }
    let original_vertices = source.positions.len();
    let mut w = weld(&source);
    let (mut tris, _, _) = clean_tris(&source, &w, None);
    let stats = source.stats();
    let mut space = ShiftSpace {
        min: stats.min.as_dvec3(),
        max: stats.max.as_dvec3(),
        tol: (w.diag * 1e-6).max(1e-30),
        radius: w.diag * 1e-5,
        occupied: HashMap::default(),
    };
    for &p in &w.pos {
        space.insert(p);
    }
    let mut done = Separated::default();
    let mut exposed_edges: FxMap<u64, ()> = HashMap::default();

    // Chaque face n'est recoupée qu'une fois par passage. Les arêtes voisines
    // attendent le passage suivant, ce qui conserve leurs attributs interpolés.
    for _ in 0..8 {
        if analysis.cancelled() {
            truncate_source(&mut source, original_vertices);
            return (source, Separated::default());
        }
        let g = Graph::new(&tris);
        let super::Patches { patch, closed, .. } = super::Patches::of(&g);
        let mut replacements: FxMap<usize, [Tri; 2]> = HashMap::default();
        for group in &g.nonmanifold {
            if group.len() > 8
                || group
                    .iter()
                    .any(|&i| replacements.contains_key(&(i as usize)))
            {
                continue;
            }
            let first = &tris[group[0] as usize];
            let Some(k) = (0..3).find(|&k| {
                group.iter().all(|&i| {
                    tris[i as usize].v.contains(&first.v[k])
                        && tris[i as usize].v.contains(&first.v[(k + 1) % 3])
                })
            }) else {
                continue;
            };
            let (a, b) = (first.v[k], first.v[(k + 1) % 3]);
            let refs: Vec<(usize, usize)> = group
                .iter()
                .map(|&i| {
                    let i = i as usize;
                    let k = (0..3)
                        .find(|&k| edge_key(tris[i].v[k], tris[i].v[(k + 1) % 3]) == edge_key(a, b))
                        .unwrap();
                    (i, k)
                })
                .collect();
            let (mut forward, mut backward): (Vec<_>, Vec<_>) =
                refs.into_iter().partition(|&(i, k)| tris[i].v[k] == a);
            let odd = group.len() % 2 != 0;
            if odd {
                // Isoler les nappes fermées révèle le bord d'une ouverture
                // jusque-là masqué par un volume tangent, sans supprimer celui-ci.
                forward.retain(|&(i, _)| closed[patch[i] as usize]);
                backward.retain(|&(i, _)| closed[patch[i] as usize]);
                if forward.len() + backward.len() + 1 != group.len() {
                    continue;
                }
            }
            if forward.is_empty() || forward.len() != backward.len() {
                continue;
            }
            let mut used = vec![false; backward.len()];
            let mut pairs = Vec::new();
            for f in forward {
                let nf = normal(&tris[f.0], &w.pos).normalize_or_zero();
                let best = (0..backward.len())
                    .filter(|&j| !used[j])
                    .max_by(|&i, &j| {
                        let score = |j: usize| {
                            let r = backward[j];
                            // Les volumes déjà distincts gardent leurs propres faces.
                            let same = if patch[f.0] == patch[r.0] { 4.0 } else { 0.0 };
                            same + nf.dot(normal(&tris[r.0], &w.pos).normalize_or_zero())
                        };
                        score(i).total_cmp(&score(j))
                    })
                    .unwrap();
                used[best] = true;
                pairs.push([f, backward[best]]);
            }
            let (pa, pb) = (w.pos[a as usize], w.pos[b as usize]);
            let mid = (pa + pb) * 0.5;
            let mut positions = Vec::new();
            for pair in &pairs {
                let inward =
                    -(outward(&tris[pair[0].0], &w.pos) + outward(&tris[pair[1].0], &w.pos));
                let p = space.find(
                    mid,
                    inward,
                    Some((pb - pa).normalize_or(DVec3::X)),
                    &positions,
                    |p| {
                        pair.iter().all(|&(i, k)| {
                            let t = &tris[i];
                            let [x, y, z] = [t.v[k], t.v[(k + 1) % 3], t.v[(k + 2) % 3]]
                                .map(|v| w.pos[v as usize]);
                            let n = normal(t, &w.pos);
                            valid_triangle([x, p, z], n) && valid_triangle([p, y, z], n)
                        })
                    },
                );
                let Some(p) = p else { break };
                positions.push(p);
            }
            if positions.len() != pairs.len() {
                continue;
            }
            for (pair, p) in pairs.into_iter().zip(positions) {
                let m = w.pos.len() as u32;
                w.pos.push(p);
                space.insert(p);
                for (j, (i, k)) in pair.into_iter().enumerate() {
                    let t = tris[i];
                    let next = (k + 1) % 3;
                    let last = (k + 2) % 3;
                    let c = midpoint_corner(
                        &mut source,
                        p,
                        source_corner(&t, k, &w),
                        source_corner(&t, next, &w),
                    );
                    if j == 0 {
                        w.rep.push(c);
                    }
                    replacements.insert(
                        i,
                        [
                            Tri {
                                v: [t.v[k], m, t.v[last]],
                                c: [t.c[k], c, t.c[last]],
                                ..t
                            },
                            Tri {
                                v: [m, t.v[next], t.v[last]],
                                c: [c, t.c[next], t.c[last]],
                                ..t
                            },
                        ],
                    );
                }
                done.max_offset = done.max_offset.max(p.distance(mid));
            }
            done.edges += 1;
            if odd {
                exposed_edges.insert(edge_key(a, b), ());
            }
        }
        if replacements.is_empty() {
            break;
        }
        let mut out = Vec::with_capacity(tris.len() + replacements.len());
        for (i, t) in tris.drain(..).enumerate() {
            if let Some(pair) = replacements.remove(&i) {
                out.extend(pair);
            } else {
                out.push(t);
            }
        }
        tris = out;
    }

    // Boucher seulement les contours révélés par une séparation impaire.
    for (l, part) in boundary_loops(&tris) {
        if !(0..l.len()).any(|i| exposed_edges.contains_key(&edge_key(l[i], l[(i + 1) % l.len()])))
        {
            continue;
        }
        let faces = if l.len() == 3 {
            vec![[l[0], l[1], l[2]]]
        } else if l.len() <= DP_MAX {
            fill_dp(&l, &w.pos, w.diag)
        } else {
            fill_ears(&l, &w.pos)
        };
        done.holes += 1;
        done.faces_added += faces.len();
        tris.extend(faces.into_iter().map(|v| Tri {
            v,
            c: [NONE; 3],
            part,
            flip: false,
        }));
    }
    if done.holes > 0 {
        orient(&mut tris, &w.pos);
    }

    // Une fois les arêtes séparées, chaque nappe autour d'un sommet doit former
    // une seule boucle. Dupliquer simplement l'arête laisserait des sommets pincés.
    let g = Graph::new(&tris);
    let fans = vertex_fans(&tris, &g, w.pos.len());
    for fan in fans {
        if fan.groups.iter().flatten().any(|&c| {
            let (i, k) = (c / 3, c % 3);
            g.adj[i][k] == NONE || g.adj[i][(k + 2) % 3] == NONE
        }) {
            continue;
        }
        let old = fan.vertex;
        let base = w.pos[old as usize];
        for corners in fan.groups.iter().skip(1) {
            // Viser le voisinage géométrique plutôt qu'une moyenne des normales :
            // dans une pointe obtuse, cette moyenne peut sortir du volume.
            let inward = corners.iter().fold(DVec3::ZERO, |sum, &c| {
                sum + tris[c / 3]
                    .v
                    .iter()
                    .filter(|&&v| v != old)
                    .fold(DVec3::ZERO, |d, &v| d + w.pos[v as usize] - base)
            });
            let p = space.find(base, inward, None, &[], |p| {
                corners.iter().all(|&c| {
                    let t = &tris[c / 3];
                    // Une moyenne pondérée par l'aire peut pointer hors d'une
                    // pointe obtuse. Rester du côté intérieur de chaque face.
                    (p - base).dot(outward(t, &w.pos)) <= space.radius * 1e-4
                        && valid_triangle(
                            t.v.map(|v| if v == old { p } else { w.pos[v as usize] }),
                            normal(t, &w.pos),
                        )
                })
            });
            let Some(p) = p else { continue };
            let v = w.pos.len() as u32;
            w.pos.push(p);
            w.rep.push(w.rep[old as usize]);
            space.insert(p);
            for &c in corners {
                tris[c / 3].v[c % 3] = v;
            }
            done.vertices += 1;
            done.max_offset = done.max_offset.max(p.distance(base));
        }
    }
    if done.edges == 0 && done.vertices == 0 {
        truncate_source(&mut source, original_vertices);
        return (source, Separated::default());
    }
    let candidate = rebuild(&source, &w, tris, smooth);
    let after = check.map_or_else(|| check_with(&candidate, analysis), |check| check(&candidate));
    // Le verdict est vérifié sur le Mesh final, après conversion f32 et soudure
    // du contrôle : aucun défaut ne doit être caché par des indices dupliqués.
    let improved = after.nonmanifold + after.vertex_contacts
        < before.nonmanifold + before.vertex_contacts
        && after.nonmanifold <= before.nonmanifold
        && after.vertex_contacts <= before.vertex_contacts
        && after.open_edges <= before.open_edges
        && after.flipped <= before.flipped
        && after.degenerate <= before.degenerate
        && after.duplicate_faces <= before.duplicate_faces
        && (arranging || after.intersections <= before.intersections)
        && (!after.intersections_limited || before.intersections_limited);
    if improved && !analysis.cancelled() {
        done.checked = Some(after);
        (candidate, done)
    } else {
        truncate_source(&mut source, original_vertices);
        (source, Separated::default())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn turning_the_axes_welds_the_same_vertices() {
        // Des paires de sommets écartés d'environ une case : c'est la position de la grille qui décide.
        let mut mesh = Mesh::default();
        for i in 0..2000 {
            let (t, gap) = (i as f32 * 0.37, 8e-7 + i as f32 * 2e-10);
            let p = [t.sin() * 0.61 + 0.2, (t * 1.3).cos() * 0.4 - 0.1, (t * 0.7).sin() * 0.83 + 0.05];
            mesh.positions.extend([p, [p[0] + gap, p[1] + gap, p[2] - gap]]);
        }
        mesh.positions.extend([[-1.0, -1.0, -1.0], [1.3, 1.1, 0.9]]);
        let turned = mesh.transformed(crate::mesh::UpAxis::Y, crate::mesh::UpAxis::Z, 1.0);
        let (a, b) = (weld(&mesh), weld(&turned));
        assert!(a.pos.len() < mesh.positions.len(), "aucune soudure : le test ne prouverait rien");
        assert_eq!(a.id, b.id);
    }

    fn tetrahedron() -> Mesh {
        let mut mesh = Mesh {
            positions: vec![
                [0.0, 0.0, 0.0],
                [10.0, 0.0, 0.0],
                [0.0, 10.0, 0.0],
                [0.0, 0.0, 10.0],
            ],
            indices: vec![0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3],
            ..Default::default()
        };
        mesh.recompute_normals();
        mesh
    }

    fn attached_microvolume() -> Mesh {
        let mut mesh = tetrahedron();
        mesh.positions.push([0.02, 0.0, 0.0]);
        let mut indices = Vec::new();
        for t in mesh.indices.chunks_exact(3) {
            if let Some(k) = (0..3).find(|&k| edge_key(t[k], t[(k + 1) % 3]) == edge_key(0, 1)) {
                indices.extend([t[k], 4, t[(k + 2) % 3], 4, t[(k + 1) % 3], t[(k + 2) % 3]]);
            } else {
                indices.extend(t);
            }
        }
        mesh.positions
            .extend([[0.005, -0.01, 0.0], [0.005, 0.0, -0.01]]);
        let map = [0, 4, 5, 6];
        indices.extend(tetrahedron().indices.iter().map(|&i| map[i as usize]));
        mesh.indices = indices;
        mesh.recompute_normals();
        mesh
    }

    fn point_contact() -> Mesh {
        let mut mesh = tetrahedron();
        mesh.positions
            .extend([[-10.0, 0.0, 0.0], [0.0, -10.0, 0.0], [0.0, 0.0, -10.0]]);
        let map = [0, 4, 5, 6];
        for t in tetrahedron().indices.chunks_exact(3) {
            mesh.indices
                .extend([map[t[0] as usize], map[t[2] as usize], map[t[1] as usize]]);
        }
        mesh.recompute_normals();
        mesh
    }

    #[test]
    fn standard_repair_removes_attached_microvolume_only_when_requested() {
        let mesh = attached_microvolume();
        let before = check(&mesh);
        assert_eq!(before.nonmanifold, 1);
        assert_eq!(before.attached_shells, 1);
        assert_eq!(before.small_shells, 0);
        let (kept, _) = repair(&mesh, false, false);
        assert_eq!(check(&kept).nonmanifold, 1);
        let (fixed, done) = repair(&mesh, false, true);
        assert_eq!(done.attached_shells, 1);
        assert!(check(&fixed).printable());
        assert!(
            fixed
                .positions
                .iter()
                .all(|p| mesh.positions[..5].contains(p))
        );
        assert!((fixed.stats().volume - tetrahedron().stats().volume).abs() < 1e-8);
    }

    #[test]
    fn removing_an_attached_microvolume_exposes_and_closes_a_partial_hole() {
        let mut mesh = attached_microvolume();
        let face = mesh
            .indices
            .chunks_exact(3)
            .position(|t| t.contains(&0) && t.contains(&4) && t.contains(&2))
            .unwrap();
        mesh.indices.drain(face * 3..face * 3 + 3);
        let before = check(&mesh);
        assert_eq!(
            (before.holes, before.open_edges, before.nonmanifold),
            (0, 2, 1)
        );
        let (fixed, done) = repair(&mesh, false, true);
        assert_eq!(done.holes_filled, 1);
        assert!(check(&fixed).printable());
        let (preserved, separated) = repair_with_contacts(&mesh, false, false, true);
        assert_eq!(separated.attached_shells, 0);
        assert_eq!(separated.holes_filled, 1);
        assert!(check(&preserved).printable());
        assert_eq!(check(&preserved).shells, 2);
    }

    #[test]
    fn edge_and_vertex_contacts_are_repaired_without_hiding_pinched_vertices() {
        let mesh = attached_microvolume();
        let bounds = mesh.stats();
        let (fixed, done) = repair_with_contacts(&mesh, false, false, true);
        let report = check(&fixed);
        assert_eq!(done.contacts_split, 1);
        assert!(done.vertices_split >= 2);
        assert!(report.printable(), "{report:?}");
        assert_eq!(report.vertex_contacts, 0);
        assert_eq!(report.shells, 2);
        assert!(done.max_contact_offset > 0.0);
        assert!(done.max_contact_offset <= (bounds.max - bounds.min).length() as f64 * 1.1e-5);
        assert_eq!(fixed.stats().min, bounds.min);
        assert_eq!(fixed.stats().max, bounds.max);
        let (again, repeated) = repair_with_contacts(&fixed, false, false, true);
        assert_eq!(repeated.contacts_split + repeated.vertices_split, 0);
        assert_eq!(again.positions, fixed.positions);
        assert_eq!(again.indices, fixed.indices);
    }

    #[test]
    fn a_point_contact_is_detected_and_separated_explicitly() {
        let mesh = point_contact();
        let before = inspect(&mesh);
        assert_eq!(before.report.vertex_contacts, 1);
        assert_eq!(before.markers.total(Kind::VertexContact), 1);
        let (standard, _) = repair(&mesh, false, false);
        assert_eq!(check(&standard).vertex_contacts, 1);
        let (fixed, done) = repair_with_contacts(&mesh, false, false, true);
        assert_eq!(done.vertices_split, 1);
        assert_eq!(done.contacts_split, 0);
        assert!(check(&fixed).printable());
    }

    #[test]
    fn midpoint_colors_and_uvs_are_interpolated() {
        let mut mesh = attached_microvolume();
        mesh.colors = Some(vec![
            [0, 0, 0, 255],
            [255, 0, 0, 255],
            [0, 0, 0, 255],
            [0, 0, 0, 255],
            [128, 0, 0, 255],
            [0, 0, 0, 255],
            [0, 0, 0, 255],
        ]);
        mesh.uvs = Some(vec![
            [0.0, 0.0],
            [0.0, 0.0],
            [0.0, 0.0],
            [0.0, 0.0],
            [1.0, 0.0],
            [0.0, 1.0],
            [1.0, 1.0],
        ]);
        let (fixed, done) = separate(mesh, true);
        assert_eq!(done.edges, 1);
        assert!(check(&fixed).printable());
        let middle: Vec<usize> = fixed
            .positions
            .iter()
            .enumerate()
            .filter(|(_, p)| {
                (p[0] - 0.01).abs() < 0.0003 && p[1].abs() < 0.0003 && p[2].abs() < 0.0003
            })
            .map(|(i, _)| i)
            .collect();
        assert!(middle.len() >= 2);
        for i in middle {
            assert_eq!(fixed.colors.as_ref().unwrap()[i], [64, 0, 0, 255]);
            assert_eq!(fixed.uvs.as_ref().unwrap()[i], [0.5, 0.0]);
        }
    }

    #[test]
    fn insufficient_float_precision_keeps_the_original_defect_visible() {
        let mut mesh = point_contact();
        for p in &mut mesh.positions {
            for x in p {
                *x += 100_000_000.0;
            }
        }
        mesh.recompute_normals();
        let positions = mesh.positions.clone();
        let (fixed, done) = separate(mesh, false);
        assert_eq!(done.vertices, 0);
        assert_eq!(check(&fixed).vertex_contacts, 1);
        assert_eq!(fixed.positions, positions);
    }

    #[test]
    fn valid_mesh_is_unchanged_and_odd_contacts_are_not_forced() {
        let mut mesh = tetrahedron();
        let positions = mesh.positions.clone();
        let indices = mesh.indices.clone();
        let (same, _) = separate(mesh.clone(), false);
        assert_eq!(same.positions, positions);
        assert_eq!(same.indices, indices);
        mesh.positions.push([5.0, -3.0, 2.0]);
        mesh.indices.extend([0, 1, 4]);
        mesh.recompute_normals();
        let (same, done) = separate(mesh.clone(), false);
        assert_eq!(done.edges, 0);
        assert_eq!(check(&same).nonmanifold, 1);
        assert_eq!(same.indices, mesh.indices);
    }
}
