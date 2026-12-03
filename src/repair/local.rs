//! Arrangement local des faces : découper sur les lignes d'intersection,
//! classifier les nappes par enroulement orienté, retirer l'intérieur.
//! Les faces non traversées restent telles quelles, hors portions devenues
//! internes au volume uni. Aucun passage sur une grille ni projection globale.
//! Principe d'arrangement : https://libigl.github.io/tutorial/#boolean-operations-on-meshes

use super::{Analysis, FxMap, Report, edge_key};
use crate::bvh::Bvh;
use crate::mesh::{DEFAULT_COLOR, Mesh, Part};
use anyhow::{Result, bail, ensure};
use glam::{DVec2, DVec3, Vec3};
use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation};
use std::collections::HashMap;

mod contacts;

pub struct Fixed {
    pub mesh: Mesh,
    pub report: Report,
    pub cut_faces: usize,
    pub unchanged_faces: usize,
}

pub fn repair(source: &Mesh) -> Result<Fixed> {
    repair_with(source, Analysis::Quick)
}

pub fn repair_with(source: &Mesh, analysis: Analysis<'_>) -> Result<Fixed> {
    analysis.phase("Contrôle initial");
    let before = super::check_with(source, analysis);
    repair_checked(source, before, analysis)
}

/// Retire de `source` le volume de `cutter` (deux surfaces fermées, faces vers l'extérieur) : le
/// gabarit est retourné, l'enroulement vaut alors 1 dans le modèle et 0 là où le gabarit le creuse,
/// et la découpe ne garde que la frontière de ce qui reste.
pub fn subtract(source: &Mesh, cutter: &Mesh) -> Result<Fixed> {
    let mut reversed = cutter.clone();
    for t in reversed.indices.chunks_exact_mut(3) {
        t.swap(1, 2);
    }
    reversed.recompute_normals();
    let joined = crate::plate::combine(source, &reversed);
    let analysis = Analysis::Quick;
    let mut before = super::check_with(&joined, analysis);
    ensure!(
        before.open_edges == 0 && before.degenerate == 0 && before.duplicate_faces == 0 && !before.intersections_limited,
        "Le modèle doit être fermé et sain pour y creuser : le réparer d'abord"
    );
    // Le gabarit est retourné exprès.
    before.flipped = 0;
    // Seuls les croisements autour du gabarit sont à découper : un modèle sain peut avoir ailleurs
    // des faces qui se frôlent (fréquent sur un modèle d'IA), et les recouper l'abîmerait.
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| arrange(&joined, before, analysis, 1, None, false, false, Some(region(cutter)))))
        .unwrap_or_else(|_| Err(anyhow::anyhow!("La découpe a rencontré une configuration numérique ambiguë")))
}

/// Soude `piece` à `rest`, deux surfaces fermées qui se croisent : seuls les croisements autour du
/// morceau sont découpés, le reste du modèle garde ses faces exactes.
pub fn unite(rest: &Mesh, piece: &Mesh, smooth: bool, analysis: Analysis<'_>) -> Result<Fixed> {
    let mut joined = crate::plate::combine(rest, piece);
    analysis.phase("Contrôle avant la soudure");
    let mut before = super::check_with(&joined, analysis);
    analysis.ensure_active()?;
    // La grille du contrôle suit la boîte du modèle, que le déplacement change : des faces à la limite
    // de sa précision s'y écrasent, sur le morceau comme ailleurs. Elles partent sans changer la forme.
    if before.open_edges == 0 && (before.degenerate > 0 || before.duplicate_faces > 0) {
        analysis.phase("Nettoyage avant la soudure");
        joined = super::repair_surface(&joined, smooth, false, analysis).0;
        before = super::check_with(&joined, analysis);
        analysis.ensure_active()?;
    }
    ensure!(before.local_ready(), "Le modèle a des défauts : le réparer d'abord");
    ensure!(!before.intersections_limited, "Le contrôle du modèle est resté incomplet ; le modèle est conservé");
    let fixed = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        arrange(&joined, before, analysis, 1, None, false, false, Some(region(piece)))
    }))
    .unwrap_or_else(|_| Err(anyhow::anyhow!("La soudure a rencontré une configuration numérique ambiguë ; le modèle est conservé")))?;
    analysis.ensure_active()?;
    Ok(fixed)
}

/// Boîte à peine élargie autour d'un maillage.
fn region(mesh: &Mesh) -> [DVec3; 2] {
    let (lo, hi) = mesh.positions.iter().fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(lo, hi), p| {
        let p = Vec3::from(*p).as_dvec3();
        (lo.min(p), hi.max(p))
    });
    let margin = DVec3::splat((hi - lo).length() * 1e-3);
    [lo - margin, hi + margin]
}

pub(super) fn repair_checked(
    source: &Mesh,
    before: Report,
    analysis: Analysis<'_>,
) -> Result<Fixed> {
    repair_policy(source, before, analysis, false, true)
}

pub(super) fn repair_for_print(
    source: &Mesh,
    before: Report,
    analysis: Analysis<'_>,
    remove_fragments: bool,
) -> Result<Fixed> {
    repair_policy(source, before, analysis, true, remove_fragments)
}

fn repair_policy(
    source: &Mesh,
    before: Report,
    analysis: Analysis<'_>,
    reorient: bool,
    remove_fragments: bool,
) -> Result<Fixed> {
    analysis.ensure_active()?;
    let fixed = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| solve(source, before, analysis,reorient,remove_fragments)))
        .unwrap_or_else(|_| Err(anyhow::anyhow!("La découpe locale a rencontré une configuration numérique ambiguë ; le modèle est conservé")))
        ?;
    analysis.ensure_active()?;
    Ok(fixed)
}

fn solve(
    source: &Mesh,
    before: Report,
    analysis: Analysis<'_>,
    reorient: bool,
    remove_fragments: bool,
) -> Result<Fixed> {
    // Les faces trop minces pour le fichier sont recousues d'abord : la découpe ne sait pas les traiter.
    let cuttable = |r: &Report| r.local_ready() && !r.intersections_limited && r.intersections > 0;
    let zipped = cuttable(&before)
        .then(|| super::zip_unstored_faces(source, analysis))
        .flatten()
        .map(|mesh| {
            let report = super::check_with(&mesh, analysis);
            (mesh, report)
        })
        .filter(|(_, report)| cuttable(report));
    let (source, before) = match &zipped {
        Some((mesh, report)) => (mesh, *report),
        None => (source, before),
    };
    if before.local_ready()
        && !before.intersections_limited
        && before.intersections > 0
        && (before.nonmanifold > 0 || before.vertex_contacts > 0)
    {
        analysis.phase("Préparation des contacts");
        let (prepared, separated) =
            super::contacts::prepare_arrangement(source.clone(), before, analysis);
        if separated.edges > 0 || separated.vertices > 0 {
            let w = super::weld(source);
            let (tris, _, _) = super::clean_tris(source, &w, None);
            let graph = super::Graph::new(&tris);
            let mut affected = vec![false; w.pos.len()];
            for &v in &graph.contact_vertices {
                affected[v as usize] = true;
            }
            for fan in super::vertex_fans(&tris, &graph, w.pos.len()) {
                affected[fan.vertex as usize] = true;
            }
            let tree = Bvh::build(&source.positions, &source.indices);
            for pair in super::intersections::pairs(source, &w.id, &tree, analysis)? {
                for tri in [pair.a, pair.b] {
                    for &v in &source.indices[tri * 3..tri * 3 + 3] {
                        affected[w.id[v as usize] as usize] = true;
                    }
                }
            }
            // Découpe et soudure autour de chaque jonction : les faces de cette
            // étoile peuvent changer, toutes les autres faces saines restent exactes.
            let protected: Vec<_> = source
                .indices
                .chunks_exact(3)
                .map(|t| t.iter().all(|&v| !affected[w.id[v as usize] as usize]))
                .collect();
            let prepared_report = separated
                .checked
                .expect("Le maillage préparé a été contrôlé");
            let fixed = arrange(
                &prepared,
                prepared_report,
                analysis,
                1,
                None,
                reorient,
                remove_fragments,
                None,
            )?;
            {
                analysis.phase("Vérification des faces conservées");
                // Les faces devenues internes sont retirées par le booléen.
                // Les autres faces hors zone de défaut doivent rester exactes.
                let tree = Bvh::build(&prepared.positions, &prepared.indices);
                let available: FxMap<_, ()> = textures(&fixed.mesh)
                    .into_iter()
                    .enumerate()
                    .map(|(i, t)| (triangle_bits(&fixed.mesh, i, t), ()))
                    .collect();
                let source_textures = textures(source);
                let protected: Vec<_> = protected
                    .into_iter()
                    .enumerate()
                    .map(|(i, p)| {
                        if !p {
                            return Ok(false);
                        }
                        if available.contains_key(&triangle_bits(source, i, source_textures[i])) {
                            return Ok(true);
                        }
                        let t = points(source, i);
                        let n = (t[1] - t[0]).cross(t[2] - t[0]).normalize_or_zero();
                        let c = (t[0] + t[1] + t[2]) / 3.0;
                        let offset = w.diag * 1e-8;
                        Ok(inside(&prepared, &tree, c + n * offset)?
                            != inside(&prepared, &tree, c - n * offset)?)
                    })
                    .collect::<Result<Vec<_>>>()?;
                let (mut mesh, unchanged) =
                    restore_original_faces(source, &fixed.mesh, &protected, reorient)?;
                compact(&mut mesh);
                let report = super::check_with(&mesh, analysis);
                ensure!(
                    acceptable(report, before, reorient, remove_fragments),
                    "Les raccords préparés n'ont pas pu être recousus ; le modèle est conservé"
                );
                return Ok(Fixed {
                    mesh,
                    report,
                    cut_faces: fixed.cut_faces,
                    unchanged_faces: unchanged,
                });
            }
        }
    }
    arrange(
        source,
        before,
        analysis,
        1,
        None,
        reorient,
        remove_fragments,
        None,
    )
}

#[derive(Clone)]
struct Fragment {
    v: [u32; 3],
    source: usize,
}

struct Registry {
    points: Vec<DVec3>,
    grid: FxMap<[i64; 3], Vec<u32>>,
    origin: DVec3,
    tol: f64,
}

impl Registry {
    fn key(&self, p: DVec3) -> [i64; 3] {
        let p = (p - self.origin) / self.tol;
        [p.x.round() as i64, p.y.round() as i64, p.z.round() as i64]
    }
    fn add(&mut self, p: DVec3) -> u32 {
        let key = self.key(p);
        let mut nearest = (self.tol * self.tol, None);
        for x in -1..=1 {
            for y in -1..=1 {
                for z in -1..=1 {
                    if let Some(ids) = self.grid.get(&[key[0] + x, key[1] + y, key[2] + z]) {
                        for &id in ids {
                            let d = self.points[id as usize].distance_squared(p);
                            if d <= nearest.0 {
                                nearest = (d, Some(id));
                            }
                        }
                    }
                }
            }
        }
        if let Some(id) = nearest.1 {
            return id;
        }
        let id = self.points.len() as u32;
        self.points.push(p);
        self.grid.entry(key).or_default().push(id);
        id
    }
}

fn points(m: &Mesh, tri: usize) -> [DVec3; 3] {
    let t = &m.indices[tri * 3..tri * 3 + 3];
    [t[0], t[1], t[2]].map(|v| Vec3::from(m.positions[v as usize]).as_dvec3())
}

fn bary(p: DVec3, t: [DVec3; 3]) -> [f64; 3] {
    let (a, b, c) = (t[1] - t[0], t[2] - t[0], p - t[0]);
    let (aa, ab, bb, ac, bc) = (a.dot(a), a.dot(b), b.dot(b), a.dot(c), b.dot(c));
    let d = aa * bb - ab * ab;
    if d.abs() < 1e-40 {
        return [1.0, 0.0, 0.0];
    }
    let (v, w) = ((bb * ac - ab * bc) / d, (aa * bc - ab * ac) / d);
    [1.0 - v - w, v, w]
}

fn coplanar_lines(a: [DVec3; 3], b: [DVec3; 3]) -> Option<Vec<[DVec3; 2]>> {
    let n = super::intersections::shared_plane(a, b)?;
    let axis = n.abs().max_position();
    let proj = |p: DVec3| DVec2::new(p[(axis + 1) % 3], p[(axis + 2) % 3]);
    let cross = |a: DVec2, b: DVec2| a.x * b.y - a.y * b.x;
    let sign = cross(proj(b[1] - b[0]), proj(b[2] - b[0])).signum();
    let mut poly = a.to_vec();
    for k in 0..3 {
        let (p, q) = (proj(b[k]), proj(b[(k + 1) % 3]));
        let side = |v: DVec3| cross(q - p, proj(v) - p) * sign;
        let old = std::mem::take(&mut poly);
        if old.is_empty() {
            return Some(Vec::new());
        }
        let mut prev = *old.last().unwrap();
        let mut dp = side(prev);
        for cur in old {
            let dc = side(cur);
            if (dc >= 0.0) != (dp >= 0.0) {
                poly.push(prev.lerp(cur, dp / (dp - dc)));
            }
            if dc >= 0.0 {
                poly.push(cur);
            }
            prev = cur;
            dp = dc;
        }
    }
    Some(
        (0..poly.len())
            .map(|i| [poly[i], poly[(i + 1) % poly.len()]])
            .collect(),
    )
}

/// Une nappe qui n'est dans aucun volume, d'un côté comme de l'autre, ne se retire que si le
/// résultat la recouvre : une paroi fine dont une face est doublée paraît « dehors » des deux côtés,
/// et la retirer laisserait un trou dans ce qu'on voit.
fn removes_a_visible_wall(
    source: &Mesh,
    tree: &Bvh,
    result: &Mesh,
    fragments: &[Fragment],
    removed: &FxMap<usize, (f64, usize, f64, Vec<usize>)>,
    diag: f64,
) -> bool {
    let total: f64 = (0..source.triangle_count())
        .map(|t| {
            let p = points(source, t);
            (p[1] - p[0]).cross(p[2] - p[0]).length() / 2.0
        })
        .sum();
    let mut result_tree = None;
    for (area, sample, _, members) in removed.values() {
        let (area, sample) = (*area, *sample);
        if area <= total * 1e-4 {
            continue;
        }
        let p = fragments[sample].v.map(|v| Vec3::from(result.positions[v as usize]).as_dvec3());
        let normal = (p[1] - p[0]).cross(p[2] - p[0]);
        let Some(n) = normal.try_normalize() else { continue };
        let longest = (p[1] - p[0]).length().max((p[2] - p[0]).length()).max((p[2] - p[1]).length());
        let c = (p[0] + p[1] + p[2]) / 3.0;
        let offset = (diag * 1e-7).min(normal.length() / longest * 0.02).max(diag * 1e-12);
        if winding_at(source, tree, c + n * offset) != Some(0) || winding_at(source, tree, c - n * offset) != Some(0) {
            continue;
        }
        let result_tree = result_tree.get_or_insert_with(|| Bvh::build(&result.positions, &result.indices));
        if matches!(inside(result, result_tree, c), Ok(false)) && !covered(result, result_tree, fragments, members, diag) {
            return true;
        }
    }
    false
}

/// Vrai si le reste du modèle passe juste derrière toute la nappe, ou la cache : une feuille
/// plaquée sur une autre surface (un fond, une image collée sur un panneau), dont un coin peut
/// s'enfoncer dans une planche voisine. La retirer déplace ce qu'on voit de moins d'un millième de
/// la taille du modèle, comme l'écart de forme toléré ailleurs. Une paroi sans rien derrière, elle,
/// laisserait un trou.
fn covered(result: &Mesh, tree: &Bvh, fragments: &[Fragment], members: &[usize], diag: f64) -> bool {
    let reach = diag * 1e-3;
    members.iter().all(|&i| {
        let p = fragments[i].v.map(|v| Vec3::from(result.positions[v as usize]));
        [p[0], p[1], p[2], (p[0] + p[1] + p[2]) / 3.0].iter().all(|&q| {
            f64::from(tree.closest_point(&result.positions, &result.indices, q).distance(q)) <= reach
                || matches!(inside(result, tree, q.as_dvec3()), Ok(true))
        })
    })
}

struct Builder<'a> {
    source: &'a Mesh,
    mesh: Mesh,
    registry: Registry,
    geo: Vec<u32>,
    attrs: FxMap<[u32; 8], u32>,
}

impl Builder<'_> {
    fn key(&self, geo: u32, n: Vec3, uv: [f32; 2], c: [u8; 4]) -> [u32; 8] {
        [
            geo,
            (uv[0] + 0.0).to_bits(),
            (uv[1] + 0.0).to_bits(),
            u32::from_le_bytes(c),
            (n.x + 0.0).to_bits(),
            (n.y + 0.0).to_bits(),
            (n.z + 0.0).to_bits(),
            0,
        ]
    }
    fn vertex(&mut self, tri: usize, p: DVec3) -> u32 {
        let geo = self.registry.add(p);
        let p = self.registry.points[geo as usize];
        let t = &self.source.indices[tri * 3..tri * 3 + 3];
        let mut b = bary(p, points(self.source, tri));
        for v in &mut b {
            *v = v.clamp(0.0, 1.0);
        }
        let sum = b.iter().sum::<f64>();
        for v in &mut b {
            *v /= sum;
        }
        let mut n = Vec3::ZERO;
        let mut uv = [0.0; 2];
        let mut c = [0.0; 4];
        for k in 0..3 {
            n += Vec3::from(self.mesh.normals[t[k] as usize]) * b[k] as f32;
            if let Some(src) = &self.source.uvs {
                for j in 0..2 {
                    uv[j] += src[t[k] as usize][j] * b[k] as f32;
                }
            }
            let color = self
                .source
                .colors
                .as_ref()
                .map_or(DEFAULT_COLOR, |c| c[t[k] as usize]);
            for j in 0..4 {
                c[j] += f64::from(color[j]) * b[k];
            }
        }
        n = n.normalize_or_zero();
        let c = c.map(|c| c.round().clamp(0.0, 255.0) as u8);
        self.attribute_vertex(geo, n, uv, c)
    }
    fn attribute_vertex(&mut self, geo: u32, n: Vec3, uv: [f32; 2], c: [u8; 4]) -> u32 {
        let key = self.key(geo, n, uv, c);
        if let Some(&id) = self.attrs.get(&key) {
            return id;
        }
        let id = self.mesh.positions.len() as u32;
        self.mesh
            .positions
            .push(self.registry.points[geo as usize].as_vec3().into());
        self.mesh.normals.push(n.into());
        self.geo.push(geo);
        if let Some(dst) = &mut self.mesh.uvs {
            dst.push(uv);
        }
        if let Some(dst) = &mut self.mesh.colors {
            dst.push(c);
        }
        self.attrs.insert(key, id);
        id
    }
    fn flip_vertex(&mut self, v: u32) -> u32 {
        let i = v as usize;
        let uv = self.mesh.uvs.as_ref().map_or([0.0; 2], |u| u[i]);
        let c = self.mesh.colors.as_ref().map_or(DEFAULT_COLOR, |c| c[i]);
        self.attribute_vertex(self.geo[i], -Vec3::from(self.mesh.normals[i]), uv, c)
    }
    fn split(&mut self, tri: usize, lines: &[[DVec3; 2]]) -> Result<Vec<[u32; 3]>> {
        let p = points(self.source, tri);
        let Some(n) = (p[1] - p[0]).cross(p[2] - p[0]).try_normalize() else {
            return Ok(Vec::new());
        };
        let u = (p[1] - p[0]).normalize();
        let v = n.cross(u);
        let to_2d = |q: DVec3| Point2::new((q - p[0]).dot(u), (q - p[0]).dot(v));
        let mut cdt = ConstrainedDelaunayTriangulation::<Point2<f64>>::new();
        let corners = p
            .map(|p| cdt.insert(to_2d(p)))
            .into_iter()
            .collect::<std::result::Result<Vec<_>, _>>()?;
        let mut constraints = Vec::new();
        // Le point exact de chaque sommet posé par une trace. Une trace calculée sur une autre face
        // tombe à l'arrondi du fichier près de celle-ci, à côté de son plan ou juste hors d'un de ses
        // côtés : le point doit rester le même dans toutes les faces qui le reçoivent, ou le raccord
        // s'ouvre de l'épaisseur de cet arrondi.
        let near = super::intersections::rounding_of(p);
        let mut placed = HashMap::new();
        // Ceux de ces points qui tombent juste hors de la face : ils sont sur un de ses côtés.
        let mut beyond = std::collections::HashSet::new();
        'lines: for line in lines {
            let mut ids = Vec::new();
            for &q in line {
                let raw = bary(q, p);
                let mut b = raw.map(|b| b.clamp(0.0, 1.0));
                let sum = b.iter().sum::<f64>();
                for b in &mut b {
                    *b /= sum;
                }
                // L'écart se juge en distance : sur une face très fine, les coordonnées
                // barycentriques amplifient l'arrondi. Une trace vraiment hors de la face est
                // laissée de côté : le croisement reste compté et sera repris par la chirurgie,
                // au lieu de faire échouer la découpe de tout le modèle.
                let size = (p[1] - p[0]).length().max((p[2] - p[0]).length());
                let inside = p[0] * b[0] + p[1] * b[1] + p[2] * b[2];
                if (inside - q).length() > size * 1e-5 {
                    continue 'lines;
                }
                // Deux traces calculées sur des faces différentes donnent le même point à un
                // arrondi près : le confondre d'abord, sinon la triangulation reçoit deux sommets
                // presque superposés et ne sait plus les relier.
                let apart = (inside - q).length();
                let shared = apart > self.registry.tol && apart <= near;
                let id = self.registry.add(if shared { q } else { inside });
                let snapped = self.registry.points[id as usize];
                let handle = cdt.insert(to_2d(snapped))?;
                placed.insert(handle, snapped);
                if shared && raw.iter().any(|&b| b < 0.0) {
                    beyond.insert(handle);
                }
                ids.push(handle);
            }
            if ids[0] != ids[1] {
                constraints.push([ids[0], ids[1]]);
            }
        }
        // Un point posé sur un côté ou sur une trace n'y est qu'à un arrondi près : relié d'un bout à
        // l'autre, le côté passerait à côté de lui. Il faut passer par lui, sinon la face voisine,
        // qui le porte aussi, ne se raccorde pas (jonction en T).
        let all: Vec<_> = cdt.fixed_vertices().collect();
        let tol = self.registry.tol;
        let through = |cdt: &ConstrainedDelaunayTriangulation<Point2<f64>>, a, b| {
            let at = |h| {
                let q = cdt.vertex(h).position();
                DVec2::new(q.x, q.y)
            };
            let (pa, d) = (at(a), at(b) - at(a));
            let length = d.length_squared();
            let mut on: Vec<(f64, _)> = all
                .iter()
                .filter(|&&h| h != a && h != b)
                .filter_map(|&h| {
                    let t = (at(h) - pa).dot(d) / length;
                    let reach = if beyond.contains(&h) { near } else { tol };
                    (t > 0.0 && t < 1.0 && (pa + d * t).distance(at(h)) <= reach).then_some((t, h))
                })
                .collect();
            on.sort_by(|x, y| x.0.total_cmp(&y.0));
            let mut path = vec![a];
            path.extend(on.into_iter().map(|(_, h)| h));
            path.push(b);
            path
        };
        let mut sides = Vec::new();
        for k in 0..3 {
            sides.push(through(&cdt, corners[k], corners[(k + 1) % 3]));
        }
        let traces: Vec<_> = constraints.iter().map(|&[a, b]| through(&cdt, a, b)).collect();
        for path in sides.iter().chain(&traces) {
            for step in path.windows(2) {
                cdt.add_constraint_and_split(step[0], step[1], |p| p);
            }
        }
        ensure!(
            cdt.num_inner_faces() <= 4096,
            "Une face nécessite trop de subdivisions locales"
        );
        open_needles(&mut cdt, p.map(|q| {
            let q = to_2d(q);
            DVec2::new(q.x, q.y)
        }), self.registry.tol)?;
        // Un point posé juste hors d'un côté élargit la triangulation d'une aiguille qui n'appartient
        // pas à la face : tout ce qu'on atteint depuis le dehors sans franchir un côté est écarté.
        let mut outside = std::collections::HashSet::new();
        let mut stack: Vec<_> = cdt
            .inner_faces()
            .filter(|face| {
                face.adjacent_edges()
                    .iter()
                    .any(|e| e.rev().face().is_outer() && !e.is_constraint_edge())
            })
            .map(|face| face.fix())
            .collect();
        while let Some(face) = stack.pop() {
            if !outside.insert(face) {
                continue;
            }
            for e in cdt.face(face).adjacent_edges() {
                if !e.is_constraint_edge() {
                    if let Some(next) = e.rev().face().as_inner() {
                        stack.push(next.fix());
                    }
                }
            }
        }
        let mut result = Vec::new();
        for face in cdt.inner_faces() {
            if outside.contains(&face.fix()) {
                continue;
            }
            let q = face.vertices().map(|vertex| {
                let q = vertex.position();
                placed.get(&vertex.fix()).copied().unwrap_or(p[0] + u * q.x + v * q.y)
            });
            if bary((q[0] + q[1] + q[2]) / 3.0, p)
                .iter()
                .any(|&b| b < -1e-8)
            {
                continue;
            }
            if (q[1] - q[0]).cross(q[2] - q[0]).length_squared() < self.registry.tol.powi(4) * 1e-4
            {
                continue;
            }
            let mut t = q.map(|q| self.vertex(tri, q));
            let [a, b, c] = t.map(|i| Vec3::from(self.mesh.positions[i as usize]).as_dvec3());
            if (b - a).cross(c - a).dot(n) < 0.0 {
                t.swap(1, 2);
            }
            if t[0] != t[1] && t[0] != t[2] && t[1] != t[2] {
                result.push(t);
            }
        }
        Ok(result)
    }
}

/// Une longue face recoupée le long de ses grands côtés se triangule en éventail : un petit segment
/// de la trace, couché dans le sens de la face, est relié au coin d'en face, très loin, et presque
/// dans son alignement. Ces aiguilles ont une vraie aire, mais le contrôle les compte comme plates,
/// et la chirurgie les retirerait avec tout leur voisinage : la longue face entière. Un point est
/// posé en face du petit côté, à une fraction de sa longueur : vu du coin lointain, le petit côté
/// n'est plus couché, et les deux nouvelles faces ont une vraie largeur. Aucun côté de la face ni
/// aucune trace ne reçoit de point : la face voisine et l'autre pièce n'ont rien à raccorder, et la
/// forme ne bouge pas.
fn open_needles(cdt: &mut ConstrainedDelaunayTriangulation<Point2<f64>>, face: [DVec2; 3], tol: f64) -> Result<()> {
    /// Marge sur la règle des faces plates : les sommets seront ensuite arrondis au fichier.
    const MARGIN: f64 = 16.0;
    const ROUNDS: usize = 8;
    /// Le point est posé à la moitié de la longueur du petit côté, puis plus près s'il ne tient pas.
    const HALVINGS: usize = 8;
    /// Une retouche cosmétique : passé cette taille, la face reste comme elle est.
    const MAX_FACES: usize = 8192;
    let [o, e1, e2] = [face[0], face[1] - face[0], face[2] - face[0]];
    let det = e1.perp_dot(e2);
    let within = |q: DVec2| {
        let (s, t) = ((q - o).perp_dot(e2) / det, e1.perp_dot(q - o) / det);
        s > 0.0 && t > 0.0 && s + t < 1.0
    };
    let to = |p: Point2<f64>| DVec2::new(p.x, p.y);
    let flat = |f: [DVec2; 3]| {
        let [a, b, c] = f;
        let l2 = (b - a).length_squared().max((c - b).length_squared()).max((a - c).length_squared());
        (b - a).perp_dot(c - a).abs() <= super::FLAT * MARGIN * l2
    };
    let needles = |cdt: &ConstrainedDelaunayTriangulation<Point2<f64>>| {
        cdt.inner_faces()
            .map(|f| f.positions().map(to))
            .filter(|&[a, b, c]| within((a + b + c) / 3.0) && flat([a, b, c]))
            .count()
    };
    let mut left = needles(cdt);
    for _ in 0..ROUNDS {
        if left == 0 {
            return Ok(());
        }
        // Les côtés et les traces : un point posé tout près d'eux y ferait une nouvelle aiguille.
        let walls: Vec<[DVec2; 2]> = cdt
            .undirected_edges()
            .filter(|e| e.is_constraint_edge())
            .map(|e| e.positions().map(to))
            .collect();
        let apart = |q: DVec2, gap: f64| {
            walls.iter().all(|&[a, b]| {
                let d = b - a;
                let t = ((q - a).dot(d) / d.length_squared()).clamp(0.0, 1.0);
                (a + d * t).distance(q) > gap
            })
        };
        let mut points: Vec<DVec2> = cdt
            .inner_faces()
            .filter_map(|f| {
                let [a, b, c] = f.positions().map(to);
                if !within((a + b + c) / 3.0) || !flat([a, b, c]) {
                    return None;
                }
                // Le plus petit côté, et le sommet d'en face.
                let [u, v, far] = [[a, b, c], [b, c, a], [c, a, b]]
                    .into_iter()
                    .min_by(|x, y| x[0].distance_squared(x[1]).total_cmp(&y[0].distance_squared(y[1])))?;
                let (middle, along) = ((u + v) / 2.0, v - u);
                let mut normal = along.perp().normalize_or_zero();
                if normal.dot(far - middle) < 0.0 {
                    normal = -normal;
                }
                let mut h = along.length() / 2.0;
                for _ in 0..HALVINGS {
                    let q = middle + normal * h;
                    if within(q) && apart(q, (h / 2.0).max(4.0 * tol)) {
                        return Some(q);
                    }
                    h /= 2.0;
                }
                None
            })
            .collect();
        if points.is_empty() {
            return Ok(());
        }
        points.sort_by(|p, q| p.x.total_cmp(&q.x).then(p.y.total_cmp(&q.y)));
        points.dedup();
        // Un tour qui ne réduit pas les aiguilles en a créé ailleurs : il est annulé.
        let mut next = cdt.clone();
        for q in points {
            next.insert(Point2::new(q.x, q.y))?;
        }
        let now = needles(&next);
        if now >= left || next.num_inner_faces() > MAX_FACES {
            break;
        }
        *cdt = next;
        left = now;
    }
    Ok(())
}

fn ray_box(o: DVec3, d: DVec3, n: &crate::bvh::Node) -> bool {
    let (mut lo, mut hi) = (0.0f64, f64::INFINITY);
    for k in 0..3 {
        let (a, b) = (
            (f64::from(n.min[k]) - o[k]) / d[k],
            (f64::from(n.max[k]) - o[k]) / d[k],
        );
        lo = lo.max(a.min(b));
        hi = hi.min(a.max(b));
        if lo > hi {
            return false;
        }
    }
    true
}

fn ray_winding(source: &Mesh, tree: &Bvh, o: DVec3, d: DVec3) -> Option<i32> {
    let mut stack = vec![0usize];
    let mut winding = 0i32;
    while let Some(index) = stack.pop() {
        let node = &tree.nodes[index];
        if !ray_box(o, d, node) {
            continue;
        }
        if node.count == 0 {
            stack.extend([node.left_first as usize, node.left_first as usize + 1]);
            continue;
        }
        for &tri in &tree.tris[node.left_first as usize..(node.left_first + node.count) as usize] {
            let p = points(source, tri as usize);
            let (a, b) = (p[1] - p[0], p[2] - p[0]);
            let h = d.cross(b);
            let det = a.dot(h);
            if det.abs() < a.cross(b).length() * 1e-12 {
                continue;
            }
            let s = o - p[0];
            let u = s.dot(h) / det;
            let q = s.cross(a);
            let v = d.dot(q) / det;
            let t = b.dot(q) / det;
            if t <= 0.0 || u < -1e-12 || v < -1e-12 || u + v > 1.0 + 1e-12 {
                continue;
            }
            if u.abs() < 1e-10 || v.abs() < 1e-10 || (1.0 - u - v).abs() < 1e-10 {
                return None;
            }
            winding += if a.cross(b).dot(d) > 0.0 { 1 } else { -1 };
        }
    }
    Some(winding)
}

const RAYS: [[f64; 3]; 4] = [
    [0.739, 0.391, 0.549],
    [-0.183, 0.872, 0.453],
    [0.321, -0.519, 0.793],
    [0.617, 0.701, -0.359],
];

/// L'enroulement en `p` quand deux rayons au moins s'accordent.
fn winding_at(source: &Mesh, tree: &Bvh, p: DVec3) -> Option<i32> {
    let mut seen = Vec::new();
    for d in RAYS {
        if let Some(w) = ray_winding(source, tree, p, DVec3::from(d).normalize()) {
            if seen.contains(&w) {
                return Some(w);
            }
            seen.push(w);
        }
    }
    None
}

pub(super) fn inside(source: &Mesh, tree: &Bvh, p: DVec3) -> Result<bool> {
    let mut votes = Vec::new();
    for d in RAYS {
        // Un lobe retourné d'une nappe repliée a un enroulement négatif : le
        // conserver créerait quatre faces autour de sa ligne de contact.
        if let Some(w) = ray_winding(source, tree, p, DVec3::from(d).normalize()) {
            votes.push(w > 0);
        }
        let yes = votes.iter().filter(|&&v| v).count();
        let no = votes.len() - yes;
        if yes >= 2 {
            return Ok(true);
        }
        if no >= 2 {
            return Ok(false);
        }
    }
    bail!("Impossible de classer une nappe locale avec assez de certitude")
}

fn root(parent: &mut [usize], mut i: usize) -> usize {
    while parent[i] != i {
        parent[i] = parent[parent[i]];
        i = parent[i];
    }
    i
}

fn vertex_bits(m: &Mesh, v: u32) -> [u32; 9] {
    let i = v as usize;
    let p = m.positions[i].map(|x| (x + 0.0).to_bits());
    let n = m.normals[i].map(|x| (x + 0.0).to_bits());
    let u = m
        .uvs
        .as_ref()
        .map_or([0.0; 2], |u| u[i])
        .map(|x| (x + 0.0).to_bits());
    [
        p[0],
        p[1],
        p[2],
        n[0],
        n[1],
        n[2],
        u[0],
        u[1],
        u32::from_le_bytes(m.colors.as_ref().map_or(DEFAULT_COLOR, |c| c[i])),
    ]
}

fn textures(m: &Mesh) -> Vec<Option<usize>> {
    let mut out = vec![None; m.triangle_count()];
    for p in &m.parts {
        out[p.first as usize / 3..(p.first + p.count) as usize / 3].fill(p.texture);
    }
    out
}

fn triangle_bits(m: &Mesh, tri: usize, texture: Option<usize>) -> [u32; 28] {
    let t = &m.indices[tri * 3..tri * 3 + 3];
    let v = [t[0], t[1], t[2]].map(|v| vertex_bits(m, v));
    let first = (0..3)
        .min_by_key(|&i| [v[i], v[(i + 1) % 3], v[(i + 2) % 3]])
        .unwrap();
    let mut key = [0; 28];
    for i in 0..3 {
        key[i * 9..i * 9 + 9].copy_from_slice(&v[(i + first) % 3]);
    }
    key[27] = texture.map_or(u32::MAX, |t| t as u32);
    key
}

fn geometry_bits(m: &Mesh, tri: usize, texture: Option<usize>) -> [u32; 10] {
    let t = &m.indices[tri * 3..tri * 3 + 3];
    let v = [t[0], t[1], t[2]].map(|v| m.positions[v as usize].map(|x| (x + 0.0).to_bits()));
    let first = (0..3)
        .min_by_key(|&i| [v[i], v[(i + 1) % 3], v[(i + 2) % 3]])
        .unwrap();
    let mut key = [0; 10];
    for i in 0..3 {
        key[i * 3..i * 3 + 3].copy_from_slice(&v[(i + first) % 3]);
    }
    key[9] = texture.map_or(u32::MAX, |t| t as u32);
    key
}

/// Réintégrer des raccords nettoyés sans perdre les faces et quads d'origine.
/// Les faces protégées gardent leurs positions ; seul le parcours complet peut en corriger le sens.
fn restore_original_faces(
    source: &Mesh,
    cleaned: &Mesh,
    protected: &[bool],
    reorient: bool,
) -> Result<(Mesh, usize)> {
    let (src_tex, dst_tex) = (textures(source), textures(cleaned));
    let mut available: FxMap<[u32; 28], Vec<usize>> = HashMap::default();
    for (i, &tex) in dst_tex.iter().enumerate() {
        available
            .entry(triangle_bits(cleaned, i, tex))
            .or_default()
            .push(i);
    }
    let mut matched = vec![None; source.triangle_count()];
    let mut reversed = vec![false; source.triangle_count()];
    let mut used = vec![false; cleaned.triangle_count()];
    for i in 0..source.triangle_count() {
        if let Some(j) = available
            .get_mut(&triangle_bits(source, i, src_tex[i]))
            .and_then(Vec::pop)
        {
            matched[i] = Some(j);
            used[j] = true;
        }
    }
    // Le nettoyage peut recalculer une normale sans déplacer la face. Restaurer
    // alors tous ses attributs d'origine au lieu de la traiter comme déplacée.
    let mut geometry: FxMap<[u32; 10], Vec<usize>> = HashMap::default();
    for (i, &tex) in dst_tex.iter().enumerate().filter(|(i, _)| !used[*i]) {
        geometry
            .entry(geometry_bits(cleaned, i, tex))
            .or_default()
            .push(i);
    }
    for i in 0..source.triangle_count() {
        if protected[i] && matched[i].is_none() {
            if reorient {
                let mut key = geometry_bits(source, i, src_tex[i]);
                for k in 0..3 {
                    key.swap(k + 3, k + 6);
                }
                if let Some(j) = geometry.get_mut(&key).and_then(Vec::pop) {
                    matched[i] = Some(j);
                    used[j] = true;
                    reversed[i] = true;
                }
            }
        }
        if protected[i] && matched[i].is_none() {
            if let Some(j) = geometry
                .get_mut(&geometry_bits(source, i, src_tex[i]))
                .and_then(Vec::pop)
            {
                matched[i] = Some(j);
                used[j] = true;
            }
        }
        if protected[i] && matched[i].is_none() {
            bail!(
                "Le nettoyage déplacerait une face hors de la zone locale ; le modèle est conservé"
            );
        }
    }
    let mut out = source.clone();
    out.indices.clear();
    out.parts.clear();
    out.faces = source.faces.as_ref().map(|_| Vec::new());
    let mut vertices: FxMap<[u32; 9], u32> = HashMap::default();
    for i in 0..out.positions.len() {
        vertices
            .entry(vertex_bits(&out, i as u32))
            .or_insert(i as u32);
    }
    let append = |out: &mut Mesh, t: [u32; 3], tex: Option<usize>| {
        match out.parts.last_mut() {
            Some(p) if p.texture == tex => p.count += 3,
            _ => out.parts.push(Part {
                first: out.indices.len() as u32,
                count: 3,
                texture: tex,
            }),
        }
        out.indices.extend(t);
    };
    for poly in source.polygons() {
        let n = poly.verts().len() - 2;
        let intact = (poly.tri..poly.tri + n).all(|i| matched[i].is_some() && !reversed[i]);
        let mut emitted = 0;
        for i in poly.tri..poly.tri + n {
            if matched[i].is_some() {
                let t = &source.indices[i * 3..i * 3 + 3];
                let mut ids = [t[0], t[1], t[2]];
                if reversed[i] {
                    // Le parcours complet peut réorienter une nappe. Garder
                    // exactement ses positions, couleurs et UV, avec normales retournées.
                    for v in &mut ids {
                        let old = *v as usize;
                        let normal = source.normals[old].map(|n| -n);
                        let mut key = vertex_bits(source, *v);
                        for k in 0..3 {
                            key[k + 3] = (normal[k] + 0.0).to_bits();
                        }
                        *v = *vertices.entry(key).or_insert_with(|| {
                            let id = out.positions.len() as u32;
                            out.positions.push(source.positions[old]);
                            out.normals.push(normal);
                            if let Some(uv) = &mut out.uvs {
                                uv.push(source.uvs.as_ref().unwrap()[old]);
                            }
                            if let Some(c) = &mut out.colors {
                                c.push(source.colors.as_ref().unwrap()[old]);
                            }
                            id
                        });
                    }
                    ids.swap(1, 2);
                }
                append(&mut out, ids, src_tex[i]);
                emitted += 1;
            }
        }
        if let Some(faces) = &mut out.faces {
            if intact {
                faces.push((n + 2) as u8);
            } else {
                faces.extend(std::iter::repeat_n(3, emitted));
            }
        }
    }
    for (tri, t) in cleaned.indices.chunks_exact(3).enumerate() {
        if used[tri] {
            continue;
        }
        let mut ids = [0; 3];
        for k in 0..3 {
            let v = t[k];
            let key = vertex_bits(cleaned, v);
            ids[k] = *vertices.entry(key).or_insert_with(|| {
                let i = out.positions.len() as u32;
                out.positions.push(cleaned.positions[v as usize]);
                out.normals.push(cleaned.normals[v as usize]);
                if let Some(u) = &mut out.uvs {
                    u.push(cleaned.uvs.as_ref().unwrap()[v as usize]);
                }
                if let Some(c) = &mut out.colors {
                    c.push(cleaned.colors.as_ref().unwrap()[v as usize]);
                }
                i
            });
        }
        append(&mut out, ids, dst_tex[tri]);
        if let Some(faces) = &mut out.faces {
            faces.push(3);
        }
    }
    Ok((
        out,
        matched
            .iter()
            .enumerate()
            .filter(|(i, m)| m.is_some() && !reversed[*i])
            .count(),
    ))
}

fn compact(m: &mut Mesh) {
    let mut remap = vec![u32::MAX; m.positions.len()];
    for &v in &m.indices {
        remap[v as usize] = 0;
    }
    let mut next = 0u32;
    for (old, id) in remap.iter_mut().enumerate() {
        if *id != u32::MAX {
            *id = next;
            m.positions[next as usize] = m.positions[old];
            m.normals[next as usize] = m.normals[old];
            if let Some(u) = &mut m.uvs {
                u[next as usize] = u[old];
            }
            if let Some(c) = &mut m.colors {
                c[next as usize] = c[old];
            }
            next += 1;
        }
    }
    for v in &mut m.indices {
        *v = remap[*v as usize];
    }
    m.positions.truncate(next as usize);
    m.normals.truncate(next as usize);
    if let Some(u) = &mut m.uvs {
        u.truncate(next as usize);
    }
    if let Some(c) = &mut m.colors {
        c.truncate(next as usize);
    }
}

fn no_worse(after: Report, before: Report) -> bool {
    !after.intersections_limited
        && after.intersections == 0
        && after.open_edges <= before.open_edges
        && after.nonmanifold <= before.nonmanifold
        && after.vertex_contacts <= before.vertex_contacts
        && after.flipped <= before.flipped
        && after.degenerate <= before.degenerate
        && after.duplicate_faces <= before.duplicate_faces
}

fn acceptable(after: Report, before: Report, partial: bool, remove_small: bool) -> bool {
    no_worse(after, before) || (partial && after.cut_improves(before, remove_small))
}

fn same_mesh(a: &Mesh, b: &Mesh) -> bool {
    a.positions == b.positions
        && a.indices == b.indices
        && a.normals == b.normals
        && a.uvs == b.uvs
        && a.colors == b.colors
        && a.parts == b.parts
        && a.faces == b.faces
}

fn cleanup(
    mesh: &Mesh,
    known: Report,
    remove_small: bool,
    seen: &super::intersections::Known<'_>,
    analysis: Analysis<'_>,
) -> Result<(Mesh, Report)> {
    let (topology, _) = super::repair_surface(mesh, true, remove_small, analysis);
    analysis.ensure_active()?;
    let checked = if same_mesh(mesh, &topology) {
        known
    } else {
        super::check_from(&topology, seen, analysis)
    };
    let (next, separated) = if checked.nonmanifold > 0 || checked.vertex_contacts > 0 {
        super::contacts::separate_checked(topology, checked, analysis, Some(&|m: &Mesh| super::check_from(m, seen, analysis)))
    } else {
        (topology, super::contacts::Separated::default())
    };
    let checked = separated.checked.unwrap_or(checked);
    let vertices = next.positions.len();
    let next = contacts::detach(next, analysis);
    analysis.ensure_active()?;
    let checked = if next.positions.len() == vertices {
        checked
    } else {
        super::check_from(&next, seen, analysis)
    };
    Ok((next, checked))
}

fn arrange(
    source: &Mesh,
    before: Report,
    analysis: Analysis<'_>,
    remaining: usize,
    reference: Option<(&Mesh, &Bvh)>,
    reorient: bool,
    remove_fragments: bool,
    // Ne découper que les croisements qui touchent cette boîte.
    region: Option<[DVec3; 2]>,
) -> Result<Fixed> {
    analysis.ensure_active()?;
    analysis.phase(if remaining == 0 {
        "Découpe des croisements résiduels (passe 2/2)"
    } else {
        "Découpe locale (passe 1/2)"
    });
    ensure!(
        !before.intersections_limited,
        "Le contrôle des croisements doit être complet avant la correction locale"
    );
    if before.intersections == 0 {
        return Ok(Fixed {
            mesh: source.clone(),
            report: before,
            cut_faces: 0,
            unchanged_faces: source.triangle_count(),
        });
    }
    ensure!(
        before.local_ready(),
        "La découpe locale exige une surface fermée, orientée et sans face dégénérée ; le nettoyage n'a pas pu satisfaire ces conditions"
    );
    let w = super::weld(source);
    let tree = Bvh::build(&source.positions, &source.indices);
    let (reference, reference_tree) = reference.unwrap_or((source, &tree));
    analysis.phase(if remaining == 0 {
        "Découpe des croisements résiduels (passe 2/2)"
    } else {
        "Découpe locale (passe 1/2)"
    });
    let mut pairs = super::intersections::pairs(source, &w.id, &tree, analysis)?;
    if let Some([lo, hi]) = region {
        pairs.retain(|p| p.segment.iter().any(|q| q.cmpge(lo).all() && q.cmple(hi).all()));
    }
    // Les maillages tirés de celui-ci gardent la plupart de ses faces : leurs contrôles ne
    // cherchent les croisements qu'autour des faces nouvelles.
    let seen = super::intersections::Known::new(source, &w.id, &tree, pairs.iter().map(|p| (p.a, p.b)));
    let tol = (w.diag * 1e-8).max(1e-20);
    let mut cuts = vec![Vec::new(); source.triangle_count()];
    let mut coplanar = vec![Vec::new(); source.triangle_count()];
    for pair in &pairs {
        let lines = if let Some(lines) =
            coplanar_lines(points(source, pair.a), points(source, pair.b))
        {
            coplanar[pair.a].push(pair.b);
            coplanar[pair.b].push(pair.a);
            lines
        } else {
            vec![pair.segment]
        };
        cuts[pair.a].extend(lines.iter().copied());
        cuts[pair.b].extend(lines);
    }
    // Propager les points de bord aux faces voisines, sans retravailler ailleurs.
    let mut edge_points: FxMap<u64, Vec<DVec3>> = HashMap::default();
    for (tri, lines) in cuts.iter().enumerate() {
        if tri & 4095 == 0 {
            analysis.ensure_active()?;
        }
        let ids = &source.indices[tri * 3..tri * 3 + 3];
        let p = points(source, tri);
        for q in lines.iter().flatten() {
            let b = bary(*q, p);
            for k in 0..3 {
                if b[(k + 2) % 3].abs() < 1e-7 {
                    edge_points
                        .entry(edge_key(
                            w.id[ids[k] as usize],
                            w.id[ids[(k + 1) % 3] as usize],
                        ))
                        .or_default()
                        .push(*q);
                }
            }
        }
    }
    for (tri, ids) in source.indices.chunks_exact(3).enumerate() {
        for k in 0..3 {
            if let Some(points) = edge_points.get(&edge_key(
                w.id[ids[k] as usize],
                w.id[ids[(k + 1) % 3] as usize],
            )) {
                cuts[tri].extend(points.iter().map(|&p| [p, p]));
            }
        }
    }
    let mut registry = Registry {
        points: Vec::new(),
        grid: HashMap::default(),
        origin: w.pos[0],
        tol,
    };
    for &p in &w.pos {
        registry.add(p);
    }
    ensure!(
        registry.points.len() == w.pos.len(),
        "Des sommets sont trop proches pour découper sans les déplacer"
    );
    let mut mesh = source.clone();
    mesh.indices.clear();
    mesh.parts.clear();
    mesh.faces = source.faces.as_ref().map(|_| Vec::new());
    if mesh.normals.len() != mesh.positions.len() {
        mesh.normals = vec![[0.0; 3]; mesh.positions.len()];
    }
    let mut build = Builder {
        source,
        mesh,
        registry,
        geo: w.id.clone(),
        attrs: HashMap::default(),
    };
    for i in 0..source.positions.len() {
        let key = build.key(
            build.geo[i],
            Vec3::from(build.mesh.normals[i]),
            source.uvs.as_ref().map_or([0.0; 2], |u| u[i]),
            source.colors.as_ref().map_or(DEFAULT_COLOR, |c| c[i]),
        );
        build.attrs.entry(key).or_insert(i as u32);
    }
    let mut fragments = Vec::new();
    analysis.detail("Découpe des faces concernées");
    let mut cut_faces = 0;
    for (tri, lines) in cuts.iter().enumerate() {
        if tri & 4095 == 0 {
            analysis.ensure_active()?;
        }
        let ts = if lines.is_empty() {
            let t = &source.indices[tri * 3..tri * 3 + 3];
            vec![[t[0], t[1], t[2]]]
        } else {
            cut_faces += 1;
            build.split(tri, lines)?
        };
        fragments.extend(ts.into_iter().map(|v| Fragment { v, source: tri }));
        ensure!(
            fragments.len() <= source.triangle_count() + 500_000,
            "Trop de fragments pour une correction locale"
        );
    }
    let mut active = vec![true; fragments.len()];
    for (i, f) in fragments.iter().enumerate() {
        let p =
            f.v.map(|v| Vec3::from(build.mesh.positions[v as usize]).as_dvec3());
        let c = (p[0] + p[1] + p[2]) / 3.0;
        if coplanar[f.source].iter().any(|&other| {
            other < f.source && bary(c, points(source, other)).iter().all(|&b| b >= -1e-8)
        }) {
            active[i] = false;
        }
    }
    let mut adjacency: FxMap<u64, (usize, usize, usize)> = HashMap::default();
    analysis.detail("Assemblage des nappes locales");
    for (i, f) in fragments.iter().enumerate().filter(|(i, _)| active[*i]) {
        for k in 0..3 {
            let key = edge_key(
                build.geo[f.v[k] as usize],
                build.geo[f.v[(k + 1) % 3] as usize],
            );
            let e = adjacency.entry(key).or_insert((i, i, 0));
            e.1 = i;
            e.2 += 1;
        }
    }
    let mut parent: Vec<_> = (0..fragments.len()).collect();
    for &(a, b, count) in adjacency.values() {
        if count == 2 {
            let a = root(&mut parent, a);
            let b = root(&mut parent, b);
            parent[b] = a;
        }
    }
    let mut samples: FxMap<usize, (usize, f64)> = HashMap::default();
    for (i, f) in fragments.iter().enumerate().filter(|(i, _)| active[*i]) {
        let p =
            f.v.map(|v| Vec3::from(build.mesh.positions[v as usize]).as_dvec3());
        let area = (p[1] - p[0]).cross(p[2] - p[0]).length();
        let r = root(&mut parent, i);
        let s = samples.entry(r).or_insert((i, area));
        if area > s.1 {
            *s = (i, area);
        }
    }
    let mut classes: FxMap<usize, (bool, bool)> = HashMap::default();
    analysis.detail("Sélection de la frontière du volume");
    for (&r, &(sample, _)) in &samples {
        analysis.ensure_active()?;
        let p = fragments[sample]
            .v
            .map(|v| Vec3::from(build.mesh.positions[v as usize]).as_dvec3());
        let normal = (p[1] - p[0]).cross(p[2] - p[0]);
        let longest = (p[1] - p[0])
            .length()
            .max((p[2] - p[0]).length())
            .max((p[2] - p[1]).length());
        let Some(n) = normal.try_normalize() else {
            classes.insert(r, (false, false));
            continue;
        };
        let offset = (w.diag * 1e-7)
            .min(normal.length() / longest * 0.02)
            .max(w.diag * 1e-12);
        let c = (p[0] + p[1] + p[2]) / 3.0;
        let (basis, basis_tree) = if remaining == 0 {
            (reference, reference_tree)
        } else {
            (source, &tree)
        };
        let mut plus = inside(basis, basis_tree, c + n * offset)?;
        let mut minus = inside(basis, basis_tree, c - n * offset)?;
        if remaining == 0 && plus == minus {
            plus = inside(source, &tree, c + n * offset)?;
            minus = inside(source, &tree, c - n * offset)?;
        }
        classes.insert(r, (plus != minus, plus && !minus));
    }
    let mut results = vec![Vec::new(); source.triangle_count()];
    let mut unchanged = 0;
    let mut refined = 0;
    // Par nappe : l'aire retirée, son plus grand fragment et tous ses fragments
    let mut removed: FxMap<usize, (f64, usize, f64, Vec<usize>)> = HashMap::default();
    for (i, f) in fragments.iter().enumerate() {
        if !active[i] {
            continue;
        }
        let sheet = root(&mut parent, i);
        let (mut keep, mut flip) = classes[&sheet];
        // Une passe résiduelle ne doit pas retirer une portion extérieure saine
        // sur la seule classification d'une autre face de sa nappe. Vérifier
        // individuellement les petites nappes que la classification supprimerait.
        if remaining == 0 && (!keep || flip) {
            refined += 1;
            ensure!(
                refined <= 10_000,
                "La zone résiduelle est trop ambiguë pour une correction locale ; le modèle est conservé"
            );
            analysis.ensure_active()?;
            let p =
                f.v.map(|v| Vec3::from(build.mesh.positions[v as usize]).as_dvec3());
            let normal = (p[1] - p[0]).cross(p[2] - p[0]);
            let longest = (p[1] - p[0])
                .length()
                .max((p[2] - p[0]).length())
                .max((p[2] - p[1]).length());
            if let Some(n) = normal.try_normalize() {
                let c = (p[0] + p[1] + p[2]) / 3.0;
                let offset = (w.diag * 1e-7)
                    .min(normal.length() / longest * 0.02)
                    .max(w.diag * 1e-12);
                let mut plus = inside(reference, reference_tree, c + n * offset)?;
                let mut minus = inside(reference, reference_tree, c - n * offset)?;
                if plus == minus {
                    plus = inside(source, &tree, c + n * offset)?;
                    minus = inside(source, &tree, c - n * offset)?;
                }
                keep = plus != minus;
                flip = plus && !minus;
            }
        }
        if !keep {
            let p = f.v.map(|v| Vec3::from(build.mesh.positions[v as usize]).as_dvec3());
            let area = (p[1] - p[0]).cross(p[2] - p[0]).length() / 2.0;
            let r = removed.entry(sheet).or_insert((0.0, i, 0.0, Vec::new()));
            r.0 += area;
            if area > r.2 {
                (r.1, r.2) = (i, area);
            }
            r.3.push(i);
            continue;
        }
        let mut t = f.v;
        if flip {
            t = t.map(|v| build.flip_vertex(v));
            t.swap(1, 2);
        }
        results[f.source].push(t);
    }
    for (i, ts) in results.iter().enumerate() {
        if ts.len() == 1 && ts[0].as_slice() == &source.indices[i * 3..i * 3 + 3] {
            unchanged += 1;
        }
    }
    let mut part = 0usize;
    for poly in source.polygons() {
        let n = poly.verts().len() - 2;
        let intact = (poly.tri..poly.tri + n).all(|i| {
            results[i].len() == 1 && results[i][0].as_slice() == &source.indices[i * 3..i * 3 + 3]
        });
        let mut emitted = 0;
        for tri in poly.tri..poly.tri + n {
            let src = tri as u64 * 3;
            while part + 1 < source.parts.len()
                && src >= u64::from(source.parts[part].first) + u64::from(source.parts[part].count)
            {
                part += 1;
            }
            let texture = source.parts.get(part).and_then(|p| p.texture);
            for t in &results[tri] {
                match build.mesh.parts.last_mut() {
                    Some(p) if p.texture == texture => p.count += 3,
                    _ => build.mesh.parts.push(Part {
                        first: build.mesh.indices.len() as u32,
                        count: 3,
                        texture,
                    }),
                }
                build.mesh.indices.extend(t);
                emitted += 1;
            }
        }
        if let Some(faces) = &mut build.mesh.faces {
            if intact {
                faces.push((n + 2) as u8);
            } else {
                faces.extend(std::iter::repeat_n(3, emitted));
            }
        }
    }
    ensure!(
        !build.mesh.indices.is_empty(),
        "La correction supprimerait tout le modèle"
    );
    analysis.ensure_active()?;
    ensure!(
        !removes_a_visible_wall(source, &tree, &build.mesh, &fragments, &removed, w.diag),
        "La découpe retirerait une paroi visible ; le modèle est conservé"
    );
    compact(&mut build.mesh);
    analysis.phase("Contrôle des raccords");
    let mut report = super::check_from(&build.mesh, &seen, analysis);
    if (!report.printable() || report.degenerate > before.degenerate)
        && (report.intersections == 0 || remaining > 0)
    {
        let mut affected = vec![false; source.positions.len()];
        let (original_tris, _, _) = super::clean_tris(source, &w, None);
        let original_graph = super::Graph::new(&original_tris);
        let mut bad_vertices = vec![false; w.pos.len()];
        for &v in &original_graph.contact_vertices {
            bad_vertices[v as usize] = true;
        }
        for fan in super::vertex_fans(&original_tris, &original_graph, w.pos.len()) {
            bad_vertices[fan.vertex as usize] = true;
        }
        for (i, &id) in w.id.iter().enumerate() {
            if bad_vertices[id as usize] {
                affected[i] = true;
            }
        }
        for (tri, lines) in cuts.iter().enumerate().filter(|(_, c)| !c.is_empty()) {
            let _ = lines;
            for &v in &source.indices[tri * 3..tri * 3 + 3] {
                affected[v as usize] = true;
            }
        }
        let protected: Vec<bool> = source
            .indices
            .chunks_exact(3)
            .enumerate()
            .map(|(i, t)| {
                cuts[i].is_empty()
                    && t.iter().all(|&v| !affected[v as usize])
                    && results[i].len() == 1
                    && results[i][0].as_slice() == t
            })
            .collect();
        if report.intersections > 0 && report.intersections < before.intersections && remaining > 0
        {
            let residual_result = (|| -> Result<Fixed> {
                analysis.phase("Préparation des croisements résiduels");
                let (residual, checked) = if report.local_ready() {
                    (build.mesh.clone(), report)
                } else {
                    cleanup(&build.mesh, report, false, &seen, analysis)?
                };
                ensure!(
                    checked.intersections < before.intersections,
                    "La découpe ne progresse plus ; le modèle est conservé"
                );
                let fixed = arrange(
                    &residual,
                    checked,
                    analysis,
                    remaining - 1,
                    Some((reference, reference_tree)),
                    reorient,
                    remove_fragments,
                    region,
                )?;
                analysis.phase("Vérification finale des faces conservées");
                let (mut restored, intact) =
                    restore_original_faces(source, &fixed.mesh, &protected, reorient)?;
                compact(&mut restored);
                let verified = super::check_from(&restored, &seen, analysis);
                ensure!(
                    acceptable(verified, before, reorient, remove_fragments)
                        && (!reorient || verified.improves(report, remove_fragments)),
                    "La découpe résiduelle créerait un défaut ; le modèle est conservé"
                );
                Ok(Fixed {
                    mesh: restored,
                    report: verified,
                    cut_faces: cut_faces + fixed.cut_faces,
                    unchanged_faces: intact,
                })
            })();
            match residual_result {
                Ok(fixed) => return Ok(fixed),
                Err(error) if !reorient => return Err(error),
                Err(_) => analysis.ensure_active()?,
            }
        }
        // Les opérations restent topologiques/locales. Réintégrer ensuite les
        // faces d'origine et vérifier strictement toute la région protégée.
        for remove_small in [false, true] {
            if remove_small
                && (!remove_fragments || (report.small_shells == 0 && report.attached_shells == 0))
            {
                break;
            }
            let mut candidate = build.mesh.clone();
            let mut known = report;
            // Pour l'impression, la chirurgie reprend ce qui reste : recommencer ici ne fait que
            // perdre un contrôle complet par essai, sans résultat sur les vrais modèles mesurés.
            let passes = if reorient { 1 } else { 3 };
            for pass in 0..passes {
                analysis.ensure_active()?;
                analysis.phase(&format!(
                    "Raccord local, tentative {}/{passes}{}",
                    pass + 1,
                    if remove_small {
                        " avec nettoyage des petits morceaux"
                    } else {
                        ""
                    }
                ));
                let (next, checked) = match cleanup(&candidate, known, remove_small, &seen, analysis) {
                    Ok(fixed) => fixed,
                    Err(error) if !reorient => return Err(error),
                    Err(_) => {
                        analysis.ensure_active()?;
                        break;
                    }
                };
                let stalled = same_mesh(&candidate, &next);
                candidate = next;
                known = checked;
                if acceptable(checked, before, reorient, remove_fragments) {
                    match restore_original_faces(source, &candidate, &protected, reorient) {
                        Ok((mut restored, intact)) => {
                            compact(&mut restored);
                            let verified = super::check_from(&restored, &seen, analysis);
                            if acceptable(verified, before, reorient, remove_fragments)
                                && (!reorient || verified.improves(report, remove_fragments))
                            {
                                build.mesh = restored;
                                report = verified;
                                unchanged = intact;
                                break;
                            }
                        }
                        Err(_) => {}
                    }
                }
                if stalled {
                    break;
                }
            }
            if no_worse(report, before) {
                break;
            }
        }
    }
    // Toutes les branches ont déjà contrôlé leur Mesh compacté exact.
    ensure!(
        !report.intersections_limited,
        "Le contrôle du résultat local est incomplet"
    );
    ensure!(
        reorient || report.intersections == 0,
        "La découpe locale laisse {} croisements ; le modèle d'origine est conservé",
        report.intersections
    );
    ensure!(
        (reorient && report.cut_improves(before, remove_fragments))
            || (report.open_edges <= before.open_edges
                && report.nonmanifold <= before.nonmanifold
                && report.vertex_contacts <= before.vertex_contacts
                && report.flipped <= before.flipped
                && report.degenerate <= before.degenerate
                && report.duplicate_faces <= before.duplicate_faces),
        "La découpe locale créerait un défaut de raccord (bords {}, non-manifold {}, contacts {}, orientation {}, faces plates {}, doublons {}) ; le modèle est conservé",
        report.open_edges,
        report.nonmanifold,
        report.vertex_contacts,
        report.flipped,
        report.degenerate,
        report.duplicate_faces
    );
    Ok(Fixed {
        mesh: build.mesh,
        report,
        cut_faces,
        unchanged_faces: unchanged,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    fn tetra(offset: Vec3) -> Mesh {
        let mut m = Mesh {
            positions: [[0., 0., 0.], [10., 0., 0.], [0., 10., 0.], [0., 0., 10.]]
                .map(|p| (Vec3::from(p) + offset).into())
                .to_vec(),
            indices: vec![0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3],
            ..Default::default()
        };
        m.recompute_normals();
        m
    }
    #[test]
    fn local_union_preserves_vertices_and_unaffected_faces() {
        let mut m = tetra(Vec3::ZERO);
        let other = tetra(Vec3::splat(2.0));
        m.positions.extend(other.positions);
        m.indices.extend(other.indices.iter().map(|i| i + 4));
        m.recompute_normals();
        let out = repair(&m).unwrap();
        assert_eq!(out.report.intersections, 0);
        assert!(out.report.printable());
        assert!(out.unchanged_faces > 0);
        assert!(out.mesh.triangle_count() < 100);
        assert_eq!(&out.mesh.positions[..4], &m.positions[..4]);
        assert_eq!(&out.mesh.normals[..4], &m.normals[..4]);
    }
    #[test]
    fn a_valid_model_is_returned_without_any_geometry_change() {
        let m = tetra(Vec3::ZERO);
        let out = repair(&m).unwrap();
        assert_eq!(out.mesh.positions, m.positions);
        assert_eq!(out.mesh.indices, m.indices);
        assert_eq!(out.mesh.normals, m.normals);
    }

    #[test]
    fn protected_attributes_are_restored_but_a_displaced_face_is_rejected() {
        let mut source = tetra(Vec3::ZERO);
        source.uvs = Some(vec![[0.2, 0.8]; 4]);
        source.colors = Some(vec![[30, 60, 90, 255]; 4]);
        let mut cleaned = source.clone();
        cleaned.normals.fill([1., 0., 0.]);
        cleaned.uvs.as_mut().unwrap().fill([0., 0.]);
        cleaned.colors.as_mut().unwrap().fill([255; 4]);
        let (restored, intact) =
            restore_original_faces(&source, &cleaned, &[true; 4], false).unwrap();
        assert_eq!(intact, 4);
        assert_eq!(restored.normals, source.normals);
        assert_eq!(restored.uvs, source.uvs);
        assert_eq!(restored.colors, source.colors);
        cleaned.positions[0][0] = 0.01;
        assert!(restore_original_faces(&source, &cleaned, &[true; 4], false).is_err());
    }

    #[test]
    fn complete_repair_can_reorient_without_moving_or_retexturing_a_face() {
        let mut source = tetra(Vec3::ZERO);
        source.uvs = Some(vec![[0.25, 0.75]; 4]);
        source.colors = Some(vec![[20, 50, 100, 255]; 4]);
        let mut cleaned = source.clone();
        for t in cleaned.indices.chunks_exact_mut(3) {
            t.swap(1, 2);
        }
        for n in &mut cleaned.normals {
            for x in n {
                *x = -*x;
            }
        }
        cleaned.uvs.as_mut().unwrap().fill([0., 0.]);
        assert!(restore_original_faces(&source, &cleaned, &[true; 4], false).is_err());
        let (restored, intact) =
            restore_original_faces(&source, &cleaned, &[true; 4], true).unwrap();
        assert_eq!(intact, 0);
        for &i in &restored.indices {
            let i = i as usize;
            let original = source
                .positions
                .iter()
                .position(|p| *p == restored.positions[i])
                .unwrap();
            assert_eq!(
                restored.uvs.as_ref().unwrap()[i],
                source.uvs.as_ref().unwrap()[original]
            );
            assert_eq!(
                restored.colors.as_ref().unwrap()[i],
                source.colors.as_ref().unwrap()[original]
            );
            assert_eq!(restored.normals[i], source.normals[original].map(|n| -n));
        }
        cleaned.positions[0][0] += 0.01;
        assert!(restore_original_faces(&source, &cleaned, &[true; 4], true).is_err());
    }

    #[test]
    fn cancelled_complete_repair_keeps_the_source() {
        let m = tetra(Vec3::ZERO);
        let source = m.clone();
        let progress = super::super::Progress::default();
        progress.cancel();
        assert!(repair_with(&m, Analysis::Complete(&progress)).is_err());
        assert_eq!(m.positions, source.positions);
        assert_eq!(m.indices, source.indices);
    }

    #[test]
    fn crossed_solids_with_a_shared_edge_are_prepared_and_united() {
        check_crossed_contact(Vec3::splat(2.0), false);
        check_crossed_contact(Vec3::new(1.7, -0.8, -0.6), true);
    }

    fn check_crossed_contact(offset: Vec3, more_pairs: bool) {
        let mut m = tetra(Vec3::ZERO);
        let mut tangent = tetra(Vec3::ZERO);
        for p in &mut tangent.positions {
            p[1] = -p[1];
            p[2] = -p[2];
        }
        for shell in [tangent, tetra(offset), tetra(Vec3::splat(30.0))] {
            let base = m.positions.len() as u32;
            m.indices.extend(shell.indices.iter().map(|v| base + v));
            m.positions.extend(shell.positions);
        }
        m.recompute_normals();
        m.uvs = Some(
            m.positions
                .iter()
                .map(|p| [p[0] / 10.0, p[1] / 10.0])
                .collect(),
        );
        m.colors = Some(vec![[25, 80, 180, 255]; m.positions.len()]);
        let before = super::super::check(&m);
        assert!(before.nonmanifold > 0 && before.intersections > 0);
        let (prepared, separated) =
            super::super::contacts::prepare_arrangement(m.clone(), before, Analysis::Quick);
        assert!(separated.edges > 0);
        assert_eq!(super::super::check(&prepared).nonmanifold, 0);
        if more_pairs {
            assert!(
                super::super::check(&prepared).intersections > before.intersections,
                "La subdivision du contact doit augmenter le nombre de paires avant la découpe"
            );
            let (standalone, _) = super::super::contacts::separate(m.clone(), true);
            assert!(
                super::super::check(&standalone).intersections <= before.intersections,
                "La réparation autonome garde son contrôle strict"
            );
        }
        let fixed = repair(&m).unwrap();
        assert!(fixed.report.printable(), "{:?}", fixed.report);
        assert_eq!(fixed.report.degenerate, 0);
        let tex = textures(&fixed.mesh);
        for i in 12..16 {
            assert!(
                tex.iter()
                    .enumerate()
                    .any(|(j, &t)| triangle_bits(&m, i, None) == triangle_bits(&fixed.mesh, j, t)),
                "La pièce distante doit rester exacte, attributs compris"
            );
        }
    }

    #[test]
    fn an_open_intersecting_model_requires_standard_repair_first() {
        let mut m = tetra(Vec3::ZERO);
        let other = tetra(Vec3::splat(2.0));
        m.positions.extend(other.positions);
        m.indices.extend(other.indices.into_iter().map(|i| i + 4));
        m.indices.drain(0..3);
        m.recompute_normals();
        let before = m.clone();
        let result = repair(&m);
        assert!(result.is_err());
        let error = result.err().unwrap().to_string();
        assert!(error.contains("surface fermée"));
        assert!(!error.contains("Utiliser d'abord Réparer"));
        assert_eq!(m.positions, before.positions);
        assert_eq!(m.indices, before.indices);
    }

    fn cube(offset: Vec3) -> Mesh {
        let mut m = Mesh {
            positions: [
                [0., 0., 0.],
                [2., 0., 0.],
                [0., 2., 0.],
                [2., 2., 0.],
                [0., 0., 2.],
                [2., 0., 2.],
                [0., 2., 2.],
                [2., 2., 2.],
            ]
            .map(|p| (Vec3::from(p) + offset).into())
            .to_vec(),
            indices: vec![
                0, 2, 3, 0, 3, 1, 4, 5, 7, 4, 7, 6, 0, 1, 5, 0, 5, 4, 2, 6, 7, 2, 7, 3, 0, 4, 6, 0,
                6, 2, 1, 3, 7, 1, 7, 5,
            ],
            faces: Some(vec![4; 6]),
            ..Default::default()
        };
        m.recompute_normals();
        m
    }

    #[test]
    fn coplanar_overlap_keeps_a_watertight_union_and_unaffected_quads() {
        let mut m = cube(Vec3::ZERO);
        let other = cube(Vec3::X);
        m.positions.extend(other.positions);
        m.indices.extend(other.indices.into_iter().map(|i| i + 8));
        m.faces.as_mut().unwrap().extend([4; 6]);
        m.recompute_normals();
        let out = repair(&m).unwrap();
        assert!(out.report.printable(), "{:?}", out.report);
        assert_eq!(out.report.intersections, 0);
        assert!(out.mesh.quad_count() > 0);
        assert!((out.mesh.stats().volume.abs() - 12.0).abs() < 1e-5);
    }

    /// Pavé aux bornes données, faces vers l'extérieur.
    fn block(lo: [f32; 3], hi: [f32; 3]) -> Mesh {
        let mut m = cube(Vec3::ZERO);
        m.faces = None;
        for p in &mut m.positions {
            *p = [0, 1, 2].map(|k| if p[k] == 0.0 { lo[k] } else { hi[k] });
        }
        m.recompute_normals();
        m
    }

    #[test]
    fn a_long_face_cut_along_one_side_gets_no_needles() {
        // Une latte de 20 m sur 1 de large, et cent tenons qui la traversent tous près d'un même
        // côté : sa face du dessus est recoupée le long de ce côté seulement.
        let mut mesh = block([0.0, 0.0, 0.0], [2000.0, 1.0, 1.0]);
        for k in 0..20 {
            let x = 100.0 * k as f32 + 50.0;
            let other = block([x, 0.1, 0.5], [x + 1.0, 0.4, 1.5]);
            let offset = mesh.positions.len() as u32;
            mesh.positions.extend(other.positions);
            mesh.indices.extend(other.indices.iter().map(|i| i + offset));
        }
        mesh.recompute_normals();
        let before = crate::repair::check(&mesh);
        assert!(before.intersections > 0 && before.local_ready(), "{before:?}");
        let fixed = repair_for_print(&mesh, before, Analysis::Quick, false).unwrap();
        assert!(fixed.report.printable(), "{:?}", fixed.report);
        // Triangulée en éventail vers les coins d'en face, la face laisserait des aiguilles que le
        // contrôle compte comme plates et que la chirurgie retirerait avec leur voisinage.
        assert_eq!(fixed.report.degenerate, 0, "{:?}", fixed.report);
        assert!((fixed.mesh.stats().volume.abs() - (2000.0 + 20.0 * 0.3 * 0.5)).abs() < 1e-2, "{}", fixed.mesh.stats().volume);
    }

    #[test]
    fn a_board_resting_flat_on_a_panel_within_file_rounding_is_united_far_from_the_origin() {
        // Le bout d'une planche posé à plat sur un panneau, à dix mètres de l'origine : les deux
        // faces en contact diffèrent d'un arrondi du fichier, et la planche entre aussi dans une
        // autre pièce, ce qui lance la découpe. Le contact à plat doit disparaître avec le reste.
        let mut mesh = block([-10289.216, -3436.0, -572.0], [-9489.216, 4264.0, 572.0]);
        for (lo, hi) in [([-9489.217, 3456.0, -632.0], [-789.0, 4256.0, 632.0]), ([-2000.0, 3000.0, -300.0], [-1000.0, 5000.0, 300.0])] {
            let other = block(lo, hi);
            let offset = mesh.positions.len() as u32;
            mesh.positions.extend(other.positions);
            mesh.indices.extend(other.indices.iter().map(|i| i + offset));
        }
        mesh.recompute_normals();
        let before = crate::repair::check(&mesh);
        assert!(before.intersections > 0 && before.local_ready(), "{before:?}");
        let fixed = repair_for_print(&mesh, before, Analysis::Quick, false).unwrap();
        assert!(fixed.report.printable(), "{:?}", fixed.report);
        assert_eq!(fixed.report.shells, 1, "{:?}", fixed.report);
        assert_eq!(fixed.report.nonmanifold, 0, "{:?}", fixed.report);
    }

    #[test]
    fn a_tenon_resting_flat_in_a_notch_is_cut_locally_far_from_the_origin() {
        // Une planche et le tenon de sa voisine se touchent à plat sur un rectangle croisé, loin de
        // l'origine : les traces de chaque face donnent les mêmes points à un arrondi près.
        let mut m = block([-631.6877, -5148.98, -4251.4126], [631.6877, 4351.02, -3451.4126]);
        let other = block([-572.46857, 4351.02, -4258.641], [572.46857, 5151.02, -3432.973]);
        m.positions.extend(other.positions);
        m.indices.extend(other.indices.into_iter().map(|i| i + 8));
        m.recompute_normals();
        assert!(super::super::check(&m).intersections > 0);
        let out = repair(&m).unwrap();
        assert!(out.report.printable(), "{:?}", out.report);
        assert_eq!(out.report.intersections, 0);
        assert!(out.mesh.triangle_count() < 100);
    }

    /// Une planche traversée par une feuille plate et ouverte (un fond, une image), avec ou sans
    /// panneau juste derrière la feuille, comme le fond blanc de la boîte.
    fn sheet_through_a_board(backed: bool) -> Mesh {
        let mut m = block([-1.0, -1.0, -1.0], [-0.001, 11.0, 3.0]);
        if backed {
            let panel = block([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
            let base = m.positions.len() as u32;
            m.positions.extend(panel.positions);
            m.indices.extend(panel.indices.into_iter().map(|i| i + base));
        }
        let base = m.positions.len() as u32;
        m.positions.extend([[-0.005, 2.0, 2.0], [-0.005, 8.0, 2.0], [-0.005, 8.0, 8.0], [-0.005, 2.0, 8.0]]);
        m.indices.extend([0, 1, 2, 0, 2, 3].map(|i| base + i));
        m.recompute_normals();
        m
    }

    #[test]
    fn a_flat_sheet_pressed_on_a_panel_is_removed_without_rebuilding() {
        // Le nettoyage referme la feuille en deux faces dos à dos, qui croisent la planche. Le
        // panneau passe juste derrière : la retirer ne change presque pas ce qu'on voit, et rien
        // ne doit partir dans la reconstruction.
        let m = sheet_through_a_board(true);
        let before = super::super::check(&m);
        assert!(before.open_edges > 0 && before.intersections > 0, "{before:?}");
        let out = super::super::automatic::repair(&m, before, false, 1.0, Analysis::Quick).unwrap();
        assert!(out.report.printable(), "{:?} {:?}", out.report, out.steps);
        assert!(out.steps.iter().all(|s| !s.contains("reconstruction")), "{:?}", out.steps);
        assert!(out.mesh.triangle_count() < 60, "{}", out.mesh.triangle_count());
    }

    #[test]
    fn a_flat_sheet_with_nothing_behind_it_is_not_removed() {
        // Sans le panneau, la même feuille est une paroi qu'on voit : la découpe ne la retire pas.
        let m = sheet_through_a_board(false);
        let (closed, _) = super::super::repair_with_analysis(&m, true, false, false, Analysis::Quick);
        let report = super::super::check(&closed);
        assert!(report.local_ready() && report.intersections > 0, "{report:?}");
        let error = repair_for_print(&closed, report, Analysis::Quick, false).err().expect("la feuille aurait été retirée");
        assert!(error.to_string().contains("paroi visible"), "{error}");
    }

    #[test]
    fn a_single_fold_is_cut_locally_and_attributes_remain_available() {
        use crate::mesh::Texture;
        use std::sync::Arc;
        let mut m = cube(Vec3::ZERO);
        m.positions[7] = [1., 1., -1.];
        m.recompute_normals();
        m.uvs = Some(
            m.positions
                .iter()
                .map(|p| [p[0] / 10.0, p[1] / 10.0])
                .collect(),
        );
        m.colors = Some(vec![[230, 160, 100, 255]; m.positions.len()]);
        m.textures = vec![Arc::new(Texture {
            width: 1,
            height: 1,
            rgba: vec![255; 4],
            encoded: None,
            pbr: None,
        })];
        m.parts = vec![Part {
            first: 0,
            count: m.indices.len() as u32,
            texture: Some(0),
        }];
        let out = repair(&m).unwrap();
        assert!(out.report.printable(), "{:?}", out.report);
        assert!(std::sync::Arc::ptr_eq(
            &out.mesh.textures[0],
            &m.textures[0]
        ));
        for (p, uv) in out
            .mesh
            .positions
            .iter()
            .zip(out.mesh.uvs.as_ref().unwrap())
        {
            assert!((p[0] / 10.0 - uv[0]).abs() < 1e-5);
            assert!((p[1] / 10.0 - uv[1]).abs() < 1e-5);
        }
    }
}
