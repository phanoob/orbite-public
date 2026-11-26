//! Chirurgie locale : retirer le voisinage de chaque défaut, reboucher, puis contrôler
//! seulement les faces nouvelles. Le parcours ne dépend pas de la cause : plis, surfaces
//! croisées, arêtes à trois faces, contacts et faces plates sont traités de la même façon.
//! Le rayon grandit tant que le bouchage recrée un défaut ; le reste de la surface ne bouge pas.
//! Principe : M. Attene, « A lightweight approach to repairing digitized polygon meshes », 2010.

use super::{Analysis, FxMap, Graph, Tri, Welded, clean_tris, edge_key, edge_set, fill_loop_avoiding, intersections, orient, rebuild, remove_small_pieces, vertex_fans, weld};
use crate::bvh::{Bvh, Node};
use crate::mesh::Mesh;
use anyhow::{Result, bail, ensure};
use glam::{DVec3, Vec3};

const MAX_ROUNDS: usize = 12;
/// Au-delà de cette part de la surface, ce n'est plus une retouche locale. La limite reste large :
/// quelques grandes faces plates pèsent lourd, et c'est l'écart mesuré qui protège la forme.
const MAX_ERASED: f64 = 0.25;
/// Un îlot ouvert de cette taille, laissé par un retrait, ne vaut pas d'être rebouché.
const ISLAND_FACES: usize = 64;
/// Un maillage qui se croise à ce point n'a plus de surface saine à préserver.
const MAX_CROSSING_SHARE: usize = 20;

/// `Seams` remet les raccords en état et laisse les croisements à la découpe qui suit.
#[derive(Clone, Copy, PartialEq)]
pub(super) enum Scope {
    Seams,
    All,
}

pub(super) struct Outcome {
    pub mesh: Mesh,
    pub rounds: usize,
    pub erased: usize,
    pub added: usize,
}

struct Soup {
    faces: Vec<Tri>,
    alive: Vec<bool>,
    /// Faces couvertes par `tree` ; les suivantes sont des bouchages.
    base: usize,
    positions: Vec<[f32; 3]>,
    tree: Bvh,
}

impl Soup {
    fn live(&self) -> (Vec<u32>, Vec<Tri>) {
        let ids: Vec<u32> = (0..self.faces.len() as u32).filter(|&i| self.alive[i as usize]).collect();
        let tris = ids.iter().map(|&i| self.faces[i as usize]).collect();
        (ids, tris)
    }

    fn points(&self, face: u32) -> [DVec3; 3] {
        self.faces[face as usize].v.map(|v| Vec3::from(self.positions[v as usize]).as_dvec3())
    }

    fn add(&mut self, v: [u32; 3], part: u32) -> u32 {
        let id = self.faces.len() as u32;
        self.faces.push(Tri { v, c: [super::NONE; 3], part, flip: false });
        self.alive.push(true);
        id
    }

    /// Faces vivantes que les faces `fresh` croisent ; `fresh` n'a jamais été comparée au reste.
    fn crossings(&self, fresh: &[u32], analysis: Analysis<'_>) -> Result<Vec<u32>> {
        let patches: Vec<u32> = (self.base as u32..self.faces.len() as u32).filter(|&i| self.alive[i as usize]).collect();
        let patch_indices: Vec<u32> = patches.iter().flat_map(|&i| self.faces[i as usize].v).collect();
        let patch_tree = Bvh::build(&self.positions, &patch_indices);
        let mut found = Vec::new();
        for (n, &face) in fresh.iter().enumerate() {
            if n & 255 == 0 {
                analysis.ensure_active()?;
            }
            if !self.alive[face as usize] {
                continue;
            }
            let p = self.points(face);
            let min = p[0].min(p[1]).min(p[2]).as_vec3();
            let max = p[0].max(p[1]).max(p[2]).as_vec3();
            let v = self.faces[face as usize].v;
            let test = |other: u32, found: &mut Vec<u32>| {
                if other == face || !self.alive[other as usize] {
                    return;
                }
                let u = self.faces[other as usize].v;
                let shared = v.iter().filter(|x| u.contains(x)).count();
                if shared == 3 || intersections::intersection(p, self.points(other), shared).is_some() {
                    found.extend([face, other]);
                }
            };
            query(&self.tree, min, max, |t| test(t, &mut found));
            query(&patch_tree, min, max, |t| test(patches[t as usize], &mut found));
        }
        Ok(found)
    }
}

fn query(tree: &Bvh, min: Vec3, max: Vec3, mut visit: impl FnMut(u32)) {
    if tree.tris.is_empty() {
        return;
    }
    let touches = |n: &Node| (0..3).all(|k| n.min[k] <= max[k] && min[k] <= n.max[k]);
    let mut stack = vec![0usize];
    while let Some(i) = stack.pop() {
        let node = &tree.nodes[i];
        if !touches(node) {
            continue;
        }
        if node.count > 0 {
            let first = node.left_first as usize;
            for &t in &tree.tris[first..first + node.count as usize] {
                visit(t);
            }
        } else {
            stack.extend([node.left_first as usize, node.left_first as usize + 1]);
        }
    }
}

/// Retire `seeds` et leur voisinage ; renvoie le nombre de faces retirées et leur aire.
fn erase(soup: &mut Soup, seeds: &[u32], rings: usize, pos: &[DVec3]) -> (usize, f64) {
    let mut marked = vec![false; soup.positions.len()];
    for &f in seeds {
        for v in soup.faces[f as usize].v {
            marked[v as usize] = true;
        }
    }
    let mut hit = vec![false; soup.faces.len()];
    for &f in seeds {
        hit[f as usize] = true;
    }
    for _ in 0..rings {
        let mut next = marked.clone();
        for (i, t) in soup.faces.iter().enumerate() {
            if soup.alive[i] && t.v.iter().any(|&v| marked[v as usize]) {
                hit[i] = true;
                for v in t.v {
                    next[v as usize] = true;
                }
            }
        }
        marked = next;
    }
    let (mut count, mut area) = (0, 0.0);
    for (i, h) in hit.iter().enumerate() {
        if *h && soup.alive[i] {
            soup.alive[i] = false;
            count += 1;
            if i < soup.base {
                area += soup.faces[i].area2(pos);
            }
        }
    }
    (count, area)
}

/// Un retrait peut laisser des miettes ouvertes et des bords qui se touchent par un sommet :
/// boucher ces bords tels quels recréerait le défaut.
fn tidy_edges(soup: &mut Soup, pos: &[DVec3]) -> (usize, f64) {
    let (mut removed, mut area) = (0, 0.0);
    for _ in 0..4 {
        let (ids, tris) = soup.live();
        let g = Graph::new(&tris);
        let mut faces = vec![0usize; g.shells];
        let mut open = vec![false; g.shells];
        for i in 0..tris.len() {
            faces[g.shell[i] as usize] += 1;
            open[g.shell[i] as usize] |= g.has_open[i];
        }
        let mut drop = Vec::new();
        for i in 0..tris.len() {
            let s = g.shell[i] as usize;
            if open[s] && faces[s] <= ISLAND_FACES {
                drop.push(ids[i]);
            }
        }
        for fan in vertex_fans(&tris, &g, pos.len()) {
            // Garder la plus grande nappe : les autres repartent avec ce sommet.
            for group in &fan.groups[1..] {
                drop.extend(group.iter().map(|&corner| ids[corner / 3]));
            }
        }
        if drop.is_empty() {
            break;
        }
        for f in drop {
            if soup.alive[f as usize] {
                soup.alive[f as usize] = false;
                removed += 1;
                if (f as usize) < soup.base {
                    area += soup.faces[f as usize].area2(pos);
                }
            }
        }
    }
    (removed, area)
}

fn topological_defects(ids: &[u32], tris: &[Tri], g: &Graph, vertices: usize, pos: &[DVec3]) -> Vec<u32> {
    let mut defects = Vec::new();
    for group in &g.nonmanifold {
        defects.extend(group.iter().map(|&t| ids[t as usize]));
    }
    for fan in vertex_fans(tris, g, vertices) {
        for group in &fan.groups {
            defects.extend(group.iter().map(|&corner| ids[corner / 3]));
        }
    }
    let mut faces = vec![0usize; g.shells];
    for &s in &g.shell {
        faces[s as usize] += 1;
    }
    for (i, t) in tris.iter().enumerate() {
        // Trois faces ou moins ne ferment aucun volume : un pli refermé sur lui-même.
        if t.degenerate(pos) || faces[g.shell[i] as usize] <= 3 {
            defects.push(ids[i]);
        }
    }
    defects
}

/// Contours des ouvertures, sans se fier au sens des faces : près d'un défaut, une seule face
/// retournée suffirait à rendre le contour introuvable, et le trou ne serait jamais bouché.
fn open_loops(tris: &[Tri]) -> Vec<(Vec<u32>, u32)> {
    let mut count: FxMap<u64, u32> = FxMap::with_capacity_and_hasher(tris.len(), Default::default());
    for t in tris {
        for k in 0..3 {
            *count.entry(edge_key(t.v[k], t.v[(k + 1) % 3])).or_insert(0) += 1;
        }
    }
    let mut around: FxMap<u32, Vec<(u32, u32, usize)>> = FxMap::default();
    let mut edges = 0;
    for t in tris {
        for k in 0..3 {
            let (a, b) = (t.v[k], t.v[(k + 1) % 3]);
            if count[&edge_key(a, b)] == 1 {
                around.entry(a).or_default().push((b, t.part, edges));
                around.entry(b).or_default().push((a, t.part, edges));
                edges += 1;
            }
        }
    }
    let mut used = vec![false; edges];
    let mut take = |around: &mut FxMap<u32, Vec<(u32, u32, usize)>>, v: u32| {
        let list = around.get_mut(&v)?;
        while let Some((next, part, edge)) = list.pop() {
            if !std::mem::replace(&mut used[edge], true) {
                return Some((next, part));
            }
        }
        None
    };
    let mut starts: Vec<u32> = around.keys().copied().collect();
    starts.sort_unstable();
    let mut loops = Vec::new();
    for s in starts {
        while let Some((first, part)) = take(&mut around, s) {
            // Un sommet déjà vu referme une boucle : les bords en huit donnent deux contours.
            let mut path = vec![s];
            let mut seen: FxMap<u32, usize> = FxMap::default();
            seen.insert(s, 0);
            let mut current = first;
            loop {
                if let Some(&k) = seen.get(&current) {
                    if path.len() - k >= 3 {
                        loops.push((path[k..].to_vec(), part));
                    }
                    for v in path.drain(k + 1..) {
                        seen.remove(&v);
                    }
                } else {
                    seen.insert(current, path.len());
                    path.push(current);
                }
                match take(&mut around, path[path.len() - 1]) {
                    Some((next, _)) => current = next,
                    None => break,
                }
            }
        }
    }
    loops
}

fn fill(soup: &mut Soup, w: &Welded, pos: &[DVec3]) -> Vec<u32> {
    let (_, tris) = soup.live();
    let mut taken = edge_set(&tris);
    let mut fresh = Vec::new();
    for (l, part) in open_loops(&tris) {
        // Un contour impossible à boucher reste ouvert : la passe suivante élargit le retrait.
        let Some(faces) = fill_loop_avoiding(&l, pos, w.diag, &mut taken) else { continue };
        for v in faces {
            fresh.push(soup.add(v, part));
        }
    }
    fresh
}

/// `reference` est la forme d'origine : la retouche se mesure à elle, pas au modèle qu'on lui confie.
pub(super) fn repair(source: &Mesh, reference: super::shape::Reference<'_>, remove_small: bool, scope: Scope, analysis: Analysis<'_>) -> Result<Outcome> {
    analysis.phase("Chirurgie locale des défauts restants");
    analysis.ensure_active()?;
    let w = weld(source);
    let (mut tris, _, _) = clean_tris(source, &w, None);
    ensure!(!tris.is_empty(), "Le modèle ne contient aucune face");
    orient(&mut tris, &w.pos);
    let positions: Vec<[f32; 3]> = w.pos.iter().map(|p| p.as_vec3().into()).collect();
    // Les positions restent celles du fichier final : le contrôle verra exactement les mêmes.
    let pos: Vec<DVec3> = positions.iter().map(|&p| Vec3::from(p).as_dvec3()).collect();
    let indices: Vec<u32> = tris.iter().flat_map(|t| t.v).collect();
    let tree = Bvh::build(&positions, &indices);
    let total: f64 = tris.iter().map(|t| t.area2(&pos)).sum();
    let identity: Vec<u32> = (0..positions.len() as u32).collect();
    let probe = Mesh { positions, indices, ..Default::default() };
    let (pairs, limited) = match scope {
        Scope::All => { let _t = super::analysis::timing::span("croisements"); intersections::all_pairs(&probe, &identity, &tree, analysis) }
        Scope::Seams => (Vec::new(), false),
    };
    analysis.ensure_active()?;
    ensure!(!limited, "Le contrôle des croisements est incomplet");
    let count = tris.len();
    ensure!(pairs.len() <= count / MAX_CROSSING_SHARE + 1024, "Trop de croisements pour une retouche locale");
    let mut soup = Soup { alive: vec![true; count], faces: tris, base: count, positions: probe.positions, tree };
    let mut crossings: Vec<u32> = pairs.iter().flat_map(|&(a, b)| [a as u32, b as u32]).collect();
    let (mut erased, mut added, mut erased_area, mut rounds) = (0, 0, 0.0, 0);
    let mut solved = false;
    for round in 0..MAX_ROUNDS {
        analysis.ensure_active()?;
        analysis.detail(&format!("Passe {} : {} faces en défaut", round + 1, crossings.len()));
        rounds = round + 1;
        let (ids, live) = soup.live();
        let g = Graph::new(&live);
        let mut seeds = topological_defects(&ids, &live, &g, pos.len(), &pos);
        seeds.append(&mut crossings);
        if seeds.is_empty() {
            // Un bord que le bouchage n'a pas su parcourir : reprendre autour de lui.
            seeds.extend(g.has_open.iter().enumerate().filter(|(_, open)| **open).map(|(i, _)| ids[i]));
        }
        if seeds.is_empty() {
            solved = true;
            break;
        }
        drop((ids, live, g));
        seeds.sort_unstable();
        seeds.dedup();
        // Le voisinage immédiat suffit presque toujours ; élargir seulement si le défaut revient.
        let rings = 1 + round / 2;
        let (count, area) = erase(&mut soup, &seeds, rings, &pos);
        let (extra, extra_area) = tidy_edges(&mut soup, &pos);
        erased += count + extra;
        erased_area += area + extra_area;
        if erased_area > total * MAX_ERASED {
            bail!("Les défauts couvrent trop de surface pour une retouche locale");
        }
        let fresh = fill(&mut soup, &w, &pos);
        added += fresh.len();
        if scope == Scope::All {
            let _t = super::analysis::timing::span("croisements des bouchages");
            crossings = soup.crossings(&fresh, analysis)?;
        }
    }
    ensure!(solved, "La retouche locale ne converge pas après {MAX_ROUNDS} passes");
    let (_, mut live) = soup.live();
    orient(&mut live, &pos);
    if remove_small {
        remove_small_pieces(&mut live, &pos);
    }
    let mesh = rebuild(source, &w, live, true);
    let t = super::analysis::timing::span("écart");
    let gap = reference.gap(&mesh);
    drop(t);
    ensure!(gap <= reference.tolerance, "La retouche locale s'écarte de la forme ({gap:.4})");
    Ok(Outcome { mesh, rounds, erased, added })
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;
    use crate::repair::check;
    use crate::repair::shape::Reference;

    /// Sphère fermée, assez dense pour qu'un défaut local reste petit.
    pub(in crate::repair) fn sphere(center: Vec3, radius: f32, rows: usize) -> Mesh {
        let mut mesh = Mesh::default();
        let cols = rows * 2;
        for r in 1..rows {
            let phi = std::f32::consts::PI * r as f32 / rows as f32;
            for c in 0..cols {
                let theta = std::f32::consts::TAU * c as f32 / cols as f32;
                mesh.positions.push((center + radius * Vec3::new(phi.sin() * theta.cos(), phi.sin() * theta.sin(), phi.cos())).into());
            }
        }
        let at = |r: usize, c: usize| ((r - 1) * cols + c % cols) as u32;
        let top = mesh.positions.len() as u32;
        mesh.positions.push((center + Vec3::Z * radius).into());
        let bottom = top + 1;
        mesh.positions.push((center - Vec3::Z * radius).into());
        for c in 0..cols {
            mesh.indices.extend([top, at(1, c), at(1, c + 1)]);
            mesh.indices.extend([bottom, at(rows - 1, c + 1), at(rows - 1, c)]);
            for r in 1..rows - 1 {
                mesh.indices.extend([at(r, c), at(r + 1, c), at(r + 1, c + 1)]);
                mesh.indices.extend([at(r, c), at(r + 1, c + 1), at(r, c + 1)]);
            }
        }
        mesh.recompute_normals();
        mesh
    }

    /// Un sommet glissé par-dessus ses voisins : la surface se replie sur elle-même.
    fn fold(mesh: &mut Mesh, rows: usize) {
        let v = (rows / 2 - 1) * rows * 2 + 10;
        let target = Vec3::from(mesh.positions[v + 3]);
        mesh.positions[v] = (target * 1.01).into();
        mesh.recompute_normals();
    }

    #[test]
    fn a_pushed_vertex_makes_a_local_fold_and_only_its_neighbourhood_changes() {
        let mut mesh = sphere(Vec3::ZERO, 10.0, 48);
        fold(&mut mesh, 48);
        let before = check(&mesh);
        assert!(before.intersections > 0, "{before:?}");
        let fixed = repair(&mesh, Reference::of(&mesh), false, Scope::All, Analysis::Quick).unwrap();
        let after = check(&fixed.mesh);
        assert!(after.printable(), "{after:?}");
        assert!(fixed.erased < mesh.triangle_count() / 10, "{} faces retirées", fixed.erased);
    }

    #[test]
    fn a_retouch_is_measured_against_the_file_not_the_step_before() {
        // Une étape d'avant a déjà déplacé toute la surface de 0,5 (gonflée de 5 %), et il reste un pli.
        let original = sphere(Vec3::ZERO, 10.0, 48);
        let mut moved = original.clone();
        for p in &mut moved.positions {
            *p = (Vec3::from(*p) * 1.05).into();
        }
        moved.recompute_normals();
        fold(&mut moved, 48);
        // Mesurée contre le modèle qu'on lui confie, la retouche passe : elle n'a presque rien bougé.
        assert!(repair(&moved, Reference::of(&moved), false, Scope::All, Analysis::Quick).is_ok());
        // Contre le fichier, l'écart déjà pris s'ajoute au sien et dépasse ce qui est toléré.
        let reference = Reference::of(&original);
        assert!(reference.tolerance < 0.5, "{}", reference.tolerance);
        assert!(repair(&moved, reference, false, Scope::All, Analysis::Quick).is_err());
    }

    #[test]
    fn three_faces_on_an_edge_and_a_pinched_vertex_use_the_same_path() {
        let mut mesh = sphere(Vec3::ZERO, 10.0, 24);
        // Ailette : une face de plus sur une arête existante.
        let (a, b) = (mesh.indices[60], mesh.indices[61]);
        let apex = mesh.positions.len() as u32;
        mesh.positions.push([0.1, 0.2, 0.3]);
        mesh.normals.push([0.0, 0.0, 1.0]);
        mesh.indices.extend([a, apex, b]);
        let before = check(&mesh);
        assert!(before.nonmanifold > 0, "{before:?}");
        let after = check(&repair(&mesh, Reference::of(&mesh), false, Scope::All, Analysis::Quick).unwrap().mesh);
        assert!(after.printable(), "{after:?}");
    }

    #[test]
    fn an_open_surface_with_a_crossing_ends_closed() {
        let mut mesh = sphere(Vec3::ZERO, 10.0, 32);
        mesh.indices.drain(600..660);
        fold(&mut mesh, 32);
        let after = check(&repair(&mesh, Reference::of(&mesh), false, Scope::All, Analysis::Quick).unwrap().mesh);
        assert!(after.printable(), "{after:?}");
    }

    #[test]
    fn seams_only_closes_the_surface_and_leaves_the_crossing_to_the_cut() {
        let mut mesh = sphere(Vec3::ZERO, 10.0, 32);
        mesh.indices.drain(600..660);
        fold(&mut mesh, 32);
        let after = check(&repair(&mesh, Reference::of(&mesh), false, Scope::Seams, Analysis::Quick).unwrap().mesh);
        assert!(after.local_ready() && after.intersections > 0, "{after:?}");
    }

    #[test]
    fn a_hole_is_found_even_beside_a_face_turned_the_wrong_way() {
        let tri = |v: [u32; 3]| Tri { v, c: [crate::repair::NONE; 3], part: 0, flip: false };
        // Deux faces en sens contraires sur leur arête commune : un contour orienté s'interrompt.
        let loops = open_loops(&[tri([0, 1, 2]), tri([0, 1, 3])]);
        assert_eq!(loops.len(), 1);
        assert_eq!(loops[0].0.len(), 4);
    }

    #[test]
    fn filling_never_reuses_an_edge_from_the_other_side_of_a_thin_part() {
        let pos = [DVec3::ZERO, DVec3::X, DVec3::new(1.0, 1.0, 0.0), DVec3::Y];
        let square = [0, 1, 2, 3];
        // L'autre côté de la pièce relie déjà 0 et 2 : la seule diagonale possible est 1-3.
        let mut taken: FxMap<u64, ()> = FxMap::default();
        taken.insert(edge_key(0, 2), ());
        let faces = fill_loop_avoiding(&square, &pos, 2.0, &mut taken).unwrap();
        assert!(faces.iter().all(|f| f.contains(&1) || f.contains(&3)));
        assert!(faces.iter().all(|f| !(f.contains(&0) && f.contains(&2))), "{faces:?}");
        // Les deux diagonales prises : mieux vaut laisser le contour ouvert et élargir le retrait.
        assert!(fill_loop_avoiding(&square, &pos, 2.0, &mut taken).is_none());
    }

    #[test]
    fn cancellation_stops_before_changing_anything() {
        let progress = crate::repair::Progress::default();
        progress.cancel();
        let ball = sphere(Vec3::ZERO, 1.0, 8);
        assert!(repair(&ball, Reference::of(&ball), false, Scope::All, Analysis::QuickWith(&progress)).is_err());
    }
}
