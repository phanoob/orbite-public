//! Reconstruction volumique native : nombre d'enroulement orienté le long de
//! rayons parallèles, puis isosurface par tétraèdres. Les recouvrements sont unis
//! (pas de règle pair/impair qui supprimerait la zone commune de deux volumes).

use super::pose::Pose;
use crate::bvh::Bvh;
use crate::mesh::{DEFAULT_COLOR, FxHasher, Mesh};
use anyhow::{Result, ensure};
use glam::{DVec2, DVec3, Vec3};
use super::shape::Reference;
use std::collections::HashMap;
use std::hash::BuildHasherDefault;

const MAX_POINTS: usize = 64_000_000;
const MAX_SIDE: f64 = 768.0;
const MAX_TRIANGLES: usize = 8_000_000;
/// Un fichier de CAO a peu de faces et des détails très fins : son nombre de faces ne dit rien du pas utile.
const MIN_TRIANGLES: usize = 2_000_000;
/// Triangles produits par unité de surface au carré du pas (tétraèdres de Kuhn), une marge comprise.
const TRIANGLES_PER_STEP2: f64 = 6.0;
/// Part des rayons qu'un défaut peut rendre illisibles avant de renoncer.
const MAX_BAD_COLUMNS: usize = 100;
/// La grille des zones retracées est plus fine : elle ne sert que là où il y a un défaut.
const ZONE_REFINEMENT: f64 = 0.5;
/// Une surface trop dense est refaite avec un pas multiplié par ceci, au plus `COARSER_TRIES` fois
/// (le pas double au plus, la tolérance de forme étant de deux pas).
const COARSER_STEP: f64 = 1.25;
const COARSER_TRIES: usize = 3;
const CORNERS: [[usize; 3]; 8] = [
    [0, 0, 0],
    [1, 0, 0],
    [0, 1, 0],
    [1, 1, 0],
    [0, 0, 1],
    [1, 0, 1],
    [0, 1, 1],
    [1, 1, 1],
];
const TETS: [[usize; 4]; 6] = [
    [0, 1, 3, 7],
    [0, 3, 2, 7],
    [0, 2, 6, 7],
    [0, 6, 4, 7],
    [0, 4, 5, 7],
    [0, 5, 1, 7],
];

pub struct Plan {
    pub step: f64,
    pub dims: [usize; 3],
    pub(super) origin: DVec3,
}

impl Plan {
    pub fn new(mesh: &Mesh, requested: f64) -> Result<Self> {
        Self::with_margin(mesh, requested, 0.0)
    }

    /// Grille élargie de `margin` autour du modèle, dans l'unité du maillage.
    pub(super) fn with_margin(mesh: &Mesh, requested: f64, margin: f64) -> Result<Self> {
        ensure!(
            requested.is_finite() && requested > 0.0,
            "Le pas de reconstruction doit être positif"
        );
        ensure!(
            !mesh.indices.is_empty(),
            "Le modèle ne contient aucune face"
        );
        let stats = mesh.stats();
        let size = (stats.max - stats.min).as_dvec3();
        ensure!(
            size.is_finite() && size.max_element() > 0.0,
            "Dimensions invalides"
        );
        let mut step = requested.max(size.max_element() / (MAX_SIDE - 6.0));
        loop {
            let extra = (margin / step).ceil();
            let dims = [size.x, size.y, size.z].map(|d| (d / step).ceil() as usize + 6 + 2 * extra as usize);
            let points = dims.into_iter().product::<usize>();
            if points <= MAX_POINTS {
                return Ok(Self {
                    step,
                    dims,
                    origin: stats.min.as_dvec3() - (DVec3::new(2.123, 2.271, 2.397) + DVec3::splat(extra)) * step,
                });
            }
            step *= (points as f64 / MAX_POINTS as f64).cbrt() * 1.01;
        }
    }

    pub fn points(&self) -> usize {
        self.dims.into_iter().product()
    }
    /// Un point du modèle dans le repère de la grille, en pas.
    pub(super) fn grid_position(&self, p: Vec3) -> Vec3 {
        ((p.as_dvec3() - self.origin) / self.step).as_vec3()
    }
    pub(super) fn position(&self, id: usize) -> DVec3 {
        let [nx, ny, _] = self.dims;
        self.origin
            + DVec3::new(
                (id % nx) as f64,
                (id / nx % ny) as f64,
                (id / (nx * ny)) as f64,
            ) * self.step
    }
}

/// Résultat appliqué uniquement après un contrôle complet du maillage reconstruit.
pub struct Rebuilt {
    pub mesh: Mesh,
    pub step: f64,
    pub report: super::Report,
    pub small_removed: usize,
    /// La surface a été ramenée sur l'original ; sinon elle garde les escaliers de la grille.
    pub projected: bool,
    /// Reconstruction par l'extérieur : rayon de la boule, les ouvertures plus étroites sont bouchées.
    pub closed_openings: Option<f64>,
    /// Réparation par zones : part de la surface retracée, le reste est resté d'origine.
    pub retraced: Option<f64>,
}

pub fn reconstruct(source: &Mesh, step: f64) -> Result<Rebuilt> {
    // Fermer et orienter d'abord ; garder les petits morceaux pour ne pas choisir
    // implicitement ceux que l'utilisateur souhaite conserver.
    let (mut prepared, _) = super::repair(source, true, false);
    let mut small_removed = 0;
    if super::check(&prepared).open_edges > 0 {
        // Certains microvolumes parasites masquent le contour d'une ouverture.
        // Ne les retirer que si cela permet réellement de fermer le maillage.
        let (fallback, done) = super::repair(source, true, true);
        let report = super::check(&fallback);
        if report.open_edges == 0 {
            small_removed = done.small_shells + done.attached_shells;
            prepared = fallback;
        }
    }
    let plan = Plan::new(&prepared, step)?;
    let field = fill(&prepared, &plan)?;
    let mut mesh = surface(&plan, &field)?;
    drop(field);
    ensure!(
        !mesh.indices.is_empty(),
        "Aucun volume au pas choisi ; diminuer le pas pour conserver les parties fines"
    );
    mesh.recompute_normals();
    // Le passage sur la grille peut isoler des fragments plus petits qu'un
    // détail exploitable. Les retirer avec le même seuil que la réparation.
    let (cleaned, done) = super::repair(&mesh, true, true);
    small_removed += done.small_shells + done.attached_shells;
    mesh = cleaned;
    let report = super::check(&mesh);
    ensure!(
        !report.intersections_limited,
        "Contrôle du résultat incomplet : augmenter le pas de reconstruction"
    );
    ensure!(
        report.printable(),
        "Le résultat n'a pas passé le contrôle ({} croisements, {} arêtes ouvertes, {} arêtes non-manifold). Essayer un autre pas",
        report.intersections,
        report.open_edges,
        report.nonmanifold
    );
    transfer_look(source, &mut mesh, false);
    Ok(Rebuilt {
        mesh,
        step: plan.step,
        report,
        small_removed,
        projected: false,
        closed_openings: None,
        retraced: None,
    })
}

/// Pas le plus fin que le modèle justifie et que le budget de triangles permet.
pub(super) fn automatic_step(mesh: &Mesh) -> f64 {
    step_for(mesh, MIN_TRIANGLES)
}

pub(super) fn step_for(mesh: &Mesh, floor: usize) -> f64 {
    let budget = MAX_TRIANGLES.min(mesh.triangle_count().saturating_mul(2).max(floor));
    step_for_budget(mesh, budget)
}

fn step_for_budget(mesh: &Mesh, budget: usize) -> f64 {
    (mesh.stats().area * TRIANGLES_PER_STEP2 / budget as f64).sqrt()
}

/// Pas pour ne retracer que la moitié de la surface : celle de l'extérieur d'une coque à double paroi.
pub(super) fn outer_step(mesh: &Mesh) -> f64 {
    let budget = mesh.triangle_count().saturating_mul(2).max(MIN_TRIANGLES);
    step_for_budget(mesh, MAX_TRIANGLES.min(budget.saturating_mul(2)))
}

/// Dernier recours du parcours de réparation : d'abord ne retracer que les zones touchées, sinon
/// toute la surface. Le pas est calculé, la forme reprojetée sur la surface d'origine, puis l'écart
/// mesuré contre le fichier d'origine. Rien n'est gardé au-delà de l'écart toléré pour toute la réparation.
pub(super) fn rebuild_for_print(source: &Mesh, reference: Reference<'_>, remove_small: bool, unit_mm: f32, analysis: super::Analysis<'_>) -> Result<Rebuilt> {
    analysis.ensure_active()?;
    let step = automatic_step(source);
    {
        analysis.detail("Reconstruction des seules zones touchées");
        // Un raccord impossible tient souvent à la façon dont la grille tombe sur le modèle, et une
        // surface toute retracée perd ses arêtes vives : une seconde chance, l'objet retourné.
        for turn in [None, Some(Pose::half_turn())] {
            let turned = turn.map(|t| t.apply(source));
            let t = super::analysis::timing::span("zones");
            let Ok(mut zoned) = super::zones::rebuild(turned.as_deref().unwrap_or(source), step * ZONE_REFINEMENT, remove_small, analysis) else {
                continue;
            };
            drop(t);
            if let Some(turn) = turn {
                turn.undo(&mut zoned.mesh);
                if let Some((lighter, _)) = &mut zoned.lighter {
                    turn.undo(lighter);
                }
            }
            let _t = super::analysis::timing::span("écart des zones");
            // La surface allégée d'abord ; si l'allègement l'a trop écartée, la surface fine.
            let kept = zoned.lighter.take().filter(|(m, _)| reference.keeps(m));
            if kept.is_some() || reference.keeps(&zoned.mesh) {
                let (mut mesh, report) = kept.unwrap_or((zoned.mesh, zoned.report));
                transfer_look(source, &mut mesh, true);
                return Ok(Rebuilt { mesh, step: zoned.step, report, small_removed: zoned.small_removed, projected: true, closed_openings: None, retraced: Some(zoned.retraced) });
            }
        }
    }
    analysis.ensure_active()?;
    let t = super::analysis::timing::span("grille complète");
    // Des parois de CAO alignées sur la grille, ou un assemblage de pièces serrées, donnent plus de
    // triangles que prévu : un pas un peu plus grand vaut mieux que l'enveloppe, qui remplirait tout
    // l'intérieur (le boîtier d'une machine avec son mécanisme).
    let mut step = step;
    let mut coarser = 0;
    let (plan, mesh) = loop {
        let plan = Plan::new(source, step)?;
        analysis.detail("Calcul du volume");
        let field = fill(source, &plan)?;
        analysis.ensure_active()?;
        analysis.detail("Extraction de la surface");
        match surface(&plan, &field) {
            Ok(mesh) => break (plan, mesh),
            Err(error) if error.is::<TooDense>() && coarser < COARSER_TRIES => {
                step = plan.step * COARSER_STEP;
                coarser += 1;
            }
            Err(error) => return Err(error),
        }
    };
    drop(t);
    ensure!(!mesh.indices.is_empty(), "Aucun volume au pas choisi");
    let _t = super::analysis::timing::span("finition");
    finish(source, source, mesh, &plan, reference, remove_small, false, unit_mm, analysis)
}

/// La surface sortie de la grille : nettoyée, contrôlée, reprojetée sur l'original puis mesurée.
///
/// `guide` est la surface visée par la reprojection : l'original, moins ce qu'on a choisi d'en ignorer.
/// Une surface qui passe à distance de l'original (`offset`) doit y revenir sans marches.
#[allow(clippy::too_many_arguments)]
pub(super) fn finish(source: &Mesh, guide: &Mesh, mut mesh: Mesh, plan: &Plan, reference: Reference<'_>, remove_small: bool, offset: bool, unit_mm: f32, analysis: super::Analysis<'_>) -> Result<Rebuilt> {
    mesh.recompute_normals();
    let t = super::analysis::timing::span("nettoyage");
    let (cleaned, done) = super::repair_with_analysis(&mesh, true, remove_small, false, analysis);
    drop(t);
    mesh = cleaned;
    let mut report = super::check_with(&mesh, analysis);
    analysis.ensure_active()?;
    ensure!(report.printable(), "La reconstruction n'a pas passé le contrôle");
    // La reprojection ne déplace aucun sommet de plus de `PROJECTION_REACH` pas : une surface déjà trop
    // loin de l'original n'y reviendrait pas, inutile de la reprojeter.
    let t = super::analysis::timing::span("écart avant reprojection");
    let least = reference.least_gap_after_moves(&mesh, plan.step * PROJECTION_REACH);
    drop(t);
    ensure!(
        least <= reference.tolerance,
        "La reconstruction s'écarte trop de la forme d'origine (au moins {:.2} mm pour un pas de {:.2} mm)",
        least * f64::from(unit_mm),
        plan.step * f64::from(unit_mm)
    );
    analysis.detail("Reprojection sur la surface d'origine");
    let t = super::analysis::timing::span("reprojection");
    let projected = project(guide, &mesh, plan.step, offset, analysis);
    drop(t);
    let is_projected = projected.is_some();
    if let Some((smooth, checked)) = projected {
        mesh = smooth;
        report = checked;
    }
    // Les couleurs se reportent sommet par sommet : une surface allégée les perdrait. Une texture, elle,
    // se reporte par ses coordonnées et tient sur de grands triangles.
    let lighter = source.colors.is_none().then(|| lighten(&mesh, &report, |_| false, plan.step * LIGHTEN_TOLERANCE, remove_small, analysis)).flatten();
    let t = super::analysis::timing::span("écart");
    let mut gap = f64::INFINITY;
    if let Some((lighter, checked)) = lighter {
        gap = reference.gap(&lighter);
        if gap <= reference.tolerance {
            mesh = lighter;
            report = checked;
        }
    }
    if gap > reference.tolerance {
        gap = reference.gap(&mesh);
    }
    drop(t);
    ensure!(
        gap <= reference.tolerance,
        "La reconstruction s'écarte trop de la forme d'origine ({:.2} mm pour un pas de {:.2} mm)",
        gap * f64::from(unit_mm),
        plan.step * f64::from(unit_mm)
    );
    transfer_look(source, &mut mesh, false);
    Ok(Rebuilt { mesh, step: plan.step, report, small_removed: done.small_shells + done.attached_shells, projected: is_projected, closed_openings: None, retraced: None })
}

/// Écart que l'allègement d'une surface retracée peut prendre, en pas de grille.
pub(super) const LIGHTEN_TOLERANCE: f64 = 0.2;
/// En dessous de ce gain, l'allègement ne vaut pas un contrôle de plus.
const LIGHTEN_MIN_GAIN: f64 = 0.1;
/// Une surface plus petite ne vaut pas l'allègement.
const LIGHTEN_MIN_FACES: usize = 100_000;
/// Faces par bloc allégé à part, en moyenne sur les blocs que la surface traverse. Plus petits, leurs
/// bords, qui restent fins, pèseraient plus que ce qu'ils évitent de garder fin.
const LIGHTEN_BLOCK_FACES: usize = 20_000;
/// Reprises de l'allègement : chacune ramène vers le maillage fin les blocs où la précédente a créé un défaut.
const LIGHTEN_ROUNDS: usize = 8;

/// La grille laisse des faces bien plus petites que le détail qu'elle porte : sur une paroi plate,
/// des milliers de triangles là où quelques-uns suffisent. Elles sont regroupées tant que la surface
/// ne bouge pas de plus de `tolerance` ; les sommets `locked` ne bougent pas du tout.
///
/// Le regroupement se fait par blocs, dont les bords restent en place : là où il crée un défaut
/// (paroi plus fine que la tolérance, pointe), seul le bloc concerné est repris, plus prudemment, puis
/// laissé fin. Les autres ne bougent pas, et les reprises aboutissent toujours. Rien n'est gardé si le
/// contrôle en sort moins bon que `report`.
pub(super) fn lighten(mesh: &Mesh, report: &super::Report, locked: impl Fn([f32; 3]) -> bool, tolerance: f64, remove_small: bool, analysis: super::Analysis<'_>) -> Option<(Mesh, super::Report)> {
    let faces = mesh.triangle_count();
    if faces < LIGHTEN_MIN_FACES {
        return None;
    }
    let _t = super::analysis::timing::span("allègement");
    let w = super::weld(mesh);
    let positions: Vec<[f32; 3]> = w.pos.iter().map(|p| p.as_vec3().into()).collect();
    let tris: Vec<[u32; 3]> = mesh.indices.chunks_exact(3).map(|t| [t[0], t[1], t[2]].map(|i| w.id[i as usize])).collect();

    // Les blocs : une grille sur la boîte du modèle, chaque face dans le bloc de son centre. Un sommet
    // partagé entre deux blocs ne bouge pas : chaque bloc s'allège sans toucher à ses voisins.
    let (low, high) = positions.iter().fold((Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)), |(l, h), p| (l.min(Vec3::from(*p)), h.max(Vec3::from(*p))));
    let cell = |t: &[u32; 3], per_axis: usize| {
        let size = ((high - low) / per_axis as f32).max(Vec3::splat(1e-12));
        let c = t.iter().map(|&v| Vec3::from(positions[v as usize])).sum::<Vec3>() / 3.0;
        let k = ((c - low) / size).as_uvec3().min(glam::UVec3::splat(per_axis as u32 - 1));
        (k.x as usize * per_axis + k.y as usize) * per_axis + k.z as usize
    };
    // La surface n'occupe qu'une partie des blocs : leur nombre se cherche sur un échantillon de faces.
    let sample: Vec<&[u32; 3]> = tris.iter().step_by((faces / 50_000).max(1)).collect();
    let per_axis = (1..48)
        .find(|&n| {
            let mut used: Vec<usize> = sample.iter().map(|t| cell(t, n)).collect();
            used.sort_unstable();
            used.dedup();
            faces / used.len() <= LIGHTEN_BLOCK_FACES
        })
        .unwrap_or(48);
    let block_of = |t: &[u32; 3]| cell(t, per_axis);
    let mut blocks: Vec<Vec<u32>> = vec![Vec::new(); per_axis * per_axis * per_axis];
    let mut owner = vec![u32::MAX; positions.len()];
    let mut locks: Vec<bool> = positions.iter().map(|p| locked(*p)).collect();
    for t in &tris {
        let b = block_of(t);
        blocks[b].extend_from_slice(t);
        for &v in t {
            let o = &mut owner[v as usize];
            if *o == u32::MAX {
                *o = b as u32;
            } else if *o != b as u32 {
                locks[v as usize] = true;
            }
        }
    }
    drop(tris);
    blocks.retain(|b| !b.is_empty());

    // Par bloc : 0 à la tolérance, 1 au quart, 2 laissé fin.
    let mut level = vec![0u8; blocks.len()];
    let mut done: Vec<Option<Vec<u32>>> = vec![None; blocks.len()];
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).min(32);
    for _ in 0..LIGHTEN_ROUNDS {
        if analysis.cancelled() {
            return None;
        }
        let todo: Vec<usize> = (0..blocks.len()).filter(|&b| done[b].is_none()).collect();
        let chunk = todo.len().div_ceil(threads).max(1);
        let results: Vec<(usize, Vec<u32>)> = std::thread::scope(|scope| {
            let handles: Vec<_> = todo
                .chunks(chunk)
                .map(|part| {
                    let (blocks, level, positions, locks) = (&blocks, &level, &positions, &locks);
                    scope.spawn(move || {
                        let adapter = meshopt::VertexDataAdapter::new(bytemuck::cast_slice(positions), std::mem::size_of::<[f32; 3]>(), 0).expect("sommets alignés");
                        part.iter()
                            .map(|&b| {
                                let kept = match level[b] {
                                    2 => blocks[b].clone(),
                                    l => {
                                        let tolerance = if l == 0 { tolerance } else { tolerance / 4.0 };
                                        let options = meshopt::SimplifyOptions::ErrorAbsolute | meshopt::SimplifyOptions::Sparse | meshopt::SimplifyOptions::RegularizeLight;
                                        meshopt::simplify_with_locks(&blocks[b], &adapter, locks, 0, tolerance as f32, options, None)
                                    }
                                };
                                (b, kept)
                            })
                            .collect::<Vec<_>>()
                    })
                })
                .collect();
            handles.into_iter().flat_map(|h| h.join().unwrap()).collect()
        });
        for (b, kept) in results {
            done[b] = Some(kept);
        }
        let kept_faces: usize = done.iter().map(|d| d.as_ref().map_or(0, Vec::len) / 3).sum();
        if kept_faces as f64 > faces as f64 * (1.0 - LIGHTEN_MIN_GAIN) {
            return None;
        }
        let mut map = vec![u32::MAX; positions.len()];
        let mut lighter = Mesh::default();
        let mut face_block = Vec::with_capacity(kept_faces);
        for (b, kept) in done.iter().enumerate() {
            for &v in kept.as_deref().unwrap_or_default() {
                if map[v as usize] == u32::MAX {
                    map[v as usize] = lighter.positions.len() as u32;
                    lighter.positions.push(positions[v as usize]);
                }
                lighter.indices.push(map[v as usize]);
            }
            face_block.resize(lighter.indices.len() / 3, b as u32);
        }
        lighter.recompute_normals();
        // Le regroupement laisse des faces écrasées et des doublons : le nettoyage retire ce qu'il peut.
        let (cleaned, _) = super::repair_with_analysis(&lighter, true, remove_small, false, analysis);
        let (checked, pairs) = super::check_with_pairs(&cleaned, analysis);
        // Pas une face écrasée de plus : elles ne gênent pas l'impression, mais le bilan les compte, et
        // une surface allégée qui en porterait des centaines passerait pour moins bonne que l'autre.
        if checked.printable() && checked.remaining(remove_small) <= report.remaining(remove_small) && checked.degenerate <= report.degenerate {
            return Some((cleaned, checked));
        }
        // Les blocs fautifs sont repris plus prudemment, puis laissés fins.
        let mut blocks_at: HashMap<[u32; 3], Vec<u32>, BuildHasherDefault<FxHasher>> = HashMap::default();
        for (f, t) in lighter.indices.chunks_exact(3).enumerate() {
            for &v in t {
                let at = blocks_at.entry(lighter.positions[v as usize].map(f32::to_bits)).or_default();
                if !at.contains(&face_block[f]) {
                    at.push(face_block[f]);
                }
            }
        }
        let mut changed = false;
        for p in lightened_faults(&cleaned, pairs?) {
            for &b in blocks_at.get(&p.map(f32::to_bits)).map_or(&[][..], Vec::as_slice) {
                let b = b as usize;
                if level[b] < 2 && done[b].is_some() {
                    level[b] += 1;
                    done[b] = None;
                    changed = true;
                }
            }
        }
        if !changed {
            return None;
        }
    }
    None
}

/// Sommets des défauts d'une surface allégée : croisements, faces en double ou écrasées, arêtes qui ne
/// sont pas bordées de deux faces, sommets où se touchent deux éventails.
fn lightened_faults(mesh: &Mesh, pairs: Vec<(usize, usize)>) -> Vec<[f32; 3]> {
    let w = super::weld(mesh);
    let tri = |f: usize| [0, 1, 2].map(|k| w.id[mesh.indices[f * 3 + k] as usize]);
    let mut marked = vec![false; w.pos.len()];
    let mark = |t: [u32; 3], marked: &mut Vec<bool>| t.iter().for_each(|&v| marked[v as usize] = true);
    for (a, b) in pairs {
        mark(tri(a), &mut marked);
        mark(tri(b), &mut marked);
    }
    let faces = mesh.indices.len() / 3;
    for f in 0..faces {
        let t = tri(f);
        let [a, b, c] = t.map(|v| w.pos[v as usize]);
        let longest = (b - a).length_squared().max((c - b).length_squared()).max((a - c).length_squared());
        if (b - a).cross(c - a).length() <= super::FLAT * longest {
            mark(t, &mut marked);
        }
    }
    let mut keys: Vec<([u32; 3], usize)> = (0..faces)
        .map(|f| {
            let mut k = tri(f);
            k.sort_unstable();
            (k, f)
        })
        .collect();
    keys.sort_unstable();
    for same in keys.chunk_by(|a, b| a.0 == b.0).filter(|same| same.len() > 1) {
        for (_, f) in same {
            mark(tri(*f), &mut marked);
        }
    }
    let mut edges: HashMap<(u32, u32), u32, BuildHasherDefault<FxHasher>> = HashMap::default();
    for f in 0..faces {
        let t = tri(f);
        for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
            if a != b {
                *edges.entry((a.min(b), a.max(b))).or_default() += 1;
            }
        }
    }
    for ((a, b), n) in edges {
        if n != 2 {
            marked[a as usize] = true;
            marked[b as usize] = true;
        }
    }
    // Faces autour de chaque sommet, réunies par leurs arêtes communes : plus d'un groupe, c'est un contact.
    let mut around: Vec<Vec<u32>> = vec![Vec::new(); w.pos.len()];
    for f in 0..faces {
        for v in tri(f) {
            around[v as usize].push(f as u32);
        }
    }
    for (v, list) in around.iter().enumerate() {
        if list.len() < 3 || marked[v] {
            continue;
        }
        let others = |f: u32| tri(f as usize).into_iter().filter(move |&u| u as usize != v);
        let mut stack = vec![list[0]];
        let mut reached = vec![false; list.len()];
        reached[0] = true;
        while let Some(f) = stack.pop() {
            for (k, &g) in list.iter().enumerate() {
                if !reached[k] && others(f).any(|u| others(g).any(|x| x == u)) {
                    reached[k] = true;
                    stack.push(g);
                }
            }
        }
        if reached.iter().any(|r| !r) {
            marked[v] = true;
        }
    }
    // Chaque sommet soudé, sous chacune de ses positions dans le maillage.
    let mut out = Vec::new();
    for (v, &id) in w.id.iter().enumerate() {
        if marked[id as usize] {
            out.push(mesh.positions[v]);
        }
    }
    out
}

/// Le plus long déplacement d'un sommet par la reprojection, en pas de grille.
const PROJECTION_REACH: f64 = 1.5;

/// Ramène chaque sommet sur la surface d'origine. Là où cela crée un défaut, le voisinage recule
/// vers la grille, à moitié d'abord : le résultat reste valide et le détail n'y est perdu qu'en dernier.
fn project(source: &Mesh, mesh: &Mesh, step: f64, offset: bool, analysis: super::Analysis<'_>) -> Option<(Mesh, super::Report)> {
    const ATTEMPTS: usize = 12;
    /// Tentatives de plus, une fois revenu sur la grille partout où un recul a déjà eu lieu.
    const LAST_ATTEMPTS: usize = 4;
    const HALVINGS: usize = 3;
    /// Couronnes sur lesquelles un recul se fond dans son voisinage.
    const FADE_RINGS: usize = 8;
    let tree = Bvh::build(&source.positions, &source.indices);
    let grid = &mesh.positions;
    let targets = super::shape::closest_points(source, &tree, grid);
    let mut weight = vec![1f32; grid.len()];
    // La surface sur la grille a passé le contrôle : seules les faces qui en partent peuvent créer
    // un croisement. Elles sont cherchées seules, et le contrôle complet n'est refait que lorsqu'il
    // n'en reste aucun.
    let on_grid = Bvh::build(grid, &mesh.indices);
    let grid_weld = super::weld(mesh);
    for attempt in 0..ATTEMPTS + LAST_ATTEMPTS {
        if analysis.cancelled() {
            return None;
        }
        if attempt == ATTEMPTS {
            // Un pli peut glisser d'une rangée de la grille à la suivante le long d'une arête vive : la
            // marche entre un sommet revenu sur la grille et son voisin reprojeté recrée le pli juste à
            // côté, une rangée par tentative. Tout ce qui a déjà reculé revient sur la grille, et le
            // retour se fait désormais en pente. Mieux vaut quelques bandes en marches que toute la surface.
            for w in &mut weight {
                if *w < 1.0 {
                    *w = 0.0;
                }
            }
        }
        let mut candidate = mesh.clone();
        let applied = if offset || attempt >= ATTEMPTS { faded(&weight, &mesh.indices, FADE_RINGS) } else { weight.clone() };
        for (i, p) in candidate.positions.iter_mut().enumerate() {
            let move_to = targets[i] - Vec3::from(*p);
            let distance = f64::from(move_to.length());
            if offset {
                // Un bouchon reste loin de l'original : il s'en détache en pente, pas en falaise.
                // Le déplacement, distance × reach, culmine à PROJECTION_REACH pas.
                let reach = (2.0 - distance / (step * PROJECTION_REACH)).clamp(0.0, 1.0) as f32;
                *p = (Vec3::from(*p) + move_to * applied[i] * reach).into();
            } else if distance <= step * PROJECTION_REACH {
                *p = (Vec3::from(*p) + move_to * applied[i]).into();
            }
        }
        candidate.recompute_normals();
        let moved: Vec<bool> = candidate
            .indices
            .chunks_exact(3)
            .map(|t| t.iter().any(|&v| candidate.positions[v as usize] != grid[v as usize]))
            .collect();
        let welded = super::weld(&candidate);
        let crossings = super::intersections::crossings_of_moved(&candidate, &welded.id, &on_grid, &moved, analysis);
        if analysis.cancelled() {
            return None;
        }
        let pairs = if crossings.is_empty() && super::welded_alike(grid, &grid_weld.id, &candidate.positions, &welded.id) {
            // Entre deux faces restées en place, rien n'a changé : la surface sur la grille n'avait
            // aucun croisement, il n'y en a donc aucun.
            let report = super::check_without_crossings(&candidate, analysis);
            if report.printable() {
                return Some((candidate, report));
            }
            Some(Vec::new())
        } else if crossings.is_empty() {
            let (report, pairs) = super::check_with_pairs(&candidate, analysis);
            if report.printable() {
                return Some((candidate, report));
            }
            pairs
        } else {
            Some(crossings)
        };
        let mut marked = faulty_vertices(&candidate, grid, pairs, analysis)?;
        // Une couronne : le pli vient souvent des sommets voisins.
        let mut next = marked.clone();
        for t in candidate.indices.chunks_exact(3) {
            if t.iter().any(|&v| marked[v as usize]) {
                for &v in t {
                    next[v as usize] = true;
                }
            }
        }
        marked = next;
        for (w, m) in weight.iter_mut().zip(marked) {
            if m {
                *w = if attempt < HALVINGS { *w * 0.5 } else { 0.0 };
            }
        }
    }
    None
}

/// Le poids de chaque sommet, limité par celui de ses voisins : il ne regagne qu'une part de 1 par couronne.
fn faded(weight: &[f32], indices: &[u32], rings: usize) -> Vec<f32> {
    let mut faded = weight.to_vec();
    let slope = 1.0 / rings as f32;
    for _ in 0..rings {
        for t in indices.chunks_exact(3) {
            for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                let (a, b) = (a as usize, b as usize);
                faded[a] = faded[a].min(faded[b] + slope);
                faded[b] = faded[b].min(faded[a] + slope);
            }
        }
    }
    faded
}

/// Sommets des faces croisées, écrasées ou en double, et sommets ramenés au même point. Rien
/// de marqué veut dire que reculer ne servirait à rien.
///
/// `pairs` : les croisements que le contrôle du candidat vient de trouver, s'il les a tous cherchés.
pub(super) fn faulty_vertices(candidate: &Mesh, grid: &[[f32; 3]], pairs: Option<Vec<(usize, usize)>>, analysis: super::Analysis<'_>) -> Option<Vec<bool>> {
    let w = super::weld(candidate);
    let pairs = match pairs {
        Some(pairs) => pairs,
        None => {
            let inner = Bvh::build(&candidate.positions, &candidate.indices);
            let (pairs, limited) = super::intersections::all_pairs(candidate, &w.id, &inner, analysis);
            if limited {
                return None;
            }
            pairs
        }
    };
    let mut marked = vec![false; grid.len()];
    let mut mark_face = |face: usize| {
        for &v in &candidate.indices[face * 3..face * 3 + 3] {
            marked[v as usize] = true;
        }
    };
    for (a, b) in pairs {
        mark_face(a);
        mark_face(b);
    }
    let mut keys: Vec<([u32; 3], u32)> = Vec::with_capacity(candidate.triangle_count());
    for (face, t) in candidate.indices.chunks_exact(3).enumerate() {
        let [a, b, c] = [t[0], t[1], t[2]].map(|v| w.id[v as usize]);
        let p = [a, b, c].map(|v| w.pos[v as usize]);
        let longest = (p[1] - p[0]).length_squared().max((p[2] - p[0]).length_squared()).max((p[2] - p[1]).length_squared());
        if a == b || b == c || a == c || (p[1] - p[0]).cross(p[2] - p[0]).length() <= super::FLAT * longest {
            mark_face(face);
        }
        let mut key = [a, b, c];
        key.sort_unstable();
        keys.push((key, face as u32));
    }
    keys.sort_unstable();
    for same in keys.chunk_by(|a, b| a.0 == b.0).filter(|same| same.len() > 1) {
        for (_, face) in same {
            mark_face(*face as usize);
        }
    }
    let mut first = vec![u32::MAX; w.pos.len()];
    for (v, &id) in w.id.iter().enumerate() {
        let seen = first[id as usize];
        if seen == u32::MAX {
            first[id as usize] = v as u32;
        } else if grid[seen as usize] != grid[v] {
            marked[v] = true;
            marked[seen as usize] = true;
        }
    }
    marked.iter().any(|m| *m).then_some(marked)
}

#[derive(Clone, Copy)]
struct Crossing {
    x: f64,
    delta: i32,
}

fn cross(a: DVec2, b: DVec2) -> f64 {
    a.x * b.y - a.y * b.x
}

pub(super) fn fill(mesh: &Mesh, plan: &Plan) -> Result<Vec<i8>> {
    let [nx, ny, nz] = plan.dims;
    let mut columns = vec![Vec::<Crossing>::new(); ny * nz];
    for t in mesh.indices.chunks_exact(3) {
        let mut p = [t[0], t[1], t[2]]
            .map(|i| (Vec3::from(mesh.positions[i as usize]).as_dvec3() - plan.origin) / plan.step);
        let yz = |p: DVec3| DVec2::new(p.y, p.z);
        let signed = cross(yz(p[1] - p[0]), yz(p[2] - p[0]));
        if signed.abs() < 1e-20 {
            continue;
        }
        let delta = if signed > 0.0 { -1 } else { 1 };
        if signed < 0.0 {
            p.swap(1, 2);
        }
        let area = signed.abs();
        let lo_y = p
            .iter()
            .map(|p| p.y)
            .fold(f64::INFINITY, f64::min)
            .ceil()
            .max(0.0) as usize;
        let hi_y = p
            .iter()
            .map(|p| p.y)
            .fold(f64::NEG_INFINITY, f64::max)
            .floor()
            .min(ny as f64 - 1.0) as usize;
        let lo_z = p
            .iter()
            .map(|p| p.z)
            .fold(f64::INFINITY, f64::min)
            .ceil()
            .max(0.0) as usize;
        let hi_z = p
            .iter()
            .map(|p| p.z)
            .fold(f64::NEG_INFINITY, f64::max)
            .floor()
            .min(nz as f64 - 1.0) as usize;
        let include = |edge: DVec2, d: f64| {
            d > 0.0 || (d == 0.0 && (edge.y > 0.0 || (edge.y == 0.0 && edge.x < 0.0)))
        };
        for z in lo_z..=hi_z {
            for y in lo_y..=hi_y {
                let q = DVec2::new(y as f64, z as f64);
                let d = [0, 1, 2].map(|k| cross(yz(p[(k + 1) % 3] - p[k]), q - yz(p[k])));
                if !(0..3).all(|k| include(yz(p[(k + 1) % 3] - p[k]), d[k])) {
                    continue;
                }
                let x = (p[0].x * d[1] + p[1].x * d[2] + p[2].x * d[0]) / area;
                columns[y + ny * z].push(Crossing { x, delta });
            }
        }
    }
    let mut field = vec![127i8; plan.points()];
    let mut bad = 0usize;
    for (column, hits) in columns.iter_mut().enumerate() {
        if hits.is_empty() {
            continue;
        }
        hits.sort_by(|a, b| a.x.total_cmp(&b.x));
        let mut boundaries = Vec::new();
        let (mut winding, mut i) = (0i32, 0usize);
        while i < hits.len() {
            let x = hits[i].x;
            let inside = winding != 0;
            while i < hits.len() && (hits[i].x - x).abs() <= 1e-8 {
                winding += hits[i].delta;
                i += 1;
            }
            if inside != (winding != 0) {
                boundaries.push(x);
            }
        }
        if winding != 0 || boundaries.len() % 2 != 0 {
            // Un rayon passé par un trou ou un défaut : la colonne voisine le remplace,
            // un seul rayon illisible ne doit pas faire renoncer à tout le modèle.
            bad += 1;
            if column > 0 {
                field.copy_within(nx * (column - 1)..nx * column, nx * column);
            }
            continue;
        }
        let mut j = 0;
        for x in 0..nx {
            let x = x as f64;
            while j < boundaries.len() && boundaries[j] <= x {
                j += 1;
            }
            let left = if j > 0 {
                x - boundaries[j - 1]
            } else {
                f64::INFINITY
            };
            let right = boundaries.get(j).map_or(f64::INFINITY, |b| *b - x);
            // Éviter les zéros aux sommets de grille et les triangles très fins.
            let distance = (left.min(right).min(1.0) * 127.0).round().clamp(1.0, 127.0) as i8;
            field[x as usize + nx * column] = if j % 2 == 1 { -distance } else { distance };
        }
    }
    ensure!(
        bad * MAX_BAD_COLUMNS <= columns.len(),
        "Le volume n'est pas fermé sur {bad} rayons de reconstruction ; réparer les ouvertures d'abord"
    );
    Ok(field)
}

/// La surface dépasserait le plafond de triangles : un pas plus grand la ferait tenir.
#[derive(Debug)]
pub(super) struct TooDense;

impl std::fmt::Display for TooDense {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("Reconstruction trop dense : augmenter le pas (maximum huit millions de triangles)")
    }
}

impl std::error::Error for TooDense {}

pub(super) fn surface(plan: &Plan, field: &[i8]) -> Result<Mesh> {
    let [nx, ny, nz] = plan.dims;
    let mut mesh = Mesh::default();
    let mut edges: HashMap<u64, u32, BuildHasherDefault<FxHasher>> = HashMap::default();
    for z in 0..nz - 1 {
        for y in 0..ny - 1 {
            for x in 0..nx - 1 {
                let ids = CORNERS.map(|[dx, dy, dz]| (x + dx) + nx * ((y + dy) + ny * (z + dz)));
                if ids.iter().all(|&i| field[i] < 0) || ids.iter().all(|&i| field[i] > 0) {
                    continue;
                }
                for tet in TETS {
                    let mut inside = [0; 4];
                    let mut outside = [0; 4];
                    let (mut ni, mut no) = (0, 0);
                    for k in tet {
                        if field[ids[k]] < 0 {
                            inside[ni] = ids[k];
                            ni += 1;
                        } else {
                            outside[no] = ids[k];
                            no += 1;
                        }
                    }
                    if ni == 0 || no == 0 {
                        continue;
                    }
                    let outward = outside[..no]
                        .iter()
                        .map(|&i| plan.position(i))
                        .sum::<DVec3>()
                        / no as f64
                        - inside[..ni]
                            .iter()
                            .map(|&i| plan.position(i))
                            .sum::<DVec3>()
                            / ni as f64;
                    let mut edge = |a: usize, b: usize| {
                        let (a, b) = if a < b { (a, b) } else { (b, a) };
                        *edges.entry((a as u64) << 32 | b as u64).or_insert_with(|| {
                            let t =
                                f64::from(field[a]) / (f64::from(field[a]) - f64::from(field[b]));
                            let p = plan.position(a).lerp(plan.position(b), t).as_vec3();
                            let i = mesh.positions.len() as u32;
                            mesh.positions.push(p.into());
                            i
                        })
                    };
                    let mut triangles = [[0; 3]; 2];
                    let n = if ni == 1 {
                        triangles[0] = [
                            edge(inside[0], outside[0]),
                            edge(inside[0], outside[1]),
                            edge(inside[0], outside[2]),
                        ];
                        1
                    } else if no == 1 {
                        triangles[0] = [
                            edge(outside[0], inside[0]),
                            edge(outside[0], inside[1]),
                            edge(outside[0], inside[2]),
                        ];
                        1
                    } else {
                        let [a, b, c, d] = [
                            edge(inside[0], outside[0]),
                            edge(inside[0], outside[1]),
                            edge(inside[1], outside[0]),
                            edge(inside[1], outside[1]),
                        ];
                        triangles = [[a, b, d], [a, d, c]];
                        2
                    };
                    for mut t in triangles[..n].iter().copied() {
                        let [a, b, c] =
                            t.map(|i| Vec3::from(mesh.positions[i as usize]).as_dvec3());
                        if (b - a).cross(c - a).dot(outward) < 0.0 {
                            t.swap(1, 2);
                        }
                        mesh.indices.extend(t);
                    }
                    if mesh.triangle_count() > MAX_TRIANGLES {
                        return Err(TooDense.into());
                    }
                }
            }
        }
    }
    Ok(mesh)
}

/// La couleur de la surface d'origine au point le plus proche.
struct ColorSampler<'a> {
    source: &'a Mesh,
    tree: Bvh,
    textures: Vec<Option<usize>>,
}

impl<'a> ColorSampler<'a> {
    fn new(source: &'a Mesh) -> Self {
        let mut textures = vec![None; source.triangle_count()];
        for p in &source.parts {
            textures[p.first as usize / 3..(p.first + p.count) as usize / 3].fill(p.texture);
        }
        Self { source, tree: Bvh::build(&source.positions, &source.indices), textures }
    }

    fn at(&self, p: Vec3) -> [u8; 4] {
        let (source, textures) = (self.source, &self.textures);
        let (tri, q) = self.tree.closest_triangle(&source.positions, &source.indices, p);
        if tri == u32::MAX {
            return DEFAULT_COLOR;
        }
        let t = &source.indices[tri as usize * 3..tri as usize * 3 + 3];
        let bary = barycentric(source, tri, q);
        let mut color = [0.0f64; 4];
        for k in 0..3 {
            let c = source.colors.as_ref().map_or(
                if textures[tri as usize].is_some() { [255; 4] } else { DEFAULT_COLOR },
                |c| c[t[k] as usize],
            );
            for channel in 0..4 {
                color[channel] += f64::from(c[channel]) * bary[k];
            }
        }
        if let (Some(uvs), Some(texture)) = (&source.uvs, textures[tri as usize].and_then(|i| source.textures.get(i))) {
            let uv = [0, 1].map(|axis| (0..3).map(|k| f64::from(uvs[t[k] as usize][axis]) * bary[k]).sum::<f64>() as f32);
            let texel = texture.sample(uv);
            for k in 0..4 {
                color[k] *= f64::from(texel[k]) / 255.0;
            }
        }
        color.map(|c| c.round().clamp(0.0, 255.0) as u8)
    }
}

/// Coordonnées barycentriques de `p`, ramené dans le plan du triangle `tri` ; hors du triangle,
/// certaines sont négatives.
fn barycentric(source: &Mesh, tri: u32, p: Vec3) -> [f64; 3] {
    let t = &source.indices[tri as usize * 3..tri as usize * 3 + 3];
    let [a, b, c] = [t[0], t[1], t[2]].map(|v| Vec3::from(source.positions[v as usize]).as_dvec3());
    let (v0, v1, v2) = (b - a, c - a, p.as_dvec3() - a);
    let (d00, d01, d11, d20, d21) = (v0.dot(v0), v0.dot(v1), v1.dot(v1), v2.dot(v0), v2.dot(v1));
    let denom = d00 * d11 - d01 * d01;
    if denom.abs() > 1e-30 {
        let v = (d11 * d20 - d01 * d21) / denom;
        let w = (d00 * d21 - d01 * d20) / denom;
        [1.0 - v - w, v, w]
    } else {
        [1.0, 0.0, 0.0]
    }
}

/// Reporte l'apparence de l'original sur la surface refaite : un modèle texturé garde sa texture,
/// sinon ses couleurs passent par sommet, lissées, ou par face (`sharp`) sur de grandes faces gardées.
fn transfer_look(source: &Mesh, mesh: &mut Mesh, sharp: bool) {
    if !source.textures.is_empty() && source.uvs.is_some() {
        transfer_texture(source, mesh);
    } else if sharp {
        transfer_colors_by_face(source, mesh);
    } else {
        transfer_colors(source, mesh);
    }
}

/// Les îlots de l'atlas : triangles reliés par des coins qui ont même position et même coordonnée
/// de texture. Deux îlots se touchent dans l'espace, pas dans l'image.
fn uv_islands(source: &Mesh, uvs: &[[f32; 2]]) -> Vec<u32> {
    let mut ids: HashMap<([u32; 3], [u32; 2]), u32, BuildHasherDefault<FxHasher>> = HashMap::default();
    let canonical: Vec<u32> = source
        .positions
        .iter()
        .zip(uvs)
        .map(|(p, uv)| {
            let next = ids.len() as u32;
            *ids.entry((p.map(f32::to_bits), uv.map(f32::to_bits))).or_insert(next)
        })
        .collect();
    let mut parent: Vec<u32> = (0..ids.len() as u32).collect();
    fn find(parent: &mut [u32], mut i: u32) -> u32 {
        while parent[i as usize] != i {
            parent[i as usize] = parent[parent[i as usize] as usize];
            i = parent[i as usize];
        }
        i
    }
    for t in source.indices.chunks_exact(3) {
        let a = find(&mut parent, canonical[t[0] as usize]);
        for &v in &t[1..] {
            let b = find(&mut parent, canonical[v as usize]);
            if a != b {
                parent[b as usize] = a;
            }
        }
    }
    source.indices.chunks_exact(3).map(|t| find(&mut parent, canonical[t[0] as usize])).collect()
}

/// Un modèle texturé garde sa texture : chaque coin reprend la coordonnée de texture de l'original
/// au même endroit, chaque triangle la texture de son centre. Un triangle à cheval sur une couture de
/// l'atlas prendrait des coins dans deux îlots et étalerait toute l'image entre eux : ses coins restent
/// dans l'îlot de son centre, prolongé au besoin un peu au-delà de son bord.
fn transfer_texture(source: &Mesh, mesh: &mut Mesh) {
    let Some(source_uvs) = source.uvs.as_deref() else { return };
    let sampler = ColorSampler::new(source);
    let islands = uv_islands(source, source_uvs);
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).min(32);
    let size = (mesh.indices.len() / 3).div_ceil(threads).max(1) * 3;
    let positions = &mesh.positions;
    type Corners = (Option<usize>, [[f32; 2]; 3], Option<[[u8; 4]; 3]>);
    let triangles: Vec<Corners> = std::thread::scope(|scope| {
        let handles: Vec<_> = mesh
            .indices
            .chunks(size)
            .map(|part| {
                let (sampler, islands) = (&sampler, &islands);
                scope.spawn(move || {
                    let closest = |q: Vec3| sampler.tree.closest_triangle(&source.positions, &source.indices, q).0;
                    part.chunks_exact(3)
                        .map(|t| {
                            let [a, b, c] = [t[0], t[1], t[2]].map(|v| Vec3::from(positions[v as usize]));
                            let center = (a + b + c) / 3.0;
                            let home = closest(center);
                            if home == u32::MAX {
                                return (None, [[0.0; 2]; 3], None);
                            }
                            let texture = sampler.textures[home as usize];
                            let mut uvs = [[0.0f32; 2]; 3];
                            let mut colors = [[0u8; 4]; 3];
                            for (k, q) in [a, b, c].into_iter().enumerate() {
                                let near = closest(q.lerp(center, 0.02));
                                let tri = if near != u32::MAX
                                    && islands[near as usize] == islands[home as usize]
                                    && sampler.textures[near as usize] == texture
                                {
                                    near
                                } else {
                                    home
                                };
                                let bary = barycentric(source, tri, q);
                                let s = &source.indices[tri as usize * 3..tri as usize * 3 + 3];
                                uvs[k] = [0, 1].map(|axis| (0..3).map(|j| f64::from(source_uvs[s[j] as usize][axis]) * bary[j]).sum::<f64>() as f32);
                                if let Some(c) = &source.colors {
                                    colors[k] = [0, 1, 2, 3].map(|ch| (0..3).map(|j| f64::from(c[s[j] as usize][ch]) * bary[j]).sum::<f64>().round().clamp(0.0, 255.0) as u8);
                                }
                            }
                            (texture, uvs, source.colors.is_some().then_some(colors))
                        })
                        .collect::<Vec<_>>()
                })
            })
            .collect();
        handles.into_iter().flat_map(|h| h.join().unwrap()).collect()
    });
    // Les triangles regroupés par texture, et un sommet dédoublé là où ses coins diffèrent.
    let mut order: Vec<usize> = (0..triangles.len()).collect();
    order.sort_by_key(|&i| triangles[i].0.map_or(0, |t| t + 1));
    let mut split: HashMap<(u32, [u32; 2], [u8; 4]), u32, BuildHasherDefault<FxHasher>> = HashMap::default();
    let (mut new_positions, mut new_uvs) = (Vec::with_capacity(mesh.positions.len()), Vec::with_capacity(mesh.positions.len()));
    let mut new_colors = source.colors.as_ref().map(|_| Vec::with_capacity(mesh.positions.len()));
    let mut indices = Vec::with_capacity(mesh.indices.len());
    let mut parts: Vec<crate::mesh::Part> = Vec::new();
    for &i in &order {
        let (texture, uvs, colors) = &triangles[i];
        match parts.last_mut() {
            Some(p) if p.texture == *texture => p.count += 3,
            _ => parts.push(crate::mesh::Part { first: indices.len() as u32, count: 3, texture: *texture }),
        }
        for k in 0..3 {
            let v = mesh.indices[i * 3 + k];
            let color = colors.map_or([0; 4], |c| c[k]);
            let index = *split.entry((v, uvs[k].map(f32::to_bits), color)).or_insert_with(|| {
                new_positions.push(mesh.positions[v as usize]);
                new_uvs.push(uvs[k]);
                if let Some(c) = &mut new_colors {
                    c.push(color);
                }
                new_positions.len() as u32 - 1
            });
            indices.push(index);
        }
    }
    mesh.positions = new_positions;
    mesh.uvs = Some(new_uvs);
    mesh.colors = new_colors;
    mesh.indices = indices;
    mesh.parts = parts;
    mesh.textures = source.textures.clone();
    mesh.faces = None;
    mesh.recompute_normals();
}

fn transfer_colors(source: &Mesh, mesh: &mut Mesh) {
    if source.colors.is_none() && source.textures.is_empty() {
        return;
    }
    let sampler = ColorSampler::new(source);
    mesh.colors = Some(mesh.positions.iter().map(|&p| sampler.at(Vec3::from(p))).collect());
}

/// Pour les grandes faces gardées telles quelles : chaque coin prend la couleur de sa face, lue juste
/// à l'intérieur. Un sommet posé entre deux couleurs est dédoublé, sinon elles baveraient l'une sur l'autre.
fn transfer_colors_by_face(source: &Mesh, mesh: &mut Mesh) {
    if source.colors.is_none() {
        return;
    }
    let sampler = ColorSampler::new(source);
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).min(32);
    let size = (mesh.indices.len() / 3).div_ceil(threads).max(1) * 3;
    let positions = &mesh.positions;
    let corners: Vec<[u8; 4]> = std::thread::scope(|scope| {
        let handles: Vec<_> = mesh
            .indices
            .chunks(size)
            .map(|part| {
                let sampler = &sampler;
                scope.spawn(move || {
                    let mut out = Vec::with_capacity(part.len());
                    for t in part.chunks_exact(3) {
                        let [a, b, c] = [t[0], t[1], t[2]].map(|v| Vec3::from(positions[v as usize]));
                        let center = (a + b + c) / 3.0;
                        out.extend([a, b, c].map(|q| sampler.at(q.lerp(center, 0.02))));
                    }
                    out
                })
            })
            .collect();
        handles.into_iter().flat_map(|h| h.join().unwrap()).collect()
    });
    let mut split: std::collections::HashMap<(u32, [u8; 4]), u32> = std::collections::HashMap::with_capacity(mesh.positions.len());
    let mut new_positions = Vec::with_capacity(mesh.positions.len());
    let mut colors = Vec::with_capacity(mesh.positions.len());
    for (index, color) in mesh.indices.iter_mut().zip(corners) {
        let p = mesh.positions[*index as usize];
        *index = *split.entry((*index, color)).or_insert_with(|| {
            new_positions.push(p);
            colors.push(color);
            new_positions.len() as u32 - 1
        });
    }
    mesh.positions = new_positions;
    mesh.colors = Some(colors);
    mesh.recompute_normals();
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn colors_stay_sharp_on_large_kept_faces() {
        // Deux grands triangles de couleurs différentes : leur arête commune ne doit pas baver.
        const CORNERS: [[f32; 3]; 4] = [[0., 0., 0.], [10., 0., 0.], [10., 10., 0.], [0., 10., 0.]];
        let (red, blue) = ([200, 0, 0, 255], [0, 0, 200, 255]);
        let source = Mesh {
            positions: vec![CORNERS[0], CORNERS[1], CORNERS[2], CORNERS[0], CORNERS[2], CORNERS[3]],
            colors: Some(vec![red, red, red, blue, blue, blue]),
            indices: vec![0, 1, 2, 3, 4, 5],
            ..Default::default()
        };
        let mut kept = Mesh { positions: CORNERS.to_vec(), indices: vec![0, 1, 2, 0, 2, 3], ..Default::default() };
        transfer_colors_by_face(&source, &mut kept);
        let colors = kept.colors.as_ref().unwrap();
        assert_eq!(kept.positions.len(), 6);
        assert!(kept.indices[..3].iter().all(|&v| colors[v as usize] == red));
        assert!(kept.indices[3..].iter().all(|&v| colors[v as usize] == blue));
    }

    #[test]
    fn sharp_corners_do_not_prevent_the_return_to_the_original_surface() {
        // Plusieurs sommets de la grille visent le même coin : ils ne doivent pas tout faire échouer.
        let source = cube(Vec3::splat(0.37), 10.0);
        let rebuilt = rebuild_for_print(&source, Reference::of(&source), false, 1.0, crate::repair::Analysis::Quick).unwrap();
        assert!(rebuilt.projected);
        assert!(rebuilt.report.printable());
        let shape = crate::repair::shape::deviation(&source, &rebuilt.mesh);
        assert!(shape.added_max as f64 <= rebuilt.step, "{shape:?}");
    }

    fn cube(offset: Vec3, size: f32) -> Mesh {
        let mut m = Mesh {
            positions: CORNERS
                .map(|p| (Vec3::new(p[0] as f32, p[1] as f32, p[2] as f32) * size + offset).into())
                .to_vec(),
            indices: vec![
                0, 2, 3, 0, 3, 1, 4, 5, 7, 4, 7, 6, 0, 1, 5, 0, 5, 4, 2, 6, 7, 2, 7, 3, 0, 4, 6, 0,
                6, 2, 1, 3, 7, 1, 7, 5,
            ],
            ..Default::default()
        };
        m.recompute_normals();
        m
    }
    #[test]
    fn overlapping_closed_solids_are_united_without_a_parity_hole() {
        let mut m = cube(Vec3::ZERO, 2.0);
        let other = cube(Vec3::splat(1.0), 2.0);
        m.positions.extend(other.positions);
        m.indices.extend(other.indices.into_iter().map(|i| i + 8));
        m.recompute_normals();
        assert!(super::super::check(&m).intersections > 0);
        let out = reconstruct(&m, 0.2).unwrap();
        assert!(out.report.printable());
        assert_eq!(out.report.intersections, 0);
        assert_eq!(out.report.shells, 1);
        assert!((out.mesh.stats().volume.abs() - 15.0).abs() < 1.5);
        assert_eq!(m.triangle_count(), 24);
    }
    #[test]
    fn cavities_are_preserved_and_memory_plan_is_bounded() {
        let mut m = cube(Vec3::ZERO, 4.0);
        let mut hole = cube(Vec3::ONE, 2.0);
        hole.flip_winding();
        m.positions.extend(hole.positions);
        m.indices.extend(hole.indices.into_iter().map(|i| i + 8));
        m.recompute_normals();
        let out = reconstruct(&m, 0.25).unwrap();
        assert_eq!(out.report.shells, 2);
        assert!(out.report.printable());
        assert!((out.mesh.stats().volume.abs() - 56.0).abs() < 4.0);
        let plan = Plan::new(&m, 1e-12).unwrap();
        assert!(plan.points() <= MAX_POINTS);
        assert!(plan.step > 1e-12);
        assert!(Plan::new(&m, 0.0).is_err());
    }

    #[test]
    fn a_folded_single_shell_is_reconstructed_without_crossings() {
        let mut m = cube(Vec3::ZERO, 2.0);
        m.positions[7] = [1.0, 1.0, -1.0];
        m.recompute_normals();
        let before = super::super::check(&m);
        assert_eq!(before.shells, 1);
        assert!(before.intersections > 0);
        let out = reconstruct(&m, 0.2).unwrap();
        assert_eq!(out.report.intersections, 0);
        assert!(out.report.printable());
    }

    #[test]
    fn reconstruction_preserves_vertex_colors_and_texture() {
        use crate::mesh::{Part, Texture};
        use std::sync::Arc;
        for textured in [false, true] {
            let mut m = cube(Vec3::ZERO, 2.0);
            let expected = if textured {
                [0, 255, 0, 255]
            } else {
                [200, 60, 40, 255]
            };
            if textured {
                m.uvs = Some(vec![[0.5, 0.5]; m.positions.len()]);
                m.parts = vec![Part {
                    first: 0,
                    count: m.indices.len() as u32,
                    texture: Some(0),
                }];
                m.textures = vec![Arc::new(Texture {
                    width: 1,
                    height: 1,
                    rgba: expected.to_vec(),
                    encoded: None,
                    pbr: None,
                })];
            } else {
                m.colors = Some(vec![expected; m.positions.len()]);
            }
            let out = reconstruct(&m, 0.25).unwrap();
            if textured {
                // La texture reste une texture : mêmes coordonnées, une seule plage qui couvre tout.
                assert!(out.mesh.colors.is_none());
                assert_eq!(out.mesh.textures.len(), 1);
                assert!(out.mesh.uvs.as_ref().unwrap().iter().all(|uv| (uv[0] - 0.5).abs() < 1e-5 && (uv[1] - 0.5).abs() < 1e-5));
                assert_eq!(out.mesh.parts.len(), 1);
                assert_eq!((out.mesh.parts[0].count as usize, out.mesh.parts[0].texture), (out.mesh.indices.len(), Some(0)));
            } else {
                assert!(out.mesh.colors.as_ref().unwrap().iter().all(|&c| c == expected));
            }
        }
    }

    #[test]
    fn a_reconstructed_triangle_never_spans_two_atlas_islands() {
        use crate::mesh::{Part, Texture};
        use std::sync::Arc;
        // Un cube dont chaque face a sa propre bande de l'atlas : u de f/6 à (f+1)/6.
        let mut m = Mesh::default();
        let mut uvs = Vec::new();
        let mut face = 0;
        for axis in 0..3 {
            for sign in [-1.0f32, 1.0] {
                let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
                let first = m.positions.len() as u32;
                for (i, j) in [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)] {
                    let mut p = [0.0f32; 3];
                    p[axis] = sign;
                    p[u] = i * 2.0 - 1.0;
                    p[v] = j * 2.0 - 1.0;
                    m.positions.push(p);
                    uvs.push([(face as f32 + 0.1 + 0.8 * i) / 6.0, 0.1 + 0.8 * j]);
                }
                let quad = if sign > 0.0 { [0, 1, 2, 0, 2, 3] } else { [0, 2, 1, 0, 3, 2] };
                m.indices.extend(quad.map(|k| first + k));
                face += 1;
            }
        }
        m.uvs = Some(uvs);
        m.parts = vec![Part { first: 0, count: m.indices.len() as u32, texture: Some(0) }];
        m.textures = vec![Arc::new(Texture { width: 1, height: 1, rgba: vec![255; 4], encoded: None, pbr: None })];
        m.recompute_normals();
        let out = reconstruct(&m, 0.25).unwrap();
        let uvs = out.mesh.uvs.as_ref().unwrap();
        for t in out.mesh.indices.chunks_exact(3) {
            let u = t.iter().map(|&v| uvs[v as usize][0]);
            let spread = u.clone().fold(f32::MIN, f32::max) - u.fold(f32::MAX, f32::min);
            assert!(spread < 0.05, "triangle étalé sur {spread} de l'atlas");
        }
    }
}
