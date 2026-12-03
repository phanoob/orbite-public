//! Croisements de triangles, avec recherche de voisinage par BVH.
//! Intervalles sur la droite des deux plans (Möller, 1997) et découpage 2D
//! pour les recouvrements coplanaires. Les arêtes et points communs ordinaires
//! ne sont pas des croisements. Les doublons ont leur propre diagnostic.
//! https://web.stanford.edu/class/cs277/resources/papers/Moller1997b.pdf

use super::Analysis;
use crate::bvh::{Bvh, Node};
use crate::diagnostics::{Kind, Markers};
use crate::mesh::{FxHasher, Mesh};
use glam::{DVec2, DVec3, Vec3};
use std::collections::HashMap;
use std::hash::BuildHasherDefault;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

// Borne aussi les cas pathologiques (millions de faces superposées). Un arrêt
// est indiqué explicitement dans le bilan, jamais interprété comme zéro défaut.
// Proportionnelle au modèle : un maillage sain coûte une vingtaine de calculs par face.
const WORK_LIMIT: usize = 50_000_000;
const WORK_PER_FACE: usize = 256;
const MAX_PAIRS: usize = 50_000;
/// Bruit de position toléré, en part de la coordonnée : huit arrondis de flottant 32 bits.
const ROUNDING: f64 = 1.0 / (1u32 << 20) as f64;

fn quick_limit(mesh: &Mesh) -> usize {
    WORK_LIMIT.max(mesh.triangle_count().saturating_mul(WORK_PER_FACE))
}

pub(super) fn scan(
    mesh: &Mesh,
    welded: &[u32],
    tree: &Bvh,
    markers: Option<&mut Markers>,
    pairs: Option<&mut Vec<(usize, usize)>>,
    analysis: Analysis<'_>,
) -> (usize, bool) {
    let limit = match analysis {
        Analysis::Quick | Analysis::QuickWith(_) => quick_limit(mesh),
        Analysis::Complete(_) => usize::MAX,
    };
    match pairs {
        Some(pairs) => {
            let mut record = |a, b, _segment| pairs.push((a, b));
            scan_with_limit(mesh, welded, tree, markers, limit, Some(&mut record), false, analysis)
        }
        None => scan_with_limit(mesh, welded, tree, markers, limit, None, false, analysis),
    }
}

pub(super) struct Pair {
    pub a: usize,
    pub b: usize,
    pub segment: [DVec3; 2],
}

/// Les paires que la découpe locale doit traiter : celles du contrôle, et toutes les faces qui se
/// recouvrent à plat à l'arrondi du fichier près. Entre deux faces posées l'une sur l'autre, c'est
/// cet arrondi qui décide si elles se traversent : le contrôle n'en voit souvent qu'une partie, et
/// une découpe limitée à cette partie laisse le reste du recouvrement en place.
pub(super) fn pairs(
    mesh: &Mesh,
    welded: &[u32],
    tree: &Bvh,
    analysis: Analysis<'_>,
) -> anyhow::Result<Vec<Pair>> {
    let mut pairs = Vec::new();
    let mut record = |a, b, segment| {
        if pairs.len() <= MAX_PAIRS {
            pairs.push(Pair { a, b, segment });
        }
    };
    let limit = match analysis {
        Analysis::Quick | Analysis::QuickWith(_) => quick_limit(mesh),
        Analysis::Complete(_) => usize::MAX,
    };
    let (_, limited) =
        scan_with_limit(mesh, welded, tree, None, limit, Some(&mut record), true, analysis);
    analysis.ensure_active()?;
    anyhow::ensure!(!limited, "Le contrôle des croisements est incomplet");
    anyhow::ensure!(
        pairs.len() <= MAX_PAIRS,
        "Trop de croisements pour une découpe locale"
    );
    Ok(pairs)
}

/// Toutes les paires qui se croisent, sans plafond : la chirurgie les retire par voisinage.
pub(super) fn all_pairs(mesh: &Mesh, welded: &[u32], tree: &Bvh, analysis: Analysis<'_>) -> (Vec<(usize, usize)>, bool) {
    let mut pairs = Vec::new();
    let mut record = |a, b, _segment| pairs.push((a, b));
    let (_, limited) = scan_with_limit(mesh, welded, tree, None, usize::MAX, Some(&mut record), false, analysis);
    (pairs, limited)
}

/// Une face repérée par les positions exactes de ses coins, dans un ordre fixe : retrouvée telle
/// quelle dans un autre maillage, quels que soient ses indices et son sens.
type FaceKey = [[u32; 3]; 3];

fn face_key(mesh: &Mesh, f: usize) -> FaceKey {
    let mut k = [0, 1, 2].map(|c| mesh.positions[mesh.indices[f * 3 + c] as usize].map(f32::to_bits));
    k.sort_unstable();
    k
}

/// Ce que la découpe sait déjà d'un maillage contrôlé : son arbre, et des paires de faces qui
/// contiennent toutes celles qui se croisent. Les maillages qu'elle en tire gardent la plupart des
/// faces exactement : entre deux faces gardées, rien n'a changé, seules les faces nouvelles sont à
/// chercher.
pub(super) struct Known<'a> {
    mesh: &'a Mesh,
    welded: &'a [u32],
    tree: &'a Bvh,
    faces: HashMap<FaceKey, u32, BuildHasherDefault<FxHasher>>,
    candidates: Vec<(u32, u32)>,
}

impl<'a> Known<'a> {
    /// `candidates` doit contenir toutes les paires de `mesh` qui se croisent (davantage ne gêne pas).
    pub(super) fn new(mesh: &'a Mesh, welded: &'a [u32], tree: &'a Bvh, candidates: impl IntoIterator<Item = (usize, usize)>) -> Self {
        let faces = (0..mesh.triangle_count()).map(|f| (face_key(mesh, f), f as u32)).collect();
        let mut candidates: Vec<(u32, u32)> = candidates.into_iter().map(|(a, b)| (a.min(b) as u32, a.max(b) as u32)).collect();
        candidates.sort_unstable();
        candidates.dedup();
        Self { mesh, welded, tree, faces, candidates }
    }

    /// Toutes les paires de `mesh` qui se croisent, comme la recherche complète les trouverait ;
    /// `None` quand ce raccourci ne garantit pas le même résultat : une face d'origine présente
    /// deux fois, ou des coins de faces gardées soudés autrement qu'avant.
    pub(super) fn crossings(&self, mesh: &Mesh, welded: &[u32], analysis: Analysis<'_>) -> Option<Vec<(usize, usize)>> {
        if mesh.indices.is_empty() {
            return None;
        }
        let faces = mesh.triangle_count();
        // Pour chaque face d'origine, la face qui la garde ; les faces nouvelles à part.
        let mut kept = vec![u32::MAX; self.mesh.triangle_count()];
        let mut fresh = Vec::new();
        for f in 0..faces {
            match self.faces.get(&face_key(mesh, f)) {
                Some(&g) if kept[g as usize] == u32::MAX => kept[g as usize] = f as u32,
                Some(_) => return None,
                None => fresh.push(f),
            }
        }
        // Deux faces gardées se croisent comme avant si leurs coins sont soudés entre eux comme
        // avant : la soudure suit la boîte du modèle, qu'un sommet déplacé au bord peut changer.
        let mut to_new = vec![u32::MAX; self.welded.len()];
        let mut to_old = vec![u32::MAX; welded.len()];
        for (g, &f) in kept.iter().enumerate() {
            if f == u32::MAX {
                continue;
            }
            for c in 0..3 {
                let v = mesh.indices[f as usize * 3 + c] as usize;
                let p = mesh.positions[v].map(f32::to_bits);
                let u = (0..3)
                    .map(|d| self.mesh.indices[g * 3 + d] as usize)
                    .find(|&u| self.mesh.positions[u].map(f32::to_bits) == p)?;
                let (a, b) = (self.welded[u], welded[v]);
                if to_new[a as usize] == u32::MAX && to_old[b as usize] == u32::MAX {
                    to_new[a as usize] = b;
                    to_old[b as usize] = a;
                } else if to_new[a as usize] != b || to_old[b as usize] != a {
                    return None;
                }
            }
        }
        let corners = |f: usize| {
            let v = &mesh.indices[f * 3..f * 3 + 3];
            [v[0], v[1], v[2]]
        };
        let points = |f: usize| corners(f).map(|v| Vec3::from(mesh.positions[v as usize]).as_dvec3());
        let crosses = |a: usize, b: usize| {
            let (va, vb) = (corners(a), corners(b));
            let shared = va.iter().filter(|&&v| vb.iter().any(|&u| welded[v as usize] == welded[u as usize])).count();
            shared < 3 && intersection(points(a), points(b), shared).is_some()
        };
        // Entre deux faces gardées : seules les paires connues peuvent se croiser.
        let mut found: Vec<(usize, usize)> = self
            .candidates
            .iter()
            .filter_map(|&(a, b)| {
                let (a, b) = (kept[a as usize], kept[b as usize]);
                (a != u32::MAX && b != u32::MAX && crosses(a as usize, b as usize)).then(|| (a.min(b) as usize, a.max(b) as usize))
            })
            .collect();
        // Une face nouvelle contre les faces gardées (arbre d'origine) et contre les autres nouvelles.
        let sub: Vec<u32> = fresh.iter().flat_map(|&f| corners(f)).collect();
        let after = Bvh::build(&mesh.positions, &sub);
        let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).min(32);
        let chunk = fresh.len().div_ceil(threads).max(1);
        let hits: Vec<(usize, usize)> = std::thread::scope(|scope| {
            let workers: Vec<_> = fresh
                .chunks(chunk)
                .map(|part| {
                    let (after, fresh, crosses, points, kept) = (&after, &fresh, &crosses, &points, &kept);
                    scope.spawn(move || {
                        let mut hits = Vec::new();
                        for (n, &a) in part.iter().enumerate() {
                            if n & 1023 == 0 && analysis.cancelled() {
                                break;
                            }
                            let p = points(a);
                            let lo = p[0].min(p[1]).min(p[2]).as_vec3();
                            let hi = p[0].max(p[1]).max(p[2]).as_vec3();
                            each_overlap(self.tree, lo, hi, |g| {
                                let b = kept[g];
                                if b != u32::MAX && crosses(a, b as usize) {
                                    hits.push((a.min(b as usize), a.max(b as usize)));
                                }
                            });
                            each_overlap(after, lo, hi, |k| {
                                let b = fresh[k];
                                if b > a && crosses(a, b) {
                                    hits.push((a, b));
                                }
                            });
                        }
                        hits
                    })
                })
                .collect();
            workers.into_iter().flat_map(|w| w.join().unwrap_or_default()).collect()
        });
        if analysis.cancelled() {
            return None;
        }
        found.extend(hits);
        found.sort_unstable();
        found.dedup();
        Some(found)
    }
}

/// Les croisements d'un maillage dont seules les faces `moved` ont bougé : les paires qui touchent
/// une face déplacée, rien d'autre. `before` est l'arbre de l'état d'avant le déplacement, où les
/// faces immobiles ont encore leur boîte ; les faces déplacées ont le leur, bâti ici. Entre deux
/// faces immobiles, rien n'a changé : si l'état d'avant était sans croisement, ce sont tous ceux du
/// maillage, trouvés sans parcourir le reste du modèle.
pub(super) fn crossings_of_moved(mesh: &Mesh, welded: &[u32], before: &Bvh, moved: &[bool], analysis: Analysis<'_>) -> Vec<(usize, usize)> {
    let faces: Vec<usize> = (0..moved.len()).filter(|&f| moved[f]).collect();
    if faces.is_empty() {
        return Vec::new();
    }
    let sub: Vec<u32> = faces.iter().flat_map(|&f| mesh.indices[f * 3..f * 3 + 3].iter().copied()).collect();
    let after = Bvh::build(&mesh.positions, &sub);
    let corners = |f: usize| {
        let v = &mesh.indices[f * 3..f * 3 + 3];
        [v[0], v[1], v[2]]
    };
    let points = |f: usize| corners(f).map(|v| Vec3::from(mesh.positions[v as usize]).as_dvec3());
    let crosses = |a: usize, b: usize| {
        let (va, vb) = (corners(a), corners(b));
        let shared = va.iter().filter(|&&v| vb.iter().any(|&u| welded[v as usize] == welded[u as usize])).count();
        shared < 3 && intersection(points(a), points(b), shared).is_some()
    };
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).min(32);
    let chunk = faces.len().div_ceil(threads).max(1);
    let mut found: Vec<(usize, usize)> = std::thread::scope(|scope| {
        let workers: Vec<_> = faces
            .chunks(chunk)
            .map(|part| {
                let (after, faces, crosses, points) = (&after, &faces, &crosses, &points);
                scope.spawn(move || {
                    let mut hits = Vec::new();
                    for (n, &a) in part.iter().enumerate() {
                        if n & 1023 == 0 && analysis.cancelled() {
                            break;
                        }
                        let p = points(a);
                        let lo = p[0].min(p[1]).min(p[2]).as_vec3();
                        let hi = p[0].max(p[1]).max(p[2]).as_vec3();
                        // Contre les faces immobiles, dans l'arbre d'avant.
                        each_overlap(before, lo, hi, |b| {
                            if !moved[b] && crosses(a, b) {
                                hits.push((a.min(b), a.max(b)));
                            }
                        });
                        // Contre les autres faces déplacées, chaque paire une fois.
                        each_overlap(after, lo, hi, |k| {
                            let b = faces[k];
                            if b > a && crosses(a, b) {
                                hits.push((a, b));
                            }
                        });
                    }
                    hits
                })
            })
            .collect();
        workers.into_iter().flat_map(|w| w.join().unwrap_or_default()).collect()
    });
    found.sort_unstable();
    found.dedup();
    found
}

/// Les faces de `tree` dont la boîte touche celle de `lo` à `hi`.
pub(super) fn each_overlap(tree: &Bvh, lo: Vec3, hi: Vec3, mut visit: impl FnMut(usize)) {
    if tree.nodes.is_empty() {
        return;
    }
    let mut stack = vec![0usize];
    while let Some(n) = stack.pop() {
        let node = &tree.nodes[n];
        if (0..3).any(|k| node.min[k] > hi[k] || lo[k] > node.max[k]) {
            continue;
        }
        if node.count > 0 {
            for i in node.left_first..node.left_first + node.count {
                visit(tree.tris[i as usize] as usize);
            }
        } else {
            let l = node.left_first as usize;
            stack.extend([l, l + 1]);
        }
    }
}

fn overlaps(a: &Node, b: &Node, margin: f32) -> bool {
    (0..3).all(|k| a.min[k] <= b.max[k] + margin && b.min[k] <= a.max[k] + margin)
}

fn scan_with_limit(
    mesh: &Mesh,
    welded: &[u32],
    tree: &Bvh,
    mut markers: Option<&mut Markers>,
    limit: usize,
    mut record: Option<&mut dyn FnMut(usize, usize, [DVec3; 2])>,
    flat: bool,
    analysis: Analysis<'_>,
) -> (usize, bool) {
    analysis.begin_search();
    if analysis.cancelled() {
        return (0, true);
    }
    if mesh.indices.is_empty() {
        return (0, false);
    }
    let keep = markers.is_some() || record.is_some();
    // Deux faces à plat l'une sur l'autre peuvent être séparées de l'arrondi du fichier.
    let reach = mesh.positions.iter().flatten().fold(0.0f32, |m, c| m.max(c.abs()));
    let scan = Scan {
        margin: if flat { reach * ROUNDING as f32 } else { 0.0 },
        flat,
        mesh,
        welded,
        tree,
        limit,
        keep,
        work: AtomicUsize::new(0),
        count: AtomicUsize::new(0),
        stop: AtomicBool::new(false),
        analysis,
    };
    // Le contrôle est relancé après chaque étape, il doit utiliser tous les cœurs. Le haut de
    // l'arbre est déplié d'abord, jusqu'à quelques milliers de paires de nœuds indépendantes ;
    // chaque fil prend ensuite la suivante, sans verrou ni attente. Les paires de faces testées
    // sont les mêmes quel que soit le partage.
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).min(32);
    let mut hits = Vec::new();
    let mut tasks = vec![(0usize, 0usize)];
    let mut done = 0;
    while !tasks.is_empty() && tasks.len() < threads * 256 {
        let mut next = Vec::with_capacity(tasks.len() * 3);
        for (a, b) in tasks {
            done += scan.step(a, b, &mut next, &mut hits);
        }
        tasks = next;
    }
    scan.flush(done);
    let taken = AtomicUsize::new(0);
    hits.extend(std::thread::scope(|scope| {
        let workers: Vec<_> = (0..threads).map(|_| scope.spawn(|| scan.run(&tasks, &taken))).collect();
        workers.into_iter().flat_map(|w| w.join().unwrap_or_default()).collect::<Vec<_>>()
    }));
    let count = scan.count.load(Ordering::Relaxed);
    analysis.update(scan.work.load(Ordering::Relaxed), count);
    // Même bilan et mêmes repères quel que soit l'ordre des fils.
    hits.sort_unstable_by_key(|h: &Hit| (h.0, h.1));
    for (a, b, segment) in hits {
        if let Some(record) = record.as_deref_mut() {
            record(a, b, segment);
        }
        if let Some(m) = markers.as_deref_mut() {
            m.add(Kind::Intersection, &segment.map(|p| p.as_vec3()));
        }
    }
    (count, scan.stop.load(Ordering::Relaxed) || analysis.cancelled())
}

type Hit = (usize, usize, [DVec3; 2]);

struct Scan<'a> {
    mesh: &'a Mesh,
    welded: &'a [u32],
    tree: &'a Bvh,
    limit: usize,
    keep: bool,
    /// Compter aussi les faces qui se recouvrent à plat sans se traverser, et de combien élargir
    /// les boîtes pour les trouver.
    flat: bool,
    margin: f32,
    work: AtomicUsize,
    count: AtomicUsize,
    stop: AtomicBool,
    analysis: Analysis<'a>,
}

impl Scan<'_> {
    /// Prend les tâches l'une après l'autre jusqu'à la fin, ou jusqu'à l'arrêt.
    fn run(&self, tasks: &[(usize, usize)], taken: &AtomicUsize) -> Vec<Hit> {
        let mut hits = Vec::new();
        let mut stack = Vec::new();
        let mut done = 0usize;
        'tasks: while !self.stop.load(Ordering::Relaxed) {
            let Some(&task) = tasks.get(taken.fetch_add(1, Ordering::Relaxed)) else { break };
            stack.push(task);
            while let Some((a, b)) = stack.pop() {
                done += self.step(a, b, &mut stack, &mut hits);
                if done >= 4096 {
                    if !self.flush(done) {
                        break 'tasks;
                    }
                    done = 0;
                }
            }
        }
        self.flush(done);
        hits
    }

    /// Compte le travail fait ; faux quand la recherche doit s'arrêter.
    fn flush(&self, done: usize) -> bool {
        let total = self.work.fetch_add(done, Ordering::Relaxed) + done;
        self.analysis.update(total, self.count.load(Ordering::Relaxed));
        if total > self.limit || self.analysis.cancelled() {
            self.stop.store(true, Ordering::Relaxed);
        }
        !self.stop.load(Ordering::Relaxed)
    }

    /// Une paire de nœuds : ses faces testées si ce sont deux feuilles, sinon ses paires filles
    /// empilées. Rend le travail fait.
    fn step(&self, a: usize, b: usize, stack: &mut Vec<(usize, usize)>, hits: &mut Vec<Hit>) -> usize {
        let (na, nb) = (&self.tree.nodes[a], &self.tree.nodes[b]);
        if !overlaps(na, nb, self.margin) {
            return 1;
        }
        if na.count > 0 && nb.count > 0 {
            return 1 + self.leaves(a, b, hits);
        }
        if a == b {
            let l = na.left_first as usize;
            stack.extend([(l, l), (l, l + 1), (l + 1, l + 1)]);
        } else if na.count == 0
            && (nb.count > 0
                || (Vec3::from(na.max) - Vec3::from(na.min)).length_squared()
                    >= (Vec3::from(nb.max) - Vec3::from(nb.min)).length_squared())
        {
            let l = na.left_first as usize;
            stack.extend([(l, b), (l + 1, b)]);
        } else {
            let l = nb.left_first as usize;
            stack.extend([(a, l), (a, l + 1)]);
        }
        1
    }

    fn leaves(&self, a: usize, b: usize, hits: &mut Vec<Hit>) -> usize {
        let (na, nb) = (&self.tree.nodes[a], &self.tree.nodes[b]);
        let mesh = self.mesh;
        let mut done = 0;
        for ia in na.left_first..na.left_first + na.count {
            for ib in nb.left_first..nb.left_first + nb.count {
                if a == b && ia >= ib {
                    continue;
                }
                done += 1;
                let ta = self.tree.tris[ia as usize] as usize * 3;
                let tb = self.tree.tris[ib as usize] as usize * 3;
                let va = &mesh.indices[ta..ta + 3];
                let vb = &mesh.indices[tb..tb + 3];
                let shared = va
                    .iter()
                    .filter(|&&v| vb.iter().any(|&u| self.welded[v as usize] == self.welded[u as usize]))
                    .count();
                if shared == 3 {
                    continue;
                }
                let p = |v: u32| Vec3::from(mesh.positions[v as usize]).as_dvec3();
                let pa = [p(va[0]), p(va[1]), p(va[2])];
                let pb = [p(vb[0]), p(vb[1]), p(vb[2])];
                if let Some(hit) = intersection(pa, pb, shared).or_else(|| self.flat.then(|| flat_overlap(pa, pb)).flatten()) {
                    self.count.fetch_add(1, Ordering::Relaxed);
                    if self.keep {
                        hits.push((ta / 3, tb / 3, hit));
                    }
                }
            }
        }
        done
    }
}

/// Un croisement du test exact, sauf s'il n'existe que par le bruit d'arrondi : la tolérance peut
/// écarter un faux croisement, jamais en inventer un.
///
/// Le verdict ne dépend pas de l'ordre des deux faces : il est rendu dans un ordre fixé par leurs
/// coordonnées. Sans cela, l'arrondi pouvait trancher autrement selon la face nommée en premier, et
/// une recherche limitée aux faces qui ont changé ne retrouvait pas exactement le contrôle complet,
/// qui les prend dans l'ordre de son arbre. Le segment rendu reste celui de l'ordre demandé quand
/// les deux ordres voient le croisement.
pub(super) fn intersection(a: [DVec3; 3], b: [DVec3; 3], shared: usize) -> Option<[DVec3; 2]> {
    if !comes_first(b, a) {
        return ordered_intersection(a, b, shared);
    }
    let canonical = ordered_intersection(b, a, shared)?;
    Some(ordered_intersection(a, b, shared).unwrap_or(canonical))
}

/// Ordre fixe entre deux faces : leurs coordonnées comparées une à une.
fn comes_first(a: [DVec3; 3], b: [DVec3; 3]) -> bool {
    let (a, b) = (a.map(|p| p.to_array()), b.map(|p| p.to_array()));
    a.as_flattened().iter().zip(b.as_flattened()).map(|(x, y)| x.total_cmp(y)).find(|o| o.is_ne()) == Some(std::cmp::Ordering::Less)
}

fn ordered_intersection(a: [DVec3; 3], b: [DVec3; 3], shared: usize) -> Option<[DVec3; 2]> {
    let part = exact_crossing(a, b, shared)?;
    (!rounding_noise(a, b, part)).then_some(part)
}

/// Les fichiers stockent des flottants 32 bits, et les exports de CAO cumulent quelques arrondis :
/// un écart de cet ordre n'existe pas dans le modèle, et une face plate découpée en fines lanières
/// en est pleine. À 100 mm de l'origine, cela fait 0,0001 mm.
fn rounding_noise(a: [DVec3; 3], b: [DVec3; 3], part: [DVec3; 2]) -> bool {
    let eps = rounding(a, b);
    if let Some(normal) = common_plane(a, b, eps) {
        let scale = [a[1] - a[0], a[2] - a[0], b[1] - b[0], b[2] - b[0]].iter().fold(0.0f64, |m, e| m.max(e.length()));
        return coplanar(a, b, normal, eps, scale).is_none();
    }
    let side = |t: [DVec3; 3], o: [DVec3; 3]| {
        let Some(n) = (o[1] - o[0]).cross(o[2] - o[0]).try_normalize() else { return false };
        let d = t.map(|p| n.dot(p - o[0]));
        d.iter().all(|&d| d >= -eps) || d.iter().all(|&d| d <= eps)
    };
    if side(a, b) && side(b, a) {
        return true;
    }
    // Le long du bord des deux faces, elles se touchent sans se traverser (jonction en T sur une arête
    // vive). Un maillon assez court pour se confondre avec un coin reste, lui, un vrai croisement.
    part[0].distance(part[1]) > 8.0 * eps && along_an_edge(a, part, eps) && along_an_edge(b, part, eps)
}

/// L'arrondi que le fichier a pu mettre dans les coordonnées d'une face.
pub(super) fn rounding_of(t: [DVec3; 3]) -> f64 {
    rounding(t, t)
}

/// L'arrondi que le fichier a pu mettre dans les coordonnées de ces deux faces.
fn rounding(a: [DVec3; 3], b: [DVec3; 3]) -> f64 {
    a.iter().chain(&b).fold(0.0f64, |m, p| m.max(p.abs().max_element())) * ROUNDING
}

/// La plus grande diagonale de ce que deux faces ont en commun quand elles sont dans le même plan à
/// l'arrondi du fichier près, qu'elles se traversent ou non. Le recouvrement doit être plus large
/// que cet arrondi : deux voisines d'une même surface plane débordent l'une sur l'autre d'un
/// liseré de bruit, qui n'est pas une face doublée.
fn flat_overlap(a: [DVec3; 3], b: [DVec3; 3]) -> Option<[DVec3; 2]> {
    const WIDTH: f64 = 4.0;
    let eps = rounding(a, b);
    let normal = common_plane(a, b, eps)?;
    let (longest, doubled_area) = overlap(a, b, normal)?;
    (doubled_area / 2.0 > WIDTH * eps * longest[0].distance(longest[1])).then_some(longest)
}

/// Le plan que le contrôle attribue à deux faces qui se recouvrent à plat, s'il existe : la découpe
/// doit les voir du même œil, sinon elle coupe le long d'une ligne que seul l'arrondi dessine et le
/// recouvrement reste.
pub(super) fn shared_plane(a: [DVec3; 3], b: [DVec3; 3]) -> Option<DVec3> {
    common_plane(a, b, rounding(a, b))
}

/// Normale du plan qui porte les deux faces, à l'arrondi près. Le plan d'une lanière est imprécis :
/// il se calcule sur les trois points les plus écartés des deux faces réunies.
fn common_plane(a: [DVec3; 3], b: [DVec3; 3], eps: f64) -> Option<DVec3> {
    let points = [a[0], a[1], a[2], b[0], b[1], b[2]];
    let mut best = DVec3::ZERO;
    for i in 0..6 {
        for j in i + 1..6 {
            for k in j + 1..6 {
                let n = (points[j] - points[i]).cross(points[k] - points[i]);
                if n.length_squared() > best.length_squared() {
                    best = n;
                }
            }
        }
    }
    let normal = best.try_normalize()?;
    points.iter().all(|p| normal.dot(*p - points[0]).abs() <= eps).then_some(normal)
}

fn along_an_edge(t: [DVec3; 3], part: [DVec3; 2], tolerance: f64) -> bool {
    let near = |p: DVec3, u: DVec3, v: DVec3| {
        let edge = v - u;
        let along = ((p - u).dot(edge) / edge.length_squared().max(f64::MIN_POSITIVE)).clamp(0.0, 1.0);
        p.distance(u + edge * along) <= tolerance
    };
    (0..3).any(|i| part.iter().all(|&p| near(p, t[i], t[(i + 1) % 3])))
}

fn exact_crossing(a: [DVec3; 3], b: [DVec3; 3], shared: usize) -> Option<[DVec3; 2]> {
    for k in 0..3 {
        let (amin, amax) = a
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
                (lo.min(p[k]), hi.max(p[k]))
            });
        let (bmin, bmax) = b
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
                (lo.min(p[k]), hi.max(p[k]))
            });
        if amin > bmax || bmin > amax {
            return None;
        }
    }
    let scale = (a[1] - a[0])
        .length()
        .max((a[2] - a[0]).length())
        .max((b[1] - b[0]).length())
        .max((b[2] - b[0]).length());
    if scale == 0.0 || !scale.is_finite() {
        return None;
    }
    let eps = scale * 1e-10;
    let na = (a[1] - a[0]).cross(a[2] - a[0]).try_normalize()?;
    let nb = (b[1] - b[0]).cross(b[2] - b[0]).try_normalize()?;
    let da = a.map(|p| nb.dot(p - b[0]));
    let db = b.map(|p| na.dot(p - a[0]));
    let outside = |d: [f64; 3]| d.iter().all(|&d| d > eps) || d.iter().all(|&d| d < -eps);
    if outside(da) || outside(db) {
        return None;
    }
    if da.iter().chain(&db).all(|d| d.abs() <= eps) {
        return coplanar(a, b, na, eps, scale);
    }
    // Deux triangles non coplanaires partageant une arête ne peuvent se couper
    // ailleurs que sur cette arête. Un seul sommet commun n'autorise pas ce rejet.
    if shared >= 2 {
        return None;
    }
    let direction = na.cross(nb);
    let axis = direction.abs().max_position();
    if direction[axis].abs() <= 1e-12 {
        return None;
    }
    let sa = plane_slice(a, da, eps)?;
    let sb = plane_slice(b, db, eps)?;
    let ordered = |s: [DVec3; 2]| {
        if s[0][axis] <= s[1][axis] {
            s
        } else {
            [s[1], s[0]]
        }
    };
    let (sa, sb) = (ordered(sa), ordered(sb));
    let lo = sa[0][axis].max(sb[0][axis]);
    let hi = sa[1][axis].min(sb[1][axis]);
    if hi - lo <= eps {
        return None;
    }
    let at = |x| sa[0].lerp(sa[1], (x - sa[0][axis]) / (sa[1][axis] - sa[0][axis]));
    Some([at(lo), at(hi)])
}

fn plane_slice(p: [DVec3; 3], distances: [f64; 3], eps: f64) -> Option<[DVec3; 2]> {
    let mut out = Vec::with_capacity(3);
    for i in 0..3 {
        let j = (i + 1) % 3;
        if distances[i].abs() <= eps {
            out.push(p[i]);
        }
        if (distances[i] < -eps && distances[j] > eps)
            || (distances[i] > eps && distances[j] < -eps)
        {
            out.push(p[i].lerp(p[j], distances[i] / (distances[i] - distances[j])));
        }
    }
    if out.len() < 2 {
        return None;
    }
    let mut best = [out[0], out[1]];
    for &p in &out {
        for &q in &out {
            if p.distance_squared(q) > best[0].distance_squared(best[1]) {
                best = [p, q];
            }
        }
    }
    Some(best)
}

fn coplanar(
    a: [DVec3; 3],
    b: [DVec3; 3],
    normal: DVec3,
    eps: f64,
    scale: f64,
) -> Option<[DVec3; 2]> {
    let (longest, doubled_area) = overlap(a, b, normal)?;
    (doubled_area > eps * scale).then_some(longest)
}

/// Ce que deux faces d'un même plan ont en commun : sa plus grande diagonale et le double de son aire.
fn overlap(a: [DVec3; 3], b: [DVec3; 3], normal: DVec3) -> Option<([DVec3; 2], f64)> {
    let axis = normal.abs().max_position();
    let project = |p: DVec3| DVec2::new(p[(axis + 1) % 3], p[(axis + 2) % 3]);
    let cross = |a: DVec2, b: DVec2| a.x * b.y - a.y * b.x;
    let sign = cross(project(b[1] - b[0]), project(b[2] - b[0])).signum();
    let mut polygon = a.to_vec();
    for i in 0..3 {
        let (p, q) = (project(b[i]), project(b[(i + 1) % 3]));
        let distance = |v: DVec3| cross(q - p, project(v) - p) * sign;
        let old = std::mem::take(&mut polygon);
        if old.is_empty() {
            return None;
        }
        let mut prev = *old.last()?;
        let mut dp = distance(prev);
        for cur in old {
            let dc = distance(cur);
            if (dc >= 0.0) != (dp >= 0.0) {
                polygon.push(prev.lerp(cur, dp / (dp - dc)));
            }
            if dc >= 0.0 {
                polygon.push(cur);
            }
            prev = cur;
            dp = dc;
        }
    }
    if polygon.len() < 3 {
        return None;
    }
    let origin = project(polygon[0]);
    let area: f64 = (1..polygon.len() - 1)
        .map(|i| {
            cross(
                project(polygon[i]) - origin,
                project(polygon[i + 1]) - origin,
            )
        })
        .sum();
    let mut best = [polygon[0], polygon[1]];
    for &p in &polygon {
        for &q in &polygon {
            if p.distance_squared(q) > best[0].distance_squared(best[1]) {
                best = [p, q];
            }
        }
    }
    Some((best, area.abs()))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tri(p: [[f64; 3]; 3]) -> [DVec3; 3] {
        p.map(DVec3::from)
    }

    #[test]
    fn the_verdict_does_not_depend_on_which_face_comes_first() {
        // Des faces presque dans le même plan et des faces voisines, à l'arrondi du flottant 32 bits
        // près : là où l'arrondi peut trancher autrement selon la face nommée en premier.
        let mut seed = 7u32;
        let mut next = move || {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            (seed >> 8) as f64 / (1u32 << 24) as f64
        };
        let snap = |p: DVec3| p.as_vec3().as_dvec3();
        let mut crossing = 0;
        for i in 0..100_000 {
            let base = DVec3::new(100.0, 50.0, 20.0);
            let mut point = |flat: f64| snap(base + DVec3::new(next(), next(), (next() - 0.5) * flat));
            let flat = [1.0, 1e-6, 0.0][i % 3];
            let a = [point(flat), point(flat), point(flat)];
            let mut b = [point(flat), point(flat), point(flat)];
            // Un ou deux coins en commun pour une partie des paires.
            for k in 0..i % 3 {
                b[k] = a[(k + 1) % 3];
            }
            let shared = i % 3;
            let (one, other) = (intersection(a, b, shared), intersection(b, a, shared));
            crossing += usize::from(one.is_some());
            assert_eq!(one.is_some(), other.is_some(), "{a:?} {b:?}");
        }
        assert!(crossing > 1000, "{crossing}");
    }

    #[test]
    fn two_faces_lying_flat_on_each_other_are_one_overlap_whether_rounding_makes_them_cross_or_not() {
        // À dix mètres de l'origine, deux faces posées l'une sur l'autre : la seconde est d'un
        // côté de la première, à un arrondi du fichier. Elles ne se traversent pas, le contrôle
        // ne compte rien ; la découpe doit pourtant les voir, comme leurs voisines qui se croisent.
        let a = tri([[9489.216, 0., 0.], [9489.216, 800., 0.], [9489.216, 0., 600.]]);
        let b = tri([[9489.217, 100., 100.], [9489.217, 500., 100.], [9489.217, 100., 400.]]);
        assert!(intersection(a, b, 0).is_none());
        let overlap = flat_overlap(a, b).expect("recouvrement à plat");
        assert!(overlap[0].distance(overlap[1]) > 400.0);
        // Deux voisines dans le même plan ne se recouvrent pas, et un vrai écart reste un écart.
        let beside = tri([[9489.216, 800., 0.], [9489.216, 800., 600.], [9489.216, 0., 600.]]);
        assert!(flat_overlap(a, beside).is_none());
        let apart = tri([[9489.3, 100., 100.], [9489.3, 500., 100.], [9489.3, 100., 400.]]);
        assert!(flat_overlap(a, apart).is_none());
    }

    #[test]
    fn crossings_are_localized_but_adjacent_edges_and_point_touches_are_not() {
        let a = tri([[0., 0., 0.], [4., 0., 0.], [0., 4., 0.]]);
        let b = tri([[1., 1., -1.], [1., 1., 1.], [3., 1., 0.]]);
        let hit = intersection(a, b, 0).unwrap();
        assert!(
            hit.iter()
                .all(|p| p.z.abs() < 1e-12 && (p.y - 1.).abs() < 1e-12)
        );
        assert!((hit[0].distance(hit[1]) - 2.).abs() < 1e-12);
        let edge = tri([[0., 0., 0.], [4., 0., 0.], [0., 0., 4.]]);
        assert!(intersection(a, edge, 2).is_none());
        let point = tri([[0., 0., 0.], [-1., 0., 1.], [0., -1., 1.]]);
        assert!(intersection(a, point, 1).is_none());
        let shared_but_crossing = tri([[0., 0., 0.], [2., 1., -1.], [2., 1., 1.]]);
        assert!(intersection(a, shared_but_crossing, 1).is_some());
    }

    #[test]
    fn coplanar_overlaps_are_found_even_with_a_shared_edge() {
        let a = tri([[0., 0., 0.], [4., 0., 0.], [0., 4., 0.]]);
        let overlap = tri([[0., 0., 0.], [4., 0., 0.], [1., 1., 0.]]);
        let adjacent = tri([[0., 0., 0.], [4., 0., 0.], [1., -1., 0.]]);
        assert!(intersection(a, overlap, 2).is_some());
        assert!(intersection(a, adjacent, 2).is_none());
        let apart = tri([[4., 4., 0.], [5., 4., 0.], [4., 5., 0.]]);
        assert!(intersection(a, apart, 0).is_none());
        for factor in [1e-12, 1.0, 1e12] {
            let transform = |p: DVec3| (p + DVec3::splat(20.0)) * factor;
            assert!(intersection(a.map(transform), overlap.map(transform), 2).is_some());
            assert!(intersection(a.map(transform), adjacent.map(transform), 2).is_none());
        }
    }

    #[test]
    fn rounding_noise_of_cad_exports_is_not_a_crossing() {
        // Lanières d'une même paroi, à 0,00008 mm l'une de l'autre (relevées sur un vrai export).
        let wall = tri([[-92., -53., 0.], [-32.80245, -53.000034, 4.2384186], [-27.927277, -53., 4.5633616]]);
        let strip = tri([[-31.773006, -53.00004, 4.334216], [-31.634138, -53.00004, 4.35732], [-27.86969, -52.99996, 4.8695183]]);
        assert!(intersection(wall, strip, 0).is_none());
        // Rainure posée en T sur une arête vive de la paroi.
        let side = tri([[-92., -70.05625, 9.464136], [-92., -69.263954, 11.867549], [-92., -68.490814, 7.4708266]]);
        let groove = tri([[-92., -70.04265, 9.505625], [-90.71127, -69.99837, 9.639768], [-92., -69.99837, 9.639768]]);
        assert!(intersection(side, groove, 0).is_none());
        // Sommet commun, et le plan de l'autre face frôlé juste à côté.
        let first = tri([[-34.12129, -54.03413, 13.684701], [-34.12129, -54.03413, 13.9262085], [-33.642075, -53.79262, 13.9262085]]);
        let second = tri([[-34.12129, -54.033154, 13.439329], [-33.642075, -53.79262, 13.9262085], [-33.642136, -53.79262, 13.91848]]);
        assert!(intersection(first, second, 1).is_none());
    }

    #[test]
    fn the_tolerance_never_invents_a_crossing() {
        let a = tri([[100., 100., 100.], [110., 100., 100.], [100., 110., 100.]]);
        // Une arête qui frôle la face sans la traverser, à une distance de l'ordre du bruit.
        let hover = tri([[102., 102., 100.00005], [104., 102., 100.00005], [103., 103., 101.]]);
        assert!(intersection(a, hover, 0).is_none());
    }

    #[test]
    fn real_crossings_stay_visible_beyond_the_noise() {
        let a = tri([[100., 100., 100.], [110., 100., 100.], [100., 110., 100.]]);
        // Une pointe qui ne dépasse que d'un centième de millimètre, loin de l'origine.
        let shallow = tri([[102., 102., 100.01], [104., 102., 100.01], [103., 103., 99.99]]);
        assert!(intersection(a, shallow, 0).is_some());
        // Deux faces plates qui se recouvrent, malgré le bruit d'arrondi.
        let overlap = tri([[101., 101., 100.00005], [105., 101., 99.99995], [101., 105., 100.]]);
        assert!(intersection(a, overlap, 0).is_some());
        // Un maillon minuscule de la ligne de croisement, dont la découpe a besoin pour la fermer.
        let tip = 100.0 + 2e-5;
        let link = tri([[99., 99., 99.], [99., 99., 101.], [tip, tip, 100.]]);
        assert!(intersection(a, link, 0).is_some());
    }

    #[test]
    fn moving_a_few_faces_finds_the_same_crossings_as_a_full_search() {
        // Une soupe de faces qui se croisent déjà, dont une sur sept est ensuite déplacée.
        let mut mesh = Mesh::default();
        let mut seed = 77u32;
        let mut next = || {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            (seed >> 8) as f32 / (1u32 << 24) as f32 * 10.0
        };
        for _ in 0..150 {
            for _ in 0..3 {
                mesh.positions.push([next(), next(), next()]);
                mesh.indices.push(mesh.indices.len() as u32);
            }
        }
        let before = Bvh::build(&mesh.positions, &mesh.indices);
        let moved: Vec<bool> = (0..150).map(|f| f % 7 == 0).collect();
        for (f, &m) in moved.iter().enumerate() {
            if m {
                for v in f * 3..f * 3 + 3 {
                    mesh.positions[v][0] += 1.5;
                    mesh.positions[v][2] -= 0.7;
                }
            }
        }
        let welded: Vec<u32> = (0..mesh.positions.len() as u32).collect();
        let tree = Bvh::build(&mesh.positions, &mesh.indices);
        let (all, limited) = all_pairs(&mesh, &welded, &tree, Analysis::Quick);
        assert!(!limited);
        let mut expected: Vec<_> = all.into_iter().map(|(a, b)| (a.min(b), a.max(b))).filter(|&(a, b)| moved[a] || moved[b]).collect();
        expected.sort_unstable();
        assert!(expected.len() > 5, "{}", expected.len());
        assert_eq!(crossings_of_moved(&mesh, &welded, &before, &moved, Analysis::Quick), expected);
    }

    #[test]
    fn known_crossings_match_a_full_search() {
        // Une soupe de faces qui se croisent ; le maillage tiré d'elle en perd, en déplace, en
        // ajoute, en retourne et les range autrement.
        let mut source = Mesh::default();
        let mut seed = 91u32;
        let mut next = || {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            (seed >> 8) as f32 / (1u32 << 24) as f32 * 10.0
        };
        for _ in 0..150 {
            for _ in 0..3 {
                source.positions.push([next(), next(), next()]);
                source.indices.push(source.indices.len() as u32);
            }
        }
        let identity = |mesh: &Mesh| (0..mesh.positions.len() as u32).collect::<Vec<u32>>();
        let welded = identity(&source);
        let tree = Bvh::build(&source.positions, &source.indices);
        let (all, limited) = all_pairs(&source, &welded, &tree, Analysis::Quick);
        assert!(!limited && all.len() > 20, "{}", all.len());
        let known = Known::new(&source, &welded, &tree, all.iter().copied());
        let mut derived = Mesh::default();
        let mut add = |mut corners: [[f32; 3]; 3], flip: bool| {
            if flip {
                corners.swap(1, 2);
            }
            for p in corners {
                derived.indices.push(derived.positions.len() as u32);
                derived.positions.push(p);
            }
        };
        for f in (0..150).rev().filter(|f| f % 11 != 5) {
            let mut corners = [0, 1, 2].map(|c| source.positions[f * 3 + c]);
            if f % 7 == 3 {
                for p in &mut corners {
                    p[0] += 1.5;
                    p[2] -= 0.7;
                }
            }
            add(corners, f % 5 == 0);
        }
        for _ in 0..20 {
            add([[next(), next(), next()], [next(), next(), next()], [next(), next(), next()]], false);
        }
        let welded = identity(&derived);
        let tree = Bvh::build(&derived.positions, &derived.indices);
        let (all, limited) = all_pairs(&derived, &welded, &tree, Analysis::Quick);
        assert!(!limited);
        let mut expected: Vec<_> = all.into_iter().map(|(a, b)| (a.min(b), a.max(b))).collect();
        expected.sort_unstable();
        expected.dedup();
        assert_eq!(known.crossings(&derived, &welded, Analysis::Quick), Some(expected));
        // Deux coins gardés soudés alors qu'ils ne l'étaient pas : le raccourci se retire.
        let at = |p: [f32; 3]| derived.positions.iter().position(|&q| q == p).unwrap() as u32;
        let mut merged = welded.clone();
        merged[at(source.positions[3]) as usize] = at(source.positions[0]);
        assert_eq!(known.crossings(&derived, &merged, Analysis::Quick), None);
    }

    #[test]
    fn bvh_matches_all_pairs_and_budget_exhaustion_is_explicit() {
        let mut mesh = Mesh::default();
        let mut seed = 123u32;
        for _ in 0..120 {
            for _ in 0..3 {
                let mut next = || {
                    seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
                    (seed >> 8) as f32 / (1u32 << 24) as f32 * 10.0
                };
                mesh.positions.push([next(), next(), next()]);
                mesh.indices.push(mesh.indices.len() as u32);
            }
        }
        let welded: Vec<u32> = (0..mesh.positions.len() as u32).collect();
        let tree = Bvh::build(&mesh.positions, &mesh.indices);
        let tris: Vec<_> = mesh
            .indices
            .chunks_exact(3)
            .map(|t| [t[0], t[1], t[2]].map(|i| Vec3::from(mesh.positions[i as usize]).as_dvec3()))
            .collect();
        let mut expected = 0;
        for i in 0..tris.len() {
            for j in i + 1..tris.len() {
                expected += usize::from(intersection(tris[i], tris[j], 0).is_some());
            }
        }
        let mut markers = Markers::default();
        assert_eq!(
            scan(&mesh, &welded, &tree, Some(&mut markers), None, Analysis::Quick),
            (expected, false)
        );
        assert_eq!(markers.total(Kind::Intersection), expected);
        assert!(expected > 0);
        assert!(scan_with_limit(&mesh, &welded, &tree, None, 1, None, false, Analysis::Quick).1);
        let progress = super::super::Progress::default();
        assert_eq!(
            scan(&mesh, &welded, &tree, None, None, Analysis::Complete(&progress)),
            (expected, false)
        );
        let full_work = progress.counts().0;
        assert!(full_work > 1);
        let first = progress.snapshot();
        assert_eq!(
            scan(&mesh, &welded, &tree, None, None, Analysis::Complete(&progress)),
            (expected, false)
        );
        let second = progress.snapshot();
        assert_eq!(second.searches, first.searches + 1);
        assert!(second.total_work > first.total_work && second.work == full_work);
        progress.cancel();
        assert_eq!(
            scan(&mesh, &welded, &tree, None, None, Analysis::Complete(&progress)),
            (0, true)
        );
    }
}
