//! Reconstruction par l'extérieur, pour les surfaces trop abîmées pour dire où est la matière :
//! coques à double paroi, faces retournées par plaques, milliers de trous. Une boule qui arrive du
//! dehors ne dépend d'aucune orientation : ce qu'elle n'atteint pas est plein. Son rayon bouche les
//! trous plus étroits qu'elle ; il est choisi juste assez grand pour fermer les chambres creuses.

use super::volume::{self, Plan, Rebuilt};
use crate::bvh::closest_on_triangle;
use crate::mesh::Mesh;
use anyhow::{Result, ensure};
use glam::Vec3;

/// Rayon minimal de la boule, en pas de grille : en dessous, elle passerait entre deux facettes.
const MIN_RADIUS: f32 = 1.5;
/// Plus grand goulot qu'on accepte de boucher, en part de la plus grande dimension du modèle.
const MAX_NECK: f64 = 0.015;
/// Une chambre : un volume au moins ce nombre de fois plus large que le goulot qui y mène.
/// Un creux qui se resserre vers le fond, comme entre deux plumes, n'y répond jamais.
const ROOM_RATIO: f32 = 3.0;
/// Part de la grille sous laquelle une chambre ne justifie pas de grossir la boule.
const MIN_ROOM: f64 = 1e-4;
/// La surface passe à cette distance de l'original, en pas : une paroi sans épaisseur garde un volume
/// et la grille ne passe pas au travers.
const WALL_MARGIN: f32 = 0.75;
/// Écart accepté au-dessus d'une ouverture bouchée, en rayons de boule.
const PLUG_GAP: f64 = 2.0;
/// Passes de lissage de la portée de la boule.
const BLUR_PASSES: usize = 3;
/// Part du plein qui doit être enfermée, loin de toute paroi. En dessous, il n'y a qu'une surface
/// sans volume, qu'on ne remplit pas : l'épaissir inventerait une pièce que le modèle ne décrit pas.
const MIN_ENCLOSED: f64 = 0.1;
/// Niveaux de distance par pas de grille pour la propagation.
const LEVELS: f32 = 16.0;
/// Résolution du champ final, par pas de grille.
const FIELD_SCALE: f32 = 64.0;

pub(super) fn rebuild(source: &Mesh, remove_small: bool, unit_mm: f32, analysis: super::Analysis<'_>) -> Result<Rebuilt> {
    analysis.ensure_active()?;
    let stats = source.stats();
    let largest = f64::from((stats.max - stats.min).max_element());
    let plan = Plan::with_margin(source, volume::outer_step(source), largest * MAX_NECK)?;
    // Une miette posée sur la paroi deviendrait une verrue, un trou un puits : la distance se
    // calcule sur la surface nettoyée, trous bouchés, et non sur le fichier.
    // Aucune plaque n'y est retirée d'office : celle qui est dedans ne gêne pas la boule, et celle
    // qui est dehors est de la forme, dont l'écart se mesure ensuite contre le fichier.
    let (guide, _) = super::repair_surface(source, true, remove_small, analysis);
    analysis.ensure_active()?;
    let guide = &guide;
    analysis.detail("Distance à la surface");
    let distance = distance_to_surface(guide, &plan);
    analysis.ensure_active()?;
    analysis.detail("Remplissage depuis l'extérieur");
    let reach = widest_passage(&distance, plan.dims);
    let limit = (largest * MAX_NECK / plan.step) as f32;
    let radius = ball_radius(&distance, &reach, limit);
    analysis.ensure_active()?;
    analysis.detail("Extraction de la surface");
    let field = field_outside_of_ball(&distance, &reach, plan.dims, radius);
    drop(reach);
    ensure!(field.iter().any(|&f| f < 0), "Aucun volume au pas choisi");
    ensure!(enclosed_share(&distance, &field) >= MIN_ENCLOSED, "Cette surface n'enferme aucun volume");
    drop(distance);
    let mesh = volume::surface(&plan, &field)?;
    drop(field);
    ensure!(!mesh.indices.is_empty(), "Aucun volume au pas choisi");
    // Là où la boule s'est arrêtée, la surface passe à une distance de l'original qui dépend de son rayon.
    let closed = f64::from(radius) * plan.step;
    let mut reference = super::shape::Reference::of(source);
    reference.tolerance = reference.tolerance.max(closed * PLUG_GAP);
    let mut rebuilt = volume::finish(source, guide, mesh, &plan, reference, remove_small, true, unit_mm, analysis)?;
    rebuilt.closed_openings = Some(closed);
    Ok(rebuilt)
}

/// Distance de chaque point de grille à la surface, en pas : exacte près des faces, propagée ailleurs.
pub(super) fn distance_to_surface(mesh: &Mesh, plan: &Plan) -> Vec<f32> {
    let [nx, ny, nz] = plan.dims;
    let triangles: Vec<[Vec3; 3]> = mesh
        .indices
        .chunks_exact(3)
        .map(|t| [t[0], t[1], t[2]].map(|v| plan.grid_position(Vec3::from(mesh.positions[v as usize]))))
        .collect();
    let mut squared = vec![f32::INFINITY; plan.points()];
    let plane = nx * ny;
    let slab = nz.div_ceil(thread_count()).max(1);
    std::thread::scope(|scope| {
        for (index, slice) in squared.chunks_mut(plane * slab).enumerate() {
            let triangles = &triangles;
            let z_first = index * slab;
            scope.spawn(move || {
                let z_end = z_first + slice.len() / plane;
                for &[a, b, c] in triangles {
                    let (low, high) = (a.min(b).min(c) - Vec3::ONE, a.max(b).max(c) + Vec3::ONE);
                    let z0 = (low.z.ceil().max(0.0) as usize).max(z_first);
                    let z1 = (high.z.floor().max(0.0) as usize).min(z_end - 1);
                    if z0 > z1 {
                        continue;
                    }
                    let (x0, x1) = (low.x.ceil().max(0.0) as usize, (high.x.floor().max(0.0) as usize).min(nx - 1));
                    let (y0, y1) = (low.y.ceil().max(0.0) as usize, (high.y.floor().max(0.0) as usize).min(ny - 1));
                    for z in z0..=z1 {
                        for y in y0..=y1 {
                            let row = (z - z_first) * plane + y * nx;
                            for x in x0..=x1 {
                                let p = Vec3::new(x as f32, y as f32, z as f32);
                                let d = closest_on_triangle(p, a, b, c).distance_squared(p);
                                if d < slice[row + x] {
                                    slice[row + x] = d;
                                }
                            }
                        }
                    }
                }
            });
        }
    });
    drop(triangles);
    propagate(squared, plan.dims)
}

fn thread_count() -> usize {
    std::thread::available_parallelism().map_or(1, |n| n.get()).min(32)
}

/// Enveloppe inférieure de paraboles (Felzenszwalb et Huttenlocher) sur une ligne de carrés de distances.
struct Line {
    values: Vec<f32>,
    result: Vec<f32>,
    sites: Vec<u32>,
    bounds: Vec<f32>,
}

impl Line {
    fn new(length: usize) -> Self {
        Self { values: vec![0.0; length], result: vec![0.0; length], sites: vec![0; length], bounds: vec![0.0; length + 1] }
    }

    fn apply(&mut self) {
        let Self { values, result, sites, bounds } = self;
        let crossing = |q: usize, p: usize| -> f32 {
            let (fq, fp) = (f64::from(values[q]), f64::from(values[p]));
            let (q, p) = (q as f64, p as f64);
            (((fq + q * q) - (fp + p * p)) / (2.0 * (q - p))) as f32
        };
        let mut count = 0usize;
        for q in 0..values.len() {
            if !values[q].is_finite() {
                continue;
            }
            if count == 0 {
                sites[0] = q as u32;
                bounds[0] = f32::NEG_INFINITY;
                count = 1;
                continue;
            }
            let mut s = crossing(q, sites[count - 1] as usize);
            while s <= bounds[count - 1] {
                count -= 1;
                s = crossing(q, sites[count - 1] as usize);
            }
            sites[count] = q as u32;
            bounds[count] = s;
            count += 1;
        }
        if count == 0 {
            return;
        }
        bounds[count] = f32::INFINITY;
        let mut k = 0usize;
        for (q, slot) in result.iter_mut().enumerate() {
            while bounds[k + 1] < q as f32 {
                k += 1;
            }
            let site = sites[k] as usize;
            let gap = q as f32 - site as f32;
            *slot = gap * gap + values[site];
        }
        std::mem::swap(values, result);
    }
}

/// Carrés de distance vers leurs distances, le long des trois axes.
pub(super) fn propagate(mut squared: Vec<f32>, [nx, ny, nz]: [usize; 3]) -> Vec<f32> {
    let threads = thread_count();
    let plane = nx * ny;
    let slab = nz.div_ceil(threads).max(1);
    std::thread::scope(|scope| {
        for slice in squared.chunks_mut(plane * slab) {
            scope.spawn(move || {
                let (mut along_x, mut along_y) = (Line::new(nx), Line::new(ny));
                for layer in slice.chunks_mut(plane) {
                    for row in layer.chunks_mut(nx) {
                        along_x.values.copy_from_slice(row);
                        along_x.apply();
                        row.copy_from_slice(&along_x.values);
                    }
                    for x in 0..nx {
                        for y in 0..ny {
                            along_y.values[y] = layer[x + y * nx];
                        }
                        along_y.apply();
                        for y in 0..ny {
                            layer[x + y * nx] = along_y.values[y];
                        }
                    }
                }
            });
        }
    });
    // Le long de z, les colonnes s'entrelacent en mémoire : les écrire à part, un bloc de y par fil.
    let mut columns = vec![0f32; squared.len()];
    let rows = ny.div_ceil(threads).max(1);
    std::thread::scope(|scope| {
        for (index, block) in columns.chunks_mut(nx * nz * rows).enumerate() {
            let squared = &squared;
            scope.spawn(move || {
                let mut along_z = Line::new(nz);
                for (offset, row) in block.chunks_mut(nx * nz).enumerate() {
                    let y = index * rows + offset;
                    for (x, column) in row.chunks_mut(nz).enumerate() {
                        for z in 0..nz {
                            along_z.values[z] = squared[x + y * nx + z * plane];
                        }
                        along_z.apply();
                        column.copy_from_slice(&along_z.values);
                    }
                }
            });
        }
    });
    std::thread::scope(|scope| {
        for (index, slice) in squared.chunks_mut(plane * slab).enumerate() {
            let columns = &columns;
            scope.spawn(move || {
                for (i, slot) in slice.iter_mut().enumerate() {
                    let z = index * slab + i / plane;
                    let (x, y) = (i % nx, i / nx % ny);
                    *slot = columns[z + nz * (x + nx * y)].sqrt();
                }
            });
        }
    });
    squared
}

fn level(distance: f32) -> u16 {
    (distance * LEVELS).min(f32::from(u16::MAX) - 1.0) as u16
}

/// Pour chaque point, le rayon de la plus grosse boule qui l'atteint depuis le dehors, en niveaux ;
/// 0 si aucune boule du rayon minimal n'y parvient.
fn widest_passage(distance: &[f32], [nx, ny, nz]: [usize; 3]) -> Vec<u16> {
    let floor = level(MIN_RADIUS);
    let top = distance.iter().map(|&d| level(d)).max().unwrap_or(0) as usize;
    let mut buckets: Vec<Vec<u32>> = vec![Vec::new(); top + 1];
    let mut reach = vec![0u16; distance.len()];
    for z in 0..nz {
        for y in 0..ny {
            for x in 0..nx {
                if x == 0 || y == 0 || z == 0 || x + 1 == nx || y + 1 == ny || z + 1 == nz {
                    let i = x + nx * (y + ny * z);
                    let q = level(distance[i]);
                    if q >= floor {
                        reach[i] = q;
                        buckets[q as usize].push(i as u32);
                    }
                }
            }
        }
    }
    let mut current = top;
    loop {
        let Some(i) = buckets[current].pop() else {
            if current == 0 {
                break;
            }
            buckets[current] = Vec::new();
            current -= 1;
            continue;
        };
        let i = i as usize;
        let (x, y, z) = (i % nx, i / nx % ny, i / (nx * ny));
        let width = reach[i];
        let neighbours = [
            (x > 0).then(|| i - 1),
            (x + 1 < nx).then(|| i + 1),
            (y > 0).then(|| i - nx),
            (y + 1 < ny).then(|| i + nx),
            (z > 0).then(|| i - nx * ny),
            (z + 1 < nz).then(|| i + nx * ny),
        ];
        for n in neighbours.into_iter().flatten() {
            if reach[n] == 0 {
                let q = level(distance[n]);
                if q >= floor {
                    let passage = width.min(q);
                    reach[n] = passage;
                    buckets[passage as usize].push(n as u32);
                }
            }
        }
    }
    reach
}

/// Le rayon qui ferme toutes les chambres : juste au-dessus de leur plus large goulot.
fn ball_radius(distance: &[f32], reach: &[u16], limit: f32) -> f32 {
    let mut rooms = vec![0u64; usize::from(u16::MAX) + 1];
    for (&d, &r) in distance.iter().zip(reach) {
        if r > 0 && d * LEVELS >= ROOM_RATIO * f32::from(r) {
            rooms[r as usize] += 1;
        }
    }
    let least = ((distance.len() as f64 * MIN_ROOM) as u64).max(1);
    let widest = (1..=level(limit)).rev().find(|&q| rooms[q as usize] >= least);
    widest.map_or(MIN_RADIUS, |q| MIN_RADIUS.max((f32::from(q) + 1.0) / LEVELS))
}

/// Champ négatif là où la boule n'arrive pas. Contre une paroi, c'est la vraie distance à l'original qui
/// arrête la surface, lisse. Seul un creux ou une ouverture que la boule enjambe suit ses centres,
/// alignés sur la grille : leur portée est lissée pour ne pas y laisser de marches.
fn field_outside_of_ball(distance: &[f32], reach: &[u16], dims: [usize; 3], radius: f32) -> Vec<i8> {
    let threshold = (radius * LEVELS).ceil() as u16;
    let squared: Vec<f32> = reach.iter().map(|&r| if r >= threshold { 0.0 } else { f32::INFINITY }).collect();
    let mut from_outside = propagate(squared, dims);
    for _ in 0..BLUR_PASSES {
        from_outside = blur(&from_outside, dims);
    }
    // Assez de portée pour que, contre une paroi, la distance à l'original l'emporte toujours :
    // la grille décale les centres d'une demi-maille, et le lissage en ajoute autant.
    let range = radius + WALL_MARGIN + 0.5;
    // Le lissage laisse une paroi où elle est, mais une pointe trop fine ne fait plus de perle.
    let mut smoothed = distance.to_vec();
    for _ in 0..BLUR_PASSES {
        smoothed = blur(&smoothed, dims);
    }
    from_outside
        .iter()
        .zip(&smoothed)
        .map(|(&from, &d)| {
            let value = ((range - from).min(d - WALL_MARGIN) * FIELD_SCALE).round();
            if value >= 0.0 { value.clamp(1.0, 127.0) as i8 } else { value.clamp(-127.0, -1.0) as i8 }
        })
        .collect()
}

/// La part du plein qui n'y est pas seulement parce qu'une paroi passe tout près. Le seuil reste au
/// plus près de ce que donne une feuille : plus loin, sur un mur de quelques pas, le compte dépend de
/// la façon dont les rangées de la grille tombent dans son épaisseur, donc de la pose du modèle.
fn enclosed_share(distance: &[f32], field: &[i8]) -> f64 {
    let (mut solid, mut enclosed) = (0u64, 0u64);
    for (&d, &f) in distance.iter().zip(field) {
        if f < 0 {
            solid += 1;
            enclosed += u64::from(d > WALL_MARGIN + 0.5);
        }
    }
    enclosed as f64 / solid.max(1) as f64
}

/// Moyenne de chaque point et de ses six voisins, le point comptant pour moitié.
fn blur(values: &[f32], [nx, ny, nz]: [usize; 3]) -> Vec<f32> {
    let plane = nx * ny;
    let mut out = values.to_vec();
    let slab = nz.div_ceil(thread_count()).max(1);
    std::thread::scope(|scope| {
        for (index, slice) in out.chunks_mut(plane * slab).enumerate() {
            scope.spawn(move || {
                for (i, slot) in slice.iter_mut().enumerate() {
                    let at = index * slab * plane + i;
                    let (x, y, z) = (at % nx, at / nx % ny, at / plane);
                    if x == 0 || y == 0 || z == 0 || x + 1 == nx || y + 1 == ny || z + 1 == nz {
                        continue;
                    }
                    let around = values[at - 1] + values[at + 1] + values[at - nx] + values[at + nx] + values[at - plane] + values[at + plane];
                    *slot = 0.5 * values[at] + around / 12.0;
                }
            });
        }
    });
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::repair::surgery::tests::sphere;

    /// Double paroi, puits à travers les deux et une face retournée sur trois : tout ce que les rayons refusent.
    fn broken_shell() -> Mesh {
        let mut mesh = sphere(Vec3::ZERO, 50.0, 64);
        let inner = sphere(Vec3::ZERO, 46.0, 64);
        let offset = mesh.positions.len() as u32;
        mesh.positions.extend(inner.positions);
        mesh.normals.extend(inner.normals);
        mesh.indices.extend(inner.indices.iter().map(|i| i + offset));
        let mut indices = Vec::new();
        for (face, t) in mesh.indices.chunks_exact(3).enumerate() {
            let well = t.iter().all(|&v| {
                let p = Vec3::from(mesh.positions[v as usize]);
                p.x * p.x + p.y * p.y < 36.0 && p.z > 0.0
            });
            if !well {
                indices.extend(if face % 3 == 0 { [t[0], t[2], t[1]] } else { [t[0], t[1], t[2]] });
            }
        }
        mesh.indices = indices;
        mesh.recompute_normals();
        mesh
    }

    #[test]
    fn a_broken_hollow_shell_comes_back_as_a_solid_of_the_same_shape() {
        let source = broken_shell();
        let before = crate::repair::check(&source);
        assert!(before.open_edges > 0 && before.flipped > 0, "{before:?}");
        let rebuilt = rebuild(&source, true, 1.0, crate::repair::Analysis::Quick).unwrap();
        assert!(rebuilt.report.printable(), "{:?}", rebuilt.report);
        assert_eq!(rebuilt.report.shells, 1, "{:?}", rebuilt.report);
        let volume = f64::from(rebuilt.mesh.stats().volume).abs();
        let solid = 4.0 / 3.0 * std::f64::consts::PI * 50f64.powi(3);
        assert!((volume - solid).abs() < solid * 0.04, "{volume} au lieu de {solid}");
    }

    #[test]
    fn a_thin_wall_hanging_from_an_edge_is_not_thrown_away() {
        // Un socle fermé, et une paroi sans épaisseur accrochée à une de ses arêtes : peu de surface,
        // ouverte, sur une arête à trois faces. Le nettoyage la prend pour une ailette à retirer.
        let (length, width, height, wall) = (100.0, 60.0, 4.0, 10.0);
        let mut mesh = Mesh {
            positions: vec![
                [0.0, 0.0, 0.0],
                [length, 0.0, 0.0],
                [length, width, 0.0],
                [0.0, width, 0.0],
                [0.0, 0.0, height],
                [length, 0.0, height],
                [length, width, height],
                [0.0, width, height],
                [0.0, 0.0, height + wall],
                [length, 0.0, height + wall],
                [length * 0.5, 3.0, height + wall * 0.5],
            ],
            indices: vec![
                0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7,
                4, 5, 10, 5, 9, 10, 9, 8, 10, 8, 4, 10,
            ],
            ..Default::default()
        };
        mesh.recompute_normals();
        assert!(crate::repair::check(&mesh).nonmanifold > 0);
        let rebuilt = rebuild(&mesh, false, 1.0, crate::repair::Analysis::Quick).unwrap();
        assert!(rebuilt.report.printable(), "{:?}", rebuilt.report);
        let top = rebuilt.mesh.stats().max.z;
        assert!(top > height + wall * 0.9, "la paroi a disparu : le haut est à {top}");
    }

    #[test]
    fn a_thin_wall_counts_as_a_volume_wherever_it_falls_on_the_grid() {
        // Un mur de 3,8 pas d'épaisseur, décalé par huitièmes de pas sur une colonne de la grille.
        for eighth in 0..8 {
            let center = 30.0 + eighth as f32 / 8.0;
            let (mut distance, mut field) = (Vec::new(), Vec::new());
            for z in 0..60 {
                let from_center = (z as f32 - center).abs();
                distance.push((from_center - 1.9).abs());
                field.push(if from_center < 1.9 + WALL_MARGIN { -1i8 } else { 1 });
            }
            let share = enclosed_share(&distance, &field);
            assert!(share >= MIN_ENCLOSED, "décalage {center} : {share}");
        }
    }

    #[test]
    fn a_sheet_thickened_by_the_margin_encloses_nothing() {
        for eighth in 0..8 {
            let center = 30.0 + eighth as f32 / 8.0;
            let (mut distance, mut field) = (Vec::new(), Vec::new());
            for z in 0..60 {
                let from_sheet = (z as f32 - center).abs();
                distance.push(from_sheet);
                field.push(if from_sheet < WALL_MARGIN { -1i8 } else { 1 });
            }
            assert_eq!(enclosed_share(&distance, &field), 0.0, "décalage {center}");
        }
    }

    #[test]
    fn a_surface_that_encloses_nothing_is_refused() {
        let mut ribbon = Mesh { positions: vec![[0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [100.0, 100.0, 0.0], [0.0, 100.0, 0.0]], indices: vec![0, 1, 2, 0, 2, 3], ..Default::default() };
        ribbon.recompute_normals();
        assert!(rebuild(&ribbon, true, 1.0, crate::repair::Analysis::Quick).is_err());
    }

    #[test]
    fn a_narrowing_gap_is_not_taken_for_a_room() {
        // Le dehors au-dessus d'un bloc entaillé d'un V : chaque point du V voit un passage aussi large que lui.
        let dims = [64usize, 64, 64];
        let mut distance = vec![0f32; dims.iter().product()];
        for z in 0..64 {
            for y in 0..64 {
                for x in 0..64 {
                    let above = z as f32 - 30.0;
                    let in_groove = (z as f32 - 10.0) * 0.5 - (x as f32 - 32.0).abs();
                    distance[x + 64 * (y + 64 * z)] = above.max(in_groove).max(0.0);
                }
            }
        }
        let reach = widest_passage(&distance, dims);
        assert_eq!(ball_radius(&distance, &reach, 8.0), MIN_RADIUS);
    }

    #[test]
    fn the_ball_radius_closes_the_neck_of_a_room() {
        // Une grande chambre reliée au dehors par un cylindre de rayon 4 le long de z.
        let dims = [80usize, 80, 80];
        let mut distance = vec![0f32; dims.iter().product()];
        for z in 0..80 {
            for y in 0..80 {
                for x in 0..80 {
                    let p = Vec3::new(x as f32, y as f32, z as f32) - Vec3::splat(40.0);
                    let chamber = 25.0 - p.length();
                    let neck = if p.z > 0.0 { 4.0 - (p.x * p.x + p.y * p.y).sqrt() } else { -1.0 };
                    let outside = p.max_element().max(-p.min_element()) - 34.0;
                    distance[x + 80 * (y + 80 * z)] = chamber.max(neck).max(outside).max(0.0);
                }
            }
        }
        let reach = widest_passage(&distance, dims);
        let radius = ball_radius(&distance, &reach, 8.0);
        assert!(radius > 3.5 && radius < 4.5, "{radius}");
        let field = field_outside_of_ball(&distance, &reach, dims, radius);
        assert!(field[40 + 80 * (40 + 80 * 40)] < 0, "le centre de la chambre est plein");
        assert!(field[0] > 0, "le coin de la grille reste dehors");
    }
}
