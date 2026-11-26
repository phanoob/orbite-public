//! Lecture STEP (.step, .stp) : le lecteur de SolidCraft donne des solides exacts, placés dans
//! leur assemblage et en millimètres ; ils sont ici découpés en triangles, pièce par pièce.

use crate::mesh::{DEFAULT_COLOR, Mesh, PartColor};
use anyhow::{anyhow, bail};
use solidcraft_geom::Vec3;
use solidcraft_kernel::{ImportedBody, step_import};
use std::collections::HashMap;
use std::panic::{AssertUnwindSafe, catch_unwind};

/// Écart toléré entre la surface exacte et les triangles, en part de la taille de la pièce.
const CHORD_SHARE: f64 = 2e-4;
/// Écart toléré le plus fin, en millimètres.
const MIN_CHORD: f64 = 1e-3;
/// Distance sous laquelle deux sommets d'une pièce n'en font qu'un, en part de sa taille.
const WELD_SHARE: f64 = 1e-6;
/// Au-delà, chercher les sommets posés sur les bords ouverts prendrait trop de temps.
const MAX_OPEN_EDGES: usize = 200_000;

pub fn load(bytes: &[u8]) -> anyhow::Result<Mesh> {
    // Seuls les noms peuvent ne pas être en UTF-8, et ils ne servent pas ici.
    let text = String::from_utf8_lossy(bytes);
    let import = catch_unwind(|| step_import(&text))
        .map_err(|_| anyhow!("STEP illisible : la lecture s'est interrompue"))?
        .map_err(|e| anyhow!("STEP illisible : {e}"))?;
    for warning in &import.warnings {
        eprintln!("STEP : {warning}");
    }
    let colored = import.bodies.iter().any(has_color);
    let mut mesh = Mesh::default();
    let mut lost = 0;
    for body in &import.bodies {
        if !append_body(&mut mesh, body, colored) {
            lost += 1;
        }
    }
    if mesh.indices.is_empty() {
        bail!("Ce fichier STEP ne contient aucun solide ni surface lisible");
    }
    if lost > 0 {
        eprintln!("STEP : {lost} pièce(s) sur {} non découpée(s) en triangles", import.bodies.len());
    }
    Ok(mesh)
}

fn has_color(body: &ImportedBody) -> bool {
    body.color.is_some() || body.body.paint().is_some_and(|p| !p.faces.is_empty())
}

fn to_rgba(c: [f32; 3]) -> [u8; 4] {
    let u = |v: f32| (v.clamp(0.0, 1.0) * 255.0).round() as u8;
    [u(c[0]), u(c[1]), u(c[2]), 255]
}

/// Ajoute une pièce ; faux si elle n'a pas pu être découpée en triangles.
fn append_body(mesh: &mut Mesh, imported: &ImportedBody, colored: bool) -> bool {
    let body = &imported.body;
    let size = body.size();
    let chord = (size * CHORD_SHARE).max(MIN_CHORD);
    let eps = (size * WELD_SHARE).max(1e-7);
    let welded_with = |cut: Result<solidcraft_geom::Mesh, ()>| {
        cut.ok().map(|m| {
            let mut welded = weld(&m.positions, &m.triangles, &m.tri_face, eps);
            orient(&mut welded);
            welded
        })
    };
    // Le découpage d'affichage garde les faces difficiles mais en perd parfois d'autres :
    // le découpage de référence ne sert que s'il ne ferme pas la pièce, et le plus fermé gagne.
    let plan = welded_with(attempt(|| body.display_mesh(chord)));
    let plan_faults = plan.as_ref().map_or(usize::MAX, edge_faults);
    let reference = if plan_faults == 0 { None } else { welded_with(attempt(|| body.tessellate(chord))) };
    let reference_faults = reference.as_ref().map_or(usize::MAX, edge_faults);
    let Some(welded) = (if plan_faults <= reference_faults { plan } else { reference }) else {
        return false;
    };
    if welded.triangles.is_empty() {
        return false;
    }
    let positions: Vec<[f32; 3]> =
        welded.positions.iter().map(|p| [p.x as f32, p.y as f32, p.z as f32]).collect();
    let indices: Vec<u32> = welded.triangles.iter().flatten().copied().collect();

    let base = imported.color.map_or(DEFAULT_COLOR, to_rgba);
    match body.paint().filter(|p| !p.faces.is_empty()) {
        Some(paint) => {
            let by_face: HashMap<u32, [u8; 4]> =
                paint.faces.iter().map(|f| (f.face as u32, to_rgba(f.color))).collect();
            // Un sommet par couleur, à la même position : les bords de couleur restent nets
            // et le solide reste fermé, car le contrôle soude par position.
            let mut copies: HashMap<(u32, [u8; 4]), u32> = HashMap::new();
            let (mut spread, mut colors) = (Vec::new(), Vec::new());
            let mut painted = Vec::with_capacity(indices.len());
            for (t, face) in welded.triangles.iter().zip(&welded.faces) {
                let color = by_face.get(face).copied().unwrap_or(base);
                for &v in t {
                    painted.push(*copies.entry((v, color)).or_insert_with(|| {
                        spread.push(positions[v as usize]);
                        colors.push(color);
                        spread.len() as u32 - 1
                    }));
                }
            }
            mesh.append(&spread, None, PartColor::PerVertex(colors), &painted);
        }
        None => {
            let color = if colored { PartColor::Uniform(base) } else { PartColor::None };
            mesh.append(&positions, None, color, &indices);
        }
    }
    true
}

/// Le découpage de SolidCraft peut s'interrompre sur une surface qu'il ne sait pas traiter.
fn attempt<E>(cut: impl FnOnce() -> std::result::Result<solidcraft_geom::Mesh, E>) -> Result<solidcraft_geom::Mesh, ()> {
    match catch_unwind(AssertUnwindSafe(cut)) {
        Ok(Ok(mesh)) => Ok(mesh),
        _ => Err(()),
    }
}

/// Côtés de triangle sans exactement un voisin en sens inverse : 0 pour un solide bien fermé.
fn edge_faults(mesh: &Welded) -> usize {
    let mut half: HashMap<(u32, u32), u32> = HashMap::with_capacity(mesh.triangles.len() * 3);
    for t in &mesh.triangles {
        for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
            *half.entry((a, b)).or_default() += 1;
        }
    }
    half.iter().filter(|&(&(a, b), &n)| n != 1 || half.get(&(b, a)) != Some(&1)).count()
}

fn signed_volume(mesh: &Welded) -> f64 {
    let p = |i: u32| mesh.positions[i as usize];
    mesh.triangles
        .iter()
        .map(|t| {
            let (a, b, c) = (p(t[0]), p(t[1]), p(t[2]));
            a.x * (b.y * c.z - b.z * c.y) + a.y * (b.z * c.x - b.x * c.z) + a.z * (b.x * c.y - b.y * c.x)
        })
        .sum::<f64>()
        / 6.0
}

/// Remet dans le même sens les faces d'une pièce : chaque coque suit le sens de la majorité de
/// son aire, puis la pièce entière est retournée si son volume sort négatif.
fn orient(mesh: &mut Welded) {
    let mut edges: HashMap<(u32, u32), Vec<(u32, bool)>> = HashMap::with_capacity(mesh.triangles.len() * 2);
    for (i, t) in mesh.triangles.iter().enumerate() {
        for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
            edges.entry((a.min(b), a.max(b))).or_default().push((i as u32, a < b));
        }
    }
    let area = |t: &[u32; 3]| {
        let (a, b, c) = (mesh.positions[t[0] as usize], mesh.positions[t[1] as usize], mesh.positions[t[2] as usize]);
        let (u, v) = (b - a, c - a);
        let cross = [u.y * v.z - u.z * v.y, u.z * v.x - u.x * v.z, u.x * v.y - u.y * v.x];
        (cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]).sqrt()
    };
    let mut flip: Vec<Option<bool>> = vec![None; mesh.triangles.len()];
    let mut stack = Vec::new();
    for seed in 0..mesh.triangles.len() {
        if flip[seed].is_some() {
            continue;
        }
        flip[seed] = Some(false);
        stack.push(seed as u32);
        let mut shell = Vec::new();
        while let Some(i) = stack.pop() {
            shell.push(i);
            let t = mesh.triangles[i as usize];
            let mine = flip[i as usize] == Some(true);
            for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                let [one, two] = edges[&(a.min(b), a.max(b))][..] else { continue };
                let other = if one.0 == i { two.0 } else { one.0 };
                if flip[other as usize].is_none() {
                    flip[other as usize] = Some(mine ^ (one.1 == two.1));
                    stack.push(other);
                }
            }
        }
        let (mut kept, mut turned) = (0.0, 0.0);
        for &i in &shell {
            let share = area(&mesh.triangles[i as usize]);
            if flip[i as usize] == Some(true) {
                turned += share;
            } else {
                kept += share;
            }
        }
        if turned > kept {
            shell.iter().for_each(|&i| flip[i as usize] = flip[i as usize].map(|f| !f));
        }
    }
    let turned: Vec<bool> = flip.iter().map(|f| *f == Some(true)).collect();
    for (t, turn) in mesh.triangles.iter_mut().zip(turned) {
        if turn {
            t.swap(1, 2);
        }
    }
    if signed_volume(mesh) < 0.0 {
        mesh.triangles.iter_mut().for_each(|t| t.swap(1, 2));
    }
}

struct Welded {
    positions: Vec<Vec3>,
    triangles: Vec<[u32; 3]>,
    /// Face d'origine de chaque triangle.
    faces: Vec<u32>,
}

/// Fusionne les sommets d'une pièce : chaque face est découpée à part, mais les bords communs
/// doivent se rejoindre pour que le solide reste fermé. Un sommet posé au milieu du bord d'une
/// face voisine coupe ce bord en deux.
fn weld(positions: &[Vec3], triangles: &[[u32; 3]], faces: &[u32], eps: f64) -> Welded {
    let cell = |p: Vec3| [(p.x / eps).round() as i64, (p.y / eps).round() as i64, (p.z / eps).round() as i64];
    let mut grid: HashMap<[i64; 3], Vec<u32>> = HashMap::new();
    let mut kept: Vec<Vec3> = Vec::new();
    let mut remap = Vec::with_capacity(positions.len());
    for &p in positions {
        let c = cell(p);
        let near = (-1..=1)
            .flat_map(|x| (-1..=1).flat_map(move |y| (-1..=1).map(move |z| [c[0] + x, c[1] + y, c[2] + z])))
            .filter_map(|k| grid.get(&k))
            .flatten()
            .copied()
            .find(|&i| kept[i as usize].dist(p) <= eps);
        remap.push(near.unwrap_or_else(|| {
            let i = kept.len() as u32;
            kept.push(p);
            grid.entry(c).or_default().push(i);
            i
        }));
    }
    let mut out = Welded { positions: kept, triangles: Vec::with_capacity(triangles.len()), faces: Vec::with_capacity(triangles.len()) };
    for (k, t) in triangles.iter().enumerate() {
        let [a, b, c] = t.map(|v| remap[v as usize]);
        if a != b && b != c && c != a {
            out.triangles.push([a, b, c]);
            out.faces.push(faces.get(k).copied().unwrap_or(0));
        }
    }
    for _ in 0..8 {
        if !split_open_edges(&mut out, eps) {
            break;
        }
    }
    out
}

/// Coupe les bords ouverts aux sommets ouverts posés dessus ; faux si rien n'a changé.
fn split_open_edges(mesh: &mut Welded, eps: f64) -> bool {
    let mut half: HashMap<(u32, u32), u32> = HashMap::new();
    for t in &mesh.triangles {
        for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
            *half.entry((a, b)).or_default() += 1;
        }
    }
    let open: Vec<(u32, u32)> =
        half.keys().filter(|(a, b)| !half.contains_key(&(*b, *a))).copied().collect();
    if open.is_empty() || open.len() > MAX_OPEN_EDGES {
        return false;
    }
    let mut ends: Vec<u32> = open.iter().flat_map(|&(a, b)| [a, b]).collect();
    ends.sort_unstable();
    ends.dedup();

    // Une grille de bords ouverts évite de tester chaque sommet contre chaque bord.
    let step = open
        .iter()
        .map(|&(a, b)| mesh.positions[a as usize].dist(mesh.positions[b as usize]))
        .fold(0.0, f64::max)
        .max(eps * 8.0);
    let cell = |p: Vec3| [(p.x / step).floor() as i64, (p.y / step).floor() as i64, (p.z / step).floor() as i64];
    let mut grid: HashMap<[i64; 3], Vec<u32>> = HashMap::new();
    for &v in &ends {
        grid.entry(cell(mesh.positions[v as usize])).or_default().push(v);
    }

    let mut splits: HashMap<(u32, u32), Vec<(f64, u32)>> = HashMap::new();
    for &(a, b) in &open {
        let (pa, pb) = (mesh.positions[a as usize], mesh.positions[b as usize]);
        let d = pb - pa;
        let length2 = d.dot(d);
        if length2 <= 0.0 {
            continue;
        }
        let (ca, cb) = (cell(pa), cell(pb));
        let mut on = Vec::new();
        for x in ca[0].min(cb[0]) - 1..=ca[0].max(cb[0]) + 1 {
            for y in ca[1].min(cb[1]) - 1..=ca[1].max(cb[1]) + 1 {
                for z in ca[2].min(cb[2]) - 1..=ca[2].max(cb[2]) + 1 {
                    for &v in grid.get(&[x, y, z]).into_iter().flatten() {
                        if v == a || v == b {
                            continue;
                        }
                        let p = mesh.positions[v as usize];
                        let t = (p - pa).dot(d) / length2;
                        if t > 1e-9 && t < 1.0 - 1e-9 && (pa + d * t).dist(p) <= eps * 4.0 {
                            on.push((t, v));
                        }
                    }
                }
            }
        }
        if !on.is_empty() {
            on.sort_by(|p, q| p.0.total_cmp(&q.0));
            splits.insert((a, b), on);
        }
    }
    if splits.is_empty() {
        return false;
    }

    let mut triangles = Vec::with_capacity(mesh.triangles.len() + splits.len() * 2);
    let mut faces = Vec::with_capacity(triangles.capacity());
    for (t, &face) in mesh.triangles.iter().zip(&mesh.faces) {
        let turns = [[t[0], t[1], t[2]], [t[1], t[2], t[0]], [t[2], t[0], t[1]]];
        match turns.iter().find_map(|r| splits.get(&(r[0], r[1])).map(|s| (r, s))) {
            Some((r, on)) => {
                let mut previous = r[0];
                for &(_, v) in on {
                    triangles.push([previous, v, r[2]]);
                    faces.push(face);
                    previous = v;
                }
                triangles.push([previous, r[1], r[2]]);
                faces.push(face);
            }
            None => {
                triangles.push(*t);
                faces.push(face);
            }
        }
    }
    mesh.triangles = triangles;
    mesh.faces = faces;
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    fn is_closed(mesh: &Mesh) -> bool {
        let mut half: HashMap<(u32, u32), i32> = HashMap::new();
        for t in mesh.indices.as_chunks::<3>().0 {
            for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                *half.entry((a, b)).or_default() += 1;
            }
        }
        half.iter().all(|(&(a, b), &n)| n == 1 && half.get(&(b, a)) == Some(&1))
    }

    fn size(mesh: &Mesh) -> [f32; 3] {
        let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
        for p in &mesh.positions {
            for i in 0..3 {
                lo[i] = lo[i].min(p[i]);
                hi[i] = hi[i].max(p[i]);
            }
        }
        [hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]]
    }

    fn volume(mesh: &Mesh) -> f32 {
        let p = |i: u32| glam::Vec3::from(mesh.positions[i as usize]);
        mesh.indices.as_chunks::<3>().0.iter().map(|t| p(t[0]).dot(p(t[1]).cross(p(t[2]))) / 6.0).sum()
    }

    #[test]
    fn a_step_cylinder_becomes_a_closed_mesh_of_the_right_size() {
        let mesh = load(include_bytes!("../tests/data/cylinder.step")).unwrap();
        assert!(is_closed(&mesh));
        let inch = load(include_bytes!("../tests/data/cylinder_inch.step")).unwrap();
        assert!(is_closed(&inch));
        // Le fichier en pouces est lu en millimètres.
        let (a, b) = (size(&mesh), size(&inch));
        assert!(a.iter().all(|&v| v > 1.0), "{a:?}");
        assert!(b.iter().all(|&v| v > 1.0), "{b:?}");
        assert!(volume(&mesh) > 0.0, "faces retournées");
    }

    #[test]
    fn welding_closes_a_t_junction() {
        let v = |x, y, z| Vec3::new(x, y, z);
        // Tétraèdre dont une face a un sommet de trop au milieu d'un bord commun.
        let (a, b, c, d) = (v(0.0, 0.0, 0.0), v(2.0, 0.0, 0.0), v(0.0, 2.0, 0.0), v(0.0, 0.0, 2.0));
        let middle = v(1.0, 0.0, 0.0);
        let positions = [a, b, c, d, middle];
        let triangles = [[0, 2, 1], [0, 4, 3], [4, 1, 3], [1, 2, 3], [2, 0, 3]];
        let welded = weld(&positions, &triangles, &[0, 1, 1, 2, 3], 1e-6);
        let indices: Vec<u32> = welded.triangles.iter().flatten().copied().collect();
        let mesh = Mesh { indices, ..Mesh::default() };
        assert!(is_closed(&mesh));
        assert_eq!(welded.faces.len(), welded.triangles.len());
        assert_eq!(welded.faces[0], 0, "le triangle coupé garde sa face");
    }

    #[test]
    fn faces_turned_the_wrong_way_are_put_back() {
        let v = |x, y, z| Vec3::new(x, y, z);
        let positions = vec![v(0.0, 0.0, 0.0), v(2.0, 0.0, 0.0), v(0.0, 2.0, 0.0), v(0.0, 0.0, 2.0)];
        // Tétraèdre bien orienté, sauf sa dernière face.
        let mut wrong = Welded {
            positions: positions.clone(),
            triangles: vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [0, 2, 3]],
            faces: vec![0; 4],
        };
        assert!(edge_faults(&wrong) > 0);
        orient(&mut wrong);
        assert_eq!(edge_faults(&wrong), 0);
        assert!(signed_volume(&wrong) > 0.0);
        // Entièrement retourné : le volume le dit.
        let mut inside_out = Welded {
            positions,
            triangles: vec![[0, 1, 2], [0, 3, 1], [1, 3, 2], [0, 2, 3]],
            faces: vec![0; 4],
        };
        orient(&mut inside_out);
        assert!(signed_volume(&inside_out) > 0.0);
    }

    #[test]
    fn garbage_is_refused_without_crashing() {
        assert!(load(b"ceci n'est pas un fichier STEP").is_err());
        assert!(load(&[0xff, 0xfe, 0x00, 0x01]).is_err());
    }
}
