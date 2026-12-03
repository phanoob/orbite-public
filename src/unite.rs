//! Unir un morceau séparé au reste du modèle : le rapprocher, l'enfoncer un peu, puis souder les
//! deux surfaces par la découpe locale. Seul le morceau bouge ; le reste garde sa forme exacte.

use crate::bvh::Bvh;
use crate::components::Components;
use crate::mesh::Mesh;
use crate::repair::{self, Analysis};
use anyhow::{Result, ensure};
use glam::Vec3;

/// Enfoncement proposé au départ, en mm.
pub const DEPTH_MM: f32 = 0.3;

pub struct Approach {
    /// Écart constaté avant le déplacement (unités du fichier).
    pub gap: f32,
    /// Déplacement total du morceau depuis sa place d'origine.
    pub offset: Vec3,
}

pub struct United {
    pub mesh: Mesh,
    pub pieces: usize,
}

/// Le morceau à sa place actuelle, et le reste du modèle.
fn split(source: &Mesh, components: &Components, piece: usize, offset: Vec3) -> Result<(Mesh, Mesh)> {
    ensure!(piece < components.pieces.len(), "Morceau introuvable");
    ensure!(components.pieces.len() > 1, "Le modèle n'a qu'un morceau : il n'y a rien à unir");
    let mut moved = components.extract(source, piece, true);
    // Une surface tournée vers l'intérieur est le creux d'un autre morceau, pas un solide.
    ensure!(volume(&moved) > 0.0, "Ce morceau est un creux du modèle, il ne peut pas être uni");
    for p in &mut moved.positions {
        *p = (Vec3::from(*p) + offset).to_array();
    }
    Ok((moved, components.extract(source, piece, false)))
}

/// Volume signé : négatif si les faces regardent vers l'intérieur.
fn volume(mesh: &Mesh) -> f64 {
    let origin = mesh.positions.first().map_or(Vec3::ZERO, |p| Vec3::from(*p)).as_dvec3();
    mesh.indices
        .chunks_exact(3)
        .map(|t| {
            let [a, b, c] = [t[0], t[1], t[2]].map(|v| Vec3::from(mesh.positions[v as usize]).as_dvec3() - origin);
            a.dot(b.cross(c)) / 6.0
        })
        .sum()
}

fn bounds(mesh: &Mesh) -> (Vec3, Vec3) {
    mesh.positions.iter().fold((Vec3::INFINITY, Vec3::NEG_INFINITY), |(lo, hi), p| (lo.min((*p).into()), hi.max((*p).into())))
}

fn normal(mesh: &Mesh, triangle: u32) -> Vec3 {
    let t = triangle as usize * 3;
    let [a, b, c] = [0, 1, 2].map(|k| Vec3::from(mesh.positions[mesh.indices[t + k] as usize]));
    (b - a).cross(c - a).normalize_or_zero()
}

/// Déplacement qui amène le morceau, par le plus court chemin, au contact du reste, puis l'y enfonce
/// de `depth`. `offset` est le déplacement déjà fait à la main.
pub fn approach(source: &Mesh, components: &Components, piece: usize, offset: Vec3, depth: f32) -> Result<Approach> {
    let (moved, rest) = split(source, components, piece, offset)?;
    let (lo, hi) = bounds(&moved);
    let contact = (hi - lo).length() * 1e-5;
    let (moved_tree, rest_tree) = (Bvh::build(&moved.positions, &moved.indices), Bvh::build(&rest.positions, &rest.indices));

    // Les sommets du morceau vers le reste…
    let nearest = repair::shape::closest_points(&rest, &rest_tree, &moved.positions);
    let mut best = (f32::INFINITY, Vec3::ZERO, Vec3::ZERO);
    let mut push = Vec3::ZERO;
    for (&p, &q) in moved.positions.iter().zip(&nearest) {
        let (p, d) = (Vec3::from(p), q.distance(p.into()));
        if d < best.0 {
            best = (d, p, q);
        }
        if d <= contact {
            push -= normal(&rest, rest_tree.closest_triangle(&rest.positions, &rest.indices, p).0);
        }
    }
    // … puis ceux du reste vers le morceau, sans chercher plus loin que l'écart déjà trouvé.
    let reach = Vec3::splat(best.0 + contact);
    let around: Vec<[f32; 3]> = rest.positions.iter().copied()
        .filter(|&q| Vec3::from(q).cmpge(lo - reach).all() && Vec3::from(q).cmple(hi + reach).all())
        .collect();
    let nearest = repair::shape::closest_points(&moved, &moved_tree, &around);
    for (&q, &p) in around.iter().zip(&nearest) {
        let (q, d) = (Vec3::from(q), p.distance(q.into()));
        if d < best.0 {
            best = (d, p, q);
        }
        if d <= contact {
            push += normal(&moved, moved_tree.closest_triangle(&moved.positions, &moved.indices, q).0);
        }
    }
    // Deux arêtes peuvent être plus proches que tous les sommets : se renvoyer le point d'une
    // surface à l'autre y mène.
    for _ in 0..500 {
        let p = moved_tree.closest_point(&moved.positions, &moved.indices, best.2);
        let q = rest_tree.closest_point(&rest.positions, &rest.indices, p);
        let d = p.distance(q);
        if !(d < best.0 * (1.0 - 1e-5)) {
            break;
        }
        best = (d, p, q);
    }
    let (gap, p, q) = best;
    ensure!(gap.is_finite(), "Le morceau ou le reste du modèle est vide");
    let direction = if gap > contact {
        (q - p) / gap
    } else {
        // Déjà en contact : s'enfoncer droit dans la face touchée.
        let inward = -normal(&rest, rest_tree.closest_triangle(&rest.positions, &rest.indices, q).0);
        push.try_normalize().unwrap_or(inward)
    };
    ensure!(direction.length() > 0.5, "Le sens du contact est illisible : déplacer le morceau à la main");
    Ok(Approach { gap, offset: offset + direction * (gap + depth) })
}

/// Soude le morceau déplacé au reste. Le modèle rendu est contrôlé ; s'il y a le moindre doute,
/// c'est une erreur et le modèle d'origine ne change pas.
pub fn unite(source: &Mesh, components: &Components, piece: usize, offset: Vec3, smooth: bool, analysis: Analysis<'_>) -> Result<United> {
    analysis.ensure_active()?;
    let (moved, rest) = split(source, components, piece, offset)?;
    let fixed = repair::local::unite(&rest, &moved, smooth, analysis)?;
    ensure!(
        fixed.cut_faces > 0,
        "Le morceau ne touche pas la surface du reste : utiliser « Rapprocher », ou le déplacer jusqu'à ce qu'il s'enfonce un peu"
    );
    let (mut mesh, mut report) = (fixed.mesh, fixed.report);
    if report.shells >= components.pieces.len() {
        let inspection = repair::inspect_with(&mesh, analysis);
        mesh = without_crumbs(&mesh, &inspection.components, components);
        report = repair::check_with(&mesh, analysis);
        analysis.ensure_active()?;
    }
    ensure!(
        report.local_ready() && report.nonmanifold == 0 && report.vertex_contacts == 0 && report.intersections == 0 && !report.intersections_limited,
        "La soudure laisserait des défauts ; le modèle est conservé. Essayer une autre profondeur ou une autre place"
    );
    ensure!(
        report.shells < components.pieces.len(),
        "La soudure ne rattache pas le morceau ; le modèle est conservé. Essayer une autre profondeur ou une autre place"
    );
    Ok(United { mesh, pieces: report.shells })
}

/// Retire les miettes nées de la soudure : des morceaux mille fois plus petits que le modèle, qui
/// n'y étaient pas avant. Les petits morceaux d'origine restent.
fn without_crumbs(mesh: &Mesh, after: &Components, before: &Components) -> Mesh {
    let (lo, hi) = bounds(mesh);
    let tiny = (hi - lo).length() * 1e-3;
    let is_crumb = |p: &crate::components::Piece| {
        (p.max - p.min).length() < tiny
            && !before.pieces.iter().any(|q| (q.max - q.min).length() < 2.0 * tiny && (q.min + q.max - p.min - p.max).length() < 2.0 * tiny)
    };
    after.without(mesh, |i| is_crumb(&after.pieces[i]))
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// Pavé fermé, sans sommet partagé avec les autres.
    fn cuboid(lo: [f32; 3], hi: [f32; 3]) -> Mesh {
        let mut m = Mesh {
            positions: (0..8).map(|i| std::array::from_fn(|k| if i >> k & 1 == 1 { hi[k] } else { lo[k] })).collect(),
            indices: vec![
                0, 2, 1, 1, 2, 3, 4, 5, 6, 5, 7, 6, 0, 1, 4, 1, 5, 4, 2, 6, 3, 3, 6, 7, 0, 4, 2, 2, 4, 6, 1, 3, 5, 3, 7, 5,
            ],
            ..Default::default()
        };
        m.recompute_normals();
        m
    }

    /// Un gros pavé (0..10) et un petit, à 0,5 au-dessus.
    pub(crate) fn separated() -> Mesh {
        crate::plate::combine(&cuboid([0.0; 3], [10.0; 3]), &cuboid([3.1, 4.2, 10.5], [5.3, 6.4, 13.5]))
    }

    fn components(mesh: &Mesh) -> Components {
        repair::inspect(mesh).components
    }

    #[test]
    fn the_piece_goes_to_the_nearest_point_and_sinks_by_the_depth() {
        let mesh = separated();
        let c = components(&mesh);
        assert_eq!(c.pieces.len(), 2);
        let a = approach(&mesh, &c, 1, Vec3::ZERO, 0.3).unwrap();
        assert!((a.gap - 0.5).abs() < 1e-4, "{}", a.gap);
        assert!((a.offset - Vec3::new(0.0, 0.0, -0.8)).length() < 1e-4, "{}", a.offset);
        // Depuis une place déjà décalée à la main, le décalage s'ajoute.
        let a = approach(&mesh, &c, 1, Vec3::new(1.0, 0.0, 2.0), 0.3).unwrap();
        assert!((a.gap - 2.5).abs() < 1e-4, "{}", a.gap);
        assert!((a.offset - Vec3::new(1.0, 0.0, -0.8)).length() < 1e-4, "{}", a.offset);
    }

    #[test]
    fn crossed_bars_meet_at_their_edges_even_without_a_vertex_in_between() {
        let mesh = crate::plate::combine(&cuboid([-10.0, -1.0, -1.0], [10.0, 1.0, 1.0]), &cuboid([-1.0, -9.0, 2.0], [1.0, 9.0, 4.0]));
        let c = components(&mesh);
        let a = approach(&mesh, &c, 1, Vec3::ZERO, 0.2).unwrap();
        assert!((a.gap - 1.0).abs() < 1e-3, "{}", a.gap);
        assert!((a.offset - Vec3::new(0.0, 0.0, -1.2)).length() < 1e-3, "{}", a.offset);
    }

    #[test]
    fn two_faces_that_just_touch_are_pushed_into_each_other() {
        let mesh = crate::plate::combine(&cuboid([0.0; 3], [10.0; 3]), &cuboid([3.0, 4.0, 10.0], [5.0, 6.0, 13.0]));
        let c = components(&mesh);
        let a = approach(&mesh, &c, 1, Vec3::ZERO, 0.3).unwrap();
        assert!(a.gap.abs() < 1e-4, "{}", a.gap);
        assert!((a.offset - Vec3::new(0.0, 0.0, -0.3)).length() < 1e-3, "{}", a.offset);
    }

    #[test]
    fn an_approached_piece_becomes_one_closed_solid_with_the_rest() {
        let mesh = separated();
        let c = components(&mesh);
        let a = approach(&mesh, &c, 1, Vec3::ZERO, 0.3).unwrap();
        let out = unite(&mesh, &c, 1, a.offset, false, Analysis::Quick).unwrap();
        assert_eq!(out.pieces, 1);
        let report = repair::check(&out.mesh);
        assert!(report.printable(), "{report:?}");
        assert_eq!(report.shells, 1);
        let expected = 1000.0 + 2.2 * 2.2 * 2.7;
        assert!((volume(&out.mesh) - expected).abs() < 0.01, "{}", volume(&out.mesh));
        // Le gros pavé n'a pas bougé.
        assert!(mesh.positions[..8].iter().all(|p| out.mesh.positions.contains(p)));
    }

    #[test]
    fn other_pieces_and_colors_are_kept() {
        let mut big = cuboid([0.0; 3], [10.0; 3]);
        big.colors = Some(vec![[10, 20, 30, 255]; 8]);
        let mut small = cuboid([3.1, 4.2, 10.5], [5.3, 6.4, 13.5]);
        small.colors = Some(vec![[200, 100, 50, 255]; 8]);
        let mut far = cuboid([30.0; 3], [31.0; 3]);
        far.colors = Some(vec![[1, 2, 3, 255]; 8]);
        let mesh = crate::plate::combine(&crate::plate::combine(&big, &small), &far);
        let c = components(&mesh);
        assert_eq!(c.pieces.len(), 3);
        let out = unite(&mesh, &c, 1, Vec3::new(0.0, 0.0, -0.8), false, Analysis::Quick).unwrap();
        assert_eq!(out.pieces, 2);
        let colors = out.mesh.colors.as_ref().unwrap();
        for wanted in [[10, 20, 30, 255], [200, 100, 50, 255], [1, 2, 3, 255]] {
            assert!(colors.contains(&wanted), "{wanted:?}");
        }
        assert!(far.positions.iter().all(|p| out.mesh.positions.contains(p)));
    }

    #[test]
    fn a_piece_that_does_not_touch_is_refused_clearly() {
        let mesh = separated();
        let c = components(&mesh);
        for offset in [Vec3::ZERO, Vec3::new(0.0, 0.0, -5.0)] {
            // Trop loin, puis entièrement avalé : rien à souder dans les deux cas.
            let error = unite(&mesh, &c, 1, offset, false, Analysis::Quick).err().expect("refus").to_string();
            assert!(error.contains("ne touche pas"), "{error}");
        }
    }

    #[test]
    fn a_damaged_model_must_be_repaired_first() {
        let mut mesh = separated();
        mesh.indices.drain(..3);
        mesh.parts.clear();
        let c = components(&mesh);
        let error = unite(&mesh, &c, 1, Vec3::new(0.0, 0.0, -0.8), false, Analysis::Quick).err().expect("refus").to_string();
        assert!(error.contains("éparer"), "{error}");
    }

    #[test]
    fn a_hollow_and_a_single_piece_have_nothing_to_unite() {
        let mut hollow = cuboid([2.0; 3], [8.0; 3]);
        hollow.flip_winding();
        let mesh = crate::plate::combine(&cuboid([0.0; 3], [10.0; 3]), &hollow);
        let c = components(&mesh);
        let error = approach(&mesh, &c, 1, Vec3::ZERO, 0.3).err().expect("refus").to_string();
        assert!(error.contains("creux"), "{error}");
        assert!(unite(&mesh, &c, 1, Vec3::new(0.0, 0.0, 2.5), false, Analysis::Quick).is_err());
        let one = cuboid([0.0; 3], [10.0; 3]);
        assert!(approach(&one, &components(&one), 0, Vec3::ZERO, 0.3).is_err());
    }

    #[test]
    fn crumbs_born_from_the_union_go_and_small_original_pieces_stay() {
        let small = cuboid([20.0; 3], [20.01; 3]);
        let source = crate::plate::combine(&separated(), &small);
        let crumb = cuboid([3.0, 4.0, 10.2], [3.001, 4.001, 10.201]);
        let welded = crate::plate::combine(&crate::plate::combine(&cuboid([0.0; 3], [10.0; 3]), &crumb), &small);
        let out = without_crumbs(&welded, &components(&welded), &components(&source));
        assert_eq!(components(&out).pieces.len(), 2);
        assert!(small.positions.iter().all(|p| out.positions.contains(p)));
        assert!(!out.positions.contains(&crumb.positions[0]));
    }

    #[test]
    fn a_cancelled_union_changes_nothing() {
        let mesh = separated();
        let c = components(&mesh);
        let progress = repair::Progress::default();
        progress.cancel();
        assert!(unite(&mesh, &c, 1, Vec3::new(0.0, 0.0, -0.8), false, Analysis::Complete(&progress)).is_err());
    }
}
