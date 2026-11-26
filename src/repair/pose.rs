//! La pose de calcul d'une réparation : quarts de tour seulement, qui n'arrondissent aucune
//! coordonnée. Elle se déduit de la forme seule, si bien qu'un objet tourné de quarts de tour
//! revient dans la même pose, à l'exact, et que la suite ne voit plus les axes du fichier.
//!
//! Une rotation d'un autre angle ne revient pas à la même pose : les coordonnées n'y sont pas les
//! mêmes nombres, et rien ne garantit alors un résultat identique.

use crate::mesh::Mesh;
use std::borrow::Cow;

/// Pour chaque axe de la pose : l'axe du fichier d'où il vient et son signe.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Pose {
    axes: [usize; 3],
    negated: [bool; 3],
}

/// Ce qui distingue un axe d'un autre, sans dépendre de son nom ni de son sens.
struct Spread {
    extent: f64,
    /// Somme des carrés depuis le centre de la boîte, sur les coins de faces.
    second: f64,
    /// Somme depuis le centre de la boîte, sur les coins de faces : elle change de signe avec l'axe.
    first: f64,
}

impl Pose {
    /// Le demi-tour autour du dernier axe : mêmes faces, mais une grille calée sur le coin du modèle
    /// tombe autrement sur elles.
    pub(super) fn half_turn() -> Self {
        Self { axes: [0, 1, 2], negated: [true, true, false] }
    }

    pub(super) fn of(mesh: &Mesh) -> Self {
        let spreads = [0, 1, 2].map(|axis| spread(mesh, axis));
        let mut axes = [0, 1, 2];
        // Du plus long au plus court. Le tri est stable : à égalité parfaite, l'ordre du fichier.
        axes.sort_by(|&a, &b| {
            spreads[b].extent.total_cmp(&spreads[a].extent).then(spreads[b].second.total_cmp(&spreads[a].second))
        });
        let [first, second, _] = axes.map(|axis| spreads[axis].first < 0.0);
        let mut pose = Self { axes, negated: [first, second, false] };
        // Le troisième signe est imposé : un miroir retournerait l'objet au lieu de le tourner.
        pose.negated[2] = pose.is_mirror();
        pose
    }

    fn is_mirror(self) -> bool {
        let [a, b, c] = self.axes;
        let odd_order = !matches!((a, b, c), (0, 1, 2) | (1, 2, 0) | (2, 0, 1));
        odd_order ^ self.negated[0] ^ self.negated[1] ^ self.negated[2]
    }

    /// Le modèle dans cette pose. Un zéro négatif y devient un zéro : c'est le même nombre, mais pas
    /// les mêmes bits, et un quart de tour en fait apparaître.
    pub(super) fn apply<'a>(self, mesh: &'a Mesh) -> Cow<'a, Mesh> {
        let identity = self.axes == [0, 1, 2] && self.negated == [false; 3];
        if identity && !mesh.positions.iter().flatten().any(|c| *c == 0.0 && c.is_sign_negative()) {
            return Cow::Borrowed(mesh);
        }
        let mut posed = mesh.clone();
        let turn = |v: &[f32; 3]| [0, 1, 2].map(|k| {
            let c = v[self.axes[k]];
            (if self.negated[k] { -c } else { c }) + 0.0
        });
        posed.positions.iter_mut().for_each(|v| *v = turn(v));
        posed.normals.iter_mut().for_each(|v| *v = turn(v));
        Cow::Owned(posed)
    }

    /// Ramène un résultat dans les axes du fichier.
    pub(super) fn undo(self, mesh: &mut Mesh) {
        let back = |v: &[f32; 3]| {
            let mut out = [0.0; 3];
            for k in 0..3 {
                out[self.axes[k]] = if self.negated[k] { -v[k] } else { v[k] };
            }
            out
        };
        mesh.positions.iter_mut().for_each(|v| *v = back(v));
        mesh.normals.iter_mut().for_each(|v| *v = back(v));
    }
}

/// En f64, où chaque différence à un centre tombe juste : retourner l'axe donne les mêmes nombres
/// de signe opposé, sans le moindre arrondi qui trancherait autrement.
fn spread(mesh: &Mesh, axis: usize) -> Spread {
    let (mut low, mut high) = (f64::INFINITY, f64::NEG_INFINITY);
    for &i in &mesh.indices {
        let c = f64::from(mesh.positions[i as usize][axis]);
        low = low.min(c);
        high = high.max(c);
    }
    let center = (low + high) * 0.5;
    let (mut first, mut second) = (0.0, 0.0);
    for &i in &mesh.indices {
        let d = f64::from(mesh.positions[i as usize][axis]) - center;
        first += d;
        second += d * d;
    }
    Spread { extent: high - low, second, first }
}

#[cfg(test)]
pub(in crate::repair) mod tests {
    use super::*;

    /// Les 24 rotations d'un quart de tour, en axes et signes.
    pub(in crate::repair) fn quarter_turns() -> Vec<([usize; 3], [bool; 3])> {
        let mut out = Vec::new();
        for axes in [[0, 1, 2], [0, 2, 1], [1, 0, 2], [1, 2, 0], [2, 0, 1], [2, 1, 0]] {
            for bits in 0..8 {
                let negated = [bits & 1 != 0, bits & 2 != 0, bits & 4 != 0];
                if !(Pose { axes, negated }).is_mirror() {
                    out.push((axes, negated));
                }
            }
        }
        out
    }

    pub(in crate::repair) fn turned(mesh: &Mesh, axes: [usize; 3], negated: [bool; 3]) -> Mesh {
        let mut out = mesh.clone();
        let turn = |v: &[f32; 3]| [0, 1, 2].map(|k| if negated[k] { -v[axes[k]] } else { v[axes[k]] });
        out.positions.iter_mut().for_each(|v| *v = turn(v));
        out.normals.iter_mut().for_each(|v| *v = turn(v));
        out
    }

    /// Une forme sans aucune symétrie, en nombres qui n'ont rien de rond.
    fn lopsided() -> Mesh {
        let mut mesh = Mesh {
            positions: vec![[0.1, 0.2, 0.3], [7.7, 0.25, 0.31], [0.13, 3.3, 0.37], [0.17, 0.29, 1.9], [5.1, 2.3, 0.7]],
            indices: vec![0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3, 1, 4, 2],
            ..Default::default()
        };
        mesh.recompute_normals();
        mesh
    }

    #[test]
    fn every_quarter_turn_of_a_shape_lands_on_the_same_numbers() {
        let source = lopsided();
        let expected = Pose::of(&source).apply(&source).into_owned();
        let turns = quarter_turns();
        assert_eq!(turns.len(), 24);
        for (axes, negated) in turns {
            let copy = turned(&source, axes, negated);
            let posed = Pose::of(&copy).apply(&copy).into_owned();
            assert_eq!(posed.positions, expected.positions, "{axes:?} {negated:?}");
            assert_eq!(posed.normals, expected.normals, "{axes:?} {negated:?}");
            assert_eq!(posed.indices, expected.indices);
        }
    }

    #[test]
    fn undoing_the_pose_gives_back_the_exact_numbers() {
        let source = lopsided();
        for (axes, negated) in quarter_turns() {
            let copy = turned(&source, axes, negated);
            let pose = Pose::of(&copy);
            let mut back = pose.apply(&copy).into_owned();
            pose.undo(&mut back);
            assert_eq!(back.positions, copy.positions, "{axes:?} {negated:?}");
            assert_eq!(back.normals, copy.normals, "{axes:?} {negated:?}");
        }
    }

    #[test]
    fn the_pose_turns_the_object_without_mirroring_it() {
        let source = lopsided();
        let volume = source.stats().volume;
        for (axes, negated) in quarter_turns() {
            let copy = turned(&source, axes, negated);
            assert!((copy.stats().volume - volume).abs() < 1e-3, "{axes:?} {negated:?}");
            let posed = Pose::of(&copy).apply(&copy).into_owned();
            assert!((posed.stats().volume - volume).abs() < 1e-3, "{axes:?} {negated:?}");
        }
    }

    #[test]
    fn the_half_turn_is_a_rotation_that_comes_back_exactly() {
        let source = lopsided();
        let turn = Pose::half_turn();
        assert!(!turn.is_mirror());
        let mut back = turn.apply(&source).into_owned();
        assert_ne!(back.positions, source.positions);
        turn.undo(&mut back);
        assert_eq!(back.positions, source.positions);
        assert_eq!(back.normals, source.normals);
    }

    #[test]
    fn a_negative_zero_is_not_another_number() {
        let mut source = lopsided();
        source.positions[0][1] = 0.0;
        let expected = Pose::of(&source).apply(&source).into_owned();
        source.positions[0][1] = -0.0;
        let posed = Pose::of(&source).apply(&source).into_owned();
        let bits = |m: &Mesh| m.positions.iter().flatten().map(|c| c.to_bits()).collect::<Vec<_>>();
        assert_eq!(bits(&posed), bits(&expected));
    }
}
