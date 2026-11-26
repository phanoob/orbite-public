//! Un seul parcours de réparation, appliqué seulement après ses contrôles.
//!
//! Le parcours va du moins cher et du plus sûr au plus lourd. Chaque étape part du meilleur modèle
//! contrôlé jusque-là, et son résultat n'est gardé que si le contrôle complet améliore le bilan :
//! une étape ratée ne coûte que son temps. Toutes les étapes se calculent dans une pose qui ne doit
//! rien aux axes du fichier (`pose.rs`), défaite à la fin.
//!
//! 1. **Nettoyage** : soudure, faces plates et doublons, trous bouchés. Rapide et sans toucher à la
//!    forme ; en premier parce que la découpe et la chirurgie ont besoin de raccords propres. Gardé
//!    aussi quand il ferme la surface en révélant des croisements, puisque la découpe les traite.
//!    Si ses bouchages créent un défaut, il est refait sans eux : les trous vont à la chirurgie.
//! 2. **Découpe locale des croisements** : retaille seulement les faces qui se croisent. Elle exige
//!    des arêtes à deux faces (les raccords sont repris juste avant si besoin), et passe avant la
//!    chirurgie, qui retirerait bien plus de surface.
//! 3. **Fragments** : les morceaux minuscules que la découpe a pu détacher, si leur retrait est
//!    demandé ; un nettoyage léger, donc tout de suite.
//! 4. **Contacts** : deux volumes qui se touchent par une arête ou un sommet sont écartés sans rien
//!    retirer ; moins invasif que la chirurgie, qui reboucherait ces raccords.
//! 5. **Chirurgie** : retire le voisinage de chaque défaut restant et rebouche. Elle touche la forme,
//!    mais seulement là où il reste un défaut. À partir d'ici, un modèle déjà prêt à imprimer n'est
//!    plus touché : une face très allongée laissée par la découpe ne gêne pas l'impression, et la
//!    retirer avec son voisinage coûterait de la forme (sur un modèle à grandes faces, des pièces
//!    entières) pour un défaut que le trancheur ne voit pas.
//! 6. **Tours raccords + découpe** : sur des pièces fines et serrées, un bouchage de la chirurgie peut
//!    croiser une voisine ; on refait les raccords et on recoupe, au plus quatre fois.
//! 7. **Reconstruction volumique** : par zones (deux essais, le second après un demi-tour), puis sur
//!    toute la grille. Elle retrace la surface, donc ne sert que si le modèle n'est toujours pas
//!    prêt. Si elle échoue après une découpe
//!    restée partielle, elle repart du modèle d'avant la découpe.
//! 8. **Enveloppe** : repart du fichier lui-même, depuis le dehors. La plus lourde et celle qui perd
//!    le plus (ouvertures et creux étroits fermés), donc en dernier recours.
//! 9. **Sommets en double** : une fusion sans effet sur la forme, une fois le modèle prêt.
//! 10. **Écart de forme** : mesuré une seule fois, sur le résultat gardé.
//!
//! Toute étape qui touche la forme (chirurgie, reconstructions) se mesure au fichier reçu, avec
//! un seul écart toléré (`shape::Reference`) : mesurées chacune à l'étape d'avant, leurs écarts
//! s'additionneraient.
//!
//! Sous `ORBITE_TEMPS=1`, `orbite --repair-all` affiche le temps passé dans chaque étape.

use super::analysis::timing::span;
use super::pose::Pose;
use super::shape::Reference;
use super::surgery::Scope;
use super::{Analysis, Report};
use crate::mesh::Mesh;
use anyhow::{Result, ensure};
use std::borrow::Cow;

/// Chaque tour doit améliorer le bilan ; le nombre de tours borne seulement le temps de calcul.
const SEAM_AND_CUT_ROUNDS: usize = 4;

pub struct Fixed {
    pub mesh: Mesh,
    pub report: Report,
    pub steps: Vec<String>,
    /// Écart mesuré entre la surface d'origine et le résultat, pesé par l'aire.
    pub shape: super::shape::Deviation,
    /// Étapes tentées sans résultat et pourquoi, pour ne rien cacher d'un résultat partiel.
    pub refused: Vec<String>,
}

impl Fixed {
    /// À dire tel quel : un total de défauts qui baisse ne fait pas d'un modèle cassé une réparation.
    pub fn verdict(&self, before: Report, remove_small: bool) -> String {
        if self.report.printable() {
            // Valide ne veut pas dire fidèle : un grand bouchage ou une reconstruction se disent.
            return match self.shape.caution() {
                Some(caution) => format!("Prêt à imprimer. {caution}"),
                None => "Prêt à imprimer.".to_owned(),
            };
        }
        format!(
            "Non récupéré : Orbite ne sait pas rendre ce modèle imprimable, il reste {} défauts sur {} au départ.",
            self.report.remaining(remove_small),
            before.remaining(remove_small)
        )
    }
}

/// `before` vient du contrôle du Mesh exact, jamais d'un autre modèle.
pub fn repair(
    source: &Mesh,
    before: Report,
    remove_small: bool,
    unit_mm: f32,
    analysis: Analysis<'_>,
) -> Result<Fixed> {
    // Tous les calculs se font dans une pose qui ne doit rien aux axes du fichier : le même objet
    // tourné de quarts de tour donne le même résultat, face pour face.
    let t = span("pose");
    let pose = Pose::of(source);
    let posed = pose.apply(source);
    drop(t);
    let mut fixed = repair_using(&posed, before, remove_small, unit_mm, analysis)?;
    pose.undo(&mut fixed.mesh);
    Ok(fixed)
}

/// Garde le candidat seulement s'il améliore le bilan contrôlé.
fn accept<'a>(
    mesh: &mut Cow<'a, Mesh>,
    report: &mut Report,
    candidate: Mesh,
    checked: Report,
    remove_small: bool,
) -> bool {
    // Un modèle vide n'a aucun défaut : ne jamais le prendre pour une réparation.
    if !candidate.indices.is_empty() && checked.improves(*report, remove_small) {
        *mesh = Cow::Owned(candidate);
        *report = checked;
        true
    } else {
        false
    }
}

/// Un nettoyage qui ferme la surface est gardé même s'il fait monter le nombre de croisements,
/// pourvu que ses nouvelles faces restent plaquées contre la surface d'origine : une feuille plate
/// refermée par son double, un panneau dans sa rainure. Ces croisements étaient déjà là, cachés par
/// le trou, et la découpe locale qui suit les traite. Une face qui traverse le vide (le bord
/// déchiré d'un scan bouché d'un grand pan plat) invente au contraire de la forme et ses
/// croisements : ce nettoyage-là reste jugé sur le seul total des défauts. Les autres défauts
/// doivent baisser ; le bilan final reste comparé au fichier d'origine.
fn prepares_the_cut(before: Report, after: Report, remove_small: bool, source: &Mesh, cleaned: &Mesh) -> bool {
    let others = |r: Report| r.remaining(remove_small).saturating_sub(r.intersections);
    !before.intersections_limited
        && !after.intersections_limited
        && !before.local_ready()
        && after.local_ready()
        && after.intersections > 0
        && others(after) < others(before)
        && new_faces_stay_on(source, cleaned)
}

/// Vrai si chaque face ajoutée par le nettoyage reste à moins d'un millième de la taille du
/// modèle de la surface d'origine, en son centre comme au milieu de ses côtés.
fn new_faces_stay_on(source: &Mesh, cleaned: &Mesh) -> bool {
    use glam::Vec3;
    let key = |m: &Mesh, t: &[u32]| {
        let mut k = [0u32; 9];
        let mut p: Vec<[u32; 3]> = t.iter().map(|&v| m.positions[v as usize].map(f32::to_bits)).collect();
        p.sort_unstable();
        for (i, q) in p.iter().enumerate() {
            k[i * 3..i * 3 + 3].copy_from_slice(q);
        }
        k
    };
    let known: std::collections::HashSet<[u32; 9]> = source.indices.chunks_exact(3).map(|t| key(source, t)).collect();
    let (lo, hi) = source.positions.iter().fold((Vec3::splat(f32::MAX), Vec3::splat(f32::MIN)), |(lo, hi), p| {
        (lo.min(Vec3::from(*p)), hi.max(Vec3::from(*p)))
    });
    let reach = (hi - lo).length() * 1e-3;
    let tree = crate::bvh::Bvh::build(&source.positions, &source.indices);
    cleaned.indices.chunks_exact(3).filter(|t| !known.contains(&key(cleaned, t))).all(|t| {
        let p = t.iter().map(|&v| Vec3::from(cleaned.positions[v as usize])).collect::<Vec<_>>();
        [(p[0] + p[1] + p[2]) / 3.0, (p[0] + p[1]) / 2.0, (p[1] + p[2]) / 2.0, (p[2] + p[0]) / 2.0]
            .iter()
            .all(|&q| tree.closest_point(&source.positions, &source.indices, q).distance(q) <= reach)
    })
}

/// Une réparation en cours : le meilleur modèle contrôlé jusqu'ici, et ce qu'on en dira.
struct Run<'a> {
    /// Le modèle reçu, dans la pose de calcul.
    source: &'a Mesh,
    /// Son bilan avant toute réparation.
    before: Report,
    /// La forme du fichier reçu, à laquelle se mesure toute étape qui la touche.
    reference: Reference<'a>,
    mesh: Cow<'a, Mesh>,
    report: Report,
    remove_small: bool,
    unit_mm: f32,
    analysis: Analysis<'a>,
    steps: Vec<String>,
    /// Raisons des étapes sans résultat, dans l'ordre.
    refused: Vec<String>,
    last_error: Option<anyhow::Error>,
    /// Le modèle juste avant une découpe restée partielle, pour la reconstruction, avec le nombre d'étapes annoncées à ce moment-là.
    before_cut: Option<(Cow<'a, Mesh>, Report, usize)>,
}

impl<'a> Run<'a> {
    fn accept(&mut self, candidate: Mesh, checked: Report) -> bool {
        accept(&mut self.mesh, &mut self.report, candidate, checked, self.remove_small)
    }

    fn check_and_accept(&mut self, candidate: Mesh) -> bool {
        let checked = super::check_with(&candidate, self.analysis);
        self.accept(candidate, checked)
    }

    /// Une étape sans résultat : sa raison reste au bilan. Une annulation, elle, arrête tout.
    fn refuse(&mut self, error: anyhow::Error) -> Result<()> {
        self.analysis.ensure_active()?;
        self.refused.push(error.to_string());
        self.last_error = Some(error);
        Ok(())
    }

    /// Le nettoyage standard (soudure, faces plates et doublons, trous bouchés, morceaux minuscules
    /// si demandé), gardé seulement s'il améliore le bilan.
    fn clean(&mut self) -> Result<Option<super::Repaired>> {
        let (next, done) = super::repair_with_analysis(&self.mesh, true, self.remove_small, false, self.analysis);
        self.analysis.ensure_active()?;
        Ok(self.check_and_accept(next).then_some(done))
    }

    /// Une reconstruction réussie, annoncée avec ce qu'elle a retracé.
    fn accept_rebuilt(&mut self, done: super::volume::Rebuilt) {
        let unit = f64::from(self.unit_mm);
        let (step, projected, closed, retraced) = (done.step, done.projected, done.closed_openings, done.retraced);
        if !self.accept(done.mesh, done.report) {
            return;
        }
        let stairs = if projected { "" } else { ", surface en escaliers" };
        self.steps.push(match (closed, retraced) {
            (_, Some(share)) => format!("réparation par zones au pas de {:.2} mm ({:.0} % de la surface retracée, le reste inchangé)", step * unit, share * 100.0),
            (Some(radius), _) => format!(
                "reconstruction par l'extérieur au pas de {:.2} mm (toute la surface retracée, intérieur rempli, ouvertures et creux de moins de {:.1} mm de large fermés{stairs})",
                step * unit,
                2.0 * radius * unit
            ),
            _ => format!("reconstruction volumique au pas de {:.2} mm (toute la surface retracée, détails plus fins que le pas perdus{stairs})", step * unit),
        });
    }

    /// 1. Nettoyage : seulement si le contrôle a vu un défaut qu'il sait traiter.
    fn first_cleaning(&mut self) -> Result<()> {
        let r = self.report;
        if r.open_edges > 0
            || r.nonmanifold > 0
            || r.flipped > 0
            || r.degenerate > 0
            || r.duplicate_faces > 0
            || r.duplicate_vertices > 0
            || (self.remove_small && (r.small_shells > 0 || r.attached_shells > 0))
        {
            self.analysis.phase("Nettoyage du maillage");
            let _t = span("nettoyage");
            let (next, done) = super::repair_with_analysis(&self.mesh, true, self.remove_small, false, self.analysis);
            self.analysis.ensure_active()?;
            let checked = super::check_with(&next, self.analysis);
            let opens_the_cut = prepares_the_cut(self.report, checked, self.remove_small, &self.mesh, &next);
            let added = done.faces_added;
            let kept = if opens_the_cut && !next.indices.is_empty() {
                self.mesh = Cow::Owned(next);
                self.report = checked;
                Some(done)
            } else if self.accept(next, checked) {
                Some(done)
            } else if added > 0 {
                // Un bouchage a créé un défaut (une face qui traverse une autre pièce, une arête à
                // trois faces) : garder le reste du nettoyage et laisser ces trous à la chirurgie,
                // qui élargit le retrait jusqu'à un bouchage propre et se mesure à la forme.
                let (open, done) = super::repair_without_filling(&self.mesh, self.remove_small, self.analysis);
                self.analysis.ensure_active()?;
                self.check_and_accept(open).then_some(done)
            } else {
                None
            };
            if let Some(done) = kept {
                self.steps.push(format!("nettoyage : {}", done.summary()));
            }
        }
        Ok(())
    }

    /// 2. Découpe locale des croisements, précédée si besoin d'une reprise des raccords.
    fn cut_crossings(&mut self) -> Result<()> {
        // Une seule arête à trois faces bloque toute la découpe : refaire d'abord les raccords, sans
        // chercher à éviter les croisements, puisque la découpe les traite juste après.
        let mut sealed = None;
        if self.report.intersections > 0 && !self.report.local_ready() {
            self.analysis.phase("Réparation des raccords avant la découpe");
            let _t = span("raccords avant découpe");
            match super::surgery::repair(&self.mesh, self.reference, self.remove_small, Scope::Seams, self.analysis) {
                Ok(done) => {
                    let checked = super::check_with(&done.mesh, self.analysis);
                    if checked.local_ready() {
                        sealed = Some((done, checked));
                    }
                }
                Err(error) => self.refuse(error)?,
            }
        }
        if self.report.intersections == 0 {
            return Ok(());
        }
        self.analysis.phase("Correction locale des contacts et croisements");
        let _t = span("découpe locale");
        let (start, known) = sealed.as_ref().map_or((self.mesh.as_ref(), self.report), |(done, checked)| (&done.mesh, *checked));
        match super::local::repair_for_print(start, known, self.analysis, self.remove_small) {
            Ok(fixed) if fixed.report.cut_improves(self.report, self.remove_small) => {
                let steps = self.steps.len();
                if let Some((done, _)) = &sealed {
                    self.steps.push(format!("raccords refaits : {} faces retirées, {} ajoutées", done.erased, done.added));
                }
                let previous = std::mem::replace(&mut self.mesh, Cow::Owned(fixed.mesh));
                if fixed.report.remaining(self.remove_small) > 0 {
                    self.before_cut = Some((previous, self.report, steps));
                }
                self.report = fixed.report;
                self.steps.push(format!("découpe locale : {} faces traitées", fixed.cut_faces));
            }
            Ok(_) => {}
            Err(error) => self.refuse(error)?,
        }
        Ok(())
    }

    /// 3. Les petits morceaux que la découpe a pu détacher, si leur retrait est demandé.
    fn remove_fragments(&mut self) -> Result<()> {
        if self.remove_small && (self.report.small_shells > 0 || self.report.attached_shells > 0) {
            self.analysis.phase("Nettoyage des petits fragments résiduels");
            let _t = span("fragments");
            if let Some(done) = self.clean()? {
                self.steps.push(format!("fragments : {}", done.summary()));
            }
        }
        Ok(())
    }

    /// 4. Deux volumes qui se touchent par une arête ou un sommet : les écarter sans rien retirer.
    fn separate_contacts(&mut self) {
        if self.report.nonmanifold > 0 || self.report.vertex_contacts > 0 {
            self.analysis.phase("Séparation des contacts restants");
            let _t = span("contacts");
            // Garder le meilleur maillage jusqu'au contrôle du candidat.
            let (next, separated) = super::contacts::separate_checked(self.mesh.as_ref().clone(), self.report, self.analysis, None);
            if let Some(checked) = separated.checked {
                if self.accept(next, checked) {
                    self.steps.push(format!("{} arêtes et {} contacts par sommet séparés", separated.edges, separated.vertices));
                }
            }
        }
    }

    /// 5. Chirurgie : même parcours quelle que soit la cause, retirer le voisinage du défaut et reboucher.
    fn surgery(&mut self) -> Result<()> {
        if self.report.printable() {
            return Ok(());
        }
        let _t = span("chirurgie");
        match super::surgery::repair(&self.mesh, self.reference, self.remove_small, Scope::All, self.analysis) {
            Ok(done) => {
                let summary = format!("chirurgie locale : {} faces retirées, {} ajoutées en {} passes", done.erased, done.added, done.rounds);
                if self.check_and_accept(done.mesh) {
                    self.steps.push(summary);
                }
            }
            Err(error) => self.refuse(error)?,
        }
        Ok(())
    }

    /// 6. Sur des pièces fines et serrées, un bouchage peut croiser une pièce voisine, et élargir le
    /// retrait ne fait qu'empirer : refaire seulement les raccords et confier les croisements à la découpe.
    fn seam_and_cut_rounds(&mut self) -> Result<()> {
        for _ in 0..SEAM_AND_CUT_ROUNDS {
            if self.report.printable() || self.report.intersections_limited {
                break;
            }
            self.analysis.phase("Raccords puis découpe des croisements restants");
            let _t = span("tours raccords+découpe");
            let sealed = match super::surgery::repair(&self.mesh, self.reference, self.remove_small, Scope::Seams, self.analysis) {
                Ok(done) => done,
                Err(error) => {
                    self.refuse(error)?;
                    break;
                }
            };
            let checked = super::check_with(&sealed.mesh, self.analysis);
            if !checked.local_ready() {
                break;
            }
            let summary = format!("raccords refaits : {} faces retirées, {} ajoutées", sealed.erased, sealed.added);
            if checked.intersections == 0 {
                // Rien de retiré : ce tour n'a fait que fusionner des sommets, sans étape à annoncer.
                if self.accept(sealed.mesh, checked) && sealed.erased > 0 {
                    self.steps.push(summary);
                }
                break;
            }
            match super::local::repair_for_print(&sealed.mesh, checked, self.analysis, self.remove_small) {
                Ok(fixed) if fixed.report.cut_improves(self.report, self.remove_small) => {
                    self.steps.push(format!("{summary} ; découpe locale : {} faces traitées", fixed.cut_faces));
                    self.mesh = Cow::Owned(fixed.mesh);
                    self.report = fixed.report;
                    self.before_cut = None;
                }
                Ok(_) => break,
                Err(error) => {
                    self.refuse(error)?;
                    break;
                }
            }
        }
        Ok(())
    }

    /// 7. Reconstruction volumique : le volume reconstruit est valide par construction, mais une partie
    /// ou toute la surface est retracée. Elle n'est gardée que si l'écart mesuré reste de l'ordre du pas.
    fn rebuild_volume(&mut self) -> Result<()> {
        if self.report.printable() {
            return Ok(());
        }
        self.analysis.phase("Reconstruction volumique");
        let _t = span("reconstruction volumique");
        match super::volume::rebuild_for_print(&self.mesh, self.reference, self.remove_small, self.unit_mm, self.analysis) {
            Ok(done) => self.accept_rebuilt(done),
            Err(error) => self.refuse(error)?,
        }
        // Une découpe restée partielle laisse parfois des raccords que les zones ne savent pas
        // reprendre : repartir du modèle d'avant la découpe plutôt que tout retracer par l'enveloppe.
        if !self.report.printable() {
            if let Some((mesh, _, steps)) = self.before_cut.take() {
                match super::volume::rebuild_for_print(&mesh, self.reference, self.remove_small, self.unit_mm, self.analysis) {
                    Ok(done) => {
                        // La découpe et ce qui l'a suivi ne sont plus dans le résultat : ne plus les annoncer
                        let kept = self.steps.len();
                        self.accept_rebuilt(done);
                        if self.steps.len() > kept {
                            let rebuilt = self.steps.pop();
                            self.steps.truncate(steps);
                            self.steps.extend(rebuilt);
                        }
                    }
                    Err(error) => self.refuse(error)?,
                }
            }
        }
        Ok(())
    }

    /// 8. Enveloppe : rien n'a su dire où est la matière, repartir du fichier lui-même, depuis le dehors.
    fn rebuild_envelope(&mut self) -> Result<()> {
        if self.report.printable() {
            return Ok(());
        }
        self.analysis.phase("Reconstruction par l'extérieur");
        let _t = span("enveloppe");
        match super::envelope::rebuild(self.source, self.remove_small, self.unit_mm, self.analysis) {
            Ok(done) => self.accept_rebuilt(done),
            Err(error) => self.refuse(error)?,
        }
        Ok(())
    }

    /// 9. Les bouchages dédoublent parfois un sommet de leur bord ; le fusionner ne change rien à la forme.
    fn merge_duplicate_vertices(&mut self) -> Result<()> {
        if self.report.printable() && self.report.duplicate_vertices > 0 {
            let _t = span("sommets en double");
            self.clean()?;
        }
        Ok(())
    }

    /// 10. Le meilleur résultat contrôlé et son écart à la forme d'origine.
    fn finish(self) -> Result<Fixed> {
        self.analysis.ensure_active()?;
        if self.before.remaining(self.remove_small) > 0 && !self.report.improves(self.before, self.remove_small) {
            return Err(self.last_error.unwrap_or_else(|| anyhow::anyhow!("Aucune amélioration vérifiée ; le modèle est conservé")));
        }
        // Le résultat partiel le moins défectueux est conservé même si une étape
        // ultérieure échoue. L'annulation, elle, conserve toujours le modèle initial.
        self.analysis.phase("Mesure de l'écart de forme");
        let t = span("écart de forme");
        let shape = super::shape::change(self.source, &self.mesh);
        drop(t);
        self.analysis.phase("Réparation terminée");
        Ok(Fixed {
            mesh: self.mesh.into_owned(),
            report: self.report,
            steps: self.steps,
            shape,
            refused: self.refused,
        })
    }
}

/// Le parcours décrit en tête du fichier. Chaque étape ne part que du meilleur modèle contrôlé.
fn repair_using(
    source: &Mesh,
    before: Report,
    remove_small: bool,
    unit_mm: f32,
    analysis: Analysis<'_>,
) -> Result<Fixed> {
    analysis.ensure_active()?;
    ensure!(
        !before.intersections_limited,
        "Lancer l'analyse complète avant de réparer les croisements"
    );
    let mut run = Run {
        source,
        before,
        reference: Reference::of(source),
        mesh: Cow::Borrowed(source),
        report: before,
        remove_small,
        unit_mm,
        analysis,
        steps: Vec::new(),
        refused: Vec::new(),
        last_error: None,
        before_cut: None,
    };
    run.first_cleaning()?;
    run.cut_crossings()?;
    run.remove_fragments()?;
    run.separate_contacts();
    run.surgery()?;
    run.seam_and_cut_rounds()?;
    run.rebuild_volume()?;
    run.rebuild_envelope()?;
    run.merge_duplicate_vertices()?;
    run.finish()
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Vec3;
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

    /// Un run tout juste commencé, sur `mesh` tel quel.
    fn start(mesh: &Mesh) -> Run<'_> {
        let report = super::super::check(mesh);
        Run {
            source: mesh,
            before: report,
            reference: Reference::of(mesh),
            mesh: Cow::Borrowed(mesh),
            report,
            remove_small: false,
            unit_mm: 1.0,
            analysis: Analysis::Quick,
            steps: Vec::new(),
            refused: Vec::new(),
            last_error: None,
            before_cut: None,
        }
    }

    #[test]
    fn a_cap_that_crosses_another_piece_leaves_its_hole_and_keeps_the_rest_of_the_cleaning() {
        // Une boîte sans couvercle, une pointe qui sort par l'ouverture, et quatre faces en double.
        let mut mesh = Mesh {
            positions: [[0., 0., 0.], [10., 0., 0.], [0., 10., 0.], [10., 10., 0.], [0., 0., 10.], [10., 0., 10.], [0., 10., 10.], [10., 10., 10.]].to_vec(),
            indices: vec![0, 2, 3, 0, 3, 1, 0, 1, 5, 0, 5, 4, 2, 6, 7, 2, 7, 3, 0, 4, 6, 0, 6, 2, 1, 3, 7, 1, 7, 5],
            ..Default::default()
        };
        mesh.indices.extend_from_slice(&mesh.indices.clone()[..12]);
        let spike = Mesh {
            positions: [[3., 3., 5.], [7., 3., 5.], [5., 7., 5.], [5., 5., 15.]].to_vec(),
            indices: vec![0, 2, 1, 0, 1, 3, 1, 2, 3, 2, 0, 3],
            ..Default::default()
        };
        let base = mesh.positions.len() as u32;
        mesh.positions.extend(spike.positions);
        mesh.indices.extend(spike.indices.iter().map(|v| v + base));
        mesh.recompute_normals();
        let mut run = start(&mesh);
        assert!(run.report.open_edges > 0 && run.report.duplicate_faces > 0 && run.report.intersections == 0, "{:?}", run.report);
        run.first_cleaning().unwrap();
        // Le couvercle bouché traverserait la pointe : les doublons partent, le trou reste à la chirurgie.
        assert_eq!(run.report.duplicate_faces, 0, "{:?}", run.report);
        assert_eq!(run.report.intersections, 0, "{:?}", run.report);
        assert!(run.report.open_edges > 0, "{:?}", run.report);
    }

    #[test]
    fn useful_cleanup_survives_an_unrepairable_surface() {
        // Ruban de Möbius : surface non orientable, avec doublons supprimables.
        let mut mesh = Mesh::default();
        const N: usize = 12;
        for i in 0..N {
            let a = i as f32 * std::f32::consts::TAU / N as f32;
            for width in [-0.4, 0.4] {
                let r = 2. + width * (a * 0.5).cos();
                mesh.positions
                    .push([r * a.cos(), r * a.sin(), width * (a * 0.5).sin()]);
            }
        }
        for i in 0..N {
            let (a, b) = ((2 * i) as u32, (2 * i + 1) as u32);
            let (c, d) = if i + 1 == N {
                (1, 0)
            } else {
                ((2 * i + 2) as u32, (2 * i + 3) as u32)
            };
            mesh.indices.extend([a, c, b, b, c, d]);
        }
        for _ in 0..40 {
            mesh.indices.extend([0, 2, 1]);
        }
        mesh.recompute_normals();
        let source = mesh.clone();
        let before = super::super::check(&mesh);
        let fixed = repair_using(
            &mesh,
            before,
            false,
            1.0,
            Analysis::Quick,
        )
        .unwrap();
        assert!(
            fixed.report.improves(before, false),
            "{before:?} -> {:?}",
            fixed.report
        );
        assert!(
            !fixed.report.printable(),
            "Le ruban ne doit pas être déclaré prêt"
        );
        assert_eq!(fixed.report, super::super::check(&fixed.mesh));
        assert_eq!(mesh.positions, source.positions);
        assert_eq!(mesh.indices, source.indices);
    }

    #[test]
    fn an_empty_candidate_is_never_a_repair() {
        let source = tetra(Vec3::ZERO);
        let mut mesh = Cow::Borrowed(&source);
        let mut report = Report { open_edges: 3, ..Default::default() };
        assert!(!accept(&mut mesh, &mut report, Mesh::default(), Report::default(), false));
        assert_eq!(mesh.triangle_count(), source.triangle_count());
    }

    #[test]
    fn damage_and_crossings_together_end_printable() {
        use crate::repair::surgery::tests::sphere;
        let mut mesh = sphere(Vec3::ZERO, 10.0, 24);
        let other = sphere(Vec3::X * 12.0, 10.0, 24);
        let offset = mesh.positions.len() as u32;
        mesh.positions.extend(other.positions);
        mesh.normals.extend(other.normals);
        mesh.indices.extend(other.indices.iter().map(|i| i + offset));
        // Une ailette sur une arête et une ouverture, en plus du croisement des deux sphères.
        let (a, b) = (mesh.indices[60], mesh.indices[61]);
        let apex = mesh.positions.len() as u32;
        mesh.positions.push([-3.0, 4.0, 5.0]);
        mesh.normals.push([0.0, 0.0, 1.0]);
        mesh.indices.extend([a, apex, b]);
        mesh.indices.drain(300..330);
        mesh.recompute_normals();
        let before = super::super::check(&mesh);
        assert!(before.intersections > 0, "{before:?}");
        let fixed = repair_using(&mesh, before, false, 1.0, Analysis::Quick).unwrap();
        assert!(fixed.report.printable(), "{:?} -> {:?}", before, fixed.report);
        assert_eq!(fixed.report.intersections, 0, "{:?}", fixed.report);
        assert!(fixed.shape.worst() < 1.0, "{:?}", fixed.shape);
    }

    #[test]
    fn a_broken_model_gets_the_same_repair_whichever_way_it_is_turned() {
        use crate::repair::pose::tests::{quarter_turns, turned};
        use crate::repair::surgery::tests::sphere;
        // Deux sphères de tailles différentes qui se croisent, une ailette et une ouverture.
        let mut source = sphere(Vec3::ZERO, 10.0, 20);
        let other = sphere(Vec3::new(11.0, 3.0, 1.0), 7.0, 16);
        let offset = source.positions.len() as u32;
        source.positions.extend(other.positions);
        source.normals.extend(other.normals);
        source.indices.extend(other.indices.iter().map(|i| i + offset));
        let (a, b) = (source.indices[60], source.indices[61]);
        let apex = source.positions.len() as u32;
        source.positions.push([-3.0, 4.0, 5.0]);
        source.normals.push([0.0, 0.0, 1.0]);
        source.indices.extend([a, apex, b]);
        source.indices.drain(300..330);
        source.recompute_normals();

        let mut expected: Option<(Vec<[f32; 3]>, Vec<u32>, Report)> = None;
        for (axes, negated) in quarter_turns() {
            let copy = turned(&source, axes, negated);
            let before = super::super::check(&copy);
            let fixed = repair(&copy, before, false, 1.0, Analysis::Quick).unwrap();
            assert!(fixed.report.printable(), "{axes:?} {negated:?} : {:?}", fixed.report);
            // Le résultat rendu est dans les axes du fichier : le ramener dans la pose pour comparer.
            let posed = Pose::of(&copy).apply(&fixed.mesh).into_owned();
            let result = (posed.positions, posed.indices, fixed.report);
            match &expected {
                None => expected = Some(result),
                Some(first) => {
                    assert_eq!(result.1, first.1, "{axes:?} {negated:?}");
                    assert_eq!(result.0, first.0, "{axes:?} {negated:?}");
                    assert_eq!(result.2, first.2, "{axes:?} {negated:?}");
                }
            }
        }
    }

    #[test]
    fn a_model_still_broken_is_never_called_repaired() {
        let source = tetra(Vec3::ZERO);
        let healthy = super::super::check(&source);
        let mut broken = healthy;
        broken.open_edges = 3;
        let fixed = |report| Fixed { mesh: source.clone(), report, steps: Vec::new(), shape: Default::default(), refused: Vec::new() };
        assert_eq!(fixed(healthy).verdict(broken, true), "Prêt à imprimer.");
        let mut reshaped = fixed(healthy);
        reshaped.shape.invented = 0.2;
        assert!(reshaped.verdict(broken, true).starts_with("Prêt à imprimer. Attention : 20 % de la surface a été inventée"));
        assert!(fixed(broken).verdict(broken, true).starts_with("Non récupéré"));
    }

    #[test]
    fn best_partial_result_cannot_be_replaced_by_a_regression_or_partial_scan() {
        let source = tetra(Vec3::ZERO);
        let mut mesh = Cow::Borrowed(&source);
        let mut report = Report {
            intersections: 1966,
            ..Default::default()
        };
        let original_report = report;
        assert!(accept(
            &mut mesh,
            &mut report,
            source.clone(),
            Report {
                intersections: 3,
                ..original_report
            },
            false
        ));
        let best = report;
        assert!(!accept(
            &mut mesh,
            &mut report,
            source.clone(),
            Report {
                intersections: 1966,
                ..original_report
            },
            false
        ));
        assert!(!accept(
            &mut mesh,
            &mut report,
            source.clone(),
            Report {
                intersections: 0,
                intersections_limited: true,
                ..original_report
            },
            false
        ));
        assert_eq!(report, best);
        assert!(!report.printable());
        let original = Report {
            open_edges: 101,
            flipped: 45,
            intersections: 289,
            ..Default::default()
        };
        let prepared = Report {
            open_edges: 17,
            nonmanifold: 10,
            intersections: 290,
            ..Default::default()
        };
        // Un meilleur total qui crée des raccords non-manifold et un croisement n'est pas un progrès.
        assert!(!prepared.improves(original, true));
        let small = Report {
            small_shells: 7,
            ..Default::default()
        };
        assert_eq!(small.remaining(false), 0);
        assert_eq!(small.remaining(true), 7);
        let printable = Report {
            duplicate_vertices: 100,
            ..Default::default()
        };
        assert!(
            !Report {
                open_edges: 3,
                ..Default::default()
            }
            .improves(printable, false)
        );
    }
    #[test]
    fn one_repair_closes_a_hole_removes_a_duplicate_then_cuts_crossings() {
        let mut m = tetra(Vec3::ZERO);
        let b = tetra(Vec3::splat(2.0));
        m.positions.extend(b.positions);
        m.indices.extend(b.indices.iter().map(|v| v + 4));
        m.indices.drain(0..3);
        m.indices.extend([0, 1, 3]);
        m.recompute_normals();
        let source = m.clone();
        let before = super::super::check(&m);
        assert!(before.open_edges > 0 && before.duplicate_faces > 0 && before.intersections > 0);
        let fixed = repair(&m, before, false, 1.0, Analysis::Quick).unwrap();
        assert!(fixed.report.printable(), "{:?}", fixed.report);
        assert!(fixed.steps.len() >= 2);
        assert_eq!(m.positions, source.positions);
        assert_eq!(m.indices, source.indices);
    }

    #[test]
    fn combined_defects_are_repaired_at_small_large_and_translated_scales() {
        for (scale, origin) in [
            (0.0001, Vec3::new(-0.35, 0.000012, 0.27)),
            (1000., Vec3::splat(-30000.)),
            (1., Vec3::splat(100000.)),
        ] {
            let mut mesh = tetra(Vec3::ZERO);
            let second = tetra(Vec3::splat(2.));
            mesh.positions.extend(second.positions);
            mesh.indices
                .extend(second.indices.into_iter().map(|v| v + 4));
            mesh.indices.drain(..3);
            mesh.indices.extend([0, 1, 3]);
            for p in &mut mesh.positions {
                *p = (Vec3::from(*p) * scale + origin).into();
            }
            mesh.recompute_normals();
            let before = super::super::check(&mesh);
            let fixed = repair_using(&mesh, before, false, 1.0, Analysis::Quick).unwrap();
            assert!(
                fixed.report.printable(),
                "scale {scale}, origin {origin:?}: {:?}",
                fixed.report
            );
            assert_eq!(fixed.report, super::super::check(&fixed.mesh));
        }
    }
    #[test]
    fn a_point_contact_is_repaired_without_requesting_a_separate_tool() {
        let mut m = tetra(Vec3::ZERO);
        let mut b = tetra(Vec3::ZERO);
        for p in &mut b.positions {
            for x in p {
                *x = -*x;
            }
        }
        m.positions.extend(b.positions);
        for t in b.indices.chunks_exact(3) {
            m.indices.extend([t[0] + 4, t[2] + 4, t[1] + 4]);
        }
        m.recompute_normals();
        let before = super::super::check(&m);
        assert!(before.vertex_contacts > 0 && before.intersections == 0);
        let fixed = repair(&m, before, false, 1.0, Analysis::Quick).unwrap();
        assert!(fixed.report.printable(), "{:?}", fixed.report);
    }

    #[test]
    fn an_edge_contact_keeps_both_closed_solids_during_automatic_cleanup() {
        let mut m = tetra(Vec3::ZERO);
        let mut b = tetra(Vec3::ZERO);
        for p in &mut b.positions {
            p[1] = -p[1];
            p[2] = -p[2];
        }
        m.positions.extend(b.positions);
        m.indices.extend(b.indices.iter().map(|v| v + 4));
        m.recompute_normals();
        let before = super::super::check(&m);
        assert_eq!(before.nonmanifold, 1);
        let volume = m.stats().volume;
        let fixed = repair(&m, before, false, 1.0, Analysis::Quick).unwrap();
        assert!(fixed.report.printable(), "{:?}", fixed.report);
        assert_eq!(fixed.report.shells, 2);
        assert!(((fixed.mesh.stats().volume - volume) / volume).abs() < 1e-4);
    }

    #[test]
    fn keeping_small_pieces_is_respected_by_the_complete_pipeline() {
        let mut m = tetra(Vec3::ZERO);
        let mut small = tetra(Vec3::ZERO);
        for p in &mut small.positions {
            for x in p {
                *x = *x * 0.001 + 30.;
            }
        }
        m.positions.extend(small.positions);
        m.indices.extend(small.indices.iter().map(|v| v + 4));
        m.recompute_normals();
        let before = super::super::check(&m);
        assert_eq!(before.small_shells, 1);
        let kept = repair(&m, before, false, 1.0, Analysis::Quick).unwrap();
        assert_eq!(kept.report.shells, 2);
        assert_eq!(kept.mesh.indices, m.indices);
        let cleaned = repair(&m, before, true, 1.0, Analysis::Quick).unwrap();
        assert_eq!(cleaned.report.shells, 1);
        assert_eq!(cleaned.report.small_shells, 0);
        assert!(cleaned.report.printable());
    }
}
