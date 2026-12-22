//! Taille de fenêtre mémorisée. eframe l'enregistre toutes les 30 s, même quand
//! la fenêtre est réduite dans la barre des tâches : Windows annonce alors une
//! taille nulle, et l'appli se rouvrait en 64 × 64 pixels. On garde ici le
//! dernier enregistrement correct et on le remet à la place du mauvais.

use eframe::egui;

/// Clé utilisée par eframe pour la fenêtre.
const CLE: &str = "window";

/// Taille d'ouverture par défaut et taille minimale (points).
pub const TAILLE: [f32; 2] = [1320.0, 820.0];
pub const MINI: [f32; 2] = [720.0, 460.0];

/// En dessous, ce n'est pas une taille choisie par l'utilisateur.
const ABSURDE: [f32; 2] = [400.0, 300.0];

const GEOMETRIE: &str = "normal_geometry:";
const APRES_GEOMETRIE: &str = ",fullscreen:";

/// Enregistrement de secours : taille par défaut, agrandie à l'écran.
fn defaut() -> String {
    format!(
        "(normal_geometry:(outer_position_pixels:None,scale_factor:1.0,inner_size_points:(x:{:.1},y:{:.1})),fullscreen:false,maximized:true)",
        TAILLE[0], TAILLE[1]
    )
}

/// Taille intérieure enregistrée, si le texte est lisible.
fn taille(s: &str) -> Option<(f32, f32)> {
    let (_, r) = s.split_once("inner_size_points:(x:")?;
    let (x, r) = r.split_once(",y:")?;
    let (y, _) = r.split_once(')')?;
    Some((x.trim().parse().ok()?, y.trim().parse().ok()?))
}

/// Faux seulement si la taille est lisible et absurde (ou pas un nombre) : un
/// format inconnu (mise à jour d'eframe) est laissé tel quel.
fn correcte(s: &str) -> bool {
    taille(s).is_none_or(|(x, y)| x >= ABSURDE[0] && y >= ABSURDE[1])
}

fn geometrie(s: &str) -> Option<(usize, usize)> {
    let a = s.find(GEOMETRIE)? + GEOMETRIE.len();
    let b = a + s[a..].find(APRES_GEOMETRIE)?;
    Some((a, b))
}

/// Ce qu'il faut enregistrer à la place de `actuel`, d'après le dernier bon
/// enregistrement. Fenêtre agrandie : seule sa taille normale est reprise.
fn reparer(actuel: &str, bon: &str) -> String {
    if correcte(actuel) {
        return actuel.to_string();
    }
    if actuel.contains("maximized:true") {
        if let (Some((a, b)), Some((c, d))) = (geometrie(actuel), geometrie(bon)) {
            return format!("{}{}{}", &actuel[..a], &bon[c..d], &actuel[b..]);
        }
    }
    bon.to_string()
}

/// Garde-fou tenu par l'appli : dernier bon enregistrement de la fenêtre.
pub struct Garde {
    bon: String,
    /// La taille lue au lancement était absurde : à corriger à la première image.
    corriger: bool,
}

impl Garde {
    pub fn new(storage: Option<&dyn eframe::Storage>) -> Self {
        let lu = storage.and_then(|s| s.get_string(CLE));
        let corriger = lu.as_deref().is_some_and(|w| !correcte(w));
        Self { bon: lu.filter(|_| !corriger).unwrap_or_else(defaut), corriger }
    }

    /// À chaque image ; n'agit qu'une fois, si la fenêtre s'est ouverte minuscule.
    pub fn premiere_image(&mut self, ctx: &egui::Context) {
        if std::mem::take(&mut self.corriger) {
            ctx.send_viewport_cmd(egui::ViewportCommand::InnerSize(TAILLE.into()));
            ctx.send_viewport_cmd(egui::ViewportCommand::Maximized(true));
        }
    }

    /// Dans `App::save` : eframe vient de noter la fenêtre, rien n'est encore écrit.
    pub fn enregistrer(&mut self, storage: &mut dyn eframe::Storage) {
        let Some(w) = storage.get_string(CLE) else { return };
        let bon = reparer(&w, &self.bon);
        if bon != w {
            storage.set_string(CLE, bon.clone());
        }
        self.bon = bon;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const BON: &str = "(normal_geometry:(outer_position_pixels:Some((x:239.0,y:120.0)),scale_factor:1.0,inner_size_points:(x:1400.0,y:880.0)),fullscreen:false,maximized:false)";
    const REDUITE: &str = "(normal_geometry:(outer_position_pixels:Some((x:-32000.0,y:-32000.0)),scale_factor:1.0,inner_size_points:(x:0.0,y:0.0)),fullscreen:false,maximized:false)";

    #[test]
    fn fenetre_reduite_pas_memorisee() {
        assert!(correcte(BON) && correcte(&defaut()) && correcte("autre format"));
        assert!(!correcte(REDUITE));
        assert_eq!(reparer(BON, &defaut()), BON);
        assert_eq!(reparer(REDUITE, BON), BON);
    }

    #[derive(Default)]
    struct Memoire(std::collections::HashMap<String, String>);

    impl eframe::Storage for Memoire {
        fn get_string(&self, key: &str) -> Option<String> {
            self.0.get(key).cloned()
        }
        fn set_string(&mut self, key: &str, value: String) {
            self.0.insert(key.into(), value);
        }
        fn remove_string(&mut self, key: &str) {
            self.0.remove(key);
        }
        fn flush(&mut self) {}
    }

    #[test]
    fn fermee_reduite_puis_relancee() {
        let mut m = Memoire::default();
        m.0.insert(CLE.into(), BON.into());
        let mut g = Garde::new(Some(&m));
        assert!(!g.corriger);
        // eframe note la fenêtre réduite, puis appelle `App::save`.
        eframe::Storage::set_string(&mut m, CLE, REDUITE.into());
        g.enregistrer(&mut m);
        assert_eq!(m.0[CLE], BON);
        // Fichier déjà abîmé par une ancienne version : corrigé au lancement.
        m.0.insert(CLE.into(), REDUITE.into());
        let g = Garde::new(Some(&m));
        assert!(g.corriger && g.bon == defaut());
    }

    #[test]
    fn agrandie_garde_la_taille_normale() {
        let agrandie = REDUITE.replace("maximized:false", "maximized:true");
        assert_eq!(reparer(&agrandie, BON), BON.replace("maximized:false", "maximized:true"));
    }
}
