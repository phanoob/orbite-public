//! Imprimantes résine courantes : volume d'impression d'après les fiches des fabricants, et durée
//! d'une couche typique (exposition, levée et retour) pour estimer le temps d'impression.

use crate::cost::PrintSettings;

pub struct Printer {
    pub name: &'static str,
    /// Largeur, profondeur, hauteur utiles, en mm.
    pub build_mm: [f32; 3],
    /// Durée typique d'une couche de 0,05 mm, en secondes.
    pub layer_s: f32,
}

/// Par ordre alphabétique ; la première de la liste n'est pas forcément celle par défaut.
pub const PRINTERS: &[Printer] = &[
    Printer { name: "Anycubic Photon Mono 4", build_mm: [153.4, 87.0, 165.0], layer_s: 6.0 },
    Printer { name: "Anycubic Photon Mono M5s", build_mm: [218.88, 122.88, 200.0], layer_s: 5.0 },
    Printer { name: "Anycubic Photon Mono M7 Pro", build_mm: [223.0, 126.0, 230.0], layer_s: 4.0 },
    Printer { name: "Anycubic Photon Mono M7 Max", build_mm: [298.0, 164.0, 300.0], layer_s: 5.0 },
    Printer { name: "Creality Halot-Mage S", build_mm: [223.0, 126.0, 230.0], layer_s: 4.0 },
    Printer { name: "Elegoo Jupiter SE", build_mm: [277.848, 156.264, 300.0], layer_s: 6.0 },
    Printer { name: "Elegoo Mars 3 / Mars 3 Pro", build_mm: [143.43, 89.6, 175.0], layer_s: 7.0 },
    Printer { name: "Elegoo Mars 4 Ultra", build_mm: [153.36, 77.76, 165.0], layer_s: 5.0 },
    Printer { name: "Elegoo Mars 5 Ultra", build_mm: [153.36, 77.76, 165.0], layer_s: 4.0 },
    Printer { name: "Elegoo Saturn 3 Ultra", build_mm: [218.88, 122.88, 260.0], layer_s: 5.0 },
    Printer { name: "Elegoo Saturn 4 Ultra", build_mm: [218.88, 122.88, 220.0], layer_s: 4.0 },
    Printer { name: "Elegoo Saturn 4 Ultra 16K", build_mm: [211.68, 118.37, 220.0], layer_s: 4.0 },
    Printer { name: "Formlabs Form 4", build_mm: [200.0, 125.0, 210.0], layer_s: 3.0 },
    Printer { name: "Phrozen Sonic Mini 8K S", build_mm: [165.0, 72.0, 170.0], layer_s: 6.0 },
    Printer { name: "Prusa SL1S Speed", build_mm: [127.0, 80.0, 150.0], layer_s: 3.0 },
];

/// L'imprimante choisie au premier lancement.
pub const DEFAULT: &str = "Elegoo Mars 5 Ultra";

impl Printer {
    /// Reprend son volume et sa durée de couche ; le prix de la résine et le reste ne changent pas.
    pub fn apply(&self, s: &mut PrintSettings) {
        s.build_mm = self.build_mm;
        s.layer_s = self.layer_s;
    }

    /// Les réglages ont encore son volume d'impression.
    pub fn matches(&self, s: &PrintSettings) -> bool {
        self.build_mm.iter().zip(&s.build_mm).all(|(a, b)| (a - b).abs() < 1e-3)
    }
}

/// Par son nom exact, sans tenir compte des majuscules ; sinon la seule dont le nom contient
/// tous les mots donnés (« saturn 4 16k »).
pub fn find(name: &str) -> Option<&'static Printer> {
    let wanted = name.trim().to_lowercase();
    if let Some(p) = PRINTERS.iter().find(|p| p.name.to_lowercase() == wanted) {
        return Some(p);
    }
    let words: Vec<&str> = wanted.split_whitespace().collect();
    if words.is_empty() {
        return None;
    }
    let mut found = PRINTERS.iter().filter(|p| {
        let n = p.name.to_lowercase();
        words.iter().all(|w| n.split(|c: char| c.is_whitespace() || c == '/').any(|part| part == *w))
    });
    match (found.next(), found.next()) {
        (Some(p), None) => Some(p),
        _ => None,
    }
}

pub fn names() -> Vec<&'static str> {
    PRINTERS.iter().map(|p| p.name).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_default_settings_are_those_of_the_default_printer() {
        let p = find(DEFAULT).unwrap();
        let mut s = PrintSettings::default();
        assert!(p.matches(&s));
        let before = s;
        p.apply(&mut s);
        assert_eq!(s, before);
    }

    #[test]
    fn printers_are_found_by_name_or_by_their_words() {
        assert_eq!(find("elegoo mars 4 ultra").unwrap().name, "Elegoo Mars 4 Ultra");
        assert_eq!(find("saturn 4 ultra 16k").unwrap().name, "Elegoo Saturn 4 Ultra 16K");
        assert_eq!(find("Mars 3").unwrap().name, "Elegoo Mars 3 / Mars 3 Pro");
        // « Saturn 4 Ultra » est un nom exact, même si la 16K le contient aussi
        assert_eq!(find("Elegoo Saturn 4 Ultra").unwrap().name, "Elegoo Saturn 4 Ultra");
        // Ambigu ou inconnu
        assert!(find("Ultra").is_none());
        assert!(find("Bambu").is_none());
    }

    #[test]
    fn names_are_unique_and_volumes_plausible() {
        let mut names = names();
        names.sort_unstable();
        names.dedup();
        assert_eq!(names.len(), PRINTERS.len());
        for p in PRINTERS {
            assert!(p.build_mm.iter().all(|v| (50.0..=500.0).contains(v)), "{}", p.name);
            assert!(p.build_mm[0] >= p.build_mm[1], "{}", p.name);
        }
    }
}
