//! Coût et durée d'une impression en résine, à partir du volume et de la hauteur de la pièce.
//!
//! Une imprimante à masque expose toute une couche d'un coup : la durée ne dépend que du nombre
//! de couches, donc de la hauteur, pas du nombre de pièces ni de leur surface. Le coût suit le
//! volume, plus une part pour les supports et ce qui reste sur la pièce et dans le bac.

/// Les réglages de l'imprimante et le prix de la résine. Par défaut : une Elegoo Mars 5 Ultra
/// en couches de 0,05 mm, avec une résine à 15 € le litre.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct PrintSettings {
    /// Prix de la résine, en euros par litre.
    pub price_per_l: f32,
    /// Masse volumique de la résine, en grammes par millilitre.
    pub density: f32,
    /// Résine en plus du volume de la pièce : supports, radeau, pertes, en %.
    pub supports_pct: f32,
    /// Épaisseur d'une couche, en mm.
    pub layer_mm: f32,
    /// Durée d'une couche, exposition, levée et retour compris, en secondes.
    pub layer_s: f32,
    /// Premières couches, plus longues pour bien coller au plateau.
    pub bottom_layers: u32,
    /// Durée d'une première couche, en secondes.
    pub bottom_s: f32,
    /// Hauteur des supports sous la pièce, en mm : elle s'imprime aussi.
    pub lift_mm: f32,
    /// Volume d'impression : largeur, profondeur, hauteur, en mm.
    pub build_mm: [f32; 3],
}

impl Default for PrintSettings {
    fn default() -> Self {
        Self {
            price_per_l: 15.0,
            density: 1.1,
            supports_pct: 10.0,
            layer_mm: 0.05,
            layer_s: 4.0,
            bottom_layers: 5,
            bottom_s: 30.0,
            lift_mm: 5.0,
            build_mm: [153.36, 77.76, 165.0],
        }
    }
}

/// Ce que coûte et dure l'impression d'une pièce.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Estimate {
    /// Volume de la pièce seule, en ml.
    pub part_ml: f64,
    /// Résine consommée, supports et pertes compris, en ml.
    pub resin_ml: f64,
    pub grams: f64,
    pub euros: f64,
    /// Hauteur imprimée, supports compris, en mm.
    pub height_mm: f64,
    pub layers: u32,
    pub seconds: f64,
    /// La pièce tient sur le plateau, tournée d'un quart de tour au besoin.
    pub fits: bool,
}

/// `volume_mm3` : volume de la pièce ; `size_mm` : ses dimensions, la troisième étant la hauteur
/// d'impression.
pub fn estimate(volume_mm3: f64, size_mm: [f32; 3], s: &PrintSettings) -> Estimate {
    let part_ml = volume_mm3.abs() / 1000.0;
    let resin_ml = part_ml * (1.0 + f64::from(s.supports_pct.max(0.0)) / 100.0);
    let height_mm = f64::from(size_mm[2].max(0.0)) + f64::from(s.lift_mm.max(0.0));
    let layers = if s.layer_mm > 0.0 { (height_mm / f64::from(s.layer_mm) - 1e-9).ceil().max(0.0) as u32 } else { 0 };
    let bottom = s.bottom_layers.min(layers);
    let seconds = f64::from(bottom) * f64::from(s.bottom_s) + f64::from(layers - bottom) * f64::from(s.layer_s);
    let (long, short) = (size_mm[0].max(size_mm[1]), size_mm[0].min(size_mm[1]));
    let (wide, deep) = (s.build_mm[0].max(s.build_mm[1]), s.build_mm[0].min(s.build_mm[1]));
    let fits = long <= wide && short <= deep && height_mm <= f64::from(s.build_mm[2]);
    Estimate {
        part_ml,
        resin_ml,
        grams: resin_ml * f64::from(s.density),
        euros: resin_ml / 1000.0 * f64::from(s.price_per_l),
        height_mm,
        layers,
        seconds,
        fits,
    }
}

/// Une durée lisible : « 45 min », « 2 h 05 ».
pub fn duration(seconds: f64) -> String {
    let minutes = (seconds / 60.0).round().max(0.0) as u64;
    if minutes < 60 { format!("{minutes} min") } else { format!("{} h {:02}", minutes / 60, minutes % 60) }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_cube_of_two_centimetres() {
        // 8 ml de pièce, 10 % de supports : 8,8 ml, 9,68 g, 0,132 € à 15 € le litre.
        let s = PrintSettings::default();
        let e = estimate(8000.0, [20.0, 20.0, 20.0], &s);
        assert!((e.part_ml - 8.0).abs() < 1e-9);
        assert!((e.resin_ml - 8.8).abs() < 1e-9);
        assert!((e.grams - 9.68).abs() < 1e-6);
        assert!((e.euros - 0.132).abs() < 1e-9);
        // 20 mm de pièce et 5 mm de supports : 500 couches, 5 de 30 s et 495 de 4 s.
        assert_eq!(e.layers, 500);
        assert!((e.seconds - (5.0 * 30.0 + 495.0 * 4.0)).abs() < 1e-9);
        assert!(e.fits);
    }

    #[test]
    fn a_reversed_volume_counts_the_same() {
        let s = PrintSettings::default();
        assert_eq!(estimate(-8000.0, [20.0; 3], &s), estimate(8000.0, [20.0; 3], &s));
    }

    #[test]
    fn the_plate_is_checked_in_both_directions_and_in_height() {
        let s = PrintSettings::default();
        // Plus profond que le plateau mais moins large : tourné d'un quart de tour, il tient.
        assert!(estimate(1.0, [70.0, 150.0, 50.0], &s).fits);
        assert!(!estimate(1.0, [160.0, 50.0, 50.0], &s).fits);
        assert!(!estimate(1.0, [100.0, 80.0, 50.0], &s).fits);
        // 160 mm de pièce et 5 mm de supports : juste la hauteur ; 1 mm de plus, non.
        assert!(estimate(1.0, [50.0, 50.0, 160.0], &s).fits);
        assert!(!estimate(1.0, [50.0, 50.0, 161.0], &s).fits);
    }

    #[test]
    fn a_short_part_is_all_bottom_layers() {
        let s = PrintSettings { lift_mm: 0.0, ..Default::default() };
        let e = estimate(1.0, [10.0, 10.0, 0.1], &s);
        assert_eq!(e.layers, 2);
        assert!((e.seconds - 60.0).abs() < 1e-9);
    }

    #[test]
    fn durations_read_in_minutes_then_hours() {
        assert_eq!(duration(44.0 * 60.0 + 10.0), "44 min");
        assert_eq!(duration(2.0 * 3600.0 + 5.0 * 60.0), "2 h 05");
    }
}
