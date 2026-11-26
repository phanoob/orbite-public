//! Réparer tout un dossier d'un coup : chaque modèle passe par le bouton Réparer, avec le contrôle
//! complet, et un bilan `Bilan.csv` résume ce qui a été fait, fichier par fichier.
//!
//! Les originaux ne sont jamais touchés : les modèles réparés vont dans un autre dossier, sous le
//! même nom (avec `-repare` si l'on a choisi d'écrire dans le dossier d'origine). Un modèle déjà prêt
//! à imprimer, ou que la réparation ne sait pas rendre imprimable, n'est pas réécrit : le bilan le dit.

use crate::export::{self, Format};
use crate::repair::{self, Analysis, Progress};
use std::path::{Path, PathBuf};
use std::time::Instant;

/// Nom du sous-dossier proposé pour les modèles réparés.
pub const OUTPUT_DIR: &str = "Réparés";
pub const REPORT_FILE: &str = "Bilan.csv";

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Outcome {
    /// Rien à corriger : le fichier n'est pas réécrit.
    AlreadyReady,
    Repaired,
    /// Réparé, mais la forme a nettement changé (bouchage ou reconstruction).
    RepairedWithCaution,
    /// Toujours pas imprimable : rien d'écrit.
    NotRecovered,
    Failed,
    Cancelled,
}

impl Outcome {
    pub fn label(self) -> &'static str {
        match self {
            Outcome::AlreadyReady => "Déjà prêt",
            Outcome::Repaired => "Réparé",
            Outcome::RepairedWithCaution => "Réparé, à vérifier",
            Outcome::NotRecovered => "Non récupéré",
            Outcome::Failed => "Erreur",
            Outcome::Cancelled => "Annulé",
        }
    }
    pub fn written(self) -> bool {
        matches!(self, Outcome::Repaired | Outcome::RepairedWithCaution)
    }
}

/// Une ligne du bilan.
#[derive(Clone, Debug)]
pub struct Entry {
    pub file: PathBuf,
    pub outcome: Outcome,
    pub before: usize,
    pub after: usize,
    pub triangles: usize,
    /// Écart de forme, en clair (vide si rien n'a changé).
    pub shape: String,
    pub seconds: f64,
    pub output: Option<PathBuf>,
    /// Verdict, avertissement ou message d'erreur.
    pub detail: String,
}

impl Entry {
    pub fn name(&self) -> String {
        self.file.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default()
    }
}

/// Modèles 3D du dossier (sans les sous-dossiers), par ordre alphabétique.
pub fn files_in(dir: &Path) -> std::io::Result<Vec<PathBuf>> {
    let mut files: Vec<PathBuf> = std::fs::read_dir(dir)?
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.is_file() && is_model(p))
        .collect();
    files.sort_by_key(|p| p.file_name().map(|n| n.to_string_lossy().to_lowercase()));
    Ok(files)
}

fn is_model(path: &Path) -> bool {
    let ext = path.extension().and_then(|e| e.to_str()).unwrap_or("").to_ascii_lowercase();
    crate::import::EXTENSIONS.contains(&ext.as_str())
}

/// Le même format que l'original quand Orbite sait l'écrire, sinon du STL (du GLB pour un glTF).
fn output_format(input: &Path) -> Format {
    let ext = input.extension().and_then(|e| e.to_str()).unwrap_or("").to_ascii_lowercase();
    if ext == "gltf" {
        return Format::Glb;
    }
    Format::for_path(input, false).unwrap_or(Format::StlBinary)
}

/// Où écrire le modèle réparé : même nom dans `out_dir`, jamais sur l'original.
pub fn output_path(input: &Path, out_dir: &Path) -> PathBuf {
    let format = output_format(input);
    let stem = input.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_else(|| "modele".into());
    let same_dir = input.parent().is_some_and(|p| same_path(p, out_dir));
    let name = if same_dir { format!("{stem}-repare.{}", format.ext()) } else { format!("{stem}.{}", format.ext()) };
    out_dir.join(name)
}

fn same_path(a: &Path, b: &Path) -> bool {
    match (a.canonicalize(), b.canonicalize()) {
        (Ok(a), Ok(b)) => a == b,
        _ => a == b,
    }
}

/// Répare un fichier et écrit le résultat s'il est prêt à imprimer.
pub fn repair_file(input: &Path, out_dir: &Path, remove_small: bool, progress: &Progress) -> Entry {
    let start = Instant::now();
    let mut entry = Entry {
        file: input.to_path_buf(),
        outcome: Outcome::Failed,
        before: 0,
        after: 0,
        triangles: 0,
        shape: String::new(),
        seconds: 0.0,
        output: None,
        detail: String::new(),
    };
    let done = |mut e: Entry, outcome: Outcome, detail: String| {
        e.outcome = outcome;
        e.detail = detail;
        e.seconds = start.elapsed().as_secs_f64();
        e
    };
    if progress.cancelled() {
        return done(entry, Outcome::Cancelled, "Annulé avant le début".into());
    }
    let model = match crate::import::load(input) {
        Ok(m) => m,
        Err(e) => return done(entry, Outcome::Failed, format!("Lecture impossible : {e}")),
    };
    entry.triangles = model.mesh.indices.len() / 3;
    let analysis = Analysis::Complete(progress);
    let before = repair::check_with(&model.mesh, analysis);
    if progress.cancelled() {
        return done(entry, Outcome::Cancelled, "Annulé pendant le contrôle".into());
    }
    entry.before = before.remaining(remove_small);
    entry.after = entry.before;
    if before.printable() && entry.before == 0 {
        return done(entry, Outcome::AlreadyReady, "Prêt à imprimer, rien à corriger.".into());
    }
    let fixed = match repair::automatic::repair(&model.mesh, before, remove_small, model.unit_mm, analysis) {
        Ok(f) => f,
        Err(e) if progress.cancelled() => return done(entry, Outcome::Cancelled, e.to_string()),
        Err(e) => return done(entry, Outcome::Failed, format!("Réparation impossible : {e}")),
    };
    entry.after = fixed.report.remaining(remove_small);
    entry.triangles = fixed.mesh.indices.len() / 3;
    entry.shape = fixed.shape.summary(model.unit_mm);
    let verdict = fixed.verdict(before, remove_small);
    if !fixed.report.printable() {
        let outcome = if progress.cancelled() { Outcome::Cancelled } else { Outcome::NotRecovered };
        return done(entry, outcome, format!("{verdict} Rien d'écrit."));
    }
    let output = output_path(input, out_dir);
    if let Err(e) = std::fs::create_dir_all(out_dir)
        .map_err(anyhow::Error::from)
        .and_then(|_| export::save(&fixed.mesh, model.up, model.unit_mm, output_format(input), &output))
    {
        return done(entry, Outcome::Failed, format!("{verdict} Écriture impossible : {e}"));
    }
    entry.output = Some(output);
    let outcome = if fixed.shape.caution().is_some() { Outcome::RepairedWithCaution } else { Outcome::Repaired };
    done(entry, outcome, verdict)
}

/// Bilan lisible par un tableur (séparateur « ; », virgule décimale, BOM pour les accents).
pub fn report_csv(entries: &[Entry]) -> String {
    let field = |s: &str| {
        if s.contains([';', '"', '\n']) { format!("\"{}\"", s.replace('"', "\"\"")) } else { s.to_owned() }
    };
    let mut out = String::from("\u{feff}Fichier;Résultat;Défauts avant;Défauts après;Triangles;Durée (s);Écart de forme;Fichier écrit;Détail\n");
    for e in entries {
        let written = e.output.as_ref().and_then(|p| p.file_name()).map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
        let row = [
            field(&e.name()),
            field(e.outcome.label()),
            e.before.to_string(),
            e.after.to_string(),
            e.triangles.to_string(),
            format!("{:.1}", e.seconds).replace('.', ","),
            field(&e.shape),
            field(&written),
            field(&e.detail),
        ];
        out += &row.join(";");
        out.push('\n');
    }
    out
}

/// Résumé en une phrase : combien de réparés, de déjà prêts, d'échecs.
pub fn summary(entries: &[Entry]) -> String {
    let count = |f: &dyn Fn(Outcome) -> bool| entries.iter().filter(|e| f(e.outcome)).count();
    let mut parts = vec![format!("{} réparé(s)", count(&|o| o.written()))];
    let caution = count(&|o| o == Outcome::RepairedWithCaution);
    if caution > 0 {
        parts.push(format!("dont {caution} à vérifier"));
    }
    for (o, label) in [
        (Outcome::AlreadyReady, "déjà prêt(s)"),
        (Outcome::NotRecovered, "non récupéré(s)"),
        (Outcome::Failed, "en erreur"),
        (Outcome::Cancelled, "annulé(s)"),
    ] {
        let n = count(&|x| x == o);
        if n > 0 {
            parts.push(format!("{n} {label}"));
        }
    }
    format!("{} fichier(s) : {}", entries.len(), parts.join(", "))
}

pub fn write_report(out_dir: &Path, entries: &[Entry]) -> std::io::Result<PathBuf> {
    std::fs::create_dir_all(out_dir)?;
    let path = out_dir.join(REPORT_FILE);
    std::fs::write(&path, report_csv(entries))?;
    Ok(path)
}

/// `orbite --repair-folder <dossier> [dossier_sortie]`
pub fn cli(args: &[std::ffi::OsString]) -> i32 {
    let Some(dir) = args.get(1).map(PathBuf::from).filter(|p| p.is_dir()) else {
        eprintln!("Utilisation : orbite --repair-folder <dossier> [dossier_sortie] [--garder-morceaux]");
        return 1;
    };
    let out_dir = args
        .get(2)
        .filter(|a| !a.to_string_lossy().starts_with("--"))
        .map(PathBuf::from)
        .unwrap_or_else(|| dir.join(OUTPUT_DIR));
    let remove_small = !args.iter().any(|a| a == "--garder-morceaux");
    let files = match files_in(&dir) {
        Ok(f) => f,
        Err(e) => {
            eprintln!("Lecture du dossier impossible : {e}");
            return 1;
        }
    };
    if files.is_empty() {
        println!("Aucun modèle 3D dans {}", dir.display());
        return 0;
    }
    let progress = Progress::default();
    let mut entries = Vec::new();
    for (i, file) in files.iter().enumerate() {
        let e = repair_file(file, &out_dir, remove_small, &progress);
        println!("[{}/{}] {} : {} ({} → {} défauts, {:.0} s) {}", i + 1, files.len(), e.name(), e.outcome.label(), e.before, e.after, e.seconds, e.detail);
        entries.push(e);
    }
    match write_report(&out_dir, &entries) {
        Ok(p) => println!("{}\nBilan : {}", summary(&entries), p.display()),
        Err(e) => eprintln!("{}\nBilan impossible à écrire : {e}", summary(&entries)),
    }
    0
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cube(open: bool) -> crate::mesh::Mesh {
        let mut indices = vec![0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 3, 7, 6, 3, 6, 2, 0, 4, 7, 0, 7, 3, 1, 2, 6, 1, 6, 5];
        if open {
            indices.truncate(indices.len() - 3);
        }
        let s = 20.0;
        let mut mesh = crate::mesh::Mesh {
            positions: vec![[0., 0., 0.], [s, 0., 0.], [s, s, 0.], [0., s, 0.], [0., 0., s], [s, 0., s], [s, s, s], [0., s, s]],
            indices,
            ..Default::default()
        };
        mesh.recompute_normals();
        mesh
    }

    #[test]
    fn a_folder_is_repaired_without_touching_the_originals() {
        let dir = std::env::temp_dir().join(format!("orbite-dossier-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let up = crate::mesh::UpAxis::Z;
        export::save(&cube(false), up, 1.0, Format::StlBinary, &dir.join("b-bon.stl")).unwrap();
        export::save(&cube(true), up, 1.0, Format::StlBinary, &dir.join("a-troue.stl")).unwrap();
        std::fs::write(dir.join("c-casse.stl"), b"pas un modele").unwrap();
        std::fs::write(dir.join("notes.txt"), b"ignore").unwrap();
        let original = std::fs::read(dir.join("a-troue.stl")).unwrap();

        let files = files_in(&dir).unwrap();
        let names: Vec<_> = files.iter().map(|p| p.file_name().unwrap().to_string_lossy().into_owned()).collect();
        assert_eq!(names, ["a-troue.stl", "b-bon.stl", "c-casse.stl"]);

        let out = dir.join(OUTPUT_DIR);
        let progress = Progress::default();
        let entries: Vec<_> = files.iter().map(|f| repair_file(f, &out, true, &progress)).collect();
        assert_eq!(entries.iter().map(|e| e.outcome).collect::<Vec<_>>(), [Outcome::RepairedWithCaution, Outcome::AlreadyReady, Outcome::Failed], "{entries:?}");
        assert!(entries[0].before > 0 && entries[0].after == 0, "{entries:?}");
        let fixed = crate::import::load(&out.join("a-troue.stl")).unwrap();
        assert!(repair::check(&fixed.mesh).printable());
        assert!(!out.join("b-bon.stl").exists(), "un modèle déjà prêt n'est pas réécrit");
        assert_eq!(std::fs::read(dir.join("a-troue.stl")).unwrap(), original, "l'original reste intact");

        let report = write_report(&out, &entries).unwrap();
        let text = std::fs::read_to_string(report).unwrap();
        assert_eq!(text.lines().count(), 4);
        assert!(text.contains("a-troue.stl;Réparé, à vérifier;"), "{text}");
        assert!(summary(&entries).starts_with("3 fichier(s) : 1 réparé(s)"), "{}", summary(&entries));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn writing_into_the_source_folder_never_overwrites_the_original() {
        let dir = std::env::temp_dir();
        assert_eq!(output_path(&dir.join("a.stl"), &dir), dir.join("a-repare.stl"));
        assert_eq!(output_path(&dir.join("a.step"), &dir.join("x")), dir.join("x").join("a.stl"));
        assert_eq!(output_path(&dir.join("a.gltf"), &dir.join("x")), dir.join("x").join("a.glb"));
    }
}
