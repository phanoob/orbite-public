//! Envoi au trancheur : le modèle affiché est enregistré dans un dossier temporaire puis ouvert dans
//! le logiciel de tranchage choisi (Lychee, CHITUBOX, PrusaSlicer…).

use super::App;
use crate::export::{self, Format};
use crate::theme;
use anyhow::{Context, Result};
use eframe::egui::{self, RichText};
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::mpsc::{Receiver, channel};

/// Trancheurs connus : nom affiché, et mot que contiennent leur dossier et leur programme.
const KNOWN: &[(&str, &str)] = &[
    ("Lychee Slicer", "lychee"),
    ("CHITUBOX", "chitubox"),
    ("PrusaSlicer", "prusa"),
    ("Anycubic Photon Workshop", "photon"),
    ("Elegoo SatelLite", "satellite"),
    ("Creality HALOT BOX", "halot"),
    ("VoxelDance Tango", "tango"),
    ("Formlabs PreForm", "preform"),
    ("UltiMaker Cura", "cura"),
    ("OrcaSlicer", "orca"),
    ("Bambu Studio", "bambu"),
];

/// Linux : nom exact du programme des trancheurs installés par le gestionnaire de paquets.
const LINUX_PROGRAMS: &[(&str, &str)] = &[
    ("PrusaSlicer", "prusa-slicer"),
    ("UltiMaker Cura", "cura"),
    ("OrcaSlicer", "orca-slicer"),
    ("Bambu Studio", "bambu-studio"),
    ("CHITUBOX", "chitubox"),
    ("Lychee Slicer", "lycheeslicer"),
];

/// Un programme qu'on peut lancer : un .exe sous Windows ; ailleurs un fichier exécutable
/// (programme, AppImage).
fn is_program(p: &Path) -> bool {
    #[cfg(windows)]
    {
        p.is_file() && p.extension().is_some_and(|x| x.eq_ignore_ascii_case("exe"))
    }
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        p.metadata().is_ok_and(|m| m.is_file() && m.permissions().mode() & 0o111 != 0)
    }
    #[cfg(not(any(windows, unix)))]
    {
        p.is_file()
    }
}

/// Réglages gardés d'une session à l'autre.
#[derive(Clone, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct SlicerSettings {
    /// Programme du trancheur ; vide : le premier trouvé sur l'ordinateur.
    pub path: Option<PathBuf>,
    pub format: Format,
}

impl Default for SlicerSettings {
    fn default() -> Self {
        Self { path: None, format: Format::StlBinary }
    }
}

#[derive(Default)]
pub struct SlicerState {
    /// Trancheurs trouvés sur l'ordinateur (cherchés une fois).
    found: Option<Vec<(String, PathBuf)>>,
    job: Option<Receiver<Result<String>>>,
}

impl SlicerState {
    pub fn busy(&self) -> bool {
        self.job.is_some()
    }
}

/// Nom affiché d'un trancheur d'après son programme.
pub fn slicer_name(path: &Path) -> String {
    let lower = path.to_string_lossy().to_lowercase();
    KNOWN
        .iter()
        .find(|(_, key)| path.file_stem().is_some_and(|s| s.to_string_lossy().to_lowercase().contains(key)) || lower.contains(key))
        .map(|(name, _)| (*name).to_string())
        .unwrap_or_else(|| path.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_else(|| "le trancheur".into()))
}

/// Cherche les trancheurs installés aux endroits habituels.
pub fn detect() -> Vec<(String, PathBuf)> {
    let mut roots: Vec<PathBuf> = Vec::new();
    for var in ["ProgramFiles", "ProgramFiles(x86)", "ProgramW6432"] {
        if let Some(v) = std::env::var_os(var) {
            roots.push(PathBuf::from(v));
        }
    }
    if let Some(local) = std::env::var_os("LOCALAPPDATA") {
        roots.push(Path::new(&local).join("Programs"));
    }
    roots.push(PathBuf::from("/Applications"));
    let home = std::env::var_os("HOME").map(PathBuf::from);
    if let Some(home) = &home {
        roots.push(home.join("Applications"));
    }
    // Linux : AppImage et installations dans /opt, raccourcis Flatpak.
    if cfg!(all(unix, not(target_os = "macos"))) {
        roots.push(PathBuf::from("/opt"));
        roots.push(PathBuf::from("/var/lib/flatpak/exports/bin"));
        if let Some(home) = &home {
            roots.push(home.join(".local/bin"));
            roots.push(home.join(".local/share/flatpak/exports/bin"));
        }
    }
    roots.sort();
    roots.dedup();
    let mut found = Vec::new();
    for root in roots {
        let Ok(entries) = std::fs::read_dir(&root) else { continue };
        for e in entries.flatten() {
            let dir = e.path();
            let name = dir.file_name().map(|n| n.to_string_lossy().to_lowercase()).unwrap_or_default();
            let Some((label, key)) = KNOWN.iter().find(|(_, key)| name.replace(' ', "").contains(key)) else { continue };
            // Un programme posé tel quel (AppImage, raccourci Flatpak), ou son dossier d'installation.
            let program = if dir.is_file() { is_program(&dir).then(|| dir.clone()) } else { program_in(&dir, key) };
            if let Some(program) = program {
                found.push((label.to_string(), program));
            }
        }
    }
    // Linux : trancheurs installés par le gestionnaire de paquets, cherchés par leur nom exact
    // (un mot comme « orca » désigne aussi d'autres programmes).
    if cfg!(all(unix, not(target_os = "macos"))) {
        let path = std::env::var_os("PATH").unwrap_or_default();
        for (label, name) in LINUX_PROGRAMS {
            if let Some(p) = std::env::split_paths(&path).map(|d| d.join(name)).find(|p| is_program(p)) {
                found.push((label.to_string(), p));
            }
        }
    }
    found.sort();
    found.dedup_by(|a, b| a.0 == b.0);
    found
}

/// Le programme d'un trancheur dans son dossier d'installation : une application macOS telle
/// quelle, sinon un exécutable (.exe sous Windows) dont le nom contient `key`, jusqu'à deux
/// sous-dossiers plus bas.
fn program_in(dir: &Path, key: &str) -> Option<PathBuf> {
    if dir.extension().is_some_and(|x| x.eq_ignore_ascii_case("app")) {
        return Some(dir.to_path_buf());
    }
    let mut stack = vec![(dir.to_path_buf(), 0)];
    let mut best: Option<PathBuf> = None;
    while let Some((d, depth)) = stack.pop() {
        let Ok(entries) = std::fs::read_dir(&d) else { continue };
        for e in entries.flatten() {
            let p = e.path();
            if p.is_dir() {
                if depth < 2 {
                    stack.push((p, depth + 1));
                }
                continue;
            }
            let is_exe = is_program(&p);
            let stem = p.file_stem().map(|s| s.to_string_lossy().to_lowercase().replace([' ', '-', '_'], "")).unwrap_or_default();
            let helper = ["uninst", "update", "crash", "helper", "console", "gcodeviewer"].iter().any(|w| stem.contains(w));
            if is_exe && stem.contains(key) && !helper && best.as_ref().is_none_or(|b| p.components().count() < b.components().count()) {
                best = Some(p);
            }
        }
    }
    best
}

/// La commande qui ouvre `file` dans le trancheur.
pub fn command(slicer: &Path, file: &Path) -> Command {
    if slicer.extension().is_some_and(|x| x.eq_ignore_ascii_case("app")) {
        let mut c = Command::new("open");
        c.arg("-a").arg(slicer).arg(file);
        c
    } else {
        let mut c = Command::new(slicer);
        c.arg(file);
        if let Some(dir) = slicer.parent() {
            c.current_dir(dir);
        }
        c
    }
}

/// Fichier temporaire à envoyer : un nom libre dans le dossier d'Orbite, l'ancien pouvant être
/// encore ouvert dans le trancheur.
pub fn temp_file(stem: &str, format: Format) -> Result<PathBuf> {
    let dir = std::env::temp_dir().join("Orbite");
    std::fs::create_dir_all(&dir).context("Dossier temporaire inaccessible")?;
    let clean: String = stem.chars().map(|c| if c.is_alphanumeric() || "-_ ".contains(c) { c } else { '_' }).collect();
    let clean = if clean.trim().is_empty() { "modele".to_string() } else { clean };
    for k in 0..100 {
        let name = if k == 0 { format!("{clean}.{}", format.ext()) } else { format!("{clean}-{k}.{}", format.ext()) };
        let p = dir.join(name);
        // Un fichier qu'on peut rouvrir en écriture n'est pas tenu par le trancheur.
        if !p.exists() || std::fs::OpenOptions::new().write(true).open(&p).is_ok() {
            return Ok(p);
        }
    }
    anyhow::bail!("Aucun nom de fichier temporaire libre")
}

impl App {
    /// Programme du trancheur à utiliser.
    fn slicer_program(&self) -> Option<PathBuf> {
        self.s.slicer.path.clone().filter(|p| p.exists()).or_else(|| self.slicer.found.as_ref()?.first().map(|f| f.1.clone()))
    }

    pub(super) fn slicer_controls(&mut self, ui: &mut egui::Ui) {
        let ctx = ui.ctx().clone();
        if self.slicer.found.is_none() {
            self.slicer.found = Some(detect());
        }
        theme::heading(ui, "Trancheur");
        let program = self.slicer_program();
        ui.horizontal(|ui| {
            let label = match &program {
                Some(p) => format!("Ouvrir dans {}", slicer_name(p)),
                None => "Choisir le trancheur…".to_string(),
            };
            let enabled = !self.slicer.busy() && self.model.is_some();
            if ui
                .add_enabled(enabled, egui::Button::new(RichText::new(label).strong()))
                .on_hover_text("Enregistre le modèle tel qu'affiché dans un fichier temporaire et l'ouvre dans le logiciel de tranchage")
                .clicked()
            {
                match program.clone() {
                    Some(p) => self.send_to_slicer(&ctx, p),
                    None => {
                        if let Some(p) = self.choose_slicer() {
                            self.send_to_slicer(&ctx, p);
                        }
                    }
                }
            }
            if self.slicer.busy() {
                ui.spinner();
            }
        });
        ui.horizontal(|ui| {
            let found = self.slicer.found.clone().unwrap_or_default();
            let current = self.slicer_program();
            egui::ComboBox::from_id_salt("trancheur")
                .selected_text(current.as_deref().map_or_else(|| "Aucun trouvé".to_string(), slicer_name))
                .width(((ui.available_width() - 12.0) * 0.6).max(80.0))
                .show_ui(ui, |ui| {
                    for (name, path) in &found {
                        if ui.selectable_label(current.as_ref() == Some(path), name).on_hover_text(path.to_string_lossy()).clicked() {
                            self.s.slicer.path = Some(path.clone());
                        }
                    }
                    if ui.selectable_label(false, "Autre programme…").clicked() {
                        self.choose_slicer();
                    }
                });
            egui::ComboBox::from_id_salt("format_trancheur").selected_text(self.s.slicer.format.label()).width((ui.available_width() - 4.0).max(60.0)).show_ui(ui, |ui| {
                for f in [Format::StlBinary, Format::ThreeMf, Format::Obj] {
                    ui.selectable_value(&mut self.s.slicer.format, f, f.label());
                }
            });
        });
        if let Some(p) = &program {
            ui.label(RichText::new(p.to_string_lossy()).small().color(theme::WEAK));
        }
    }

    fn choose_slicer(&mut self) -> Option<PathBuf> {
        let mut d = rfd::FileDialog::new().set_title("Programme du trancheur");
        if cfg!(windows) {
            d = d.add_filter("Programme", &["exe"]);
            if let Some(pf) = std::env::var_os("ProgramFiles") {
                d = d.set_directory(pf);
            }
        }
        let path = if cfg!(target_os = "macos") { d.set_directory("/Applications").pick_folder() } else { d.pick_file() }?;
        self.s.slicer.path = Some(path.clone());
        Some(path)
    }

    fn send_to_slicer(&mut self, ctx: &egui::Context, program: PathBuf) {
        let Some(model) = self.model.clone() else { return };
        if self.slicer.busy() {
            return;
        }
        let format = self.s.slicer.format;
        let up = self.up();
        let stem = model.path.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_else(|| "modele".into());
        let (tx, rx) = channel();
        let ctx2 = ctx.clone();
        std::thread::spawn(move || {
            let result = (|| {
                let file = temp_file(&stem, format)?;
                export::save(&model.mesh, up, model.unit_mm, format, &file)?;
                command(&program, &file).spawn().with_context(|| format!("Impossible de lancer {}", program.display()))?;
                Ok(slicer_name(&program))
            })();
            let _ = tx.send(result);
            ctx2.request_repaint();
        });
        self.slicer.job = Some(rx);
    }

    pub(super) fn poll_slicer(&mut self, ctx: &egui::Context) {
        let Some(rx) = &self.slicer.job else { return };
        let Ok(result) = rx.try_recv() else { return };
        self.slicer.job = None;
        match result {
            Ok(name) => self.toast(ctx, format!("Modèle envoyé à {name}"), false, None),
            Err(e) => self.toast(ctx, format!("Échec de l'envoi au trancheur : {e:#}"), true, None),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn slicers_are_named_from_their_program() {
        assert_eq!(slicer_name(Path::new(r"C:\Program Files\LycheeSlicer\LycheeSlicer.exe")), "Lychee Slicer");
        assert_eq!(slicer_name(Path::new(r"C:\Program Files\CHITUBOX\CHITUBOX.exe")), "CHITUBOX");
        assert_eq!(slicer_name(Path::new("/Applications/PrusaSlicer.app")), "PrusaSlicer");
        // Les barres obliques inverses ne séparent les dossiers que sous Windows.
        #[cfg(windows)]
        assert_eq!(slicer_name(Path::new(r"D:\Outils\MonTrancheur.exe")), "MonTrancheur");
    }

    #[test]
    fn the_program_is_found_in_its_folder_but_not_its_helpers() {
        let root = std::env::temp_dir().join(format!("orbite-trancheur-{}", std::process::id()));
        let dir = root.join("Prusa3D").join("PrusaSlicer");
        std::fs::create_dir_all(&dir).unwrap();
        for f in ["prusa-slicer-console.exe", "prusa-gcodeviewer.exe", "unins000.exe", "prusa-slicer.exe"] {
            std::fs::write(dir.join(f), b"").unwrap();
            #[cfg(unix)]
            {
                use std::os::unix::fs::PermissionsExt;
                std::fs::set_permissions(dir.join(f), std::fs::Permissions::from_mode(0o755)).unwrap();
            }
        }
        let found = program_in(&root.join("Prusa3D"), "prusa");
        std::fs::remove_dir_all(&root).ok();
        assert_eq!(found.unwrap().file_name().unwrap(), "prusa-slicer.exe");
    }

    #[test]
    fn the_file_is_opened_by_the_program_or_the_mac_application() {
        let file = Path::new("modele.stl");
        let c = command(Path::new(r"C:\Program Files\LycheeSlicer\LycheeSlicer.exe"), file);
        assert!(c.get_program().to_string_lossy().ends_with("LycheeSlicer.exe"));
        assert_eq!(c.get_args().collect::<Vec<_>>(), [file.as_os_str()]);
        let c = command(Path::new("/Applications/Lychee Slicer.app"), file);
        assert_eq!(c.get_program(), "open");
        assert_eq!(c.get_args().count(), 3);
    }

    #[test]
    fn temporary_files_get_a_clean_name() {
        let p = temp_file("loup / v2: final", Format::StlBinary).unwrap();
        let name = p.file_name().unwrap().to_string_lossy().into_owned();
        assert!(name.starts_with("loup _ v2_ final") && name.ends_with(".stl"), "{name}");
    }
}
