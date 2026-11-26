//! Onglet Modèle › Réparer un dossier : la réparation de chaque fichier tourne en fond, un par un,
//! sans toucher au modèle affiché.

use super::App;
use crate::batch::{self, Entry, Outcome};
use crate::repair::Progress;
use crate::theme;
use eframe::egui::{self, RichText};
use std::path::{Path, PathBuf};
use std::sync::mpsc::{Receiver, channel};
use std::sync::Arc;

enum Message {
    /// Numéro (à partir de 0) et nom du fichier commencé.
    Started(usize, String),
    Done(Entry),
    Finished(Result<PathBuf, String>),
}

pub struct BatchJob {
    pub(super) out_dir: PathBuf,
    total: usize,
    progress: Arc<Progress>,
    current: Option<(usize, String)>,
    receiver: Receiver<Message>,
    pub(super) entries: Vec<Entry>,
    /// Bilan écrit (ou l'erreur), une fois tout traité.
    pub(super) finished: Option<Result<PathBuf, String>>,
}

impl BatchJob {
    pub(super) fn running(&self) -> bool {
        self.finished.is_none()
    }
}

/// Dernier dossier traité et ses résultats, gardés à l'écran jusqu'au suivant.
#[derive(Default)]
pub struct BatchPanel {
    pub(super) job: Option<BatchJob>,
    error: Option<String>,
}

impl App {
    /// Lance la réparation de tous les modèles de `dir`, écrits dans `dir\Réparés`.
    pub(super) fn start_batch(&mut self, ctx: &egui::Context, dir: &Path) {
        if self.batch.job.as_ref().is_some_and(BatchJob::running) {
            return;
        }
        self.batch.error = None;
        let files = match batch::files_in(dir) {
            Ok(f) if f.is_empty() => {
                self.batch.error = Some(format!("Aucun modèle 3D dans {}", dir.display()));
                return;
            }
            Ok(f) => f,
            Err(e) => {
                self.batch.error = Some(format!("Lecture du dossier impossible : {e}"));
                return;
            }
        };
        let out_dir = dir.join(batch::OUTPUT_DIR);
        let progress = Arc::new(Progress::default());
        let (tx, rx) = channel();
        let total = files.len();
        let remove_small = self.s.remove_small;
        {
            let progress = progress.clone();
            let out_dir = out_dir.clone();
            let ctx = ctx.clone();
            std::thread::spawn(move || {
                let mut entries = Vec::new();
                for (i, file) in files.iter().enumerate() {
                    let name = file.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
                    let _ = tx.send(Message::Started(i, name));
                    ctx.request_repaint();
                    let entry = batch::repair_file(file, &out_dir, remove_small, &progress);
                    entries.push(entry.clone());
                    let _ = tx.send(Message::Done(entry));
                    ctx.request_repaint();
                }
                let report = batch::write_report(&out_dir, &entries).map_err(|e| e.to_string());
                let _ = tx.send(Message::Finished(report));
                ctx.request_repaint();
            });
        }
        self.batch.job = Some(BatchJob { out_dir, total, progress, current: None, receiver: rx, entries: Vec::new(), finished: None });
    }

    fn poll_batch(&mut self, ctx: &egui::Context) {
        let Some(job) = &mut self.batch.job else { return };
        while let Ok(message) = job.receiver.try_recv() {
            match message {
                Message::Started(i, name) => job.current = Some((i, name)),
                Message::Done(entry) => job.entries.push(entry),
                Message::Finished(report) => {
                    job.current = None;
                    job.finished = Some(report);
                }
            }
        }
        if job.running() {
            // L'étape en cours change sans message : rafraîchir de temps en temps.
            ctx.request_repaint_after(std::time::Duration::from_millis(400));
        }
    }

    pub(super) fn batch_controls(&mut self, ui: &mut egui::Ui) {
        let ctx = ui.ctx().clone();
        self.poll_batch(&ctx);
        theme::heading(ui, "Réparer un dossier");
        ui.label(
            RichText::new("Répare tous les modèles d'un dossier, un par un, avec le contrôle complet. Les originaux ne sont pas modifiés : les réparés vont dans le sous-dossier « Réparés », avec un bilan Bilan.csv.")
                .small()
                .color(theme::WEAK),
        );
        let running = self.batch.job.as_ref().is_some_and(BatchJob::running);
        if !running && ui.button("Choisir un dossier…").clicked() {
            let mut dialog = rfd::FileDialog::new().set_title("Dossier de modèles à réparer");
            if let Some(dir) = self.model.as_ref().and_then(|m| m.path.parent()).filter(|p| p.is_dir()) {
                dialog = dialog.set_directory(dir);
            }
            if let Some(dir) = dialog.pick_folder() {
                self.start_batch(&ctx, &dir);
            }
        }
        if let Some(error) = &self.batch.error {
            ui.label(RichText::new(error).small().color(theme::DANGER));
        }
        let Some(job) = &self.batch.job else { return };
        if let Some((i, name)) = &job.current {
            let status = job.progress.snapshot();
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label(RichText::new(format!("{}/{} : {name}", i + 1, job.total)).strong());
            });
            if !status.phase.is_empty() {
                ui.label(RichText::new(format!("{} · {}", status.phase, status.detail)).small().color(theme::WEAK));
            }
            if ui.button("Annuler le dossier").on_hover_text("Arrête après l'étape en cours ; les fichiers déjà réparés restent écrits.").clicked() {
                job.progress.cancel();
            }
        }
        if let Some(finished) = &job.finished {
            ui.label(RichText::new(batch::summary(&job.entries)).strong().color(theme::TEXT));
            match finished {
                Ok(path) => {
                    ui.label(RichText::new(format!("Bilan : {}", path.display())).small().color(theme::WEAK));
                }
                Err(e) => {
                    ui.label(RichText::new(format!("Bilan impossible à écrire : {e}")).small().color(theme::DANGER));
                }
            }
        }
        egui::Grid::new("dossier").num_columns(2).spacing(egui::vec2(10.0, 2.0)).show(ui, |ui| {
            for e in &job.entries {
                let color = match e.outcome {
                    Outcome::Repaired | Outcome::AlreadyReady => theme::SUCCESS,
                    Outcome::RepairedWithCaution | Outcome::Cancelled => theme::WEAK,
                    Outcome::NotRecovered | Outcome::Failed => theme::DANGER,
                };
                ui.label(RichText::new(e.name()).small()).on_hover_text(&e.detail);
                ui.label(RichText::new(format!("{} · {:.0} s", e.outcome.label(), e.seconds)).small().color(color)).on_hover_text(&e.detail);
                ui.end_row();
            }
        });
        if job.finished.is_some() && job.out_dir.is_dir() && ui.button("Ouvrir le dossier des réparés").clicked() {
            let _ = std::process::Command::new("explorer").arg(&job.out_dir).spawn();
        }
    }
}
