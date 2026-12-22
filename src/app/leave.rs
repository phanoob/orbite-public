//! Retouches pas encore exportées : Orbite demande avant de les perdre, à la fermeture de la
//! fenêtre ou à l'ouverture d'un autre fichier.

use super::*;
use std::collections::HashSet;
use std::sync::Weak;

/// Ce que l'utilisateur voulait faire, en attente de sa réponse.
pub(super) enum Leaving {
    Close,
    Open(PathBuf),
    Lithophane,
}

#[derive(Default)]
pub(super) struct Guard {
    asked: Option<Leaving>,
    /// « Fermer sans exporter » a été choisi : la fermeture suivante passe.
    close_allowed: bool,
    /// Version du modèle en cours d'export, avec le morceau choisi s'il n'est pas entier.
    exporting: Option<(Weak<Model>, Option<Piece>)>,
    /// Morceaux déjà exportés d'une version : une fois tous exportés, elle l'est aussi.
    pieces: Option<(Weak<Model>, HashSet<Piece>)>,
    exported: Option<Weak<Model>>,
}

/// Un morceau parmi `total`.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub(super) struct Piece {
    pub index: usize,
    pub total: usize,
}

impl App {
    /// Le modèle montré a des retouches qui ne sont dans aucun fichier.
    fn unsaved(&self) -> bool {
        let Some(model) = &self.model else { return false };
        !self.history.is_empty() && !self.leave.exported.as_ref().is_some_and(|w| w.as_ptr() == Arc::as_ptr(model))
    }

    /// Un export commence : tout le modèle, ou un seul morceau.
    pub(super) fn export_started(&mut self, model: &Arc<Model>, piece: Option<Piece>) {
        self.leave.exporting = Some((Arc::downgrade(model), piece));
    }

    pub(super) fn export_ended(&mut self, ok: bool) {
        let Some((model, piece)) = self.leave.exporting.take().filter(|_| ok) else { return };
        if let Some(piece) = piece {
            let done = match &mut self.leave.pieces {
                Some((of, done)) if of.ptr_eq(&model) => done,
                other => &mut other.insert((model.clone(), HashSet::new())).1,
            };
            done.insert(piece);
            if done.iter().filter(|p| p.total == piece.total).count() < piece.total {
                return;
            }
        }
        self.leave.exported = Some(model);
    }

    /// Pose la question s'il y a des retouches à perdre. Faux : on peut continuer.
    pub(super) fn must_ask(&mut self, what: Leaving) -> bool {
        let ask = self.unsaved();
        if ask {
            self.leave.asked = Some(what);
        }
        ask
    }

    /// La question est affichée : les raccourcis du clavier attendent.
    pub(super) fn asking(&self) -> bool {
        self.leave.asked.is_some()
    }

    /// Retient la fenêtre si on la ferme avec des retouches non exportées.
    pub(super) fn watch_closing(&mut self, ctx: &egui::Context) {
        if ctx.input(|i| i.viewport().close_requested()) && !self.leave.close_allowed && self.must_ask(Leaving::Close) {
            ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
        }
    }

    pub(super) fn leave_question(&mut self, ctx: &egui::Context) {
        let Some(what) = &self.leave.asked else { return };
        let go = match what {
            Leaving::Close => "Fermer sans exporter",
            Leaving::Open(_) | Leaving::Lithophane => "Continuer sans exporter",
        };
        let name = self.model.as_ref().map(|m| m.name.clone()).unwrap_or_default();
        let count = self.history.len();
        let format = self.s.last_format;
        let (mut stay, mut leave, mut export) = (false, false, false);
        let modal = egui::Modal::new(egui::Id::unique("retouches-non-exportees")).show(ctx, |ui| {
            ui.set_width(430.0);
            ui.label(RichText::new("Retouches non exportées").strong().size(17.0).color(theme::TEXT));
            ui.add_space(6.0);
            let lost = if count > 1 { format!("{count} retouches ne sont dans aucun fichier et seront perdues.") } else { "Une retouche n'est dans aucun fichier et sera perdue.".to_owned() };
            ui.label(format!("« {name} » : {lost}"));
            ui.add_space(14.0);
            ui.horizontal(|ui| {
                stay = ui.button("Annuler").clicked();
                export = ui.button(format!("Exporter en {}…", format.label())).clicked();
                leave = ui.button(go).clicked();
            });
        });
        if leave {
            match self.leave.asked.take() {
                Some(Leaving::Close) => {
                    self.leave.close_allowed = true;
                    ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                }
                Some(Leaving::Open(path)) => self.open_now(ctx, path),
                Some(Leaving::Lithophane) => self.generate_lithophane(ctx),
                None => {}
            }
        } else if stay || export || modal.should_close() {
            self.leave.asked = None;
            if export {
                self.export(ctx, format);
            }
        }
    }
}
