//! Choix explicite du contrôle rapide ou complet, sans modifier le modèle.

use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

#[derive(Default)]
pub struct Progress {
    cancelled: AtomicBool,
    work: AtomicUsize,
    intersections: AtomicUsize,
    total_work: AtomicUsize,
    searches: AtomicUsize,
    phase: Mutex<String>,
    detail: Mutex<String>,
}

pub struct Snapshot {
    pub phase: String,
    pub detail: String,
    pub work: usize,
    pub total_work: usize,
    pub searches: usize,
    pub intersections: usize,
}

impl Progress {
    pub fn cancel(&self) {
        self.cancelled.store(true, Ordering::Relaxed);
    }
    pub fn cancelled(&self) -> bool {
        self.cancelled.load(Ordering::Relaxed)
    }
    pub fn counts(&self) -> (usize, usize) {
        (
            self.work.load(Ordering::Relaxed),
            self.intersections.load(Ordering::Relaxed),
        )
    }
    pub fn snapshot(&self) -> Snapshot {
        let (work, intersections) = self.counts();
        Snapshot {
            phase: self.phase.lock().unwrap().clone(),
            detail: self.detail.lock().unwrap().clone(),
            work,
            intersections,
            total_work: self.total_work.load(Ordering::Relaxed),
            searches: self.searches.load(Ordering::Relaxed),
        }
    }
}

#[derive(Clone, Copy, Default)]
pub enum Analysis<'a> {
    #[default]
    Quick,
    QuickWith(&'a Progress),
    Complete(&'a Progress),
}

impl<'a> Analysis<'a> {
    fn control(self) -> Option<&'a Progress> {
        match self {
            Self::Quick => None,
            Self::QuickWith(p) | Self::Complete(p) => Some(p),
        }
    }
    pub(super) fn phase(self, label: &str) {
        if let Some(p) = self.control() {
            *p.phase.lock().unwrap() = label.to_owned();
            p.detail.lock().unwrap().clear();
        }
    }
    pub(crate) fn detail(self, label: &str) {
        if let Some(p) = self.control() {
            *p.detail.lock().unwrap() = label.to_owned();
        }
    }
    pub(super) fn begin_search(self) {
        if let Some(p) = self.control() {
            p.work.store(0, Ordering::Relaxed);
            p.intersections.store(0, Ordering::Relaxed);
            p.searches.fetch_add(1, Ordering::Relaxed);
        }
        self.detail("Recherche des croisements");
    }
    pub fn cancelled(self) -> bool {
        self.control().is_some_and(Progress::cancelled)
    }
    pub fn ensure_active(self) -> anyhow::Result<()> {
        anyhow::ensure!(!self.cancelled(), "Calcul annulé ; le modèle est conservé");
        Ok(())
    }
    pub(super) fn update(self, work: usize, intersections: usize) {
        if let Some(p) = self.control() {
            let previous = p.work.swap(work, Ordering::Relaxed);
            p.total_work
                .fetch_add(work.saturating_sub(previous), Ordering::Relaxed);
            p.intersections.store(intersections, Ordering::Relaxed);
        }
    }
}

/// Chronomètre des étapes, pour savoir où part le temps d'une réparation. Il ne fait rien tant que
/// la variable d'environnement `ORBITE_TEMPS` n'est pas définie ; `orbite --repair-all` affiche alors
/// le temps cumulé de chaque étape, rangé sous l'étape qui l'a appelée.
pub mod timing {
    use std::cell::RefCell;
    use std::sync::{Mutex, OnceLock};
    use std::time::{Duration, Instant};

    fn enabled() -> bool {
        static ON: OnceLock<bool> = OnceLock::new();
        *ON.get_or_init(|| std::env::var_os("ORBITE_TEMPS").is_some())
    }

    /// Chemin, durée cumulée, nombre de passages, dans l'ordre du premier passage.
    static TOTALS: Mutex<Vec<(String, Duration, usize)>> = Mutex::new(Vec::new());
    thread_local!(static PATH: RefCell<Vec<&'static str>> = const { RefCell::new(Vec::new()) });

    pub struct Span(Option<(Instant, String)>);

    /// Compte le temps jusqu'à la fin du bloc qui garde la valeur rendue.
    pub fn span(label: &'static str) -> Span {
        if !enabled() {
            return Span(None);
        }
        let path = PATH.with(|p| {
            let mut p = p.borrow_mut();
            p.push(label);
            p.join(" > ")
        });
        Span(Some((Instant::now(), path)))
    }

    impl Drop for Span {
        fn drop(&mut self) {
            let Some((start, path)) = self.0.take() else { return };
            let elapsed = start.elapsed();
            PATH.with(|p| p.borrow_mut().pop());
            let mut totals = TOTALS.lock().unwrap();
            match totals.iter_mut().find(|(p, ..)| *p == path) {
                Some((_, total, count)) => {
                    *total += elapsed;
                    *count += 1;
                }
                None => totals.push((path, elapsed, 1)),
            }
        }
    }

    /// Le tableau des temps, vide si le chronomètre est éteint.
    pub fn summary() -> String {
        TOTALS
            .lock()
            .unwrap()
            .iter()
            .map(|(path, total, count)| format!("TEMPS {:>10.3} s {:>4}× {path}\n", total.as_secs_f64(), count))
            .collect()
    }
}
