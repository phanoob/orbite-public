//! Onglet Découpe : couper le modèle en deux selon un plan, avec des tenons d'assemblage.

use super::{App, Edit, fmt_ms};
use crate::cut::{self, Axis, Params, Pieces, Plane, Section, Shape};
use crate::export::{self, Format};
use crate::mesh::Model;
use crate::theme;
use eframe::egui::{self, Color32, RichText, Stroke};
use glam::{DQuat, DVec3, Mat4, Vec3};
use std::sync::mpsc::channel;
use std::sync::{Arc, OnceLock, Weak};

/// État de l'onglet (les réglages eux-mêmes sont dans `Settings::cut`).
#[derive(Default)]
pub struct Panel {
    /// Modèle pour lequel la position du plan a été initialisée.
    for_model: usize,
    /// Coupes lancées, pour retrouver les morceaux du modèle affiché et les réglages d'une coupe.
    done: Vec<Done>,
    /// Modèle déjà coupé que l'on recoupe (« Couper encore ») : le plan de coupe reste affiché.
    again: Option<Weak<Model>>,
    /// Points cliqués sur les sections à couper (coordonnées du maillage) ; vide : toutes.
    pub(super) picks: Vec<DVec3>,
    /// Sommets soudés du modèle, et section du plan actuel (ou pourquoi elle est illisible).
    weld: Option<(usize, Arc<Vec<u32>>)>,
    section: Option<((usize, [u64; 6]), Result<Arc<Section>, String>)>,
    /// Aperçu de la section : clé (modèle, plan) et traits.
    preview: Option<((usize, [u64; 6]), Arc<Vec<[Vec3; 2]>>)>,
    /// Vue de la dernière image (zone et projection), pour viser les poignées du gizmo.
    pub(super) view: Option<(egui::Rect, Mat4)>,
    pub(super) hover: Option<Handle>,
    drag: Option<Drag>,
}

/// Poignée du gizmo de coupe.
#[derive(Clone, Copy, PartialEq, Debug)]
pub(super) enum Handle {
    /// Flèche d'un axe X, Y ou Z : déplace le centre du plan le long de cet axe.
    Move(usize),
    /// Anneau : incline le plan autour de l'un des deux autres axes (comme `Params::tilt_deg`).
    Tilt(usize),
}

/// Une coupe lancée.
struct Done {
    /// Modèle coupé : le résultat le suit dans l'historique.
    source: Weak<Model>,
    params: Params,
    picks: Vec<DVec3>,
    /// Une fois la coupe faite : adresse des sommets du résultat (pour le reconnaître) et morceaux.
    result: Arc<OnceLock<(usize, Arc<Pieces>)>>,
}

#[derive(Clone, Copy)]
struct Drag {
    handle: Handle,
    start: egui::Pos2,
    params: Params,
    /// Pixels parcourus à l'écran pour 1 mm de position ou 1 radian d'inclinaison.
    rate: egui::Vec2,
    /// Anneau tenu, dans les réglages actuels : il change de numéro quand le plan change d'axe.
    shown: Handle,
}

/// Gizmo projeté à l'écran.
pub(super) struct Gizmo {
    pub(super) center: egui::Pos2,
    /// Flèches X, Y, Z : bout à l'écran et pixels pour 1 mm ; absente quand l'axe pointe vers l'œil.
    pub(super) arrows: [Option<(egui::Pos2, egui::Vec2)>; 3],
    /// Points des deux anneaux, avec les pixels parcourus pour 1 radian en chaque point.
    pub(super) rings: [Vec<(egui::Pos2, egui::Vec2)>; 2],
}

/// Projection d'un point du modèle à l'écran.
#[derive(Clone, Copy)]
pub(super) struct OnScreen {
    pub(super) rect: egui::Rect,
    pub(super) mvp: Mat4,
    /// Diagonale du modèle.
    pub(super) diag: f64,
}

impl OnScreen {
    fn point(&self, q: DVec3) -> Option<egui::Pos2> {
        let v = self.mvp * q.as_vec3().extend(1.0);
        (v.w > 1e-6).then(|| crate::diagnostics::screen(v, self.rect))
    }

    /// Pixels parcourus pour un petit pas `d` à partir de `q`, ramenés à un pas unité.
    fn rate(&self, q: DVec3, d: DVec3) -> Option<egui::Vec2> {
        let h = self.diag * 1e-4 / d.length().max(1e-12);
        Some((self.point(q + d * h)? - self.point(q)?) / h as f32)
    }
}

/// Flèches X, Y, Z d'un gizmo.
pub(super) struct Arrows {
    pub(super) center: egui::Pos2,
    /// Bout à l'écran et pixels pour 1 mm ; absente quand l'axe pointe vers l'œil.
    pub(super) arrows: [Option<(egui::Pos2, egui::Vec2)>; 3],
    /// Longueur du modèle vue sur 100 pixels au centre.
    per_100px: f64,
}

impl Arrows {
    /// Taille fixe à l'écran, quel que soit le zoom.
    pub(super) fn at(on_screen: OnScreen, c: DVec3, unit_mm: f32) -> Option<Self> {
        let OnScreen { rect, mvp, .. } = on_screen;
        let center = on_screen.point(c)?;
        let clip = mvp * c.as_vec3().extend(1.0);
        let ndc = clip.truncate() / clip.w;
        let side = mvp.inverse().project_point3(ndc + Vec3::new(200.0 / rect.width().max(1.0), 0.0, 0.0));
        let per_100px = f64::from((side - c.as_vec3()).length());
        if !per_100px.is_finite() || per_100px <= 0.0 {
            return None;
        }
        let len = per_100px * 1.25;
        let mm = 1.0 / f64::from(unit_mm);
        let arrows = [DVec3::X, DVec3::Y, DVec3::Z].map(|e| {
            let tip = on_screen.point(c + e * len)?;
            ((tip - center).length() > 16.0).then_some(())?;
            Some((tip, on_screen.rate(c, e * mm)?))
        });
        Some(Self { center, arrows, per_100px })
    }

    /// Flèche sous le pointeur, avec ses pixels pour 1 mm.
    pub(super) fn pick(&self, pos: egui::Pos2) -> Option<(usize, egui::Vec2)> {
        (0..3)
            .filter_map(|j| self.arrows[j].map(|(tip, rate)| (segment_distance(pos, self.center, tip), j, rate)))
            .filter(|a| a.0 < 9.0 && a.2.length() > 0.05)
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|a| (a.1, a.2))
    }

    pub(super) fn paint(&self, p: &egui::Painter, active: Option<usize>) {
        paint_arrows(p, self.center, &self.arrows, active);
    }
}

/// Flèches X, Y, Z et leur centre ; celle survolée ou tenue en clair.
fn paint_arrows(p: &egui::Painter, center: egui::Pos2, arrows: &[Option<(egui::Pos2, egui::Vec2)>; 3], active: Option<usize>) {
    for (j, arrow) in arrows.iter().enumerate() {
        let Some((tip, _)) = *arrow else { continue };
        let on = active == Some(j);
        let color = if on { axis_color(j).lerp_to_gamma(Color32::WHITE, 0.45) } else { axis_color(j) };
        let d = (tip - center).normalized();
        let base = tip - d * 15.0;
        p.line_segment([center, base], Stroke::new(if on { 4.5 } else { 3.0 }, color));
        let side = d.rot90() * 6.5;
        p.add(egui::Shape::convex_polygon(vec![tip, base + side, base - side], color, Stroke::NONE));
    }
    p.circle_filled(center, 4.5, CENTER);
}

/// Valeur en cours, à côté du pointeur.
pub(super) fn paint_value(p: &egui::Painter, pos: egui::Pos2, text: String) {
    let galley = p.layout_no_wrap(text, egui::FontId::proportional(14.0), theme::TEXT);
    let r = egui::Rect::from_min_size(pos + egui::vec2(18.0, -22.0 - galley.size().y), galley.size()).expand(5.0);
    p.rect_filled(r, 5.0, Color32::from_black_alpha(200));
    p.galley(r.min + egui::vec2(5.0, 5.0), galley, theme::TEXT);
}

impl Gizmo {
    /// Poignée sous le pointeur, avec son déplacement à l'écran par unité.
    pub(super) fn pick(&self, pos: egui::Pos2) -> Option<(Handle, egui::Vec2)> {
        let mut best: Option<(f32, Handle, egui::Vec2)> = None;
        for (j, arrow) in self.arrows.iter().enumerate() {
            if let Some((tip, rate)) = *arrow {
                // Les flèches passent devant les anneaux qu'elles croisent
                let d = segment_distance(pos, self.center, tip) - 3.0;
                if d < 6.0 && best.is_none_or(|b| d < b.0) {
                    best = Some((d, Handle::Move(j), rate));
                }
            }
        }
        for (i, ring) in self.rings.iter().enumerate() {
            for w in ring.windows(2) {
                let d = segment_distance(pos, w[0].0, w[1].0);
                if d < 8.0 && best.is_none_or(|b| d < b.0) {
                    best = Some((d, Handle::Tilt(i), w[0].1));
                }
            }
        }
        // Poignée vue par la tranche : trop peu de pixels par unité pour la régler finement
        best.filter(|b| b.2.length() > if matches!(b.1, Handle::Move(_)) { 0.05 } else { 20.0 }).map(|b| (b.1, b.2))
    }
}

fn segment_distance(p: egui::Pos2, a: egui::Pos2, b: egui::Pos2) -> f32 {
    let ab = b - a;
    let t = ((p - a).dot(ab) / ab.length_sq().max(1e-6)).clamp(0.0, 1.0);
    (a + ab * t - p).length()
}

/// Couleur habituelle des axes X, Y, Z.
fn axis_color(k: usize) -> Color32 {
    [Color32::from_rgb(230, 90, 90), Color32::from_rgb(105, 200, 105), Color32::from_rgb(85, 145, 240)][k]
}

const CENTER: Color32 = Color32::from_rgb(255, 160, 50);
/// Contour des sections choisies.
const PICKED: Color32 = Color32::from_rgb(255, 130, 30);

fn key(m: &Arc<Model>) -> usize {
    Arc::as_ptr(m) as usize
}

fn plane_of(m: &Model, p: &Params) -> Plane {
    p.plane(m.stats.min, m.stats.max, m.unit_mm)
}

/// Axes de rotation des deux anneaux. Même ordre que `Params::plane` : la seconde inclinaison
/// tourne l'axe de la première.
fn ring_axes(p: &Params) -> [DVec3; 2] {
    let axes = [DVec3::X, DVec3::Y, DVec3::Z];
    let k = p.axis.index();
    let (a1, a2) = (axes[(k + 1) % 3], axes[(k + 2) % 3]);
    [DQuat::from_axis_angle(a2, f64::from(p.tilt_deg[1]).to_radians()) * a1, a2]
}

fn plane_bits(plane: &Plane) -> [u64; 6] {
    [plane.origin.x, plane.origin.y, plane.origin.z, plane.normal.x, plane.normal.y, plane.normal.z].map(f64::to_bits)
}

impl App {
    /// Coupe dont le modèle affiché est le résultat.
    fn cut_done(&self) -> Option<&Done> {
        let previous = self.history.last()?;
        let m = self.model.as_ref()?;
        self.cut.done.iter().rev().find(|d| {
            d.source.as_ptr() == Arc::as_ptr(previous)
                && d.result.get().is_some_and(|(at, p)| *at == m.mesh.positions.as_ptr() as usize && p.of.len() == m.mesh.triangle_count())
        })
    }

    /// Le modèle affiché est le résultat d'une coupe : ses morceaux.
    pub(super) fn cut_result(&self) -> Option<Arc<Pieces>> {
        self.cut_done().and_then(|d| d.result.get()).map(|r| r.1.clone())
    }

    /// Le plan de coupe est réglable, même si le modèle affiché est déjà coupé (« Couper encore »).
    fn cutting_again(&self) -> bool {
        let (Some(a), Some(m)) = (&self.cut.again, &self.model) else { return false };
        a.as_ptr() == Arc::as_ptr(m)
    }

    /// « Refaire la coupe » : annule la dernière coupe et remet ses réglages.
    fn redo_cut(&mut self, ctx: &egui::Context, frame: &eframe::Frame) {
        let Some(d) = self.cut_done() else { return };
        let (params, picks) = (d.params, d.picks.clone());
        let before = self.model.clone();
        self.undo(ctx, frame);
        let Some(m) = self.model.clone() else { return };
        if before.is_some_and(|b| Arc::ptr_eq(&b, &m)) {
            return;
        }
        self.s.cut = params;
        self.cut.picks = picks;
        self.cut.for_model = key(&m);
        self.cut.again = Some(Arc::downgrade(&m));
    }

    /// Section du plan actuel, calculée à la demande et gardée tant que le plan ne bouge pas.
    fn cut_section(&mut self) -> Result<Arc<Section>, String> {
        let Some(m) = self.model.clone() else { return Err("Aucun modèle".into()) };
        let plane = plane_of(&m, &self.s.cut);
        let k = (key(&m), plane_bits(&plane));
        if let Some((sk, s)) = &self.cut.section
            && *sk == k
        {
            return s.clone();
        }
        let wid = match &self.cut.weld {
            Some((wk, w)) if *wk == key(&m) => w.clone(),
            _ => {
                let w = Arc::new(cut::weld_ids(&m.mesh));
                self.cut.weld = Some((key(&m), w.clone()));
                w
            }
        };
        let s = Section::new(&m.mesh, plane, &wid).map(Arc::new).map_err(|e| e.to_string());
        self.cut.section = Some((k, s.clone()));
        s
    }

    /// Îlots choisis (distincts) parmi ceux de la section actuelle.
    pub(super) fn cut_chosen(&mut self) -> Result<(Vec<usize>, usize), String> {
        let sec = self.cut_section()?;
        let mut c: Vec<usize> = self.cut.picks.iter().filter_map(|&q| sec.island_at(q)).collect();
        c.sort_unstable();
        c.dedup();
        Ok((c, sec.count()))
    }

    /// Clic dans la vue : ajoute ou retire la section sous le pointeur.
    fn toggle_section(&mut self, pos: egui::Pos2) {
        let Some((rect, mvp)) = self.cut.view else { return };
        let Some(m) = self.model.clone() else { return };
        let plane = plane_of(&m, &self.s.cut);
        let inverse = mvp.inverse();
        let x = (pos.x - rect.left()) / rect.width() * 2.0 - 1.0;
        let y = 1.0 - (pos.y - rect.top()) / rect.height() * 2.0;
        let near = inverse.project_point3(Vec3::new(x, y, 0.0)).as_dvec3();
        let far = inverse.project_point3(Vec3::new(x, y, 1.0)).as_dvec3();
        let d = far - near;
        let den = d.dot(plane.normal);
        if den.abs() < 1e-12 {
            return;
        }
        let t = (plane.origin - near).dot(plane.normal) / den;
        if !(0.0..=1.0).contains(&t) {
            return;
        }
        let q = near + d * t;
        let Ok(sec) = self.cut_section() else { return };
        let Some(i) = sec.island_at(q) else { return };
        let before = self.cut.picks.len();
        self.cut.picks.retain(|&p| sec.island_at(p) != Some(i));
        if self.cut.picks.len() == before {
            self.cut.picks.push(q);
        }
    }

    pub(super) fn cut_tab(&mut self, ui: &mut egui::Ui, frame: &eframe::Frame) {
        let ctx = ui.ctx().clone();
        let Some(m) = self.model.clone() else {
            ui.label(RichText::new("Ouvrez un modèle pour le couper en plusieurs morceaux.").color(theme::WEAK));
            return;
        };
        let busy = self.editing.is_some();
        let result = self.cut_result();
        let again = self.cutting_again();
        if !again {
            // Recoupe faite (ou modèle changé) : Ctrl+Z ramène ensuite à la liste des morceaux
            self.cut.again = None;
        }
        let st = m.stats_mm();
        let p = &mut self.s.cut;
        if self.cut.for_model != key(&m) && (result.is_none() || again) {
            self.cut.for_model = key(&m);
            p.position_mm = cut::middle_mm(&m, p.axis);
            p.offset_mm = [0.0; 2];
            self.cut.picks.clear();
        }

        ui.label(
            RichText::new("Pour imprimer une pièce plus grande que le plateau : deux morceaux fermés, à coller ou emboîter grâce aux tenons.")
                .small()
                .color(theme::WEAK),
        );
        if let Some(pieces) = result.clone().filter(|_| !again) {
            theme::heading(ui, "Morceaux coupés");
            let roles = pieces.roles();
            ui.label(
                RichText::new(format!("Le modèle affiché contient {} morceaux, écartés. Exportez-les un par un :", roles.len())).color(theme::TEXT),
            );
            let mut export = None;
            ui.add_enabled_ui(self.exporting.is_none(), |ui| {
                for (k, &r) in roles.iter().enumerate() {
                    let role = match r {
                        0 => "",
                        cut::PIN => " (tenons)",
                        cut::HOLE => " (trous)",
                        _ => " (tenons et trous)",
                    };
                    ui.menu_button(format!("Exporter le morceau {}{}…", k + 1, role), |ui| {
                        for f in Format::ALL {
                            if ui.button(f.label()).clicked() {
                                ui.close();
                                export = Some((k, f));
                            }
                        }
                    });
                }
            });
            if let Some((k, f)) = export {
                self.export_cut_piece(&ctx, f, k, pieces);
            }
            ui.add_space(6.0);
            let mut redo = false;
            ui.add_enabled_ui(!busy, |ui| {
                ui.horizontal(|ui| {
                    if ui.button("Couper encore").on_hover_text("Recouper l'un des morceaux, en gardant les autres : cliquez ensuite sur sa section dans la vue").clicked() {
                        self.cut.again = Some(Arc::downgrade(&m));
                    }
                    if ui.button("Refaire la coupe").on_hover_text("Annuler cette coupe et revenir au plan avec les mêmes réglages, pour l'ajuster").clicked() {
                        redo = true;
                    }
                });
            });
            if redo {
                self.redo_cut(&ctx, frame);
            }
            ui.label(
                RichText::new("L'onglet Modèle → Morceaux liste aussi chaque partie. Ctrl+Z défait une coupe à la fois.")
                    .small()
                    .color(theme::WEAK),
            );
            self.undo_controls(ui, frame);
            return;
        }

        if let Some(pieces) = &result {
            ui.label(
                RichText::new(format!(
                    "Déjà {} morceaux : cliquez dans la vue sur la section de celui à recouper, les autres restent entiers.",
                    pieces.count()
                ))
                .color(theme::TEXT),
            );
            if ui.small_button("Voir les morceaux").on_hover_text("Revenir à l'export des morceaux").clicked() {
                self.cut.again = None;
            }
        }
        theme::heading(ui, "Plan de coupe");
        let p = &mut self.s.cut;
        let before_axis = p.axis;
        ui.horizontal(|ui| {
            ui.label(RichText::new("Axe").color(theme::WEAK));
            for a in Axis::ALL {
                if theme::chip(ui, a.label(), p.axis == a).clicked() {
                    p.axis = a;
                }
            }
        });
        if p.axis != before_axis {
            p.position_mm = cut::middle_mm(&m, p.axis);
            p.offset_mm = [0.0; 2];
            self.cut.picks.clear();
        }
        let k = p.axis.index();
        let (lo, hi) = (st.min[k], st.max[k]);
        ui.label(RichText::new(format!("Position sur {} (de {} à {} mm)", p.axis.label(), super::num(lo), super::num(hi))).color(theme::WEAK));
        ui.add(egui::Slider::new(&mut p.position_mm, lo..=hi).max_decimals(2).suffix(" mm"));
        let others = [Axis::ALL[(k + 1) % 3].label(), Axis::ALL[(k + 2) % 3].label()];
        if p.offset_mm != [0.0; 2] {
            ui.horizontal(|ui| {
                let shift = |i: usize| format!("{} {}{} mm", others[i], if p.offset_mm[i] < 0.0 { "−" } else { "+" }, super::num(p.offset_mm[i].abs()));
                ui.label(RichText::new(format!("Centre décalé : {}, {}", shift(0), shift(1))).small().color(theme::WEAK))
                    .on_hover_text("Point par où passe le plan et autour duquel il s'incline. Sans inclinaison, il ne change pas la coupe.");
                if ui.small_button("Recentrer").clicked() {
                    p.offset_mm = [0.0; 2];
                }
            });
        }
        ui.collapsing("Incliner le plan", |ui| {
            for (i, other) in others.iter().enumerate() {
                ui.horizontal(|ui| {
                    ui.label(RichText::new(format!("Autour de {other}")).color(theme::WEAK));
                    ui.add(egui::Slider::new(&mut p.tilt_deg[i], -60.0..=60.0).max_decimals(1).suffix("°"));
                });
            }
            if p.tilt_deg != [0.0; 2] && ui.button("Remettre droit").clicked() {
                p.tilt_deg = [0.0; 2];
            }
        });
        ui.label(
            RichText::new(
                "Le plan et la section (en jaune) s'affichent dans la vue 3D. Faites glisser une flèche X, Y ou Z pour déplacer le plan, \
                 un anneau pour l'incliner (avec Ctrl : par pas de 1 mm ou de 5°).",
            )
            .small()
            .color(theme::WEAK),
        );

        theme::heading(ui, "Sections à couper");
        if self.cut.picks.is_empty() {
            ui.label(
                RichText::new(
                    "Toutes les parties traversées par le plan (en jaune) sont coupées. Pour n'en couper qu'une, \
                     par exemple le cou pour détacher la tête, cliquez dessus dans la vue : les autres restent entières.",
                )
                .small()
                .color(theme::WEAK),
            );
        } else {
            let text = match self.cut_chosen() {
                Ok((c, _)) if c.is_empty() => "Les sections choisies ne sont plus sur le plan : cliquez de nouveau sur celles à couper.".to_string(),
                Ok((c, total)) if c.len() == 1 => format!("1 section choisie sur {total} (en orange) : les autres parties restent entières."),
                Ok((c, total)) => format!("{} sections choisies sur {total} (en orange) : les autres parties restent entières.", c.len()),
                Err(e) => format!("Section illisible : {e}"),
            };
            ui.label(RichText::new(text).color(theme::TEXT));
            ui.horizontal(|ui| {
                ui.label(RichText::new("Cliquez sur une section pour l'ajouter ou la retirer.").small().color(theme::WEAK));
                if ui.small_button("Toutes").on_hover_text("Couper de nouveau toutes les sections").clicked() {
                    self.cut.picks.clear();
                }
            });
        }

        theme::heading(ui, "Tenons d'assemblage");
        let p = &mut self.s.cut;
        ui.checkbox(&mut p.pins, "Ajouter des tenons et leurs trous");
        if p.pins {
            ui.horizontal(|ui| {
                ui.label(RichText::new("Forme").color(theme::WEAK));
                if theme::chip(ui, "Ronds", p.shape == Shape::Round).clicked() {
                    p.shape = Shape::Round;
                }
                if theme::chip(ui, "Carrés", p.shape == Shape::Square).clicked() {
                    p.shape = Shape::Square;
                }
            });
            ui.horizontal(|ui| {
                ui.label(RichText::new("Nombre").color(theme::WEAK));
                if theme::chip(ui, "Auto", p.count.is_none()).on_hover_text("Selon la surface de chaque îlot de coupe").clicked() {
                    p.count = None;
                }
                if theme::chip(ui, "Choisi", p.count.is_some()).clicked() && p.count.is_none() {
                    p.count = Some(2);
                }
                if let Some(n) = &mut p.count {
                    ui.add(egui::DragValue::new(n).range(1..=12).suffix(" par îlot"));
                }
            });
            egui::Grid::new("tenons").num_columns(2).spacing(egui::vec2(10.0, 6.0)).show(ui, |ui| {
                ui.label(RichText::new(if p.shape == Shape::Round { "Diamètre" } else { "Côté" }).color(theme::WEAK));
                ui.add(egui::DragValue::new(&mut p.diameter_mm).speed(0.1).range(1.0..=40.0).max_decimals(1).suffix(" mm"));
                ui.end_row();
                ui.label(RichText::new("Hauteur").color(theme::WEAK));
                ui.add(egui::DragValue::new(&mut p.height_mm).speed(0.1).range(1.0..=50.0).max_decimals(1).suffix(" mm"));
                ui.end_row();
            });
            ui.label(RichText::new("Jeu d'assemblage").strong().color(theme::TEXT));
            ui.add(egui::Slider::new(&mut p.clearance_mm, 0.0..=0.5).step_by(0.05).max_decimals(2).suffix(" mm"))
                .on_hover_text("Espace laissé de chaque côté du tenon dans son trou, et au fond. 0,2 mm convient à la plupart des imprimantes à fil ; 0,1 mm en résine ; 0 pour un emboîtement serré.");
            let side = |plus: bool| {
                let a = p.axis.label();
                match (p.axis, plus) {
                    (Axis::Z, false) => format!("Bas ({a}−)"),
                    (Axis::Z, true) => format!("Haut ({a}+)"),
                    (_, false) => format!("Côté {a}−"),
                    (_, true) => format!("Côté {a}+"),
                }
            };
            let (minus, plus) = (side(false), side(true));
            ui.horizontal(|ui| {
                ui.label(RichText::new("Tenons sur").color(theme::WEAK));
                if theme::chip(ui, &minus, !p.pins_on_positive).clicked() {
                    p.pins_on_positive = false;
                }
                if theme::chip(ui, &plus, p.pins_on_positive).clicked() {
                    p.pins_on_positive = true;
                }
            });
            ui.label(
                RichText::new("Les tenons sont placés au cœur de la coupe, loin des bords, là où l'autre moitié est assez épaisse pour leur trou.")
                    .small()
                    .color(theme::WEAK),
            );
        }

        theme::heading(ui, "Couper");
        ui.horizontal(|ui| {
            ui.label(RichText::new("Écart entre les moitiés").color(theme::WEAK));
            ui.add(egui::DragValue::new(&mut p.gap_mm).speed(0.5).range(1.0..=500.0).max_decimals(0).suffix(" mm"));
        });
        let params = *p;
        ui.add_enabled_ui(!busy, |ui| {
            ui.horizontal(|ui| {
                ui.label(RichText::new("Annulable avec Ctrl+Z").small().color(theme::WEAK));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if theme::button(ui, "Couper en deux", true).clicked() {
                        self.start_cut(&ctx, params);
                    }
                });
            });
        });
        self.undo_controls(ui, frame);
    }

    fn start_cut(&mut self, ctx: &egui::Context, params: Params) {
        let Some(m) = self.model.clone() else { return };
        if self.editing.is_some() {
            return;
        }
        let result = Arc::new(OnceLock::new());
        let picks = self.cut.picks.clone();
        let before = self.cut_result();
        self.cut.done.retain(|d| d.source.strong_count() > 0);
        self.cut.done.push(Done { source: Arc::downgrade(&m), params, picks: picks.clone(), result: result.clone() });
        self.edit(ctx, "Découpe", move |m| {
            let t0 = std::time::Instant::now();
            let out = cut::recut(&m.mesh, &params, m.unit_mm, &picks, before.as_deref())?;
            // Les sommets ne bougent plus en mémoire : leur adresse reconnaît le modèle coupé
            let _ = result.set((out.mesh.positions.as_ptr() as usize, Arc::new(out.pieces.clone())));
            Ok(Edit {
                note: format!("{} en {}", out.summary(&params), fmt_ms(t0.elapsed().as_secs_f64() * 1000.0)),
                warning: out.warning(&params),
                // Les faces de coupe sont planes : ombrage par facette
                model: m.with_mesh(out.mesh, false),
                refit: true,
                measurement: None,
            })
        });
    }

    fn export_cut_piece(&mut self, ctx: &egui::Context, format: Format, k: usize, pieces: Arc<Pieces>) {
        let Some(model) = self.model.clone() else { return };
        if self.exporting.is_some() {
            return;
        }
        self.s.last_format = format;
        let stem = model.path.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_else(|| "modele".into());
        let mut d = rfd::FileDialog::new()
            .set_title(format!("Exporter le morceau {} en {}", k + 1, format.label()))
            .set_file_name(format!("{stem}-morceau-{}.{}", k + 1, format.ext()))
            .add_filter(format.label(), &[format.ext()]);
        if let Some(dir) = model.path.parent() {
            d = d.set_directory(dir);
        }
        let Some(path) = d.save_file() else { return };
        self.export_started(&model, Some(super::leave::Piece { index: k, total: pieces.count() }));
        let up = self.up();
        let (tx, rx) = channel();
        let ctx2 = ctx.clone();
        std::thread::spawn(move || {
            let t0 = std::time::Instant::now();
            let piece = pieces.mesh(&model.mesh, k);
            let r = export::save(&piece, up, model.unit_mm, format, &path).map(|_| {
                let size = std::fs::metadata(&path).map(|m| m.len()).unwrap_or(0);
                (path, size, t0.elapsed().as_secs_f64() * 1000.0)
            });
            let _ = tx.send(r);
            ctx2.request_repaint();
        });
        self.exporting = Some((format.label().to_string(), rx));
    }

    /// Le plan de coupe est montré (et réglable) dans la vue.
    fn cut_plane_shown(&self) -> bool {
        self.s.show_panel && self.s.tab == super::Tab::Cut && self.model.is_some() && (self.cut_result().is_none() || self.cutting_again())
    }

    /// Gizmo du plan à l'écran : flèches X, Y, Z pour le déplacer, anneau par inclinaison.
    pub(super) fn cut_gizmo_shape(&self) -> Option<Gizmo> {
        let (rect, mvp) = self.cut.view?;
        let m = self.model.as_ref()?;
        let p = &self.s.cut;
        let plane = plane_of(m, p);
        let c = plane.origin;
        let diag = f64::from((m.stats.max - m.stats.min).length()).max(1e-9);
        let on_screen = OnScreen { rect, mvp, diag };
        let Arrows { center, arrows, per_100px } = Arrows::at(on_screen, c, m.unit_mm)?;
        let r = per_100px * 0.85;
        let rings = ring_axes(p).map(|a| {
            let (e, f) = Plane { origin: c, normal: a }.frame();
            (0..=72)
                .filter_map(|i| {
                    let t = std::f64::consts::TAU * f64::from(i) / 72.0;
                    let q = c + (e * t.cos() + f * t.sin()) * r;
                    // Une rotation d'un radian autour de `a` déplace `q` de `a × (q − c)`
                    Some((on_screen.point(q)?, on_screen.rate(q, a.cross(q - c))?))
                })
                .collect()
        });
        Some(Gizmo { center, arrows, rings })
    }

    /// Souris sur le gizmo du plan. Vrai quand il la prend : la vue ne doit alors pas tourner.
    pub(super) fn cut_gizmo(&mut self, resp: &egui::Response, ctx: &egui::Context) -> bool {
        if !self.cut_plane_shown() {
            self.cut.hover = None;
            self.cut.view = None;
            return self.cut.drag.take().is_some();
        }
        let Some(g) = self.cut_gizmo_shape() else { return self.cut.drag.take().is_some() };
        let primary = egui::PointerButton::Primary;
        if self.cut.drag.is_none() {
            self.cut.hover = resp.hover_pos().and_then(|p| g.pick(p)).map(|h| h.0);
            let shift = ctx.input(|i| i.modifiers.shift);
            if resp.drag_started_by(primary)
                && !shift
                && let Some(origin) = ctx.input(|i| i.pointer.press_origin())
                && let Some((handle, rate)) = g.pick(origin)
            {
                self.cut.drag = Some(Drag { handle, start: origin, params: self.s.cut, rate, shown: handle });
            } else {
                if self.cut.hover.is_some() {
                    ctx.set_cursor_icon(egui::CursorIcon::Grab);
                } else if resp.clicked_by(primary)
                    && !shift
                    && let Some(pos) = resp.interact_pointer_pos()
                {
                    self.toggle_section(pos);
                }
                return false;
            }
        }
        let Some(d) = self.cut.drag else { return false };
        let Some(pos) = resp.interact_pointer_pos().filter(|_| resp.dragged_by(primary)) else {
            self.cut.drag = None;
            return true;
        };
        let amount = (pos - d.start).dot(d.rate) / d.rate.length_sq();
        let snap = ctx.input(|i| i.modifiers.ctrl || i.modifiers.command);
        let p = &mut self.s.cut;
        match d.handle {
            Handle::Move(j) => {
                // Sur l'axe de coupe : la position ; sur les deux autres : le décalage du centre
                let k = p.axis.index();
                let i = (j + 2 - k) % 3;
                let Some(st) = self.model.as_ref().map(|m| m.stats_mm()) else { return true };
                let (lo, hi) = (st.min[j], st.max[j]);
                let base = if i == 2 { 0.0 } else { (lo + hi) * 0.5 };
                let start = if i == 2 { d.params.position_mm } else { base + d.params.offset_mm[i] };
                let mut v = start + amount;
                if snap {
                    v = v.round();
                }
                v = v.clamp(lo, hi);
                if i == 2 {
                    p.position_mm = v;
                } else {
                    p.offset_mm[i] = v - base;
                }
            }
            Handle::Tilt(i) => {
                // Sans butée : au-delà de 45°, le plan passe sur l'axe dont il est le plus proche,
                // sans bouger, et l'inclinaison repart de là (le panneau suit)
                let mut v = d.params.tilt_deg[i] + amount.to_degrees();
                if snap {
                    v = (v / 5.0).round() * 5.0;
                }
                let Some(m) = self.model.as_ref() else { return true };
                let mut q = d.params;
                q.tilt_deg[i] = v;
                let fit = q.on_nearest_axis(plane_of(m, &q), m.stats.min, m.stats.max, m.unit_mm);
                *p = if fit.axis == q.axis && fit.pins_on_positive == q.pins_on_positive { q } else { fit };
                // L'anneau tenu garde sa place à l'écran : retrouver son numéro dans les nouveaux réglages
                let held = ring_axes(&d.params)[i];
                let now = ring_axes(p).map(|a| a.dot(held).abs());
                let shown = Handle::Tilt(usize::from(now[1] > now[0]));
                if let Some(d) = &mut self.cut.drag {
                    d.shown = shown;
                }
            }
        }
        ctx.request_repaint();
        true
    }

    /// Plan de coupe et section dans la vue 3D, quand l'onglet Découpe est ouvert.
    pub(super) fn paint_cut(&mut self, painter: &egui::Painter, rect: egui::Rect, mvp: Mat4) {
        if !self.cut_plane_shown() {
            self.cut.view = None;
            return;
        }
        self.cut.view = Some((rect, mvp));
        let Some(m) = self.model.clone() else { return };
        let plane = plane_of(&m, &self.s.cut);
        let k = (key(&m), plane_bits(&plane));
        let segments = match &self.cut.preview {
            Some((pk, s)) if *pk == k => s.clone(),
            _ => {
                let s = Arc::new(cut::section_segments(&m.mesh, &plane));
                self.cut.preview = Some((k, s.clone()));
                s
            }
        };
        let p = painter.with_clip_rect(rect);
        let project = |q: DVec3| mvp * q.as_vec3().extend(1.0);
        // Rectangle du plan, un peu plus grand que le modèle
        let (u, v) = plane.frame();
        let size = f64::from((m.stats.max - m.stats.min).length()) * 0.6;
        let corners = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].map(|(a, b)| plane.origin + (u * a + v * b) * size);
        let clip = corners.map(project);
        let accent = theme::ACCENT;
        if clip.iter().all(|c| c.w > 1e-6) {
            let pts: Vec<egui::Pos2> = clip.iter().map(|c| crate::diagnostics::screen(*c, rect)).collect();
            p.add(egui::Shape::convex_polygon(pts, Color32::from_rgba_unmultiplied(accent.r(), accent.g(), accent.b(), 28), Stroke::NONE));
        }
        for i in 0..4 {
            if let Some((a, b)) = crate::diagnostics::clip_segment(clip[i], clip[(i + 1) % 4]) {
                p.line_segment([crate::diagnostics::screen(a, rect), crate::diagnostics::screen(b, rect)], Stroke::new(1.5, accent));
            }
        }
        // Sections choisies en orange, par-dessus les autres plus discrètes
        let chosen = if self.cut.picks.is_empty() { None } else { self.cut_chosen().ok().zip(self.cut_section().ok()) };
        let yellow = Color32::from_rgb(255, 220, 95);
        let line = |a: Vec3, b: Vec3, stroke: Stroke| {
            if let Some((a, b)) = crate::diagnostics::clip_segment(mvp * a.extend(1.0), mvp * b.extend(1.0)) {
                p.line_segment([crate::diagnostics::screen(a, rect), crate::diagnostics::screen(b, rect)], stroke);
            }
        };
        let dim = chosen.as_ref().is_some_and(|((c, _), _)| !c.is_empty());
        for s in segments.iter() {
            line(s[0], s[1], if dim { Stroke::new(1.5, yellow.gamma_multiply(0.6)) } else { Stroke::new(2.0, yellow) });
        }
        if let Some(((c, _), sec)) = &chosen {
            for &i in c {
                for lp in sec.outline(i) {
                    for k in 0..lp.len() {
                        line(lp[k], lp[(k + 1) % lp.len()], Stroke::new(3.5, PICKED));
                    }
                }
            }
        }

        // Gizmo : poignée survolée ou tenue en clair
        let Some(g) = self.cut_gizmo_shape() else { return };
        let active = self.cut.drag.map(|d| d.shown).or(self.cut.hover);
        let k = self.s.cut.axis.index();
        for (i, ring) in g.rings.iter().enumerate() {
            let on = active == Some(Handle::Tilt(i));
            let color = axis_color((k + 1 + i) % 3);
            let stroke = if on { Stroke::new(3.5, color.lerp_to_gamma(Color32::WHITE, 0.45)) } else { Stroke::new(2.0, color) };
            p.add(egui::Shape::line(ring.iter().map(|q| q.0).collect(), stroke));
        }
        paint_arrows(&p, g.center, &g.arrows, match active {
            Some(Handle::Move(j)) => Some(j),
            _ => None,
        });

        // Valeur en cours pendant le glissement
        if let Some(d) = self.cut.drag
            && let Some(pos) = painter.ctx().pointer_latest_pos()
        {
            let c = &self.s.cut;
            let text = match d.shown {
                Handle::Move(j) => format!("{} = {} mm", Axis::ALL[j].label(), super::num((plane.origin[j] * f64::from(m.unit_mm)) as f32)),
                Handle::Tilt(i) => format!("Plan {}, autour de {} : {}°", c.axis.label(), Axis::ALL[(k + 1 + i) % 3].label(), super::num(c.tilt_deg[i])),
            };
            paint_value(&p, pos, text);
        }
    }
}
