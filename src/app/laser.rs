//! Onglet Laser : texte ou image vers un fichier pour graveuse laser (SVG, DXF ou PNG), avec un
//! aperçu à l'échelle. Rien ne touche au modèle 3D ouvert.

use super::App;
use crate::laser::{self, ImageParams, Shading, Stroke};
use crate::{lithophane, theme};
use eframe::egui::{self, Color32, RichText, Sense, vec2};
use glam::DVec2;
use image::DynamicImage;
use std::path::PathBuf;
use std::sync::Arc;

/// Plus grand côté de l'image gardée pour l'aperçu.
const PREVIEW_PX: u32 = 900;

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default, serde::Serialize, serde::Deserialize)]
pub enum Source {
    #[default]
    Text,
    Image,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default, serde::Serialize, serde::Deserialize)]
pub enum Kind {
    /// Tracés vectoriels.
    #[default]
    Svg,
    Dxf,
    /// Image en points (images seulement).
    Png,
}

impl Kind {
    fn ext(self) -> &'static str {
        match self {
            Kind::Svg => "svg",
            Kind::Dxf => "dxf",
            Kind::Png => "png",
        }
    }
}

/// Réglages gardés d'une session à l'autre.
#[derive(Clone, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct LaserSettings {
    source: Source,
    text: String,
    /// Hauteur des majuscules, en mm.
    size_mm: f32,
    stroke: Stroke,
    kind: Kind,
    image: ImageParams,
}

impl Default for LaserSettings {
    fn default() -> Self {
        Self { source: Source::Text, text: "Atelier".into(), size_mm: 10.0, stroke: Stroke::Fill, kind: Kind::Svg, image: ImageParams::default() }
    }
}

/// État de l'onglet, non gardé.
#[derive(Default)]
pub struct LaserPanel {
    image: Option<PathBuf>,
    /// Image réduite pour l'aperçu, ou l'erreur de lecture.
    small: Option<Result<Arc<DynamicImage>, String>>,
    /// Aperçu calculé et la clé de ses réglages.
    preview: Option<(String, Preview)>,
}

#[derive(Clone)]
pub(super) enum Preview {
    Paths { polys: Arc<Vec<Vec<DVec2>>>, frame: DVec2 },
    Raster { texture: egui::TextureHandle, size_mm: DVec2 },
    Error(String),
}

impl LaserPanel {
    #[cfg(test)]
    pub(super) fn set_image(&mut self, path: PathBuf) {
        self.small = None;
        self.image = Some(path);
    }
}

impl App {
    pub(super) fn laser_tab(&mut self, ui: &mut egui::Ui) {
        let ctx = ui.ctx().clone();
        ui.label(
            RichText::new("Prépare un fichier pour une graveuse laser (bois, cuir, ardoise) : LightBurn, LaserGRBL, xTool… Noir = pleine puissance. Le modèle 3D ouvert n'est pas touché.")
                .small()
                .color(theme::WEAK),
        );
        theme::heading(ui, "Source");
        ui.horizontal(|ui| {
            for (s, l) in [(Source::Text, "Texte"), (Source::Image, "Image")] {
                if theme::chip(ui, l, self.s.laser.source == s).clicked() {
                    self.s.laser.source = s;
                }
            }
        });
        if self.s.laser.source == Source::Text && self.s.laser.kind == Kind::Png {
            self.s.laser.kind = Kind::Svg;
        }
        match self.s.laser.source {
            Source::Text => self.laser_text_controls(ui, &ctx),
            Source::Image => self.laser_image_controls(ui),
        }

        theme::heading(ui, "Fichier");
        ui.horizontal(|ui| {
            let mut kinds = vec![(Kind::Svg, "SVG"), (Kind::Dxf, "DXF")];
            if self.s.laser.source == Source::Image {
                kinds.push((Kind::Png, "PNG"));
            }
            for (k, l) in kinds {
                if theme::chip(ui, l, self.s.laser.kind == k).clicked() {
                    self.s.laser.kind = k;
                }
            }
        });
        let hint = match (self.s.laser.kind, self.s.laser.source) {
            (Kind::Png, _) => "Image en points, avec sa résolution : le logiciel du laser la pose à la bonne taille.",
            (Kind::Dxf, _) => "Contours fermés en mm (DXF R12) : au logiciel du laser de les remplir ou de les découper.",
            (Kind::Svg, Source::Image) => "L'image est tracée en contours au seuil choisi : pour logos et dessins au trait, pas pour les photos.",
            (Kind::Svg, Source::Text) => "Tracés en mm, lus à la bonne taille par les logiciels de laser.",
        };
        ui.label(RichText::new(hint).small().color(theme::WEAK));
        if self.s.laser.kind == Kind::Svg {
            ui.horizontal(|ui| {
                for (s, l, tip) in [
                    (Stroke::Fill, "Graver la surface", "Formes remplies de noir, gravées en balayage"),
                    (Stroke::Line, "Suivre le contour", "Trait rouge fin : découpe ou marquage au trait"),
                ] {
                    if theme::chip(ui, l, self.s.laser.stroke == s).on_hover_text(tip).clicked() {
                        self.s.laser.stroke = s;
                    }
                }
            });
        }

        let preview = self.laser_preview(&ctx);
        Self::paint_laser_preview(ui, &preview);
        let ready = !matches!(preview, Preview::Error(_));
        if ui.add_enabled_ui(ready, |ui| theme::button(ui, "Enregistrer…", true)).inner.clicked() {
            self.laser_save(&ctx);
        }
    }

    fn laser_text_controls(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
        self.poll_fonts(ctx);
        ui.add(egui::TextEdit::multiline(&mut self.s.laser.text).desired_rows(2).desired_width(f32::INFINITY).hint_text("Texte à graver"));
        let (current, _) = self.text_font();
        egui::Grid::new("laser-texte").num_columns(2).spacing(vec2(10.0, 6.0)).show(ui, |ui| {
            ui.label(RichText::new("Police").color(theme::WEAK));
            self.font_combo(ui, &current);
            ui.end_row();
            ui.label(RichText::new("Taille").color(theme::WEAK));
            ui.add(egui::DragValue::new(&mut self.s.laser.size_mm).speed(0.1).range(1.0..=500.0).max_decimals(1).suffix(" mm"))
                .on_hover_text("Hauteur des majuscules");
            ui.end_row();
        });
    }

    fn laser_image_controls(&mut self, ui: &mut egui::Ui) {
        if ui.button("Choisir une image…").clicked() {
            let mut d = rfd::FileDialog::new().set_title("Image à graver").add_filter("Images", lithophane::EXTENSIONS);
            if let Some(dir) = &self.s.last_dir {
                d = d.set_directory(dir);
            }
            if let Some(p) = d.pick_file() {
                self.laser.small = None;
                self.laser.image = Some(p);
            }
        }
        match self.laser.image.as_ref().and_then(|p| p.file_name()) {
            Some(n) => ui.label(n.to_string_lossy()),
            None => ui.label(RichText::new("PNG, JPEG ou WebP. Le transparent compte comme du blanc.").color(theme::WEAK)),
        };
        let p = &mut self.s.laser.image;
        let png = self.s.laser.kind == Kind::Png;
        egui::Grid::new("laser-image").num_columns(2).spacing(vec2(10.0, 6.0)).show(ui, |ui| {
            ui.label(RichText::new("Largeur").color(theme::WEAK));
            ui.add(egui::DragValue::new(&mut p.width_mm).speed(0.5).range(1.0..=2000.0).max_decimals(1).suffix(" mm"));
            ui.end_row();
            ui.label(RichText::new("Hauteur").color(theme::WEAK)).on_hover_text("0 : selon les proportions de l'image. Sinon l'image est recadrée au centre, jamais déformée.");
            ui.add(egui::DragValue::new(&mut p.height_mm).speed(0.5).range(0.0..=2000.0).max_decimals(1).suffix(" mm"));
            ui.end_row();
            if png {
                ui.label(RichText::new("Résolution").color(theme::WEAK)).on_hover_text("254 dpi : un point tous les 0,1 mm, bien pour une diode sur bois. 318 dpi : 0,08 mm.");
                ui.add(egui::DragValue::new(&mut p.dpi).speed(1.0).range(50.0..=1200.0).max_decimals(0).suffix(" dpi"));
                ui.end_row();
                ui.label(RichText::new("Rendu").color(theme::WEAK));
                egui::ComboBox::from_id_salt("laser-rendu").selected_text(p.shading.label()).show_ui(ui, |ui| {
                    for s in [Shading::Gray, Shading::Dither, Shading::Threshold] {
                        ui.selectable_value(&mut p.shading, s, s.label());
                    }
                });
                ui.end_row();
            }
            if !png || p.shading == Shading::Threshold {
                ui.label(RichText::new("Seuil").color(theme::WEAK)).on_hover_text("Plus haut : davantage de zones deviennent noires");
                ui.add(egui::Slider::new(&mut p.threshold, 0.0..=1.0).step_by(0.01).custom_formatter(|v, _| format!("{:.0} %", v * 100.0)));
                ui.end_row();
            }
            ui.label(RichText::new("Gamma").color(theme::WEAK)).on_hover_text("Au-dessus de 1, les gris moyens foncissent ; le bois brûle vite, une valeur sous 1 éclaircit");
            ui.add(egui::Slider::new(&mut p.gamma, 0.3..=3.0).step_by(0.05));
            ui.end_row();
        });
        ui.checkbox(&mut p.invert, "Inverser clair et sombre").on_hover_text("Ardoise, bois teinté, tampon : on grave ce qui doit rester clair");
    }

    /// Image de l'aperçu, lue une fois et réduite.
    fn laser_small(&mut self) -> Option<Result<Arc<DynamicImage>, String>> {
        let path = self.laser.image.clone()?;
        if self.laser.small.is_none() {
            self.laser.small = Some(
                lithophane::load_image(&path)
                    .map(|img| Arc::new(if img.width().max(img.height()) > PREVIEW_PX { img.thumbnail(PREVIEW_PX, PREVIEW_PX) } else { img }))
                    .map_err(|e| format!("Image illisible : {e}")),
            );
        }
        self.laser.small.clone()
    }

    pub(super) fn laser_preview(&mut self, ctx: &egui::Context) -> Preview {
        let l = self.s.laser.clone();
        let (font_name, font_path) = self.text_font();
        let key = match l.source {
            Source::Text => format!("t{font_name}\u{1}{}\u{1}{}", l.text, l.size_mm),
            Source::Image => format!("i{:?}\u{1}{:?}\u{1}{:?}", self.laser.image, l.image, l.kind == Kind::Png),
        };
        if let Some((k, p)) = &self.laser.preview
            && *k == key
        {
            return p.clone();
        }
        let preview = match l.source {
            Source::Text => match self.font_data(font_path).and_then(|data| laser::text(&data, &l.text, f64::from(l.size_mm)).map_err(|e| e.to_string())) {
                Ok(polys) => {
                    let frame = laser::size(&polys);
                    Preview::Paths { polys: Arc::new(polys), frame }
                }
                Err(e) => Preview::Error(e),
            },
            Source::Image => match self.laser_small() {
                None => Preview::Error("Choisir une image.".into()),
                Some(Err(e)) => Preview::Error(e),
                Some(Ok(img)) => image_preview(ctx, &img, &l.image, l.kind == Kind::Png),
            },
        };
        self.laser.preview = Some((key, preview.clone()));
        preview
    }

    fn paint_laser_preview(ui: &mut egui::Ui, preview: &Preview) {
        let size_mm = match preview {
            Preview::Error(e) => {
                ui.label(RichText::new(e).small().color(theme::DANGER));
                return;
            }
            Preview::Paths { frame, .. } => *frame,
            Preview::Raster { size_mm, .. } => *size_mm,
        };
        ui.label(RichText::new(format!("Dessin de {:.1} × {:.1} mm", size_mm.x, size_mm.y)).small().color(theme::WEAK));
        let w = ui.available_width().min(320.0);
        let ratio = (size_mm.y / size_mm.x.max(1e-9)).clamp(0.05, 3.0) as f32;
        let (rect, _) = ui.allocate_exact_size(vec2(w, w * ratio), Sense::hover());
        // Fond couleur bois clair, pour juger le contraste.
        let p = ui.painter_at(rect);
        p.rect_filled(rect, 4.0, Color32::from_rgb(0xe9, 0xd3, 0xae));
        match preview {
            Preview::Raster { texture, .. } => {
                p.image(texture.id(), rect, egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)), Color32::WHITE);
            }
            Preview::Paths { polys, frame } => {
                let (lo, _) = crate::text3d::bounds(polys);
                // Une image tracée garde son cadre ; un texte commence à ses lettres.
                let origin = if (laser::size(polys) - *frame).length() < 1e-6 { lo } else { DVec2::ZERO };
                let scale = f64::from(rect.width()) / frame.x.max(1e-9);
                let to = |q: DVec2| egui::pos2(rect.left() + ((q.x - origin.x) * scale) as f32, rect.bottom() - ((q.y - origin.y) * scale) as f32);
                let mesh = fill_mesh(polys, &to, rect);
                p.add(mesh);
            }
            Preview::Error(_) => {}
        }
    }

    fn laser_save(&mut self, ctx: &egui::Context) {
        let l = self.s.laser.clone();
        let stem = match l.source {
            Source::Text => l.text.lines().next().unwrap_or("texte").chars().filter(|c| c.is_alphanumeric() || *c == ' ' || *c == '-').collect::<String>().trim().to_string(),
            Source::Image => self.laser.image.as_ref().and_then(|p| p.file_stem()).map_or("image".into(), |s| s.to_string_lossy().into_owned()),
        };
        let stem = if stem.is_empty() { "laser".to_string() } else { stem };
        let ext = l.kind.ext();
        let mut d = rfd::FileDialog::new()
            .set_title("Fichier pour la graveuse laser")
            .set_file_name(format!("{stem}-laser.{ext}"))
            .add_filter(ext.to_uppercase(), &[ext]);
        if let Some(dir) = self.laser.image.as_ref().and_then(|p| p.parent()).or(self.s.last_dir.as_deref()) {
            d = d.set_directory(dir);
        }
        let Some(out) = d.save_file() else { return };
        let r = match l.source {
            Source::Text => {
                let (_, path) = self.text_font();
                self.font_data(path)
                    .map_err(anyhow::Error::msg)
                    .and_then(|data| laser::text(&data, &l.text, f64::from(l.size_mm)))
                    .and_then(|polys| laser::save_vector(&polys, l.stroke, None, &out))
                    .map(|s| format!("{:.1} × {:.1} mm", s.x, s.y))
            }
            Source::Image => match &self.laser.image {
                None => Err(anyhow::anyhow!("Aucune image")),
                Some(img) => laser::save_image(img, &l.image, l.stroke, &out).map(|r| match r.pixels {
                    Some((w, h)) => format!("{:.1} × {:.1} mm, {w} × {h} points", r.width_mm, r.height_mm),
                    None => format!("{:.1} × {:.1} mm, {} contours", r.width_mm, r.height_mm, r.contours.unwrap_or(0)),
                }),
            },
        };
        match r {
            Ok(info) => self.toast(ctx, format!("Fichier laser enregistré : {info}"), false, Some(out)),
            Err(e) => self.toast(ctx, format!("Échec de l'enregistrement : {e:#}"), true, None),
        }
    }
}

/// Aperçu d'une image : les points du laser en PNG (à résolution réduite), sinon le tracé.
fn image_preview(ctx: &egui::Context, img: &DynamicImage, p: &ImageParams, raster: bool) -> Preview {
    if raster {
        // Même rendu, sur moins de points : assez pour juger du tramage et du seuil.
        let (w, _, h_mm) = laser::raster_size(img.width(), img.height(), p);
        let dpi = if w > PREVIEW_PX { p.dpi * PREVIEW_PX as f32 / w as f32 } else { p.dpi };
        let small = ImageParams { dpi: dpi.max(25.0), ..*p };
        return match laser::raster(img, &small) {
            Ok(g) => {
                let pixels: Vec<Color32> = g.pixels().map(|px| {
                    // Noir = brûlé : brun foncé, blanc = bois nu (transparent).
                    let burn = 1.0 - f32::from(px.0[0]) / 255.0;
                    Color32::from_rgba_unmultiplied(0x4a, 0x2c, 0x14, (burn * 255.0) as u8)
                }).collect();
                let color = egui::ColorImage { size: [g.width() as usize, g.height() as usize], pixels, source_size: vec2(g.width() as f32, g.height() as f32) };
                let texture = ctx.load_texture("laser-apercu", color, egui::TextureOptions::NEAREST);
                Preview::Raster { texture, size_mm: DVec2::new(f64::from(p.width_mm), f64::from(h_mm)) }
            }
            Err(e) => Preview::Error(e.to_string()),
        };
    }
    match laser::trace(img, p) {
        Ok(polys) => Preview::Paths { frame: laser::trace_frame(img, p), polys: Arc::new(polys) },
        Err(e) => Preview::Error(e.to_string()),
    }
}

/// Remplissage des contours (règle non nulle) par balayage de lignes, en bandes d'un point.
fn fill_mesh(polys: &[Vec<DVec2>], to: &dyn Fn(DVec2) -> egui::Pos2, rect: egui::Rect) -> egui::Shape {
    let burn = Color32::from_rgb(0x4a, 0x2c, 0x14);
    let pts: Vec<Vec<egui::Pos2>> = polys.iter().map(|p| p.iter().map(|q| to(*q)).collect()).collect();
    let mut mesh = egui::Mesh::default();
    let mut y = rect.top().floor() + 0.5;
    while y < rect.bottom() {
        for (x0, x1) in spans(&pts, y) {
            mesh.add_colored_rect(egui::Rect::from_min_max(egui::pos2(x0, y - 0.5), egui::pos2(x1, y + 0.5)), burn);
        }
        y += 1.0;
    }
    egui::Shape::mesh(mesh)
}

/// Morceaux pleins de la ligne `y` (règle non nulle). Chaque contour est refermé ici : ceux du
/// texte ne répètent pas leur premier point, ceux d'une image tracée si.
fn spans(pts: &[Vec<egui::Pos2>], y: f32) -> Vec<(f32, f32)> {
    let mut xs: Vec<(f32, i32)> = Vec::new();
    for p in pts {
        for i in 0..p.len() {
            let (a, b) = (p[i], p[(i + 1) % p.len()]);
            if (a.y <= y) != (b.y <= y) {
                let t = (y - a.y) / (b.y - a.y);
                xs.push((a.x + t * (b.x - a.x), if b.y > a.y { 1 } else { -1 }));
            }
        }
    }
    xs.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut out = Vec::new();
    let mut wind = 0;
    for i in 0..xs.len() {
        wind += xs[i].1;
        if wind != 0
            && let Some(next) = xs.get(i + 1)
        {
            out.push((xs[i].0, next.0));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Un contour de lettre ne répète pas son premier point : l'aperçu ne doit pas déborder.
    #[test]
    fn open_and_closed_outlines_fill_the_same() {
        let square = vec![egui::pos2(0.0, 0.0), egui::pos2(10.0, 0.0), egui::pos2(10.0, 10.0), egui::pos2(0.0, 10.0)];
        let mut closed = square.clone();
        closed.push(square[0]);
        let far = vec![egui::pos2(20.0, 0.0), egui::pos2(30.0, 0.0), egui::pos2(30.0, 10.0), egui::pos2(20.0, 10.0)];
        for p in [square, closed] {
            assert_eq!(spans(&[p, far.clone()], 5.0), vec![(0.0, 10.0), (20.0, 30.0)]);
        }
    }
}
