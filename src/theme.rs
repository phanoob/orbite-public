//! Thème sombre et petits composants d'interface.

use eframe::egui::{
    self, Color32, CornerRadius, FontData, FontDefinitions, FontFamily, RichText, Stroke, vec2,
};
use std::sync::Arc;

pub const BG: Color32 = Color32::from_rgb(0x10, 0x12, 0x16);
pub const PANEL: Color32 = Color32::from_rgb(0x16, 0x19, 0x1f);
pub const WIDGET: Color32 = Color32::from_rgb(0x1f, 0x23, 0x2b);
pub const HOVER: Color32 = Color32::from_rgb(0x29, 0x2e, 0x39);
pub const LINE: Color32 = Color32::from_rgb(0x24, 0x28, 0x31);
pub const LINE_STRONG: Color32 = Color32::from_rgb(0x34, 0x3a, 0x46);
pub const TEXT: Color32 = Color32::from_rgb(0xe6, 0xe8, 0xee);
pub const WEAK: Color32 = Color32::from_rgb(0x8a, 0x91, 0xa1);
pub const ACCENT: Color32 = Color32::from_rgb(0x7a, 0xa2, 0xf7);
pub const ACCENT_BG: Color32 = Color32::from_rgb(0x26, 0x33, 0x52);
pub const SUCCESS: Color32 = Color32::from_rgb(0x7f, 0xd6, 0x9b);
pub const DANGER: Color32 = Color32::from_rgb(0xf2, 0x7a, 0x7a);

pub const SWATCHES: [[u8; 3]; 9] = [
    [178, 183, 194],
    [236, 236, 232],
    [70, 74, 82],
    [122, 162, 247],
    [94, 196, 160],
    [240, 176, 92],
    [232, 106, 96],
    [186, 140, 232],
    [212, 170, 120],
];

pub fn apply(ctx: &egui::Context) {
    load_fonts(ctx);
    let mut style = (*ctx.global_style()).clone();
    let v = &mut style.visuals;
    *v = egui::Visuals::dark();
    v.panel_fill = PANEL;
    v.window_fill = PANEL;
    v.extreme_bg_color = BG;
    v.faint_bg_color = WIDGET;
    v.window_stroke = Stroke::new(1.0, LINE_STRONG);
    v.window_corner_radius = CornerRadius::same(12);
    v.menu_corner_radius = CornerRadius::same(10);
    v.selection.bg_fill = ACCENT_BG;
    v.selection.stroke = Stroke::new(1.0, ACCENT);
    v.hyperlink_color = ACCENT;
    v.override_text_color = None;
    let r = CornerRadius::same(8);
    for w in [
        &mut v.widgets.noninteractive,
        &mut v.widgets.inactive,
        &mut v.widgets.hovered,
        &mut v.widgets.active,
        &mut v.widgets.open,
    ] {
        w.corner_radius = r;
    }
    v.widgets.noninteractive.bg_stroke = Stroke::new(1.0, LINE);
    v.widgets.noninteractive.fg_stroke = Stroke::new(1.0, TEXT);
    v.widgets.inactive.bg_fill = WIDGET;
    v.widgets.inactive.weak_bg_fill = WIDGET;
    v.widgets.inactive.bg_stroke = Stroke::NONE;
    v.widgets.inactive.fg_stroke = Stroke::new(1.0, TEXT);
    v.widgets.hovered.bg_fill = HOVER;
    v.widgets.hovered.weak_bg_fill = HOVER;
    v.widgets.hovered.bg_stroke = Stroke::new(1.0, LINE_STRONG);
    v.widgets.hovered.fg_stroke = Stroke::new(1.0, TEXT);
    v.widgets.active.bg_fill = ACCENT_BG;
    v.widgets.active.weak_bg_fill = ACCENT_BG;
    v.widgets.active.bg_stroke = Stroke::new(1.0, ACCENT);
    v.widgets.open.bg_fill = HOVER;
    v.widgets.open.weak_bg_fill = HOVER;
    v.popup_shadow = egui::epaint::Shadow {
        offset: [0, 6],
        blur: 24,
        spread: 0,
        color: Color32::from_black_alpha(110),
    };
    style.spacing.button_padding = vec2(10.0, 5.0);
    style.spacing.item_spacing = vec2(6.0, 6.0);
    style.spacing.menu_margin = egui::Margin::same(8);
    style.spacing.interact_size.y = 28.0;
    ctx.set_global_style(style);
}

/// Utilise Segoe UI (Windows) si elle est disponible, pour un rendu plus fin ; sinon (Mac, Linux)
/// les polices d'egui.
fn load_fonts(ctx: &egui::Context) {
    let mut fonts = FontDefinitions::default();
    let candidates = [
        ("ui", r"C:\Windows\Fonts\segoeui.ttf"),
        ("ui-bold", r"C:\Windows\Fonts\seguisb.ttf"),
        ("ui-symbol", r"C:\Windows\Fonts\seguisym.ttf"),
    ];
    let mut added = Vec::new();
    for (name, path) in candidates {
        if let Ok(bytes) = std::fs::read(path) {
            fonts
                .font_data
                .insert(name.to_owned(), Arc::new(FontData::from_owned(bytes)));
            added.push(name);
        }
    }
    if added.contains(&"ui") {
        let prop = fonts.families.entry(FontFamily::Proportional).or_default();
        prop.insert(0, "ui".to_owned());
        if added.contains(&"ui-symbol") {
            prop.push("ui-symbol".to_owned());
        }
    }
    ctx.set_fonts(fonts);
}

pub fn paint_logo(p: &egui::Painter, c: egui::Pos2, r: f32, col: Color32) {
    p.circle_filled(c, r * 0.42, col);
    let n = 48;
    let pts: Vec<egui::Pos2> = (0..=n)
        .map(|i| {
            let a = i as f32 / n as f32 * std::f32::consts::TAU;
            let (x, y) = (a.cos() * r, a.sin() * r * 0.38);
            let rot = -0.45f32;
            c + vec2(x * rot.cos() - y * rot.sin(), x * rot.sin() + y * rot.cos())
        })
        .collect();
    p.add(egui::Shape::line(
        pts,
        Stroke::new(r * 0.11, col.gamma_multiply(0.75)),
    ));
    let a = 0.6f32;
    let (x, y) = (a.cos() * r, a.sin() * r * 0.38);
    let rot = -0.45f32;
    p.circle_filled(
        c + vec2(x * rot.cos() - y * rot.sin(), x * rot.sin() + y * rot.cos()),
        r * 0.13,
        TEXT,
    );
}

pub fn logo(ui: &mut egui::Ui) {
    let (rect, _) = ui.allocate_exact_size(vec2(26.0, 26.0), egui::Sense::hover());
    paint_logo(ui.painter(), rect.center(), 11.0, ACCENT);
}

pub fn button(ui: &mut egui::Ui, text: &str, primary: bool) -> egui::Response {
    let (fill, col) = if primary {
        (ACCENT, Color32::from_rgb(0x0e, 0x14, 0x22))
    } else {
        (WIDGET, TEXT)
    };
    ui.add(
        egui::Button::new(RichText::new(text).color(col).strong())
            .fill(fill)
            .corner_radius(CornerRadius::same(8))
            .min_size(vec2(0.0, 30.0)),
    )
}

pub fn chip(ui: &mut egui::Ui, text: &str, on: bool) -> egui::Response {
    let (fill, col, stroke) = if on {
        (
            ACCENT_BG,
            ACCENT,
            Stroke::new(1.0, ACCENT.gamma_multiply(0.6)),
        )
    } else {
        (Color32::TRANSPARENT, WEAK, Stroke::new(1.0, LINE_STRONG))
    };
    let r = ui.add(
        egui::Button::new(RichText::new(text).color(col))
            .fill(fill)
            .stroke(stroke)
            .corner_radius(CornerRadius::same(14))
            .min_size(vec2(0.0, 28.0)),
    );
    if r.hovered() {
        ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
    }
    r
}

pub fn vsep(ui: &mut egui::Ui) {
    let (rect, _) = ui.allocate_exact_size(vec2(1.0, 24.0), egui::Sense::hover());
    ui.painter().rect_filled(rect, 0.0, LINE_STRONG);
}

pub fn heading(ui: &mut egui::Ui, text: &str) {
    ui.label(
        RichText::new(text.to_uppercase())
            .small()
            .strong()
            .color(WEAK)
            .extra_letter_spacing(1.2),
    );
}

pub fn card() -> egui::Frame {
    egui::Frame::new()
        .fill(Color32::from_rgba_unmultiplied(0x16, 0x19, 0x1f, 236))
        .stroke(Stroke::new(1.0, LINE_STRONG))
        .corner_radius(CornerRadius::same(12))
        .inner_margin(egui::Margin::symmetric(14, 10))
        .shadow(egui::epaint::Shadow {
            offset: [0, 4],
            blur: 18,
            spread: 0,
            color: Color32::from_black_alpha(90),
        })
}

pub fn badge(ui: &mut egui::Ui, text: &str) {
    egui::Frame::new()
        .fill(ACCENT_BG)
        .corner_radius(CornerRadius::same(6))
        .inner_margin(egui::Margin::symmetric(6, 1))
        .show(ui, |ui| {
            ui.label(RichText::new(text).small().strong().color(ACCENT));
        });
}

pub fn hint_color(light_bg: bool) -> Color32 {
    if light_bg {
        Color32::from_rgba_unmultiplied(40, 44, 54, 150)
    } else {
        Color32::from_rgba_unmultiplied(200, 206, 220, 110)
    }
}
