//! Parcours des vrais boutons egui sans fenêtre ni interaction avec le bureau.

use super::*;

struct Harness {
    app: App,
    ctx: egui::Context,
    frame: eframe::Frame,
    output: egui::FullOutput,
    window_size: egui::Vec2,
}

// Sans fenêtre, personne n'applique les textures : egui exige de les vider avant d'abandonner une sortie.
impl Drop for Harness {
    fn drop(&mut self) {
        self.output.textures_delta.clear();
    }
}

impl Harness {
    fn new() -> Self {
        let ctx = egui::Context::default();
        ctx.enable_accesskit();
        let cc = eframe::CreationContext::_new_kittest(ctx.clone());
        let mut app = App::new(&cc, None);
        app.s.show_panel = true;
        app.s.show_info = false;
        let frame = eframe::Frame::_new_kittest();
        let mut mesh = crate::mesh::Mesh {
            positions: vec![
                [0., 0., 0.],
                [10., 0., 0.],
                [0., 10., 0.],
                [0., 0., 10.],
                [20., 0., 0.],
                [30., 0., 0.],
                [20., 10., 0.],
                [20., 0., 10.],
            ],
            indices: vec![
                0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3, 4, 6, 5, 4, 5, 7, 4, 7, 6, 5, 6, 7,
            ],
            ..Default::default()
        };
        mesh.recompute_normals();
        let model = Model {
            name: "deux-morceaux.obj".into(),
            path: "deux-morceaux.obj".into(),
            format: "OBJ",
            up: UpAxis::Y,
            smooth: false,
            unit_mm: 1.,
            stats: mesh.stats(),
            mesh,
            load_ms: 0.,
            standing: None,
        };
        assert!(app.show_model(&ctx, &frame, Arc::new(model)));
        app.fit();
        let mut harness = Self {
            app,
            ctx,
            frame,
            output: Default::default(),
            window_size: vec2(1320., 2400.),
        };
        harness.settle();
        harness
    }

    fn tick(&mut self, events: Vec<egui::Event>) {
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                self.window_size,
            )),
            events,
            ..Default::default()
        };
        self.output.textures_delta.clear();
        self.output = self.ctx.run_ui(input, |ui| {
            eframe::App::ui(&mut self.app, ui, &mut self.frame)
        });
    }

    fn settle(&mut self) {
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
        loop {
            self.tick(Vec::new());
            if self.app.report_job.is_none()
                && self.app.component_job.is_none()
                && !self.app.unite.busy()
                && self.app.editing.is_none()
                && self.app.exporting.is_none()
                && !self.app.thin.busy()
                && !self.app.orientation.busy()
            {
                self.tick(Vec::new());
                return;
            }
            assert!(
                std::time::Instant::now() < deadline,
                "Un calcul d'interface n'a pas terminé"
            );
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
    }

    fn click(&mut self, label: &str) {
        self.click_once(label);
        self.settle();
    }

    fn click_once(&mut self, label: &str) {
        let normalize = |s: &str| s.split_whitespace().collect::<Vec<_>>().join(" ");
        let update = self
            .output
            .platform_output
            .accesskit_update
            .as_ref()
            .expect("Arbre d'accessibilité");
        let node = update.nodes.iter().find(|(_, n)| {
            n.bounds().is_some() && n.label().is_some_and(|s| normalize(s) == normalize(label))
        });
        let (_, node) = node.unwrap_or_else(|| {
            panic!(
                "Bouton introuvable : {label}. Présents : {:?}",
                update
                    .nodes
                    .iter()
                    .filter_map(|(_, n)| n.label())
                    .collect::<Vec<_>>()
            )
        });
        let rect = node.bounds().expect("Position du bouton");
        let pos = egui::pos2(
            ((rect.x0 + rect.x1) * 0.5) as f32,
            ((rect.y0 + rect.y1) * 0.5) as f32,
        );
        self.press_at(pos);
    }

    fn click_at(&mut self, pos: egui::Pos2) {
        self.press_at(pos);
        self.settle();
    }

    fn press_at(&mut self, pos: egui::Pos2) {
        self.tick(vec![
            egui::Event::PointerMoved(pos),
            egui::Event::PointerButton {
                pos,
                button: egui::PointerButton::Primary,
                pressed: true,
                modifiers: Default::default(),
            },
        ]);
        self.tick(vec![egui::Event::PointerButton {
            pos,
            button: egui::PointerButton::Primary,
            pressed: false,
            modifiers: Default::default(),
        }]);
    }
}

#[test]
fn long_diagnostic_values_do_not_clip_or_shift_the_sidebar() {
    let mut h = Harness::new();
    h.app.report = Some(repair::Report {
        nonmanifold: 16,
        degenerate: 21,
        duplicate_faces: 34,
        shells: 2,
        small_shells: 1,
        attached_shells: 2,
        vertex_contacts: 2,
        intersections: 288,
        ..Default::default()
    });
    for size in [vec2(1320., 820.), vec2(720., 460.), vec2(1920., 1080.)] {
        h.window_size = size;
        h.settle();
        let view = h.app.test_viewport.unwrap();
        assert!(
            (view.right() - (size.x - 290.)).abs() < 1.,
            "Vue 3D décalée : {view:?}"
        );
        for shape in &h.output.shapes {
            if shape.clip_rect.left() < size.x - 292. {
                continue;
            }
            if let egui::epaint::Shape::Text(text) = &shape.shape {
                let bounds = egui::Rect::from_min_size(text.pos, text.galley.size());
                if bounds.intersects(shape.clip_rect) {
                    assert!(
                        bounds.left() >= view.right() && bounds.right() <= size.x,
                        "Texte rogné à {size:?} : {:?}, {bounds:?}, vue {view:?}",
                        text.galley.text()
                    );
                }
            }
        }
    }
}

#[test]
fn complete_analysis_requires_a_warning_and_preserves_the_model() {
    let mut h = Harness::new();
    let source = h.app.model.clone().unwrap();
    h.app.report.as_mut().unwrap().intersections_limited = true;
    h.tick(Vec::new());
    h.click("Analyse complète…");
    assert!(h.app.confirm_complete_analysis);
    assert!(!h.app.complete_analysis && h.app.report_job.is_none());
    assert!(h.output.shapes.iter().any(|s|matches!(&s.shape,egui::epaint::Shape::Text(t) if t.galley.text().contains("plusieurs minutes"))));
    h.click("Rester en contrôle rapide");
    assert!(!h.app.confirm_complete_analysis);
    assert!(h.app.report.unwrap().intersections_limited);
    h.click("Analyse complète…");
    h.click("Lancer l'analyse complète");
    assert!(h.app.complete_analysis);
    assert!(!h.app.report.unwrap().intersections_limited);
    assert!(Arc::ptr_eq(h.app.model.as_ref().unwrap(), &source));
    assert!(h.app.history.is_empty());
}

#[test]
fn cancelling_complete_analysis_keeps_the_previous_partial_report() {
    let mut h = Harness::new();
    h.app.report.as_mut().unwrap().intersections_limited = true;
    let old_report = h.app.report;
    h.app.repair_after_analysis = true;
    let source = h.app.model.clone().unwrap();
    let control = Arc::new(repair::Progress::default());
    let (tx, rx) = channel();
    h.app.report_job = Some(ReportJob {
        source: source.clone(),
        progress: Some(control.clone()),
        receiver: rx,
    });
    h.tick(Vec::new());
    h.tick(Vec::new());
    h.click_once("Annuler le calcul");
    assert!(control.cancelled());
    tx.send(repair::inspect(&source.mesh)).ok().unwrap();
    h.settle();
    assert_eq!(h.app.report, old_report);
    assert!(!h.app.repair_after_analysis);
    assert!(!h.app.complete_analysis);
    assert!(Arc::ptr_eq(h.app.model.as_ref().unwrap(), &source));
    assert!(h.app.history.is_empty());
}

#[test]
fn changing_the_mesh_cancels_the_old_complete_analysis() {
    let mut h = Harness::new();
    let source = h.app.model.clone().unwrap();
    let control = Arc::new(repair::Progress::default());
    let (tx, rx) = channel();
    h.app.report_job = Some(ReportJob {
        source: source.clone(),
        progress: Some(control.clone()),
        receiver: rx,
    });
    let next = Arc::new(source.with_mesh(source.mesh.scaled([2.0; 3]), false));
    h.app.show_model(&h.ctx, &h.frame, next.clone());
    assert!(control.cancelled());
    assert!(tx.send(repair::inspect(&source.mesh)).is_err());
    h.settle();
    assert!(Arc::ptr_eq(h.app.model.as_ref().unwrap(), &next));
}

#[test]
fn piece_buttons_select_isolate_restore_delete_and_undo() {
    let mut h = Harness::new();
    let source = h.app.model.clone().unwrap();
    h.click("Morceaux");
    assert!(h.app.show_components);
    h.click("2 · 4 triangles");
    assert_eq!(h.app.component_view.selected, Some(1));
    h.click("Isoler");
    assert_eq!(h.app.component_view.visible, [false, true]);
    assert_eq!(h.app.component_mesh.as_ref().unwrap().triangle_count(), 4);
    h.click("Tout afficher");
    assert_eq!(h.app.component_view.visible, [true, true]);
    assert_eq!(h.app.component_mesh.as_ref().unwrap().triangle_count(), 8);
    assert!(Arc::ptr_eq(h.app.model.as_ref().unwrap(), &source));
    h.click("Supprimer");
    assert_eq!(h.app.model.as_ref().unwrap().mesh.triangle_count(), 4);
    assert_eq!(h.app.history.len(), 1);
    h.click("↶ Annuler");
    assert!(Arc::ptr_eq(h.app.model.as_ref().unwrap(), &source));
    assert_eq!(h.app.model.as_ref().unwrap().mesh.triangle_count(), 8);
    assert!(h.app.history.is_empty());
}

#[test]
fn selected_piece_export_uses_original_mesh_and_toolbar_exports_every_piece() {
    let mut h = Harness::new();
    let dir = std::env::temp_dir().join(format!(
        "orbite-pieces-{}-{}",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    ));
    std::fs::create_dir(&dir).unwrap();
    let source = h.app.model.clone().unwrap();
    let mut model = source.with_mesh(source.mesh.clone(), source.smooth);
    model.path = dir.join("source.obj");
    h.app.model = Some(Arc::new(model));
    h.app.s.quick_export = true;
    h.click("Morceaux");
    h.click("2 · 4 triangles");
    h.click("Isoler");
    h.click("Exporter ce morceau…");
    h.click("FBX binaire");
    let piece_path = dir.join("source-morceau-2.fbx");
    let exported = crate::import::load(&piece_path).unwrap();
    assert_eq!(exported.mesh.triangle_count(), 4);
    assert!((exported.stats.min.x - 20.0).abs() < 1e-6);
    assert_eq!(h.app.model.as_ref().unwrap().mesh.triangle_count(), 8);
    h.click("💾 Exporter ⏷");
    h.click("STL binaire Impression 3D, compact");
    let whole_path = dir.join("source.stl");
    assert_eq!(
        crate::import::load(&whole_path)
            .unwrap()
            .mesh
            .triangle_count(),
        8
    );
    std::fs::remove_file(piece_path).unwrap();
    std::fs::remove_file(whole_path).unwrap();
    std::fs::remove_dir(dir).unwrap();
}

#[test]
fn crossing_row_activates_markers_and_navigation() {
    let mut h = Harness::new();
    let source = h.app.model.clone().unwrap();
    let mut mesh = source.mesh.clone();
    for p in &mut mesh.positions[4..] {
        p[0] -= 18.0;
        p[1] += 2.0;
        p[2] += 2.0;
    }
    mesh.recompute_normals();
    let model = Arc::new(source.with_mesh(mesh, false));
    h.app.show_model(&h.ctx, &h.frame, model);
    h.settle();
    let report = h.app.report.unwrap();
    assert!(report.intersections > 0);
    assert!(report.has_defects());
    h.click("Surfaces qui se croisent");
    assert!(h.app.diagnostics.visible);
    assert_eq!(h.app.diagnostics.filter, Some(Kind::Intersection));
    h.click("→");
    assert_eq!(h.app.diagnostics.selected, 1);
    assert!(h.app.camera.goal.target.is_finite());
}

#[test]
fn measured_segment_drives_uniform_whole_model_resize_and_undo() {
    let mut h = Harness::new();
    h.click("Retouche");
    let source = h.app.model.clone().unwrap();
    h.app.measure.enabled = true;
    h.app.measure.add(Vec3::ZERO, 1.0);
    h.app.measure.add(Vec3::new(2.0, 0.0, 0.0), 1.0);
    h.app.measure.target_mm = 3.0;
    h.settle();
    h.click("Redimensionner à cette mesure");
    let after = h.app.model.as_ref().unwrap();
    for (a, b) in after.mesh.positions.iter().zip(&source.mesh.positions) {
        for k in 0..3 {
            assert!((a[k] - b[k] * 1.5).abs() < 1e-5);
        }
    }
    assert!((h.app.measure.length_mm(after.unit_mm).unwrap() - 3.0).abs() < 1e-5);
    h.click("↶ Annuler");
    assert!(Arc::ptr_eq(h.app.model.as_ref().unwrap(), &source));
}

#[test]
fn measuring_two_clicked_vertices_in_the_viewport_produces_a_target_scale() {
    let mut h = Harness::new();
    // Le harnais est très haut pour dérouler tout le panneau : élargir le
    // cadrage horizontal pour que les deux sommets restent dans le viewport.
    h.app.camera.goal.distance *= 3.0;
    h.app.camera.cur = h.app.camera.goal;
    h.click("Mesurer");
    assert!(h.app.measure.enabled);
    let points = [Vec3::new(10.0, 0.0, 0.0), Vec3::new(0.0, 10.0, 0.0)];
    for point in points {
        let rect = h.app.test_viewport.unwrap();
        let u = h.app.uniforms(rect.width() / rect.height());
        let mvp = Mat4::from_cols_array_2d(&u.view_proj) * Mat4::from_cols_array_2d(&u.model);
        // Viser juste à l'intérieur de la face visible, puis accrocher son sommet.
        let target = point.lerp(Vec3::splat(10.0 / 3.0), 0.05);
        let pos = diagnostics::screen(mvp * target.extend(1.0), rect);
        assert!(rect.contains(pos), "Le point testé doit être visible");
        h.click_at(pos);
    }
    assert_eq!(h.app.measure.points, points);
    let measured = h.app.measure.length_mm(1.0).unwrap();
    assert!((measured - 200.0f32.sqrt()).abs() < 1e-4);
    h.app.measure.target_mm = measured * 1.5;
    h.settle();
    let source = h.app.model.clone().unwrap();
    h.click("Redimensionner à cette mesure");
    for (after, before) in h
        .app
        .model
        .as_ref()
        .unwrap()
        .mesh
        .positions
        .iter()
        .zip(&source.mesh.positions)
    {
        for k in 0..3 {
            assert!((after[k] - before[k] * 1.5).abs() < 1e-4);
        }
    }
}

#[test]
fn local_correction_button_fixes_intersections_and_can_be_undone() {
    for complete in [false, true] {
        local_correction_flow(complete);
    }
}

fn local_correction_flow(complete: bool) {
    let mut h = Harness::new();
    let source = h.app.model.clone().unwrap();
    let mut mesh = source.mesh.clone();
    for p in &mut mesh.positions[4..] {
        p[0] -= 18.0;
        p[1] += 2.0;
        p[2] += 2.0;
    }
    mesh.recompute_normals();
    let source = Arc::new(source.with_mesh(mesh, false));
    h.app.show_model(&h.ctx, &h.frame, source.clone());
    h.app.rebuild_step_mm = 0.5;
    h.settle();
    assert!(h.app.report.unwrap().intersections > 0);
    if complete {
        h.app.report.as_mut().unwrap().intersections_limited = true;
        h.tick(Vec::new());
        h.click("Analyse complète…");
        h.click("Lancer l'analyse complète");
        assert!(h.app.complete_analysis);
    }
    h.click("Réparer");
    assert!(h.app.report.unwrap().printable());
    assert_eq!(h.app.report.unwrap().intersections, 0);
    assert_eq!(h.app.history.len(), 1);
    assert_eq!(h.app.complete_analysis, complete);
    h.click("↶ Annuler");
    assert!(Arc::ptr_eq(h.app.model.as_ref().unwrap(), &source));
}

#[test]
fn repair_button_gets_consent_for_full_analysis_then_runs_the_whole_repair() {
    let mut h = Harness::new();
    let original = h.app.model.clone().unwrap();
    let mut mesh = original.mesh.clone();
    for p in &mut mesh.positions[4..] {
        p[0] -= 18.;
        p[1] += 2.;
        p[2] += 2.;
    }
    mesh.recompute_normals();
    let source = Arc::new(original.with_mesh(mesh, false));
    h.app.show_model(&h.ctx, &h.frame, source.clone());
    h.settle();
    h.app.report.as_mut().unwrap().intersections_limited = true;
    h.tick(Vec::new());
    h.click("Réparer");
    assert!(h.app.repair_after_analysis && h.app.confirm_complete_analysis);
    assert!(h.app.editing.is_none() && h.app.report_job.is_none());
    h.click("Analyser complètement et réparer");
    assert!(h.app.report.unwrap().printable());
    assert!(h.app.complete_analysis && !h.app.repair_after_analysis);
    assert_eq!(h.app.history.len(), 1);
    let labels: Vec<_> = h
        .output
        .platform_output
        .accesskit_update
        .as_ref()
        .unwrap()
        .nodes
        .iter()
        .filter_map(|(_, n)| n.label())
        .collect();
    assert!(!labels.contains(&"Réparation approfondie"));
    assert!(!labels.contains(&"Corriger les croisements localement"));
    h.click("↶ Annuler");
    assert!(Arc::ptr_eq(h.app.model.as_ref().unwrap(), &source));
}

#[test]
fn model_and_retouch_tabs_separate_inspection_and_geometry_tools() {
    let mut h = Harness::new();
    let labels = |h: &Harness| {
        h.output
            .platform_output
            .accesskit_update
            .as_ref()
            .unwrap()
            .nodes
            .iter()
            .filter_map(|(_, n)| n.label().map(str::to_string))
            .collect::<Vec<_>>()
    };
    assert!(labels(&h).iter().any(|s| s == "Morceaux"));
    assert!(!labels(&h).iter().any(|s| s == "Garder les proportions"));
    h.click("Retouche");
    let shown = labels(&h);
    assert!(shown.iter().any(|s| s == "Garder les proportions"));
    assert!(shown.iter().any(|s| s == "Remailler"));
    assert!(!shown.iter().any(|s| s == "Morceaux"));
    assert!(!shown.iter().any(|s| s == "Reconstruire tout le volume"));
    h.click("Reconstruction globale (voxel, secours)");
    assert!(
        labels(&h)
            .iter()
            .any(|s| s == "Reconstruire tout le volume")
    );
    h.click("Modèle");
    assert!(labels(&h).iter().any(|s| s == "Morceaux"));
}

#[test]
fn a_crashed_edit_frees_the_interface_and_keeps_the_model() {
    let mut h = Harness::new();
    let ctx = h.ctx.clone();
    h.app.edit(&ctx, "Calcul", |_| -> Result<Edit> { panic!("erreur volontaire du test") });
    h.settle();
    assert!(h.app.editing.is_none());
    assert!(h.app.model.is_some());
}

#[test]
fn cut_tab_splits_the_model_offers_each_half_and_undoes() {
    let mut h = Harness::new();
    let labels = |h: &Harness| {
        h.output.platform_output.accesskit_update.as_ref().unwrap().nodes.iter()
            .filter_map(|(_, n)| n.label().map(str::to_string)).collect::<Vec<_>>()
    };
    h.click("Découpe");
    assert!(labels(&h).iter().any(|s| s == "Couper en deux"));
    h.app.s.cut = crate::cut::Params { axis: crate::cut::Axis::X, position_mm: 4.0, pins: false, ..Default::default() };
    h.settle();
    h.click("Couper en deux");
    assert_eq!(h.app.history.len(), 1, "{:?}", h.app.toasts.iter().map(|t| t.text.clone()).collect::<Vec<_>>());
    let shown = labels(&h);
    assert!(shown.iter().any(|s| s == "Exporter le morceau 1…"), "{shown:?}");
    assert!(shown.iter().any(|s| s == "Exporter le morceau 2…"));
    let model = h.app.model.clone().unwrap();
    assert!(repair::check(&model.mesh).printable());
    let pieces = h.app.cut_result().unwrap();
    let halves = [pieces.mesh(&model.mesh, 0), pieces.mesh(&model.mesh, 1)];
    // Le premier tétraèdre est coupé ; le second, entier, va avec la moitié positive
    assert_eq!(repair::check(&halves[0]).shells, 1);
    assert_eq!(repair::check(&halves[1]).shells, 2);
    let ctx = h.ctx.clone();
    let frame = eframe::Frame::_new_kittest();
    h.app.undo(&ctx, &frame);
    h.settle();
    assert!(h.app.history.is_empty());
    assert!(labels(&h).iter().any(|s| s == "Couper en deux"));
}

/// Un cube plein de `size` mm, posé sur le plan y = 0 (axe vertical Y).
fn cube_model(size: f32) -> Model {
    let s = size;
    let mut mesh = crate::mesh::Mesh {
        positions: vec![[0., 0., 0.], [s, 0., 0.], [s, s, 0.], [0., s, 0.], [0., 0., s], [s, 0., s], [s, s, s], [0., s, s]],
        indices: vec![0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 3, 7, 6, 3, 6, 2, 0, 4, 7, 0, 7, 3, 1, 2, 6, 1, 6, 5],
        ..Default::default()
    };
    mesh.recompute_normals();
    Model {
        name: "cube.stl".into(),
        path: "cube.stl".into(),
        format: "STL",
        up: UpAxis::Y,
        smooth: false,
        unit_mm: 1.,
        stats: mesh.stats(),
        mesh,
        load_ms: 0.,
        standing: None,
    }
}

fn harness_with_cube() -> Harness {
    let mut h = Harness::new();
    assert!(h.app.show_model(&h.ctx, &h.frame, Arc::new(cube_model(30.0))));
    h.app.fit();
    h.app.camera.goal.distance *= 3.0;
    h.app.camera.cur = h.app.camera.goal;
    h.settle();
    h.click("Retouche");
    h
}

#[test]
fn hollowing_button_empties_the_part_and_can_be_undone() {
    let mut h = harness_with_cube();
    let source = h.app.model.clone().unwrap();
    h.click("Évider");
    let after = h.app.model.clone().unwrap();
    assert!(!Arc::ptr_eq(&after, &source), "Le modèle doit être évidé");
    // 30 mm de côté, paroi de 2 mm : il reste moins de la moitié de la matière.
    assert!(after.mesh.stats().volume < source.stats.volume * 0.5);
    assert!(repair::check(&after.mesh).printable());
    h.click("↶ Annuler");
    assert!(Arc::ptr_eq(h.app.model.as_ref().unwrap(), &source));
}

#[test]
fn a_hole_placed_by_a_click_is_drilled_there() {
    let mut h = harness_with_cube();
    h.click("Placer les trous à la main");
    assert!(h.app.hollow_picks.placing);
    // Le milieu du dessus du cube, visible depuis la vue de départ.
    let top = Vec3::new(15.0, 30.0, 15.0);
    let rect = h.app.test_viewport.unwrap();
    let u = h.app.uniforms(rect.width() / rect.height());
    let mvp = Mat4::from_cols_array_2d(&u.view_proj) * Mat4::from_cols_array_2d(&u.model);
    let pos = diagnostics::screen(mvp * top.extend(1.0), rect);
    assert!(rect.contains(pos), "Le point testé doit être visible");
    h.click_at(pos);
    assert_eq!(h.app.hollow_picks.points.len(), 1);
    assert!(h.app.hollow_picks.points[0].distance(top) < 0.5, "{:?}", h.app.hollow_picks.points);
    let source = h.app.model.clone().unwrap();
    h.click("Évider");
    let after = h.app.model.clone().unwrap();
    assert!(!Arc::ptr_eq(&after, &source));
    assert!(repair::check(&after.mesh).printable());
    // Le trou s'ouvre au point cliqué : le bord de son polygone est sur le dessus, autour du clic.
    let rim = after.mesh.positions.iter().map(|p| Vec3::from(*p)).filter(|p| (p.y - 30.0).abs() < 1e-3 && (1.4..1.7).contains(&p.distance(top))).count();
    assert!(rim >= 16, "Le trou doit s'ouvrir au point cliqué ({rim} sommets du bord)");
    assert!(!h.app.hollow_picks.placing, "La pose s'arrête une fois l'évidage lancé");
}

/// Pose le texte « AB » d'un clic au milieu du dessus du cube de 30 mm, puis l'applique.
fn text_on_top_of_cube(engraved: bool) -> (Arc<Model>, Arc<Model>) {
    let mut h = harness_with_cube();
    h.app.s.text.text = "AB".into();
    h.app.s.text.font = "-".into();
    h.app.s.text.engraved = engraved;
    h.click("Placer sur le modèle");
    assert!(h.app.text_picks.placing);
    let top = Vec3::new(15.0, 30.0, 15.0);
    let rect = h.app.test_viewport.unwrap();
    let u = h.app.uniforms(rect.width() / rect.height());
    let mvp = Mat4::from_cols_array_2d(&u.view_proj) * Mat4::from_cols_array_2d(&u.model);
    let pos = diagnostics::screen(mvp * top.extend(1.0), rect);
    h.click_at(pos);
    let at = h.app.text_picks.at.expect("Le clic pose le texte");
    assert!(at.origin.as_vec3().distance(top) < 0.5 && at.normal.y > 0.99, "{at:?}");
    let source = h.app.model.clone().unwrap();
    h.click(if engraved { "Graver le texte" } else { "Ajouter le texte" });
    let after = h.app.model.clone().unwrap();
    assert!(!Arc::ptr_eq(&after, &source), "{:?}", h.app.toasts.iter().map(|t| t.text.clone()).collect::<Vec<_>>());
    assert!(repair::check(&after.mesh).printable());
    h.click("↶ Annuler");
    assert!(Arc::ptr_eq(h.app.model.as_ref().unwrap(), &source));
    (source, after)
}

#[test]
fn text_placed_by_a_click_stands_on_the_surface() {
    let (source, after) = text_on_top_of_cube(false);
    let s = after.mesh.stats();
    assert!((s.max.y - 31.0).abs() < 1e-3, "Lettres de 1 mm au-dessus du dessus : {}", s.max.y);
    assert!(s.volume > source.stats.volume + 10.0);
}

#[test]
fn engraved_text_is_carved_where_clicked() {
    let (source, after) = text_on_top_of_cube(true);
    let s = after.mesh.stats();
    assert!((s.max.y - 30.0).abs() < 1e-3);
    assert!(s.volume < source.stats.volume - 10.0);
}

#[test]
fn cut_gizmo_moves_and_tilts_the_plane_without_turning_the_view() {
    let mut h = Harness::new();
    h.click("Découpe");
    let model = h.app.model.clone().unwrap();
    let st = model.stats_mm();
    h.app.s.cut = crate::cut::Params { axis: crate::cut::Axis::Z, position_mm: crate::cut::middle_mm(&model, crate::cut::Axis::Z), ..Default::default() };
    h.settle();
    // Laisser la caméra finir son cadrage : le gizmo suit la vue
    for _ in 0..2000 {
        if h.app.camera.cur == h.app.camera.goal {
            break;
        }
        h.tick(Vec::new());
    }
    assert!(h.app.camera.cur == h.app.camera.goal, "la caméra bouge encore");
    let pose = h.app.camera.goal;
    let drag = |h: &mut Harness, from: egui::Pos2, by: egui::Vec2| {
        h.tick(vec![
            egui::Event::PointerMoved(from),
            egui::Event::PointerButton { pos: from, button: egui::PointerButton::Primary, pressed: true, modifiers: Default::default() },
        ]);
        for i in 1..=10 {
            h.tick(vec![egui::Event::PointerMoved(from + by * (i as f32 / 10.0))]);
        }
        let to = from + by;
        h.tick(vec![egui::Event::PointerButton { pos: to, button: egui::PointerButton::Primary, pressed: false, modifiers: Default::default() }]);
        h.settle();
    };

    // Flèche Z (l'axe de coupe) : tirer vers son bout monte le plan
    let arrow = |h: &Harness, j: usize| {
        let g = h.app.cut_gizmo_shape().expect("gizmo affiché");
        let (tip, _) = g.arrows[j].expect("flèche visible");
        let from = g.center + (tip - g.center) * 0.8;
        assert_eq!(g.pick(from).map(|p| p.0), Some(super::cut::Handle::Move(j)));
        (from, (tip - g.center).normalized())
    };
    let (from, dir) = arrow(&h, 2);
    let before = h.app.s.cut.position_mm;
    drag(&mut h, from, dir * 30.0);
    let after = h.app.s.cut.position_mm;
    assert!(after > before && after <= st.max[2], "{before} → {after}");
    assert_eq!(h.app.s.cut.offset_mm, [0.0; 2]);
    assert!(h.app.camera.goal == pose, "la vue a tourné");

    // Flèche X : décale le centre du plan sans changer la hauteur de coupe
    let (from, dir) = arrow(&h, 0);
    drag(&mut h, from, dir * 30.0);
    assert!(h.app.s.cut.offset_mm[0] > 0.0 && h.app.s.cut.offset_mm[1] == 0.0, "{:?}", h.app.s.cut.offset_mm);
    assert_eq!(h.app.s.cut.position_mm, after);
    assert!(h.app.camera.goal == pose, "la vue a tourné");

    // Anneau : tirer le long de son sens positif incline le plan
    let g = h.app.cut_gizmo_shape().unwrap();
    let (i, (pos, rate)) = g.rings.iter().enumerate()
        .flat_map(|(i, r)| r.iter().map(move |q| (i, *q)))
        .filter(|(i, (pos, _))| g.pick(*pos).map(|p| p.0) == Some(super::cut::Handle::Tilt(*i)))
        .max_by(|x, y| x.1.1.length().total_cmp(&y.1.1.length()))
        .expect("anneau à saisir");
    drag(&mut h, pos, rate.normalized() * 25.0);
    let tilt = h.app.s.cut.tilt_deg[i];
    assert!(tilt > 0.5 && tilt <= 60.0, "inclinaison {tilt}");
    assert_eq!(h.app.s.cut.tilt_deg[1 - i], 0.0);
    assert!(h.app.camera.goal == pose, "la vue a tourné");

    // Hors du gizmo, la vue tourne comme avant
    let viewport = h.app.test_viewport.unwrap();
    drag(&mut h, viewport.left_center() + egui::vec2(30.0, 0.0), egui::vec2(40.0, 0.0));
    assert!(h.app.camera.goal != pose);
}

#[test]
fn cut_ring_switches_axis_past_45_degrees_without_moving_the_plane() {
    let mut h = Harness::new();
    h.click("Découpe");
    let model = h.app.model.clone().unwrap();
    h.app.s.cut = crate::cut::Params { axis: crate::cut::Axis::Z, position_mm: crate::cut::middle_mm(&model, crate::cut::Axis::Z), ..Default::default() };
    h.settle();
    for _ in 0..2000 {
        if h.app.camera.cur == h.app.camera.goal {
            break;
        }
        h.tick(Vec::new());
    }
    // Point d'anneau le plus facile à tirer
    let g = h.app.cut_gizmo_shape().unwrap();
    let (pos, rate) = g.rings.iter().enumerate()
        .flat_map(|(i, r)| r.iter().map(move |q| (i, *q)))
        .filter(|(i, (pos, _))| g.pick(*pos).map(|p| p.0) == Some(super::cut::Handle::Tilt(*i)))
        .map(|(_, q)| q)
        .max_by(|x, y| x.1.length().total_cmp(&y.1.length()))
        .expect("anneau à saisir");
    // Plan vu par l'app, avec le côté des tenons
    let state = |h: &Harness| {
        let p = h.app.s.cut;
        let plane = p.plane(model.stats.min, model.stats.max, model.unit_mm);
        (p, plane, if p.pins_on_positive { -plane.normal } else { plane.normal })
    };
    let (_, start, _) = state(&h);
    h.tick(vec![
        egui::Event::PointerMoved(pos),
        egui::Event::PointerButton { pos, button: egui::PointerButton::Primary, pressed: true, modifiers: Default::default() },
    ]);
    // Environ 80° en 80 pas d'à peu près 1° : `rate` donne les pixels pour 1 radian
    let steps = 80;
    let by = rate * 80f32.to_radians();
    let mut seen = vec![state(&h)];
    for i in 1..=steps {
        h.tick(vec![egui::Event::PointerMoved(pos + by * (i as f32 / steps as f32))]);
        seen.push(state(&h));
    }
    let end = pos + by;
    h.tick(vec![egui::Event::PointerButton { pos: end, button: egui::PointerButton::Primary, pressed: false, modifiers: Default::default() }]);
    h.settle();
    let switch = seen.windows(2).position(|w| w[0].0.axis != w[1].0.axis).expect("l'axe aurait dû changer");
    let (before, after) = (&seen[switch], &seen[switch + 1]);
    assert_eq!(before.0.axis, crate::cut::Axis::Z);
    // Le plan ne saute pas : il a tourné d'un seul pas, autour du même point, tenons du même côté
    let turned = before.2.dot(after.2).clamp(-1.0, 1.0).acos().to_degrees();
    assert!(turned < 2.0, "le plan a sauté de {turned}° en changeant d'axe");
    assert!((before.1.origin - after.1.origin).length() < 1e-3, "{:?} → {:?}", before.1.origin, after.1.origin);
    // Le panneau suit : bornes de ses curseurs respectées, sur l'axe le plus proche
    for (p, plane, _) in &seen {
        assert!(p.tilt_deg.iter().all(|t| t.abs() <= 60.0), "{p:?}");
        let k = p.axis.index();
        assert!((0..3).all(|j| plane.normal[j].abs() <= plane.normal[k].abs() + 1e-6), "{p:?}");
    }
    // Pas de butée : le plan a continué de tourner bien au-delà des 60° d'avant
    let (last, plane, _) = state(&h);
    assert!(last.axis != crate::cut::Axis::Z);
    let total = start.normal.dot(plane.normal).abs().acos().to_degrees();
    assert!(total > 65.0, "inclinaison totale {total}°");
}

#[test]
fn cut_tab_cuts_only_the_clicked_section() {
    let mut h = Harness::new();
    let labels = |h: &Harness| {
        h.output.platform_output.accesskit_update.as_ref().unwrap().nodes.iter()
            .filter_map(|(_, n)| n.label().map(str::to_string)).collect::<Vec<_>>()
    };
    h.click("Découpe");
    // Le plan z = 3 traverse les deux tétraèdres : deux sections
    h.app.s.cut = crate::cut::Params { axis: crate::cut::Axis::Z, position_mm: 3.0, pins: false, ..Default::default() };
    h.settle();
    // Vue plus large : la vue cadrée par défaut coupe le bord gauche du modèle dans cette fenêtre haute
    h.app.camera.goal.distance *= 3.0;
    for _ in 0..2000 {
        if h.app.camera.cur == h.app.camera.goal {
            break;
        }
        h.tick(Vec::new());
    }
    let model = h.app.model.clone().unwrap();
    let click = |h: &mut Harness, q: Vec3| {
        let (rect, mvp) = h.app.cut.view.unwrap();
        let at = crate::diagnostics::screen(mvp * q.extend(1.0), rect);
        h.tick(vec![egui::Event::PointerMoved(at)]);
        h.tick(vec![egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed: true, modifiers: Default::default() }]);
        h.tick(vec![egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed: false, modifiers: Default::default() }]);
        h.tick(Vec::new());
    };
    // Clic sur la section du premier tétraèdre : choisie, puis retirée, puis choisie de nouveau
    click(&mut h, Vec3::new(2.0, 2.0, 3.0));
    assert_eq!(h.app.cut.picks.len(), 1);
    assert_eq!(h.app.cut_chosen().map(|(c, total)| (c.len(), total)), Ok((1, 2)));
    assert!(labels(&h).iter().any(|s| s == "Toutes"), "{:?}", labels(&h));
    assert!(h.app.camera.goal == h.app.camera.cur, "le clic ne doit pas tourner la vue");
    click(&mut h, Vec3::new(3.0, 1.0, 3.0));
    assert!(h.app.cut.picks.is_empty());
    click(&mut h, Vec3::new(2.0, 2.0, 3.0));
    assert_eq!(h.app.cut.picks.len(), 1);
    h.click("Couper en deux");
    assert_eq!(h.app.history.len(), 1, "{:?}", h.app.toasts.iter().map(|t| t.text.clone()).collect::<Vec<_>>());
    let cut = h.app.model.clone().unwrap();
    let pieces = h.app.cut_result().unwrap();
    let halves = [pieces.mesh(&cut.mesh, 0), pieces.mesh(&cut.mesh, 1)];
    // Seul le premier tétraèdre est coupé : le second, entier, reste avec le bas du premier
    assert_eq!(repair::check(&halves[0]).shells, 2);
    assert_eq!(repair::check(&halves[1]).shells, 1);
    assert!(halves[1].stats().max.x < 10.5);
    assert!(model.mesh.triangle_count() < cut.mesh.triangle_count());
}

#[test]
fn cut_again_makes_three_pieces_and_undo_removes_one_cut_at_a_time() {
    let mut h = Harness::new();
    let labels = |h: &Harness| {
        h.output.platform_output.accesskit_update.as_ref().unwrap().nodes.iter()
            .filter_map(|(_, n)| n.label().map(str::to_string)).collect::<Vec<_>>()
    };
    let toasts = |h: &Harness| h.app.toasts.iter().map(|t| t.text.clone()).collect::<Vec<_>>();
    h.click("Découpe");
    // Première coupe : le premier tétraèdre en deux, le second suit la moitié positive
    h.app.s.cut = crate::cut::Params { axis: crate::cut::Axis::X, position_mm: 4.0, pins: false, ..Default::default() };
    h.settle();
    h.click("Couper en deux");
    assert_eq!(h.app.history.len(), 1, "{:?}", toasts(&h));
    let first = h.app.model.clone().unwrap();
    assert_eq!(h.app.cut_result().unwrap().count(), 2);

    // Couper encore : le plan revient, les morceaux restent
    h.click("Couper encore");
    h.settle();
    assert!(labels(&h).iter().any(|s| s == "Couper en deux"), "{:?}", labels(&h));
    assert!(labels(&h).iter().any(|s| s == "Voir les morceaux"));
    assert!(Arc::ptr_eq(h.app.model.as_ref().unwrap(), &first));
    // Second tétraèdre (écarté de 10 mm en X) coupé à mi-hauteur, seul
    h.app.s.cut = crate::cut::Params { axis: crate::cut::Axis::X, position_mm: 35.0, pins: false, ..Default::default() };
    h.app.cut.picks = vec![glam::DVec3::new(35.0, 1.0, 1.0)];
    h.settle();
    assert_eq!(h.app.cut_chosen().map(|(c, total)| (c.len(), total)), Ok((1, 1)));
    h.click("Couper en deux");
    assert_eq!(h.app.history.len(), 2, "{:?}", toasts(&h));
    let model = h.app.model.clone().unwrap();
    let pieces = h.app.cut_result().expect("morceaux de la seconde coupe");
    assert_eq!(pieces.count(), 3);
    let shown = labels(&h);
    for k in 1..=3 {
        assert!(shown.iter().any(|s| *s == format!("Exporter le morceau {k}…")), "{shown:?}");
    }
    // Chaque morceau, seul, est prêt à imprimer ; ensemble ils redonnent tout le modèle
    let mut total = 0;
    for k in 0..3 {
        let piece = pieces.mesh(&model.mesh, k);
        assert!(repair::check(&piece).printable(), "morceau {}", k + 1);
        total += piece.triangle_count();
    }
    assert_eq!(total, model.mesh.triangle_count());
    // Le premier morceau n'a pas bougé : le moitié négative de la première coupe
    assert!(pieces.mesh(&model.mesh, 0).stats().max.x < 4.5);

    // Ctrl+Z défait une coupe à la fois
    let ctx = h.ctx.clone();
    let frame = eframe::Frame::_new_kittest();
    h.app.undo(&ctx, &frame);
    h.settle();
    assert!(Arc::ptr_eq(h.app.model.as_ref().unwrap(), &first));
    assert_eq!(h.app.cut_result().unwrap().count(), 2);
    let shown = labels(&h);
    assert!(shown.iter().any(|s| s == "Exporter le morceau 2…"), "{shown:?}");
    assert!(!shown.iter().any(|s| s == "Exporter le morceau 3…"));
    h.app.undo(&ctx, &frame);
    h.settle();
    assert!(h.app.history.is_empty() && h.app.cut_result().is_none());
}

#[test]
fn redo_cut_goes_back_to_the_plane_with_the_same_settings() {
    let mut h = Harness::new();
    let labels = |h: &Harness| {
        h.output.platform_output.accesskit_update.as_ref().unwrap().nodes.iter()
            .filter_map(|(_, n)| n.label().map(str::to_string)).collect::<Vec<_>>()
    };
    h.click("Découpe");
    let original = h.app.model.clone().unwrap();
    let params = crate::cut::Params {
        axis: crate::cut::Axis::Z,
        position_mm: 3.0,
        tilt_deg: [4.0, -2.5],
        offset_mm: [1.5, 0.0],
        pins: false,
        gap_mm: 12.0,
        ..Default::default()
    };
    let picks = vec![glam::DVec3::new(2.0, 2.0, 3.0)];
    h.app.s.cut = params;
    h.app.cut.picks = picks.clone();
    h.settle();
    h.click("Couper en deux");
    assert_eq!(h.app.history.len(), 1);
    // On dérègle le panneau : « Refaire la coupe » doit remettre les réglages de la coupe
    h.app.s.cut.position_mm = 7.0;
    h.app.cut.picks.clear();
    h.click("Refaire la coupe");
    assert!(h.app.history.is_empty());
    assert!(Arc::ptr_eq(h.app.model.as_ref().unwrap(), &original));
    let p = h.app.s.cut;
    assert_eq!((p.axis, p.position_mm, p.tilt_deg, p.offset_mm, p.gap_mm, p.pins), (params.axis, params.position_mm, params.tilt_deg, params.offset_mm, params.gap_mm, params.pins));
    assert_eq!(h.app.cut.picks, picks);
    assert!(labels(&h).iter().any(|s| s == "Couper en deux"), "{:?}", labels(&h));
    h.settle();
    // Les réglages tiennent au fil des images, et la coupe ajustée se refait
    assert_eq!(h.app.s.cut.position_mm, 3.0);
    assert_eq!(h.app.cut.picks, picks);
    h.app.s.cut.position_mm = 3.5;
    h.click("Couper en deux");
    assert_eq!(h.app.history.len(), 1);
    assert_eq!(h.app.cut_result().unwrap().count(), 2);
}

#[test]
fn a_folder_is_repaired_from_the_model_tab() {
    let dir = std::env::temp_dir().join(format!("orbite-dossier-ui-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    // Un cube auquel il manque une face : un trou à boucher.
    let mut mesh = cube_model(20.0).mesh;
    mesh.indices.truncate(mesh.indices.len() - 3);
    crate::export::save(&mesh, UpAxis::Z, 1.0, crate::export::Format::StlBinary, &dir.join("troue.stl")).unwrap();
    let labels = |h: &Harness| {
        h.output.platform_output.accesskit_update.as_ref().unwrap().nodes.iter()
            .filter_map(|(_, n)| n.label().map(str::to_string)).collect::<Vec<_>>()
    };
    let mut h = Harness::new();
    let shown = h.app.model.clone().unwrap();
    assert!(labels(&h).iter().any(|s| s == "Choisir un dossier…"));
    let ctx = h.ctx.clone();
    h.app.start_batch(&ctx, &dir);
    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(60);
    while h.app.batch.job.as_ref().is_some_and(|j| j.running()) {
        assert!(std::time::Instant::now() < deadline, "Le dossier n'a pas fini");
        h.tick(Vec::new());
        std::thread::sleep(std::time::Duration::from_millis(5));
    }
    h.settle();
    let job = h.app.batch.job.as_ref().unwrap();
    assert_eq!(job.entries.len(), 1);
    assert!(job.entries[0].outcome.written(), "{:?}", job.entries);
    assert!(job.out_dir.join("troue.stl").is_file());
    assert!(job.out_dir.join(crate::batch::REPORT_FILE).is_file());
    assert!(labels(&h).iter().any(|s| s == "Ouvrir le dossier des réparés"));
    assert!(Arc::ptr_eq(h.app.model.as_ref().unwrap(), &shown), "le modèle affiché ne change pas");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn thin_wall_map_colors_a_hollowed_part_and_follows_undo() {
    let mut h = harness_with_cube();
    let source = h.app.model.clone().unwrap();
    h.click("Évider");
    h.click("Impression");
    h.click("Afficher la carte des épaisseurs");
    assert!(h.app.thin.show);
    let shown = h.app.display_override().expect("La carte doit remplacer le modèle à l'écran");
    let summary = h.app.thin.summary.unwrap();
    // Paroi de 2 mm, minimum de 0,8 mm : rien de trop fin, presque tout mesuré.
    assert!(summary.thin_share < 0.02, "{summary:?}");
    assert!(summary.unknown_share < 0.1, "{summary:?}");
    assert!(summary.thinnest.is_some_and(|t| t > 1.0), "{summary:?}");
    assert!(shown.colors.as_ref().unwrap().iter().all(|&c| c != crate::thickness::color(Some(0.0), 1.0)));
    h.app.s.thin_mm = 3.0;
    h.app.recolor_thin(&h.ctx, &h.frame);
    let thick = h.app.thin.summary.unwrap();
    assert!(thick.thin_share > 0.9, "{summary:?} {thick:?}");
    // Ctrl+Z : la carte suit la pièce pleine, trop épaisse pour être mesurée.
    h.click("↶ Annuler");
    assert!(Arc::ptr_eq(h.app.model.as_ref().unwrap(), &source));
    assert!(h.app.thin.show);
    assert!(h.app.thin.summary.unwrap().unknown_share > 0.9);
    // Les morceaux et la carte ne s'affichent pas ensemble.
    h.app.set_component_colors(&h.ctx.clone(), &h.frame, true);
    assert!(!h.app.thin.show);
}

/// Carte graphique sans fenêtre ; `None` sur une machine qui n'en a pas.
fn headless_render_state() -> Option<eframe::egui_wgpu::RenderState> {
    let instance = eframe::egui_wgpu::wgpu::Instance::new(eframe::egui_wgpu::wgpu::InstanceDescriptor::new_without_display_handle());
    pollster::block_on(eframe::egui_wgpu::RenderState::create(&Default::default(), &instance, None, Default::default())).ok()
}

#[test]
fn the_section_view_hides_one_side_and_hatches_the_cut_material() {
    let Some(rs) = headless_render_state() else {
        eprintln!("Pas de carte graphique : rendu non vérifié");
        return;
    };
    let mut renderer = Renderer::new(&rs);
    let model = cube_model(30.0);
    renderer.set_mesh(&rs, &model.mesh).unwrap();
    let s = Settings::default();
    let scene = scene_of(&model, model.up);
    let mut camera = Camera { radius: scene.radius, ..Default::default() };
    camera.frame(scene.center, scene.radius);
    camera.set_view(View::Right);
    camera.cur = camera.goal;
    let cut = print::Section { on: true, axis: 0, at: 0.5, flip: false };
    let shot = |renderer: &mut Renderer, section: [f32; 4]| {
        let stage = Stage { s: &s, camera: &camera, scene: Some(scene), has_colors: false, component_colors: false, flat: true, unit_mm: 1.0, section };
        renderer.render(&rs, [160, 120], &stage.uniforms(160.0 / 120.0), &DrawFlags { edges: false, grid: false });
        let img = renderer.capture(&rs).unwrap();
        // Teinte de la matière tranchée (claire ou foncée selon la hachure)
        img.pixels().filter(|p| p[0] > 120 && p[0] as i32 - p[2] as i32 > 60 && p[0] as i32 - p[1] as i32 > 40).count()
    };
    assert_eq!(shot(&mut renderer, [0.0; 4]), 0);
    let plane = cut.plane(model.stats.min, model.stats.max);
    assert_eq!(plane, [1.0, 0.0, 0.0, 15.0]);
    // Vue depuis +X : on regarde dans la coupe, la matière tranchée remplit le carré.
    let hatched = shot(&mut renderer, plane);
    eprintln!("pixels tranchés : {hatched}");
    assert!(hatched > 2000, "{hatched}");
    // Côté gardé inversé : la moitié restante tourne sa face pleine vers nous, rien de tranché.
    let flipped = print::Section { flip: true, ..cut }.plane(model.stats.min, model.stats.max);
    assert_eq!(shot(&mut renderer, flipped), 0);
}

#[test]
fn a_standing_plate_is_laid_flat_by_the_suggested_orientation_and_undone() {
    let mut h = Harness::new();
    // Plaque de 40 × 30 × 2 mm debout : 30 mm de haut selon Y, l'axe vertical.
    let mut model = cube_model(1.0);
    let mut mesh = model.mesh.scaled([40.0, 30.0, 2.0]);
    mesh.recompute_normals();
    model = model.with_mesh(mesh, false);
    assert!(h.app.show_model(&h.ctx, &h.frame, Arc::new(model)));
    h.app.fit();
    h.settle();
    let source = h.app.model.clone().unwrap();
    h.click("Impression");
    h.click("Chercher");
    let found = h.app.orientation.result.clone().expect("Suggestions").1;
    assert!(found.best.iter().any(|b| b.0 == crate::orient::Goal::CleanSide));
    // « Moins de supports » vient en premier : à plat, rien à soutenir et 2 mm de haut.
    h.click("Appliquer");
    let laid = h.app.model.clone().unwrap();
    assert!(!Arc::ptr_eq(&laid, &source));
    let size = laid.stats.max - laid.stats.min;
    assert!((size.y - 2.0).abs() < 1e-3, "{size}");
    assert!((laid.stats.min.y - source.stats.min.y).abs() < 1e-4);
    h.click("↶ Annuler");
    assert!(Arc::ptr_eq(h.app.model.as_ref().unwrap(), &source));
}

#[test]
fn the_plate_button_lays_out_copies_and_undo_brings_the_model_back() {
    let mut h = Harness::new();
    let source = h.app.model.clone().unwrap();
    h.click("Impression");
    h.app.plate.copies = 3;
    h.click("Ranger");
    let laid = h.app.model.clone().unwrap();
    assert!(!Arc::ptr_eq(&laid, &source));
    // Deux morceaux, trois fois : six tétraèdres
    assert_eq!(laid.mesh.triangle_count(), source.mesh.triangle_count() * 3);
    assert_eq!(crate::plate::pieces(&laid.mesh).1, 6);
    // Posés sur le plancher (axe vertical Y) et dans le plateau centré
    assert!(laid.stats.min.y.abs() < 1e-4);
    assert!(laid.stats.max.x - laid.stats.min.x <= 153.36 + 1e-3);
    h.click("↶ Annuler");
    assert!(Arc::ptr_eq(h.app.model.as_ref().unwrap(), &source));
}

#[test]
fn a_recognized_lithophane_opens_lit_from_behind_and_can_be_shown_plain() {
    let mut h = Harness::new();
    let img = image::DynamicImage::ImageLuma8(image::ImageBuffer::from_fn(400, 300, |x, y| {
        image::Luma([((x as f32 * 0.05).sin() * (y as f32 * 0.04).cos() * 100.0 + 127.0) as u8])
    }));
    let params = lithophane::Params { image_w_mm: 60.0, image_h_mm: 40.0, step_mm: 0.2, ..Default::default() };
    let mut model = cube_model(1.0);
    model.up = UpAxis::Z;
    let model = model.with_mesh(lithophane::build(&img, &params).unwrap(), false).recognized();
    let (ctx, frame) = (h.ctx.clone(), eframe::Frame::_new_kittest());
    h.app.on_loaded(&ctx, &frame, model);
    h.settle();
    assert!(h.app.s.backlit && h.app.s.realistic);
    assert!(h.app.model.as_ref().unwrap().shown_up(None) == UpAxis::Y);
    h.click("Afficher normalement");
    assert!(!h.app.s.backlit && !h.app.s.realistic);
    assert!(h.app.model.as_ref().unwrap().standing.is_none());
    assert!(h.app.model.as_ref().unwrap().shown_up(None) == UpAxis::Z);
    assert!(h.app.toasts.is_empty());
}

#[test]
fn a_lithophane_written_in_centimetres_is_made_opaque_enough_to_read() {
    let img = image::DynamicImage::ImageLuma8(image::ImageBuffer::from_fn(400, 300, |x, y| {
        image::Luma([((x as f32 * 0.05).sin() * (y as f32 * 0.04).cos() * 100.0 + 127.0) as u8])
    }));
    let params = lithophane::Params { image_w_mm: 60.0, image_h_mm: 40.0, step_mm: 0.2, ..Default::default() };
    let mesh = lithophane::build(&img, &params).unwrap();
    let opened = |mesh: crate::mesh::Mesh| cube_model(1.0).with_mesh(mesh, false).recognized();
    assert_eq!(litho_density(&opened(mesh.clone())), LITHO_DENSITY);
    assert_eq!(litho_density(&opened(mesh.scaled([0.1, 0.1, 0.1]))), LITHO_DENSITY * 10.0);
}

/// Le cube de 10 et le petit pavé, à 0,5 mm au-dessus, avec la liste des morceaux ouverte sur le petit.
fn two_solids() -> Harness {
    let mut h = Harness::new();
    let model = h.app.model.as_ref().unwrap().with_mesh(crate::unite::tests::separated(), false);
    let (ctx, frame) = (h.ctx.clone(), eframe::Frame::_new_kittest());
    h.app.on_loaded(&ctx, &frame, model);
    h.settle();
    h.click("Morceaux");
    h.click("2 · 12 triangles");
    assert_eq!(h.app.component_view.selected, Some(1));
    h
}

#[test]
fn a_piece_is_approached_united_and_undone() {
    let mut h = two_solids();
    let source = h.app.model.clone().unwrap();
    h.click("Rapprocher");
    let offset = h.app.component_view.offset(1);
    assert!((offset - glam::Vec3::new(0.0, 0.0, -0.8)).length() < 1e-4, "{offset}");
    // Seul l'affichage a bougé.
    assert!(Arc::ptr_eq(h.app.model.as_ref().unwrap(), &source));
    assert!(h.app.history.is_empty());
    let shown = h.app.component_mesh.as_ref().unwrap().stats();
    assert!((shown.max.z - 12.7).abs() < 1e-4, "{}", shown.max.z);
    h.click("Unir");
    assert_eq!(h.app.history.len(), 1, "{:?}", h.app.toasts.iter().map(|t| &t.text).collect::<Vec<_>>());
    let united = h.app.model.clone().unwrap();
    assert_eq!(repair::check(&united.mesh).shells, 1);
    assert_eq!(h.app.component_view.moved, None);
    h.click("↶ Annuler");
    assert!(Arc::ptr_eq(h.app.model.as_ref().unwrap(), &source));
}

#[test]
fn uniting_a_piece_that_does_not_touch_says_so_and_changes_nothing() {
    let mut h = two_solids();
    let source = h.app.model.clone().unwrap();
    h.click("Unir");
    assert!(Arc::ptr_eq(h.app.model.as_ref().unwrap(), &source));
    assert!(h.app.history.is_empty());
    assert!(h.app.toasts.iter().any(|t| t.error && t.text.contains("ne touche pas")));
    assert_eq!(h.app.component_view.selected, Some(1));
}

#[test]
fn arrows_move_the_piece_without_turning_the_view_and_undo_puts_it_back() {
    let mut h = two_solids();
    let source = h.app.model.clone().unwrap();
    h.click("Déplacer");
    // La vue d'essai est très étroite : prendre du recul pour voir les flèches.
    h.app.camera.goal.distance *= 3.0;
    for _ in 0..2000 {
        if h.app.camera.cur == h.app.camera.goal { break; }
        h.tick(Vec::new());
    }
    let pose = h.app.camera.goal;
    let arrows = h.app.unite_arrows().expect("flèches affichées");
    let (tip, rate) = arrows.arrows[2].expect("flèche visible");
    let from = arrows.center + (tip - arrows.center) * 0.8;
    assert_eq!(arrows.pick(from).map(|a| a.0), Some(2));
    let to = from + rate.normalized() * 30.0;
    let press = |pos, pressed| egui::Event::PointerButton { pos, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
    h.tick(vec![egui::Event::PointerMoved(from), press(from, true)]);
    for i in 1..=10 {
        h.tick(vec![egui::Event::PointerMoved(from + (to - from) * (i as f32 / 10.0))]);
    }
    h.tick(vec![press(to, false)]);
    h.settle();
    let offset = h.app.component_view.offset(1);
    assert!((offset.z - 30.0 / rate.length()).abs() < 0.05 && offset.x == 0.0 && offset.y == 0.0, "{offset}");
    assert!(h.app.camera.goal == pose, "la vue a tourné");
    assert!(Arc::ptr_eq(h.app.model.as_ref().unwrap(), &source));
    assert!((h.app.component_mesh.as_ref().unwrap().stats().max.z - 13.5 - offset.z).abs() < 1e-3);
    // Un clic à côté garde la sélection pendant le placement.
    let aside = h.app.test_viewport.unwrap().left_center() + egui::vec2(30.0, 0.0);
    h.tick(vec![egui::Event::PointerMoved(aside), press(aside, true)]);
    h.tick(vec![press(aside, false)]);
    h.settle();
    assert_eq!(h.app.component_view.selected, Some(1));
    // Ctrl+Z remet d'abord le morceau à sa place.
    let (ctx, frame) = (h.ctx.clone(), eframe::Frame::_new_kittest());
    h.app.undo(&ctx, &frame);
    h.settle();
    assert_eq!(h.app.component_view.moved, None);
    assert!((h.app.component_mesh.as_ref().unwrap().stats().max.z - 13.5).abs() < 1e-4);
}

#[test]
fn a_lithophane_is_shown_in_its_frame_without_changing_the_model() {
    let mut h = Harness::new();
    let img = image::DynamicImage::ImageLuma8(image::ImageBuffer::from_fn(200, 150, |x, y| {
        image::Luma([((x as f32 * 0.07).sin() * (y as f32 * 0.05).cos() * 100.0 + 127.0) as u8])
    }));
    let params = lithophane::Params { image_w_mm: 87.0, image_h_mm: 68.0, step_mm: 0.5, ..Default::default() };
    let mut model = cube_model(1.0);
    model.up = UpAxis::Z;
    let model = model.with_mesh(lithophane::build(&img, &params).unwrap(), false).recognized();
    let (ctx, frame) = (h.ctx.clone(), eframe::Frame::_new_kittest());
    h.app.on_loaded(&ctx, &frame, model);
    h.app.s.tab = Tab::Lithophane;
    h.settle();
    let file = crate::showcase::tests::frame_file();
    h.app.load_frame(&ctx, file.clone());
    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
    while h.app.framed.is_none() {
        assert!(std::time::Instant::now() < deadline, "Le cadre n'a pas été lu");
        h.tick(Vec::new());
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
    std::fs::remove_file(&file).ok();
    let shown = h.app.framed.clone().unwrap();
    let plate = h.app.model.clone().unwrap();
    // Le cadre s'ajoute à l'affichage ; le modèle, lui, reste la plaque seule (c'est elle qu'on exporte)
    assert!(shown.positions.len() > plate.mesh.positions.len());
    assert!(plate.standing.is_some() && plate.mesh.colors.is_none());
    assert!(h.app.s.showcase.as_deref() == Some(file.as_path()));
    h.click("Montrer la plaque dans le cadre");
    assert!(h.app.framed.is_none());
    h.click("Montrer la plaque dans le cadre");
    assert!(h.app.framed.is_some());
    h.click("Retirer le cadre");
    assert!(h.app.framed.is_none() && h.app.s.showcase.is_none());
}

/// Onglet Laser : aperçu du texte, puis d'une image en tracé et en PNG, sans toucher au modèle.
#[test]
fn laser_tab_previews_text_and_image() {
    let mut h = Harness::new();
    let model = h.app.model.clone().unwrap();
    h.app.s.laser = Default::default();
    h.app.s.text.font = "-".into();
    h.click("Laser");
    assert!(h.app.s.tab == Tab::Laser);
    assert!(matches!(h.app.laser_preview(&h.ctx.clone()), laser::Preview::Paths { .. }));
    let dir = std::env::temp_dir().join(format!("orbite-laser-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let img = image::GrayImage::from_fn(80, 40, |x, _| image::Luma([if x < 40 { 0 } else { 255 }]));
    let path = dir.join("moitie.png");
    img.save(&path).unwrap();
    h.click("Image");
    h.app.laser.set_image(path);
    h.settle();
    match h.app.laser_preview(&h.ctx.clone()) {
        laser::Preview::Paths { polys, frame } => {
            assert_eq!(polys.len(), 1);
            assert!((frame.x - 100.0).abs() < 1e-6 && (frame.y - 50.0).abs() < 1e-6, "{frame:?}");
        }
        _ => panic!("Tracé attendu"),
    }
    h.click("PNG");
    assert!(matches!(h.app.laser_preview(&h.ctx.clone()), laser::Preview::Raster { .. }));
    assert!(Arc::ptr_eq(&model, h.app.model.as_ref().unwrap()));
    let _ = std::fs::remove_dir_all(&dir);
}

/// Un cube retouché deux fois, sans vrai calcul.
fn harness_with_two_edits() -> Harness {
    let mut h = harness_with_cube();
    for size in [30., 40.] {
        let before = h.app.model.clone().unwrap();
        assert!(h.app.show_model(&h.ctx, &h.frame, Arc::new(cube_model(size))));
        h.app.history.push(before);
    }
    h.settle();
    h
}

impl Harness {
    /// L'utilisateur clique sur la croix de la fenêtre ; vrai si Orbite la retient.
    fn close_window_is_held(&mut self) -> bool {
        let mut input = egui::RawInput { screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, self.window_size)), ..Default::default() };
        input.viewports.entry(egui::ViewportId::ROOT).or_default().events.push(egui::ViewportEvent::Close);
        self.output.textures_delta.clear();
        self.output = self.ctx.run_ui(input, |ui| eframe::App::ui(&mut self.app, ui, &mut self.frame));
        self.sent(&egui::ViewportCommand::CancelClose)
    }

    fn sent(&self, command: &egui::ViewportCommand) -> bool {
        self.output.viewport_output.get(&egui::ViewportId::ROOT).is_some_and(|v| v.commands.contains(command))
    }
}

#[test]
fn closing_with_edits_not_exported_asks_first() {
    let mut h = harness_with_cube();
    assert!(!h.close_window_is_held(), "rien à perdre : la fenêtre se ferme");
    let mut h2 = harness_with_two_edits();
    assert!(h2.close_window_is_held());
    h2.settle();
    h2.click("Annuler");
    assert!(!h2.app.asking() && h2.app.history.len() == 2);
    assert!(h2.close_window_is_held());
    h2.settle();
    h2.click_once("Fermer sans exporter");
    assert!(h2.sent(&egui::ViewportCommand::Close));
    assert!(!h2.close_window_is_held(), "la réponse est donnée : la fenêtre se ferme");
    h = harness_with_two_edits();
    h.app.undo(&h.ctx, &h.frame);
    h.app.undo(&h.ctx, &h.frame);
    assert!(!h.close_window_is_held(), "retouches toutes annulées");
}

#[test]
fn opening_another_file_with_edits_asks_first() {
    let dir = std::env::temp_dir().join(format!("orbite-ouvrir-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let other = dir.join("autre.stl");
    crate::export::save(&cube_model(5.).mesh, UpAxis::Z, 1.0, crate::export::Format::StlBinary, &other).unwrap();
    let mut h = harness_with_two_edits();
    let edited = h.app.model.clone().unwrap();
    h.app.open(&h.ctx, other.clone());
    h.settle();
    assert!(h.app.loading.is_none() && h.app.asking());
    h.click("Annuler");
    assert!(Arc::ptr_eq(h.app.model.as_ref().unwrap(), &edited));
    h.app.open(&h.ctx, other.clone());
    h.settle();
    h.click("Continuer sans exporter");
    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
    while h.app.loading.is_some() {
        assert!(std::time::Instant::now() < deadline);
        std::thread::sleep(std::time::Duration::from_millis(1));
        h.settle();
    }
    assert_eq!(h.app.model.as_ref().unwrap().name, "autre.stl");
    // Sans retouche, on ouvre tout de suite
    h.app.open(&h.ctx, other);
    assert!(h.app.loading.is_some() && !h.app.asking());
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn exporting_the_whole_model_counts_as_saved_but_not_a_piece() {
    let dir = std::env::temp_dir().join(format!("orbite-exporte-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    // Les deux tétraèdres, après une retouche
    let mut h = Harness::new();
    let source = h.app.model.clone().unwrap();
    let mut model = source.with_mesh(source.mesh.clone(), source.smooth);
    model.path = dir.join("cube.stl");
    assert!(h.app.show_model(&h.ctx, &h.frame, Arc::new(model)));
    h.app.history.push(source);
    h.click("Morceaux");
    h.app.s.quick_export = true;
    h.app.export_piece(&h.ctx, Format::StlBinary, Some(0));
    h.settle();
    assert!(dir.join("cube-morceau-1.stl").exists());
    assert!(h.close_window_is_held(), "un morceau sur deux ne suffit pas");
    h.settle();
    h.click("Annuler");
    h.app.export_piece(&h.ctx, Format::StlBinary, Some(1));
    h.settle();
    assert!(!h.close_window_is_held(), "tous les morceaux sont exportés");

    // Autre version, exportée en entier
    let before = h.app.model.clone().unwrap();
    let mut model = cube_model(45.);
    model.path = dir.join("cube.stl");
    assert!(h.app.show_model(&h.ctx, &h.frame, Arc::new(model)));
    h.app.history.push(before);
    assert!(h.close_window_is_held());
    h.settle();
    h.click("Annuler");
    h.app.export(&h.ctx, Format::StlBinary);
    h.settle();
    assert!(dir.join("cube.stl").exists());
    assert!(!h.close_window_is_held(), "le modèle est exporté");
    // Une nouvelle retouche n'est, elle, dans aucun fichier
    let before = h.app.model.clone().unwrap();
    assert!(h.app.show_model(&h.ctx, &h.frame, Arc::new(cube_model(50.))));
    h.app.history.push(before);
    assert!(h.close_window_is_held());
    std::fs::remove_dir_all(dir).unwrap();
}
