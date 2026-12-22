#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod app;
mod batch;
#[cfg(windows)]
mod assoc;
mod bvh;
mod camera;
mod cleanup;
mod components;
mod cost;
mod cut;
mod diagnostics;
mod export;
mod fenetre;
mod import;
mod laser;
mod lithophane;
mod mesh;
mod orient;
mod measure;
mod mcp;
mod pathtrace;
mod plate;
mod printers;
mod remesh;
mod repair;
mod showcase;
mod render;
mod step;
mod theme;
mod text3d;
mod thickness;
mod thumb;
mod unite;

use eframe::egui;
use eframe::egui_wgpu::{self, wgpu};
use std::sync::Arc;

fn main() -> eframe::Result {
    let args: Vec<std::ffi::OsString> = std::env::args_os().skip(1).collect();
    if args
        .first()
        .is_some_and(|a| {
            ["--convert", "--info", "--help", "--simplify", "--remesh", "--check", "--repair", "--repair-all", "--repair-crossings", "--repair-envelope", "--repair-local", "--render", "--lithophane", "--hollow", "--cut", "--repair-folder"].contains(&&*a.to_string_lossy())
        })
    {
        std::process::exit(cli(&args));
    }
    if args.first().is_some_and(|a| a == "--laser" || a == "--laser-texte") {
        #[cfg(windows)]
        {
            unsafe extern "system" {
                fn AttachConsole(pid: u32) -> i32;
            }
            unsafe { AttachConsole(u32::MAX) };
        }
        std::process::exit(laser::cli(&args));
    }
    if args.first().is_some_and(|a| a == "--mcp") {
        std::process::exit(mcp::run());
    }
    if args.first().is_some_and(|a| a == "--thumbnail") {
        std::process::exit(thumbnail(&args));
    }
    #[cfg(windows)]
    if let Some(a) = args.first().filter(|a| *a == "--register" || *a == "--unregister") {
        let r = if a == "--register" { assoc::register() } else { assoc::unregister() };
        if let Err(e) = &r {
            eprintln!("Erreur : {e}");
        }
        std::process::exit(r.is_err() as i32);
    }
    #[cfg(not(windows))]
    if args.first().is_some_and(|a| a == "--register" || a == "--unregister") {
        eprintln!("--register et --unregister ne servent que sous Windows (explorateur de fichiers).");
        std::process::exit(1);
    }
    let open = args.first().map(std::path::PathBuf::from);

    // Carte graphique la plus puissante, et limites du matériel pour les gros modèles
    let mut setup = egui_wgpu::WgpuSetupCreateNew::without_display_handle();
    setup.power_preference = wgpu::PowerPreference::HighPerformance;
    let base = setup.device_descriptor.clone();
    setup.device_descriptor = Arc::new(move |adapter| {
        let mut d = base(adapter);
        let hw = adapter.limits();
        d.required_limits.max_buffer_size = hw.max_buffer_size;
        d.required_limits.max_texture_dimension_2d = hw.max_texture_dimension_2d;
        // Rendu réaliste : la scène entière est lue par le shader de calcul
        d.required_limits.max_storage_buffer_binding_size = hw.max_storage_buffer_binding_size;
        // Durée de chaque envoi du rendu réaliste, pour ne jamais occuper la carte trop longtemps
        d.required_features |= adapter.features() & wgpu::Features::TIMESTAMP_QUERY;
        d
    });

    let options = eframe::NativeOptions {
        renderer: eframe::Renderer::Wgpu,
        viewport: egui::ViewportBuilder::default()
            .with_title("Orbite")
            .with_app_id("orbite")
            .with_inner_size(fenetre::TAILLE)
            .with_min_inner_size(fenetre::MINI)
            .with_drag_and_drop(true)
            .with_icon(Arc::new(icon())),
        wgpu_options: egui_wgpu::WgpuConfiguration {
            wgpu_setup: egui_wgpu::WgpuSetup::CreateNew(setup),
            ..Default::default()
        },
        persistence_path: portable_settings(),
        ..Default::default()
    };
    eframe::run_native(
        "Orbite",
        options,
        Box::new(move |cc| Ok(Box::new(app::App::new(cc, open)))),
    )
}

/// Version portable : un fichier `portable.txt` à côté de l'exe garde les réglages dans le même
/// dossier (clé USB, autre PC) au lieu du dossier de l'utilisateur.
fn portable_settings() -> Option<std::path::PathBuf> {
    let dir = std::env::current_exe().ok()?.parent()?.to_path_buf();
    dir.join("portable.txt").is_file().then(|| dir.join("orbite-reglages.ron"))
}

/// Icône de la fenêtre (dessinée avec VectorCraft, source dans `assets/`).
fn icon() -> egui::IconData {
    let img = image::load_from_memory(include_bytes!("../assets/icon.png"))
        .expect("icône PNG valide")
        .resize(128, 128, image::imageops::FilterType::Lanczos3)
        .to_rgba8();
    egui::IconData {
        width: img.width(),
        height: img.height(),
        rgba: img.into_raw(),
    }
}

/// `--thumbnail <fichier> <sortie> [taille]` : miniature pour l'explorateur
/// (fichier brut lu par la DLL, ou PNG si la sortie finit par .png).
fn thumbnail(args: &[std::ffi::OsString]) -> i32 {
    let (Some(input), Some(out)) = (args.get(1), args.get(2)) else {
        return 1;
    };
    let size = args.get(3).and_then(|a| a.to_str()?.parse().ok()).unwrap_or(256);
    let Ok(model) = import::load(std::path::Path::new(input)) else {
        return 1;
    };
    let out = std::path::Path::new(out);
    let r = if out.extension().is_some_and(|e| e.eq_ignore_ascii_case("png")) {
        let n = size.clamp(16, 1024);
        let mut px = thumb::render(&model, size);
        for p in px.as_chunks_mut::<4>().0 {
            p.swap(0, 2); // BGRA → RGBA (on garde le prémultiplié, suffisant pour un aperçu)
        }
        image::RgbaImage::from_raw(n, n, px).is_some_and(|img| img.save(out).is_ok())
    } else {
        thumb::write(&model, size, out).is_ok()
    };
    !r as i32
}

fn print_report(r: &repair::Report) {
    println!("Contrôle : {}", if r.intersections_limited { "incomplet (croisements)" } else if r.printable() { "prêt à imprimer" } else { "à réparer" });
    for (label, value, bad) in r.rows() {
        println!("  {} {label} : {value}", if bad { "!" } else { "-" });
    }
}

/// `--render <entrée> <image.png>` : rendu réaliste sans fenêtre.
fn render(args: &[std::ffi::OsString], model: &mesh::Model) -> i32 {
    let opt = |name: &str| {
        let i = args.iter().position(|a| a == name)?;
        args.get(i + 1)?.to_str()
    };
    let Some(out) = args.get(2).filter(|a| !a.to_string_lossy().starts_with("--")) else {
        eprintln!("Il manque l'image à écrire");
        return 1;
    };
    let preset = match opt("--matiere") {
        Some(n) => match app::Preset::from_name(n) {
            Some(p) => Some(p),
            None => {
                eprintln!("Matière inconnue : {n}");
                return 1;
            }
        },
        None => model.standing.map(|_| app::Preset::Lithophane),
    };
    let view = match opt("--vue") {
        Some(name) => camera::View::from_name(name).unwrap_or(camera::View::Iso),
        None => model.relief_view(None).unwrap_or(camera::View::Iso),
    };
    let size = opt("--taille")
        .and_then(|t| t.split_once('x'))
        .and_then(|(w, h)| Some([w.parse().ok()?, h.parse().ok()?]))
        .unwrap_or([1280, 800]);
    let job = app::RenderJob {
        preset,
        samples: opt("--echantillons").and_then(|n| n.parse().ok()).unwrap_or(256),
        size,
        backlit: args.iter().any(|a| a == "--contre-jour"),
        view,
        angles: None,
        focus: None,
    };
    let t0 = std::time::Instant::now();
    match app::render_file(model, &job).and_then(|img| Ok(img.save(out)?)) {
        Ok(()) => {
            println!("Rendu en {:.1} s : {}", t0.elapsed().as_secs_f64(), std::path::Path::new(out).display());
            0
        }
        Err(e) => {
            eprintln!("Erreur : {e}");
            1
        }
    }
}

/// Réglages de `--hollow` : `--paroi`, `--trous`, `--diametre` (mm), `--finesse`.
fn hollow_params(args: &[std::ffi::OsString], model: &mesh::Model) -> Result<repair::hollow::Params, String> {
    let opt = |name: &str| {
        let i = args.iter().position(|a| a == name)?;
        args.get(i + 1)?.to_str()
    };
    let number = |name: &str, default: f64| match opt(name) {
        None => Ok(default),
        Some(v) => v.replace(',', ".").parse::<f64>().ok().filter(|n| n.is_finite() && *n >= 0.0).ok_or(format!("{name} attend un nombre positif")),
    };
    let d = repair::hollow::Params::default();
    let quality = match opt("--finesse") {
        None => d.quality,
        Some(q) => repair::hollow::Quality::parse(q).ok_or(format!("Finesse inconnue : {q} (rapide, normale ou fine)"))?,
    };
    Ok(repair::hollow::Params {
        wall_mm: number("--paroi", d.wall_mm)?,
        holes: number("--trous", d.holes as f64)? as usize,
        hole_mm: number("--diametre", d.hole_mm)?,
        quality,
        up: match model.up { mesh::UpAxis::Z => glam::Vec3::Z, mesh::UpAxis::Y => glam::Vec3::Y },
        manual: Vec::new(),
    })
}

/// Mode ligne de commande : `--info <fichier>` ou `--convert <entrée> <sortie> [--ascii]`.
fn cli(args: &[std::ffi::OsString]) -> i32 {
    #[cfg(windows)]
    {
        unsafe extern "system" {
            fn AttachConsole(pid: u32) -> i32;
        }
        // Programme fenêtré : on récupère la console qui l'a lancé
        unsafe { AttachConsole(u32::MAX) };
    }
    let usage = "Utilisation :\n  orbite <fichier>                      ouvrir dans le visualiseur\n  orbite --info <fichier>               afficher les statistiques\n  orbite --convert <entrée> <sortie>    convertir (format choisi par l'extension, --ascii pour un STL texte)\n  orbite --check <fichier>              contrôler pour l'impression 3D\n  orbite --repair <entrée> <sortie>     réparer (--garder-morceaux : conserve les petits morceaux ; --separer-contacts : séparation microscopique des contacts)\n  orbite --render <entrée> <image.png>  rendu réaliste (--matiere bois|acier|or|cuivre|resine|verre|lithophanie|plastique, --echantillons 256, --taille 1280x800, --vue iso|face|dessus|droite|gauche|arriere|dessous, --contre-jour)\n  orbite --lithophane <image> <sortie> [largeur_mm hauteur_mm cadre_mm profondeur_cadre_mm épaisseur_min épaisseur_max]  lithophanie depuis une image";
    let usage = format!("{usage}\n{}\n  orbite --repair-all <entrée> <sortie>  toutes les étapes du bouton Réparer\n  orbite --repair-local <entrée> <sortie>  corriger les croisements par découpe locale\n  orbite --repair-crossings <entrée> <sortie> [pas_mm]  reconstruire tout le volume (voxel, secours)\n  orbite --repair-envelope <entrée> <sortie>  reconstruire par l'extérieur (intérieur plein, sans tenir compte de l'orientation)\n  --complet : contrôle sans limite de travail (peut être long) ; --progression : afficher les étapes\n  orbite --cut <entrée> <sortie>        couper en deux, écrit sortie-1 et sortie-2 (--axe x|y|z, --position mm, --inclinaison a/b, --sections x,y,z;… îlots à couper, --tenons auto|aucun|N par îlot, --diametre 5, --hauteur 6, --carre, --jeu 0.2, --tenons-cote-positif)\n  orbite --repair-folder <dossier> [sortie]  réparer tous les modèles du dossier (dans le sous-dossier Réparés par défaut, avec un Bilan.csv)\n  orbite --mcp                          serveur MCP (pilotage par un assistant)", laser::USAGE);
    if args[0] == "--repair-folder" {
        return batch::cli(args);
    }
    let path = |i: usize| args.get(i).map(std::path::PathBuf::from);
    let (mode, Some(input)) = (args[0].to_string_lossy(), path(1)) else {
        println!("{usage}");
        return 1;
    };
    // Une image devient une lithophanie : `--render photo.jpg aperçu.png` fonctionne aussi
    let loaded = if mode == "--lithophane" || lithophane::is_image(&input) {
        let d = lithophane::Params::default();
        let mut nums = Vec::new();
        if mode == "--lithophane" {
            for a in args.iter().skip(3) {
                let Some(n) = a.to_str().and_then(|a| a.parse::<f32>().ok()) else {
                    println!("{usage}");
                    return 1;
                };
                nums.push(n);
            }
        }
        let num = |i: usize, default: f32| nums.get(i).copied().unwrap_or(default);
        let params = lithophane::Params {
            image_w_mm: num(0, d.image_w_mm),
            // La largeur seule : la hauteur suit les proportions de l'image
            image_h_mm: num(1, if nums.is_empty() { d.image_h_mm } else { 0.0 }),
            frame_mm: num(2, d.frame_mm),
            frame_depth_mm: num(3, d.frame_depth_mm),
            min_mm: num(4, d.min_mm),
            max_mm: num(5, d.max_mm),
            ..d
        };
        lithophane::model(&input, &params)
    } else {
        import::load(&input)
    };
    // Une lithophanie rouverte se montre comme à sa création
    let loaded = loaded.map(|m| if matches!(&*mode, "--render" | "--info") { m.recognized() } else { m });
    let mut model = match loaded {
        Ok(m) => m,
        Err(e) => {
            eprintln!("Erreur : {e}");
            return 1;
        }
    };
    let s = model.stats_mm();
    let d = s.max - s.min;
    println!(
        "{} ({}) : {} triangles, {} sommets, {:.2} × {:.2} × {:.2} mm, volume {:.2} cm³, couleurs : {}, lu en {:.0} ms",
        model.name,
        model.format,
        s.triangles,
        s.vertices,
        d.x,
        d.y,
        d.z,
        s.volume / 1000.0,
        if model.mesh.colors.is_some() {
            "oui"
        } else {
            "non"
        },
        model.load_ms
    );
    if mode == "--info" {
        if model.standing.is_some_and(|s| s.from_file) {
            println!("Lithophanie reconnue");
        }
        return 0;
    }
    if mode == "--cut" {
        return cut::cli(args, &model);
    }
    let progress=std::sync::Arc::new(repair::Progress::default());
    let (_progress_stop,progress_rx)=std::sync::mpsc::channel::<()>();
    if args.iter().any(|a|a=="--progression") {
        let progress=progress.clone();
        std::thread::spawn(move|| {
            let mut previous=String::new();
            while progress_rx.recv_timeout(std::time::Duration::from_millis(500)).is_err_and(|e|e==std::sync::mpsc::RecvTimeoutError::Timeout) {
                let status=progress.snapshot();
                let text=format!("{} · {} · recherche {} · {} croisements · {:.1} M de calculs cumulés",status.phase,status.detail,status.searches,status.intersections,status.total_work as f64/1e6);
                if text!=previous { eprintln!("{text}"); previous=text; }
            }
        });
    }
    let analysis=if args.iter().any(|a|a=="--complet") {
        eprintln!("Analyse complète : le calcul peut durer plusieurs minutes et consommer beaucoup de mémoire. Le contrôle rapide reste le mode par défaut.");
        repair::Analysis::Complete(&progress)
    } else { repair::Analysis::QuickWith(&progress) };
    if mode == "--check" {
        print_report(&repair::check_with(&model.mesh,analysis));
        return 0;
    }
    if mode == "--repair-all" {
        if path(2).is_none() {eprintln!("{usage}");return 1;}
        let start=std::time::Instant::now();
        let before=repair::check_with(&model.mesh,analysis);
        match repair::automatic::repair(&model.mesh,before,!args.iter().any(|a|a=="--garder-morceaux"),model.unit_mm,analysis) {
            Ok(fixed)=>{
                println!("Défauts : {} → {}{}",before.remaining(!args.iter().any(|a|a=="--garder-morceaux")),fixed.report.remaining(!args.iter().any(|a|a=="--garder-morceaux")),if fixed.report.printable() { "" } else { " (résultat partiel)" });
                println!("{}",fixed.verdict(before,!args.iter().any(|a|a=="--garder-morceaux")));
                println!("Réparation en {:.0} ms : {}",start.elapsed().as_secs_f64()*1000.0,fixed.steps.join(" ; "));
                println!("Forme : {}",fixed.shape.summary(model.unit_mm));
                for reason in &fixed.refused { println!("Étape sans résultat : {reason}"); }
                print_report(&fixed.report);model=model.with_mesh(fixed.mesh,model.smooth);
                eprint!("{}",repair::timing::summary());
            }
            Err(error)=>{eprintln!("Réparation impossible : {error}");return 1;}
        }
    }
    if mode == "--repair-local" {
        if path(2).is_none() { eprintln!("{usage}"); return 1; }
        let start=std::time::Instant::now();
        let result=if matches!(analysis,repair::Analysis::Quick) {repair::local::repair(&model.mesh)} else {repair::local::repair_with(&model.mesh,analysis)};
        match result {
            Ok(fixed)=>{
                println!("Correction locale en {:.0} ms : {} faces traitées, {} intactes",start.elapsed().as_secs_f64()*1000.0,fixed.cut_faces,fixed.unchanged_faces);
                print_report(&fixed.report); model=model.with_mesh(fixed.mesh,model.smooth);
            }
            Err(error)=>{ eprintln!("Correction locale impossible : {error}"); return 1; }
        }
    }
    if mode == "--repair-envelope" {
        if path(2).is_none() { eprintln!("{usage}"); return 1; }
        let start = std::time::Instant::now();
        match repair::rebuild_from_outside(&model.mesh, !args.iter().any(|a| a == "--garder-morceaux"), model.unit_mm, analysis) {
            Ok(fixed) => {
                println!("Reconstruction par l'extérieur en {:.0} ms, pas {:.3} mm, rayon {:.3} mm, reprojetée : {}", start.elapsed().as_secs_f64() * 1000.0, fixed.step * f64::from(model.unit_mm), fixed.closed_openings.unwrap_or(0.0) * f64::from(model.unit_mm), fixed.projected);
                println!("Forme : {}", repair::shape::change(&model.mesh, &fixed.mesh).summary(model.unit_mm));
                print_report(&fixed.report);
                model = model.with_mesh(fixed.mesh, true);
            }
            Err(error) => { eprintln!("Correction impossible : {error}"); return 1; }
        }
    }
    if mode == "--repair-crossings" {
        println!("Reconstruction globale (voxel) de tout le modèle. Pour une découpe locale : --repair-local.");
        if path(2).is_none() { eprintln!("{usage}"); return 1; }
        let step = match args.get(3).map(|a| a.to_string_lossy().parse::<f64>()).transpose() {
            Ok(Some(step)) => step,
            Ok(None) => f64::from((model.stats.max-model.stats.min).max_element()*model.unit_mm)/320.0,
            Err(_) => { eprintln!("Le pas doit être un nombre positif, en mm"); return 1; }
        };
        let start = std::time::Instant::now();
        match repair::volume::reconstruct(&model.mesh,step/f64::from(model.unit_mm)) {
            Ok(fixed) => {
                println!("Volume reconstruit en {:.0} ms, pas utilisé {:.4} mm, {} petits volumes parasites retirés",start.elapsed().as_secs_f64()*1000.0,fixed.step*f64::from(model.unit_mm),fixed.small_removed);
                print_report(&fixed.report);
                model=model.with_mesh(fixed.mesh,true);
            }
            Err(error) => { eprintln!("Correction impossible : {error}"); return 1; }
        }
    }
    if mode == "--repair" {
        let t0 = std::time::Instant::now();
        let before = repair::check_with(&model.mesh,analysis);
        print_report(&before);
        if before.has_defects() {
            let keep = args.iter().any(|a| a == "--garder-morceaux");
            let separate = args.iter().any(|a| a == "--separer-contacts");
            let (mesh, done) = repair::repair_with_analysis(&model.mesh, model.smooth, !keep, separate, analysis);
            println!("Réparation en {:.0} ms : {}", t0.elapsed().as_secs_f64() * 1000.0, done.summary());
            if done.max_contact_offset > 0.0 {
                println!("Ajustement local maximal : {:.6} mm", done.max_contact_offset * model.unit_mm as f64);
            }
            print_report(&repair::check_with(&mesh,analysis));
            model = model.with_mesh(mesh, model.smooth);
        }
    }
    if mode == "--hollow" {
        if path(2).is_none() { eprintln!("{usage}"); return 1; }
        match hollow_params(args, &model) {
            Ok(params) => {
                let start = std::time::Instant::now();
                match repair::hollow::hollow(&model.mesh, model.unit_mm, &params, analysis) {
                    Ok(done) => {
                        println!("Évidé en {:.1} s (pas de grille {:.3} mm) : {}", start.elapsed().as_secs_f64(), done.step_mm, done.summary());
                        if done.missed_holes > 0 {
                            println!("Trous non percés : {} (aucun endroit assez plat et assez mince trouvé)", done.missed_holes);
                        }
                        for (k, hole) in done.holes.iter().enumerate() {
                            let p = hole.entry * model.unit_mm;
                            println!("  trou {} : ({:.1} ; {:.1} ; {:.1}) mm", k + 1, p.x, p.y, p.z);
                        }
                        print_report(&done.report);
                        model = model.with_mesh(done.mesh, model.smooth);
                    }
                    Err(error) => { eprintln!("Évidage impossible : {error}"); return 1; }
                }
            }
            Err(error) => { eprintln!("{error}"); return 1; }
        }
    }
    if mode == "--render" {
        return render(args, &model);
    }
    if mode == "--simplify" || mode == "--remesh" {
        let Some(n) = args.get(3).and_then(|a| a.to_str()?.parse::<usize>().ok()) else {
            println!("{usage}");
            return 1;
        };
        let t0 = std::time::Instant::now();
        let edited = if mode == "--simplify" {
            Ok(remesh::simplify(&model.mesh, n))
        } else {
            // 5e argument facultatif : angle des arêtes vives (degrés)
            let crease = args.get(4).and_then(|a| a.to_str()?.parse::<f32>().ok());
            remesh::quad_remesh(&model.mesh, n, crease)
        };
        match edited {
            Ok(mesh) => {
                println!(
                    "{} : {} polygones ({} quads), {} sommets en {:.0} ms",
                    &mode[2..],
                    mesh.polygon_count(),
                    mesh.quad_count(),
                    mesh.positions.len(),
                    t0.elapsed().as_secs_f64() * 1000.0
                );
                model = model.with_mesh(mesh, mode == "--remesh" || model.smooth);
            }
            Err(e) => {
                eprintln!("Erreur : {e}");
                return 1;
            }
        }
    }
    let Some(output) = path(2) else {
        println!("{usage}");
        return 1;
    };
    let ascii = args.iter().any(|a| a == "--ascii");
    let Some(format) = export::Format::for_path(&output, ascii) else {
        eprintln!("Format de sortie « {} » non pris en charge", output.display());
        return 1;
    };
    let t0 = std::time::Instant::now();
    match export::save(&model.mesh, model.up, model.unit_mm, format, &output) {
        Ok(()) => {
            println!(
                "Écrit {} ({}) en {:.0} ms",
                output.display(),
                format.label(),
                t0.elapsed().as_secs_f64() * 1000.0
            );
            0
        }
        Err(e) => {
            eprintln!("Erreur : {e}");
            1
        }
    }
}
