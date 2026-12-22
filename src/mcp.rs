//! Serveur MCP (`orbite --mcp`) : les fonctions d'Orbite pilotables par un assistant, sans fenêtre.
//! Protocole : JSON-RPC 2.0, un message par ligne sur l'entrée et la sortie standard. Rien d'autre
//! ne doit écrire sur la sortie. Un seul modèle est ouvert à la fois, comme dans la fenêtre.

use crate::camera::View;
use crate::diagnostics::Kind;
use crate::mesh::{Model, UpAxis};
use crate::repair::{self, Analysis, Inspection, Progress, Report};
use crate::{app, cut, export, import, lithophane, remesh};
use anyhow::{Context, Result, anyhow, bail, ensure};
use glam::Vec3;
use serde::de::DeserializeOwned;
use serde_json::{Value, json};
use std::collections::HashSet;
use std::io::{BufRead, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, RecvTimeoutError};
use std::sync::{Arc, Mutex};
use std::time::Duration;

static PROTOCOLS: [&str; 4] = ["2025-11-25", "2025-06-18", "2025-03-26", "2024-11-05"];
const INSTRUCTIONS: &str = "Orbite ouvre, contrôle, répare, retouche, rend et exporte des modèles 3D. \
Ouvrir d'abord un fichier avec open_model (ou créer une plaque avec create_lithophane) : les autres outils \
agissent sur ce modèle, et undo annule la dernière retouche. Rien n'est écrit sur le disque avant export_model. \
Longueurs en millimètres, dans les axes du fichier. Après une réparation, regarder le résultat avec render : \
l'écart de forme chiffré ne voit pas une surface en escaliers.";
/// Largeur maximale de l'aperçu renvoyé dans la réponse ; l'image enregistrée garde sa taille.
const PREVIEW_WIDTH: u32 = 1024;
/// Liste de morceaux renvoyée en une fois : un modèle très abîmé peut en avoir des milliers.
const MAX_PIECES: usize = 200;

const KINDS: [(Kind, &str); 9] = [
    (Kind::OpenEdge, "open_edge"),
    (Kind::NonManifold, "non_manifold"),
    (Kind::Flipped, "flipped"),
    (Kind::Degenerate, "degenerate"),
    (Kind::DuplicateFace, "duplicate_face"),
    (Kind::DuplicateVertex, "duplicate_vertex"),
    (Kind::SmallShell, "small_shell"),
    (Kind::VertexContact, "vertex_contact"),
    (Kind::Intersection, "intersection"),
];

fn tool(name: &str, description: &str, properties: Value, required: &[&str], read_only: bool) -> Value {
    json!({
        "name": name,
        "description": description,
        "inputSchema": { "type": "object", "properties": properties, "required": required },
        "annotations": { "readOnlyHint": read_only },
    })
}

fn tools() -> Vec<Value> {
    let complete = json!({ "type": "boolean", "description": "Contrôle sans limite de travail, peut durer plusieurs minutes (défaut : non)" });
    let printer = json!({ "type": "string", "enum": crate::printers::names(), "description": "Imprimante résine (défaut : Elegoo Mars 5 Ultra)" });
    vec![
        tool("open_model", "Ouvre un modèle 3D : STL, 3MF, OBJ, GLB/glTF, FBX, USD, PLY, OFF, STEP. Remplace le modèle en cours et son historique.",
            json!({ "path": { "type": "string", "description": "Chemin absolu du fichier" } }), &["path"], false),
        tool("model_info", "Dimensions, nombre de faces, volume, surface, couleurs et textures du modèle ouvert.", json!({}), &[], true),
        tool("estimate_print", "Coût matière et durée d'impression en résine du modèle ouvert, posé sur son axe vertical. Par défaut : Elegoo Mars 5 Ultra, couches de 0,05 mm, résine à 15 €/L, 10 % de supports. Volume fiable seulement si le modèle est étanche (check_model).",
            json!({
                "printer": printer.clone(),
                "price_per_l": { "type": "number", "description": "Prix de la résine en euros par litre (défaut : 15)" },
                "supports_pct": { "type": "number", "description": "Résine en plus pour les supports et pertes, en % (défaut : 10)" },
                "layer_mm": { "type": "number", "description": "Épaisseur de couche (défaut : 0,05)" },
                "layer_s": { "type": "number", "description": "Durée d'une couche, levée comprise, en secondes (défaut : 4)" },
            }), &[], true),
        tool("thin_walls", "Épaisseur de matière du modèle ouvert : part de la surface sous l'épaisseur minimale, paroi la plus fine et endroits les plus fins (en mm, à regarder avec render et focus_mm). Mesurée par rayons vers l'intérieur jusqu'à 25 mm ; demande un modèle fermé et bien orienté.",
            json!({ "min_mm": { "type": "number", "description": "Épaisseur minimale souhaitée (défaut : 0,8)" } }), &[], true),
        tool("suggest_orientation", "Cherche l'orientation d'impression résine qui demande le moins de supports, celle qui laisse un côté propre (clean_side) et la plus rapide. Pour chacune : direction du fichier tournée vers le plateau (down), surface à soutenir, hauteur, durée et place sur le plateau. Rien n'est modifié : appliquer avec apply_orientation.",
            json!({ "clean_side": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Direction (axes du fichier) du côté à garder sans marques de supports, par exemple [0, -1, 0] pour la face avant" } }), &[], true),
        tool("apply_orientation", "Tourne le modèle pour poser vers le plateau la direction down (axes du fichier), comme donnée par suggest_orientation ; la pièce garde son centre et son bas. undo pour revenir.",
            json!({ "down": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Direction du fichier à tourner vers le plateau" } }), &["down"], false),
        tool("arrange_plate", "Range côte à côte sur le plateau de l'imprimante (par défaut Elegoo Mars 5 Ultra : 153,36 × 77,76 mm) les morceaux séparés du modèle (pièces découpées, modèle ajouté avec add_path), avec des exemplaires en plus si demandé. Plateau centré sur l'origine, pièces posées à hauteur 0 ; ce qui ne tient pas est posé derrière. undo pour revenir ; export_model en 3MF ensuite.",
            json!({
                "copies": { "type": "integer", "description": "Nombre d'exemplaires de chaque pièce (défaut : 1)" },
                "fill": { "type": "boolean", "description": "Autant de séries que le plateau en prend (défaut : non)" },
                "gap_mm": { "type": "number", "description": "Écart entre les pièces (défaut : 5)" },
                "add_path": { "type": "string", "description": "Chemin absolu d'un autre modèle à ajouter avant de ranger" },
                "printer": printer,
            }), &[], false),
        tool("check_model", "Contrôle pour l'impression 3D : trous, arêtes non-manifold, faces mal orientées, croisements, morceaux. Donne le verdict et le nombre de défauts par catégorie.",
            json!({ "complete": complete }), &[], true),
        tool("list_defects", "Positions des défauts (en mm), pour les regarder ensuite avec render et focus_mm.",
            json!({
                "kind": { "type": "string", "enum": KINDS.map(|k| k.1), "description": "Catégorie (défaut : toutes)" },
                "limit": { "type": "integer", "description": "Nombre de repères (défaut : 50)" },
                "offset": { "type": "integer", "description": "Repères à sauter (défaut : 0)" },
                "complete": complete,
            }), &[], true),
        tool("repair_model", "Répare pour l'impression, comme le bouton Réparer : nettoyage, raccords, découpe des croisements, chirurgie locale, reconstruction en dernier recours. Peut durer plusieurs minutes sur un gros modèle ; annulable. Donne les défauts avant et après, les étapes et l'écart de forme.",
            json!({
                "remove_small": { "type": "boolean", "description": "Retirer les petits morceaux et microvolumes (défaut : oui)" },
                "complete": complete,
            }), &[], false),
        tool("rebuild_volume", "Reconstruit tout le volume sur une grille, sans revenir sur la surface d'origine : les détails fins finissent en escaliers. Secours manuel, à éviter si repair_model suffit.",
            json!({ "step_mm": { "type": "number", "description": "Pas de la grille (défaut : plus grand côté / 320)" } }), &[], false),
        tool("hollow_model", "Évide pour l'impression résine : garde une paroi sous la surface, qui ne bouge pas, et perce des trous de drainage aux points bas (côté plateau, selon l'axe vertical du fichier) ou aux points donnés. Les parties trop fines restent pleines ; un creux qu'aucun trou n'atteint est rempli. Le modèle doit être réparé avant. Donne la résine avant et après.",
            json!({
                "wall_mm": { "type": "number", "description": "Épaisseur de la paroi (défaut : 2)" },
                "holes": { "type": "integer", "description": "Trous placés automatiquement, au moins un par creux ; 0 : aucun (défaut : 2)" },
                "hole_mm": { "type": "number", "description": "Diamètre des trous (défaut : 3)" },
                "quality": { "type": "string", "enum": ["rapide", "normale", "fine"], "description": "Finesse de la grille (défaut : normale)" },
                "holes_at_mm": { "type": "array", "items": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 }, "description": "Points de la surface où percer, en mm ; remplacent le placement automatique" },
            }), &[], false),
        tool("clean_ai_model", "Nettoie un modèle généré par IA : retire les débris séparés plus petits que debris_mm, les pellicules plus fines que film_mm, les coques en double cachées dans la matière d'une autre, et remplit les doubles parois (creux à moins de film_mm sous la surface) ; un évidage plus épais est gardé, la plus grosse coque n'est jamais retirée. Puis répare comme repair_model.",
            json!({
                "debris_mm": { "type": "number", "description": "Taille sous laquelle un morceau séparé est un débris (défaut : 1,5)" },
                "film_mm": { "type": "number", "description": "Épaisseur des pellicules et doubles parois (défaut : 0,2)" },
                "repair": { "type": "boolean", "description": "Réparer ensuite (défaut : oui)" },
            }), &[], false),
        tool("add_text", "Ajoute un texte en relief ou le grave dans le modèle (prénom, date, signature). Le texte épouse la surface vue depuis le côté `normal` (il s'enroule autour d'un bras ou d'un cylindre en gardant sa hauteur), centré sur le point de la surface le plus proche de at_mm dans cette direction ; follow_surface à false le garde dans un plan (il y est aussi posé quand la surface est trop accidentée pour être épousée). Plusieurs lignes : séparées par \\n. Le modèle doit être fermé (réparé) pour une gravure.",
            json!({
                "text": { "type": "string" },
                "at_mm": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Centre du texte, en mm dans les axes du fichier (posé ensuite sur la surface)" },
                "normal": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Côté d'où le texte se lit, par exemple [0,0,1] pour le dessus d'un fichier Z en haut" },
                "up": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Haut des lettres (défaut : l'axe vertical du fichier, ou +Y pour un texte sur le dessus)" },
                "size_mm": { "type": "number", "description": "Hauteur des majuscules (défaut : 8)" },
                "engraved": { "type": "boolean", "description": "Graver en creux au lieu d'ajouter en relief (défaut : non)" },
                "depth_mm": { "type": "number", "description": "Hauteur du relief ou profondeur de gravure (défaut : 1)" },
                "angle_deg": { "type": "number", "description": "Rotation du texte autour de la normale (défaut : 0)" },
                "font": { "type": "string", "description": "Nom (ou partie du nom) d'une police installée ; défaut : une police grasse du système" },
                "follow_surface": { "type": "boolean", "description": "Les lettres épousent la surface (défaut : oui) ; non : elles restent dans un plan" },
            }), &["text", "at_mm", "normal"], false),
        tool("resize_model", "Redimensionne, soit en pourcentage, soit vers une longueur par axe. Un seul axe : les proportions suivent, sauf keep_proportions à false. Plusieurs axes : chacun prend sa longueur.",
            json!({
                "scale_percent": { "type": "number" },
                "x_mm": { "type": "number" },
                "y_mm": { "type": "number" },
                "z_mm": { "type": "number" },
                "keep_proportions": { "type": "boolean" },
            }), &[], false),
        tool("simplify_model", "Réduit le nombre de triangles en gardant la forme.",
            json!({ "target_triangles": { "type": "integer" } }), &["target_triangles"], false),
        tool("remesh_quads", "Refait un maillage régulier de quadrilatères (Instant Meshes). Les quads sont conservés à l'export OBJ et FBX.",
            json!({
                "target_faces": { "type": "integer" },
                "crease_angle_deg": { "type": "number", "description": "Angle à partir duquel une arête reste vive (défaut : aucune)" },
            }), &["target_faces"], false),
        tool("cut_model", "Coupe le modèle en deux selon un plan, avec des tenons d'assemblage sur une moitié et les trous correspondants (élargis du jeu) dans l'autre, pour imprimer une pièce plus grande que le plateau. Le modèle devient les deux moitiés, la positive écartée de gap_mm ; undo revient au modèle entier. Avec export_path, écrit aussi nom-1.ext (côté négatif) et nom-2.ext.",
            json!({
                "axis": { "type": "string", "enum": ["x", "y", "z"], "description": "Axe perpendiculaire au plan (défaut : z)" },
                "position_mm": { "type": "number", "description": "Coordonnée du plan sur l'axe (défaut : milieu du modèle)" },
                "tilt_deg": { "type": "array", "items": { "type": "number" }, "minItems": 2, "maxItems": 2, "description": "Inclinaison autour des deux autres axes, dans l'ordre x→y→z→x (défaut : 0, 0)" },
                "sections": { "type": "array", "items": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 }, "description": "Ne couper que les îlots de la section qui contiennent ces points [x, y, z] en mm (projetés sur le plan), par exemple le cou seul pour détacher la tête ; les autres parties traversées restent entières. Défaut : tous les îlots" },
                "pins": { "type": "boolean", "description": "Ajouter des tenons (défaut : oui)" },
                "pin_count": { "type": "integer", "description": "Tenons par îlot de coupe (défaut : selon la surface)" },
                "pin_diameter_mm": { "type": "number", "description": "Diamètre, ou côté d'un tenon carré (défaut : 5)" },
                "pin_height_mm": { "type": "number", "description": "Défaut : 6" },
                "pin_shape": { "type": "string", "enum": ["round", "square"] },
                "clearance_mm": { "type": "number", "description": "Jeu de chaque côté du tenon, ajouté aux trous en largeur et en profondeur (défaut : 0,2)" },
                "pins_on_positive_side": { "type": "boolean", "description": "Tenons sur la moitié du côté positif de l'axe (défaut : non)" },
                "gap_mm": { "type": "number", "description": "Écart entre les moitiés dans le modèle (défaut : 10)" },
                "export_path": { "type": "string", "description": "Écrire les deux moitiés : chemin absolu dont nom-1 et nom-2 sont dérivés (facultatif)" },
                "overwrite": { "type": "boolean", "description": "Remplacer des fichiers existants (défaut : non)" },
            }), &[], false),
        tool("list_pieces", "Liste les morceaux séparés du modèle, numérotés comme dans la fenêtre.", json!({}), &[], true),
        tool("delete_piece", "Supprime un morceau du modèle. Le dernier morceau ne peut pas être supprimé.",
            json!({ "piece": { "type": "integer", "description": "Numéro donné par list_pieces" } }), &["piece"], false),
        tool("unite_piece", "Rattache un morceau séparé au reste du modèle : le déplace vers le point le plus proche du reste, l'y enfonce un peu, puis soude les deux. Seul ce morceau bouge. Le résultat est contrôlé ; en cas d'échec, le modèle ne change pas. Le modèle doit être réparé d'abord.",
            json!({
                "piece": { "type": "integer", "description": "Numéro donné par list_pieces" },
                "depth_mm": { "type": "number", "description": "Enfoncement dans le reste (défaut : 0,3)" },
                "offset_mm": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Déplacement choisi [x, y, z], à la place du rapprochement automatique" },
            }), &["piece"], false),
        tool("undo", "Annule la dernière retouche (12 au plus sont gardées).", json!({}), &[], false),
        tool("export_model", "Enregistre le modèle : .stl, .3mf, .obj, .glb, .fbx, .usdz, .ply, .off (format choisi par l'extension). Refuse d'écraser un fichier sans overwrite.",
            json!({
                "path": { "type": "string", "description": "Chemin absolu du fichier à écrire" },
                "piece": { "type": "integer", "description": "N'exporter que ce morceau" },
                "ascii": { "type": "boolean", "description": "STL en texte (défaut : binaire)" },
                "overwrite": { "type": "boolean", "description": "Remplacer un fichier existant (défaut : non)" },
            }), &["path"], false),
        tool("render", "Rendu réaliste par la carte graphique : renvoie l'image, et l'enregistre si path est donné. Pour voir un détail : focus_mm et focus_radius_mm, avec des angles qui placent la caméra hors de la matière.",
            json!({
                "path": { "type": "string", "description": "Fichier .png ou .jpg à écrire (facultatif)" },
                "overwrite": { "type": "boolean", "description": "Remplacer un fichier existant (défaut : non)" },
                "view": { "type": "string", "enum": ["iso", "face", "arriere", "droite", "gauche", "dessus", "dessous"] },
                "yaw_deg": { "type": "number", "description": "Tour autour du modèle : 0 de face, 90 à droite. Remplace view" },
                "pitch_deg": { "type": "number", "description": "Hauteur : 0 à l'horizontale, 90 au-dessus. Remplace view" },
                "focus_mm": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Point à cadrer, en mm" },
                "focus_radius_mm": { "type": "number", "description": "Rayon cadré autour de focus_mm (défaut : 5 % de la diagonale)" },
                "material": { "type": "string", "enum": ["plastique", "bois", "acier", "or", "cuivre", "resine", "verre", "lithophanie"] },
                "samples": { "type": "integer", "description": "Qualité (défaut : 64 ; 256 pour une belle image)" },
                "width": { "type": "integer", "description": "Défaut : 960" },
                "height": { "type": "integer", "description": "Défaut : 600" },
                "backlit": { "type": "boolean", "description": "Éclairage par l'arrière" },
            }), &[], false),
        tool("create_lithophane", "Crée une lithophanie depuis une image (PNG, JPEG, WebP) : clair = fin, sombre = épais. Sans dimension : 68 × 87 mm, cadre 2 mm, épaisseur 2,5 à 7 mm, détail 0,05 mm. Avec la largeur seule, la hauteur suit l'image. Remplace le modèle ouvert.",
            json!({
                "image": { "type": "string", "description": "Chemin absolu de l'image" },
                "width_mm": { "type": "number" },
                "height_mm": { "type": "number" },
                "frame_mm": { "type": "number", "description": "Largeur du cadre" },
                "frame_depth_mm": { "type": "number", "description": "Épaisseur du cadre" },
                "min_mm": { "type": "number", "description": "Épaisseur des zones claires" },
                "max_mm": { "type": "number", "description": "Épaisseur des zones sombres" },
                "step_mm": { "type": "number", "description": "Distance entre deux points du relief" },
            }), &["image"], false),
        tool("export_laser", "Fichier pour graveuse laser (bois, cuir, ardoise), sans toucher au modèle ouvert. Source : une image (image) ou un texte (text). Sortie selon l'extension : .png = image en niveaux de gris, tramage ou noir et blanc, avec sa résolution ; .svg ou .dxf = tracés en mm (une image y est tracée en contours au seuil choisi). Noir = pleine puissance, transparent = blanc. En SVG, remplissage noir pour graver la surface, ou trait rouge (line) pour découper ou marquer. Refuse d'écraser un fichier sans overwrite.",
            json!({
                "output": { "type": "string", "description": "Chemin absolu du fichier à écrire (.png, .svg ou .dxf)" },
                "image": { "type": "string", "description": "Chemin absolu de l'image (PNG, JPEG, WebP)" },
                "text": { "type": "string", "description": "Texte à graver (plusieurs lignes possibles), au lieu d'une image" },
                "size_mm": { "type": "number", "description": "Texte : hauteur des majuscules (10 par défaut)" },
                "font": { "type": "string", "description": "Texte : nom d'une police du système ou chemin d'un fichier de police" },
                "width_mm": { "type": "number", "description": "Image : largeur gravée (100 par défaut)" },
                "height_mm": { "type": "number", "description": "Image : hauteur ; absente, elle suit les proportions (sinon recadrage au centre)" },
                "dpi": { "type": "number", "description": "PNG : points par pouce (254 = un point tous les 0,1 mm)" },
                "shading": { "type": "string", "enum": ["gris", "tramage", "seuil"], "description": "PNG : rendu des gris" },
                "threshold": { "type": "number", "description": "Seuil du noir et blanc et du tracé, de 0 à 1 (0,5)" },
                "gamma": { "type": "number", "description": "Au-dessus de 1, les gris moyens foncissent" },
                "invert": { "type": "boolean", "description": "Échange clair et sombre" },
                "line": { "type": "boolean", "description": "SVG : contours en trait rouge au lieu du remplissage noir" },
                "overwrite": { "type": "boolean", "description": "Remplacer un fichier existant (défaut : non)" },
            }), &["output"], false),
        tool("show_in_window", "Ouvre le modèle dans une fenêtre Orbite, pour que l'utilisateur le voie. Un modèle retouché y est montré depuis une copie GLB temporaire. La fenêtre est ensuite indépendante de ce serveur.",
            json!({}), &[], false),
    ]
}

/// Réglages d'impression par défaut, avec le volume et la vitesse de l'imprimante `printer` si elle est donnée.
fn print_settings(args: &Value) -> Result<crate::cost::PrintSettings> {
    let mut s = crate::cost::PrintSettings::default();
    if let Some(name) = opt::<String>(args, "printer")? {
        let p = crate::printers::find(&name).ok_or_else(|| anyhow!("Imprimante inconnue : {name}. Au choix : {}", crate::printers::names().join(", ")))?;
        p.apply(&mut s);
    }
    Ok(s)
}

fn opt<T: DeserializeOwned>(args: &Value, name: &str) -> Result<Option<T>> {
    match args.get(name) {
        None | Some(Value::Null) => Ok(None),
        Some(v) => serde_json::from_value(v.clone()).map(Some).with_context(|| format!("Paramètre « {name} » invalide")),
    }
}

fn req<T: DeserializeOwned>(args: &Value, name: &str) -> Result<T> {
    opt(args, name)?.ok_or_else(|| anyhow!("Il manque le paramètre « {name} »"))
}

/// Trois décimales suffisent, et une longueur en `f32` ne s'étale pas sur quinze chiffres.
fn round(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

fn mm(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z].map(|c| round(f64::from(c)))
}

fn verdict(r: &Report) -> &'static str {
    if r.intersections_limited {
        "incomplet (croisements) : relancer avec complete à true"
    } else if r.printable() {
        "prêt à imprimer"
    } else {
        "à réparer"
    }
}

fn report_json(r: &Report) -> Value {
    json!({
        "verdict": verdict(r),
        "printable": r.printable(),
        "incomplete": r.intersections_limited,
        "rows": r.rows().into_iter().map(|(label, value, defect)| json!({ "label": label, "value": value, "defect": defect })).collect::<Vec<_>>(),
    })
}

/// Le fichier à écrire peut-il l'être, sans écraser par mégarde ?
fn writable(path: &Path, args: &Value) -> Result<()> {
    let overwrite = opt(args, "overwrite")?.unwrap_or(false);
    ensure!(overwrite || !path.exists(), "{} existe déjà : passer overwrite à true pour le remplacer", path.display());
    Ok(())
}

fn base64(bytes: &[u8]) -> String {
    const ALPHABET: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(bytes.len().div_ceil(3) * 4);
    for chunk in bytes.chunks(3) {
        let n = u32::from(chunk[0]) << 16 | u32::from(*chunk.get(1).unwrap_or(&0)) << 8 | u32::from(*chunk.get(2).unwrap_or(&0));
        for i in 0..4 {
            if i <= chunk.len() {
                out.push(ALPHABET[(n >> (18 - 6 * i) & 63) as usize] as char);
            } else {
                out.push('=');
            }
        }
    }
    out
}

/// Aperçu assez léger pour tenir dans une réponse.
fn preview(img: &image::RgbaImage) -> Result<Vec<u8>> {
    let image = image::DynamicImage::ImageRgba8(img.clone());
    let image = if img.width() > PREVIEW_WIDTH {
        image.resize(PREVIEW_WIDTH, u32::MAX, image::imageops::FilterType::Triangle)
    } else {
        image
    };
    let mut jpeg = Vec::new();
    image::codecs::jpeg::JpegEncoder::new_with_quality(&mut jpeg, 85).encode_image(&image.to_rgb8())?;
    Ok(jpeg)
}

#[derive(Debug)]
struct Answer {
    data: Value,
    jpeg: Option<Vec<u8>>,
}

impl From<Value> for Answer {
    fn from(data: Value) -> Self {
        Answer { data, jpeg: None }
    }
}

#[derive(Default)]
struct State {
    model: Option<Arc<Model>>,
    /// États précédents, chacun avec son `edited`.
    history: Vec<(Arc<Model>, bool)>,
    /// Le modèle diffère de son fichier : la fenêtre doit le recevoir par une copie.
    edited: bool,
    /// Dernier contrôle du modèle en cours, et s'il était complet.
    inspection: Option<(Inspection, bool)>,
}

impl State {
    fn current(&self) -> Result<Arc<Model>> {
        self.model.clone().ok_or_else(|| anyhow!("Aucun modèle ouvert : appeler d'abord open_model ou create_lithophane"))
    }

    fn open(&mut self, model: Model) {
        self.model = Some(Arc::new(model));
        self.history.clear();
        self.edited = false;
        self.inspection = None;
    }

    fn edit(&mut self, model: Model) {
        if let Some(old) = self.model.replace(Arc::new(model)) {
            self.history.push((old, self.edited));
            if self.history.len() > app::UNDO_STEPS {
                self.history.remove(0);
            }
        }
        self.edited = true;
        self.inspection = None;
    }

    fn inspect(&mut self, complete: bool, progress: &Progress) -> Result<&Inspection> {
        if !matches!(&self.inspection, Some((_, done)) if *done || !complete) {
            let model = self.current()?;
            let analysis = if complete { Analysis::Complete(progress) } else { Analysis::QuickWith(progress) };
            let inspection = repair::inspect_with(&model.mesh, analysis);
            ensure!(!progress.cancelled(), "Calcul annulé ; le modèle est conservé");
            self.inspection = Some((inspection, complete));
        }
        Ok(&self.inspection.as_ref().expect("contrôle fait ci-dessus").0)
    }

    fn info(&self) -> Result<Value> {
        let model = self.current()?;
        let s = model.stats_mm();
        Ok(json!({
            "name": model.name,
            "path": model.path,
            "format": model.format,
            "triangles": s.triangles,
            "vertices": s.vertices,
            "polygons": model.mesh.polygon_count(),
            "quads": model.mesh.quad_count(),
            "dimensions_mm": mm(s.max - s.min),
            "min_mm": mm(s.min),
            "max_mm": mm(s.max),
            "volume_cm3": round(s.volume / 1000.0),
            "area_cm2": round(s.area / 100.0),
            "has_colors": model.mesh.colors.is_some(),
            "textures": model.mesh.textures.len(),
            "vertical_axis": match model.up { UpAxis::Y => "Y", UpAxis::Z => "Z" },
            "lithophane": model.standing.is_some(),
            "edited": self.edited,
            "undo_steps": self.history.len(),
        }))
    }

    fn estimate_print(&self, args: &Value) -> Result<Value> {
        let model = self.current()?;
        let d = print_settings(args)?;
        let s = crate::cost::PrintSettings {
            price_per_l: opt(args, "price_per_l")?.unwrap_or(d.price_per_l),
            supports_pct: opt(args, "supports_pct")?.unwrap_or(d.supports_pct),
            layer_mm: opt(args, "layer_mm")?.unwrap_or(d.layer_mm),
            layer_s: opt(args, "layer_s")?.unwrap_or(d.layer_s),
            ..d
        };
        let st = model.stats_mm();
        let size = st.max - st.min;
        let size = match model.up {
            UpAxis::Z => [size.x, size.y, size.z],
            UpAxis::Y => [size.x, size.z, size.y],
        };
        let e = crate::cost::estimate(st.volume, size, &s);
        Ok(json!({
            "part_ml": round(e.part_ml),
            "resin_ml": round(e.resin_ml),
            "grams": round(e.grams),
            "euros": round(e.euros),
            "height_mm": round(e.height_mm),
            "layers": e.layers,
            "minutes": round(e.seconds / 60.0),
            "duration": crate::cost::duration(e.seconds),
            "fits_build_plate": e.fits,
            "build_mm": s.build_mm.map(|v| round(f64::from(v))),
            "price_per_l": round(f64::from(s.price_per_l)),
            "supports_pct": round(f64::from(s.supports_pct)),
        }))
    }

    fn thin_walls(&self, args: &Value) -> Result<Value> {
        let model = self.current()?;
        let min_mm: f32 = opt(args, "min_mm")?.unwrap_or(0.8);
        ensure!(min_mm > 0.0 && min_mm.is_finite(), "L'épaisseur minimale doit être positive");
        let unit = model.unit_mm.max(1e-9);
        let values = crate::thickness::measure(&model.mesh, crate::thickness::REACH_MM / f64::from(unit));
        let min = min_mm / unit;
        let s = crate::thickness::summary(&model.mesh, &values, min);
        let spots: Vec<Value> = crate::thickness::spots(&model.mesh, &values, min, 5.0 / unit, 8)
            .into_iter()
            .map(|(p, t)| json!({ "at_mm": mm(p * unit), "thickness_mm": round(f64::from(t * unit)) }))
            .collect();
        Ok(json!({
            "min_mm": round(f64::from(min_mm)),
            "thin_area_pct": round(s.thin_share * 100.0),
            "thin_area_mm2": round(s.thin_area * f64::from(unit * unit)),
            "thinnest_mm": s.thinnest.map(|t| round(f64::from(t * unit))),
            "unmeasured_area_pct": round(s.unknown_share * 100.0),
            "thinnest_spots": spots,
        }))
    }

    fn pose_json(&self, model: &Model, pose: &crate::orient::Pose) -> Value {
        let u = f64::from(model.unit_mm);
        let size = [(pose.footprint[0] * u) as f32, (pose.footprint[1] * u) as f32, (pose.height * u) as f32];
        let e = crate::cost::estimate(model.stats_mm().volume, size, &crate::cost::PrintSettings::default());
        json!({
            "down": mm(pose.down),
            "support_cm2": round(pose.support * u * u / 100.0),
            "clean_side_touched_cm2": round(pose.visible * u * u / 100.0),
            "height_mm": round(pose.height * u),
            "footprint_mm": [round(pose.footprint[0] * u), round(pose.footprint[1] * u)],
            "minutes": round(e.seconds / 60.0),
            "fits_build_plate": e.fits,
        })
    }

    fn suggest_orientation(&self, args: &Value) -> Result<Value> {
        let model = self.current()?;
        let clean: Option<[f32; 3]> = opt(args, "clean_side")?;
        let clean = clean.map(Vec3::from).filter(|v| v.length() > 1e-6).map(Vec3::normalize);
        let up = model.print_up(None);
        let found = crate::orient::suggest(&model.mesh, up, clean, 0.1 / model.unit_mm.max(1e-9));
        let mut out = serde_json::Map::new();
        out.insert("current".into(), self.pose_json(&model, &found.current));
        for (goal, pose) in &found.best {
            out.insert(goal.key().into(), self.pose_json(&model, pose));
        }
        Ok(Value::Object(out))
    }

    fn apply_orientation(&mut self, args: &Value) -> Result<Value> {
        let model = self.current()?;
        let down: [f32; 3] = req(args, "down")?;
        let down = Vec3::from(down);
        ensure!(down.is_finite() && down.length() > 1e-6, "La direction « down » ne doit pas être nulle");
        let up = model.print_up(None);
        let pose = crate::orient::pose(&model.mesh, up, down.normalize(), 0.1 / model.unit_mm.max(1e-9));
        let mesh = crate::orient::apply(&model.mesh, &pose, up);
        let summary = self.pose_json(&model, &pose);
        self.edit(model.with_mesh(mesh, model.smooth));
        let mut info = self.info()?;
        info["orientation"] = summary;
        Ok(info)
    }

    fn arrange_plate(&mut self, args: &Value) -> Result<Value> {
        let model = self.current()?;
        let copies: usize = opt(args, "copies")?.unwrap_or(1);
        ensure!((1..=400).contains(&copies), "Le nombre d'exemplaires va de 1 à 400");
        let fill: bool = opt(args, "fill")?.unwrap_or(false);
        let gap_mm: f32 = opt(args, "gap_mm")?.unwrap_or(5.0);
        ensure!(gap_mm >= 0.0 && gap_mm.is_finite(), "L'écart doit être positif");
        let up = model.print_up(None);
        let u = model.unit_mm.max(1e-9);
        let mut source = std::borrow::Cow::Borrowed(&model.mesh);
        if let Some(path) = opt::<PathBuf>(args, "add_path")? {
            ensure!(!lithophane::is_image(&path), "C'est une image : utiliser create_lithophane");
            let other = import::load(&path)?;
            let mesh = other.mesh.transformed(other.print_up(None), up, other.unit_mm / u);
            source = std::borrow::Cow::Owned(crate::plate::combine(&model.mesh, &mesh));
        }
        let b = print_settings(args)?.build_mm;
        let plate = [b[0].max(b[1]) / u, b[0].min(b[1]) / u, b[2] / u];
        let copies = if fill { crate::plate::Copies::Fill } else { crate::plate::Copies::Each(copies) };
        let layout = crate::plate::arrange(&source, up, plate, gap_mm / u, copies);
        let summary = json!({
            "pieces_found": layout.pieces,
            "placed": layout.placed,
            "off_plate": layout.overflow,
            "too_tall": layout.too_tall,
        });
        self.edit(model.with_mesh(layout.mesh, model.smooth));
        let mut info = self.info()?;
        info["plate"] = summary;
        Ok(info)
    }

    fn call(&mut self, name: &str, args: &Value, progress: &Progress) -> Result<Answer> {
        Ok(match name {
            "open_model" => {
                let path: PathBuf = req(args, "path")?;
                ensure!(!lithophane::is_image(&path), "C'est une image : utiliser create_lithophane");
                self.open(import::load(&path)?.recognized());
                self.info()?.into()
            }
            "model_info" => self.info()?.into(),
            "estimate_print" => self.estimate_print(args)?.into(),
            "thin_walls" => self.thin_walls(args)?.into(),
            "suggest_orientation" => self.suggest_orientation(args)?.into(),
            "apply_orientation" => self.apply_orientation(args)?.into(),
            "arrange_plate" => self.arrange_plate(args)?.into(),
            "check_model" => self.check(args, progress)?.into(),
            "list_defects" => self.defects(args, progress)?.into(),
            "repair_model" => self.repair(args, progress)?.into(),
            "rebuild_volume" => self.rebuild(args)?.into(),
            "hollow_model" => self.hollow(args, progress)?.into(),
            "resize_model" => self.resize(args)?.into(),
            "add_text" => self.add_text(args)?.into(),
            "clean_ai_model" => self.clean_ai(args, progress)?.into(),
            "simplify_model" => {
                let target: usize = req(args, "target_triangles")?;
                ensure!(target > 0, "Le nombre de triangles doit être positif");
                let model = self.current()?;
                let mesh = remesh::simplify(&model.mesh, target);
                self.edit(model.with_mesh(mesh, model.smooth));
                self.info()?.into()
            }
            "remesh_quads" => {
                let target: usize = req(args, "target_faces")?;
                let model = self.current()?;
                let mesh = remesh::quad_remesh(&model.mesh, target, opt(args, "crease_angle_deg")?)?;
                self.edit(model.with_mesh(mesh, true));
                self.info()?.into()
            }
            "cut_model" => self.cut(args)?.into(),
            "list_pieces" => self.pieces(progress)?.into(),
            "delete_piece" => {
                let index = self.piece(args, progress)?;
                let model = self.current()?;
                let components = &self.inspect(false, progress)?.components;
                ensure!(components.pieces.len() > 1, "Le dernier morceau ne peut pas être supprimé");
                let mesh = components.extract(&model.mesh, index, false);
                ensure!(!mesh.indices.is_empty(), "Le dernier morceau ne peut pas être supprimé");
                self.edit(model.with_mesh(mesh, model.smooth));
                self.info()?.into()
            }
            "unite_piece" => self.unite(args, progress)?,
            "undo" => {
                let (previous, edited) = self.history.pop().ok_or_else(|| anyhow!("Aucune retouche à annuler"))?;
                self.model = Some(previous);
                self.edited = edited;
                self.inspection = None;
                self.info()?.into()
            }
            "export_model" => self.export(args, progress)?.into(),
            "render" => self.render(args)?,
            "create_lithophane" => self.lithophane(args)?.into(),
            "export_laser" => laser_export(args)?.into(),
            "show_in_window" => self.show()?.into(),
            _ => bail!("Outil inconnu : {name}"),
        })
    }

    fn check(&mut self, args: &Value, progress: &Progress) -> Result<Value> {
        let inspection = self.inspect(opt(args, "complete")?.unwrap_or(false), progress)?;
        let mut result = report_json(&inspection.report);
        result["defects"] = KINDS.iter().map(|(kind, slug)| ((*slug).to_string(), json!(inspection.markers.total(*kind)))).collect();
        Ok(result)
    }

    fn defects(&mut self, args: &Value, progress: &Progress) -> Result<Value> {
        let filter = match opt::<String>(args, "kind")? {
            Some(slug) => Some(KINDS.iter().find(|k| k.1 == slug).ok_or_else(|| anyhow!("Catégorie inconnue : {slug}"))?.0),
            None => None,
        };
        let limit = opt(args, "limit")?.unwrap_or(50);
        let offset = opt(args, "offset")?.unwrap_or(0);
        let unit = self.current()?.unit_mm;
        let markers = &self.inspect(opt(args, "complete")?.unwrap_or(false), progress)?.markers;
        let listed: Vec<Value> = markers
            .entries(filter)
            .skip(offset)
            .take(limit)
            .map(|(kind, marker)| {
                let slug = KINDS.iter().find(|k| k.0 == kind).map_or("", |k| k.1);
                json!({ "kind": slug, "points_mm": marker.points().iter().map(|p| mm(*p * unit)).collect::<Vec<_>>() })
            })
            .collect();
        Ok(json!({ "total": markers.total_for(filter), "available": markers.len(filter), "defects": listed }))
    }

    fn repair(&mut self, args: &Value, progress: &Progress) -> Result<Value> {
        let remove_small = opt(args, "remove_small")?.unwrap_or(true);
        let complete = opt(args, "complete")?.unwrap_or(false);
        let before = self.inspect(complete, progress)?.report;
        ensure!(!before.intersections_limited, "Le contrôle rapide est incomplet sur ce modèle : relancer avec complete à true (peut être long)");
        let model = self.current()?;
        let analysis = if complete { Analysis::Complete(progress) } else { Analysis::QuickWith(progress) };
        let start = std::time::Instant::now();
        let fixed = repair::automatic::repair(&model.mesh, before, remove_small, model.unit_mm, analysis)?;
        let result = json!({
            "verdict": fixed.verdict(before, remove_small),
            "defects_before": before.remaining(remove_small),
            "defects_after": fixed.report.remaining(remove_small),
            "seconds": round(start.elapsed().as_secs_f64()),
            "steps": fixed.steps,
            "shape": fixed.shape.summary(model.unit_mm),
            "steps_without_result": fixed.refused,
            "report": report_json(&fixed.report),
        });
        if !fixed.steps.is_empty() {
            self.edit(model.with_mesh(fixed.mesh, model.smooth));
        }
        Ok(result)
    }

    fn rebuild(&mut self, args: &Value) -> Result<Value> {
        let model = self.current()?;
        let step_mm = match opt::<f64>(args, "step_mm")? {
            Some(step) => step,
            None => f64::from((model.stats.max - model.stats.min).max_element() * model.unit_mm) / 320.0,
        };
        ensure!(step_mm > 0.0, "Le pas doit être positif");
        let fixed = repair::volume::reconstruct(&model.mesh, step_mm / f64::from(model.unit_mm))?;
        let result = json!({
            "step_mm": round(fixed.step * f64::from(model.unit_mm)),
            "small_pieces_removed": fixed.small_removed,
            "warning": (!fixed.projected).then_some("Surface en escaliers : à regarder avec render"),
            "report": report_json(&fixed.report),
        });
        self.edit(model.with_mesh(fixed.mesh, true));
        Ok(result)
    }

    fn hollow(&mut self, args: &Value, progress: &Progress) -> Result<Value> {
        let model = self.current()?;
        let unit = model.unit_mm;
        let mut p = repair::hollow::Params {
            up: match model.up { UpAxis::Z => glam::Vec3::Z, UpAxis::Y => glam::Vec3::Y },
            ..Default::default()
        };
        if let Some(wall) = opt(args, "wall_mm")? { p.wall_mm = wall; }
        if let Some(holes) = opt(args, "holes")? { p.holes = holes; }
        if let Some(diameter) = opt(args, "hole_mm")? { p.hole_mm = diameter; }
        if let Some(quality) = opt::<String>(args, "quality")? {
            p.quality = repair::hollow::Quality::parse(&quality).ok_or_else(|| anyhow!("Finesse inconnue : rapide, normale ou fine"))?;
        }
        if let Some(points) = opt::<Vec<[f32; 3]>>(args, "holes_at_mm")? {
            p.manual = points.into_iter().map(|q| glam::Vec3::from(q) / unit).collect();
        }
        let start = std::time::Instant::now();
        let done = repair::hollow::hollow(&model.mesh, unit, &p, Analysis::QuickWith(progress))?;
        let result = json!({
            "summary": done.summary(),
            "resin_before_ml": round(done.volume_before / 1000.0),
            "resin_after_ml": round(done.volume_after / 1000.0),
            "saving_percent": round(done.saving() * 100.0),
            "wall_min_mm": round(done.wall_min_mm),
            "grid_step_mm": round(done.step_mm),
            "cavities": done.cavities,
            "cavities_too_small_left_full": done.left_full,
            "cavities_filled_without_hole": done.undrained,
            "holes": done.holes.iter().map(|h| json!({
                "entry_mm": (h.entry * unit).to_array().map(|v| round(f64::from(v))),
                "direction": h.direction.to_array().map(|v| round(f64::from(v))),
            })).collect::<Vec<_>>(),
            "holes_missed": done.missed_holes,
            "seconds": round(start.elapsed().as_secs_f64()),
            "report": report_json(&done.report),
        });
        self.edit(model.with_mesh(done.mesh, model.smooth));
        Ok(result)
    }

    fn clean_ai(&mut self, args: &Value, progress: &Progress) -> Result<Value> {
        let model = self.current()?;
        let mut p = crate::cleanup::Params::default();
        if let Some(v) = opt(args, "debris_mm")? { p.debris_mm = v; }
        if let Some(v) = opt(args, "film_mm")? { p.film_mm = v; }
        let start = std::time::Instant::now();
        let cleaned = crate::cleanup::clean(&model.mesh, model.unit_mm, &p);
        let mut result = json!({
            "summary": cleaned.summary(),
            "debris_removed": cleaned.debris,
            "films_removed": cleaned.films,
            "hidden_shells_removed": cleaned.inner,
            "double_walls_filled": cleaned.double_walls,
            "shells_kept": cleaned.kept,
        });
        let mut mesh = cleaned.mesh;
        if opt(args, "repair")?.unwrap_or(true) {
            let before = repair::check_with(&mesh, Analysis::QuickWith(progress));
            if before.has_defects() {
                let fixed = repair::automatic::repair(&mesh, before, true, model.unit_mm, Analysis::QuickWith(progress))?;
                result["repair"] = json!({ "verdict": fixed.verdict(before, true), "steps": fixed.steps, "report": report_json(&fixed.report) });
                mesh = fixed.mesh;
            }
        }
        result["seconds"] = json!(round(start.elapsed().as_secs_f64()));
        self.edit(model.with_mesh(mesh, model.smooth));
        Ok(result)
    }

    fn add_text(&mut self, args: &Value) -> Result<Value> {
        use crate::text3d::{self, Placement, Style};
        let model = self.current()?;
        let unit = f64::from(model.unit_mm.max(1e-9));
        let text: String = req(args, "text")?;
        let at: [f64; 3] = req(args, "at_mm")?;
        let normal = glam::DVec3::from(req::<[f64; 3]>(args, "normal")?).try_normalize().ok_or_else(|| anyhow!("normal ne peut pas être nulle"))?;
        let vertical = match model.up { UpAxis::Z => glam::DVec3::Z, UpAxis::Y => glam::DVec3::Y };
        let up = match opt::<[f64; 3]>(args, "up")? {
            Some(u) => glam::DVec3::from(u),
            // Sur le dessus ou le dessous : le haut des lettres vers le fond.
            None if normal.dot(vertical).abs() > 0.9 => if model.up == UpAxis::Z { glam::DVec3::Y } else { -glam::DVec3::Z },
            None => vertical,
        };
        let size: f64 = opt(args, "size_mm")?.unwrap_or(8.0);
        let depth: f64 = opt(args, "depth_mm")?.unwrap_or(1.0);
        ensure!(size > 0.0 && depth > 0.0, "La taille et la profondeur doivent être positives");
        let fonts = text3d::system_fonts();
        let (font_name, data) = match opt::<String>(args, "font")? {
            Some(wanted) => {
                let w = wanted.to_lowercase();
                let (name, path) = fonts.iter().find(|(n, _)| n.to_lowercase() == w).or_else(|| fonts.iter().find(|(n, _)| n.to_lowercase().contains(&w)))
                    .ok_or_else(|| anyhow!("Police introuvable : {wanted}"))?;
                (name.clone(), std::fs::read(path)?)
            }
            None => match text3d::preferred(&fonts) {
                Some(i) => (fonts[i].0.clone(), std::fs::read(&fonts[i].1)?),
                None => ("Ubuntu Light (intégrée)".to_string(), text3d::BUILTIN.to_vec()),
            },
        };
        let polys: Vec<Vec<glam::DVec2>> = text3d::outline(&data, &text, size, 1.0)?.into_iter().map(|p| p.into_iter().map(|q| q / unit).collect()).collect();
        let tree = crate::bvh::Bvh::build(&model.mesh.positions, &model.mesh.indices);
        let origin = text3d::land(&model.mesh, &tree, glam::DVec3::from(at) / unit, normal).ok_or_else(|| anyhow!("Aucune surface du modèle dans la direction de normal depuis at_mm"))?;
        let engraved = opt(args, "engraved")?.unwrap_or(false);
        let style = if engraved { Style::Engraved(depth / unit) } else { Style::Raised(depth / unit) };
        let placement = Placement { origin, normal, up, angle_deg: opt(args, "angle_deg")?.unwrap_or(0.0) };
        let follow = opt(args, "follow_surface")?.unwrap_or(true);
        let letters = text3d::solid(&model.mesh, &tree, &polys, style, &placement, follow)?;
        let (mesh, merged) = text3d::apply(&model.mesh, &letters.mesh, style)?;
        let (lo, hi) = text3d::bounds(&polys);
        let result = json!({
            "font": font_name,
            "center_mm": (origin * unit).to_array().map(round),
            "size_mm": [round((hi.x - lo.x) * unit), round((hi.y - lo.y) * unit)],
            "merged": merged,
            "overhangs_model_edge": letters.overhang,
            "follow_surface": follow && !letters.flattened,
            "flattened_because_surface_too_rough": letters.flattened,
            "surface_relief_under_text_mm": round(letters.relief * unit),
        });
        self.edit(model.with_mesh(mesh, model.smooth));
        Ok(result)
    }

    fn resize(&mut self, args: &Value) -> Result<Value> {
        let model = self.current()?;
        let s = model.stats_mm();
        let size = s.max - s.min;
        let targets: [Option<f32>; 3] = [opt(args, "x_mm")?, opt(args, "y_mm")?, opt(args, "z_mm")?];
        let given = targets.iter().flatten().count();
        let factors = if let Some(percent) = opt::<f32>(args, "scale_percent")? {
            ensure!(given == 0, "Donner soit scale_percent, soit des longueurs");
            [percent / 100.0; 3]
        } else {
            ensure!(given > 0, "Donner scale_percent ou au moins une longueur (x_mm, y_mm, z_mm)");
            let keep: Option<bool> = opt(args, "keep_proportions")?;
            ensure!(given == 1 || keep != Some(true), "Une seule longueur quand les proportions sont gardées");
            let mut factors = [1.0; 3];
            for (axis, target) in targets.iter().enumerate() {
                if let Some(target) = target {
                    ensure!(size[axis] > 0.0, "Le modèle est plat sur cet axe : impossible de lui donner une longueur");
                    factors[axis] = target / size[axis];
                }
            }
            if given == 1 && keep != Some(false) {
                let single = targets.iter().position(Option::is_some).expect("une longueur donnée");
                factors = [factors[single]; 3];
            }
            factors
        };
        ensure!(factors.iter().all(|f| f.is_finite() && *f > 0.0), "La taille demandée doit être positive");
        let mesh = model.mesh.scaled(factors);
        ensure!(mesh.positions.iter().flatten().all(|v| v.is_finite()), "La taille demandée dépasse la précision du modèle");
        self.edit(model.with_mesh(mesh, model.smooth));
        self.info()
    }

    fn cut(&mut self, args: &Value) -> Result<Value> {
        let model = self.current()?;
        let mut p = cut::Params::default();
        if let Some(a) = opt::<String>(args, "axis")? {
            p.axis = cut::Axis::parse(&a).ok_or_else(|| anyhow!("axis : x, y ou z"))?;
        }
        p.position_mm = opt(args, "position_mm")?.unwrap_or_else(|| cut::middle_mm(&model, p.axis));
        p.tilt_deg = opt(args, "tilt_deg")?.unwrap_or(p.tilt_deg);
        p.pins = opt(args, "pins")?.unwrap_or(true);
        p.count = opt(args, "pin_count")?;
        p.diameter_mm = opt(args, "pin_diameter_mm")?.unwrap_or(p.diameter_mm);
        p.height_mm = opt(args, "pin_height_mm")?.unwrap_or(p.height_mm);
        if let Some(shape) = opt::<String>(args, "pin_shape")? {
            p.shape = match shape.as_str() {
                "round" => cut::Shape::Round,
                "square" => cut::Shape::Square,
                _ => bail!("pin_shape : round ou square"),
            };
        }
        p.clearance_mm = opt(args, "clearance_mm")?.unwrap_or(p.clearance_mm);
        p.pins_on_positive = opt(args, "pins_on_positive_side")?.unwrap_or(false);
        p.gap_mm = opt(args, "gap_mm")?.unwrap_or(p.gap_mm);
        ensure!(p.diameter_mm > 0.0 && p.height_mm > 0.0 && (0.0..=5.0).contains(&p.clearance_mm) && p.gap_mm > 0.0, "Dimensions des tenons, jeu ou écart hors limites");
        let export = opt::<PathBuf>(args, "export_path")?;
        let paths = export.as_deref().map(cut::half_paths);
        let format = match &export {
            Some(path) => {
                for half in paths.iter().flatten() {
                    writable(half, args)?;
                }
                Some(export::Format::for_path(path, false).ok_or_else(|| anyhow!("Format non pris en charge : {}", path.display()))?)
            }
            None => None,
        };
        let sections: Vec<[f64; 3]> = opt(args, "sections")?.unwrap_or_default();
        let picks: Vec<glam::DVec3> = sections.iter().map(|q| glam::DVec3::from(*q) / f64::from(model.unit_mm)).collect();
        let out = cut::cut_picked(&model.mesh, &p, model.unit_mm, &picks)?;
        let mut halves = Vec::new();
        for (k, half) in out.halves.iter().enumerate() {
            let role = if out.pins == 0 { "sans tenons" } else if (k == 1) == p.pins_on_positive { "tenons" } else { "trous" };
            let mut entry = json!({
                "half": k + 1,
                "side": if k == 0 { "négatif" } else { "positif" },
                "role": role,
                "triangles": half.triangle_count(),
                "verdict": verdict(&repair::check(half)),
            });
            if let (Some(paths), Some(format)) = (&paths, format) {
                export::save(half, model.up, model.unit_mm, format, &paths[k])?;
                entry["path"] = json!(paths[k]);
            }
            halves.push(entry);
        }
        let result = json!({
            "summary": out.summary(&p),
            "warning": out.warning(&p),
            "plane": { "axis": p.axis.label(), "position_mm": p.position_mm, "tilt_deg": p.tilt_deg },
            "islands": out.islands,
            "islands_in_section": out.islands_total,
            "pins": out.pins,
            "halves": halves,
        });
        self.edit(model.with_mesh(out.mesh, false));
        Ok(result)
    }

    fn pieces(&mut self, progress: &Progress) -> Result<Value> {
        let unit = self.current()?.unit_mm;
        let pieces = &self.inspect(false, progress)?.components.pieces;
        let listed: Vec<Value> = pieces
            .iter()
            .take(MAX_PIECES)
            .enumerate()
            .map(|(i, p)| json!({ "piece": i + 1, "triangles": p.triangles, "dimensions_mm": mm((p.max - p.min) * unit), "min_mm": mm(p.min * unit), "max_mm": mm(p.max * unit) }))
            .collect();
        Ok(json!({ "total": pieces.len(), "pieces": listed }))
    }

    /// Numéro de morceau de l'utilisateur (à partir de 1) vers son rang.
    fn piece(&mut self, args: &Value, progress: &Progress) -> Result<usize> {
        let piece: usize = req(args, "piece")?;
        let count = self.inspect(false, progress)?.components.pieces.len();
        ensure!((1..=count).contains(&piece), "Morceau {piece} inconnu : le modèle en a {count}");
        Ok(piece - 1)
    }

    fn unite(&mut self, args: &Value, progress: &Progress) -> Result<Answer> {
        let index = self.piece(args, progress)?;
        let model = self.current()?;
        let components = &self.inspect(false, progress)?.components;
        let start = std::time::Instant::now();
        let mut gap = None;
        let offset = match opt::<[f32; 3]>(args, "offset_mm")? {
            Some(by) => Vec3::from(by) / model.unit_mm,
            None => {
                let depth: f32 = opt(args, "depth_mm")?.unwrap_or(crate::unite::DEPTH_MM);
                ensure!(depth > 0.0, "La profondeur doit être positive");
                let found = crate::unite::approach(&model.mesh, components, index, Vec3::ZERO, depth / model.unit_mm)?;
                gap = Some(round(f64::from(found.gap * model.unit_mm)));
                found.offset
            }
        };
        let united = crate::unite::unite(&model.mesh, components, index, offset, model.smooth, Analysis::Complete(progress))?;
        ensure!(!progress.cancelled(), "Calcul annulé ; le modèle est conservé");
        let result = json!({
            "gap_mm": gap,
            "moved_mm": mm(offset * model.unit_mm),
            "pieces": united.pieces,
            "seconds": round(start.elapsed().as_secs_f64()),
        });
        self.edit(model.with_mesh(united.mesh, model.smooth));
        Ok(result.into())
    }

    fn export(&mut self, args: &Value, progress: &Progress) -> Result<Value> {
        let path: PathBuf = req(args, "path")?;
        writable(&path, args)?;
        let ascii = opt(args, "ascii")?.unwrap_or(false);
        let format = export::Format::for_path(&path, ascii).ok_or_else(|| anyhow!("Format non pris en charge : {}", path.display()))?;
        let model = self.current()?;
        let extracted = if args.get("piece").is_some_and(|p| !p.is_null()) {
            let index = self.piece(args, progress)?;
            Some(self.inspect(false, progress)?.components.extract(&model.mesh, index, true))
        } else {
            None
        };
        export::save(extracted.as_ref().unwrap_or(&model.mesh), model.up, model.unit_mm, format, &path)?;
        Ok(json!({ "path": path, "format": format.label(), "bytes": std::fs::metadata(&path)?.len() }))
    }

    fn render(&mut self, args: &Value) -> Result<Answer> {
        let model = self.current()?;
        let path: Option<PathBuf> = opt(args, "path")?;
        if let Some(path) = &path {
            writable(path, args)?;
        }
        let preset = match opt::<String>(args, "material")? {
            Some(name) => Some(app::Preset::from_name(&name).ok_or_else(|| anyhow!("Matière inconnue : {name}"))?),
            None => model.standing.map(|_| app::Preset::Lithophane),
        };
        let view = match opt::<String>(args, "view")? {
            Some(name) => View::from_name(&name).ok_or_else(|| anyhow!("Vue inconnue : {name}"))?,
            None => model.relief_view(None).unwrap_or(View::Iso),
        };
        let yaw: Option<f32> = opt(args, "yaw_deg")?;
        let pitch: Option<f32> = opt(args, "pitch_deg")?;
        let angles = (yaw.is_some() || pitch.is_some()).then(|| [yaw.unwrap_or(0.0).to_radians(), pitch.unwrap_or(0.0).clamp(-89.4, 89.4).to_radians()]);
        let focus = match opt::<[f32; 3]>(args, "focus_mm")? {
            Some(center) => {
                let diagonal = (model.stats.max - model.stats.min).length();
                let radius = match opt::<f32>(args, "focus_radius_mm")? {
                    Some(radius) => radius / model.unit_mm,
                    None => diagonal * 0.05,
                };
                ensure!(radius > 0.0, "Le rayon cadré doit être positif");
                Some((Vec3::from(center) / model.unit_mm, radius))
            }
            None => None,
        };
        let width: u32 = opt(args, "width")?.unwrap_or(960);
        let height: u32 = opt(args, "height")?.unwrap_or(600);
        ensure!((16..=8192).contains(&width) && (16..=8192).contains(&height), "Taille d'image entre 16 et 8192 pixels");
        let job = app::RenderJob {
            preset,
            samples: opt::<u32>(args, "samples")?.unwrap_or(64).clamp(1, 4096),
            size: [width, height],
            backlit: opt(args, "backlit")?.unwrap_or(false),
            view,
            angles,
            focus,
        };
        let start = std::time::Instant::now();
        let img = app::render_file(&model, &job)?;
        if let Some(path) = &path {
            let flat = image::DynamicImage::ImageRgba8(img.clone());
            let is_jpeg = path.extension().is_some_and(|e| e.eq_ignore_ascii_case("jpg") || e.eq_ignore_ascii_case("jpeg"));
            if is_jpeg { flat.to_rgb8().save(path)? } else { flat.save(path)? };
        }
        Ok(Answer {
            data: json!({ "seconds": round(start.elapsed().as_secs_f64()), "saved_to": path, "width": width, "height": height }),
            jpeg: Some(preview(&img)?),
        })
    }

    fn lithophane(&mut self, args: &Value) -> Result<Value> {
        let image: PathBuf = req(args, "image")?;
        let d = lithophane::Params::default();
        let width = opt(args, "width_mm")?;
        let params = lithophane::Params {
            image_w_mm: width.unwrap_or(d.image_w_mm),
            // La largeur seule : la hauteur suit les proportions de l'image
            image_h_mm: opt(args, "height_mm")?.unwrap_or(if width.is_some() { 0.0 } else { d.image_h_mm }),
            frame_mm: opt(args, "frame_mm")?.unwrap_or(d.frame_mm),
            frame_depth_mm: opt(args, "frame_depth_mm")?.unwrap_or(d.frame_depth_mm),
            min_mm: opt(args, "min_mm")?.unwrap_or(d.min_mm),
            max_mm: opt(args, "max_mm")?.unwrap_or(d.max_mm),
            step_mm: opt(args, "step_mm")?.unwrap_or(d.step_mm),
        };
        self.open(lithophane::model(&image, &params)?);
        // Rien sur le disque : la fenêtre devra la recevoir par une copie.
        self.edited = true;
        self.info()
    }

    fn show(&self) -> Result<Value> {
        let model = self.current()?;
        let file = if self.edited {
            let folder = std::env::temp_dir().join("orbite-mcp");
            std::fs::create_dir_all(&folder)?;
            let stem = Path::new(&model.name).file_stem().map_or_else(|| "modele".into(), |s| s.to_string_lossy().into_owned());
            let copy = folder.join(format!("{stem}.glb"));
            export::save(&model.mesh, model.up, model.unit_mm, export::Format::Glb, &copy)?;
            copy
        } else {
            model.path.clone()
        };
        use std::process::{Command, Stdio};
        // La fenêtre ne doit pas garder les canaux de ce serveur : ils le tiendraient ouvert.
        Command::new(std::env::current_exe()?).arg(&file).stdin(Stdio::null()).stdout(Stdio::null()).stderr(Stdio::null()).spawn()?;
        Ok(json!({ "opened": file }))
    }
}

fn laser_export(args: &Value) -> Result<Value> {
    use crate::laser::{self, ImageParams, Shading, Stroke};
    let out: PathBuf = req(args, "output")?;
    writable(&out, args)?;
    let stroke = if opt::<bool>(args, "line")?.unwrap_or(false) { Stroke::Line } else { Stroke::Fill };
    if let Some(text) = opt::<String>(args, "text")? {
        let (font, data) = laser::font(opt::<String>(args, "font")?.as_deref())?;
        let polys = laser::text(&data, &text, opt(args, "size_mm")?.unwrap_or(10.0))?;
        let s = laser::save_vector(&polys, stroke, None, &out)?;
        return Ok(json!({ "file": out, "font": font, "width_mm": round(s.x), "height_mm": round(s.y), "contours": polys.len() }));
    }
    let image: PathBuf = opt(args, "image")?.ok_or_else(|| anyhow!("Donner une image (image) ou un texte (text)"))?;
    let d = ImageParams::default();
    let p = ImageParams {
        width_mm: opt(args, "width_mm")?.unwrap_or(d.width_mm),
        height_mm: opt(args, "height_mm")?.unwrap_or(0.0),
        dpi: opt(args, "dpi")?.unwrap_or(d.dpi),
        shading: match opt::<String>(args, "shading")? {
            None => d.shading,
            Some(s) => Shading::parse(&s).ok_or_else(|| anyhow!("Rendu inconnu : {s}"))?,
        },
        threshold: opt(args, "threshold")?.unwrap_or(d.threshold),
        gamma: opt(args, "gamma")?.unwrap_or(d.gamma),
        invert: opt(args, "invert")?.unwrap_or(false),
    };
    let r = laser::save_image(&image, &p, stroke, &out)?;
    Ok(json!({
        "file": out,
        "width_mm": round(r.width_mm),
        "height_mm": round(r.height_mm),
        "pixels": r.pixels,
        "contours": r.contours,
    }))
}

/// Le lecteur, le calcul et la progression y écrivent chacun des lignes entières.
#[derive(Clone, Copy)]
struct Output;

impl Output {
    fn send(self, message: &Value) {
        let mut out = std::io::stdout().lock();
        // Un client parti ne se rattrape pas : la fin de l'entrée arrêtera le serveur.
        let _ = writeln!(out, "{message}").and_then(|()| out.flush());
    }

    fn reply(self, id: &Value, result: Value) {
        self.send(&json!({ "jsonrpc": "2.0", "id": id, "result": result }));
    }

    fn error(self, id: &Value, code: i32, message: &str) {
        self.send(&json!({ "jsonrpc": "2.0", "id": id, "error": { "code": code, "message": message } }));
    }
}

/// Ce que le lecteur doit savoir du calcul en cours pour pouvoir l'annuler.
#[derive(Default)]
struct Jobs {
    running: Mutex<Option<(String, Arc<Progress>)>>,
    cancelled: Mutex<HashSet<String>>,
    /// Le client est parti : plus rien à calculer.
    closed: AtomicBool,
}

impl Jobs {
    fn cancel(&self, id: &Value) {
        let key = id.to_string();
        let running = self.running.lock().unwrap_or_else(|e| e.into_inner());
        match &*running {
            Some((current, progress)) if *current == key => progress.cancel(),
            // Pas encore commencé : le calcul le sautera.
            _ => {
                self.cancelled.lock().unwrap_or_else(|e| e.into_inner()).insert(key);
            }
        }
    }

    fn close(&self) {
        self.closed.store(true, Ordering::Relaxed);
        if let Some((_, progress)) = &*self.running.lock().unwrap_or_else(|e| e.into_inner()) {
            progress.cancel();
        }
    }
}

struct Call {
    id: Value,
    name: String,
    args: Value,
    token: Option<Value>,
}

/// Envoie l'étape en cours toutes les secondes, jusqu'à ce que `stop` soit lâché.
fn report_progress(out: Output, token: Value, progress: Arc<Progress>, stop: mpsc::Receiver<()>) {
    let (mut previous, mut count) = (String::new(), 0u64);
    while matches!(stop.recv_timeout(Duration::from_secs(1)), Err(RecvTimeoutError::Timeout)) {
        let status = progress.snapshot();
        let text = if status.detail.is_empty() { status.phase } else { format!("{} · {}", status.phase, status.detail) };
        if !text.is_empty() && text != previous {
            count += 1;
            out.send(&json!({ "jsonrpc": "2.0", "method": "notifications/progress", "params": { "progressToken": token, "progress": count, "message": text } }));
            previous = text;
        }
    }
}

fn answer_json(result: Result<Answer>) -> Value {
    match result {
        Ok(answer) => {
            let mut content = vec![json!({ "type": "text", "text": answer.data.to_string() })];
            if let Some(jpeg) = answer.jpeg {
                content.push(json!({ "type": "image", "data": base64(&jpeg), "mimeType": "image/jpeg" }));
            }
            json!({ "content": content, "isError": false })
        }
        Err(error) => json!({ "content": [{ "type": "text", "text": format!("{error:#}") }], "isError": true }),
    }
}

fn worker(calls: mpsc::Receiver<Call>, jobs: Arc<Jobs>) {
    let (out, mut state) = (Output, State::default());
    for call in calls {
        let key = call.id.to_string();
        let progress = Arc::new(Progress::default());
        {
            // Sous le même verrou que `cancel`, pour qu'aucune annulation ne se perde entre les deux.
            let mut running = jobs.running.lock().unwrap_or_else(|e| e.into_inner());
            if jobs.closed.load(Ordering::Relaxed) || jobs.cancelled.lock().unwrap_or_else(|e| e.into_inner()).remove(&key) {
                continue;
            }
            *running = Some((key, progress.clone()));
        }
        let (stop, stopped) = mpsc::channel();
        let ticker = call.token.map(|token| {
            let progress = progress.clone();
            std::thread::spawn(move || report_progress(out, token, progress, stopped))
        });
        // Un calcul qui plante ne doit ni tuer le serveur ni perdre le modèle ouvert.
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| state.call(&call.name, &call.args, &progress)))
            .unwrap_or_else(|_| Err(anyhow!("Le calcul s'est arrêté sur une erreur interne ; le modèle est conservé")));
        *jobs.running.lock().unwrap_or_else(|e| e.into_inner()) = None;
        drop(stop);
        if let Some(ticker) = ticker {
            let _ = ticker.join();
        }
        out.reply(&call.id, answer_json(result));
    }
}

fn dispatch(line: &str, jobs: &Jobs, calls: &mpsc::Sender<Call>) {
    let out = Output;
    let message: Value = match serde_json::from_str(line) {
        Ok(message) => message,
        Err(error) => return out.error(&Value::Null, -32700, &error.to_string()),
    };
    let id = message.get("id").cloned();
    let params = message.get("params").cloned().unwrap_or(Value::Null);
    let method = message["method"].as_str().unwrap_or("");
    // Sans identifiant : une notification, qui n'attend aucune réponse.
    if method == "notifications/cancelled" {
        if let Some(request) = params.get("requestId") {
            jobs.cancel(request);
        }
        return;
    }
    let Some(id) = id else { return };
    match method {
        "initialize" => {
            let asked = params["protocolVersion"].as_str().unwrap_or("");
            let version = PROTOCOLS.iter().find(|v| **v == asked).unwrap_or(&PROTOCOLS[0]);
            out.reply(&id, json!({
                "protocolVersion": version,
                "capabilities": { "tools": {} },
                "serverInfo": { "name": "orbite", "version": env!("CARGO_PKG_VERSION") },
                "instructions": INSTRUCTIONS,
            }));
        }
        "ping" => out.reply(&id, json!({})),
        "tools/list" => out.reply(&id, json!({ "tools": tools() })),
        "tools/call" => {
            let name = params["name"].as_str().unwrap_or("").to_string();
            if !tools().iter().any(|t| t["name"] == name) {
                return out.error(&id, -32602, &format!("Outil inconnu : {name}"));
            }
            let args = params.get("arguments").cloned().unwrap_or_else(|| json!({}));
            let token = params["_meta"].get("progressToken").cloned();
            let _ = calls.send(Call { id, name, args, token });
        }
        _ => out.error(&id, -32601, &format!("Méthode inconnue : {method}")),
    }
}

/// Lit les messages jusqu'à la fin de l'entrée : le client a fermé la connexion.
pub fn run() -> i32 {
    let jobs = Arc::new(Jobs::default());
    let (calls, queue) = mpsc::channel();
    let (finished, wait) = mpsc::channel::<()>();
    {
        let jobs = jobs.clone();
        std::thread::spawn(move || {
            let _finished = finished;
            worker(queue, jobs);
        });
    }
    for line in std::io::stdin().lock().lines() {
        let Ok(line) = line else { break };
        if !line.trim().is_empty() {
            dispatch(&line, &jobs, &calls);
        }
    }
    jobs.close();
    drop(calls);
    // Laisser le calcul s'arrêter proprement : il peut avoir lancé le module de réparation.
    let _ = wait.recv_timeout(Duration::from_secs(5));
    0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cut_gives_two_printable_halves_and_undo_restores_the_model() {
        let dir = folder("coupe");
        let source = dir.join("t.stl");
        std::fs::write(&source, TETRA).unwrap();
        let progress = Progress::default();
        let mut state = State::default();
        state.call("open_model", &json!({ "path": source }), &progress).unwrap();
        let out = dir.join("moitie.stl");
        let cut = state.call("cut_model", &json!({ "axis": "z", "position_mm": 4.0, "pins": false, "export_path": out }), &progress).unwrap().data;
        assert_eq!(cut["islands"], 1, "{cut}");
        for k in 0..2 {
            assert_eq!(cut["halves"][k]["verdict"], "prêt à imprimer", "{cut}");
        }
        for path in crate::cut::half_paths(&out) {
            assert!(import::load(&path).unwrap().mesh.triangle_count() > 0);
        }
        assert!(state.call("cut_model", &json!({ "position_mm": 4.0, "export_path": out }), &progress).unwrap_err().to_string().contains("existe déjà"));
        let pieces = state.call("list_pieces", &json!({}), &progress).unwrap().data;
        assert_eq!(pieces["total"], 2);
        let back = state.call("undo", &json!({}), &progress).unwrap().data;
        assert_eq!(back["triangles"], 4);
        std::fs::remove_dir_all(dir).ok();
    }

    const TETRA: &str = "solid t
facet normal 0 0 0
outer loop
vertex 0 0 0
vertex 0 10 0
vertex 10 0 0
endloop
endfacet
facet normal 0 0 0
outer loop
vertex 0 0 0
vertex 10 0 0
vertex 0 0 10
endloop
endfacet
facet normal 0 0 0
outer loop
vertex 0 0 0
vertex 0 0 10
vertex 0 10 0
endloop
endfacet
facet normal 0 0 0
outer loop
vertex 10 0 0
vertex 0 10 0
vertex 0 0 10
endloop
endfacet
endsolid t
";

    fn folder(name: &str) -> PathBuf {
        let folder = std::env::temp_dir().join(format!("orbite-mcp-test-{name}-{}", std::process::id()));
        std::fs::create_dir_all(&folder).unwrap();
        folder
    }

    #[test]
    fn base64_matches_the_standard() {
        assert_eq!(base64(b""), "");
        assert_eq!(base64(b"f"), "Zg==");
        assert_eq!(base64(b"fo"), "Zm8=");
        assert_eq!(base64(b"foo"), "Zm9v");
        assert_eq!(base64(b"foobar"), "Zm9vYmFy");
    }

    #[test]
    fn every_tool_has_a_case_and_nothing_works_without_a_model() {
        let progress = Progress::default();
        for tool in tools() {
            let name = tool["name"].as_str().unwrap();
            // Ne partent pas du modèle ouvert.
            if name == "open_model" || name == "create_lithophane" || name == "export_laser" {
                continue;
            }
            let args = json!({ "path": "x.stl", "piece": 1, "target_triangles": 10, "target_faces": 10, "x_mm": 1.0 });
            let error = State::default().call(name, &args, &progress).err().map(|e| e.to_string()).unwrap_or_default();
            assert!(error.contains("Aucun modèle") || name == "undo", "{name} : {error}");
        }
        assert!(State::default().call("outil_absent", &json!({}), &progress).unwrap_err().to_string().contains("inconnu"));
    }

    #[test]
    fn export_laser_writes_text_and_image_files() {
        let dir = folder("laser");
        let progress = Progress::default();
        let mut state = State::default();
        let svg = dir.join("texte.svg");
        let info = state.call("export_laser", &json!({ "text": "Bois", "output": svg, "font": "PoliceQuiNExistePas", "size_mm": 12.0 }), &progress);
        // Police inconnue : erreur, rien d'écrit.
        assert!(info.is_err() && !svg.exists());
        let info = state.call("export_laser", &json!({ "text": "Bois", "output": svg, "size_mm": 12.0 }), &progress).unwrap().data;
        assert!(info["height_mm"].as_f64().unwrap() > 11.0);
        assert!(std::fs::read_to_string(&svg).unwrap().contains("<svg"));
        let png = dir.join("damier.png");
        image::GrayImage::from_fn(20, 10, |x, _| image::Luma([if x < 10 { 0 } else { 255 }])).save(&png).unwrap();
        let out = dir.join("damier-laser.png");
        let info = state.call("export_laser", &json!({ "image": png, "output": out, "width_mm": 25.4, "dpi": 100, "shading": "tramage" }), &progress).unwrap().data;
        assert_eq!(info["pixels"], json!([100, 50]));
        let info = state.call("export_laser", &json!({ "image": png, "output": dir.join("damier.dxf"), "width_mm": 40 }), &progress).unwrap().data;
        assert_eq!(info["contours"], json!(1));
        let again = state.call("export_laser", &json!({ "image": png, "output": out }), &progress).err().unwrap().to_string();
        assert!(again.contains("existe déjà"), "{again}");
        assert!(state.call("export_laser", &json!({ "output": dir.join("rien.svg") }), &progress).is_err());
    }

    #[test]
    fn open_edit_undo_and_export_keep_the_model_consistent() {
        let dir = folder("parcours");
        let source = dir.join("t.stl");
        std::fs::write(&source, TETRA).unwrap();
        let progress = Progress::default();
        let mut state = State::default();
        let info = state.call("open_model", &json!({ "path": source }), &progress).unwrap().data;
        assert_eq!(info["triangles"], 4);
        assert_eq!(info["dimensions_mm"], json!([10.0, 10.0, 10.0]));

        let check = state.call("check_model", &json!({}), &progress).unwrap().data;
        assert_eq!(check["printable"], true, "{check}");

        let wide = state.call("resize_model", &json!({ "x_mm": 20.0 }), &progress).unwrap().data;
        assert_eq!(wide["dimensions_mm"], json!([20.0, 20.0, 20.0]));
        let flat = state.call("resize_model", &json!({ "z_mm": 5.0, "keep_proportions": false }), &progress).unwrap().data;
        assert_eq!(flat["dimensions_mm"], json!([20.0, 20.0, 5.0]));
        assert_eq!(flat["undo_steps"], 2);
        let back = state.call("undo", &json!({}), &progress).unwrap().data;
        assert_eq!(back["dimensions_mm"], json!([20.0, 20.0, 20.0]));

        let out = dir.join("sortie.stl");
        state.call("export_model", &json!({ "path": out }), &progress).unwrap();
        assert!(state.call("export_model", &json!({ "path": out }), &progress).unwrap_err().to_string().contains("existe déjà"));
        state.call("export_model", &json!({ "path": out, "overwrite": true }), &progress).unwrap();
        assert!(state.call("export_model", &json!({ "path": dir.join("a.xyz") }), &progress).is_err());
        let reread = import::load(&out).unwrap().stats_mm();
        assert!((reread.max.x - reread.min.x - 20.0).abs() < 1e-3);
        assert!(state.call("delete_piece", &json!({ "piece": 1 }), &progress).unwrap_err().to_string().contains("dernier"));
        std::fs::remove_dir_all(dir).ok();
    }

    #[test]
    fn a_separate_piece_is_united_and_the_union_can_be_undone() {
        let dir = std::env::temp_dir().join(format!("orbite-mcp-unir-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("deux.stl");
        export::save(&crate::unite::tests::separated(), UpAxis::Z, 1.0, export::Format::StlBinary, &path).unwrap();
        let progress = Progress::default();
        let mut state = State::default();
        state.call("open_model", &json!({ "path": path }), &progress).unwrap();
        assert!(state.call("unite_piece", &json!({ "piece": 2, "offset_mm": [0.0, 0.0, 1.0] }), &progress).is_err());
        assert_eq!(state.call("list_pieces", &json!({}), &progress).unwrap().data["total"], 2);
        let united = state.call("unite_piece", &json!({ "piece": 2 }), &progress).unwrap().data;
        assert_eq!(united["pieces"], 1, "{united}");
        assert_eq!(united["gap_mm"], 0.5);
        assert_eq!(united["moved_mm"], json!([0.0, 0.0, -0.8]));
        assert_eq!(state.call("check_model", &json!({}), &progress).unwrap().data["printable"], true);
        state.call("undo", &json!({}), &progress).unwrap();
        assert_eq!(state.call("list_pieces", &json!({}), &progress).unwrap().data["total"], 2);
        std::fs::remove_dir_all(dir).ok();
    }

    #[test]
    fn notifications_start_nothing_and_a_cancellation_is_remembered() {
        let (calls, queue) = mpsc::channel();
        let jobs = Jobs::default();
        dispatch("{\"jsonrpc\":\"2.0\",\"method\":\"notifications/initialized\"}", &jobs, &calls);
        dispatch("{\"jsonrpc\":\"2.0\",\"method\":\"notifications/cancelled\",\"params\":{\"requestId\":7}}", &jobs, &calls);
        assert!(queue.try_recv().is_err());
        assert!(jobs.cancelled.lock().unwrap().contains("7"));
    }
}
