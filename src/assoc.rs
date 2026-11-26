//! Intégration à l'explorateur Windows, pour l'utilisateur courant seulement (HKCU) :
//! miniatures des fichiers 3D (DLL `orbite_thumbs`) et ouverture par double-clic.

use anyhow::{Context, Result, bail};
use std::process::Command;

/// Identifiant COM de la DLL de miniatures (le même que dans `thumbs/src/lib.rs`).
pub const CLSID: &str = "{6F1B6A2E-4C1D-4E0B-9A57-0B5E1D7C3A91}";
const THUMB_HANDLER: &str = "{e357fccd-a995-4576-b01f-234630154e96}";
const PROGID: &str = "Orbite.Modele3D";
const ROOT: &str = r"HKCU\Software\Classes";

fn reg(args: &[&str]) -> Result<bool> {
    use std::os::windows::process::CommandExt;
    let out = Command::new("reg")
        .args(args)
        .creation_flags(0x0800_0000) // pas de fenêtre de console
        .output()
        .context("reg.exe introuvable")?;
    Ok(out.status.success())
}

fn set(key: &str, name: Option<&str>, value: &str) -> Result<()> {
    let mut args = vec!["add", key, "/f"];
    match name {
        Some(n) => args.extend(["/v", n]),
        None => args.push("/ve"),
    }
    args.extend(["/d", value]);
    if !reg(&args)? {
        bail!("écriture impossible dans le registre : {key}");
    }
    Ok(())
}

/// Vrai si l'extension a déjà un programme par défaut (on ne le remplace pas).
fn has_default(ext: &str) -> bool {
    Command::new("reg")
        .args(["query", &format!(r"HKCR\.{ext}"), "/ve"])
        .output()
        .map(|o| {
            let s = String::from_utf8_lossy(&o.stdout);
            // « (valeur non définie) » : clé présente mais sans programme
            o.status.success()
                && s.lines().any(|l| {
                    l.split_once("REG_SZ")
                        .map(|(_, v)| v.trim())
                        .is_some_and(|v| !v.is_empty() && !v.starts_with('('))
                })
        })
        .unwrap_or(false)
}

fn notify() {
    #[link(name = "shell32")]
    unsafe extern "system" {
        fn SHChangeNotify(event: i32, flags: u32, a: *const u8, b: *const u8);
    }
    // SHCNE_ASSOCCHANGED : l'explorateur relit les associations et les miniatures
    unsafe { SHChangeNotify(0x0800_0000, 0, std::ptr::null(), std::ptr::null()) };
}

pub fn dll_path() -> Result<std::path::PathBuf> {
    let exe = std::env::current_exe()?;
    Ok(exe.with_file_name("orbite_thumbs.dll"))
}

pub fn is_registered() -> bool {
    Command::new("reg")
        .args(["query", &format!(r"{ROOT}\CLSID\{CLSID}\InprocServer32")])
        .output()
        .is_ok_and(|o| o.status.success())
}

/// Associe tous les formats lus par Orbite : miniatures, « Ouvrir avec », icône.
pub fn register() -> Result<()> {
    let exe = std::env::current_exe()?.display().to_string();
    let dll = dll_path()?;
    if !dll.exists() {
        bail!("{} est introuvable (compilez avec cargo build --release)", dll.display());
    }
    let clsid = format!(r"{ROOT}\CLSID\{CLSID}");
    set(&clsid, None, "Orbite — miniatures 3D")?;
    set(&format!(r"{clsid}\InprocServer32"), None, &dll.display().to_string())?;
    set(&format!(r"{clsid}\InprocServer32"), Some("ThreadingModel"), "Apartment")?;

    let prog = format!(r"{ROOT}\{PROGID}");
    set(&prog, None, "Modèle 3D")?;
    set(&format!(r"{prog}\DefaultIcon"), None, &format!("\"{exe}\",0"))?;
    set(&format!(r"{prog}\shell\open\command"), None, &format!("\"{exe}\" \"%1\""))?;
    set(&format!(r"{prog}\ShellEx\{THUMB_HANDLER}"), None, CLSID)?;

    let app = format!(r"{ROOT}\Applications\orbite.exe");
    set(&app, Some("FriendlyAppName"), "Orbite")?;
    set(&format!(r"{app}\shell\open\command"), None, &format!("\"{exe}\" \"%1\""))?;

    for ext in crate::import::EXTENSIONS {
        let key = format!(r"{ROOT}\.{ext}");
        if !has_default(ext) {
            set(&key, None, PROGID)?;
        }
        reg(&["add", &format!(r"{key}\OpenWithProgids"), "/v", PROGID, "/t", "REG_NONE", "/f"])?;
        set(&format!(r"{key}\ShellEx\{THUMB_HANDLER}"), None, CLSID)?;
        set(&format!(r"{app}\SupportedTypes"), Some(&format!(".{ext}")), "")?;
    }
    notify();
    Ok(())
}

/// Retire tout ce que `register` a ajouté ; les réglages des autres logiciels reviennent.
pub fn unregister() -> Result<()> {
    for ext in crate::import::EXTENSIONS {
        let key = format!(r"{ROOT}\.{ext}");
        reg(&["delete", &format!(r"{key}\ShellEx\{THUMB_HANDLER}"), "/f"])?;
        reg(&["delete", &format!(r"{key}\OpenWithProgids"), "/v", PROGID, "/f"])?;
        let ours = Command::new("reg")
            .args(["query", &key, "/ve"])
            .output()
            .is_ok_and(|o| String::from_utf8_lossy(&o.stdout).contains(PROGID));
        if ours {
            reg(&["delete", &key, "/ve", "/f"])?;
        }
    }
    reg(&["delete", &format!(r"{ROOT}\CLSID\{CLSID}"), "/f"])?;
    reg(&["delete", &format!(r"{ROOT}\{PROGID}"), "/f"])?;
    reg(&["delete", &format!(r"{ROOT}\Applications\orbite.exe"), "/f"])?;
    notify();
    Ok(())
}
