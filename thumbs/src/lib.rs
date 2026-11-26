//! Miniatures Orbite pour l'explorateur Windows (gestionnaire COM IThumbnailProvider).
//!
//! La DLL reste minuscule : elle confie le rendu à `orbite.exe --thumbnail`, placé à côté
//! d'elle, et ne fait que transformer le résultat en image pour l'explorateur. Un modèle
//! illisible ou trop lent ne peut donc pas bloquer ni faire planter l'explorateur.

// Gestionnaire propre à Windows : sur Mac et Linux, la bibliothèque est vide.
#![cfg(windows)]
#![allow(non_snake_case)]
// Le lieur demande « PRIVATE » pour les fonctions COM exportées : sans effet ici
#![allow(linker_messages)]

use std::cell::RefCell;
use std::ffi::c_void;
use std::io::Write;
use std::os::windows::process::CommandExt;
use std::path::PathBuf;
use std::sync::atomic::{AtomicIsize, AtomicU32, Ordering};
use std::time::{Duration, Instant};

use windows::Win32::Foundation::*;
use windows::Win32::Graphics::Gdi::*;
use windows::Win32::System::Com::*;
use windows::Win32::System::LibraryLoader::GetModuleFileNameW;
use windows::Win32::UI::Shell::PropertiesSystem::*;
use windows::Win32::UI::Shell::*;
use windows::core::*;

/// Le même identifiant que dans `src/assoc.rs`.
const CLSID_ORBITE: GUID = GUID::from_u128(0x6F1B6A2E_4C1D_4E0B_9A57_0B5E1D7C3A91);
const MAX_STREAM: u64 = 1 << 30;
const TIMEOUT: Duration = Duration::from_secs(25);

static MODULE: AtomicIsize = AtomicIsize::new(0);
static LOCKS: AtomicU32 = AtomicU32::new(0);
/// Objets COM vivants : la DLL ne doit pas être déchargée tant qu'il en reste.
static OBJECTS: AtomicU32 = AtomicU32::new(0);
static COUNTER: AtomicU32 = AtomicU32::new(0);

enum Source {
    File(PathBuf),
    /// Contenu lu depuis l'explorateur, avec l'extension du fichier d'origine.
    Bytes(Vec<u8>, String),
}

#[implement(IThumbnailProvider, IInitializeWithStream, IInitializeWithFile)]
struct Provider {
    source: RefCell<Option<Source>>,
}

impl Provider {
    fn new() -> Self {
        OBJECTS.fetch_add(1, Ordering::Relaxed);
        Provider { source: RefCell::new(None) }
    }
}

impl Drop for Provider {
    fn drop(&mut self) {
        OBJECTS.fetch_sub(1, Ordering::Relaxed);
    }
}

impl IInitializeWithFile_Impl for Provider_Impl {
    fn Initialize(&self, path: &PCWSTR, _mode: u32) -> Result<()> {
        let path = unsafe { path.to_string() }.map_err(|_| Error::from(E_INVALIDARG))?;
        *self.source.borrow_mut() = Some(Source::File(path.into()));
        Ok(())
    }
}

impl IInitializeWithStream_Impl for Provider_Impl {
    fn Initialize(&self, stream: Ref<'_, IStream>, _mode: u32) -> Result<()> {
        let stream = stream.ok()?;
        let mut stat = STATSTG::default();
        unsafe { stream.Stat(&mut stat, STATFLAG_DEFAULT)? };
        let name = if stat.pwcsName.is_null() {
            String::new()
        } else {
            let s = unsafe { stat.pwcsName.to_string() }.unwrap_or_default();
            unsafe { CoTaskMemFree(Some(stat.pwcsName.0 as *const c_void)) };
            s
        };
        let path = PathBuf::from(&name);
        // Chemin complet connu : on lit le vrai fichier (textures à côté comprises)
        if path.is_absolute() && path.is_file() {
            *self.source.borrow_mut() = Some(Source::File(path));
            return Ok(());
        }
        let ext = path
            .extension()
            .map(|e| e.to_string_lossy().to_ascii_lowercase())
            .ok_or_else(|| Error::from(E_FAIL))?;
        if stat.cbSize > MAX_STREAM {
            return Err(E_OUTOFMEMORY.into());
        }
        let mut bytes = Vec::with_capacity(stat.cbSize as usize);
        let mut buf = vec![0u8; 1 << 20];
        loop {
            let mut read = 0u32;
            let hr = unsafe {
                stream.Read(buf.as_mut_ptr() as *mut c_void, buf.len() as u32, Some(&mut read))
            };
            hr.ok()?;
            if read == 0 {
                break;
            }
            bytes.extend_from_slice(&buf[..read as usize]);
            if bytes.len() as u64 > MAX_STREAM {
                return Err(E_OUTOFMEMORY.into());
            }
        }
        *self.source.borrow_mut() = Some(Source::Bytes(bytes, ext));
        Ok(())
    }
}

impl IThumbnailProvider_Impl for Provider_Impl {
    fn GetThumbnail(&self, cx: u32, phbmp: *mut HBITMAP, pdwalpha: *mut WTS_ALPHATYPE) -> Result<()> {
        let source = self.source.borrow_mut().take().ok_or_else(|| Error::from(E_UNEXPECTED))?;
        let (w, h, px) = render(source, cx.clamp(16, 1024)).ok_or_else(|| Error::from(E_FAIL))?;
        unsafe {
            let info = BITMAPINFO {
                bmiHeader: BITMAPINFOHEADER {
                    biSize: std::mem::size_of::<BITMAPINFOHEADER>() as u32,
                    biWidth: w as i32,
                    biHeight: -(h as i32), // lignes de haut en bas
                    biPlanes: 1,
                    biBitCount: 32,
                    biCompression: BI_RGB.0,
                    ..Default::default()
                },
                ..Default::default()
            };
            let mut bits: *mut c_void = std::ptr::null_mut();
            let bmp = CreateDIBSection(None, &info, DIB_RGB_COLORS, &mut bits, None, 0)?;
            if bits.is_null() {
                return Err(E_OUTOFMEMORY.into());
            }
            std::ptr::copy_nonoverlapping(px.as_ptr(), bits as *mut u8, px.len());
            *phbmp = bmp;
            *pdwalpha = WTSAT_ARGB;
        }
        Ok(())
    }
}

fn module_dir() -> Option<PathBuf> {
    let mut buf = [0u16; 1024];
    let module = HMODULE(MODULE.load(Ordering::Relaxed) as *mut c_void);
    let n = unsafe { GetModuleFileNameW(Some(module), &mut buf) } as usize;
    (n > 0).then(|| PathBuf::from(String::from_utf16_lossy(&buf[..n])).parent().map(PathBuf::from))?
}

/// Lance `orbite.exe --thumbnail` et lit l'image brute (largeur, hauteur, BGRA).
fn render(source: Source, size: u32) -> Option<(u32, u32, Vec<u8>)> {
    let exe = module_dir()?.join("orbite.exe");
    let dir = std::env::temp_dir().join("orbite-miniatures");
    std::fs::create_dir_all(&dir).ok()?;
    let id = format!("{}-{}", std::process::id(), COUNTER.fetch_add(1, Ordering::Relaxed));
    let out = dir.join(format!("{id}.bgra"));
    let (input, temp) = match source {
        Source::File(p) => (p, None),
        Source::Bytes(bytes, ext) => {
            let p = dir.join(format!("{id}.{ext}"));
            std::fs::File::create(&p).ok()?.write_all(&bytes).ok()?;
            (p.clone(), Some(p))
        }
    };
    let result = (|| {
        let mut child = std::process::Command::new(exe)
            .arg("--thumbnail")
            .arg(&input)
            .arg(&out)
            .arg(size.to_string())
            .creation_flags(0x0800_0000 | 0x0000_4000) // sans fenêtre, priorité basse
            .spawn()
            .ok()?;
        let t0 = Instant::now();
        let ok = loop {
            match child.try_wait() {
                Ok(Some(status)) => break status.success(),
                Ok(None) if t0.elapsed() < TIMEOUT => std::thread::sleep(Duration::from_millis(15)),
                _ => {
                    let _ = child.kill();
                    let _ = child.wait();
                    break false;
                }
            }
        };
        if !ok {
            return None;
        }
        let data = std::fs::read(&out).ok()?;
        let w = u32::from_le_bytes(data.get(0..4)?.try_into().ok()?);
        let h = u32::from_le_bytes(data.get(4..8)?.try_into().ok()?);
        let px = data.get(8..)?;
        (px.len() == (w * h * 4) as usize).then(|| (w, h, px.to_vec()))
    })();
    let _ = std::fs::remove_file(&out);
    if let Some(t) = temp {
        let _ = std::fs::remove_file(t);
    }
    result
}

#[implement(IClassFactory)]
struct Factory;

impl IClassFactory_Impl for Factory_Impl {
    fn CreateInstance(&self, outer: Ref<'_, IUnknown>, riid: *const GUID, ppv: *mut *mut c_void) -> Result<()> {
        if outer.is_some() {
            return Err(CLASS_E_NOAGGREGATION.into());
        }
        let unknown: IUnknown = Provider::new().into();
        unsafe { unknown.query(riid, ppv).ok() }
    }

    fn LockServer(&self, lock: BOOL) -> Result<()> {
        if lock.as_bool() {
            LOCKS.fetch_add(1, Ordering::Relaxed);
        } else {
            LOCKS.fetch_sub(1, Ordering::Relaxed);
        }
        Ok(())
    }
}

#[unsafe(no_mangle)]
extern "system" fn DllMain(module: HINSTANCE, reason: u32, _: *mut c_void) -> BOOL {
    if reason == 1 {
        // DLL_PROCESS_ATTACH
        MODULE.store(module.0 as isize, Ordering::Relaxed);
    }
    TRUE
}

#[unsafe(no_mangle)]
unsafe extern "system" fn DllGetClassObject(clsid: *const GUID, riid: *const GUID, ppv: *mut *mut c_void) -> HRESULT {
    if ppv.is_null() || clsid.is_null() {
        return E_POINTER;
    }
    unsafe { *ppv = std::ptr::null_mut() };
    if unsafe { *clsid } != CLSID_ORBITE {
        return CLASS_E_CLASSNOTAVAILABLE;
    }
    let factory: IClassFactory = Factory.into();
    unsafe { factory.query(riid, ppv) }
}

#[unsafe(no_mangle)]
extern "system" fn DllCanUnloadNow() -> HRESULT {
    if LOCKS.load(Ordering::Relaxed) == 0 && OBJECTS.load(Ordering::Relaxed) == 0 {
        S_OK
    } else {
        S_FALSE
    }
}
