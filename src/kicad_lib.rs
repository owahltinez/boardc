use std::collections::HashSet;
use std::fs;
use std::path::{Path, PathBuf};

use crate::ir::FootprintDef;
use crate::kicad_io::load_kicad_mod;

pub(crate) enum LibLookup {
    Found(Box<FootprintDef>),
    LibraryMatchedMissing,
    NotFound,
}

pub(crate) fn has_ext(path: &Path, ext: &str) -> bool {
    path.extension()
        .and_then(|s| s.to_str())
        .is_some_and(|e| e.eq_ignore_ascii_case(ext))
}

fn is_kicad_mod_file(path: &Path) -> bool {
    path.is_file() && has_ext(path, "kicad_mod")
}

pub(crate) fn list_sorted_entries(dir: &Path) -> Result<Vec<PathBuf>, String> {
    let entries = fs::read_dir(dir)
        .map_err(|e| format!("failed to read directory '{}': {e}", dir.display()))?;
    let mut paths: Vec<PathBuf> = entries.flatten().map(|e| e.path()).collect();
    paths.sort();
    Ok(paths)
}

pub(crate) fn collect_footprint_libs(
    explicit: &[PathBuf],
    auto_dirs: &[&Path],
) -> Result<Vec<PathBuf>, String> {
    let mut out = Vec::with_capacity(explicit.len());
    let mut seen = HashSet::with_capacity(explicit.len());
    let mut push = |path: PathBuf| {
        let key = fs::canonicalize(&path).unwrap_or_else(|_| path.clone());
        if seen.insert(key) {
            out.push(path);
        }
    };

    for path in explicit {
        if !path.exists() {
            return Err(format!("footprint library '{}' not found", path.display()));
        }
        if !path.is_dir() && !is_kicad_mod_file(path) {
            return Err(format!(
                "footprint library '{}' must be a directory or .kicad_mod file",
                path.display()
            ));
        }
        push(path.clone());
    }

    for &dir in auto_dirs {
        let Ok(entries) = list_sorted_entries(dir) else {
            continue;
        };
        for p in entries {
            if (p.is_dir() && has_ext(&p, "pretty")) || is_kicad_mod_file(&p) {
                push(p);
            }
        }
    }
    Ok(out)
}

pub(crate) fn bare_footprint_name(name: &str) -> &str {
    name.split_once(':').map_or(name, |(_, fp)| fp)
}

fn is_safe_path_segment(seg: &str) -> bool {
    !seg.is_empty()
        && seg != "."
        && seg != ".."
        && !seg.contains('/')
        && !seg.contains('\\')
        && !seg.contains(':')
        && !seg.contains('\0')
}

fn dir_library_info(dir: &Path) -> Option<(String, bool)> {
    let name = dir
        .file_name()
        .and_then(|s| s.to_str())
        .map(str::to_string)
        .or_else(|| {
            fs::canonicalize(dir)
                .ok()?
                .file_name()?
                .to_str()
                .map(str::to_string)
        })?;
    let p = Path::new(&name);
    if has_ext(p, "pretty")
        && let Some(stem) = p.file_stem().and_then(|s| s.to_str())
        && !stem.is_empty()
    {
        return Some((stem.to_string(), true));
    }
    Some((name, false))
}

fn dir_has_kicad_mod(dir: &Path) -> bool {
    let Ok(entries) = fs::read_dir(dir) else {
        return false;
    };
    entries.flatten().any(|e| is_kicad_mod_file(&e.path()))
}

fn find_mod_in_dir(dir: &Path, bare: &str) -> Option<PathBuf> {
    let fast = dir.join(format!("{bare}.kicad_mod"));
    if fast.is_file() {
        return Some(fast);
    }
    let entries = fs::read_dir(dir).ok()?;
    for entry in entries.flatten() {
        let p = entry.path();
        if is_kicad_mod_file(&p) && p.file_stem().and_then(|s| s.to_str()) == Some(bare) {
            return Some(p);
        }
    }
    None
}

fn find_pretty_subdir(dir: &Path, lib: &str) -> Option<PathBuf> {
    let fast = dir.join(format!("{lib}.pretty"));
    if fast.is_dir() {
        return Some(fast);
    }
    let entries = fs::read_dir(dir).ok()?;
    for entry in entries.flatten() {
        let p = entry.path();
        if p.is_dir() && dir_library_info(&p).is_some_and(|(n, is_pretty)| is_pretty && n == lib) {
            return Some(p);
        }
    }
    None
}

pub(crate) fn resolve_footprint_from_libs(
    name: &str,
    libs: &[PathBuf],
) -> Result<LibLookup, String> {
    let (lib_opt, bare) = match name.split_once(':') {
        Some((lib, fp)) => (Some(lib), fp),
        None => (None, name),
    };
    if !is_safe_path_segment(bare) || lib_opt.is_some_and(|l| !is_safe_path_segment(l)) {
        return Err(format!("invalid footprint name '{name}'"));
    }
    if libs.is_empty() {
        return Ok(LibLookup::NotFound);
    }

    let mut matched_lib = false;
    if let Some(lib) = lib_opt {
        for dir in libs {
            if !dir.is_dir() {
                continue;
            }
            if let Some((dir_lib, is_pretty)) = dir_library_info(dir)
                && dir_lib == lib
            {
                if let Some(p) = find_mod_in_dir(dir, bare) {
                    let mut fp = load_kicad_mod(&p)?;
                    fp.name = name.to_string();
                    return Ok(LibLookup::Found(Box::new(fp)));
                }
                if is_pretty || dir_has_kicad_mod(dir) {
                    matched_lib = true;
                }
            }
            if let Some(sub) = find_pretty_subdir(dir, lib) {
                matched_lib = true;
                if let Some(p) = find_mod_in_dir(&sub, bare) {
                    let mut fp = load_kicad_mod(&p)?;
                    fp.name = name.to_string();
                    return Ok(LibLookup::Found(Box::new(fp)));
                }
            }
        }
        // Do not steal a same-named footprint from another library once the requested library matched.
        if matched_lib {
            return Ok(LibLookup::LibraryMatchedMissing);
        }
    }

    for entry in libs {
        let found = if entry.is_file() {
            (entry.file_stem().and_then(|s| s.to_str()) == Some(bare)).then(|| entry.clone())
        } else if entry.is_dir() {
            find_mod_in_dir(entry, bare)
        } else {
            None
        };
        if let Some(p) = found {
            let mut fp = load_kicad_mod(&p)?;
            fp.name = name.to_string();
            return Ok(LibLookup::Found(Box::new(fp)));
        }
    }
    Ok(LibLookup::NotFound)
}
