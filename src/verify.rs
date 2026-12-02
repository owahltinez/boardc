use std::collections::HashMap;
use std::fs;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

use crate::fab_drills::collect_drill_sections;
use crate::fab_gerber::copper_gerber_filename;
use crate::fab_job::verify_gbrjob;
use crate::ir::{BBoxNm, BoardIr, mm, safe_slug};
use crate::verify_excellon::{
    GerberIsland, check_gerber_connectivity, match_drill_lists, match_slot_lists,
    parse_excellon_file,
};
use crate::verify_gerber::parse_gerber_file;

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct GerberFileCheck {
    pub file: PathBuf,
    pub parse_errors: usize,
    pub command_count: usize,
    pub within_bounds: bool,
    pub bbox_nm: Option<BBoxNm>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DrillCheck {
    pub passed: bool,
    pub pth_expected: usize,
    pub pth_parsed: usize,
    pub pth_matched: usize,
    pub npth_expected: usize,
    pub npth_parsed: usize,
    pub npth_matched: usize,
    pub mismatches: usize,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ConnectivityCheck {
    pub passed: bool,
    pub island_count: usize,
    pub checked_nets: usize,
    pub shorts: Vec<String>,
    pub opens: Vec<String>,
    pub missing_pad_copper: Vec<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub missing_teardrop_copper: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct VerifyReport {
    pub passed: bool,
    pub gerber_files: Vec<GerberFileCheck>,
    pub drills: DrillCheck,
    pub connectivity: ConnectivityCheck,
    pub errors: Vec<String>,
}

fn copper_file_map(board: &BoardIr) -> Vec<(String, String)> {
    let layers = board.copper_layer_names();
    layers
        .iter()
        .enumerate()
        .map(|(idx, name)| (name.clone(), copper_gerber_filename(name, idx, &layers)))
        .collect()
}

/// Independently verifies emitted Gerbers, Excellon drills, and copper connectivity against `BoardIr`.
pub fn verify_fab_outputs(board: &BoardIr, fab_dir: &Path) -> Result<VerifyReport, String> {
    if board.outline.len() < 3 {
        return Err("board outline must have at least 3 vertices".into());
    }
    if !fab_dir.is_dir() {
        return Err(format!(
            "fab directory '{}' does not exist",
            fab_dir.display()
        ));
    }
    let outline_bbox = BBoxNm::from_pts(&board.outline);
    let cu_layers = board.copper_layer_names();
    let cu_map = copper_file_map(board);
    let cu_by_fname: HashMap<String, String> = cu_map
        .iter()
        .map(|(layer, fname)| (fname.clone(), layer.clone()))
        .collect();
    let slug = safe_slug(&board.name);

    for (_, fname) in &cu_map {
        let p = fab_dir.join(fname);
        if !p.exists() {
            return Err(format!("missing copper Gerber '{}'", p.display()));
        }
    }
    for req_file in [
        "Edge_Cuts.gm1",
        "F_Mask.gts",
        "B_Mask.gbs",
        "F_Paste.gtp",
        "B_Paste.gbp",
        "F_Silkscreen.gto",
        "B_Silkscreen.gbo",
    ] {
        let p = fab_dir.join(req_file);
        if !p.exists() {
            return Err(format!("missing required fab Gerber '{}'", p.display()));
        }
    }
    for req_csv in [format!("{slug}_bom.csv"), format!("{slug}_cpl.csv")] {
        let p = fab_dir.join(&req_csv);
        if !p.exists() {
            return Err(format!("missing required assembly CSV '{}'", p.display()));
        }
    }
    verify_gbrjob(
        board,
        &cu_layers,
        fab_dir,
        &fab_dir.join(format!("{slug}-job.gbrjob")),
    )?;

    let mut gerber_paths: Vec<PathBuf> = Vec::new();
    for entry in fs::read_dir(fab_dir)
        .map_err(|e| format!("failed to read fab dir '{}': {e}", fab_dir.display()))?
    {
        let path = entry.map_err(|e| e.to_string())?.path();
        if !path.is_file() {
            continue;
        }
        let Some(ext) = path.extension().and_then(|s| s.to_str()) else {
            continue;
        };
        let is_gerber = matches!(
            ext,
            "gtl" | "gbl" | "gts" | "gbs" | "gtp" | "gbp" | "gto" | "gbo" | "gm1" | "gbr"
        ) || (ext.starts_with('g')
            && ext.len() >= 2
            && ext[1..].chars().all(|c| c.is_ascii_digit()));
        if is_gerber {
            gerber_paths.push(path);
        }
    }
    gerber_paths.sort();

    let parsed_results: Vec<(GerberFileCheck, Vec<GerberIsland>)> = std::thread::scope(|s| {
        let handles: Vec<_> = gerber_paths
            .iter()
            .map(|path| {
                let cu_by_fname_ref = &cu_by_fname;
                s.spawn(move || {
                    let fname = path.file_name().and_then(|s| s.to_str()).unwrap_or("");
                    let cu_layer = cu_by_fname_ref.get(fname).map(String::as_str);
                    // Edge_Cuts must match outline tightly; copper allows edge-mounted connectors (1mm); silk/mask allow overhang.
                    let tol = if fname == "Edge_Cuts.gm1" {
                        mm(0.1)
                    } else if cu_layer.is_some() {
                        mm(1.0)
                    } else {
                        mm(3.0)
                    };
                    parse_gerber_file(path, cu_layer, cu_layer.is_some(), outline_bbox, tol)
                })
            })
            .collect();
        handles
            .into_iter()
            .map(|h| h.join().expect("gerber verify worker panicked"))
            .collect()
    });
    let mut gerber_files = Vec::with_capacity(parsed_results.len());
    let mut islands = Vec::new();
    for (chk, mut layer_islands) in parsed_results {
        gerber_files.push(chk);
        islands.append(&mut layer_islands);
    }

    let drill_sections = collect_drill_sections(board, &cu_layers);
    let mut pth_expected = 0usize;
    let mut pth_parsed = 0usize;
    let mut pth_matched = 0usize;
    let mut pth_mismatches = 0usize;
    let mut npth_expected = 0usize;
    let mut npth_parsed = 0usize;
    let mut npth_matched = 0usize;
    let mut npth_mismatches = 0usize;
    let mut pth_groups = Vec::new();

    for sec in &drill_sections {
        let parsed = parse_excellon_file(&fab_dir.join(&sec.filename))?;
        let exp_holes = sec.flat_holes();
        let exp_slots = sec.flat_slots();
        let (h_matched, h_mismatches) = match_drill_lists(&exp_holes, &parsed.holes, 2_000);
        let (s_matched, s_mismatches) = match_slot_lists(&exp_slots, &parsed.slots, 2_000);
        let exp_total = exp_holes.len() + exp_slots.len();
        let parsed_total = parsed.holes.len() + parsed.slots.len();
        let matched = h_matched + s_matched;
        let mismatches = h_mismatches + s_mismatches;
        if sec.plated {
            pth_expected += exp_total;
            pth_parsed += parsed_total;
            pth_matched += matched;
            pth_mismatches += mismatches;
            let span_layers = match &sec.span {
                None => cu_layers.clone(),
                Some((l0, l1)) => {
                    let i0 = cu_layers.iter().position(|l| l == l0);
                    let i1 = cu_layers.iter().position(|l| l == l1);
                    match (i0, i1) {
                        (Some(a), Some(b)) => cu_layers[a.min(b)..=a.max(b)].to_vec(),
                        _ => vec![l0.clone(), l1.clone()],
                    }
                }
            };
            pth_groups.push((span_layers, parsed));
        } else {
            npth_expected += exp_total;
            npth_parsed += parsed_total;
            npth_matched += matched;
            npth_mismatches += mismatches;
        }
    }

    let drills = DrillCheck {
        passed: pth_mismatches == 0 && npth_mismatches == 0,
        pth_expected,
        pth_parsed,
        pth_matched,
        npth_expected,
        npth_parsed,
        npth_matched,
        mismatches: pth_mismatches + npth_mismatches,
    };

    let connectivity = check_gerber_connectivity(board, &islands, &pth_groups);

    let mut errors = Vec::new();
    for g in &gerber_files {
        if let Some(e) = &g.error {
            errors.push(e.clone());
        }
    }
    if !drills.passed {
        errors.push(format!(
            "Excellon drill mismatch: {} mismatches (PTH {}/{}, NPTH {}/{})",
            drills.mismatches,
            drills.pth_matched,
            drills.pth_expected,
            drills.npth_matched,
            drills.npth_expected
        ));
    }
    errors.extend(connectivity.shorts.iter().cloned());
    errors.extend(connectivity.opens.iter().cloned());
    for m in &connectivity.missing_pad_copper {
        errors.push(format!("missing pad copper in Gerbers: {m}"));
    }
    for m in &connectivity.missing_teardrop_copper {
        errors.push(format!("missing teardrop copper in Gerbers: {m}"));
    }
    Ok(VerifyReport {
        passed: errors.is_empty(),
        gerber_files,
        drills,
        connectivity,
        errors,
    })
}
