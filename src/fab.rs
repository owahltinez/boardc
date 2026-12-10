use std::fs;
use std::path::{Path, PathBuf};

use gerber_types::{FileFunction, Position};
use serde::{Deserialize, Serialize};

use crate::fab_assembly::{has_bottom_assembly, render_assembly_svg};
use crate::fab_bom::{emit_bom_csv_with, render_cpl_csv_with, resolve_fab_config};
use crate::fab_cpl_check::check_cpl_footprints_with;
pub use crate::fab_cpl_check::{CplFootprintMap, check_cpl_footprints, load_cpl_footprints};
pub use crate::fab_drills::render_drill_report;
use crate::fab_drills::{
    collect_drill_sections, emit_excellon_section, format_drill_report,
    render_drill_map_svg_with_sections,
};
use crate::fab_gerber::{GerberBuilder, copper_gerber_filename};
pub use crate::fab_ipc356::{export_ipc356, render_ipc356};
pub use crate::fab_ipc2581::{export_ipc2581, render_ipc2581};
use crate::fab_job::emit_gbrjob;
use crate::fab_layers::{
    emit_copper_layer, emit_edge_cuts, emit_mask_layer, emit_paste_layer, emit_vscore_layer,
};
use crate::fab_silk::emit_silk_layer;
use crate::fab_zip::write_zip_from_paths;
pub use crate::ir::{AssemblyPreset, BomColumnSpec, BomField, CplColumnSpec, CplField};
use crate::ir::{AutoRefdes, BoardIr, Nm, Side, safe_slug};
use crate::step::{StepOptions, export_board_step};
use crate::svg::DEFAULT_SVG_MARGIN_MM;

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct FabOptions {
    pub clip_silk_to_mask: bool,
    pub assembly: bool,
    pub drill_map: bool,
    pub drill_report: bool,
    pub step: bool,
    pub zip: bool,
    pub ipc356: bool,
    pub ipc2581: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub bom_preset: Option<AssemblyPreset>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cpl_preset: Option<AssemblyPreset>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub bom_columns: Option<Vec<BomColumnSpec>>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cpl_columns: Option<Vec<CplColumnSpec>>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub bom_include_dnp: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cpl_include_dnp: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cpl_preset_offsets: Option<bool>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cpl_check: Option<PathBuf>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub auto_refdes: Option<AutoRefdes>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub refdes_stroke_nm: Option<Nm>,
}

impl Default for FabOptions {
    fn default() -> Self {
        Self {
            clip_silk_to_mask: true,
            assembly: false,
            drill_map: false,
            drill_report: false,
            step: false,
            zip: false,
            ipc356: false,
            ipc2581: false,
            bom_preset: None,
            cpl_preset: None,
            bom_columns: None,
            cpl_columns: None,
            bom_include_dnp: None,
            cpl_include_dnp: None,
            cpl_preset_offsets: None,
            cpl_check: None,
            auto_refdes: None,
            refdes_stroke_nm: None,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct FabManifest {
    pub gerber_files: Vec<PathBuf>,
    pub drill_files: Vec<PathBuf>,
    pub bom_csv: PathBuf,
    pub cpl_csv: PathBuf,
    pub gbrjob: PathBuf,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub assembly_svgs: Vec<PathBuf>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub drill_map_svg: Option<PathBuf>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub drill_report: Option<PathBuf>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub step_file: Option<PathBuf>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ipc356_file: Option<PathBuf>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ipc2581_file: Option<PathBuf>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub zip_file: Option<PathBuf>,
}

impl FabManifest {
    pub fn all_files(&self) -> Vec<PathBuf> {
        let mut out = Vec::with_capacity(
            self.gerber_files.len() + self.drill_files.len() + self.assembly_svgs.len() + 9,
        );
        out.extend(self.gerber_files.iter().cloned());
        out.extend(self.drill_files.iter().cloned());
        out.push(self.bom_csv.clone());
        out.push(self.cpl_csv.clone());
        out.push(self.gbrjob.clone());
        out.extend(self.assembly_svgs.iter().cloned());
        out.extend(
            self.drill_map_svg
                .iter()
                .chain(&self.drill_report)
                .chain(&self.step_file)
                .chain(&self.ipc356_file)
                .chain(&self.ipc2581_file)
                .chain(&self.zip_file)
                .cloned(),
        );
        out
    }
}

/// Exports RS-274X Gerbers, Excellon PTH/NPTH (and per-span blind/buried) drills, BOM/CPL CSVs, and optional extras.
pub fn export_fab(
    board: &BoardIr,
    out_dir: &Path,
    cfg: &FabOptions,
) -> Result<FabManifest, String> {
    let fab = resolve_fab_config(board, cfg);
    board.fab.validate()?;
    fab.validate()?;
    let cpl_content = render_cpl_csv_with(board, &fab)?;
    if let Some(ref check_path) = cfg.cpl_check {
        let footprints = load_cpl_footprints(check_path)?;
        check_cpl_footprints_with(board, &fab, &footprints)?;
    }
    fs::create_dir_all(out_dir)
        .map_err(|e| format!("failed to create fab dir '{}': {e}", out_dir.display()))?;
    let cu_layers = board.copper_layer_names();
    let slug = safe_slug(&board.name);

    let cu_paths: Vec<PathBuf> = cu_layers
        .iter()
        .enumerate()
        .map(|(idx, layer_name)| out_dir.join(copper_gerber_filename(layer_name, idx, &cu_layers)))
        .collect();
    let side_files = [
        (
            Side::Top,
            out_dir.join("F_Mask.gts"),
            out_dir.join("F_Paste.gtp"),
            out_dir.join("F_Silkscreen.gto"),
            Position::Top,
        ),
        (
            Side::Bottom,
            out_dir.join("B_Mask.gbs"),
            out_dir.join("B_Paste.gbp"),
            out_dir.join("B_Silkscreen.gbo"),
            Position::Bottom,
        ),
    ];
    let edge_path = out_dir.join("Edge_Cuts.gm1");
    let has_vscore = board.has_vscore();
    let vscore_path = has_vscore.then(|| out_dir.join("V_Score.gbr"));

    let mut assembly_jobs: Vec<(Side, PathBuf)> = Vec::new();
    if cfg.assembly {
        assembly_jobs.push((Side::Top, out_dir.join(format!("{slug}-assembly-top.svg"))));
        if has_bottom_assembly(board) {
            assembly_jobs.push((
                Side::Bottom,
                out_dir.join(format!("{slug}-assembly-bottom.svg")),
            ));
        }
    }

    let drill_sections = collect_drill_sections(board, &cu_layers);
    let mut drill_files = Vec::with_capacity(drill_sections.len());
    let bom_csv = out_dir.join(format!("{slug}_bom.csv"));
    let cpl_csv = out_dir.join(format!("{slug}_cpl.csv"));
    let gbrjob = out_dir.join(format!("{slug}-job.gbrjob"));

    let mut drill_map_svg = None;
    let mut drill_report = None;
    let step_file = cfg.step.then(|| out_dir.join(format!("{slug}.step")));
    let ipc356_file = cfg.ipc356.then(|| out_dir.join(format!("{slug}.ipc")));
    let ipc2581_file = cfg
        .ipc2581
        .then(|| out_dir.join(format!("{slug}-ipc2581.xml")));

    std::thread::scope(|s| -> Result<(), String> {
        let mut handles = Vec::with_capacity(cu_paths.len() + 10);
        for (idx, path) in cu_paths.iter().enumerate() {
            let cu_ref = &cu_layers;
            handles.push(s.spawn(move || emit_copper_layer(board, cu_ref, idx, path)));
        }
        let fab_ref = &fab;
        for (side, mask_p, paste_p, silk_p, fn_pos) in &side_files {
            let (side, fn_pos) = (*side, *fn_pos);
            let cu_ref = &cu_layers;
            let clip_silk = cfg.clip_silk_to_mask;
            handles.push(s.spawn(move || {
                let mask_openings = emit_mask_layer(board, cu_ref, side, mask_p, clip_silk)?;
                let mut silk_b = GerberBuilder::new(FileFunction::Legend {
                    pos: fn_pos,
                    index: None,
                });
                emit_silk_layer(&mut silk_b, board, side, &mask_openings, fab_ref);
                silk_b.write_file(silk_p)
            }));
            handles.push(s.spawn(move || emit_paste_layer(board, cu_ref, side, paste_p)));
        }
        let edge_ref = &edge_path;
        handles.push(s.spawn(move || emit_edge_cuts(board, edge_ref)));
        if let Some(ref vp) = vscore_path {
            handles.push(s.spawn(move || emit_vscore_layer(board, vp)));
        }

        for (side, path) in &assembly_jobs {
            let side = *side;
            handles.push(s.spawn(move || {
                fs::write(
                    path,
                    render_assembly_svg(board, side, DEFAULT_SVG_MARGIN_MM),
                )
                .map_err(|e| format!("failed to write '{}': {e}", path.display()))
            }));
        }
        if let Some(ref sp) = step_file {
            handles.push(
                s.spawn(move || export_board_step(board, sp, &StepOptions::default()).map(|_| ())),
            );
        }
        if let Some(ref ip) = ipc356_file {
            handles.push(s.spawn(move || export_ipc356(board, ip)));
        }
        if let Some(ref xp) = ipc2581_file {
            handles.push(s.spawn(move || export_ipc2581(board, xp)));
        }

        for sec in &drill_sections {
            let path = out_dir.join(&sec.filename);
            emit_excellon_section(&path, sec)?;
            drill_files.push(path);
        }
        emit_bom_csv_with(board, &bom_csv, &fab.bom_columns, fab.bom_include_dnp)?;
        fs::write(&cpl_csv, cpl_content)
            .map_err(|e| format!("failed to write CPL '{}': {e}", cpl_csv.display()))?;
        emit_gbrjob(board, &cu_layers, &gbrjob)?;

        if cfg.drill_map {
            let path = out_dir.join(format!("{slug}-drl_map.svg"));
            let svg =
                render_drill_map_svg_with_sections(board, &drill_sections, DEFAULT_SVG_MARGIN_MM);
            fs::write(&path, svg)
                .map_err(|e| format!("failed to write '{}': {e}", path.display()))?;
            drill_map_svg = Some(path);
        }
        if cfg.drill_report {
            let path = out_dir.join(format!("{slug}-drl.rpt"));
            let rpt = format_drill_report(board, &cu_layers, &drill_sections);
            fs::write(&path, rpt)
                .map_err(|e| format!("failed to write '{}': {e}", path.display()))?;
            drill_report = Some(path);
        }

        for h in handles {
            h.join().expect("fab export worker panicked")?;
        }
        Ok(())
    })?;

    let mut gerber_files = Vec::with_capacity(cu_paths.len() + 7 + usize::from(has_vscore));
    gerber_files.extend(cu_paths);
    for (_, mask_p, paste_p, silk_p, _) in side_files {
        gerber_files.extend([mask_p, paste_p, silk_p]);
    }
    gerber_files.push(edge_path);
    if let Some(vp) = vscore_path {
        gerber_files.push(vp);
    }
    let assembly_svgs = assembly_jobs.into_iter().map(|(_, p)| p).collect();

    let zip_file = if cfg.zip {
        let zp = out_dir.join(format!("{slug}-gerbers.zip"));
        let mut to_pack: Vec<&Path> = Vec::with_capacity(
            gerber_files.len() + drill_files.len() + 1 + usize::from(ipc356_file.is_some()),
        );
        for p in &gerber_files {
            to_pack.push(p.as_path());
        }
        for p in &drill_files {
            to_pack.push(p.as_path());
        }
        to_pack.push(gbrjob.as_path());
        if let Some(ref ip) = ipc356_file {
            to_pack.push(ip.as_path());
        }
        write_zip_from_paths(&zp, &to_pack)?;
        Some(zp)
    } else {
        None
    };

    Ok(FabManifest {
        gerber_files,
        drill_files,
        bom_csv,
        cpl_csv,
        gbrjob,
        assembly_svgs,
        drill_map_svg,
        drill_report,
        step_file,
        ipc356_file,
        ipc2581_file,
        zip_file,
    })
}
