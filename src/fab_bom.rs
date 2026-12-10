use std::collections::{BTreeMap, HashMap};
use std::fmt::Write as _;
use std::fs;
use std::path::Path;

use crate::fab::FabOptions;
use crate::geom::local_to_board_checked;
use crate::ir::{
    AssemblyPreset, BBoxNm, BoardIr, BomColumnSpec, BomField, CplColumnSpec, CplField, FabConfig,
    FootprintDef, Nm, PadKind, PadShape, Placement, Pt, Side, nm_to_mm,
};
use crate::shapes::fp_pads_local_bbox;
use crate::spec_validate::validate_cpl_offset_nm;

const NM_PER_MIL: f64 = 25_400.0;

fn write_csv_cell(out: &mut String, field: &str) {
    if !field.contains([',', '"', '\n', '\r']) {
        out.push_str(field);
        return;
    }
    out.push('"');
    for ch in field.chars() {
        if ch == '"' {
            out.push_str("\"\"");
        } else {
            out.push(ch);
        }
    }
    out.push('"');
}

fn write_csv_header<'a>(out: &mut String, headers: impl IntoIterator<Item = &'a str>) {
    for (i, h) in headers.into_iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        write_csv_cell(out, h);
    }
    out.push('\n');
}

fn bom_col(header: &str, field: BomField) -> BomColumnSpec {
    BomColumnSpec {
        header: header.into(),
        field,
    }
}

fn cpl_col(header: &str, field: CplField) -> CplColumnSpec {
    CplColumnSpec {
        header: header.into(),
        field,
    }
}

fn preset_bom_columns(preset: AssemblyPreset) -> Vec<BomColumnSpec> {
    match preset {
        AssemblyPreset::Jlcpcb => vec![
            bom_col("Comment", BomField::Comment),
            bom_col("Designator", BomField::Designator),
            bom_col("Footprint", BomField::Footprint),
            bom_col("LCSC Part #", BomField::Lcsc),
            bom_col("MPN", BomField::Mpn),
            bom_col("Qty", BomField::Qty),
        ],
        AssemblyPreset::Pcbway => vec![
            bom_col("Item #", BomField::Item),
            bom_col("Designator", BomField::Designator),
            bom_col("Qty", BomField::Qty),
            bom_col("Mfg Part #", BomField::Mpn),
            bom_col("Description / Value", BomField::Value),
            bom_col("Package/Footprint", BomField::Footprint),
            bom_col("Type", BomField::MountType),
            bom_col("LCSC Part #", BomField::Lcsc),
        ],
        AssemblyPreset::Macrofab => vec![
            bom_col("Designator", BomField::Designator),
            bom_col("MPN", BomField::Mpn),
            bom_col("Value", BomField::Value),
            bom_col("Footprint", BomField::Footprint),
            bom_col("Qty", BomField::Qty),
            bom_col("Populate", BomField::Populate),
        ],
        AssemblyPreset::Ipc => vec![
            bom_col("Item", BomField::Item),
            bom_col("Designator", BomField::Designator),
            bom_col("Qty", BomField::Qty),
            bom_col("Value", BomField::Value),
            bom_col("Footprint", BomField::Footprint),
            bom_col("MPN", BomField::Mpn),
            bom_col("MountType", BomField::MountType),
            bom_col("DNP", BomField::Dnp),
        ],
    }
}

fn preset_cpl_columns(preset: AssemblyPreset) -> Vec<CplColumnSpec> {
    match preset {
        AssemblyPreset::Jlcpcb => vec![
            cpl_col("Designator", CplField::Designator),
            cpl_col("Mid X", CplField::XMm),
            cpl_col("Mid Y", CplField::YMm),
            cpl_col("Layer", CplField::Layer),
            cpl_col("Rotation", CplField::Rotation),
        ],
        AssemblyPreset::Pcbway => vec![
            cpl_col("Designator", CplField::Designator),
            cpl_col("Footprint", CplField::Footprint),
            cpl_col("Mid X(mm)", CplField::XMm),
            cpl_col("Mid Y(mm)", CplField::YMm),
            cpl_col("Layer", CplField::LayerShort),
            cpl_col("Rotation", CplField::Rotation),
            cpl_col("Comment", CplField::Value),
        ],
        AssemblyPreset::Macrofab => vec![
            cpl_col("Designator", CplField::Designator),
            cpl_col("X-Loc", CplField::XMil),
            cpl_col("Y-Loc", CplField::YMil),
            cpl_col("Rotation", CplField::Rotation),
            cpl_col("Side", CplField::Layer),
            cpl_col("Type", CplField::MountTypeShort),
            cpl_col("X-Size", CplField::WidthMil),
            cpl_col("Y-Size", CplField::HeightMil),
            cpl_col("Value", CplField::Value),
            cpl_col("Footprint", CplField::Footprint),
            cpl_col("Populate", CplField::Populate),
            cpl_col("MPN", CplField::Mpn),
        ],
        AssemblyPreset::Ipc => vec![
            cpl_col("Designator", CplField::Designator),
            cpl_col("Value", CplField::Value),
            cpl_col("Footprint", CplField::Footprint),
            cpl_col("PosX", CplField::XMm),
            cpl_col("PosY", CplField::YMm),
            cpl_col("Rotation", CplField::Rotation),
            cpl_col("Side", CplField::SideLower),
        ],
    }
}

pub(crate) fn resolve_fab_config(board: &BoardIr, cfg: &FabOptions) -> FabConfig {
    let bom_columns = match cfg.bom_columns.as_deref() {
        Some(cols) if !cols.is_empty() => cols.to_vec(),
        _ => match cfg.bom_preset {
            Some(p) => preset_bom_columns(p),
            None if !board.fab.bom_columns.is_empty() => board.fab.bom_columns.clone(),
            None => preset_bom_columns(board.fab.bom_preset),
        },
    };
    let cpl_columns = match cfg.cpl_columns.as_deref() {
        Some(cols) if !cols.is_empty() => cols.to_vec(),
        _ => match cfg.cpl_preset {
            Some(p) => preset_cpl_columns(p),
            None if !board.fab.cpl_columns.is_empty() => board.fab.cpl_columns.clone(),
            None => preset_cpl_columns(board.fab.cpl_preset),
        },
    };
    FabConfig {
        auto_refdes: cfg.auto_refdes.unwrap_or(board.fab.auto_refdes),
        refdes_stroke_nm: cfg.refdes_stroke_nm.unwrap_or(board.fab.refdes_stroke_nm),
        bom_preset: cfg.bom_preset.unwrap_or(board.fab.bom_preset),
        cpl_preset: cfg.cpl_preset.unwrap_or(board.fab.cpl_preset),
        bom_columns,
        cpl_columns,
        bom_include_dnp: cfg.bom_include_dnp.unwrap_or(board.fab.bom_include_dnp),
        cpl_include_dnp: cfg.cpl_include_dnp.unwrap_or(board.fab.cpl_include_dnp),
        cpl_preset_offsets: cfg
            .cpl_preset_offsets
            .unwrap_or(board.fab.cpl_preset_offsets),
    }
}

fn mount_type_label(board: &BoardIr, fp_name: &str, tht_label: &'static str) -> &'static str {
    let Some(fp) = board.footprints.get(fp_name) else {
        return "SMD";
    };
    let mut has_smd = false;
    let mut has_tht = false;
    for pad in &fp.pads {
        match pad.kind {
            PadKind::Smd => has_smd = true,
            PadKind::Tht => has_tht = true,
            PadKind::Npth => {}
        }
    }
    match (has_smd, has_tht) {
        (true, true) => "Mixed",
        (false, true) => tht_label,
        _ => "SMD",
    }
}

pub(crate) fn footprint_mount_type(board: &BoardIr, fp_name: &str) -> &'static str {
    mount_type_label(board, fp_name, "Through-Hole")
}

fn footprint_local_size_nm(board: &BoardIr, fp_name: &str) -> (Nm, Nm) {
    let Some(fp) = board.footprints.get(fp_name) else {
        return (0, 0);
    };
    let pads_bb = fp_pads_local_bbox(fp);
    let cy_bb = (!fp.courtyard.is_empty()).then(|| BBoxNm::from_pts(&fp.courtyard));
    let bb = match (pads_bb, cy_bb) {
        (Some(a), Some(b)) => a.union(b),
        (a, b) => a.or(b).unwrap_or(BBoxNm::new(0, 0, 0, 0)),
    };
    (bb.width(), bb.height())
}

pub(crate) fn placement_comment(pl: &Placement) -> &str {
    if pl.value.trim().is_empty() {
        &pl.footprint
    } else {
        &pl.value
    }
}

#[derive(PartialEq, Eq, PartialOrd, Ord)]
struct BomGroupKey<'a> {
    comment: &'a str,
    footprint: &'a str,
    lcsc: &'a str,
    mpn: &'a str,
    value: &'a str,
    dnp: bool,
    side: &'static str,
    mount_type: &'static str,
    subcircuit: &'a str,
}

fn render_bom_csv_with(board: &BoardIr, cols: &[BomColumnSpec], include_dnp: bool) -> String {
    let has_comment = cols.iter().any(|c| c.field == BomField::Comment);
    let has_value = cols.iter().any(|c| c.field == BomField::Value);
    let has_side = cols.iter().any(|c| c.field == BomField::Side);
    let has_mount = cols.iter().any(|c| c.field == BomField::MountType);
    let has_subcircuit = cols.iter().any(|c| c.field == BomField::Subcircuit);

    let mut groups: BTreeMap<BomGroupKey<'_>, Vec<&str>> = BTreeMap::new();
    for pl in &board.placements {
        if pl.exclude_from_bom || (!include_dnp && pl.dnp) {
            continue;
        }
        let comment = if has_comment || !has_value {
            placement_comment(pl)
        } else {
            ""
        };
        let value = if has_value { pl.value.as_str() } else { "" };
        let side = if has_side {
            match pl.side {
                Side::Top => "Top",
                Side::Bottom => "Bottom",
            }
        } else {
            ""
        };
        let mount_type = if has_mount {
            footprint_mount_type(board, &pl.footprint)
        } else {
            ""
        };
        let subcircuit = if has_subcircuit {
            pl.subcircuit.as_deref().unwrap_or("")
        } else {
            ""
        };
        let key = BomGroupKey {
            comment,
            footprint: &pl.footprint,
            lcsc: pl.lcsc.as_deref().unwrap_or(""),
            mpn: pl.mpn.as_deref().unwrap_or(""),
            value,
            dnp: pl.dnp,
            side,
            mount_type,
            subcircuit,
        };
        groups.entry(key).or_default().push(&pl.refdes);
    }

    let mut out = String::new();
    write_csv_header(&mut out, cols.iter().map(|c| c.header.trim()));

    let mut joined = String::new();
    for (idx, (k, mut refs)) in groups.into_iter().enumerate() {
        refs.sort_unstable();
        joined.clear();
        for (ri, r) in refs.iter().enumerate() {
            if ri > 0 {
                joined.push(',');
            }
            joined.push_str(r);
        }
        for (i, col) in cols.iter().enumerate() {
            if i > 0 {
                out.push(',');
            }
            match col.field {
                BomField::Item => {
                    let _ = write!(out, "{}", idx + 1);
                }
                BomField::Designator => write_csv_cell(&mut out, &joined),
                BomField::Qty => {
                    let _ = write!(out, "{}", refs.len());
                }
                BomField::Value => write_csv_cell(&mut out, k.value),
                BomField::Comment => write_csv_cell(&mut out, k.comment),
                BomField::Footprint => write_csv_cell(&mut out, k.footprint),
                BomField::Mpn => write_csv_cell(&mut out, k.mpn),
                BomField::Lcsc => write_csv_cell(&mut out, k.lcsc),
                BomField::MountType => write_csv_cell(&mut out, k.mount_type),
                BomField::Side => write_csv_cell(&mut out, k.side),
                BomField::Dnp => out.push_str(if k.dnp { "yes" } else { "no" }),
                BomField::Populate => out.push_str(if k.dnp { "0" } else { "1" }),
                BomField::Subcircuit => write_csv_cell(&mut out, k.subcircuit),
            }
        }
        out.push('\n');
    }
    out
}

pub(crate) fn emit_bom_csv_with(
    board: &BoardIr,
    path: &Path,
    cols: &[BomColumnSpec],
    include_dnp: bool,
) -> Result<(), String> {
    let out = render_bom_csv_with(board, cols, include_dnp);
    fs::write(path, out).map_err(|e| format!("failed to write BOM '{}': {e}", path.display()))
}

fn is_boardc_sot23_3(fp: &FootprintDef) -> bool {
    if fp.pads.len() != 3 {
        return false;
    }
    let expected_shape = PadShape::RoundRect {
        width: 800_000,
        height: 1_000_000,
        corner_radius: 75_000,
    };
    let mut seen = 0u8;
    for pad in &fp.pads {
        if pad.kind != PadKind::Smd || pad.rot_deg != 0.0 || pad.shape != expected_shape {
            return false;
        }
        seen |= match (pad.name.as_str(), pad.pos.x, pad.pos.y) {
            ("1", -950_000, -1_100_000) => 0b001,
            ("2", 950_000, -1_100_000) => 0b010,
            ("3", 0, 1_100_000) => 0b100,
            _ => return false,
        };
    }
    seen == 0b111
}

pub(crate) fn placement_cpl_pos_nm(board: &BoardIr, pl: &Placement) -> Result<Pt, String> {
    if !pl.rot_deg.is_finite() {
        return Err(format!("placement '{}' has non-finite rotation", pl.refdes));
    }
    let offset = board.effective_placement_cpl_offset_nm(pl);
    if offset == Pt::default() {
        return Ok(pl.pos);
    }
    let owner = format!("placement '{}'", pl.refdes);
    validate_cpl_offset_nm(&owner, "cpl_offset_nm", offset)?;
    local_to_board_checked(offset, pl.pos.x, pl.pos.y, pl.rot_deg, pl.side)
        .ok_or_else(|| format!("{owner} CPL position overflows i64"))
}

pub(crate) fn placement_cpl_rotation_deg(pl: &Placement, preset_offset_deg: f64) -> f64 {
    let base_rot = match pl.side {
        Side::Top => pl.rot_deg,
        Side::Bottom => (180.0 - pl.rot_deg).rem_euclid(360.0),
    };
    (base_rot + preset_offset_deg + pl.cpl_rotation_offset_deg).rem_euclid(360.0)
}

pub(crate) fn render_cpl_csv_with(board: &BoardIr, fab: &FabConfig) -> Result<String, String> {
    let cols = &fab.cpl_columns;
    let mut active: Vec<&Placement> = board
        .placements
        .iter()
        .filter(|p| !p.exclude_from_pos && (fab.cpl_include_dnp || !p.dnp))
        .collect();
    active.sort_by(|a, b| a.refdes.cmp(&b.refdes));

    let apply_jlcpcb_offsets = fab.cpl_preset_offsets && fab.cpl_preset == AssemblyPreset::Jlcpcb;
    let needs_size = cols.iter().any(|c| {
        matches!(
            c.field,
            CplField::WidthMm | CplField::HeightMm | CplField::WidthMil | CplField::HeightMil
        )
    });
    let mut size_cache: HashMap<&str, (Nm, Nm)> = HashMap::new();

    let mut out = String::new();
    write_csv_header(&mut out, cols.iter().map(|c| c.header.trim()));

    for pl in active {
        if !pl.rot_deg.is_finite() || !pl.cpl_rotation_offset_deg.is_finite() {
            return Err(format!(
                "placement '{}' has non-finite rotation or CPL offset",
                pl.refdes
            ));
        }
        let preset_offset = if apply_jlcpcb_offsets
            && board
                .footprints
                .get(&pl.footprint)
                .is_some_and(is_boardc_sot23_3)
        {
            270.0
        } else {
            0.0
        };
        let cpl_pos = placement_cpl_pos_nm(board, pl)?;
        let rot = placement_cpl_rotation_deg(pl, preset_offset);
        let (w_nm, h_nm) = if needs_size {
            *size_cache
                .entry(pl.footprint.as_str())
                .or_insert_with(|| footprint_local_size_nm(board, &pl.footprint))
        } else {
            (0, 0)
        };
        for (i, col) in cols.iter().enumerate() {
            if i > 0 {
                out.push(',');
            }
            match col.field {
                CplField::Designator => write_csv_cell(&mut out, &pl.refdes),
                CplField::Value => write_csv_cell(&mut out, &pl.value),
                CplField::Footprint => write_csv_cell(&mut out, &pl.footprint),
                CplField::Mpn => write_csv_cell(&mut out, pl.mpn.as_deref().unwrap_or("")),
                CplField::Lcsc => write_csv_cell(&mut out, pl.lcsc.as_deref().unwrap_or("")),
                CplField::XMm => {
                    let _ = write!(out, "{:.4}", nm_to_mm(cpl_pos.x));
                }
                CplField::YMm => {
                    let _ = write!(out, "{:.4}", nm_to_mm(cpl_pos.y));
                }
                CplField::XMil => {
                    let _ = write!(out, "{:.2}", cpl_pos.x as f64 / NM_PER_MIL);
                }
                CplField::YMil => {
                    let _ = write!(out, "{:.2}", cpl_pos.y as f64 / NM_PER_MIL);
                }
                CplField::Layer => out.push_str(match pl.side {
                    Side::Top => "Top",
                    Side::Bottom => "Bottom",
                }),
                CplField::LayerShort => out.push_str(match pl.side {
                    Side::Top => "T",
                    Side::Bottom => "B",
                }),
                CplField::SideLower => out.push_str(match pl.side {
                    Side::Top => "top",
                    Side::Bottom => "bottom",
                }),
                CplField::Rotation => {
                    let _ = write!(out, "{rot:.2}");
                }
                CplField::MountType => {
                    write_csv_cell(&mut out, footprint_mount_type(board, &pl.footprint));
                }
                CplField::MountTypeShort => {
                    write_csv_cell(&mut out, mount_type_label(board, &pl.footprint, "PTH"));
                }
                CplField::WidthMm => {
                    let _ = write!(out, "{:.4}", nm_to_mm(w_nm));
                }
                CplField::HeightMm => {
                    let _ = write!(out, "{:.4}", nm_to_mm(h_nm));
                }
                CplField::WidthMil => {
                    let _ = write!(out, "{:.2}", w_nm as f64 / NM_PER_MIL);
                }
                CplField::HeightMil => {
                    let _ = write!(out, "{:.2}", h_nm as f64 / NM_PER_MIL);
                }
                CplField::Populate => out.push_str(if pl.dnp { "0" } else { "1" }),
            }
        }
        out.push('\n');
    }
    Ok(out)
}
