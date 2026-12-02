use std::collections::{BTreeMap, BTreeSet, HashSet};
use std::fmt::Write as _;
use std::fs;
use std::path::Path;

use crate::erc::{net_def_pin_index, resolve_pad_net};
use crate::fab_gerber::{pad_anchor_world, pad_world_rotation_deg};
use crate::geom::pad_world_layers;
use crate::ir::{BBoxNm, BoardIr, Nm, PadDef, PadKind, PadShape, Side, nm_to_mm};
use crate::shapes::transform_pad_local_pt;

const IPC356_MAX_COORD_UM: i64 = 999_999;

fn sanitize_ascii_field(raw: &str, max_len: usize) -> String {
    let mut out = String::new();
    for ch in raw.chars() {
        out.push(if ch.is_ascii_graphic() { ch } else { '_' });
        if out.len() >= max_len {
            break;
        }
    }
    out
}

fn sanitize_p_net_text(raw: &str) -> String {
    raw.chars()
        .map(|ch| if (' '..='~').contains(&ch) { ch } else { '_' })
        .collect()
}

fn nm_to_um_rounded(v: Nm) -> i64 {
    (v as f64 / 1_000.0).round() as i64
}

fn fmt_signed_um(axis: char, val_um: i64) -> Result<String, String> {
    if !(-IPC356_MAX_COORD_UM..=IPC356_MAX_COORD_UM).contains(&val_um) {
        return Err(format!(
            "IPC-D-356A coordinate {axis}={val_um} um exceeds +-999999 um range"
        ));
    }
    let sign = if val_um < 0 { '-' } else { '+' };
    Ok(format!("{axis}{sign}{:06}", val_um.abs()))
}

fn pad_ipc_extents_um(pad: &PadDef) -> (i64, i64) {
    match &pad.shape {
        PadShape::Circle { diameter } => (nm_to_um_rounded(*diameter).clamp(0, 9999), 0),
        PadShape::Rect { width, height }
        | PadShape::RoundRect { width, height, .. }
        | PadShape::Oval { width, height } => (
            nm_to_um_rounded(*width).clamp(0, 9999),
            nm_to_um_rounded(*height).clamp(0, 9999),
        ),
        PadShape::Poly { verts } => {
            let bb = BBoxNm::from_pts(verts);
            (
                nm_to_um_rounded(bb.width().max(1)).clamp(0, 9999),
                nm_to_um_rounded(bb.height().max(1)).clamp(0, 9999),
            )
        }
    }
}

fn mask_code_from_sides(open_top: bool, open_bot: bool) -> &'static str {
    match (open_top, open_bot) {
        (true, true) => "S0",
        (false, true) => "S1",
        (true, false) => "S2",
        (false, false) => "S3",
    }
}

struct FeatureRecord<'a> {
    rec_type: &'static str,
    raw_net: Option<&'a str>,
    net_token: String,
    refdes: String,
    pin: String,
    midpoint: char,
    drilled: Option<(i64, char)>,
    access: &'static str,
    x_um: i64,
    y_um: i64,
    w_um: i64,
    h_um: i64,
    rot_deg: i64,
    mask: &'static str,
    layer_span: Option<(usize, usize)>,
    slot_comment: Option<String>,
}

/// Renders an IPC-D-356A bare-board test netlist for `board`.
pub fn render_ipc356(board: &BoardIr) -> Result<String, String> {
    let cu_layers = board.copper_layer_names();
    let top_cu = board
        .layers
        .iter()
        .find(|l| l.side == Some(Side::Top))
        .map(|l| l.name.as_str())
        .or_else(|| cu_layers.first().map(String::as_str));
    let bot_cu = board
        .layers
        .iter()
        .find(|l| l.side == Some(Side::Bottom))
        .map(|l| l.name.as_str())
        .or_else(|| {
            (cu_layers.len() > 1)
                .then(|| cu_layers.last().map(String::as_str))
                .flatten()
        });
    let tht_access = match (top_cu.is_some(), bot_cu.is_some()) {
        (true, false) => "A01",
        (false, true) => "A02",
        _ => "A00",
    };

    let pin_index = net_def_pin_index(board);
    let mut records = Vec::new();
    for pl in &board.placements {
        let Some(fp) = board.footprints.get(&pl.footprint) else {
            continue;
        };
        let refdes = sanitize_ascii_field(&pl.refdes, 6);
        for pad in &fp.pads {
            let world_pos = match &pad.shape {
                PadShape::Poly { verts } => {
                    transform_pad_local_pt(BBoxNm::from_pts(verts).center(), pad, pl)
                }
                _ => pad_anchor_world(pad, pl),
            };
            let x_um = nm_to_um_rounded(world_pos.x);
            let y_um = nm_to_um_rounded(world_pos.y);
            let (w_um, h_um) = pad_ipc_extents_um(pad);
            let rot_deg = (pad_world_rotation_deg(pad, pl).round() as i64).rem_euclid(360);
            let layers = pad_world_layers(pad, pl.side, &cu_layers);
            let has_f_mask = layers.iter().any(|l| l == "F.Mask");
            let has_b_mask = layers.iter().any(|l| l == "B.Mask");
            let raw_net = resolve_pad_net(pl, pad, &pin_index);
            let pin = sanitize_ascii_field(&pad.name, 4);

            match pad.kind {
                PadKind::Smd => {
                    let on_f = top_cu.is_some_and(|t| layers.iter().any(|l| l == t))
                        || layers.iter().any(|l| l == "F.Cu");
                    let on_b = bot_cu.is_some_and(|b| layers.iter().any(|l| l == b))
                        || layers.iter().any(|l| l == "B.Cu");
                    if !on_f && !on_b {
                        continue;
                    }
                    let access = match (on_f, on_b) {
                        (true, false) => "A01",
                        (false, true) => "A02",
                        _ => tht_access,
                    };
                    let open = if on_b && !on_f {
                        has_b_mask
                    } else if on_f && !on_b {
                        has_f_mask
                    } else {
                        has_f_mask || has_b_mask
                    };
                    records.push(FeatureRecord {
                        rec_type: "327",
                        raw_net,
                        net_token: String::new(),
                        refdes: refdes.clone(),
                        pin,
                        midpoint: ' ',
                        drilled: None,
                        access,
                        x_um,
                        y_um,
                        w_um,
                        h_um,
                        rot_deg,
                        mask: if open { "S0" } else { "S3" },
                        layer_span: None,
                        slot_comment: None,
                    });
                }
                PadKind::Tht | PadKind::Npth => {
                    let is_npth = pad.kind == PadKind::Npth;
                    let slot = pad.effective_drill_size();
                    let drill_um = slot
                        .map(|[sw, sh]| nm_to_um_rounded(sw.min(sh)).clamp(1, 9999))
                        .unwrap_or(0);
                    let slot_comment = slot.and_then(|[sw, sh]| {
                        (sw != sh).then(|| {
                            format!(
                                "C  SLOT {refdes}-{pin} X={:.3}mm Y={:.3}mm R={rot_deg:03}",
                                nm_to_mm(sw),
                                nm_to_mm(sh)
                            )
                        })
                    });
                    let plating = if is_npth { 'U' } else { 'P' };
                    records.push(FeatureRecord {
                        rec_type: if is_npth { "367" } else { "317" },
                        raw_net: if is_npth { None } else { raw_net },
                        net_token: String::new(),
                        refdes: refdes.clone(),
                        pin,
                        midpoint: ' ',
                        drilled: (drill_um > 0).then_some((drill_um, plating)),
                        access: if is_npth { "A00" } else { tht_access },
                        x_um,
                        y_um,
                        w_um,
                        h_um,
                        rot_deg,
                        mask: mask_code_from_sides(has_f_mask, has_b_mask),
                        layer_span: None,
                        slot_comment,
                    });
                }
            }
        }
    }

    for via in &board.vias {
        if via.drill <= 0 {
            continue;
        }
        let x_um = nm_to_um_rounded(via.pos.x);
        let y_um = nm_to_um_rounded(via.pos.y);
        let drill_um = nm_to_um_rounded(via.drill).clamp(1, 9999);
        let pad_um = nm_to_um_rounded(via.diameter).clamp(0, 9999);
        let is_tht = via.is_through_hole(&cu_layers, &board.layers);
        let touches_top = top_cu.is_some_and(|l| via.touches_layer(l, &board.layers));
        let touches_bot = bot_cu.is_some_and(|l| via.touches_layer(l, &board.layers));
        let access = if is_tht {
            tht_access
        } else {
            match (touches_top, touches_bot) {
                (true, false) => "A01",
                (false, true) => "A02",
                (true, true) => "A00",
                (false, false) => "   ",
            }
        };
        let mask = if via.tented || (!is_tht && !touches_top && !touches_bot) {
            "S3"
        } else {
            mask_code_from_sides(touches_top, touches_bot)
        };
        let layer_span = if is_tht {
            None
        } else {
            let (l0, l1) = via.span_layer_pair(&cu_layers, &board.layers);
            let i0 = cu_layers.iter().position(|l| l == &l0).map(|i| i + 1);
            let i1 = cu_layers.iter().position(|l| l == &l1).map(|i| i + 1);
            i0.zip(i1)
        };
        records.push(FeatureRecord {
            rec_type: if is_tht { "317" } else { "307" },
            raw_net: (!via.net.is_empty()).then_some(via.net.as_str()),
            net_token: String::new(),
            refdes: "VIA".into(),
            pin: String::new(),
            midpoint: 'M',
            drilled: Some((drill_um, 'P')),
            access,
            x_um,
            y_um,
            w_um: pad_um,
            h_um: 0,
            rot_deg: 0,
            mask,
            layer_span,
            slot_comment: None,
        });
    }

    let distinct_nets: BTreeSet<&str> = records.iter().filter_map(|r| r.raw_net).collect();
    let mut net_tokens: BTreeMap<&str, String> = BTreeMap::new();
    let mut used_tokens: HashSet<String> = HashSet::new();
    let mut need_alias: Vec<&str> = Vec::new();
    for raw in distinct_nets {
        if (1..=14).contains(&raw.len())
            && raw != "N/C"
            && raw.bytes().all(|b| b.is_ascii_graphic())
        {
            used_tokens.insert(raw.to_string());
            net_tokens.insert(raw, raw.to_string());
        } else {
            need_alias.push(raw);
        }
    }
    let mut aliases: Vec<(String, &str)> = Vec::with_capacity(need_alias.len());
    let mut alias_idx = 1usize;
    for raw in need_alias {
        let mut alias = format!("NNAME{alias_idx:05}");
        while used_tokens.contains(&alias) {
            alias_idx += 1;
            alias = format!("NNAME{alias_idx:05}");
        }
        alias_idx += 1;
        used_tokens.insert(alias.clone());
        aliases.push((alias.clone(), raw));
        net_tokens.insert(raw, alias);
    }

    for r in &mut records {
        r.net_token = r
            .raw_net
            .and_then(|n| net_tokens.get(n))
            .cloned()
            .unwrap_or_else(|| "N/C".to_string());
    }
    records.sort_by(|a, b| {
        (&a.net_token, a.rec_type, &a.refdes, &a.pin, a.x_um, a.y_um).cmp(&(
            &b.net_token,
            b.rec_type,
            &b.refdes,
            &b.pin,
            b.x_um,
            b.y_um,
        ))
    });

    let mut out = String::new();
    out.push_str("C  IPC-D-356A Bare Board Test Netlist\n");
    let _ = writeln!(
        out,
        "C  Generated by boardc {} for {}",
        env!("CARGO_PKG_VERSION"),
        sanitize_ascii_field(&board.name, 48)
    );
    let _ = writeln!(out, "P  JOB {}", sanitize_ascii_field(&board.name, 48));
    out.push_str("P  CODE 00\n");
    out.push_str("P  UNITS CUST 1\n");
    for (alias, raw) in &aliases {
        let full = sanitize_p_net_text(raw);
        let prefix = format!("P  {alias} ");
        let first_cap = 80 - prefix.len();
        if full.len() <= first_cap {
            let _ = writeln!(out, "{prefix}{full}");
        } else {
            let _ = writeln!(out, "{prefix}{}", &full[..first_cap]);
            let mut pos = first_cap;
            while pos < full.len() {
                let end = (pos + 77).min(full.len());
                let _ = writeln!(out, "0  {}", &full[pos..end]);
                pos = end;
            }
        }
    }

    for r in &records {
        if let Some(ref c) = r.slot_comment {
            let _ = writeln!(out, "{c}");
        }
        let pin_sep = if r.refdes == "VIA" && r.pin.is_empty() {
            ' '
        } else {
            '-'
        };
        let (drill_flag, drill_str, plate_ch) = match r.drilled {
            Some((d, p)) => ('D', format!("{d:04}"), p),
            None => (' ', "    ".into(), ' '),
        };
        let x_str = fmt_signed_um('X', r.x_um)?;
        let y_str = fmt_signed_um('Y', r.y_um)?;
        let _ = write!(
            out,
            "{}{:<14}   {:<6}{pin_sep}{:<4}{}{drill_flag}{drill_str}{plate_ch}{}{x_str}{y_str}X{:04}Y{:04}R{:03} {}",
            r.rec_type,
            r.net_token,
            r.refdes,
            r.pin,
            r.midpoint,
            r.access,
            r.w_um,
            r.h_um,
            r.rot_deg,
            r.mask,
        );
        if let Some((l0, l1)) = r.layer_span {
            let _ = write!(out, "L{l0:02}L{l1:02}");
        }
        out.push('\n');
    }
    out.push_str("999\n");
    Ok(out)
}

/// Writes an IPC-D-356A bare-board test netlist for `board` to `out_path`.
pub fn export_ipc356(board: &BoardIr, out_path: &Path) -> Result<(), String> {
    let text = render_ipc356(board)?;
    fs::write(out_path, text)
        .map_err(|e| format!("failed to write IPC-D-356A '{}': {e}", out_path.display()))
}
