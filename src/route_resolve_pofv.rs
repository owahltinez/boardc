use std::collections::HashSet;

use crate::drc::ViolationKind;
use crate::drc_scene::PadItem;
use crate::drc_voltage::VoltageCtx;
use crate::geom::{closest_pt_on_segment, point_to_segment_dist};
use crate::ir::{BoardIr, Nm, PadKind, Pt, Track, Via, same_named_net};
use crate::shapes::{
    PofvFit, check_pofv_fit, max_inscribed_radius, pofv_fit_for_clearance, shape_edge_clearance,
    shape_medial_segment,
};

pub(crate) enum ConflictTarget<'a> {
    Track {
        tr: &'a Track,
        is_drill_to_copper: bool,
    },
    Via {
        via: &'a Via,
        kind: ViolationKind,
    },
}

pub(crate) fn find_host_smd_pad<'a>(
    board: &BoardIr,
    pads: &'a [PadItem],
    via_idx: usize,
    preferred_label: Option<&str>,
) -> Option<&'a PadItem> {
    let via = board.vias.get(via_idx)?;
    let via_r = via.diameter / 2;
    let matches_via = |pad: &&PadItem| {
        pad.kind == PadKind::Smd
            && same_named_net(&pad.net, &via.net)
            && pad.layers.iter().any(|l| {
                via.touches_layer(l, &board.layers)
                    && (pad.shape.contains_pt(via.pos)
                        || pad.shape.dist_to_circle(via.pos, via_r) <= 1.0
                        || pad
                            .external_smd_mask_dam(
                                l,
                                via.pos,
                                via.diameter,
                                via.drill,
                                via.tented,
                                &board.rules,
                            )
                            .is_some())
            })
    };
    if let Some(lbl) = preferred_label
        && let Some(pad) = pads.iter().find(|p| p.label == lbl && matches_via(p))
    {
        return Some(pad);
    }
    pads.iter().find(matches_via)
}

fn pad_via_nsmd_margin(board: &BoardIr, pad: &PadItem, via: &Via) -> Option<Nm> {
    pad.layers
        .iter()
        .filter(|l| via.touches_layer(l, &board.layers))
        .filter_map(|l| pad.effective_nsmd_margin(l, board.rules.mask_expansion_nm))
        .max()
}

/// Generates interior contained POFV positions inside `pad` to fix breakout or overhang.
pub(crate) fn generate_pofv_containment_candidates(
    board: &BoardIr,
    pad: &PadItem,
    via_idx: usize,
    grid_step_nm: Nm,
) -> Vec<Pt> {
    let via = &board.vias[via_idx];
    let orig = via.pos;
    let eff_margin = pad_via_nsmd_margin(board, pad, via);
    if pofv_fit_for_clearance(
        max_inscribed_radius(&pad.shape),
        via.diameter,
        via.drill,
        eff_margin,
    ) != PofvFit::Contained
    {
        return Vec::new();
    }
    let mut seen: HashSet<Pt> = HashSet::new();
    let mut ranked: Vec<(u8, f64, Pt)> = Vec::new();
    let mut push_cand = |p: Pt| {
        if p == orig || !seen.insert(p) {
            return;
        }
        if check_pofv_fit(&pad.shape, p, via.diameter, via.drill, eff_margin) != PofvFit::Contained
        {
            return;
        }
        let not_center = u8::from(p != pad.center);
        ranked.push((not_center, p.dist(orig), p));
    };

    push_cand(pad.center);
    if let Some((ma, mb)) = shape_medial_segment(&pad.shape) {
        push_cand(closest_pt_on_segment(orig, ma, mb));
        let len = ma.dist(mb);
        let step = (grid_step_nm / 2).clamp(10_000, 25_000) as f64;
        if len > 1.0 {
            let n = (len / step).ceil().min(32.0) as usize;
            for i in 1..n {
                let t = i as f64 / n as f64;
                push_cand(Pt::new(
                    ma.x + ((mb.x - ma.x) as f64 * t).round() as Nm,
                    ma.y + ((mb.y - ma.y) as f64 * t).round() as Nm,
                ));
            }
        }
    }
    let bb = pad.shape.bbox();
    let step = (grid_step_nm / 2)
        .clamp(10_000, 50_000)
        .max(bb.width().max(bb.height()) / 16)
        .max(1);
    let mut y = (bb.min_y / step) * step;
    while y <= bb.max_y {
        let mut x = (bb.min_x / step) * step;
        while x <= bb.max_x {
            push_cand(Pt::new(x, y));
            x += step;
        }
        y += step;
    }
    ranked.sort_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.total_cmp(&b.1)));
    ranked.into_iter().take(24).map(|(_, _, p)| p).collect()
}

fn conflict_geometry(
    board: &BoardIr,
    cu_layers: &[String],
    voltage: Option<&VoltageCtx<'_>>,
    via: &Via,
    target: Option<&ConflictTarget<'_>>,
) -> Option<(Pt, f64)> {
    let via_r = via.diameter / 2;
    let drill_r = via.drill / 2;
    let hole_clr = board.rules.effective_hole_clearance_nm();
    match target? {
        ConflictTarget::Track {
            tr,
            is_drill_to_copper,
        } => {
            let cp = closest_pt_on_segment(via.pos, tr.a, tr.b);
            let req = if *is_drill_to_copper {
                board.pair_clearance(&via.net, &tr.net, None).max(hole_clr)
            } else {
                let base = board.pair_clearance(&via.net, &tr.net, board.rules.via_to_track_nm);
                voltage.map_or(base, |v| {
                    let (surf, _) =
                        v.surface(&tr.layer, !via.tented && v.is_outer(&tr.layer), false);
                    v.clamp_req(board, &via.net, &tr.net, surf, base)
                })
            };
            let eff_r = if *is_drill_to_copper { drill_r } else { via_r };
            Some((cp, (eff_r + tr.width / 2 + req) as f64))
        }
        ConflictTarget::Via { via: ov, kind } => {
            let min_c2c = match kind {
                ViolationKind::HoleToHole => {
                    (drill_r + ov.drill / 2 + board.rules.hole_to_hole_nm) as f64
                }
                ViolationKind::DrillToCopper => {
                    let req = board.pair_clearance(&via.net, &ov.net, None).max(hole_clr);
                    ((drill_r + ov.diameter / 2).max(via_r + ov.drill / 2) + req) as f64
                }
                _ => {
                    let base = board.pair_clearance(&via.net, &ov.net, board.rules.via_to_via_nm);
                    let req = voltage
                        .and_then(|v| {
                            v.worst_shared_surface_and_layer(
                                cu_layers
                                    .iter()
                                    .filter(|l| {
                                        via.touches_layer(l, &board.layers)
                                            && ov.touches_layer(l, &board.layers)
                                    })
                                    .map(String::as_str),
                                |l| !via.tented && v.is_outer(l),
                                |l| !ov.tented && v.is_outer(l),
                            )
                            .map(|(_, surf, _)| v.clamp_req(board, &via.net, &ov.net, surf, base))
                        })
                        .unwrap_or(base);
                    ((via_r + ov.diameter / 2 + req) as f64)
                        .max((drill_r + ov.drill / 2 + board.rules.hole_to_hole_nm) as f64)
                }
            };
            Some((ov.pos, min_c2c))
        }
    }
}

pub(crate) fn generate_pofv_relocation_candidates(
    board: &BoardIr,
    cu_layers: &[String],
    voltage: Option<&VoltageCtx<'_>>,
    pad: &PadItem,
    via_idx: usize,
    target: Option<ConflictTarget<'_>>,
    grid_step_nm: Nm,
) -> Vec<Pt> {
    let via = &board.vias[via_idx];
    let eff_margin = pad_via_nsmd_margin(board, pad, via);
    let orig = via.pos;
    let min_clr = (via.diameter as f64 * 0.5).min(shape_edge_clearance(&pad.shape, orig)) - 0.1;
    let bb = pad.shape.bbox();
    let step = grid_step_nm.clamp(10_000, 100_000);
    let cgeom = conflict_geometry(board, cu_layers, voltage, via, target.as_ref());

    let mut cands: Vec<Pt> = Vec::new();
    let push_cand = |cands: &mut Vec<Pt>, p: Pt| {
        if p == orig || cands.contains(&p) {
            return;
        }
        let cand_clr = shape_edge_clearance(&pad.shape, p);
        if cand_clr >= min_clr
            && pofv_fit_for_clearance(cand_clr, via.diameter, via.drill, eff_margin)
                == PofvFit::Contained
        {
            cands.push(p);
        }
    };

    // Include continuous push-away offsets from the conflicting segment/via along with pad grid points.
    if let Some((cp, min_c2c)) = cgeom {
        let (dx, dy) = ((orig.x - cp.x) as f64, (orig.y - cp.y) as f64);
        let len = dx.hypot(dy);
        if len > 1.0 {
            let (ux, uy) = (dx / len, dy / len);
            let need = (min_c2c - len).max(0.0);
            for extra in [2_000.0, 15_000.0, 35_000.0, 60_000.0] {
                let d = need + extra;
                let cand = Pt::new(
                    orig.x + (ux * d).round() as Nm,
                    orig.y + (uy * d).round() as Nm,
                );
                push_cand(&mut cands, cand);
            }
        }
    }

    let gx_lo = (((bb.min_x - step) / step) * step).max(orig.x - step * 12);
    let gx_hi = (((bb.max_x + step) / step) * step).min(orig.x + step * 12);
    let gy_lo = (((bb.min_y - step) / step) * step).max(orig.y - step * 12);
    let gy_hi = (((bb.max_y + step) / step) * step).min(orig.y + step * 12);
    let mut y = gy_lo;
    while y <= gy_hi {
        let mut x = gx_lo;
        while x <= gx_hi {
            push_cand(&mut cands, Pt::new(x, y));
            x += step;
        }
        y += step;
    }
    if cands.is_empty() && step >= 20_000 {
        let half = step / 2;
        for dy in [-half, 0, half] {
            for dx in [-half, 0, half] {
                push_cand(&mut cands, Pt::new(orig.x + dx, orig.y + dy));
            }
        }
    }

    let dist_to_target = |p: Pt| -> f64 {
        match &target {
            Some(ConflictTarget::Track { tr, .. }) => point_to_segment_dist(p, tr.a, tr.b),
            Some(ConflictTarget::Via { via: ov, .. }) => p.dist(ov.pos),
            None => 0.0,
        }
    };
    let orig_c2c = dist_to_target(orig);
    cands.sort_by(|&a, &b| {
        let clear_rank = |p: Pt| -> u8 {
            match cgeom {
                Some((_, min_c2c)) => {
                    let c2c = dist_to_target(p);
                    if c2c >= min_c2c {
                        0
                    } else if c2c > orig_c2c {
                        1
                    } else {
                        2
                    }
                }
                None => 0,
            }
        };
        let on_grid =
            |p: Pt| -> u8 { u8::from(p.x.rem_euclid(step) != 0 || p.y.rem_euclid(step) != 0) };
        clear_rank(a)
            .cmp(&clear_rank(b))
            .then_with(|| on_grid(a).cmp(&on_grid(b)))
            .then_with(|| a.dist(orig).total_cmp(&b.dist(orig)))
    });
    cands.truncate(16);
    cands
}

pub(crate) fn shift_via_and_endpoints(board: &mut BoardIr, via_idx: usize, new_pos: Pt) {
    let old_pos = board.vias[via_idx].pos;
    let via_net = board.vias[via_idx].net.clone();
    let via_layers = board.vias[via_idx].layers.clone();
    board.vias[via_idx].pos = new_pos;
    for t in &mut board.tracks {
        if t.locked || t.net != via_net || !Via::layers_touch(&via_layers, &t.layer, &board.layers)
        {
            continue;
        }
        if t.a.dist(old_pos) <= 2_000.0 {
            t.a = new_pos;
        }
        if t.b.dist(old_pos) <= 2_000.0 {
            t.b = new_pos;
        }
    }
    board
        .tracks
        .retain(|t| t.locked || t.net != via_net || t.a != t.b);
}
