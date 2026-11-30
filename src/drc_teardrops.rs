use crate::drc::{Violation, ViolationKind};
use crate::drc_scene::{ClearanceHit, DrcInputs, TeardropItem, push_clearance_violation};
use crate::drc_voltage::{VoltageCtx, VoltageHit};
use crate::electrical::ConductorSurface;
use crate::geom::{EPS_NM, GridQueryScratch};
use crate::ir::{BBoxNm, BoardIr, Nm, PadKind, Pt, same_named_net};
use crate::shapes::ResolvedShape;

#[allow(clippy::too_many_arguments)]
fn emit_td_pair(
    board: &BoardIr,
    td: &TeardropItem<'_>,
    other_shape: &ResolvedShape,
    other_bbox: BBoxNm,
    other_label: &str,
    other_net: &str,
    req: Nm,
    surf: (ConductorSurface, &'static str),
    pos_nm: Pt,
    voltage: Option<&VoltageCtx<'_>>,
    out: &mut Vec<Violation>,
) {
    let v_info = voltage.and_then(|v| {
        v.pair_req(board, td.net, other_net, surf.0, req)
            .map(|(vr, dv)| (vr, dv, surf.1))
    });
    let eff_req = v_info.map_or(req, |(vr, _, _)| vr);
    if !other_bbox.intersects(td.bbox.expand(eff_req)) {
        return;
    }
    let Some(dist) = td.shape.violates_clearance(other_shape, eff_req) else {
        return;
    };
    let hit_clr = dist < req as f64 - EPS_NM
        || (req == 0 && dist <= EPS_NM && td.shape.violates_clearance(other_shape, 0).is_some());
    if hit_clr {
        push_clearance_violation(
            out,
            ClearanceHit {
                kind: ViolationKind::Clearance,
                layer: td.layer,
                pos_nm,
                dist,
                required_nm: req,
                item_a: &td.label,
                item_b: other_label,
                net_a: td.net,
                net_b: other_net,
                prefix: "",
            },
        );
    }
    if let (Some(v), Some((v_req, dv, code))) = (voltage, v_info) {
        v.maybe_push(
            out,
            VoltageHit {
                layer: td.layer,
                pos_nm,
                dist,
                v_req,
                dv,
                code,
                item_a: &td.label,
                item_b: other_label,
                net_a: td.net,
                net_b: other_net,
            },
        );
    }
}

pub(crate) fn check_teardrop_clearances(
    board: &BoardIr,
    inputs: &DrcInputs<'_>,
    voltage: Option<&VoltageCtx<'_>>,
    out: &mut Vec<Violation>,
) {
    if inputs.teardrops.is_empty() {
        return;
    }
    let (cu_layers, tracks, pads, vias, pours, teardrops, grids, max_clr) = (
        inputs.cu_layers,
        inputs.tracks,
        inputs.pads,
        inputs.vias,
        inputs.pours,
        inputs.teardrops,
        inputs.grids,
        inputs.max_clr,
    );
    let query_clr = voltage.map_or(max_clr, |v| max_clr.max(v.max_v_clr_nm));
    let base_clr = board.rules.clearance_nm;
    let use_mask = cu_layers.len() <= 64;
    let mut scratch = GridQueryScratch::default();
    let mut cands = Vec::new();

    for (ti_idx, td) in teardrops.iter().enumerate() {
        let td_exp = td.bbox.expand(query_clr);
        let td_center = td.shape.center();
        let coated = voltage.map_or((ConductorSurface::ExternalCoated, "B4"), |v| {
            v.surface(td.layer, false, false)
        });

        let mut check_track = |tr: &crate::drc_scene::TrackItem<'_>| {
            if same_named_net(td.net, tr.net) || !tr.bbox.intersects(td_exp) {
                return;
            }
            let req = if let Some(rule) = board.diff_pair_for_nets(td.net, tr.net) {
                board.diff_pair_gap_nm(rule)
            } else {
                td.clr.pair(tr.clr, base_clr, None)
            };
            emit_td_pair(
                board,
                td,
                &tr.shape,
                tr.bbox,
                &tr.label,
                tr.net,
                req,
                coated,
                td.shape.pair_midpoint(&tr.shape),
                voltage,
                out,
            );
        };
        if let Some(li) = td.layer_idx {
            let (layer_idxs, layer_grid) = &grids.tracks_by_layer[li];
            layer_grid.query_with(td_exp, &mut scratch, &mut cands);
            for &loc_ti in &cands {
                check_track(&tracks[layer_idxs[loc_ti]]);
            }
        } else {
            grids
                .track_grid
                .query_with(td_exp, &mut scratch, &mut cands);
            for &ti in &cands {
                let tr = &tracks[ti];
                if tr.layer == td.layer {
                    check_track(tr);
                }
            }
        }

        grids.pad_grid.query_with(td_exp, &mut scratch, &mut cands);
        for &pi in &cands {
            let pad = &pads[pi];
            if pad.kind == PadKind::Npth
                || same_named_net(td.net, &pad.net)
                || !pad.bbox.intersects(td_exp)
                || (use_mask && (pad.layer_mask & td.layer_mask) == 0)
                || (!use_mask && !pad.layers.iter().any(|l| l == td.layer))
            {
                continue;
            }
            let surf = voltage.map_or(coated, |v| {
                v.surface(td.layer, false, v.pad_exposed(pad, td.layer))
            });
            emit_td_pair(
                board,
                td,
                &pad.shape,
                pad.bbox,
                &pad.label,
                &pad.net,
                td.clr.pair(pad.clr, base_clr, None),
                surf,
                td_center.midpoint(pad.center),
                voltage,
                out,
            );
        }

        grids.via_grid.query_with(td_exp, &mut scratch, &mut cands);
        for &vi in &cands {
            let via = &vias[vi];
            if same_named_net(td.net, &via.net)
                || !via.bbox.intersects(td_exp)
                || (use_mask && (via.layer_mask & td.layer_mask) == 0)
                || (!use_mask && !board.vias[vi].touches_layer(td.layer, &board.layers))
            {
                continue;
            }
            let surf = voltage.map_or(coated, |v| {
                v.surface(td.layer, false, v.via_exposed(via, td.layer))
            });
            emit_td_pair(
                board,
                td,
                &via.shape,
                via.bbox,
                &via.label,
                &via.net,
                td.clr.pair(via.clr, base_clr, None),
                surf,
                td_center.midpoint(via.pos),
                voltage,
                out,
            );
        }

        grids
            .teardrop_grid
            .query_with(td_exp, &mut scratch, &mut cands);
        for &tj_idx in &cands {
            if tj_idx <= ti_idx {
                continue;
            }
            let other = &teardrops[tj_idx];
            if other.layer != td.layer
                || same_named_net(td.net, other.net)
                || !other.bbox.intersects(td_exp)
            {
                continue;
            }
            let req = if let Some(rule) = board.diff_pair_for_nets(td.net, other.net) {
                board.diff_pair_gap_nm(rule)
            } else {
                td.clr.pair(other.clr, base_clr, None)
            };
            emit_td_pair(
                board,
                td,
                &other.shape,
                other.bbox,
                &other.label,
                other.net,
                req,
                coated,
                td_center.midpoint(other.shape.center()),
                voltage,
                out,
            );
        }

        for pour in pours {
            if pour.layer != td.layer
                || same_named_net(td.net, pour.net)
                || !pour.bbox.intersects(td_exp)
            {
                continue;
            }
            let req = pour
                .clr
                .pour_pair(pour.clearance_override, td.clr, base_clr);
            let v_info = voltage.and_then(|v| {
                v.pair_req(board, td.net, pour.net, coated.0, req)
                    .map(|(vr, dv)| (vr, dv, coated.1))
            });
            let eff_req = v_info.map_or(req, |(vr, _, _)| vr);
            if !pour.bbox.intersects(td.bbox.expand(eff_req)) {
                continue;
            }
            let dist = pour.indexed.dist_to_shape_bounded(&td.shape, eff_req);
            let hit_clr = dist < req as f64 - EPS_NM
                || (req == 0
                    && dist <= EPS_NM
                    && pour.indexed.overlaps_shape(pour.poly, &td.shape));
            if hit_clr {
                push_clearance_violation(
                    out,
                    ClearanceHit {
                        kind: ViolationKind::Clearance,
                        layer: td.layer,
                        pos_nm: td_center,
                        dist,
                        required_nm: req,
                        item_a: &td.label,
                        item_b: &pour.label,
                        net_a: td.net,
                        net_b: pour.net,
                        prefix: "",
                    },
                );
            }
            if let (Some(v), Some((v_req, dv, code))) = (voltage, v_info) {
                v.maybe_push(
                    out,
                    VoltageHit {
                        layer: td.layer,
                        pos_nm: td_center,
                        dist,
                        v_req,
                        dv,
                        code,
                        item_a: &td.label,
                        item_b: &pour.label,
                        net_a: td.net,
                        net_b: pour.net,
                    },
                );
            }
        }
    }
}
