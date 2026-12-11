use crate::drc_scene::{NetClearance, ply_spans_overlap, via_ply_span};
use crate::electrical::is_outer_layer;
use crate::geom::{EPS_NM, GridQueryScratch, point_in_polygon};
use crate::ir::{
    BBoxNm, BoardIr, Nm, PadKind, Pt, Via, ViaStitchMode, ViaStitchSpec, same_named_net,
};
use crate::poly_index::indexed_shape_edge_clearance;
use crate::shapes::ResolvedShape;
use crate::stitch_ctx::{StitchCtx, check_mask_and_silk, pour_violates};

#[derive(Clone, Copy)]
pub(crate) enum CandStatus {
    Ok,
    Plane,
    Edge,
    Keepout,
    Clearance,
}

#[allow(clippy::too_many_arguments)]
fn check_copper_clear(
    board: &BoardIr,
    ctx: &StitchCtx<'_>,
    spec: &ViaStitchSpec,
    spec_clr: NetClearance,
    pos: Pt,
    via_dia: Nm,
    via_drill: Nm,
    via_bbox: BBoxNm,
    target_layer_mask: u64,
    batch: &[Via],
    scratch: &mut GridQueryScratch,
    cands: &mut Vec<usize>,
) -> bool {
    let r = via_dia / 2;
    let base_clr = board.rules.clearance_nm;
    let extra_clr = spec.clearance_nm.unwrap_or(0);
    let hole_clr = board.rules.effective_hole_clearance_nm();
    let q_clr = via_bbox.expand(ctx.query_clr.max(extra_clr));
    let q_via = via_bbox.expand(ctx.query_clr.max(extra_clr).max(spec.pitch_nm / 2));

    ctx.pad_grid.query_with(q_clr, scratch, cands);
    for &pi in cands.iter() {
        let pad = &ctx.pads[pi];
        if !pad.via_query_bbox().intersects(q_clr) {
            continue;
        }
        let same = same_named_net(&pad.net, &spec.net);
        if let Some(ref ds) = pad.drill_shape
            && ds.bbox().intersects(q_clr)
        {
            if ds.dist_to_circle(pos, via_drill / 2) < board.rules.hole_to_hole_nm as f64 - EPS_NM {
                return false;
            }
            if !same || pad.kind == PadKind::Npth {
                let p_net = if pad.kind == PadKind::Npth {
                    ""
                } else {
                    &pad.net
                };
                let p_clr = if pad.kind == PadKind::Npth {
                    NetClearance::default()
                } else {
                    pad.clr
                };
                let mut req = spec_clr
                    .pair(p_clr, base_clr, None)
                    .max(hole_clr)
                    .max(extra_clr);
                if let Some(v) = ctx.voltage.as_ref()
                    && pad.kind == PadKind::Tht
                    && let Some((_, surf, _)) = v.worst_shared_surface_and_layer(
                        ctx.cu_layers
                            .iter()
                            .filter(|l| !pad.layers.contains(l))
                            .map(String::as_str),
                        |_| true,
                        |l| !spec.tented && is_outer_layer(ctx.cu_layers, l),
                    )
                {
                    req = v.clamp_req(board, p_net, &spec.net, surf, req);
                }
                if ds.dist_to_circle(pos, r) < req as f64 - EPS_NM {
                    return false;
                }
            }
        }
        if pad.kind != PadKind::Npth && !pad.layers.is_empty() {
            if same {
                let req = spec.clearance_nm.unwrap_or(base_clr);
                if pad.shape.dist_to_circle(pos, r) < req as f64 - EPS_NM {
                    return false;
                }
                if pad.kind == PadKind::Smd
                    && pad.layers.iter().any(|l| {
                        pad.external_smd_mask_dam(
                            l,
                            pos,
                            via_dia,
                            via_drill,
                            spec.tented,
                            &board.rules,
                        )
                        .is_some()
                    })
                {
                    return false;
                }
            } else {
                let ov = (pad.kind == PadKind::Smd)
                    .then_some(board.rules.via_to_smd_nm)
                    .flatten();
                let mut req = spec_clr.pair(pad.clr, base_clr, ov).max(extra_clr);
                let d_req = spec_clr
                    .pair(pad.clr, base_clr, None)
                    .max(hole_clr)
                    .max(extra_clr);
                if let Some(v) = ctx.voltage.as_ref()
                    && let Some((_, surf, _)) = v.worst_shared_surface_and_layer(
                        pad.layers.iter().map(String::as_str),
                        |l| v.pad_exposed(pad, l),
                        |l| !spec.tented && is_outer_layer(ctx.cu_layers, l),
                    )
                {
                    req = v.clamp_req(board, &spec.net, &pad.net, surf, req);
                }
                if pad.shape.dist_to_circle(pos, r) < req as f64 - EPS_NM
                    || pad.shape.dist_to_circle(pos, via_drill / 2) < d_req as f64 - EPS_NM
                {
                    return false;
                }
            }
        }
    }

    ctx.track_grid.query_with(q_clr, scratch, cands);
    for &ti in cands.iter() {
        let tr = &ctx.tracks[ti];
        if same_named_net(&spec.net, tr.net) || !tr.bbox.intersects(q_clr) {
            continue;
        }
        let mut req = spec_clr
            .pair(tr.clr, base_clr, board.rules.via_to_track_nm)
            .max(extra_clr);
        if let Some(v) = ctx.voltage.as_ref() {
            let (surf, _) = v.surface(
                tr.layer,
                false,
                !spec.tented && is_outer_layer(ctx.cu_layers, tr.layer),
            );
            req = v.clamp_req(board, &spec.net, tr.net, surf, req);
        }
        let d_req = spec_clr
            .pair(tr.clr, base_clr, None)
            .max(hole_clr)
            .max(extra_clr);
        if tr.shape.dist_to_circle(pos, r) < req as f64 - EPS_NM
            || tr.shape.dist_to_circle(pos, via_drill / 2) < d_req as f64 - EPS_NM
        {
            return false;
        }
    }

    if let Some(ref td_grid) = ctx.teardrop_grid {
        td_grid.query_with(q_clr, scratch, cands);
        for &ti in cands.iter() {
            let td = &ctx.teardrops[ti];
            let layer_ok = !ctx.use_mask || (target_layer_mask & td.layer_mask) != 0;
            if same_named_net(&spec.net, td.net) || !td.bbox.intersects(q_clr) || !layer_ok {
                continue;
            }
            let mut req = spec_clr.pair(td.clr, base_clr, None).max(extra_clr);
            if let Some(v) = ctx.voltage.as_ref() {
                let (surf, _) = v.surface(
                    td.layer,
                    false,
                    !spec.tented && is_outer_layer(ctx.cu_layers, td.layer),
                );
                req = v.clamp_req(board, &spec.net, td.net, surf, req);
            }
            let d_req = spec_clr
                .pair(td.clr, base_clr, None)
                .max(hole_clr)
                .max(extra_clr);
            if td.shape.dist_to_circle(pos, r) < req as f64 - EPS_NM
                || td.shape.dist_to_circle(pos, via_drill / 2) < d_req as f64 - EPS_NM
            {
                return false;
            }
        }
    }

    let stitch_ply_span = (0, ctx.cu_layers.len().saturating_sub(1));
    let min_same_center = (spec.pitch_nm as f64 * 0.5) - EPS_NM;
    let check_via = |other: &Via, o_clr: NetClearance| -> bool {
        let (other_r, other_dr) = (other.diameter / 2, other.drill / 2);
        let dist_c = pos.dist(other.pos);
        let other_ply = via_ply_span(other, ctx.cu_layers, &board.layers);
        if ply_spans_overlap(stitch_ply_span, other_ply, ctx.cu_layers.len())
            && dist_c - ((via_drill / 2 + other_dr) as f64)
                < board.rules.hole_to_hole_nm as f64 - EPS_NM
        {
            return false;
        }
        if same_named_net(&spec.net, &other.net) {
            return dist_c - (r + other_r) as f64 >= extra_clr as f64 - EPS_NM
                && dist_c >= min_same_center;
        }
        let mut req = spec_clr
            .pair(o_clr, base_clr, board.rules.via_to_via_nm)
            .max(extra_clr);
        if let Some(v) = ctx.voltage.as_ref()
            && let Some((_, surf, _)) = v.worst_shared_surface_and_layer(
                ctx.cu_layers
                    .iter()
                    .filter(|l| other.touches_layer(l, &board.layers))
                    .map(String::as_str),
                |l| !spec.tented && is_outer_layer(ctx.cu_layers, l),
                |l| !other.tented && is_outer_layer(ctx.cu_layers, l),
            )
        {
            req = v.clamp_req(board, &spec.net, &other.net, surf, req);
        }
        let d_req = spec_clr
            .pair(o_clr, base_clr, None)
            .max(hole_clr)
            .max(extra_clr);
        dist_c - (r + other_r) as f64 >= req as f64 - EPS_NM
            && dist_c - (via_drill / 2 + other_r) as f64 >= d_req as f64 - EPS_NM
            && dist_c - (r + other_dr) as f64 >= d_req as f64 - EPS_NM
    };
    ctx.via_grid.query_with(q_via, scratch, cands);
    for &vi in cands.iter() {
        if ctx.via_bboxes[vi].intersects(q_via) && !check_via(&ctx.all_vias[vi], ctx.via_clrs[vi]) {
            return false;
        }
    }
    batch.iter().all(|bv| check_via(bv, spec_clr))
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn check_candidate(
    board: &BoardIr,
    ctx: &StitchCtx<'_>,
    spec: &ViaStitchSpec,
    spec_clr: NetClearance,
    pos: Pt,
    via_dia: Nm,
    via_drill: Nm,
    target_layer_mask: u64,
    batch: &[Via],
    scratch: &mut GridQueryScratch,
    cands: &mut Vec<usize>,
) -> CandStatus {
    let r = via_dia / 2;
    let via_shape = ResolvedShape::Circle {
        center: pos,
        radius: r,
    };
    let via_bbox = BBoxNm::from_pt(pos, r);

    if let Some(ref edge) = ctx.edge_idx {
        let req_cut = board
            .rules
            .edge_clearance_nm
            .max(spec.edge_offset_nm.map_or(0, |o| (o - r).max(0)));
        let req_out = match spec.mode {
            ViaStitchMode::Perimeter => board.rules.edge_clearance_nm.max(
                spec.edge_offset_nm
                    .map_or(0, |o| (o - r).saturating_sub(2_000)),
            ),
            ViaStitchMode::Grid | ViaStitchMode::Staggered => req_cut,
        };
        let (dist, off) =
            indexed_shape_edge_clearance(&via_shape, &edge.outline, &edge.cutouts, req_out);
        if off || dist < req_out as f64 - EPS_NM {
            return CandStatus::Edge;
        }
        if req_cut > req_out
            && edge
                .cutouts
                .iter()
                .any(|c| c.min_dist_to_shape_bounded(&via_shape, req_cut) < req_cut as f64 - EPS_NM)
        {
            return CandStatus::Edge;
        }
    }

    let mut covered_count = 0usize;
    let mut covered_mask = 0u64;
    for pp in &ctx.probe_pours {
        let layer_ok = if ctx.use_mask {
            let bit = 1u64 << pp.layer_idx;
            (target_layer_mask & bit) != 0 && (covered_mask & bit) == 0
        } else {
            spec.layers.is_empty()
                || spec
                    .layers
                    .iter()
                    .any(|l| l == &ctx.cu_layers[pp.layer_idx])
        };
        if layer_ok
            && pp.net == spec.net
            && pp.indexed.outer.bbox.contains_pt(pos)
            && pp.indexed.contains_pt(pos)
            && pp.indexed.min_dist_to_boundary_bounded(pos, r) >= r as f64 - 5_000.0
        {
            if ctx.use_mask {
                covered_mask |= 1u64 << pp.layer_idx;
            }
            covered_count += 1;
            if covered_count >= 2 {
                break;
            }
        }
    }
    if covered_count < 2 {
        return CandStatus::Plane;
    }

    ctx.keepout_grid.query_with(via_bbox, scratch, cands);
    for &ki in cands.iter() {
        let ko = &ctx.keepouts[ki];
        if ko.kind.blocks_vias()
            && (ko.layers.is_empty()
                || ko
                    .layers
                    .iter()
                    .any(|l| l == "*.Cu" || ctx.cu_layers.contains(l)))
            && via_bbox.intersects(ko.bbox)
            && (point_in_polygon(pos, &ko.poly) || ko.shape.dist_to_circle(pos, r) < -EPS_NM)
        {
            return CandStatus::Keepout;
        }
    }

    if !check_copper_clear(
        board,
        ctx,
        spec,
        spec_clr,
        pos,
        via_dia,
        via_drill,
        via_bbox,
        target_layer_mask,
        batch,
        scratch,
        cands,
    ) || !check_mask_and_silk(
        board, ctx, spec, pos, via_dia, &via_shape, via_bbox, batch, scratch, cands,
    ) {
        return CandStatus::Clearance;
    }

    let extra_clr = spec.clearance_nm.unwrap_or(0);
    let base_clr = board.rules.clearance_nm;
    let hole_clr = board.rules.effective_hole_clearance_nm();
    let d_shape = ResolvedShape::Circle {
        center: pos,
        radius: via_drill / 2,
    };
    for pp in &ctx.prebaked_pours {
        if same_named_net(pp.net, &spec.net) {
            continue;
        }
        let mut req = pp
            .clr
            .pour_pair(pp.clearance_override, spec_clr, base_clr)
            .max(extra_clr);
        if let Some(v) = ctx.voltage.as_ref() {
            let (surf, _) = v.surface(
                pp.layer,
                false,
                !spec.tented && is_outer_layer(ctx.cu_layers, pp.layer),
            );
            req = v.clamp_req(board, pp.net, &spec.net, surf, req);
        }
        let d_req = pp
            .clr
            .pour_pair(pp.clearance_override, spec_clr, base_clr)
            .max(hole_clr)
            .max(extra_clr);
        if pour_violates(pp, &via_shape, req) || pour_violates(pp, &d_shape, d_req) {
            return CandStatus::Clearance;
        }
    }

    CandStatus::Ok
}
