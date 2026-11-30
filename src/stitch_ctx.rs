use crate::drc_mask::{MaskIndex, MaskOpening, MaskOwner, collect_mask_openings};
use crate::drc_scene::{
    BoardEdgeIndex, KeepoutItem, NetClearance, PadItem, PourItem, TeardropItem, TrackItem, ViaItem,
    collect_keepouts, collect_pads, collect_pours, collect_teardrops, collect_tracks, collect_vias,
    compute_max_clearance,
};
use crate::drc_silk::collect_silk_shapes;
use crate::drc_voltage::VoltageCtx;
use crate::geom::{EPS_NM, GridQueryScratch, SpatialGrid, pad_query_bbox};
use crate::ir::{
    BBoxNm, BoardIr, FilledPour, Nm, PadKind, Pt, Side, Via, ViaStitchSpec, same_named_net,
};
use crate::poly_index::IndexedPour;
use crate::shapes::ResolvedShape;
use crate::zones::fill_zones;

pub(crate) fn pour_violates(pour: &PourItem<'_>, shape: &ResolvedShape, req: Nm) -> bool {
    if req > 0 {
        pour.indexed.dist_to_shape_bounded(shape, req) < req as f64 - EPS_NM
    } else {
        pour.indexed.overlaps_shape(pour.poly, shape)
    }
}

pub(crate) struct ProbePour {
    pub net: String,
    pub layer_idx: usize,
    pub indexed: IndexedPour,
}

pub(crate) fn make_zones_scratch(board: &BoardIr) -> BoardIr {
    let mut s = board.clone();
    s.filled_pours.clear();
    s.graphics.clear();
    s
}

pub(crate) fn build_probe_pours(
    board: &BoardIr,
    cu_layers: &[String],
    extra_vias: &[Via],
) -> Vec<ProbePour> {
    if !board.pours.is_empty() {
        let mut probe = make_zones_scratch(board);
        for p in &mut probe.pours {
            p.remove_islands = false;
        }
        probe.vias.extend(extra_vias.iter().cloned());
        fill_zones(&mut probe);
        index_filled_pours(&probe.filled_pours, cu_layers)
    } else {
        index_filled_pours(&board.filled_pours, cu_layers)
    }
}

pub(crate) fn index_filled_pours(filled: &[FilledPour], cu_layers: &[String]) -> Vec<ProbePour> {
    let mut out = Vec::new();
    for fp in filled {
        let Some(layer_idx) = cu_layers.iter().position(|l| l == &fp.layer) else {
            continue;
        };
        for poly in &fp.polys {
            if poly.outer.len() >= 3 {
                out.push(ProbePour {
                    net: fp.net.clone(),
                    layer_idx,
                    indexed: IndexedPour::new(poly),
                });
            }
        }
    }
    out
}

pub(crate) struct StitchCtx<'a> {
    pub cu_layers: &'a [String],
    pub use_mask: bool,
    pub has_f_cu: bool,
    pub has_b_cu: bool,
    pub through_span: (String, String),
    pub pads: Vec<PadItem>,
    pub pad_grid: SpatialGrid,
    pub tracks: Vec<TrackItem<'a>>,
    pub track_grid: SpatialGrid,
    pub teardrops: Vec<TeardropItem<'a>>,
    pub teardrop_grid: Option<SpatialGrid>,
    pub keepouts: Vec<KeepoutItem>,
    pub keepout_grid: SpatialGrid,
    pub edge_idx: Option<BoardEdgeIndex>,
    pub probe_pours: Vec<ProbePour>,
    pub prebaked_pours: Vec<PourItem<'a>>,
    pub all_vias: Vec<Via>,
    pub via_clrs: Vec<NetClearance>,
    pub added_vias: Vec<Via>,
    pub via_bboxes: Vec<BBoxNm>,
    pub via_grid: SpatialGrid,
    pub m2c_nm: Option<Nm>,
    pub top_mask_idx: Option<MaskIndex>,
    pub bot_mask_idx: Option<MaskIndex>,
    pub min_bridge_nm: Option<Nm>,
    pub top_bridge_ops: Vec<MaskOpening>,
    pub bot_bridge_ops: Vec<MaskOpening>,
    pub top_bridge_grid: Option<SpatialGrid>,
    pub bot_bridge_grid: Option<SpatialGrid>,
    pub added_top_mask: Vec<(String, ResolvedShape, BBoxNm)>,
    pub added_bot_mask: Vec<(String, ResolvedShape, BBoxNm)>,
    pub added_top_mask_grid: SpatialGrid,
    pub added_bot_mask_grid: SpatialGrid,
    pub silk_to_mask_nm: Option<Nm>,
    pub top_silk: Vec<(ResolvedShape, BBoxNm)>,
    pub bot_silk: Vec<(ResolvedShape, BBoxNm)>,
    pub top_silk_grid: Option<SpatialGrid>,
    pub bot_silk_grid: Option<SpatialGrid>,
    pub voltage: Option<VoltageCtx<'a>>,
    pub query_clr: Nm,
}

impl<'a> StitchCtx<'a> {
    pub(crate) fn new(
        board: &'a BoardIr,
        cu_layers: &'a [String],
        specs: &[ViaStitchSpec],
        check_existing_pours: bool,
    ) -> Self {
        let has_f_cu = cu_layers.iter().any(|l| l == "F.Cu");
        let has_b_cu = cu_layers.iter().any(|l| l == "B.Cu");
        let probe_pours = build_probe_pours(board, cu_layers, &[]);
        let prebaked_pours =
            if (check_existing_pours || board.pours.is_empty()) && !board.filled_pours.is_empty() {
                collect_pours(board)
            } else {
                Vec::new()
            };
        let pads = collect_pads(board, cu_layers);
        let pad_grid = SpatialGrid::new(
            pads.iter()
                .map(|p| pad_query_bbox(p.bbox, p.drill_shape.as_ref())),
            2_000_000,
        );
        let tracks = collect_tracks(board, cu_layers);
        let track_grid = SpatialGrid::new(tracks.iter().map(|t| t.bbox), 2_000_000);
        let teardrops = collect_teardrops(board, cu_layers);
        let teardrop_grid = (!teardrops.is_empty())
            .then(|| SpatialGrid::new(teardrops.iter().map(|t| t.bbox), 2_000_000));
        let keepouts = collect_keepouts(board);
        let keepout_grid = SpatialGrid::new(keepouts.iter().map(|k| k.bbox), 2_000_000);
        let edge_idx = BoardEdgeIndex::new(board);
        let mut max_clr = compute_max_clearance(board, &prebaked_pours);
        if let Some(p_max) = board.pours.iter().filter_map(|p| p.clearance_nm).max() {
            max_clr = max_clr.max(p_max);
        }
        let voltage = VoltageCtx::new(board, cu_layers);
        let query_clr = voltage
            .as_ref()
            .map_or(max_clr, |v| max_clr.max(v.max_v_clr_nm));

        let any_untented = specs.iter().any(|s| !s.tented);
        let m2c_nm = board.rules.mask_to_copper_nm.filter(|&v| v >= 0);
        let min_bridge_nm = any_untented
            .then(|| board.rules.min_mask_bridge_nm.filter(|&v| v >= 0))
            .flatten();
        let via_items: Vec<ViaItem> = if m2c_nm.is_some() || min_bridge_nm.is_some() {
            collect_vias(board, cu_layers)
        } else {
            Vec::new()
        };
        let (top_bridge_ops, bot_bridge_ops, top_bridge_grid, bot_bridge_grid) = if min_bridge_nm
            .is_some()
        {
            let collect_side = |has_cu: bool, side: Side| {
                if !has_cu {
                    return (Vec::new(), None);
                }
                let ops = collect_mask_openings(board, cu_layers, &pads, &via_items, side, true);
                let g = (!ops.is_empty())
                    .then(|| SpatialGrid::new(ops.iter().map(|o| o.bbox), 2_000_000));
                (ops, g)
            };
            let (top, tg) = collect_side(has_f_cu, Side::Top);
            let (bot, bg) = collect_side(has_b_cu, Side::Bottom);
            (top, bot, tg, bg)
        } else {
            (Vec::new(), Vec::new(), None, None)
        };
        let (top_mask_idx, bot_mask_idx) = if m2c_nm.is_some() && min_bridge_nm.is_none() {
            let (_, t, b) = MaskIndex::build_pair(board, cu_layers, &pads, Some(&via_items));
            (t, b)
        } else {
            (None, None)
        };
        let silk_to_mask_nm = any_untented
            .then(|| board.rules.silk_to_mask_nm.filter(|&v| v >= 0))
            .flatten();
        let (top_silk, bot_silk, top_silk_grid, bot_silk_grid) = if silk_to_mask_nm.is_some() {
            let side_silk = |has_cu: bool, side: Side| {
                if !has_cu {
                    return (Vec::new(), None);
                }
                let shapes = collect_silk_shapes(board, side);
                let g = (!shapes.is_empty())
                    .then(|| SpatialGrid::new(shapes.iter().map(|(_, b)| *b), 2_000_000));
                (shapes, g)
            };
            let (ts, tsg) = side_silk(has_f_cu, Side::Top);
            let (bs, bsg) = side_silk(has_b_cu, Side::Bottom);
            (ts, bs, tsg, bsg)
        } else {
            (Vec::new(), Vec::new(), None, None)
        };

        let all_vias = board.vias.clone();
        let via_clrs = all_vias
            .iter()
            .map(|v| NetClearance::of(board, &v.net))
            .collect();
        let via_bboxes: Vec<BBoxNm> = all_vias
            .iter()
            .map(|v| BBoxNm::from_pt(v.pos, v.diameter / 2))
            .collect();
        let mut via_grid = SpatialGrid::new_dynamic(2_000_000);
        for (i, &bb) in via_bboxes.iter().enumerate() {
            via_grid.insert(i, bb);
        }
        let through_span = (cu_layers[0].clone(), cu_layers[cu_layers.len() - 1].clone());

        Self {
            cu_layers,
            use_mask: cu_layers.len() <= 64,
            has_f_cu,
            has_b_cu,
            through_span,
            pads,
            pad_grid,
            tracks,
            track_grid,
            teardrops,
            teardrop_grid,
            keepouts,
            keepout_grid,
            edge_idx,
            probe_pours,
            prebaked_pours,
            all_vias,
            via_clrs,
            added_vias: Vec::new(),
            via_bboxes,
            via_grid,
            m2c_nm,
            top_mask_idx,
            bot_mask_idx,
            min_bridge_nm,
            top_bridge_ops,
            bot_bridge_ops,
            top_bridge_grid,
            bot_bridge_grid,
            added_top_mask: Vec::new(),
            added_bot_mask: Vec::new(),
            added_top_mask_grid: SpatialGrid::new_dynamic(2_000_000),
            added_bot_mask_grid: SpatialGrid::new_dynamic(2_000_000),
            silk_to_mask_nm,
            top_silk,
            bot_silk,
            top_silk_grid,
            bot_silk_grid,
            voltage,
            query_clr,
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn check_mask_and_silk(
    board: &BoardIr,
    ctx: &StitchCtx<'_>,
    spec: &ViaStitchSpec,
    pos: Pt,
    via_dia: Nm,
    via_shape: &ResolvedShape,
    via_bbox: BBoxNm,
    batch: &[Via],
    scratch: &mut GridQueryScratch,
    cands: &mut Vec<usize>,
) -> bool {
    let untented_mask = (!spec.tented)
        .then(|| {
            let mask_r = (via_dia + 2 * board.rules.mask_expansion_nm) / 2;
            (mask_r > 0).then_some((
                mask_r,
                ResolvedShape::Circle {
                    center: pos,
                    radius: mask_r,
                },
            ))
        })
        .flatten();

    if let Some(m2c) = ctx.m2c_nm {
        for idx_opt in [&ctx.top_mask_idx, &ctx.bot_mask_idx].into_iter().flatten() {
            if idx_opt.collides(
                via_shape,
                via_bbox,
                m2c,
                |n| same_named_net(n, &spec.net),
                scratch,
                cands,
            ) {
                return false;
            }
        }
        let via_mq = via_bbox.expand(m2c);
        for (ops, g_opt, added, ag) in [
            (
                &ctx.top_bridge_ops,
                &ctx.top_bridge_grid,
                &ctx.added_top_mask,
                &ctx.added_top_mask_grid,
            ),
            (
                &ctx.bot_bridge_ops,
                &ctx.bot_bridge_grid,
                &ctx.added_bot_mask,
                &ctx.added_bot_mask_grid,
            ),
        ] {
            if let Some(g) = g_opt {
                g.query_with(via_mq, scratch, cands);
                for &mi in cands.iter() {
                    let op = &ops[mi];
                    if !matches!(op.owner, MaskOwner::Graphic(_))
                        && !same_named_net(&op.net, &spec.net)
                        && op.bbox.intersects(via_mq)
                        && op.shape.violates_clearance(via_shape, m2c).is_some()
                    {
                        return false;
                    }
                }
            }
            ag.query_with(via_mq, scratch, cands);
            for &ai in cands.iter() {
                let (anet, ashape, abbox) = &added[ai];
                if !same_named_net(anet, &spec.net)
                    && abbox.intersects(via_mq)
                    && ashape.violates_clearance(via_shape, m2c).is_some()
                {
                    return false;
                }
            }
        }
        if let Some((mask_r, m_shape)) = &untented_mask {
            let mq = BBoxNm::from_pt(pos, *mask_r + m2c);
            ctx.pad_grid.query_with(mq, scratch, cands);
            for &pi in cands.iter() {
                let pad = &ctx.pads[pi];
                if pad.kind != PadKind::Npth
                    && !same_named_net(&pad.net, &spec.net)
                    && pad.bbox.intersects(mq)
                    && pad.layers.iter().any(|l| l == "F.Cu" || l == "B.Cu")
                    && pad.shape.violates_clearance(m_shape, m2c).is_some()
                {
                    return false;
                }
            }
            ctx.track_grid.query_with(mq, scratch, cands);
            for &ti in cands.iter() {
                let tr = &ctx.tracks[ti];
                if (tr.layer == "F.Cu" || tr.layer == "B.Cu")
                    && !same_named_net(tr.net, &spec.net)
                    && tr.bbox.intersects(mq)
                    && tr.shape.violates_clearance(m_shape, m2c).is_some()
                {
                    return false;
                }
            }
            if let Some(ref td_grid) = ctx.teardrop_grid {
                td_grid.query_with(mq, scratch, cands);
                for &ti in cands.iter() {
                    let td = &ctx.teardrops[ti];
                    if (td.layer == "F.Cu" || td.layer == "B.Cu")
                        && !same_named_net(td.net, &spec.net)
                        && td.bbox.intersects(mq)
                        && td.shape.violates_clearance(m_shape, m2c).is_some()
                    {
                        return false;
                    }
                }
            }
            ctx.via_grid.query_with(mq, scratch, cands);
            for &vi in cands.iter() {
                let ov = &ctx.all_vias[vi];
                if ctx.via_bboxes[vi].intersects(mq)
                    && !same_named_net(&ov.net, &spec.net)
                    && (ov.touches_layer("F.Cu", &board.layers)
                        || ov.touches_layer("B.Cu", &board.layers))
                    && m_shape.dist_to_circle(ov.pos, ov.diameter / 2) < m2c as f64 - EPS_NM
                {
                    return false;
                }
            }
            for pp in &ctx.prebaked_pours {
                if !same_named_net(pp.net, &spec.net)
                    && (pp.layer == "F.Cu" || pp.layer == "B.Cu")
                    && pp.bbox.intersects(mq)
                    && pour_violates(pp, m_shape, m2c)
                {
                    return false;
                }
            }
        }
    }

    if let (Some(req), Some((mask_r, m_shape))) = (ctx.min_bridge_nm, &untented_mask) {
        let mq = BBoxNm::from_pt(pos, *mask_r + req);
        for (ops, g_opt, added, ag) in [
            (
                &ctx.top_bridge_ops,
                &ctx.top_bridge_grid,
                &ctx.added_top_mask,
                &ctx.added_top_mask_grid,
            ),
            (
                &ctx.bot_bridge_ops,
                &ctx.bot_bridge_grid,
                &ctx.added_bot_mask,
                &ctx.added_bot_mask_grid,
            ),
        ] {
            if let Some(g) = g_opt {
                g.query_with(mq, scratch, cands);
                for &mi in cands.iter() {
                    if ops[mi].bbox.intersects(mq)
                        && ops[mi].shape.violates_clearance(m_shape, req).is_some()
                    {
                        return false;
                    }
                }
            }
            ag.query_with(mq, scratch, cands);
            for &ai in cands.iter() {
                let (_, ashape, abbox) = &added[ai];
                if abbox.intersects(mq) && ashape.violates_clearance(m_shape, req).is_some() {
                    return false;
                }
            }
        }
        if ctx.has_f_cu || ctx.has_b_cu {
            for bv in batch {
                if !bv.tented {
                    let bmr = (bv.diameter + 2 * board.rules.mask_expansion_nm) / 2;
                    if bmr > 0 && m_shape.dist_to_circle(bv.pos, bmr) < req as f64 - EPS_NM {
                        return false;
                    }
                }
            }
        }
    }

    if let (Some(s_req), Some((mask_r, m_shape))) = (ctx.silk_to_mask_nm, &untented_mask) {
        let sq = BBoxNm::from_pt(pos, *mask_r + s_req);
        for (shapes, g_opt) in [
            (&ctx.top_silk, &ctx.top_silk_grid),
            (&ctx.bot_silk, &ctx.bot_silk_grid),
        ] {
            if let Some(g) = g_opt {
                g.query_with(sq, scratch, cands);
                for &si in cands.iter() {
                    let (sshape, sbb) = &shapes[si];
                    if sbb.intersects(sq) && sshape.violates_clearance(m_shape, s_req).is_some() {
                        return false;
                    }
                }
            }
        }
    }
    true
}
