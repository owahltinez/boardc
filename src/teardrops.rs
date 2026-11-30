use std::time::Instant;

use serde::{Deserialize, Serialize};

use crate::drc_layout::keepout_matches_layer;
use crate::drc_mask::MaskIndex;
use crate::drc_scene::{
    BoardEdgeIndex, DrillItem, KeepoutItem, NetClearance, PadItem, PourItem, TrackItem, ViaItem,
    collect_drills, collect_keepouts, collect_pads, collect_pours, collect_tracks, collect_vias,
    compute_max_clearance,
};
use crate::drc_voltage::VoltageCtx;
use crate::geom::{EPS_NM, GridQueryScratch, SpatialGrid, pad_query_bbox};
use crate::ir::{
    BBoxNm, BoardIr, Nm, PadKind, Teardrop, TeardropConfig, TeardropTarget, same_named_net,
};
use crate::poly_index::indexed_shape_edge_clearance;
use crate::shapes::ResolvedShape;
use crate::spec_validate::validate_teardrops;
use crate::teardrop_geom::{
    PolyPadCrossSection, TargetRef, TeardropGeom, build_circle_teardrop, build_poly_teardrop,
    collect_junctions,
};

const SHRINK_SCALES: [(f64, f64); 4] = [(1.0, 1.0), (0.75, 1.0), (0.5, 0.9), (0.35, 0.8)];

#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct TeardropReport {
    pub teardrops_added: usize,
    pub pad_teardrops: usize,
    pub via_teardrops: usize,
    pub shrunk_count: usize,
    pub skipped_clearance: usize,
    pub skipped_too_wide: usize,
    pub elapsed_ms: u128,
}

struct CommittedTd {
    net: String,
    layer_idx: usize,
    clr: NetClearance,
    shape: ResolvedShape,
    bbox: BBoxNm,
}

struct TdCtx<'a> {
    cu_layers: &'a [String],
    use_mask: bool,
    pads: Vec<PadItem>,
    pad_grid: SpatialGrid,
    tracks: Vec<TrackItem<'a>>,
    track_grid: SpatialGrid,
    vias: Vec<ViaItem>,
    via_grid: SpatialGrid,
    drills: Vec<DrillItem>,
    drill_grid: SpatialGrid,
    keepouts: Vec<KeepoutItem>,
    keepout_grid: SpatialGrid,
    edge_idx: Option<BoardEdgeIndex>,
    prebaked_pours: Vec<PourItem<'a>>,
    m2c_nm: Option<Nm>,
    top_mask: Option<MaskIndex>,
    bot_mask: Option<MaskIndex>,
    voltage: Option<VoltageCtx<'a>>,
    query_clr: Nm,
    committed: Vec<CommittedTd>,
    td_grid: SpatialGrid,
}

#[allow(clippy::too_many_arguments)]
fn check_teardrop_clear(
    board: &BoardIr,
    ctx: &TdCtx<'_>,
    net: &str,
    td_clr: NetClearance,
    layer_idx: usize,
    td_shape: &ResolvedShape,
    td_bb: BBoxNm,
    scratch: &mut GridQueryScratch,
    cands: &mut Vec<usize>,
) -> bool {
    let layer = &ctx.cu_layers[layer_idx];
    let layer_mask = if layer_idx < 64 { 1u64 << layer_idx } else { 0 };

    if let Some(ref edge) = ctx.edge_idx {
        let req = board.rules.edge_clearance_nm;
        let (dist, off) = indexed_shape_edge_clearance(td_shape, &edge.outline, &edge.cutouts, req);
        if off || dist < req as f64 - EPS_NM {
            return false;
        }
    }

    ctx.keepout_grid.query_with(td_bb, scratch, cands);
    for &ki in cands.iter() {
        let ko = &ctx.keepouts[ki];
        if (ko.kind.blocks_tracks() || ko.kind.blocks_copper())
            && keepout_matches_layer(&ko.layers, layer)
            && td_bb.intersects(ko.bbox)
            && td_shape.violates_clearance(&ko.shape, 0).is_some()
        {
            return false;
        }
    }

    let base_clr = board.rules.clearance_nm;
    let hole_clr = board.rules.effective_hole_clearance_nm();
    let q = td_bb.expand(ctx.query_clr);

    ctx.track_grid.query_with(q, scratch, cands);
    for &ti in cands.iter() {
        let tr = &ctx.tracks[ti];
        if tr.layer_idx != Some(layer_idx) || same_named_net(net, tr.net) || !tr.bbox.intersects(q)
        {
            continue;
        }
        let mut req = if let Some(rule) = board.diff_pair_for_nets(net, tr.net) {
            board.diff_pair_gap_nm(rule)
        } else {
            td_clr.pair(tr.clr, base_clr, None)
        };
        if let Some(v) = ctx.voltage.as_ref() {
            let (surf, _) = v.surface(layer, false, false);
            req = v.clamp_req(board, net, tr.net, surf, req);
        }
        if td_shape.violates_clearance(&tr.shape, req).is_some() {
            return false;
        }
    }

    ctx.pad_grid.query_with(q, scratch, cands);
    for &pi in cands.iter() {
        let pad = &ctx.pads[pi];
        if pad.kind == PadKind::Npth
            || same_named_net(net, &pad.net)
            || !pad.bbox.intersects(q)
            || (ctx.use_mask && (pad.layer_mask & layer_mask) == 0)
            || (!ctx.use_mask && !pad.layers.iter().any(|l| l == layer))
        {
            continue;
        }
        let mut req = td_clr.pair(pad.clr, base_clr, None);
        if let Some(v) = ctx.voltage.as_ref() {
            let (surf, _) = v.surface(layer, false, v.pad_exposed(pad, layer));
            req = v.clamp_req(board, net, &pad.net, surf, req);
        }
        if td_shape.violates_clearance(&pad.shape, req).is_some() {
            return false;
        }
    }

    ctx.via_grid.query_with(q, scratch, cands);
    for &vi in cands.iter() {
        let via = &ctx.vias[vi];
        if same_named_net(net, &via.net)
            || !via.bbox.intersects(q)
            || (ctx.use_mask && (via.layer_mask & layer_mask) == 0)
            || (!ctx.use_mask && !board.vias[vi].touches_layer(layer, &board.layers))
        {
            continue;
        }
        let mut req = td_clr.pair(via.clr, base_clr, None);
        if let Some(v) = ctx.voltage.as_ref() {
            let (surf, _) = v.surface(layer, false, v.via_exposed(via, layer));
            req = v.clamp_req(board, net, &via.net, surf, req);
        }
        if td_shape.violates_clearance(&via.shape, req).is_some() {
            return false;
        }
    }

    ctx.drill_grid.query_with(q, scratch, cands);
    for &di in cands.iter() {
        let d = &ctx.drills[di];
        if (!d.is_npth && same_named_net(&d.net, net))
            || !d.bbox.intersects(q)
            || (ctx.use_mask && (d.layer_mask & layer_mask) == 0)
            || (!ctx.use_mask && !d.layers.iter().any(|l| l == layer))
        {
            continue;
        }
        let mut req = d.clr.pair(td_clr, base_clr, None).max(hole_clr);
        if let Some(v) = ctx.voltage.as_ref()
            && !d.is_npth
            && let Some(pi) = d.pad_idx
        {
            let tp = &ctx.pads[pi];
            let covers = if ctx.use_mask {
                (tp.layer_mask & layer_mask) != 0
            } else {
                tp.layers.iter().any(|l| l == layer)
            };
            if !covers {
                let (surf, _) = v.surface(layer, true, false);
                req = v.clamp_req(board, &d.net, net, surf, req);
            }
        }
        if td_shape.violates_clearance(&d.shape, req).is_some() {
            return false;
        }
    }

    ctx.td_grid.query_with(q, scratch, cands);
    for &ci in cands.iter() {
        let other = &ctx.committed[ci];
        if other.layer_idx != layer_idx
            || same_named_net(net, &other.net)
            || !other.bbox.intersects(q)
        {
            continue;
        }
        let mut req = if let Some(rule) = board.diff_pair_for_nets(net, &other.net) {
            board.diff_pair_gap_nm(rule)
        } else {
            td_clr.pair(other.clr, base_clr, None)
        };
        if let Some(v) = ctx.voltage.as_ref() {
            let (surf, _) = v.surface(layer, false, false);
            req = v.clamp_req(board, net, &other.net, surf, req);
        }
        if td_shape.violates_clearance(&other.shape, req).is_some() {
            return false;
        }
    }

    if let Some(m2c) = ctx.m2c_nm {
        let mask_opt = match layer.as_str() {
            "F.Cu" => ctx.top_mask.as_ref(),
            "B.Cu" => ctx.bot_mask.as_ref(),
            _ => None,
        };
        if let Some(idx) = mask_opt
            && idx.collides(
                td_shape,
                td_bb,
                m2c,
                |n| same_named_net(n, net),
                scratch,
                cands,
            )
        {
            return false;
        }
    }

    for pour in &ctx.prebaked_pours {
        if pour.layer_idx != Some(layer_idx)
            || same_named_net(pour.net, net)
            || !pour.bbox.intersects(q)
        {
            continue;
        }
        let mut req = pour
            .clr
            .pour_pair(pour.clearance_override, td_clr, base_clr);
        if let Some(v) = ctx.voltage.as_ref() {
            let (surf, _) = v.surface(layer, false, false);
            req = v.clamp_req(board, pour.net, net, surf, req);
        }
        let hit = if req > 0 {
            pour.indexed.dist_to_shape_bounded(td_shape, req) < req as f64 - EPS_NM
        } else {
            pour.indexed.overlaps_shape(pour.poly, td_shape)
        };
        if hit {
            return false;
        }
    }

    true
}

pub fn generate_teardrops(board: &mut BoardIr) -> Result<TeardropReport, String> {
    let cfg = board.teardrops.clone();
    if !cfg.enabled {
        return Ok(TeardropReport::default());
    }
    generate_teardrops_with_config(board, &cfg)
}

pub fn generate_teardrops_with_config(
    board: &mut BoardIr,
    cfg: &TeardropConfig,
) -> Result<TeardropReport, String> {
    generate_teardrops_with_options(board, cfg, false)
}

/// Generates DRC-clean teardrops, optionally checking pre-existing `filled_pours` even when `board.pours` is non-empty.
pub fn generate_teardrops_with_options(
    board: &mut BoardIr,
    cfg: &TeardropConfig,
    check_existing_pours: bool,
) -> Result<TeardropReport, String> {
    let t0 = Instant::now();
    validate_teardrops(cfg)?;
    board.filled_teardrops.clear();

    let cu_layers = board.copper_layer_names();
    let pads = collect_pads(board, &cu_layers);
    let pad_grid = SpatialGrid::new(
        pads.iter()
            .map(|p| pad_query_bbox(p.bbox, p.drill_shape.as_ref())),
        2_000_000,
    );
    let tracks = collect_tracks(board, &cu_layers);
    let track_grid = SpatialGrid::new(tracks.iter().map(|t| t.bbox), 2_000_000);
    let vias = collect_vias(board, &cu_layers);
    let via_grid = SpatialGrid::new(vias.iter().map(|v| v.bbox), 2_000_000);
    let drills = collect_drills(board, &pads, &vias, &cu_layers);
    let drill_grid = SpatialGrid::new(drills.iter().map(|d| d.bbox), 2_000_000);
    let keepouts = collect_keepouts(board);
    let keepout_grid = SpatialGrid::new(keepouts.iter().map(|k| k.bbox), 2_000_000);
    let edge_idx = BoardEdgeIndex::new(board);
    let prebaked_pours =
        if (check_existing_pours || board.pours.is_empty()) && !board.filled_pours.is_empty() {
            collect_pours(board)
        } else {
            Vec::new()
        };
    let max_clr = compute_max_clearance(board, &prebaked_pours);
    let voltage = VoltageCtx::new(board, &cu_layers);
    let query_clr = voltage
        .as_ref()
        .map_or(max_clr, |v| max_clr.max(v.max_v_clr_nm));
    let (m2c_nm, top_mask, bot_mask) = MaskIndex::build_pair(board, &cu_layers, &pads, Some(&vias));

    let junctions = collect_junctions(board, &cu_layers, &pads, &vias, &pad_grid, &via_grid, cfg);

    let mut ctx = TdCtx {
        use_mask: cu_layers.len() <= 64,
        cu_layers: &cu_layers,
        pads,
        pad_grid,
        tracks,
        track_grid,
        vias,
        via_grid,
        drills,
        drill_grid,
        keepouts,
        keepout_grid,
        edge_idx,
        prebaked_pours,
        m2c_nm,
        top_mask,
        bot_mask,
        voltage,
        query_clr,
        committed: Vec::new(),
        td_grid: SpatialGrid::new_dynamic(2_000_000),
    };

    let mut rep = TeardropReport::default();
    let mut scratch = GridQueryScratch::default();
    let mut cands = Vec::new();
    let mut out_teardrops = Vec::new();

    for j in junctions {
        let poly_cs = match j.target_ref {
            TargetRef::Pad(pi) if !matches!(ctx.pads[pi].shape, ResolvedShape::Circle { .. }) => {
                match PolyPadCrossSection::compute(&ctx.pads[pi].shape, &j) {
                    Some(cs) => Some(cs),
                    None => continue,
                }
            }
            _ => None,
        };
        let td_clr = NetClearance::of(board, &j.net);
        let mut too_wide = false;
        let mut had_valid_geom = false;
        let mut chosen: Option<(Vec<crate::ir::Pt>, ResolvedShape, BBoxNm, usize)> = None;

        for (si, &scale) in SHRINK_SCALES.iter().enumerate() {
            let res = match j.target_ref {
                TargetRef::Via(vi) => {
                    build_circle_teardrop(ctx.vias[vi].pos, ctx.vias[vi].dia / 2, &j, cfg, scale)
                }
                TargetRef::Pad(pi) => match ctx.pads[pi].shape {
                    ResolvedShape::Circle { center, radius } => {
                        build_circle_teardrop(center, radius, &j, cfg, scale)
                    }
                    _ => build_poly_teardrop(
                        poly_cs.as_ref().expect("poly_cs computed"),
                        ctx.pads[pi].min_dim_nm,
                        &j,
                        cfg,
                        si,
                        scale,
                    ),
                },
            };
            match res {
                TeardropGeom::Poly(verts) => {
                    had_valid_geom = true;
                    let td_shape = ResolvedShape::polygon(verts.clone());
                    let td_bb = td_shape.bbox();
                    if check_teardrop_clear(
                        board,
                        &ctx,
                        &j.net,
                        td_clr,
                        j.layer_idx,
                        &td_shape,
                        td_bb,
                        &mut scratch,
                        &mut cands,
                    ) {
                        chosen = Some((verts, td_shape, td_bb, si));
                        break;
                    }
                }
                TeardropGeom::TooWide => {
                    if si == 0 {
                        too_wide = true;
                        break;
                    }
                }
                TeardropGeom::Skip => {}
            }
        }

        if too_wide {
            rep.skipped_too_wide += 1;
            continue;
        }
        let Some((verts, shape, bbox, scale_idx)) = chosen else {
            if had_valid_geom {
                rep.skipped_clearance += 1;
            }
            continue;
        };

        let target = match j.target_ref {
            TargetRef::Pad(_) => {
                rep.pad_teardrops += 1;
                TeardropTarget::Pad
            }
            TargetRef::Via(_) => {
                rep.via_teardrops += 1;
                TeardropTarget::Via
            }
        };
        if scale_idx > 0 {
            rep.shrunk_count += 1;
        }
        rep.teardrops_added += 1;

        let idx = ctx.committed.len();
        ctx.td_grid.insert(idx, bbox);
        ctx.committed.push(CommittedTd {
            net: j.net.clone(),
            layer_idx: j.layer_idx,
            clr: td_clr,
            shape,
            bbox,
        });
        out_teardrops.push(Teardrop {
            net: j.net,
            layer: ctx.cu_layers[j.layer_idx].clone(),
            target,
            anchor: j.anchor,
            poly: verts,
        });
    }

    drop(ctx);
    board.filled_teardrops = out_teardrops;
    rep.elapsed_ms = t0.elapsed().as_millis();
    Ok(rep)
}
