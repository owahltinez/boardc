use std::time::Instant;

use clipper2_rust::{EndType, JoinType};
use serde::{Deserialize, Serialize};

use crate::drc_scene::{NetClearance, all_cu_mask, layer_mask_for_list};
use crate::geom::{
    GridQueryScratch, ensure_ccw, paths64_to_polys, point_in_polygon, pts_to_path64,
};
use crate::ir::{BBoxNm, BoardIr, Nm, Pt, Via, ViaStitchMode, ViaStitchSpec, same_named_net};
use crate::shapes::ResolvedShape;
use crate::spec_validate::validate_via_stitching;
use crate::stitch_check::{CandStatus, check_candidate};
use crate::stitch_ctx::{ProbePour, StitchCtx, build_probe_pours, make_zones_scratch};
use crate::zone_scene::ARC_TOLERANCE;
use crate::zones::fill_zones;

const CHOKE_BATCH_SIZE: usize = 32;

#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct ViaStitchSpecReport {
    pub net: String,
    pub mode: ViaStitchMode,
    pub vias_added: usize,
    pub skipped_plane: usize,
    pub skipped_edge: usize,
    pub skipped_keepout: usize,
    pub skipped_clearance: usize,
    pub skipped_choke: usize,
}

#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct ViaStitchReport {
    pub total_vias_added: usize,
    pub specs: Vec<ViaStitchSpecReport>,
    pub chokes_after: usize,
    pub elapsed_ms: u128,
}

fn resolve_via_dims(board: &BoardIr, spec: &ViaStitchSpec) -> (Nm, Nm) {
    let (base_dia, base_drill) = board.net_via_dims(&spec.net);
    let drill = spec.via_drill_nm.unwrap_or(base_drill);
    let dia = spec
        .via_dia_nm
        .unwrap_or(base_dia)
        .max(drill + 2 * board.rules.min_annular_ring_nm);
    (dia, drill)
}

fn emit_ring_points(ring: &[Pt], pitch_nm: Nm, out: &mut Vec<Pt>) {
    let n = ring.len();
    if n < 3 {
        return;
    }
    let mut edge_lens = Vec::with_capacity(n);
    let mut perim = 0.0_f64;
    for i in 0..n {
        let len = ring[i].dist(ring[(i + 1) % n]);
        edge_lens.push(len);
        perim += len;
    }
    if perim < 1.0 {
        return;
    }
    let count = (perim / pitch_nm as f64).floor().max(1.0) as usize;
    let step = perim / count as f64;
    let mut edge_idx = 0usize;
    let mut edge_start = 0.0_f64;
    for k in 0..count {
        let target = k as f64 * step;
        while edge_idx + 1 < n && edge_start + edge_lens[edge_idx] <= target {
            edge_start += edge_lens[edge_idx];
            edge_idx += 1;
        }
        let a = ring[edge_idx];
        let b = ring[(edge_idx + 1) % n];
        let len = edge_lens[edge_idx];
        let t = if len > 0.0 {
            ((target - edge_start) / len).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let x = a.x + ((b.x - a.x) as f64 * t).round() as Nm;
        let y = a.y + ((b.y - a.y) as f64 * t).round() as Nm;
        out.push(Pt::new(x, y));
    }
}

fn generate_candidates(
    board: &BoardIr,
    spec: &ViaStitchSpec,
    via_dia: Nm,
    cu_layers: &[String],
    use_mask: bool,
    target_layer_mask: u64,
    probe_pours: &[ProbePour],
) -> Vec<Pt> {
    let mut pts = Vec::new();
    match spec.mode {
        ViaStitchMode::Perimeter => {
            if board.outline.len() < 3 {
                return pts;
            }
            let inset = spec
                .edge_offset_nm
                .unwrap_or(board.rules.edge_clearance_nm + via_dia / 2 + 100_000);
            let mut outline = board.outline.clone();
            ensure_ccw(&mut outline);
            let rings = clipper2_rust::inflate_paths_64(
                &vec![pts_to_path64(&outline)],
                -(inset as f64),
                JoinType::Miter,
                EndType::Polygon,
                4.0,
                ARC_TOLERANCE,
            );
            for ring in paths64_to_polys(&rings) {
                emit_ring_points(&ring, spec.pitch_nm, &mut pts);
            }
        }
        ViaStitchMode::Grid | ViaStitchMode::Staggered => {
            let mut bb: Option<BBoxNm> = None;
            for pp in probe_pours {
                let layer_ok = if use_mask {
                    (target_layer_mask & (1u64 << pp.layer_idx)) != 0
                } else {
                    spec.layers.is_empty()
                        || spec.layers.iter().any(|l| l == &cu_layers[pp.layer_idx])
                };
                if pp.net == spec.net && layer_ok {
                    let b = pp.indexed.outer.bbox;
                    bb = Some(bb.map_or(b, |acc| acc.union(b)));
                }
            }
            let Some(mut area_bb) = bb else {
                return pts;
            };
            if board.outline.len() >= 3 {
                let inset = spec
                    .edge_offset_nm
                    .unwrap_or(board.rules.edge_clearance_nm + via_dia / 2);
                let ob = BBoxNm::from_pts(&board.outline);
                let ob_shrunk = BBoxNm::new(
                    ob.min_x + inset,
                    ob.min_y + inset,
                    ob.max_x - inset,
                    ob.max_y - inset,
                );
                let Some(clipped) = area_bb.intersect(ob_shrunk) else {
                    return pts;
                };
                area_bb = clipped;
            }
            if !spec.region.is_empty() {
                let rb = BBoxNm::from_pts(&spec.region);
                let Some(clipped) = area_bb.intersect(rb) else {
                    return pts;
                };
                area_bb = clipped;
            }
            let w = area_bb.width();
            let h = area_bb.height();
            let dx = spec.pitch_nm;
            let dy = if spec.mode == ViaStitchMode::Staggered {
                ((spec.pitch_nm as f64) * 3.0_f64.sqrt() * 0.5).ceil() as Nm
            } else {
                spec.pitch_nm
            };
            let nx = (w / dx) + 1;
            let ny = (h / dy) + 1;
            let x0 = area_bb.min_x + (w - (nx - 1) * dx) / 2;
            let y0 = area_bb.min_y + (h - (ny - 1) * dy) / 2;
            for iy in 0..ny {
                let y = y0 + iy * dy;
                if spec.mode == ViaStitchMode::Staggered && (iy & 1) == 1 {
                    let shift = dx / 2;
                    if x0 - shift >= area_bb.min_x {
                        pts.push(Pt::new(x0 - shift, y));
                    }
                    for ix in 0..nx {
                        let x = x0 + ix * dx + shift;
                        if x <= area_bb.max_x {
                            pts.push(Pt::new(x, y));
                        }
                    }
                } else {
                    for ix in 0..nx {
                        pts.push(Pt::new(x0 + ix * dx, y));
                    }
                }
            }
        }
    }
    pts
}

fn commit_via(board: &BoardIr, ctx: &mut StitchCtx<'_>, via: Via, clr: NetClearance) {
    let idx = ctx.all_vias.len();
    let bb = BBoxNm::from_pt(via.pos, via.diameter / 2);
    if !via.tented && (ctx.m2c_nm.is_some() || ctx.min_bridge_nm.is_some()) {
        let mask_r = (via.diameter + 2 * board.rules.mask_expansion_nm) / 2;
        if mask_r > 0 {
            let m_shape = ResolvedShape::Circle {
                center: via.pos,
                radius: mask_r,
            };
            let m_bb = BBoxNm::from_pt(via.pos, mask_r);
            if ctx.has_f_cu {
                let mi = ctx.added_top_mask.len();
                ctx.added_top_mask
                    .push((via.net.clone(), m_shape.clone(), m_bb));
                ctx.added_top_mask_grid.insert(mi, m_bb);
            }
            if ctx.has_b_cu {
                let mi = ctx.added_bot_mask.len();
                ctx.added_bot_mask.push((via.net.clone(), m_shape, m_bb));
                ctx.added_bot_mask_grid.insert(mi, m_bb);
            }
        }
    }
    ctx.via_bboxes.push(bb);
    ctx.via_grid.insert(idx, bb);
    ctx.all_vias.push(via.clone());
    ctx.via_clrs.push(clr);
    ctx.added_vias.push(via);
}

struct ChokeState<'a> {
    scratch: &'a mut BoardIr,
    base_vias: usize,
    baseline: usize,
    last_chokes: &'a mut Option<usize>,
}

fn eval_chokes(scratch: &mut BoardIr, base_vias: usize, committed: &[Via], batch: &[Via]) -> usize {
    scratch.vias.truncate(base_vias);
    scratch.vias.extend(committed.iter().cloned());
    scratch.vias.extend(batch.iter().cloned());
    fill_zones(scratch).chokes.len()
}

fn commit_with_choke_avoidance(
    board: &BoardIr,
    ctx: &mut StitchCtx<'_>,
    cs: &mut ChokeState<'_>,
    batch: &[Via],
    spec_clr: NetClearance,
    rep: &mut ViaStitchSpecReport,
) -> usize {
    if batch.is_empty() {
        return 0;
    }
    let c = eval_chokes(cs.scratch, cs.base_vias, &ctx.added_vias, batch);
    if c <= cs.baseline {
        for v in batch {
            commit_via(board, ctx, v.clone(), spec_clr);
        }
        *cs.last_chokes = Some(c);
        rep.vias_added += batch.len();
        return batch.len();
    }
    if batch.len() == 1 {
        rep.skipped_choke += 1;
        return 0;
    }
    let mid = batch.len() / 2;
    let a = commit_with_choke_avoidance(board, ctx, cs, &batch[..mid], spec_clr, rep);
    let b = commit_with_choke_avoidance(board, ctx, cs, &batch[mid..], spec_clr, rep);
    a + b
}

pub fn stitch_vias(board: &mut BoardIr) -> Result<ViaStitchReport, String> {
    let specs = board.via_stitching.clone();
    stitch_vias_with_specs(board, &specs)
}

pub fn stitch_vias_with_specs(
    board: &mut BoardIr,
    specs: &[ViaStitchSpec],
) -> Result<ViaStitchReport, String> {
    stitch_vias_with_options(board, specs, false)
}

/// Runs via stitching, optionally checking pre-existing `filled_pours` even when `board.pours` is non-empty.
pub fn stitch_vias_with_options(
    board: &mut BoardIr,
    specs: &[ViaStitchSpec],
    check_existing_pours: bool,
) -> Result<ViaStitchReport, String> {
    let t0 = Instant::now();
    let cu_layers = board.copper_layer_names();
    validate_via_stitching(
        specs,
        &cu_layers,
        &board.rules,
        &board.net_classes,
        &board.nets,
    )?;
    if specs.is_empty() || cu_layers.len() < 2 {
        return Ok(ViaStitchReport {
            elapsed_ms: t0.elapsed().as_millis(),
            ..Default::default()
        });
    }

    let mut ctx = StitchCtx::new(board, &cu_layers, specs, check_existing_pours);
    let mut choke_scratch = (!board.pours.is_empty()).then(|| make_zones_scratch(board));
    let base_vias = board.vias.len();
    let mut last_chokes: Option<usize> = None;

    let mut scratch = GridQueryScratch::default();
    let mut cands = Vec::new();
    let mut spec_reports = Vec::with_capacity(specs.len());
    let mut total_vias_added = 0usize;
    let mut prev_added = 0usize;
    let mut prev_checked_chokes = false;

    for spec in specs {
        if prev_added > 0 && !board.pours.is_empty() {
            ctx.probe_pours = build_probe_pours(board, ctx.cu_layers, &ctx.added_vias);
            if !prev_checked_chokes {
                last_chokes = None;
            }
        }

        let mut rep = ViaStitchSpecReport {
            net: spec.net.clone(),
            mode: spec.mode,
            ..Default::default()
        };
        let target_mask = if spec.layers.is_empty() {
            all_cu_mask(ctx.cu_layers)
        } else {
            layer_mask_for_list(&spec.layers, ctx.cu_layers)
        };
        let target_count = if spec.layers.is_empty() {
            ctx.cu_layers.len()
        } else {
            spec.layers.len()
        };
        if target_count < 2 {
            spec_reports.push(rep);
            prev_added = 0;
            continue;
        }
        let max_allowed = board
            .constraints
            .max_vias
            .iter()
            .filter(|r| r.nets.iter().any(|n| same_named_net(n, &spec.net)))
            .map(|r| r.max_vias)
            .min();
        let current_net_vias = ctx
            .all_vias
            .iter()
            .filter(|v| same_named_net(&v.net, &spec.net))
            .count();
        let mut remaining_budget =
            max_allowed.map_or(usize::MAX, |m| m.saturating_sub(current_net_vias));
        if remaining_budget == 0 {
            spec_reports.push(rep);
            prev_added = 0;
            continue;
        }

        let (via_dia, via_drill) = resolve_via_dims(board, spec);
        let spec_clr = NetClearance::of(board, &spec.net);
        let mut region_ccw = spec.region.clone();
        if region_ccw.len() >= 3 {
            ensure_ccw(&mut region_ccw);
        }
        let candidates = generate_candidates(
            board,
            spec,
            via_dia,
            ctx.cu_layers,
            ctx.use_mask,
            target_mask,
            &ctx.probe_pours,
        );
        let check_chokes = spec.avoid_plane_chokes && !board.pours.is_empty();
        let spec_baseline = if check_chokes {
            if let Some(c) = last_chokes {
                c
            } else {
                let cs = choke_scratch.as_mut().expect("pours non-empty");
                let c = eval_chokes(cs, base_vias, &ctx.added_vias, &[]);
                last_chokes = Some(c);
                c
            }
        } else {
            0
        };

        let mut batch: Vec<Via> = Vec::with_capacity(CHOKE_BATCH_SIZE);
        for pos in candidates {
            if remaining_budget == 0 {
                break;
            }
            if !region_ccw.is_empty() && !point_in_polygon(pos, &region_ccw) {
                continue;
            }
            match check_candidate(
                board,
                &ctx,
                spec,
                spec_clr,
                pos,
                via_dia,
                via_drill,
                target_mask,
                &batch,
                &mut scratch,
                &mut cands,
            ) {
                CandStatus::Ok => {
                    let via = Via {
                        net: spec.net.clone(),
                        pos,
                        diameter: via_dia,
                        drill: via_drill,
                        layers: ctx.through_span.clone(),
                        locked: true,
                        tented: spec.tented,
                    };
                    if check_chokes {
                        batch.push(via);
                        if batch.len() >= CHOKE_BATCH_SIZE || batch.len() >= remaining_budget {
                            let mut cs = ChokeState {
                                scratch: choke_scratch.as_mut().expect("pours non-empty"),
                                base_vias,
                                baseline: spec_baseline,
                                last_chokes: &mut last_chokes,
                            };
                            let added = commit_with_choke_avoidance(
                                board, &mut ctx, &mut cs, &batch, spec_clr, &mut rep,
                            );
                            remaining_budget -= added;
                            batch.clear();
                        }
                    } else {
                        commit_via(board, &mut ctx, via, spec_clr);
                        last_chokes = None;
                        rep.vias_added += 1;
                        remaining_budget -= 1;
                    }
                }
                CandStatus::Plane => rep.skipped_plane += 1,
                CandStatus::Edge => rep.skipped_edge += 1,
                CandStatus::Keepout => rep.skipped_keepout += 1,
                CandStatus::Clearance => rep.skipped_clearance += 1,
            }
        }
        if check_chokes && !batch.is_empty() && remaining_budget > 0 {
            let mut cs = ChokeState {
                scratch: choke_scratch.as_mut().expect("pours non-empty"),
                base_vias,
                baseline: spec_baseline,
                last_chokes: &mut last_chokes,
            };
            commit_with_choke_avoidance(board, &mut ctx, &mut cs, &batch, spec_clr, &mut rep);
        }
        prev_added = rep.vias_added;
        prev_checked_chokes = check_chokes;
        total_vias_added += rep.vias_added;
        spec_reports.push(rep);
    }

    let added_vias = std::mem::take(&mut ctx.added_vias);
    drop(ctx);
    let chokes_after = if let Some(cs) = choke_scratch.as_mut() {
        last_chokes.unwrap_or_else(|| eval_chokes(cs, base_vias, &added_vias, &[]))
    } else {
        0
    };
    board.vias.extend(added_vias);

    Ok(ViaStitchReport {
        total_vias_added,
        specs: spec_reports,
        chokes_after,
        elapsed_ms: t0.elapsed().as_millis(),
    })
}
