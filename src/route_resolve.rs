use std::collections::{HashMap, HashSet};
use std::sync::Arc;
use std::sync::atomic::AtomicBool;
use std::time::{Duration, Instant};

use viahop::{Board as ViahopBoard, LengthConstraints};

use crate::drc::{RepairDrcStatic, Severity, Violation, ViolationKind, check_repair_drc};
use crate::drc_scene::PadItem;
use crate::drc_voltage::VoltageCtx;
use crate::geom::{point_in_polygon, point_to_polygon_dist, point_to_polygon_edge_dist};
use crate::ir::{BoardIr, FilledPour, LayerKind, Nm, PourPoly, Pt, um};
use crate::route::{
    PhaseAccum, PrunePours, RouteOptions, expand_net_filter, net_is_eligible,
    prune_dead_end_stubs_on_board, run_viahop_phase,
};
use crate::route_bridge::{pad_via_keepout, pad_via_keepout_shape, to_viahop_board_with_layers};
use crate::route_resolve_pofv::{
    ConflictTarget, find_host_smd_pad, generate_pofv_containment_candidates,
    generate_pofv_relocation_candidates, shift_via_and_endpoints,
};
use crate::route_spans::plan_span_phases;

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct ConflictScore {
    unconnected_pairs: usize,
    copper_errors: usize,
    total_errors: usize,
    pofv_warnings: usize,
}

#[derive(Clone, Copy)]
pub(crate) enum RoutedRef {
    Track(usize),
    Via(usize),
}

pub(crate) fn parse_routed_ref(item: &str) -> Option<RoutedRef> {
    if let Some(s) = item.strip_prefix("track#") {
        s.parse().ok().map(RoutedRef::Track)
    } else {
        item.strip_prefix("via#")
            .and_then(|s| s.parse().ok())
            .map(RoutedRef::Via)
    }
}

pub(crate) fn is_unlocked_routed_item(board: &BoardIr, item: &str) -> bool {
    match parse_routed_ref(item) {
        Some(RoutedRef::Track(i)) => board.tracks.get(i).is_some_and(|t| !t.locked),
        Some(RoutedRef::Via(i)) => board.vias.get(i).is_some_and(|v| !v.locked),
        None => false,
    }
}

fn is_routed_copper_kind(kind: ViolationKind) -> bool {
    matches!(
        kind,
        ViolationKind::Clearance
            | ViolationKind::VoltageClearance
            | ViolationKind::CurrentCapacity
            | ViolationKind::SolderMaskToCopper
            | ViolationKind::HoleToHole
            | ViolationKind::DrillToCopper
            | ViolationKind::EdgeClearance
            | ViolationKind::Keepout
            | ViolationKind::ViaAtSmd
            | ViolationKind::MinTraceWidth
            | ViolationKind::DiffPairGap
            | ViolationKind::TrackDangling
            | ViolationKind::ViaDangling
    )
}

fn pour_poly_covers_pt(poly: &PourPoly, pt: Pt, tol: f64) -> bool {
    if poly.outer.len() < 3 {
        return false;
    }
    if point_in_polygon(pt, &poly.outer) {
        if let Some(hole) = poly.holes.iter().find(|h| point_in_polygon(pt, h)) {
            point_to_polygon_edge_dist(pt, hole) <= tol
        } else {
            true
        }
    } else {
        point_to_polygon_edge_dist(pt, &poly.outer) <= tol
    }
}

pub(crate) fn violation_covered_by_pending_pour(
    board: &BoardIr,
    v: &Violation,
    stripped_pours: &[FilledPour],
) -> bool {
    if v.net_a.is_empty() {
        return false;
    }
    let (pt, tol, via_ref) = match v.kind {
        ViolationKind::TrackDangling => {
            let half_w = match parse_routed_ref(&v.item_a) {
                Some(RoutedRef::Track(ti)) => board.tracks.get(ti).map_or(0, |t| t.width / 2),
                _ => 0,
            };
            (v.pos_nm, half_w as f64 + 1.0, None)
        }
        ViolationKind::ViaDangling => {
            let Some(RoutedRef::Via(vi)) = parse_routed_ref(&v.item_a) else {
                return false;
            };
            let Some(via) = board.vias.get(vi) else {
                return false;
            };
            (via.pos, (via.diameter / 2) as f64 + 1.0, Some(via))
        }
        _ => return false,
    };
    let layer_ok = |layer: &str| match via_ref {
        Some(via) => via.touches_layer(layer, &board.layers),
        None => layer == v.layer,
    };
    board.pours.iter().any(|p| {
        p.net == v.net_a
            && layer_ok(&p.layer)
            && p.outline.len() >= 3
            && point_to_polygon_dist(pt, &p.outline) <= tol
    }) || stripped_pours.iter().any(|fp| {
        fp.net == v.net_a
            && layer_ok(&fp.layer)
            && fp
                .polys
                .iter()
                .any(|poly| pour_poly_covers_pt(poly, pt, tol))
    })
}

fn is_clearance_conflict_kind(kind: ViolationKind) -> bool {
    matches!(
        kind,
        ViolationKind::Clearance
            | ViolationKind::VoltageClearance
            | ViolationKind::DrillToCopper
            | ViolationKind::HoleToHole
            | ViolationKind::SolderMaskToCopper
    )
}

fn violation_touches_unlocked(board: &BoardIr, v: &Violation) -> bool {
    is_unlocked_routed_item(board, &v.item_a)
        || v.item_b
            .as_deref()
            .is_some_and(|b| is_unlocked_routed_item(board, b))
        || (v.kind == ViolationKind::DiffPairGap
            && board
                .tracks
                .iter()
                .any(|t| !t.locked && (t.net == v.net_a || t.net == v.net_b)))
}

fn unlocked_item_eligible(
    board: &BoardIr,
    item: &str,
    exact_targets: Option<&HashSet<String>>,
    ignored: &HashSet<String>,
) -> bool {
    let net = match parse_routed_ref(item) {
        Some(RoutedRef::Track(i)) => board
            .tracks
            .get(i)
            .filter(|t| !t.locked)
            .map(|t| t.net.as_str()),
        Some(RoutedRef::Via(i)) => board
            .vias
            .get(i)
            .filter(|v| !v.locked)
            .map(|v| v.net.as_str()),
        None => None,
    };
    net.is_some_and(|n| net_is_eligible(board, ignored, exact_targets, n))
}

pub(crate) fn count_unlocked_routed_drc_errors_in_viols(
    board: &BoardIr,
    viols: &[Violation],
    targets: Option<&HashSet<String>>,
    ignored: &HashSet<String>,
    zones_active: bool,
    stripped_pours: &[FilledPour],
) -> usize {
    let exact_targets = expand_net_filter(board, targets);
    let exact_ref = exact_targets.as_ref();
    viols
        .iter()
        .filter(|v| {
            v.severity == Severity::Error
                && is_routed_copper_kind(v.kind)
                && (zones_active || !violation_covered_by_pending_pour(board, v, stripped_pours))
                && (unlocked_item_eligible(board, &v.item_a, exact_ref, ignored)
                    || v.item_b
                        .as_deref()
                        .is_some_and(|b| unlocked_item_eligible(board, b, exact_ref, ignored))
                    || (v.kind == ViolationKind::DiffPairGap
                        && ((net_is_eligible(board, ignored, exact_ref, &v.net_a)
                            && board.tracks.iter().any(|t| !t.locked && t.net == v.net_a))
                            || (net_is_eligible(board, ignored, exact_ref, &v.net_b)
                                && board.tracks.iter().any(|t| !t.locked && t.net == v.net_b)))))
        })
        .count()
}

struct SignalPourGuard<'a> {
    board: &'a mut BoardIr,
    saved: Vec<FilledPour>,
    orig_via_at_smd: bool,
}

impl<'a> SignalPourGuard<'a> {
    fn strip(board: &'a mut BoardIr, via_at_smd_ov: Option<bool>) -> Self {
        let orig_via_at_smd = board.rules.via_at_smd;
        if let Some(v) = via_at_smd_ov {
            board.rules.via_at_smd = v;
        }
        let eff = board.effective_layers();
        let mut kept = Vec::with_capacity(board.filled_pours.len());
        let mut saved = Vec::new();
        for fp in std::mem::take(&mut board.filled_pours) {
            if eff
                .iter()
                .any(|l| l.name == fp.layer && l.kind == LayerKind::Plane)
            {
                kept.push(fp);
            } else {
                saved.push(fp);
            }
        }
        board.filled_pours = kept;
        Self {
            board,
            saved,
            orig_via_at_smd,
        }
    }

    fn split_mut(&mut self) -> (&mut BoardIr, &[FilledPour]) {
        (self.board, &self.saved)
    }
}

impl Drop for SignalPourGuard<'_> {
    fn drop(&mut self) {
        self.board.filled_pours.append(&mut self.saved);
        self.board.rules.via_at_smd = self.orig_via_at_smd;
    }
}

pub(crate) fn count_unlocked_routed_drc_errors(
    board: &mut BoardIr,
    targets: Option<&HashSet<String>>,
    ignored: &HashSet<String>,
    via_at_smd: Option<bool>,
) -> usize {
    let mut guard = SignalPourGuard::strip(board, via_at_smd);
    let (board, saved_pours) = guard.split_mut();
    let static_ctx = RepairDrcStatic::new(board);
    let viols = check_repair_drc(board, &static_ctx);
    count_unlocked_routed_drc_errors_in_viols(board, &viols, targets, ignored, false, saved_pours)
}

fn partition_targets_by_span(
    board: &BoardIr,
    vboard: &ViahopBoard,
    targets: HashSet<String>,
) -> Vec<(Option<Vec<usize>>, HashSet<String>)> {
    let Some(plan) = plan_span_phases(board, vboard, Some(&targets)) else {
        return vec![(None, targets)];
    };
    let mut batches = Vec::new();
    for (layers, nets) in plan.groups {
        let sub: HashSet<String> = nets.into_iter().filter(|n| targets.contains(n)).collect();
        if !sub.is_empty() {
            batches.push((Some(layers), sub));
        }
    }
    let unr: HashSet<String> = plan
        .unrestricted
        .into_iter()
        .filter(|n| targets.contains(n))
        .collect();
    if !unr.is_empty() {
        batches.push((None, unr));
    }
    batches
}

struct ResolveCtx<'a> {
    vboard: &'a ViahopBoard,
    cfg: &'a RouteOptions,
    eff_ignored: &'a HashSet<String>,
    eff_reroute: Option<HashSet<String>>,
    length_constraints: &'a LengthConstraints,
    deadline: Option<Instant>,
    stop_flag: Option<&'a Arc<AtomicBool>>,
    static_ctx: &'a RepairDrcStatic,
    saved_pours: &'a [FilledPour],
}

impl ResolveCtx<'_> {
    fn stopped(&self) -> bool {
        viahop::signal::stop_requested(self.stop_flag)
            || self.deadline.is_some_and(|dl| {
                dl.saturating_duration_since(Instant::now()) < Duration::from_secs(1)
            })
    }

    fn is_effective_error(&self, board: &BoardIr, v: &Violation) -> bool {
        v.severity == Severity::Error
            && !violation_covered_by_pending_pour(board, v, self.saved_pours)
    }

    fn evaluate(&self, board: &BoardIr) -> (ConflictScore, Vec<Violation>) {
        let viols = check_repair_drc(board, self.static_ctx);
        let mut unconnected_pairs = 0usize;
        let mut copper_errors = 0usize;
        let mut total_errors = 0usize;
        let mut pofv_warnings = 0usize;
        for v in &viols {
            if !self.is_effective_error(board, v) {
                if v.severity == Severity::Warning
                    && v.kind == ViolationKind::ViaAtSmd
                    && unlocked_item_eligible(
                        board,
                        &v.item_a,
                        self.eff_reroute.as_ref(),
                        self.eff_ignored,
                    )
                {
                    pofv_warnings += 1;
                }
                continue;
            }
            if v.kind == ViolationKind::OpenNet {
                unconnected_pairs += 1;
            } else {
                if is_routed_copper_kind(v.kind) && violation_touches_unlocked(board, v) {
                    copper_errors += 1;
                }
                total_errors += 1;
            }
        }
        (
            ConflictScore {
                unconnected_pairs,
                copper_errors,
                total_errors,
                pofv_warnings,
            },
            viols,
        )
    }

    fn has_error_on_net(&self, board: &BoardIr, viols: &[Violation], net: &str) -> bool {
        !net.is_empty()
            && viols
                .iter()
                .any(|v| self.is_effective_error(board, v) && (v.net_a == net || v.net_b == net))
    }

    fn final_drc_errors(&self, board: &BoardIr, viols: &[Violation]) -> usize {
        count_unlocked_routed_drc_errors_in_viols(
            board,
            viols,
            self.cfg.reroute_nets.as_ref(),
            &self.cfg.ignored_nets,
            false,
            self.saved_pours,
        )
    }
}

enum RerouteHint<'a, 's> {
    PinVia(&'a str, Pt),
    BlockPadVias(&'a mut Vec<&'s PadItem>),
}

fn try_reroute_targets<'s>(
    ctx: &ResolveCtx<'s>,
    board: &mut BoardIr,
    targets: HashSet<String>,
    mut hint: Option<RerouteHint<'_, 's>>,
    cur_score: &mut ConflictScore,
    cur_viols: &mut Vec<Violation>,
    acc: &mut PhaseAccum,
) -> Result<bool, String> {
    if targets.is_empty() || ctx.stopped() {
        return Ok(false);
    }
    let pin_via = match hint {
        Some(RerouteHint::PinVia(n, p)) => Some((n, p)),
        _ => None,
    };
    let is_block_pad = matches!(hint, Some(RerouteHint::BlockPadVias(_)));
    let snap_tracks = board.tracks.clone();
    let snap_vias = board.vias.clone();
    let mut pinned_sigs: Vec<(Nm, Nm, (String, String))> = Vec::new();
    if let Some((vnet, vpos)) = pin_via {
        for v in &mut board.vias {
            if !v.locked && v.net == vnet && v.pos == vpos {
                v.locked = true;
                pinned_sigs.push((v.diameter, v.drill, v.layers.clone()));
            }
        }
    }
    let prune_pinned = pin_via.is_some_and(|(vnet, _)| targets.contains(vnet));
    let batches = partition_targets_by_span(board, ctx.vboard, targets.clone());
    for (active_layers, sub_targets) in batches {
        if ctx.stopped() {
            break;
        }
        let phase_timeout = ctx.deadline.map(|dl| {
            dl.saturating_duration_since(Instant::now())
                .as_secs()
                .max(1)
        });
        let (mut rebuilt, run_ignored) = if active_layers.is_some() || hint.is_some() {
            let mut phase_ignored = ctx.eff_ignored.clone();
            for n in &ctx.vboard.nets {
                if !sub_targets.contains(&n.name) {
                    phase_ignored.insert(n.name.clone());
                }
            }
            match to_viahop_board_with_layers(
                board,
                &phase_ignored,
                ctx.cfg.via_at_smd,
                active_layers.as_deref(),
            ) {
                Ok(vb) => (Some(vb), phase_ignored),
                Err(e) => {
                    board.tracks = snap_tracks;
                    board.vias = snap_vias;
                    return Err(e);
                }
            }
        } else {
            (None, ctx.eff_ignored.clone())
        };
        if let (Some(vb), Some(RerouteHint::BlockPadVias(block_pads))) =
            (rebuilt.as_mut(), hint.as_mut())
        {
            for pad in block_pads.iter() {
                let layers: Vec<usize> = pad
                    .layers
                    .iter()
                    .filter_map(|l| vb.layer_name_to_idx.get(l).copied())
                    .collect();
                if !layers.is_empty() {
                    let pad_mask_shape =
                        pad.layers.iter().find_map(|l| pad.mask_shape_for_layer(l));
                    let pad_mask_margin =
                        pad.mask_margin_nm.unwrap_or(board.rules.mask_expansion_nm);
                    let (base_dia, base_drill) = board.net_via_dims(&pad.net);
                    let (vb_dia, vb_drill) = vb
                        .net_name_to_id
                        .get(&pad.net)
                        .map(|&nid| {
                            let r = &vb.nets[nid].rules;
                            (um(r.via_radius * 2.0), um(r.via_drill))
                        })
                        .unwrap_or((base_dia, base_drill));
                    let max_drill = board
                        .resolved_via_spans_with(&pad.net, &vb.layer_names)
                        .into_iter()
                        .filter(|s| layers.iter().any(|&li| s.lo <= li && li <= s.hi))
                        .map(|s| s.via_drill_nm)
                        .max()
                        .unwrap_or(vb_drill)
                        .max(vb_drill);
                    let ko_shape = pad_via_keepout_shape(
                        &pad.shape,
                        pad_mask_shape,
                        pad_mask_margin,
                        vb_dia,
                        max_drill,
                        board.rules.min_mask_bridge_nm,
                        None,
                    );
                    let ko = pad_via_keepout(&ko_shape, layers);
                    let bb = ko.bbox;
                    let kid = vb.keepouts.len();
                    vb.keepouts.push(ko);
                    vb.keepout_index.insert(kid, bb);
                }
            }
        }
        let phase_vboard = rebuilt.as_ref().unwrap_or(ctx.vboard);
        run_viahop_phase(
            board,
            phase_vboard,
            ctx.cfg,
            run_ignored,
            Some(sub_targets),
            ctx.length_constraints.clone(),
            phase_timeout,
            !is_block_pad,
            ctx.stop_flag.cloned(),
            ctx.saved_pours,
            acc,
        );
    }
    if let Some((vnet, vpos)) = pin_via {
        for sig in pinned_sigs {
            if let Some(v) = board.vias.iter_mut().find(|v| {
                v.locked
                    && v.net == vnet
                    && v.pos == vpos
                    && (v.diameter, v.drill, &v.layers) == (sig.0, sig.1, &sig.2)
            }) {
                v.locked = false;
            }
        }
        if prune_pinned {
            prune_dead_end_stubs_on_board(
                board,
                ctx.eff_ignored,
                Some(&targets),
                PrunePours::PreZone(ctx.saved_pours),
                false,
            );
        }
    }
    let (cand_score, cand_viols) = ctx.evaluate(board);
    if cand_score < *cur_score {
        *cur_score = cand_score;
        *cur_viols = cand_viols;
        Ok(true)
    } else {
        if let Some(RerouteHint::BlockPadVias(blocked)) = hint {
            for v in &cand_viols {
                if v.kind != ViolationKind::ViaAtSmd {
                    continue;
                }
                if let Some(RoutedRef::Via(bvi)) = parse_routed_ref(&v.item_a)
                    && let Some(bvia) = board.vias.get(bvi)
                    && !bvia.locked
                    && targets.contains(&bvia.net)
                    && let Some(bpad) =
                        find_host_smd_pad(board, &ctx.static_ctx.pads, bvi, v.item_b.as_deref())
                    && !blocked.iter().any(|p| p.label == bpad.label)
                {
                    blocked.push(bpad);
                }
            }
        }
        board.tracks = snap_tracks;
        board.vias = snap_vias;
        Ok(false)
    }
}

fn is_actionable_dangling(ctx: &ResolveCtx<'_>, board: &BoardIr, v: &Violation) -> bool {
    ctx.is_effective_error(board, v)
        && matches!(
            v.kind,
            ViolationKind::ViaDangling | ViolationKind::TrackDangling
        )
        && unlocked_item_eligible(board, &v.item_a, ctx.eff_reroute.as_ref(), ctx.eff_ignored)
}

fn prune_if_dangling(
    ctx: &ResolveCtx<'_>,
    board: &mut BoardIr,
    cur_score: &mut ConflictScore,
    cur_viols: &mut Vec<Violation>,
) {
    if !cur_viols
        .iter()
        .any(|v| v.kind == ViolationKind::ViaDangling && is_actionable_dangling(ctx, board, v))
    {
        return;
    }
    let snap_tracks = board.tracks.clone();
    let snap_vias = board.vias.clone();
    let (pt, pv) = prune_dead_end_stubs_on_board(
        board,
        ctx.eff_ignored,
        ctx.eff_reroute.as_ref(),
        PrunePours::PreZone(ctx.saved_pours),
        false,
    );
    if pt > 0 || pv > 0 {
        let (score, viols) = ctx.evaluate(board);
        if score < *cur_score {
            *cur_score = score;
            *cur_viols = viols;
        } else {
            board.tracks = snap_tracks;
            board.vias = snap_vias;
        }
    }
}

fn has_actionable_conflict(ctx: &ResolveCtx<'_>, board: &BoardIr, viols: &[Violation]) -> bool {
    viols.iter().any(|v| {
        is_actionable_dangling(ctx, board, v)
            || (ctx.is_effective_error(board, v)
                && is_clearance_conflict_kind(v.kind)
                && violation_touches_unlocked(board, v)
                && (net_is_eligible(board, ctx.eff_ignored, ctx.eff_reroute.as_ref(), &v.net_a)
                    || net_is_eligible(board, ctx.eff_ignored, ctx.eff_reroute.as_ref(), &v.net_b)))
    })
}

fn collect_step1_targets(
    ctx: &ResolveCtx<'_>,
    board: &BoardIr,
    viols: &[Violation],
) -> Vec<String> {
    let mut out = Vec::new();
    let mut push = |net: &str| {
        if !out.iter().any(|n| n == net) {
            out.push(net.to_string());
        }
    };
    for v in viols {
        if is_actionable_dangling(ctx, board, v) {
            push(&v.net_a);
            continue;
        }
        if !ctx.is_effective_error(board, v)
            || !is_clearance_conflict_kind(v.kind)
            || !violation_touches_unlocked(board, v)
        {
            continue;
        }
        for item in [Some(v.item_a.as_str()), v.item_b.as_deref()]
            .into_iter()
            .flatten()
        {
            if let Some(RoutedRef::Track(ti)) = parse_routed_ref(item)
                && let Some(tr) = board.tracks.get(ti)
                && !tr.locked
                && net_is_eligible(board, ctx.eff_ignored, ctx.eff_reroute.as_ref(), &tr.net)
            {
                push(&tr.net);
            }
        }
    }
    out
}

fn shift_via_and_prune(
    ctx: &ResolveCtx<'_>,
    board: &mut BoardIr,
    via_idx: usize,
    via_net: &str,
    cand_pos: Pt,
) -> Option<usize> {
    let sig = (
        board.vias[via_idx].diameter,
        board.vias[via_idx].drill,
        board.vias[via_idx].layers.clone(),
    );
    shift_via_and_endpoints(board, via_idx, cand_pos);
    let net_target = HashSet::from([via_net.to_string()]);
    let (_, pruned_vias) = prune_dead_end_stubs_on_board(
        board,
        ctx.eff_ignored,
        Some(&net_target),
        PrunePours::PreZone(ctx.saved_pours),
        true,
    );
    if pruned_vias == 0 {
        Some(via_idx)
    } else {
        board.vias.iter().position(|v| {
            !v.locked
                && v.net == via_net
                && v.pos == cand_pos
                && (v.diameter, v.drill, &v.layers) == (sig.0, sig.1, &sig.2)
        })
    }
}

fn resolve_step0_pofv_conflicts<'s>(
    ctx: &ResolveCtx<'s>,
    board: &mut BoardIr,
    grid_step_nm: Nm,
    cur_score: &mut ConflictScore,
    cur_viols: &mut Vec<Violation>,
    acc: &mut PhaseAccum,
) -> Result<(), String> {
    let mut tried_pofv: HashSet<(String, Pt)> = HashSet::new();
    let mut blocked_pads: HashMap<String, Vec<&'s PadItem>> = HashMap::new();
    while !ctx.stopped() {
        let target = cur_viols.iter().find_map(|v| {
            if v.kind != ViolationKind::ViaAtSmd {
                return None;
            }
            let RoutedRef::Via(vi) = parse_routed_ref(&v.item_a)? else {
                return None;
            };
            let via = board.vias.get(vi)?;
            if via.locked
                || tried_pofv.contains(&(via.net.clone(), via.pos))
                || !net_is_eligible(board, ctx.eff_ignored, ctx.eff_reroute.as_ref(), &via.net)
            {
                return None;
            }
            let pad = find_host_smd_pad(board, &ctx.static_ctx.pads, vi, v.item_b.as_deref())?;
            Some((vi, pad))
        });
        let Some((vi, pad)) = target else {
            break;
        };
        let via_net = board.vias[vi].net.clone();
        tried_pofv.insert((via_net.clone(), board.vias[vi].pos));
        let mut resolved = false;
        if pad.via_at_smd || pad.min_dim_nm >= 1_500_000 {
            let cands = generate_pofv_containment_candidates(board, pad, vi, grid_step_nm);
            for cand_pos in cands {
                if ctx.stopped() {
                    break;
                }
                let snap_tracks = board.tracks.clone();
                let snap_vias = board.vias.clone();
                let shifted_vi = shift_via_and_prune(ctx, board, vi, &via_net, cand_pos);
                let via_label = shifted_vi.map(|idx| format!("via#{idx}"));
                let (mut cand_score, mut cand_viols) = ctx.evaluate(board);
                let still_bad = via_label.as_deref().is_some_and(|lbl| {
                    cand_viols
                        .iter()
                        .any(|v| v.kind == ViolationKind::ViaAtSmd && v.item_a == lbl)
                });
                if !still_bad && cand_score >= *cur_score {
                    let mut reroute_nets: HashSet<String> = HashSet::new();
                    let mut has_via_net_other_err = false;
                    for v in &cand_viols {
                        if !ctx.is_effective_error(board, v) {
                            continue;
                        }
                        let touches_via = via_label
                            .as_deref()
                            .is_some_and(|lbl| v.item_a == lbl || v.item_b.as_deref() == Some(lbl));
                        let touches_via_net = v.net_a == via_net || v.net_b == via_net;
                        if touches_via_net && !touches_via {
                            has_via_net_other_err = true;
                        }
                        if touches_via || touches_via_net {
                            for n in [&v.net_a, &v.net_b] {
                                if net_is_eligible(
                                    board,
                                    ctx.eff_ignored,
                                    ctx.eff_reroute.as_ref(),
                                    n,
                                ) {
                                    reroute_nets.insert(n.clone());
                                }
                            }
                        }
                    }
                    if !has_via_net_other_err && via_label.is_some() {
                        reroute_nets.remove(&via_net);
                    }
                    if !reroute_nets.is_empty() {
                        try_reroute_targets(
                            ctx,
                            board,
                            reroute_nets,
                            via_label
                                .is_some()
                                .then_some(RerouteHint::PinVia(via_net.as_str(), cand_pos)),
                            &mut cand_score,
                            &mut cand_viols,
                            acc,
                        )?;
                    }
                }
                if cand_score < *cur_score {
                    *cur_score = cand_score;
                    *cur_viols = cand_viols;
                    resolved = true;
                    break;
                }
                board.tracks = snap_tracks;
                board.vias = snap_vias;
            }
        }
        if !resolved && !ctx.stopped() {
            let entry = blocked_pads.entry(via_net.clone()).or_default();
            if !entry.iter().any(|p| p.label == pad.label) {
                entry.push(pad);
            }
            for _ in 0..4 {
                let prev_len = entry.len();
                if try_reroute_targets(
                    ctx,
                    board,
                    HashSet::from([via_net.clone()]),
                    Some(RerouteHint::BlockPadVias(entry)),
                    cur_score,
                    cur_viols,
                    acc,
                )? || entry.len() == prev_len
                    || ctx.stopped()
                {
                    break;
                }
            }
        }
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn resolve_post_route_conflicts(
    board: &mut BoardIr,
    vboard: &ViahopBoard,
    cfg: &RouteOptions,
    eff_ignored: &HashSet<String>,
    eff_reroute: Option<&HashSet<String>>,
    length_constraints: &LengthConstraints,
    deadline: Option<Instant>,
    stop_flag: Option<&Arc<AtomicBool>>,
    acc: &mut PhaseAccum,
) -> Result<usize, String> {
    let mut guard = SignalPourGuard::strip(board, cfg.via_at_smd);
    let (board, saved_pours) = guard.split_mut();
    let static_ctx = RepairDrcStatic::new(board);
    let ctx = ResolveCtx {
        vboard,
        cfg,
        eff_ignored,
        eff_reroute: expand_net_filter(board, eff_reroute),
        length_constraints,
        deadline,
        stop_flag,
        static_ctx: &static_ctx,
        saved_pours,
    };
    let (mut cur_score, mut cur_viols) = ctx.evaluate(board);
    prune_if_dangling(&ctx, board, &mut cur_score, &mut cur_viols);
    if ctx.stopped()
        || (ctx.cfg.resume && ctx.cfg.max_passes == 0 && ctx.eff_reroute.is_none())
        || (cur_score.copper_errors == 0 && cur_score.pofv_warnings == 0)
    {
        return Ok(ctx.final_drc_errors(board, &cur_viols));
    }

    // Step 0: recenter off-center POFV vias inside host SMD pads, or reroute outside pad.
    let grid_step_nm = (acc.grid_step_um.max(50.0) * 1000.0).round() as Nm;
    resolve_step0_pofv_conflicts(
        &ctx,
        board,
        grid_step_nm,
        &mut cur_score,
        &mut cur_viols,
        acc,
    )?;
    if cur_score.copper_errors == 0
        || !has_actionable_conflict(&ctx, board, &cur_viols)
        || ctx.stopped()
    {
        return Ok(ctx.final_drc_errors(board, &cur_viols));
    }

    let score_before_step12 = cur_score;
    // Step 1: reroute conflicting track nets around frozen vias so mixed-profile halos take effect.
    let track_targets: HashSet<String> = collect_step1_targets(&ctx, board, &cur_viols)
        .into_iter()
        .collect();
    if !track_targets.is_empty() {
        try_reroute_targets(
            &ctx,
            board,
            track_targets.clone(),
            None,
            &mut cur_score,
            &mut cur_viols,
            acc,
        )?;
    }
    if cur_score.copper_errors > 0
        && has_actionable_conflict(&ctx, board, &cur_viols)
        && !ctx.stopped()
    {
        for net in collect_step1_targets(&ctx, board, &cur_viols)
            .into_iter()
            .take(4)
        {
            if cur_score.copper_errors == 0
                || !has_actionable_conflict(&ctx, board, &cur_viols)
                || ctx.stopped()
            {
                break;
            }
            if track_targets.len() == 1 && track_targets.contains(&net) {
                continue;
            }
            try_reroute_targets(
                &ctx,
                board,
                HashSet::from([net]),
                None,
                &mut cur_score,
                &mut cur_viols,
                acc,
            )?;
        }
    }
    if cur_score.copper_errors > 0
        && has_actionable_conflict(&ctx, board, &cur_viols)
        && !ctx.stopped()
    {
        let mut seen_pairs: HashSet<(String, String)> = HashSet::new();
        let mut pair_list: Vec<(String, String)> = Vec::new();
        for v in &cur_viols {
            if !ctx.is_effective_error(board, v)
                || !is_clearance_conflict_kind(v.kind)
                || !violation_touches_unlocked(board, v)
            {
                continue;
            }
            if net_is_eligible(board, eff_ignored, ctx.eff_reroute.as_ref(), &v.net_a)
                && net_is_eligible(board, eff_ignored, ctx.eff_reroute.as_ref(), &v.net_b)
                && v.net_a != v.net_b
            {
                let pair = if v.net_a <= v.net_b {
                    (v.net_a.clone(), v.net_b.clone())
                } else {
                    (v.net_b.clone(), v.net_a.clone())
                };
                if !(track_targets.len() == 2
                    && track_targets.contains(&pair.0)
                    && track_targets.contains(&pair.1))
                    && seen_pairs.insert(pair.clone())
                {
                    pair_list.push(pair);
                }
            }
        }
        for (a, b) in pair_list.into_iter().take(4) {
            if cur_score.copper_errors == 0
                || !has_actionable_conflict(&ctx, board, &cur_viols)
                || ctx.stopped()
            {
                break;
            }
            try_reroute_targets(
                &ctx,
                board,
                HashSet::from([a, b]),
                None,
                &mut cur_score,
                &mut cur_viols,
                acc,
            )?;
        }
    }
    if cur_score.copper_errors > 0
        && has_actionable_conflict(&ctx, board, &cur_viols)
        && !ctx.stopped()
    {
        resolve_step2_pofv_nudges(
            &ctx,
            board,
            grid_step_nm,
            &mut cur_score,
            &mut cur_viols,
            acc,
        )?;
    }

    let has_actionable_pofv = cur_score.pofv_warnings > 0
        || cur_viols.iter().any(|v| {
            v.kind == ViolationKind::ViaAtSmd
                && ctx.is_effective_error(board, v)
                && unlocked_item_eligible(
                    board,
                    &v.item_a,
                    ctx.eff_reroute.as_ref(),
                    ctx.eff_ignored,
                )
        });
    if cur_score != score_before_step12 && has_actionable_pofv && !ctx.stopped() {
        resolve_step0_pofv_conflicts(
            &ctx,
            board,
            grid_step_nm,
            &mut cur_score,
            &mut cur_viols,
            acc,
        )?;
    }

    Ok(ctx.final_drc_errors(board, &cur_viols))
}

fn resolve_step2_pofv_nudges(
    ctx: &ResolveCtx<'_>,
    board: &mut BoardIr,
    grid_step_nm: Nm,
    cur_score: &mut ConflictScore,
    cur_viols: &mut Vec<Violation>,
    acc: &mut PhaseAccum,
) -> Result<(), String> {
    // Step 2: nudge unlocked off-grid POFV vias inside host SMD pads when tight corridors pinch.
    let cu_layers = &ctx.static_ctx.cu_layers;
    let pads = &ctx.static_ctx.pads;
    let vctx = VoltageCtx::new(board, cu_layers);
    let mut tried_vias: HashSet<(String, Pt)> = HashSet::new();

    for _ in 0..8 {
        if cur_score.copper_errors == 0
            || !has_actionable_conflict(ctx, board, cur_viols)
            || ctx.stopped()
        {
            break;
        }
        let target = cur_viols.iter().find_map(|v| {
            if !ctx.is_effective_error(board, v) || !is_clearance_conflict_kind(v.kind) {
                return None;
            }
            for (a, b) in [
                (v.item_a.as_str(), v.item_b.as_deref()),
                (v.item_b.as_deref().unwrap_or(""), Some(v.item_a.as_str())),
            ] {
                if let Some(RoutedRef::Via(vi)) = parse_routed_ref(a)
                    && let Some(via) = board.vias.get(vi)
                    && !via.locked
                    && !tried_vias.contains(&(via.net.clone(), via.pos))
                    && net_is_eligible(board, ctx.eff_ignored, ctx.eff_reroute.as_ref(), &via.net)
                    && let Some(pad) = find_host_smd_pad(board, pads, vi, None)
                    && (pad.via_at_smd || pad.min_dim_nm >= 1_500_000)
                {
                    let other_net = if via.net == v.net_a {
                        &v.net_b
                    } else {
                        &v.net_a
                    };
                    return Some((vi, pad, b.map(str::to_string), other_net.clone(), v.kind));
                }
            }
            None
        });
        let Some((vi, pad, other_item, other_net, kind)) = target else {
            break;
        };
        tried_vias.insert((board.vias[vi].net.clone(), board.vias[vi].pos));
        let conflict_target = match other_item.as_deref().and_then(parse_routed_ref) {
            Some(RoutedRef::Track(ti)) => board.tracks.get(ti).map(|tr| ConflictTarget::Track {
                tr,
                is_drill_to_copper: kind == ViolationKind::DrillToCopper,
            }),
            Some(RoutedRef::Via(ovi)) => board
                .vias
                .get(ovi)
                .map(|via| ConflictTarget::Via { via, kind }),
            None => None,
        };
        let cands = generate_pofv_relocation_candidates(
            board,
            cu_layers,
            vctx.as_ref(),
            pad,
            vi,
            conflict_target,
            grid_step_nm,
        );
        for cand_pos in cands {
            if ctx.stopped() {
                break;
            }
            let snap_tracks = board.tracks.clone();
            let snap_vias = board.vias.clone();
            let via_net = board.vias[vi].net.clone();
            let via_survived = shift_via_and_prune(ctx, board, vi, &via_net, cand_pos).is_some();
            let (mut cand_score, mut cand_viols) = ctx.evaluate(board);
            if cand_score.copper_errors > 0
                && net_is_eligible(board, ctx.eff_ignored, ctx.eff_reroute.as_ref(), &other_net)
                && ctx.has_error_on_net(board, &cand_viols, &other_net)
            {
                try_reroute_targets(
                    ctx,
                    board,
                    HashSet::from([other_net.clone()]),
                    None,
                    &mut cand_score,
                    &mut cand_viols,
                    acc,
                )?;
            }
            if cand_score.copper_errors > 0
                && net_is_eligible(board, ctx.eff_ignored, ctx.eff_reroute.as_ref(), &via_net)
                && ctx.has_error_on_net(board, &cand_viols, &via_net)
            {
                try_reroute_targets(
                    ctx,
                    board,
                    HashSet::from([via_net.clone()]),
                    via_survived.then_some(RerouteHint::PinVia(via_net.as_str(), cand_pos)),
                    &mut cand_score,
                    &mut cand_viols,
                    acc,
                )?;
            }
            if cand_score < *cur_score {
                *cur_score = cand_score;
                *cur_viols = cand_viols;
                break;
            }
            board.tracks = snap_tracks;
            board.vias = snap_vias;
        }
    }
    Ok(())
}

#[cfg(test)]
#[path = "route_resolve_tests.rs"]
mod tests;
