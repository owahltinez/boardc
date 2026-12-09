use std::collections::HashSet;
use std::sync::Arc;
use std::sync::atomic::AtomicBool;
use std::time::{Duration, Instant};

use viahop::{Board as ViahopBoard, LengthConstraints};

use crate::drc::{RepairDrcStatic, Severity, Violation, ViolationKind, check_repair_drc};
use crate::drc_voltage::VoltageCtx;
use crate::ir::{BoardIr, FilledPour, LayerKind, Nm, Pt};
use crate::route::{PhaseAccum, RouteOptions, run_viahop_phase};
use crate::route_bridge::to_viahop_board_with_layers;
use crate::route_resolve_pofv::{
    ConflictTarget, find_host_smd_pad, generate_pofv_relocation_candidates, shift_via_and_endpoints,
};
use crate::route_spans::plan_span_phases;

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct ConflictScore {
    unconnected_pairs: usize,
    copper_errors: usize,
    total_errors: usize,
    dangling_warnings: usize,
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
    )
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

fn net_is_eligible(
    board: &BoardIr,
    ignored: &HashSet<String>,
    targets: Option<&HashSet<String>>,
    net: &str,
) -> bool {
    !net.is_empty()
        && !board.is_net_ignored(net, ignored)
        && targets.is_none_or(|t| board.net_in_filter(net, t))
}

fn unlocked_item_eligible(
    board: &BoardIr,
    item: &str,
    targets: Option<&HashSet<String>>,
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
    net.is_some_and(|n| net_is_eligible(board, ignored, targets, n))
}

pub(crate) fn count_unlocked_routed_drc_errors_in_viols(
    board: &BoardIr,
    viols: &[Violation],
    targets: Option<&HashSet<String>>,
    ignored: &HashSet<String>,
) -> usize {
    viols
        .iter()
        .filter(|v| {
            v.severity == Severity::Error
                && is_routed_copper_kind(v.kind)
                && (unlocked_item_eligible(board, &v.item_a, targets, ignored)
                    || v.item_b
                        .as_deref()
                        .is_some_and(|b| unlocked_item_eligible(board, b, targets, ignored))
                    || (v.kind == ViolationKind::DiffPairGap
                        && ((net_is_eligible(board, ignored, targets, &v.net_a)
                            && board.tracks.iter().any(|t| !t.locked && t.net == v.net_a))
                            || (net_is_eligible(board, ignored, targets, &v.net_b)
                                && board.tracks.iter().any(|t| !t.locked && t.net == v.net_b)))))
        })
        .count()
}

struct SignalPourGuard<'a> {
    board: &'a mut BoardIr,
    saved: Vec<FilledPour>,
}

impl<'a> SignalPourGuard<'a> {
    fn strip(board: &'a mut BoardIr) -> Self {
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
        Self { board, saved }
    }
}

impl Drop for SignalPourGuard<'_> {
    fn drop(&mut self) {
        self.board.filled_pours.append(&mut self.saved);
    }
}

pub(crate) fn count_unlocked_routed_drc_errors(
    board: &mut BoardIr,
    targets: Option<&HashSet<String>>,
    ignored: &HashSet<String>,
) -> usize {
    let guard = SignalPourGuard::strip(board);
    let static_ctx = RepairDrcStatic::new(guard.board);
    let viols = check_repair_drc(guard.board, &static_ctx);
    count_unlocked_routed_drc_errors_in_viols(guard.board, &viols, targets, ignored)
}

fn evaluate_conflicts(
    board: &BoardIr,
    static_ctx: &RepairDrcStatic,
) -> (ConflictScore, Vec<Violation>) {
    let viols = check_repair_drc(board, static_ctx);
    let mut unconnected_pairs = 0usize;
    let mut copper_errors = 0usize;
    let mut total_errors = 0usize;
    let mut dangling_warnings = 0usize;
    for v in &viols {
        if v.severity == Severity::Error {
            if v.kind == ViolationKind::OpenNet {
                unconnected_pairs += 1;
            } else {
                if is_routed_copper_kind(v.kind) && violation_touches_unlocked(board, v) {
                    copper_errors += 1;
                }
                total_errors += 1;
            }
        } else if matches!(
            v.kind,
            ViolationKind::TrackDangling | ViolationKind::ViaDangling
        ) {
            dangling_warnings += 1;
        }
    }
    (
        ConflictScore {
            unconnected_pairs,
            copper_errors,
            total_errors,
            dangling_warnings,
        },
        viols,
    )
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
    eff_reroute: Option<&'a HashSet<String>>,
    length_constraints: &'a LengthConstraints,
    deadline: Option<Instant>,
    stop_flag: Option<&'a Arc<AtomicBool>>,
    static_ctx: &'a RepairDrcStatic,
}

impl ResolveCtx<'_> {
    fn stopped(&self) -> bool {
        viahop::signal::stop_requested(self.stop_flag)
            || self.deadline.is_some_and(|dl| {
                dl.saturating_duration_since(Instant::now()) < Duration::from_secs(1)
            })
    }
}

fn try_reroute_targets(
    ctx: &ResolveCtx<'_>,
    board: &mut BoardIr,
    targets: HashSet<String>,
    pin_via: Option<(&str, Pt)>,
    cur_score: &mut ConflictScore,
    cur_viols: &mut Vec<Violation>,
    acc: &mut PhaseAccum,
) -> Result<bool, String> {
    if targets.is_empty() || ctx.stopped() {
        return Ok(false);
    }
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
    let batches = partition_targets_by_span(board, ctx.vboard, targets);
    for (active_layers, sub_targets) in batches {
        if ctx.stopped() {
            break;
        }
        let phase_timeout = ctx.deadline.map(|dl| {
            dl.saturating_duration_since(Instant::now())
                .as_secs()
                .max(1)
        });
        let (rebuilt, run_ignored) = if active_layers.is_some() || pin_via.is_some() {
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
        let phase_vboard = rebuilt.as_ref().unwrap_or(ctx.vboard);
        run_viahop_phase(
            board,
            phase_vboard,
            ctx.cfg,
            run_ignored,
            Some(sub_targets),
            ctx.length_constraints.clone(),
            phase_timeout,
            true,
            ctx.stop_flag.cloned(),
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
    }
    let (cand_score, cand_viols) = evaluate_conflicts(board, ctx.static_ctx);
    if cand_score < *cur_score {
        *cur_score = cand_score;
        *cur_viols = cand_viols;
        Ok(true)
    } else {
        board.tracks = snap_tracks;
        board.vias = snap_vias;
        Ok(false)
    }
}

fn has_actionable_conflict(ctx: &ResolveCtx<'_>, board: &BoardIr, viols: &[Violation]) -> bool {
    viols.iter().any(|v| {
        v.severity == Severity::Error
            && is_clearance_conflict_kind(v.kind)
            && violation_touches_unlocked(board, v)
            && (net_is_eligible(board, ctx.eff_ignored, ctx.eff_reroute, &v.net_a)
                || net_is_eligible(board, ctx.eff_ignored, ctx.eff_reroute, &v.net_b))
    })
}

fn has_error_on_net(viols: &[Violation], net: &str) -> bool {
    !net.is_empty()
        && viols
            .iter()
            .any(|v| v.severity == Severity::Error && (v.net_a == net || v.net_b == net))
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
) -> Result<Vec<Violation>, String> {
    let guard = SignalPourGuard::strip(board);
    let board = &mut *guard.board;
    let static_ctx = RepairDrcStatic::new(board);
    let ctx = ResolveCtx {
        vboard,
        cfg,
        eff_ignored,
        eff_reroute,
        length_constraints,
        deadline,
        stop_flag,
        static_ctx: &static_ctx,
    };
    let (mut cur_score, mut cur_viols) = evaluate_conflicts(board, ctx.static_ctx);
    if ctx.stopped() || !has_actionable_conflict(&ctx, board, &cur_viols) {
        return Ok(cur_viols);
    }

    // Step 1: reroute conflicting track nets around frozen vias so mixed-profile halos take effect.
    let mut track_targets: HashSet<String> = HashSet::new();
    for v in &cur_viols {
        if v.severity != Severity::Error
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
                && net_is_eligible(board, eff_ignored, eff_reroute, &tr.net)
            {
                track_targets.insert(tr.net.clone());
            }
        }
    }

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
        let mut solo_nets: Vec<String> = Vec::new();
        for v in &cur_viols {
            if v.severity != Severity::Error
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
                    && net_is_eligible(board, eff_ignored, eff_reroute, &tr.net)
                    && !solo_nets.contains(&tr.net)
                {
                    solo_nets.push(tr.net.clone());
                }
            }
        }
        for net in solo_nets.into_iter().take(4) {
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
            if v.severity != Severity::Error
                || !is_clearance_conflict_kind(v.kind)
                || !violation_touches_unlocked(board, v)
            {
                continue;
            }
            if net_is_eligible(board, eff_ignored, eff_reroute, &v.net_a)
                && net_is_eligible(board, eff_ignored, eff_reroute, &v.net_b)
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
    if cur_score.copper_errors == 0
        || !has_actionable_conflict(&ctx, board, &cur_viols)
        || ctx.stopped()
    {
        return Ok(cur_viols);
    }

    // Step 2: nudge unlocked off-grid POFV vias inside host SMD pads when tight corridors pinch.
    let cu_layers = &static_ctx.cu_layers;
    let pads = &static_ctx.pads;
    let vctx = VoltageCtx::new(board, cu_layers);
    let grid_step_nm = (acc.grid_step_um.max(50.0) * 1000.0).round() as Nm;
    let mut tried_vias: HashSet<(String, Pt)> = HashSet::new();

    for _ in 0..8 {
        if cur_score.copper_errors == 0
            || !has_actionable_conflict(&ctx, board, &cur_viols)
            || ctx.stopped()
        {
            break;
        }
        let target = cur_viols.iter().find_map(|v| {
            if v.severity != Severity::Error || !is_clearance_conflict_kind(v.kind) {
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
                    && net_is_eligible(board, eff_ignored, eff_reroute, &via.net)
                    && let Some(pad) = find_host_smd_pad(board, pads, vi)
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
            shift_via_and_endpoints(board, vi, cand_pos);
            let (mut cand_score, mut cand_viols) = evaluate_conflicts(board, ctx.static_ctx);
            if cand_score.copper_errors > 0
                && net_is_eligible(board, eff_ignored, eff_reroute, &other_net)
                && has_error_on_net(&cand_viols, &other_net)
            {
                try_reroute_targets(
                    &ctx,
                    board,
                    HashSet::from([other_net.clone()]),
                    None,
                    &mut cand_score,
                    &mut cand_viols,
                    acc,
                )?;
            }
            if cand_score.copper_errors > 0
                && net_is_eligible(board, eff_ignored, eff_reroute, &via_net)
                && has_error_on_net(&cand_viols, &via_net)
            {
                try_reroute_targets(
                    &ctx,
                    board,
                    HashSet::from([via_net.clone()]),
                    Some((via_net.as_str(), cand_pos)),
                    &mut cand_score,
                    &mut cand_viols,
                    acc,
                )?;
            }
            if cand_score < cur_score {
                cur_score = cand_score;
                cur_viols = cand_viols;
                break;
            }
            board.tracks = snap_tracks;
            board.vias = snap_vias;
        }
    }

    Ok(cur_viols)
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use super::*;
    use crate::drc::check_board_drc;
    use crate::ir::{
        BoardSpec, DesignRules, FootprintSpec, Keepout, KeepoutKind, LayerDef, NetDef, PadDef,
        PadKind, PadShape, Placement, Side, Track, mm, um,
    };
    use crate::route::to_viahop_board;

    #[test]
    fn conflict_reroute_respects_current_restricted_layers() {
        let layer_t = |name: &str, kind: LayerKind, side: Option<Side>, t_nm: i64| LayerDef {
            name: name.into(),
            kind,
            side,
            thickness_nm: Some(t_nm),
        };
        let pad = |name: &str, shape: PadShape, y_um: f64| PadDef {
            name: name.into(),
            kind: PadKind::Smd,
            shape,
            pos: Pt::new(0, um(y_um)),
            rot_deg: 0.0,
            drill_nm: None,
            drill_size_nm: None,
            layers: vec!["F.Cu".into(), "F.Mask".into()],
            mask_margin_nm: None,
            paste_margin_nm: None,
        };
        let fp = |pads: Vec<PadDef>| FootprintSpec::Custom {
            pads,
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
            height_nm: None,
        };
        let place =
            |refdes: &str, fp_name: &str, x: f64, y: f64, pins: &[(&str, &str)]| Placement {
                refdes: refdes.into(),
                footprint: fp_name.into(),
                pos: Pt::new(mm(x), mm(y)),
                side: Side::Top,
                locked: true,
                pin_nets: pins.iter().map(|&(k, v)| (k.into(), v.into())).collect(),
                ..Default::default()
            };
        let smd_tight = PadShape::RoundRect {
            width: um(450.0),
            height: um(220.0),
            corner_radius: um(40.0),
        };
        let footprints = BTreeMap::from([
            (
                "TIGHT2".into(),
                fp(vec![
                    pad("1", smd_tight.clone(), -200.0),
                    pad("2", smd_tight, 200.0),
                ]),
            ),
            (
                "P1".into(),
                fp(vec![pad("1", PadShape::Circle { diameter: mm(0.6) }, 0.0)]),
            ),
        ]);
        let spec = BoardSpec {
            name: "resolve_curr_layers".into(),
            outline: vec![
                Pt::new(0, 0),
                Pt::new(mm(22.0), 0),
                Pt::new(mm(22.0), mm(14.0)),
                Pt::new(0, mm(14.0)),
            ],
            layers: vec![
                layer_t("F.Cu", LayerKind::Signal, Some(Side::Top), 35_000),
                layer_t("In1.Cu", LayerKind::Plane, None, 17_500),
                layer_t("In2.Cu", LayerKind::Signal, None, 17_500),
                layer_t("In3.Cu", LayerKind::Plane, None, 17_500),
                layer_t("In4.Cu", LayerKind::Signal, None, 17_500),
                layer_t("B.Cu", LayerKind::Signal, Some(Side::Bottom), 35_000),
            ],
            footprints,
            placements: vec![
                place(
                    "U1",
                    "TIGHT2",
                    4.1,
                    7.0,
                    &[("1", "PWR_500"), ("2", "BLK_PAD")],
                ),
                place("J1", "P1", 17.0, 7.0, &[("1", "PWR_500")]),
                place("L1", "P1", 12.0, 6.2, &[("1", "LOCKED_F")]),
                place("L2", "P1", 12.0, 7.8, &[("1", "LOCKED_F")]),
            ],
            keepouts: vec![Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["F.Cu".into()],
                poly: vec![
                    Pt::new(mm(9.0), 0),
                    Pt::new(mm(11.0), 0),
                    Pt::new(mm(11.0), mm(14.0)),
                    Pt::new(mm(9.0), mm(14.0)),
                ],
                max_height_nm: None,
            }],
            nets: BTreeMap::from([(
                "PWR_500".into(),
                NetDef {
                    max_current_ma: Some(500.0),
                    ..Default::default()
                },
            )]),
            rules: DesignRules {
                track_width_nm: um(120.0),
                clearance_nm: um(80.0),
                via_dia_nm: um(300.0),
                via_drill_nm: um(150.0),
                min_annular_ring_nm: um(75.0),
                hole_to_hole_nm: um(200.0),
                edge_clearance_nm: um(300.0),
                ..Default::default()
            },
            ..Default::default()
        };
        let mut board = BoardIr::from_spec(&spec).unwrap();
        board.tracks.push(Track {
            net: "LOCKED_F".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(12.0), mm(6.2)),
            b: Pt::new(mm(12.0), mm(7.8)),
            width: um(150.0),
            locked: true,
        });
        board.tracks.push(Track {
            net: "PWR_500".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(4.1), mm(6.8)),
            b: Pt::new(mm(17.0), mm(7.0)),
            width: um(120.0),
            locked: false,
        });

        let ignored = HashSet::from(["LOCKED_F".into()]);
        let vboard = to_viahop_board(&board, &ignored, None).unwrap();
        let batches = partition_targets_by_span(&board, &vboard, HashSet::from(["PWR_500".into()]));
        assert_eq!(batches.len(), 1);
        assert_eq!(batches[0].0.as_deref(), Some([0usize, 5usize].as_slice()));

        let mut acc = PhaseAccum::default();
        resolve_post_route_conflicts(
            &mut board,
            &vboard,
            &RouteOptions::default(),
            &ignored,
            None,
            &LengthConstraints::default(),
            None,
            None,
            &mut acc,
        )
        .unwrap();
        assert!(
            board
                .tracks
                .iter()
                .all(|t| t.net != "PWR_500" || (t.layer == "F.Cu" || t.layer == "B.Cu"))
        );
        let drc = check_board_drc(&board);
        assert!(
            drc.passed,
            "conflict-rerouted board must pass DRC: {:?}",
            drc.violations
        );
    }
}
