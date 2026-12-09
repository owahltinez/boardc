use std::collections::{BTreeSet, HashMap, HashSet};
use std::sync::Arc;
use std::sync::atomic::AtomicBool;
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize, Serializer};
use viahop::geometry::Point;
use viahop::{
    Board as ViahopBoard, LengthConstraints, MaxLengthConstraint, NetRoute, RoutedSegment,
    RoutedVia, RouterConfig, route_board, validate_reroute_nets,
};

use crate::drc::Violation;
use crate::drc_connect::open_net_counts;
use crate::drc_constraints::count_length_violations;
use crate::drc_dangling::CopperContext;
use crate::drc_scene::{
    NetClearance, PourItem, collect_drc_grids, collect_pads, collect_pours, collect_tracks,
    collect_vias, layer_mask_for_name,
};
use crate::geom::{EPS_NM, SpatialGrid};
use crate::ir::{BoardIr, Nm, PourPoly, Pt, Track, Via, nm_to_um, um};
use crate::poly_index::IndexedPour;
pub use crate::route_bridge::to_viahop_board;
use crate::route_bridge::{
    pt_from_viahop, pt_to_viahop, to_viahop_board_with_layers, via_spanned_indices,
};
use crate::route_diff::route_diff_pairs;
use crate::route_resolve::{
    count_unlocked_routed_drc_errors, count_unlocked_routed_drc_errors_in_viols,
    resolve_post_route_conflicts,
};
use crate::route_spans::{apply_post_route_via_spans, plan_span_phases};
use crate::spec_validate::{validate_diff_pairs, validate_via_spans};
use crate::tune::{TuneOptions, tune_match_groups};

fn serialize_sorted_set<S: Serializer>(set: &HashSet<String>, ser: S) -> Result<S::Ok, S::Error> {
    let sorted: BTreeSet<&String> = set.iter().collect();
    sorted.serialize(ser)
}

fn serialize_opt_sorted_set<S: Serializer>(
    opt: &Option<HashSet<String>>,
    ser: S,
) -> Result<S::Ok, S::Error> {
    let sorted: Option<BTreeSet<&String>> = opt.as_ref().map(|s| s.iter().collect());
    sorted.serialize(ser)
}

/// Options controlling in-memory `viahop` autorouting on a `BoardIr`.
#[derive(Debug, Clone, Serialize)]
pub struct RouteOptions {
    pub max_passes: usize,
    pub multi_start: usize,
    pub threads: usize,
    pub timeout_secs: Option<u64>,
    pub optimize: bool,
    pub via_at_smd: Option<bool>,
    #[serde(serialize_with = "serialize_sorted_set")]
    pub ignored_nets: HashSet<String>,
    #[serde(serialize_with = "serialize_opt_sorted_set")]
    pub reroute_nets: Option<HashSet<String>>,
    pub reroute_pad_mm: Option<f64>,
    pub resume: bool,
    pub tune_match_groups: bool,
}

impl Default for RouteOptions {
    fn default() -> Self {
        Self {
            max_passes: 20,
            multi_start: 4,
            threads: 1,
            timeout_secs: None,
            optimize: true,
            via_at_smd: None,
            ignored_nets: HashSet::new(),
            reroute_nets: None,
            reroute_pad_mm: None,
            resume: false,
            tune_match_groups: true,
        }
    }
}

/// Summary statistics from an in-memory `viahop` routing run.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RouteSummary {
    pub total_nets: usize,
    pub routable_nets: usize,
    pub routed_nets: usize,
    pub unconnected_pairs: usize,
    pub total_segments: usize,
    pub total_vias: usize,
    pub total_wirelength_um: f64,
    pub passes_run: usize,
    pub starts_run: usize,
    pub drc_violations: usize,
    pub length_violations: usize,
    pub dense_bga_pads: usize,
    pub pofv_capable_pads: usize,
    pub grid_step_um: f64,
    pub stopped_early: bool,
    pub elapsed_ms: u128,
    #[serde(default)]
    pub repair_passes_run: usize,
}

pub(crate) fn point_from_viahop(p: Point) -> Pt {
    pt_from_viahop(p)
}

fn build_length_constraints(board: &BoardIr) -> LengthConstraints {
    LengthConstraints {
        max_lengths: board
            .constraints
            .max_lengths
            .iter()
            .map(|r| MaxLengthConstraint {
                nets: r.nets.clone(),
                max_um: nm_to_um(r.max_nm),
            })
            .collect(),
        // Match-group skew is closed cleanly by `tune_match_groups` without pre-fragmenting traces.
        match_groups: Vec::new(),
    }
}

fn build_initial_routes(board: &BoardIr, vboard: &ViahopBoard) -> Vec<NetRoute> {
    let mut routes: Vec<NetRoute> = (0..vboard.nets.len())
        .map(|net_id| NetRoute {
            net_id,
            ..Default::default()
        })
        .collect();
    for t in &board.tracks {
        if t.locked {
            continue;
        }
        let Some(&nid) = vboard.net_name_to_id.get(&t.net) else {
            continue;
        };
        if vboard.nets[nid].ignored {
            continue;
        }
        let Some(&layer) = vboard.layer_name_to_idx.get(&t.layer) else {
            continue;
        };
        if !vboard.signal_layers.contains(&layer) {
            continue;
        }
        routes[nid].segments.push(RoutedSegment {
            layer,
            a: pt_to_viahop(t.a),
            b: pt_to_viahop(t.b),
            width: nm_to_um(t.width),
        });
    }
    let num_layers = vboard.layer_names.len();
    for v in &board.vias {
        if v.locked {
            continue;
        }
        let Some(&nid) = vboard.net_name_to_id.get(&v.net) else {
            continue;
        };
        if vboard.nets[nid].ignored {
            continue;
        }
        let vlayers = via_spanned_indices(&v.layers, &vboard.layer_name_to_idx, num_layers);
        routes[nid].vias.push(RoutedVia {
            pos: pt_to_viahop(v.pos),
            padstack: vboard.nets[nid].rules.via_padstack.clone(),
            radius: nm_to_um(v.diameter) * 0.5,
            drill: nm_to_um(v.drill),
            layers: vlayers,
        });
    }
    routes
}

fn is_net_ignored(vboard: &ViahopBoard, net: &str) -> bool {
    vboard
        .net_name_to_id
        .get(net)
        .is_some_and(|&nid| vboard.nets[nid].ignored)
}

fn is_target_routable_net(
    vboard: &ViahopBoard,
    targets: Option<&HashSet<String>>,
    net: &str,
) -> bool {
    let Some(&nid) = vboard.net_name_to_id.get(net) else {
        return false;
    };
    let info = &vboard.nets[nid];
    if info.ignored {
        return false;
    }
    targets.is_none_or(|t| t.contains(net) || t.contains(info.class_name.as_str()))
}

fn write_routes_to_board(board: &mut BoardIr, vboard: &ViahopBoard, routes: &[NetRoute]) {
    // Always preserve locked, no-net, and ignored-net copper (passed as fixed obstacles to viahop).
    board
        .tracks
        .retain(|t| t.locked || t.net.is_empty() || is_net_ignored(vboard, &t.net));
    board
        .vias
        .retain(|v| v.locked || v.net.is_empty() || is_net_ignored(vboard, &v.net));

    let mut target_nets = HashSet::new();
    let mut new_vias = Vec::new();
    for nr in routes {
        let net_name = &vboard.nets[nr.net_id].name;
        if vboard.nets[nr.net_id].ignored {
            continue;
        }
        target_nets.insert(net_name.clone());
        for seg in &nr.segments {
            let a = pt_from_viahop(seg.a);
            let b = pt_from_viahop(seg.b);
            if a == b {
                continue;
            }
            let Some(layer) = vboard.layer_names.get(seg.layer) else {
                continue;
            };
            board.tracks.push(Track {
                net: net_name.clone(),
                layer: layer.clone(),
                a,
                b,
                width: um(seg.width),
                locked: false,
            });
        }
        for via in &nr.vias {
            let lo = via.layers.iter().copied().min().unwrap_or(0);
            let hi = via
                .layers
                .iter()
                .copied()
                .max()
                .unwrap_or(vboard.layer_names.len().saturating_sub(1));
            let l0 = vboard
                .layer_names
                .get(lo)
                .cloned()
                .unwrap_or_else(|| "F.Cu".into());
            let l1 = vboard
                .layer_names
                .get(hi)
                .cloned()
                .unwrap_or_else(|| "B.Cu".into());
            new_vias.push(Via {
                net: net_name.clone(),
                pos: pt_from_viahop(via.pos),
                diameter: um(via.radius * 2.0),
                drill: um(via.drill),
                layers: (l0, l1),
                locked: false,
                tented: true,
            });
        }
    }
    apply_post_route_via_spans(board, &target_nets, new_vias);
}

const MAX_STUB_LEN_NM: Nm = 80_000;

pub(crate) fn prune_dead_end_stubs(
    board: &mut BoardIr,
    vboard: &ViahopBoard,
    targets: Option<&HashSet<String>>,
) -> (usize, f64, usize) {
    let eligible_tracks: Vec<usize> = board
        .tracks
        .iter()
        .enumerate()
        .filter_map(|(i, t)| {
            (!t.locked
                && !t.net.is_empty()
                && is_target_routable_net(vboard, targets, &t.net)
                && t.a.dist(t.b) <= MAX_STUB_LEN_NM as f64 + EPS_NM)
                .then_some(i)
        })
        .collect();
    let eligible_vias: Vec<usize> = board
        .vias
        .iter()
        .enumerate()
        .filter_map(|(i, v)| {
            (!v.locked && !v.net.is_empty() && is_target_routable_net(vboard, targets, &v.net))
                .then_some(i)
        })
        .collect();
    if eligible_tracks.is_empty() && eligible_vias.is_empty() {
        return (0, 0.0, 0);
    }

    let (alive_tracks, alive_vias) = {
        let cu_layers = board.copper_layer_names();
        let pads = collect_pads(board, &cu_layers);
        let vias = collect_vias(board, &cu_layers);
        let unfilled_polys: Vec<(&str, &str, PourPoly)> = if board.filled_pours.is_empty() {
            board
                .pours
                .iter()
                .filter(|p| p.outline.len() >= 3)
                .map(|p| {
                    (
                        p.net.as_str(),
                        p.layer.as_str(),
                        PourPoly {
                            outer: p.outline.clone(),
                            holes: Vec::new(),
                        },
                    )
                })
                .collect()
        } else {
            Vec::new()
        };
        let pours: Vec<PourItem<'_>> = if board.filled_pours.is_empty() {
            unfilled_polys
                .iter()
                .enumerate()
                .map(|(id, (net, layer, poly))| {
                    let indexed = IndexedPour::new(poly);
                    let bbox = indexed.outer.bbox;
                    let (layer_idx, layer_mask) = layer_mask_for_name(layer, &cu_layers);
                    PourItem {
                        label: format!("unfilled_pour#{id}"),
                        net,
                        layer,
                        layer_idx,
                        layer_mask,
                        poly,
                        bbox,
                        indexed,
                        clearance_override: None,
                        clr: NetClearance::of(board, net),
                    }
                })
                .collect()
        } else {
            collect_pours(board)
        };
        let tracks = collect_tracks(board, &cu_layers);
        let pad_grid = SpatialGrid::new(pads.iter().map(|p| p.bbox), 2_000_000);
        let grids = collect_drc_grids(&cu_layers, &pad_grid, &vias, &tracks, &[]);
        let mut ctx = CopperContext::new(
            board,
            &cu_layers,
            &pads,
            &vias,
            &pours,
            &tracks,
            &[],
            &grids,
        );
        let mut pruned_at: HashMap<(&str, &str, Pt), f64> = HashMap::new();

        loop {
            loop {
                let mut changed = false;
                for &i in &eligible_tracks {
                    if !ctx.alive_tracks[i] {
                        continue;
                    }
                    let tr = &tracks[i];
                    let a_anch = ctx.is_track_endpoint_anchored(i, tr.a);
                    let b_anch = ctx.is_track_endpoint_anchored(i, tr.b);
                    if a_anch && b_anch {
                        continue;
                    }
                    let anchor = a_anch.then_some(tr.a).or_else(|| b_anch.then_some(tr.b));
                    let prior = match (a_anch, b_anch) {
                        (true, false) => pruned_at
                            .get(&(tr.layer, tr.net, tr.b))
                            .copied()
                            .unwrap_or(0.0),
                        (false, true) => pruned_at
                            .get(&(tr.layer, tr.net, tr.a))
                            .copied()
                            .unwrap_or(0.0),
                        _ => {
                            pruned_at
                                .get(&(tr.layer, tr.net, tr.a))
                                .copied()
                                .unwrap_or(0.0)
                                + pruned_at
                                    .get(&(tr.layer, tr.net, tr.b))
                                    .copied()
                                    .unwrap_or(0.0)
                        }
                    };
                    let total_chain_len = prior + tr.a.dist(tr.b);
                    if total_chain_len > MAX_STUB_LEN_NM as f64 + EPS_NM {
                        continue;
                    }
                    if ctx.track_has_external_touch(i, anchor) {
                        continue;
                    }
                    ctx.alive_tracks[i] = false;
                    if let Some(anc) = anchor {
                        *pruned_at.entry((tr.layer, tr.net, anc)).or_insert(0.0) += total_chain_len;
                    }
                    changed = true;
                }
                if !changed {
                    break;
                }
            }

            let mut via_pruned = false;
            if !eligible_vias.is_empty() {
                let via_counts = ctx.compute_via_connected_counts();
                for &vi in &eligible_vias {
                    if ctx.alive_vias[vi] && via_counts[vi] < 2 {
                        ctx.alive_vias[vi] = false;
                        via_pruned = true;
                    }
                }
            }
            if !via_pruned {
                break;
            }
        }
        (ctx.alive_tracks, ctx.alive_vias)
    };

    let mut pruned_tracks = 0usize;
    let mut pruned_len_nm = 0.0_f64;
    let mut idx = 0usize;
    board.tracks.retain(|t| {
        let keep = alive_tracks[idx];
        idx += 1;
        if !keep {
            pruned_tracks += 1;
            pruned_len_nm += t.a.dist(t.b);
        }
        keep
    });
    let mut pruned_vias = 0usize;
    let mut vidx = 0usize;
    board.vias.retain(|_| {
        let keep = alive_vias[vidx];
        vidx += 1;
        if !keep {
            pruned_vias += 1;
        }
        keep
    });
    (pruned_tracks, pruned_len_nm, pruned_vias)
}

pub(crate) fn expand_diff_pair_only_nets(
    board: &BoardIr,
    only_nets: Option<HashSet<String>>,
) -> Option<HashSet<String>> {
    only_nets.map(|mut set| {
        for rule in &board.constraints.diff_pairs {
            if board.net_in_filter(&rule.pos_net, &set) || board.net_in_filter(&rule.neg_net, &set)
            {
                set.insert(rule.pos_net.clone());
                set.insert(rule.neg_net.clone());
            }
        }
        set
    })
}

fn count_routed_copper(board: &BoardIr, pred: impl Fn(&str) -> bool) -> (usize, usize, f64) {
    let mut segs = 0usize;
    let mut len_um = 0.0_f64;
    for t in &board.tracks {
        if !t.locked && !t.net.is_empty() && pred(&t.net) {
            segs += 1;
            len_um += t.a.dist(t.b) / 1000.0;
        }
    }
    let vias = board
        .vias
        .iter()
        .filter(|v| !v.locked && !v.net.is_empty() && pred(&v.net))
        .count();
    (segs, vias, len_um)
}

#[derive(Default)]
pub(crate) struct PhaseAccum {
    pub(crate) passes_run: usize,
    pub(crate) starts_run: usize,
    pub(crate) length_violations: usize,
    pub(crate) dense_bga_pads: usize,
    pub(crate) pofv_capable_pads: usize,
    pub(crate) grid_step_um: f64,
    pub(crate) stopped_early: bool,
    pub(crate) elapsed_ms: u128,
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn run_viahop_phase(
    board: &mut BoardIr,
    vboard: &ViahopBoard,
    cfg: &RouteOptions,
    phase_ignored: HashSet<String>,
    reroute_nets: Option<HashSet<String>>,
    length_constraints: LengthConstraints,
    timeout_secs: Option<u64>,
    use_initial: bool,
    stop_flag: Option<Arc<AtomicBool>>,
    acc: &mut PhaseAccum,
) {
    let initial_routes = use_initial.then(|| build_initial_routes(board, vboard));
    let rcfg = RouterConfig {
        max_passes: cfg.max_passes,
        ignored_nets: phase_ignored,
        via_at_smd: cfg.via_at_smd,
        hole_to_hole_um: Some(vboard.hole_to_hole_um),
        edge_clearance_um: vboard.edge_clearance_um,
        threads: cfg.threads.max(1),
        timeout_secs,
        optimize: cfg.optimize,
        multi_start: cfg.multi_start.max(1),
        initial_routes,
        length_constraints,
        reroute_nets: reroute_nets.clone(),
        reroute_pad_um: cfg.reroute_pad_mm.map(|m| m * 1000.0),
        stop_flag,
    };
    let result = route_board(vboard, &rcfg);
    write_routes_to_board(board, vboard, &result.routes);
    prune_dead_end_stubs(board, vboard, reroute_nets.as_ref());
    let s = result.stats;
    acc.passes_run = acc.passes_run.max(s.passes_run);
    acc.starts_run = acc.starts_run.max(s.starts_run);
    acc.length_violations += s.length_violations;
    acc.dense_bga_pads = acc.dense_bga_pads.max(s.dense_bga_pads);
    acc.pofv_capable_pads = acc.pofv_capable_pads.max(s.pofv_capable_pads);
    acc.grid_step_um = acc.grid_step_um.max(s.grid_step_um);
    acc.stopped_early |= s.stopped_early;
    acc.elapsed_ms += s.elapsed_ms;
}

fn global_route_connectivity(
    board: &BoardIr,
    orig_vboard: &ViahopBoard,
) -> (usize, usize, usize, HashSet<String>) {
    let routable_list: Vec<&str> = orig_vboard
        .nets
        .iter()
        .filter(|n| !n.ignored && n.pad_ids.len() >= 2)
        .map(|n| n.name.as_str())
        .collect();
    let open_counts = open_net_counts(board, false);
    let mut routed_nets = 0usize;
    let mut unconnected_pairs = 0usize;
    let mut unconnected_nets = HashSet::new();
    for &n in &routable_list {
        if let Some(&c) = open_counts.get(n) {
            unconnected_pairs += c;
            unconnected_nets.insert(n.to_string());
        } else {
            routed_nets += 1;
        }
    }
    (
        routable_list.len(),
        routed_nets,
        unconnected_pairs,
        unconnected_nets,
    )
}

pub(crate) fn apply_match_group_tuning(
    board: &mut BoardIr,
    summary: &mut RouteSummary,
    only_nets: Option<HashSet<String>>,
    ignored_nets: &HashSet<String>,
) -> bool {
    let mut modified_tracks = false;
    let has_tune_rules = board.constraints.has_tune_rules();
    if has_tune_rules {
        let len_before: f64 = board.tracks.iter().map(|t| t.a.dist(t.b)).sum();
        let tune = tune_match_groups(
            board,
            &TuneOptions {
                only_nets: expand_diff_pair_only_nets(board, only_nets),
                ignored_nets: ignored_nets.clone(),
            },
        );
        let len_after: f64 = board.tracks.iter().map(|t| t.a.dist(t.b)).sum();
        modified_tracks = tune.added_meanders > 0 || tune.added_segments > 0;
        summary.total_segments += tune.added_segments;
        summary.total_wirelength_um =
            (summary.total_wirelength_um + (len_after - len_before) / 1000.0).max(0.0);
        summary.elapsed_ms += tune.elapsed_ms;
    }
    if has_tune_rules || !board.constraints.max_lengths.is_empty() {
        summary.length_violations = count_length_violations(board);
    }
    modified_tracks
}

/// Routes all non-ignored (or `--reroute-nets` targeted) nets in memory using `viahop`.
pub fn route_board_ir(board: &mut BoardIr, cfg: &RouteOptions) -> Result<RouteSummary, String> {
    route_board_ir_inner(board, cfg, None).map(|(summary, _)| summary)
}

pub(crate) fn route_board_ir_inner(
    board: &mut BoardIr,
    cfg: &RouteOptions,
    stop_flag: Option<Arc<AtomicBool>>,
) -> Result<(RouteSummary, HashSet<String>), String> {
    if let Some(pad_mm) = cfg.reroute_pad_mm
        && (!pad_mm.is_finite() || pad_mm <= 0.0)
    {
        return Err(format!("--reroute-pad-mm must be positive, got {pad_mm}"));
    }
    validate_diff_pairs(&board.constraints.diff_pairs)?;
    validate_via_spans(
        &board.rules,
        &board.net_classes,
        &board.copper_layer_names(),
    )?;
    let orig_vboard = to_viahop_board(board, &cfg.ignored_nets, cfg.via_at_smd)?;
    if let Some(ref targets) = cfg.reroute_nets {
        validate_reroute_nets(&orig_vboard, targets)?;
    }
    let length_constraints = build_length_constraints(board);
    length_constraints.validate(&orig_vboard)?;
    for rule in &board.constraints.match_groups {
        for net in &rule.nets {
            if !orig_vboard.net_name_to_id.contains_key(net) {
                return Err(format!(
                    "match_group '{}' references unknown net '{net}'",
                    rule.name
                ));
            }
        }
    }
    for rule in &board.constraints.max_vias {
        for net in &rule.nets {
            if !orig_vboard.net_name_to_id.contains_key(net) {
                return Err(format!(
                    "max_vias constraint references unknown net '{net}'"
                ));
            }
        }
    }
    for rule in &board.constraints.diff_pairs {
        for net in [&rule.pos_net, &rule.neg_net] {
            if !orig_vboard.net_name_to_id.contains_key(net) {
                return Err(format!(
                    "diff_pair '{}' references unknown net '{net}'",
                    rule.name
                ));
            }
        }
    }

    let diff_t0 = Instant::now();
    let diff_deadline = cfg.timeout_secs.map(|s| diff_t0 + Duration::from_secs(s));
    let diff_out = route_diff_pairs(board, cfg, stop_flag.as_ref(), diff_deadline);
    let diff_elapsed = diff_t0.elapsed().as_millis();
    let stopped_by_diff = diff_out.stopped_early
        || viahop::signal::stop_requested(stop_flag.as_ref())
        || diff_deadline.is_some_and(|dl| Instant::now() >= dl);

    let alt_vboard;
    let mut eff_ignored = cfg.ignored_nets.clone();
    let (vboard, eff_reroute) = if diff_out.protected_nets.is_empty() {
        let eff_reroute = cfg.reroute_nets.as_ref().map(|targets| {
            let mut t = targets.clone();
            t.extend(diff_out.fallback_reroute_nets.iter().cloned());
            t
        });
        (&orig_vboard, eff_reroute)
    } else {
        eff_ignored.extend(diff_out.protected_nets.iter().cloned());
        alt_vboard = to_viahop_board(board, &eff_ignored, cfg.via_at_smd)?;
        let eff_reroute = cfg.reroute_nets.as_ref().map(|targets| {
            let mut t = targets.clone();
            t.extend(diff_out.fallback_reroute_nets.iter().cloned());
            t
        });
        (&alt_vboard, eff_reroute)
    };

    let has_viahop_work = !stopped_by_diff
        && vboard.nets.iter().any(|n| {
            !n.ignored
                && n.pad_ids.len() >= 2
                && eff_reroute
                    .as_ref()
                    .is_none_or(|t| t.contains(&n.name) || t.contains(&n.class_name))
        });

    let span_plan = if has_viahop_work {
        plan_span_phases(board, vboard, eff_reroute.as_ref())
    } else {
        None
    };

    let mut resolved_viols: Option<Vec<Violation>> = None;
    let (mut summary, unconnected_nets) = if has_viahop_work {
        let use_initial = cfg.resume || eff_reroute.is_some();
        let mut acc = PhaseAccum {
            stopped_early: stopped_by_diff,
            ..Default::default()
        };

        if let Some(plan) = span_plan {
            if !use_initial {
                board.tracks.retain(|t| {
                    t.locked
                        || t.net.is_empty()
                        || !is_target_routable_net(vboard, eff_reroute.as_ref(), &t.net)
                });
                board.vias.retain(|v| {
                    v.locked
                        || v.net.is_empty()
                        || !is_target_routable_net(vboard, eff_reroute.as_ref(), &v.net)
                });
            }
            let mut phases: Vec<(Option<Vec<usize>>, Vec<String>)> = plan
                .groups
                .into_iter()
                .map(|(layers, nets)| (Some(layers), nets))
                .collect();
            if !plan.unrestricted.is_empty() {
                phases.push((None, plan.unrestricted));
            }
            for (active_layers, phase_nets) in phases {
                if viahop::signal::stop_requested(stop_flag.as_ref()) {
                    acc.stopped_early = true;
                    break;
                }
                let phase_timeout = if let Some(dl) = diff_deadline {
                    let Some(rem) = dl.checked_duration_since(Instant::now()) else {
                        acc.stopped_early = true;
                        break;
                    };
                    Some(rem.as_secs().max(1))
                } else {
                    None
                };
                let phase_set: HashSet<String> = phase_nets.into_iter().collect();
                let mut phase_ignored = eff_ignored.clone();
                for n in &vboard.nets {
                    if !phase_set.contains(&n.name) {
                        phase_ignored.insert(n.name.clone());
                    }
                }
                let phase_vboard = to_viahop_board_with_layers(
                    board,
                    &phase_ignored,
                    cfg.via_at_smd,
                    active_layers.as_deref(),
                )?;
                let phase_reroute = eff_reroute.is_some().then_some(phase_set);
                run_viahop_phase(
                    board,
                    &phase_vboard,
                    cfg,
                    phase_ignored,
                    phase_reroute,
                    length_constraints.clone(),
                    phase_timeout,
                    use_initial,
                    stop_flag.clone(),
                    &mut acc,
                );
            }
        } else {
            let phase_timeout = diff_deadline.map(|dl| {
                dl.saturating_duration_since(Instant::now())
                    .as_secs()
                    .max(1)
            });
            run_viahop_phase(
                board,
                vboard,
                cfg,
                eff_ignored.clone(),
                eff_reroute.clone(),
                length_constraints.clone(),
                phase_timeout,
                use_initial,
                stop_flag.clone(),
                &mut acc,
            );
        }

        if !acc.stopped_early {
            resolved_viols = Some(resolve_post_route_conflicts(
                board,
                vboard,
                cfg,
                &eff_ignored,
                eff_reroute.as_ref(),
                &length_constraints,
                diff_deadline,
                stop_flag.as_ref(),
                &mut acc,
            )?);
        }

        let (routable_nets, routed_nets, unconnected_pairs, unconnected_nets) =
            global_route_connectivity(board, &orig_vboard);
        let (total_segments, total_vias, total_wirelength_um) =
            count_routed_copper(board, |n| !board.is_net_ignored(n, &cfg.ignored_nets));
        let summary = RouteSummary {
            total_nets: orig_vboard.nets.len(),
            routable_nets,
            routed_nets,
            unconnected_pairs,
            total_segments,
            total_vias,
            total_wirelength_um,
            passes_run: acc.passes_run,
            starts_run: acc.starts_run,
            drc_violations: 0,
            length_violations: acc.length_violations,
            dense_bga_pads: acc.dense_bga_pads,
            pofv_capable_pads: acc.pofv_capable_pads,
            grid_step_um: acc.grid_step_um,
            stopped_early: acc.stopped_early,
            elapsed_ms: acc.elapsed_ms + diff_elapsed,
            repair_passes_run: 0,
        };
        (summary, unconnected_nets)
    } else {
        if !stopped_by_diff && !cfg.resume && eff_reroute.is_none() {
            write_routes_to_board(board, vboard, &[]);
        }
        let (routable_nets, routed_nets, unconnected_pairs, unconnected_nets) =
            global_route_connectivity(board, &orig_vboard);
        let (total_segments, total_vias, total_wirelength_um) =
            count_routed_copper(board, |n| !board.is_net_ignored(n, &cfg.ignored_nets));
        let summary = RouteSummary {
            total_nets: orig_vboard.nets.len(),
            routable_nets,
            routed_nets,
            unconnected_pairs,
            total_segments,
            total_vias,
            total_wirelength_um,
            passes_run: 0,
            starts_run: 0,
            drc_violations: 0,
            length_violations: 0,
            dense_bga_pads: 0,
            pofv_capable_pads: 0,
            grid_step_um: 0.0,
            stopped_early: stopped_by_diff,
            elapsed_ms: diff_elapsed,
            repair_passes_run: 0,
        };
        (summary, unconnected_nets)
    };

    let mut tuned_modified = false;
    if cfg.tune_match_groups && !summary.stopped_early {
        tuned_modified = apply_match_group_tuning(
            board,
            &mut summary,
            cfg.reroute_nets.clone(),
            &cfg.ignored_nets,
        );
    } else if board.constraints.has_tune_rules() || !board.constraints.max_lengths.is_empty() {
        summary.length_violations = count_length_violations(board);
    }
    summary.drc_violations = match resolved_viols.as_deref() {
        Some(viols) if !tuned_modified => count_unlocked_routed_drc_errors_in_viols(
            board,
            viols,
            cfg.reroute_nets.as_ref(),
            &cfg.ignored_nets,
        ),
        _ => count_unlocked_routed_drc_errors(
            board,
            cfg.reroute_nets.as_ref(),
            &cfg.ignored_nets,
            cfg.via_at_smd,
        ),
    };
    Ok((summary, unconnected_nets))
}
