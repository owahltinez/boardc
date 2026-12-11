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

use crate::drc_connect::open_net_counts;
use crate::drc_constraints::count_length_violations;
use crate::drc_dangling::CopperContext;
use crate::drc_scene::{
    NetClearance, PourItem, collect_drc_grids, collect_pads_for_nets, collect_teardrops_for_nets,
    collect_tracks_for_nets, collect_vias_for_nets, layer_mask_for_name,
};
use crate::geom::{EPS_NM, SpatialGrid};
use crate::ir::{BoardIr, FilledPour, Nm, PourPoly, Pt, Track, Via, nm_to_um, um};
use crate::poly_index::IndexedPour;
pub use crate::route_bridge::to_viahop_board;
use crate::route_bridge::{
    pt_from_viahop, pt_to_viahop, to_viahop_board_with_layers, via_spanned_indices,
};
use crate::route_diff::route_diff_pairs;
use crate::route_resolve::{count_unlocked_routed_drc_errors, resolve_post_route_conflicts};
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

fn write_routes_to_board(
    board: &mut BoardIr,
    vboard: &ViahopBoard,
    routes: &[NetRoute],
    via_at_smd_ov: Option<bool>,
) {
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
    let eff_board_via_at_smd = via_at_smd_ov.unwrap_or(board.rules.via_at_smd);
    apply_post_route_via_spans(board, &target_nets, new_vias, eff_board_via_at_smd);
}

const MAX_STUB_LEN_NM: Nm = 80_000;

#[derive(Clone, Copy)]
pub(crate) enum PrunePours<'a> {
    PreZone(&'a [FilledPour]),
    Filled,
}

fn board_prune_pours(board: &BoardIr) -> PrunePours<'static> {
    if board.pours.is_empty() {
        PrunePours::Filled
    } else {
        PrunePours::PreZone(&[])
    }
}

pub(crate) fn expand_net_filter(
    board: &BoardIr,
    filter: Option<&HashSet<String>>,
) -> Option<HashSet<String>> {
    filter.map(|f| {
        board
            .all_net_names()
            .into_iter()
            .filter(|n| board.net_in_filter(n, f))
            .collect()
    })
}

pub(crate) fn net_is_eligible(
    board: &BoardIr,
    ignored: &HashSet<String>,
    exact_targets: Option<&HashSet<String>>,
    net: &str,
) -> bool {
    !net.is_empty()
        && !board.is_net_ignored(net, ignored)
        && exact_targets.is_none_or(|t| t.contains(net))
}

fn make_pour_item<'a>(
    board: &BoardIr,
    cu_layers: &[String],
    id: usize,
    net: &'a str,
    layer: &'a str,
    poly: &'a PourPoly,
) -> PourItem<'a> {
    let indexed = IndexedPour::new(poly);
    let bbox = indexed.outer.bbox;
    let (layer_idx, layer_mask) = layer_mask_for_name(layer, cu_layers);
    PourItem {
        label: format!("pour#{id}"),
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
}

pub(crate) fn prune_dead_end_stubs_on_board(
    board: &mut BoardIr,
    ignored_nets: &HashSet<String>,
    targets: Option<&HashSet<String>>,
    pours_mode: PrunePours<'_>,
    prune_existing_stubs: bool,
) -> (usize, usize) {
    let in_scope = |net: &str| net_is_eligible(board, ignored_nets, targets, net);
    let has_eligible_via = board.vias.iter().any(|v| !v.locked && in_scope(&v.net));
    let has_existing_stub_cand = prune_existing_stubs
        && board.tracks.iter().any(|t| {
            !t.locked && in_scope(&t.net) && t.a.dist(t.b) <= MAX_STUB_LEN_NM as f64 + EPS_NM
        });
    if !has_eligible_via && !has_existing_stub_cand {
        return (0, 0);
    }

    let (alive_tracks, alive_vias, track_board_idx, via_board_idx) = {
        let cu_layers = board.copper_layer_names();
        let pads = collect_pads_for_nets(board, &cu_layers, in_scope);
        let (tracks, track_board_idx) = collect_tracks_for_nets(board, &cu_layers, in_scope);
        let (vias, via_board_idx) = collect_vias_for_nets(board, &cu_layers, in_scope);
        let teardrops = collect_teardrops_for_nets(board, &cu_layers, in_scope);
        let unfilled_polys: Vec<(&str, &str, PourPoly)> = match pours_mode {
            PrunePours::PreZone(_) => board
                .pours
                .iter()
                .filter(|p| p.outline.len() >= 3 && in_scope(&p.net))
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
                .collect(),
            PrunePours::Filled => Vec::new(),
        };
        let mut pours: Vec<PourItem<'_>> = Vec::new();
        for fp in &board.filled_pours {
            if !in_scope(&fp.net) {
                continue;
            }
            for poly in &fp.polys {
                if poly.outer.len() >= 3 {
                    let id = pours.len();
                    pours.push(make_pour_item(
                        board, &cu_layers, id, &fp.net, &fp.layer, poly,
                    ));
                }
            }
        }
        let trusted_pour_count = pours.len();
        if let PrunePours::PreZone(extra) = pours_mode {
            for (net, layer, poly) in &unfilled_polys {
                let id = pours.len();
                pours.push(make_pour_item(board, &cu_layers, id, net, layer, poly));
            }
            for fp in extra {
                if !in_scope(&fp.net)
                    || board
                        .pours
                        .iter()
                        .any(|p| p.net == fp.net && p.layer == fp.layer && p.outline.len() >= 3)
                {
                    continue;
                }
                for poly in &fp.polys {
                    if poly.outer.len() >= 3 {
                        let id = pours.len();
                        pours.push(make_pour_item(
                            board, &cu_layers, id, &fp.net, &fp.layer, poly,
                        ));
                    }
                }
            }
        }
        let pad_grid = SpatialGrid::new(pads.iter().map(|p| p.bbox), 2_000_000);
        let grids = collect_drc_grids(&cu_layers, &pad_grid, &vias, &tracks, &teardrops);
        let mut ctx = CopperContext::new(
            board, &cu_layers, &pads, &vias, &pours, &tracks, &teardrops, &grids,
        );
        ctx.trusted_pour_count = trusted_pour_count;

        let unlocked_track_mask: Vec<bool> = track_board_idx
            .iter()
            .map(|&bi| !board.tracks[bi].locked)
            .collect();
        let unlocked_tracks: Vec<usize> = unlocked_track_mask
            .iter()
            .enumerate()
            .filter_map(|(i, &u)| u.then_some(i))
            .collect();
        let eligible_vias: Vec<usize> = via_board_idx
            .iter()
            .enumerate()
            .filter_map(|(i, &bi)| (!board.vias[bi].locked).then_some(i))
            .collect();
        let mut freed_end = vec![0u8; tracks.len()];
        let mut pruned_at: HashMap<(&str, &str, Pt), f64> = HashMap::new();
        let mut run_tracks = prune_existing_stubs;

        loop {
            if run_tracks {
                loop {
                    let mut changed = false;
                    for &i in &unlocked_tracks {
                        if !ctx.alive_tracks[i] {
                            continue;
                        }
                        let fe = freed_end[i];
                        if !prune_existing_stubs && fe == 0 {
                            continue;
                        }
                        let tr = &tracks[i];
                        let len = tr.a.dist(tr.b);
                        if fe == 0 && len > MAX_STUB_LEN_NM as f64 + EPS_NM {
                            continue;
                        }
                        let a_anch = ctx.is_track_endpoint_anchored(i, tr.a);
                        let b_anch = ctx.is_track_endpoint_anchored(i, tr.b);
                        if a_anch && b_anch {
                            continue;
                        }
                        let via_freed = (!a_anch && (fe & 1) != 0) || (!b_anch && (fe & 2) != 0);
                        if !via_freed && !prune_existing_stubs {
                            continue;
                        }
                        let anchor = a_anch.then_some(tr.a).or_else(|| b_anch.then_some(tr.b));
                        let mut total_chain_len = len;
                        if !via_freed {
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
                            total_chain_len += prior;
                            if total_chain_len > MAX_STUB_LEN_NM as f64 + EPS_NM {
                                continue;
                            }
                        }
                        if ctx.track_has_external_touch(i, anchor) {
                            continue;
                        }
                        ctx.alive_tracks[i] = false;
                        if via_freed {
                            ctx.mark_track_freed_neighbors(i, &unlocked_track_mask, &mut freed_end);
                        } else if let Some(anc) = anchor {
                            *pruned_at.entry((tr.layer, tr.net, anc)).or_insert(0.0) +=
                                total_chain_len;
                        }
                        changed = true;
                    }
                    if !changed {
                        break;
                    }
                }
            }

            let mut via_pruned = false;
            if !eligible_vias.is_empty() {
                let via_counts = ctx.compute_via_connected_counts();
                for &vi in &eligible_vias {
                    if ctx.alive_vias[vi] && via_counts[vi] < 2 && ctx.via_can_prune_safely(vi) {
                        ctx.mark_via_freed_tracks(vi, &unlocked_track_mask, &mut freed_end);
                        ctx.alive_vias[vi] = false;
                        via_pruned = true;
                    }
                }
            }
            if !via_pruned {
                break;
            }
            run_tracks = true;
        }
        (
            ctx.alive_tracks,
            ctx.alive_vias,
            track_board_idx,
            via_board_idx,
        )
    };

    let mut pruned_tracks = 0usize;
    let mut keep_tracks = vec![true; board.tracks.len()];
    for (loc_i, &keep) in alive_tracks.iter().enumerate() {
        if !keep {
            keep_tracks[track_board_idx[loc_i]] = false;
            pruned_tracks += 1;
        }
    }
    if pruned_tracks > 0 {
        let mut idx = 0usize;
        board.tracks.retain(|_| {
            let keep = keep_tracks[idx];
            idx += 1;
            keep
        });
    }
    let mut pruned_vias = 0usize;
    let mut keep_vias = vec![true; board.vias.len()];
    for (loc_i, &keep) in alive_vias.iter().enumerate() {
        if !keep {
            keep_vias[via_board_idx[loc_i]] = false;
            pruned_vias += 1;
        }
    }
    if pruned_vias > 0 {
        let mut idx = 0usize;
        board.vias.retain(|_| {
            let keep = keep_vias[idx];
            idx += 1;
            keep
        });
    }
    (pruned_tracks, pruned_vias)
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

pub(crate) fn count_routed_copper(
    board: &BoardIr,
    pred: impl Fn(&str) -> bool,
) -> (usize, usize, f64) {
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
    extra_filled_pours: &[FilledPour],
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
    write_routes_to_board(board, vboard, &result.routes, cfg.via_at_smd);
    let prune_targets = expand_net_filter(board, reroute_nets.as_ref());
    prune_dead_end_stubs_on_board(
        board,
        &rcfg.ignored_nets,
        prune_targets.as_ref(),
        PrunePours::PreZone(extra_filled_pours),
        true,
    );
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
        let expanded = expand_diff_pair_only_nets(board, only_nets);
        let tune = tune_match_groups(
            board,
            &TuneOptions {
                only_nets: expanded.clone(),
                ignored_nets: ignored_nets.clone(),
            },
        );
        modified_tracks = tune.added_meanders > 0 || tune.added_segments > 0;
        if modified_tracks {
            let exact_targets = expand_net_filter(board, expanded.as_ref());
            prune_dead_end_stubs_on_board(
                board,
                ignored_nets,
                exact_targets.as_ref(),
                board_prune_pours(board),
                true,
            );
            let (segs, vias, wl) =
                count_routed_copper(board, |n| !board.is_net_ignored(n, ignored_nets));
            summary.total_segments = segs;
            summary.total_vias = vias;
            summary.total_wirelength_um = wl;
        }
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
    validate_diff_pairs(&board.constraints.diff_pairs, Some(&board.placements))?;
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

    let expanded_cfg_reroute = expand_net_filter(
        board,
        expand_diff_pair_only_nets(board, cfg.reroute_nets.clone()).as_ref(),
    );
    let mut resolved_drc_errors: Option<usize> = None;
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
                    &[],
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
                &[],
                &mut acc,
            );
        }

        if !diff_out.protected_nets.is_empty() && !stopped_by_diff {
            let dp_prune_targets: HashSet<String> = diff_out
                .protected_nets
                .iter()
                .filter(|n| {
                    net_is_eligible(board, &cfg.ignored_nets, expanded_cfg_reroute.as_ref(), n)
                })
                .cloned()
                .collect();
            if !dp_prune_targets.is_empty() {
                prune_dead_end_stubs_on_board(
                    board,
                    &cfg.ignored_nets,
                    Some(&dp_prune_targets),
                    board_prune_pours(board),
                    true,
                );
            }
        }

        if !acc.stopped_early {
            resolved_drc_errors = Some(resolve_post_route_conflicts(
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
        } else {
            let exact_reroute = expand_net_filter(board, eff_reroute.as_ref());
            prune_dead_end_stubs_on_board(
                board,
                &eff_ignored,
                exact_reroute.as_ref(),
                board_prune_pours(board),
                false,
            );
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
        if !stopped_by_diff {
            if !cfg.resume && eff_reroute.is_none() {
                write_routes_to_board(board, vboard, &[], cfg.via_at_smd);
            }
            prune_dead_end_stubs_on_board(
                board,
                &cfg.ignored_nets,
                expanded_cfg_reroute.as_ref(),
                board_prune_pours(board),
                true,
            );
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
    summary.drc_violations = match resolved_drc_errors {
        Some(n) if !tuned_modified => n,
        _ => count_unlocked_routed_drc_errors(
            board,
            cfg.reroute_nets.as_ref(),
            &cfg.ignored_nets,
            cfg.via_at_smd,
        ),
    };
    Ok((summary, unconnected_nets))
}
