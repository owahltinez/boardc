use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, HashMap};

use crate::drc_flight::{FlyByGraphInputs, NetFlightGraph, TrackSeg, discover_flyby_targets};
use crate::drc_scene::PadItem;
use crate::geom::EPS_NM;
use crate::ir::{BoardIr, MatchGroupRule, Nm, Pt, Track};
use crate::tune::{
    SpanTryReq, TuneOptions, diff_pair_uncoupled_budget, net_allowed, prepare_track_spans,
    sorted_net_track_candidates, try_meander_span,
};
use crate::tune_checks::TuneScene;

#[derive(Clone, Copy)]
struct OrdF64(f64);

impl PartialEq for OrdF64 {
    fn eq(&self, other: &Self) -> bool {
        self.0.total_cmp(&other.0).is_eq()
    }
}

impl Eq for OrdF64 {}

impl PartialOrd for OrdF64 {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for OrdF64 {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.0.total_cmp(&other.0)
    }
}

pub(crate) struct FlyByTargetGroup {
    pub(crate) rule_idx: usize,
    pub(crate) label: String,
    pub(crate) src: String,
    pub(crate) dst: String,
    pub(crate) nets: Vec<String>,
    pub(crate) tolerance_nm: Nm,
    pub(crate) target_nm: Option<Nm>,
    pub(crate) init_lens: BTreeMap<String, f64>,
    init_hi: f64,
}

pub(crate) struct FlyByState<'a> {
    pub(crate) inputs: FlyByGraphInputs<'a>,
    pub(crate) graphs: HashMap<String, NetFlightGraph>,
    pub(crate) groups: Vec<FlyByTargetGroup>,
    pub(crate) flyby_nets: BTreeSet<&'a str>,
}

pub(crate) fn rebuild_scene_net_graph(
    scene: &TuneScene<'_>,
    inputs: &FlyByGraphInputs<'_>,
    net: &str,
) -> NetFlightGraph {
    let tracks: Vec<(usize, &Track)> = scene
        .tracks_by_net
        .get(net)
        .into_iter()
        .flat_map(|idxs| idxs.iter().copied())
        .filter_map(|ti| scene.tracks[ti].as_ref().map(|t| (ti, t)))
        .collect();
    inputs.build_net_graph(scene.board, net, &tracks)
}

fn span_on_path(orig_idx: usize, span_a: Pt, span_b: Pt, segs: &[TrackSeg]) -> bool {
    let len = span_a.dist(span_b);
    if len <= 2.0 {
        return false;
    }
    let (ux, uy) = (
        (span_b.x - span_a.x) as f64 / len,
        (span_b.y - span_a.y) as f64 / len,
    );
    segs.iter().any(|&(ti, pa, pb)| {
        if ti != orig_idx {
            return false;
        }
        let ta = (pa.x - span_a.x) as f64 * ux + (pa.y - span_a.y) as f64 * uy;
        let tb = (pb.x - span_a.x) as f64 * ux + (pb.y - span_a.y) as f64 * uy;
        ta.min(tb).max(0.0) < ta.max(tb).min(len) - 2.0
    })
}

fn flyby_group_hi(g: &FlyByTargetGroup, graphs: &HashMap<String, NetFlightGraph>) -> Option<f64> {
    g.nets
        .iter()
        .filter_map(|n| graphs.get(n)?.shortest_paths_from(&g.src)?.dist_to(&g.dst))
        .reduce(f64::max)
}

pub(crate) fn build_flyby_state<'a>(
    board: &'a BoardIr,
    pads: &'a [PadItem],
    effective_groups: &'a [MatchGroupRule],
    cfg: &TuneOptions,
) -> FlyByState<'a> {
    let flyby_nets: BTreeSet<&'a str> = effective_groups
        .iter()
        .filter(|r| r.from_refdes.is_some())
        .flat_map(|r| r.nets.iter().map(String::as_str))
        .filter(|n| !board.is_net_ignored(n, &cfg.ignored_nets))
        .collect();

    let inputs = FlyByGraphInputs::new(board, pads, &flyby_nets);
    let mut tracks_by_net: HashMap<&str, Vec<(usize, &Track)>> = HashMap::new();
    for (ti, t) in board.tracks.iter().enumerate() {
        if let Some(&net) = flyby_nets.get(t.net.as_str()) {
            tracks_by_net.entry(net).or_default().push((ti, t));
        }
    }
    let mut graphs = HashMap::with_capacity(flyby_nets.len());
    for &net in &flyby_nets {
        let nt = tracks_by_net.get(net).map_or(&[][..], Vec::as_slice);
        graphs.insert(net.to_string(), inputs.build_net_graph(board, net, nt));
    }

    let mut groups = Vec::new();
    for (ri, rule) in effective_groups.iter().enumerate() {
        let Some(ref src) = rule.from_refdes else {
            continue;
        };
        let min_nets = if rule.target_nm.is_some() { 1 } else { 2 };
        for dst in discover_flyby_targets(
            board,
            pads,
            src,
            &rule.to_refdes,
            rule.nets.iter().map(String::as_str),
            min_nets,
        ) {
            let mut seen_nets = BTreeSet::new();
            let mut nets = Vec::new();
            let mut init_lens = BTreeMap::new();
            for net in &rule.nets {
                if !seen_nets.insert(net.as_str()) || board.is_net_ignored(net, &cfg.ignored_nets) {
                    continue;
                }
                let has_pair = graphs
                    .get(net.as_str())
                    .is_some_and(|gr| gr.has_refdes(src) && gr.has_refdes(&dst));
                if !has_pair {
                    continue;
                }
                let d = graphs
                    .get(net.as_str())
                    .and_then(|gr| gr.shortest_paths_from(src))
                    .and_then(|sr| sr.dist_to(&dst));
                if !net_allowed(board, net, cfg) && d.is_none() {
                    continue;
                }
                if let Some(dist) = d {
                    init_lens.insert(net.clone(), dist);
                }
                nets.push(net.clone());
            }
            if nets.is_empty() {
                continue;
            }
            let init_hi = if let Some(t) = rule.target_nm {
                t as f64
            } else {
                init_lens.values().copied().reduce(f64::max).unwrap_or(0.0)
            };
            groups.push(FlyByTargetGroup {
                rule_idx: ri,
                label: format!("{}:{src}->{dst}", rule.name),
                src: src.clone(),
                dst,
                nets,
                tolerance_nm: rule.tolerance_nm,
                target_nm: rule.target_nm,
                init_lens,
                init_hi,
            });
        }
    }
    groups.sort_by(|a, b| {
        a.init_hi
            .total_cmp(&b.init_hi)
            .then_with(|| a.rule_idx.cmp(&b.rule_idx))
            .then_with(|| a.label.cmp(&b.label))
    });

    FlyByState {
        inputs,
        graphs,
        groups,
        flyby_nets,
    }
}

struct FlyByGoal {
    gi: usize,
    pass: usize,
    min_req: f64,
    desired: f64,
    self_upper: f64,
    total_upper: Option<f64>,
}

fn tune_flyby_net(
    scene: &mut TuneScene<'_>,
    state: &mut FlyByState<'_>,
    goal: &FlyByGoal,
    net: &str,
    cur_total_len: &mut f64,
    stats: &mut BTreeMap<String, (usize, usize)>,
) -> f64 {
    let g_src = state.groups[goal.gi].src.clone();
    let g_dst = state.groups[goal.gi].dst.clone();
    let same_net_clr = scene.board.net_clearance(net).max(1);
    let mut rem_uncoupled = diff_pair_uncoupled_budget(scene, net);
    let mut total_delta = 0.0_f64;
    let max_iters = scene.tracks.len().max(32) * 2;

    for _ in 0..max_iters {
        if rem_uncoupled.is_some_and(|rem| rem <= 1_000.0) {
            break;
        }
        let Some(search) = state
            .graphs
            .get(net)
            .and_then(|gr| gr.shortest_paths_from(&g_src))
        else {
            break;
        };
        let Some(cur_fl) = search.dist_to(&g_dst) else {
            break;
        };
        if cur_fl >= goal.min_req - EPS_NM {
            break;
        }
        let path_segs = search.path_segments_to(&g_dst);
        if path_segs.is_empty() {
            break;
        }
        let min_needed = (goal.min_req - cur_fl).max(0.0);
        let want = (goal.desired - cur_fl).max(0.0);
        let base_cap = (goal.self_upper - cur_fl).max(0.0);
        let total_cap = goal
            .total_upper
            .map_or(f64::INFINITY, |u| (u - *cur_total_len).max(0.0));
        if base_cap.min(total_cap) <= 1_000.0 || want <= EPS_NM {
            break;
        }

        let mut other_caps: Vec<(f64, Vec<TrackSeg>)> = Vec::new();
        let mut other_target_paths: Vec<Vec<TrackSeg>> = Vec::new();
        for (oi, other) in state.groups.iter().enumerate() {
            if oi == goal.gi || !other.nets.iter().any(|n| n == net) {
                continue;
            }
            let same_pair = (other.src == g_src && other.dst == g_dst)
                || (other.src == g_dst && other.dst == g_src);
            let Some(os) = state
                .graphs
                .get(net)
                .and_then(|gr| gr.shortest_paths_from(&other.src))
            else {
                continue;
            };
            let Some(ofl) = os.dist_to(&other.dst) else {
                continue;
            };
            let o_segs = os.path_segments_to(&other.dst);
            if !same_pair {
                other_target_paths.push(o_segs.clone());
            }
            // Allow overlapping relative groups on the same (src, dst) to rise via fixed-point passes.
            if let Some(t) = other.target_nm {
                let upper = (t + other.tolerance_nm.max(0)) as f64;
                other_caps.push(((upper - ofl).max(0.0), o_segs));
            } else if !same_pair
                && (goal.pass > 0 || oi < goal.gi)
                && let Some(hi) = flyby_group_hi(other, &state.graphs)
            {
                other_caps.push(((hi - ofl).max(0.0), o_segs));
            }
        }

        let candidates = sorted_net_track_candidates(scene, net);
        let mut prepared = Vec::new();
        let mut span_choices = Vec::new();
        for (orig_idx, _) in candidates {
            let Some(track_spans) = prepare_track_spans(scene, orig_idx, net, same_net_clr) else {
                continue;
            };
            let p_idx = prepared.len();
            for (si, &(span_a, span_b, meanderable)) in track_spans.subspans.iter().enumerate() {
                if !meanderable || !span_on_path(orig_idx, span_a, span_b, &path_segs) {
                    continue;
                }
                let mut eff_cap = base_cap.min(total_cap);
                for (rem_headroom, o_segs) in &other_caps {
                    if span_on_path(orig_idx, span_a, span_b, o_segs) {
                        eff_cap = eff_cap.min(*rem_headroom);
                    }
                }
                if eff_cap <= 1_000.0 {
                    continue;
                }
                let shared_count = other_target_paths
                    .iter()
                    .filter(|segs| span_on_path(orig_idx, span_a, span_b, segs))
                    .count();
                span_choices.push((
                    shared_count,
                    Reverse(OrdF64(span_a.dist(span_b))),
                    orig_idx,
                    si,
                    p_idx,
                    eff_cap,
                ));
            }
            prepared.push(track_spans);
        }
        span_choices.sort_by_key(|&(sc, sl, oi, si, _, _)| (sc, sl, oi, si));

        let mut sub_progress = 0.0_f64;
        for (_, _, _, si, p_idx, eff_cap) in span_choices {
            let req = SpanTryReq {
                si,
                min_needed,
                want,
                cap: eff_cap,
                rem_uncoupled,
            };
            if let Some(res) = try_meander_span(scene, &prepared[p_idx], &req) {
                *cur_total_len += res.delta;
                total_delta += res.delta;
                sub_progress += res.delta;
                if let Some(ref mut rem) = rem_uncoupled {
                    *rem = (*rem - (res.base_span + res.delta)).max(0.0);
                }
                let entry = stats.entry(net.to_string()).or_insert((0, 0));
                entry.0 += 1;
                entry.1 += res.added_segs;
                state.graphs.insert(
                    net.to_string(),
                    rebuild_scene_net_graph(scene, &state.inputs, net),
                );
                break;
            }
        }
        if sub_progress <= 1_000.0 {
            break;
        }
    }
    total_delta
}

pub(crate) fn tune_flyby_groups(
    scene: &mut TuneScene<'_>,
    state: &mut FlyByState<'_>,
    cfg: &TuneOptions,
    max_bounds: &BTreeMap<String, f64>,
    cur_total_lengths: &mut BTreeMap<String, f64>,
    stats: &mut BTreeMap<String, (usize, usize)>,
) {
    if state.groups.is_empty() {
        return;
    }
    let max_passes = (state.groups.len() + 2).max(4);
    for pass in 0..max_passes {
        let mut pass_progress = 0.0_f64;
        for gi in 0..state.groups.len() {
            let g = &state.groups[gi];
            let tol = g.tolerance_nm.max(0) as f64;
            let (min_req, desired, self_upper) = if let Some(t) = g.target_nm {
                (t as f64 - tol, t as f64, t as f64 + tol)
            } else if g.nets.len() >= 2 {
                let Some(hi) = flyby_group_hi(g, &state.graphs) else {
                    continue;
                };
                (hi - tol, hi, hi)
            } else {
                continue;
            };
            let mut short: Vec<(String, f64)> = g
                .nets
                .iter()
                .filter(|n| net_allowed(scene.board, n, cfg))
                .filter_map(|n| {
                    let fl = state
                        .graphs
                        .get(n.as_str())?
                        .shortest_paths_from(&g.src)?
                        .dist_to(&g.dst)?;
                    (fl < min_req - EPS_NM).then(|| (n.clone(), (desired - fl).max(0.0)))
                })
                .collect();
            short.sort_by(|a, b| b.1.total_cmp(&a.1).then_with(|| a.0.cmp(&b.0)));

            for (net, _) in short {
                let mut cur_tot = cur_total_lengths.get(&net).copied().unwrap_or(0.0);
                let goal = FlyByGoal {
                    gi,
                    pass,
                    min_req,
                    desired,
                    self_upper,
                    total_upper: max_bounds.get(&net).copied(),
                };
                let d = tune_flyby_net(scene, state, &goal, &net, &mut cur_tot, stats);
                cur_total_lengths.insert(net, cur_tot);
                pass_progress += d;
            }
        }
        if pass_progress <= 1_000.0 {
            break;
        }
    }
}
