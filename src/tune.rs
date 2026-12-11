use std::collections::{BTreeMap, BTreeSet, HashSet};
use std::time::Instant;

use serde::{Deserialize, Serialize};

use crate::drc_constraints::{collect_net_lengths, measure_leg_uncoupled};
use crate::drc_scene::collect_pads;
use crate::geom::EPS_NM;
use crate::ir::{BoardIr, MatchGroupRule, Nm, Pt, Track};
use crate::tune_checks::{SpanContext, TuneScene};
use crate::tune_flyby::{
    FlyByState, FlyByTargetGroup, build_flyby_state, rebuild_scene_net_graph, tune_flyby_groups,
};
use crate::tune_geom::{find_best_meander_for_span, split_subspans};

/// Options controlling `match_groups` trombone length-matching.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct TuneOptions {
    #[serde(default)]
    pub only_nets: Option<HashSet<String>>,
    #[serde(default)]
    pub ignored_nets: HashSet<String>,
}

/// Per-net tuning summary within a `MatchGroupRule`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct TuneNetReport {
    pub net: String,
    pub before_nm: Nm,
    pub after_nm: Nm,
    pub target_nm: Nm,
    pub added_meanders: usize,
    pub added_segments: usize,
    pub met: bool,
}

/// Per-group tuning summary for a `MatchGroupRule`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct TuneGroupReport {
    pub name: String,
    pub target_nm: Nm,
    pub tolerance_nm: Nm,
    pub skew_before_nm: Nm,
    pub skew_after_nm: Nm,
    pub nets: Vec<TuneNetReport>,
    pub unmet_nets: Vec<String>,
    pub met: bool,
}

/// Complete report returned by `tune_match_groups`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct TuneReport {
    pub ok: bool,
    pub groups: Vec<TuneGroupReport>,
    pub tuned_nets: usize,
    pub added_meanders: usize,
    pub added_segments: usize,
    pub unmet_nets: Vec<String>,
    pub elapsed_ms: u128,
}

#[derive(Clone, Copy)]
struct NetTarget {
    min_required: f64,
    desired_target: f64,
    upper_bound: f64,
}

/// Rejects `--only` targets that match neither a board net nor a `NetClass`.
pub fn validate_tune_targets(board: &BoardIr, targets: &HashSet<String>) -> Result<(), String> {
    if targets.is_empty() {
        return Ok(());
    }
    let nets: HashSet<String> = board.all_net_names().into_iter().collect();
    for t in targets {
        let is_net = nets.contains(t);
        let is_class = t == "Default"
            || board.net_classes.contains_key(t)
            || board.nets.values().any(|n| n.class == *t);
        if !is_net && !is_class {
            return Err(format!("unknown --only target '{t}'"));
        }
    }
    Ok(())
}

pub(crate) fn net_allowed(board: &BoardIr, net: &str, cfg: &TuneOptions) -> bool {
    if board.is_net_ignored(net, &cfg.ignored_nets) {
        return false;
    }
    cfg.only_nets
        .as_ref()
        .is_none_or(|only| board.net_in_filter(net, only))
}

fn relative_group_hi(
    nets: &[String],
    lengths: &BTreeMap<String, f64>,
    desireds: &BTreeMap<String, f64>,
) -> Option<f64> {
    nets.iter()
        .filter_map(|n| {
            let cur = lengths.get(n).copied().unwrap_or(0.0);
            (cur > EPS_NM).then(|| cur.max(desireds.get(n).copied().unwrap_or(0.0)))
        })
        .reduce(f64::max)
}

fn effective_match_groups(board: &BoardIr) -> Vec<MatchGroupRule> {
    let mut groups = board.constraints.match_groups.clone();
    for rule in &board.constraints.diff_pairs {
        if let Some(tol) = rule.max_skew_nm {
            groups.push(MatchGroupRule {
                name: format!("diff_pair:{}", rule.name),
                nets: vec![rule.pos_net.clone(), rule.neg_net.clone()],
                tolerance_nm: tol,
                target_nm: None,
                from_refdes: rule.from_refdes.clone(),
                to_refdes: rule.to_refdes.clone(),
            });
        }
    }
    groups
}

fn collect_upper_bounds(board: &BoardIr, groups: &[MatchGroupRule]) -> BTreeMap<String, f64> {
    let mut upper_bounds: BTreeMap<String, f64> = BTreeMap::new();
    for rule in &board.constraints.max_lengths {
        for net in &rule.nets {
            upper_bounds
                .entry(net.clone())
                .and_modify(|v| *v = v.min(rule.max_nm as f64))
                .or_insert(rule.max_nm as f64);
        }
    }
    for rule in groups {
        if let Some(target) = rule.target_nm {
            let upper = (target + rule.tolerance_nm.max(0)) as f64;
            for net in &rule.nets {
                upper_bounds
                    .entry(net.clone())
                    .and_modify(|v| *v = v.min(upper))
                    .or_insert(upper);
            }
        }
    }
    upper_bounds
}

fn compute_net_targets(
    groups: &[MatchGroupRule],
    fixed_bounds: &BTreeMap<String, f64>,
    lengths: &BTreeMap<String, f64>,
) -> BTreeMap<String, NetTarget> {
    let mut upper_bounds = fixed_bounds.clone();
    let mut min_reqs: BTreeMap<String, f64> = BTreeMap::new();
    let mut desireds: BTreeMap<String, f64> = BTreeMap::new();
    for _ in 0..=groups.len() {
        let mut changed = false;
        for rule in groups {
            let tol = rule.tolerance_nm.max(0) as f64;
            let (req, desired_val) = if let Some(target) = rule.target_nm {
                let t = target as f64;
                (t - tol, t)
            } else if rule.nets.len() >= 2 {
                let Some(group_hi) = relative_group_hi(&rule.nets, lengths, &desireds) else {
                    continue;
                };
                (group_hi - tol, group_hi)
            } else {
                continue;
            };
            for net in &rule.nets {
                let cur = lengths.get(net).copied().unwrap_or(0.0);
                if cur > EPS_NM && cur < req - EPS_NM {
                    let prev_req = min_reqs.get(net).copied().unwrap_or(0.0);
                    if req > prev_req + EPS_NM {
                        min_reqs.insert(net.clone(), req);
                        changed = true;
                    }
                    let d = upper_bounds
                        .get(net)
                        .copied()
                        .map_or(desired_val, |u| desired_val.min(u));
                    let prev_d = desireds.get(net).copied().unwrap_or(0.0);
                    if d > prev_d + EPS_NM {
                        desireds.insert(net.clone(), d);
                        changed = true;
                    }
                }
            }
        }
        if !changed {
            break;
        }
    }

    for rule in groups {
        if rule.target_nm.is_none()
            && rule.nets.len() >= 2
            && let Some(group_hi) = relative_group_hi(&rule.nets, lengths, &desireds)
        {
            for net in &rule.nets {
                upper_bounds
                    .entry(net.clone())
                    .and_modify(|v| *v = v.min(group_hi))
                    .or_insert(group_hi);
            }
        }
    }

    let mut targets = BTreeMap::new();
    for (net, min_req) in min_reqs {
        let upper = upper_bounds.get(&net).copied().unwrap_or(f64::INFINITY);
        let desired = desireds.get(&net).copied().unwrap_or(min_req).min(upper);
        let cur = lengths.get(&net).copied().unwrap_or(0.0);
        if upper > cur + EPS_NM && desired > cur + EPS_NM {
            targets.insert(
                net,
                NetTarget {
                    min_required: min_req,
                    desired_target: desired,
                    upper_bound: upper,
                },
            );
        }
    }
    targets
}

fn ordered_total_targets(
    board: &BoardIr,
    cfg: &TuneOptions,
    total_groups: &[MatchGroupRule],
    fixed_bounds: &BTreeMap<String, f64>,
    lengths: &BTreeMap<String, f64>,
) -> Vec<(String, NetTarget, f64)> {
    let mut ordered: Vec<(String, NetTarget, f64)> =
        compute_net_targets(total_groups, fixed_bounds, lengths)
            .into_iter()
            .filter(|(net, _)| net_allowed(board, net, cfg))
            .map(|(net, tgt)| {
                let cur = lengths.get(&net).copied().unwrap_or(0.0);
                let deficit = (tgt.desired_target - cur).max(0.0);
                (net, tgt, deficit)
            })
            .collect();
    ordered.sort_by(|a, b| b.2.total_cmp(&a.2).then_with(|| a.0.cmp(&b.0)));
    ordered
}

pub(crate) fn diff_pair_uncoupled_budget(scene: &TuneScene<'_>, net: &str) -> Option<f64> {
    scene.board.diff_pair_for_net(net).map(|rule| {
        let partner_net = if rule.pos_net == net {
            &rule.neg_net
        } else {
            &rule.pos_net
        };
        let collect_net_tracks = |n: &str| -> Vec<&Track> {
            scene
                .tracks_by_net
                .get(n)
                .into_iter()
                .flatten()
                .filter_map(|&i| scene.tracks[i].as_ref())
                .collect()
        };
        let own = collect_net_tracks(net);
        let partner = collect_net_tracks(partner_net);
        let target_gap = scene.board.diff_pair_gap_nm(rule);
        let (used, _, _) =
            measure_leg_uncoupled(&own, &partner, target_gap, rule.gap_tolerance_nm, |layer| {
                scene.voltage.as_ref().map_or(target_gap, |v| {
                    let (surf, _) = v.surface(layer, false, false);
                    v.clamp_req(scene.board, &rule.pos_net, &rule.neg_net, surf, target_gap)
                })
            });
        (rule.effective_max_uncoupled_nm() as f64 - used).max(0.0)
    })
}

pub(crate) struct SpanTuneResult {
    pub(crate) delta: f64,
    pub(crate) base_span: f64,
    pub(crate) added_segs: usize,
}

pub(crate) struct PreparedTrackSpans<'a> {
    pub(crate) orig_idx: usize,
    pub(crate) net: &'a str,
    pub(crate) layer: String,
    pub(crate) a: Pt,
    pub(crate) b: Pt,
    pub(crate) width: Nm,
    pub(crate) same_net_clr: Nm,
    pub(crate) step: f64,
    pub(crate) subspans: Vec<(Pt, Pt, bool)>,
}

pub(crate) struct SpanTryReq {
    pub(crate) si: usize,
    pub(crate) min_needed: f64,
    pub(crate) want: f64,
    pub(crate) cap: f64,
    pub(crate) rem_uncoupled: Option<f64>,
}

pub(crate) fn prepare_track_spans<'a>(
    scene: &mut TuneScene<'_>,
    orig_idx: usize,
    net: &'a str,
    same_net_clr: Nm,
) -> Option<PreparedTrackSpans<'a>> {
    let t = scene.tracks[orig_idx].as_ref()?;
    let (layer, a, b, width) = (t.layer.clone(), t.a, t.b, t.width);
    let step = (width + same_net_clr).max(10_000) as f64;
    let protected = scene.protected_intervals(orig_idx, net, &layer, a, b, width);
    let subspans = split_subspans(a, b, &protected);
    Some(PreparedTrackSpans {
        orig_idx,
        net,
        layer,
        a,
        b,
        width,
        same_net_clr,
        step,
        subspans,
    })
}

pub(crate) fn try_meander_span(
    scene: &mut TuneScene<'_>,
    track: &PreparedTrackSpans<'_>,
    req: &SpanTryReq,
) -> Option<SpanTuneResult> {
    let (span_a, span_b, meanderable) = track.subspans[req.si];
    if !meanderable {
        return None;
    }
    let span_len = span_a.dist(span_b);
    if span_len < 3.0 * track.step {
        return None;
    }
    let pad_lead_a = scene.endpoint_pad_clear_lead(
        track.net,
        &track.layer,
        span_a,
        track.width,
        track.same_net_clr,
        track.step,
    );
    let pad_lead_b = scene.endpoint_pad_clear_lead(
        track.net,
        &track.layer,
        span_b,
        track.width,
        track.same_net_clr,
        track.step,
    );
    let (lead_a, lead_b) = if pad_lead_a + pad_lead_b + track.step <= span_len {
        (pad_lead_a, pad_lead_b)
    } else {
        (track.step, track.step)
    };
    let ctx = SpanContext {
        orig_idx: track.orig_idx,
        net: track.net,
        layer: &track.layer,
        width: track.width,
        span_a,
        span_b,
        step: track.step,
        max_uncoupled_budget: req.rem_uncoupled,
    };
    let cand = find_best_meander_for_span(
        scene,
        &ctx,
        lead_a,
        lead_b,
        req.min_needed,
        req.want,
        req.cap,
    )?;

    let mut replacement = Vec::new();
    let mut push_seg = |pa, pb| {
        replacement.push(Track {
            net: track.net.to_string(),
            layer: track.layer.clone(),
            a: pa,
            b: pb,
            width: track.width,
            locked: false,
        });
    };
    for &(pa, pb, _) in &track.subspans[..req.si] {
        push_seg(pa, pb);
    }
    for w in cand.pts.windows(2) {
        push_seg(w[0], w[1]);
    }
    for &(pa, pb, _) in &track.subspans[req.si + 1..] {
        push_seg(pa, pb);
    }

    let delta = replacement.iter().map(|t| t.a.dist(t.b)).sum::<f64>() - track.a.dist(track.b);
    if delta <= 0.0 || delta > req.cap + EPS_NM {
        return None;
    }
    if let Some(rem) = req.rem_uncoupled
        && cand.base_span + delta > rem + EPS_NM
    {
        return None;
    }
    let added_segs = replacement.len().saturating_sub(1);
    scene.commit_replacement(track.orig_idx, replacement);
    Some(SpanTuneResult {
        delta,
        base_span: cand.base_span,
        added_segs,
    })
}

pub(crate) fn sorted_net_track_candidates(scene: &TuneScene<'_>, net: &str) -> Vec<(usize, f64)> {
    let mut candidates: Vec<(usize, f64)> = scene
        .tracks_by_net
        .get(net)
        .into_iter()
        .flat_map(|idxs| idxs.iter().copied())
        .filter_map(|i| {
            let t = scene.tracks[i].as_ref()?;
            (!t.locked && t.a != t.b && t.width > 0).then(|| (i, t.a.dist(t.b)))
        })
        .collect();
    candidates.sort_by(|a, b| b.1.total_cmp(&a.1).then_with(|| a.0.cmp(&b.0)));
    candidates
}

fn try_meander_track(
    scene: &mut TuneScene<'_>,
    orig_idx: usize,
    net: &str,
    same_net_clr: Nm,
    target: NetTarget,
    cur_len: f64,
    rem_uncoupled: Option<f64>,
) -> Option<SpanTuneResult> {
    let min_needed = (target.min_required - cur_len).max(0.0);
    let want = (target.desired_target - cur_len).max(0.0);
    let cap = (target.upper_bound - cur_len).max(0.0);
    if cap <= 1_000.0 || want <= EPS_NM {
        return None;
    }
    let track = prepare_track_spans(scene, orig_idx, net, same_net_clr)?;
    for si in 0..track.subspans.len() {
        let req = SpanTryReq {
            si,
            min_needed,
            want,
            cap,
            rem_uncoupled,
        };
        if let Some(res) = try_meander_span(scene, &track, &req) {
            return Some(res);
        }
    }
    None
}

fn tune_single_net(
    scene: &mut TuneScene<'_>,
    net: &str,
    cur_len: &mut f64,
    target: NetTarget,
) -> (usize, usize) {
    let mut meanders_added = 0usize;
    let mut segs_delta = 0usize;
    let same_net_clr = scene.board.net_clearance(net).max(1);
    let mut rem_uncoupled = diff_pair_uncoupled_budget(scene, net);

    for _pass in 0..3 {
        if *cur_len >= target.min_required - EPS_NM
            || rem_uncoupled.is_some_and(|rem| rem <= 1_000.0)
        {
            break;
        }
        let candidates = sorted_net_track_candidates(scene, net);
        let mut progress = 0.0_f64;
        for (orig_idx, _) in candidates {
            if *cur_len >= target.min_required - EPS_NM
                || rem_uncoupled.is_some_and(|rem| rem <= 1_000.0)
            {
                break;
            }
            if let Some(res) = try_meander_track(
                scene,
                orig_idx,
                net,
                same_net_clr,
                target,
                *cur_len,
                rem_uncoupled,
            ) {
                *cur_len += res.delta;
                if let Some(ref mut rem) = rem_uncoupled {
                    *rem = (*rem - (res.base_span + res.delta)).max(0.0);
                }
                progress += res.delta;
                meanders_added += 1;
                segs_delta += res.added_segs;
            }
        }
        if progress <= 1_000.0 {
            break;
        }
    }
    (meanders_added, segs_delta)
}

fn group_skew_nm(rule_nets: &[String], lengths: &BTreeMap<String, f64>, target: Option<Nm>) -> Nm {
    if let Some(t) = target {
        rule_nets
            .iter()
            .map(|n| (lengths.get(n).copied().unwrap_or(0.0) - t as f64).abs())
            .fold(0.0_f64, f64::max)
            .round() as Nm
    } else if rule_nets.len() >= 2 {
        let mut min_l = f64::INFINITY;
        let mut max_l = f64::NEG_INFINITY;
        for n in rule_nets {
            let l = lengths.get(n).copied().unwrap_or(0.0);
            min_l = min_l.min(l);
            max_l = max_l.max(l);
        }
        (max_l - min_l).max(0.0).round() as Nm
    } else {
        0
    }
}

struct GroupReportInput<'a> {
    name: String,
    nets: &'a [String],
    target_nm: Option<Nm>,
    tolerance_nm: Nm,
    init_map: &'a BTreeMap<String, f64>,
    final_map: &'a BTreeMap<String, f64>,
    is_flyby: bool,
}

fn build_group_report(
    input: GroupReportInput<'_>,
    per_net_stats: &BTreeMap<String, (usize, usize)>,
    all_unmet: &mut BTreeSet<String>,
) -> TuneGroupReport {
    let filter_keys = |map: &BTreeMap<String, f64>| -> Vec<String> {
        if input.is_flyby {
            input
                .nets
                .iter()
                .filter(|n| map.contains_key(*n))
                .cloned()
                .collect()
        } else {
            input.nets.to_vec()
        }
    };
    let init_nets = filter_keys(input.init_map);
    let final_nets = filter_keys(input.final_map);
    let skew_before = group_skew_nm(&init_nets, input.init_map, input.target_nm);
    let skew_after = group_skew_nm(&final_nets, input.final_map, input.target_nm);
    let target_nm = input.target_nm.unwrap_or_else(|| {
        final_nets
            .iter()
            .filter_map(|n| input.final_map.get(n).copied().filter(|&l| l > EPS_NM))
            .reduce(f64::max)
            .unwrap_or(0.0)
            .round() as Nm
    });
    let tol = input.tolerance_nm as f64 + EPS_NM;
    let mut net_reports = Vec::with_capacity(input.nets.len());
    let mut group_unmet = Vec::new();
    for net in input.nets {
        let before = input.init_map.get(net).copied().unwrap_or(0.0);
        let after_opt = input.final_map.get(net).copied();
        let after = after_opt.unwrap_or(0.0);
        let met = if input.is_flyby && after_opt.is_none() {
            input.target_nm.is_none() && input.nets.len() < 2
        } else if let Some(t) = input.target_nm {
            (after - t as f64).abs() <= tol
        } else if input.nets.len() >= 2 {
            let positive = input.is_flyby || after > EPS_NM;
            positive && (target_nm as f64 - after) <= tol
        } else {
            true
        };
        if !met {
            group_unmet.push(net.clone());
            all_unmet.insert(net.clone());
        }
        let (added_meanders, added_segments) = per_net_stats.get(net).copied().unwrap_or((0, 0));
        net_reports.push(TuneNetReport {
            net: net.clone(),
            before_nm: before.round() as Nm,
            after_nm: after.round() as Nm,
            target_nm,
            added_meanders,
            added_segments,
            met,
        });
    }
    let met = skew_after as f64 <= tol && group_unmet.is_empty();
    TuneGroupReport {
        name: input.name,
        target_nm,
        tolerance_nm: input.tolerance_nm,
        skew_before_nm: skew_before,
        skew_after_nm: skew_after,
        nets: net_reports,
        unmet_nets: group_unmet,
        met,
    }
}

fn run_total_pass(
    scene: &mut TuneScene<'_>,
    ordered: Vec<(String, NetTarget, f64)>,
    cur_lengths: &mut BTreeMap<String, f64>,
    per_net_stats: &mut BTreeMap<String, (usize, usize)>,
    mut on_tuned: impl FnMut(&TuneScene<'_>, &str),
) {
    for (net, tgt, _) in ordered {
        let mut len = cur_lengths.get(&net).copied().unwrap_or(0.0);
        let (m, s) = tune_single_net(scene, &net, &mut len, tgt);
        cur_lengths.insert(net.clone(), len);
        if m > 0 {
            let e = per_net_stats.entry(net.clone()).or_insert((0, 0));
            e.0 += m;
            e.1 += s;
            on_tuned(scene, &net);
        }
    }
}

/// Lengthens short nets in `constraints.match_groups` using DRC-clean trombone meanders.
pub fn tune_match_groups(board: &mut BoardIr, cfg: &TuneOptions) -> TuneReport {
    let t0 = Instant::now();
    let effective_groups = effective_match_groups(board);
    let initial_lengths: BTreeMap<String, f64> = collect_net_lengths(board)
        .into_iter()
        .map(|(k, v)| (k.to_string(), v))
        .collect();
    let total_groups: Vec<MatchGroupRule> = effective_groups
        .iter()
        .filter(|r| r.from_refdes.is_none())
        .cloned()
        .collect();
    let has_flyby = effective_groups.iter().any(|r| r.from_refdes.is_some());
    let max_bounds = collect_upper_bounds(board, &effective_groups);
    let ordered_total =
        ordered_total_targets(board, cfg, &total_groups, &max_bounds, &initial_lengths);
    let mut per_net_stats: BTreeMap<String, (usize, usize)> = BTreeMap::new();
    let cu_layers = board.copper_layer_names();
    let pads = has_flyby.then(|| collect_pads(board, &cu_layers));
    let mut flyby = pads
        .as_deref()
        .map(|p| build_flyby_state(board, p, &effective_groups, cfg));
    let mut final_flyby_maps: BTreeMap<usize, BTreeMap<String, f64>> = BTreeMap::new();

    let mut new_tracks = None;
    if !ordered_total.is_empty() || flyby.as_ref().is_some_and(|f| !f.groups.is_empty()) {
        let mut cur_lengths = initial_lengths.clone();
        let mut scene = TuneScene::new(board, &cu_layers);
        let sync_flyby = |sc: &TuneScene<'_>, net: &str, fb: &mut Option<FlyByState<'_>>| {
            if let Some(f) = fb.as_mut()
                && f.flyby_nets.contains(net)
            {
                f.graphs
                    .insert(net.to_string(), rebuild_scene_net_graph(sc, &f.inputs, net));
            }
        };
        run_total_pass(
            &mut scene,
            ordered_total,
            &mut cur_lengths,
            &mut per_net_stats,
            |sc, net| sync_flyby(sc, net, &mut flyby),
        );
        if let Some(f) = flyby.as_mut()
            && !f.groups.is_empty()
        {
            tune_flyby_groups(
                &mut scene,
                f,
                cfg,
                &max_bounds,
                &mut cur_lengths,
                &mut per_net_stats,
            );
            // Re-run total/diff_pair pass so partner nets catch up after fly-by lengthening.
            let post = ordered_total_targets(board, cfg, &total_groups, &max_bounds, &cur_lengths);
            run_total_pass(
                &mut scene,
                post,
                &mut cur_lengths,
                &mut per_net_stats,
                |sc, net| {
                    if f.flyby_nets.contains(net) {
                        f.graphs
                            .insert(net.to_string(), rebuild_scene_net_graph(sc, &f.inputs, net));
                    }
                },
            );
            for (gi, g) in f.groups.iter().enumerate() {
                let mut f_map = BTreeMap::new();
                for net in &g.nets {
                    if let Some(d) = f
                        .graphs
                        .get(net.as_str())
                        .and_then(|gr| gr.shortest_paths_from(&g.src))
                        .and_then(|sr| sr.dist_to(&g.dst))
                    {
                        f_map.insert(net.clone(), d);
                    }
                }
                final_flyby_maps.insert(gi, f_map);
            }
        }
        new_tracks = Some(scene.into_tracks());
    }
    let flyby_groups = flyby.map_or_else(Vec::new, |f| f.groups);
    if let Some(tracks) = new_tracks {
        board.tracks = tracks;
    }

    let final_lengths: BTreeMap<String, f64> = collect_net_lengths(board)
        .into_iter()
        .map(|(k, v)| (k.to_string(), v))
        .collect();

    let mut groups = Vec::new();
    let mut all_unmet: BTreeSet<String> = BTreeSet::new();
    let mut all_ok = true;
    for (ri, rule) in effective_groups.iter().enumerate() {
        if rule.from_refdes.is_none() {
            let rep = build_group_report(
                GroupReportInput {
                    name: rule.name.clone(),
                    nets: &rule.nets,
                    target_nm: rule.target_nm,
                    tolerance_nm: rule.tolerance_nm,
                    init_map: &initial_lengths,
                    final_map: &final_lengths,
                    is_flyby: false,
                },
                &per_net_stats,
                &mut all_unmet,
            );
            all_ok &= rep.met;
            groups.push(rep);
        } else {
            let mut matching: Vec<(usize, &FlyByTargetGroup)> = flyby_groups
                .iter()
                .enumerate()
                .filter(|(_, g)| g.rule_idx == ri)
                .collect();
            matching.sort_by(|a, b| a.1.label.cmp(&b.1.label));
            for (gi, g) in matching {
                let rep = build_group_report(
                    GroupReportInput {
                        name: g.label.clone(),
                        nets: &g.nets,
                        target_nm: g.target_nm,
                        tolerance_nm: g.tolerance_nm,
                        init_map: &g.init_lens,
                        final_map: &final_flyby_maps[&gi],
                        is_flyby: true,
                    },
                    &per_net_stats,
                    &mut all_unmet,
                );
                all_ok &= rep.met;
                groups.push(rep);
            }
        }
    }

    TuneReport {
        ok: all_ok,
        groups,
        tuned_nets: per_net_stats.len(),
        added_meanders: per_net_stats.values().map(|v| v.0).sum(),
        added_segments: per_net_stats.values().map(|v| v.1).sum(),
        unmet_nets: all_unmet.into_iter().collect(),
        elapsed_ms: t0.elapsed().as_millis(),
    }
}
