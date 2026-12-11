use std::collections::{BTreeMap, BTreeSet, HashMap};

use crate::drc::{Severity, Violation, ViolationKind};
use crate::drc_flight::{
    FlightSearchResult, NetFlightGraph, build_board_net_graphs, discover_flyby_targets,
};
use crate::drc_scene::{PadItem, collect_pads};
use crate::drc_voltage::VoltageCtx;
use crate::electrical::{TraceThermalContext, ipc2152_min_trace_width_nm, resolve_thermal_context};
use crate::geom::{
    EPS_NM, courtyard_world_polygon, for_each_segment_sample, point_in_polygon,
    point_to_segment_dist, polygon_to_polygon_dist, polygon_violates_clearance,
};
use crate::ir::{
    BBoxNm, BoardIr, CapProximityRule, DiffPairRule, MatchGroupRule, MinViasRule, Nm, Pt, Track,
};

const NON_PASSIVE_DESIGNATORS: &[&str] = &[
    "D", "J", "Q", "U", "P", "S", "K", "F", "Y", "X", "M", "T", "H", "W", "Z", "SW", "TP", "BT",
    "CN", "CR", "VR", "IC", "MH", "ZD", "LED", "CON", "CONN", "TVS", "ESD", "PT", "NT", "LDO",
    "BAT", "FET", "MOD", "ANT", "OSC", "XTAL",
];

pub(crate) fn is_passive_component(board: &BoardIr, refdes: &str, fp_name: &str) -> bool {
    let Some(fp) = board.footprints.get(fp_name) else {
        return false;
    };
    if fp.pads.len() > 2 {
        return false;
    }
    let u = refdes.to_ascii_uppercase();
    let segs: Vec<&str> = u.split('_').filter(|s| !s.is_empty()).collect();
    let Some(&last) = segs.last() else {
        return false;
    };
    let idx = last.trim_end_matches(|c: char| c.is_ascii_digit()).len();
    let (last_alpha, last_digits) = (&last[..idx], &last[idx..]);
    if matches!(last_alpha, "R" | "C" | "L" | "FB") {
        return true;
    }
    if segs.len() >= 2 && matches!(segs[segs.len() - 2], "R" | "C" | "L" | "FB") {
        let is_non_passive =
            !last_digits.is_empty() && NON_PASSIVE_DESIGNATORS.contains(&last_alpha);
        return !is_non_passive;
    }
    false
}

fn pl_net_pad_pts(
    pads: &[PadItem],
    pl_idx: usize,
    pl_pads: Option<&[usize]>,
    net: &str,
) -> Vec<Pt> {
    match pl_pads {
        Some(idxs) => idxs
            .iter()
            .map(|&pi| &pads[pi])
            .filter(|p| p.net == net)
            .map(|p| p.center)
            .collect(),
        None => pads
            .iter()
            .filter(|p| p.pl_idx == pl_idx && p.net == net)
            .map(|p| p.center)
            .collect(),
    }
}

fn cap_proximity_dist_for(
    board: &BoardIr,
    pads: &[PadItem],
    rule: &CapProximityRule,
    cap_idx: usize,
    ic_idx: usize,
    pads_by_pl: Option<&[Vec<usize>]>,
) -> f64 {
    let cap = &board.placements[cap_idx];
    let ic = &board.placements[ic_idx];
    let pts_for = |pl_idx: usize, fallback: Pt| -> Vec<Pt> {
        if rule.net.is_empty() {
            return vec![fallback];
        }
        let v = pl_net_pad_pts(
            pads,
            pl_idx,
            pads_by_pl.map(|m| m[pl_idx].as_slice()),
            &rule.net,
        );
        if v.is_empty() { vec![fallback] } else { v }
    };
    let cap_pts = pts_for(cap_idx, cap.pos);
    let ic_pts = pts_for(ic_idx, ic.pos);
    let mut min_dist = f64::INFINITY;
    for &b in &ic_pts {
        min_dist = min_dist.min(cap.pos.dist(b));
        for &a in &cap_pts {
            min_dist = min_dist.min(a.dist(b));
        }
    }
    min_dist
}

pub(crate) fn cap_proximity_dist(
    board: &BoardIr,
    pads: &[PadItem],
    rule: &CapProximityRule,
) -> Option<(usize, usize, f64)> {
    let cap_idx = board
        .placements
        .iter()
        .position(|p| p.refdes == rule.cap_refdes)?;
    let ic_idx = board
        .placements
        .iter()
        .position(|p| p.refdes == rule.ic_refdes)?;
    let min_dist = cap_proximity_dist_for(board, pads, rule, cap_idx, ic_idx, None);
    Some((cap_idx, ic_idx, min_dist))
}

fn count_rule_vias_for(
    board: &BoardIr,
    pads: &[PadItem],
    rule: &MinViasRule,
    pl_idx: Option<usize>,
    pl_pads: Option<&[usize]>,
    net_vias: Option<&[usize]>,
) -> (usize, Pt) {
    if rule.refdes.is_some() {
        let Some(pl_idx) = pl_idx else {
            return (0, Pt::default());
        };
        let pl = &board.placements[pl_idx];
        let cy = board
            .footprints
            .get(&pl.footprint)
            .map(|fp| courtyard_world_polygon(fp, pl))
            .unwrap_or_default();
        let pad_pts: BTreeSet<(Nm, Nm)> = pl_net_pad_pts(pads, pl_idx, pl_pads, &rule.net)
            .into_iter()
            .map(|p| (p.x, p.y))
            .collect();
        let matches = |pos: Pt| {
            point_in_polygon(pos, &cy)
                || pad_pts
                    .iter()
                    .any(|&(px, py)| pos.dist(Pt::new(px, py)) <= 500_000.0)
        };
        let c = match net_vias {
            Some(vis) => vis
                .iter()
                .filter(|&&vi| matches(board.vias[vi].pos))
                .count(),
            None => board
                .vias
                .iter()
                .filter(|v| v.net == rule.net && matches(v.pos))
                .count(),
        };
        (c, pl.pos)
    } else {
        match net_vias {
            Some(vis) => (
                vis.len(),
                vis.first()
                    .map(|&vi| board.vias[vi].pos)
                    .unwrap_or_default(),
            ),
            None => {
                let c = board.vias.iter().filter(|v| v.net == rule.net).count();
                let p = board
                    .vias
                    .iter()
                    .find(|v| v.net == rule.net)
                    .map(|v| v.pos)
                    .unwrap_or_default();
                (c, p)
            }
        }
    }
}

pub(crate) fn count_rule_vias(
    board: &BoardIr,
    pads: &[PadItem],
    rule: &MinViasRule,
) -> (usize, Pt) {
    let pl_idx = rule
        .refdes
        .as_ref()
        .and_then(|rd| board.placements.iter().position(|p| &p.refdes == rd));
    count_rule_vias_for(board, pads, rule, pl_idx, None, None)
}

pub(crate) fn check_cap_proximity(board: &BoardIr, pads: &[PadItem], out: &mut Vec<Violation>) {
    for rule in &board.constraints.cap_proximity {
        let Some((cap_idx, ic_idx, min_dist)) = cap_proximity_dist(board, pads, rule) else {
            continue;
        };
        let cap = &board.placements[cap_idx];
        let ic = &board.placements[ic_idx];
        if min_dist > rule.max_dist_nm as f64 + EPS_NM {
            let meas = min_dist.round() as Nm;
            out.push(Violation {
                kind: ViolationKind::CapProximity,
                severity: Severity::Error,
                layer: cap.side.cu_layer().to_string(),
                pos_nm: cap.pos,
                measured_nm: meas,
                required_nm: rule.max_dist_nm,
                item_a: cap.refdes.clone(),
                item_b: Some(ic.refdes.clone()),
                net_a: rule.net.clone(),
                net_b: String::new(),
                message: format!(
                    "{} distance to {} is {meas} nm > max {} nm",
                    cap.refdes, ic.refdes, rule.max_dist_nm
                ),
            });
        }
    }
}

pub(crate) fn collect_net_lengths(board: &BoardIr) -> BTreeMap<&str, f64> {
    let mut net_lengths: BTreeMap<&str, f64> = BTreeMap::new();
    for t in &board.tracks {
        *net_lengths.entry(t.net.as_str()).or_insert(0.0) += t.a.dist(t.b);
    }
    net_lengths
}

fn emit_match_group_violations<'a>(
    rule: &MatchGroupRule,
    item_a: String,
    tag: &str,
    samples: impl Iterator<Item = (&'a str, f64, Pt)>,
    out: &mut Vec<Violation>,
) {
    let mut seen = BTreeSet::new();
    if let Some(target) = rule.target_nm {
        for (net, len, pos) in samples {
            if !seen.insert(net) {
                continue;
            }
            let delta = (len - target as f64).abs();
            if delta > rule.tolerance_nm as f64 + EPS_NM {
                let meas = delta.round() as Nm;
                out.push(Violation {
                    kind: ViolationKind::MatchGroup,
                    severity: Severity::Error,
                    layer: String::new(),
                    pos_nm: pos,
                    measured_nm: meas,
                    required_nm: rule.tolerance_nm,
                    item_a: item_a.clone(),
                    item_b: Some(format!("net:{net}")),
                    net_a: net.to_string(),
                    net_b: String::new(),
                    message: format!(
                        "match group {tag} net {net} skew {meas} nm > tol {} nm",
                        rule.tolerance_nm
                    ),
                });
            }
        }
    } else {
        let mut min_e = ("", f64::INFINITY, Pt::default());
        let mut max_e = ("", f64::NEG_INFINITY, Pt::default());
        let mut count = 0usize;
        for (net, len, pos) in samples {
            if !seen.insert(net) {
                continue;
            }
            count += 1;
            if len < min_e.1 {
                min_e = (net, len, pos);
            }
            if len > max_e.1 {
                max_e = (net, len, pos);
            }
        }
        if count >= 2 {
            let skew = max_e.1 - min_e.1;
            if skew > rule.tolerance_nm as f64 + EPS_NM {
                let meas = skew.round() as Nm;
                out.push(Violation {
                    kind: ViolationKind::MatchGroup,
                    severity: Severity::Error,
                    layer: String::new(),
                    pos_nm: max_e.2,
                    measured_nm: meas,
                    required_nm: rule.tolerance_nm,
                    item_a,
                    item_b: Some(format!("net:{}..net:{}", min_e.0, max_e.0)),
                    net_a: max_e.0.to_string(),
                    net_b: min_e.0.to_string(),
                    message: format!(
                        "match group {tag} skew {meas} nm > tol {} nm",
                        rule.tolerance_nm
                    ),
                });
            }
        }
    }
}

fn query_flight_sample<'a>(
    graphs: &'a HashMap<&'a str, NetFlightGraph>,
    searches: &mut HashMap<(&'a str, &'a str), Option<FlightSearchResult<'a>>>,
    net: &'a str,
    src: &'a str,
    dst: &str,
) -> Option<(f64, Pt)> {
    let g = graphs.get(net)?;
    if !g.has_refdes(src) || !g.has_refdes(dst) {
        return None;
    }
    let search = searches
        .entry((net, src))
        .or_insert_with(|| g.shortest_paths_from(src));
    search.as_ref()?.dist_and_pos(dst)
}

fn check_flyby_match_group<'a>(
    board: &'a BoardIr,
    pads: &[PadItem],
    rule: &'a MatchGroupRule,
    src: &'a str,
    graphs: &'a HashMap<&'a str, NetFlightGraph>,
    searches: &mut HashMap<(&'a str, &'a str), Option<FlightSearchResult<'a>>>,
    out: &mut Vec<Violation>,
) {
    let min_nets = if rule.target_nm.is_some() { 1 } else { 2 };
    for dst in discover_flyby_targets(
        board,
        pads,
        src,
        &rule.to_refdes,
        rule.nets.iter().map(String::as_str),
        min_nets,
    ) {
        let mut samples = Vec::new();
        for net in &rule.nets {
            if let Some((len, pos)) = query_flight_sample(graphs, searches, net.as_str(), src, &dst)
            {
                samples.push((net.as_str(), len, pos));
            }
        }
        let item_a = format!("match_group:{}:{src}->{dst}", rule.name);
        let tag = format!("{} ({src} -> {dst})", rule.name);
        emit_match_group_violations(rule, item_a, &tag, samples.into_iter(), out);
    }
}

fn emit_diff_pair_skew(
    rule: &DiffPairRule,
    tol: Nm,
    pos_sample: (f64, Pt),
    neg_sample: (f64, Pt),
    endpoint_tag: Option<(&str, &str)>,
    out: &mut Vec<Violation>,
) {
    let (len_p, pos_p) = pos_sample;
    let (len_n, pos_n) = neg_sample;
    let skew = (len_p - len_n).abs();
    if skew <= tol as f64 + EPS_NM {
        return;
    }
    let (longer, shorter, pos) = if len_p >= len_n {
        (rule.pos_net.as_str(), rule.neg_net.as_str(), pos_p)
    } else {
        (rule.neg_net.as_str(), rule.pos_net.as_str(), pos_n)
    };
    let meas = skew.round() as Nm;
    let (item_a, message) = match endpoint_tag {
        Some((src, dst)) => (
            format!("diff_pair:{}:{src}->{dst}", rule.name),
            format!(
                "diff pair {} ({src} -> {dst}) skew {meas} nm > max_skew {tol} nm",
                rule.name
            ),
        ),
        None => (
            format!("diff_pair:{}", rule.name),
            format!("diff pair {} skew {meas} nm > max_skew {tol} nm", rule.name),
        ),
    };
    out.push(Violation {
        kind: ViolationKind::DiffPairSkew,
        severity: Severity::Error,
        layer: String::new(),
        pos_nm: pos,
        measured_nm: meas,
        required_nm: tol,
        item_a,
        item_b: Some(format!("net:{shorter}")),
        net_a: longer.to_string(),
        net_b: shorter.to_string(),
        message,
    });
}

#[allow(clippy::too_many_arguments)]
fn check_flyby_diff_pair<'a>(
    board: &'a BoardIr,
    pads: &[PadItem],
    rule: &'a DiffPairRule,
    src: &'a str,
    tol: Nm,
    graphs: &'a HashMap<&'a str, NetFlightGraph>,
    searches: &mut HashMap<(&'a str, &'a str), Option<FlightSearchResult<'a>>>,
    out: &mut Vec<Violation>,
) {
    for dst in discover_flyby_targets(
        board,
        pads,
        src,
        &rule.to_refdes,
        [rule.pos_net.as_str(), rule.neg_net.as_str()],
        2,
    ) {
        let Some(pos_sample) =
            query_flight_sample(graphs, searches, rule.pos_net.as_str(), src, &dst)
        else {
            continue;
        };
        let Some(neg_sample) =
            query_flight_sample(graphs, searches, rule.neg_net.as_str(), src, &dst)
        else {
            continue;
        };
        emit_diff_pair_skew(
            rule,
            tol,
            pos_sample,
            neg_sample,
            Some((src, dst.as_str())),
            out,
        );
    }
}

fn check_length_constraints(
    board: &BoardIr,
    pads: &[PadItem],
    net_lengths: &BTreeMap<&str, f64>,
    net_pos: &BTreeMap<&str, Pt>,
    out: &mut Vec<Violation>,
) {
    for rule in &board.constraints.max_lengths {
        for net in &rule.nets {
            let len = net_lengths.get(net.as_str()).copied().unwrap_or(0.0);
            if len > rule.max_nm as f64 + EPS_NM {
                let meas = len.round() as Nm;
                out.push(Violation {
                    kind: ViolationKind::MaxLength,
                    severity: Severity::Error,
                    layer: String::new(),
                    pos_nm: net_pos.get(net.as_str()).copied().unwrap_or_default(),
                    measured_nm: meas,
                    required_nm: rule.max_nm,
                    item_a: format!("net:{net}"),
                    item_b: None,
                    net_a: net.clone(),
                    net_b: String::new(),
                    message: format!("net {net} length {meas} nm > max {} nm", rule.max_nm),
                });
            }
        }
    }

    let flyby_nets: BTreeSet<&str> = board
        .constraints
        .match_groups
        .iter()
        .filter(|r| r.from_refdes.is_some())
        .flat_map(|r| r.nets.iter().map(String::as_str))
        .chain(
            board
                .constraints
                .diff_pairs
                .iter()
                .filter(|r| r.max_skew_nm.is_some() && r.from_refdes.is_some())
                .flat_map(|r| [r.pos_net.as_str(), r.neg_net.as_str()]),
        )
        .filter(|n| !board.nets.get(*n).is_some_and(|nd| nd.ignore_route))
        .collect();
    let flyby_graphs = build_board_net_graphs(board, pads, &flyby_nets);
    let mut flyby_searches: HashMap<(&str, &str), Option<FlightSearchResult<'_>>> = HashMap::new();

    for rule in &board.constraints.match_groups {
        if let Some(ref src) = rule.from_refdes {
            check_flyby_match_group(
                board,
                pads,
                rule,
                src,
                &flyby_graphs,
                &mut flyby_searches,
                out,
            );
            continue;
        }
        emit_match_group_violations(
            rule,
            format!("match_group:{}", rule.name),
            &rule.name,
            rule.nets.iter().map(|net| {
                (
                    net.as_str(),
                    net_lengths.get(net.as_str()).copied().unwrap_or(0.0),
                    net_pos.get(net.as_str()).copied().unwrap_or_default(),
                )
            }),
            out,
        );
    }

    for rule in &board.constraints.diff_pairs {
        let Some(tol) = rule.max_skew_nm else {
            continue;
        };
        if let Some(ref src) = rule.from_refdes {
            check_flyby_diff_pair(
                board,
                pads,
                rule,
                src,
                tol,
                &flyby_graphs,
                &mut flyby_searches,
                out,
            );
            continue;
        }
        let len_p = net_lengths
            .get(rule.pos_net.as_str())
            .copied()
            .unwrap_or(0.0);
        let len_n = net_lengths
            .get(rule.neg_net.as_str())
            .copied()
            .unwrap_or(0.0);
        if len_p <= EPS_NM || len_n <= EPS_NM {
            continue;
        }
        let pos_p = net_pos
            .get(rule.pos_net.as_str())
            .copied()
            .unwrap_or_default();
        let pos_n = net_pos
            .get(rule.neg_net.as_str())
            .copied()
            .unwrap_or_default();
        emit_diff_pair_skew(rule, tol, (len_p, pos_p), (len_n, pos_n), None, out);
    }
}

pub(crate) fn measure_leg_uncoupled(
    own: &[&Track],
    partner: &[&Track],
    base_gap: Nm,
    gap_tol_override: Option<Nm>,
    gap_for_layer: impl Fn(&str) -> Nm,
) -> (f64, Pt, String) {
    let step = ((base_gap / 2).max(50_000)) as f64;
    let mut uncoupled = 0.0_f64;
    let mut worst_err = -1.0_f64;
    let mut worst_pos = Pt::default();
    let mut worst_layer = String::new();
    for &tr in own {
        let target_gap = gap_for_layer(&tr.layer);
        let gap_tol = gap_tol_override.unwrap_or_else(|| (target_gap / 5).max(25_000));
        let half_w = tr.width as f64 * 0.5;
        for_each_segment_sample(tr.a, tr.b, step, |p, ds| {
            let mut min_dist = f64::INFINITY;
            for &pt in partner {
                if pt.layer == tr.layer {
                    let d = point_to_segment_dist(p, pt.a, pt.b) - half_w - pt.width as f64 * 0.5;
                    min_dist = min_dist.min(d);
                }
            }
            let err = if min_dist.is_finite() {
                (min_dist - target_gap as f64).abs()
            } else {
                f64::INFINITY
            };
            if err > gap_tol as f64 + EPS_NM {
                uncoupled += ds;
                if err > worst_err {
                    worst_err = err;
                    worst_pos = p;
                    worst_layer.clone_from(&tr.layer);
                }
            }
        });
    }
    (uncoupled, worst_pos, worst_layer)
}

fn check_diff_pair_gaps(board: &BoardIr, out: &mut Vec<Violation>) {
    let has_current = board.has_current_rules();
    let cu_layers = board.copper_layer_names();
    let vctx = VoltageCtx::new(board, &cu_layers);
    let mut thermal_ctxs: HashMap<&str, TraceThermalContext> = HashMap::new();

    for rule in &board.constraints.diff_pairs {
        let rule_w = board.diff_pair_width_nm(rule);
        let rule_g = board.diff_pair_gap_nm(rule);
        let max_uncoupled = rule.effective_max_uncoupled_nm();
        let req_pos = has_current
            .then(|| board.net_max_current_ma(&rule.pos_net))
            .flatten();
        let req_neg = has_current
            .then(|| board.net_max_current_ma(&rule.neg_net))
            .flatten();
        let dt_pos = board.net_max_temp_rise_c(&rule.pos_net);
        let dt_neg = board.net_max_temp_rise_c(&rule.neg_net);

        let mut pos_tracks: Vec<&Track> = Vec::new();
        let mut neg_tracks: Vec<&Track> = Vec::new();
        for (ti, tr) in board.tracks.iter().enumerate() {
            let partner = if tr.net == rule.pos_net {
                pos_tracks.push(tr);
                Some(rule.neg_net.as_str())
            } else if tr.net == rule.neg_net {
                neg_tracks.push(tr);
                Some(rule.pos_net.as_str())
            } else {
                None
            };
            if let Some(partner_net) = partner {
                let mut target_width = rule_w;
                if req_pos.is_some() || req_neg.is_some() {
                    let ctx = thermal_ctxs
                        .entry(tr.layer.as_str())
                        .or_insert_with(|| resolve_thermal_context(board, &tr.layer));
                    if let Some(ma) = req_pos {
                        target_width =
                            target_width.max(ipc2152_min_trace_width_nm(ctx, ma, dt_pos));
                    }
                    if let Some(ma) = req_neg {
                        target_width =
                            target_width.max(ipc2152_min_trace_width_nm(ctx, ma, dt_neg));
                    }
                }
                if (tr.width - target_width).abs() > 1_000 {
                    out.push(Violation {
                        kind: ViolationKind::DiffPairGap,
                        severity: Severity::Error,
                        layer: tr.layer.clone(),
                        pos_nm: tr.a.midpoint(tr.b),
                        measured_nm: tr.width,
                        required_nm: target_width,
                        item_a: format!("diff_pair:{}", rule.name),
                        item_b: Some(format!("track#{ti}")),
                        net_a: tr.net.clone(),
                        net_b: partner_net.to_string(),
                        message: format!(
                            "diff pair {} track#{ti} width {} nm != target {} nm",
                            rule.name, tr.width, target_width
                        ),
                    });
                }
            }
        }

        if pos_tracks.is_empty() && neg_tracks.is_empty() {
            continue;
        }
        let gap_for_layer = |layer: &str| -> Nm {
            vctx.as_ref().map_or(rule_g, |v| {
                let (surf, _) = v.surface(layer, false, false);
                v.clamp_req(board, &rule.pos_net, &rule.neg_net, surf, rule_g)
            })
        };
        let (unc_p, pos_p, lay_p) = measure_leg_uncoupled(
            &pos_tracks,
            &neg_tracks,
            rule_g,
            rule.gap_tolerance_nm,
            gap_for_layer,
        );
        let (unc_n, pos_n, lay_n) = measure_leg_uncoupled(
            &neg_tracks,
            &pos_tracks,
            rule_g,
            rule.gap_tolerance_nm,
            gap_for_layer,
        );
        let (worst_unc, worst_pos, worst_layer, worst_net, other_net) = if unc_p >= unc_n {
            (unc_p, pos_p, lay_p, &rule.pos_net, &rule.neg_net)
        } else {
            (unc_n, pos_n, lay_n, &rule.neg_net, &rule.pos_net)
        };
        if worst_unc > max_uncoupled as f64 + EPS_NM {
            let meas = worst_unc.round() as Nm;
            out.push(Violation {
                kind: ViolationKind::DiffPairGap,
                severity: Severity::Error,
                layer: worst_layer,
                pos_nm: worst_pos,
                measured_nm: meas,
                required_nm: max_uncoupled,
                item_a: format!("diff_pair:{}", rule.name),
                item_b: None,
                net_a: worst_net.clone(),
                net_b: other_net.clone(),
                message: format!(
                    "diff pair {} uncoupled length {meas} nm > max {max_uncoupled} nm",
                    rule.name
                ),
            });
        }
    }
}

pub(crate) fn count_length_violations(board: &BoardIr) -> usize {
    let net_lengths = collect_net_lengths(board);
    let net_pos = BTreeMap::new();
    let has_flyby = board
        .constraints
        .match_groups
        .iter()
        .any(|r| r.from_refdes.is_some())
        || board
            .constraints
            .diff_pairs
            .iter()
            .any(|r| r.max_skew_nm.is_some() && r.from_refdes.is_some());
    let pads = if has_flyby {
        let cu_layers = board.copper_layer_names();
        collect_pads(board, &cu_layers)
    } else {
        Vec::new()
    };
    let mut out = Vec::new();
    check_length_constraints(board, &pads, &net_lengths, &net_pos, &mut out);
    out.len()
}

fn check_max_vias(
    board: &BoardIr,
    vias_by_net: &HashMap<&str, Vec<usize>>,
    out: &mut Vec<Violation>,
) {
    for rule in &board.constraints.max_vias {
        for net in &rule.nets {
            let Some(vis) = vias_by_net.get(net.as_str()) else {
                continue;
            };
            let count = vis.len();
            if count > rule.max_vias {
                out.push(Violation {
                    kind: ViolationKind::MaxVias,
                    severity: Severity::Error,
                    layer: String::new(),
                    pos_nm: board.vias[vis[0]].pos,
                    measured_nm: count as Nm,
                    required_nm: rule.max_vias as Nm,
                    item_a: format!("net:{net}"),
                    item_b: None,
                    net_a: net.clone(),
                    net_b: String::new(),
                    message: format!("net {net} has {count} vias > max {}", rule.max_vias),
                });
            }
        }
    }
}

fn collect_net_positions<'a>(board: &'a BoardIr, pads: &'a [PadItem]) -> BTreeMap<&'a str, Pt> {
    let mut net_pos: BTreeMap<&str, Pt> = BTreeMap::new();
    for t in &board.tracks {
        net_pos
            .entry(t.net.as_str())
            .or_insert_with(|| t.a.midpoint(t.b));
    }
    for pad in pads {
        if !pad.net.is_empty() {
            net_pos.entry(pad.net.as_str()).or_insert(pad.center);
        }
    }
    net_pos
}

pub(crate) fn check_repair_constraints(
    board: &BoardIr,
    pads: &[PadItem],
    out: &mut Vec<Violation>,
) {
    if !board.constraints.max_lengths.is_empty()
        || !board.constraints.match_groups.is_empty()
        || board
            .constraints
            .diff_pairs
            .iter()
            .any(|r| r.max_skew_nm.is_some())
    {
        let net_lengths = collect_net_lengths(board);
        let net_pos = collect_net_positions(board, pads);
        check_length_constraints(board, pads, &net_lengths, &net_pos, out);
    }
    if !board.constraints.diff_pairs.is_empty() {
        check_diff_pair_gaps(board, out);
    }
    if !board.constraints.max_vias.is_empty() {
        let mut vias_by_net: HashMap<&str, Vec<usize>> = HashMap::new();
        for (vi, v) in board.vias.iter().enumerate() {
            vias_by_net.entry(v.net.as_str()).or_default().push(vi);
        }
        check_max_vias(board, &vias_by_net, out);
    }
}

pub(crate) fn check_constraints(board: &BoardIr, pads: &[PadItem], out: &mut Vec<Violation>) {
    let net_lengths = collect_net_lengths(board);
    let net_pos = collect_net_positions(board, pads);

    check_length_constraints(board, pads, &net_lengths, &net_pos, out);
    if !board.constraints.diff_pairs.is_empty() {
        check_diff_pair_gaps(board, out);
    }

    let need_refdes = !board.constraints.cap_proximity.is_empty()
        || board
            .constraints
            .min_vias
            .iter()
            .any(|r| r.refdes.is_some())
        || !board.constraints.bga_shadows.is_empty();
    let pl_by_refdes: HashMap<&str, usize> = if need_refdes {
        board
            .placements
            .iter()
            .enumerate()
            .map(|(i, p)| (p.refdes.as_str(), i))
            .collect()
    } else {
        HashMap::new()
    };
    let need_pads = !board.constraints.cap_proximity.is_empty()
        || board
            .constraints
            .min_vias
            .iter()
            .any(|r| r.refdes.is_some());
    let mut pads_by_pl: Vec<Vec<usize>> = if need_pads {
        vec![Vec::new(); board.placements.len()]
    } else {
        Vec::new()
    };
    if need_pads {
        for (pi, pad) in pads.iter().enumerate() {
            if pad.pl_idx < pads_by_pl.len() {
                pads_by_pl[pad.pl_idx].push(pi);
            }
        }
    }
    let need_vias =
        !board.constraints.min_vias.is_empty() || !board.constraints.max_vias.is_empty();
    let mut vias_by_net: HashMap<&str, Vec<usize>> = HashMap::new();
    if need_vias {
        for (vi, v) in board.vias.iter().enumerate() {
            vias_by_net.entry(v.net.as_str()).or_default().push(vi);
        }
    }

    for rule in &board.constraints.cap_proximity {
        let Some(&cap_idx) = pl_by_refdes.get(rule.cap_refdes.as_str()) else {
            continue;
        };
        let Some(&ic_idx) = pl_by_refdes.get(rule.ic_refdes.as_str()) else {
            continue;
        };
        let min_dist =
            cap_proximity_dist_for(board, pads, rule, cap_idx, ic_idx, Some(&pads_by_pl));
        if min_dist > rule.max_dist_nm as f64 + EPS_NM {
            let cap = &board.placements[cap_idx];
            let ic = &board.placements[ic_idx];
            let meas = min_dist.round() as Nm;
            out.push(Violation {
                kind: ViolationKind::CapProximity,
                severity: Severity::Error,
                layer: cap.side.cu_layer().to_string(),
                pos_nm: cap.pos,
                measured_nm: meas,
                required_nm: rule.max_dist_nm,
                item_a: cap.refdes.clone(),
                item_b: Some(ic.refdes.clone()),
                net_a: rule.net.clone(),
                net_b: String::new(),
                message: format!(
                    "{} distance to {} is {meas} nm > max {} nm",
                    cap.refdes, ic.refdes, rule.max_dist_nm
                ),
            });
        }
    }

    for rule in &board.constraints.min_vias {
        let pl_idx = rule
            .refdes
            .as_deref()
            .and_then(|rd| pl_by_refdes.get(rd).copied());
        let pl_pads = pl_idx.map(|i| pads_by_pl[i].as_slice());
        let net_vias = vias_by_net
            .get(rule.net.as_str())
            .map_or(&[][..], Vec::as_slice);
        let (count, mut pos) =
            count_rule_vias_for(board, pads, rule, pl_idx, pl_pads, Some(net_vias));
        if rule.refdes.is_none() && pos == Pt::default() {
            pos = net_pos.get(rule.net.as_str()).copied().unwrap_or_default();
        }
        if count < rule.min_vias {
            out.push(Violation {
                kind: ViolationKind::MinVias,
                severity: Severity::Error,
                layer: String::new(),
                pos_nm: pos,
                measured_nm: count as Nm,
                required_nm: rule.min_vias as Nm,
                item_a: rule
                    .refdes
                    .clone()
                    .unwrap_or_else(|| format!("net:{}", rule.net)),
                item_b: None,
                net_a: rule.net.clone(),
                net_b: String::new(),
                message: format!("net {} has {count} vias < min {}", rule.net, rule.min_vias),
            });
        }
    }

    check_max_vias(board, &vias_by_net, out);

    for rule in &board.constraints.bga_shadows {
        let Some(&bga_idx) = pl_by_refdes.get(rule.bga_refdes.as_str()) else {
            continue;
        };
        let bga = &board.placements[bga_idx];
        let Some(bga_fp) = board.footprints.get(&bga.footprint) else {
            continue;
        };
        let bga_cy = courtyard_world_polygon(bga_fp, bga);
        if bga_cy.len() < 3 {
            continue;
        }
        let bga_bb = BBoxNm::from_pts(&bga_cy).expand(rule.min_clearance_nm);
        for other in &board.placements {
            if other.refdes == bga.refdes || other.side == bga.side {
                continue;
            }
            if rule.allow_passives && is_passive_component(board, &other.refdes, &other.footprint) {
                continue;
            }
            let Some(other_fp) = board.footprints.get(&other.footprint) else {
                continue;
            };
            let other_cy = courtyard_world_polygon(other_fp, other);
            if other_cy.len() < 3 || !bga_bb.intersects(BBoxNm::from_pts(&other_cy)) {
                continue;
            }
            if polygon_violates_clearance(&other_cy, &bga_cy, rule.min_clearance_nm) {
                let meas = polygon_to_polygon_dist(&other_cy, &bga_cy).max(0.0).round() as Nm;
                out.push(Violation {
                    kind: ViolationKind::BgaShadow,
                    severity: Severity::Error,
                    layer: other.side.cu_layer().to_string(),
                    pos_nm: other.pos,
                    measured_nm: meas,
                    required_nm: rule.min_clearance_nm,
                    item_a: other.refdes.clone(),
                    item_b: Some(bga.refdes.clone()),
                    net_a: String::new(),
                    net_b: String::new(),
                    message: format!(
                        "{} inside BGA shadow of {} ({meas} nm < {} nm)",
                        other.refdes, bga.refdes, rule.min_clearance_nm
                    ),
                });
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn min_vias_zero_with_missing_refdes_produces_no_violation() {
        let mut board: BoardIr = serde_json::from_str(
            r#"{"name":"t","outline":[],"layers":[],"footprints":{},"placements":[]}"#,
        )
        .unwrap();
        board.constraints.min_vias.push(MinViasRule {
            net: "GND".into(),
            refdes: Some("U_MISSING".into()),
            min_vias: 0,
        });
        let mut out = Vec::new();
        check_constraints(&board, &[], &mut out);
        assert!(out.is_empty());

        board.constraints.min_vias[0].min_vias = 1;
        check_constraints(&board, &[], &mut out);
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].kind, ViolationKind::MinVias);
        assert_eq!(out[0].item_a, "U_MISSING");
    }
}
