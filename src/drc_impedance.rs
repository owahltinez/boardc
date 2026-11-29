use std::collections::{BTreeMap, HashMap};

use crate::drc::{Severity, Violation, ViolationKind};
use crate::drc_scene::{DrcInputs, PadItem, PourItem, TrackItem, layer_mask_for_name};
use crate::geom::{
    EPS_NM, GridQueryScratch, for_each_segment_sample, lerp_pt, point_to_segment_dist,
};
use crate::impedance::{LayerImpedanceGeometry, resolve_layer_geometry};
use crate::ir::{BBoxNm, BoardIr, DEFAULT_IMPEDANCE_TOLERANCE_PCT, ImpedanceRule, Nm, Pt};
use crate::shapes::ResolvedShape;

type GeomCache<'a> = HashMap<(&'a str, &'a [String], bool), Result<LayerImpedanceGeometry, String>>;
type RuleLayerTracks<'a> = BTreeMap<(usize, &'a str), (Vec<usize>, Vec<usize>)>;
type VertexSplitMap<'a> = BTreeMap<(&'a str, &'a str, String, (Nm, Nm)), VertexState<'a>>;

fn get_geom<'a, 'b>(
    cache: &'b mut GeomCache<'a>,
    board: &BoardIr,
    layer: &'a str,
    refs: &'a [String],
    allow_adjacent: bool,
) -> &'b Result<LayerImpedanceGeometry, String> {
    cache
        .entry((layer, refs, allow_adjacent))
        .or_insert_with(|| resolve_layer_geometry(board, layer, refs, allow_adjacent))
}

fn rule_matches_net(board: &BoardIr, rule: &ImpedanceRule, net: &str) -> bool {
    !net.is_empty()
        && (rule.nets.iter().any(|n| n == net)
            || rule
                .net_class
                .as_deref()
                .is_some_and(|nc| board.nets.get(net).is_some_and(|nd| nd.class == nc)))
}

fn rule_matches_layer(rule: &ImpedanceRule, layer: &str) -> bool {
    rule.layers.is_empty() || rule.layers.iter().any(|l| l == layer)
}

fn pad_on_layer(pad: &PadItem, layer: &str, layer_mask: u64, use_mask: bool) -> bool {
    if use_mask {
        (pad.layer_mask & layer_mask) != 0
    } else {
        pad.layers.iter().any(|l| l == layer)
    }
}

struct ImpCheck<'a, 'b> {
    layer: &'a str,
    refs: &'a [String],
    pos_nm: Pt,
    width: Nm,
    gap: Option<Nm>,
    fallback_gap: Nm,
    target_ohm: f64,
    tol_pct: f64,
    item_a: String,
    item_b: &'b str,
    net_a: &'b str,
    net_b: &'b str,
    desc: &'b str,
}

fn check_impedance_target<'a>(
    board: &'a BoardIr,
    geom_cache: &mut GeomCache<'a>,
    chk: ImpCheck<'a, '_>,
    out: &mut Vec<Violation>,
) {
    let emit = |out: &mut Vec<Violation>, required_nm: Nm, message: String| {
        out.push(Violation {
            kind: ViolationKind::ImpedanceMismatch,
            severity: Severity::Error,
            layer: chk.layer.to_string(),
            pos_nm: chk.pos_nm,
            measured_nm: chk.width,
            required_nm,
            item_a: chk.item_a.clone(),
            item_b: Some(chk.item_b.to_string()),
            net_a: chk.net_a.to_string(),
            net_b: chk.net_b.to_string(),
            message,
        });
    };
    let geom = match get_geom(geom_cache, board, chk.layer, chk.refs, true) {
        Ok(g) => g,
        Err(msg) => return emit(out, 0, msg.clone()),
    };
    let (z_meas, is_single_leg_diff) = if chk.net_b.is_empty() {
        match geom.eval_single(chk.width) {
            Ok(r) => (r.z0_ohm, false),
            Err(msg) => return emit(out, 0, msg),
        }
    } else if let Some(gap) = chk.gap {
        match geom.eval_diff(chk.width, gap) {
            Ok(r) => (r.zdiff_ohm.unwrap_or(2.0 * r.z0_ohm), false),
            Err(msg) => return emit(out, 0, msg),
        }
    } else {
        match geom.eval_single(chk.width) {
            Ok(r) => (2.0 * r.z0_ohm, true),
            Err(msg) => return emit(out, 0, msg),
        }
    };
    let err_pct = ((z_meas - chk.target_ohm).abs() / chk.target_ohm) * 100.0;
    if !err_pct.is_finite() || err_pct > chk.tol_pct + 1e-6 {
        let rec = if chk.net_b.is_empty() {
            geom.solve_width_for_target(chk.target_ohm, None)
                .unwrap_or(0)
        } else if let Some(gap) = chk.gap {
            geom.solve_width_for_target(chk.target_ohm, Some(gap))
                .unwrap_or(0)
        } else {
            geom.solve_width_for_target(chk.target_ohm, Some(chk.fallback_gap))
                .or_else(|_| geom.solve_width_for_target(chk.target_ohm * 0.5, None))
                .unwrap_or(0)
        };
        let msg = if chk.net_b.is_empty() {
            format!(
                "{}: Z0 {z_meas:.2} ohm vs target {:.2} ohm +/- {:.1}% ({err_pct:.1}% error; width {} nm, recommended {rec} nm)",
                chk.desc, chk.target_ohm, chk.tol_pct, chk.width
            )
        } else if is_single_leg_diff {
            format!(
                "{} (uncoupled single-leg routing): 2*Z0 {z_meas:.2} ohm vs target {:.2} ohm +/- {:.1}% ({err_pct:.1}% error; width {} nm, recommended {rec} nm)",
                chk.desc, chk.target_ohm, chk.tol_pct, chk.width
            )
        } else {
            format!(
                "{}: Zdiff {z_meas:.2} ohm vs target {:.2} ohm +/- {:.1}% ({err_pct:.1}% error; width {} nm, gap {} nm, recommended {rec} nm)",
                chk.desc,
                chk.target_ohm,
                chk.tol_pct,
                chk.width,
                chk.gap.unwrap_or(0)
            )
        };
        emit(out, rec, msg);
    }
}

fn push_plane_split_violation(
    out: &mut Vec<Violation>,
    tr: &TrackItem<'_>,
    pos_nm: Pt,
    measured_nm: Nm,
    item_b: Option<String>,
    message: String,
) {
    out.push(Violation {
        kind: ViolationKind::PlaneSplitCrossing,
        severity: Severity::Error,
        layer: tr.layer.to_string(),
        pos_nm,
        measured_nm,
        required_nm: 0,
        item_a: tr.label.clone(),
        item_b,
        net_a: tr.net.to_string(),
        net_b: String::new(),
        message,
    });
}

fn check_single_ended_impedance<'a>(
    board: &'a BoardIr,
    tracks: &[TrackItem<'a>],
    geom_cache: &mut GeomCache<'a>,
    out: &mut Vec<Violation>,
) {
    for rule in &board.constraints.impedance {
        let mut groups: BTreeMap<(&str, &str, Nm), (&str, Pt)> = BTreeMap::new();
        for tr in tracks {
            if rule_matches_net(board, rule, tr.net) && rule_matches_layer(rule, tr.layer) {
                groups
                    .entry((tr.net, tr.layer, tr.width))
                    .or_insert_with(|| (tr.label.as_str(), tr.a.midpoint(tr.b)));
            }
        }
        for ((net, layer, width), (label, pos_nm)) in groups {
            let desc = format!("impedance rule '{}' net {net} on {layer}", rule.name);
            check_impedance_target(
                board,
                geom_cache,
                ImpCheck {
                    layer,
                    refs: &rule.ref_layers,
                    pos_nm,
                    width,
                    gap: None,
                    fallback_gap: 0,
                    target_ohm: rule.target_ohm,
                    tol_pct: rule.tolerance_pct,
                    item_a: format!("impedance:{}", rule.name),
                    item_b: label,
                    net_a: net,
                    net_b: "",
                    desc: &desc,
                },
                out,
            );
        }
    }
}

fn measure_coupled_gap_on_layer(
    pos_tracks: &[&TrackItem<'_>],
    neg_tracks: &[&TrackItem<'_>],
    fallback_gap: Nm,
) -> Option<Nm> {
    if pos_tracks.is_empty() || neg_tracks.is_empty() {
        return None;
    }
    let step = (fallback_gap / 2).max(50_000) as f64;
    let mut samples = Vec::new();
    let mut sample_side = |own: &[&TrackItem<'_>], partner: &[&TrackItem<'_>]| {
        for tr in own {
            let half_w = tr.width as f64 * 0.5;
            for_each_segment_sample(tr.a, tr.b, step, |p, _| {
                let mut min_d = f64::INFINITY;
                for pt in partner {
                    let d = point_to_segment_dist(p, pt.a, pt.b) - half_w - pt.width as f64 * 0.5;
                    min_d = min_d.min(d);
                }
                if min_d.is_finite() {
                    samples.push(min_d.max(1_000.0));
                }
            });
        }
    };
    sample_side(pos_tracks, neg_tracks);
    sample_side(neg_tracks, pos_tracks);
    if samples.is_empty() {
        return None;
    }
    let mid = samples.len() / 2;
    let (_, median, _) = samples.select_nth_unstable_by(mid, f64::total_cmp);
    Some(((*median).round() as Nm).max(1_000))
}

fn check_diff_pair_impedance<'a>(
    board: &'a BoardIr,
    tracks: &[TrackItem<'a>],
    geom_cache: &mut GeomCache<'a>,
    out: &mut Vec<Violation>,
) {
    let mut net_rules: HashMap<&str, Vec<(usize, bool)>> = HashMap::new();
    for (ri, rule) in board.constraints.diff_pairs.iter().enumerate() {
        if rule.target_zdiff_ohm.is_some() {
            net_rules
                .entry(rule.pos_net.as_str())
                .or_default()
                .push((ri, true));
            net_rules
                .entry(rule.neg_net.as_str())
                .or_default()
                .push((ri, false));
        }
    }
    if net_rules.is_empty() {
        return;
    }
    let mut by_rule_layer: RuleLayerTracks<'_> = BTreeMap::new();
    for (ti, tr) in tracks.iter().enumerate() {
        if let Some(entries) = net_rules.get(tr.net) {
            for &(ri, is_pos) in entries {
                let entry = by_rule_layer.entry((ri, tr.layer)).or_default();
                if is_pos {
                    entry.0.push(ti);
                } else {
                    entry.1.push(ti);
                }
            }
        }
    }
    for ((ri, layer), (pos_idxs, neg_idxs)) in by_rule_layer {
        let rule = &board.constraints.diff_pairs[ri];
        let target_ohm = rule.target_zdiff_ohm.unwrap();
        let tol_pct = rule
            .zdiff_tolerance_pct
            .unwrap_or(DEFAULT_IMPEDANCE_TOLERANCE_PCT);
        let fallback_gap = board.diff_pair_gap_nm(rule);
        let pos_items: Vec<&TrackItem<'_>> = pos_idxs.iter().map(|&i| &tracks[i]).collect();
        let neg_items: Vec<&TrackItem<'_>> = neg_idxs.iter().map(|&i| &tracks[i]).collect();
        let gap = measure_coupled_gap_on_layer(&pos_items, &neg_items, fallback_gap);

        let mut by_width: BTreeMap<Nm, (usize, &str, &str, Pt)> = BTreeMap::new();
        for &ti in pos_idxs.iter().chain(neg_idxs.iter()) {
            let tr = &tracks[ti];
            by_width
                .entry(tr.width)
                .and_modify(|e| {
                    if ti < e.0 {
                        *e = (ti, tr.label.as_str(), tr.net, tr.a.midpoint(tr.b));
                    }
                })
                .or_insert_with(|| (ti, tr.label.as_str(), tr.net, tr.a.midpoint(tr.b)));
        }
        let desc = format!("diff pair '{}' on {layer}", rule.name);
        for (width, (_, label, net, pos_nm)) in by_width {
            let partner = if net == rule.pos_net {
                &rule.neg_net
            } else {
                &rule.pos_net
            };
            check_impedance_target(
                board,
                geom_cache,
                ImpCheck {
                    layer,
                    refs: &rule.ref_layers,
                    pos_nm,
                    width,
                    gap,
                    fallback_gap,
                    target_ohm,
                    tol_pct,
                    item_a: format!("diff_pair:{}", rule.name),
                    item_b: label,
                    net_a: net,
                    net_b: partner,
                    desc: &desc,
                },
                out,
            );
        }
    }
}

enum ExemptRegion<'a> {
    Shape(&'a ResolvedShape, f64),
    Owned(ResolvedShape, f64),
}

impl ExemptRegion<'_> {
    #[inline]
    fn contains(&self, p: Pt) -> bool {
        match self {
            Self::Shape(s, tol) => s.dist_to_point(p) <= *tol,
            Self::Owned(s, tol) => s.dist_to_point(p) <= *tol,
        }
    }
}

#[derive(Default)]
struct SplitScratch<'a> {
    grid: GridQueryScratch,
    pad_cands: Vec<usize>,
    via_cands: Vec<usize>,
    exempt: Vec<ExemptRegion<'a>>,
    ts: Vec<f64>,
    track_refs: Vec<Option<String>>,
}

fn collect_exempt_regions<'a>(
    board: &BoardIr,
    inputs: &'a DrcInputs<'a>,
    tr: &TrackItem<'_>,
    ref_layer: &str,
    ref_pours: &[&PourItem<'_>],
    grid_expand: Nm,
    sc: &mut SplitScratch<'a>,
) {
    sc.exempt.clear();
    if tr.net.is_empty() {
        return;
    }
    let (_, ref_mask) = layer_mask_for_name(ref_layer, inputs.cu_layers);
    let use_mask = inputs.cu_layers.len() <= 64;
    let hole_min_clr = board.rules.effective_hole_clearance_nm();
    let max_ref_clr = ref_pours
        .iter()
        .map(|p| board.pour_pair_clearance(p.net, p.clearance_override, tr.net))
        .max()
        .unwrap_or_else(|| board.net_clearance(tr.net))
        .max(hole_min_clr);
    let local_pour_clr = |item_bbox: BBoxNm| -> Nm {
        let q = item_bbox.expand(max_ref_clr);
        ref_pours
            .iter()
            .filter(|pour| pour.net != tr.net && pour.bbox.intersects(q))
            .map(|pour| board.pour_pair_clearance(pour.net, pour.clearance_override, tr.net))
            .max()
            .unwrap_or_else(|| board.net_clearance(tr.net))
    };
    let m2c_opt = match ref_layer {
        "F.Cu" | "B.Cu" => board.rules.mask_to_copper_nm.filter(|&v| v >= 0),
        _ => None,
    };
    let ref_mask_bit = match ref_layer {
        "F.Cu" => 0b01u8,
        "B.Cu" => 0b10u8,
        _ => 0,
    };

    let q_bb = tr.bbox.expand(grid_expand);
    inputs
        .grids
        .pad_grid
        .query_with(q_bb, &mut sc.grid, &mut sc.pad_cands);
    for &pi in &sc.pad_cands {
        let pad = &inputs.pads[pi];
        if pad.net != tr.net {
            continue;
        }
        if pad_on_layer(pad, tr.layer, tr.layer_mask, use_mask) {
            sc.exempt.push(ExemptRegion::Shape(&pad.shape, EPS_NM));
        }
        let pour_clr = local_pour_clr(pad.bbox);
        let hole_clr = pour_clr.max(hole_min_clr);
        if pad_on_layer(pad, ref_layer, ref_mask, use_mask) {
            sc.exempt.push(ExemptRegion::Shape(
                &pad.shape,
                (pour_clr as f64) * 1.006 + 20_000.0,
            ));
        }
        if let Some(drill) = &pad.drill_shape {
            sc.exempt.push(ExemptRegion::Shape(
                drill,
                (hole_clr as f64) * 1.006 + 20_000.0,
            ));
        }
        if let Some(m2c) = m2c_opt
            && (pad.mask_sides & ref_mask_bit) != 0
        {
            let mask_margin = pad.mask_margin_nm.unwrap_or(board.rules.mask_expansion_nm);
            sc.exempt.push(ExemptRegion::Shape(
                &pad.shape,
                ((mask_margin + m2c).max(0) as f64) * 1.006 + 20_000.0,
            ));
        }
    }

    inputs
        .grids
        .via_grid
        .query_with(q_bb, &mut sc.grid, &mut sc.via_cands);
    for &vi in &sc.via_cands {
        let via = &inputs.vias[vi];
        if via.net != tr.net {
            continue;
        }
        let touches = if use_mask {
            (via.layer_mask & ref_mask) != 0
        } else {
            board.vias[vi].touches_layer(ref_layer, &board.layers)
        };
        if !touches {
            continue;
        }
        let pour_clr = local_pour_clr(via.bbox);
        let hole_clr = pour_clr.max(hole_min_clr);
        let mut r = (via.dia / 2 + pour_clr).max(via.drill / 2 + hole_clr);
        if let Some(m2c) = m2c_opt
            && !board.vias[vi].tented
        {
            let mask_r = via.dia / 2 + board.rules.mask_expansion_nm;
            if mask_r > 0 {
                r = r.max(mask_r + m2c);
            }
        }
        sc.exempt.push(ExemptRegion::Owned(
            ResolvedShape::Circle {
                center: via.pos,
                radius: 0,
            },
            (r as f64) * 1.006 + 20_000.0,
        ));
    }
}

struct TrackSplitResult<'a> {
    start_net: Option<&'a str>,
    end_net: Option<&'a str>,
    gap_at_a: bool,
    gap_at_b: bool,
}

fn close_run(
    run: &mut Option<(Pt, Pt, f64, bool, bool)>,
    best: &mut Option<(f64, Pt, bool, bool)>,
) {
    if let Some((start_pt, end_pt, len, at_a, at_b)) = run.take() {
        let mid = start_pt.midpoint(end_pt);
        if best.is_none_or(|(best_len, _, _, _)| len > best_len) {
            *best = Some((len, mid, at_a, at_b));
        }
    }
}

fn check_track_against_ref_layer<'a>(
    tr: &TrackItem<'a>,
    ref_layer: &str,
    ref_pours: &[&PourItem<'a>],
    sc: &mut SplitScratch<'_>,
    out: &mut Vec<Violation>,
) -> TrackSplitResult<'a> {
    let seg_len = tr.a.dist(tr.b);
    let covered_at = |pt: Pt| -> Option<&'a str> {
        ref_pours
            .iter()
            .find(|pour| pour.bbox.contains_pt(pt) && pour.indexed.contains_pt(pt))
            .map(|pour| pour.net)
    };
    if let Some(p) = ref_pours
        .iter()
        .find(|pour| pour.bbox.contains_pt(tr.a) && pour.indexed.contains_pt(tr.a))
    {
        sc.ts.clear();
        p.indexed
            .collect_segment_boundary_ts(tr.a, tr.b, &mut sc.ts);
        let mid = tr.a.midpoint(tr.b);
        if !sc.ts.iter().any(|&t| t > 1e-9 && t < 1.0 - 1e-9)
            && p.bbox.contains_pt(mid)
            && p.indexed.contains_pt(mid)
            && p.bbox.contains_pt(tr.b)
            && p.indexed.contains_pt(tr.b)
        {
            return TrackSplitResult {
                start_net: Some(p.net),
                end_net: Some(p.net),
                gap_at_a: false,
                gap_at_b: false,
            };
        }
    }

    sc.ts.clear();
    sc.ts.push(0.0);
    sc.ts.push(1.0);
    for pour in ref_pours {
        if pour.bbox.intersects(tr.bbox) {
            pour.indexed
                .collect_segment_boundary_ts(tr.a, tr.b, &mut sc.ts);
        }
    }
    sc.ts.sort_by(f64::total_cmp);
    sc.ts.dedup_by(|a, b| (*a - *b).abs() <= 1e-9);

    let (mut run, mut best_run) = (None, None);
    let (mut prev_covered_net, mut first_split) = (None, None);
    let (mut start_net, mut end_net, mut seen_first_sub) = (None, None, false);

    for w in sc.ts.windows(2) {
        let (t0, t1) = (w[0], w[1]);
        let sub_len = (t1 - t0) * seg_len;
        if sub_len <= EPS_NM {
            continue;
        }
        let covered_net = covered_at(lerp_pt(tr.a, tr.b, 0.5 * (t0 + t1)));
        if !seen_first_sub {
            start_net = covered_net;
            seen_first_sub = true;
        }
        end_net = covered_net;

        if let Some(net_k) = covered_net {
            close_run(&mut run, &mut best_run);
            if let Some(prev_net) = prev_covered_net
                && prev_net != net_k
                && first_split.is_none()
            {
                first_split = Some((prev_net, net_k, lerp_pt(tr.a, tr.b, t0)));
            }
            prev_covered_net = Some(net_k);
        } else {
            let n_sub = ((sub_len / 25_000.0).ceil() as usize).max(3) | 1;
            let piece_ds = sub_len / n_sub as f64;
            for k in 0..n_sub {
                let p = lerp_pt(
                    tr.a,
                    tr.b,
                    t0 + (t1 - t0) * ((k as f64 + 0.5) / n_sub as f64),
                );
                if sc.exempt.iter().any(|reg| reg.contains(p)) {
                    close_run(&mut run, &mut best_run);
                } else {
                    let touches_a = t0 <= 1e-9 && k == 0;
                    let touches_b = t1 >= 1.0 - 1e-9 && k + 1 == n_sub;
                    match &mut run {
                        Some((_, end_pt, len, _, at_b)) => {
                            *end_pt = p;
                            *len += piece_ds;
                            *at_b |= touches_b;
                        }
                        None => run = Some((p, p, piece_ds, touches_a, touches_b)),
                    }
                }
            }
        }
    }
    close_run(&mut run, &mut best_run);

    let item_b = Some(format!("plane:{ref_layer}"));
    let (mut gap_at_a, mut gap_at_b) = (false, false);
    if let Some((run_len, mid, at_a, at_b)) = best_run {
        (gap_at_a, gap_at_b) = (at_a, at_b);
        let meas = (run_len.round() as Nm).max(1);
        let msg = if let Some((a, b, _)) = first_split {
            format!(
                "controlled track {} (net {}) on {} crosses split between {a} and {b} on reference plane {ref_layer} ({meas} nm gap)",
                tr.label, tr.net, tr.layer
            )
        } else {
            format!(
                "controlled track {} (net {}) on {} crosses void/uncovered region on reference plane {ref_layer} ({meas} nm)",
                tr.label, tr.net, tr.layer
            )
        };
        push_plane_split_violation(out, tr, mid, meas, item_b, msg);
    } else if let Some((a, b, split_mid)) = first_split {
        push_plane_split_violation(
            out,
            tr,
            split_mid,
            1,
            item_b,
            format!(
                "controlled track {} (net {}) on {} crosses split between {a} and {b} on reference plane {ref_layer}",
                tr.label, tr.net, tr.layer
            ),
        );
    }

    TrackSplitResult {
        start_net,
        end_net,
        gap_at_a,
        gap_at_b,
    }
}

struct VertexState<'a> {
    net: Option<&'a str>,
    has_gap: bool,
    sample_tr: usize,
    split: Option<(&'a str, &'a str)>,
}

fn check_plane_split_crossings<'a>(
    board: &'a BoardIr,
    inputs: &'a DrcInputs<'a>,
    geom_cache: &mut GeomCache<'a>,
    out: &mut Vec<Violation>,
) {
    if !board
        .constraints
        .impedance
        .iter()
        .any(|r| r.check_ref_plane)
        && !board
            .constraints
            .diff_pairs
            .iter()
            .any(|r| r.check_ref_plane)
    {
        return;
    }

    let mut pours_by_layer: HashMap<&str, Vec<&PourItem<'_>>> = HashMap::new();
    for p in inputs.pours {
        pours_by_layer.entry(p.layer).or_default().push(p);
    }
    let max_pad_mask_exp = board
        .footprints
        .values()
        .flat_map(|fp| &fp.pads)
        .filter_map(|p| p.mask_margin_nm)
        .max()
        .unwrap_or(0)
        .max(board.rules.mask_expansion_nm)
        .max(0);
    let grid_expand = inputs.max_clr
        + board.rules.mask_to_copper_nm.unwrap_or(0).max(0)
        + max_pad_mask_exp
        + 50_000;

    let mut sc = SplitScratch::default();
    let mut vertex_map: VertexSplitMap<'a> = BTreeMap::new();

    for (ti, tr) in inputs.tracks.iter().enumerate() {
        sc.track_refs.clear();
        let mut add_refs = |explicit_refs: &'a [String]| match get_geom(
            geom_cache,
            board,
            tr.layer,
            explicit_refs,
            false,
        ) {
            Ok(geom) => {
                for rl in &geom.ref_layers {
                    if !sc
                        .track_refs
                        .iter()
                        .any(|e| e.as_deref() == Some(rl.as_str()))
                    {
                        sc.track_refs.push(Some(rl.clone()));
                    }
                }
            }
            Err(_) if !sc.track_refs.iter().any(Option::is_none) => sc.track_refs.push(None),
            Err(_) => {}
        };
        for rule in &board.constraints.impedance {
            if rule.check_ref_plane
                && rule_matches_net(board, rule, tr.net)
                && rule_matches_layer(rule, tr.layer)
            {
                add_refs(&rule.ref_layers);
            }
        }
        for rule in &board.constraints.diff_pairs {
            if rule.check_ref_plane && (tr.net == rule.pos_net || tr.net == rule.neg_net) {
                add_refs(&rule.ref_layers);
            }
        }
        if sc.track_refs.is_empty() || tr.a.dist(tr.b) <= EPS_NM {
            continue;
        }

        for r_idx in 0..sc.track_refs.len() {
            let Some(ref_layer) = sc.track_refs[r_idx].clone() else {
                push_plane_split_violation(
                    out,
                    tr,
                    tr.a.midpoint(tr.b),
                    0,
                    None,
                    format!(
                        "controlled track {} (net {}) on {} has no reference plane",
                        tr.label, tr.net, tr.layer
                    ),
                );
                continue;
            };
            let ref_pours = pours_by_layer
                .get(ref_layer.as_str())
                .map_or(&[][..], Vec::as_slice);
            collect_exempt_regions(
                board,
                inputs,
                tr,
                &ref_layer,
                ref_pours,
                grid_expand,
                &mut sc,
            );
            let res = check_track_against_ref_layer(tr, &ref_layer, ref_pours, &mut sc, out);
            for (pt, sub_net, has_gap) in [
                (tr.a, res.start_net, res.gap_at_a),
                (tr.b, res.end_net, res.gap_at_b),
            ] {
                let st = vertex_map
                    .entry((tr.net, tr.layer, ref_layer.clone(), (pt.x, pt.y)))
                    .or_insert_with(|| VertexState {
                        net: None,
                        has_gap: false,
                        sample_tr: ti,
                        split: None,
                    });
                st.has_gap |= has_gap;
                if let Some(n) = sub_net {
                    if let Some(prev) = st.net {
                        if prev != n && st.split.is_none() {
                            st.split = Some((prev, n));
                        }
                    } else {
                        st.net = Some(n);
                    }
                }
            }
        }
    }

    for ((_, _, ref_layer, (x, y)), st) in vertex_map {
        if !st.has_gap
            && let Some((a, b)) = st.split
        {
            let tr = &inputs.tracks[st.sample_tr];
            push_plane_split_violation(
                out,
                tr,
                Pt::new(x, y),
                1,
                Some(format!("plane:{ref_layer}")),
                format!(
                    "controlled track {} (net {}) on {} crosses split between {a} and {b} at vertex on reference plane {ref_layer}",
                    tr.label, tr.net, tr.layer
                ),
            );
        }
    }
}

pub(crate) fn check_impedance_and_ref_planes<'a>(
    board: &'a BoardIr,
    inputs: &'a DrcInputs<'a>,
    out: &mut Vec<Violation>,
) {
    let mut geom_cache: GeomCache<'a> = HashMap::new();
    check_single_ended_impedance(board, inputs.tracks, &mut geom_cache, out);
    check_diff_pair_impedance(board, inputs.tracks, &mut geom_cache, out);
    check_plane_split_crossings(board, inputs, &mut geom_cache, out);
}
