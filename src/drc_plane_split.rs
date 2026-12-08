use std::collections::{BTreeMap, HashMap, HashSet};

use crate::drc::{Severity, Violation, ViolationKind};
use crate::drc_impedance::{GeomCache, get_geom, rule_matches_layer, rule_matches_net};
use crate::drc_plane_split_hops::{
    BridgeKey, ObsByNetRef, TrackRefObs, check_via_bridged_plane_hops,
};
use crate::drc_scene::{DrcInputs, PadItem, PourItem, TrackItem, ViaItem, layer_mask_for_name};
use crate::geom::{EPS_NM, GridQueryScratch, lerp_pt};
use crate::ir::{BBoxNm, BoardIr, Nm, Pt};
use crate::shapes::ResolvedShape;

type VertexSplitMap<'a> = BTreeMap<(&'a str, &'a str, &'a str, (Nm, Nm)), VertexState<'a>>;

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
    track_refs: Vec<Option<&'a str>>,
}

struct TrackSplitResult<'a> {
    start_net: Option<&'a str>,
    end_net: Option<&'a str>,
    first_covered_net: Option<&'a str>,
    last_covered_net: Option<&'a str>,
    gap_at_a: bool,
    gap_at_b: bool,
}

struct VertexState<'a> {
    net: Option<&'a str>,
    has_gap: bool,
    sample_tr: usize,
    split: Option<(&'a str, &'a str)>,
}

#[inline]
pub(crate) fn pad_on_layer(pad: &PadItem, layer: &str, layer_mask: u64, use_mask: bool) -> bool {
    if use_mask {
        (pad.layer_mask & layer_mask) != 0
    } else {
        pad.layers.iter().any(|l| l == layer)
    }
}

#[inline]
pub(crate) fn via_touches_layer(
    board: &BoardIr,
    vi: usize,
    via: &ViaItem,
    layer: &str,
    layer_mask: u64,
    use_mask: bool,
) -> bool {
    if use_mask {
        (via.layer_mask & layer_mask) != 0
    } else {
        board.vias[vi].touches_layer(layer, &board.layers)
    }
}

pub(crate) fn push_plane_split_violation(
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
        if via.net != tr.net || !via_touches_layer(board, vi, via, ref_layer, ref_mask, use_mask) {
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

fn close_run(
    run: &mut Option<(Pt, Pt, f64, bool, bool)>,
    best: &mut Option<(f64, Pt)>,
    gap_at_a: &mut bool,
    gap_at_b: &mut bool,
) {
    if let Some((start_pt, end_pt, len, at_a, at_b)) = run.take() {
        *gap_at_a |= at_a;
        *gap_at_b |= at_b;
        if best.is_none_or(|(best_len, _)| len > best_len) {
            *best = Some((len, start_pt.midpoint(end_pt)));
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
                first_covered_net: Some(p.net),
                last_covered_net: Some(p.net),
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
    let (mut first_covered_net, mut last_covered_net) = (None, None);
    let (mut start_net, mut end_net, mut seen_first_sub) = (None, None, false);
    let (mut gap_at_a, mut gap_at_b) = (false, false);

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
            close_run(&mut run, &mut best_run, &mut gap_at_a, &mut gap_at_b);
            if first_covered_net.is_none() {
                first_covered_net = Some(net_k);
            }
            last_covered_net = Some(net_k);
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
                    close_run(&mut run, &mut best_run, &mut gap_at_a, &mut gap_at_b);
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
    close_run(&mut run, &mut best_run, &mut gap_at_a, &mut gap_at_b);

    let item_b = Some(format!("plane:{ref_layer}"));
    if let Some((run_len, mid)) = best_run {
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
        first_covered_net,
        last_covered_net,
        gap_at_a,
        gap_at_b,
    }
}

pub(crate) fn check_plane_split_crossings<'a>(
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
    let mut reported_bridges: HashSet<BridgeKey<'a>> = HashSet::new();
    let mut obs_by_net_ref: ObsByNetRef<'a> = BTreeMap::new();

    for (ti, tr) in inputs.tracks.iter().enumerate() {
        sc.track_refs.clear();
        let mut add_refs = |rule_layers: &[String], raw_refs: &'a [String]| {
            if !rule_matches_layer(rule_layers, tr.layer) {
                return;
            }
            match get_geom(
                geom_cache,
                board,
                tr.layer,
                raw_refs,
                rule_layers.is_empty(),
                false,
            ) {
                Ok(geom) => {
                    for rl in &geom.ref_layers {
                        let Some(interned) = inputs
                            .cu_layers
                            .iter()
                            .find(|c| c.as_str() == rl)
                            .map(String::as_str)
                        else {
                            continue;
                        };
                        if !sc.track_refs.contains(&Some(interned)) {
                            sc.track_refs.push(Some(interned));
                        }
                    }
                }
                Err(_) if !sc.track_refs.contains(&None) => sc.track_refs.push(None),
                Err(_) => {}
            }
        };
        for rule in &board.constraints.impedance {
            if rule.check_ref_plane && rule_matches_net(board, rule, tr.net) {
                add_refs(&rule.layers, &rule.ref_layers);
            }
        }
        for rule in &board.constraints.diff_pairs {
            if rule.check_ref_plane && (tr.net == rule.pos_net || tr.net == rule.neg_net) {
                add_refs(&rule.layers, &rule.ref_layers);
            }
        }
        if sc.track_refs.is_empty() || tr.a.dist(tr.b) <= EPS_NM {
            continue;
        }

        for r_idx in 0..sc.track_refs.len() {
            let Some(ref_layer) = sc.track_refs[r_idx] else {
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
            let ref_pours = pours_by_layer.get(ref_layer).map_or(&[][..], Vec::as_slice);
            collect_exempt_regions(
                board,
                inputs,
                tr,
                ref_layer,
                ref_pours,
                grid_expand,
                &mut sc,
            );
            let res = check_track_against_ref_layer(tr, ref_layer, ref_pours, &mut sc, out);
            if let (Some(first), Some(last)) = (res.first_covered_net, res.last_covered_net) {
                obs_by_net_ref
                    .entry(tr.net)
                    .or_default()
                    .entry(ref_layer)
                    .or_default()
                    .push(TrackRefObs { ti, first, last });
            }
            for (pt, sub_net, has_gap) in [
                (tr.a, res.start_net, res.gap_at_a),
                (tr.b, res.end_net, res.gap_at_b),
            ] {
                let st = vertex_map
                    .entry((tr.net, tr.layer, ref_layer, (pt.x, pt.y)))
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

    for ((net, _, ref_layer, (x, y)), st) in &vertex_map {
        if !st.has_gap
            && let Some((a, b)) = st.split
        {
            reported_bridges.insert((*net, *ref_layer, (*x, *y), a.min(b), a.max(b)));
            let tr = &inputs.tracks[st.sample_tr];
            push_plane_split_violation(
                out,
                tr,
                Pt::new(*x, *y),
                1,
                Some(format!("plane:{ref_layer}")),
                format!(
                    "controlled track {} (net {}) on {} crosses split between {a} and {b} at vertex on reference plane {ref_layer}",
                    tr.label, tr.net, tr.layer
                ),
            );
        }
    }

    check_via_bridged_plane_hops(board, inputs, &obs_by_net_ref, &mut reported_bridges, out);
}
