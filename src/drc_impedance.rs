use std::collections::hash_map::Entry;
use std::collections::{BTreeMap, HashMap};

use crate::drc::{Severity, Violation, ViolationKind};
use crate::drc_scene::{DrcInputs, TrackItem};
use crate::geom::{for_each_segment_sample, point_to_segment_dist};
use crate::impedance::{LayerImpedanceGeometry, effective_rule_refs, resolve_layer_geometry};
use crate::ir::{BoardIr, DEFAULT_IMPEDANCE_TOLERANCE_PCT, ImpedanceRule, Nm, Pt};

pub(crate) type GeomCache<'a> =
    HashMap<(&'a str, &'a [String], bool, bool), Result<LayerImpedanceGeometry, String>>;
type RuleLayerTracks<'a> = BTreeMap<(usize, &'a str), (Vec<usize>, Vec<usize>)>;

pub(crate) fn get_geom<'a, 'b>(
    cache: &'b mut GeomCache<'a>,
    board: &BoardIr,
    layer: &'a str,
    raw_refs: &'a [String],
    rule_layers_empty: bool,
    allow_adjacent: bool,
) -> &'b Result<LayerImpedanceGeometry, String> {
    match cache.entry((layer, raw_refs, rule_layers_empty, allow_adjacent)) {
        Entry::Occupied(e) => e.into_mut(),
        Entry::Vacant(e) => {
            let eff = effective_rule_refs(board, layer, rule_layers_empty, raw_refs);
            let val = resolve_layer_geometry(board, layer, &eff, allow_adjacent);
            e.insert(val)
        }
    }
}

pub(crate) fn rule_matches_net(board: &BoardIr, rule: &ImpedanceRule, net: &str) -> bool {
    !net.is_empty()
        && (rule.nets.iter().any(|n| n == net)
            || rule
                .net_class
                .as_deref()
                .is_some_and(|nc| board.nets.get(net).is_some_and(|nd| nd.class == nc)))
}

pub(crate) fn rule_matches_layer(layers: &[String], layer: &str) -> bool {
    layers.is_empty() || layers.iter().any(|l| l == layer)
}

struct ImpCheck<'a, 'b> {
    layer: &'a str,
    raw_refs: &'a [String],
    rule_layers_empty: bool,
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
    let geom = match get_geom(
        geom_cache,
        board,
        chk.layer,
        chk.raw_refs,
        chk.rule_layers_empty,
        true,
    ) {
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

fn check_single_ended_impedance<'a>(
    board: &'a BoardIr,
    tracks: &[TrackItem<'a>],
    geom_cache: &mut GeomCache<'a>,
    out: &mut Vec<Violation>,
) {
    for rule in &board.constraints.impedance {
        let mut groups: BTreeMap<(&str, &str, Nm), (&str, Pt)> = BTreeMap::new();
        for tr in tracks {
            if rule_matches_net(board, rule, tr.net) && rule_matches_layer(&rule.layers, tr.layer) {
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
                    raw_refs: &rule.ref_layers,
                    rule_layers_empty: rule.layers.is_empty(),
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
                if !rule_matches_layer(&board.constraints.diff_pairs[ri].layers, tr.layer) {
                    continue;
                }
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
                    raw_refs: &rule.ref_layers,
                    rule_layers_empty: rule.layers.is_empty(),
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

pub(crate) fn check_impedance_and_ref_planes<'a>(
    board: &'a BoardIr,
    inputs: &'a DrcInputs<'a>,
    out: &mut Vec<Violation>,
) {
    let mut geom_cache: GeomCache<'a> = HashMap::new();
    check_single_ended_impedance(board, inputs.tracks, &mut geom_cache, out);
    check_diff_pair_impedance(board, inputs.tracks, &mut geom_cache, out);
    crate::drc_plane_split::check_plane_split_crossings(board, inputs, &mut geom_cache, out);
}
