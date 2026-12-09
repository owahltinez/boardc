use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap, HashSet};
use std::sync::Arc;
use std::sync::atomic::AtomicBool;
use std::time::Instant;

use crate::drc_connect::disconnected_nets;
use crate::drc_scene::PadItem;
use crate::electrical::{ipc2152_min_trace_width_nm, resolve_thermal_context};
use crate::geom::{EPS_NM, segment_to_segment_dist};
use crate::ir::{BBoxNm, BoardIr, DiffPairRule, Nm, PadKind, Pt, ResolvedViaSpan, Track, Via};
use crate::route::RouteOptions;
use crate::route_diff_geom::{
    DIRS, DiffScene, dir_unit, left_normal, offset_centerline, verify_emitted_pair,
    via_clears_track,
};

const MAX_ASTAR_EXPANSIONS: usize = 60_000;

pub(crate) struct DiffRouteOutput {
    pub(crate) protected_nets: HashSet<String>,
    pub(crate) fallback_reroute_nets: HashSet<String>,
    pub(crate) stopped_early: bool,
}

#[derive(Clone)]
struct PairEnd {
    pos_center: Pt,
    pos_bbox: BBoxNm,
    neg_center: Pt,
    neg_bbox: BBoxNm,
    common_layers: Vec<usize>,
}

impl PairEnd {
    fn mid(&self) -> Pt {
        self.pos_center.midpoint(self.neg_center)
    }
}

#[derive(Clone)]
struct AnchorCandidate {
    anchor: Pt,
    dir: usize,
    layer: usize,
    breakout_pos: Vec<Pt>,
    breakout_neg: Vec<Pt>,
    score: f64,
}

#[derive(Clone)]
struct ViaTransition {
    layer_from: usize,
    layer_to: usize,
    v_post: Pt,
    pre_p: Pt,
    pre_n: Pt,
    post_p: Pt,
    post_n: Pt,
    via_p: Pt,
    via_n: Pt,
    pos_chain: Vec<ResolvedViaSpan>,
    neg_chain: Vec<ResolvedViaSpan>,
}

#[derive(Clone)]
enum HopPiece {
    Centerline { layer: usize, pts: Vec<Pt> },
    Via(ViaTransition),
}

struct PairParams<'a> {
    pos_net: &'a str,
    neg_net: &'a str,
    layer_widths: Vec<Nm>,
    layer_gaps: Vec<Nm>,
    max_width: Nm,
    max_gap: Nm,
    via_dia: Nm,
    via_drill: Nm,
    via_sep: Nm,
    fanout_len: Nm,
    pos_on_left: bool,
}

impl<'a> PairParams<'a> {
    #[inline]
    fn width(&self, layer: usize) -> Nm {
        self.layer_widths[layer]
    }

    #[inline]
    fn gap(&self, layer: usize) -> Nm {
        self.layer_gaps[layer]
    }

    #[inline]
    fn half_pitch_eff(&self, layer: usize) -> f64 {
        (self.width(layer) + self.gap(layer)) as f64 * 0.5 + 2.0
    }

    #[inline]
    fn signed_half_pitch(&self, layer: usize) -> f64 {
        if self.pos_on_left {
            self.half_pitch_eff(layer)
        } else {
            -self.half_pitch_eff(layer)
        }
    }

    #[inline]
    fn min_miter_leg(&self, layer: usize) -> Nm {
        (2.0 * self.half_pitch_eff(layer) * std::f64::consts::FRAC_PI_8.tan()).ceil() as Nm
    }

    #[inline]
    fn corridor_r(&self, layer: usize) -> Nm {
        ((self.width(layer) + self.gap(layer) + 1) / 2) + self.width(layer) / 2 + 2
    }

    #[inline]
    fn side_sign(&self) -> f64 {
        if self.pos_on_left { 1.0 } else { -1.0 }
    }
}

fn diff_via_chains(
    scene: &DiffScene<'_>,
    pos_net: &str,
    neg_net: &str,
    sig_from: usize,
    sig_to: usize,
) -> Option<(Vec<ResolvedViaSpan>, Vec<ResolvedViaSpan>)> {
    let l0 = scene.signal_layers.get(sig_from)?;
    let l1 = scene.signal_layers.get(sig_to)?;
    let c0 = scene.cu_layers.iter().position(|l| l == l0)?;
    let c1 = scene.cu_layers.iter().position(|l| l == l1)?;
    let (lo, hi) = (c0.min(c1), c0.max(c1));
    if lo == hi {
        return None;
    }
    let pos_chain = scene
        .board
        .select_via_span_chain_with(pos_net, scene.cu_layers, lo, hi)?;
    let neg_chain = scene
        .board
        .select_via_span_chain_with(neg_net, scene.cu_layers, lo, hi)?;
    Some((pos_chain, neg_chain))
}

#[inline]
fn should_stop(stop_flag: Option<&Arc<AtomicBool>>, deadline: Option<Instant>) -> bool {
    viahop::signal::stop_requested(stop_flag) || deadline.is_some_and(|dl| Instant::now() >= dl)
}

fn collect_pair_ends(scene: &DiffScene<'_>, pos_net: &str, neg_net: &str) -> Option<Vec<PairEnd>> {
    let layer_idx_map: HashMap<&str, usize> = scene
        .signal_layers
        .iter()
        .enumerate()
        .map(|(i, l)| (l.as_str(), i))
        .collect();
    let collect_net_pads = |net: &str| -> Vec<&PadItem> {
        scene
            .pads
            .iter()
            .filter(|p| p.kind != PadKind::Npth && p.net == net && !p.layers.is_empty())
            .collect()
    };
    let pos_pads = collect_net_pads(pos_net);
    let neg_pads = collect_net_pads(neg_net);
    if pos_pads.len() < 2 || pos_pads.len() != neg_pads.len() {
        return None;
    }

    let make_end = |pp: &PadItem, np: &PadItem| -> Option<PairEnd> {
        let common_layers: Vec<usize> = pp
            .layers
            .iter()
            .filter(|l| np.layers.contains(l))
            .filter_map(|l| layer_idx_map.get(l.as_str()).copied())
            .collect();
        if common_layers.is_empty() {
            return None;
        }
        Some(PairEnd {
            pos_center: pp.center,
            pos_bbox: pp.bbox,
            neg_center: np.center,
            neg_bbox: np.bbox,
            common_layers,
        })
    };

    if pos_pads.len() == 2 {
        let d_direct = pos_pads[0].center.dist(neg_pads[0].center)
            + pos_pads[1].center.dist(neg_pads[1].center);
        let d_cross = pos_pads[0].center.dist(neg_pads[1].center)
            + pos_pads[1].center.dist(neg_pads[0].center);
        let (n0, n1) = if d_direct <= d_cross { (0, 1) } else { (1, 0) };
        let e0 = make_end(pos_pads[0], neg_pads[n0])?;
        let e1 = make_end(pos_pads[1], neg_pads[n1])?;
        return Some(vec![e0, e1]);
    }

    let mut used_neg = vec![false; neg_pads.len()];
    let mut ends = Vec::with_capacity(pos_pads.len());
    for pp in &pos_pads {
        let mut best: Option<(f64, usize)> = None;
        for (ni, np) in neg_pads.iter().enumerate() {
            if used_neg[ni] || !pp.layers.iter().any(|l| np.layers.contains(l)) {
                continue;
            }
            let d = pp.center.dist(np.center);
            if best.is_none_or(|(bd, _)| d < bd) {
                best = Some((d, ni));
            }
        }
        let (_, ni) = best?;
        used_neg[ni] = true;
        ends.push(make_end(pp, neg_pads[ni])?);
    }
    if ends.len() != pos_pads.len() {
        return None;
    }

    let n = ends.len();
    let mut start = 0usize;
    let mut max_span = -1.0_f64;
    for (i, end_i) in ends.iter().enumerate() {
        let m_i = end_i.mid();
        for end_j in ends.iter().skip(i + 1) {
            let d = m_i.dist(end_j.mid());
            if d > max_span {
                max_span = d;
                start = i;
            }
        }
    }
    let mut ordered = Vec::with_capacity(n);
    let mut visited = vec![false; n];
    let mut cur = start;
    for _ in 0..n {
        visited[cur] = true;
        ordered.push(ends[cur].clone());
        let cur_mid = ends[cur].mid();
        if let Some((_, nxt)) = (0..n)
            .filter(|&j| !visited[j])
            .map(|j| (cur_mid.dist(ends[j].mid()), j))
            .min_by(|a, b| a.0.total_cmp(&b.0))
        {
            cur = nxt;
        }
    }
    Some(ordered)
}

fn breakout_clean(
    scene: &mut DiffScene<'_>,
    params: &PairParams<'_>,
    layer_idx: usize,
    pos_pts: &[Pt],
    neg_pts: &[Pt],
) -> bool {
    let w_lay = params.width(layer_idx);
    let g_lay = params.gap(layer_idx);
    for w in pos_pts.windows(2) {
        if w[0] != w[1]
            && !scene.capsule_clean(params.pos_net, None, layer_idx, w[0], w[1], w_lay / 2)
        {
            return false;
        }
    }
    for w in neg_pts.windows(2) {
        if w[0] != w[1]
            && !scene.capsule_clean(params.neg_net, None, layer_idx, w[0], w[1], w_lay / 2)
        {
            return false;
        }
    }
    for pw in pos_pts.windows(2) {
        if pw[0] == pw[1] {
            continue;
        }
        for nw in neg_pts.windows(2) {
            if nw[0] == nw[1] {
                continue;
            }
            let d = segment_to_segment_dist(pw[0], pw[1], nw[0], nw[1]) - w_lay as f64;
            if d <= 0.0 || d < g_lay as f64 - EPS_NM {
                return false;
            }
        }
    }
    true
}

fn build_anchor_candidates(
    scene: &mut DiffScene<'_>,
    end: &PairEnd,
    other_mid: Pt,
    is_src: bool,
    params: &PairParams<'_>,
) -> Vec<AnchorCandidate> {
    let mid = end.mid();
    let r_p = ((end.pos_bbox.width() as f64).hypot(end.pos_bbox.height() as f64)) * 0.5;
    let r_n = ((end.neg_bbox.width() as f64).hypot(end.neg_bbox.height() as f64)) * 0.5;
    let base_pad_clr = scene
        .board
        .pair_clearance(params.pos_net, params.neg_net, None)
        .max(scene.board.net_clearance(params.pos_net))
        .max(scene.board.net_clearance(params.neg_net));
    let dx_pn = (end.pos_center.x - end.neg_center.x) as f64;
    let dy_pn = (end.pos_center.y - end.neg_center.y) as f64;
    let pn_len = dx_pn.hypot(dy_pn).max(1.0);
    let to_target = if is_src {
        ((other_mid.x - mid.x) as f64, (other_mid.y - mid.y) as f64)
    } else {
        ((mid.x - other_mid.x) as f64, (mid.y - other_mid.y) as f64)
    };
    let tt_len = to_target.0.hypot(to_target.1).max(1.0);
    let tx = to_target.0 / tt_len;
    let ty = to_target.1 / tt_len;

    let mut out = Vec::new();
    for &layer in &end.common_layers {
        let layer_name = &scene.signal_layers[layer];
        let pad_clr = scene.voltage.as_ref().map_or(base_pad_clr, |v| {
            let (surf, _) = v.surface(layer_name, false, true);
            v.clamp_req(
                scene.board,
                params.pos_net,
                params.neg_net,
                surf,
                base_pad_clr,
            )
        });
        let w_lay = params.width(layer);
        let hp_lay = params.half_pitch_eff(layer);
        let corridor_r = params.corridor_r(layer);
        let base_dist = (end.pos_center.dist(mid).max(end.neg_center.dist(mid))
            + r_p.max(r_n)
            + pad_clr as f64
            + w_lay as f64 * 0.5
            + 50_000.0)
            .ceil() as Nm;
        let step_out = (r_p.max(r_n) + pad_clr as f64 * 0.5 + 20_000.0).ceil() as Nm;
        for launch_dist in [base_dist, base_dist + 400_000] {
            for dir in 0..8 {
                let u = dir_unit(dir);
                let ln = left_normal(u);
                let n = (ln.0 * params.side_sign(), ln.1 * params.side_sign());
                let dot_side = (dx_pn * n.0 + dy_pn * n.1) / pn_len;
                if dot_side < -0.15 {
                    continue;
                }
                let anchor_sign = if is_src { 1.0 } else { -1.0 };
                let anchor = Pt::new(
                    mid.x + (u.0 * anchor_sign * launch_dist as f64).round() as Nm,
                    mid.y + (u.1 * anchor_sign * launch_dist as f64).round() as Nm,
                );
                if !scene.capsule_clean_anchor(
                    params.pos_net,
                    Some(params.neg_net),
                    layer,
                    anchor,
                    anchor,
                    corridor_r,
                ) {
                    continue;
                }
                let ap = Pt::new(
                    anchor.x + (n.0 * hp_lay).round() as Nm,
                    anchor.y + (n.1 * hp_lay).round() as Nm,
                );
                let an = Pt::new(
                    anchor.x - (n.0 * hp_lay).round() as Nm,
                    anchor.y - (n.1 * hp_lay).round() as Nm,
                );

                let direct_p = if is_src {
                    vec![end.pos_center, ap]
                } else {
                    vec![ap, end.pos_center]
                };
                let direct_n = if is_src {
                    vec![end.neg_center, an]
                } else {
                    vec![an, end.neg_center]
                };

                let chosen = if breakout_clean(scene, params, layer, &direct_p, &direct_n) {
                    Some((direct_p, direct_n))
                } else {
                    let ep = Pt::new(
                        end.pos_center.x + (u.0 * anchor_sign * step_out as f64).round() as Nm,
                        end.pos_center.y + (u.1 * anchor_sign * step_out as f64).round() as Nm,
                    );
                    let en = Pt::new(
                        end.neg_center.x + (u.0 * anchor_sign * step_out as f64).round() as Nm,
                        end.neg_center.y + (u.1 * anchor_sign * step_out as f64).round() as Nm,
                    );
                    let dog_p = if is_src {
                        vec![end.pos_center, ep, ap]
                    } else {
                        vec![ap, ep, end.pos_center]
                    };
                    let dog_n = if is_src {
                        vec![end.neg_center, en, an]
                    } else {
                        vec![an, en, end.neg_center]
                    };
                    breakout_clean(scene, params, layer, &dog_p, &dog_n).then_some((dog_p, dog_n))
                };

                if let Some((breakout_pos, breakout_neg)) = chosen {
                    let align = u.0 * tx + u.1 * ty;
                    let score = align * 2.0 + dot_side - (launch_dist - base_dist) as f64 * 1e-7;
                    out.push(AnchorCandidate {
                        anchor,
                        dir,
                        layer,
                        breakout_pos,
                        breakout_neg,
                        score,
                    });
                }
            }
        }
    }
    out.sort_by(|a, b| b.score.total_cmp(&a.score));
    out.truncate(4);
    out
}

#[inline]
fn dir_turn_diff(a: usize, b: usize) -> usize {
    let d = a.abs_diff(b);
    d.min(8 - d)
}

#[inline]
fn signed_turn(a: usize, b: usize) -> i32 {
    let diff = (b + 8 - a) % 8;
    match diff {
        1 => 1,
        7 => -1,
        _ => 0,
    }
}

fn dir_of_seg(a: Pt, b: Pt) -> Option<usize> {
    let dx = (b.x - a.x).signum();
    let dy = (b.y - a.y).signum();
    if dx == 0 && dy == 0 {
        return None;
    }
    let ax = (b.x - a.x).abs();
    let ay = (b.y - a.y).abs();
    if dx != 0 && dy != 0 && (ax - ay).abs() > 2 {
        return None;
    }
    DIRS.iter().position(|&(ux, uy)| ux == dx && uy == dy)
}

fn tangent_connectors(a: Pt, start_dir: usize, b: Pt, end_dir: usize, min_leg: Nm) -> Vec<Vec<Pt>> {
    if a == b {
        return if start_dir == end_dir {
            vec![vec![a]]
        } else {
            Vec::new()
        };
    }
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let diff = dir_turn_diff(start_dir, end_dir);
    let u1 = DIRS[start_dir];
    let u2 = DIRS[end_dir];

    if diff == 0 {
        if dir_of_seg(a, b) == Some(start_dir) {
            return vec![vec![a, b]];
        }
        if u1.0 == 0 || u1.1 == 0 {
            let along = dx * u1.0 + dy * u1.1;
            let perp = dx * (-u1.1) + dy * u1.0;
            let rem = along - perp.abs();
            if perp != 0 && rem >= 2 {
                let l1 = rem / 2;
                let l2 = rem - l1;
                return vec![vec![
                    a,
                    Pt::new(a.x + u1.0 * l1, a.y + u1.1 * l1),
                    Pt::new(b.x - u1.0 * l2, b.y - u1.1 * l2),
                    b,
                ]];
            }
        } else {
            let m = (dx * u1.0).min(dy * u1.1);
            let d_card = (dx * u1.0 - dy * u1.1).abs();
            if d_card > 0 && m >= 2 {
                let l1 = m / 2;
                let l2 = m - l1;
                return vec![vec![
                    a,
                    Pt::new(a.x + u1.0 * l1, a.y + u1.1 * l1),
                    Pt::new(b.x - u1.0 * l2, b.y - u1.1 * l2),
                    b,
                ]];
            }
        }
        return Vec::new();
    }

    if diff == 1 {
        let det = u1.0 * u2.1 - u1.1 * u2.0;
        let t1 = (dx * u2.1 - dy * u2.0) * det;
        let t2 = (u1.0 * dy - u1.1 * dx) * det;
        if t1 > 0 && t2 > 0 {
            return vec![vec![a, Pt::new(a.x + t1 * u1.0, a.y + t1 * u1.1), b]];
        }
        return Vec::new();
    }

    if diff == 2 {
        if u1.0 == 0 || u1.1 == 0 {
            let c1 = dx * u1.0 + dy * u1.1;
            let c2 = dx * u2.0 + dy * u2.1;
            let k_min = ((min_leg as f64 / std::f64::consts::SQRT_2).ceil() as Nm).max(1);
            let k_mid = (c1.min(c2) / 2).max(k_min);
            if c1 > k_mid && c2 > k_mid {
                return vec![vec![
                    a,
                    Pt::new(a.x + u1.0 * (c1 - k_mid), a.y + u1.1 * (c1 - k_mid)),
                    Pt::new(b.x - u2.0 * (c2 - k_mid), b.y - u2.1 * (c2 - k_mid)),
                    b,
                ]];
            }
        } else {
            let c1_2 = dx * u1.0 + dy * u1.1;
            let c2_2 = dx * u2.0 + dy * u2.1;
            if c1_2 > 0 && c2_2 > 0 && (c1_2 & 1) == (c2_2 & 1) {
                let mut k_mid = (c1_2.min(c2_2) / 2).max(min_leg.max(1));
                if (k_mid & 1) != (c1_2 & 1) {
                    k_mid += 1;
                }
                if c1_2 > k_mid && c2_2 > k_mid {
                    let t1 = (c1_2 - k_mid) / 2;
                    let t2 = (c2_2 - k_mid) / 2;
                    return vec![vec![
                        a,
                        Pt::new(a.x + u1.0 * t1, a.y + u1.1 * t1),
                        Pt::new(b.x - u2.0 * t2, b.y - u2.1 * t2),
                        b,
                    ]];
                }
            }
        }
    }
    Vec::new()
}

fn check_connector(pts: &[Pt], start_dir: usize, end_dir: usize, min_miter_leg: Nm) -> bool {
    let mut segs: Vec<(usize, f64)> = Vec::with_capacity(pts.len().saturating_sub(1));
    for w in pts.windows(2) {
        if w[0] == w[1] {
            continue;
        }
        let Some(d) = dir_of_seg(w[0], w[1]) else {
            return false;
        };
        segs.push((d, w[0].dist(w[1])));
    }
    if segs.is_empty() {
        return start_dir == end_dir;
    }
    if segs[0].0 != start_dir || segs.last().unwrap().0 != end_dir {
        return false;
    }
    for i in 1..segs.len() {
        if dir_turn_diff(segs[i - 1].0, segs[i].0) > 1 {
            return false;
        }
        if i >= 2 {
            let t0 = signed_turn(segs[i - 2].0, segs[i - 1].0);
            let t1 = signed_turn(segs[i - 1].0, segs[i].0);
            if t0 != 0 && t0 == t1 && segs[i - 1].1 < min_miter_leg as f64 + 1.0 {
                return false;
            }
        }
    }
    true
}

fn find_clean_connector(
    scene: &mut DiffScene<'_>,
    a: Pt,
    start_dir: usize,
    b: Pt,
    end_dir: usize,
    layer_idx: usize,
    params: &PairParams<'_>,
) -> Option<Vec<Pt>> {
    let min_leg = params.min_miter_leg(layer_idx);
    let corridor_r = params.corridor_r(layer_idx);
    for conn in tangent_connectors(a, start_dir, b, end_dir, min_leg) {
        if !check_connector(&conn, start_dir, end_dir, min_leg) {
            continue;
        }
        let ok = conn.windows(2).all(|w| {
            w[0] == w[1]
                || scene.capsule_clean(
                    params.pos_net,
                    Some(params.neg_net),
                    layer_idx,
                    w[0],
                    w[1],
                    corridor_r,
                )
        });
        if ok {
            return Some(conn);
        }
    }
    None
}

fn try_via_transition(
    scene: &mut DiffScene<'_>,
    (v_pre, v_post, via_center): (Pt, Pt, Pt),
    dir: usize,
    (layer_from, layer_to): (usize, usize),
    params: &PairParams<'_>,
) -> Option<ViaTransition> {
    let u = dir_unit(dir);
    let ln = left_normal(u);
    let n = (ln.0 * params.side_sign(), ln.1 * params.side_sign());
    let hp_from = params.half_pitch_eff(layer_from);
    let hp_to = params.half_pitch_eff(layer_to);
    let w_from = params.width(layer_from);
    let w_to = params.width(layer_to);
    let pre_p = Pt::new(
        v_pre.x + (n.0 * hp_from).round() as Nm,
        v_pre.y + (n.1 * hp_from).round() as Nm,
    );
    let pre_n = Pt::new(
        v_pre.x - (n.0 * hp_from).round() as Nm,
        v_pre.y - (n.1 * hp_from).round() as Nm,
    );
    let post_p = Pt::new(
        v_post.x + (n.0 * hp_to).round() as Nm,
        v_post.y + (n.1 * hp_to).round() as Nm,
    );
    let post_n = Pt::new(
        v_post.x - (n.0 * hp_to).round() as Nm,
        v_post.y - (n.1 * hp_to).round() as Nm,
    );

    let inv_sqrt2 = std::f64::consts::FRAC_1_SQRT_2;
    let axes = [
        n,
        ((n.0 + u.0) * inv_sqrt2, (n.1 + u.1) * inv_sqrt2),
        ((n.0 - u.0) * inv_sqrt2, (n.1 - u.1) * inv_sqrt2),
    ];
    let hole_clr = scene.board.rules.effective_hole_clearance_nm();
    let half_sep = params.via_sep as f64 * 0.5;

    let (pos_chain, neg_chain) =
        diff_via_chains(scene, params.pos_net, params.neg_net, layer_from, layer_to)?;
    let max_p_dia = pos_chain
        .iter()
        .map(|s| s.via_dia_nm)
        .max()
        .unwrap_or(params.via_dia);
    let max_p_drill = pos_chain
        .iter()
        .map(|s| s.via_drill_nm)
        .max()
        .unwrap_or(params.via_drill);
    let max_n_dia = neg_chain
        .iter()
        .map(|s| s.via_dia_nm)
        .max()
        .unwrap_or(params.via_dia);
    let max_n_drill = neg_chain
        .iter()
        .map(|s| s.via_drill_nm)
        .max()
        .unwrap_or(params.via_drill);

    for axis in axes {
        let via_p = Pt::new(
            via_center.x + (axis.0 * half_sep).round() as Nm,
            via_center.y + (axis.1 * half_sep).round() as Nm,
        );
        let via_n = Pt::new(
            via_center.x - (axis.0 * half_sep).round() as Nm,
            via_center.y - (axis.1 * half_sep).round() as Nm,
        );
        let pos_ok = pos_chain.iter().all(|s| {
            scene.single_via_clean(
                params.pos_net,
                via_p,
                s.via_dia_nm,
                s.via_drill_nm,
                (s.lo, s.hi),
            )
        });
        let neg_ok = neg_chain.iter().all(|s| {
            scene.single_via_clean(
                params.neg_net,
                via_n,
                s.via_dia_nm,
                s.via_drill_nm,
                (s.lo, s.hi),
            )
        });
        if !pos_ok || !neg_ok {
            continue;
        }
        let segs_ok =
            scene.capsule_clean(params.pos_net, None, layer_from, pre_p, via_p, w_from / 2)
                && scene.capsule_clean(params.neg_net, None, layer_from, pre_n, via_n, w_from / 2)
                && scene.capsule_clean(params.pos_net, None, layer_to, via_p, post_p, w_to / 2)
                && scene.capsule_clean(params.neg_net, None, layer_to, via_n, post_n, w_to / 2);
        if !segs_ok {
            continue;
        }
        let check_pair = |layer_sig: usize, pa: Pt, pb: Pt, na: Pt, nb: Pt| -> bool {
            let layer = &scene.signal_layers[layer_sig];
            let w_lay = params.width(layer_sig);
            let g_lay = params.gap(layer_sig);
            let d = segment_to_segment_dist(pa, pb, na, nb) - w_lay as f64;
            d > 0.0
                && d >= g_lay as f64 - EPS_NM
                && via_clears_track(
                    scene.board,
                    scene.voltage.as_ref(),
                    layer,
                    (params.neg_net, via_n, max_n_dia, max_n_drill, true),
                    (params.pos_net, pa, pb, w_lay),
                    hole_clr,
                )
                && via_clears_track(
                    scene.board,
                    scene.voltage.as_ref(),
                    layer,
                    (params.pos_net, via_p, max_p_dia, max_p_drill, true),
                    (params.neg_net, na, nb, w_lay),
                    hole_clr,
                )
        };
        if check_pair(layer_from, pre_p, via_p, pre_n, via_n)
            && check_pair(layer_to, via_p, post_p, via_n, post_n)
        {
            return Some(ViaTransition {
                layer_from,
                layer_to,
                v_post,
                pre_p,
                pre_n,
                post_p,
                post_n,
                via_p,
                via_n,
                pos_chain,
                neg_chain,
            });
        }
    }
    None
}

#[derive(Clone)]
struct AstarNode {
    gx: i32,
    gy: i32,
    layer: usize,
    dir: usize,
    g: i64,
    parent: Option<usize>,
    via: Option<ViaTransition>,
    steps_since_via: u8,
}

#[inline]
fn octi_dist_nm(a: Pt, b: Pt) -> i64 {
    let dx = (a.x - b.x).abs() as f64;
    let dy = (a.y - b.y).abs() as f64;
    let lo = dx.min(dy);
    let hi = dx.max(dy);
    ((hi - lo) + lo * std::f64::consts::SQRT_2).round() as i64
}

fn search_bounds(scene: &DiffScene<'_>, src: Pt, dst: Pt) -> BBoxNm {
    let mut bb = BBoxNm::from_pts(&[src, dst]).expand(10_000_000);
    if let Some(ref edge) = scene.edge_idx {
        bb = bb.union(edge.outline.bbox);
    }
    bb
}

fn astar_hop(
    scene: &mut DiffScene<'_>,
    src: &AnchorCandidate,
    dst: &AnchorCandidate,
    params: &PairParams<'_>,
    stop_flag: Option<&Arc<AtomicBool>>,
    deadline: Option<Instant>,
) -> Option<Vec<HopPiece>> {
    if should_stop(stop_flag, deadline) {
        return None;
    }
    if src.layer == dst.layer
        && let Some(conn) = find_clean_connector(
            scene, src.anchor, src.dir, dst.anchor, dst.dir, src.layer, params,
        )
    {
        let pieces = vec![HopPiece::Centerline {
            layer: src.layer,
            pts: conn,
        }];
        let mut hop_tracks = Vec::new();
        let mut hop_vias = Vec::new();
        if emit_hop_copper(
            scene,
            src,
            dst,
            &pieces,
            params,
            &mut hop_tracks,
            &mut hop_vias,
        ) && verify_emitted_pair(
            scene,
            params.pos_net,
            params.neg_net,
            &params.layer_gaps,
            &hop_tracks,
            &hop_vias,
        ) {
            return Some(pieces);
        }
    }

    let max_miter_leg = (0..scene.signal_layers.len())
        .map(|li| params.min_miter_leg(li))
        .max()
        .unwrap_or(0);
    let grid_nm = (params.max_width + params.max_gap)
        .clamp(150_000, 400_000)
        .max(max_miter_leg + 10_000);
    let bounds = search_bounds(scene, src.anchor, dst.anchor);
    let origin = src.anchor;
    let to_pt = |gx: i32, gy: i32| -> Pt {
        Pt::new(
            origin.x + (gx as i64) * grid_nm,
            origin.y + (gy as i64) * grid_nm,
        )
    };
    let via_penalty = grid_nm * 8;
    let bend_penalty = grid_nm / 2;
    let heuristic = |p: Pt, layer: usize| -> i64 {
        let base = octi_dist_nm(p, dst.anchor);
        let layer_pen = if layer != dst.layer { via_penalty } else { 0 };
        ((base as f64) * 1.15).round() as i64 + layer_pen
    };

    let mut nodes = vec![AstarNode {
        gx: 0,
        gy: 0,
        layer: src.layer,
        dir: src.dir,
        g: 0,
        parent: None,
        via: None,
        steps_since_via: 2,
    }];
    let mut best_g: HashMap<(i32, i32, usize, usize), i64> = HashMap::new();
    best_g.insert((0, 0, src.layer, src.dir), 0);
    let mut heap: BinaryHeap<Reverse<(i64, i64, usize)>> = BinaryHeap::new();
    heap.push(Reverse((heuristic(origin, src.layer), 0, 0)));

    let finish_snap = grid_nm as f64 * 4.5;
    let mut expansions = 0usize;
    let mut goal_tail: Option<(usize, Vec<Pt>)> = None;

    while let Some(Reverse((_, _, cur_idx))) = heap.pop() {
        let node = nodes[cur_idx].clone();
        if best_g.get(&(node.gx, node.gy, node.layer, node.dir)) != Some(&node.g) {
            continue;
        }
        expansions += 1;
        if expansions > MAX_ASTAR_EXPANSIONS
            || (expansions & 0xff == 0 && should_stop(stop_flag, deadline))
        {
            break;
        }
        let pos = to_pt(node.gx, node.gy);
        if node.layer == dst.layer
            && pos.dist(dst.anchor) <= finish_snap
            && let Some(conn) =
                find_clean_connector(scene, pos, node.dir, dst.anchor, dst.dir, dst.layer, params)
        {
            goal_tail = Some((cur_idx, conn));
            break;
        }

        let must_straight = cur_idx == 0 || node.via.is_some();
        for (ndir, &(dx, dy)) in DIRS.iter().enumerate() {
            let turn = dir_turn_diff(node.dir, ndir);
            if turn > 1 || (must_straight && turn > 0) {
                continue;
            }
            let ngx = node.gx + dx as i32;
            let ngy = node.gy + dy as i32;
            let npos = to_pt(ngx, ngy);
            if !bounds.contains_pt(npos) {
                continue;
            }
            let step_len = if dx != 0 && dy != 0 {
                (grid_nm as f64 * std::f64::consts::SQRT_2).round() as i64
            } else {
                grid_nm
            };
            let ng = node.g + step_len + if turn > 0 { bend_penalty } else { 0 };
            let key = (ngx, ngy, node.layer, ndir);
            if best_g.get(&key).is_some_and(|&bg| bg <= ng) {
                continue;
            }
            if !scene.capsule_clean(
                params.pos_net,
                Some(params.neg_net),
                node.layer,
                pos,
                npos,
                params.corridor_r(node.layer),
            ) {
                continue;
            }
            best_g.insert(key, ng);
            let nidx = nodes.len();
            nodes.push(AstarNode {
                gx: ngx,
                gy: ngy,
                layer: node.layer,
                dir: ndir,
                g: ng,
                parent: Some(cur_idx),
                via: None,
                steps_since_via: node.steps_since_via.saturating_add(1),
            });
            heap.push(Reverse((ng + heuristic(npos, node.layer), ng, nidx)));
        }

        if scene.signal_layers.len() > 1 && node.steps_since_via >= 2 {
            let (dx, dy) = DIRS[node.dir];
            let step_nm = if dx != 0 && dy != 0 {
                (grid_nm as f64 * std::f64::consts::SQRT_2).round() as Nm
            } else {
                grid_nm
            };
            let k_skip = ((params.fanout_len as f64 / step_nm as f64).ceil() as i32).max(1);
            let ngx = node.gx + dx as i32 * 2 * k_skip;
            let ngy = node.gy + dy as i32 * 2 * k_skip;
            let v_post = to_pt(ngx, ngy);
            if bounds.contains_pt(v_post) {
                let via_center = to_pt(node.gx + dx as i32 * k_skip, node.gy + dy as i32 * k_skip);
                let ng = node.g + step_nm * 2 * k_skip as i64 + via_penalty;
                for other_layer in 0..scene.signal_layers.len() {
                    if other_layer == node.layer {
                        continue;
                    }
                    let key = (ngx, ngy, other_layer, node.dir);
                    if best_g.get(&key).is_some_and(|&bg| bg <= ng) {
                        continue;
                    }
                    if let Some(vt) = try_via_transition(
                        scene,
                        (pos, v_post, via_center),
                        node.dir,
                        (node.layer, other_layer),
                        params,
                    ) {
                        best_g.insert(key, ng);
                        let nidx = nodes.len();
                        nodes.push(AstarNode {
                            gx: ngx,
                            gy: ngy,
                            layer: other_layer,
                            dir: node.dir,
                            g: ng,
                            parent: Some(cur_idx),
                            via: Some(vt),
                            steps_since_via: 0,
                        });
                        heap.push(Reverse((ng + heuristic(v_post, other_layer), ng, nidx)));
                    }
                }
            }
        }
    }

    let (end_idx, tail_pts) = goal_tail?;
    let mut chain = Vec::new();
    let mut c = Some(end_idx);
    while let Some(i) = c {
        chain.push(nodes[i].clone());
        c = nodes[i].parent;
    }
    chain.reverse();

    let mut pieces: Vec<HopPiece> = Vec::new();
    let mut cur_layer = src.layer;
    let mut cur_pts = vec![origin];
    for node in chain.iter().skip(1) {
        if let Some(ref vt) = node.via {
            if cur_pts.len() >= 2 {
                pieces.push(HopPiece::Centerline {
                    layer: cur_layer,
                    pts: std::mem::take(&mut cur_pts),
                });
            }
            pieces.push(HopPiece::Via(vt.clone()));
            cur_layer = vt.layer_to;
            cur_pts = vec![vt.v_post];
        } else {
            let pt = to_pt(node.gx, node.gy);
            if cur_pts.last() != Some(&pt) {
                cur_pts.push(pt);
            }
        }
    }
    for pt in tail_pts.into_iter().skip(1) {
        if cur_pts.last() != Some(&pt) {
            cur_pts.push(pt);
        }
    }
    if cur_pts.len() >= 2 {
        pieces.push(HopPiece::Centerline {
            layer: cur_layer,
            pts: cur_pts,
        });
    }
    Some(pieces)
}

fn simplify_collinear(pts: &[Pt]) -> Vec<Pt> {
    if pts.len() <= 2 {
        return pts.to_vec();
    }
    let mut simplified = vec![pts[0]];
    for i in 1..pts.len() - 1 {
        let a = *simplified.last().unwrap();
        let b = pts[i];
        let c = pts[i + 1];
        let cross =
            (b.x - a.x) as i128 * (c.y - b.y) as i128 - (b.y - a.y) as i128 * (c.x - b.x) as i128;
        let dot =
            (b.x - a.x) as i128 * (c.x - b.x) as i128 + (b.y - a.y) as i128 * (c.y - b.y) as i128;
        if cross != 0 || dot < 0 {
            simplified.push(b);
        }
    }
    if simplified.last() != pts.last() {
        simplified.push(*pts.last().unwrap());
    }
    simplified
}

fn emit_hop_copper(
    scene: &DiffScene<'_>,
    src: &AnchorCandidate,
    dst: &AnchorCandidate,
    pieces: &[HopPiece],
    params: &PairParams<'_>,
    tracks_out: &mut Vec<Track>,
    vias_out: &mut Vec<Via>,
) -> bool {
    let mut push_poly = |net: &str, layer_idx: usize, pts: &[Pt]| {
        let layer = &scene.signal_layers[layer_idx];
        let w_lay = params.width(layer_idx);
        for w in pts.windows(2) {
            if w[0] != w[1] {
                tracks_out.push(Track {
                    net: net.to_string(),
                    layer: layer.clone(),
                    a: w[0],
                    b: w[1],
                    width: w_lay,
                    locked: false,
                });
            }
        }
    };

    push_poly(params.pos_net, src.layer, &src.breakout_pos);
    push_poly(params.neg_net, src.layer, &src.breakout_neg);

    let mut cur_pos_attach = *src.breakout_pos.last().unwrap();
    let mut cur_neg_attach = *src.breakout_neg.last().unwrap();

    for piece in pieces {
        match piece {
            HopPiece::Centerline { layer, pts } => {
                let simp = simplify_collinear(pts);
                let signed_hp = params.signed_half_pitch(*layer);
                let mut pos_pts = offset_centerline(&simp, signed_hp);
                let mut neg_pts = offset_centerline(&simp, -signed_hp);
                if pos_pts.is_empty() || neg_pts.is_empty() {
                    return false;
                }
                if pos_pts[0] != cur_pos_attach {
                    pos_pts.insert(0, cur_pos_attach);
                }
                if neg_pts[0] != cur_neg_attach {
                    neg_pts.insert(0, cur_neg_attach);
                }
                cur_pos_attach = *pos_pts.last().unwrap();
                cur_neg_attach = *neg_pts.last().unwrap();
                push_poly(params.pos_net, *layer, &pos_pts);
                push_poly(params.neg_net, *layer, &neg_pts);
            }
            HopPiece::Via(vt) => {
                push_poly(
                    params.pos_net,
                    vt.layer_from,
                    &[cur_pos_attach, vt.pre_p, vt.via_p],
                );
                push_poly(
                    params.neg_net,
                    vt.layer_from,
                    &[cur_neg_attach, vt.pre_n, vt.via_n],
                );
                push_poly(params.pos_net, vt.layer_to, &[vt.via_p, vt.post_p]);
                push_poly(params.neg_net, vt.layer_to, &[vt.via_n, vt.post_n]);
                let mut push_chain = |net: &str, pos: Pt, chain: &[ResolvedViaSpan]| {
                    for s in chain {
                        vias_out.push(Via {
                            net: net.to_string(),
                            pos,
                            diameter: s.via_dia_nm,
                            drill: s.via_drill_nm,
                            layers: s.layers.clone(),
                            locked: false,
                            tented: true,
                        });
                    }
                };
                push_chain(params.pos_net, vt.via_p, &vt.pos_chain);
                push_chain(params.neg_net, vt.via_n, &vt.neg_chain);
                cur_pos_attach = vt.post_p;
                cur_neg_attach = vt.post_n;
            }
        }
    }

    let dst_entry_p = dst.breakout_pos[0];
    let dst_entry_n = dst.breakout_neg[0];
    if cur_pos_attach != dst_entry_p {
        push_poly(params.pos_net, dst.layer, &[cur_pos_attach, dst_entry_p]);
    }
    if cur_neg_attach != dst_entry_n {
        push_poly(params.neg_net, dst.layer, &[cur_neg_attach, dst_entry_n]);
    }
    push_poly(params.pos_net, dst.layer, &dst.breakout_pos);
    push_poly(params.neg_net, dst.layer, &dst.breakout_neg);
    true
}

fn route_single_pair(
    scene: &mut DiffScene<'_>,
    rule: &DiffPairRule,
    stop_flag: Option<&Arc<AtomicBool>>,
    deadline: Option<Instant>,
) -> Option<(Vec<Track>, Vec<Via>)> {
    let ends = collect_pair_ends(scene, &rule.pos_net, &rule.neg_net)?;
    let rule_w = scene.board.diff_pair_width_nm(rule);
    let g_base = scene.board.diff_pair_gap_nm(rule);
    let req_pos = scene.board.net_max_current_ma(&rule.pos_net);
    let req_neg = scene.board.net_max_current_ma(&rule.neg_net);
    let dt_pos = scene.board.net_max_temp_rise_c(&rule.pos_net);
    let dt_neg = scene.board.net_max_temp_rise_c(&rule.neg_net);
    let mut layer_widths = Vec::with_capacity(scene.signal_layers.len());
    let mut layer_gaps = Vec::with_capacity(scene.signal_layers.len());
    for l in &scene.signal_layers {
        let mut w_lay = rule_w;
        if req_pos.is_some() || req_neg.is_some() {
            let ctx = resolve_thermal_context(scene.board, l);
            if let Some(ma) = req_pos {
                w_lay = w_lay.max(ipc2152_min_trace_width_nm(&ctx, ma, dt_pos));
            }
            if let Some(ma) = req_neg {
                w_lay = w_lay.max(ipc2152_min_trace_width_nm(&ctx, ma, dt_neg));
            }
        }
        let g_lay = scene.voltage.as_ref().map_or(g_base, |v| {
            let (surf, _) = v.surface(l, false, false);
            v.clamp_req(scene.board, &rule.pos_net, &rule.neg_net, surf, g_base)
        });
        layer_widths.push(w_lay);
        layer_gaps.push(g_lay);
    }
    let w_max = layer_widths.iter().copied().max().unwrap_or(rule_w);
    let g_max = layer_gaps.iter().copied().max().unwrap_or(g_base);
    let half_pitch_max = (w_max + g_max) as f64 * 0.5 + 2.0;

    let pos_spans = scene
        .board
        .resolved_via_spans_with(&rule.pos_net, scene.cu_layers);
    let neg_spans = scene
        .board
        .resolved_via_spans_with(&rule.neg_net, scene.cu_layers);
    let via_dia = pos_spans
        .iter()
        .chain(&neg_spans)
        .map(|s| s.via_dia_nm)
        .max()
        .unwrap_or(scene.board.rules.via_dia_nm);
    let via_drill = pos_spans
        .iter()
        .chain(&neg_spans)
        .map(|s| s.via_drill_nm)
        .max()
        .unwrap_or(scene.board.rules.via_drill_nm);
    let clamp_worst = |layers: &[String], base: Nm| -> Nm {
        scene
            .voltage
            .as_ref()
            .and_then(|v| {
                v.worst_shared_surface_and_layer(
                    layers.iter().map(String::as_str),
                    |_| false,
                    |_| false,
                )
                .map(|(_, surf, _)| {
                    v.clamp_req(scene.board, &rule.pos_net, &rule.neg_net, surf, base)
                })
            })
            .unwrap_or(base)
    };
    let via_clr = clamp_worst(
        scene.cu_layers,
        scene.board.pair_clearance(
            &rule.pos_net,
            &rule.neg_net,
            scene.board.rules.via_to_via_nm,
        ),
    );
    let via_track_clr = clamp_worst(
        &scene.signal_layers,
        scene.board.pair_clearance(
            &rule.pos_net,
            &rule.neg_net,
            scene.board.rules.via_to_track_nm,
        ),
    );
    let hole_clr = scene.board.rules.effective_hole_clearance_nm();
    let drill_clr = scene
        .board
        .pair_clearance(&rule.pos_net, &rule.neg_net, None)
        .max(hole_clr);
    let r_via_track = ((via_dia + w_max) as f64 * 0.5 + via_track_clr as f64)
        .max((via_drill + w_max) as f64 * 0.5 + drill_clr as f64);
    let via_sep = (via_dia + via_clr)
        .max(via_drill + scene.board.rules.hole_to_hole_nm)
        .max((via_dia + via_drill) / 2 + drill_clr)
        .max((r_via_track + (r_via_track * 0.1).max(50_000.0)).ceil() as Nm)
        + 2_000;
    let hs = via_sep as f64 * 0.5;
    let req_vt = r_via_track + 2_000.0;
    let fanout_from_end = (req_vt * req_vt - (hs + half_pitch_max).powi(2))
        .max(0.0)
        .sqrt();
    let fanout_from_perp = req_vt * (hs - half_pitch_max).max(0.0)
        / ((via_sep as f64).powi(2) - req_vt * req_vt).max(1.0).sqrt();
    let fanout_len = (((via_sep - (w_max + g_max)) / 2 + 15_000) as f64)
        .max(fanout_from_end + 10_000.0)
        .max(fanout_from_perp + 10_000.0)
        .max(50_000.0)
        .ceil() as Nm;
    let multi_hop = ends.len() > 2;
    let cp = scene.copper_checkpoint();
    for pos_on_left in [true, false] {
        if should_stop(stop_flag, deadline) {
            scene.rollback_copper(cp);
            return None;
        }
        let params = PairParams {
            pos_net: &rule.pos_net,
            neg_net: &rule.neg_net,
            layer_widths: layer_widths.clone(),
            layer_gaps: layer_gaps.clone(),
            max_width: w_max,
            max_gap: g_max,
            via_dia,
            via_drill,
            via_sep,
            fanout_len,
            pos_on_left,
        };
        let mut all_tracks = Vec::new();
        let mut all_vias = Vec::new();
        let mut all_hops_ok = true;

        for (hop_idx, hop) in ends.windows(2).enumerate() {
            if should_stop(stop_flag, deadline) {
                all_hops_ok = false;
                break;
            }
            let src_end = &hop[0];
            let dst_end = &hop[1];
            let srcs = build_anchor_candidates(scene, src_end, dst_end.mid(), true, &params);
            let dsts = build_anchor_candidates(scene, dst_end, src_end.mid(), false, &params);
            let mut hop_done = false;
            'cand: for src in &srcs {
                for dst in &dsts {
                    if should_stop(stop_flag, deadline) {
                        all_hops_ok = false;
                        break 'cand;
                    }
                    if let Some(pieces) = astar_hop(scene, src, dst, &params, stop_flag, deadline) {
                        let mut hop_tracks = Vec::new();
                        let mut hop_vias = Vec::new();
                        if emit_hop_copper(
                            scene,
                            src,
                            dst,
                            &pieces,
                            &params,
                            &mut hop_tracks,
                            &mut hop_vias,
                        ) && verify_emitted_pair(
                            scene,
                            &rule.pos_net,
                            &rule.neg_net,
                            &params.layer_gaps,
                            &hop_tracks,
                            &hop_vias,
                        ) {
                            if multi_hop && hop_idx + 1 < ends.len() - 1 {
                                scene.add_committed_copper(&hop_tracks, &hop_vias);
                            }
                            all_tracks.extend(hop_tracks);
                            all_vias.extend(hop_vias);
                            hop_done = true;
                            break 'cand;
                        }
                    }
                }
            }
            if !hop_done {
                all_hops_ok = false;
                break;
            }
        }
        scene.rollback_copper(cp);
        if all_hops_ok
            && (!multi_hop
                || verify_emitted_pair(
                    scene,
                    &rule.pos_net,
                    &rule.neg_net,
                    &params.layer_gaps,
                    &all_tracks,
                    &all_vias,
                ))
        {
            return Some((all_tracks, all_vias));
        }
    }
    None
}

/// Routes `constraints.diff_pairs` as coupled multi-layer differential pairs before single-ended routing.
pub(crate) fn route_diff_pairs(
    board: &mut BoardIr,
    cfg: &RouteOptions,
    stop_flag: Option<&Arc<AtomicBool>>,
    deadline: Option<Instant>,
) -> DiffRouteOutput {
    let mut out = DiffRouteOutput {
        protected_nets: HashSet::new(),
        fallback_reroute_nets: HashSet::new(),
        stopped_early: false,
    };
    if board.constraints.diff_pairs.is_empty() {
        return out;
    }

    let locked_disc = disconnected_nets(board, true);
    let resume_disc =
        (cfg.resume && cfg.reroute_nets.is_none()).then(|| disconnected_nets(board, false));
    let locked_nets: HashSet<String> = board
        .tracks
        .iter()
        .filter(|t| t.locked && !t.net.is_empty())
        .map(|t| t.net.clone())
        .chain(
            board
                .vias
                .iter()
                .filter(|v| v.locked && !v.net.is_empty())
                .map(|v| v.net.clone()),
        )
        .collect();

    let rules = board.constraints.diff_pairs.clone();
    let mut pairs_to_route: Vec<DiffPairRule> = Vec::new();
    let mut clear_nets: HashSet<String> = HashSet::new();

    for rule in rules {
        if board.is_net_ignored(&rule.pos_net, &cfg.ignored_nets)
            || board.is_net_ignored(&rule.neg_net, &cfg.ignored_nets)
        {
            continue;
        }
        if let Some(ref targets) = cfg.reroute_nets {
            let targeted = board.net_in_filter(&rule.pos_net, targets)
                || board.net_in_filter(&rule.neg_net, targets);
            if !targeted {
                if board
                    .tracks
                    .iter()
                    .any(|t| t.net == rule.pos_net || t.net == rule.neg_net)
                {
                    out.protected_nets.insert(rule.pos_net);
                    out.protected_nets.insert(rule.neg_net);
                }
                continue;
            }
        }

        if !locked_disc.contains(&rule.pos_net) && !locked_disc.contains(&rule.neg_net) {
            out.protected_nets.insert(rule.pos_net);
            out.protected_nets.insert(rule.neg_net);
            continue;
        }
        if resume_disc
            .as_ref()
            .is_some_and(|d| !d.contains(&rule.pos_net) && !d.contains(&rule.neg_net))
        {
            out.protected_nets.insert(rule.pos_net);
            out.protected_nets.insert(rule.neg_net);
            continue;
        }
        // Partially locked pairs fall back to single-ended routing around existing locked stubs.
        if locked_nets.contains(&rule.pos_net) || locked_nets.contains(&rule.neg_net) {
            out.fallback_reroute_nets.insert(rule.pos_net);
            out.fallback_reroute_nets.insert(rule.neg_net);
            continue;
        }

        clear_nets.insert(rule.pos_net.clone());
        clear_nets.insert(rule.neg_net.clone());
        pairs_to_route.push(rule);
    }

    if pairs_to_route.is_empty() {
        return out;
    }

    let fresh_all = !cfg.resume && cfg.reroute_nets.is_none();
    let keep_base = |net: &str, locked: bool| -> bool {
        if locked || net.is_empty() {
            return true;
        }
        if fresh_all {
            return board.is_net_ignored(net, &cfg.ignored_nets);
        }
        if clear_nets.contains(net) {
            return false;
        }
        if let Some(ref targets) = cfg.reroute_nets
            && board.net_in_filter(net, targets)
            && !board.is_net_ignored(net, &cfg.ignored_nets)
        {
            return false;
        }
        true
    };

    let base_tracks: Vec<Track> = board
        .tracks
        .iter()
        .filter(|t| keep_base(&t.net, t.locked))
        .cloned()
        .collect();
    let base_vias: Vec<Via> = board
        .vias
        .iter()
        .filter(|v| keep_base(&v.net, v.locked))
        .cloned()
        .collect();

    let mut committed_tracks: Vec<Track> = Vec::new();
    let mut committed_vias: Vec<Via> = Vec::new();
    let mut committed_clear: HashSet<String> = HashSet::new();

    {
        let cu_layers = board.copper_layer_names();
        let mut scene = DiffScene::new(board, &cu_layers, base_tracks, base_vias, cfg.via_at_smd);
        for rule in &pairs_to_route {
            if should_stop(stop_flag, deadline) {
                out.stopped_early = true;
                break;
            }
            if let Some((tracks, vias)) = route_single_pair(&mut scene, rule, stop_flag, deadline) {
                scene.add_committed_copper(&tracks, &vias);
                committed_tracks.extend(tracks);
                committed_vias.extend(vias);
                committed_clear.insert(rule.pos_net.clone());
                committed_clear.insert(rule.neg_net.clone());
                out.protected_nets.insert(rule.pos_net.clone());
                out.protected_nets.insert(rule.neg_net.clone());
            } else if should_stop(stop_flag, deadline) {
                out.stopped_early = true;
                break;
            } else {
                committed_clear.insert(rule.pos_net.clone());
                committed_clear.insert(rule.neg_net.clone());
                out.fallback_reroute_nets.insert(rule.pos_net.clone());
                out.fallback_reroute_nets.insert(rule.neg_net.clone());
            }
        }
    }

    board
        .tracks
        .retain(|t| t.locked || t.net.is_empty() || !committed_clear.contains(&t.net));
    board
        .vias
        .retain(|v| v.locked || v.net.is_empty() || !committed_clear.contains(&v.net));
    board.tracks.extend(committed_tracks);
    board.vias.extend(committed_vias);
    out
}
