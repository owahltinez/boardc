use std::collections::HashMap;

use crate::drc_scene::{PadItem, ViaItem, layer_mask_for_name};
use crate::geom::{
    GridQueryScratch, SpatialGrid, closest_pt_on_segment, ensure_ccw, point_in_polygon,
    polygon_signed_area_2,
};
use crate::ir::{BBoxNm, BoardIr, Nm, PadKind, Pt, TeardropConfig, same_named_net};
use crate::shapes::ResolvedShape;

const TOUCH_TOL_NM: f64 = 1_000.0;

#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) enum TargetRef {
    Pad(usize),
    Via(usize),
}

pub(crate) struct Junction {
    pub net: String,
    pub layer_idx: usize,
    pub target_ref: TargetRef,
    pub anchor: Pt,
    pub p_origin: Pt,
    pub u: (f64, f64),
    pub avail_len: f64,
    pub track_width: Nm,
}

pub(crate) enum TeardropGeom {
    Poly(Vec<Pt>),
    TooWide,
    Skip,
}

pub(crate) struct PolyPadCrossSection {
    d_exit: f64,
    u_base: f64,
    n_lo: f64,
    n_hi: f64,
}

impl PolyPadCrossSection {
    pub(crate) fn compute(pad_shape: &ResolvedShape, j: &Junction) -> Option<Self> {
        let poly = pad_shape.to_polygon(16);
        let m = poly.len();
        if m < 3 {
            return None;
        }
        let (p_origin, u) = (j.p_origin, j.u);
        let n = (-u.1, u.0);
        let to_local = |p: Pt| -> (f64, f64) {
            let dx = (p.x - p_origin.x) as f64;
            let dy = (p.y - p_origin.y) as f64;
            (dx * u.0 + dy * u.1, dx * n.0 + dy * n.1)
        };
        let mut u_min = f64::INFINITY;
        let mut u_max = f64::NEG_INFINITY;
        for i in 0..m {
            let q0 = to_local(poly[i]);
            let q1 = to_local(poly[(i + 1) % m]);
            if (q0.1 <= 0.0 && q1.1 >= 0.0) || (q0.1 >= 0.0 && q1.1 <= 0.0) {
                let dn = q1.1 - q0.1;
                if dn.abs() > 1e-9 {
                    let s = (-q0.1 / dn).clamp(0.0, 1.0);
                    let uh = q0.0 + s * (q1.0 - q0.0);
                    u_min = u_min.min(uh);
                    u_max = u_max.max(uh);
                } else if q0.1.abs() <= 1.0 {
                    u_min = u_min.min(q0.0).min(q1.0);
                    u_max = u_max.max(q0.0).max(q1.0);
                }
            }
        }
        if u_min > u_max {
            return None;
        }
        let (d_exit, u_base) = if u_max <= 1.0 && u_min < -1.0 {
            (u_max.max(0.0), u_min * 0.5)
        } else if u_max > 1.0 {
            let ub = if u_min < -1.0 && point_in_polygon(p_origin, &poly) {
                0.0
            } else {
                u_max * 0.5
            };
            (u_max, ub)
        } else {
            return None;
        };
        let mut n_hits = Vec::new();
        for i in 0..m {
            let q0 = to_local(poly[i]);
            let q1 = to_local(poly[(i + 1) % m]);
            if (q0.0 <= u_base && q1.0 > u_base) || (q1.0 <= u_base && q0.0 > u_base) {
                let du = q1.0 - q0.0;
                let s = ((u_base - q0.0) / du).clamp(0.0, 1.0);
                n_hits.push(q0.1 + s * (q1.1 - q0.1));
            }
        }
        n_hits.sort_by(f64::total_cmp);
        for pair in n_hits.chunks_exact(2) {
            if pair[0] <= 1.0 && pair[1] >= -1.0 {
                return Some(Self {
                    d_exit,
                    u_base,
                    n_lo: pair[0].min(0.0),
                    n_hi: pair[1].max(0.0),
                });
            }
        }
        None
    }
}

fn unit_vec(from: Pt, to: Pt) -> Option<((f64, f64), f64)> {
    let dx = (to.x - from.x) as f64;
    let dy = (to.y - from.y) as f64;
    let len = dx.hypot(dy);
    (len > 1.0).then(|| ((dx / len, dy / len), len))
}

fn make_endpoint_junction(
    net: &str,
    layer_idx: usize,
    target_ref: TargetRef,
    center: Pt,
    shape: &ResolvedShape,
    (p_in, p_out, track_width): (Pt, Pt, Nm),
) -> Option<Junction> {
    let proj = closest_pt_on_segment(center, p_in, p_out);
    let p_origin = if shape.dist_to_point(proj) <= TOUCH_TOL_NM {
        proj
    } else {
        p_in
    };
    let (u, avail_len) = unit_vec(p_origin, p_out)?;
    Some(Junction {
        net: net.to_string(),
        layer_idx,
        target_ref,
        anchor: center,
        p_origin,
        u,
        avail_len,
        track_width,
    })
}

fn collect_target_junctions(
    net: &str,
    layer_idx: usize,
    target_ref: TargetRef,
    center: Pt,
    shape: &ResolvedShape,
    (tr_a, tr_b, track_width): (Pt, Pt, Nm),
    push_dedup: &mut impl FnMut(Junction),
) {
    let a_in = shape.dist_to_point(tr_a) <= TOUCH_TOL_NM;
    let b_in = shape.dist_to_point(tr_b) <= TOUCH_TOL_NM;
    if a_in && !b_in {
        if let Some(j) = make_endpoint_junction(
            net,
            layer_idx,
            target_ref,
            center,
            shape,
            (tr_a, tr_b, track_width),
        ) {
            push_dedup(j);
        }
    } else if b_in && !a_in {
        if let Some(j) = make_endpoint_junction(
            net,
            layer_idx,
            target_ref,
            center,
            shape,
            (tr_b, tr_a, track_width),
        ) {
            push_dedup(j);
        }
    } else if !a_in && !b_in && shape.dist_to_capsule(tr_a, tr_b, 0) <= TOUCH_TOL_NM {
        let p_orig = closest_pt_on_segment(center, tr_a, tr_b);
        for p_end in [tr_a, tr_b] {
            if let Some((u, avail_len)) = unit_vec(p_orig, p_end) {
                push_dedup(Junction {
                    net: net.to_string(),
                    layer_idx,
                    target_ref,
                    anchor: center,
                    p_origin: p_orig,
                    u,
                    avail_len,
                    track_width,
                });
            }
        }
    }
}

pub(crate) fn collect_junctions(
    board: &BoardIr,
    cu_layers: &[String],
    pads: &[PadItem],
    vias: &[ViaItem],
    pad_grid: &SpatialGrid,
    via_grid: &SpatialGrid,
    cfg: &TeardropConfig,
) -> Vec<Junction> {
    let mut out: Vec<Junction> = Vec::new();
    let mut by_key: HashMap<(TargetRef, usize, i64), usize> = HashMap::new();
    let mut scratch = GridQueryScratch::default();
    let mut cands = Vec::new();

    let mut push_dedup = |j: Junction| {
        let q_ang = ((j.u.1.atan2(j.u.0).to_degrees().rem_euclid(360.0)) * 100.0)
            .round()
            .rem_euclid(36_000.0) as i64;
        let key = (j.target_ref, j.layer_idx, q_ang);
        if let Some(&idx) = by_key.get(&key) {
            if j.avail_len > out[idx].avail_len {
                out[idx] = j;
            }
        } else {
            by_key.insert(key, out.len());
            out.push(j);
        }
    };

    for tr in &board.tracks {
        if tr.net.trim().is_empty() || tr.width <= 0 || tr.a == tr.b {
            continue;
        }
        let (Some(layer_idx), layer_mask) = layer_mask_for_name(&tr.layer, cu_layers) else {
            continue;
        };
        let use_mask = layer_idx < 64;
        let q = BBoxNm::from_pts(&[tr.a, tr.b]).expand(tr.width / 2 + 2_000);

        if cfg.pads {
            pad_grid.query_with(q, &mut scratch, &mut cands);
            for &pi in &cands {
                let pad = &pads[pi];
                let layer_ok = if use_mask {
                    (pad.layer_mask & layer_mask) != 0
                } else {
                    pad.layers.iter().any(|l| l == &tr.layer)
                };
                if pad.kind == PadKind::Npth || !same_named_net(&pad.net, &tr.net) || !layer_ok {
                    continue;
                }
                collect_target_junctions(
                    &tr.net,
                    layer_idx,
                    TargetRef::Pad(pi),
                    pad.center,
                    &pad.shape,
                    (tr.a, tr.b, tr.width),
                    &mut push_dedup,
                );
            }
        }

        if cfg.vias {
            via_grid.query_with(q, &mut scratch, &mut cands);
            for &vi in &cands {
                let via = &vias[vi];
                let layer_ok = if use_mask {
                    (via.layer_mask & layer_mask) != 0
                } else {
                    board.vias[vi].touches_layer(&tr.layer, &board.layers)
                };
                if !same_named_net(&via.net, &tr.net) || !layer_ok {
                    continue;
                }
                collect_target_junctions(
                    &tr.net,
                    layer_idx,
                    TargetRef::Via(vi),
                    via.pos,
                    &via.shape,
                    (tr.a, tr.b, tr.width),
                    &mut push_dedup,
                );
            }
        }
    }
    out
}

fn clean_ccw_poly(raw: Vec<Pt>) -> Option<Vec<Pt>> {
    let mut pts = Vec::with_capacity(raw.len());
    for p in raw {
        if pts.last() != Some(&p) {
            pts.push(p);
        }
    }
    if pts.len() > 1 && pts.first() == pts.last() {
        pts.pop();
    }
    if pts.len() < 3 {
        return None;
    }
    ensure_ccw(&mut pts);
    (polygon_signed_area_2(&pts) > 0).then_some(pts)
}

fn round_pt(x: f64, y: f64) -> Pt {
    Pt::new(x.round() as Nm, y.round() as Nm)
}

pub(crate) fn build_circle_teardrop(
    center: Pt,
    radius: Nm,
    j: &Junction,
    cfg: &TeardropConfig,
    (len_scale, width_scale): (f64, f64),
) -> TeardropGeom {
    let r_t = j.track_width as f64 * 0.5;
    let base_r = (radius as f64 * cfg.width_ratio).min(cfg.max_width_nm as f64 * 0.5);
    if r_t >= base_r * 0.95 {
        return TeardropGeom::TooWide;
    }
    let r_use = (base_r * width_scale).min(radius as f64);
    if r_use <= r_t * 1.05 {
        return TeardropGeom::Skip;
    }
    let n = (-j.u.1, j.u.0);
    let dx = (center.x - j.p_origin.x) as f64;
    let dy = (center.y - j.p_origin.y) as f64;
    let c_proj = dx * j.u.0 + dy * j.u.1;
    let perp = (dx * n.0 + dy * n.1).abs();
    if perp >= r_use {
        return TeardropGeom::Skip;
    }
    let d_exit = (c_proj + (r_use * r_use - perp * perp).max(0.0).sqrt()).max(0.0);
    let ideal_len =
        ((2.0 * radius as f64) * cfg.length_ratio).min(cfg.max_length_nm as f64) * len_scale;
    let d_tip = (d_exit + ideal_len).min(j.avail_len);
    if d_tip <= d_exit + 10_000.0 {
        return TeardropGeom::Skip;
    }
    let tip_x = j.p_origin.x as f64 + d_tip * j.u.0;
    let tip_y = j.p_origin.y as f64 + d_tip * j.u.1;
    let t_left = (tip_x + r_t * n.0, tip_y + r_t * n.1);
    let t_right = (tip_x - r_t * n.0, tip_y - r_t * n.1);

    let tangent = |tp: (f64, f64), sign: f64| -> Option<Pt> {
        let vx = tp.0 - center.x as f64;
        let vy = tp.1 - center.y as f64;
        let d = vx.hypot(vy);
        if d <= r_use + 1.0 {
            return None;
        }
        let ang = vy.atan2(vx) + sign * (r_use / d).clamp(-1.0, 1.0).acos();
        Some(round_pt(
            center.x as f64 + r_use * ang.cos(),
            center.y as f64 + r_use * ang.sin(),
        ))
    };
    let (Some(a_left), Some(a_right)) = (tangent(t_left, 1.0), tangent(t_right, -1.0)) else {
        return TeardropGeom::Skip;
    };
    match clean_ccw_poly(vec![
        center,
        a_right,
        round_pt(t_right.0, t_right.1),
        round_pt(t_left.0, t_left.1),
        a_left,
    ]) {
        Some(pts) => TeardropGeom::Poly(pts),
        None => TeardropGeom::Skip,
    }
}

pub(crate) fn build_poly_teardrop(
    cs: &PolyPadCrossSection,
    minor_dim_nm: Nm,
    j: &Junction,
    cfg: &TeardropConfig,
    scale_idx: usize,
    (len_scale, width_scale): (f64, f64),
) -> TeardropGeom {
    let r_t = j.track_width as f64 * 0.5;
    let half_max = cfg.max_width_nm as f64 * 0.5;
    let raw_hi = (cs.n_hi * cfg.width_ratio * width_scale).min(half_max * width_scale);
    let raw_lo = (cs.n_lo * cfg.width_ratio * width_scale).max(-half_max * width_scale);
    if raw_hi <= r_t * 1.05 && -raw_lo <= r_t * 1.05 {
        return if scale_idx == 0 {
            TeardropGeom::TooWide
        } else {
            TeardropGeom::Skip
        };
    }
    let hi_use = raw_hi.max(r_t);
    let lo_use = raw_lo.min(-r_t);
    let ideal_len =
        (minor_dim_nm as f64 * cfg.length_ratio).min(cfg.max_length_nm as f64) * len_scale;
    let d_tip = (cs.d_exit + ideal_len).min(j.avail_len);
    if d_tip <= cs.d_exit + 10_000.0 {
        return TeardropGeom::Skip;
    }
    let n = (-j.u.1, j.u.0);
    let from_local = |cu: f64, cn: f64| -> Pt {
        round_pt(
            j.p_origin.x as f64 + cu * j.u.0 + cn * n.0,
            j.p_origin.y as f64 + cu * j.u.1 + cn * n.1,
        )
    };
    match clean_ccw_poly(vec![
        from_local(cs.u_base, lo_use),
        from_local(d_tip, -r_t),
        from_local(d_tip, r_t),
        from_local(cs.u_base, hi_use),
    ]) {
        Some(pts) => TeardropGeom::Poly(pts),
        None => TeardropGeom::Skip,
    }
}
