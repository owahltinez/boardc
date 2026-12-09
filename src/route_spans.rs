use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use viahop::Board as ViahopBoard;

use crate::drc_mask::MaskIndex;
use crate::drc_scene::{
    BoardEdgeIndex, KeepoutItem, PadItem, PourItem, collect_keepouts, collect_pads, collect_pours,
    cu_spans_overlap, via_ply_span,
};
use crate::drc_voltage::VoltageCtx;
use crate::electrical::{TraceThermalContext, ipc2152_min_trace_width_nm, resolve_thermal_context};
use crate::geom::{EPS_NM, GridQueryScratch, point_in_polygon, point_to_segment_dist};
use crate::ir::{BoardIr, LayerKind, Nm, PadKind, Pt, ResolvedViaSpan, Via, same_named_net, um};
use crate::poly_index::indexed_shape_edge_clearance;
use crate::route_diff_geom::{via_clears_track, via_clears_via};
use crate::shapes::{PofvFit, ResolvedShape, check_pofv_fit};

pub(crate) struct SpanPhasePlan {
    pub groups: Vec<(Vec<usize>, Vec<String>)>,
    pub unrestricted: Vec<String>,
}

fn span_components(spans: &[ResolvedViaSpan]) -> Vec<(usize, usize)> {
    let mut sorted: Vec<(usize, usize)> = spans.iter().map(|s| (s.lo, s.hi)).collect();
    sorted.sort_unstable();
    let mut comps: Vec<(usize, usize)> = Vec::new();
    for (lo, hi) in sorted {
        if let Some(last) = comps.last_mut()
            && cu_spans_overlap(*last, (lo, hi))
        {
            last.1 = last.1.max(hi);
        } else {
            comps.push((lo, hi));
        }
    }
    comps
}

pub(crate) fn assign_net_span(
    board: &BoardIr,
    net_name: &str,
    cu_layers: &[String],
    pad_layers: &[usize],
    distinct_pad_layers: usize,
) -> (Option<(usize, usize)>, (usize, usize)) {
    let comps = span_components(&board.resolved_via_spans_with(net_name, cu_layers));
    let full = (
        comps.iter().map(|c| c.0).min().unwrap_or(0),
        comps
            .iter()
            .map(|c| c.1)
            .max()
            .unwrap_or_else(|| cu_layers.len().saturating_sub(1)),
    );
    let assigned =
        if let (Some(&p_min), Some(&p_max)) = (pad_layers.iter().min(), pad_layers.iter().max()) {
            if let Some(&(clo, chi)) = comps.iter().find(|&&(lo, hi)| lo <= p_min && p_max <= hi) {
                Some((clo, chi))
            } else if distinct_pad_layers == 1 {
                Some((p_min, p_min))
            } else {
                None
            }
        } else {
            None
        };
    (assigned, assigned.unwrap_or(full))
}

pub(crate) fn net_can_switch(
    pad_layers: &[usize],
    sig_layers: &[usize],
    lo: usize,
    hi: usize,
) -> bool {
    let sig_in_span = sig_layers
        .iter()
        .filter(|&&sl| lo <= sl && sl <= hi)
        .count();
    pad_layers.iter().any(|&pl| lo <= pl && pl <= hi)
        && (sig_in_span >= 2
            || (sig_in_span >= 1
                && pad_layers
                    .iter()
                    .any(|&pl| lo <= pl && pl <= hi && !sig_layers.contains(&pl))))
}

pub(crate) fn plan_span_phases(
    board: &BoardIr,
    vboard: &ViahopBoard,
    targets: Option<&HashSet<String>>,
) -> Option<SpanPhasePlan> {
    let has_spans = board.has_custom_via_spans();
    let has_curr = board.has_current_rules();
    if !has_spans && !has_curr {
        return None;
    }
    let layers = board.effective_layers();
    let cu_layers: Vec<String> = layers.iter().map(|l| l.name.clone()).collect();
    let mut board_sig: Vec<usize> = layers
        .iter()
        .enumerate()
        .filter(|(_, l)| l.kind != LayerKind::Plane)
        .map(|(i, _)| i)
        .collect();
    if board_sig.is_empty() {
        board_sig.extend(0..layers.len());
    }

    let layer_ctxs: Option<Vec<TraceThermalContext>> = has_curr.then(|| {
        cu_layers
            .iter()
            .map(|l| resolve_thermal_context(board, l))
            .collect()
    });
    let full_span = (0, layers.len().saturating_sub(1));

    type SpanGroupKey = (Vec<usize>, (usize, usize));
    let mut restricted_map: BTreeMap<SpanGroupKey, Vec<String>> = BTreeMap::new();
    let mut unrestricted = Vec::new();
    for net in &vboard.nets {
        if net.ignored || net.pad_ids.len() < 2 {
            continue;
        }
        if targets.is_some_and(|t| !t.contains(&net.name) && !t.contains(&net.class_name)) {
            continue;
        }
        let mut pad_layers_set = BTreeSet::new();
        for &pid in &net.pad_ids {
            pad_layers_set.extend(vboard.pads[pid].layer_shapes.iter().map(|&(li, _)| li));
        }
        let pad_layers: Vec<usize> = pad_layers_set.iter().copied().collect();

        let (assigned, span_bounds) = if has_spans {
            assign_net_span(board, &net.name, &cu_layers, &pad_layers, pad_layers.len())
        } else {
            (None, full_span)
        };
        let span_allowed: Vec<usize> = if let Some((lo, hi)) = assigned {
            board_sig
                .iter()
                .copied()
                .filter(|&sl| lo <= sl && sl <= hi)
                .collect()
        } else {
            board_sig.clone()
        };

        let allowed = if let Some(ref lctxs) = layer_ctxs
            && let Some(req_ma) = board
                .net_max_current_ma(&net.name)
                .filter(|&m| m > 0.0 && m.is_finite())
        {
            let eff_w = um(net.rules.width);
            let dt = board.net_max_temp_rise_c(&net.name);
            let (lo, hi) = span_bounds;
            let can_switch = net_can_switch(&pad_layers, &span_allowed, lo, hi);
            let curr_allowed: Vec<usize> = span_allowed
                .iter()
                .copied()
                .filter(|&sl| {
                    (pad_layers.is_empty()
                        || pad_layers.contains(&sl)
                        || (can_switch && lo <= sl && sl <= hi))
                        && ipc2152_min_trace_width_nm(&lctxs[sl], req_ma, dt) <= eff_w
                })
                .collect();
            if curr_allowed.is_empty() {
                span_allowed
            } else {
                curr_allowed
            }
        } else {
            span_allowed
        };

        if !allowed.is_empty() && allowed.len() < board_sig.len() {
            restricted_map
                .entry((allowed, span_bounds))
                .or_default()
                .push(net.name.clone());
        } else {
            unrestricted.push(net.name.clone());
        }
    }

    if restricted_map.is_empty() {
        return None;
    }
    let mut groups: Vec<(Vec<usize>, Vec<String>)> = restricted_map
        .into_iter()
        .map(|((layers, _), nets)| (layers, nets))
        .collect();
    groups.sort_by_key(|(layers, _)| layers.len());
    Some(SpanPhasePlan {
        groups,
        unrestricted,
    })
}

struct SpanObstacleCtx<'a> {
    board: &'a BoardIr,
    cu_layers: &'a [String],
    voltage: Option<VoltageCtx<'a>>,
    pads: &'a [PadItem],
    keepouts: Vec<KeepoutItem>,
    edge_idx: Option<BoardEdgeIndex>,
    m2c_nm: Option<Nm>,
    top_mask: Option<MaskIndex>,
    bot_mask: Option<MaskIndex>,
    filled_pours: Vec<PourItem<'a>>,
}

fn span_clears_obstacles(
    ctx: &SpanObstacleCtx<'_>,
    out_vias: &[Via],
    net: &str,
    pos: Pt,
    v_tented: bool,
    span: &ResolvedViaSpan,
) -> bool {
    let (board, cu_layers) = (ctx.board, ctx.cu_layers);
    let (dia, drill) = (span.via_dia_nm, span.via_drill_nm);
    let (hole_clr, h2h) = (
        board.rules.effective_hole_clearance_nm(),
        board.rules.hole_to_hole_nm,
    );
    let via_shape = ResolvedShape::Circle {
        center: pos,
        radius: dia / 2,
    };
    let drill_shape = ResolvedShape::Circle {
        center: pos,
        radius: drill / 2,
    };
    let via_bb = via_shape.bbox();
    let span_layers = &cu_layers[span.lo..=span.hi];

    if let Some(ref edge_idx) = ctx.edge_idx {
        let (d, off) = indexed_shape_edge_clearance(
            &via_shape,
            &edge_idx.outline,
            &edge_idx.cutouts,
            board.rules.edge_clearance_nm,
        );
        if off || d < board.rules.edge_clearance_nm as f64 - EPS_NM {
            return false;
        }
    }
    if ctx.keepouts.iter().any(|ko| {
        ko.kind.blocks_vias()
            && via_bb.intersects(ko.bbox)
            && (ko.layers.is_empty()
                || ko
                    .layers
                    .iter()
                    .any(|l| l == "*.Cu" || span_layers.iter().any(|cl| cl == l)))
            && (point_in_polygon(pos, &ko.poly) || ko.shape.dist_to_circle(pos, dia / 2) < -EPS_NM)
    }) {
        return false;
    }
    if let Some(m2c) = ctx.m2c_nm {
        let (mut scratch, mut cands) = (GridQueryScratch::default(), Vec::new());
        for (cond, idx) in [
            (span.lo == 0, &ctx.top_mask),
            (span.hi + 1 == cu_layers.len(), &ctx.bot_mask),
        ] {
            if cond
                && let Some(mg) = idx
                && mg.collides(
                    &via_shape,
                    via_bb,
                    m2c,
                    |n| same_named_net(net, n),
                    &mut scratch,
                    &mut cands,
                )
            {
                return false;
            }
        }
    }
    for pad in ctx.pads {
        if let Some(ref ds) = pad.drill_shape
            && ds.dist_to_circle(pos, drill / 2) < h2h as f64 - EPS_NM
        {
            return false;
        }
        if pad.kind == PadKind::Npth {
            if let Some(ref ds) = pad.drill_shape
                && ds.dist_to_circle(pos, dia / 2)
                    < board.pair_clearance(net, "", None).max(hole_clr) as f64 - EPS_NM
            {
                return false;
            }
            continue;
        }
        if same_named_net(net, &pad.net) {
            if pad.kind == PadKind::Smd
                && let Some(layer) = pad
                    .layers
                    .iter()
                    .find(|l| span_layers.iter().any(|cl| cl == *l))
            {
                let eff_margin = pad.effective_nsmd_margin(layer, board.rules.mask_expansion_nm);
                match check_pofv_fit(&pad.shape, pos, dia, drill, eff_margin) {
                    PofvFit::NotInPad => {}
                    _ if !board.rules.via_at_smd && pad.min_dim_nm < 1_500_000 => return false,
                    PofvFit::DrillBreakout { .. } => return false,
                    PofvFit::NsmdOverhang {
                        breaches_mask: true,
                        ..
                    } if board.rules.via_at_smd => return false,
                    PofvFit::Contained | PofvFit::NsmdOverhang { .. } => {}
                }
            }
            continue;
        }
        let d_req = board.pair_clearance(net, &pad.net, None).max(hole_clr);
        if pad
            .layers
            .iter()
            .any(|l| span_layers.iter().any(|cl| cl == l))
        {
            let ov = (pad.kind == PadKind::Smd)
                .then_some(board.rules.via_to_smd_nm)
                .flatten();
            let base_req = board.pair_clearance(net, &pad.net, ov);
            let req = ctx
                .voltage
                .as_ref()
                .and_then(|v| {
                    v.worst_shared_surface_and_layer(
                        pad.layers
                            .iter()
                            .filter(|l| span_layers.iter().any(|cl| cl == *l))
                            .map(String::as_str),
                        |l| v.pad_exposed(pad, l),
                        |l| !v_tented && v.is_outer(l),
                    )
                    .map(|(_, surf, _)| v.clamp_req(board, net, &pad.net, surf, base_req))
                })
                .unwrap_or(base_req) as f64
                - EPS_NM;
            if pad.shape.dist_to_circle(pos, dia / 2) < req
                || pad.shape.dist_to_circle(pos, drill / 2) < d_req as f64 - EPS_NM
            {
                return false;
            }
        }
        if let Some(ref ds) = pad.drill_shape {
            let td_req = if pad.kind == PadKind::Tht
                && let Some(ref v) = ctx.voltage
                && let Some((_, surf, _)) = v.worst_shared_surface_and_layer(
                    span_layers
                        .iter()
                        .filter(|cl| !pad.layers.iter().any(|l| l == *cl))
                        .map(String::as_str),
                    |_| true,
                    |l| !v_tented && v.is_outer(l),
                ) {
                v.clamp_req(board, net, &pad.net, surf, d_req)
            } else {
                d_req
            };
            if ds.dist_to_circle(pos, dia / 2) < td_req as f64 - EPS_NM {
                return false;
            }
        }
    }
    if board.tracks.iter().any(|tr| {
        !same_named_net(net, &tr.net)
            && span_layers.iter().any(|l| l == &tr.layer)
            && !via_clears_track(
                board,
                ctx.voltage.as_ref(),
                &tr.layer,
                (net, pos, dia, drill, v_tented),
                (&tr.net, tr.a, tr.b, tr.width),
                hole_clr,
            )
    }) {
        return false;
    }
    for p in &ctx.filled_pours {
        if !same_named_net(net, p.net)
            && p.layer_idx.is_some_and(|li| li >= span.lo && li <= span.hi)
        {
            let base_req = board.pair_clearance(net, p.net, p.clearance_override);
            let req = ctx.voltage.as_ref().map_or(base_req, |v| {
                let (surf, _) = v.surface(p.layer, !v_tented && v.is_outer(p.layer), false);
                v.clamp_req(board, net, p.net, surf, base_req)
            });
            let d_req = board.pair_clearance(net, p.net, None).max(hole_clr);
            if via_bb.expand(req.max(d_req)).intersects(p.bbox)
                && (p.indexed.dist_to_shape_bounded(&via_shape, req) < req as f64 - EPS_NM
                    || p.indexed.dist_to_shape_bounded(&drill_shape, d_req) < d_req as f64 - EPS_NM)
            {
                return false;
            }
        }
    }
    let n_cu = cu_layers.len();
    board.vias.iter().chain(out_vias.iter()).all(|other| {
        let other_ply = via_ply_span(other, cu_layers, &board.layers);
        via_clears_via(
            board,
            ctx.voltage.as_ref(),
            (net, pos, dia, drill, (span.lo, span.hi), v_tented),
            (
                &other.net,
                other.pos,
                other.diameter,
                other.drill,
                other_ply,
                other.tented,
            ),
            (h2h, hole_clr, n_cu),
        )
    })
}

type PourPolyRef<'a> = (usize, &'a [Pt], &'a [Vec<Pt>]);

struct NetCopper<'a> {
    tracks: HashMap<&'a str, Vec<(usize, Pt, Pt)>>,
    pads: HashMap<&'a str, Vec<&'a PadItem>>,
    vias: HashMap<&'a str, Vec<&'a Via>>,
    pours: HashMap<&'a str, Vec<PourPolyRef<'a>>>,
}

fn collect_net_copper<'a>(
    board: &'a BoardIr,
    pads: &'a [PadItem],
    layer_idx: &HashMap<&str, usize>,
) -> NetCopper<'a> {
    let mut tracks: HashMap<&str, Vec<(usize, Pt, Pt)>> = HashMap::new();
    for tr in &board.tracks {
        if let Some(&li) = layer_idx.get(tr.layer.as_str()) {
            tracks
                .entry(tr.net.as_str())
                .or_default()
                .push((li, tr.a, tr.b));
        }
    }
    let mut pads_map: HashMap<&str, Vec<&PadItem>> = HashMap::new();
    for pad in pads.iter().filter(|p| !p.net.is_empty()) {
        pads_map.entry(pad.net.as_str()).or_default().push(pad);
    }
    let mut vias: HashMap<&str, Vec<&Via>> = HashMap::new();
    for v in board.vias.iter().filter(|v| !v.net.is_empty()) {
        vias.entry(v.net.as_str()).or_default().push(v);
    }
    let mut pours: HashMap<&str, Vec<PourPolyRef<'a>>> = HashMap::new();
    if !board.filled_pours.is_empty() {
        for fp in &board.filled_pours {
            if let Some(&li) = layer_idx.get(fp.layer.as_str()) {
                for poly in fp.polys.iter().filter(|p| p.outer.len() >= 3) {
                    pours
                        .entry(fp.net.as_str())
                        .or_default()
                        .push((li, &poly.outer, &poly.holes));
                }
            }
        }
    } else {
        let planes: HashSet<&str> = board
            .layers
            .iter()
            .filter(|l| l.kind == LayerKind::Plane)
            .map(|l| l.name.as_str())
            .collect();
        for p in &board.pours {
            if planes.contains(p.layer.as_str())
                && p.outline.len() >= 3
                && let Some(&li) = layer_idx.get(p.layer.as_str())
            {
                pours
                    .entry(p.net.as_str())
                    .or_default()
                    .push((li, &p.outline, &[]));
            }
        }
    }
    NetCopper {
        tracks,
        pads: pads_map,
        vias,
        pours,
    }
}

fn via_used_layers(
    v: &Via,
    (v_lo, v_hi): (usize, usize),
    nc: &NetCopper<'_>,
    cu_layers: &[String],
    layers: &[crate::ir::LayerDef],
    layer_idx: &HashMap<&str, usize>,
) -> Option<(usize, usize)> {
    let mut used = BTreeSet::new();
    let reach = (v.diameter / 2) as f64 + 1_000.0;
    if let Some(list) = nc.tracks.get(v.net.as_str()) {
        for &(li, a, b) in list {
            if li >= v_lo
                && li <= v_hi
                && (a.dist(v.pos) <= 2_000.0
                    || b.dist(v.pos) <= 2_000.0
                    || point_to_segment_dist(v.pos, a, b) <= reach)
            {
                used.insert(li);
            }
        }
    }
    if let Some(list) = nc.pads.get(v.net.as_str()) {
        for pad in list
            .iter()
            .filter(|p| p.shape.dist_to_circle(v.pos, v.diameter / 2) <= 1_000.0)
        {
            used.extend(
                pad.layers
                    .iter()
                    .filter_map(|l| layer_idx.get(l.as_str()).copied())
                    .filter(|&li| li >= v_lo && li <= v_hi),
            );
        }
    }
    if let Some(list) = nc.vias.get(v.net.as_str()) {
        for lv in list
            .iter()
            .filter(|lv| lv.pos.dist(v.pos) <= ((v.diameter + lv.diameter) / 2) as f64 + 1_000.0)
        {
            let (llo, lhi) = via_ply_span(lv, cu_layers, layers);
            used.extend(llo.max(v_lo)..=lhi.min(v_hi));
        }
    }
    if let Some(list) = nc.pours.get(v.net.as_str()) {
        for &(li, outer, holes) in list {
            if li >= v_lo
                && li <= v_hi
                && point_in_polygon(v.pos, outer)
                && !holes.iter().any(|h| point_in_polygon(v.pos, h))
            {
                used.insert(li);
            }
        }
    }
    (used.len() >= 2).then(|| (*used.first().unwrap(), *used.last().unwrap()))
}

pub(crate) fn apply_post_route_via_spans(
    board: &mut BoardIr,
    target_nets: &HashSet<String>,
    new_vias: Vec<Via>,
) {
    if new_vias.is_empty() {
        return;
    }
    if !board.has_custom_via_spans() {
        board.vias.extend(new_vias);
        return;
    }

    let cu_layers = board.copper_layer_names();
    let layer_idx: HashMap<&str, usize> = cu_layers
        .iter()
        .enumerate()
        .map(|(i, l)| (l.as_str(), i))
        .collect();
    let pads = collect_pads(board, &cu_layers);
    let nc = collect_net_copper(board, &pads, &layer_idx);
    let (m2c_nm, top_mask, bot_mask) = MaskIndex::build_pair(board, &cu_layers, &pads, None);
    let filled_pours = if board.pours.is_empty() && !board.filled_pours.is_empty() {
        collect_pours(board)
    } else {
        Vec::new()
    };
    let ctx = SpanObstacleCtx {
        board,
        cu_layers: &cu_layers,
        voltage: VoltageCtx::new(board, &cu_layers),
        pads: &pads,
        keepouts: collect_keepouts(board),
        edge_idx: BoardEdgeIndex::new(board),
        m2c_nm,
        top_mask,
        bot_mask,
        filled_pours,
    };

    let min_ring2 = board.rules.min_annular_ring_nm.saturating_mul(2);
    let mut out_vias = Vec::with_capacity(new_vias.len());
    for v in new_vias {
        if !target_nets.contains(&v.net) {
            out_vias.push(v);
            continue;
        }
        let (v_lo, v_hi) = via_ply_span(&v, &cu_layers, &board.layers);
        if let Some((min_l, max_l)) =
            via_used_layers(&v, (v_lo, v_hi), &nc, &cu_layers, &board.layers, &layer_idx)
            && let Some(chain) = board.select_via_span_chain_with(&v.net, &cu_layers, min_l, max_l)
        {
            let mut dims = Vec::with_capacity(chain.len());
            let mut chain_ok = true;
            for s in &chain {
                let needs_check = s.via_dia_nm > v.diameter
                    || s.via_drill_nm > v.drill
                    || s.lo < v_lo
                    || s.hi > v_hi;
                if !needs_check
                    || span_clears_obstacles(&ctx, &out_vias, &v.net, v.pos, v.tented, s)
                {
                    dims.push((s.via_dia_nm, s.via_drill_nm));
                } else if chain.len() == 1
                    && s.lo >= v_lo
                    && s.hi <= v_hi
                    && v.diameter >= v.drill.saturating_add(min_ring2)
                {
                    dims.push((v.diameter, v.drill));
                } else {
                    chain_ok = false;
                    break;
                }
            }
            if chain_ok {
                for (s, (diameter, drill)) in chain.into_iter().zip(dims) {
                    out_vias.push(Via {
                        net: v.net.clone(),
                        pos: v.pos,
                        diameter,
                        drill,
                        layers: s.layers,
                        locked: false,
                        tented: v.tented,
                    });
                }
                continue;
            }
        }
        out_vias.push(v);
    }
    board.vias.extend(out_vias);
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use super::*;
    use crate::ir::{
        BoardSpec, DesignRules, FootprintSpec, LayerDef, NetClass, NetDef, PadDef, PadShape,
        Placement, Side, mm, um,
    };
    use crate::route::to_viahop_board;

    #[test]
    fn mixed_span_phases_stay_isolated_and_plane_only_keeps_custom_span() {
        let lt = |name: &str, kind: LayerKind, side: Option<Side>, t_nm: i64| LayerDef {
            name: name.into(),
            kind,
            side,
            thickness_nm: Some(t_nm),
        };
        let fp = |layers: &[&str]| FootprintSpec::Custom {
            pads: vec![PadDef {
                name: "1".into(),
                kind: PadKind::Smd,
                shape: PadShape::Circle { diameter: mm(0.5) },
                pos: Pt::new(0, 0),
                rot_deg: 0.0,
                drill_nm: None,
                drill_size_nm: None,
                layers: layers.iter().map(|&s| s.into()).collect(),
                mask_margin_nm: None,
                paste_margin_nm: None,
            }],
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
            height_nm: None,
        };
        let smd_tight = PadShape::RoundRect {
            width: um(450.0),
            height: um(220.0),
            corner_radius: um(40.0),
        };
        let tight2 = FootprintSpec::Custom {
            pads: vec![
                PadDef {
                    name: "1".into(),
                    kind: PadKind::Smd,
                    shape: smd_tight.clone(),
                    pos: Pt::new(0, um(-200.0)),
                    rot_deg: 0.0,
                    drill_nm: None,
                    drill_size_nm: None,
                    layers: vec!["F.Cu".into()],
                    mask_margin_nm: None,
                    paste_margin_nm: None,
                },
                PadDef {
                    name: "2".into(),
                    kind: PadKind::Smd,
                    shape: smd_tight,
                    pos: Pt::new(0, um(200.0)),
                    rot_deg: 0.0,
                    drill_nm: None,
                    drill_size_nm: None,
                    layers: vec!["F.Cu".into()],
                    mask_margin_nm: None,
                    paste_margin_nm: None,
                },
            ],
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
            height_nm: None,
        };
        let place = |r: &str, f: &str, x: f64, net: &str| Placement {
            refdes: r.into(),
            footprint: f.into(),
            pos: Pt::new(mm(x), mm(5.0)),
            side: Side::Top,
            pin_nets: BTreeMap::from([("1".into(), net.into())]),
            ..Default::default()
        };
        let spec = BoardSpec {
            name: "mixed_spans".into(),
            outline: vec![
                Pt::new(0, 0),
                Pt::new(mm(20.0), 0),
                Pt::new(mm(20.0), mm(10.0)),
                Pt::new(0, mm(10.0)),
            ],
            layers: vec![
                lt("F.Cu", LayerKind::Signal, Some(Side::Top), 35_000),
                lt("In1.Cu", LayerKind::Plane, None, 17_500),
                lt("In2.Cu", LayerKind::Signal, None, 35_000),
                lt("In3.Cu", LayerKind::Plane, None, 17_500),
                lt("In4.Cu", LayerKind::Signal, None, 17_500),
                lt("B.Cu", LayerKind::Signal, Some(Side::Bottom), 17_500),
            ],
            footprints: BTreeMap::from([
                ("PF".into(), fp(&["F.Cu"])),
                ("PP".into(), fp(&["In1.Cu"])),
                ("T2".into(), tight2),
            ]),
            placements: vec![
                place("A1", "PF", 2.0, "BLIND"),
                place("A2", "PF", 18.0, "BLIND"),
                Placement {
                    refdes: "B1".into(),
                    footprint: "T2".into(),
                    pos: Pt::new(mm(4.0), mm(5.0)),
                    side: Side::Top,
                    pin_nets: BTreeMap::from([
                        ("1".into(), "CURR".into()),
                        ("2".into(), "BLK".into()),
                    ]),
                    ..Default::default()
                },
                place("B2", "PF", 16.0, "CURR"),
                place("C1", "PP", 6.0, "PLANE_ONLY"),
                place("C2", "PP", 14.0, "PLANE_ONLY"),
            ],
            net_classes: BTreeMap::from([(
                "Blind".into(),
                NetClass {
                    name: "Blind".into(),
                    track_width_nm: um(120.0),
                    clearance_nm: um(80.0),
                    via_dia_nm: um(250.0),
                    via_drill_nm: um(100.0),
                    diff_pair_width_nm: None,
                    diff_pair_gap_nm: None,
                    via_layers: Some(("F.Cu".into(), "In2.Cu".into())),
                    max_current_ma: None,
                    max_temp_rise_c: None,
                    voltage_v: None,
                    min_voltage_v: None,
                },
            )]),
            nets: BTreeMap::from([
                (
                    "BLIND".into(),
                    NetDef {
                        class: "Blind".into(),
                        ..Default::default()
                    },
                ),
                (
                    "CURR".into(),
                    NetDef {
                        max_current_ma: Some(500.0),
                        ..Default::default()
                    },
                ),
                (
                    "PLANE_ONLY".into(),
                    NetDef {
                        class: "Blind".into(),
                        max_current_ma: Some(500.0),
                        ..Default::default()
                    },
                ),
            ]),
            rules: DesignRules {
                track_width_nm: um(120.0),
                clearance_nm: um(80.0),
                ..Default::default()
            },
            ..Default::default()
        };
        let board = BoardIr::from_spec(&spec).unwrap();
        let vboard = to_viahop_board(&board, &HashSet::new(), None).unwrap();
        let plan = plan_span_phases(&board, &vboard, None).unwrap();
        assert!(plan.unrestricted.is_empty());
        assert_eq!(plan.groups.len(), 2);
        let blind_grp = plan
            .groups
            .iter()
            .find(|(_, ns)| ns.contains(&"BLIND".into()))
            .unwrap();
        let curr_grp = plan
            .groups
            .iter()
            .find(|(_, ns)| ns.contains(&"CURR".into()))
            .unwrap();
        assert_eq!(blind_grp.0, vec![0, 2]);
        assert!(blind_grp.1.contains(&"PLANE_ONLY".into()));
        assert_eq!(curr_grp.0, vec![0, 2]);
        assert!(!curr_grp.1.contains(&"BLIND".into()));
    }
}
