use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use viahop::Board as ViahopBoard;

use crate::drc_mask::MaskIndex;
use crate::drc_scene::{
    BoardEdgeIndex, KeepoutItem, PadItem, PourItem, collect_keepouts, collect_pads, collect_pours,
    cu_spans_overlap, via_ply_span,
};
use crate::drc_voltage::VoltageCtx;
use crate::geom::{EPS_NM, GridQueryScratch, point_in_polygon, point_to_segment_dist};
use crate::ir::{BoardIr, LayerKind, Nm, PadKind, Pt, ResolvedViaSpan, Via, same_named_net};
use crate::poly_index::indexed_shape_edge_clearance;
use crate::route_diff_geom::{via_clears_track, via_clears_via};
use crate::shapes::ResolvedShape;

pub(crate) struct SpanPhasePlan {
    pub groups: Vec<((usize, usize), Vec<String>)>,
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

pub(crate) fn plan_span_phases(
    board: &BoardIr,
    vboard: &ViahopBoard,
    targets: Option<&HashSet<String>>,
) -> Option<SpanPhasePlan> {
    if !board.has_custom_via_spans() {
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

    let mut restricted_map: BTreeMap<(usize, usize), Vec<String>> = BTreeMap::new();
    let mut unrestricted = Vec::new();
    for net in &vboard.nets {
        if net.ignored || net.pad_ids.len() < 2 {
            continue;
        }
        if targets.is_some_and(|t| !t.contains(&net.name) && !t.contains(&net.class_name)) {
            continue;
        }
        let mut pad_layers = BTreeSet::new();
        for &pid in &net.pad_ids {
            pad_layers.extend(vboard.pads[pid].layer_shapes.iter().map(|&(li, _)| li));
        }
        let comps = span_components(&board.resolved_via_spans_with(&net.name, &cu_layers));
        let assigned = if let (Some(&p_min), Some(&p_max)) = (pad_layers.first(), pad_layers.last())
        {
            if let Some(&(clo, chi)) = comps.iter().find(|&&(lo, hi)| lo <= p_min && p_max <= hi) {
                Some((clo, chi))
            } else if pad_layers.len() == 1 {
                Some((p_min, p_min))
            } else {
                None
            }
        } else {
            None
        };
        if let Some((lo, hi)) = assigned
            && board_sig.iter().any(|&sl| sl < lo || sl > hi)
        {
            restricted_map
                .entry((lo, hi))
                .or_default()
                .push(net.name.clone());
        } else {
            unrestricted.push(net.name.clone());
        }
    }

    if restricted_map.is_empty() {
        return None;
    }
    let mut groups: Vec<((usize, usize), Vec<String>)> = restricted_map.into_iter().collect();
    groups.sort_by_key(|((lo, hi), _)| (hi - lo, *lo, *hi));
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
