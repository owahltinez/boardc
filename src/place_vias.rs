use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet, HashSet, VecDeque};
use std::f64::consts::PI;
use std::time::Instant;

use viahop::analyze_fanout;

use crate::drc_constraints::count_rule_vias;
use crate::drc_layout::keepout_matches_layer;
use crate::drc_scene::{
    BoardEdgeIndex, KeepoutItem, PadItem, collect_keepouts, collect_pads, compute_max_clearance,
    pad_min_dim, via_ply_span,
};
use crate::geom::{
    EPS_NM, GridQueryScratch, SpatialGrid, closest_pt_on_segment, courtyard_world_polygon,
    local_to_board, pad_copper_layers, point_in_polygon,
};
use crate::ir::{
    BBoxNm, BoardIr, LayerKind, Nm, PadDef, PadKind, PadShape, Placement, Pt, ResolvedViaSpan,
    Track, Via, same_named_net,
};
use crate::place::{PowerViaOptions, PowerViaReport, SolvedViaDrop, UnresolvedPowerPad};
use crate::poly_index::{IndexedPour, indexed_shape_edge_clearance};
use crate::route::to_viahop_board;
use crate::route_diff_geom::{via_clears_track, via_clears_via};
use crate::shapes::{PofvFit, ResolvedShape, check_pofv_fit, transform_pad_local_pt};
use crate::spec_validate::validate_via_spans;
use crate::zone_scene::match_pour_specs;
use crate::zones::{ZoneReport, fill_zones};

const PLANE_DROP_BATCH_SIZE: usize = 16;
const TOUCH_TOL_NM: f64 = 1.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum CopperNode {
    Pad(usize),
    Track(usize),
    Via(usize),
    Pour {
        locked: bool,
        pour_idx: usize,
        island_idx: usize,
    },
}

fn pad_shape_on_layer<'a>(
    pad: &'a PadItem,
    cu_layers: &[String],
    layer: &str,
) -> Option<&'a ResolvedShape> {
    if pad.kind == PadKind::Npth {
        return None;
    }
    if pad.layers.iter().any(|l| l == layer) {
        return Some(&pad.shape);
    }
    if pad.kind == PadKind::Tht && cu_layers.iter().any(|l| l == layer) {
        return pad.drill_shape.as_ref();
    }
    None
}

struct SmdTarget {
    pl_idx: usize,
    pad_idx: usize,
    pad_def_idx: usize,
    label: String,
    net: String,
    pad_layer: String,
    center: Pt,
    comp_center: Pt,
    min_dim_nm: Nm,
}

struct IndexedFilledPour {
    net: String,
    layer: String,
    clearance_nm: Option<Nm>,
    remove_islands: bool,
    islands: Vec<IndexedPour>,
}

struct PlaneDropState {
    drops: Vec<SolvedViaDrop>,
    unresolved: Vec<UnresolvedPowerPad>,
    plane_vias_added: usize,
    stubs_added: usize,
    pofv_count: usize,
    pre_via_end: usize,
    pre_track_end: usize,
}

struct BatchSnapshot {
    vias_len: usize,
    tracks_len: usize,
    drops_len: usize,
    unresolved_len: usize,
    plane_vias_added: usize,
    stubs_added: usize,
    pofv_count: usize,
}

fn is_plane_or_inner_layer(board: &BoardIr, layer: &str) -> bool {
    if let Some(ld) = board.layers.iter().find(|l| l.name == layer) {
        return ld.kind == LayerKind::Plane || ld.side.is_none();
    }
    !matches!(layer, "F.Cu" | "B.Cu")
}

fn identify_plane_nets(board: &BoardIr, cfg: &PowerViaOptions) -> BTreeSet<String> {
    let mut nets: BTreeSet<String> = cfg
        .plane_nets
        .iter()
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .collect();
    let cu_layers = board.copper_layer_names();
    let mut pad_layers_by_net: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    for pl in &board.placements {
        if let Some(fp) = board.footprints.get(&pl.footprint) {
            for pad in &fp.pads {
                if pad.kind == PadKind::Smd
                    && let Some(net) = pl.pin_nets.get(&pad.name)
                    && !net.is_empty()
                {
                    let layers = pad_copper_layers(pad, pl.side, &cu_layers);
                    pad_layers_by_net
                        .entry(net.clone())
                        .or_default()
                        .extend(layers);
                }
            }
        }
    }
    for pour in &board.pours {
        if pour.net.is_empty() {
            continue;
        }
        if is_plane_or_inner_layer(board, &pour.layer)
            || pad_layers_by_net
                .get(&pour.net)
                .is_some_and(|ls| ls.iter().any(|l| l != &pour.layer))
        {
            nets.insert(pour.net.clone());
        }
    }
    nets
}

fn via_antipad_radius(
    board: &BoardIr,
    pour_net: &str,
    pour_clr_ov: Option<Nm>,
    pour_layer: &str,
    via: &Via,
) -> Nm {
    let clr = board.pour_pair_clearance(pour_net, pour_clr_ov, &via.net);
    let hole_clr = clr.max(board.rules.effective_hole_clearance_nm());
    let mut radius = (via.diameter / 2 + clr).max(via.drill / 2 + hole_clr);
    if matches!(pour_layer, "F.Cu" | "B.Cu")
        && let Some(m2c) = board.rules.mask_to_copper_nm.filter(|&v| v >= 0)
        && !via.tented
    {
        let mask_dia = via.diameter + 2 * board.rules.mask_expansion_nm;
        if mask_dia > 0 {
            radius = radius.max(mask_dia / 2 + m2c);
        }
    }
    ((radius as f64) / (PI / 32.0).cos()).ceil() as Nm
}

fn stub_cleared_radius(
    board: &BoardIr,
    pour_net: &str,
    pour_clr_ov: Option<Nm>,
    stub: &Track,
) -> Nm {
    let clr = board.pour_pair_clearance(pour_net, pour_clr_ov, &stub.net);
    (((stub.width / 2 + clr) as f64) / (PI / 32.0).cos()).ceil() as Nm
}

fn build_indexed_pours(board: &BoardIr, probe: &BoardIr) -> Vec<IndexedFilledPour> {
    let matched = match_pour_specs(board, &probe.filled_pours);
    probe
        .filled_pours
        .iter()
        .zip(matched)
        .map(|(fp, spec)| IndexedFilledPour {
            net: fp.net.clone(),
            layer: fp.layer.clone(),
            clearance_nm: spec.and_then(|s| s.clearance_nm),
            remove_islands: spec.is_some_and(|s| s.remove_islands),
            islands: fp.polys.iter().map(IndexedPour::new).collect(),
        })
        .collect()
}

fn make_probe_board(board: &BoardIr) -> BoardIr {
    let mut probe = board.clone();
    for p in &mut probe.pours {
        p.remove_islands = false;
    }
    probe.filled_pours.clear();
    probe
}

fn local_pad_bbox(pad: &PadDef) -> BBoxNm {
    match &pad.shape {
        PadShape::Circle { diameter } => BBoxNm::from_pt(Pt::new(0, 0), diameter / 2),
        PadShape::Rect { width, height }
        | PadShape::RoundRect { width, height, .. }
        | PadShape::Oval { width, height } => {
            BBoxNm::new(-width / 2, -height / 2, width / 2, height / 2)
        }
        PadShape::Poly { verts } => BBoxNm::from_pts(verts),
    }
}

fn thermal_grid_world_pts(
    pad: &PadDef,
    pl: &Placement,
    target_net: &str,
    via_dia: Nm,
    via_drill: Nm,
    board: &BoardIr,
    cfg: &PowerViaOptions,
) -> Vec<Pt> {
    let lbb = local_pad_bbox(pad);
    let mut inset = via_dia / 2 + 50_000;
    let mut ux = lbb.width() - 2 * inset;
    let mut uy = lbb.height() - 2 * inset;
    if ux < 0 || uy < 0 {
        inset = via_drill / 2 + board.rules.min_annular_ring_nm;
        ux = lbb.width() - 2 * inset;
        uy = lbb.height() - 2 * inset;
    }
    if ux < 0 || uy < 0 {
        return vec![local_to_board(
            pad.pos, pl.pos.x, pl.pos.y, pl.rot_deg, pl.side,
        )];
    }
    let min_pitch = cfg
        .thermal_pitch_nm
        .max(via_drill + board.rules.hole_to_hole_nm)
        .max(via_dia + 100_000);
    // Prefer spreading thermal vias enough to preserve unbroken webs on opposite-net planes.
    let plane_web_pitch = board
        .pours
        .iter()
        .filter(|p| !same_named_net(&p.net, target_net))
        .map(|p| {
            let clr = board.pour_pair_clearance(&p.net, p.clearance_nm, target_net);
            let hole_clr = clr.max(board.rules.effective_hole_clearance_nm());
            let antipad_r = (via_dia / 2 + clr).max(via_drill / 2 + hole_clr);
            2 * antipad_r + p.min_width_nm * 2 + 40_000
        })
        .max()
        .unwrap_or(0);
    let max_spread = (min_pitch + 200_000).max(plane_web_pitch);
    let nx = (ux / min_pitch) as usize + 1;
    let ny = (uy / min_pitch) as usize + 1;
    let c = lbb.center();
    let sx = if nx > 1 {
        (ux / (nx as Nm - 1)).min(max_spread)
    } else {
        0
    };
    let sy = if ny > 1 {
        (uy / (ny as Nm - 1)).min(max_spread)
    } else {
        0
    };
    let x0 = c.x - sx * (nx as Nm - 1) / 2;
    let y0 = c.y - sy * (ny as Nm - 1) / 2;

    let mut pts = Vec::with_capacity(nx * ny);
    for iy in 0..ny {
        for ix in 0..nx {
            let local_pt = Pt::new(x0 + (ix as Nm) * sx, y0 + (iy as Nm) * sy);
            pts.push(transform_pad_local_pt(local_pt, pad, pl));
        }
    }
    pts
}

fn radial_candidates(
    pad: &PadItem,
    comp_center: Pt,
    via_dia: Nm,
    via_drill: Nm,
    board: &BoardIr,
    max_stub_len: Nm,
) -> Vec<Pt> {
    let out_x = (pad.center.x - comp_center.x) as f64;
    let out_y = (pad.center.y - comp_center.y) as f64;
    let out_len = out_x.hypot(out_y);
    let (ox, oy) = if out_len > 1.0 {
        (out_x / out_len, out_y / out_len)
    } else {
        (1.0, 0.0)
    };

    let mut angles_deg: Vec<f64> = vec![
        0.0, 90.0, 180.0, 270.0, 45.0, 135.0, 225.0, 315.0, 22.5, 67.5, 112.5, 157.5, 202.5, 247.5,
        292.5, 337.5,
    ];
    angles_deg.sort_by(|a, b| {
        let ra = a.to_radians();
        let rb = b.to_radians();
        let da = ra.cos() * ox + ra.sin() * oy;
        let db = rb.cos() * ox + rb.sin() * oy;
        let card_a = (a % 90.0).abs() < 1e-6;
        let card_b = (b % 90.0).abs() < 1e-6;
        card_b
            .cmp(&card_a)
            .then_with(|| db.total_cmp(&da))
            .then_with(|| a.total_cmp(b))
    });

    let half_max = pad.bbox.width().max(pad.bbox.height()) / 2;
    let dam_extra = if pad.mask_sides != 0 {
        let pad_exp = pad
            .mask_margin_nm
            .unwrap_or(board.rules.mask_expansion_nm)
            .max(0);
        let bridge = board
            .rules
            .min_mask_bridge_nm
            .filter(|&v| v >= 0)
            .unwrap_or(0);
        pad_exp + bridge + via_drill / 2 + 10_000
    } else {
        0
    };
    let min_r = (pad.min_dim_nm / 2 + via_dia / 2 + 40_000)
        .max(via_dia / 2 + 80_000)
        .max(pad.min_dim_nm / 2 + dam_extra);
    let max_r = max_stub_len
        .max(half_max + (via_dia / 2 + 100_000).max(dam_extra + 150_000))
        .max(min_r);
    let mut cands = Vec::new();
    let mut r = min_r;
    while r <= max_r {
        for &deg in &angles_deg {
            let rad = deg.to_radians();
            cands.push(Pt::new(
                pad.center.x + (r as f64 * rad.cos()).round() as Nm,
                pad.center.y + (r as f64 * rad.sin()).round() as Nm,
            ));
        }
        r += 150_000;
    }
    cands
}

fn track_bbox(t: &Track) -> BBoxNm {
    BBoxNm::from_pts(&[t.a, t.b]).expand(t.width / 2)
}

fn count_sealed_bga_pads(board: &BoardIr) -> usize {
    let Ok(vb) = to_viahop_board(board, &HashSet::new(), None) else {
        return 0;
    };
    analyze_fanout(&vb)
        .bga_clusters
        .iter()
        .map(|c| c.sealed_pad_ids.len())
        .sum()
}

#[derive(Clone, Copy)]
struct PourBaseline {
    island_count: usize,
    connected_terminals: usize,
    unconnected_terminals: usize,
}

fn pour_baselines(rep: &ZoneReport) -> Vec<PourBaseline> {
    rep.pours
        .iter()
        .map(|p| PourBaseline {
            island_count: p.island_count,
            connected_terminals: p.connected_terminals,
            unconnected_terminals: p.unconnected_terminals,
        })
        .collect()
}

struct PowerViaSolver<'a> {
    board: &'a mut BoardIr,
    probe: BoardIr,
    indexed_pours: Vec<IndexedFilledPour>,
    locked_pours: Vec<IndexedFilledPour>,
    baseline_pours: Vec<PourBaseline>,
    baseline_sealed: usize,
    pads: Vec<PadItem>,
    pad_bboxes: Vec<BBoxNm>,
    pad_grid: SpatialGrid,
    is_dense_pad: Vec<bool>,
    keepouts: Vec<KeepoutItem>,
    keepout_grid: SpatialGrid,
    edge_idx: Option<BoardEdgeIndex>,
    via_grid: SpatialGrid,
    via_bboxes: Vec<BBoxNm>,
    track_grid: SpatialGrid,
    track_bboxes: Vec<BBoxNm>,
    max_clr: Nm,
    dense_bga_zones: Vec<BBoxNm>,
    cu_layers: Vec<String>,
    cfg: &'a PowerViaOptions,
    scratch: GridQueryScratch,
    cands: Vec<usize>,
}

impl<'a> PowerViaSolver<'a> {
    fn candidate_spans_for_target(&self, target: &SmdTarget) -> Vec<Vec<ResolvedViaSpan>> {
        let pad_li = self
            .cu_layers
            .iter()
            .position(|l| l == &target.pad_layer)
            .unwrap_or(0);
        let spans = self
            .board
            .resolved_via_spans_with(&target.net, &self.cu_layers);
        let mut target_pour_lis: Vec<usize> = Vec::new();
        if !self.indexed_pours.is_empty() {
            for p in &self.indexed_pours {
                if p.net == target.net
                    && p.layer != target.pad_layer
                    && let Some(li) = self.cu_layers.iter().position(|l| l == &p.layer)
                    && !target_pour_lis.contains(&li)
                {
                    target_pour_lis.push(li);
                }
            }
        } else {
            for p in &self.board.pours {
                if p.net == target.net
                    && p.layer != target.pad_layer
                    && let Some(li) = self.cu_layers.iter().position(|l| l == &p.layer)
                    && !target_pour_lis.contains(&li)
                {
                    target_pour_lis.push(li);
                }
            }
        }
        let has_net_pours = self.board.pours.iter().any(|p| p.net == target.net);
        let single: Vec<Vec<ResolvedViaSpan>> = spans
            .into_iter()
            .filter(|s| {
                pad_li >= s.lo
                    && pad_li <= s.hi
                    && (!has_net_pours
                        || target_pour_lis.iter().any(|&li| li >= s.lo && li <= s.hi))
            })
            .map(|s| vec![s])
            .collect();
        if !single.is_empty() || !has_net_pours {
            return single;
        }
        let mut chains: Vec<Vec<ResolvedViaSpan>> = Vec::new();
        for pour_li in target_pour_lis {
            if let Some(chain) =
                self.board
                    .select_via_span_chain_with(&target.net, &self.cu_layers, pad_li, pour_li)
                && !chains.contains(&chain)
            {
                chains.push(chain);
            }
        }
        chains
    }

    fn pour_list(&self, locked: bool) -> &[IndexedFilledPour] {
        if locked {
            &self.locked_pours
        } else {
            &self.indexed_pours
        }
    }

    fn node_shape_on_layer(&self, node: CopperNode, layer: &str) -> Option<Cow<'_, ResolvedShape>> {
        match node {
            CopperNode::Pad(pi) => {
                pad_shape_on_layer(&self.pads[pi], &self.cu_layers, layer).map(Cow::Borrowed)
            }
            CopperNode::Track(ti) => {
                let t = &self.board.tracks[ti];
                (t.layer == layer).then_some(Cow::Owned(ResolvedShape::Capsule {
                    a: t.a,
                    b: t.b,
                    radius: t.width / 2,
                }))
            }
            CopperNode::Via(vi) => {
                let v = &self.board.vias[vi];
                v.touches_layer(layer, &self.board.layers)
                    .then_some(Cow::Owned(ResolvedShape::Circle {
                        center: v.pos,
                        radius: v.diameter / 2,
                    }))
            }
            CopperNode::Pour { .. } => None,
        }
    }

    fn nodes_touch(&self, a: CopperNode, b: CopperNode) -> bool {
        let touches_on = |layer: &str| {
            self.node_shape_on_layer(a, layer)
                .zip(self.node_shape_on_layer(b, layer))
                .is_some_and(|(sa, sb)| sa.dist_to_shape(&sb) <= TOUCH_TOL_NM)
        };
        match (a, b) {
            (CopperNode::Track(ti), _) | (_, CopperNode::Track(ti)) => {
                touches_on(&self.board.tracks[ti].layer)
            }
            _ => self.cu_layers.iter().any(|l| touches_on(l)),
        }
    }

    fn shape_cleared_by_pending(
        &self,
        pour: &IndexedFilledPour,
        shape: &ResolvedShape,
        margin_nm: Nm,
        tol_nm: f64,
        batch_start: (usize, usize),
    ) -> bool {
        let (batch_via_start, batch_track_start) = batch_start;
        let limit = margin_nm as f64 + tol_nm;
        for v in &self.board.vias[batch_via_start..] {
            if !same_named_net(&pour.net, &v.net)
                && v.touches_layer(&pour.layer, &self.board.layers)
            {
                let r_anti =
                    via_antipad_radius(self.board, &pour.net, pour.clearance_nm, &pour.layer, v);
                if shape.dist_to_circle(v.pos, r_anti) < limit {
                    return false;
                }
            }
        }
        for st in &self.board.tracks[batch_track_start..] {
            if st.layer == pour.layer && !same_named_net(&pour.net, &st.net) {
                let r_stub = stub_cleared_radius(self.board, &pour.net, pour.clearance_nm, st);
                if shape.dist_to_capsule(st.a, st.b, r_stub) < limit {
                    return false;
                }
            }
        }
        true
    }

    fn point_cleared_by_pending(
        &self,
        pour: &IndexedFilledPour,
        pt: Pt,
        margin_nm: Nm,
        batch_start: (usize, usize),
    ) -> bool {
        self.shape_cleared_by_pending(
            pour,
            &ResolvedShape::Circle {
                center: pt,
                radius: 0,
            },
            margin_nm,
            -EPS_NM,
            batch_start,
        )
    }

    fn shape_touches_island(
        &self,
        pour: &IndexedFilledPour,
        ip: &IndexedPour,
        shape: &ResolvedShape,
        seg: Option<(Pt, Pt)>,
        batch_start: (usize, usize),
    ) -> bool {
        if ip.dist_to_shape_bounded(shape, 2) > TOUCH_TOL_NM {
            return false;
        }
        if self.shape_cleared_by_pending(pour, shape, 0, EPS_NM, batch_start) {
            return true;
        }
        let pt_ok = |pt: Pt| -> bool {
            let ps = ResolvedShape::Circle {
                center: pt,
                radius: 0,
            };
            ip.dist_to_shape_bounded(&ps, 2) <= TOUCH_TOL_NM
                && self.point_cleared_by_pending(pour, pt, 0, batch_start)
        };
        let center = shape.center();
        if pt_ok(center) {
            return true;
        }
        if let Some((a, b)) = seg {
            let mut ts = vec![0.0, 1.0];
            ip.collect_segment_boundary_ts(a, b, &mut ts);
            ts.sort_by(f64::total_cmp);
            let mut samples = Vec::with_capacity(ts.len() * 2);
            for &t in &ts {
                samples.push(t);
            }
            for w in ts.windows(2) {
                if w[1] - w[0] > 1e-9 {
                    samples.push(0.5 * (w[0] + w[1]));
                }
            }
            let r = match *shape {
                ResolvedShape::Capsule { radius, .. } => radius,
                _ => 0,
            };
            let (dx, dy) = ((b.x - a.x) as f64, (b.y - a.y) as f64);
            let len = dx.hypot(dy);
            let (nx, ny) = if len > 0.0 {
                (-dy / len, dx / len)
            } else {
                (0.0, 1.0)
            };
            for t in samples {
                let pt = Pt::new(
                    a.x + ((b.x - a.x) as f64 * t).round() as Nm,
                    a.y + ((b.y - a.y) as f64 * t).round() as Nm,
                );
                if pt_ok(pt) {
                    return true;
                }
                if r > 0 {
                    for frac in [0.5, 1.0] {
                        let ox = (nx * r as f64 * frac).round() as Nm;
                        let oy = (ny * r as f64 * frac).round() as Nm;
                        if pt_ok(Pt::new(pt.x + ox, pt.y + oy))
                            || pt_ok(Pt::new(pt.x - ox, pt.y - oy))
                        {
                            return true;
                        }
                    }
                }
            }
        }
        let sb = shape.bbox().expand(2);
        for iy in 0..=4 {
            let y = sb.min_y + (sb.height() * iy) / 4;
            for ix in 0..=4 {
                let pt = Pt::new(sb.min_x + (sb.width() * ix) / 4, y);
                if shape.dist_to_point(pt) <= TOUCH_TOL_NM && pt_ok(pt) {
                    return true;
                }
            }
        }
        for ring in
            std::iter::once(&ip.outer).chain(ip.holes.iter().filter(|h| h.bbox.intersects(sb)))
        {
            if !ring.bbox.intersects(sb) || ring.pts.len() < 2 {
                continue;
            }
            for i in 0..ring.pts.len() {
                let e0 = ring.pts[i];
                let e1 = ring.pts[(i + 1) % ring.pts.len()];
                if e0.x.max(e1.x) < sb.min_x
                    || e0.x.min(e1.x) > sb.max_x
                    || e0.y.max(e1.y) < sb.min_y
                    || e0.y.min(e1.y) > sb.max_y
                {
                    continue;
                }
                for pt in [e0, e0.midpoint(e1), closest_pt_on_segment(center, e0, e1)] {
                    if shape.dist_to_point(pt) <= TOUCH_TOL_NM
                        && self.point_cleared_by_pending(pour, pt, 0, batch_start)
                    {
                        return true;
                    }
                }
            }
        }
        false
    }

    #[allow(clippy::too_many_arguments)]
    fn island_has_locked_terminal(
        &self,
        pour: &IndexedFilledPour,
        ip: &IndexedPour,
        net: &str,
        copper_end: (usize, usize),
        batch_start: (usize, usize),
        scratch: &mut GridQueryScratch,
        cands: &mut Vec<usize>,
    ) -> bool {
        let (via_end, track_end) = copper_end;
        let q = ip.outer.bbox.expand(2);

        self.via_grid.query_with(q, scratch, cands);
        for &vi in cands.iter() {
            if vi >= via_end || !self.via_bboxes[vi].intersects(q) {
                continue;
            }
            let v = &self.board.vias[vi];
            if v.locked
                && same_named_net(&v.net, net)
                && v.touches_layer(&pour.layer, &self.board.layers)
                && self.shape_touches_island(
                    pour,
                    ip,
                    &ResolvedShape::Circle {
                        center: v.pos,
                        radius: v.diameter / 2,
                    },
                    None,
                    batch_start,
                )
            {
                return true;
            }
        }

        self.track_grid.query_with(q, scratch, cands);
        for &ti in cands.iter() {
            if ti >= track_end || !self.track_bboxes[ti].intersects(q) {
                continue;
            }
            let t = &self.board.tracks[ti];
            if t.locked
                && t.layer == pour.layer
                && same_named_net(&t.net, net)
                && self.shape_touches_island(
                    pour,
                    ip,
                    &ResolvedShape::Capsule {
                        a: t.a,
                        b: t.b,
                        radius: t.width / 2,
                    },
                    Some((t.a, t.b)),
                    batch_start,
                )
            {
                return true;
            }
        }

        self.pad_grid.query_with(q, scratch, cands);
        for &pi in cands.iter() {
            if !self.pad_bboxes[pi].intersects(q) {
                continue;
            }
            let pad = &self.pads[pi];
            if pad.kind != PadKind::Npth
                && same_named_net(&pad.net, net)
                && pad.layers.iter().any(|l| l == &pour.layer)
                && self.shape_touches_island(pour, ip, &pad.shape, None, batch_start)
            {
                return true;
            }
        }
        false
    }

    fn copper_reaches_target_plane(
        &self,
        start: CopperNode,
        net: &str,
        target_layer: &str,
        copper_end: (usize, usize),
        batch_start: (usize, usize),
        require_other_layer: bool,
    ) -> bool {
        let (via_end, track_end) = copper_end;
        let (mut has_any_pour, mut has_dest_plane, mut has_other_layer) = (false, false, false);
        for p in self.indexed_pours.iter().chain(&self.locked_pours) {
            if !same_named_net(&p.net, net) {
                continue;
            }
            has_any_pour = true;
            if p.layer != target_layer {
                has_other_layer = true;
            }
            if (!require_other_layer || p.layer != target_layer)
                && is_plane_or_inner_layer(self.board, &p.layer)
            {
                has_dest_plane = true;
            }
        }
        let is_dest_pour = |layer: &str| -> bool {
            if require_other_layer && layer == target_layer {
                return false;
            }
            if has_dest_plane {
                is_plane_or_inner_layer(self.board, layer)
            } else {
                layer != target_layer || !has_other_layer
            }
        };

        let mut scratch = GridQueryScratch::default();
        let mut cands = Vec::new();
        let mut seen: HashSet<CopperNode> = HashSet::new();
        let mut queue: VecDeque<CopperNode> = VecDeque::new();
        seen.insert(start);
        queue.push_back(start);

        while let Some(node) = queue.pop_front() {
            if !has_any_pour {
                match node {
                    CopperNode::Via(vi) => {
                        let span =
                            via_ply_span(&self.board.vias[vi], &self.cu_layers, &self.board.layers);
                        if span.1 > span.0 {
                            return true;
                        }
                    }
                    CopperNode::Pad(pi) => {
                        let pad = &self.pads[pi];
                        if pad.kind == PadKind::Tht
                            && self.cu_layers.iter().any(|l| {
                                l != target_layer
                                    && pad_shape_on_layer(pad, &self.cu_layers, l).is_some()
                            })
                        {
                            return true;
                        }
                    }
                    CopperNode::Track(_) | CopperNode::Pour { .. } => {}
                }
            } else if !matches!(node, CopperNode::Pour { .. }) {
                let seg = match node {
                    CopperNode::Track(ti) => {
                        let t = &self.board.tracks[ti];
                        Some((t.a, t.b))
                    }
                    _ => None,
                };
                for locked in [false, true] {
                    for (pour_idx, pour) in self.pour_list(locked).iter().enumerate() {
                        if !same_named_net(&pour.net, net) {
                            continue;
                        }
                        let Some(shape) = self.node_shape_on_layer(node, &pour.layer) else {
                            continue;
                        };
                        let is_pour_terminal = !matches!(
                            node,
                            CopperNode::Pad(pi) if !self.pads[pi].layers.iter().any(|l| l == &pour.layer)
                        );
                        let dest = is_dest_pour(&pour.layer);
                        for (island_idx, ip) in pour.islands.iter().enumerate() {
                            let next = CopperNode::Pour {
                                locked,
                                pour_idx,
                                island_idx,
                            };
                            if !dest && seen.contains(&next) {
                                continue;
                            }
                            if !self.shape_touches_island(pour, ip, &shape, seg, batch_start) {
                                continue;
                            }
                            if !is_pour_terminal
                                && pour.remove_islands
                                && !self.island_has_locked_terminal(
                                    pour,
                                    ip,
                                    net,
                                    copper_end,
                                    batch_start,
                                    &mut scratch,
                                    &mut cands,
                                )
                            {
                                continue;
                            }
                            if dest {
                                return true;
                            }
                            seen.insert(next);
                            queue.push_back(next);
                        }
                    }
                }
            }

            let node_bbox = match node {
                CopperNode::Pad(pi) => self.pad_bboxes[pi],
                CopperNode::Track(ti) => self.track_bboxes[ti],
                CopperNode::Via(vi) => self.via_bboxes[vi],
                CopperNode::Pour {
                    locked,
                    pour_idx,
                    island_idx,
                } => {
                    self.pour_list(locked)[pour_idx].islands[island_idx]
                        .outer
                        .bbox
                }
            };
            let q = node_bbox.expand(2);
            let touches_next = |next: CopperNode| -> bool {
                match node {
                    CopperNode::Pour {
                        locked,
                        pour_idx,
                        island_idx,
                    } => {
                        let pour = &self.pour_list(locked)[pour_idx];
                        let ip = &pour.islands[island_idx];
                        let seg = match next {
                            CopperNode::Track(ti) => {
                                let t = &self.board.tracks[ti];
                                Some((t.a, t.b))
                            }
                            _ => None,
                        };
                        self.node_shape_on_layer(next, &pour.layer)
                            .is_some_and(|s| {
                                self.shape_touches_island(pour, ip, &s, seg, batch_start)
                            })
                    }
                    _ => self.nodes_touch(node, next),
                }
            };

            self.via_grid.query_with(q, &mut scratch, &mut cands);
            for &vi in &cands {
                let next = CopperNode::Via(vi);
                if vi >= via_end || seen.contains(&next) || !self.via_bboxes[vi].intersects(q) {
                    continue;
                }
                let v = &self.board.vias[vi];
                if v.locked && same_named_net(&v.net, net) && touches_next(next) {
                    seen.insert(next);
                    queue.push_back(next);
                }
            }

            self.track_grid.query_with(q, &mut scratch, &mut cands);
            for &ti in &cands {
                let next = CopperNode::Track(ti);
                if ti >= track_end || seen.contains(&next) || !self.track_bboxes[ti].intersects(q) {
                    continue;
                }
                let t = &self.board.tracks[ti];
                if t.locked && same_named_net(&t.net, net) && touches_next(next) {
                    seen.insert(next);
                    queue.push_back(next);
                }
            }

            self.pad_grid.query_with(q, &mut scratch, &mut cands);
            for &pi in &cands {
                let next = CopperNode::Pad(pi);
                if seen.contains(&next) || !self.pad_bboxes[pi].intersects(q) {
                    continue;
                }
                let pad = &self.pads[pi];
                if pad.kind != PadKind::Npth && same_named_net(&pad.net, net) && touches_next(next)
                {
                    seen.insert(next);
                    queue.push_back(next);
                }
            }
        }
        false
    }

    fn pad_already_has_via(
        &self,
        target: &SmdTarget,
        copper_end: (usize, usize),
        batch_start: (usize, usize),
    ) -> bool {
        if target.net.is_empty() || self.pads[target.pad_idx].kind == PadKind::Npth {
            return false;
        }
        self.copper_reaches_target_plane(
            CopperNode::Pad(target.pad_idx),
            &target.net,
            &target.pad_layer,
            copper_end,
            batch_start,
            false,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn point_inside_target_plane(
        &self,
        net: &str,
        pad_layer: &str,
        chain: &[ResolvedViaSpan],
        pos: Pt,
        via_dia: Nm,
        batch_via_start: usize,
        batch_track_start: usize,
    ) -> bool {
        let mut has_target_pour = false;
        let req_dist_nm = via_dia / 2 + self.cfg.plane_edge_margin_nm;
        let req_dist = req_dist_nm as f64 - EPS_NM;
        for pour in &self.indexed_pours {
            if pour.net != net || pour.layer == pad_layer {
                continue;
            }
            has_target_pour = true;
            let in_span = self
                .cu_layers
                .iter()
                .position(|l| l == &pour.layer)
                .is_some_and(|li| chain.iter().any(|s| li >= s.lo && li <= s.hi));
            if !in_span {
                continue;
            }
            if pour.islands.iter().any(|ip| {
                ip.contains_pt(pos) && ip.min_dist_to_boundary_bounded(pos, req_dist_nm) >= req_dist
            }) && self.point_cleared_by_pending(
                pour,
                pos,
                req_dist_nm,
                (batch_via_start, batch_track_start),
            ) {
                return true;
            }
        }
        if !has_target_pour {
            // Only allow free placement if the board defines no pours at all for this explicit plane net.
            return !self.board.pours.iter().any(|p| p.net == net);
        }
        false
    }

    fn via_clears_board_and_objects(
        &mut self,
        net: &str,
        span: &ResolvedViaSpan,
        pos: Pt,
        dia: Nm,
        drill: Nm,
        ignore_pad_idx: Option<usize>,
    ) -> bool {
        if let Some(ref edge) = self.edge_idx {
            let vs = ResolvedShape::Circle {
                center: pos,
                radius: dia / 2,
            };
            let (d, off) = indexed_shape_edge_clearance(
                &vs,
                &edge.outline,
                &edge.cutouts,
                self.board.rules.edge_clearance_nm,
            );
            if off || d < self.board.rules.edge_clearance_nm as f64 - EPS_NM {
                return false;
            }
        }

        let hole_clr = self.board.rules.effective_hole_clearance_nm();
        let span_layers = &self.cu_layers[span.lo..=span.hi];
        let span_ply = (span.lo, span.hi);
        let n_cu = self.cu_layers.len();
        let r_max = (dia / 2).max(drill / 2);
        let via_bb = BBoxNm::from_pt(pos, r_max);
        let q_bb = via_bb.expand(self.max_clr);

        self.keepout_grid
            .query_with(via_bb, &mut self.scratch, &mut self.cands);
        for &ki in &self.cands {
            let ko = &self.keepouts[ki];
            if ko.kind.blocks_vias()
                && via_bb.intersects(ko.bbox)
                && (ko.layers.is_empty()
                    || ko
                        .layers
                        .iter()
                        .any(|l| l == "*.Cu" || span_layers.iter().any(|cl| cl == l)))
                && (point_in_polygon(pos, &ko.poly)
                    || ko.shape.dist_to_circle(pos, dia / 2) < -EPS_NM)
            {
                return false;
            }
        }

        self.pad_grid
            .query_with(q_bb, &mut self.scratch, &mut self.cands);
        for &pi in &self.cands {
            if !q_bb.intersects(self.pad_bboxes[pi]) {
                continue;
            }
            let pad = &self.pads[pi];
            if let Some(ds) = &pad.drill_shape
                && ds.dist_to_circle(pos, drill / 2)
                    < self.board.rules.hole_to_hole_nm as f64 - EPS_NM
            {
                return false;
            }
            if pad.kind == PadKind::Npth {
                if let Some(ds) = &pad.drill_shape {
                    let req = self.board.pair_clearance(net, "", None).max(hole_clr);
                    if ds.dist_to_circle(pos, dia / 2) < req as f64 - EPS_NM {
                        return false;
                    }
                }
                continue;
            }
            if Some(pi) == ignore_pad_idx {
                continue;
            }
            if same_named_net(net, &pad.net) {
                if !pad.allows_same_net_via(span_layers, pos, dia, drill, true, &self.board.rules) {
                    return false;
                }
                continue;
            }
            let shares_layer = pad
                .layers
                .iter()
                .any(|l| span_layers.iter().any(|cl| cl == l));
            if shares_layer {
                let rule_ov = (pad.kind == PadKind::Smd)
                    .then_some(self.board.rules.via_to_smd_nm)
                    .flatten();
                let req = self.board.pair_clearance(net, &pad.net, rule_ov);
                if pad.shape.dist_to_circle(pos, dia / 2) < req as f64 - EPS_NM {
                    return false;
                }
                let drill_req = self.board.pair_clearance(net, &pad.net, None).max(hole_clr);
                if pad.shape.dist_to_circle(pos, drill / 2) < drill_req as f64 - EPS_NM {
                    return false;
                }
            }
            if let Some(ds) = &pad.drill_shape {
                let req = self.board.pair_clearance(net, &pad.net, None).max(hole_clr);
                if ds.dist_to_circle(pos, dia / 2) < req as f64 - EPS_NM {
                    return false;
                }
            }
        }

        self.via_grid
            .query_with(q_bb, &mut self.scratch, &mut self.cands);
        for &vi in &self.cands {
            if !q_bb.intersects(self.via_bboxes[vi]) {
                continue;
            }
            let other = &self.board.vias[vi];
            let other_ply = via_ply_span(other, &self.cu_layers, &self.board.layers);
            if !via_clears_via(
                self.board,
                None,
                (net, pos, dia, drill, span_ply, true),
                (
                    &other.net,
                    other.pos,
                    other.diameter,
                    other.drill,
                    other_ply,
                    other.tented,
                ),
                (self.board.rules.hole_to_hole_nm, hole_clr, n_cu),
            ) {
                return false;
            }
        }

        self.track_grid
            .query_with(q_bb, &mut self.scratch, &mut self.cands);
        for &ti in &self.cands {
            if !q_bb.intersects(self.track_bboxes[ti]) {
                continue;
            }
            let t = &self.board.tracks[ti];
            if same_named_net(net, &t.net) || !span_layers.iter().any(|cl| cl == &t.layer) {
                continue;
            }
            if !via_clears_track(
                self.board,
                None,
                &t.layer,
                (net, pos, dia, drill, true),
                (&t.net, t.a, t.b, t.width),
                hole_clr,
            ) {
                return false;
            }
        }

        true
    }

    fn stub_clears_board_and_objects(
        &mut self,
        net: &str,
        layer: &str,
        a: Pt,
        b: Pt,
        width: Nm,
    ) -> bool {
        let seg = ResolvedShape::Capsule {
            a,
            b,
            radius: width / 2,
        };
        let seg_bb = seg.bbox();
        if let Some(ref edge) = self.edge_idx {
            let (d, off) = indexed_shape_edge_clearance(
                &seg,
                &edge.outline,
                &edge.cutouts,
                self.board.rules.edge_clearance_nm,
            );
            if off || d < self.board.rules.edge_clearance_nm as f64 - EPS_NM {
                return false;
            }
        }
        let hole_clr = self.board.rules.effective_hole_clearance_nm();
        let q_bb = seg_bb.expand(self.max_clr);

        self.keepout_grid
            .query_with(seg_bb, &mut self.scratch, &mut self.cands);
        for &ki in &self.cands {
            let ko = &self.keepouts[ki];
            if ko.kind.blocks_tracks()
                && seg_bb.intersects(ko.bbox)
                && keepout_matches_layer(&ko.layers, layer)
                && (point_in_polygon(a, &ko.poly)
                    || point_in_polygon(b, &ko.poly)
                    || seg.dist_to_shape(&ko.shape) < -EPS_NM)
            {
                return false;
            }
        }

        self.pad_grid
            .query_with(q_bb, &mut self.scratch, &mut self.cands);
        for &pi in &self.cands {
            if !q_bb.intersects(self.pad_bboxes[pi]) {
                continue;
            }
            let pad = &self.pads[pi];
            if pad.kind == PadKind::Npth {
                if let Some(ds) = &pad.drill_shape {
                    let req = self.board.pair_clearance(net, "", None).max(hole_clr);
                    if seg.dist_to_shape(ds) < req as f64 - EPS_NM {
                        return false;
                    }
                }
                continue;
            }
            if same_named_net(net, &pad.net) {
                continue;
            }
            if let Some(ds) = &pad.drill_shape {
                let req = self.board.pair_clearance(net, &pad.net, None).max(hole_clr);
                if seg.dist_to_shape(ds) < req as f64 - EPS_NM {
                    return false;
                }
            }
            if pad.layers.iter().any(|l| l == layer) {
                let req = self.board.pair_clearance(net, &pad.net, None);
                if pad.shape.dist_to_capsule(a, b, width / 2) < req as f64 - EPS_NM {
                    return false;
                }
            }
        }

        self.via_grid
            .query_with(q_bb, &mut self.scratch, &mut self.cands);
        for &vi in &self.cands {
            if !q_bb.intersects(self.via_bboxes[vi]) {
                continue;
            }
            let v = &self.board.vias[vi];
            if same_named_net(net, &v.net) || !v.touches_layer(layer, &self.board.layers) {
                continue;
            }
            let req = self
                .board
                .pair_clearance(net, &v.net, self.board.rules.via_to_track_nm);
            if seg.dist_to_circle(v.pos, v.diameter / 2) < req as f64 - EPS_NM {
                return false;
            }
        }

        self.track_grid
            .query_with(q_bb, &mut self.scratch, &mut self.cands);
        for &ti in &self.cands {
            if !q_bb.intersects(self.track_bboxes[ti]) {
                continue;
            }
            let t = &self.board.tracks[ti];
            if t.layer != layer || same_named_net(net, &t.net) {
                continue;
            }
            let req = self.board.pair_clearance(net, &t.net, None);
            let ts = ResolvedShape::Capsule {
                a: t.a,
                b: t.b,
                radius: t.width / 2,
            };
            if seg.dist_to_shape(&ts) < req as f64 - EPS_NM {
                return false;
            }
        }
        true
    }

    fn local_pad_has_escape(
        &self,
        sig_pad: &PadItem,
        nearby_pads: &[(usize, Nm)],
        extra_via: Option<(Pt, Nm)>,
        extra_stub: Option<(Pt, Pt, Nm)>,
    ) -> bool {
        let w = self.board.net_track_width(&sig_pad.net);
        let clr = self.board.pair_clearance(&sig_pad.net, "", None);
        let reach = 1_500_000.0;
        for k in 0..8 {
            let ang = (k as f64) * std::f64::consts::FRAC_PI_4;
            let end = Pt::new(
                sig_pad.center.x + (reach * ang.cos()).round() as Nm,
                sig_pad.center.y + (reach * ang.sin()).round() as Nm,
            );
            let ray = ResolvedShape::Capsule {
                a: sig_pad.center,
                b: end,
                radius: w / 2,
            };
            let ray_bb = ray.bbox();
            let mut blocked = false;
            for &(other_idx, req) in nearby_pads {
                let other = &self.pads[other_idx];
                if ray_bb.expand(req).intersects(other.bbox)
                    && other.shape.dist_to_capsule(sig_pad.center, end, w / 2) < req as f64 - EPS_NM
                {
                    blocked = true;
                    break;
                }
            }
            if !blocked
                && let Some((vp, vd)) = extra_via
                && ray.dist_to_circle(vp, vd / 2) < clr as f64 - EPS_NM
            {
                blocked = true;
            }
            if !blocked
                && let Some((sa, sb, sw)) = extra_stub
                && ray.dist_to_capsule(sa, sb, sw / 2) < clr as f64 - EPS_NM
            {
                blocked = true;
            }
            if !blocked {
                return true;
            }
        }
        false
    }

    fn seals_adjacent_dense_pad(
        &mut self,
        source_net: &str,
        layer: &str,
        via_pos: Pt,
        via_dia: Nm,
        stub: Option<(Pt, Pt, Nm)>,
    ) -> bool {
        let q = BBoxNm::from_pt(via_pos, 1_500_000);
        self.pad_grid
            .query_with(q, &mut self.scratch, &mut self.cands);
        let dense_cands: Vec<usize> = self
            .cands
            .iter()
            .copied()
            .filter(|&pi| {
                if !self.is_dense_pad[pi] {
                    return false;
                }
                let p = &self.pads[pi];
                p.kind == PadKind::Smd
                    && !p.net.is_empty()
                    && !same_named_net(source_net, &p.net)
                    && p.layers.iter().any(|l| l == layer)
                    && p.center.dist(via_pos) <= 1_500_000.0
            })
            .collect();
        for pi in dense_cands {
            let p = &self.pads[pi];
            let w = self.board.net_track_width(&p.net);
            let nq = BBoxNm::from_pt(p.center, 1_500_000 + w / 2 + self.max_clr);
            self.pad_grid
                .query_with(nq, &mut self.scratch, &mut self.cands);
            let nearby_pads: Vec<(usize, Nm)> = self
                .cands
                .iter()
                .copied()
                .filter(|&oi| {
                    let other = &self.pads[oi];
                    oi != pi
                        && !same_named_net(&p.net, &other.net)
                        && other.layers.iter().any(|l| l == layer)
                })
                .map(|oi| {
                    (
                        oi,
                        self.board.pair_clearance(&p.net, &self.pads[oi].net, None),
                    )
                })
                .collect();
            let before = self.local_pad_has_escape(p, &nearby_pads, None, None);
            if before && !self.local_pad_has_escape(p, &nearby_pads, Some((via_pos, via_dia)), stub)
            {
                return true;
            }
        }
        false
    }

    fn rebuild_via_grid(&mut self) {
        self.via_grid = SpatialGrid::new_dynamic(2_000_000);
        for (vi, &bb) in self.via_bboxes.iter().enumerate() {
            self.via_grid.insert(vi, bb);
        }
    }

    fn rebuild_track_grid(&mut self) {
        self.track_grid = SpatialGrid::new_dynamic(2_000_000);
        for (ti, &bb) in self.track_bboxes.iter().enumerate() {
            self.track_grid.insert(ti, bb);
        }
    }

    fn verify_and_commit_probe(
        &mut self,
        prev_vias_len: usize,
        prev_tracks_len: usize,
        check_seal: bool,
    ) -> bool {
        let touches_bga = check_seal
            && !self.dense_bga_zones.is_empty()
            && self.via_bboxes[prev_vias_len..]
                .iter()
                .chain(&self.track_bboxes[prev_tracks_len..])
                .any(|bb| self.dense_bga_zones.iter().any(|z| z.intersects(*bb)));
        if touches_bga && count_sealed_bga_pads(self.board) > self.baseline_sealed {
            return false;
        }
        if !self.board.pours.is_empty() {
            let added_vias = &self.board.vias[prev_vias_len..];
            let added_tracks = &self.board.tracks[prev_tracks_len..];
            let mut next_probe = self.probe.clone();
            next_probe.vias.extend(added_vias.iter().cloned());
            next_probe.tracks.extend(added_tracks.iter().cloned());
            let zone_rep = fill_zones(&mut next_probe);
            for (cur, base) in zone_rep.pours.iter().zip(&self.baseline_pours) {
                if cur.island_count > base.island_count
                    || (cur.island_count == 0 && base.island_count > 0)
                {
                    return false;
                }
                let has_other_net = added_vias.iter().any(|v| {
                    !same_named_net(&v.net, &cur.net)
                        && v.touches_layer(&cur.layer, &self.board.layers)
                }) || added_tracks
                    .iter()
                    .any(|t| !same_named_net(&t.net, &cur.net) && t.layer == cur.layer);
                if has_other_net
                    && (cur.unconnected_terminals > base.unconnected_terminals
                        || cur.connected_terminals < base.connected_terminals)
                {
                    return false;
                }
            }
            for (base, cur) in self.baseline_pours.iter_mut().zip(&zone_rep.pours) {
                base.island_count = base.island_count.min(cur.island_count);
                base.connected_terminals = cur.connected_terminals;
                base.unconnected_terminals = cur.unconnected_terminals;
            }
            self.indexed_pours = build_indexed_pours(self.board, &next_probe);
            next_probe.filled_pours.clear();
            self.probe = next_probe;
        }
        true
    }

    fn try_commit_vias(&mut self, vias: Vec<Via>, stub: Option<Track>, check_seal: bool) -> bool {
        let prev_vias = self.board.vias.len();
        let prev_tracks = self.board.tracks.len();
        for via in vias {
            let vbb = BBoxNm::from_pt(via.pos, via.diameter / 2);
            self.board.vias.push(via);
            self.via_bboxes.push(vbb);
        }
        if let Some(st) = stub {
            let tbb = track_bbox(&st);
            self.board.tracks.push(st);
            self.track_bboxes.push(tbb);
        }
        if !self.verify_and_commit_probe(prev_vias, prev_tracks, check_seal) {
            self.board.vias.truncate(prev_vias);
            self.via_bboxes.truncate(prev_vias);
            self.board.tracks.truncate(prev_tracks);
            self.track_bboxes.truncate(prev_tracks);
            return false;
        }
        for vi in prev_vias..self.board.vias.len() {
            self.via_grid.insert(vi, self.via_bboxes[vi]);
        }
        if self.board.tracks.len() > prev_tracks {
            self.track_grid
                .insert(prev_tracks, self.track_bboxes[prev_tracks]);
        }
        true
    }

    fn pofv_candidate_ok(
        &mut self,
        target: &SmdTarget,
        chain: &[ResolvedViaSpan],
        max_dia: Nm,
        batch_via_start: usize,
        batch_track_start: usize,
        allow_nsmd_warning: bool,
    ) -> bool {
        let pad = &self.pads[target.pad_idx];
        let pad_li = self.cu_layers.iter().position(|l| l == &target.pad_layer);
        let eff_margin =
            pad.effective_nsmd_margin(&target.pad_layer, self.board.rules.mask_expansion_nm);
        let fits_pad = chain
            .iter()
            .filter(|s| pad_li.is_none_or(|li| li >= s.lo && li <= s.hi))
            .all(|s| {
                match check_pofv_fit(
                    &pad.shape,
                    target.center,
                    s.via_dia_nm,
                    s.via_drill_nm,
                    eff_margin,
                ) {
                    PofvFit::Contained => true,
                    PofvFit::NsmdOverhang {
                        breaches_mask: false,
                        ..
                    } => allow_nsmd_warning,
                    _ => false,
                }
            });
        fits_pad
            && self.point_inside_target_plane(
                &target.net,
                &target.pad_layer,
                chain,
                target.center,
                max_dia,
                batch_via_start,
                batch_track_start,
            )
            && chain.iter().all(|s| {
                self.via_clears_board_and_objects(
                    &target.net,
                    s,
                    target.center,
                    s.via_dia_nm,
                    s.via_drill_nm,
                    Some(target.pad_idx),
                )
            })
            && !self.seals_adjacent_dense_pad(
                &target.net,
                &target.pad_layer,
                target.center,
                max_dia,
                None,
            )
    }

    fn radial_candidate_ok(
        &mut self,
        target: &SmdTarget,
        chain: &[ResolvedViaSpan],
        cand: Pt,
        (max_dia, stub_w): (Nm, Nm),
        batch_start: (usize, usize),
    ) -> bool {
        let (batch_via_start, batch_track_start) = batch_start;
        let pad = &self.pads[target.pad_idx];
        let pad_li = self.cu_layers.iter().position(|l| l == &target.pad_layer);
        let clears_pad_dam = chain
            .iter()
            .filter(|s| pad_li.is_none_or(|li| li >= s.lo && li <= s.hi))
            .all(|s| {
                pad.external_smd_mask_dam(
                    &target.pad_layer,
                    cand,
                    s.via_dia_nm,
                    s.via_drill_nm,
                    true,
                    &self.board.rules,
                )
                .is_none()
            });
        pad.shape.dist_to_circle(cand, max_dia / 2) >= 10_000.0
            && clears_pad_dam
            && self.point_inside_target_plane(
                &target.net,
                &target.pad_layer,
                chain,
                cand,
                max_dia,
                batch_via_start,
                batch_track_start,
            )
            && chain.iter().all(|s| {
                self.via_clears_board_and_objects(
                    &target.net,
                    s,
                    cand,
                    s.via_dia_nm,
                    s.via_drill_nm,
                    Some(target.pad_idx),
                )
            })
            && self.stub_clears_board_and_objects(
                &target.net,
                &target.pad_layer,
                target.center,
                cand,
                stub_w,
            )
            && !self.seals_adjacent_dense_pad(
                &target.net,
                &target.pad_layer,
                cand,
                max_dia,
                Some((target.center, cand, stub_w)),
            )
    }

    fn make_via(net: &str, pos: Pt, diameter: Nm, drill: Nm, layers: (String, String)) -> Via {
        Via {
            net: net.to_string(),
            pos,
            diameter,
            drill,
            layers,
            locked: true,
            tented: true,
        }
    }

    fn make_stub(net: &str, layer: &str, a: Pt, b: Pt, width: Nm) -> Track {
        Track {
            net: net.to_string(),
            layer: layer.to_string(),
            a,
            b,
            width,
            locked: true,
        }
    }

    fn chain_vias(net: &str, pos: Pt, chain: &[ResolvedViaSpan]) -> Vec<Via> {
        chain
            .iter()
            .map(|s| Self::make_via(net, pos, s.via_dia_nm, s.via_drill_nm, s.layers.clone()))
            .collect()
    }

    fn chain_layers(chain: &[ResolvedViaSpan]) -> Option<(String, String)> {
        let first = chain.iter().min_by_key(|s| s.lo)?;
        let last = chain.iter().max_by_key(|s| s.hi)?;
        Some((first.layers.0.clone(), last.layers.1.clone()))
    }

    fn try_commit_radial_via(
        &mut self,
        target: &SmdTarget,
        chain: &[ResolvedViaSpan],
        cand: Pt,
        max_dia: Nm,
        stub_w: Nm,
    ) -> Option<SolvedViaDrop> {
        let via_start = self.board.vias.len();
        let track_start = self.board.tracks.len();
        if !self.radial_candidate_ok(
            target,
            chain,
            cand,
            (max_dia, stub_w),
            (via_start, track_start),
        ) {
            return None;
        }
        let vias = Self::chain_vias(&target.net, cand, chain);
        let stub = Self::make_stub(&target.net, &target.pad_layer, target.center, cand, stub_w);
        if !self.try_commit_vias(vias, Some(stub), true) {
            return None;
        }
        Some(SolvedViaDrop {
            pad_label: target.label.clone(),
            net: target.net.clone(),
            pos: cand,
            is_thermal: false,
            is_pofv: false,
            stub_len_nm: target.center.dist(cand).round() as Nm,
            layers: Self::chain_layers(chain),
        })
    }

    fn try_commit_pofv(
        &mut self,
        target: &SmdTarget,
        chains: &[Vec<ResolvedViaSpan>],
        allow_nsmd_warning: bool,
        batch_start: (usize, usize),
        state: &mut PlaneDropState,
    ) -> bool {
        let (via_start, track_start) = batch_start;
        for chain in chains {
            let max_dia = chain.iter().map(|s| s.via_dia_nm).max().unwrap_or(0);
            if self.pofv_candidate_ok(
                target,
                chain,
                max_dia,
                via_start,
                track_start,
                allow_nsmd_warning,
            ) {
                let added = chain.len();
                let vias = Self::chain_vias(&target.net, target.center, chain);
                if self.try_commit_vias(vias, None, true) {
                    state.plane_vias_added += added;
                    state.pofv_count += added;
                    state.drops.push(SolvedViaDrop {
                        pad_label: target.label.clone(),
                        net: target.net.clone(),
                        pos: target.center,
                        is_thermal: false,
                        is_pofv: true,
                        stub_len_nm: 0,
                        layers: Self::chain_layers(chain),
                    });
                    return true;
                }
            }
        }
        false
    }

    fn place_single_plane_drop(
        &mut self,
        target: &SmdTarget,
        pofv_enabled: bool,
        state: &mut PlaneDropState,
    ) {
        let pre_end = (state.pre_via_end, state.pre_track_end);
        let batch_start = (self.board.vias.len(), self.board.tracks.len());
        if self.pad_already_has_via(target, pre_end, batch_start) {
            return;
        }

        let chains = self.candidate_spans_for_target(target);
        let stub_w = self
            .cfg
            .stub_width_nm
            .unwrap_or_else(|| self.board.net_track_width(&target.net));

        let target_pofv = pofv_enabled && self.pads[target.pad_idx].via_at_smd;
        if target_pofv && self.try_commit_pofv(target, &chains, false, batch_start, state) {
            return;
        }
        for chain in &chains {
            let max_dia = chain.iter().map(|s| s.via_dia_nm).max().unwrap_or(0);
            let max_drill = chain.iter().map(|s| s.via_drill_nm).max().unwrap_or(0);
            let cands = radial_candidates(
                &self.pads[target.pad_idx],
                target.comp_center,
                max_dia,
                max_drill,
                self.board,
                self.cfg.max_stub_len_nm,
            );
            for cand in cands {
                if let Some(drop) = self.try_commit_radial_via(target, chain, cand, max_dia, stub_w)
                {
                    state.plane_vias_added += chain.len();
                    state.stubs_added += 1;
                    state.drops.push(drop);
                    return;
                }
            }
        }
        if target_pofv && self.try_commit_pofv(target, &chains, true, batch_start, state) {
            return;
        }

        state.unresolved.push(UnresolvedPowerPad {
            pad_label: target.label.clone(),
            net: target.net.clone(),
            reason: "no legal plane via candidate cleared obstacles and chokes".into(),
        });
    }

    fn find_optimistic_drop(
        &mut self,
        target: &SmdTarget,
        chains: &[Vec<ResolvedViaSpan>],
        pofv_enabled: bool,
        stub_w: Nm,
        (vias_len, tracks_len): (usize, usize),
    ) -> Option<(Vec<Via>, Option<Track>, SolvedViaDrop)> {
        let pofv_drop = |chain: &[ResolvedViaSpan]| {
            let vias = Self::chain_vias(&target.net, target.center, chain);
            let drop = SolvedViaDrop {
                pad_label: target.label.clone(),
                net: target.net.clone(),
                pos: target.center,
                is_thermal: false,
                is_pofv: true,
                stub_len_nm: 0,
                layers: Self::chain_layers(chain),
            };
            (vias, None, drop)
        };
        let target_pofv = pofv_enabled && self.pads[target.pad_idx].via_at_smd;
        if target_pofv {
            for chain in chains {
                let max_dia = chain.iter().map(|s| s.via_dia_nm).max().unwrap_or(0);
                if self.pofv_candidate_ok(target, chain, max_dia, vias_len, tracks_len, false) {
                    return Some(pofv_drop(chain));
                }
            }
        }
        for chain in chains {
            let max_dia = chain.iter().map(|s| s.via_dia_nm).max().unwrap_or(0);
            let max_drill = chain.iter().map(|s| s.via_drill_nm).max().unwrap_or(0);
            let cands = radial_candidates(
                &self.pads[target.pad_idx],
                target.comp_center,
                max_dia,
                max_drill,
                self.board,
                self.cfg.max_stub_len_nm,
            );
            for cand in cands {
                if self.radial_candidate_ok(
                    target,
                    chain,
                    cand,
                    (max_dia, stub_w),
                    (vias_len, tracks_len),
                ) {
                    let vias = Self::chain_vias(&target.net, cand, chain);
                    let stub = Self::make_stub(
                        &target.net,
                        &target.pad_layer,
                        target.center,
                        cand,
                        stub_w,
                    );
                    let drop = SolvedViaDrop {
                        pad_label: target.label.clone(),
                        net: target.net.clone(),
                        pos: cand,
                        is_thermal: false,
                        is_pofv: false,
                        stub_len_nm: target.center.dist(cand).round() as Nm,
                        layers: Self::chain_layers(chain),
                    };
                    return Some((vias, Some(stub), drop));
                }
            }
        }
        if target_pofv {
            for chain in chains {
                let max_dia = chain.iter().map(|s| s.via_dia_nm).max().unwrap_or(0);
                if self.pofv_candidate_ok(target, chain, max_dia, vias_len, tracks_len, true) {
                    return Some(pofv_drop(chain));
                }
            }
        }
        None
    }

    fn push_optimistic_drop(
        &mut self,
        vias: Vec<Via>,
        stub: Option<Track>,
        drop: SolvedViaDrop,
        state: &mut PlaneDropState,
    ) {
        let count = vias.len();
        for via in vias {
            let vi = self.board.vias.len();
            let vbb = BBoxNm::from_pt(via.pos, via.diameter / 2);
            self.board.vias.push(via);
            self.via_bboxes.push(vbb);
            self.via_grid.insert(vi, vbb);
        }
        state.plane_vias_added += count;
        if let Some(st) = stub {
            let ti = self.board.tracks.len();
            let tbb = track_bbox(&st);
            self.board.tracks.push(st);
            self.track_bboxes.push(tbb);
            self.track_grid.insert(ti, tbb);
            state.stubs_added += 1;
        }
        if drop.is_pofv {
            state.pofv_count += count;
        }
        state.drops.push(drop);
    }

    fn solve_plane_drop_batch(
        &mut self,
        batch: &[SmdTarget],
        pofv_enabled: bool,
        state: &mut PlaneDropState,
    ) {
        if batch.is_empty() {
            return;
        }
        if batch.len() == 1 {
            self.place_single_plane_drop(&batch[0], pofv_enabled, state);
            return;
        }

        let snap = BatchSnapshot {
            vias_len: self.board.vias.len(),
            tracks_len: self.board.tracks.len(),
            drops_len: state.drops.len(),
            unresolved_len: state.unresolved.len(),
            plane_vias_added: state.plane_vias_added,
            stubs_added: state.stubs_added,
            pofv_count: state.pofv_count,
        };

        let pre_end = (state.pre_via_end, state.pre_track_end);
        let batch_start = (snap.vias_len, snap.tracks_len);
        for target in batch {
            if self.pad_already_has_via(target, pre_end, batch_start) {
                continue;
            }
            let chains = self.candidate_spans_for_target(target);
            let stub_w = self
                .cfg
                .stub_width_nm
                .unwrap_or_else(|| self.board.net_track_width(&target.net));

            if let Some((vias, stub, drop)) = self.find_optimistic_drop(
                target,
                &chains,
                pofv_enabled,
                stub_w,
                (snap.vias_len, snap.tracks_len),
            ) {
                self.push_optimistic_drop(vias, stub, drop, state);
            } else {
                state.unresolved.push(UnresolvedPowerPad {
                    pad_label: target.label.clone(),
                    net: target.net.clone(),
                    reason: "no legal plane via candidate cleared obstacles and chokes".into(),
                });
            }
        }

        if self.board.vias.len() == snap.vias_len {
            return;
        }
        if self.verify_and_commit_probe(snap.vias_len, snap.tracks_len, true) {
            return;
        }

        self.board.vias.truncate(snap.vias_len);
        self.board.tracks.truncate(snap.tracks_len);
        self.via_bboxes.truncate(snap.vias_len);
        self.track_bboxes.truncate(snap.tracks_len);
        self.rebuild_via_grid();
        self.rebuild_track_grid();
        state.drops.truncate(snap.drops_len);
        state.unresolved.truncate(snap.unresolved_len);
        state.plane_vias_added = snap.plane_vias_added;
        state.stubs_added = snap.stubs_added;
        state.pofv_count = snap.pofv_count;

        let mid = batch.len() / 2;
        self.solve_plane_drop_batch(&batch[..mid], pofv_enabled, state);
        self.solve_plane_drop_batch(&batch[mid..], pofv_enabled, state);
    }

    fn place_thermal_pad(
        &mut self,
        target: &SmdTarget,
        drops: &mut Vec<SolvedViaDrop>,
        unresolved: &mut Vec<UnresolvedPowerPad>,
        thermal_vias_added: &mut usize,
    ) {
        let chains = self.candidate_spans_for_target(target);
        let prev_thermal = *thermal_vias_added;
        let min_ring2 = 2 * self.board.rules.min_annular_ring_nm;

        for chain in &chains {
            let max_drill = chain
                .iter()
                .map(|s| self.cfg.thermal_via_drill_nm.unwrap_or(s.via_drill_nm))
                .max()
                .unwrap_or(0);
            let max_dia = chain
                .iter()
                .map(|s| {
                    let dr = self.cfg.thermal_via_drill_nm.unwrap_or(s.via_drill_nm);
                    self.cfg
                        .thermal_via_dia_nm
                        .unwrap_or(s.via_dia_nm)
                        .max(dr + min_ring2)
                })
                .max()
                .unwrap_or(0);
            let grid_pts = {
                let pl = &self.board.placements[target.pl_idx];
                let pad_def = &self.board.footprints[&pl.footprint].pads[target.pad_def_idx];
                thermal_grid_world_pts(
                    pad_def,
                    pl,
                    &target.net,
                    max_dia,
                    max_drill,
                    self.board,
                    self.cfg,
                )
            };

            let eff_margin = self.pads[target.pad_idx]
                .effective_nsmd_margin(&target.pad_layer, self.board.rules.mask_expansion_nm);
            let mut contained_pts = Vec::new();
            let mut overhang_pts = Vec::new();
            for pt in grid_pts {
                match check_pofv_fit(
                    &self.pads[target.pad_idx].shape,
                    pt,
                    max_dia,
                    max_drill,
                    eff_margin,
                ) {
                    PofvFit::Contained => contained_pts.push(pt),
                    PofvFit::NsmdOverhang {
                        breaches_mask: false,
                        ..
                    } => overhang_pts.push(pt),
                    _ => {}
                }
            }

            let prev_vias = self.board.vias.len();
            let prev_tracks = self.board.tracks.len();
            let prev_drops = drops.len();
            let span_prev_thermal = *thermal_vias_added;
            let span_dims = |s: &ResolvedViaSpan| {
                let dr = self.cfg.thermal_via_drill_nm.unwrap_or(s.via_drill_nm);
                let d = self
                    .cfg
                    .thermal_via_dia_nm
                    .unwrap_or(s.via_dia_nm)
                    .max(dr + min_ring2);
                (d, dr)
            };

            for tier_pts in [&contained_pts, &overhang_pts] {
                if tier_pts.is_empty() {
                    continue;
                }
                let mut candidate_pts = Vec::new();
                for &pt in tier_pts {
                    if !self.point_inside_target_plane(
                        &target.net,
                        &target.pad_layer,
                        chain,
                        pt,
                        max_dia,
                        prev_vias,
                        prev_tracks,
                    ) || !chain.iter().all(|s| {
                        let (d, dr) = span_dims(s);
                        self.via_clears_board_and_objects(
                            &target.net,
                            s,
                            pt,
                            d,
                            dr,
                            Some(target.pad_idx),
                        )
                    }) {
                        continue;
                    }
                    for s in chain {
                        let (d, dr) = span_dims(s);
                        let via = Self::make_via(&target.net, pt, d, dr, s.layers.clone());
                        let vi = self.board.vias.len();
                        let vbb = BBoxNm::from_pt(via.pos, via.diameter / 2);
                        self.board.vias.push(via);
                        self.via_bboxes.push(vbb);
                        self.via_grid.insert(vi, vbb);
                        *thermal_vias_added += 1;
                    }
                    drops.push(SolvedViaDrop {
                        pad_label: target.label.clone(),
                        net: target.net.clone(),
                        pos: pt,
                        is_thermal: true,
                        is_pofv: false,
                        stub_len_nm: 0,
                        layers: Self::chain_layers(chain),
                    });
                    candidate_pts.push(pt);
                }

                if self.board.vias.len() > prev_vias
                    && !self.verify_and_commit_probe(prev_vias, prev_tracks, false)
                {
                    self.board.vias.truncate(prev_vias);
                    self.via_bboxes.truncate(prev_vias);
                    self.rebuild_via_grid();
                    drops.truncate(prev_drops);
                    *thermal_vias_added = span_prev_thermal;

                    for pt in candidate_pts {
                        if !chain.iter().all(|s| {
                            let (d, dr) = span_dims(s);
                            self.via_clears_board_and_objects(
                                &target.net,
                                s,
                                pt,
                                d,
                                dr,
                                Some(target.pad_idx),
                            )
                        }) {
                            continue;
                        }
                        let vias: Vec<Via> = chain
                            .iter()
                            .map(|s| {
                                let (d, dr) = span_dims(s);
                                Self::make_via(&target.net, pt, d, dr, s.layers.clone())
                            })
                            .collect();
                        let added = vias.len();
                        if self.try_commit_vias(vias, None, false) {
                            *thermal_vias_added += added;
                            drops.push(SolvedViaDrop {
                                pad_label: target.label.clone(),
                                net: target.net.clone(),
                                pos: pt,
                                is_thermal: true,
                                is_pofv: false,
                                stub_len_nm: 0,
                                layers: Self::chain_layers(chain),
                            });
                        }
                    }
                }

                if *thermal_vias_added > span_prev_thermal {
                    break;
                }
            }

            if *thermal_vias_added > span_prev_thermal {
                break;
            }
        }

        let total_end = (self.board.vias.len(), self.board.tracks.len());
        let added_here = *thermal_vias_added - prev_thermal;
        if added_here == 0
            && !self.board.vias.iter().enumerate().any(|(vi, v)| {
                v.locked
                    && same_named_net(&v.net, &target.net)
                    && self.pads[target.pad_idx].shape.dist_to_point(v.pos) == 0.0
                    && v.touches_layer(&target.pad_layer, &self.board.layers)
                    && self.copper_reaches_target_plane(
                        CopperNode::Via(vi),
                        &target.net,
                        &target.pad_layer,
                        total_end,
                        total_end,
                        true,
                    )
            })
        {
            unresolved.push(UnresolvedPowerPad {
                pad_label: target.label.clone(),
                net: target.net.clone(),
                reason: "no legal thermal via position inside exposed pad".into(),
            });
        }
    }
}

pub(crate) fn solve_power_vias(
    board: &mut BoardIr,
    cfg: &PowerViaOptions,
) -> Result<PowerViaReport, String> {
    let start = Instant::now();
    let had_filled_pours = !board.filled_pours.is_empty();
    let cu_layers = board.copper_layer_names();
    validate_via_spans(&board.rules, &board.net_classes, &cu_layers)?;
    let plane_nets = identify_plane_nets(board, cfg);
    let pads = collect_pads(board, &cu_layers);
    let pad_bboxes: Vec<BBoxNm> = pads.iter().map(PadItem::via_query_bbox).collect();
    let pad_grid = SpatialGrid::new(pad_bboxes.iter().copied(), 2_000_000);
    let keepouts = collect_keepouts(board);
    let keepout_grid = SpatialGrid::new(keepouts.iter().map(|k| k.bbox), 2_000_000);
    let edge_idx = BoardEdgeIndex::new(board);
    let max_clr = compute_max_clearance(board, &[]).max(board.rules.smd_mask_dam_reach_nm());

    let mut pads_by_pl: Vec<Vec<usize>> = vec![Vec::new(); board.placements.len()];
    for (pi, p) in pads.iter().enumerate() {
        if p.pl_idx < pads_by_pl.len() {
            pads_by_pl[p.pl_idx].push(pi);
        }
    }
    let mut is_dense_pad = vec![false; pads.len()];
    for pl_pads in &pads_by_pl {
        for &pi in pl_pads {
            let p_center = pads[pi].center;
            let count = pl_pads
                .iter()
                .filter(|&&qi| qi != pi && pads[qi].center.dist(p_center) <= 1_200_000.0)
                .count();
            if count >= 3 {
                is_dense_pad[pi] = true;
            }
        }
    }
    let max_via_dia = board
        .vias
        .iter()
        .map(|v| v.diameter)
        .chain(board.net_classes.values().map(|nc| nc.via_dia_nm))
        .chain(board.rules.via_spans.iter().filter_map(|s| s.via_dia_nm))
        .chain(cfg.thermal_via_dia_nm)
        .max()
        .unwrap_or(board.rules.via_dia_nm)
        .max(board.rules.via_dia_nm);
    let bga_margin = 2_500_000.max(max_via_dia + max_clr + 2_000_000);
    let mut dense_bga_zones = Vec::new();
    for (pl_idx, pl) in board.placements.iter().enumerate() {
        if board
            .footprints
            .get(&pl.footprint)
            .is_some_and(|fp| fp.pads.len() >= 9)
        {
            let mut bb: Option<BBoxNm> = None;
            for &pi in &pads_by_pl[pl_idx] {
                let pb = pads[pi].bbox;
                bb = Some(bb.map_or(pb, |prev| prev.union(pb)));
            }
            if let Some(b) = bb {
                dense_bga_zones.push(b.expand(bga_margin));
            }
        }
    }
    let baseline_sealed = if !dense_bga_zones.is_empty() {
        count_sealed_bga_pads(board)
    } else {
        0
    };

    let mut probe = make_probe_board(board);
    let (baseline_pours, indexed_pours, locked_pours) = if !probe.pours.is_empty() {
        let rep = fill_zones(&mut probe);
        let idx_pours = build_indexed_pours(board, &probe);
        probe.filled_pours.clear();
        let locked_pours =
            if board.vias.iter().any(|v| !v.locked) || board.tracks.iter().any(|t| !t.locked) {
                let mut lprobe = probe.clone();
                lprobe.vias.retain(|v| v.locked);
                lprobe.tracks.retain(|t| t.locked);
                fill_zones(&mut lprobe);
                build_indexed_pours(board, &lprobe)
            } else {
                Vec::new()
            };
        (pour_baselines(&rep), idx_pours, locked_pours)
    } else {
        (Vec::new(), Vec::new(), Vec::new())
    };

    let mut via_grid = SpatialGrid::new_dynamic(2_000_000);
    let mut via_bboxes = Vec::with_capacity(board.vias.len());
    for (vi, v) in board.vias.iter().enumerate() {
        let bb = BBoxNm::from_pt(v.pos, v.diameter / 2);
        via_bboxes.push(bb);
        via_grid.insert(vi, bb);
    }
    let mut track_grid = SpatialGrid::new_dynamic(2_000_000);
    let mut track_bboxes = Vec::with_capacity(board.tracks.len());
    for (ti, t) in board.tracks.iter().enumerate() {
        let bb = track_bbox(t);
        track_bboxes.push(bb);
        track_grid.insert(ti, bb);
    }

    let mut targets = Vec::new();
    let mut pad_cursor = 0usize;
    for (pl_idx, pl) in board.placements.iter().enumerate() {
        let Some(fp) = board.footprints.get(&pl.footprint) else {
            continue;
        };
        for (pad_def_idx, pad) in fp.pads.iter().enumerate() {
            let pad_item = &pads[pad_cursor];
            let pad_idx = pad_cursor;
            pad_cursor += 1;
            if pad.kind != PadKind::Smd || !plane_nets.contains(&pad_item.net) {
                continue;
            }
            let Some(pad_layer) = pad_item.layers.first().cloned() else {
                continue;
            };
            targets.push(SmdTarget {
                pl_idx,
                pad_idx,
                pad_def_idx,
                label: pad_item.label.clone(),
                net: pad_item.net.clone(),
                pad_layer,
                center: pad_item.center,
                comp_center: pl.pos,
                min_dim_nm: pad_min_dim(&pad.shape, &pad_item.shape),
            });
        }
    }
    targets.sort_by_key(|t| (t.min_dim_nm < cfg.thermal_pad_min_dim_nm, t.label.clone()));

    let mut solver = PowerViaSolver {
        board,
        probe,
        indexed_pours,
        locked_pours,
        baseline_pours,
        baseline_sealed,
        pads,
        pad_bboxes,
        pad_grid,
        is_dense_pad,
        keepouts,
        keepout_grid,
        edge_idx,
        via_grid,
        via_bboxes,
        track_grid,
        track_bboxes,
        max_clr,
        dense_bga_zones,
        cu_layers,
        cfg,
        scratch: GridQueryScratch::default(),
        cands: Vec::new(),
    };

    let pofv_enabled = cfg.allow_pofv != Some(false);
    let plane_start = targets.partition_point(|t| t.min_dim_nm >= cfg.thermal_pad_min_dim_nm);

    let mut drops = Vec::new();
    let mut unresolved = Vec::new();
    let mut thermal_vias_added = 0usize;
    for target in &targets[..plane_start] {
        solver.place_thermal_pad(target, &mut drops, &mut unresolved, &mut thermal_vias_added);
    }

    let thermal_unresolved_len = unresolved.len();
    let mut plane_state = PlaneDropState {
        drops,
        unresolved,
        plane_vias_added: 0,
        stubs_added: 0,
        pofv_count: 0,
        pre_via_end: solver.board.vias.len(),
        pre_track_end: solver.board.tracks.len(),
    };
    for batch in targets[plane_start..].chunks(PLANE_DROP_BATCH_SIZE) {
        solver.solve_plane_drop_batch(batch, pofv_enabled, &mut plane_state);
    }

    let mut drops = plane_state.drops;
    let mut unresolved = plane_state.unresolved;
    let mut plane_vias_added = plane_state.plane_vias_added;
    let mut stubs_added = plane_state.stubs_added;
    let pofv_count = plane_state.pofv_count;

    for rule in solver.board.constraints.min_vias.clone() {
        let (mut current, _) = count_rule_vias(solver.board, &solver.pads, &rule);
        if current >= rule.min_vias {
            continue;
        }
        let cy_opt = rule.refdes.as_ref().and_then(|rd| {
            solver
                .board
                .placements
                .iter()
                .find(|p| &p.refdes == rd)
                .and_then(|pl| {
                    solver
                        .board
                        .footprints
                        .get(&pl.footprint)
                        .map(|fp| courtyard_world_polygon(fp, pl))
                })
        });
        let stub_w = cfg
            .stub_width_nm
            .unwrap_or_else(|| solver.board.net_track_width(&rule.net));
        for target in &targets {
            if current >= rule.min_vias {
                break;
            }
            if target.net != rule.net {
                continue;
            }
            if let Some(ref rd) = rule.refdes
                && &solver.board.placements[target.pl_idx].refdes != rd
            {
                continue;
            }
            let chains = solver.candidate_spans_for_target(target);
            for chain in &chains {
                if current >= rule.min_vias {
                    break;
                }
                let max_dia = chain.iter().map(|s| s.via_dia_nm).max().unwrap_or(0);
                let max_drill = chain.iter().map(|s| s.via_drill_nm).max().unwrap_or(0);
                let cands = radial_candidates(
                    &solver.pads[target.pad_idx],
                    target.comp_center,
                    max_dia,
                    max_drill,
                    solver.board,
                    cfg.max_stub_len_nm,
                );
                for cand in cands {
                    if current >= rule.min_vias {
                        break;
                    }
                    if let Some(ref cy) = cy_opt
                        && !point_in_polygon(cand, cy)
                        && cand.dist(target.center) > 500_000.0
                    {
                        continue;
                    }
                    if let Some(drop) =
                        solver.try_commit_radial_via(target, chain, cand, max_dia, stub_w)
                    {
                        plane_vias_added += chain.len();
                        stubs_added += 1;
                        current += chain.len();
                        drops.push(drop);
                    }
                }
            }
        }
    }

    let total_end = (solver.board.vias.len(), solver.board.tracks.len());
    let pending_plane_unresolved: Vec<_> = unresolved.drain(thermal_unresolved_len..).collect();
    for u in pending_plane_unresolved {
        let resolved_now = targets[plane_start..]
            .iter()
            .find(|t| t.label == u.pad_label && t.net == u.net)
            .is_some_and(|t| solver.pad_already_has_via(t, total_end, total_end));
        if !resolved_now {
            unresolved.push(u);
        }
    }

    let board = solver.board;
    let chokes_after = if had_filled_pours {
        fill_zones(board).chokes.len()
    } else if !board.pours.is_empty() {
        let mut check_board = board.clone();
        fill_zones(&mut check_board).chokes.len()
    } else {
        0
    };

    let ok = unresolved.is_empty();
    Ok(PowerViaReport {
        plane_nets: plane_nets.into_iter().collect(),
        thermal_vias_added,
        plane_vias_added,
        stubs_added,
        pofv_count,
        drops,
        unresolved,
        chokes_after,
        ok,
        elapsed_ms: start.elapsed().as_millis(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drc::check_board_drc;
    use crate::ir::{BoardSpec, FootprintDef, Keepout, KeepoutKind, PourSpec, Side, mm};
    use crate::zones::ChokeKind;

    fn test_via(net: &str, x_mm: f64, y_mm: f64) -> Via {
        Via {
            net: net.into(),
            pos: Pt::new(mm(x_mm), mm(y_mm)),
            diameter: 450_000,
            drill: 200_000,
            layers: ("F.Cu".into(), "B.Cu".into()),
            locked: true,
            tented: true,
        }
    }

    fn fill_with_via(board: &BoardIr, via: &Via) -> ZoneReport {
        let mut check = board.clone();
        check.vias.push(via.clone());
        fill_zones(&mut check)
    }

    fn rect_keepout(layer: &str, x0: Nm, y0: Nm, x1: Nm, y1: Nm) -> Keepout {
        Keepout {
            kind: KeepoutKind::Copper,
            layers: vec![layer.into()],
            poly: vec![
                Pt::new(x0, y0),
                Pt::new(x1, y0),
                Pt::new(x1, y1),
                Pt::new(x0, y1),
            ],
            max_height_nm: None,
        }
    }

    fn make_smd_board(
        name: &str,
        w_mm: f64,
        h_mm: f64,
        pads: &[(&str, f64, f64, &str)],
    ) -> BoardIr {
        let spec: BoardSpec = toml::from_str(&format!(
            r#"
name = "{name}"
size_nm = [{}, {}]
[[layers]]
name = "F.Cu"
kind = "signal"
side = "top"
[[layers]]
name = "B.Cu"
kind = "plane"
side = "bottom"
[rules]
clearance_nm = 150000
edge_clearance_nm = 300000
track_width_nm = 200000
via_dia_nm = 450000
via_drill_nm = 200000
"#,
            mm(w_mm),
            mm(h_mm)
        ))
        .unwrap();
        let mut board = BoardIr::from_spec(&spec).unwrap();
        board.footprints.insert(
            "PAD".into(),
            FootprintDef {
                name: "PAD".into(),
                pads: vec![PadDef {
                    name: "1".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect {
                        width: 500_000,
                        height: 500_000,
                    },
                    pos: Pt::new(0, 0),
                    rot_deg: 0.0,
                    drill_nm: None,
                    drill_size_nm: None,
                    layers: vec!["F.Cu".into()],
                    mask_margin_nm: None,
                    paste_margin_nm: None,
                }],
                courtyard: Vec::new(),
                graphics: Vec::new(),
                keepouts: Vec::new(),
                models: Vec::new(),
                height_nm: None,
                cpl_offset_nm: None,
                via_at_smd: None,
                pin_types: Default::default(),
                pin_labels: Default::default(),
            },
        );
        for &(rd, x_mm, y_mm, net) in pads {
            board.placements.push(Placement {
                refdes: rd.into(),
                footprint: "PAD".into(),
                pos: Pt::new(mm(x_mm), mm(y_mm)),
                side: Side::Top,
                locked: true,
                pin_nets: [("1".into(), net.into())].into_iter().collect(),
                ..Default::default()
            });
        }
        board
    }

    #[test]
    fn batched_optimistic_commit_bisect_fallback_avoids_pour_neck_choke() {
        let mut board = make_smd_board(
            "batch_bisect",
            26.0,
            14.0,
            &[
                ("U1", 4.0, 7.0, "VCC"),
                ("U2", 6.0, 7.0, "VCC"),
                // U3 sits centered in a 0.8mm neck: POFV splits it, triggering bisect + radial escape.
                ("U3", 12.5, 7.0, "VCC"),
                ("U4", 20.0, 7.0, "VCC"),
            ],
        );
        board.rules.via_at_smd = true;
        for (y0, y1) in [(0, 6_600_000), (7_400_000, 14_000_000)] {
            board
                .keepouts
                .push(rect_keepout("B.Cu", mm(12.0), y0, mm(13.0), y1));
        }
        board.pours.push(PourSpec {
            name: "GND_B".into(),
            net: "GND".into(),
            layer: "B.Cu".into(),
            outline: board.outline.clone(),
            min_width_nm: 200_000,
            remove_islands: false,
            ..Default::default()
        });

        let cfg = PowerViaOptions {
            plane_nets: vec!["VCC".into()],
            allow_pofv: Some(true),
            max_stub_len_nm: 1_500_000,
            ..Default::default()
        };
        let rep = solve_power_vias(&mut board, &cfg).unwrap();
        assert_eq!(rep.chokes_after, 0);
        // Safe pads U1, U2, U4 commit via POFV; U3 rejects POFV at (12.5, 7.0) and places outside neck.
        assert_eq!(rep.plane_vias_added, 4);
        assert_eq!(rep.pofv_count, 3);
        assert!(
            board
                .vias
                .iter()
                .all(|v| v.pos != Pt::new(mm(12.5), mm(7.0))),
            "U3 POFV via should be rejected in favor of non-choking radial candidate: {:?}",
            board.vias
        );
    }

    #[test]
    fn npth_oversized_drill_zero_pad_size_prevents_power_via_overlap() {
        let mut board = make_smd_board("npth_drill", 20.0, 20.0, &[("C1", 12.1, 10.0, "GND")]);
        board.footprints.insert(
            "NPTH_HOLE".into(),
            FootprintDef {
                name: "NPTH_HOLE".into(),
                pads: vec![PadDef {
                    name: "1".into(),
                    kind: PadKind::Npth,
                    shape: PadShape::Circle { diameter: 0 },
                    pos: Pt::new(0, 0),
                    rot_deg: 0.0,
                    drill_nm: Some(mm(3.2)),
                    drill_size_nm: None,
                    layers: Vec::new(),
                    mask_margin_nm: None,
                    paste_margin_nm: None,
                }],
                courtyard: Vec::new(),
                graphics: Vec::new(),
                keepouts: Vec::new(),
                models: Vec::new(),
                height_nm: None,
                cpl_offset_nm: None,
                via_at_smd: None,
                pin_types: Default::default(),
                pin_labels: Default::default(),
            },
        );
        board.placements.push(Placement {
            refdes: "H1".into(),
            footprint: "NPTH_HOLE".into(),
            pos: Pt::new(mm(10.0), mm(10.0)),
            side: Side::Top,
            locked: true,
            ..Default::default()
        });
        board.pours.push(PourSpec {
            name: "GND_B".into(),
            net: "GND".into(),
            layer: "B.Cu".into(),
            outline: board.outline.clone(),
            min_width_nm: 200_000,
            ..Default::default()
        });

        let rep = solve_power_vias(
            &mut board,
            &PowerViaOptions {
                allow_pofv: Some(false),
                ..Default::default()
            },
        )
        .unwrap();
        assert_eq!(rep.plane_vias_added, 1);
        let hole_center = Pt::new(mm(10.0), mm(10.0));
        let min_edge_dist =
            board.vias[0].pos.dist(hole_center) - (mm(3.2) / 2 + board.vias[0].diameter / 2) as f64;
        assert!(
            min_edge_dist >= board.rules.effective_hole_clearance_nm() as f64 - EPS_NM,
            "via overlapped oversized NPTH drill: edge dist {min_edge_dist}"
        );
        fill_zones(&mut board);
        let drc = check_board_drc(&board);
        assert!(
            drc.violations
                .iter()
                .all(|v| v.kind != crate::drc::ViolationKind::DrillToCopper
                    && v.kind != crate::drc::ViolationKind::HoleToHole),
            "unexpected drill DRC violations: {:?}",
            drc.violations
        );
    }

    #[test]
    fn same_net_terminal_transition_narrow_neck_allowed_by_probe_fill_zones() {
        let mut board = make_smd_board("same_net_neck", 16.0, 14.0, &[]);
        board.vias.push(test_via("GND", 4.0, 7.0));
        // Narrow 0.3mm peninsula on B.Cu from x=8..14mm, y=6.85..7.15mm (< 0.4mm required neck width).
        for (y0, y1) in [(0, 6_850_000), (7_150_000, 14_000_000)] {
            board
                .keepouts
                .push(rect_keepout("B.Cu", mm(8.0), y0, mm(16.0), y1));
        }
        board.keepouts.push(rect_keepout(
            "B.Cu",
            mm(14.0),
            6_850_000,
            mm(16.0),
            7_150_000,
        ));
        board.pours.push(PourSpec {
            name: "GND_B".into(),
            net: "GND".into(),
            layer: "B.Cu".into(),
            outline: board.outline.clone(),
            min_width_nm: 200_000,
            remove_islands: false,
            ..Default::default()
        });

        let cfg = PowerViaOptions::default();
        let (mut solver, base_rep) = make_test_solver(&mut board, &cfg);
        assert_eq!(base_rep.chokes.len(), 0);

        // Placing a second GND via on the peninsula tip (< 2 -> >= 2 terminals) triggers advisory NarrowNeck.
        let tip_via = test_via("GND", 13.0, 7.0);
        let tip_rep = fill_with_via(solver.board, &tip_via);
        assert!(
            tip_rep
                .chokes
                .iter()
                .any(|c| c.kind == ChokeKind::NarrowNeck)
        );
        assert_eq!(tip_rep.pours[0].island_count, 1);
        assert_eq!(tip_rep.pours[0].unconnected_terminals, 0);
        assert!(solver.try_commit_vias(vec![tip_via], None, false));
        assert_eq!(solver.board.vias.len(), 2);
    }

    fn make_test_solver<'a>(
        board: &'a mut BoardIr,
        cfg: &'a PowerViaOptions,
    ) -> (PowerViaSolver<'a>, ZoneReport) {
        let cu_layers = board.copper_layer_names();
        let mut probe = make_probe_board(board);
        let base_rep = fill_zones(&mut probe);
        let baseline_pours = pour_baselines(&base_rep);
        let indexed_pours = build_indexed_pours(board, &probe);
        probe.filled_pours.clear();

        let mut via_grid = SpatialGrid::new_dynamic(2_000_000);
        let mut via_bboxes = Vec::with_capacity(board.vias.len());
        for (vi, v) in board.vias.iter().enumerate() {
            let bb = BBoxNm::from_pt(v.pos, v.diameter / 2);
            via_bboxes.push(bb);
            via_grid.insert(vi, bb);
        }
        let solver = PowerViaSolver {
            board,
            probe,
            indexed_pours,
            locked_pours: Vec::new(),
            baseline_pours,
            baseline_sealed: 0,
            pads: Vec::new(),
            pad_bboxes: Vec::new(),
            pad_grid: SpatialGrid::new(std::iter::empty(), 2_000_000),
            is_dense_pad: Vec::new(),
            keepouts: Vec::new(),
            keepout_grid: SpatialGrid::new(std::iter::empty(), 2_000_000),
            edge_idx: None,
            via_grid,
            via_bboxes,
            track_grid: SpatialGrid::new_dynamic(2_000_000),
            track_bboxes: Vec::new(),
            max_clr: 150_000,
            dense_bga_zones: Vec::new(),
            cu_layers,
            cfg,
            scratch: GridQueryScratch::default(),
            cands: Vec::new(),
        };
        (solver, base_rep)
    }

    #[test]
    fn try_commit_vias_rejects_unconnected_terminal_and_worsening_split_pour() {
        let mut unconn_board =
            make_smd_board("unconn_term", 16.0, 14.0, &[("TP1", 13.5, 7.0, "GND")]);
        unconn_board.footprints.get_mut("PAD").unwrap().pads[0].shape = PadShape::Rect {
            width: 200_000,
            height: 200_000,
        };
        unconn_board.placements[0].side = Side::Bottom;
        unconn_board.vias.push(test_via("GND", 4.0, 7.0));
        // Bay [8.0..13.60] x [6.75..7.25] keeps TP1 connected until a VCC via at x=13.0 pinches the tip.
        for (y0, y1) in [(0, 6_750_000), (7_250_000, 14_000_000)] {
            unconn_board
                .keepouts
                .push(rect_keepout("B.Cu", mm(8.0), y0, mm(16.0), y1));
        }
        unconn_board.keepouts.push(rect_keepout(
            "B.Cu",
            13_600_000,
            6_750_000,
            mm(16.0),
            7_250_000,
        ));
        unconn_board.pours.push(PourSpec {
            name: "GND_B".into(),
            net: "GND".into(),
            layer: "B.Cu".into(),
            outline: unconn_board.outline.clone(),
            min_width_nm: 250_000,
            ..Default::default()
        });

        let cfg = PowerViaOptions::default();
        let (mut unconn_solver, unconn_base) = make_test_solver(&mut unconn_board, &cfg);
        assert_eq!(unconn_base.pours[0].unconnected_terminals, 0);
        let disconnect_via = test_via("VCC", 13.0, 7.0);
        let check_unconn_rep = fill_with_via(unconn_solver.board, &disconnect_via);
        assert_eq!(check_unconn_rep.pours[0].unconnected_terminals, 1);
        assert!(!unconn_solver.try_commit_vias(vec![disconnect_via], None, false));
        assert_eq!(unconn_solver.board.vias.len(), 1);

        let mut split_board = make_smd_board("worsen_split", 16.0, 14.0, &[]);
        for x in [3.0, 9.0, 14.5] {
            split_board.vias.push(test_via("GND", x, 7.0));
        }
        split_board
            .keepouts
            .push(rect_keepout("B.Cu", mm(6.0), 0, mm(7.0), mm(14.0)));
        for (y0, y1) in [(0, 6_600_000), (7_400_000, 14_000_000)] {
            split_board
                .keepouts
                .push(rect_keepout("B.Cu", mm(11.5), y0, mm(12.5), y1));
        }
        split_board.pours.push(PourSpec {
            name: "GND_B".into(),
            net: "GND".into(),
            layer: "B.Cu".into(),
            outline: split_board.outline.clone(),
            min_width_nm: 200_000,
            ..Default::default()
        });

        let (mut split_solver, split_base) = make_test_solver(&mut split_board, &cfg);
        assert_eq!(split_base.pours[0].island_count, 2);
        let split_via = test_via("VCC", 12.0, 7.0);
        let check_split_rep = fill_with_via(split_solver.board, &split_via);
        assert_eq!(check_split_rep.pours[0].island_count, 3);
        assert!(!split_solver.try_commit_vias(vec![split_via], None, false));
        assert_eq!(split_solver.board.vias.len(), 3);
    }

    #[test]
    fn multi_layer_same_net_void_allows_pofv_and_rejects_later_opposite_net_disconnect() {
        let spec: BoardSpec = toml::from_str(&format!(
            r#"
name = "ml_same_net_void"
size_nm = [{}, {}]
[[layers]]
name = "F.Cu"
kind = "signal"
side = "top"
[[layers]]
name = "In1.Cu"
kind = "plane"
[[layers]]
name = "In2.Cu"
kind = "signal"
[[layers]]
name = "B.Cu"
kind = "signal"
side = "bottom"
[rules]
via_at_smd = true
clearance_nm = 150000
edge_clearance_nm = 300000
track_width_nm = 200000
via_dia_nm = 450000
via_drill_nm = 200000
"#,
            mm(20.0),
            mm(14.0)
        ))
        .unwrap();
        let mut board = BoardIr::from_spec(&spec).unwrap();
        board.footprints.insert(
            "PAD".into(),
            FootprintDef {
                name: "PAD".into(),
                pads: vec![PadDef {
                    name: "1".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect {
                        width: 200_000,
                        height: 200_000,
                    },
                    pos: Pt::new(0, 0),
                    rot_deg: 0.0,
                    drill_nm: None,
                    drill_size_nm: None,
                    layers: vec!["F.Cu".into()],
                    mask_margin_nm: None,
                    paste_margin_nm: None,
                }],
                courtyard: Vec::new(),
                graphics: Vec::new(),
                keepouts: Vec::new(),
                models: Vec::new(),
                height_nm: None,
                cpl_offset_nm: None,
                via_at_smd: None,
                pin_types: Default::default(),
                pin_labels: Default::default(),
            },
        );
        for (rd, x) in [("U1", 5.0), ("TP1", 15.5)] {
            board.placements.push(Placement {
                refdes: rd.into(),
                footprint: "PAD".into(),
                pos: Pt::new(mm(x), mm(7.0)),
                side: Side::Top,
                locked: true,
                pin_nets: [("1".into(), "GND".into())].into_iter().collect(),
                ..Default::default()
            });
        }
        board.vias.push(test_via("GND", 9.0, 7.0));
        board
            .keepouts
            .push(rect_keepout("F.Cu", mm(4.0), mm(6.0), mm(6.0), mm(8.0)));
        for (y0, y1) in [(0, 6_750_000), (7_250_000, 14_000_000)] {
            board
                .keepouts
                .push(rect_keepout("F.Cu", mm(11.0), y0, mm(20.0), y1));
        }
        board.keepouts.push(rect_keepout(
            "F.Cu",
            15_600_000,
            6_750_000,
            mm(20.0),
            7_250_000,
        ));
        board.pours.push(PourSpec {
            name: "GND_IN1".into(),
            net: "GND".into(),
            layer: "In1.Cu".into(),
            outline: board.outline.clone(),
            min_width_nm: 200_000,
            ..Default::default()
        });
        board.pours.push(PourSpec {
            name: "GND_F".into(),
            net: "GND".into(),
            layer: "F.Cu".into(),
            outline: board.outline.clone(),
            min_width_nm: 250_000,
            ..Default::default()
        });

        let cfg = PowerViaOptions {
            allow_pofv: Some(true),
            ..Default::default()
        };
        let mut solver_board = board.clone();
        let (mut solver, base_rep) = make_test_solver(&mut solver_board, &cfg);
        assert_eq!(base_rep.pours[1].unconnected_terminals, 1);
        assert!(solver.try_commit_vias(vec![test_via("GND", 5.0, 7.0)], None, false));
        assert!(!solver.try_commit_vias(vec![test_via("VCC", 15.0, 7.0)], None, false));

        let rep = solve_power_vias(&mut board, &cfg).unwrap();
        assert!(rep.ok, "solve_power_vias failed: {rep:?}");
        assert!(
            board
                .vias
                .iter()
                .any(|v| v.net == "GND" && v.pos == Pt::new(mm(5.0), mm(7.0))),
            "expected GND POFV via inside F.Cu void: {:?}",
            board.vias
        );
        let (mut post_solver, _) = make_test_solver(&mut board, &cfg);
        assert!(!post_solver.try_commit_vias(vec![test_via("VCC", 15.0, 7.0)], None, false));
    }

    #[test]
    fn cross_pour_cancellation_and_stale_baseline_rejected() {
        let mut board = make_smd_board("cross_pour", 20.0, 14.0, &[]);
        for x in [1.5, 5.8, 16.0] {
            board.vias.push(test_via("GND", x, 7.0));
        }
        // Pour A (F.Cu, x=0..9): bridge at x=4.5..5.5 + small dead island at [7.0..7.7] x [6.65..7.35].
        for (y0, y1) in [(0, 6_600_000), (7_400_000, 14_000_000)] {
            board
                .keepouts
                .push(rect_keepout("F.Cu", mm(4.5), y0, mm(5.5), y1));
        }
        for (y0, y1) in [(0, 6_650_000), (7_350_000, 14_000_000)] {
            board
                .keepouts
                .push(rect_keepout("F.Cu", mm(7.0), y0, mm(9.0), y1));
        }
        board
            .keepouts
            .push(rect_keepout("F.Cu", mm(6.0), 0, mm(7.0), mm(14.0)));
        board.keepouts.push(rect_keepout(
            "F.Cu",
            7_700_000,
            6_650_000,
            mm(9.0),
            7_350_000,
        ));
        // Pour B (B.Cu, x=0..20): narrow bridge at x=11.5..12.5.
        for (y0, y1) in [(0, 6_600_000), (7_400_000, 14_000_000)] {
            board
                .keepouts
                .push(rect_keepout("B.Cu", mm(11.5), y0, mm(12.5), y1));
        }
        board.pours.push(PourSpec {
            name: "GND_F".into(),
            net: "GND".into(),
            layer: "F.Cu".into(),
            outline: vec![
                Pt::new(0, 0),
                Pt::new(mm(9.0), 0),
                Pt::new(mm(9.0), mm(14.0)),
                Pt::new(0, mm(14.0)),
            ],
            min_width_nm: 200_000,
            remove_islands: false,
            ..Default::default()
        });
        board.pours.push(PourSpec {
            name: "GND_B".into(),
            net: "GND".into(),
            layer: "B.Cu".into(),
            outline: board.outline.clone(),
            min_width_nm: 200_000,
            ..Default::default()
        });

        let cfg = PowerViaOptions::default();
        let (mut solver, base_rep) = make_test_solver(&mut board, &cfg);
        assert_eq!(
            (
                base_rep.pours[0].island_count,
                base_rep.pours[1].island_count
            ),
            (2, 1)
        );
        // Batch erodes Pour A (2 -> 1) while splitting Pour B (1 -> 2): must be rejected.
        assert!(!solver.try_commit_vias(
            vec![test_via("VCC", 7.35, 7.0), test_via("VCC", 12.0, 7.0)],
            None,
            false
        ));
        // Clean erosion of Pour A (2 -> 1) commits and tightens baseline_pours[0].island_count to 1.
        assert!(solver.try_commit_vias(vec![test_via("VCC", 7.35, 7.0)], None, false));
        // Splitting Pour A back (1 -> 2) must be rejected against the tightened baseline.
        assert!(!solver.try_commit_vias(vec![test_via("VCC", 5.0, 7.0)], None, false));
    }

    #[test]
    fn try_commit_vias_rejects_complete_pour_wipeout() {
        let mut board = make_smd_board("wipeout", 16.0, 14.0, &[]);
        board.pours.push(PourSpec {
            name: "GND_B".into(),
            net: "GND".into(),
            layer: "B.Cu".into(),
            outline: vec![
                Pt::new(7_650_000, 6_650_000),
                Pt::new(8_350_000, 6_650_000),
                Pt::new(8_350_000, 7_350_000),
                Pt::new(7_650_000, 7_350_000),
            ],
            min_width_nm: 200_000,
            remove_islands: false,
            ..Default::default()
        });

        let cfg = PowerViaOptions::default();
        let (mut solver, base_rep) = make_test_solver(&mut board, &cfg);
        assert_eq!(base_rep.pours[0].island_count, 1);
        let wipe_via = test_via("VCC", 8.0, 7.0);
        assert_eq!(
            fill_with_via(solver.board, &wipe_via).pours[0].island_count,
            0
        );
        assert!(!solver.try_commit_vias(vec![wipe_via], None, false));
        assert!(solver.board.vias.is_empty());
    }

    #[test]
    fn shape_touches_island_accepts_grazed_pad_and_edge_overlapping_track() {
        let mut board = make_smd_board("grazed_touch", 24.0, 14.0, &[]);
        board.pours.push(PourSpec {
            name: "GND_F".into(),
            net: "GND".into(),
            layer: "F.Cu".into(),
            outline: vec![
                Pt::new(mm(10.0), 0),
                Pt::new(mm(24.0), 0),
                Pt::new(mm(24.0), mm(14.0)),
                Pt::new(mm(10.0), mm(14.0)),
            ],
            min_width_nm: 200_000,
            remove_islands: false,
            ..Default::default()
        });
        let cfg = PowerViaOptions::default();
        let (solver, _) = make_test_solver(&mut board, &cfg);
        let batch_start = (solver.board.vias.len(), solver.board.tracks.len());
        // Pending opposite-net via grazes the left side of both shapes without clipping the right side inside GND_F.
        solver.board.vias.push(test_via("VCC", 8.9, 7.0));
        let pour = &solver.indexed_pours[0];
        let ip = &pour.islands[0];
        let pad_shape = ResolvedShape::RoundRect {
            corners: [
                Pt::new(mm(9.2), mm(6.5)),
                Pt::new(mm(10.2), mm(6.5)),
                Pt::new(mm(10.2), mm(7.5)),
                Pt::new(mm(9.2), mm(7.5)),
            ],
            radius: 0,
            bbox: BBoxNm::new(mm(9.2), mm(6.5), mm(10.2), mm(7.5)),
        };
        assert!(solver.shape_touches_island(pour, ip, &pad_shape, None, batch_start));
        let track_seg = (Pt::new(mm(9.9), mm(3.0)), Pt::new(mm(9.9), mm(7.0)));
        let track_shape = ResolvedShape::Capsule {
            a: track_seg.0,
            b: track_seg.1,
            radius: 200_000,
        };
        assert!(solver.shape_touches_island(pour, ip, &track_shape, Some(track_seg), batch_start));
    }
}
