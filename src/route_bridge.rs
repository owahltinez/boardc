use std::collections::{HashMap, HashSet};
use std::f64::consts::{FRAC_PI_2, SQRT_2, TAU};

use viahop::Board as ViahopBoard;
use viahop::board::{
    FixedPlane, FixedSegment, FixedVia, NetInfo, NetRules, Pad, ResolvedKeepout, SpatialGrid,
};
use viahop::dsn::KeepoutKind as ViahopKeepoutKind;
use viahop::geometry::{BBox, Point, Shape};

use crate::drc_scene::pad_min_dim;
use crate::drc_voltage::layer_mask_side_bit;
use crate::electrical::{
    ConductorSurface, TraceThermalContext, compute_net_voltage_deltas, ipc2152_min_trace_width_nm,
    ipc2221_min_clearance_nm, is_outer_layer, net_min_current_width_nm, resolve_thermal_context,
};
use crate::fab_gerber::pad_world_shape_with_margin;
use crate::geom::{
    EPS_NM, GridQueryScratch, SpatialGrid as NmSpatialGrid, ensure_ccw, local_to_board,
    pad_copper_layers, pad_drill_world_shape, pad_to_world_shape, remap_layer_for_side,
};
use crate::ir::{
    BBoxNm, BoardIr, KeepoutKind, LayerKind, Nm, PadKind, Pt, ResolvedViaSpan, nm_to_um, um,
};
use crate::route_mask::collect_mask_guards;
use crate::route_spans::{assign_net_span, net_can_switch};
use crate::shapes::{
    PofvFit, ResolvedShape, expand_resolved_shape, max_inscribed_radius, pofv_fit_for_clearance,
};

#[inline]
pub(crate) fn pt_to_viahop(p: Pt) -> Point {
    Point::new(nm_to_um(p.x), nm_to_um(p.y))
}

#[inline]
pub(crate) fn pt_from_viahop(p: Point) -> Pt {
    Pt::new(um(p.x), um(p.y))
}

fn roundrect_to_viahop(corners: &[Pt; 4], radius: Nm) -> Shape {
    if radius <= 0 {
        return Shape::polygon(corners.iter().map(|&p| pt_to_viahop(p)).collect());
    }
    // Tangent-circumscribe corner arcs (+1 nm margin for Nm rounding) so chords never dip inside exact DRC arcs.
    let r_eff = radius as f64 + 1.0;
    let mut uniq: Vec<Pt> = Vec::with_capacity(4);
    for &p in corners {
        if uniq.last() != Some(&p) {
            uniq.push(p);
        }
    }
    if uniq.len() > 1 && uniq.first() == uniq.last() {
        uniq.pop();
    }
    match uniq.len() {
        0 => return Shape::polygon(Vec::new()),
        1 => {
            return Shape::Circle {
                center: pt_to_viahop(uniq[0]),
                radius: r_eff / 1000.0,
            };
        }
        2 => {
            return Shape::Capsule {
                a: pt_to_viahop(uniq[0]),
                b: pt_to_viahop(uniq[1]),
                radius: r_eff / 1000.0,
            };
        }
        _ => ensure_ccw(&mut uniq),
    }

    const STEP_RAD: f64 = FRAC_PI_2 / 16.0;
    let n = uniq.len();
    let mut pts = Vec::with_capacity(n * 16);
    for i in 0..n {
        let prev = uniq[(i + n - 1) % n];
        let curr = uniq[i];
        let next = uniq[(i + 1) % n];
        let a0 = (-(curr.x - prev.x) as f64).atan2((curr.y - prev.y) as f64);
        let a1 = (-(next.x - curr.x) as f64).atan2((next.y - curr.y) as f64);
        let sweep = (a1 - a0).rem_euclid(TAU);
        if !(1e-6..=TAU - 1e-6).contains(&sweep) {
            continue;
        }
        let segs = ((sweep / STEP_RAD).ceil() as usize).max(1);
        let rf = r_eff / (sweep / (2.0 * segs as f64)).cos();
        for s in 0..segs {
            let a = a0 + sweep * (s as f64 + 0.5) / (segs as f64);
            pts.push(Point::new(
                (curr.x as f64 + rf * a.cos()) / 1000.0,
                (curr.y as f64 + rf * a.sin()) / 1000.0,
            ));
        }
    }
    Shape::polygon(pts)
}

pub(crate) fn shape_to_viahop(shape: &ResolvedShape) -> Shape {
    match shape {
        ResolvedShape::Circle { center, radius } => Shape::Circle {
            center: pt_to_viahop(*center),
            radius: nm_to_um(*radius),
        },
        ResolvedShape::Capsule { a, b, radius } => Shape::Capsule {
            a: pt_to_viahop(*a),
            b: pt_to_viahop(*b),
            radius: nm_to_um(*radius),
        },
        ResolvedShape::RoundRect {
            corners, radius, ..
        } => roundrect_to_viahop(corners, *radius),
        ResolvedShape::Poly { verts, .. } => {
            Shape::polygon(verts.iter().map(|&p| pt_to_viahop(p)).collect())
        }
    }
}

fn drill_to_viahop(shape: &ResolvedShape, extra_um: f64) -> Shape {
    match shape_to_viahop(shape) {
        Shape::Circle { center, radius } => Shape::Circle {
            center,
            radius: radius + extra_um,
        },
        Shape::Capsule { a, b, radius } => Shape::Capsule {
            a,
            b,
            radius: radius + extra_um,
        },
        other => other,
    }
}

const VIAHOP_KEEPOUT_SAFE_MARGIN_NM: Nm = 4_000;

pub(crate) fn pad_via_keepout_shape(
    pad_shape: &ResolvedShape,
    pad_mask_shape: Option<&ResolvedShape>,
    pad_mask_margin: Nm,
    via_dia: Nm,
    via_drill: Nm,
    min_mask_bridge: Option<Nm>,
    max_extra_from_copper: Option<Nm>,
) -> ResolvedShape {
    let Some(m_shape) = pad_mask_shape else {
        return pad_shape.clone();
    };
    let need_from_mask = via_drill / 2 + min_mask_bridge.filter(|&v| v >= 0).unwrap_or(1_000);
    let mask_delta = need_from_mask - (via_dia / 2 + VIAHOP_KEEPOUT_SAFE_MARGIN_NM);
    let pad_margin_eff = if matches!(pad_shape, ResolvedShape::Poly { .. }) && pad_mask_margin > 0 {
        (pad_mask_margin as f64 * SQRT_2).ceil() as Nm
    } else {
        pad_mask_margin
    };
    let total_ext = (pad_margin_eff + mask_delta).max(0);
    if mask_delta >= 0
        && pad_mask_margin >= 0
        && max_extra_from_copper.is_none_or(|cap| total_ext <= cap)
    {
        return expand_resolved_shape(m_shape, mask_delta);
    }
    let capped_ext = max_extra_from_copper.map_or(total_ext, |cap| total_ext.min(cap.max(0)));
    expand_resolved_shape(pad_shape, capped_ext)
}

pub(crate) fn pad_via_keepout(pad_shape: &ResolvedShape, layers: Vec<usize>) -> ResolvedKeepout {
    let shape = shape_to_viahop(pad_shape);
    ResolvedKeepout {
        kind: ViahopKeepoutKind::Via,
        is_structure: false,
        layers,
        bbox: shape.bbox(),
        shape,
    }
}

fn map_keepout_kind(kind: KeepoutKind) -> Option<ViahopKeepoutKind> {
    match (kind.blocks_tracks(), kind.blocks_vias()) {
        (true, true) => Some(ViahopKeepoutKind::All),
        (true, false) => Some(ViahopKeepoutKind::Wire),
        (false, true) => Some(ViahopKeepoutKind::Via),
        (false, false) => None,
    }
}

fn map_keepout_layers(
    layers: &[String],
    layer_name_to_idx: &HashMap<String, usize>,
) -> Option<Vec<usize>> {
    if layers.is_empty() || layers.iter().any(|l| l == "*.Cu") {
        return Some(Vec::new());
    }
    let mapped: Vec<usize> = layers
        .iter()
        .filter_map(|l| layer_name_to_idx.get(l).copied())
        .collect();
    (!mapped.is_empty()).then_some(mapped)
}

pub(crate) fn via_spanned_indices(
    layers: &(String, String),
    layer_name_to_idx: &HashMap<String, usize>,
    num_layers: usize,
) -> Vec<usize> {
    if let (Some(&a), Some(&b)) = (
        layer_name_to_idx.get(&layers.0),
        layer_name_to_idx.get(&layers.1),
    ) {
        return (a.min(b)..=a.max(b)).collect();
    }
    if layers.0 == "*.Cu"
        || layers.1 == "*.Cu"
        || (layers.0 == "F.Cu" && layers.1 == "B.Cu")
        || (layers.0 == "B.Cu" && layers.1 == "F.Cu")
    {
        return (0..num_layers).collect();
    }
    let mut out = Vec::new();
    if let Some(&a) = layer_name_to_idx.get(&layers.0) {
        out.push(a);
    }
    if let Some(&b) = layer_name_to_idx.get(&layers.1)
        && !out.contains(&b)
    {
        out.push(b);
    }
    if out.is_empty() {
        out.extend(0..num_layers);
    }
    out
}

#[allow(clippy::too_many_arguments)]
fn build_net_rules(
    board: &BoardIr,
    class_name: &str,
    eff_w: Nm,
    lo: usize,
    hi: usize,
    eff_dia_nm: Nm,
    eff_drill_nm: Nm,
    (v_pad_clr, v_via_wire_clr, v_via_via_clr, v_via_smd_clr): (Nm, Nm, Nm, Nm),
) -> NetRules {
    let nc = board.net_classes.get(class_name);
    let width = nm_to_um(eff_w.max(1));
    let base_clr_nm = nc
        .map_or(board.rules.clearance_nm, |c| c.clearance_nm)
        .max(0);
    let clearance = nm_to_um(base_clr_nm.max(v_pad_clr));
    let clr_or = |v: Option<Nm>, v_floor: Nm| match v {
        Some(ov) if class_name == "Default" => nm_to_um(ov.max(0).max(v_floor)),
        Some(ov) => nm_to_um(ov.max(0).max(base_clr_nm).max(v_floor)),
        None => nm_to_um(base_clr_nm.max(v_floor)),
    };
    let via_dia = nm_to_um(eff_dia_nm.max(1));
    let via_drill = nm_to_um(eff_drill_nm.max(1));
    let via_padstack = format!("Via[{lo}-{hi}]_{via_dia:.0}:{via_drill:.0}_um");
    NetRules {
        width,
        clearance,
        smd_smd: clr_or(board.rules.smd_to_smd_nm, v_pad_clr),
        via_wire: clr_or(board.rules.via_to_track_nm, v_via_wire_clr),
        via_via: clr_or(board.rules.via_to_via_nm, v_via_via_clr),
        via_smd: clr_or(board.rules.via_to_smd_nm, v_via_smd_clr),
        via_padstack,
        via_radius: via_dia * 0.5,
        via_drill,
        via_layers: (lo..=hi).collect(),
    }
}

fn net_span_bounds(
    board: &BoardIr,
    spans: &[ResolvedViaSpan],
    signal_layers: &[usize],
    num_layers: usize,
) -> (usize, usize, Nm, Nm) {
    let covers_all_sig =
        |s: &ResolvedViaSpan| signal_layers.iter().all(|&sl| s.lo <= sl && sl <= s.hi);
    if let Some(s) = spans.iter().find(|s| covers_all_sig(s)) {
        (s.lo, s.hi, s.via_dia_nm, s.via_drill_nm)
    } else if spans.len() == 1 {
        let s = &spans[0];
        (s.lo, s.hi, s.via_dia_nm, s.via_drill_nm)
    } else {
        let lo = spans.iter().map(|s| s.lo).min().unwrap_or(0);
        let hi = spans
            .iter()
            .map(|s| s.hi)
            .max()
            .unwrap_or_else(|| num_layers.saturating_sub(1));
        let dia = spans
            .iter()
            .map(|s| s.via_dia_nm)
            .max()
            .unwrap_or(board.rules.via_dia_nm);
        let drill = spans
            .iter()
            .map(|s| s.via_drill_nm)
            .max()
            .unwrap_or(board.rules.via_drill_nm);
        (lo, hi, dia, drill)
    }
}

fn push_keepout(
    out: &mut Vec<ResolvedKeepout>,
    kind: KeepoutKind,
    layers: &[String],
    pts: Vec<Point>,
    is_structure: bool,
    layer_name_to_idx: &HashMap<String, usize>,
    phase_via_layers: &[bool],
) {
    if pts.len() < 3 {
        return;
    }
    let Some(vk) = map_keepout_kind(kind) else {
        return;
    };
    let Some(klayers) = map_keepout_layers(layers, layer_name_to_idx) else {
        return;
    };
    if !is_structure && !klayers.is_empty() && !klayers.iter().any(|&l| phase_via_layers[l]) {
        return;
    }
    let shape = Shape::polygon(pts);
    out.push(ResolvedKeepout {
        kind: vk,
        is_structure,
        layers: klayers,
        bbox: shape.bbox(),
        shape,
    });
}

fn build_grid<T>(bounds: BBox, items: &[T], bbox_fn: impl Fn(&T) -> Option<BBox>) -> SpatialGrid {
    let mut grid = SpatialGrid::new(bounds, 1000.0);
    for (i, item) in items.iter().enumerate() {
        if let Some(bb) = bbox_fn(item) {
            grid.insert(i, bb);
        }
    }
    grid
}

/// Converts a `BoardIr` directly into an in-memory `viahop::Board` without DSN/SES serialization.
pub fn to_viahop_board(
    board: &BoardIr,
    ignored_nets: &HashSet<String>,
    via_at_smd: Option<bool>,
) -> Result<ViahopBoard, String> {
    to_viahop_board_with_layers(board, ignored_nets, via_at_smd, None)
}

pub(crate) fn to_viahop_board_with_layers(
    board: &BoardIr,
    ignored_nets: &HashSet<String>,
    via_at_smd: Option<bool>,
    active_layers: Option<&[usize]>,
) -> Result<ViahopBoard, String> {
    let layers = board.effective_layers();
    let num_layers = layers.len();
    let layer_names: Vec<String> = layers.iter().map(|l| l.name.clone()).collect();
    let mut layer_name_to_idx = HashMap::with_capacity(num_layers);
    let mut signal_layers = Vec::new();
    for (i, l) in layers.iter().enumerate() {
        layer_name_to_idx.insert(l.name.clone(), i);
        if l.kind != LayerKind::Plane {
            signal_layers.push(i);
        }
    }
    if signal_layers.is_empty() {
        signal_layers.extend(0..num_layers);
    }
    if let Some(allowed) = active_layers {
        signal_layers.retain(|l| allowed.contains(l));
        if signal_layers.is_empty() {
            signal_layers.extend(allowed.iter().copied());
        }
    }

    let net_names = board.all_net_names();
    let mut net_name_to_id = HashMap::with_capacity(net_names.len());
    for (id, name) in net_names.iter().enumerate() {
        net_name_to_id.insert(name.clone(), id);
    }

    let is_net_ignored = |name: &str| board.is_net_ignored(name, ignored_nets);
    let net_spans: Vec<Vec<ResolvedViaSpan>> = net_names
        .iter()
        .map(|name| board.resolved_via_spans_with(name, &layer_names))
        .collect();
    let net_bounds: Vec<(usize, usize, Nm, Nm)> = net_spans
        .iter()
        .map(|spans| net_span_bounds(board, spans, &signal_layers, num_layers))
        .collect();
    // Vias spanning non-contiguous active_layers still traverse intermediate layers in lo..=hi.
    let mut phase_via_layers = vec![active_layers.is_none(); num_layers];
    if active_layers.is_some() && num_layers > 0 {
        for &sl in &signal_layers {
            phase_via_layers[sl] = true;
        }
        for (id, name) in net_names.iter().enumerate() {
            if !is_net_ignored(name) {
                let (lo, hi, _, _) = net_bounds[id];
                let hi = hi.min(num_layers - 1);
                if lo <= hi {
                    phase_via_layers[lo..=hi].fill(true);
                }
            }
        }
    }

    let mut pin_to_net: HashMap<(&str, &str), usize> = HashMap::new();
    for (net_name, net_def) in &board.nets {
        if let Some(&nid) = net_name_to_id.get(net_name) {
            for (refdes, pin) in &net_def.pins {
                pin_to_net.insert((refdes.as_str(), pin.as_str()), nid);
            }
        }
    }
    for pl in &board.placements {
        for (pin, net_name) in &pl.pin_nets {
            if let Some(&nid) = net_name_to_id.get(net_name) {
                pin_to_net.insert((pl.refdes.as_str(), pin.as_str()), nid);
            }
        }
    }

    let outer_via_bits: u8 = phase_via_layers
        .iter()
        .enumerate()
        .filter(|&(_, &on)| on)
        .fold(0u8, |acc, (li, _)| {
            acc | layer_mask_side_bit(&layer_names, &layer_names[li])
        });
    let any_outer = signal_layers
        .iter()
        .any(|&li| is_outer_layer(&layer_names, &layer_names[li]));
    let any_via_outer =
        any_outer || (num_layers > 0 && (phase_via_layers[0] || phase_via_layers[num_layers - 1]));
    let mut surf_pad = ConductorSurface::Internal;
    let mut surf_via_smd = ConductorSurface::Internal;
    let mut surf_via_wire = ConductorSurface::Internal;
    let mut surf_via_via = ConductorSurface::Internal;
    let v_deltas = if board.has_voltage_rules() {
        let mut has_outer_exposed = false;
        let mut has_outer_tht = false;
        let mut has_outer_untented_via = false;
        let mut has_nonet_copper = false;
        for pl in &board.placements {
            let Some(fp) = board.footprints.get(&pl.footprint) else {
                continue;
            };
            for pad in &fp.pads {
                if pad.kind == PadKind::Npth {
                    continue;
                }
                if !pin_to_net.contains_key(&(pl.refdes.as_str(), pad.name.as_str())) {
                    has_nonet_copper = true;
                }
                if any_via_outer {
                    if pad.kind == PadKind::Tht {
                        has_outer_exposed = true;
                        has_outer_tht = true;
                    } else {
                        for raw in &pad.layers {
                            let bit = match remap_layer_for_side(raw, pl.side).as_str() {
                                "*.Mask" => 0b11,
                                "F.Mask" => 0b01,
                                "B.Mask" => 0b10,
                                _ => 0,
                            };
                            if (bit & outer_via_bits) != 0 {
                                has_outer_exposed = true;
                                break;
                            }
                        }
                    }
                }
            }
        }
        for t in &board.tracks {
            if (t.locked || t.net.is_empty() || is_net_ignored(&t.net))
                && !net_name_to_id.contains_key(&t.net)
                && layer_name_to_idx
                    .get(&t.layer)
                    .is_some_and(|&l| phase_via_layers[l])
            {
                has_nonet_copper = true;
                break;
            }
        }
        for v in &board.vias {
            if !v.locked && !v.net.is_empty() && !is_net_ignored(&v.net) {
                continue;
            }
            let vlayers = via_spanned_indices(&v.layers, &layer_name_to_idx, num_layers);
            if !vlayers.iter().any(|&l| phase_via_layers[l]) {
                continue;
            }
            if !net_name_to_id.contains_key(&v.net) {
                has_nonet_copper = true;
            }
            if !v.tented
                && any_via_outer
                && vlayers
                    .iter()
                    .any(|&l| is_outer_layer(&layer_names, &layer_names[l]))
            {
                has_outer_exposed = true;
                has_outer_untented_via = true;
            }
        }
        if !has_nonet_copper {
            let pour_is_nonet = |net: &str, layer: &str| -> bool {
                (net.is_empty() || !net_name_to_id.contains_key(net))
                    && layer_name_to_idx
                        .get(layer)
                        .is_some_and(|&l| phase_via_layers[l])
            };
            has_nonet_copper = board.pours.iter().any(|p| pour_is_nonet(&p.net, &p.layer))
                || board
                    .filled_pours
                    .iter()
                    .any(|fp| pour_is_nonet(&fp.net, &fp.layer));
        }

        surf_via_smd = if !any_via_outer {
            ConductorSurface::Internal
        } else if has_outer_exposed {
            ConductorSurface::ExternalUncoated
        } else {
            ConductorSurface::ExternalCoated
        };
        surf_pad = if !any_outer {
            ConductorSurface::Internal
        } else {
            surf_via_smd
        };
        surf_via_wire = if !any_via_outer {
            ConductorSurface::Internal
        } else if has_outer_untented_via {
            ConductorSurface::ExternalUncoated
        } else {
            ConductorSurface::ExternalCoated
        };
        surf_via_via = if !any_via_outer {
            ConductorSurface::Internal
        } else if has_outer_untented_via || has_outer_tht {
            ConductorSurface::ExternalUncoated
        } else {
            ConductorSurface::ExternalCoated
        };
        compute_net_voltage_deltas(board, &net_names, has_nonet_copper)
    } else {
        Vec::new()
    };
    let v_floor = |id: usize, surf: ConductorSurface| -> Nm {
        v_deltas
            .get(id)
            .copied()
            .map_or(0, |dv| ipc2221_min_clearance_nm(dv, surf))
    };

    let mut min_routable_clr = board.rules.clearance_nm.max(0);
    let mut saw_active_net = false;
    let mut min_active_via_smd = Nm::MAX;
    let mut min_active_via_r = Nm::MAX;
    let mut max_active_via_r = 0i64;
    let mut first_active_via: Option<(Nm, Nm)> = None;
    let mut net_pad_clrs = Vec::with_capacity(net_names.len());
    let mut net_via_smd_clrs = vec![0i64; net_names.len()];
    for (id, name) in net_names.iter().enumerate() {
        let class_name = board.nets.get(name).map_or("Default", |d| d.class.as_str());
        let nc = board.net_classes.get(class_name);
        let base_clr = nc
            .map_or(board.rules.clearance_nm, |c| c.clearance_nm)
            .max(0);
        let clr = base_clr.max(v_floor(id, surf_pad));
        net_pad_clrs.push(clr);
        if is_net_ignored(name) {
            continue;
        }
        let (_, _, via_dia_nm, _) = net_bounds[id];
        let via_r = via_dia_nm.max(0) / 2;
        let v_vv = v_floor(id, surf_via_via);
        let via_clr = match board.rules.via_to_via_nm {
            Some(ov) if class_name == "Default" => ov.max(0).max(v_vv),
            Some(ov) => ov.max(0).max(base_clr).max(v_vv),
            None => base_clr.max(v_vv),
        };
        let v_vs = v_floor(id, surf_via_smd);
        let via_smd_clr = match board.rules.via_to_smd_nm {
            Some(ov) if class_name == "Default" => ov.max(0).max(v_vs),
            Some(ov) => ov.max(0).max(base_clr).max(v_vs),
            None => base_clr.max(v_vs),
        };
        net_via_smd_clrs[id] = via_smd_clr;
        first_active_via.get_or_insert((via_r, via_smd_clr));
        min_active_via_smd = min_active_via_smd.min(via_smd_clr);
        min_active_via_r = min_active_via_r.min(via_r);
        max_active_via_r = max_active_via_r.max(via_r);
        let net_min = clr.min(via_clr).min(via_smd_clr);
        min_routable_clr = if saw_active_net {
            min_routable_clr.min(net_min)
        } else {
            saw_active_net = true;
            net_min
        };
    }
    let (def_via_r, def_via_smd) = first_active_via.unwrap_or((0, 0));
    let max_safe_extra = if saw_active_net {
        min_active_via_smd
            .saturating_sub(max_active_via_r.saturating_sub(min_active_via_r))
            .saturating_sub(10_000)
    } else {
        -1
    };
    let hole_extra_um =
        nm_to_um((board.rules.effective_hole_clearance_nm().max(0) - min_routable_clr).max(0));

    let eff_board_via_at_smd = via_at_smd.unwrap_or(board.rules.via_at_smd);
    let viahop_via_at_smd = if board.placements.is_empty() {
        eff_board_via_at_smd
    } else {
        board
            .placements
            .iter()
            .any(|pl| board.effective_placement_via_at_smd_with(pl, eff_board_via_at_smd))
    };
    let has_current_rules = board.has_current_rules();
    let mut pads = Vec::new();
    let mut pad_geom: Vec<(PadKind, ResolvedShape, BBoxNm)> = Vec::new();
    let mut net_pad_ids = vec![Vec::new(); net_names.len()];
    let mut keepouts = Vec::new();
    let mut pofv_pad_centers: Vec<(usize, Pt)> = Vec::new();
    struct PendingPadViaKo {
        pad_li: usize,
        world_shape: ResolvedShape,
        pad_mask_shape: Option<ResolvedShape>,
        pad_mask_margin: Nm,
        net_via_dia: Nm,
        net_via_drill: Nm,
        cap: Nm,
        fallback_cap: Option<Nm>,
    }
    let mut pending_pad_kos: Vec<PendingPadViaKo> = Vec::new();

    for cutout in &board.cutouts {
        push_keepout(
            &mut keepouts,
            KeepoutKind::All,
            &[],
            cutout.iter().map(|&p| pt_to_viahop(p)).collect(),
            true,
            &layer_name_to_idx,
            &phase_via_layers,
        );
    }
    for ko in &board.keepouts {
        push_keepout(
            &mut keepouts,
            ko.kind,
            &ko.layers,
            ko.poly.iter().map(|&p| pt_to_viahop(p)).collect(),
            false,
            &layer_name_to_idx,
            &phase_via_layers,
        );
    }

    for pl in &board.placements {
        let Some(fp) = board.footprints.get(&pl.footprint) else {
            continue;
        };
        let pl_via_at_smd = board.effective_placement_via_at_smd_with(pl, eff_board_via_at_smd);
        for ko in &fp.keepouts {
            let remapped: Vec<String> = ko
                .layers
                .iter()
                .map(|l| remap_layer_for_side(l, pl.side))
                .collect();
            let pts: Vec<Point> = ko
                .poly
                .iter()
                .map(|&p| pt_to_viahop(local_to_board(p, pl.pos.x, pl.pos.y, pl.rot_deg, pl.side)))
                .collect();
            push_keepout(
                &mut keepouts,
                ko.kind,
                &remapped,
                pts,
                false,
                &layer_name_to_idx,
                &phase_via_layers,
            );
        }

        for pad in &fp.pads {
            let center = pt_to_viahop(local_to_board(
                pad.pos, pl.pos.x, pl.pos.y, pl.rot_deg, pl.side,
            ));
            let world_shape = pad_to_world_shape(pad, pl, 16);
            let viahop_shape = shape_to_viahop(&world_shape);
            let mapped_layers: Vec<usize> = pad_copper_layers(pad, pl.side, &layer_names)
                .into_iter()
                .filter_map(|l| layer_name_to_idx.get(&l).copied())
                .collect();
            let net_id = if pad.kind == PadKind::Npth {
                None
            } else {
                pin_to_net
                    .get(&(pl.refdes.as_str(), pad.name.as_str()))
                    .copied()
            };
            let filter_smd = pad.kind == PadKind::Smd
                && active_layers.is_some()
                && net_id.is_none_or(|nid| is_net_ignored(&net_names[nid]));

            let mut layer_shapes = Vec::new();
            let mut bbox: Option<BBox> = None;
            let mut npth_drill_shape: Option<ResolvedShape> = None;
            if pad.kind == PadKind::Npth {
                if let Some(drill_shape) = pad_drill_world_shape(pad, pl) {
                    let hole = drill_to_viahop(&drill_shape, hole_extra_um);
                    bbox = Some(hole.bbox());
                    for l in 0..num_layers {
                        layer_shapes.push((l, hole.clone()));
                    }
                    npth_drill_shape = Some(drill_shape);
                }
            } else {
                let mut bb: Option<BBox> = None;
                for &l in &mapped_layers {
                    if filter_smd && !phase_via_layers[l] {
                        continue;
                    }
                    bb = Some(
                        bb.map_or_else(|| viahop_shape.bbox(), |b| b.union(viahop_shape.bbox())),
                    );
                    layer_shapes.push((l, viahop_shape.clone()));
                }
                if pad.kind == PadKind::Tht
                    && let Some(drill_shape) = pad_drill_world_shape(pad, pl)
                {
                    let hole = drill_to_viahop(&drill_shape, hole_extra_um);
                    for l in 0..num_layers {
                        if !mapped_layers.contains(&l) {
                            layer_shapes.push((l, hole.clone()));
                            bb = Some(bb.map_or_else(|| hole.bbox(), |b| b.union(hole.bbox())));
                        }
                    }
                }
                bbox = bb;
            }
            if layer_shapes.is_empty() {
                continue;
            }
            let is_smd = pad.kind == PadKind::Smd && layer_shapes.len() == 1;
            if is_smd
                && let Some(nid) = net_id
                && !is_net_ignored(&net_names[nid])
            {
                let pad_li = layer_shapes[0].0;
                let pad_touched_by_span = phase_via_layers[pad_li]
                    && ((net_bounds[nid].0 <= pad_li && pad_li <= net_bounds[nid].1)
                        || net_spans[nid]
                            .iter()
                            .any(|s| s.lo <= pad_li && pad_li <= s.hi));
                if pad_touched_by_span {
                    let mask_name = match layer_names[pad_li].as_str() {
                        "F.Cu" => Some("F.Mask"),
                        "B.Cu" => Some("B.Mask"),
                        _ => None,
                    };
                    let has_mask = mask_name.is_some_and(|mn| {
                        pad.layers
                            .iter()
                            .any(|raw| raw == "*.Mask" || remap_layer_for_side(raw, pl.side) == mn)
                    });
                    let pad_mask_margin =
                        pad.mask_margin_nm.unwrap_or(board.rules.mask_expansion_nm);
                    let (_, _, net_via_dia, net_via_drill) = net_bounds[nid];
                    let pad_margin_eff = if matches!(world_shape, ResolvedShape::Poly { .. })
                        && pad_mask_margin > 0
                    {
                        (pad_mask_margin as f64 * SQRT_2).ceil() as Nm
                    } else {
                        pad_mask_margin
                    };
                    let need_from_mask = net_via_drill / 2
                        + board
                            .rules
                            .min_mask_bridge_nm
                            .filter(|&v| v >= 0)
                            .unwrap_or(1_000);
                    let dam_reach = pad_margin_eff + need_from_mask;
                    let built_in_reach = def_via_r + net_via_smd_clrs[nid].max(def_via_smd);
                    let needs_dam_beyond_builtin = has_mask && dam_reach > built_in_reach;
                    let base_cap = max_safe_extra.max(0);
                    let dam_cap = (dam_reach - max_active_via_r - VIAHOP_KEEPOUT_SAFE_MARGIN_NM)
                        .max(base_cap);
                    let queue_ko = if viahop_via_at_smd {
                        let eff_margin = has_mask.then_some(pad_mask_margin).filter(|&m| m > 0);
                        let pad_allows_pofv =
                            pl_via_at_smd || pad_min_dim(&pad.shape, &world_shape) >= 1_500_000;
                        let pad_r = max_inscribed_radius(&world_shape);
                        let any_span_contained = pad_allows_pofv
                            && net_spans[nid].iter().any(|s| {
                                s.lo <= pad_li
                                    && pad_li <= s.hi
                                    && pofv_fit_for_clearance(
                                        pad_r,
                                        s.via_dia_nm,
                                        s.via_drill_nm,
                                        eff_margin,
                                    ) == PofvFit::Contained
                            });
                        if any_span_contained {
                            let center_nm =
                                local_to_board(pad.pos, pl.pos.x, pl.pos.y, pl.rot_deg, pl.side);
                            pofv_pad_centers.push((pad_li, center_nm));
                            None
                        } else if max_safe_extra < 0 && pad_allows_pofv {
                            None
                        } else if needs_dam_beyond_builtin {
                            Some((dam_cap, (dam_cap > base_cap).then_some(base_cap)))
                        } else {
                            Some((base_cap, None))
                        }
                    } else if needs_dam_beyond_builtin {
                        Some((dam_cap, None))
                    } else {
                        None
                    };
                    if let Some((cap, fallback_cap)) = queue_ko {
                        let pad_mask_shape = has_mask
                            .then(|| pad_world_shape_with_margin(pad, pl, pad_mask_margin))
                            .flatten();
                        pending_pad_kos.push(PendingPadViaKo {
                            pad_li,
                            world_shape: world_shape.clone(),
                            pad_mask_shape,
                            pad_mask_margin,
                            net_via_dia,
                            net_via_drill,
                            cap,
                            fallback_cap,
                        });
                    }
                }
            }
            let is_through_hole =
                pad.kind != PadKind::Smd || layer_shapes.len() >= num_layers.min(2);
            let bbox = bbox.unwrap();
            let max_radius = ((bbox.max_x - bbox.min_x).hypot(bbox.max_y - bbox.min_y)) * 0.5;
            let id = pads.len();
            if let Some(nid) = net_id {
                net_pad_ids[nid].push(id);
            }
            if has_current_rules {
                let s = if pad.kind == PadKind::Npth {
                    npth_drill_shape.unwrap()
                } else {
                    world_shape
                };
                let bb = s.bbox();
                pad_geom.push((pad.kind, s, bb));
            }
            pads.push(Pad {
                id,
                refdes: pl.refdes.clone(),
                pin_name: pad.name.clone(),
                center,
                net_id,
                layer_shapes,
                bbox,
                is_smd,
                is_through_hole,
                max_radius,
            });
        }
    }

    let conflicts_fixed_via = |shape: &ResolvedShape, pad_li: usize| {
        board.vias.iter().any(|v| {
            let is_fixed = v.locked || v.net.is_empty() || is_net_ignored(&v.net);
            if !is_fixed {
                return false;
            }
            let touches_pad_layer =
                via_spanned_indices(&v.layers, &layer_name_to_idx, num_layers).contains(&pad_li);
            let blocks_active_fixed = v.locked
                && !v.net.is_empty()
                && !is_net_ignored(&v.net)
                && shape.dist_to_point(v.pos) <= (max_active_via_r + 10_000) as f64 + EPS_NM;
            blocks_active_fixed
                || (touches_pad_layer && shape.dist_to_circle(v.pos, v.diameter / 2) <= EPS_NM)
        })
    };
    let blocks_pofv_pad = |shape: &ResolvedShape| {
        pofv_pad_centers
            .iter()
            .any(|&(_, c)| shape.dist_to_point(c) <= (max_active_via_r + 10_000) as f64 + EPS_NM)
    };
    for p in pending_pad_kos {
        let mut ko_shape = pad_via_keepout_shape(
            &p.world_shape,
            p.pad_mask_shape.as_ref(),
            p.pad_mask_margin,
            p.net_via_dia,
            p.net_via_drill,
            board.rules.min_mask_bridge_nm,
            Some(p.cap),
        );
        let needs_fallback = p.fallback_cap.is_some()
            && (blocks_pofv_pad(&ko_shape) || conflicts_fixed_via(&ko_shape, p.pad_li));
        if needs_fallback && let Some(fb) = p.fallback_cap {
            ko_shape = pad_via_keepout_shape(
                &p.world_shape,
                p.pad_mask_shape.as_ref(),
                p.pad_mask_margin,
                p.net_via_dia,
                p.net_via_drill,
                board.rules.min_mask_bridge_nm,
                Some(fb),
            );
        }
        if !conflicts_fixed_via(&ko_shape, p.pad_li) {
            keepouts.push(pad_via_keepout(&ko_shape, vec![p.pad_li]));
        }
    }

    // Treat locked, no-net, and ignored-net copper as fixed obstacles so routed nets never short them.
    let mut fixed_segments = Vec::new();
    for (idx, t) in board.tracks.iter().enumerate() {
        if !t.locked && !t.net.is_empty() && !is_net_ignored(&t.net) {
            continue;
        }
        let Some(&layer) = layer_name_to_idx.get(&t.layer) else {
            continue;
        };
        if !phase_via_layers[layer] {
            continue;
        }
        let a = pt_to_viahop(t.a);
        let b = pt_to_viahop(t.b);
        let half_w = nm_to_um(t.width) * 0.5;
        fixed_segments.push(FixedSegment {
            layer,
            a,
            b,
            half_w,
            net_id: net_name_to_id.get(&t.net).copied(),
            bbox: BBox::from_points(&[a, b], half_w),
            is_synthetic: false,
            wire_group: Some(idx),
        });
    }

    let mut fixed_vias = Vec::new();
    for v in &board.vias {
        if !v.locked && !v.net.is_empty() && !is_net_ignored(&v.net) {
            continue;
        }
        let pos = pt_to_viahop(v.pos);
        let radius = nm_to_um(v.diameter) * 0.5;
        let drill = nm_to_um(v.drill);
        let vlayers = via_spanned_indices(&v.layers, &layer_name_to_idx, num_layers);
        if !vlayers.iter().any(|&l| phase_via_layers[l]) {
            continue;
        }
        fixed_vias.push(FixedVia {
            pos,
            radius,
            drill,
            layers: vlayers,
            net_id: net_name_to_id.get(&v.net).copied(),
            bbox: BBox::from_point(pos, radius),
        });
    }

    let hole_clr_nm = board.rules.effective_hole_clearance_nm().max(0);
    let default_clr_nm = board.rules.clearance_nm.max(0);
    let max_pad_clr_nm = net_pad_clrs
        .iter()
        .copied()
        .max()
        .unwrap_or(default_clr_nm)
        .max(hole_clr_nm);
    let layer_ctxs: Vec<TraceThermalContext> = if has_current_rules {
        layer_names
            .iter()
            .map(|l| resolve_thermal_context(board, l))
            .collect()
    } else {
        Vec::new()
    };
    let pad_grid =
        has_current_rules.then(|| NmSpatialGrid::new(pad_geom.iter().map(|g| g.2), 2_000_000));
    let mut scratch = GridQueryScratch::default();
    let mut cands = Vec::new();
    let has_custom_spans = board.has_custom_via_spans();

    let mut nets = Vec::with_capacity(net_names.len());
    let mut pad_layers_buf = Vec::new();
    let mut cand_layers_buf = Vec::new();
    let mut layer_widths = vec![0i64; num_layers];
    let mut cand_widths = Vec::with_capacity(num_layers);
    for (id, name) in net_names.into_iter().enumerate() {
        let net_def = board.nets.get(&name);
        let class_name = net_def
            .map(|d| d.class.as_str())
            .unwrap_or("Default")
            .to_string();
        let (lo, hi, eff_dia_nm, eff_drill_nm) = net_bounds[id];
        let mut eff_w = board
            .net_classes
            .get(&class_name)
            .map_or(board.rules.track_width_nm, |c| c.track_width_nm)
            .max(1);
        if let Some(dp) = board.diff_pair_for_net(&name) {
            eff_w = eff_w.max(board.diff_pair_width_nm(dp).max(1));
        }
        if let Some(ref pgrid) = pad_grid
            && let Some(req_ma) = board
                .net_max_current_ma(&name)
                .filter(|&m| m > 0.0 && m.is_finite())
        {
            pad_layers_buf.clear();
            for &pid in &net_pad_ids[id] {
                for &(li, _) in &pads[pid].layer_shapes {
                    if !pad_layers_buf.contains(&li) {
                        pad_layers_buf.push(li);
                    }
                }
            }
            let (eff_lo, eff_hi) = if active_layers.is_none() && has_custom_spans {
                assign_net_span(
                    board,
                    &name,
                    &layer_names,
                    &pad_layers_buf,
                    pad_layers_buf.len(),
                )
                .1
            } else {
                (lo, hi)
            };
            let can_switch = net_can_switch(&pad_layers_buf, &signal_layers, eff_lo, eff_hi);
            cand_layers_buf.clear();
            for &sl in &signal_layers {
                if pad_layers_buf.is_empty()
                    || pad_layers_buf.contains(&sl)
                    || (can_switch && eff_lo <= sl && sl <= eff_hi)
                {
                    cand_layers_buf.push(sl);
                }
            }
            let dt = board.net_max_temp_rise_c(&name);
            for &sl in &cand_layers_buf {
                layer_widths[sl] = ipc2152_min_trace_width_nm(&layer_ctxs[sl], req_ma, dt);
            }
            let all_min_w = net_min_current_width_nm(
                board,
                &name,
                cand_layers_buf.iter().map(|&sl| layer_ctxs[sl]),
            );
            let pad_min_w = net_pad_ids[id]
                .iter()
                .filter_map(|&pid| {
                    pads[pid]
                        .layer_shapes
                        .iter()
                        .filter(|&&(li, _)| cand_layers_buf.contains(&li))
                        .map(|&(li, _)| layer_widths[li])
                        .min()
                })
                .max()
                .unwrap_or(0);
            let min_curr_w = if all_min_w > pad_min_w {
                let my_clr = net_pad_clrs[id];
                let mut min_avail_w = f64::INFINITY;
                for &pid in &net_pad_ids[id] {
                    if !pads[pid].is_smd {
                        continue;
                    }
                    let (_, ref s_a, bb_a) = pad_geom[pid];
                    let li = pads[pid].layer_shapes[0].0;
                    pgrid.query_with(
                        bb_a.expand(all_min_w + max_pad_clr_nm),
                        &mut scratch,
                        &mut cands,
                    );
                    for &opid in &cands {
                        if opid == pid
                            || pads[opid].net_id == Some(id)
                            || !pads[opid].layer_shapes.iter().any(|&(l, _)| l == li)
                        {
                            continue;
                        }
                        let (okind, ref s_b, _) = pad_geom[opid];
                        let o_clr = if okind == PadKind::Npth {
                            my_clr.max(hole_clr_nm)
                        } else {
                            my_clr.max(
                                pads[opid]
                                    .net_id
                                    .map_or(default_clr_nm, |oid| net_pad_clrs[oid]),
                            )
                        };
                        min_avail_w = min_avail_w.min(s_a.dist_to_shape(s_b) - o_clr as f64 + 1.0);
                    }
                }
                cand_widths.clear();
                cand_widths.extend(
                    cand_layers_buf
                        .iter()
                        .map(|&sl| layer_widths[sl])
                        .filter(|&w| w >= pad_min_w && w <= all_min_w),
                );
                cand_widths.sort_unstable_by(|a, b| b.cmp(a));
                cand_widths.dedup();
                cand_widths
                    .iter()
                    .copied()
                    .find(|&w| (w as f64) <= min_avail_w)
                    .unwrap_or_else(|| {
                        if pad_min_w > 0 {
                            pad_min_w
                        } else {
                            cand_widths.last().copied().unwrap_or(all_min_w)
                        }
                    })
            } else {
                all_min_w
            };
            eff_w = eff_w.max(min_curr_w);
        }
        let rules = build_net_rules(
            board,
            &class_name,
            eff_w,
            lo,
            hi,
            eff_dia_nm,
            eff_drill_nm,
            (
                v_floor(id, surf_pad),
                v_floor(id, surf_via_wire),
                v_floor(id, surf_via_via),
                v_floor(id, surf_via_smd),
            ),
        );
        let ignored = is_net_ignored(&name);
        nets.push(NetInfo {
            id,
            name,
            class_name,
            pad_ids: std::mem::take(&mut net_pad_ids[id]),
            rules,
            ignored,
        });
    }

    // Only dedicated plane layers map to FixedPlane so signal-layer dynamic pours don't block routing.
    let mut planes = Vec::new();
    let make_plane = |layer_name: &str, net: &str, pts: &[Pt]| -> Option<FixedPlane> {
        let &layer = layer_name_to_idx.get(layer_name)?;
        if pts.len() < 3 || layers[layer].kind != LayerKind::Plane {
            return None;
        }
        let shape = Shape::polygon(pts.iter().map(|&p| pt_to_viahop(p)).collect());
        Some(FixedPlane {
            layer,
            net_id: net_name_to_id.get(net).copied(),
            bbox: shape.bbox(),
            shape,
        })
    };
    for pour in &board.pours {
        if let Some(fp) = make_plane(&pour.layer, &pour.net, &pour.outline) {
            planes.push(fp);
        }
    }
    if planes.is_empty() {
        for fp in &board.filled_pours {
            for poly in &fp.polys {
                if let Some(p) = make_plane(&fp.layer, &fp.net, &poly.outer) {
                    planes.push(p);
                }
            }
        }
    }
    let (mask_planes, mask_keepouts) = collect_mask_guards(
        board,
        &layer_names,
        &signal_layers,
        &phase_via_layers,
        &net_name_to_id,
        &pin_to_net,
        &nets,
    );
    planes.extend(mask_planes);
    keepouts.extend(mask_keepouts);

    let boundary: Vec<Point> = board.outline.iter().map(|&p| pt_to_viahop(p)).collect();
    let mut bounds = if boundary.len() >= 3 {
        BBox::from_points(&boundary, 0.0)
    } else if !pads.is_empty() {
        let mut b = pads[0].bbox;
        for p in &pads[1..] {
            b = b.union(p.bbox);
        }
        b.expand(2000.0)
    } else {
        BBox::new(0.0, 0.0, 10_000.0, 10_000.0)
    };
    for p in &pads {
        bounds = bounds.union(p.bbox);
    }
    for pl in &planes {
        if signal_layers.contains(&pl.layer) {
            bounds = bounds.union(pl.bbox);
        }
    }
    for ko in &keepouts {
        bounds = bounds.union(ko.bbox);
    }

    let pad_index = build_grid(bounds, &pads, |p| Some(p.bbox));
    let keepout_index = build_grid(bounds, &keepouts, |k| Some(k.bbox));
    let fixed_seg_index = build_grid(bounds, &fixed_segments, |s| Some(s.bbox));
    let fixed_via_index = build_grid(bounds, &fixed_vias, |v| Some(v.bbox));
    let fixed_plane_index = build_grid(bounds, &planes, |pl| {
        signal_layers.contains(&pl.layer).then_some(pl.bbox)
    });

    let hole_to_hole_um = nm_to_um(board.rules.hole_to_hole_nm.max(0));
    let edge_clearance_um = Some(nm_to_um(board.rules.edge_clearance_nm.max(0)));
    let max_net_clearance = nets.iter().fold(100.0_f64, |acc, n| {
        let r = &n.rules;
        acc.max(r.clearance)
            .max(r.via_wire)
            .max(r.via_via)
            .max(r.via_smd)
    });

    Ok(ViahopBoard {
        layer_names,
        signal_layers,
        layer_name_to_idx,
        boundary,
        bounds,
        pads,
        keepouts,
        fixed_segments,
        fixed_vias,
        planes,
        nets,
        net_name_to_id,
        via_at_smd: viahop_via_at_smd,
        hole_to_hole_um,
        edge_clearance_um,
        max_net_clearance,
        pad_index,
        keepout_index,
        fixed_seg_index,
        fixed_via_index,
        fixed_plane_index,
    })
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use super::*;
    use crate::ir::{
        BoardSpec, DesignRules, FootprintSpec, Keepout, KeepoutKind, LayerDef, NetDef, PadDef,
        PadKind, PadShape, Placement, Side, Track, Via, mm, um,
    };

    fn test_layers_6() -> Vec<LayerDef> {
        let lt = |name: &str, kind: LayerKind, side: Option<Side>, t_nm: i64| LayerDef {
            name: name.into(),
            kind,
            side,
            thickness_nm: Some(t_nm),
        };
        vec![
            lt("F.Cu", LayerKind::Signal, Some(Side::Top), 35_000),
            lt("In1.Cu", LayerKind::Plane, None, 17_500),
            lt("In2.Cu", LayerKind::Signal, None, 17_500),
            lt("In3.Cu", LayerKind::Plane, None, 17_500),
            lt("In4.Cu", LayerKind::Signal, None, 17_500),
            lt("B.Cu", LayerKind::Signal, Some(Side::Bottom), 35_000),
        ]
    }

    fn pad_1(layers: &[&str], mask_margin_nm: Option<Nm>) -> FootprintSpec {
        FootprintSpec::Custom {
            pads: vec![PadDef {
                name: "1".into(),
                kind: PadKind::Smd,
                shape: PadShape::Circle { diameter: mm(0.6) },
                pos: Pt::new(0, 0),
                rot_deg: 0.0,
                drill_nm: None,
                drill_size_nm: None,
                layers: layers.iter().map(|&s| s.into()).collect(),
                mask_margin_nm,
                paste_margin_nm: None,
            }],
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        }
    }

    #[test]
    fn non_contiguous_phase_vboard_retains_inner_via_obstacles() {
        let spec = BoardSpec {
            name: "inner_obs".into(),
            outline: vec![
                Pt::new(0, 0),
                Pt::new(mm(20.0), 0),
                Pt::new(mm(20.0), mm(10.0)),
                Pt::new(0, mm(10.0)),
            ],
            layers: test_layers_6(),
            footprints: BTreeMap::from([
                ("PF".into(), pad_1(&["F.Cu", "F.Mask"], None)),
                ("PI".into(), pad_1(&["In2.Cu"], None)),
            ]),
            placements: vec![
                Placement {
                    refdes: "U1".into(),
                    footprint: "PF".into(),
                    pos: Pt::new(mm(3.0), mm(5.0)),
                    side: Side::Top,
                    pin_nets: BTreeMap::from([("1".into(), "PWR".into())]),
                    ..Default::default()
                },
                Placement {
                    refdes: "U2".into(),
                    footprint: "PF".into(),
                    pos: Pt::new(mm(15.0), mm(5.0)),
                    side: Side::Bottom,
                    pin_nets: BTreeMap::from([("1".into(), "PWR".into())]),
                    ..Default::default()
                },
                Placement {
                    refdes: "U3".into(),
                    footprint: "PI".into(),
                    pos: Pt::new(mm(8.0), mm(5.0)),
                    side: Side::Top,
                    pin_nets: BTreeMap::from([("1".into(), "IGN".into())]),
                    ..Default::default()
                },
            ],
            keepouts: vec![Keepout {
                kind: KeepoutKind::Via,
                layers: vec!["In2.Cu".into()],
                poly: vec![
                    Pt::new(mm(9.0), mm(2.0)),
                    Pt::new(mm(10.0), mm(2.0)),
                    Pt::new(mm(10.0), mm(8.0)),
                    Pt::new(mm(9.0), mm(8.0)),
                ],
                max_height_nm: None,
            }],
            ..Default::default()
        };
        let mut board = BoardIr::from_spec(&spec).unwrap();
        board.tracks.push(Track {
            net: "IGN".into(),
            layer: "In2.Cu".into(),
            a: Pt::new(mm(6.0), mm(2.0)),
            b: Pt::new(mm(6.0), mm(8.0)),
            width: um(150.0),
            locked: true,
        });
        board.vias.push(Via {
            net: "IGN".into(),
            pos: Pt::new(mm(7.0), mm(5.0)),
            diameter: um(300.0),
            drill: um(150.0),
            layers: ("In2.Cu".into(), "In4.Cu".into()),
            locked: true,
            tented: true,
        });
        let ignored = HashSet::from(["IGN".into()]);
        let vb = to_viahop_board_with_layers(&board, &ignored, None, Some(&[0, 5])).unwrap();
        assert!(vb.fixed_segments.iter().any(|s| s.layer == 2));
        assert!(vb.fixed_vias.iter().any(|v| v.layers.contains(&2)));
        assert!(vb.keepouts.iter().any(|k| k.layers.contains(&2)));
        assert!(
            vb.pads
                .iter()
                .any(|p| p.layer_shapes.iter().any(|&(l, _)| l == 2))
        );
    }

    #[test]
    fn excluded_outer_via_layers_enforce_voltage_and_mask_guards() {
        let spec = BoardSpec {
            name: "outer_via_guards".into(),
            outline: vec![
                Pt::new(0, 0),
                Pt::new(mm(20.0), 0),
                Pt::new(mm(20.0), mm(10.0)),
                Pt::new(0, mm(10.0)),
            ],
            layers: test_layers_6(),
            footprints: BTreeMap::from([
                ("P_EXP".into(), pad_1(&["F.Cu", "F.Mask"], Some(um(200.0)))),
                ("P_IN2".into(), pad_1(&["In2.Cu"], None)),
            ]),
            placements: vec![
                Placement {
                    refdes: "H1".into(),
                    footprint: "P_EXP".into(),
                    pos: Pt::new(mm(4.0), mm(5.0)),
                    side: Side::Top,
                    pin_nets: BTreeMap::from([("1".into(), "HV".into())]),
                    ..Default::default()
                },
                Placement {
                    refdes: "M1".into(),
                    footprint: "P_EXP".into(),
                    pos: Pt::new(mm(8.0), mm(5.0)),
                    side: Side::Top,
                    pin_nets: BTreeMap::from([("1".into(), "LV".into())]),
                    ..Default::default()
                },
                Placement {
                    refdes: "S1".into(),
                    footprint: "P_IN2".into(),
                    pos: Pt::new(mm(14.0), mm(5.0)),
                    side: Side::Top,
                    pin_nets: BTreeMap::from([("1".into(), "LV".into())]),
                    ..Default::default()
                },
            ],
            nets: BTreeMap::from([
                (
                    "HV".into(),
                    NetDef {
                        voltage_v: Some(400.0),
                        ..Default::default()
                    },
                ),
                (
                    "LV".into(),
                    NetDef {
                        voltage_v: Some(0.0),
                        ..Default::default()
                    },
                ),
            ]),
            rules: DesignRules {
                clearance_nm: um(80.0),
                mask_to_copper_nm: Some(um(60.0)),
                ..Default::default()
            },
            ..Default::default()
        };
        let board = BoardIr::from_spec(&spec).unwrap();
        let ignored = HashSet::from(["HV".into()]);
        let vb = to_viahop_board_with_layers(&board, &ignored, None, Some(&[2, 4])).unwrap();
        let hv = &vb.nets[vb.net_name_to_id["HV"]];
        let ext_clr = nm_to_um(ipc2221_min_clearance_nm(
            400.0,
            ConductorSurface::ExternalUncoated,
        ));
        let int_clr = nm_to_um(ipc2221_min_clearance_nm(400.0, ConductorSurface::Internal));
        assert!(hv.rules.clearance <= int_clr + 1e-3);
        assert!(hv.rules.via_smd >= ext_clr - 1e-3);
        assert!(
            vb.keepouts
                .iter()
                .any(|k| k.kind == ViahopKeepoutKind::Via && k.layers == [0])
        );
    }
}
