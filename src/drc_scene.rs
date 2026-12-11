use crate::drc::{Severity, Violation, ViolationKind};
use crate::fab_gerber::pad_world_shape_with_margin;
use crate::geom::{
    SpatialGrid, local_to_board, pad_copper_layers, pad_drill_world_shape, pad_query_bbox,
    pad_to_world_shape, point_in_polygon, point_to_polygon_dist, remap_layer_for_side,
};
use crate::ir::{
    BBoxNm, BoardIr, DesignRules, KeepoutKind, LayerDef, Nm, PadKind, PadShape, PourPoly, Pt, Via,
};
use crate::poly_index::{IndexedPour, IndexedRing};
use crate::shapes::{PofvFit, ResolvedShape, check_external_smd_mask_dam, check_pofv_fit};
use crate::zone_scene::match_pour_specs;

#[inline]
pub(crate) fn layer_mask_for_name(layer: &str, cu_layers: &[String]) -> (Option<usize>, u64) {
    let idx = cu_layers.iter().position(|l| l == layer);
    let mask = idx.filter(|&i| i < 64).map_or(0, |i| 1u64 << i);
    (idx, mask)
}

#[inline]
pub(crate) fn layer_mask_for_list(layers: &[String], cu_layers: &[String]) -> u64 {
    let mut mask = 0u64;
    for l in layers {
        if let Some(i) = cu_layers.iter().position(|c| c == l)
            && i < 64
        {
            mask |= 1u64 << i;
        }
    }
    mask
}

#[inline]
pub(crate) fn all_cu_mask(cu_layers: &[String]) -> u64 {
    if cu_layers.len() >= 64 {
        u64::MAX
    } else {
        (1u64 << cu_layers.len()) - 1
    }
}

#[inline]
pub(crate) fn ply_spans_overlap(
    a: (usize, usize),
    b: (usize, usize),
    cu_layers_len: usize,
) -> bool {
    if cu_layers_len <= 1 {
        return true;
    }
    a.0.max(b.0) < a.1.min(b.1)
}

#[inline]
pub(crate) fn cu_spans_overlap(a: (usize, usize), b: (usize, usize)) -> bool {
    a.0.max(b.0) <= a.1.min(b.1)
}

pub(crate) fn via_ply_span(via: &Via, cu_layers: &[String], layers: &[LayerDef]) -> (usize, usize) {
    if cu_layers.is_empty() {
        return (0, 0);
    }
    if via.layers.0 == "*.Cu" || via.layers.1 == "*.Cu" {
        return (0, cu_layers.len() - 1);
    }
    if let (Some(c0), Some(c1)) = (
        cu_layers.iter().position(|l| l == &via.layers.0),
        cu_layers.iter().position(|l| l == &via.layers.1),
    ) {
        return (c0.min(c1), c0.max(c1));
    }
    let mut lo = usize::MAX;
    let mut hi = 0usize;
    for (i, l) in cu_layers.iter().enumerate() {
        if Via::layers_touch(&via.layers, l, layers) {
            lo = lo.min(i);
            hi = hi.max(i);
        }
    }
    if lo <= hi {
        (lo, hi)
    } else {
        (0, cu_layers.len() - 1)
    }
}

#[derive(Clone, Copy, Default)]
pub(crate) struct NetClearance {
    explicit: Option<Nm>,
    non_default: Option<Nm>,
}

impl NetClearance {
    pub(crate) fn of(board: &BoardIr, net: &str) -> Self {
        let Some(nd) = board.nets.get(net) else {
            return Self::default();
        };
        let explicit = board.net_classes.get(&nd.class).map(|nc| nc.clearance_nm);
        let non_default = (nd.class != "Default").then_some(explicit).flatten();
        Self {
            explicit,
            non_default,
        }
    }

    #[inline]
    pub(crate) fn pair(self, other: Self, base_clr: Nm, rule_override: Option<Nm>) -> Nm {
        if let Some(ov) = rule_override {
            ov.max(self.non_default.unwrap_or(ov))
                .max(other.non_default.unwrap_or(ov))
        } else {
            base_clr
                .max(self.explicit.unwrap_or(base_clr))
                .max(other.explicit.unwrap_or(base_clr))
        }
    }

    #[inline]
    pub(crate) fn pour_pair(self, pour_clr_override: Option<Nm>, other: Self, base_clr: Nm) -> Nm {
        let base = pour_clr_override.unwrap_or_else(|| self.explicit.unwrap_or(base_clr));
        if pour_clr_override.is_some() {
            other.non_default.map_or(base, |c| base.max(c))
        } else {
            base.max(other.explicit.unwrap_or(base_clr))
        }
    }
}

pub(crate) struct PadItem {
    pub label: String,
    pub pl_idx: usize,
    pub net: String,
    pub kind: PadKind,
    pub center: Pt,
    pub shape: ResolvedShape,
    pub bbox: BBoxNm,
    pub layers: Vec<String>,
    pub layer_mask: u64,
    pub drill_size_nm: Option<[Nm; 2]>,
    pub drill_shape: Option<ResolvedShape>,
    pub annular_ring_nm: Option<Nm>,
    pub min_dim_nm: Nm,
    pub mask_margin_nm: Option<Nm>,
    pub mask_sides: u8,
    pub smd_mask_shape: Option<ResolvedShape>,
    pub via_at_smd: bool,
    pub clr: NetClearance,
}

impl PadItem {
    pub(crate) fn has_mask_on_layer(&self, layer: &str) -> bool {
        match layer {
            "F.Cu" => (self.mask_sides & 0b01) != 0,
            "B.Cu" => (self.mask_sides & 0b10) != 0,
            _ => false,
        }
    }

    /// Positive solder-mask expansion on `layer`'s side if the pad is NSMD there.
    pub(crate) fn effective_nsmd_margin(&self, layer: &str, default_mask_exp: Nm) -> Option<Nm> {
        if !self.has_mask_on_layer(layer) {
            return None;
        }
        Some(self.mask_margin_nm.unwrap_or(default_mask_exp)).filter(|&m| m > 0)
    }

    /// Expanded solder-mask opening shape for an SMD pad on `layer`'s side, if present.
    pub(crate) fn mask_shape_for_layer(&self, layer: &str) -> Option<&ResolvedShape> {
        self.has_mask_on_layer(layer)
            .then_some(self.smd_mask_shape.as_ref())
            .flatten()
    }

    pub(crate) fn via_query_bbox(&self) -> BBoxNm {
        let bb = pad_query_bbox(self.bbox, self.drill_shape.as_ref());
        self.smd_mask_shape
            .as_ref()
            .map_or(bb, |ms| bb.union(ms.bbox()))
    }

    pub(crate) fn external_smd_mask_dam(
        &self,
        layer: &str,
        pos: Pt,
        dia: Nm,
        drill: Nm,
        tented: bool,
        rules: &DesignRules,
    ) -> Option<(Nm, Nm)> {
        self.mask_shape_for_layer(layer).and_then(|ms| {
            check_external_smd_mask_dam(
                ms,
                pos,
                dia,
                drill,
                tented,
                rules.mask_expansion_nm,
                rules.min_mask_bridge_nm,
            )
        })
    }

    pub(crate) fn allows_same_net_via(
        &self,
        span_layers: &[String],
        pos: Pt,
        dia: Nm,
        drill: Nm,
        tented: bool,
        rules: &DesignRules,
    ) -> bool {
        if self.kind != PadKind::Smd {
            return true;
        }
        for layer in &self.layers {
            if !span_layers.iter().any(|cl| cl == layer) {
                continue;
            }
            let eff_margin = self.effective_nsmd_margin(layer, rules.mask_expansion_nm);
            let fit = check_pofv_fit(&self.shape, pos, dia, drill, eff_margin);
            if !fit.is_router_allowed(self.via_at_smd, self.min_dim_nm) {
                return false;
            }
            if fit == PofvFit::NotInPad
                && self
                    .external_smd_mask_dam(layer, pos, dia, drill, tented, rules)
                    .is_some()
            {
                return false;
            }
        }
        true
    }
}

pub(crate) struct TrackItem<'a> {
    pub label: String,
    pub net: &'a str,
    pub layer: &'a str,
    pub layer_idx: Option<usize>,
    pub layer_mask: u64,
    pub a: Pt,
    pub b: Pt,
    pub width: Nm,
    pub shape: ResolvedShape,
    pub bbox: BBoxNm,
    pub clr: NetClearance,
}

pub(crate) struct ViaItem {
    pub label: String,
    pub net: String,
    pub pos: Pt,
    pub dia: Nm,
    pub drill: Nm,
    pub shape: ResolvedShape,
    pub bbox: BBoxNm,
    pub layers: (String, String),
    pub layer_mask: u64,
    pub tented: bool,
    pub clr: NetClearance,
}

pub(crate) struct DrillItem {
    pub label: String,
    pub net: String,
    pub pos: Pt,
    pub shape: ResolvedShape,
    pub is_npth: bool,
    pub layers: Vec<String>,
    pub layer_mask: u64,
    pub ply_span: (usize, usize),
    pub bbox: BBoxNm,
    pub pad_idx: Option<usize>,
    pub via_idx: Option<usize>,
    pub clr: NetClearance,
}

pub(crate) struct PourItem<'a> {
    pub label: String,
    pub net: &'a str,
    pub layer: &'a str,
    pub layer_idx: Option<usize>,
    pub layer_mask: u64,
    pub poly: &'a PourPoly,
    pub bbox: BBoxNm,
    pub indexed: IndexedPour,
    pub clearance_override: Option<Nm>,
    pub clr: NetClearance,
}

pub(crate) struct KeepoutItem {
    pub label: String,
    pub owner_pl_idx: Option<usize>,
    pub kind: KeepoutKind,
    pub layers: Vec<String>,
    pub poly: Vec<Pt>,
    pub shape: ResolvedShape,
    pub bbox: BBoxNm,
    pub max_height_nm: Option<Nm>,
}

pub(crate) struct TeardropItem<'a> {
    pub label: String,
    pub net: &'a str,
    pub layer: &'a str,
    pub layer_idx: Option<usize>,
    pub layer_mask: u64,
    pub shape: ResolvedShape,
    pub bbox: BBoxNm,
    pub clr: NetClearance,
}

pub(crate) struct DrcGrids<'a> {
    pub pad_grid: &'a SpatialGrid,
    pub via_grid: SpatialGrid,
    pub track_grid: SpatialGrid,
    pub teardrop_grid: SpatialGrid,
    pub tracks_by_layer: Vec<(Vec<usize>, SpatialGrid)>,
}

pub(crate) struct DrcInputs<'a> {
    pub cu_layers: &'a [String],
    pub tracks: &'a [TrackItem<'a>],
    pub pads: &'a [PadItem],
    pub vias: &'a [ViaItem],
    pub pours: &'a [PourItem<'a>],
    pub teardrops: &'a [TeardropItem<'a>],
    pub grids: &'a DrcGrids<'a>,
    pub max_clr: Nm,
}

pub(crate) struct BoardEdgeIndex {
    pub outline: IndexedRing,
    pub cutouts: Vec<IndexedRing>,
}

impl BoardEdgeIndex {
    pub(crate) fn new(board: &BoardIr) -> Option<Self> {
        if board.outline.len() < 3 {
            return None;
        }
        Some(Self {
            outline: IndexedRing::new(&board.outline),
            cutouts: board
                .cutouts
                .iter()
                .filter(|c| c.len() >= 3)
                .map(|c| IndexedRing::new(c))
                .collect(),
        })
    }
}

pub(crate) fn pad_min_dim(shape: &PadShape, resolved: &ResolvedShape) -> Nm {
    match shape {
        PadShape::Circle { diameter } => *diameter,
        PadShape::Rect { width, height }
        | PadShape::RoundRect { width, height, .. }
        | PadShape::Oval { width, height } => (*width).min(*height),
        PadShape::Poly { .. } => {
            let b = resolved.bbox();
            b.width().min(b.height())
        }
    }
}

pub(crate) struct ClearanceHit<'a> {
    pub kind: ViolationKind,
    pub layer: &'a str,
    pub pos_nm: Pt,
    pub dist: f64,
    pub required_nm: Nm,
    pub item_a: &'a str,
    pub item_b: &'a str,
    pub net_a: &'a str,
    pub net_b: &'a str,
    pub prefix: &'a str,
}

pub(crate) fn push_clearance_violation(out: &mut Vec<Violation>, hit: ClearanceHit<'_>) {
    let meas = hit.dist.max(0.0).round() as Nm;
    let message = if hit.required_nm == 0 {
        format!(
            "{}{} intrudes on {} (0 nm clearance required)",
            hit.prefix, hit.item_a, hit.item_b
        )
    } else {
        format!(
            "{}{} to {} clearance {meas} nm < {} nm",
            hit.prefix, hit.item_a, hit.item_b, hit.required_nm
        )
    };
    out.push(Violation {
        kind: hit.kind,
        severity: Severity::Error,
        layer: hit.layer.to_string(),
        pos_nm: hit.pos_nm,
        measured_nm: meas,
        required_nm: hit.required_nm,
        item_a: hit.item_a.to_string(),
        item_b: Some(hit.item_b.to_string()),
        net_a: hit.net_a.to_string(),
        net_b: hit.net_b.to_string(),
        message,
    });
}

pub(crate) fn pad_annular_ring_nm(
    pad_shape: &PadShape,
    world_shape: &ResolvedShape,
    drill_size_nm: [Nm; 2],
    drill_shape: &ResolvedShape,
) -> Nm {
    let [dw, dh] = drill_size_nm;
    match pad_shape {
        PadShape::Circle { diameter } => (*diameter - dw.max(dh)) / 2,
        PadShape::Rect { width, height }
        | PadShape::Oval { width, height }
        | PadShape::RoundRect { width, height, .. } => ((*width - dw) / 2).min((*height - dh) / 2),
        PadShape::Poly { .. } => {
            let ResolvedShape::Poly { verts, .. } = world_shape else {
                return 0;
            };
            let wall = match drill_shape {
                ResolvedShape::Circle { center, radius } => {
                    if point_in_polygon(*center, verts) {
                        drill_shape.dist_to_polygon_edge(verts)
                    } else {
                        -(*radius as f64) - point_to_polygon_dist(*center, verts)
                    }
                }
                ResolvedShape::Capsule { a, b, radius } => {
                    if point_in_polygon(*a, verts) && point_in_polygon(*b, verts) {
                        drill_shape.dist_to_polygon_edge(verts)
                    } else {
                        -(*radius as f64)
                    }
                }
                _ => 0.0,
            };
            wall.round() as Nm
        }
    }
}

pub(crate) fn collect_pads(board: &BoardIr, cu_layers: &[String]) -> Vec<PadItem> {
    collect_pads_for_nets_with(board, cu_layers, board.rules.via_at_smd, |_| true)
}

pub(crate) fn collect_pads_with_via_at_smd(
    board: &BoardIr,
    cu_layers: &[String],
    board_via_at_smd: bool,
) -> Vec<PadItem> {
    collect_pads_for_nets_with(board, cu_layers, board_via_at_smd, |_| true)
}

pub(crate) fn collect_pads_for_nets(
    board: &BoardIr,
    cu_layers: &[String],
    pred: impl FnMut(&str) -> bool,
) -> Vec<PadItem> {
    collect_pads_for_nets_with(board, cu_layers, board.rules.via_at_smd, pred)
}

fn collect_pads_for_nets_with(
    board: &BoardIr,
    cu_layers: &[String],
    board_via_at_smd: bool,
    mut pred: impl FnMut(&str) -> bool,
) -> Vec<PadItem> {
    let mut pads = Vec::new();
    for (pl_idx, pl) in board.placements.iter().enumerate() {
        let Some(fp) = board.footprints.get(&pl.footprint) else {
            continue;
        };
        let via_at_smd = board.effective_placement_via_at_smd_with(pl, board_via_at_smd);
        for pad in &fp.pads {
            let net_str = pl.pin_nets.get(&pad.name).map_or("", String::as_str);
            if !pred(net_str) {
                continue;
            }
            let net = net_str.to_string();
            let center = local_to_board(pad.pos, pl.pos.x, pl.pos.y, pl.rot_deg, pl.side);
            let shape = pad_to_world_shape(pad, pl, 16);
            let bbox = shape.bbox();
            let layers = pad_copper_layers(pad, pl.side, cu_layers);
            let layer_mask = layer_mask_for_list(&layers, cu_layers);
            let min_dim_nm = pad_min_dim(&pad.shape, &shape);
            let drill_size_nm = pad.effective_drill_size();
            let drill_shape = pad_drill_world_shape(pad, pl);
            let annular_ring_nm = match (pad.kind, drill_size_nm, &drill_shape) {
                (PadKind::Tht, Some(ds), Some(dshape)) => {
                    Some(pad_annular_ring_nm(&pad.shape, &shape, ds, dshape))
                }
                _ => None,
            };
            let mut mask_sides = 0u8;
            for raw in &pad.layers {
                if raw == "*.Mask" {
                    mask_sides |= 0b11;
                } else {
                    match remap_layer_for_side(raw, pl.side).as_str() {
                        "F.Mask" => mask_sides |= 0b01,
                        "B.Mask" => mask_sides |= 0b10,
                        _ => {}
                    }
                }
            }
            let smd_mask_shape = (pad.kind == PadKind::Smd && mask_sides != 0)
                .then(|| {
                    pad_world_shape_with_margin(
                        pad,
                        pl,
                        pad.mask_margin_nm.unwrap_or(board.rules.mask_expansion_nm),
                    )
                })
                .flatten();
            let clr = NetClearance::of(board, &net);
            pads.push(PadItem {
                label: format!("{}.{}", pl.refdes, pad.name),
                pl_idx,
                net,
                kind: pad.kind,
                center,
                shape,
                bbox,
                layers,
                layer_mask,
                drill_size_nm,
                drill_shape,
                annular_ring_nm,
                min_dim_nm,
                mask_margin_nm: pad.mask_margin_nm,
                mask_sides,
                smd_mask_shape,
                via_at_smd,
                clr,
            });
        }
    }
    pads
}

pub(crate) fn collect_tracks<'a>(board: &'a BoardIr, cu_layers: &[String]) -> Vec<TrackItem<'a>> {
    collect_tracks_for_nets(board, cu_layers, |_| true).0
}

pub(crate) fn collect_tracks_for_nets<'a>(
    board: &'a BoardIr,
    cu_layers: &[String],
    mut pred: impl FnMut(&str) -> bool,
) -> (Vec<TrackItem<'a>>, Vec<usize>) {
    let mut items = Vec::new();
    let mut indices = Vec::new();
    for (idx, t) in board.tracks.iter().enumerate() {
        if !pred(&t.net) {
            continue;
        }
        let shape = ResolvedShape::Capsule {
            a: t.a,
            b: t.b,
            radius: t.width / 2,
        };
        let (layer_idx, layer_mask) = layer_mask_for_name(&t.layer, cu_layers);
        items.push(TrackItem {
            label: format!("track#{idx}"),
            net: &t.net,
            layer: &t.layer,
            layer_idx,
            layer_mask,
            a: t.a,
            b: t.b,
            width: t.width,
            bbox: shape.bbox(),
            shape,
            clr: NetClearance::of(board, &t.net),
        });
        indices.push(idx);
    }
    (items, indices)
}

pub(crate) fn collect_vias(board: &BoardIr, cu_layers: &[String]) -> Vec<ViaItem> {
    collect_vias_for_nets(board, cu_layers, |_| true).0
}

pub(crate) fn collect_vias_for_nets(
    board: &BoardIr,
    cu_layers: &[String],
    mut pred: impl FnMut(&str) -> bool,
) -> (Vec<ViaItem>, Vec<usize>) {
    let mut items = Vec::new();
    let mut indices = Vec::new();
    for (i, v) in board.vias.iter().enumerate() {
        if !pred(&v.net) {
            continue;
        }
        let shape = ResolvedShape::Circle {
            center: v.pos,
            radius: v.diameter / 2,
        };
        let spanned = v.spanned_layers(cu_layers, &board.layers);
        let layer_mask = layer_mask_for_list(&spanned, cu_layers);
        items.push(ViaItem {
            label: format!("via#{i}"),
            net: v.net.clone(),
            pos: v.pos,
            dia: v.diameter,
            drill: v.drill,
            bbox: shape.bbox(),
            shape,
            layers: v.layers.clone(),
            layer_mask,
            tented: v.tented,
            clr: NetClearance::of(board, &v.net),
        });
        indices.push(i);
    }
    (items, indices)
}

pub(crate) fn collect_drills(
    board: &BoardIr,
    pads: &[PadItem],
    vias: &[ViaItem],
    cu_layers: &[String],
) -> Vec<DrillItem> {
    let mut drills = Vec::new();
    let full_cu_mask = all_cu_mask(cu_layers);
    let full_ply_span = (0, cu_layers.len().saturating_sub(1));
    for (i, pad) in pads.iter().enumerate() {
        if let Some(shape) = &pad.drill_shape {
            let is_npth = pad.kind == PadKind::Npth;
            drills.push(DrillItem {
                label: pad.label.clone(),
                net: pad.net.clone(),
                pos: pad.center,
                shape: shape.clone(),
                is_npth,
                layers: cu_layers.to_vec(),
                layer_mask: full_cu_mask,
                ply_span: full_ply_span,
                bbox: shape.bbox(),
                pad_idx: Some(i),
                via_idx: None,
                clr: if is_npth {
                    NetClearance::default()
                } else {
                    pad.clr
                },
            });
        }
    }
    for (i, via) in vias.iter().enumerate() {
        if via.drill > 0 {
            let r = via.drill / 2;
            let raw_via = &board.vias[i];
            let layers = raw_via.spanned_layers(cu_layers, &board.layers);
            let ply_span = via_ply_span(raw_via, cu_layers, &board.layers);
            let shape = ResolvedShape::Circle {
                center: via.pos,
                radius: r,
            };
            drills.push(DrillItem {
                label: via.label.clone(),
                net: via.net.clone(),
                pos: via.pos,
                bbox: shape.bbox(),
                shape,
                is_npth: false,
                layer_mask: via.layer_mask,
                ply_span,
                layers,
                pad_idx: None,
                via_idx: Some(i),
                clr: via.clr,
            });
        }
    }
    drills
}

pub(crate) fn collect_pours(board: &BoardIr) -> Vec<PourItem<'_>> {
    let cu_layers = board.copper_layer_names();
    let matched = match_pour_specs(board, &board.filled_pours);
    let mut raw: Vec<(usize, &str, &str, &PourPoly, Option<Nm>)> = Vec::new();
    let mut poly_id = 0usize;
    for (fp, spec) in board.filled_pours.iter().zip(matched) {
        let spec_clr = spec.and_then(|s| s.clearance_nm);
        for poly in &fp.polys {
            if poly.outer.len() < 3 {
                continue;
            }
            raw.push((poly_id, &fp.net, &fp.layer, poly, spec_clr));
            poly_id += 1;
        }
    }
    fn build_pour_item<'a>(
        board: &'a BoardIr,
        cu_layers: &[String],
        (id, net, layer, poly, clr): (usize, &'a str, &'a str, &'a PourPoly, Option<Nm>),
    ) -> PourItem<'a> {
        let indexed = IndexedPour::new(poly);
        let bbox = indexed.outer.bbox;
        let (layer_idx, layer_mask) = layer_mask_for_name(layer, cu_layers);
        PourItem {
            label: format!("pour#{id}"),
            net,
            layer,
            layer_idx,
            layer_mask,
            poly,
            bbox,
            indexed,
            clearance_override: clr,
            clr: NetClearance::of(board, net),
        }
    }
    if raw.len() <= 1 {
        return raw
            .into_iter()
            .map(|item| build_pour_item(board, &cu_layers, item))
            .collect();
    }
    std::thread::scope(|s| {
        let cu_ref = &cu_layers;
        let handles: Vec<_> = raw
            .into_iter()
            .map(|item| s.spawn(move || build_pour_item(board, cu_ref, item)))
            .collect();
        handles
            .into_iter()
            .map(|h| h.join().expect("pour index thread panicked"))
            .collect()
    })
}

pub(crate) fn collect_teardrops<'a>(
    board: &'a BoardIr,
    cu_layers: &[String],
) -> Vec<TeardropItem<'a>> {
    collect_teardrops_for_nets(board, cu_layers, |_| true)
}

pub(crate) fn collect_teardrops_for_nets<'a>(
    board: &'a BoardIr,
    cu_layers: &[String],
    mut pred: impl FnMut(&str) -> bool,
) -> Vec<TeardropItem<'a>> {
    board
        .filled_teardrops
        .iter()
        .enumerate()
        .filter(|(_, td)| td.poly.len() >= 3 && pred(&td.net))
        .map(|(idx, td)| {
            let shape = ResolvedShape::polygon(td.poly.clone());
            let (layer_idx, layer_mask) = layer_mask_for_name(&td.layer, cu_layers);
            TeardropItem {
                label: format!("teardrop#{idx}"),
                net: &td.net,
                layer: &td.layer,
                layer_idx,
                layer_mask,
                bbox: shape.bbox(),
                shape,
                clr: NetClearance::of(board, &td.net),
            }
        })
        .collect()
}

pub(crate) fn collect_drc_grids<'a>(
    cu_layers: &[String],
    pad_grid: &'a SpatialGrid,
    vias: &[ViaItem],
    tracks: &[TrackItem<'_>],
    teardrops: &[TeardropItem<'_>],
) -> DrcGrids<'a> {
    let via_grid = SpatialGrid::new(vias.iter().map(|v| v.bbox), 2_000_000);
    let track_grid = SpatialGrid::new(tracks.iter().map(|t| t.bbox), 2_000_000);
    let teardrop_grid = SpatialGrid::new(teardrops.iter().map(|t| t.bbox), 2_000_000);
    let mut layer_indices: Vec<Vec<usize>> = vec![Vec::new(); cu_layers.len()];
    for (ti, tr) in tracks.iter().enumerate() {
        if let Some(li) = tr.layer_idx {
            layer_indices[li].push(ti);
        }
    }
    let tracks_by_layer = layer_indices
        .into_iter()
        .map(|idxs| {
            let grid = SpatialGrid::new(idxs.iter().map(|&ti| tracks[ti].bbox), 2_000_000);
            (idxs, grid)
        })
        .collect();
    DrcGrids {
        pad_grid,
        via_grid,
        track_grid,
        teardrop_grid,
        tracks_by_layer,
    }
}

pub(crate) fn collect_keepouts(board: &BoardIr) -> Vec<KeepoutItem> {
    let mut out = Vec::new();
    for (i, ko) in board.keepouts.iter().enumerate() {
        if ko.poly.len() < 3 {
            continue;
        }
        let shape = ResolvedShape::polygon(ko.poly.clone());
        out.push(KeepoutItem {
            label: format!("keepout#{i}"),
            owner_pl_idx: None,
            kind: ko.kind,
            layers: ko.layers.clone(),
            poly: ko.poly.clone(),
            bbox: shape.bbox(),
            shape,
            max_height_nm: ko.max_height_nm,
        });
    }
    for (pl_idx, pl) in board.placements.iter().enumerate() {
        let Some(fp) = board.footprints.get(&pl.footprint) else {
            continue;
        };
        for (i, ko) in fp.keepouts.iter().enumerate() {
            if ko.poly.len() < 3 {
                continue;
            }
            let world: Vec<Pt> = ko
                .poly
                .iter()
                .map(|&p| local_to_board(p, pl.pos.x, pl.pos.y, pl.rot_deg, pl.side))
                .collect();
            let shape = ResolvedShape::polygon(world.clone());
            out.push(KeepoutItem {
                label: format!("{}.keepout#{i}", pl.refdes),
                owner_pl_idx: Some(pl_idx),
                kind: ko.kind,
                layers: ko
                    .layers
                    .iter()
                    .map(|l| remap_layer_for_side(l, pl.side))
                    .collect(),
                poly: world,
                bbox: shape.bbox(),
                shape,
                max_height_nm: ko.max_height_nm,
            });
        }
    }
    out
}

pub(crate) fn compute_max_clearance(board: &BoardIr, pours: &[PourItem<'_>]) -> Nm {
    let mut m = board
        .rules
        .clearance_nm
        .max(board.rules.hole_to_hole_nm)
        .max(board.rules.effective_hole_clearance_nm())
        .max(board.rules.smd_to_smd_nm.unwrap_or(0))
        .max(board.rules.via_to_smd_nm.unwrap_or(0))
        .max(board.rules.via_to_via_nm.unwrap_or(0))
        .max(board.rules.via_to_track_nm.unwrap_or(0));
    for nc in board.net_classes.values() {
        m = m.max(nc.clearance_nm);
    }
    for dp in &board.constraints.diff_pairs {
        m = m.max(board.diff_pair_gap_nm(dp));
    }
    for p in pours {
        if let Some(c) = p.clearance_override {
            m = m.max(c);
        }
    }
    m
}
