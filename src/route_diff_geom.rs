use crate::drc_layout::keepout_matches_layer;
use crate::drc_mask::MaskIndex;
use crate::drc_scene::{
    BoardEdgeIndex, KeepoutItem, PadItem, PourItem, collect_keepouts, collect_pads, collect_pours,
    compute_max_clearance, ply_spans_overlap, via_ply_span,
};
use crate::drc_voltage::VoltageCtx;
use crate::electrical::ConductorSurface;
use crate::geom::{
    EPS_NM, GridQueryScratch, SpatialGrid, pad_query_bbox, point_in_polygon, point_to_segment_dist,
    segment_to_segment_dist, segments_intersect,
};
use crate::ir::{BBoxNm, BoardIr, LayerKind, Nm, PadKind, Pt, Track, Via, same_named_net};
use crate::poly_index::indexed_shape_edge_clearance;
use crate::shapes::{PofvFit, ResolvedShape, check_pofv_fit};

pub(crate) const DIRS: [(i64, i64); 8] = [
    (1, 0),
    (1, 1),
    (0, 1),
    (-1, 1),
    (-1, 0),
    (-1, -1),
    (0, -1),
    (1, -1),
];

#[inline]
pub(crate) fn dir_unit(d: usize) -> (f64, f64) {
    let (dx, dy) = DIRS[d];
    let len = (dx as f64).hypot(dy as f64);
    (dx as f64 / len, dy as f64 / len)
}

#[inline]
pub(crate) fn left_normal(u: (f64, f64)) -> (f64, f64) {
    (-u.1, u.0)
}

#[inline]
fn track_bbox(t: &Track) -> BBoxNm {
    BBoxNm::from_pts(&[t.a, t.b]).expand(t.width / 2)
}

#[inline]
fn via_bbox(v: &Via) -> BBoxNm {
    BBoxNm::from_pt(v.pos, v.diameter / 2)
}

pub(crate) fn via_clears_via(
    board: &BoardIr,
    voltage: Option<&VoltageCtx<'_>>,
    (net_a, pos_a, dia_a, drill_a, ply_a, tented_a): (&str, Pt, Nm, Nm, (usize, usize), bool),
    (net_b, pos_b, dia_b, drill_b, ply_b, tented_b): (&str, Pt, Nm, Nm, (usize, usize), bool),
    (h2h, hole_clr, cu_layers_len): (Nm, Nm, usize),
) -> bool {
    let dist_c = pos_a.dist(pos_b);
    if ply_spans_overlap(ply_a, ply_b, cu_layers_len)
        && dist_c - ((drill_a + drill_b) as f64 * 0.5) < h2h as f64 - EPS_NM
    {
        return false;
    }
    let shares_cu = cu_layers_len <= 1 || ply_a.0.max(ply_b.0) <= ply_a.1.min(ply_b.1);
    if !shares_cu || same_named_net(net_a, net_b) {
        return true;
    }
    let mut req = board.pair_clearance(net_a, net_b, board.rules.via_to_via_nm);
    let d_req = board.pair_clearance(net_a, net_b, None).max(hole_clr);
    if let Some(v) = voltage {
        let slo = ply_a.0.max(ply_b.0);
        let shi = ply_a.1.min(ply_b.1);
        let on_outer = cu_layers_len <= 1 || slo == 0 || shi + 1 == cu_layers_len;
        let surf = if !on_outer {
            ConductorSurface::Internal
        } else if !tented_a || !tented_b {
            ConductorSurface::ExternalUncoated
        } else {
            ConductorSurface::ExternalCoated
        };
        req = v.clamp_req(board, net_a, net_b, surf, req);
    }
    dist_c - ((dia_a + dia_b) as f64 * 0.5) >= req as f64 - EPS_NM
        && dist_c - ((drill_a + dia_b) as f64 * 0.5) >= d_req as f64 - EPS_NM
        && dist_c - ((dia_a + drill_b) as f64 * 0.5) >= d_req as f64 - EPS_NM
}

pub(crate) fn via_clears_track(
    board: &BoardIr,
    voltage: Option<&VoltageCtx<'_>>,
    layer: &str,
    (via_net, pos, dia, drill, via_tented): (&str, Pt, Nm, Nm, bool),
    (tr_net, a, b, width): (&str, Pt, Pt, Nm),
    hole_clr: Nm,
) -> bool {
    let base_req = board.pair_clearance(via_net, tr_net, board.rules.via_to_track_nm);
    let req = voltage.map_or(base_req, |v| {
        let (surf, _) = v.surface(layer, !via_tented && v.is_outer(layer), false);
        v.clamp_req(board, via_net, tr_net, surf, base_req)
    });
    let d_req = board.pair_clearance(via_net, tr_net, None).max(hole_clr);
    let d = point_to_segment_dist(pos, a, b);
    d - (dia + width) as f64 * 0.5 >= req as f64 - EPS_NM
        && d - (drill + width) as f64 * 0.5 >= d_req as f64 - EPS_NM
}

pub(crate) struct DiffScene<'a> {
    pub board: &'a BoardIr,
    pub cu_layers: &'a [String],
    pub signal_layers: Vec<String>,
    pub voltage: Option<VoltageCtx<'a>>,
    pub edge_idx: Option<BoardEdgeIndex>,
    pub pads: Vec<PadItem>,
    pub pad_grid: SpatialGrid,
    pub keepouts: Vec<KeepoutItem>,
    pub keepout_grid: SpatialGrid,
    pub plane_pours: Vec<PourItem<'a>>,
    pub tracks: Vec<Track>,
    pub track_grid: SpatialGrid,
    pub vias: Vec<Via>,
    pub via_grid: SpatialGrid,
    pub mask_to_copper: Option<Nm>,
    top_masks: Option<MaskIndex>,
    bot_masks: Option<MaskIndex>,
    pub via_at_smd: bool,
    pub max_clr: Nm,
    scratch: GridQueryScratch,
    cands: Vec<usize>,
}

impl<'a> DiffScene<'a> {
    pub(crate) fn new(
        board: &'a BoardIr,
        cu_layers: &'a [String],
        tracks: Vec<Track>,
        vias: Vec<Via>,
        via_at_smd: Option<bool>,
    ) -> Self {
        let eff_layers = board.effective_layers();
        let mut signal_layers: Vec<String> = eff_layers
            .iter()
            .filter(|l| l.kind != LayerKind::Plane)
            .map(|l| l.name.clone())
            .collect();
        if signal_layers.is_empty() {
            signal_layers = cu_layers.to_vec();
        }
        let pads = collect_pads(board, cu_layers);
        let keepouts = collect_keepouts(board);
        // Only dedicated LayerKind::Plane pours can constrain tracks; signal pours refill around routes.
        let has_plane_sig = signal_layers.iter().any(|sl| {
            eff_layers
                .iter()
                .any(|l| l.name == *sl && l.kind == LayerKind::Plane)
        });
        let plane_pours: Vec<PourItem<'a>> = if has_plane_sig {
            collect_pours(board)
                .into_iter()
                .filter(|p| {
                    eff_layers
                        .iter()
                        .any(|l| l.name == p.layer && l.kind == LayerKind::Plane)
                })
                .collect()
        } else {
            Vec::new()
        };
        let voltage = VoltageCtx::new(board, cu_layers);
        let max_clr = compute_max_clearance(board, &plane_pours)
            .max(voltage.as_ref().map_or(0, |v| v.max_v_clr_nm));
        let (mask_to_copper, top_masks, bot_masks) =
            MaskIndex::build_pair(board, cu_layers, &pads, None);
        Self {
            board,
            cu_layers,
            signal_layers,
            voltage,
            edge_idx: BoardEdgeIndex::new(board),
            pad_grid: SpatialGrid::new(
                pads.iter()
                    .map(|p| pad_query_bbox(p.bbox, p.drill_shape.as_ref())),
                2_000_000,
            ),
            pads,
            keepout_grid: SpatialGrid::new(keepouts.iter().map(|k| k.bbox), 2_000_000),
            keepouts,
            plane_pours,
            track_grid: SpatialGrid::new(tracks.iter().map(track_bbox), 2_000_000),
            tracks,
            via_grid: SpatialGrid::new(vias.iter().map(via_bbox), 2_000_000),
            vias,
            mask_to_copper,
            top_masks,
            bot_masks,
            via_at_smd: via_at_smd.unwrap_or(board.rules.via_at_smd),
            max_clr,
            scratch: GridQueryScratch::default(),
            cands: Vec::new(),
        }
    }

    pub(crate) fn copper_checkpoint(&self) -> (usize, usize) {
        (self.tracks.len(), self.vias.len())
    }

    pub(crate) fn rollback_copper(&mut self, (nt, nv): (usize, usize)) {
        if self.tracks.len() != nt {
            self.tracks.truncate(nt);
            self.track_grid = SpatialGrid::new(self.tracks.iter().map(track_bbox), 2_000_000);
        }
        if self.vias.len() != nv {
            self.vias.truncate(nv);
            self.via_grid = SpatialGrid::new(self.vias.iter().map(via_bbox), 2_000_000);
        }
    }

    pub(crate) fn add_committed_copper(&mut self, tracks: &[Track], vias: &[Via]) {
        self.tracks.extend_from_slice(tracks);
        self.vias.extend_from_slice(vias);
        self.track_grid = SpatialGrid::new(self.tracks.iter().map(track_bbox), 2_000_000);
        self.via_grid = SpatialGrid::new(self.vias.iter().map(via_bbox), 2_000_000);
    }

    fn clears_edge(&self, shape: &ResolvedShape) -> bool {
        let Some(ref edge) = self.edge_idx else {
            return true;
        };
        let ec = self.board.rules.edge_clearance_nm;
        let (dist, off) = indexed_shape_edge_clearance(shape, &edge.outline, &edge.cutouts, ec);
        !off && dist >= ec as f64 - EPS_NM
    }

    pub(crate) fn capsule_clean(
        &mut self,
        pos_net: &str,
        partner_net: Option<&str>,
        layer_idx: usize,
        a: Pt,
        b: Pt,
        radius: Nm,
    ) -> bool {
        self.capsule_clean_inner(pos_net, partner_net, layer_idx, a, b, radius, false)
    }

    pub(crate) fn capsule_clean_anchor(
        &mut self,
        pos_net: &str,
        partner_net: Option<&str>,
        layer_idx: usize,
        a: Pt,
        b: Pt,
        radius: Nm,
    ) -> bool {
        self.capsule_clean_inner(pos_net, partner_net, layer_idx, a, b, radius, true)
    }

    #[allow(clippy::too_many_arguments)]
    fn capsule_clean_inner(
        &mut self,
        pos_net: &str,
        partner_net: Option<&str>,
        layer_idx: usize,
        a: Pt,
        b: Pt,
        radius: Nm,
        skip_pair_pad_b2: bool,
    ) -> bool {
        let layer = self.signal_layers[layer_idx].as_str();
        let is_corridor = partner_net.is_some();
        let shape = ResolvedShape::Capsule { a, b, radius };
        let seg_bb = shape.bbox();
        if !self.clears_edge(&shape) {
            return false;
        }
        self.keepout_grid
            .query_with(seg_bb, &mut self.scratch, &mut self.cands);
        for &ki in &self.cands {
            let ko = &self.keepouts[ki];
            if ko.kind.blocks_tracks()
                && keepout_matches_layer(&ko.layers, layer)
                && (point_in_polygon(a, &ko.poly)
                    || point_in_polygon(b, &ko.poly)
                    || shape.dist_to_shape(&ko.shape) < -EPS_NM)
            {
                return false;
            }
        }
        let pair_clr = partner_net.map_or_else(
            || self.board.net_clearance(pos_net),
            |p| {
                self.board
                    .net_clearance(pos_net)
                    .max(self.board.net_clearance(p))
            },
        );
        let hole_clr = self.board.rules.effective_hole_clearance_nm();
        let q_bb = seg_bb.expand(self.max_clr + self.mask_to_copper.unwrap_or(0));
        let net_pair_clr = |other: &str, ov: Option<Nm>| match partner_net {
            Some(p) => self
                .board
                .pair_clearance(pos_net, other, ov)
                .max(self.board.pair_clearance(p, other, ov)),
            None => self.board.pair_clearance(pos_net, other, ov),
        };
        let clamp_v = |other: &str, exp_other: bool, mut req: Nm| -> Nm {
            if let Some(ref v) = self.voltage {
                let (surf, _) = v.surface(layer, false, exp_other);
                if !same_named_net(pos_net, other) {
                    req = v.clamp_req(self.board, pos_net, other, surf, req);
                }
                if let Some(p) = partner_net
                    && !same_named_net(p, other)
                {
                    req = v.clamp_req(self.board, p, other, surf, req);
                }
            }
            req
        };

        self.pad_grid
            .query_with(q_bb, &mut self.scratch, &mut self.cands);
        for &pi in &self.cands {
            let pad = &self.pads[pi];
            if pad.kind == PadKind::Npth {
                if let Some(ref dshape) = pad.drill_shape
                    && dshape.dist_to_shape(&shape) < pair_clr.max(hole_clr) as f64 - EPS_NM
                {
                    return false;
                }
                continue;
            }
            if !is_corridor && same_named_net(pos_net, &pad.net) {
                continue;
            }
            let same_layer = pad.layers.iter().any(|l| l == layer);
            if !same_layer && pad.kind != PadKind::Tht {
                continue;
            }
            let is_pair_pad = same_named_net(pos_net, &pad.net)
                || partner_net.is_some_and(|p| same_named_net(p, &pad.net));
            let exp_pad = !(skip_pair_pad_b2 && is_pair_pad)
                && self
                    .voltage
                    .as_ref()
                    .is_some_and(|v| v.pad_exposed(pad, layer));
            let req = clamp_v(&pad.net, exp_pad, net_pair_clr(&pad.net, None));
            if same_layer
                && seg_bb.expand(req).intersects(pad.bbox)
                && pad.shape.dist_to_shape(&shape) < req as f64 - EPS_NM
            {
                return false;
            }
            if pad.kind == PadKind::Tht
                && let Some(ref dshape) = pad.drill_shape
            {
                let d_req = if same_layer {
                    req.max(hole_clr)
                } else {
                    clamp_v(
                        &pad.net,
                        !(skip_pair_pad_b2 && is_pair_pad),
                        req.max(hole_clr),
                    )
                };
                if dshape.dist_to_shape(&shape) < d_req as f64 - EPS_NM {
                    return false;
                }
            }
        }

        self.track_grid
            .query_with(q_bb, &mut self.scratch, &mut self.cands);
        for &ti in &self.cands {
            let tr = &self.tracks[ti];
            if tr.layer != layer || (!is_corridor && same_named_net(pos_net, &tr.net)) {
                continue;
            }
            let base_req = if !is_corridor
                && let Some(rule) = self.board.diff_pair_for_nets(pos_net, &tr.net)
            {
                self.board.diff_pair_gap_nm(rule)
            } else {
                net_pair_clr(&tr.net, None)
            };
            let req = clamp_v(&tr.net, false, base_req);
            if seg_bb.expand(req).intersects(track_bbox(tr))
                && shape.dist_to_capsule(tr.a, tr.b, tr.width / 2) < req as f64 - EPS_NM
            {
                return false;
            }
        }

        self.via_grid
            .query_with(q_bb, &mut self.scratch, &mut self.cands);
        for &vi in &self.cands {
            let v = &self.vias[vi];
            if (!is_corridor && same_named_net(pos_net, &v.net))
                || !v.touches_layer(layer, &self.board.layers)
            {
                continue;
            }
            let exposed = self
                .voltage
                .as_ref()
                .is_some_and(|vc| !v.tented && vc.is_outer(layer));
            let req = clamp_v(
                &v.net,
                exposed,
                net_pair_clr(&v.net, self.board.rules.via_to_track_nm),
            );
            let d_req = net_pair_clr(&v.net, None).max(hole_clr);
            if seg_bb.expand(req.max(d_req)).intersects(via_bbox(v))
                && (shape.dist_to_circle(v.pos, v.diameter / 2) < req as f64 - EPS_NM
                    || shape.dist_to_circle(v.pos, v.drill / 2) < d_req as f64 - EPS_NM)
            {
                return false;
            }
        }

        for pour in &self.plane_pours {
            if pour.layer != layer
                || same_named_net(pour.net, pos_net)
                || partner_net.is_some_and(|p| same_named_net(pour.net, p))
            {
                continue;
            }
            let base_req = match partner_net {
                Some(p) => self
                    .board
                    .pour_pair_clearance(pour.net, pour.clearance_override, pos_net)
                    .max(
                        self.board
                            .pour_pair_clearance(pour.net, pour.clearance_override, p),
                    ),
                None => self
                    .board
                    .pour_pair_clearance(pour.net, pour.clearance_override, pos_net),
            };
            let req = clamp_v(pour.net, false, base_req);
            if seg_bb.expand(req).intersects(pour.bbox)
                && pour.indexed.dist_to_shape_bounded(&shape, req) < req as f64 - EPS_NM
            {
                return false;
            }
        }

        if let Some(m2c) = self.mask_to_copper {
            let masks = match layer {
                "F.Cu" => self.top_masks.as_ref(),
                "B.Cu" => self.bot_masks.as_ref(),
                _ => None,
            };
            if let Some(mg) = masks
                && mg.collides(
                    &shape,
                    seg_bb,
                    m2c,
                    |m_net| {
                        same_named_net(pos_net, m_net)
                            || partner_net.is_some_and(|p| same_named_net(p, m_net))
                    },
                    &mut self.scratch,
                    &mut self.cands,
                )
            {
                return false;
            }
        }
        true
    }

    pub(crate) fn single_via_clean(
        &mut self,
        net: &str,
        pos: Pt,
        dia: Nm,
        drill: Nm,
        ply_span: (usize, usize),
    ) -> bool {
        let shape = ResolvedShape::Circle {
            center: pos,
            radius: dia / 2,
        };
        let via_bb = shape.bbox();
        if !self.clears_edge(&shape) {
            return false;
        }
        let n_cu = self.cu_layers.len();
        let lo = ply_span.0.min(n_cu.saturating_sub(1));
        let hi = ply_span.1.min(n_cu.saturating_sub(1));
        let span_layers = if n_cu > 0 {
            &self.cu_layers[lo..=hi]
        } else {
            &[]
        };
        self.keepout_grid
            .query_with(via_bb, &mut self.scratch, &mut self.cands);
        for &ki in &self.cands {
            let ko = &self.keepouts[ki];
            if ko.kind.blocks_vias()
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
        let hole_clr = self.board.rules.effective_hole_clearance_nm();
        let h2h = self.board.rules.hole_to_hole_nm;
        let q_bb = via_bb.expand(self.max_clr + self.mask_to_copper.unwrap_or(0));

        self.pad_grid
            .query_with(q_bb, &mut self.scratch, &mut self.cands);
        for &pi in &self.cands {
            let pad = &self.pads[pi];
            if let Some(ref dshape) = pad.drill_shape
                && dshape.dist_to_circle(pos, drill / 2) < h2h as f64 - EPS_NM
            {
                return false;
            }
            if pad.kind == PadKind::Npth {
                if let Some(ref dshape) = pad.drill_shape {
                    let dc_req = self.board.net_clearance(net).max(hole_clr);
                    if dshape.dist_to_circle(pos, dia / 2) < dc_req as f64 - EPS_NM {
                        return false;
                    }
                }
                continue;
            }
            let shares_cu = span_layers
                .iter()
                .any(|cl| pad.layers.iter().any(|l| l == cl));
            if same_named_net(net, &pad.net) {
                if shares_cu && pad.kind == PadKind::Smd {
                    let eff_margin = span_layers
                        .iter()
                        .filter(|cl| pad.layers.iter().any(|l| l == *cl))
                        .filter_map(|cl| {
                            pad.effective_nsmd_margin(cl, self.board.rules.mask_expansion_nm)
                        })
                        .max();
                    let pofv_ok = match check_pofv_fit(&pad.shape, pos, dia, drill, eff_margin) {
                        PofvFit::NotInPad => true,
                        _ if !self.via_at_smd && pad.min_dim_nm < 1_500_000 => false,
                        PofvFit::DrillBreakout { .. } => false,
                        PofvFit::NsmdOverhang {
                            breaches_mask: true,
                            ..
                        } if self.via_at_smd => false,
                        PofvFit::Contained | PofvFit::NsmdOverhang { .. } => true,
                    };
                    if !pofv_ok {
                        return false;
                    }
                }
                continue;
            }
            let d_req = self.board.pair_clearance(net, &pad.net, None).max(hole_clr);
            if shares_cu {
                let rule_ov = (pad.kind == PadKind::Smd)
                    .then_some(self.board.rules.via_to_smd_nm)
                    .flatten();
                let base_req = self.board.pair_clearance(net, &pad.net, rule_ov);
                let req = self
                    .voltage
                    .as_ref()
                    .and_then(|v| {
                        v.worst_shared_surface_and_layer(
                            span_layers
                                .iter()
                                .filter(|cl| pad.layers.iter().any(|l| l == *cl))
                                .map(String::as_str),
                            |_| false,
                            |l| v.pad_exposed(pad, l),
                        )
                        .map(|(_, surf, _)| v.clamp_req(self.board, net, &pad.net, surf, base_req))
                    })
                    .unwrap_or(base_req);
                if via_bb.expand(req).intersects(pad.bbox)
                    && pad.shape.dist_to_circle(pos, dia / 2) < req as f64 - EPS_NM
                {
                    return false;
                }
                if pad.shape.dist_to_circle(pos, drill / 2) < d_req as f64 - EPS_NM {
                    return false;
                }
            }
            if pad.kind == PadKind::Tht
                && let Some(ref dshape) = pad.drill_shape
            {
                let v_d_req = self
                    .voltage
                    .as_ref()
                    .and_then(|v| {
                        v.worst_shared_surface_and_layer(
                            span_layers
                                .iter()
                                .filter(|cl| !pad.layers.iter().any(|l| l == *cl))
                                .map(String::as_str),
                            |_| false,
                            |_| true,
                        )
                        .map(|(_, surf, _)| v.clamp_req(self.board, net, &pad.net, surf, d_req))
                    })
                    .unwrap_or(d_req);
                if dshape.dist_to_circle(pos, dia / 2) < v_d_req as f64 - EPS_NM {
                    return false;
                }
            }
        }

        self.track_grid
            .query_with(q_bb, &mut self.scratch, &mut self.cands);
        for &ti in &self.cands {
            let tr = &self.tracks[ti];
            if same_named_net(net, &tr.net) || !span_layers.iter().any(|cl| cl == &tr.layer) {
                continue;
            }
            if via_bb.expand(self.max_clr).intersects(track_bbox(tr))
                && !via_clears_track(
                    self.board,
                    self.voltage.as_ref(),
                    &tr.layer,
                    (net, pos, dia, drill, true),
                    (&tr.net, tr.a, tr.b, tr.width),
                    hole_clr,
                )
            {
                return false;
            }
        }

        self.via_grid
            .query_with(q_bb, &mut self.scratch, &mut self.cands);
        for &vi in &self.cands {
            let v = &self.vias[vi];
            let v_ply = via_ply_span(v, self.cu_layers, &self.board.layers);
            if !via_clears_via(
                self.board,
                self.voltage.as_ref(),
                (net, pos, dia, drill, ply_span, true),
                (&v.net, v.pos, v.diameter, v.drill, v_ply, v.tented),
                (h2h, hole_clr, n_cu),
            ) {
                return false;
            }
        }

        if let Some(m2c) = self.mask_to_copper {
            let check_top = ply_span.0 == 0;
            let check_bot = n_cu > 0 && ply_span.1 + 1 == n_cu;
            for mg in [
                check_top.then_some(self.top_masks.as_ref()).flatten(),
                check_bot.then_some(self.bot_masks.as_ref()).flatten(),
            ]
            .into_iter()
            .flatten()
            {
                if mg.collides(
                    &shape,
                    via_bb,
                    m2c,
                    |m_net| same_named_net(net, m_net),
                    &mut self.scratch,
                    &mut self.cands,
                ) {
                    return false;
                }
            }
        }
        true
    }
}

/// Single-pass centerline offsetting; returns empty if any segment reverses (miter inversion).
pub(crate) fn offset_centerline(pts: &[Pt], offset: f64) -> Vec<Pt> {
    let mut out = Vec::with_capacity(pts.len());
    let mut prev_pt: Option<Pt> = None;
    let mut prev_u: Option<(f64, f64)> = None;
    let mut prev_orig: Option<Pt> = None;
    for &p in pts {
        let Some(a) = prev_orig else {
            prev_orig = Some(p);
            continue;
        };
        let dx = (p.x - a.x) as f64;
        let dy = (p.y - a.y) as f64;
        let len = dx.hypot(dy);
        if len <= EPS_NM {
            continue;
        }
        let u = (dx / len, dy / len);
        let n = left_normal(u);
        let next_off = if let Some(u0) = prev_u {
            let n0 = left_normal(u0);
            let denom = 1.0 + u0.0 * u.0 + u0.1 * u.1;
            let (ox, oy) = if denom > 0.25 {
                (offset * (n0.0 + n.0) / denom, offset * (n0.1 + n.1) / denom)
            } else {
                (offset * n0.0, offset * n0.1)
            };
            Pt::new(a.x + ox.round() as Nm, a.y + oy.round() as Nm)
        } else {
            Pt::new(
                a.x + (n.0 * offset).round() as Nm,
                a.y + (n.1 * offset).round() as Nm,
            )
        };
        if let (Some(pp), Some(pu)) = (prev_pt, prev_u)
            && ((next_off.x - pp.x) as f64 * pu.0 + (next_off.y - pp.y) as f64 * pu.1) <= EPS_NM
        {
            return Vec::new();
        }
        out.push(next_off);
        prev_pt = Some(next_off);
        prev_u = Some(u);
        prev_orig = Some(p);
    }
    if let (Some(last), Some(pp), Some(pu)) = (prev_orig, prev_pt, prev_u) {
        let nl = left_normal(pu);
        let end_off = Pt::new(
            last.x + (nl.0 * offset).round() as Nm,
            last.y + (nl.1 * offset).round() as Nm,
        );
        if ((end_off.x - pp.x) as f64 * pu.0 + (end_off.y - pp.y) as f64 * pu.1) <= EPS_NM {
            return Vec::new();
        }
        out.push(end_off);
    }
    if out.len() < 2 {
        return Vec::new();
    }
    out
}

/// Verifies that emitted tracks and vias of one differential pair are clean against scene and each other.
pub(crate) fn verify_emitted_pair(
    scene: &mut DiffScene<'_>,
    pos_net: &str,
    neg_net: &str,
    layer_gaps: &[Nm],
    tracks: &[Track],
    vias: &[Via],
) -> bool {
    let mut pos_tracks: Vec<&Track> = Vec::new();
    let mut neg_tracks: Vec<&Track> = Vec::new();
    for tr in tracks {
        if tr.net == pos_net {
            pos_tracks.push(tr);
        } else if tr.net == neg_net {
            neg_tracks.push(tr);
        }
        let Some(layer_idx) = scene.signal_layers.iter().position(|l| l == &tr.layer) else {
            return false;
        };
        if !scene.capsule_clean(&tr.net, None, layer_idx, tr.a, tr.b, tr.width / 2) {
            return false;
        }
    }
    for v in vias {
        let v_ply = via_ply_span(v, scene.cu_layers, &scene.board.layers);
        if !scene.single_via_clean(&v.net, v.pos, v.diameter, v.drill, v_ply) {
            return false;
        }
    }
    let hole_clr = scene.board.rules.effective_hole_clearance_nm();
    let h2h = scene.board.rules.hole_to_hole_nm;
    let n_cu = scene.cu_layers.len();

    for pt in &pos_tracks {
        let target_gap = scene
            .signal_layers
            .iter()
            .position(|l| l == &pt.layer)
            .map_or(0, |li| layer_gaps[li]);
        for nt in &neg_tracks {
            if pt.layer != nt.layer {
                continue;
            }
            let d = segment_to_segment_dist(pt.a, pt.b, nt.a, nt.b)
                - (pt.width + nt.width) as f64 * 0.5;
            if d <= 0.0 || d < target_gap as f64 - EPS_NM {
                return false;
            }
        }
    }
    for (i, va) in vias.iter().enumerate() {
        let va_ply = via_ply_span(va, scene.cu_layers, &scene.board.layers);
        for vb in vias.iter().skip(i + 1) {
            let vb_ply = via_ply_span(vb, scene.cu_layers, &scene.board.layers);
            if !via_clears_via(
                scene.board,
                scene.voltage.as_ref(),
                (&va.net, va.pos, va.diameter, va.drill, va_ply, va.tented),
                (&vb.net, vb.pos, vb.diameter, vb.drill, vb_ply, vb.tented),
                (h2h, hole_clr, n_cu),
            ) {
                return false;
            }
        }
        for tr in tracks {
            if tr.net != va.net
                && va.touches_layer(&tr.layer, &scene.board.layers)
                && !via_clears_track(
                    scene.board,
                    scene.voltage.as_ref(),
                    &tr.layer,
                    (&va.net, va.pos, va.diameter, va.drill, va.tented),
                    (&tr.net, tr.a, tr.b, tr.width),
                    hole_clr,
                )
            {
                return false;
            }
        }
    }
    for leg in [&pos_tracks, &neg_tracks] {
        for i in 0..leg.len() {
            for j in (i + 2)..leg.len() {
                if leg[i].layer == leg[j].layer
                    && leg[i].b != leg[j].a
                    && leg[i].a != leg[j].b
                    && segments_intersect(leg[i].a, leg[i].b, leg[j].a, leg[j].b)
                {
                    return false;
                }
            }
        }
    }
    true
}
