use std::collections::VecDeque;

use crate::drc::{Severity, Violation, ViolationKind};
use crate::drc_scene::{
    DrcGrids, PadItem, PourItem, TeardropItem, TrackItem, ViaItem, all_cu_mask,
};
use crate::geom::{GridQueryScratch, SpatialGrid, point_to_segment_dist, segment_to_segment_dist};
use crate::ir::{BBoxNm, BoardIr, Nm, PadKind, Pt, Via, same_named_net};
use crate::shapes::ResolvedShape;

const TOUCH_TOL_NM: f64 = 1.0;
const PRUNE_COPPER_TOL_NM: f64 = 2_000.0;
const PRUNE_PAD_NM: Nm = 2_002;
const MAX_VIA_BFS_VISITED: usize = 32;

#[derive(Clone, Copy, PartialEq, Eq)]
enum CopperNode {
    Pad(usize),
    Barrel(usize),
    Track(usize),
    Pour(usize),
    Teardrop(usize),
    Via(usize),
}

enum NodeGeom<'a> {
    Shape(&'a ResolvedShape),
    Pour(&'a PourItem<'a>),
}

pub(crate) struct CopperContext<'a> {
    cu_layers: &'a [String],
    pads: &'a [PadItem],
    tht_barrels: Vec<Option<ResolvedShape>>,
    pad_grid_override: Option<SpatialGrid>,
    vias: &'a [ViaItem],
    via_spanned_idx: Vec<Vec<usize>>,
    pours: &'a [PourItem<'a>],
    pub(crate) trusted_pour_count: usize,
    tracks: &'a [TrackItem<'a>],
    teardrops: &'a [TeardropItem<'a>],
    grids: &'a DrcGrids<'a>,
    scratch: GridQueryScratch,
    candidates: Vec<usize>,
    pub(crate) alive_tracks: Vec<bool>,
    pub(crate) alive_vias: Vec<bool>,
}

impl<'a> CopperContext<'a> {
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn new(
        board: &BoardIr,
        cu_layers: &'a [String],
        pads: &'a [PadItem],
        vias: &'a [ViaItem],
        pours: &'a [PourItem<'a>],
        tracks: &'a [TrackItem<'a>],
        teardrops: &'a [TeardropItem<'a>],
        grids: &'a DrcGrids<'a>,
    ) -> Self {
        let mut tht_barrels = Vec::with_capacity(pads.len());
        let mut barrel_exceeds_pad = false;
        for pad in pads {
            if pad.kind == PadKind::Tht
                && let Some(drill_shape) = &pad.drill_shape
                && pad.layers.len() < cu_layers.len()
            {
                let barrel = drill_shape.clone();
                if barrel.bbox().union(pad.bbox) != pad.bbox {
                    barrel_exceeds_pad = true;
                }
                tht_barrels.push(Some(barrel));
            } else {
                tht_barrels.push(None);
            }
        }
        let pad_grid_override = barrel_exceeds_pad.then(|| {
            SpatialGrid::new(
                pads.iter().enumerate().map(|(i, pad)| {
                    tht_barrels[i]
                        .as_ref()
                        .map_or(pad.bbox, |b| pad.bbox.union(b.bbox()))
                }),
                2_000_000,
            )
        });
        let via_spanned_idx = vias
            .iter()
            .map(|v| {
                Via::spanned_layers_of(&v.layers, cu_layers, &board.layers)
                    .into_iter()
                    .filter_map(|l| cu_layers.iter().position(|c| c == &l))
                    .collect()
            })
            .collect();
        Self {
            cu_layers,
            pads,
            tht_barrels,
            pad_grid_override,
            vias,
            via_spanned_idx,
            pours,
            trusted_pour_count: pours.len(),
            tracks,
            teardrops,
            grids,
            scratch: GridQueryScratch::default(),
            candidates: Vec::new(),
            alive_tracks: vec![true; tracks.len()],
            alive_vias: vec![true; vias.len()],
        }
    }

    fn pad_grid(&self) -> &SpatialGrid {
        self.pad_grid_override
            .as_ref()
            .unwrap_or(self.grids.pad_grid)
    }

    fn pad_shape_on_layer(&self, pad_idx: usize, layer: &str) -> Option<&ResolvedShape> {
        let pad = &self.pads[pad_idx];
        if pad.kind == PadKind::Npth {
            return None;
        }
        if pad.layers.iter().any(|l| l == layer) {
            return Some(&pad.shape);
        }
        if self.cu_layers.iter().any(|l| l == layer) {
            return self.tht_barrels[pad_idx].as_ref();
        }
        None
    }

    fn via_touches_layer(&self, via_idx: usize, layer: &str) -> bool {
        self.via_spanned_idx[via_idx]
            .iter()
            .any(|&li| self.cu_layers[li] == layer)
    }

    pub(crate) fn is_track_endpoint_anchored(&mut self, track_idx: usize, p: Pt) -> bool {
        self.is_track_endpoint_anchored_pours(track_idx, p, self.pours.len())
    }

    fn is_track_endpoint_anchored_pours(
        &mut self,
        track_idx: usize,
        p: Pt,
        pour_limit: usize,
    ) -> bool {
        let tr = &self.tracks[track_idx];
        if tr.net.is_empty() {
            return false;
        }
        let q = BBoxNm::from_pt(p, 2);
        let mut scratch = std::mem::take(&mut self.scratch);
        let mut cands = std::mem::take(&mut self.candidates);

        self.pad_grid().query_with(q, &mut scratch, &mut cands);
        let hit_pad = cands.iter().any(|&pi| {
            same_named_net(&self.pads[pi].net, tr.net)
                && self
                    .pad_shape_on_layer(pi, tr.layer)
                    .is_some_and(|s| s.dist_to_point(p) <= TOUCH_TOL_NM)
        });

        let hit_via = !hit_pad && {
            self.grids.via_grid.query_with(q, &mut scratch, &mut cands);
            cands.iter().any(|&vi| {
                self.alive_vias[vi]
                    && same_named_net(&self.vias[vi].net, tr.net)
                    && self.via_touches_layer(vi, tr.layer)
                    && self.vias[vi].shape.dist_to_point(p) <= TOUCH_TOL_NM
            })
        };

        let hit_pour = !hit_pad && !hit_via && {
            let pt_shape = ResolvedShape::Circle {
                center: p,
                radius: 0,
            };
            self.pours[..pour_limit].iter().any(|pour| {
                pour.layer == tr.layer
                    && same_named_net(pour.net, tr.net)
                    && pour.indexed.dist_to_shape_bounded(&pt_shape, 2) <= TOUCH_TOL_NM
            })
        };

        let hit_td = !hit_pad && !hit_via && !hit_pour && !self.teardrops.is_empty() && {
            self.grids
                .teardrop_grid
                .query_with(q, &mut scratch, &mut cands);
            cands.iter().any(|&ti| {
                let td = &self.teardrops[ti];
                td.layer == tr.layer
                    && same_named_net(td.net, tr.net)
                    && td.bbox.intersects(q)
                    && td.shape.dist_to_point(p) <= TOUCH_TOL_NM
            })
        };

        let hit_track = !hit_pad && !hit_via && !hit_pour && !hit_td && {
            if let Some(li) = tr.layer_idx {
                let (layer_idxs, layer_grid) = &self.grids.tracks_by_layer[li];
                layer_grid.query_with(q, &mut scratch, &mut cands);
                cands.iter().any(|&loc_oi| {
                    let oi = layer_idxs[loc_oi];
                    oi != track_idx
                        && self.alive_tracks[oi]
                        && same_named_net(self.tracks[oi].net, tr.net)
                        && self.tracks[oi].bbox.intersects(q)
                        && point_to_segment_dist(p, self.tracks[oi].a, self.tracks[oi].b)
                            <= TOUCH_TOL_NM
                })
            } else {
                self.grids
                    .track_grid
                    .query_with(q, &mut scratch, &mut cands);
                cands.iter().any(|&oi| {
                    oi != track_idx
                        && self.alive_tracks[oi]
                        && self.tracks[oi].layer == tr.layer
                        && same_named_net(self.tracks[oi].net, tr.net)
                        && self.tracks[oi].bbox.intersects(q)
                        && point_to_segment_dist(p, self.tracks[oi].a, self.tracks[oi].b)
                            <= TOUCH_TOL_NM
                })
            }
        };

        self.scratch = scratch;
        self.candidates = cands;
        hit_pad || hit_via || hit_pour || hit_td || hit_track
    }

    pub(crate) fn track_has_external_touch(
        &mut self,
        track_idx: usize,
        anchor: Option<Pt>,
    ) -> bool {
        let tr = &self.tracks[track_idx];
        let tol = PRUNE_COPPER_TOL_NM;
        let q = tr.bbox.expand(PRUNE_PAD_NM);
        let min_hits = if anchor.is_some() { 1 } else { 2 };
        let mut hits = 0usize;
        let mut scratch = std::mem::take(&mut self.scratch);
        let mut cands = std::mem::take(&mut self.candidates);
        let anc_pt = anchor.map(|center| ResolvedShape::Circle { center, radius: 0 });

        let mut hit = false;
        self.grids
            .track_grid
            .query_with(q, &mut scratch, &mut cands);
        for &oi in &cands {
            if oi == track_idx || !self.alive_tracks[oi] {
                continue;
            }
            let other = &self.tracks[oi];
            if other.layer != tr.layer
                || !same_named_net(other.net, tr.net)
                || !other.bbox.intersects(q)
            {
                continue;
            }
            let copper_touch = tr.shape.dist_to_shape(&other.shape) <= tol
                && anchor.is_none_or(|anc| other.shape.dist_to_point(anc) > tol);
            let centerline_touch = segment_to_segment_dist(tr.a, tr.b, other.a, other.b) <= tol
                && anchor.is_none_or(|anc| point_to_segment_dist(anc, other.a, other.b) > tol);
            if copper_touch || centerline_touch {
                hits += 1;
                if hits >= min_hits {
                    hit = true;
                    break;
                }
            }
        }

        if !hit {
            self.pad_grid().query_with(q, &mut scratch, &mut cands);
            for &pi in &cands {
                if !self.pads[pi].bbox.intersects(q)
                    && self.tht_barrels[pi]
                        .as_ref()
                        .is_none_or(|b| !b.bbox().intersects(q))
                {
                    continue;
                }
                if same_named_net(&self.pads[pi].net, tr.net)
                    && self.pad_shape_on_layer(pi, tr.layer).is_some_and(|shape| {
                        shape.dist_to_shape(&tr.shape) <= tol
                            && anchor.is_none_or(|anc| shape.dist_to_point(anc) > tol)
                    })
                {
                    hits += 1;
                    if hits >= min_hits {
                        hit = true;
                        break;
                    }
                }
            }
        }

        if !hit {
            self.grids.via_grid.query_with(q, &mut scratch, &mut cands);
            for &vi in &cands {
                if !self.alive_vias[vi] {
                    continue;
                }
                let via = &self.vias[vi];
                if !via.bbox.intersects(q) {
                    continue;
                }
                if same_named_net(&via.net, tr.net)
                    && self.via_touches_layer(vi, tr.layer)
                    && via.shape.dist_to_shape(&tr.shape) <= tol
                    && anchor.is_none_or(|anc| via.shape.dist_to_point(anc) > tol)
                {
                    hits += 1;
                    if hits >= min_hits {
                        hit = true;
                        break;
                    }
                }
            }
        }

        if !hit {
            for pour in self.pours {
                if pour.layer == tr.layer
                    && same_named_net(pour.net, tr.net)
                    && pour.bbox.intersects(q)
                    && pour.indexed.dist_to_shape_bounded(&tr.shape, PRUNE_PAD_NM) <= tol
                    && anc_pt
                        .as_ref()
                        .is_none_or(|ps| pour.indexed.dist_to_shape_bounded(ps, PRUNE_PAD_NM) > tol)
                {
                    hits += 1;
                    if hits >= min_hits {
                        hit = true;
                        break;
                    }
                }
            }
        }

        self.scratch = scratch;
        self.candidates = cands;
        hit
    }

    fn via_direct_planar_layers(&mut self, via_idx: usize) -> Vec<usize> {
        let via = &self.vias[via_idx];
        if via.net.is_empty() {
            return Vec::new();
        }
        let spanned = &self.via_spanned_idx[via_idx];
        let q = via.bbox.expand(2);
        let mut found = Vec::new();
        let mut scratch = std::mem::take(&mut self.scratch);
        let mut cands = std::mem::take(&mut self.candidates);

        self.pad_grid().query_with(q, &mut scratch, &mut cands);
        for &pi in &cands {
            if !same_named_net(&self.pads[pi].net, &via.net) || self.pads[pi].kind == PadKind::Npth
            {
                continue;
            }
            for &li in spanned {
                if found.contains(&li) {
                    continue;
                }
                if self
                    .pad_shape_on_layer(pi, &self.cu_layers[li])
                    .is_some_and(|s| s.dist_to_shape(&via.shape) <= TOUCH_TOL_NM)
                {
                    found.push(li);
                    if found.len() >= 2 {
                        break;
                    }
                }
            }
            if found.len() >= 2 {
                break;
            }
        }

        if found.len() < 2 {
            self.grids
                .track_grid
                .query_with(q, &mut scratch, &mut cands);
            for &ti in &cands {
                if !self.alive_tracks[ti] {
                    continue;
                }
                let tr = &self.tracks[ti];
                if !same_named_net(tr.net, &via.net) || !tr.bbox.intersects(q) {
                    continue;
                }
                if let Some(&li) = spanned.iter().find(|&&li| self.cu_layers[li] == tr.layer)
                    && !found.contains(&li)
                    && tr.shape.dist_to_shape(&via.shape) <= TOUCH_TOL_NM
                {
                    found.push(li);
                    if found.len() >= 2 {
                        break;
                    }
                }
            }
        }

        if found.len() < 2 {
            for pour in self.pours {
                if !same_named_net(pour.net, &via.net) || !pour.bbox.intersects(q) {
                    continue;
                }
                if let Some(&li) = spanned.iter().find(|&&li| self.cu_layers[li] == pour.layer)
                    && !found.contains(&li)
                    && pour.indexed.dist_to_shape_bounded(&via.shape, 2) <= TOUCH_TOL_NM
                {
                    found.push(li);
                    if found.len() >= 2 {
                        break;
                    }
                }
            }
        }

        if found.len() < 2 && !self.teardrops.is_empty() {
            self.grids
                .teardrop_grid
                .query_with(q, &mut scratch, &mut cands);
            for &ti in &cands {
                let td = &self.teardrops[ti];
                if !same_named_net(td.net, &via.net) || !td.bbox.intersects(q) {
                    continue;
                }
                if let Some(&li) = spanned.iter().find(|&&li| self.cu_layers[li] == td.layer)
                    && !found.contains(&li)
                    && td.shape.dist_to_shape(&via.shape) <= TOUCH_TOL_NM
                {
                    found.push(li);
                    if found.len() >= 2 {
                        break;
                    }
                }
            }
        }

        self.scratch = scratch;
        self.candidates = cands;
        found
    }

    pub(crate) fn compute_via_connected_counts(&mut self) -> Vec<usize> {
        let n = self.vias.len();
        let direct: Vec<Vec<usize>> = (0..n)
            .map(|vi| {
                if self.alive_vias[vi] {
                    self.via_direct_planar_layers(vi)
                } else {
                    Vec::new()
                }
            })
            .collect();

        let mut counts: Vec<usize> = direct.iter().map(Vec::len).collect();
        let needs_graph =
            (0..n).any(|vi| self.alive_vias[vi] && !self.vias[vi].net.is_empty() && counts[vi] < 2);
        if !needs_graph {
            return counts;
        }

        let mut via_adj = vec![Vec::new(); n];
        let mut scratch = std::mem::take(&mut self.scratch);
        let mut cands = std::mem::take(&mut self.candidates);
        for vi in 0..n {
            if !self.alive_vias[vi] || self.vias[vi].net.is_empty() {
                continue;
            }
            self.grids
                .via_grid
                .query_with(self.vias[vi].bbox.expand(2), &mut scratch, &mut cands);
            for &vj in &cands {
                if vj <= vi || !self.alive_vias[vj] {
                    continue;
                }
                if same_named_net(&self.vias[vj].net, &self.vias[vi].net)
                    && self.via_spanned_idx[vi]
                        .iter()
                        .any(|l| self.via_spanned_idx[vj].contains(l))
                    && self.vias[vi].shape.dist_to_shape(&self.vias[vj].shape) <= TOUCH_TOL_NM
                {
                    via_adj[vi].push(vj);
                    via_adj[vj].push(vi);
                }
            }
        }
        self.scratch = scratch;
        self.candidates = cands;

        let mut visited = vec![0u32; n];
        let mut stamp = 0u32;
        let mut queue = VecDeque::new();
        for vi in 0..n {
            if !self.alive_vias[vi]
                || self.vias[vi].net.is_empty()
                || counts[vi] >= 2
                || via_adj[vi].is_empty()
            {
                continue;
            }
            stamp += 1;
            visited[vi] = stamp;
            if direct[vi].len() == 1 {
                let l1 = direct[vi][0];
                queue.clear();
                for &vj in &via_adj[vi] {
                    if self.via_spanned_idx[vi]
                        .iter()
                        .any(|&l| l != l1 && self.via_spanned_idx[vj].contains(&l))
                    {
                        visited[vj] = stamp;
                        queue.push_back(vj);
                    }
                }
                while let Some(u) = queue.pop_front() {
                    if direct[u].iter().any(|&l| l != l1) {
                        counts[vi] = 2;
                        break;
                    }
                    for &w in &via_adj[u] {
                        if visited[w] != stamp {
                            visited[w] = stamp;
                            queue.push_back(w);
                        }
                    }
                }
            } else {
                // With 0 direct planar layers, vi is active iff it bridges >= 2 planar-backed via components reaching >= 2 distinct layers.
                let mut nonempty_comps = 0usize;
                let mut union_layers: Vec<usize> = Vec::new();
                for &vj in &via_adj[vi] {
                    if visited[vj] == stamp {
                        continue;
                    }
                    visited[vj] = stamp;
                    queue.clear();
                    queue.push_back(vj);
                    let mut has_planar = false;
                    while let Some(u) = queue.pop_front() {
                        for &l in &direct[u] {
                            has_planar = true;
                            if !union_layers.contains(&l) {
                                union_layers.push(l);
                            }
                        }
                        for &w in &via_adj[u] {
                            if visited[w] != stamp {
                                visited[w] = stamp;
                                queue.push_back(w);
                            }
                        }
                    }
                    if has_planar {
                        nonempty_comps += 1;
                        if nonempty_comps >= 2 && union_layers.len() >= 2 {
                            counts[vi] = 2;
                            break;
                        }
                    }
                }
            }
        }
        counts
    }

    pub(crate) fn mark_via_freed_tracks(
        &mut self,
        via_idx: usize,
        unlocked: &[bool],
        freed_end: &mut [u8],
    ) {
        let via = &self.vias[via_idx];
        let q = via.bbox.expand(2);
        let mut scratch = std::mem::take(&mut self.scratch);
        let mut cands = std::mem::take(&mut self.candidates);
        self.grids
            .track_grid
            .query_with(q, &mut scratch, &mut cands);
        for &ti in &cands {
            if !self.alive_tracks[ti] || !unlocked[ti] {
                continue;
            }
            let tr = &self.tracks[ti];
            if !same_named_net(tr.net, &via.net) || !self.via_touches_layer(via_idx, tr.layer) {
                continue;
            }
            if via.shape.dist_to_point(tr.a) <= TOUCH_TOL_NM {
                freed_end[ti] |= 1;
            }
            if via.shape.dist_to_point(tr.b) <= TOUCH_TOL_NM {
                freed_end[ti] |= 2;
            }
        }
        self.scratch = scratch;
        self.candidates = cands;
    }

    pub(crate) fn mark_track_freed_neighbors(
        &mut self,
        track_idx: usize,
        unlocked: &[bool],
        freed_end: &mut [u8],
    ) {
        let tr = &self.tracks[track_idx];
        let q = tr.bbox.expand(2);
        let mut scratch = std::mem::take(&mut self.scratch);
        let mut cands = std::mem::take(&mut self.candidates);
        if let Some(li) = tr.layer_idx {
            let (layer_idxs, layer_grid) = &self.grids.tracks_by_layer[li];
            layer_grid.query_with(q, &mut scratch, &mut cands);
            for &loc_oi in &cands {
                let oi = layer_idxs[loc_oi];
                if oi == track_idx || !self.alive_tracks[oi] || !unlocked[oi] {
                    continue;
                }
                let other = &self.tracks[oi];
                if !same_named_net(other.net, tr.net) || !other.bbox.intersects(q) {
                    continue;
                }
                if point_to_segment_dist(other.a, tr.a, tr.b) <= TOUCH_TOL_NM {
                    freed_end[oi] |= 1;
                }
                if point_to_segment_dist(other.b, tr.a, tr.b) <= TOUCH_TOL_NM {
                    freed_end[oi] |= 2;
                }
            }
        } else {
            self.grids
                .track_grid
                .query_with(q, &mut scratch, &mut cands);
            for &oi in &cands {
                if oi == track_idx || !self.alive_tracks[oi] || !unlocked[oi] {
                    continue;
                }
                let other = &self.tracks[oi];
                if other.layer != tr.layer
                    || !same_named_net(other.net, tr.net)
                    || !other.bbox.intersects(q)
                {
                    continue;
                }
                if point_to_segment_dist(other.a, tr.a, tr.b) <= TOUCH_TOL_NM {
                    freed_end[oi] |= 1;
                }
                if point_to_segment_dist(other.b, tr.a, tr.b) <= TOUCH_TOL_NM {
                    freed_end[oi] |= 2;
                }
            }
        }
        self.scratch = scratch;
        self.candidates = cands;
    }

    fn node_info(&self, node: CopperNode, full_cu_mask: u64) -> (u64, BBoxNm, NodeGeom<'_>) {
        match node {
            CopperNode::Pad(pi) => (
                self.pads[pi].layer_mask,
                self.pads[pi].bbox,
                NodeGeom::Shape(&self.pads[pi].shape),
            ),
            CopperNode::Barrel(pi) => {
                let b = self.tht_barrels[pi]
                    .as_ref()
                    .expect("barrel node has tht_barrel");
                (full_cu_mask, b.bbox(), NodeGeom::Shape(b))
            }
            CopperNode::Track(ti) => (
                self.tracks[ti].layer_mask,
                self.tracks[ti].bbox,
                NodeGeom::Shape(&self.tracks[ti].shape),
            ),
            CopperNode::Pour(pi) => (
                self.pours[pi].layer_mask,
                self.pours[pi].bbox,
                NodeGeom::Pour(&self.pours[pi]),
            ),
            CopperNode::Teardrop(tdi) => (
                self.teardrops[tdi].layer_mask,
                self.teardrops[tdi].bbox,
                NodeGeom::Shape(&self.teardrops[tdi].shape),
            ),
            CopperNode::Via(vi) => (
                self.vias[vi].layer_mask,
                self.vias[vi].bbox,
                NodeGeom::Shape(&self.vias[vi].shape),
            ),
        }
    }

    fn nodes_touch(&self, a: CopperNode, b: CopperNode, full_cu_mask: u64) -> bool {
        let (ma, ba, ga) = self.node_info(a, full_cu_mask);
        let (mb, bb, gb) = self.node_info(b, full_cu_mask);
        if (ma & mb) == 0 || !ba.expand(2).intersects(bb) {
            return false;
        }
        match (ga, gb) {
            (NodeGeom::Pour(pa), NodeGeom::Pour(pb)) => {
                pa.indexed.dist_to_pour_bounded(&pb.indexed, 2) <= TOUCH_TOL_NM
            }
            (NodeGeom::Pour(p), NodeGeom::Shape(s)) | (NodeGeom::Shape(s), NodeGeom::Pour(p)) => {
                p.indexed.dist_to_shape_bounded(s, 2) <= TOUCH_TOL_NM
            }
            (NodeGeom::Shape(sa), NodeGeom::Shape(sb)) => sa.dist_to_shape(sb) <= TOUCH_TOL_NM,
        }
    }

    fn try_add_node(
        &self,
        src: CopperNode,
        cand: CopperNode,
        full_cu_mask: u64,
        limit: usize,
        out: &mut Vec<CopperNode>,
    ) -> bool {
        if out.len() >= limit {
            return true;
        }
        if cand != src && !out.contains(&cand) && self.nodes_touch(src, cand, full_cu_mask) {
            out.push(cand);
            return out.len() >= limit;
        }
        false
    }

    fn push_touching_nodes(
        &mut self,
        src: CopperNode,
        net: &str,
        exclude_via: usize,
        full_cu_mask: u64,
        limit: usize,
        out: &mut Vec<CopperNode>,
    ) {
        if out.len() >= limit {
            return;
        }
        let (_, src_bbox, _) = self.node_info(src, full_cu_mask);
        let q = src_bbox.expand(2);
        let mut scratch = std::mem::take(&mut self.scratch);
        let mut cands = std::mem::take(&mut self.candidates);
        let mut full = false;

        self.pad_grid().query_with(q, &mut scratch, &mut cands);
        for &pi in &cands {
            if self.pads[pi].kind == PadKind::Npth || !same_named_net(&self.pads[pi].net, net) {
                continue;
            }
            if self.try_add_node(src, CopperNode::Pad(pi), full_cu_mask, limit, out) {
                full = true;
                break;
            }
            if self.tht_barrels[pi].is_some()
                && self.try_add_node(src, CopperNode::Barrel(pi), full_cu_mask, limit, out)
            {
                full = true;
                break;
            }
        }

        if !full {
            self.grids
                .track_grid
                .query_with(q, &mut scratch, &mut cands);
            for &ti in &cands {
                if !self.alive_tracks[ti] || !same_named_net(self.tracks[ti].net, net) {
                    continue;
                }
                if self.try_add_node(src, CopperNode::Track(ti), full_cu_mask, limit, out) {
                    full = true;
                    break;
                }
            }
        }

        if !full {
            for pi in 0..self.trusted_pour_count {
                if !same_named_net(self.pours[pi].net, net) {
                    continue;
                }
                if self.try_add_node(src, CopperNode::Pour(pi), full_cu_mask, limit, out) {
                    full = true;
                    break;
                }
            }
        }

        if !full && !self.teardrops.is_empty() {
            self.grids
                .teardrop_grid
                .query_with(q, &mut scratch, &mut cands);
            for &tdi in &cands {
                if !same_named_net(self.teardrops[tdi].net, net) {
                    continue;
                }
                if self.try_add_node(src, CopperNode::Teardrop(tdi), full_cu_mask, limit, out) {
                    full = true;
                    break;
                }
            }
        }

        if !full {
            self.grids.via_grid.query_with(q, &mut scratch, &mut cands);
            for &vj in &cands {
                if vj == exclude_via
                    || !self.alive_vias[vj]
                    || !same_named_net(&self.vias[vj].net, net)
                {
                    continue;
                }
                if self.try_add_node(src, CopperNode::Via(vj), full_cu_mask, limit, out) {
                    break;
                }
            }
        }

        self.scratch = scratch;
        self.candidates = cands;
    }

    // Returns false if removing `via_idx` would disconnect touching same-net copper or unanchor a neighbor track.
    pub(crate) fn via_can_prune_safely(&mut self, via_idx: usize) -> bool {
        let net = self.vias[via_idx].net.as_str();
        if net.is_empty() {
            return true;
        }
        if self.cu_layers.len() > 64 {
            return false;
        }
        let full_cu_mask = all_cu_mask(self.cu_layers);
        let mut neighbors = Vec::new();
        self.push_touching_nodes(
            CopperNode::Via(via_idx),
            net,
            via_idx,
            full_cu_mask,
            usize::MAX,
            &mut neighbors,
        );
        if neighbors.len() <= 1 {
            return true;
        }

        let mut reached = vec![false; neighbors.len()];
        reached[0] = true;
        let mut stack = vec![0usize];
        let mut reached_cnt = 1usize;
        while let Some(u) = stack.pop() {
            for v in 0..neighbors.len() {
                if !reached[v] && self.nodes_touch(neighbors[u], neighbors[v], full_cu_mask) {
                    reached[v] = true;
                    reached_cnt += 1;
                    stack.push(v);
                }
            }
        }

        let via_shape = &self.vias[via_idx].shape;
        self.alive_vias[via_idx] = false;
        let mut safe = neighbors.iter().all(|&n| match n {
            CopperNode::Track(ti) => {
                let (a, b) = (self.tracks[ti].a, self.tracks[ti].b);
                (via_shape.dist_to_point(a) > TOUCH_TOL_NM
                    || self.is_track_endpoint_anchored_pours(ti, a, self.trusted_pour_count))
                    && (via_shape.dist_to_point(b) > TOUCH_TOL_NM
                        || self.is_track_endpoint_anchored_pours(ti, b, self.trusted_pour_count))
            }
            _ => true,
        });
        if safe && reached_cnt < neighbors.len() {
            if neighbors.len() > MAX_VIA_BFS_VISITED {
                safe = false;
            } else {
                let mut visited = Vec::with_capacity(MAX_VIA_BFS_VISITED);
                let mut queue = VecDeque::new();
                for (idx, &n) in neighbors.iter().enumerate() {
                    if reached[idx] {
                        visited.push(n);
                        queue.push_back(n);
                    }
                }
                while reached_cnt < neighbors.len()
                    && visited.len() < MAX_VIA_BFS_VISITED
                    && let Some(u) = queue.pop_front()
                {
                    let before = visited.len();
                    self.push_touching_nodes(
                        u,
                        net,
                        via_idx,
                        full_cu_mask,
                        MAX_VIA_BFS_VISITED,
                        &mut visited,
                    );
                    for &w in &visited[before..] {
                        if let Some(pos) = neighbors.iter().position(|&n| n == w)
                            && !reached[pos]
                        {
                            reached[pos] = true;
                            reached_cnt += 1;
                        }
                        queue.push_back(w);
                    }
                }
                safe = reached_cnt == neighbors.len();
            }
        }
        self.alive_vias[via_idx] = true;
        safe
    }
}

/// Checks for dangling tracks (unconnected endpoints) and dangling vias (< 2 connected copper layers).
#[allow(clippy::too_many_arguments)]
pub(crate) fn check_dangling(
    board: &BoardIr,
    cu_layers: &[String],
    tracks: &[TrackItem<'_>],
    pads: &[PadItem],
    vias: &[ViaItem],
    pours: &[PourItem<'_>],
    teardrops: &[TeardropItem<'_>],
    grids: &DrcGrids<'_>,
) -> Vec<Violation> {
    let mut ctx = CopperContext::new(
        board, cu_layers, pads, vias, pours, tracks, teardrops, grids,
    );
    let mut out = Vec::new();

    for (ti, tr) in tracks.iter().enumerate() {
        let a_conn = ctx.is_track_endpoint_anchored(ti, tr.a);
        let b_conn = a_conn && ctx.is_track_endpoint_anchored(ti, tr.b);
        if !b_conn {
            let free_pt = if !a_conn { tr.a } else { tr.b };
            let net_disp = if tr.net.is_empty() {
                "<no net>"
            } else {
                tr.net
            };
            out.push(Violation {
                kind: ViolationKind::TrackDangling,
                severity: Severity::Error,
                layer: tr.layer.to_string(),
                pos_nm: free_pt,
                measured_nm: tr.a.dist(tr.b).round() as Nm,
                required_nm: 0,
                item_a: tr.label.clone(),
                item_b: None,
                net_a: tr.net.to_string(),
                net_b: String::new(),
                message: format!(
                    "{} (net {net_disp}) has unconnected endpoint on {}",
                    tr.label, tr.layer
                ),
            });
        }
    }

    let via_counts = ctx.compute_via_connected_counts();
    for (vi, (via, &connected_layers)) in vias.iter().zip(&via_counts).enumerate() {
        if connected_layers < 2 {
            let net_disp = if via.net.is_empty() {
                "<no net>"
            } else {
                &via.net
            };
            let layer = ctx.via_spanned_idx[vi]
                .first()
                .map(|&li| cu_layers[li].clone())
                .unwrap_or_else(|| via.layers.0.clone());
            out.push(Violation {
                kind: ViolationKind::ViaDangling,
                severity: Severity::Error,
                layer,
                pos_nm: via.pos,
                measured_nm: connected_layers as Nm,
                required_nm: 2,
                item_a: via.label.clone(),
                item_b: None,
                net_a: via.net.clone(),
                net_b: String::new(),
                message: format!(
                    "{} (net {net_disp}) connects only {connected_layers} copper layer(s) (< 2)",
                    via.label
                ),
            });
        }
    }
    out
}
