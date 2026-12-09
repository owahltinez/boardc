use std::cmp::Reverse;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap, HashMap};

use crate::drc_scene::{PadItem, all_cu_mask, layer_mask_for_list, layer_mask_for_name};
use crate::geom::{
    EPS_NM, closest_pt_on_segment, lerp_pt, pad_query_bbox, point_to_segment_dist,
    segment_pair_midpoint, segment_to_segment_dist, segments_intersect,
};
use crate::ir::{BBoxNm, BoardIr, MatchGroupRule, Nm, PadKind, Pt, Track, Via};
use crate::poly_index::{IndexedPour, IndexedRing};
use crate::shapes::ResolvedShape;

pub(crate) type TrackSeg = (usize, Pt, Pt);
pub(crate) type ViaFlight<'a> = (&'a Via, ResolvedShape, BBoxNm, u64);
pub(crate) type PourFlight<'a> = (&'a str, u64, BBoxNm, IndexedPour);

#[derive(Clone, Copy)]
struct FlightEdge {
    to: usize,
    weight: f64,
    track_seg: Option<TrackSeg>,
}

/// Shortest-path distances and parent pointers from a single source component on one net.
pub(crate) struct FlightSearchResult<'a> {
    dist: Vec<f64>,
    prev: Vec<Option<(usize, Option<TrackSeg>)>>,
    refdes_pads: &'a HashMap<String, Vec<(usize, Pt)>>,
}

impl FlightSearchResult<'_> {
    fn best_pad_for(&self, dst: &str) -> Option<(usize, f64, Pt)> {
        self.refdes_pads
            .get(dst)?
            .iter()
            .filter_map(|&(n, c)| self.dist[n].is_finite().then_some((n, self.dist[n], c)))
            .min_by(|a, b| a.1.total_cmp(&b.1))
    }
    pub(crate) fn dist_to(&self, dst: &str) -> Option<f64> {
        self.best_pad_for(dst).map(|(_, d, _)| d)
    }
    pub(crate) fn dist_and_pos(&self, dst: &str) -> Option<(f64, Pt)> {
        self.best_pad_for(dst).map(|(_, d, p)| (d, p))
    }
    pub(crate) fn path_segments_to(&self, dst: &str) -> Vec<TrackSeg> {
        let Some((mut cur, _, _)) = self.best_pad_for(dst) else {
            return Vec::new();
        };
        let mut segs = Vec::new();
        while let Some((p, seg)) = self.prev[cur] {
            if let Some(s) = seg {
                segs.push(s);
            }
            cur = p;
        }
        segs.reverse();
        segs
    }
}

/// Split-segment copper connectivity graph for a single net.
pub(crate) struct NetFlightGraph {
    adj: Vec<Vec<FlightEdge>>,
    refdes_pads: HashMap<String, Vec<(usize, Pt)>>,
}

enum PrimKind<'a> {
    Shape(&'a ResolvedShape, &'a [String], Option<&'a Via>),
    Pour(usize, &'a str, &'a IndexedPour),
}

struct CopperPrim<'a>(usize, Pt, u64, BBoxNm, PrimKind<'a>);

impl CopperPrim<'_> {
    fn touches(&self, board: &BoardIr, layer: &str, mask: u64, use_mask: bool) -> bool {
        if use_mask {
            return (self.2 & mask) != 0;
        }
        match self.4 {
            PrimKind::Pour(_, l, _) => l == layer,
            PrimKind::Shape(_, _, Some(v)) => v.touches_layer(layer, &board.layers),
            PrimKind::Shape(_, layers, None) => layers.iter().any(|l| l == layer),
        }
    }
    fn pour_idx(&self) -> Option<usize> {
        match self.4 {
            PrimKind::Pour(idx, _, _) => Some(idx),
            PrimKind::Shape(..) => None,
        }
    }
}

fn prims_touch(
    b: &BoardIr,
    p: &CopperPrim<'_>,
    q: &CopperPrim<'_>,
    um: bool,
    cu: &[String],
) -> bool {
    if !p.3.expand(2).intersects(q.3) {
        return false;
    }
    let share = if um {
        (p.2 & q.2) != 0
    } else if let PrimKind::Pour(_, l, _) = p.4 {
        q.touches(b, l, 0, false)
    } else if let PrimKind::Pour(_, l, _) = q.4 {
        p.touches(b, l, 0, false)
    } else {
        cu.iter()
            .any(|l| p.touches(b, l, 0, false) && q.touches(b, l, 0, false))
    };
    if !share {
        return false;
    }
    match (&p.4, &q.4) {
        (PrimKind::Pour(_, _, a), PrimKind::Pour(_, _, b)) => a.dist_to_pour_bounded(b, 2) <= 1.0,
        (PrimKind::Pour(_, _, po), PrimKind::Shape(s, ..))
        | (PrimKind::Shape(s, ..), PrimKind::Pour(_, _, po)) => {
            po.dist_to_shape_bounded(s, 2) <= 1.0
        }
        (PrimKind::Shape(sa, ..), PrimKind::Shape(sb, ..)) => sa.dist_to_shape(sb) <= EPS_NM,
    }
}

fn prim_track_contact_pt(anchor: Pt, shape: &ResolvedShape, tr: &Track) -> Pt {
    let proj = closest_pt_on_segment(anchor, tr.a, tr.b);
    let tol = tr.width as f64 * 0.5 + EPS_NM;
    if shape.dist_to_point(proj) <= tol {
        return proj;
    }
    [tr.a, tr.b]
        .into_iter()
        .chain((1..16).map(|k| lerp_pt(tr.a, tr.b, k as f64 / 16.0)))
        .find(|&c| shape.dist_to_point(c) <= tol)
        .unwrap_or(proj)
}

fn ring_edges(ring: &IndexedRing) -> impl Iterator<Item = (Pt, Pt)> + '_ {
    (0..ring.pts.len()).map(move |i| (ring.pts[i], ring.pts[(i + 1) % ring.pts.len()]))
}

fn pour_track_contact_pts(pour: &IndexedPour, tr: &Track, tr_bbox: BBoxNm) -> Vec<Pt> {
    let mut pts: Vec<Pt> = [tr.a, tr.b]
        .into_iter()
        .enumerate()
        .filter(|&(i, _)| i == 0 || tr.b != tr.a)
        .filter(|&(_, p)| {
            let s = ResolvedShape::Circle {
                center: p,
                radius: tr.width / 2,
            };
            pour.dist_to_shape_bounded(&s, 2) <= 1.0
        })
        .map(|(_, p)| p)
        .collect();
    let q = tr_bbox.expand(tr.width / 2 + 2);
    let mut graze: Option<(f64, Pt)> = None;
    for ring in std::iter::once(&pour.outer).chain(&pour.holes) {
        if !ring.bbox.intersects(q) {
            continue;
        }
        for (e1, e2) in ring_edges(ring).filter(|&(a, b)| BBoxNm::from_pts(&[a, b]).intersects(q)) {
            if segments_intersect(tr.a, tr.b, e1, e2) {
                pts.push(segment_pair_midpoint(tr.a, tr.b, e1, e2));
            } else if pts.is_empty() {
                for c in [
                    closest_pt_on_segment(e1, tr.a, tr.b),
                    closest_pt_on_segment(e2, tr.a, tr.b),
                ] {
                    let d = point_to_segment_dist(c, e1, e2);
                    if graze.is_none_or(|(bd, _)| d < bd) {
                        graze = Some((d, c));
                    }
                }
            }
        }
    }
    if pts.is_empty()
        && let Some((_, p)) = graze
    {
        pts.push(p);
    }
    pts
}

fn pour_pour_contact_pt(p1: &IndexedPour, p2: &IndexedPour) -> Pt {
    for (pa, pb) in [(p1, p2), (p2, p1)] {
        if let Some(&v) = pa.outer.pts.iter().find(|&&v| {
            pb.dist_to_shape_bounded(
                &ResolvedShape::Circle {
                    center: v,
                    radius: 0,
                },
                2,
            ) <= 1.0
        }) {
            return v;
        }
    }
    let q = p1.outer.bbox.expand(2);
    for (a1, a2) in ring_edges(&p1.outer) {
        let ab = BBoxNm::from_pts(&[a1, a2]).expand(2);
        if !ab.intersects(p2.outer.bbox) {
            continue;
        }
        for (b1, b2) in ring_edges(&p2.outer) {
            let bb = BBoxNm::from_pts(&[b1, b2]);
            if bb.intersects(q)
                && ab.intersects(bb)
                && segment_to_segment_dist(a1, a2, b1, b2) <= 1.0
            {
                return segment_pair_midpoint(a1, a2, b1, b2);
            }
        }
    }
    p1.outer.bbox.center()
}

fn add_edge(adj: &mut [Vec<FlightEdge>], a: usize, b: usize, weight: f64, seg: Option<TrackSeg>) {
    if a != b {
        adj[a].push(FlightEdge {
            to: b,
            weight,
            track_seg: seg,
        });
        adj[b].push(FlightEdge {
            to: a,
            weight,
            track_seg: seg.map(|(i, p, q)| (i, q, p)),
        });
    }
}

fn intern<'t>(
    pts: &mut HashMap<(&'t str, Nm, Nm), usize>,
    adj: &mut Vec<Vec<FlightEdge>>,
    l: &'t str,
    p: Pt,
) -> usize {
    *pts.entry((l, p.x, p.y)).or_insert_with(|| {
        adj.push(Vec::new());
        adj.len() - 1
    })
}

impl NetFlightGraph {
    pub(crate) fn build<'t>(
        board: &BoardIr,
        cu_layers: &[String],
        net_pads: &[&PadItem],
        net_vias: &[ViaFlight<'t>],
        net_tracks: &[(usize, &'t Track)],
        net_pours: &[PourFlight<'t>],
    ) -> Self {
        let use_mask = cu_layers.len() <= 64;
        let full_mask = all_cu_mask(cu_layers);
        let mut refdes_pads: HashMap<String, Vec<(usize, Pt)>> = HashMap::new();
        let mut prims = Vec::with_capacity(net_pads.len() + net_vias.len() + net_pours.len());
        let mut next_node = 0usize;

        for &pad in net_pads {
            let node = next_node;
            next_node += 1;
            if pad.pl_idx < board.placements.len() {
                refdes_pads
                    .entry(board.placements[pad.pl_idx].refdes.clone())
                    .or_default()
                    .push((node, pad.center));
            }
            let bb = pad_query_bbox(pad.bbox, pad.drill_shape.as_ref());
            prims.push(CopperPrim(
                node,
                pad.center,
                pad.layer_mask,
                bb,
                PrimKind::Shape(&pad.shape, &pad.layers, None),
            ));
            // THT barrel shares the pad node across all copper layers.
            if pad.kind == PadKind::Tht
                && let Some(d) = &pad.drill_shape
                && pad.layers.len() < cu_layers.len()
            {
                prims.push(CopperPrim(
                    node,
                    pad.center,
                    full_mask,
                    d.bbox(),
                    PrimKind::Shape(d, cu_layers, None),
                ));
            }
        }
        for vf in net_vias {
            prims.push(CopperPrim(
                next_node,
                vf.0.pos,
                vf.3,
                vf.2,
                PrimKind::Shape(&vf.1, &[], Some(vf.0)),
            ));
            next_node += 1;
        }
        for (idx, pf) in net_pours.iter().enumerate() {
            prims.push(CopperPrim(
                0,
                Pt::default(),
                pf.1,
                pf.2,
                PrimKind::Pour(idx, pf.0, &pf.3),
            ));
        }

        let mut adj: Vec<Vec<FlightEdge>> = vec![Vec::new(); next_node];
        let mut pt_nodes: HashMap<(&'t str, Nm, Nm), usize> = HashMap::new();
        let mut pour_contacts: Vec<Vec<(usize, Pt)>> = vec![Vec::new(); net_pours.len()];

        for i in 0..prims.len() {
            for j in (i + 1)..prims.len() {
                let (pa, pb) = (&prims[i], &prims[j]);
                if (pa.pour_idx().is_none() && pb.pour_idx().is_none() && pa.0 == pb.0)
                    || !prims_touch(board, pa, pb, use_mask, cu_layers)
                {
                    continue;
                }
                match (pa.pour_idx(), pb.pour_idx()) {
                    (None, None) => add_edge(&mut adj, pa.0, pb.0, pa.1.dist(pb.1), None),
                    (None, Some(po)) => pour_contacts[po].push((pa.0, pa.1)),
                    (Some(po), None) => pour_contacts[po].push((pb.0, pb.1)),
                    (Some(p1), Some(p2)) => {
                        let c = pour_pour_contact_pt(&net_pours[p1].3, &net_pours[p2].3);
                        let n = intern(&mut pt_nodes, &mut adj, net_pours[p1].0, c);
                        pour_contacts[p1].push((n, c));
                        pour_contacts[p2].push((n, c));
                    }
                }
            }
        }

        let mut splits: Vec<Vec<Pt>> = net_tracks.iter().map(|(_, tr)| vec![tr.a, tr.b]).collect();
        let tr_bbs: Vec<BBoxNm> = net_tracks
            .iter()
            .map(|(_, tr)| BBoxNm::from_pts(&[tr.a, tr.b]).expand(tr.width / 2))
            .collect();
        let mut by_layer: BTreeMap<&'t str, Vec<usize>> = BTreeMap::new();
        for (u, (_, tr)) in net_tracks.iter().enumerate() {
            by_layer.entry(tr.layer.as_str()).or_default().push(u);
        }

        for (layer, idxs) in by_layer {
            for i in 0..idxs.len() {
                for j in (i + 1)..idxs.len() {
                    let (u, v) = (idxs[i], idxs[j]);
                    let (tu, tv) = (net_tracks[u].1, net_tracks[v].1);
                    let reach = (tu.width as f64 + tv.width as f64) * 0.5 + EPS_NM;
                    if !tr_bbs[u]
                        .expand(reach.ceil() as Nm + 2)
                        .intersects(tr_bbs[v])
                        || segment_to_segment_dist(tu.a, tu.b, tv.a, tv.b) > reach
                    {
                        continue;
                    }
                    if segments_intersect(tu.a, tu.b, tv.a, tv.b) {
                        let mid = segment_pair_midpoint(tu.a, tu.b, tv.a, tv.b);
                        splits[u].push(mid);
                        splits[v].push(mid);
                    } else {
                        let (pu, pv) = [
                            (tu.a, closest_pt_on_segment(tu.a, tv.a, tv.b)),
                            (tu.b, closest_pt_on_segment(tu.b, tv.a, tv.b)),
                            (closest_pt_on_segment(tv.a, tu.a, tu.b), tv.a),
                            (closest_pt_on_segment(tv.b, tu.a, tu.b), tv.b),
                        ]
                        .into_iter()
                        .min_by(|(a1, b1), (a2, b2)| a1.dist_sq(*b1).total_cmp(&a2.dist_sq(*b2)))
                        .unwrap();
                        splits[u].push(pu);
                        splits[v].push(pv);
                        let na = intern(&mut pt_nodes, &mut adj, layer, pu);
                        let nb = intern(&mut pt_nodes, &mut adj, layer, pv);
                        add_edge(&mut adj, na, nb, pu.dist(pv), None);
                    }
                }
            }
        }

        for (u, (_, tr)) in net_tracks.iter().enumerate() {
            let (_, tr_mask) = layer_mask_for_name(&tr.layer, cu_layers);
            let tr_bb = tr_bbs[u];
            let tr_shape = ResolvedShape::Capsule {
                a: tr.a,
                b: tr.b,
                radius: tr.width / 2,
            };
            for prim in &prims {
                if !prim.3.expand(2).intersects(tr_bb)
                    || !prim.touches(board, &tr.layer, tr_mask, use_mask)
                {
                    continue;
                }
                match prim.4 {
                    PrimKind::Shape(shape, ..)
                        if shape.dist_to_capsule(tr.a, tr.b, tr.width / 2) <= EPS_NM =>
                    {
                        let q = prim_track_contact_pt(prim.1, shape, tr);
                        splits[u].push(q);
                        let n = intern(&mut pt_nodes, &mut adj, &tr.layer, q);
                        add_edge(&mut adj, n, prim.0, prim.1.dist(q), None);
                    }
                    PrimKind::Pour(idx, _, indexed)
                        if indexed.dist_to_shape_bounded(&tr_shape, 2) <= 1.0 =>
                    {
                        for q in pour_track_contact_pts(indexed, tr, tr_bb) {
                            splits[u].push(q);
                            let n = intern(&mut pt_nodes, &mut adj, &tr.layer, q);
                            pour_contacts[idx].push((n, q));
                        }
                    }
                    _ => {}
                }
            }
        }

        for (u, &(orig_ti, tr)) in net_tracks.iter().enumerate() {
            let layer = tr.layer.as_str();
            let pts = &mut splits[u];
            let (dx, dy) = ((tr.b.x - tr.a.x) as f64, (tr.b.y - tr.a.y) as f64);
            if dx == 0.0 && dy == 0.0 {
                let _ = intern(&mut pt_nodes, &mut adj, layer, tr.a);
                continue;
            }
            pts.sort_by(|p, q| {
                let tp = (p.x - tr.a.x) as f64 * dx + (p.y - tr.a.y) as f64 * dy;
                let tq = (q.x - tr.a.x) as f64 * dx + (q.y - tr.a.y) as f64 * dy;
                tp.total_cmp(&tq).then_with(|| (p.x, p.y).cmp(&(q.x, q.y)))
            });
            pts.dedup();
            for w in pts.windows(2) {
                let na = intern(&mut pt_nodes, &mut adj, layer, w[0]);
                let nb = intern(&mut pt_nodes, &mut adj, layer, w[1]);
                add_edge(
                    &mut adj,
                    na,
                    nb,
                    w[0].dist(w[1]),
                    Some((orig_ti, w[0], w[1])),
                );
            }
        }

        for contacts in &mut pour_contacts {
            contacts.sort_by_key(|&(n, p)| (n, p.x, p.y));
            contacts.dedup();
            for i in 0..contacts.len() {
                for j in (i + 1)..contacts.len() {
                    add_edge(
                        &mut adj,
                        contacts[i].0,
                        contacts[j].0,
                        contacts[i].1.dist(contacts[j].1),
                        None,
                    );
                }
            }
        }
        Self { adj, refdes_pads }
    }

    pub(crate) fn has_refdes(&self, refdes: &str) -> bool {
        self.refdes_pads.contains_key(refdes)
    }

    pub(crate) fn shortest_paths_from(&self, src_refdes: &str) -> Option<FlightSearchResult<'_>> {
        let starts = self.refdes_pads.get(src_refdes)?;
        if starts.is_empty() {
            return None;
        }
        let mut dist = vec![f64::INFINITY; self.adj.len()];
        let mut prev = vec![None; self.adj.len()];
        let mut heap = BinaryHeap::new();
        for &(node, _) in starts {
            dist[node] = 0.0;
            heap.push(Reverse((0u64, node)));
        }
        while let Some(Reverse((bits, u))) = heap.pop() {
            let d = f64::from_bits(bits);
            if d > dist[u] {
                continue;
            }
            for e in &self.adj[u] {
                let nd = d + e.weight;
                if nd < dist[e.to] {
                    dist[e.to] = nd;
                    prev[e.to] = Some((u, e.track_seg));
                    heap.push(Reverse((if nd == 0.0 { 0 } else { nd.to_bits() }, e.to)));
                }
            }
        }
        Some(FlightSearchResult {
            dist,
            prev,
            refdes_pads: &self.refdes_pads,
        })
    }
}

/// Discovers target refdes list for a fly-by `MatchGroupRule`.
pub(crate) fn discover_flyby_targets(
    board: &BoardIr,
    pads: &[PadItem],
    rule: &MatchGroupRule,
) -> Vec<String> {
    let Some(ref src) = rule.from_refdes else {
        return Vec::new();
    };
    if !rule.to_refdes.is_empty() {
        let mut seen = BTreeSet::new();
        return rule
            .to_refdes
            .iter()
            .filter(|d| d.as_str() != src.as_str() && seen.insert((*d).clone()))
            .cloned()
            .collect();
    }
    let unique_nets: BTreeSet<&str> = rule
        .nets
        .iter()
        .map(String::as_str)
        .filter(|n| !board.nets.get(*n).is_some_and(|nd| nd.ignore_route))
        .collect();
    let mut refdes_by_net: HashMap<&str, BTreeSet<&str>> = HashMap::new();
    for pad in pads {
        if pad.kind != PadKind::Npth
            && !pad.layers.is_empty()
            && unique_nets.contains(pad.net.as_str())
            && pad.pl_idx < board.placements.len()
        {
            let rd = board.placements[pad.pl_idx].refdes.as_str();
            if rd != src.as_str() {
                refdes_by_net
                    .entry(pad.net.as_str())
                    .or_default()
                    .insert(rd);
            }
        }
    }
    let mut counts: BTreeMap<&str, usize> = BTreeMap::new();
    for rds in refdes_by_net.values() {
        for &rd in rds {
            *counts.entry(rd).or_insert(0) += 1;
        }
    }
    let min_nets = if rule.target_nm.is_some() { 1 } else { 2 };
    counts
        .into_iter()
        .filter(|&(_, c)| c >= min_nets)
        .map(|(rd, _)| rd.to_string())
        .collect()
}

pub(crate) struct FlyByGraphInputs<'a> {
    cu_layers: Vec<String>,
    pads_by_net: HashMap<&'a str, Vec<&'a PadItem>>,
    vias_by_net: HashMap<&'a str, Vec<ViaFlight<'a>>>,
    pours_by_net: HashMap<&'a str, Vec<PourFlight<'a>>>,
}

impl<'a> FlyByGraphInputs<'a> {
    pub(crate) fn new(
        board: &'a BoardIr,
        pads: &'a [PadItem],
        active_nets: &BTreeSet<&'a str>,
    ) -> Self {
        let cu_layers = board.copper_layer_names();
        let mut pads_by_net: HashMap<&'a str, Vec<&'a PadItem>> = HashMap::new();
        for pad in pads {
            if pad.kind != PadKind::Npth
                && !pad.layers.is_empty()
                && let Some(&net) = active_nets.get(pad.net.as_str())
            {
                pads_by_net.entry(net).or_default().push(pad);
            }
        }
        let mut vias_by_net: HashMap<&'a str, Vec<ViaFlight<'a>>> = HashMap::new();
        for via in &board.vias {
            if let Some(&net) = active_nets.get(via.net.as_str()) {
                let shape = ResolvedShape::Circle {
                    center: via.pos,
                    radius: via.diameter / 2,
                };
                let bb = shape.bbox();
                let mask =
                    layer_mask_for_list(&via.spanned_layers(&cu_layers, &board.layers), &cu_layers);
                vias_by_net
                    .entry(net)
                    .or_default()
                    .push((via, shape, bb, mask));
            }
        }
        let mut pours_by_net: HashMap<&'a str, Vec<PourFlight<'a>>> = HashMap::new();
        for fp in &board.filled_pours {
            if let Some(&net) = active_nets.get(fp.net.as_str()) {
                let (_, mask) = layer_mask_for_name(&fp.layer, &cu_layers);
                for poly in &fp.polys {
                    if poly.outer.len() >= 3 {
                        let indexed = IndexedPour::new(poly);
                        pours_by_net.entry(net).or_default().push((
                            &fp.layer,
                            mask,
                            indexed.outer.bbox,
                            indexed,
                        ));
                    }
                }
            }
        }
        Self {
            cu_layers,
            pads_by_net,
            vias_by_net,
            pours_by_net,
        }
    }

    pub(crate) fn build_net_graph(
        &self,
        board: &BoardIr,
        net: &str,
        net_tracks: &[(usize, &Track)],
    ) -> NetFlightGraph {
        let np = self.pads_by_net.get(net).map_or(&[][..], Vec::as_slice);
        let nv = self.vias_by_net.get(net).map_or(&[][..], Vec::as_slice);
        let npo = self.pours_by_net.get(net).map_or(&[][..], Vec::as_slice);
        NetFlightGraph::build(board, &self.cu_layers, np, nv, net_tracks, npo)
    }
}

/// Builds split-segment copper graphs for the specified `active_nets`.
pub(crate) fn build_board_net_graphs<'a>(
    board: &'a BoardIr,
    pads: &[PadItem],
    active_nets: &BTreeSet<&'a str>,
) -> HashMap<&'a str, NetFlightGraph> {
    if active_nets.is_empty() {
        return HashMap::new();
    }
    let inputs = FlyByGraphInputs::new(board, pads, active_nets);
    let mut tracks_by_net: HashMap<&str, Vec<(usize, &Track)>> = HashMap::new();
    for (ti, t) in board.tracks.iter().enumerate() {
        if let Some(&net) = active_nets.get(t.net.as_str()) {
            tracks_by_net.entry(net).or_default().push((ti, t));
        }
    }
    active_nets
        .iter()
        .map(|&net| {
            (
                net,
                inputs.build_net_graph(
                    board,
                    net,
                    tracks_by_net.get(net).map_or(&[][..], Vec::as_slice),
                ),
            )
        })
        .collect()
}
