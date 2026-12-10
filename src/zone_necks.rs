use std::cmp::Reverse;
use std::collections::{BTreeMap, BinaryHeap, HashSet};

use clipper2_rust::{
    ClipType, EndType, FillRule, JoinType, Paths64, difference_64, inflate_paths_64, intersect_64,
    simplify_paths, union_subjects_64,
};

use crate::geom::{
    ensure_ccw, path64_to_pts, point_to_polygon_dist, polygon_to_polygon_dist, pts_to_path64,
};
use crate::ir::{BBoxNm, FilledPour, Nm, PourPoly, PourSpec, Pt};
use crate::poly_index::{IndexedPour, IndexedRing};
use crate::zone_chokes::{
    bbox_dist_sq, blocker_ref, closest_points_between_pours, closest_pt_on_segment,
};
use crate::zone_scene::{
    ARC_TOLERANCE, LayerScene, Obstacle, Terminal, boolean_op_to_pour_polys,
    indexed_pour_intersects_terminal, paths_to_pour_polys, pour_poly_area, pour_poly_to_paths64,
};
use crate::zones::{BlockerRef, ChokeKind, ZoneChoke};

const CHOKE_SIMPLIFY_EPS: f64 = 2_000.0;
const QUANTIZED_GRID_STEPS: Nm = 25;

pub(crate) struct PourAnalysisCtx<'a> {
    pub spec: Option<&'a PourSpec>,
    pub board_region: &'a Paths64,
    pub pour_name: &'a str,
    pub filled: &'a FilledPour,
    pub min_neck_width: Nm,
    pub scene: &'a LayerScene,
}

fn bridge_connected_thermal_moats(
    island_paths: &Paths64,
    spec: Option<&PourSpec>,
    board_region: &Paths64,
    scene: &LayerScene,
    term_indices: &[usize],
) -> Paths64 {
    let Some(sp) = spec else {
        return island_paths.clone();
    };
    if !sp.thermal_relief || sp.thermal_gap_nm <= 0 || term_indices.is_empty() {
        return island_paths.clone();
    }
    let mut term_polys = Paths64::new();
    let mut moat_bbox: Option<BBoxNm> = None;
    for &t_idx in term_indices {
        let term = &scene.terminals[t_idx];
        if !term.thermal_relief {
            continue;
        }
        let tb = term.bbox.expand(sp.thermal_gap_nm + 10_000);
        moat_bbox = Some(moat_bbox.map_or(tb, |prev| prev.union(tb)));
        term_polys.push(term.poly.clone());
    }
    let Some(mb) = moat_bbox else {
        return island_paths.clone();
    };
    let moats = inflate_paths_64(
        &term_polys,
        sp.thermal_gap_nm as f64 + 5_000.0,
        JoinType::Round,
        EndType::Polygon,
        2.0,
        ARC_TOLERANCE,
    );
    let clipped_moats = if sp.outline.len() >= 3 && !board_region.is_empty() {
        let mut out = sp.outline.clone();
        ensure_ccw(&mut out);
        let pour_bounds = intersect_64(&vec![pts_to_path64(&out)], board_region, FillRule::NonZero);
        if pour_bounds.is_empty() {
            return island_paths.clone();
        }
        intersect_64(&moats, &pour_bounds, FillRule::NonZero)
    } else if !board_region.is_empty() {
        intersect_64(&moats, board_region, FillRule::NonZero)
    } else {
        moats
    };
    let obs_clips: Paths64 = scene
        .obstacles
        .iter()
        .filter(|o| o.cleared_bbox.intersects(mb))
        .map(|o| o.cleared_poly.clone())
        .collect();
    let safe_moats = if obs_clips.is_empty() {
        clipped_moats
    } else {
        difference_64(&clipped_moats, &obs_clips, FillRule::NonZero)
    };
    if safe_moats.is_empty() {
        return island_paths.clone();
    }
    let mut merged = island_paths.clone();
    merged.extend(safe_moats);
    union_subjects_64(&merged, FillRule::NonZero)
}

fn closest_on_pour_boundary(dp: &PourPoly, ref_pt: Pt) -> (Pt, f64) {
    let mut best = (ref_pt, f64::INFINITY);
    for ring in std::iter::once(&dp.outer).chain(&dp.holes) {
        let n = ring.len();
        for i in 0..n {
            let (q, d_sq) = closest_pt_on_segment(ref_pt, ring[i], ring[(i + 1) % n]);
            if d_sq < best.1 {
                best = (q, d_sq);
            }
        }
    }
    best
}

struct ErodedCores<'a> {
    polys: &'a [PourPoly],
    bboxes: Vec<BBoxNm>,
    areas: Vec<f64>,
    idx: Vec<Option<IndexedPour>>,
}

impl<'a> ErodedCores<'a> {
    fn new(polys: &'a [PourPoly]) -> Self {
        let bboxes = polys
            .iter()
            .map(|p| {
                if p.outer.is_empty() {
                    BBoxNm::new(0, 0, 0, 0)
                } else {
                    BBoxNm::from_pts(&p.outer)
                }
            })
            .collect();
        let areas = polys.iter().map(pour_poly_area).collect();
        let idx = (0..polys.len()).map(|_| None).collect();
        Self {
            polys,
            bboxes,
            areas,
            idx,
        }
    }

    fn get_idx(&mut self, ei: usize) -> &IndexedPour {
        let poly = &self.polys[ei];
        self.idx[ei].get_or_insert_with(|| IndexedPour::new(poly))
    }
}

#[derive(Default)]
struct WidthProbe {
    cores: Vec<usize>,
    terms: Vec<usize>,
}

enum NeckLoc {
    Dropped { di: usize, anchor: Option<Pt> },
    Point(Pt),
}

struct NeckCandidate {
    loc: NeckLoc,
    probe: WidthProbe,
    separated_groups: Vec<Vec<String>>,
}

// Checks outer vertices so a small island inside a hole of `ep` cannot false-match `ep`.
fn pour_contains_eroded_core(comp: &IndexedPour, ep: &PourPoly, eb: BBoxNm) -> bool {
    !ep.outer.is_empty()
        && comp.outer.bbox.intersects(eb)
        && ep.outer.iter().any(|&v| comp.contains_pt(v))
}

fn probe_intact(
    probe: &WidthProbe,
    comps: &[IndexedPour],
    eroded: &ErodedCores<'_>,
    scene: &LayerScene,
) -> bool {
    if comps.is_empty() {
        return false;
    }
    if probe.cores.is_empty() && probe.terms.is_empty() {
        return comps.len() == 1;
    }
    comps.iter().any(|comp| {
        probe
            .cores
            .iter()
            .all(|&ei| pour_contains_eroded_core(comp, &eroded.polys[ei], eroded.bboxes[ei]))
            && probe
                .terms
                .iter()
                .all(|&ti| indexed_pour_intersects_terminal(comp, &scene.terminals[ti]))
    })
}

fn measure_neck_widths(
    test_paths: &Paths64,
    max_width: Nm,
    scene: &LayerScene,
    eroded: &ErodedCores<'_>,
    candidates: &[NeckCandidate],
) -> Vec<Nm> {
    let n = candidates.len();
    // Exact 8-round search for <= 2 candidates; 24-level shared grid caps erosions to <= 24 for > 2.
    let quantized = n > 2;
    let to_width = |v: Nm| -> Nm {
        if quantized {
            (max_width as i128 * v as i128 / QUANTIZED_GRID_STEPS as i128) as Nm
        } else {
            v
        }
    };
    let (rounds, min_gap, init_hi) = if quantized {
        (5, 1, QUANTIZED_GRID_STEPS)
    } else {
        (8, 2_000, max_width)
    };
    let mut lo = vec![0 as Nm; n];
    let mut hi = vec![init_hi; n];
    let mut active: Vec<(Nm, Nm, usize)> = Vec::with_capacity(n);
    for _ in 0..rounds {
        active.clear();
        for i in 0..n {
            if hi[i] - lo[i] > min_gap && to_width(hi[i]) - to_width(lo[i]) > 2_000 {
                let mid_v = (lo[i] + hi[i]) / 2;
                active.push((to_width(mid_v), mid_v, i));
            }
        }
        if active.is_empty() {
            break;
        }
        active.sort_unstable_by_key(|&(mid_w, _, _)| mid_w);
        for group in active.chunk_by(|a, b| a.0 == b.0) {
            let mid_w = group[0].0;
            let eroded_mid = inflate_paths_64(
                test_paths,
                -(mid_w as f64 / 2.0),
                JoinType::Miter,
                EndType::Polygon,
                2.0,
                ARC_TOLERANCE,
            );
            let comp_polys = paths_to_pour_polys(&eroded_mid);
            let comps: Vec<IndexedPour> = comp_polys.iter().map(IndexedPour::new).collect();
            for &(_, mid_v, idx) in group {
                if probe_intact(&candidates[idx].probe, &comps, eroded, scene) {
                    lo[idx] = mid_v;
                } else {
                    hi[idx] = mid_v;
                }
            }
        }
    }
    (0..n)
        .map(|i| {
            if quantized && hi[i] - lo[i] == 1 {
                (to_width(lo[i]) + to_width(hi[i])) / 2
            } else {
                to_width(lo[i])
            }
        })
        .collect()
}

fn find_neck_blockers(
    bridge_pts: &[Pt],
    choke_pos: Pt,
    min_neck_width: Nm,
    obstacles: &[Obstacle],
) -> Vec<BlockerRef> {
    let margin_nm: Nm = 100_000;
    let margin = margin_nm as f64;
    let bridge_bbox =
        (bridge_pts.len() >= 3).then(|| BBoxNm::from_pts(bridge_pts).expand(margin_nm));
    let bridge_ring = (bridge_pts.len() > 16).then(|| IndexedRing::new(bridge_pts));
    let mut hits = Vec::new();
    for obs in obstacles {
        if let Some(bb) = bridge_bbox {
            if !obs.cleared_bbox.intersects(bb) {
                continue;
            }
        } else if !obs.cleared_bbox.expand(margin_nm).contains_pt(choke_pos) {
            continue;
        }
        let obs_pts = path64_to_pts(&obs.cleared_poly);
        let d = if let Some(ref br) = bridge_ring {
            br.min_dist_to_poly_edges_bounded(&obs_pts, obs.cleared_bbox, margin_nm)
        } else if bridge_pts.len() >= 3 {
            polygon_to_polygon_dist(bridge_pts, &obs_pts)
        } else {
            point_to_polygon_dist(choke_pos, &obs_pts)
        };
        if d <= margin {
            hits.push(blocker_ref(obs, choke_pos));
        }
    }
    if hits.is_empty() {
        let wider_nm = min_neck_width + 150_000;
        let wider = wider_nm as f64;
        for obs in obstacles {
            if !obs.cleared_bbox.expand(wider_nm).contains_pt(choke_pos) {
                continue;
            }
            let obs_pts = path64_to_pts(&obs.cleared_poly);
            if point_to_polygon_dist(choke_pos, &obs_pts) <= wider {
                hits.push(blocker_ref(obs, choke_pos));
            }
        }
    }
    hits.sort_by_key(|r| r.dist_nm);
    hits.dedup_by(|a, b| a.label == b.label && a.pos == b.pos);
    hits
}

fn terminal_touched_opened(opened_idx: &[IndexedPour], term: &Terminal) -> Vec<usize> {
    opened_idx
        .iter()
        .enumerate()
        .filter_map(|(oi, op)| {
            (op.outer.bbox.intersects(term.bbox)
                && (op.contains_pt(term.center) || op.intersects_poly(&term.pts, term.bbox)))
            .then_some(oi)
        })
        .collect()
}

fn pick_best_opened(
    touches: &[usize],
    touch_counts: &[usize],
    opened_idx: &[IndexedPour],
    opened_areas: &[f64],
) -> Option<usize> {
    touches.iter().copied().max_by(|&a, &b| {
        let (ba, bb) = (opened_idx[a].outer.bbox, opened_idx[b].outer.bbox);
        touch_counts[a]
            .cmp(&touch_counts[b])
            .then_with(|| opened_areas[a].total_cmp(&opened_areas[b]))
            .then_with(|| {
                (bb.min_x, bb.min_y, bb.max_x, bb.max_y)
                    .cmp(&(ba.min_x, ba.min_y, ba.max_x, ba.max_y))
            })
    })
}

fn term_within_dist_of_pour(idx: &IndexedPour, term: &Terminal, max_dist: Nm) -> Option<(u8, f64)> {
    if idx.contains_pt(term.center) {
        return Some((0, 0.0));
    }
    if idx.intersects_poly(&term.pts, term.bbox) {
        return Some((1, 0.0));
    }
    let d = std::iter::once(&idx.outer)
        .chain(&idx.holes)
        .fold(f64::INFINITY, |acc, r| {
            acc.min(r.min_dist_to_poly_edges_bounded(&term.pts, term.bbox, max_dist))
        });
    (d <= max_dist as f64).then_some((2, d))
}

struct DroppedCache<'a> {
    polys: &'a [PourPoly],
    bboxes: Vec<Option<BBoxNm>>,
    areas: Vec<f64>,
    idx: Vec<Option<IndexedPour>>,
    huge_threshold: Nm,
}

impl<'a> DroppedCache<'a> {
    fn new(polys: &'a [PourPoly], max_pinch_dist: Nm) -> Self {
        let bboxes = polys
            .iter()
            .map(|dp| (dp.outer.len() >= 3).then(|| BBoxNm::from_pts(&dp.outer)))
            .collect();
        let areas = polys.iter().map(pour_poly_area).collect();
        let idx = (0..polys.len()).map(|_| None).collect();
        Self {
            polys,
            bboxes,
            areas,
            idx,
            huge_threshold: max_pinch_dist.saturating_mul(4),
        }
    }

    fn get_idx(&mut self, di: usize) -> &IndexedPour {
        let poly = &self.polys[di];
        self.idx[di].get_or_insert_with(|| IndexedPour::new(poly))
    }

    fn is_huge_holed(&self, di: usize) -> bool {
        self.bboxes[di].is_some_and(|b| {
            !self.polys[di].holes.is_empty() && b.width().min(b.height()) > self.huge_threshold
        })
    }

    fn is_valid_bridge(&self, di: usize) -> bool {
        self.bboxes[di].is_some() && !self.is_huge_holed(di)
    }

    fn match_term(&mut self, term: &Terminal, tier2_max_dist: Nm) -> Option<(u8, Nm, usize)> {
        let mut best: Option<(u8, Nm, usize)> = None;
        let mut huge_cands = Vec::new();
        for di in 0..self.polys.len() {
            let Some(dp_bbox) = self.bboxes[di] else {
                continue;
            };
            if self.is_huge_holed(di) {
                if dp_bbox.expand(5_000).intersects(term.bbox) {
                    huge_cands.push(di);
                }
                continue;
            }
            if !dp_bbox.expand(tier2_max_dist).intersects(term.bbox) {
                continue;
            }
            let idx = self.get_idx(di);
            if let Some((tier, d)) = term_within_dist_of_pour(idx, term, tier2_max_dist) {
                let key = (tier, d.round() as Nm, di);
                if best.is_none_or(|b| key < b) {
                    best = Some(key);
                }
            }
        }
        // Prevent a terminal sitting on a huge-holed web from jumping via Tier 2 to an unrelated pocket.
        if let Some((2, _, _)) = best
            && huge_cands.into_iter().any(|di| {
                let idx = self.get_idx(di);
                term_within_dist_of_pour(idx, term, 5_000).is_some()
            })
        {
            return None;
        }
        best
    }

    fn match_pt(&mut self, pt: Pt, max_dist: Nm) -> Option<usize> {
        let mut best: Option<(u8, Nm, usize)> = None;
        for di in 0..self.polys.len() {
            let Some(dp_bbox) = self.bboxes[di] else {
                continue;
            };
            if self.is_huge_holed(di) || !dp_bbox.expand(max_dist).contains_pt(pt) {
                continue;
            }
            let idx = self.get_idx(di);
            let (tier, d) = if idx.contains_pt(pt) {
                (0u8, 0.0)
            } else {
                let d = idx.min_dist_to_boundary_bounded(pt, max_dist);
                if d > max_dist as f64 {
                    continue;
                }
                (1u8, d)
            };
            let key = (tier, d.round() as Nm, di);
            if best.is_none_or(|b| key < b) {
                best = Some(key);
            }
        }
        best.map(|(_, _, di)| di)
    }

    fn touched_opened(&mut self, di: usize, opened_idx: &[IndexedPour]) -> Vec<usize> {
        let Some(dp_bbox) = self.bboxes[di] else {
            return Vec::new();
        };
        let exp = dp_bbox.expand(5_000);
        let mut touched = Vec::new();
        for (oi, op) in opened_idx.iter().enumerate() {
            if !op.outer.bbox.intersects(exp) {
                continue;
            }
            let dp_idx = self.get_idx(di);
            if op.dist_to_pour_bounded(dp_idx, 5_000) <= 5_000.0 {
                touched.push(oi);
            }
        }
        touched
    }
}

struct OpenedTreeEdge {
    parent: usize,
    child: usize,
    dp_idx: Option<usize>,
    anchor_pt: Option<Pt>,
}

type BridgeHeap = BinaryHeap<(u64, Reverse<usize>, Reverse<usize>, Reverse<usize>)>;

fn push_bridge_adj(
    u: usize,
    visited: &[bool],
    adj: &[BTreeMap<usize, usize>],
    areas: &[f64],
    heap: &mut BridgeHeap,
) {
    for (&v, &di) in &adj[u] {
        if !visited[v] {
            heap.push((
                areas[di].max(0.0).to_bits(),
                Reverse(di),
                Reverse(v),
                Reverse(u),
            ));
        }
    }
}

fn build_opened_tree(
    root: usize,
    important: &[bool],
    usable: &[bool],
    nodes: &[IndexedPour],
    dp_cache: &mut DroppedCache<'_>,
    use_bridge_adj: bool,
    match_dist: Nm,
) -> (Vec<usize>, Vec<Option<OpenedTreeEdge>>) {
    let n = nodes.len();
    let mut adj: Vec<BTreeMap<usize, usize>> = vec![BTreeMap::new(); n];
    if use_bridge_adj {
        for di in 0..dp_cache.polys.len() {
            if !dp_cache.is_valid_bridge(di) {
                continue;
            }
            let exp = dp_cache.bboxes[di].unwrap().expand(5_000);
            let bbox_hits = nodes
                .iter()
                .enumerate()
                .filter(|&(oi, op)| usable[oi] && op.outer.bbox.intersects(exp))
                .take(2)
                .count();
            if bbox_hits < 2 {
                continue;
            }
            let touched: Vec<usize> = dp_cache
                .touched_opened(di, nodes)
                .into_iter()
                .filter(|&oi| usable[oi])
                .collect();
            let area = dp_cache.areas[di];
            for i in 0..touched.len() {
                for j in (i + 1)..touched.len() {
                    let (u, v) = (touched[i], touched[j]);
                    for (from, to) in [(u, v), (v, u)] {
                        adj[from]
                            .entry(to)
                            .and_modify(|cur| {
                                if area
                                    .total_cmp(&dp_cache.areas[*cur])
                                    .then_with(|| (*cur).cmp(&di))
                                    .is_gt()
                                {
                                    *cur = di;
                                }
                            })
                            .or_insert(di);
                    }
                }
            }
        }
    }

    let mut visited = vec![false; n];
    visited[root] = true;
    let mut parent_edge: Vec<Option<OpenedTreeEdge>> = (0..n).map(|_| None).collect();
    let mut order = vec![root];
    let mut heap = BridgeHeap::new();
    push_bridge_adj(root, &visited, &adj, &dp_cache.areas, &mut heap);

    let mut min_gap: Vec<Option<(usize, Pt, Pt, f64)>> = vec![None; n];
    let mut gap_updated_upto = 0usize;
    loop {
        while let Some((_, Reverse(di), Reverse(v), Reverse(u))) = heap.pop() {
            if visited[v] {
                continue;
            }
            visited[v] = true;
            parent_edge[v] = Some(OpenedTreeEdge {
                parent: u,
                child: v,
                dp_idx: Some(di),
                anchor_pt: None,
            });
            order.push(v);
            push_bridge_adj(v, &visited, &adj, &dp_cache.areas, &mut heap);
        }
        if !(0..n).any(|v| important[v] && !visited[v]) {
            break;
        }
        for &u in &order[gap_updated_upto..] {
            let ub = nodes[u].outer.bbox;
            for v in 0..n {
                if !important[v] || visited[v] {
                    continue;
                }
                if let Some((_, _, _, cur_d)) = min_gap[v]
                    && bbox_dist_sq(ub, nodes[v].outer.bbox) >= cur_d * cur_d
                {
                    continue;
                }
                let (_, _, pa, pb, d) = closest_points_between_pours(&nodes[u], &nodes[v]);
                if min_gap[v].is_none_or(|b| d < b.3) {
                    min_gap[v] = Some((u, pa, pb, d));
                }
            }
        }
        gap_updated_upto = order.len();
        let Some((v, u, pa, pb, _)) = (0..n)
            .filter(|&v| important[v] && !visited[v])
            .filter_map(|v| min_gap[v].map(|(u, pa, pb, d)| (v, u, pa, pb, d)))
            .min_by(|a, b| a.4.total_cmp(&b.4).then_with(|| a.0.cmp(&b.0)))
        else {
            break;
        };
        let split_mid = pa.midpoint(pb);
        let dp = dp_cache.match_pt(split_mid, match_dist);
        visited[v] = true;
        parent_edge[v] = Some(OpenedTreeEdge {
            parent: u,
            child: v,
            dp_idx: dp,
            anchor_pt: Some(split_mid),
        });
        order.push(v);
        push_bridge_adj(v, &visited, &adj, &dp_cache.areas, &mut heap);
    }

    let mut keep = important.to_vec();
    for &v in order.iter().rev() {
        if keep[v]
            && let Some(ref edge) = parent_edge[v]
        {
            keep[edge.parent] = true;
        }
    }
    for v in 0..n {
        if !keep[v] {
            parent_edge[v] = None;
        }
    }
    order.retain(|&v| keep[v]);
    (order, parent_edge)
}

fn group_tree_edges<'a>(
    order: &[usize],
    parent_edge: &'a [Option<OpenedTreeEdge>],
) -> Vec<(Option<usize>, Vec<&'a OpenedTreeEdge>)> {
    let mut by_dp: BTreeMap<usize, Vec<&'a OpenedTreeEdge>> = BTreeMap::new();
    let mut virtual_edges: Vec<(Option<usize>, Vec<&'a OpenedTreeEdge>)> = Vec::new();
    for &v in order {
        if let Some(ref edge) = parent_edge[v] {
            match edge.dp_idx {
                Some(di) => by_dp.entry(di).or_default().push(edge),
                None => virtual_edges.push((None, vec![edge])),
            }
        }
    }
    by_dp
        .into_iter()
        .map(|(di, edges)| (Some(di), edges))
        .chain(virtual_edges)
        .collect()
}

#[derive(Clone, Copy)]
enum CoreTarget<'a> {
    Pour(&'a IndexedPour),
    Pt(Pt),
}

struct OpenedView<'a> {
    idx: &'a [IndexedPour],
    cores: &'a [Vec<usize>],
    groups: &'a [Vec<usize>],
    scene: &'a LayerScene,
}

impl OpenedView<'_> {
    fn add_to_probe(
        &self,
        oi: usize,
        target: CoreTarget<'_>,
        eroded: &mut ErodedCores<'_>,
        probe: &mut WidthProbe,
    ) {
        let cores = &self.cores[oi];
        let picked_core = if cores.len() <= 1 {
            cores.first().copied()
        } else {
            cores
                .iter()
                .copied()
                .map(|ei| {
                    let d = match target {
                        CoreTarget::Pour(pour) => {
                            closest_points_between_pours(eroded.get_idx(ei), pour).4
                        }
                        CoreTarget::Pt(pt) => {
                            if eroded.get_idx(ei).contains_pt(pt) {
                                0.0
                            } else {
                                closest_on_pour_boundary(&eroded.polys[ei], pt).1.sqrt()
                            }
                        }
                    };
                    (d, eroded.areas[ei], ei)
                })
                .min_by(|a, b| {
                    a.0.total_cmp(&b.0)
                        .then_with(|| b.1.total_cmp(&a.1))
                        .then_with(|| a.2.cmp(&b.2))
                })
                .map(|(_, _, ei)| ei)
        };
        if let Some(core) = picked_core {
            if !probe.cores.contains(&core) {
                probe.cores.push(core);
            }
        } else if let Some(&ti) = self.groups[oi].iter().min_by(|&&a, &&b| {
            let ref_pt = match target {
                CoreTarget::Pt(pt) => pt,
                CoreTarget::Pour(pour) => pour.outer.bbox.center(),
            };
            self.scene.terminals[a]
                .center
                .dist_sq(ref_pt)
                .total_cmp(&self.scene.terminals[b].center.dist_sq(ref_pt))
                .then_with(|| a.cmp(&b))
        }) && !probe.terms.contains(&ti)
        {
            probe.terms.push(ti);
        }
    }

    fn probe_for_edges(
        &self,
        edges: &[&OpenedTreeEdge],
        dp_opt: Option<usize>,
        eroded: &mut ErodedCores<'_>,
        dp_cache: &mut DroppedCache<'_>,
    ) -> WidthProbe {
        let mut probe = WidthProbe::default();
        let target = match dp_opt {
            Some(di) => CoreTarget::Pour(dp_cache.get_idx(di)),
            None => CoreTarget::Pt(edge_midpoint(edges[0], self.idx)),
        };
        for edge in edges {
            self.add_to_probe(edge.parent, target, eroded, &mut probe);
            self.add_to_probe(edge.child, target, eroded, &mut probe);
        }
        probe
    }

    fn make_dropped_probe(
        &self,
        anchor_oi: Option<usize>,
        target: CoreTarget<'_>,
        ref_pt: Pt,
        term_indices: &[usize],
        d_terms: &[usize],
        eroded: &mut ErodedCores<'_>,
    ) -> WidthProbe {
        let mut probe = WidthProbe::default();
        if let Some(aoi) = anchor_oi {
            self.add_to_probe(aoi, target, eroded, &mut probe);
        } else if let Some(ref_ti) = term_indices
            .iter()
            .copied()
            .filter(|ti| !d_terms.contains(ti))
            .min_by(|&a, &b| {
                self.scene.terminals[a]
                    .center
                    .dist_sq(ref_pt)
                    .total_cmp(&self.scene.terminals[b].center.dist_sq(ref_pt))
                    .then_with(|| a.cmp(&b))
            })
        {
            probe.terms.push(ref_ti);
        }
        for &ti in d_terms {
            if !probe.terms.contains(&ti) {
                probe.terms.push(ti);
            }
        }
        probe
    }
}

fn edge_midpoint(edge: &OpenedTreeEdge, nodes: &[IndexedPour]) -> Pt {
    edge.anchor_pt.unwrap_or_else(|| {
        nodes[edge.parent]
            .outer
            .bbox
            .center()
            .midpoint(nodes[edge.child].outer.bbox.center())
    })
}

fn has_ancestor_in(
    mut node: usize,
    parent_edge: &[Option<OpenedTreeEdge>],
    targets: &HashSet<usize>,
) -> bool {
    while let Some(ref edge) = parent_edge[node] {
        if targets.contains(&edge.parent) {
            return true;
        }
        node = edge.parent;
    }
    false
}

fn term_labels(terms: &[usize], scene: &LayerScene) -> Vec<String> {
    terms
        .iter()
        .map(|&ti| scene.terminals[ti].label.clone())
        .collect()
}

// Complete-linkage clustering prevents single-linkage chains across BGA arrays.
fn cluster_unmatched_terms(terms: &[usize], scene: &LayerScene, max_dist: Nm) -> Vec<Vec<usize>> {
    let mut sorted: Vec<usize> = terms.to_vec();
    sorted.sort_by_key(|&ti| {
        let c = scene.terminals[ti].center;
        (c.x, c.y, ti)
    });
    let max_d_sq = (max_dist as f64) * (max_dist as f64);
    let mut used = vec![false; sorted.len()];
    let mut clusters = Vec::new();
    for i in 0..sorted.len() {
        if used[i] {
            continue;
        }
        used[i] = true;
        let mut cluster = vec![sorted[i]];
        for j in (i + 1)..sorted.len() {
            if !used[j] {
                let pj = scene.terminals[sorted[j]].center;
                if cluster
                    .iter()
                    .all(|&k| pj.dist_sq(scene.terminals[k].center) <= max_d_sq)
                {
                    used[j] = true;
                    cluster.push(sorted[j]);
                }
            }
        }
        clusters.push(cluster);
    }
    clusters
}

fn push_eroded_mst_candidates(
    core_ids: &[usize],
    eroded: &ErodedCores<'_>,
    dp_cache: &mut DroppedCache<'_>,
    used_dps: &HashSet<usize>,
    separated_groups: &[Vec<String>],
    candidates: &mut Vec<NeckCandidate>,
) {
    let mut sorted: Vec<usize> = core_ids.to_vec();
    sorted.sort_by(|&a, &b| {
        eroded.areas[b]
            .total_cmp(&eroded.areas[a])
            .then_with(|| a.cmp(&b))
    });
    if sorted.len() < 2 {
        return;
    }
    let nodes: Vec<IndexedPour> = sorted
        .iter()
        .map(|&ei| IndexedPour::new(&eroded.polys[ei]))
        .collect();
    let all_true = vec![true; sorted.len()];
    let (order, parent_edge) =
        build_opened_tree(0, &all_true, &all_true, &nodes, dp_cache, false, 10_000);
    for (dp_opt, edges) in group_tree_edges(&order, &parent_edge) {
        let mut probe = WidthProbe::default();
        for edge in &edges {
            for ei in [sorted[edge.parent], sorted[edge.child]] {
                if !probe.cores.contains(&ei) {
                    probe.cores.push(ei);
                }
            }
        }
        let anchor = edges
            .iter()
            .find_map(|e| e.anchor_pt)
            .unwrap_or_else(|| edge_midpoint(edges[0], &nodes));
        let loc = match dp_opt {
            Some(di) if !used_dps.contains(&di) => NeckLoc::Dropped {
                di,
                anchor: Some(anchor),
            },
            _ => NeckLoc::Point(anchor),
        };
        candidates.push(NeckCandidate {
            loc,
            probe,
            separated_groups: separated_groups.to_vec(),
        });
    }
}

struct DroppedTermGroup {
    terms: Vec<usize>,
    best_tier: u8,
    best_dist: Nm,
    anchor_pt: Pt,
}

pub(crate) fn check_island_narrow_necks(
    island: &PourPoly,
    ctx: &PourAnalysisCtx<'_>,
    term_indices: &[usize],
) -> Vec<ZoneChoke> {
    if ctx.min_neck_width <= 0 {
        return Vec::new();
    }
    let raw_paths = pour_poly_to_paths64(island);
    let island_paths = simplify_paths(&raw_paths, CHOKE_SIMPLIFY_EPS, true);
    let test_paths = bridge_connected_thermal_moats(
        &island_paths,
        ctx.spec,
        ctx.board_region,
        ctx.scene,
        term_indices,
    );
    let delta = ctx.min_neck_width as f64 / 2.0;
    let eroded = inflate_paths_64(
        &test_paths,
        -delta,
        JoinType::Miter,
        EndType::Polygon,
        2.0,
        ARC_TOLERANCE,
    );
    let eroded_polys = paths_to_pour_polys(&eroded);
    let dilated = if eroded.is_empty() {
        Paths64::new()
    } else {
        inflate_paths_64(
            &eroded,
            delta,
            JoinType::Miter,
            EndType::Polygon,
            2.0,
            ARC_TOLERANCE,
        )
    };
    let opened_polys = if dilated.is_empty() {
        Vec::new()
    } else {
        boolean_op_to_pour_polys(ClipType::Intersection, &dilated, &test_paths)
    };
    let opened_areas: Vec<f64> = opened_polys.iter().map(pour_poly_area).collect();
    let opened_idx: Vec<IndexedPour> = opened_polys.iter().map(IndexedPour::new).collect();

    let mut dropped_terms = Vec::new();
    let mut non_dropped_touches = Vec::new();
    let mut touch_counts = vec![0usize; opened_idx.len()];
    for &ti in term_indices {
        let touches = terminal_touched_opened(&opened_idx, &ctx.scene.terminals[ti]);
        if touches.is_empty() {
            dropped_terms.push(ti);
        } else {
            for &oi in &touches {
                touch_counts[oi] += 1;
            }
            non_dropped_touches.push((ti, touches));
        }
    }
    let mut opened_groups: Vec<Vec<usize>> = vec![Vec::new(); opened_idx.len()];
    for &(ti, ref touches) in &non_dropped_touches {
        if let Some(oi) = pick_best_opened(touches, &touch_counts, &opened_idx, &opened_areas) {
            opened_groups[oi].push(ti);
        }
    }

    let mut eroded_cores = ErodedCores::new(&eroded_polys);
    let min_comp_area = (ctx.min_neck_width as f64 * 0.25).powi(2);
    let sig_eroded_ids: Vec<usize> = eroded_cores
        .areas
        .iter()
        .enumerate()
        .filter_map(|(ei, &a)| (a >= min_comp_area).then_some(ei))
        .collect();
    if term_indices.len() >= 2 {
        let touched_opened = opened_groups.iter().filter(|g| !g.is_empty()).count();
        if touched_opened < 2 && dropped_terms.is_empty() {
            return Vec::new();
        }
    } else if sig_eroded_ids.len() < 2
        && opened_areas.iter().filter(|&&a| a >= min_comp_area).count() < 2
    {
        return Vec::new();
    }

    // Track all significant eroded cores inside each opened polygon to handle miter re-merges.
    let mut sig_cores_in_opened: Vec<Vec<usize>> = vec![Vec::new(); opened_idx.len()];
    let mut fallback_core: Vec<Option<usize>> = vec![None; opened_idx.len()];
    for (ei, ep) in eroded_polys.iter().enumerate() {
        if ep.outer.len() < 3 {
            continue;
        }
        let eb = eroded_cores.bboxes[ei];
        if let Some(oi) = opened_idx
            .iter()
            .position(|op| pour_contains_eroded_core(op, ep, eb))
        {
            if eroded_cores.areas[ei] >= min_comp_area {
                sig_cores_in_opened[oi].push(ei);
            }
            if fallback_core[oi]
                .is_none_or(|prev| eroded_cores.areas[ei] > eroded_cores.areas[prev])
            {
                fallback_core[oi] = Some(ei);
            }
        }
    }
    let opened_cores: Vec<Vec<usize>> = (0..opened_idx.len())
        .map(|oi| {
            if !sig_cores_in_opened[oi].is_empty() {
                sig_cores_in_opened[oi].clone()
            } else {
                fallback_core[oi].into_iter().collect()
            }
        })
        .collect();
    let real_opened: Vec<bool> = (0..opened_idx.len())
        .map(|oi| !opened_cores[oi].is_empty() || !opened_groups[oi].is_empty())
        .collect();
    let sig_opened = (0..opened_idx.len())
        .filter(|&oi| real_opened[oi] && opened_areas[oi] >= min_comp_area)
        .count();
    if term_indices.len() <= 1 && sig_eroded_ids.len() < 2 && sig_opened < 2 {
        return Vec::new();
    }

    let mut opened_paths = Paths64::new();
    for p in &opened_polys {
        opened_paths.extend(pour_poly_to_paths64(p));
    }
    let dropped_polys = boolean_op_to_pour_polys(ClipType::Difference, &test_paths, &opened_paths);
    let max_pinch_dist = (ctx.min_neck_width * 2).max(500_000);
    let term_tier2_dist = (ctx.min_neck_width / 2).max(100_000);
    let mut dp_cache = DroppedCache::new(&dropped_polys, max_pinch_dist);
    let view = OpenedView {
        idx: &opened_idx,
        cores: &opened_cores,
        groups: &opened_groups,
        scene: ctx.scene,
    };

    let mut candidates: Vec<NeckCandidate> = Vec::new();
    if term_indices.len() >= 2 {
        let mut dp_terms: BTreeMap<usize, DroppedTermGroup> = BTreeMap::new();
        let mut unmatched_dropped = Vec::new();
        for &ti in &dropped_terms {
            let term = &ctx.scene.terminals[ti];
            if let Some((tier, d, di)) = dp_cache.match_term(term, term_tier2_dist) {
                dp_terms
                    .entry(di)
                    .and_modify(|g| {
                        g.terms.push(ti);
                        if (tier, d) < (g.best_tier, g.best_dist) {
                            g.best_tier = tier;
                            g.best_dist = d;
                            g.anchor_pt = term.center;
                        }
                    })
                    .or_insert_with(|| DroppedTermGroup {
                        terms: vec![ti],
                        best_tier: tier,
                        best_dist: d,
                        anchor_pt: term.center,
                    });
            } else {
                unmatched_dropped.push(ti);
            }
        }
        let unmatched_clusters =
            cluster_unmatched_terms(&unmatched_dropped, ctx.scene, ctx.min_neck_width);

        let term_bearing_root = (0..opened_idx.len())
            .filter(|&oi| real_opened[oi] && !opened_groups[oi].is_empty())
            .max_by(|&a, &b| {
                opened_groups[a]
                    .len()
                    .cmp(&opened_groups[b].len())
                    .then_with(|| opened_areas[a].total_cmp(&opened_areas[b]))
            });

        let mut dp_anchor: BTreeMap<usize, usize> = BTreeMap::new();
        for &di in dp_terms.keys() {
            let touched: Vec<usize> = dp_cache
                .touched_opened(di, &opened_idx)
                .into_iter()
                .filter(|&oi| real_opened[oi])
                .collect();
            let anchor = if let Some(mr) = term_bearing_root
                && touched.contains(&mr)
            {
                Some(mr)
            } else {
                touched.iter().copied().max_by(|&a, &b| {
                    (!opened_groups[a].is_empty())
                        .cmp(&!opened_groups[b].is_empty())
                        .then_with(|| opened_areas[a].total_cmp(&opened_areas[b]))
                })
            };
            if let Some(aoi) = anchor {
                dp_anchor.insert(di, aoi);
            }
        }

        let root_oi = term_bearing_root.or_else(|| {
            dp_anchor
                .values()
                .copied()
                .max_by(|&a, &b| opened_areas[a].total_cmp(&opened_areas[b]))
                .or_else(|| {
                    (0..opened_idx.len())
                        .filter(|&oi| real_opened[oi])
                        .max_by(|&a, &b| opened_areas[a].total_cmp(&opened_areas[b]))
                })
        });

        let mut covered_by_non_dropped = vec![false; opened_idx.len()];
        for (_, touches) in &non_dropped_touches {
            for &oi in touches {
                covered_by_non_dropped[oi] = true;
            }
        }
        let mut important: Vec<bool> = (0..opened_idx.len())
            .map(|oi| real_opened[oi] && !opened_groups[oi].is_empty())
            .collect();
        for &anchor in dp_anchor.values() {
            if real_opened[anchor] && !covered_by_non_dropped[anchor] {
                important[anchor] = true;
            }
        }

        if important.iter().filter(|&&b| b).count() >= 2
            && let Some(root) = root_oi
        {
            let (order, parent_edge) = build_opened_tree(
                root,
                &important,
                &real_opened,
                &opened_idx,
                &mut dp_cache,
                true,
                max_pinch_dist,
            );
            let grouped = group_tree_edges(&order, &parent_edge);
            let dp_parent: BTreeMap<usize, usize> = grouped
                .iter()
                .filter_map(|(dp_opt, edges)| dp_opt.map(|di| (di, edges[0].parent)))
                .collect();

            let mut subtree_terms: Vec<Vec<usize>> = opened_groups.clone();
            for (&di, g) in &dp_terms {
                if let Some(&parent) = dp_parent.get(&di) {
                    // Attach bridge-resident dropped terms to the shallowest parent for ancestor edges.
                    subtree_terms[parent].extend_from_slice(&g.terms);
                } else if let Some(&aoi) = dp_anchor.get(&di) {
                    subtree_terms[aoi].extend_from_slice(&g.terms);
                }
            }
            for &v in order.iter().rev() {
                if let Some(ref edge) = parent_edge[v] {
                    let child_terms = subtree_terms[v].clone();
                    subtree_terms[edge.parent].extend_from_slice(&child_terms);
                }
            }

            for (dp_opt, edges) in grouped {
                let extra_dropped = dp_opt.and_then(|di| dp_terms.remove(&di));
                let mut probe =
                    view.probe_for_edges(&edges, dp_opt, &mut eroded_cores, &mut dp_cache);
                if let Some(ref g) = extra_dropped {
                    for &ti in &g.terms {
                        if !probe.terms.contains(&ti) {
                            probe.terms.push(ti);
                        }
                    }
                }
                let child_set: HashSet<usize> = edges.iter().map(|e| e.child).collect();
                let mut child_groups: Vec<&[usize]> = Vec::new();
                let mut taken: HashSet<usize> = HashSet::new();
                for edge in &edges {
                    if !has_ancestor_in(edge.child, &parent_edge, &child_set) {
                        let st = subtree_terms[edge.child].as_slice();
                        if !st.is_empty() {
                            taken.extend(st.iter().copied());
                            child_groups.push(st);
                        }
                    }
                }
                if let Some(ref g) = extra_dropped {
                    taken.extend(g.terms.iter().copied());
                }
                let rest: Vec<usize> = term_indices
                    .iter()
                    .copied()
                    .filter(|ti| !taken.contains(ti))
                    .collect();
                let mut separated_groups = Vec::new();
                if !rest.is_empty() {
                    separated_groups.push(term_labels(&rest, ctx.scene));
                }
                for cg in child_groups {
                    separated_groups.push(term_labels(cg, ctx.scene));
                }
                if let Some(ref g) = extra_dropped
                    && !g.terms.is_empty()
                {
                    separated_groups.push(term_labels(&g.terms, ctx.scene));
                }
                let anchor_pt = edges
                    .iter()
                    .find_map(|e| e.anchor_pt)
                    .or_else(|| extra_dropped.map(|g| g.anchor_pt))
                    .unwrap_or_else(|| edge_midpoint(edges[0], &opened_idx));
                let loc = match dp_opt {
                    Some(di) => NeckLoc::Dropped {
                        di,
                        anchor: Some(anchor_pt),
                    },
                    None => NeckLoc::Point(anchor_pt),
                };
                candidates.push(NeckCandidate {
                    loc,
                    probe,
                    separated_groups,
                });
            }
        }

        let make_dropped_groups = |d_terms: &[usize]| -> Vec<Vec<String>> {
            let d_set: HashSet<usize> = d_terms.iter().copied().collect();
            let rest: Vec<usize> = term_indices
                .iter()
                .copied()
                .filter(|ti| !d_set.contains(ti))
                .collect();
            let mut groups = Vec::new();
            if !rest.is_empty() {
                groups.push(term_labels(&rest, ctx.scene));
            }
            groups.push(term_labels(d_terms, ctx.scene));
            groups
        };

        for (di, g) in dp_terms {
            let anchor_oi = dp_anchor.get(&di).copied().or(root_oi);
            let target = CoreTarget::Pour(dp_cache.get_idx(di));
            let probe = view.make_dropped_probe(
                anchor_oi,
                target,
                g.anchor_pt,
                term_indices,
                &g.terms,
                &mut eroded_cores,
            );
            candidates.push(NeckCandidate {
                loc: NeckLoc::Dropped {
                    di,
                    anchor: Some(g.anchor_pt),
                },
                probe,
                separated_groups: make_dropped_groups(&g.terms),
            });
        }

        for cluster in unmatched_clusters {
            let fb_pos = cluster
                .iter()
                .map(|&ti| ctx.scene.terminals[ti].center)
                .min_by_key(|p| (p.x, p.y))
                .unwrap();
            let probe = view.make_dropped_probe(
                root_oi,
                CoreTarget::Pt(fb_pos),
                fb_pos,
                term_indices,
                &cluster,
                &mut eroded_cores,
            );
            candidates.push(NeckCandidate {
                loc: NeckLoc::Point(fb_pos),
                probe,
                separated_groups: make_dropped_groups(&cluster),
            });
        }
    } else {
        let mut case2_groups: Vec<Vec<String>> = opened_groups
            .iter()
            .filter(|g| !g.is_empty())
            .map(|g| term_labels(g, ctx.scene))
            .collect();
        if !dropped_terms.is_empty() {
            case2_groups.push(term_labels(&dropped_terms, ctx.scene));
        }
        if sig_opened >= 2 {
            let important: Vec<bool> = (0..opened_idx.len())
                .map(|oi| real_opened[oi] && opened_areas[oi] >= min_comp_area)
                .collect();
            let root = (0..opened_idx.len())
                .filter(|&oi| important[oi])
                .max_by(|&a, &b| opened_areas[a].total_cmp(&opened_areas[b]))
                .unwrap_or(0);
            let (order, parent_edge) = build_opened_tree(
                root,
                &important,
                &real_opened,
                &opened_idx,
                &mut dp_cache,
                true,
                max_pinch_dist,
            );
            let mut used_dps = HashSet::new();
            for (dp_opt, edges) in group_tree_edges(&order, &parent_edge) {
                let probe = view.probe_for_edges(&edges, dp_opt, &mut eroded_cores, &mut dp_cache);
                let anchor_pt = edges
                    .iter()
                    .find_map(|e| e.anchor_pt)
                    .unwrap_or_else(|| edge_midpoint(edges[0], &opened_idx));
                let loc = match dp_opt {
                    Some(di) => {
                        used_dps.insert(di);
                        NeckLoc::Dropped {
                            di,
                            anchor: Some(anchor_pt),
                        }
                    }
                    None => NeckLoc::Point(anchor_pt),
                };
                candidates.push(NeckCandidate {
                    loc,
                    probe,
                    separated_groups: case2_groups.clone(),
                });
            }
            // Also emit internal circular-via pinches hidden when miter dilation re-merged eroded cores.
            for cores in &sig_cores_in_opened {
                if cores.len() >= 2 {
                    push_eroded_mst_candidates(
                        cores,
                        &eroded_cores,
                        &mut dp_cache,
                        &used_dps,
                        &case2_groups,
                        &mut candidates,
                    );
                }
            }
        } else if sig_eroded_ids.len() >= 2 {
            push_eroded_mst_candidates(
                &sig_eroded_ids,
                &eroded_cores,
                &mut dp_cache,
                &HashSet::new(),
                &case2_groups,
                &mut candidates,
            );
        }
    }

    if candidates.is_empty() {
        return Vec::new();
    }
    debug_assert!(
        candidates
            .iter()
            .all(|c| c.probe.cores.len() + c.probe.terms.len() >= 2)
    );

    let widths = measure_neck_widths(
        &test_paths,
        ctx.min_neck_width,
        ctx.scene,
        &eroded_cores,
        &candidates,
    );
    let island_count = opened_polys.len().max(1);
    let mut chokes = Vec::with_capacity(candidates.len());
    for (cand, actual_width) in candidates.into_iter().zip(widths) {
        let (bridge_pts, choke_pos) = match cand.loc {
            NeckLoc::Dropped { di, anchor } => {
                let dp = &dropped_polys[di];
                let center = dp_cache.bboxes[di]
                    .unwrap_or_else(|| BBoxNm::from_pts(&dp.outer))
                    .center();
                let pos = if dp_cache.get_idx(di).contains_pt(center) {
                    center
                } else {
                    let ref_pt = anchor.unwrap_or(center);
                    if dp_cache.get_idx(di).contains_pt(ref_pt) {
                        ref_pt
                    } else {
                        closest_on_pour_boundary(dp, ref_pt).0
                    }
                };
                (dp.outer.as_slice(), pos)
            }
            NeckLoc::Point(pos) => (&[][..], pos),
        };

        let blockers = find_neck_blockers(
            bridge_pts,
            choke_pos,
            ctx.min_neck_width,
            &ctx.scene.obstacles,
        );
        let blocker_names: Vec<String> = blockers.iter().map(|b| b.label.clone()).collect();
        let message = format!(
            "narrow copper neck ({:.3} mm < {:.3} mm) in pour '{}' ({} on {}) caused by [{}]",
            actual_width as f64 / 1e6,
            ctx.min_neck_width as f64 / 1e6,
            ctx.pour_name,
            ctx.filled.net,
            ctx.filled.layer,
            blocker_names.join(", ")
        );
        chokes.push(ZoneChoke {
            kind: ChokeKind::NarrowNeck,
            pour_name: ctx.pour_name.to_string(),
            net: ctx.filled.net.clone(),
            layer: ctx.filled.layer.clone(),
            pos: choke_pos,
            min_neck_width_nm: actual_width,
            required_width_nm: ctx.min_neck_width,
            island_count,
            separated_groups: cand.separated_groups,
            blockers,
            message,
        });
    }
    chokes.sort_by(|a, b| {
        a.min_neck_width_nm
            .cmp(&b.min_neck_width_nm)
            .then_with(|| a.pos.x.cmp(&b.pos.x))
            .then_with(|| a.pos.y.cmp(&b.pos.y))
            .then_with(|| a.separated_groups.cmp(&b.separated_groups))
    });
    chokes
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dropped_cache_match_term_respects_holes_and_blocks_huge_holed_tier2_hijack() {
        let small_holed = PourPoly {
            outer: vec![
                Pt::new(0, 0),
                Pt::new(1_000_000, 0),
                Pt::new(1_000_000, 1_000_000),
                Pt::new(0, 1_000_000),
            ],
            holes: vec![vec![
                Pt::new(200_000, 200_000),
                Pt::new(800_000, 200_000),
                Pt::new(800_000, 800_000),
                Pt::new(200_000, 800_000),
            ]],
        };
        let solid_other = PourPoly {
            outer: vec![
                Pt::new(2_000_000, 0),
                Pt::new(3_000_000, 0),
                Pt::new(3_000_000, 1_000_000),
                Pt::new(2_000_000, 1_000_000),
            ],
            holes: Vec::new(),
        };
        let pts = vec![
            Pt::new(450_000, 450_000),
            Pt::new(550_000, 450_000),
            Pt::new(550_000, 550_000),
            Pt::new(450_000, 550_000),
        ];
        let term = Terminal {
            label: "T0".into(),
            center: Pt::new(500_000, 500_000),
            bbox: BBoxNm::from_pts(&pts),
            poly: pts_to_path64(&pts),
            pts,
            axes: (1.0, 0.0),
            thermal_relief: false,
        };
        // Term is inside the hole (dist 250um to hole edge); solid_other is far (> 500um) away.
        let polys = [solid_other, small_holed];
        let mut cache = DroppedCache::new(&polys, 500_000);
        let picked = cache.match_term(&term, 500_000);
        assert_eq!(picked.map(|(_, _, di)| di), Some(1));
        assert!(cache.match_term(&term, 100_000).is_none());

        // Term inside a huge-holed web must NOT jump via Tier 2 to a nearby unrelated sliver.
        let huge_web = PourPoly {
            outer: vec![
                Pt::new(0, 0),
                Pt::new(10_000_000, 0),
                Pt::new(10_000_000, 10_000_000),
                Pt::new(0, 10_000_000),
            ],
            holes: vec![vec![
                Pt::new(300_000, 300_000),
                Pt::new(9_700_000, 300_000),
                Pt::new(9_700_000, 9_700_000),
                Pt::new(300_000, 9_700_000),
            ]],
        };
        let nearby_sliver = PourPoly {
            outer: vec![
                Pt::new(450_000, 450_000),
                Pt::new(650_000, 450_000),
                Pt::new(650_000, 650_000),
                Pt::new(450_000, 650_000),
            ],
            holes: Vec::new(),
        };
        let web_pts = vec![
            Pt::new(100_000, 450_000),
            Pt::new(200_000, 450_000),
            Pt::new(200_000, 550_000),
            Pt::new(100_000, 550_000),
        ];
        let web_term = Terminal {
            label: "T_WEB".into(),
            center: Pt::new(150_000, 500_000),
            bbox: BBoxNm::from_pts(&web_pts),
            poly: pts_to_path64(&web_pts),
            pts: web_pts,
            axes: (1.0, 0.0),
            thermal_relief: false,
        };
        let web_polys = [huge_web, nearby_sliver];
        let mut web_cache = DroppedCache::new(&web_polys, 500_000);
        assert!(web_cache.match_term(&web_term, 400_000).is_none());
    }

    #[test]
    fn pick_best_opened_is_order_independent_and_prefers_count_then_area() {
        let big = PourPoly {
            outer: vec![
                Pt::new(0, 0),
                Pt::new(10_000_000, 0),
                Pt::new(10_000_000, 10_000_000),
                Pt::new(0, 10_000_000),
            ],
            holes: Vec::new(),
        };
        let small = PourPoly {
            outer: vec![
                Pt::new(10_000_000, 0),
                Pt::new(12_000_000, 0),
                Pt::new(12_000_000, 10_000_000),
                Pt::new(10_000_000, 10_000_000),
            ],
            holes: Vec::new(),
        };
        let term_pts = vec![
            Pt::new(9_800_000, 4_800_000),
            Pt::new(10_200_000, 4_800_000),
            Pt::new(10_200_000, 5_200_000),
            Pt::new(9_800_000, 5_200_000),
        ];
        let term = Terminal {
            label: "T_BOUND".into(),
            center: Pt::new(10_000_000, 5_000_000),
            bbox: BBoxNm::from_pts(&term_pts),
            poly: pts_to_path64(&term_pts),
            pts: term_pts,
            axes: (1.0, 0.0),
            thermal_relief: false,
        };
        let idx_ab = [IndexedPour::new(&big), IndexedPour::new(&small)];
        let areas_ab = [pour_poly_area(&big), pour_poly_area(&small)];
        let idx_ba = [IndexedPour::new(&small), IndexedPour::new(&big)];
        let areas_ba = [pour_poly_area(&small), pour_poly_area(&big)];
        let t_ab = terminal_touched_opened(&idx_ab, &term);
        let t_ba = terminal_touched_opened(&idx_ba, &term);
        assert_eq!(
            pick_best_opened(&t_ab, &[1, 1], &idx_ab, &areas_ab),
            Some(0)
        );
        assert_eq!(
            pick_best_opened(&t_ba, &[1, 1], &idx_ba, &areas_ba),
            Some(1)
        );
        assert_eq!(
            pick_best_opened(&t_ab, &[1, 2], &idx_ab, &areas_ab),
            Some(1)
        );
    }

    #[test]
    fn cluster_unmatched_terms_does_not_chain_across_bga_row() {
        let make_term = |i: i64| {
            let cx = i * 400_000;
            let pts = vec![
                Pt::new(cx - 50_000, -50_000),
                Pt::new(cx + 50_000, -50_000),
                Pt::new(cx + 50_000, 50_000),
                Pt::new(cx - 50_000, 50_000),
            ];
            Terminal {
                label: format!("T{i}"),
                center: Pt::new(cx, 0),
                bbox: BBoxNm::from_pts(&pts),
                poly: pts_to_path64(&pts),
                pts,
                axes: (1.0, 0.0),
                thermal_relief: false,
            }
        };
        let scene = LayerScene {
            terminals: (0..10).map(make_term).collect(),
            obstacles: Vec::new(),
        };
        let ids: Vec<usize> = (0..10).collect();
        let clusters = cluster_unmatched_terms(&ids, &scene, 450_000);
        // Complete linkage bounds each cluster diameter <= 450um (at most 2 adjacent 400um-pitch balls).
        assert_eq!(
            clusters.len(),
            5,
            "must not single-linkage chain: {clusters:?}"
        );
        assert!(clusters.iter().all(|c| c.len() <= 2));
    }
}
