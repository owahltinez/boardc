use clipper2_rust::{
    ClipType, EndType, FillRule, JoinType, Paths64, difference_64, inflate_paths_64, intersect_64,
    simplify_paths, union_subjects_64,
};

use crate::geom::{
    GridQueryScratch, SpatialGrid, ensure_ccw, path64_to_pts, point_to_polygon_dist,
    polygon_to_polygon_dist, pts_to_path64, segment_to_polygon_dist,
};
use crate::ir::{BBoxNm, BoardIr, FilledPour, Nm, PourPoly, PourSpec, Pt};
use crate::poly_index::{IndexedPour, IndexedRing};
use crate::zone_scene::{
    ARC_TOLERANCE, LayerScene, Obstacle, Terminal, add_cutout_obstacles, boolean_op_to_pour_polys,
    build_board_copper_region, collect_layer_scene, indexed_pour_intersects_terminal,
    match_pour_specs, paths_to_pour_polys, pour_poly_area, pour_poly_to_paths64,
};
use crate::zones::{BlockerRef, ChokeKind, ZoneChoke};

const CHOKE_SIMPLIFY_EPS: f64 = 2_000.0;

fn blocker_ref(obs: &Obstacle, ref_pt: Pt) -> BlockerRef {
    BlockerRef {
        kind: obs.kind,
        net: obs.net.clone(),
        label: obs.label.clone(),
        pos: obs.pos,
        dist_nm: obs.pos.dist(ref_pt).round() as Nm,
    }
}

fn flood_reachable(seeds: &[bool], adj: &[Vec<usize>]) -> Vec<bool> {
    let mut reach = seeds.to_vec();
    let mut stack: Vec<usize> = (0..seeds.len()).filter(|&i| reach[i]).collect();
    while let Some(u) = stack.pop() {
        for &v in &adj[u] {
            if !reach[v] {
                reach[v] = true;
                stack.push(v);
            }
        }
    }
    reach
}

fn bbox_dist_sq(a: BBoxNm, b: BBoxNm) -> f64 {
    let dx = (a.min_x - b.max_x).max(b.min_x - a.max_x).max(0) as f64;
    let dy = (a.min_y - b.max_y).max(b.min_y - a.max_y).max(0) as f64;
    dx * dx + dy * dy
}

fn closest_pt_on_segment(p: Pt, a: Pt, b: Pt) -> (Pt, f64) {
    let abx = (b.x - a.x) as f64;
    let aby = (b.y - a.y) as f64;
    let len_sq = abx * abx + aby * aby;
    if len_sq == 0.0 {
        return (a, p.dist_sq(a));
    }
    let t = ((((p.x - a.x) as f64) * abx + ((p.y - a.y) as f64) * aby) / len_sq).clamp(0.0, 1.0);
    let qx = a.x as f64 + t * abx;
    let qy = a.y as f64 + t * aby;
    let dx = p.x as f64 - qx;
    let dy = p.y as f64 - qy;
    (
        Pt::new(qx.round() as Nm, qy.round() as Nm),
        dx * dx + dy * dy,
    )
}

fn segments_intersection_pt(a1: Pt, a2: Pt, b1: Pt, b2: Pt) -> Option<Pt> {
    let ab_x = (a2.x - a1.x) as i128;
    let ab_y = (a2.y - a1.y) as i128;
    let cd_x = (b2.x - b1.x) as i128;
    let cd_y = (b2.y - b1.y) as i128;
    let denom = ab_x * cd_y - ab_y * cd_x;
    let ac_x = (b1.x - a1.x) as i128;
    let ac_y = (b1.y - a1.y) as i128;
    if denom != 0 {
        let t_num = ac_x * cd_y - ac_y * cd_x;
        let u_num = ac_x * ab_y - ac_y * ab_x;
        let (t_ok, u_ok) = if denom > 0 {
            (0 <= t_num && t_num <= denom, 0 <= u_num && u_num <= denom)
        } else {
            (denom <= t_num && t_num <= 0, denom <= u_num && u_num <= 0)
        };
        if t_ok && u_ok {
            let t = t_num as f64 / denom as f64;
            return Some(Pt::new(
                a1.x + (t * ab_x as f64).round() as Nm,
                a1.y + (t * ab_y as f64).round() as Nm,
            ));
        }
        return None;
    }
    if ac_x * ab_y - ac_y * ab_x != 0 {
        return None;
    }
    let len_sq = (ab_x * ab_x + ab_y * ab_y) as f64;
    if len_sq == 0.0 {
        return (a1 == b1).then_some(a1);
    }
    let t1 = ((b1.x - a1.x) as i128 * ab_x + (b1.y - a1.y) as i128 * ab_y) as f64 / len_sq;
    let t2 = ((b2.x - a1.x) as i128 * ab_x + (b2.y - a1.y) as i128 * ab_y) as f64 / len_sq;
    let lo = t1.min(t2).max(0.0);
    let hi = t1.max(t2).min(1.0);
    (lo <= hi).then(|| {
        let tm = 0.5 * (lo + hi);
        Pt::new(
            a1.x + (tm * ab_x as f64).round() as Nm,
            a1.y + (tm * ab_y as f64).round() as Nm,
        )
    })
}

fn closest_points_between_segments(a1: Pt, a2: Pt, b1: Pt, b2: Pt) -> (Pt, Pt, f64) {
    if let Some(p) = segments_intersection_pt(a1, a2, b1, b2) {
        return (p, p, 0.0);
    }
    let (q1, d1) = closest_pt_on_segment(a1, b1, b2);
    let (q2, d2) = closest_pt_on_segment(a2, b1, b2);
    let (q3, d3) = closest_pt_on_segment(b1, a1, a2);
    let (q4, d4) = closest_pt_on_segment(b2, a1, a2);
    let mut best = (a1, q1, d1);
    if d2 < best.2 {
        best = (a2, q2, d2);
    }
    if d3 < best.2 {
        best = (q3, b1, d3);
    }
    if d4 < best.2 {
        best = (q4, b2, d4);
    }
    (best.0, best.1, best.2.sqrt())
}

fn edge_bbox(a: Pt, b: Pt) -> BBoxNm {
    BBoxNm::new(a.x.min(b.x), a.y.min(b.y), a.x.max(b.x), a.y.max(b.y))
}

fn closest_points_between_rings(a: &IndexedRing, b: &IndexedRing) -> (Pt, Pt, f64) {
    let na = a.pts.len();
    let nb = b.pts.len();
    if na < 2 || nb < 2 {
        return (Pt::new(0, 0), Pt::new(0, 0), f64::INFINITY);
    }
    let (small, big, swapped) = if na <= nb {
        (a, b, false)
    } else {
        (b, a, true)
    };
    let ns = small.pts.len();
    let nbig = big.pts.len();
    let mut best = (Pt::new(0, 0), Pt::new(0, 0), f64::INFINITY);
    let stride_s = (ns / 128).max(1);
    let stride_b = (nbig / 128).max(1);
    for i in (0..ns).step_by(stride_s) {
        let s1 = small.pts[i];
        let s2 = small.pts[(i + 1) % ns];
        let es = edge_bbox(s1, s2);
        for j in (0..nbig).step_by(stride_b) {
            let b1 = big.pts[j];
            let b2 = big.pts[(j + 1) % nbig];
            let eb = edge_bbox(b1, b2);
            if bbox_dist_sq(es, eb) >= best.2 * best.2 {
                continue;
            }
            let cand = closest_points_between_segments(s1, s2, b1, b2);
            if cand.2 < best.2 {
                best = cand;
            }
        }
    }
    if (stride_s > 1 || stride_b > 1) && best.2 > 0.0 {
        let cand_s: Vec<(Pt, Pt, BBoxNm)> = (0..ns)
            .filter_map(|i| {
                let s1 = small.pts[i];
                let s2 = small.pts[(i + 1) % ns];
                let es = edge_bbox(s1, s2);
                (bbox_dist_sq(es, big.bbox) <= best.2 * best.2).then_some((s1, s2, es))
            })
            .collect();
        let cand_b: Vec<(Pt, Pt, BBoxNm)> = (0..nbig)
            .filter_map(|j| {
                let b1 = big.pts[j];
                let b2 = big.pts[(j + 1) % nbig];
                let eb = edge_bbox(b1, b2);
                (bbox_dist_sq(eb, small.bbox) <= best.2 * best.2).then_some((b1, b2, eb))
            })
            .collect();
        if cand_s.len() * cand_b.len() <= 32_768 {
            for &(s1, s2, es) in &cand_s {
                for &(b1, b2, eb) in &cand_b {
                    if bbox_dist_sq(es, eb) >= best.2 * best.2 {
                        continue;
                    }
                    let cand = closest_points_between_segments(s1, s2, b1, b2);
                    if cand.2 < best.2 {
                        best = cand;
                        if best.2 <= 0.0 {
                            break;
                        }
                    }
                }
                if best.2 <= 0.0 {
                    break;
                }
            }
        } else {
            let cell_nm = (best.2.ceil() as Nm).clamp(250_000, 4_000_000);
            let grid = SpatialGrid::new(cand_b.iter().map(|e| e.2), cell_nm);
            let mut scratch = GridQueryScratch::default();
            let mut hits = Vec::new();
            for &(s1, s2, es) in &cand_s {
                let pad = (best.2.ceil() as Nm).saturating_add(1);
                grid.query_with(es.expand(pad), &mut scratch, &mut hits);
                for &hi in &hits {
                    let (b1, b2, eb) = cand_b[hi];
                    if bbox_dist_sq(es, eb) >= best.2 * best.2 {
                        continue;
                    }
                    let cand = closest_points_between_segments(s1, s2, b1, b2);
                    if cand.2 < best.2 {
                        best = cand;
                        if best.2 <= 0.0 {
                            break;
                        }
                    }
                }
                if best.2 <= 0.0 {
                    break;
                }
            }
        }
    }
    if swapped {
        (best.1, best.0, best.2)
    } else {
        best
    }
}

fn closest_points_between_pours<'a, 'b>(
    a: &'a IndexedPour,
    b: &'b IndexedPour,
) -> (&'a IndexedRing, &'b IndexedRing, Pt, Pt, f64) {
    let (pa, pb, d) = closest_points_between_rings(&a.outer, &b.outer);
    let mut best = (&a.outer, &b.outer, pa, pb, d);
    let mut check_pair = |ra: &'a IndexedRing, rb: &'b IndexedRing| {
        if bbox_dist_sq(ra.bbox, rb.bbox) >= best.4 * best.4 {
            return;
        }
        let (p0, p1, dist) = closest_points_between_rings(ra, rb);
        if dist < best.4 {
            best = (ra, rb, p0, p1, dist);
        }
    };
    for hb in &b.holes {
        check_pair(&a.outer, hb);
    }
    for ha in &a.holes {
        check_pair(ha, &b.outer);
        for hb in &b.holes {
            check_pair(ha, hb);
        }
    }
    best
}

fn obstacle_touches_ring(obs: &Obstacle, obs_pts: &[Pt], ring: &IndexedRing, margin: Nm) -> bool {
    if !ring.bbox.expand(margin).intersects(obs.cleared_bbox) {
        return false;
    }
    ring.min_dist_to_poly_edges_bounded(obs_pts, obs.cleared_bbox, margin) <= margin as f64
}

fn get_obs_poly<'a>(
    obstacles: &[Obstacle],
    cache: &'a mut [Option<Vec<Pt>>],
    idx: usize,
) -> &'a [Pt] {
    cache[idx].get_or_insert_with(|| path64_to_pts(&obstacles[idx].cleared_poly))
}

fn find_split_blockers(
    ring_a: &IndexedRing,
    ring_b: &IndexedRing,
    pa: Pt,
    pb: Pt,
    obstacles: &[Obstacle],
) -> Vec<BlockerRef> {
    let mid = pa.midpoint(pb);
    let margin = 120_000;
    let mut obs_polys: Vec<Option<Vec<Pt>>> = vec![None; obstacles.len()];

    let ring_a_exp = ring_a.bbox.expand(margin);
    let ring_b_exp = ring_b.bbox.expand(margin);
    let mut touches_a = vec![false; obstacles.len()];
    let mut touches_b = vec![false; obstacles.len()];
    for (i, o) in obstacles.iter().enumerate() {
        if ring_a_exp.intersects(o.cleared_bbox) {
            let pts = get_obs_poly(obstacles, &mut obs_polys, i);
            touches_a[i] = obstacle_touches_ring(o, pts, ring_a, margin);
        }
        if ring_b_exp.intersects(o.cleared_bbox) {
            let pts = get_obs_poly(obstacles, &mut obs_polys, i);
            touches_b[i] = obstacle_touches_ring(o, pts, ring_b, margin);
        }
    }

    let grid = SpatialGrid::new(obstacles.iter().map(|o| o.cleared_bbox), 2_000_000);
    let mut scratch = GridQueryScratch::default();
    let mut cands = Vec::new();
    let mut adj = vec![Vec::new(); obstacles.len()];
    for i in 0..obstacles.len() {
        let bi = obstacles[i].cleared_bbox.expand(margin);
        grid.query_with(bi, &mut scratch, &mut cands);
        for &j in &cands {
            if j <= i || !bi.intersects(obstacles[j].cleared_bbox) {
                continue;
            }
            if obs_polys[i].is_none() {
                obs_polys[i] = Some(path64_to_pts(&obstacles[i].cleared_poly));
            }
            if obs_polys[j].is_none() {
                obs_polys[j] = Some(path64_to_pts(&obstacles[j].cleared_poly));
            }
            let pi = obs_polys[i].as_deref().unwrap();
            let pj = obs_polys[j].as_deref().unwrap();
            if polygon_to_polygon_dist(pi, pj) <= margin as f64 {
                adj[i].push(j);
                adj[j].push(i);
            }
        }
    }

    let reach_a = flood_reachable(&touches_a, &adj);
    let reach_b = flood_reachable(&touches_b, &adj);

    let mut refs: Vec<BlockerRef> = (0..obstacles.len())
        .filter(|&i| (touches_a[i] && touches_b[i]) || (reach_a[i] && reach_b[i]))
        .map(|i| blocker_ref(&obstacles[i], mid))
        .collect();

    if refs.is_empty() {
        let gap_limit = pa.dist(pb) + 500_000.0;
        let seg_box = BBoxNm::from_pts(&[pa, pb]).expand(gap_limit.ceil() as Nm);
        for (i, obs) in obstacles.iter().enumerate() {
            if !obs.cleared_bbox.intersects(seg_box) {
                continue;
            }
            let pts = get_obs_poly(obstacles, &mut obs_polys, i);
            let d = segment_to_polygon_dist(pa, pb, pts);
            if d <= gap_limit {
                refs.push(blocker_ref(obs, mid));
            }
        }
    }
    refs.sort_by_key(|r| r.dist_nm);
    refs.dedup_by(|a, b| a.label == b.label && a.pos == b.pos);
    refs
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

fn measure_neck_width(
    test_paths: &Paths64,
    max_width: Nm,
    scene: &LayerScene,
    term_indices: &[usize],
) -> Nm {
    let mut lo: Nm = 0;
    let mut hi: Nm = max_width;
    for _ in 0..8 {
        if hi - lo <= 2_000 {
            break;
        }
        let mid = (lo + hi) / 2;
        let eroded = inflate_paths_64(
            test_paths,
            -(mid as f64 / 2.0),
            JoinType::Miter,
            EndType::Polygon,
            2.0,
            ARC_TOLERANCE,
        );
        let comps = paths_to_pour_polys(&eroded);
        let intact = if comps.len() == 1 {
            if term_indices.len() < 2 {
                true
            } else {
                let idx0 = IndexedPour::new(&comps[0]);
                term_indices
                    .iter()
                    .all(|&ti| indexed_pour_intersects_terminal(&idx0, &scene.terminals[ti]))
            }
        } else {
            false
        };
        if intact {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    lo
}

fn find_neck_blockers(
    bridge_pts: &[Pt],
    choke_pos: Pt,
    min_neck_width: Nm,
    obstacles: &[Obstacle],
) -> Vec<BlockerRef> {
    let margin_nm: Nm = 100_000;
    let margin = margin_nm as f64;
    let bridge_bbox = if bridge_pts.len() >= 3 {
        Some(BBoxNm::from_pts(bridge_pts).expand(margin_nm))
    } else {
        None
    };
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
            let d = point_to_polygon_dist(choke_pos, &obs_pts);
            if d <= wider {
                hits.push(blocker_ref(obs, choke_pos));
            }
        }
    }
    hits.sort_by_key(|r| r.dist_nm);
    hits.dedup_by(|a, b| a.label == b.label && a.pos == b.pos);
    hits
}

struct PourAnalysisCtx<'a> {
    spec: Option<&'a PourSpec>,
    board_region: &'a Paths64,
    pour_name: &'a str,
    filled: &'a FilledPour,
    min_neck_width: Nm,
    scene: &'a LayerScene,
}

fn is_better_opened(cand: (bool, f64, BBoxNm), best: (bool, f64, BBoxNm)) -> bool {
    cand.0
        .cmp(&best.0)
        .then_with(|| cand.1.total_cmp(&best.1))
        .then_with(|| best.2.min_x.cmp(&cand.2.min_x))
        .then_with(|| best.2.min_y.cmp(&cand.2.min_y))
        .then_with(|| best.2.max_x.cmp(&cand.2.max_x))
        .then_with(|| best.2.max_y.cmp(&cand.2.max_y))
        .is_gt()
}

fn assign_terminal_to_opened(
    opened_idx: &[IndexedPour],
    opened_areas: &[f64],
    term: &Terminal,
) -> (Option<usize>, Vec<usize>) {
    let mut touches = Vec::new();
    let mut best: Option<(usize, bool, f64, BBoxNm)> = None;
    for (oi, op) in opened_idx.iter().enumerate() {
        if !op.outer.bbox.intersects(term.bbox) {
            continue;
        }
        let contains = op.contains_pt(term.center);
        if !contains && !op.intersects_poly(&term.pts, term.bbox) {
            continue;
        }
        touches.push(oi);
        let cand = (contains, opened_areas[oi], op.outer.bbox);
        if best.is_none_or(|(_, bc, ba, bb)| is_better_opened(cand, (bc, ba, bb))) {
            best = Some((oi, cand.0, cand.1, cand.2));
        }
    }
    (best.map(|(oi, ..)| oi), touches)
}

fn is_huge_holed(dp: &PourPoly, dp_bbox: BBoxNm, max_dist: Nm) -> bool {
    !dp.holes.is_empty() && dp_bbox.width().min(dp_bbox.height()) > max_dist * 4
}

fn index_valid_bridge(dp: &PourPoly, max_dist: Nm) -> Option<(IndexedPour, Pt)> {
    if dp.outer.len() < 3 {
        return None;
    }
    let dp_bbox = BBoxNm::from_pts(&dp.outer);
    if is_huge_holed(dp, dp_bbox, max_dist) {
        return None;
    }
    let dp_idx = IndexedPour::new(dp);
    let center = dp_bbox.center();
    if !dp_idx.contains_pt(center)
        && dp_idx.min_dist_to_boundary_bounded(center, max_dist) > max_dist as f64
    {
        return None;
    }
    Some((dp_idx, center))
}

fn select_dropped_poly_for_terms<'a>(
    dropped_polys: &'a [PourPoly],
    term_indices: &[usize],
    scene: &LayerScene,
    max_dist: Nm,
) -> Option<(&'a PourPoly, Pt)> {
    if dropped_polys.is_empty() || term_indices.is_empty() {
        return None;
    }
    let mut best: Option<(u8, Nm, usize, Pt)> = None;
    for (di, dp) in dropped_polys.iter().enumerate() {
        if dp.outer.len() < 3 {
            continue;
        }
        let dp_bbox = BBoxNm::from_pts(&dp.outer);
        if is_huge_holed(dp, dp_bbox, max_dist) {
            continue;
        }
        let dp_exp = dp_bbox.expand(max_dist);
        if !term_indices
            .iter()
            .any(|&ti| dp_exp.intersects(scene.terminals[ti].bbox))
        {
            continue;
        }
        let idx = IndexedPour::new(dp);
        for &ti in term_indices {
            let term = &scene.terminals[ti];
            if !dp_exp.intersects(term.bbox) {
                continue;
            }
            let (tier, d) = if idx.contains_pt(term.center) {
                (0u8, 0.0)
            } else if idx.intersects_poly(&term.pts, term.bbox) {
                (1u8, 0.0)
            } else {
                let d =
                    std::iter::once(&idx.outer)
                        .chain(&idx.holes)
                        .fold(f64::INFINITY, |acc, r| {
                            acc.min(
                                r.min_dist_to_poly_edges_bounded(&term.pts, term.bbox, max_dist),
                            )
                        });
                if d <= max_dist as f64 {
                    (2u8, d)
                } else {
                    continue;
                }
            };
            let key = (tier, d.round() as Nm, di);
            if best.is_none_or(|b| key < (b.0, b.1, b.2)) {
                best = Some((key.0, key.1, key.2, term.center));
            }
        }
    }
    best.map(|(_, _, di, tc)| (&dropped_polys[di], tc))
}

fn select_dropped_poly_near_pt(
    dropped_polys: &[PourPoly],
    pt: Pt,
    max_dist: Nm,
) -> Option<&PourPoly> {
    let mut best: Option<(u8, Nm, usize)> = None;
    for (di, dp) in dropped_polys.iter().enumerate() {
        if dp.outer.len() < 3 {
            continue;
        }
        let dp_bbox = BBoxNm::from_pts(&dp.outer);
        if is_huge_holed(dp, dp_bbox, max_dist) || !dp_bbox.expand(max_dist).contains_pt(pt) {
            continue;
        }
        let idx = IndexedPour::new(dp);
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
    best.map(|(_, _, di)| &dropped_polys[di])
}

fn select_split_fallback<'a>(
    dropped_polys: &'a [PourPoly],
    opened_areas: &[f64],
    opened_idx: &[IndexedPour],
    opened_groups: &[Vec<usize>],
    ctx: &PourAnalysisCtx<'_>,
) -> Option<(Option<&'a PourPoly>, Pt)> {
    let min_comp_area = (ctx.min_neck_width as f64 * 0.25).powi(2);
    let max_dist = (ctx.min_neck_width * 2).max(500_000);
    let touched_opened = opened_groups.iter().filter(|g| !g.is_empty()).count();
    let main_oi = (0..opened_idx.len())
        .max_by(|&a, &b| {
            let count_cmp = if touched_opened >= 2 {
                opened_groups[a].len().cmp(&opened_groups[b].len())
            } else {
                std::cmp::Ordering::Equal
            };
            count_cmp.then_with(|| opened_areas[a].total_cmp(&opened_areas[b]))
        })
        .unwrap_or(0);

    let others: Vec<usize> = (0..opened_idx.len())
        .filter(|&oi| {
            oi != main_oi
                && if touched_opened >= 2 {
                    !opened_groups[oi].is_empty()
                } else {
                    opened_areas[oi] >= min_comp_area
                }
        })
        .collect();
    if others.is_empty() {
        return None;
    }

    let mut best_gap = (Pt::new(0, 0), Pt::new(0, 0), f64::INFINITY);
    for &oi in &others {
        let (_, _, pa, pb, d) = closest_points_between_pours(&opened_idx[main_oi], &opened_idx[oi]);
        if d < best_gap.2 {
            best_gap = (pa, pb, d);
        }
    }
    let split_mid = best_gap.0.midpoint(best_gap.1);
    if let Some(dp) = select_dropped_poly_near_pt(dropped_polys, split_mid, max_dist) {
        return Some((Some(dp), split_mid));
    }
    for dp in dropped_polys {
        let Some((dp_idx, center)) = index_valid_bridge(dp, max_dist) else {
            continue;
        };
        if opened_idx[main_oi].dist_to_pour_bounded(&dp_idx, 5_000) <= 5_000.0
            && others
                .iter()
                .any(|&oi| opened_idx[oi].dist_to_pour_bounded(&dp_idx, 5_000) <= 5_000.0)
        {
            return Some((Some(dp), center));
        }
    }
    Some((None, split_mid))
}

fn eroded_split_fallback<'a>(
    dropped_polys: &'a [PourPoly],
    eroded_polys: &[PourPoly],
    min_comp_area: f64,
) -> (Option<&'a PourPoly>, Option<Pt>) {
    let mut sig: Vec<(f64, usize)> = eroded_polys
        .iter()
        .enumerate()
        .map(|(i, p)| (pour_poly_area(p), i))
        .filter(|&(a, _)| a >= min_comp_area)
        .collect();
    sig.sort_by(|a, b| b.0.total_cmp(&a.0));
    if sig.len() < 2 {
        return (None, None);
    }
    let e0 = IndexedPour::new(&eroded_polys[sig[0].1]);
    let e1 = IndexedPour::new(&eroded_polys[sig[1].1]);
    let (_, _, pa, pb, _) = closest_points_between_pours(&e0, &e1);
    let split_mid = pa.midpoint(pb);
    let dp = select_dropped_poly_near_pt(dropped_polys, split_mid, 10_000);
    (dp, Some(split_mid))
}

fn check_island_narrow_neck(
    island: &PourPoly,
    ctx: &PourAnalysisCtx<'_>,
    term_indices: &[usize],
) -> Option<ZoneChoke> {
    if ctx.min_neck_width <= 0 {
        return None;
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

    let mut opened_groups: Vec<Vec<usize>> = vec![Vec::new(); opened_idx.len()];
    let mut dropped_terms: Vec<usize> = Vec::new();
    let mut non_dropped_touches: Vec<(usize, Vec<usize>)> = Vec::new();
    for &ti in term_indices {
        let (assigned, touches) =
            assign_terminal_to_opened(&opened_idx, &opened_areas, &ctx.scene.terminals[ti]);
        match assigned {
            Some(oi) => {
                opened_groups[oi].push(ti);
                non_dropped_touches.push((ti, touches));
            }
            None => dropped_terms.push(ti),
        }
    }

    let common_oi = if non_dropped_touches.len() >= 2 {
        non_dropped_touches[0].1.iter().copied().find(|&oi| {
            non_dropped_touches[1..]
                .iter()
                .all(|(_, t)| t.contains(&oi))
        })
    } else {
        None
    };
    if let Some(coi) = common_oi {
        for g in &mut opened_groups {
            g.clear();
        }
        opened_groups[coi] = non_dropped_touches.iter().map(|&(ti, _)| ti).collect();
    }

    let min_comp_area = (ctx.min_neck_width as f64 * 0.25).powi(2);
    let sig_eroded = eroded_polys
        .iter()
        .filter(|p| pour_poly_area(p) >= min_comp_area)
        .count();
    let sig_opened = opened_areas.iter().filter(|&&a| a >= min_comp_area).count();
    let (split_components, dropped_terminal) = if term_indices.len() >= 2 {
        let touched_opened = opened_groups.iter().filter(|g| !g.is_empty()).count();
        (touched_opened >= 2, !dropped_terms.is_empty())
    } else {
        (sig_eroded >= 2 || sig_opened >= 2, false)
    };
    if !split_components && !dropped_terminal {
        return None;
    }

    let mut opened_paths = Paths64::new();
    for p in &opened_polys {
        opened_paths.extend(pour_poly_to_paths64(p));
    }
    let dropped_polys = boolean_op_to_pour_polys(ClipType::Difference, &test_paths, &opened_paths);
    let max_pinch_dist = (ctx.min_neck_width * 2).max(500_000);
    let mut best_bridge: Option<&PourPoly> = None;
    if split_components && opened_idx.len() >= 2 {
        let term_bearing: Vec<usize> = (0..opened_idx.len())
            .filter(|&oi| !opened_groups[oi].is_empty())
            .collect();
        if term_bearing.len() >= 2 {
            for dp in &dropped_polys {
                let Some((dp_idx, _)) = index_valid_bridge(dp, max_pinch_dist) else {
                    continue;
                };
                let touch_count = term_bearing
                    .iter()
                    .filter(|&&oi| opened_idx[oi].dist_to_pour_bounded(&dp_idx, 5_000) <= 5_000.0)
                    .count();
                if touch_count >= 2 {
                    best_bridge = Some(dp);
                    break;
                }
            }
        }
    }

    let localize_for_terms = |terms: &[usize]| -> (Option<&PourPoly>, Option<Pt>) {
        if let Some((dp, term_center)) =
            select_dropped_poly_for_terms(&dropped_polys, terms, ctx.scene, max_pinch_dist)
        {
            (Some(dp), Some(term_center))
        } else {
            (None, Some(ctx.scene.terminals[terms[0]].center))
        }
    };
    let (fallback_dp, fallback_pos) = if best_bridge.is_some() {
        (None, None)
    } else if !dropped_terms.is_empty() {
        localize_for_terms(&dropped_terms)
    } else if opened_idx.len() >= 2 {
        if let Some((dp, split_mid)) = select_split_fallback(
            &dropped_polys,
            &opened_areas,
            &opened_idx,
            &opened_groups,
            ctx,
        ) {
            (dp, Some(split_mid))
        } else {
            eroded_split_fallback(&dropped_polys, &eroded_polys, min_comp_area)
        }
    } else if sig_eroded >= 2 {
        eroded_split_fallback(&dropped_polys, &eroded_polys, min_comp_area)
    } else if !term_indices.is_empty() {
        localize_for_terms(term_indices)
    } else {
        (None, None)
    };

    let selected_dp = best_bridge.or(fallback_dp);
    let bridge_pts: &[Pt] = selected_dp.map_or(&[], |b| b.outer.as_slice());
    let choke_pos = if let Some(dp) = selected_dp {
        let center = BBoxNm::from_pts(&dp.outer).center();
        if let Some(fb) = fallback_pos {
            if center.dist(fb) > max_pinch_dist as f64 && !IndexedPour::new(dp).contains_pt(center)
            {
                fb
            } else {
                center
            }
        } else {
            center
        }
    } else if let Some(pos) = fallback_pos {
        pos
    } else {
        BBoxNm::from_pts(&island.outer).center()
    };

    let actual_width = measure_neck_width(&test_paths, ctx.min_neck_width, ctx.scene, term_indices);
    let blockers = find_neck_blockers(
        bridge_pts,
        choke_pos,
        ctx.min_neck_width,
        &ctx.scene.obstacles,
    );

    let mut separated_groups: Vec<Vec<String>> = opened_groups
        .into_iter()
        .filter(|g| !g.is_empty())
        .map(|g| {
            g.into_iter()
                .map(|ti| ctx.scene.terminals[ti].label.clone())
                .collect()
        })
        .collect();
    if !dropped_terms.is_empty() {
        separated_groups.push(
            dropped_terms
                .iter()
                .map(|&ti| ctx.scene.terminals[ti].label.clone())
                .collect(),
        );
    }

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

    Some(ZoneChoke {
        kind: ChokeKind::NarrowNeck,
        pour_name: ctx.pour_name.to_string(),
        net: ctx.filled.net.clone(),
        layer: ctx.filled.layer.clone(),
        pos: choke_pos,
        min_neck_width_nm: actual_width,
        required_width_nm: ctx.min_neck_width,
        island_count: opened_polys.len().max(1),
        separated_groups,
        blockers,
        message,
    })
}

pub(crate) fn effective_min_neck_width(board: &BoardIr, net: &str, spec: Option<&PourSpec>) -> Nm {
    spec.and_then(|s| s.min_neck_nm).unwrap_or_else(|| {
        let base_min_width = spec.map(|s| s.min_width_nm).unwrap_or(200_000);
        (base_min_width * 2).max(board.net_track_width(net) * 2)
    })
}

pub(crate) struct PourChokeInput<'a> {
    pub board_region: &'a Paths64,
    pub scene: &'a LayerScene,
    pub indexed_islands: &'a [IndexedPour],
    pub precomputed_island_terms: Option<&'a [Vec<usize>]>,
    pub min_neck_width: Nm,
}

pub(crate) fn analyze_single_pour_chokes(
    filled: &FilledPour,
    spec: Option<&PourSpec>,
    input: &PourChokeInput<'_>,
) -> Vec<ZoneChoke> {
    let (board_region, scene, indexed_islands, precomputed_island_terms, min_neck_width) = (
        input.board_region,
        input.scene,
        input.indexed_islands,
        input.precomputed_island_terms,
        input.min_neck_width,
    );
    let mut chokes = Vec::new();
    let pour_name = spec
        .filter(|s| !s.name.is_empty())
        .map(|s| s.name.clone())
        .unwrap_or_else(|| format!("{}_{}", filled.net, filled.layer));

    let computed_terms: Vec<Vec<usize>>;
    let island_terms: &[Vec<usize>] = if let Some(pre) = precomputed_island_terms {
        pre
    } else {
        computed_terms = indexed_islands
            .iter()
            .map(|ip| {
                scene
                    .terminals
                    .iter()
                    .enumerate()
                    .filter(|(_, t)| indexed_pour_intersects_terminal(ip, t))
                    .map(|(i, _)| i)
                    .collect()
            })
            .collect();
        &computed_terms
    };

    if filled.polys.len() >= 2 {
        let main_idx = (0..filled.polys.len())
            .max_by(|&a, &b| {
                island_terms[a]
                    .len()
                    .cmp(&island_terms[b].len())
                    .then_with(|| {
                        pour_poly_area(&filled.polys[a])
                            .partial_cmp(&pour_poly_area(&filled.polys[b]))
                            .unwrap_or(std::cmp::Ordering::Equal)
                    })
            })
            .unwrap_or(0);

        let mut best_pair = (
            &indexed_islands[0].outer,
            &indexed_islands[1].outer,
            Pt::new(0, 0),
            Pt::new(0, 0),
            f64::INFINITY,
        );
        for other_idx in 0..filled.polys.len() {
            if other_idx == main_idx {
                continue;
            }
            let (ra, rb, pa, pb, d) = closest_points_between_pours(
                &indexed_islands[main_idx],
                &indexed_islands[other_idx],
            );
            if d < best_pair.4 {
                best_pair = (ra, rb, pa, pb, d);
            }
        }

        let separated_groups: Vec<Vec<String>> = island_terms
            .iter()
            .map(|terms| {
                terms
                    .iter()
                    .map(|&ti| scene.terminals[ti].label.clone())
                    .collect()
            })
            .collect();
        let mid = best_pair.2.midpoint(best_pair.3);
        let blockers = find_split_blockers(
            best_pair.0,
            best_pair.1,
            best_pair.2,
            best_pair.3,
            &scene.obstacles,
        );
        let blocker_names: Vec<String> = blockers.iter().map(|b| b.label.clone()).collect();
        let message = format!(
            "pour '{}' ({} on {}) split into {} disconnected islands by [{}]",
            pour_name,
            filled.net,
            filled.layer,
            filled.polys.len(),
            blocker_names.join(", ")
        );
        chokes.push(ZoneChoke {
            kind: ChokeKind::SplitPour,
            pour_name: pour_name.clone(),
            net: filled.net.clone(),
            layer: filled.layer.clone(),
            pos: mid,
            min_neck_width_nm: 0,
            required_width_nm: min_neck_width,
            island_count: filled.polys.len(),
            separated_groups,
            blockers,
            message,
        });
    }

    let ctx = PourAnalysisCtx {
        spec,
        board_region,
        pour_name: &pour_name,
        filled,
        min_neck_width,
        scene,
    };
    for (i_idx, poly) in filled.polys.iter().enumerate() {
        if let Some(neck) = check_island_narrow_neck(poly, &ctx, &island_terms[i_idx]) {
            chokes.push(neck);
        }
    }
    chokes
}

pub(crate) fn analyze_zone_chokes(board: &BoardIr) -> Vec<ZoneChoke> {
    if board.filled_pours.is_empty() {
        return Vec::new();
    }
    let matched_specs = match_pour_specs(board, &board.filled_pours);
    let board_region = build_board_copper_region(board);

    let results: Vec<Vec<ZoneChoke>> = std::thread::scope(|s| {
        let handles: Vec<_> = board
            .filled_pours
            .iter()
            .enumerate()
            .map(|(fp_idx, filled)| {
                let spec = matched_specs[fp_idx];
                let region_ref = &board_region;
                s.spawn(move || {
                    let pour_clr_opt = spec.and_then(|s| s.clearance_nm);
                    let min_neck_width = effective_min_neck_width(board, &filled.net, spec);
                    let scene_margin = 500_000.max(min_neck_width + 150_000);
                    let outline_bbox = spec
                        .filter(|s| s.outline.len() >= 3)
                        .map(|s| BBoxNm::from_pts(&s.outline).expand(scene_margin));
                    let mut scene = collect_layer_scene(
                        board,
                        &filled.layer,
                        &filled.net,
                        pour_clr_opt,
                        outline_bbox,
                    );
                    add_cutout_obstacles(board, &mut scene.obstacles);
                    let indexed: Vec<IndexedPour> =
                        filled.polys.iter().map(IndexedPour::new).collect();
                    analyze_single_pour_chokes(
                        filled,
                        spec,
                        &PourChokeInput {
                            board_region: region_ref,
                            scene: &scene,
                            indexed_islands: &indexed,
                            precomputed_island_terms: None,
                            min_neck_width,
                        },
                    )
                })
            })
            .collect();
        handles
            .into_iter()
            .map(|h| h.join().expect("zone choke thread panicked"))
            .collect()
    });

    results.into_iter().flatten().collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ir::Via;

    #[test]
    fn analyze_zone_chokes_handles_stub_outline_and_boundary_blockers() {
        // Case 1: Stub PourSpec outline (len < 3) must not cull blockers far from (0, 0).
        let mut stub_board: BoardIr = serde_json::from_str(
            r#"{"name":"t","outline":[],"layers":[],"footprints":{},"placements":[]}"#,
        )
        .unwrap();
        stub_board.outline = vec![
            Pt::new(0, 0),
            Pt::new(30_000_000, 0),
            Pt::new(30_000_000, 10_000_000),
            Pt::new(0, 10_000_000),
        ];
        stub_board.pours.push(PourSpec {
            name: "GND".into(),
            net: "GND".into(),
            layer: "F.Cu".into(),
            outline: vec![Pt::new(0, 0), Pt::new(100_000, 0)],
            ..Default::default()
        });
        stub_board.vias.push(Via {
            net: "SIG".into(),
            pos: Pt::new(20_000_000, 5_000_000),
            diameter: 600_000,
            drill: 300_000,
            layers: ("F.Cu".into(), "B.Cu".into()),
            locked: false,
            tented: true,
        });
        stub_board.filled_pours.push(FilledPour {
            net: "GND".into(),
            layer: "F.Cu".into(),
            priority: 0,
            polys: vec![
                PourPoly {
                    outer: vec![
                        Pt::new(18_000_000, 4_000_000),
                        Pt::new(19_500_000, 4_000_000),
                        Pt::new(19_500_000, 6_000_000),
                        Pt::new(18_000_000, 6_000_000),
                    ],
                    holes: Vec::new(),
                },
                PourPoly {
                    outer: vec![
                        Pt::new(20_500_000, 4_000_000),
                        Pt::new(22_000_000, 4_000_000),
                        Pt::new(22_000_000, 6_000_000),
                        Pt::new(20_500_000, 6_000_000),
                    ],
                    holes: Vec::new(),
                },
            ],
        });
        let stub_chokes = analyze_zone_chokes(&stub_board);
        assert_eq!(stub_chokes.len(), 1);
        assert!(!stub_chokes[0].blockers.is_empty());

        // Case 2: Blocker via just outside outline_bbox is kept via choke-search margin.
        let mut bnd_board: BoardIr = serde_json::from_str(
            r#"{"name":"t","outline":[],"layers":[],"footprints":{},"placements":[]}"#,
        )
        .unwrap();
        bnd_board.outline = vec![
            Pt::new(0, 0),
            Pt::new(10_000_000, 0),
            Pt::new(10_000_000, 10_000_000),
            Pt::new(0, 10_000_000),
        ];
        bnd_board.rules.clearance_nm = 100_000;
        let pour_outline = vec![
            Pt::new(1_000_000, 1_000_000),
            Pt::new(9_000_000, 1_000_000),
            Pt::new(9_000_000, 5_000_000),
            Pt::new(1_000_000, 5_000_000),
        ];
        bnd_board.pours.push(PourSpec {
            name: "PWR".into(),
            net: "VCC".into(),
            layer: "F.Cu".into(),
            outline: pour_outline,
            ..Default::default()
        });
        // Via cleared_bbox min_y = 5_250_000 - 200_000 = 5_050_000 > pour max_y (5_000_000), within 120um margin.
        bnd_board.vias.push(Via {
            net: "SIG".into(),
            pos: Pt::new(5_000_000, 5_250_000),
            diameter: 200_000,
            drill: 100_000,
            layers: ("F.Cu".into(), "B.Cu".into()),
            locked: false,
            tented: true,
        });
        bnd_board.filled_pours.push(FilledPour {
            net: "VCC".into(),
            layer: "F.Cu".into(),
            priority: 0,
            polys: vec![
                PourPoly {
                    outer: vec![
                        Pt::new(1_000_000, 1_000_000),
                        Pt::new(4_900_000, 1_000_000),
                        Pt::new(4_900_000, 5_000_000),
                        Pt::new(1_000_000, 5_000_000),
                    ],
                    holes: Vec::new(),
                },
                PourPoly {
                    outer: vec![
                        Pt::new(5_100_000, 1_000_000),
                        Pt::new(9_000_000, 1_000_000),
                        Pt::new(9_000_000, 5_000_000),
                        Pt::new(5_100_000, 5_000_000),
                    ],
                    holes: Vec::new(),
                },
            ],
        });
        let bnd_chokes = analyze_zone_chokes(&bnd_board);
        assert_eq!(bnd_chokes.len(), 1);
        assert_eq!(bnd_chokes[0].blockers.len(), 1);
        assert!(bnd_chokes[0].blockers[0].label.starts_with("via#0"));
    }

    #[test]
    fn closest_points_handles_straight_edge_pinch_and_concentric_holes() {
        let wall = IndexedRing::new(&[
            Pt::new(0, 0),
            Pt::new(1_000_000, 0),
            Pt::new(1_000_000, 20_000_000),
            Pt::new(0, 20_000_000),
        ]);
        let spike = IndexedRing::new(&[
            Pt::new(1_200_000, 10_000_000),
            Pt::new(5_000_000, 9_500_000),
            Pt::new(5_000_000, 10_500_000),
        ]);
        let (pa, pb, d) = closest_points_between_rings(&wall, &spike);
        assert_eq!(pa, Pt::new(1_000_000, 10_000_000));
        assert_eq!(pb, Pt::new(1_200_000, 10_000_000));
        assert!((d - 200_000.0).abs() < 1.0);

        let outer_ring = IndexedPour::new(&PourPoly {
            outer: vec![
                Pt::new(0, 0),
                Pt::new(20_000_000, 0),
                Pt::new(20_000_000, 20_000_000),
                Pt::new(0, 20_000_000),
            ],
            holes: vec![vec![
                Pt::new(5_000_000, 5_000_000),
                Pt::new(15_000_000, 5_000_000),
                Pt::new(15_000_000, 15_000_000),
                Pt::new(5_000_000, 15_000_000),
            ]],
        });
        let inner_island = IndexedPour::new(&PourPoly {
            outer: vec![
                Pt::new(7_000_000, 7_000_000),
                Pt::new(14_700_000, 9_500_000),
                Pt::new(14_700_000, 10_500_000),
                Pt::new(7_000_000, 13_000_000),
            ],
            holes: Vec::new(),
        });
        let (_, _, ha, hb, hd) = closest_points_between_pours(&outer_ring, &inner_island);
        assert_eq!(ha.x, 15_000_000);
        assert_eq!(hb.x, 14_700_000);
        assert!((hd - 300_000.0).abs() < 1.0);
    }

    #[test]
    fn select_dropped_poly_respects_holes_on_small_polygons() {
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
        let scene = LayerScene {
            terminals: vec![Terminal {
                label: "T0".into(),
                center: Pt::new(500_000, 500_000),
                bbox: BBoxNm::from_pts(&pts),
                poly: pts_to_path64(&pts),
                pts,
                axes: (1.0, 0.0),
                thermal_relief: false,
            }],
            obstacles: Vec::new(),
        };
        // Term is inside the hole (dist 250um to hole edge); solid_other is far (> 500um) away.
        let polys = [solid_other, small_holed];
        let picked = select_dropped_poly_for_terms(&polys, &[0], &scene, 500_000);
        assert!(picked.is_some());
        assert!(!picked.unwrap().0.holes.is_empty());
        // With max_dist 100um, terminal inside the 600um hole is NOT within 100um of copper.
        let none_picked = select_dropped_poly_for_terms(&polys[1..], &[0], &scene, 100_000);
        assert!(none_picked.is_none());
    }

    #[test]
    fn assign_terminal_to_opened_is_order_independent_and_prefers_larger_area() {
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
        assert_eq!(
            assign_terminal_to_opened(&idx_ab, &areas_ab, &term).0,
            Some(0)
        );
        assert_eq!(
            assign_terminal_to_opened(&idx_ba, &areas_ba, &term).0,
            Some(1)
        );
    }
}
