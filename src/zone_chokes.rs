use clipper2_rust::Paths64;

use crate::geom::{
    GridQueryScratch, SpatialGrid, path64_to_pts, polygon_to_polygon_dist, segment_to_polygon_dist,
};
use crate::ir::{BBoxNm, BoardIr, FilledPour, Nm, PourSpec, Pt};
use crate::poly_index::{IndexedPour, IndexedRing};
use crate::zone_necks::{PourAnalysisCtx, check_island_narrow_necks};
use crate::zone_scene::{
    LayerScene, Obstacle, add_cutout_obstacles, build_board_copper_region, collect_layer_scene,
    indexed_pour_intersects_terminal, match_pour_specs, pour_poly_area,
};
use crate::zones::{BlockerRef, ChokeKind, ZoneChoke};

pub(crate) fn blocker_ref(obs: &Obstacle, ref_pt: Pt) -> BlockerRef {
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

pub(crate) fn bbox_dist_sq(a: BBoxNm, b: BBoxNm) -> f64 {
    let dx = (a.min_x - b.max_x).max(b.min_x - a.max_x).max(0) as f64;
    let dy = (a.min_y - b.max_y).max(b.min_y - a.max_y).max(0) as f64;
    dx * dx + dy * dy
}

pub(crate) fn closest_pt_on_segment(p: Pt, a: Pt, b: Pt) -> (Pt, f64) {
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

pub(crate) fn closest_points_between_pours<'a, 'b>(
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
        chokes.extend(check_island_narrow_necks(poly, &ctx, &island_terms[i_idx]));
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
    use crate::ir::{PourPoly, Via};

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
}
