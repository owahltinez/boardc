use std::collections::{HashMap, HashSet};

use crate::drc_constraints::is_passive_component;
use crate::geom::{ensure_ccw, local_to_board, remap_layer_for_side};
use crate::ir::{BBoxNm, BoardIr, Nm, Pt, Side};
use crate::place::PlaceOptions;
use crate::place_floorplan_geom::{
    XorShift64, clamp_pos, find_interior_anchor, nearest_rot_slot, net_pad_offsets, part_local_box,
};
use crate::place_floorplan_opt::{
    force_directed_pass, seed_initial_positions, simulated_annealing_pass,
};

pub(crate) use crate::place_floorplan_geom::{
    BgaShadowConstraint, CapEdge, HyperNet, HyperPin, PartNode, StaticKeepout,
    compute_board_hpwl_nm,
};

pub(crate) struct FloorplanResult {
    pub floorplanned_indices: HashSet<usize>,
    pub orig_poses: Vec<(Pt, f64, bool)>,
    pub initial_hpwl_nm: Nm,
}

pub(crate) struct FloorplanCtx<'a> {
    pub board: &'a BoardIr,
    pub outline: &'a [Pt],
    pub outline_bb: BBoxNm,
    pub anchor: (f64, f64),
    pub margin: f64,
    pub cy_pad: f64,
    pub nodes: Vec<PartNode>,
    pub nets: Vec<HyperNet>,
    pub part_nets: Vec<Vec<usize>>,
    pub cap_edges: Vec<CapEdge>,
    pub part_caps: Vec<Vec<usize>>,
    pub bga_shadows: Vec<BgaShadowConstraint>,
    pub keepouts: Vec<StaticKeepout>,
    pub node_obstacles: Vec<Vec<usize>>,
    pub cutout_boxes: Vec<(f64, f64, f64, f64)>,
    pub subcircuit_groups: Vec<Vec<usize>>,
    pub part_subcircuit: Vec<Option<usize>>,
    pub top_movable: Vec<usize>,
    pub bot_movable: Vec<usize>,
}

impl<'a> FloorplanCtx<'a> {
    pub(crate) fn compute_exact_hpwl(&self) -> f64 {
        let mut total = 0.0;
        for net in &self.nets {
            let (mut min_x, mut min_y, mut max_x, mut max_y) = (
                f64::INFINITY,
                f64::INFINITY,
                f64::NEG_INFINITY,
                f64::NEG_INFINITY,
            );
            for pin in &net.pins {
                let n = &self.nodes[pin.part_idx];
                let off = pin.offsets[n.rot_slot];
                let (wx, wy) = (n.pos.0 + off.0, n.pos.1 + off.1);
                min_x = min_x.min(wx);
                min_y = min_y.min(wy);
                max_x = max_x.max(wx);
                max_y = max_y.max(wy);
            }
            if max_x >= min_x {
                total += (max_x - min_x) + (max_y - min_y);
            }
        }
        total
    }

    pub(crate) fn clamp_node(&self, idx: usize, x: f64, y: f64) -> (f64, f64) {
        let n = &self.nodes[idx];
        clamp_pos(
            x,
            y,
            n.local_boxes[n.rot_slot],
            self.margin,
            n.allow_edge_overhang,
            self.outline,
            self.outline_bb,
            self.anchor,
        )
    }
}

pub(crate) fn run_floorplanner(
    board: &mut BoardIr,
    cfg: &PlaceOptions,
) -> Result<Option<FloorplanResult>, String> {
    let target_indices: HashSet<usize> = board
        .placements
        .iter()
        .enumerate()
        .filter(|(_, pl)| !pl.locked && (cfg.floorplan || pl.unplaced))
        .map(|(i, _)| i)
        .collect();
    if target_indices.is_empty() {
        return Ok(None);
    }
    if board.outline.len() < 3 {
        return Err("board outline must have at least 3 vertices".into());
    }
    if cfg.grid_step_nm <= 0 {
        return Err("PlaceOptions.grid_step_nm must be > 0".into());
    }

    let orig_poses: Vec<(Pt, f64, bool)> = board
        .placements
        .iter()
        .map(|pl| (pl.pos, pl.rot_deg, pl.unplaced))
        .collect();
    let mut outline = board.outline.clone();
    ensure_ccw(&mut outline);
    let outline_bb = BBoxNm::from_pts(&outline);
    let anchor = find_interior_anchor(&outline, &board.cutouts, outline_bb);
    let margin = board
        .rules
        .edge_clearance_nm
        .max(board.rules.courtyard_clearance_nm) as f64;

    let mut refdes_to_idx: HashMap<&str, usize> = HashMap::with_capacity(board.placements.len());
    let mut nodes = Vec::with_capacity(board.placements.len());
    let mut sub_groups_map: HashMap<&str, Vec<usize>> = HashMap::new();
    let (mut top_movable, mut bot_movable) = (Vec::new(), Vec::new());
    for (idx, pl) in board.placements.iter().enumerate() {
        let fixed = !target_indices.contains(&idx);
        let allow_rot = !fixed && cfg.allow_rotation;
        let rot_degs = if allow_rot {
            [0.0, 90.0, 180.0, 270.0]
        } else {
            [pl.rot_deg; 4]
        };
        let rot_slot = if allow_rot {
            nearest_rot_slot(pl.rot_deg, &rot_degs)
        } else {
            0
        };
        let local_boxes = [
            part_local_box(board, pl, rot_degs[0]),
            part_local_box(board, pl, rot_degs[1]),
            part_local_box(board, pl, rot_degs[2]),
            part_local_box(board, pl, rot_degs[3]),
        ];
        refdes_to_idx.insert(pl.refdes.as_str(), idx);
        if let Some(ref sc) = pl.subcircuit {
            sub_groups_map.entry(sc.as_str()).or_default().push(idx);
        }
        if !fixed {
            match pl.side {
                Side::Top => top_movable.push(idx),
                Side::Bottom => bot_movable.push(idx),
            }
        }
        nodes.push(PartNode {
            fixed,
            unplaced: pl.unplaced,
            side: pl.side,
            pos: (pl.pos.x as f64, pl.pos.y as f64),
            rot_slot,
            rot_degs,
            local_boxes,
            is_passive: is_passive_component(board, &pl.refdes, &pl.footprint),
            height_nm: board.effective_placement_height_nm(pl),
            dnp: pl.dnp,
            allow_edge_overhang: pl.allow_edge_overhang,
        });
    }

    let mut boosted_nets: HashSet<&str> = HashSet::new();
    for dp in &board.constraints.diff_pairs {
        boosted_nets.extend([dp.pos_net.as_str(), dp.neg_net.as_str()]);
    }
    for mg in &board.constraints.match_groups {
        boosted_nets.extend(mg.nets.iter().map(String::as_str));
    }
    for ml in &board.constraints.max_lengths {
        boosted_nets.extend(ml.nets.iter().map(String::as_str));
    }

    let mut raw_nets: HashMap<&str, Vec<HyperPin>> = HashMap::new();
    for (pl_idx, pl) in board.placements.iter().enumerate() {
        let Some(fp) = board.footprints.get(&pl.footprint) else {
            continue;
        };
        let rot_degs = nodes[pl_idx].rot_degs;
        for pad in &fp.pads {
            let Some(net) = pl.pin_nets.get(&pad.name).filter(|n| !n.is_empty()) else {
                continue;
            };
            let mut offsets = [(0.0, 0.0); 4];
            for (slot, &r) in rot_degs.iter().enumerate() {
                let p = local_to_board(pad.pos, 0, 0, r, pl.side);
                offsets[slot] = (p.x as f64, p.y as f64);
            }
            raw_nets.entry(net.as_str()).or_default().push(HyperPin {
                part_idx: pl_idx,
                offsets,
            });
        }
    }
    let mut sorted_nets: Vec<&str> = raw_nets.keys().copied().collect();
    sorted_nets.sort_unstable();
    let (mut nets, mut part_nets) = (Vec::new(), vec![Vec::new(); nodes.len()]);
    for net_name in sorted_nets {
        let pins = raw_nets.remove(net_name).unwrap_or_default();
        let distinct: HashSet<usize> = pins.iter().map(|p| p.part_idx).collect();
        let k = distinct.len();
        if k < 2 {
            continue;
        }
        let base_w = if k <= 8 {
            1.0 / ((k - 1) as f64)
        } else {
            0.15 / ((k - 1) as f64)
        };
        let weight = if boosted_nets.contains(net_name) {
            base_w * 2.0
        } else {
            base_w
        };
        let ni = nets.len();
        for p_idx in distinct {
            part_nets[p_idx].push(ni);
        }
        nets.push(HyperNet { pins, weight });
    }

    let (mut cap_edges, mut part_caps) = (Vec::new(), vec![Vec::new(); nodes.len()]);
    for r in &board.constraints.cap_proximity {
        let (Some(&cap_idx), Some(&ic_idx)) = (
            refdes_to_idx.get(r.cap_refdes.as_str()),
            refdes_to_idx.get(r.ic_refdes.as_str()),
        ) else {
            continue;
        };
        let ci = cap_edges.len();
        part_caps[cap_idx].push(ci);
        if ic_idx != cap_idx {
            part_caps[ic_idx].push(ci);
        }
        cap_edges.push(CapEdge {
            cap_idx,
            ic_idx,
            cap_offsets: net_pad_offsets(
                board,
                &board.placements[cap_idx],
                nodes[cap_idx].rot_degs,
                &r.net,
            ),
            ic_offsets: net_pad_offsets(
                board,
                &board.placements[ic_idx],
                nodes[ic_idx].rot_degs,
                &r.net,
            ),
            max_dist: r.max_dist_nm as f64,
        });
    }

    let bga_shadows: Vec<BgaShadowConstraint> = board
        .constraints
        .bga_shadows
        .iter()
        .filter_map(|r| {
            refdes_to_idx
                .get(r.bga_refdes.as_str())
                .map(|&bga_idx| BgaShadowConstraint {
                    bga_idx,
                    min_clr: r.min_clearance_nm as f64,
                    allow_passives: r.allow_passives,
                })
        })
        .collect();

    let mut keepouts: Vec<StaticKeepout> = board
        .keepouts
        .iter()
        .filter(|ko| ko.poly.len() >= 3)
        .map(|ko| {
            let bb = BBoxNm::from_pts(&ko.poly);
            StaticKeepout {
                kind: ko.kind,
                layers: ko.layers.clone(),
                bbox: (
                    bb.min_x as f64,
                    bb.min_y as f64,
                    bb.max_x as f64,
                    bb.max_y as f64,
                ),
                max_height_nm: ko.max_height_nm,
                owner_pl_idx: None,
            }
        })
        .collect();
    for (pl_idx, pl) in board.placements.iter().enumerate() {
        if !target_indices.contains(&pl_idx)
            && let Some(fp) = board.footprints.get(&pl.footprint)
        {
            for ko in fp.keepouts.iter().filter(|k| k.poly.len() >= 3) {
                let world: Vec<Pt> = ko
                    .poly
                    .iter()
                    .map(|&p| local_to_board(p, pl.pos.x, pl.pos.y, pl.rot_deg, pl.side))
                    .collect();
                let bb = BBoxNm::from_pts(&world);
                keepouts.push(StaticKeepout {
                    kind: ko.kind,
                    layers: ko
                        .layers
                        .iter()
                        .map(|l| remap_layer_for_side(l, pl.side))
                        .collect(),
                    bbox: (
                        bb.min_x as f64,
                        bb.min_y as f64,
                        bb.max_x as f64,
                        bb.max_y as f64,
                    ),
                    max_height_nm: ko.max_height_nm,
                    owner_pl_idx: Some(pl_idx),
                });
            }
        }
    }
    let node_obstacles = nodes
        .iter()
        .enumerate()
        .map(|(i, n)| {
            if n.fixed {
                Vec::new()
            } else {
                keepouts
                    .iter()
                    .enumerate()
                    .filter_map(|(ki, ko)| {
                        let blocks = ko.owner_pl_idx != Some(i)
                            && ko.max_height_nm.map_or_else(
                                || ko.kind.blocks_placement(),
                                |h| !n.dnp && n.height_nm.is_some_and(|nh| nh > h),
                            );
                        (blocks && board.keepout_matches_side(&ko.layers, n.side)).then_some(ki)
                    })
                    .collect()
            }
        })
        .collect();

    let cutout_boxes = board
        .cutouts
        .iter()
        .filter(|c| c.len() >= 3)
        .map(|c| {
            let bb = BBoxNm::from_pts(c);
            (
                bb.min_x as f64,
                bb.min_y as f64,
                bb.max_x as f64,
                bb.max_y as f64,
            )
        })
        .collect();

    let mut subcircuit_groups: Vec<Vec<usize>> = sub_groups_map
        .into_values()
        .filter(|g| g.len() >= 2)
        .collect();
    subcircuit_groups.sort_by_key(|g| g[0]);
    let mut part_subcircuit = vec![None; nodes.len()];
    for (gi, grp) in subcircuit_groups.iter().enumerate() {
        for &idx in grp {
            part_subcircuit[idx] = Some(gi);
        }
    }

    let mut ctx = FloorplanCtx {
        board,
        outline: &outline,
        outline_bb,
        anchor,
        margin,
        cy_pad: board.rules.courtyard_clearance_nm as f64,
        nodes,
        nets,
        part_nets,
        cap_edges,
        part_caps,
        bga_shadows,
        keepouts,
        node_obstacles,
        cutout_boxes,
        subcircuit_groups,
        part_subcircuit,
        top_movable,
        bot_movable,
    };

    let mut rng = XorShift64::new(cfg.floorplan_seed);
    seed_initial_positions(&mut ctx);
    let initial_hpwl_nm = ctx.compute_exact_hpwl().round() as Nm;
    force_directed_pass(&mut ctx, &mut rng);
    simulated_annealing_pass(&mut ctx, cfg, &mut rng);

    let step = cfg.grid_step_nm as f64;
    let updates: Vec<(usize, Pt, f64)> = target_indices
        .iter()
        .map(|&idx| {
            let (fx, fy) = ctx.clamp_node(
                idx,
                (ctx.nodes[idx].pos.0 / step).round() * step,
                (ctx.nodes[idx].pos.1 / step).round() * step,
            );
            (
                idx,
                Pt::new(fx.round() as Nm, fy.round() as Nm),
                ctx.nodes[idx].rot_degs[ctx.nodes[idx].rot_slot],
            )
        })
        .collect();
    for (idx, pos, rot_deg) in updates {
        board.placements[idx].pos = pos;
        board.placements[idx].rot_deg = rot_deg;
    }

    Ok(Some(FloorplanResult {
        floorplanned_indices: target_indices,
        orig_poses,
        initial_hpwl_nm,
    }))
}
