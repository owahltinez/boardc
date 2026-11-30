use crate::geom::{point_in_polygon, point_to_polygon_edge_dist};
use crate::ir::{Nm, Pt};
use crate::place::PlaceOptions;
use crate::place_floorplan::FloorplanCtx;
use crate::place_floorplan_geom::{
    XorShift64, box_overlap_score, box_repulsion_vec, cap_edge_closest, net_energy,
    subcircuit_energy,
};

#[inline]
fn node_obs_energy(
    ctx: &FloorplanCtx<'_>,
    idx: usize,
    world_box: (f64, f64, f64, f64),
    raw_box: (f64, f64, f64, f64),
    ob: (f64, f64, f64, f64),
) -> f64 {
    let n = &ctx.nodes[idx];
    if n.fixed {
        return 0.0;
    }
    let mut s = if n.allow_edge_overhang {
        0.0
    } else {
        (ob.0 - raw_box.0).max(0.0)
            + (raw_box.2 - ob.2).max(0.0)
            + (ob.1 - raw_box.1).max(0.0)
            + (raw_box.3 - ob.3).max(0.0)
    };
    let center_pt = Pt::new(n.pos.0.round() as Nm, n.pos.1.round() as Nm);
    if !point_in_polygon(center_pt, ctx.outline) {
        s += point_to_polygon_edge_dist(center_pt, ctx.outline) + 500_000.0;
    }
    for &cb in &ctx.cutout_boxes {
        s += box_overlap_score(world_box, cb);
    }
    for &ki in &ctx.node_obstacles[idx] {
        s += box_overlap_score(raw_box, ctx.keepouts[ki].bbox);
    }
    s
}

fn local_energy(
    ctx: &FloorplanCtx<'_>,
    world_boxes: &[(f64, f64, f64, f64)],
    raw_boxes: &[(f64, f64, f64, f64)],
    ob: (f64, f64, f64, f64),
    moved: &[usize],
) -> f64 {
    let a = moved[0];
    let b = moved.get(1).copied();

    let mut w_hpwl = ctx.part_nets[a]
        .iter()
        .map(|&ni| net_energy(ctx, &ctx.nets[ni]))
        .sum::<f64>();
    if let Some(bi) = b {
        w_hpwl += ctx.part_nets[bi]
            .iter()
            .filter(|ni| !ctx.part_nets[a].contains(ni))
            .map(|&ni| net_energy(ctx, &ctx.nets[ni]))
            .sum::<f64>();
    }

    let mut ov_score = 0.0;
    let mut obs_score = node_obs_energy(ctx, a, world_boxes[a], raw_boxes[a], ob);
    if let Some(bi) = b {
        obs_score += node_obs_energy(ctx, bi, world_boxes[bi], raw_boxes[bi], ob);
    }
    for (m_pos, &mi) in moved.iter().enumerate() {
        let (nm, wb) = (&ctx.nodes[mi], world_boxes[mi]);
        for (j, nj) in ctx.nodes.iter().enumerate() {
            if j != mi && !(m_pos > 0 && j == a) && !(nm.fixed && nj.fixed) && nm.side == nj.side {
                ov_score += box_overlap_score(wb, world_boxes[j]);
            }
        }
    }

    let mut cap_score = 0.0;
    for &ci in &ctx.part_caps[a] {
        let ce = &ctx.cap_edges[ci];
        let d = cap_edge_closest(ctx, ce).2;
        cap_score += 12.0 * (d - ce.max_dist).max(0.0) + 1.5 * d;
    }
    if let Some(bi) = b {
        for &ci in ctx.part_caps[bi]
            .iter()
            .filter(|ci| !ctx.part_caps[a].contains(ci))
        {
            let ce = &ctx.cap_edges[ci];
            let d = cap_edge_closest(ctx, ce).2;
            cap_score += 12.0 * (d - ce.max_dist).max(0.0) + 1.5 * d;
        }
    }

    for bga in &ctx.bga_shadows {
        let bga_node = &ctx.nodes[bga.bga_idx];
        let bga_bb = bga_node.world_box(bga.min_clr);
        if bga.bga_idx == a || b == Some(bga.bga_idx) {
            for (j, n) in ctx.nodes.iter().enumerate() {
                if j != bga.bga_idx
                    && !(bga_node.fixed && n.fixed)
                    && n.side != bga_node.side
                    && !(bga.allow_passives && n.is_passive)
                {
                    obs_score += box_overlap_score(raw_boxes[j], bga_bb);
                }
            }
        } else {
            for &mi in moved {
                let n = &ctx.nodes[mi];
                if !(bga_node.fixed && n.fixed)
                    && n.side != bga_node.side
                    && !(bga.allow_passives && n.is_passive)
                {
                    obs_score += box_overlap_score(raw_boxes[mi], bga_bb);
                }
            }
        }
    }

    let mut sub_score =
        ctx.part_subcircuit[a].map_or(0.0, |g| subcircuit_energy(ctx, &ctx.subcircuit_groups[g]));
    if let Some(bi) = b
        && let Some(gb) = ctx.part_subcircuit[bi]
        && Some(gb) != ctx.part_subcircuit[a]
    {
        sub_score += subcircuit_energy(ctx, &ctx.subcircuit_groups[gb]);
    }
    w_hpwl + 8.0 * ov_score + cap_score + 10.0 * obs_score + sub_score
}

pub(crate) fn seed_initial_positions(ctx: &mut FloorplanCtx<'_>) {
    let mut unplaced: Vec<usize> = ctx
        .nodes
        .iter()
        .enumerate()
        .filter(|(_, n)| !n.fixed && n.unplaced)
        .map(|(i, _)| i)
        .collect();
    if unplaced.is_empty() {
        return;
    }
    unplaced.sort_by(|&a, &b| {
        ctx.board.placements[a]
            .refdes
            .cmp(&ctx.board.placements[b].refdes)
    });
    let cols = (unplaced.len() as f64).sqrt().ceil().max(1.0) as usize;
    let rows = unplaced.len().div_ceil(cols).max(1);
    let w = (ctx.outline_bb.width() as f64 - 2.0 * ctx.margin).max(1_000_000.0);
    let h = (ctx.outline_bb.height() as f64 - 2.0 * ctx.margin).max(1_000_000.0);
    let (dx, dy) = (w / (cols as f64 + 1.0), h / (rows as f64 + 1.0));
    for (k, &idx) in unplaced.iter().enumerate() {
        let gx = ctx.outline_bb.min_x as f64 + ctx.margin + ((k % cols) as f64 + 1.0) * dx;
        let gy = ctx.outline_bb.min_y as f64 + ctx.margin + ((k / cols) as f64 + 1.0) * dy;
        ctx.nodes[idx].pos = ctx.clamp_node(idx, gx, gy);
    }
}

pub(crate) fn force_directed_pass(ctx: &mut FloorplanCtx<'_>, rng: &mut XorShift64) {
    let n = ctx.nodes.len();
    let pad = ctx.cy_pad.max(400_000.0) * 0.5;
    let max_step =
        ((ctx.outline_bb.width().max(ctx.outline_bb.height()) as f64) * 0.15).max(500_000.0);

    // Pull unplaced nodes connected to fixed parts toward their weighted fixed centroids first.
    for i in 0..n {
        if ctx.nodes[i].fixed || !ctx.nodes[i].unplaced {
            continue;
        }
        let (mut sx, mut sy, mut sw) = (0.0, 0.0, 0.0);
        for &ni in &ctx.part_nets[i] {
            let net = &ctx.nets[ni];
            for pin in net.pins.iter().filter(|p| ctx.nodes[p.part_idx].fixed) {
                sx += net.weight * ctx.nodes[pin.part_idx].pos.0;
                sy += net.weight * ctx.nodes[pin.part_idx].pos.1;
                sw += net.weight;
            }
        }
        for &ci in &ctx.part_caps[i] {
            let ce = &ctx.cap_edges[ci];
            if ce.cap_idx == i && ctx.nodes[ce.ic_idx].fixed {
                let (_, ip, _) = cap_edge_closest(ctx, ce);
                sx += 6.0 * ip.0;
                sy += 6.0 * ip.1;
                sw += 6.0;
            }
        }
        if sw > 0.0 {
            ctx.nodes[i].pos = ctx.clamp_node(
                i,
                sx / sw + (rng.next_f64() - 0.5) * 400_000.0,
                sy / sw + (rng.next_f64() - 0.5) * 400_000.0,
            );
        }
    }

    let mut forces = vec![(0.0_f64, 0.0_f64); n];
    let mut boxes = vec![(0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64); n];
    for iter in 0..70 {
        let damp = 0.45 * (1.0 - (iter as f64) / 85.0);
        forces.fill((0.0, 0.0));
        for net in &ctx.nets {
            let (mut cx, mut cy) = (0.0, 0.0);
            for pin in &net.pins {
                let pn = &ctx.nodes[pin.part_idx];
                let off = pin.offsets[pn.rot_slot];
                cx += pn.pos.0 + off.0;
                cy += pn.pos.1 + off.1;
            }
            cx /= net.pins.len() as f64;
            cy /= net.pins.len() as f64;
            for pin in &net.pins {
                if !ctx.nodes[pin.part_idx].fixed {
                    let pn = &ctx.nodes[pin.part_idx];
                    let off = pin.offsets[pn.rot_slot];
                    forces[pin.part_idx].0 += net.weight * (cx - (pn.pos.0 + off.0));
                    forces[pin.part_idx].1 += net.weight * (cy - (pn.pos.1 + off.1));
                }
            }
        }
        for ce in &ctx.cap_edges {
            let (cp, ip, _) = cap_edge_closest(ctx, ce);
            if !ctx.nodes[ce.cap_idx].fixed {
                forces[ce.cap_idx].0 += 6.0 * (ip.0 - cp.0);
                forces[ce.cap_idx].1 += 6.0 * (ip.1 - cp.1);
            }
            if !ctx.nodes[ce.ic_idx].fixed {
                forces[ce.ic_idx].0 += 1.5 * (cp.0 - ip.0);
                forces[ce.ic_idx].1 += 1.5 * (cp.1 - ip.1);
            }
        }
        for grp in &ctx.subcircuit_groups {
            let (sx, sy) = grp.iter().fold((0.0, 0.0), |(ax, ay), &idx| {
                (ax + ctx.nodes[idx].pos.0, ay + ctx.nodes[idx].pos.1)
            });
            let (cx, cy, w) = (
                sx / grp.len() as f64,
                sy / grp.len() as f64,
                0.35 / ((grp.len() - 1) as f64),
            );
            for &idx in grp.iter().filter(|&&idx| !ctx.nodes[idx].fixed) {
                forces[idx].0 += w * (cx - ctx.nodes[idx].pos.0);
                forces[idx].1 += w * (cy - ctx.nodes[idx].pos.1);
            }
        }
        for (i, node) in ctx.nodes.iter().enumerate() {
            boxes[i] = node.world_box(pad);
        }
        for i in 0..n {
            for j in (i + 1)..n {
                if ctx.nodes[i].side == ctx.nodes[j].side
                    && !(ctx.nodes[i].fixed && ctx.nodes[j].fixed)
                {
                    let (rx, ry) = box_repulsion_vec(boxes[i], boxes[j]);
                    if rx != 0.0 || ry != 0.0 {
                        if !ctx.nodes[i].fixed {
                            forces[i].0 += 1.8 * rx;
                            forces[i].1 += 1.8 * ry;
                        }
                        if !ctx.nodes[j].fixed {
                            forces[j].0 -= 1.8 * rx;
                            forces[j].1 -= 1.8 * ry;
                        }
                    }
                }
            }
        }
        for (i, node) in ctx.nodes.iter().enumerate() {
            if node.fixed {
                continue;
            }
            for &cb in &ctx.cutout_boxes {
                let (rx, ry) = box_repulsion_vec(boxes[i], cb);
                forces[i].0 += 2.5 * rx;
                forces[i].1 += 2.5 * ry;
            }
            let raw = node.world_box(0.0);
            for &ki in &ctx.node_obstacles[i] {
                let (rx, ry) = box_repulsion_vec(raw, ctx.keepouts[ki].bbox);
                forces[i].0 += 2.5 * rx;
                forces[i].1 += 2.5 * ry;
            }
        }
        for (i, &(fx, fy)) in forces.iter().enumerate() {
            if !ctx.nodes[i].fixed {
                let (mut dx, mut dy) = (fx * damp, fy * damp);
                let mag = dx.hypot(dy);
                if mag > max_step {
                    dx *= max_step / mag;
                    dy *= max_step / mag;
                }
                ctx.nodes[i].pos =
                    ctx.clamp_node(i, ctx.nodes[i].pos.0 + dx, ctx.nodes[i].pos.1 + dy);
            }
        }
    }
}

#[inline]
fn set_node_state(
    ctx: &mut FloorplanCtx<'_>,
    idx: usize,
    pos: (f64, f64),
    slot: usize,
    pad: f64,
    wb: &mut [(f64, f64, f64, f64)],
    rb: &mut [(f64, f64, f64, f64)],
) {
    ctx.nodes[idx].rot_slot = slot;
    ctx.nodes[idx].pos = ctx.clamp_node(idx, pos.0, pos.1);
    wb[idx] = ctx.nodes[idx].world_box(pad);
    rb[idx] = ctx.nodes[idx].world_box(0.0);
}

pub(crate) fn simulated_annealing_pass(
    ctx: &mut FloorplanCtx<'_>,
    cfg: &PlaceOptions,
    rng: &mut XorShift64,
) {
    if cfg.floorplan_iters == 0 {
        return;
    }
    let movable: Vec<usize> = ctx
        .nodes
        .iter()
        .enumerate()
        .filter(|(_, n)| !n.fixed)
        .map(|(i, _)| i)
        .collect();
    if movable.is_empty() {
        return;
    }
    let top_pairs = ctx.top_movable.len() * ctx.top_movable.len().saturating_sub(1) / 2;
    let total_pairs =
        top_pairs + ctx.bot_movable.len() * ctx.bot_movable.len().saturating_sub(1) / 2;
    let board_diag = (ctx.outline_bb.width() as f64).hypot(ctx.outline_bb.height() as f64);
    let (t_init, t_min) = (
        (board_diag * 0.25).max(1_000_000.0),
        (cfg.grid_step_nm as f64 * 0.25).max(10_000.0),
    );
    let total_moves = cfg
        .floorplan_iters
        .saturating_mul(movable.len().max(4))
        .clamp(1, 12_000);
    let pad = ctx.cy_pad.max(200_000.0) * 0.5;
    let ob = (
        ctx.outline_bb.min_x as f64 + ctx.margin,
        ctx.outline_bb.min_y as f64 + ctx.margin,
        ctx.outline_bb.max_x as f64 - ctx.margin,
        ctx.outline_bb.max_y as f64 - ctx.margin,
    );
    let mut wb: Vec<(f64, f64, f64, f64)> = ctx.nodes.iter().map(|n| n.world_box(pad)).collect();
    let mut rb: Vec<(f64, f64, f64, f64)> = ctx.nodes.iter().map(|n| n.world_box(0.0)).collect();
    let (mut cur_delta, mut best_delta) = (0.0_f64, 0.0_f64);
    let mut best_state: Vec<((f64, f64), usize)> =
        ctx.nodes.iter().map(|n| (n.pos, n.rot_slot)).collect();

    for step in 0..total_moves {
        let temp = t_init * (t_min / t_init).powf(step as f64 / total_moves as f64);
        let roll = rng.next_f64();
        let (moved_arr, count, before, undo) = if roll < 0.65 {
            let idx = movable[rng.gen_range(movable.len())];
            let (old_pos, old_slot) = (ctx.nodes[idx].pos, ctx.nodes[idx].rot_slot);
            let before = local_energy(ctx, &wb, &rb, ob, &[idx]);
            let radius = ((temp / t_init).sqrt() * board_diag * 0.45).max(cfg.grid_step_nm as f64);
            let np = (
                old_pos.0 + (rng.next_f64() * 2.0 - 1.0) * radius,
                old_pos.1 + (rng.next_f64() * 2.0 - 1.0) * radius,
            );
            set_node_state(ctx, idx, np, old_slot, pad, &mut wb, &mut rb);
            (
                [idx, idx],
                1usize,
                before,
                (old_pos, old_slot, old_pos, old_slot),
            )
        } else if roll < 0.85 && cfg.allow_rotation {
            let idx = movable[rng.gen_range(movable.len())];
            let (old_pos, old_slot) = (ctx.nodes[idx].pos, ctx.nodes[idx].rot_slot);
            let before = local_energy(ctx, &wb, &rb, ob, &[idx]);
            set_node_state(
                ctx,
                idx,
                old_pos,
                (old_slot + 1 + rng.gen_range(3)) % 4,
                pad,
                &mut wb,
                &mut rb,
            );
            (
                [idx, idx],
                1usize,
                before,
                (old_pos, old_slot, old_pos, old_slot),
            )
        } else if total_pairs > 0 {
            let side = if rng.gen_range(total_pairs) < top_pairs {
                &ctx.top_movable
            } else {
                &ctx.bot_movable
            };
            let i0 = rng.gen_range(side.len());
            let mut i1 = rng.gen_range(side.len() - 1);
            if i1 >= i0 {
                i1 += 1;
            }
            let (ia, ib) = (side[i0], side[i1]);
            let (pa, sa, pb, sb) = (
                ctx.nodes[ia].pos,
                ctx.nodes[ia].rot_slot,
                ctx.nodes[ib].pos,
                ctx.nodes[ib].rot_slot,
            );
            let before = local_energy(ctx, &wb, &rb, ob, &[ia, ib]);
            set_node_state(ctx, ia, pb, sa, pad, &mut wb, &mut rb);
            set_node_state(ctx, ib, pa, sb, pad, &mut wb, &mut rb);
            ([ia, ib], 2usize, before, (pa, sa, pb, sb))
        } else {
            continue;
        };

        let de = local_energy(ctx, &wb, &rb, ob, &moved_arr[..count]) - before;
        if de <= 0.0 || rng.next_f64() < (-de / temp.max(1.0)).exp() {
            cur_delta += de;
            if cur_delta < best_delta {
                best_delta = cur_delta;
                for (i, node) in ctx.nodes.iter().enumerate() {
                    best_state[i] = (node.pos, node.rot_slot);
                }
            }
        } else {
            set_node_state(ctx, moved_arr[0], undo.0, undo.1, pad, &mut wb, &mut rb);
            if count == 2 {
                set_node_state(ctx, moved_arr[1], undo.2, undo.3, pad, &mut wb, &mut rb);
            }
        }
    }

    for (i, (pos, slot)) in best_state.into_iter().enumerate() {
        ctx.nodes[i].pos = pos;
        ctx.nodes[i].rot_slot = slot;
    }
}
