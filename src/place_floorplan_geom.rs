use std::collections::HashMap;

use crate::geom::{local_to_board, point_in_polygon, point_to_polygon_edge_dist};
use crate::ir::{BBoxNm, BoardIr, KeepoutKind, Nm, Placement, Pt, Side};
use crate::place_floorplan::FloorplanCtx;
use crate::shapes::placement_height_envelope;

#[derive(Clone)]
pub(crate) struct PartNode {
    pub fixed: bool,
    pub unplaced: bool,
    pub side: Side,
    pub pos: (f64, f64),
    pub rot_slot: usize,
    pub rot_degs: [f64; 4],
    pub local_boxes: [(f64, f64, f64, f64); 4],
    pub is_passive: bool,
    pub height_nm: Option<Nm>,
    pub dnp: bool,
    pub allow_edge_overhang: bool,
}

impl PartNode {
    #[inline]
    pub(crate) fn world_box(&self, pad: f64) -> (f64, f64, f64, f64) {
        let (x0, y0, x1, y1) = self.local_boxes[self.rot_slot];
        (
            self.pos.0 + x0 - pad,
            self.pos.1 + y0 - pad,
            self.pos.0 + x1 + pad,
            self.pos.1 + y1 + pad,
        )
    }
}

pub(crate) struct HyperPin {
    pub part_idx: usize,
    pub offsets: [(f64, f64); 4],
}

pub(crate) struct HyperNet {
    pub pins: Vec<HyperPin>,
    pub weight: f64,
}

pub(crate) struct CapEdge {
    pub cap_idx: usize,
    pub ic_idx: usize,
    pub cap_offsets: Vec<[(f64, f64); 4]>,
    pub ic_offsets: Vec<[(f64, f64); 4]>,
    pub max_dist: f64,
}

pub(crate) struct BgaShadowConstraint {
    pub bga_idx: usize,
    pub min_clr: f64,
    pub allow_passives: bool,
}

pub(crate) struct StaticKeepout {
    pub kind: KeepoutKind,
    pub layers: Vec<String>,
    pub bbox: (f64, f64, f64, f64),
    pub max_height_nm: Option<Nm>,
    pub owner_pl_idx: Option<usize>,
}

pub(crate) struct XorShift64(u64);

impl XorShift64 {
    pub(crate) fn new(seed: u64) -> Self {
        Self(if seed == 0 {
            0x9E37_79B9_7F4A_7C15
        } else {
            seed
        })
    }

    pub(crate) fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }

    pub(crate) fn next_f64(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / ((1u64 << 53) as f64)
    }

    pub(crate) fn gen_range(&mut self, n: usize) -> usize {
        (self.next_u64() % (n as u64)) as usize
    }
}

#[inline]
pub(crate) fn net_energy(ctx: &FloorplanCtx<'_>, net: &HyperNet) -> f64 {
    let (mut min_x, mut min_y, mut max_x, mut max_y) = (
        f64::INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::NEG_INFINITY,
    );
    for pin in &net.pins {
        let n = &ctx.nodes[pin.part_idx];
        let off = pin.offsets[n.rot_slot];
        let (wx, wy) = (n.pos.0 + off.0, n.pos.1 + off.1);
        min_x = min_x.min(wx);
        min_y = min_y.min(wy);
        max_x = max_x.max(wx);
        max_y = max_y.max(wy);
    }
    if max_x >= min_x {
        net.weight * ((max_x - min_x) + (max_y - min_y))
    } else {
        0.0
    }
}

#[inline]
pub(crate) fn subcircuit_energy(ctx: &FloorplanCtx<'_>, grp: &[usize]) -> f64 {
    let (mut min_x, mut min_y, mut max_x, mut max_y) = (
        f64::INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::NEG_INFINITY,
    );
    for &idx in grp {
        let p = ctx.nodes[idx].pos;
        min_x = min_x.min(p.0);
        min_y = min_y.min(p.1);
        max_x = max_x.max(p.0);
        max_y = max_y.max(p.1);
    }
    (0.35 / ((grp.len() - 1) as f64)) * ((max_x - min_x) + (max_y - min_y))
}

#[inline]
pub(crate) fn nearest_rot_slot(rot_deg: f64, rot_degs: &[f64; 4]) -> usize {
    let norm = rot_deg.rem_euclid(360.0);
    rot_degs
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| {
            let da = (norm - a.rem_euclid(360.0)).abs();
            let db = (norm - b.rem_euclid(360.0)).abs();
            da.min(360.0 - da).total_cmp(&db.min(360.0 - db))
        })
        .map_or(0, |(i, _)| i)
}

pub(crate) fn net_pad_offsets(
    board: &BoardIr,
    pl: &Placement,
    rot_degs: [f64; 4],
    net: &str,
) -> Vec<[(f64, f64); 4]> {
    let mut out = Vec::new();
    if !net.is_empty()
        && let Some(fp) = board.footprints.get(&pl.footprint)
    {
        for pad in fp
            .pads
            .iter()
            .filter(|p| pl.pin_nets.get(&p.name).is_some_and(|n| n == net))
        {
            let mut offs = [(0.0, 0.0); 4];
            for (slot, &r) in rot_degs.iter().enumerate() {
                let p = local_to_board(pad.pos, 0, 0, r, pl.side);
                offs[slot] = (p.x as f64, p.y as f64);
            }
            out.push(offs);
        }
    }
    if out.is_empty() {
        out.push([(0.0, 0.0); 4]);
    }
    out
}

#[inline]
pub(crate) fn box_overlap(a: (f64, f64, f64, f64), b: (f64, f64, f64, f64)) -> (f64, f64) {
    (
        (a.2.min(b.2) - a.0.max(b.0)).max(0.0),
        (a.3.min(b.3) - a.1.max(b.1)).max(0.0),
    )
}

#[inline]
pub(crate) fn box_overlap_score(a: (f64, f64, f64, f64), b: (f64, f64, f64, f64)) -> f64 {
    let (ox, oy) = box_overlap(a, b);
    if ox > 0.0 && oy > 0.0 {
        (ox * oy).sqrt()
    } else {
        0.0
    }
}

pub(crate) fn box_repulsion_vec(a: (f64, f64, f64, f64), b: (f64, f64, f64, f64)) -> (f64, f64) {
    let (ox, oy) = box_overlap(a, b);
    if ox <= 0.0 || oy <= 0.0 {
        return (0.0, 0.0);
    }
    let dx = (a.0 + a.2) * 0.5 - (b.0 + b.2) * 0.5;
    let dy = (a.1 + a.3) * 0.5 - (b.1 + b.3) * 0.5;
    if ox < oy {
        (if dx >= 0.0 { ox } else { -ox }, 0.0)
    } else {
        (0.0, if dy >= 0.0 { oy } else { -oy })
    }
}

pub(crate) fn cap_edge_closest(
    ctx: &FloorplanCtx<'_>,
    ce: &CapEdge,
) -> ((f64, f64), (f64, f64), f64) {
    let (cap_n, ic_n) = (&ctx.nodes[ce.cap_idx], &ctx.nodes[ce.ic_idx]);
    let mut best = (cap_n.pos, ic_n.pos, f64::INFINITY);
    for c_off in &ce.cap_offsets {
        let co = c_off[cap_n.rot_slot];
        let cp = (cap_n.pos.0 + co.0, cap_n.pos.1 + co.1);
        for i_off in &ce.ic_offsets {
            let io = i_off[ic_n.rot_slot];
            let ip = (ic_n.pos.0 + io.0, ic_n.pos.1 + io.1);
            let d = (cp.0 - ip.0).hypot(cp.1 - ip.1);
            if d < best.2 {
                best = (cp, ip, d);
            }
        }
    }
    best
}

pub(crate) fn part_local_box(
    board: &BoardIr,
    pl: &Placement,
    rot_deg: f64,
) -> (f64, f64, f64, f64) {
    let tmp = Placement {
        refdes: String::new(),
        footprint: String::new(),
        value: String::new(),
        pos: Pt::new(0, 0),
        unplaced: false,
        rot_deg,
        side: pl.side,
        locked: false,
        allow_edge_overhang: false,
        pin_nets: Default::default(),
        pin_types: Default::default(),
        pin_labels: Default::default(),
        subcircuit: None,
        mpn: None,
        lcsc: None,
        dnp: false,
        exclude_from_bom: false,
        exclude_from_pos: false,
        cpl_rotation_offset_deg: 0.0,
        height_nm: None,
        cpl_offset_nm: None,
        via_at_smd: None,
    };
    let Some(fp) = board.footprints.get(&pl.footprint) else {
        return (-500_000.0, -500_000.0, 500_000.0, 500_000.0);
    };
    let mut pts = placement_height_envelope(fp, &tmp).unwrap_or_default();
    if pts.len() < 3 {
        for pad in &fp.pads {
            let c = local_to_board(pad.pos, 0, 0, rot_deg, pl.side);
            pts.push(Pt::new(c.x - 200_000, c.y - 200_000));
            pts.push(Pt::new(c.x + 200_000, c.y + 200_000));
        }
    }
    if pts.is_empty() {
        return (-500_000.0, -500_000.0, 500_000.0, 500_000.0);
    }
    let bb = BBoxNm::from_pts(&pts);
    (
        bb.min_x as f64,
        bb.min_y as f64,
        bb.max_x as f64,
        bb.max_y as f64,
    )
}

pub(crate) fn find_interior_anchor(outline: &[Pt], cutouts: &[Vec<Pt>], bb: BBoxNm) -> (f64, f64) {
    let mut best = (
        (bb.min_x + bb.max_x) as f64 * 0.5,
        (bb.min_y + bb.max_y) as f64 * 0.5,
    );
    let mut best_clr = -1.0_f64;
    let mut coords = Vec::new();
    for vertical in [false, true] {
        for k in 0..17 {
            let f = (k as f64 + 0.5) / 17.0;
            let fixed = if vertical {
                bb.min_x as f64 + f * (bb.width() as f64)
            } else {
                bb.min_y as f64 + f * (bb.height() as f64)
            };
            coords.clear();
            for poly in std::iter::once(outline).chain(cutouts.iter().map(Vec::as_slice)) {
                for i in 0..poly.len() {
                    let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
                    let (au, bu, av, bv) = if vertical {
                        (a.x as f64, b.x as f64, a.y as f64, b.y as f64)
                    } else {
                        (a.y as f64, b.y as f64, a.x as f64, b.x as f64)
                    };
                    if (au <= fixed && bu > fixed) || (bu <= fixed && au > fixed) {
                        coords.push(av + (fixed - au) * (bv - av) / (bu - au));
                    }
                }
            }
            coords.sort_by(f64::total_cmp);
            for w in coords.windows(2) {
                let mid = (w[0] + w[1]) * 0.5;
                let (x, y) = if vertical { (fixed, mid) } else { (mid, fixed) };
                let pt = Pt::new(x.round() as Nm, y.round() as Nm);
                if !point_in_polygon(pt, outline) || cutouts.iter().any(|c| point_in_polygon(pt, c))
                {
                    continue;
                }
                let clr = cutouts
                    .iter()
                    .filter(|c| c.len() >= 3)
                    .fold(point_to_polygon_edge_dist(pt, outline), |acc, c| {
                        acc.min(point_to_polygon_edge_dist(pt, c))
                    });
                if clr > best_clr {
                    best_clr = clr;
                    best = (x, y);
                }
            }
        }
    }
    best
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn clamp_pos(
    x: f64,
    y: f64,
    lbox: (f64, f64, f64, f64),
    margin: f64,
    overhang: bool,
    outline: &[Pt],
    bb: BBoxNm,
    anchor: (f64, f64),
) -> (f64, f64) {
    let (min_x, max_x, min_y, max_y) = if overhang {
        (
            bb.min_x as f64,
            bb.max_x as f64,
            bb.min_y as f64,
            bb.max_y as f64,
        )
    } else {
        (
            bb.min_x as f64 - lbox.0 + margin,
            bb.max_x as f64 - lbox.2 - margin,
            bb.min_y as f64 - lbox.1 + margin,
            bb.max_y as f64 - lbox.3 - margin,
        )
    };
    let cx = if min_x <= max_x {
        x.clamp(min_x, max_x)
    } else {
        anchor.0
    };
    let cy = if min_y <= max_y {
        y.clamp(min_y, max_y)
    } else {
        anchor.1
    };
    if point_in_polygon(Pt::new(cx.round() as Nm, cy.round() as Nm), outline) {
        return (cx, cy);
    }
    let (mut lo, mut hi) = (0.0_f64, 1.0_f64);
    for _ in 0..12 {
        let mid = (lo + hi) * 0.5;
        let pt = Pt::new(
            (anchor.0 + (cx - anchor.0) * mid).round() as Nm,
            (anchor.1 + (cy - anchor.1) * mid).round() as Nm,
        );
        if point_in_polygon(pt, outline) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let mut best = (
        anchor.0 + (cx - anchor.0) * lo,
        anchor.1 + (cy - anchor.1) * lo,
    );
    let mut best_d2 = (best.0 - cx).powi(2) + (best.1 - cy).powi(2);
    let inset = if overhang {
        10_000.0
    } else {
        margin.max(50_000.0)
    };
    for i in 0..outline.len() {
        let (a, b) = (outline[i], outline[(i + 1) % outline.len()]);
        let (dx, dy) = ((b.x - a.x) as f64, (b.y - a.y) as f64);
        let len = dx.hypot(dy);
        if len < 1.0 {
            continue;
        }
        let t = (((cx - a.x as f64) * dx + (cy - a.y as f64) * dy) / (len * len)).clamp(0.0, 1.0);
        let (px, py) = (
            a.x as f64 + t * dx - (dy / len) * inset,
            a.y as f64 + t * dy + (dx / len) * inset,
        );
        let d2 = (px - cx).powi(2) + (py - cy).powi(2);
        if d2 < best_d2 && point_in_polygon(Pt::new(px.round() as Nm, py.round() as Nm), outline) {
            best = (px, py);
            best_d2 = d2;
        }
    }
    best
}

/// Computes exact pin-level half-perimeter wirelength (in nm) over all multi-part nets.
pub(crate) fn compute_board_hpwl_nm(board: &BoardIr) -> Nm {
    let mut net_pts: HashMap<&str, (usize, BBoxNm)> = HashMap::new();
    let mut net_last_pl: HashMap<&str, usize> = HashMap::new();
    for (pl_idx, pl) in board.placements.iter().enumerate() {
        let Some(fp) = board.footprints.get(&pl.footprint) else {
            continue;
        };
        for pad in &fp.pads {
            let Some(net) = pl.pin_nets.get(&pad.name).filter(|n| !n.is_empty()) else {
                continue;
            };
            let wp = local_to_board(pad.pos, pl.pos.x, pl.pos.y, pl.rot_deg, pl.side);
            let pbb = BBoxNm::new(wp.x, wp.y, wp.x, wp.y);
            match net_pts.get_mut(net.as_str()) {
                Some((count, bb)) => {
                    *bb = bb.union(pbb);
                    if net_last_pl.insert(net.as_str(), pl_idx) != Some(pl_idx) {
                        *count += 1;
                    }
                }
                None => {
                    net_pts.insert(net.as_str(), (1, pbb));
                    net_last_pl.insert(net.as_str(), pl_idx);
                }
            }
        }
    }
    net_pts
        .into_values()
        .filter(|(c, _)| *c >= 2)
        .fold(0_i64, |acc, (_, bb)| {
            acc.saturating_add(bb.width()).saturating_add(bb.height())
        })
}
