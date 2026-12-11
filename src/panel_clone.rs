use std::collections::BTreeMap;

use crate::footprints::{fiducial, mounting_hole};
use crate::geom::ensure_ccw;
use crate::ir::{
    BoardIr, Constraints, FilledPour, FootprintDef, Graphic, Keepout, NetDef, Nm, Placement,
    PourSpec, Pt, Side, Teardrop, Track, Via, ViaStitchSpec, mm,
};
use crate::panel::{PANEL_FP_PREFIX, PanelConfig};

#[derive(Default)]
pub(crate) struct PanelAccum {
    pub(crate) sub_outers: Vec<Vec<Pt>>,
    pub(crate) sub_cutouts: Vec<Vec<Pt>>,
    pub(crate) placements: Vec<Placement>,
    pub(crate) tracks: Vec<Track>,
    pub(crate) vias: Vec<Via>,
    pub(crate) pours: Vec<PourSpec>,
    pub(crate) filled_pours: Vec<FilledPour>,
    pub(crate) filled_teardrops: Vec<Teardrop>,
    pub(crate) keepouts: Vec<Keepout>,
    pub(crate) graphics: Vec<Graphic>,
    pub(crate) via_stitching: Vec<ViaStitchSpec>,
    pub(crate) nets: BTreeMap<String, NetDef>,
    pub(crate) constraints: Constraints,
}

pub(crate) fn clone_board_copy(board: &BoardIr, idx: usize, dx: Nm, dy: Nm, acc: &mut PanelAccum) {
    let rp = format!("P{idx}_");
    let np = format!("P{idx}/");
    let mut outer: Vec<Pt> = board.outline.iter().map(|&p| shift_pt(p, dx, dy)).collect();
    ensure_ccw(&mut outer);
    acc.sub_outers.push(outer);
    for cut in &board.cutouts {
        let mut shifted: Vec<Pt> = cut.iter().map(|&p| shift_pt(p, dx, dy)).collect();
        ensure_ccw(&mut shifted);
        acc.sub_cutouts.push(shifted);
    }
    for pl in &board.placements {
        let mut cloned = pl.clone();
        cloned.refdes = format!("{rp}{}", pl.refdes);
        cloned.pos = shift_pt(pl.pos, dx, dy);
        cloned.pin_nets = pl
            .pin_nets
            .iter()
            .map(|(pin, net)| (pin.clone(), prefix_net(net, &np)))
            .collect();
        cloned.subcircuit = pl.subcircuit.as_ref().map(|s| format!("{rp}{s}"));
        acc.placements.push(cloned);
    }
    for tr in &board.tracks {
        let mut cloned = tr.clone();
        cloned.a = shift_pt(tr.a, dx, dy);
        cloned.b = shift_pt(tr.b, dx, dy);
        cloned.net = prefix_net(&tr.net, &np);
        acc.tracks.push(cloned);
    }
    for v in &board.vias {
        let mut cloned = v.clone();
        cloned.pos = shift_pt(v.pos, dx, dy);
        cloned.net = prefix_net(&v.net, &np);
        acc.vias.push(cloned);
    }
    for p in &board.pours {
        let mut cloned = p.clone();
        cloned.name = format!("{rp}{}", p.name);
        cloned.net = prefix_net(&p.net, &np);
        cloned.outline = p.outline.iter().map(|&pt| shift_pt(pt, dx, dy)).collect();
        acc.pours.push(cloned);
    }
    for fp in &board.filled_pours {
        let mut cloned = fp.clone();
        cloned.net = prefix_net(&fp.net, &np);
        for poly in &mut cloned.polys {
            for pt in &mut poly.outer {
                *pt = shift_pt(*pt, dx, dy);
            }
            for hole in &mut poly.holes {
                for pt in hole {
                    *pt = shift_pt(*pt, dx, dy);
                }
            }
        }
        acc.filled_pours.push(cloned);
    }
    for td in &board.filled_teardrops {
        let mut cloned = td.clone();
        cloned.net = prefix_net(&td.net, &np);
        cloned.anchor = shift_pt(td.anchor, dx, dy);
        for pt in &mut cloned.poly {
            *pt = shift_pt(*pt, dx, dy);
        }
        acc.filled_teardrops.push(cloned);
    }
    for ko in &board.keepouts {
        let mut cloned = ko.clone();
        cloned.poly = ko.poly.iter().map(|&p| shift_pt(p, dx, dy)).collect();
        acc.keepouts.push(cloned);
    }
    for g in &board.graphics {
        acc.graphics.push(shift_graphic(g, dx, dy));
    }
    for vs in &board.via_stitching {
        let mut cloned = vs.clone();
        cloned.net = prefix_net(&vs.net, &np);
        cloned.region = vs.region.iter().map(|&p| shift_pt(p, dx, dy)).collect();
        acc.via_stitching.push(cloned);
    }
    for (net_name, def) in &board.nets {
        let pnet = prefix_net(net_name, &np);
        let mut cloned = def.clone();
        cloned.name = pnet.clone();
        cloned.pins = def
            .pins
            .iter()
            .map(|(rf, pin)| (format!("{rp}{rf}"), pin.clone()))
            .collect();
        acc.nets.insert(pnet, cloned);
    }
    clone_constraints_prefixed(&board.constraints, &rp, &np, &mut acc.constraints);
}

pub(crate) fn shift_pt(p: Pt, dx: Nm, dy: Nm) -> Pt {
    Pt::new(p.x + dx, p.y + dy)
}

pub(crate) fn shift_graphic(g: &Graphic, dx: Nm, dy: Nm) -> Graphic {
    match g {
        Graphic::Line { layer, a, b, width } => Graphic::Line {
            layer: layer.clone(),
            a: shift_pt(*a, dx, dy),
            b: shift_pt(*b, dx, dy),
            width: *width,
        },
        Graphic::Rect {
            layer,
            min,
            max,
            width,
            fill,
        } => Graphic::Rect {
            layer: layer.clone(),
            min: shift_pt(*min, dx, dy),
            max: shift_pt(*max, dx, dy),
            width: *width,
            fill: *fill,
        },
        Graphic::Circle {
            layer,
            center,
            radius,
            width,
            fill,
        } => Graphic::Circle {
            layer: layer.clone(),
            center: shift_pt(*center, dx, dy),
            radius: *radius,
            width: *width,
            fill: *fill,
        },
        Graphic::Poly {
            layer,
            verts,
            width,
            fill,
        } => Graphic::Poly {
            layer: layer.clone(),
            verts: verts.iter().map(|&p| shift_pt(p, dx, dy)).collect(),
            width: *width,
            fill: *fill,
        },
        Graphic::Text {
            layer,
            text,
            pos,
            height_nm,
            stroke_nm,
            rot_deg,
        } => Graphic::Text {
            layer: layer.clone(),
            text: text.clone(),
            pos: shift_pt(*pos, dx, dy),
            height_nm: *height_nm,
            stroke_nm: *stroke_nm,
            rot_deg: *rot_deg,
        },
    }
}

pub(crate) fn prefix_net(net: &str, np: &str) -> String {
    if net.is_empty() {
        String::new()
    } else {
        format!("{np}{net}")
    }
}

pub(crate) fn unique_fp_name(footprints: &BTreeMap<String, FootprintDef>, base: &str) -> String {
    if !footprints.contains_key(base) {
        return base.into();
    }
    let mut i = 1usize;
    loop {
        let cand = format!("{base}_{i}");
        if !footprints.contains_key(&cand) {
            return cand;
        }
        i += 1;
    }
}

pub(crate) fn clone_constraints_prefixed(
    src: &Constraints,
    rp: &str,
    np: &str,
    dst: &mut Constraints,
) {
    for r in &src.max_lengths {
        let mut c = r.clone();
        c.nets = c.nets.iter().map(|n| prefix_net(n, np)).collect();
        dst.max_lengths.push(c);
    }
    for r in &src.match_groups {
        let mut c = r.clone();
        c.name = format!("{rp}{}", c.name);
        c.nets = c.nets.iter().map(|n| prefix_net(n, np)).collect();
        c.from_refdes = c.from_refdes.as_ref().map(|rf| format!("{rp}{rf}"));
        c.to_refdes = c.to_refdes.iter().map(|rf| format!("{rp}{rf}")).collect();
        dst.match_groups.push(c);
    }
    for r in &src.cap_proximity {
        let mut c = r.clone();
        c.cap_refdes = format!("{rp}{}", c.cap_refdes);
        c.ic_refdes = format!("{rp}{}", c.ic_refdes);
        c.net = prefix_net(&c.net, np);
        dst.cap_proximity.push(c);
    }
    for r in &src.min_vias {
        let mut c = r.clone();
        c.net = prefix_net(&c.net, np);
        c.refdes = c.refdes.as_ref().map(|rf| format!("{rp}{rf}"));
        dst.min_vias.push(c);
    }
    for r in &src.max_vias {
        let mut c = r.clone();
        c.nets = c.nets.iter().map(|n| prefix_net(n, np)).collect();
        dst.max_vias.push(c);
    }
    for r in &src.bga_shadows {
        let mut c = r.clone();
        c.bga_refdes = format!("{rp}{}", c.bga_refdes);
        dst.bga_shadows.push(c);
    }
    for r in &src.impedance {
        if r.nets.is_empty() && r.net_class.is_some() {
            continue;
        }
        let mut c = r.clone();
        c.name = format!("{rp}{}", c.name);
        c.nets = c.nets.iter().map(|n| prefix_net(n, np)).collect();
        dst.impedance.push(c);
    }
    for r in &src.diff_pairs {
        let mut c = r.clone();
        c.name = format!("{rp}{}", c.name);
        c.pos_net = prefix_net(&c.pos_net, np);
        c.neg_net = prefix_net(&c.neg_net, np);
        c.from_refdes = c.from_refdes.as_ref().map(|rf| format!("{rp}{rf}"));
        c.to_refdes = c.to_refdes.iter().map(|rf| format!("{rp}{rf}")).collect();
        dst.diff_pairs.push(c);
    }
}

pub(crate) struct RailClearances {
    pub(crate) half_rw: Nm,
    pub(crate) min_th_th: Nm,
    pub(crate) sep_th_fid: Nm,
    pub(crate) min_fid_fid: Nm,
    pub(crate) fid_asym: Nm,
    pub(crate) min_rail_span: Nm,
    pub(crate) min_cross_span: Nm,
}

pub(crate) fn compute_rail_clearances(board: &BoardIr, cfg: &PanelConfig) -> RailClearances {
    let rw = cfg.rail_width_nm;
    let half_rw = rw / 2;
    let cy_clr = board.rules.courtyard_clearance_nm.max(0);
    let mask_clr = board.rules.min_mask_bridge_nm.unwrap_or(0).max(0);
    let hole_clr = board.rules.hole_to_hole_nm.max(0);
    let mask_exp = board.rules.mask_expansion_nm.max(0);
    let th_half = if cfg.tooling_holes {
        cfg.tooling_hole_drill_nm / 2
    } else {
        0
    };
    let th_cy_half = th_half.saturating_add(250_000);
    let th_mask_half = th_half.saturating_add(mask_exp);
    let fid_half = if cfg.fiducials {
        cfg.fiducial_mask_nm / 2
    } else {
        0
    };
    let fid_cy_half = fid_half.saturating_add(250_000);

    let min_th_th = th_cy_half
        .saturating_mul(2)
        .saturating_add(cy_clr)
        .max(cfg.tooling_hole_drill_nm.saturating_add(hole_clr))
        .max(th_mask_half.saturating_mul(2).saturating_add(mask_clr));
    let sep_th_fid = th_cy_half
        .saturating_add(fid_cy_half)
        .saturating_add(cy_clr)
        .max(
            th_mask_half
                .saturating_add(fid_half)
                .saturating_add(mask_clr),
        )
        .max(th_half.saturating_add(fid_half).saturating_add(mm(1.5)));
    let min_fid_fid = fid_cy_half
        .saturating_mul(2)
        .saturating_add(cy_clr)
        .max(fid_half.saturating_mul(2).saturating_add(mask_clr))
        .max(cfg.fiducial_mask_nm.saturating_add(mm(1.0)));
    let fid_asym = mm(1.0);
    let span_inner = match (cfg.tooling_holes, cfg.fiducials) {
        (true, true) => sep_th_fid
            .saturating_mul(2)
            .saturating_add(min_fid_fid)
            .saturating_add(fid_asym)
            .max(min_th_th),
        (true, false) => min_th_th,
        (false, true) => min_fid_fid.saturating_add(fid_asym),
        (false, false) => 0,
    };
    let cross_inner = match (cfg.tooling_holes, cfg.fiducials) {
        (true, true) => min_th_th.max(min_fid_fid),
        (true, false) => min_th_th,
        (false, true) => min_fid_fid,
        (false, false) => 0,
    };
    RailClearances {
        half_rw,
        min_th_th,
        sep_th_fid,
        min_fid_fid,
        fid_asym,
        min_rail_span: rw.saturating_add(span_inner),
        min_cross_span: rw.saturating_add(cross_inner),
    }
}

pub(crate) struct RailDims {
    pub(crate) panel_w: Nm,
    pub(crate) panel_h: Nm,
    pub(crate) has_lr: bool,
    pub(crate) has_tb: bool,
}

pub(crate) fn add_rail_mechanicals(
    board: &BoardIr,
    cfg: &PanelConfig,
    dims: RailDims,
    footprints: &mut BTreeMap<String, FootprintDef>,
    placements: &mut Vec<Placement>,
) -> Result<(usize, usize), String> {
    let RailDims {
        panel_w,
        panel_h,
        has_lr,
        has_tb,
    } = dims;
    if !has_lr && !has_tb {
        return Ok((0, 0));
    }
    let clr = compute_rail_clearances(board, cfg);
    let half_rw = clr.half_rw;
    let span = if has_tb { panel_w } else { panel_h };
    let inset = cfg.rail_width_nm.max(mm(4.0));
    let max_end = if cfg.tooling_holes && cfg.fiducials {
        (span - clr.sep_th_fid * 2 - clr.min_fid_fid - clr.fid_asym) / 2
    } else if cfg.tooling_holes {
        (span - clr.min_th_th) / 2
    } else {
        (span - clr.min_fid_fid - clr.fid_asym) / 2
    };
    let end_off = if has_tb && has_lr {
        half_rw
    } else {
        inset.min(span / 5).min(max_end).max(half_rw)
    };
    let mut th_count = 0usize;
    let mut fid_count = 0usize;

    if cfg.tooling_holes {
        let th_base = format!("{PANEL_FP_PREFIX}tooling_hole");
        let fp_name = unique_fp_name(footprints, &th_base);
        let mut fp = mounting_hole(cfg.tooling_hole_drill_nm, None, None)?;
        fp.name = fp_name.clone();
        footprints.insert(fp_name.clone(), fp);
        let (x_off, y_off) = if has_tb {
            (end_off, half_rw)
        } else {
            (half_rw, end_off)
        };
        let pts = [
            Pt::new(x_off, y_off),
            Pt::new(panel_w - x_off, y_off),
            Pt::new(x_off, panel_h - y_off),
            Pt::new(panel_w - x_off, panel_h - y_off),
        ];
        for (i, pos) in pts.into_iter().enumerate() {
            placements.push(Placement {
                refdes: format!("PANEL_MH{}", i + 1),
                footprint: fp_name.clone(),
                pos,
                locked: true,
                exclude_from_bom: true,
                exclude_from_pos: true,
                ..Default::default()
            });
            th_count += 1;
        }
    }

    if cfg.fiducials {
        let fid_base = format!("{PANEL_FP_PREFIX}fiducial");
        let fp_name = unique_fp_name(footprints, &fid_base);
        let mut fp = fiducial(cfg.fiducial_pad_nm, cfg.fiducial_mask_nm)?;
        fp.name = fp_name.clone();
        footprints.insert(fp_name.clone(), fp);
        let fid_l = if cfg.tooling_holes {
            end_off + clr.sep_th_fid
        } else {
            end_off
        };
        let fid_r = span - fid_l - clr.fid_asym;
        let fid_pts = if has_tb {
            [
                Pt::new(fid_l, half_rw),
                Pt::new(fid_l, panel_h - half_rw),
                Pt::new(fid_r, half_rw),
            ]
        } else {
            [
                Pt::new(half_rw, fid_l),
                Pt::new(panel_w - half_rw, fid_l),
                Pt::new(half_rw, fid_r),
            ]
        };
        let has_bot = board.placements.iter().any(|p| p.side == Side::Bottom);
        let sides: &[Side] = if has_bot {
            &[Side::Top, Side::Bottom]
        } else {
            &[Side::Top]
        };
        let mut seq = 1usize;
        for pos in fid_pts {
            for &side in sides {
                placements.push(Placement {
                    refdes: format!("PANEL_FID{seq}"),
                    footprint: fp_name.clone(),
                    pos,
                    side,
                    locked: true,
                    exclude_from_bom: true,
                    exclude_from_pos: true,
                    ..Default::default()
                });
                seq += 1;
                fid_count += 1;
            }
        }
    }
    Ok((th_count, fid_count))
}
