use clipper2_rust::{FillRule, Paths64, difference_64, intersect_64, union_64};

use crate::geom::{ensure_ccw, polygon_signed_area_2, polys_to_paths64, pts_to_path64};
use crate::ir::{BBoxNm, BoardIr, FootprintDef, Nm, PadDef, PadKind, PadShape, Placement, Pt, mm};
use crate::shapes::rect_poly;
use crate::zone_scene::paths_to_pour_polys;

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum TabSide {
    BothBoards,
    BoardAtStart,
    BoardAtEnd,
}

#[derive(Clone, Copy)]
pub(crate) struct TabBridge {
    pub(crate) horizontal: bool,
    pub(crate) span_start: Nm,
    pub(crate) span_end: Nm,
    pub(crate) center: Nm,
    pub(crate) width: Nm,
    pub(crate) side: TabSide,
}

pub(crate) struct TabEdgeSpec<'a> {
    pub(crate) poly_a: &'a [Pt],
    pub(crate) poly_b: &'a [Pt],
    pub(crate) horizontal: bool,
    pub(crate) gap_start: Nm,
    pub(crate) gap_end: Nm,
    pub(crate) ortho_min: Nm,
    pub(crate) ortho_max: Nm,
    pub(crate) tabs_per_edge: usize,
    pub(crate) tab_width_nm: Nm,
    pub(crate) min_tab_width_nm: Nm,
    pub(crate) side: TabSide,
}

pub(crate) fn rect_pts(x0: Nm, y0: Nm, x1: Nm, y1: Nm) -> Vec<Pt> {
    vec![
        Pt::new(x0, y0),
        Pt::new(x1, y0),
        Pt::new(x1, y1),
        Pt::new(x0, y1),
    ]
}

fn merge_intervals(mut ivs: Vec<(Nm, Nm)>) -> Vec<(Nm, Nm)> {
    if ivs.is_empty() {
        return ivs;
    }
    ivs.sort_unstable();
    let mut out = vec![ivs[0]];
    for (a, b) in ivs.into_iter().skip(1) {
        let last = out.last_mut().unwrap();
        if a <= last.1 + 1_000 {
            last.1 = last.1.max(b);
        } else {
            out.push((a, b));
        }
    }
    out
}

fn intersect_intervals(a: &[(Nm, Nm)], b: &[(Nm, Nm)]) -> Vec<(Nm, Nm)> {
    let mut out = Vec::new();
    for &(a0, a1) in a {
        for &(b0, b1) in b {
            let lo = a0.max(b0);
            let hi = a1.min(b1);
            if hi > lo {
                out.push((lo, hi));
            }
        }
    }
    merge_intervals(out)
}

fn strip_intervals(poly: &[Pt], strip: &[Pt], horizontal_gap: bool) -> Vec<(Nm, Nm)> {
    let p_in = vec![pts_to_path64(poly)];
    let s_in = vec![pts_to_path64(strip)];
    let inter = intersect_64(&p_in, &s_in, FillRule::NonZero);
    let mut ivs = Vec::new();
    for path in &inter {
        if path.len() < 3 {
            continue;
        }
        let mut lo = Nm::MAX;
        let mut hi = Nm::MIN;
        for pt in path {
            let v = if horizontal_gap { pt.y } else { pt.x };
            lo = lo.min(v);
            hi = hi.max(v);
        }
        if hi > lo {
            ivs.push((lo, hi));
        }
    }
    merge_intervals(ivs)
}

fn distribute_tab_centers(
    shared: &[(Nm, Nm)],
    desired_tabs: usize,
    tab_width_nm: Nm,
    min_tab_width_nm: Nm,
) -> Vec<(Nm, Nm)> {
    let eligible: Vec<(Nm, Nm)> = shared
        .iter()
        .copied()
        .filter(|&(a, b)| b - a >= min_tab_width_nm)
        .collect();
    if eligible.is_empty() || desired_tabs == 0 {
        return Vec::new();
    }
    let total_len: i128 = eligible.iter().map(|&(a, b)| (b - a) as i128).sum();
    let mut counts = vec![0usize; eligible.len()];
    let mut placed = 0usize;
    for (idx, &(a, b)) in eligible.iter().enumerate() {
        let share = (((b - a) as i128 * desired_tabs as i128) / total_len) as usize;
        let cap = ((b - a) / min_tab_width_nm).max(1) as usize;
        counts[idx] = share.min(cap);
        placed += counts[idx];
    }
    while placed < desired_tabs {
        let best = (0..eligible.len())
            .filter(|&i| {
                let (a, b) = eligible[i];
                let max_c = ((b - a) / min_tab_width_nm).max(1) as usize;
                counts[i] < max_c
            })
            .max_by_key(|&i| {
                let (a, b) = eligible[i];
                (b - a) / (counts[i] as Nm + 1)
            });
        let Some(i) = best else { break };
        counts[i] += 1;
        placed += 1;
    }

    let mut tabs = Vec::new();
    for (idx, &(a, b)) in eligible.iter().enumerate() {
        let n = counts[idx];
        if n == 0 {
            continue;
        }
        let span = b - a;
        let eff_w = tab_width_nm.min(span);
        if n == 1 {
            tabs.push(((a + b) / 2, eff_w));
            continue;
        }
        let step = span / (n as Nm + 1);
        if step >= eff_w + mm(0.4) {
            for k in 0..n {
                tabs.push((a + (k as Nm + 1) * step, eff_w));
            }
        } else {
            let max_fit = ((span + mm(0.4)) / (eff_w + mm(0.4))).max(1) as usize;
            let k_n = n.min(max_fit);
            if k_n == 1 {
                tabs.push(((a + b) / 2, eff_w));
            } else {
                let c0 = a + eff_w / 2;
                let c1 = b - eff_w / 2;
                let d = (c1 - c0) / (k_n as Nm - 1);
                for k in 0..k_n {
                    tabs.push((c0 + k as Nm * d, eff_w));
                }
            }
        }
    }
    tabs
}

pub(crate) fn collect_edge_tabs(spec: TabEdgeSpec<'_>, out: &mut Vec<TabBridge>) {
    let probe = 20_000;
    let (strip_a, strip_b) = if spec.horizontal {
        (
            rect_pts(
                spec.gap_start - probe,
                spec.ortho_min,
                spec.gap_start,
                spec.ortho_max,
            ),
            rect_pts(
                spec.gap_end,
                spec.ortho_min,
                spec.gap_end + probe,
                spec.ortho_max,
            ),
        )
    } else {
        (
            rect_pts(
                spec.ortho_min,
                spec.gap_start - probe,
                spec.ortho_max,
                spec.gap_start,
            ),
            rect_pts(
                spec.ortho_min,
                spec.gap_end,
                spec.ortho_max,
                spec.gap_end + probe,
            ),
        )
    };
    let iv_a = strip_intervals(spec.poly_a, &strip_a, spec.horizontal);
    let iv_b = strip_intervals(spec.poly_b, &strip_b, spec.horizontal);
    let shared = intersect_intervals(&iv_a, &iv_b);
    for (center, width) in distribute_tab_centers(
        &shared,
        spec.tabs_per_edge,
        spec.tab_width_nm,
        spec.min_tab_width_nm,
    ) {
        out.push(TabBridge {
            horizontal: spec.horizontal,
            span_start: spec.gap_start,
            span_end: spec.gap_end,
            center,
            width,
            side: spec.side,
        });
    }
}

pub(crate) struct PanelTabGrid<'a> {
    pub(crate) rows: usize,
    pub(crate) cols: usize,
    pub(crate) w: Nm,
    pub(crate) h: Nm,
    pub(crate) spacing: Nm,
    pub(crate) lr_off: Nm,
    pub(crate) tb_off: Nm,
    pub(crate) panel_w: Nm,
    pub(crate) panel_h: Nm,
    pub(crate) rail_w: Nm,
    pub(crate) tabs_per_edge: usize,
    pub(crate) tab_width_nm: Nm,
    pub(crate) min_tab_w: Nm,
    pub(crate) left_rail: Option<&'a [Pt]>,
    pub(crate) right_rail: Option<&'a [Pt]>,
    pub(crate) bot_rail: Option<&'a [Pt]>,
    pub(crate) top_rail: Option<&'a [Pt]>,
}

pub(crate) fn collect_all_tabs(g: &PanelTabGrid<'_>, sub_outers: &[Vec<Pt>]) -> Vec<TabBridge> {
    let mut tabs = Vec::new();
    let make = |poly_a, poly_b, horizontal, gap_start, gap_end, o_min, o_max, side| TabEdgeSpec {
        poly_a,
        poly_b,
        horizontal,
        gap_start,
        gap_end,
        ortho_min: o_min,
        ortho_max: o_max,
        tabs_per_edge: g.tabs_per_edge,
        tab_width_nm: g.tab_width_nm,
        min_tab_width_nm: g.min_tab_w,
        side,
    };
    for r in 0..g.rows {
        let y0 = g.tb_off + r as Nm * (g.h + g.spacing);
        let y1 = y0 + g.h;
        for c in 0..g.cols {
            let x0 = g.lr_off + c as Nm * (g.w + g.spacing);
            let x1 = x0 + g.w;
            let idx = r * g.cols + c;
            if c + 1 < g.cols {
                collect_edge_tabs(
                    make(
                        &sub_outers[idx],
                        &sub_outers[idx + 1],
                        true,
                        x1,
                        x1 + g.spacing,
                        y0,
                        y1,
                        TabSide::BothBoards,
                    ),
                    &mut tabs,
                );
            }
            if r + 1 < g.rows {
                collect_edge_tabs(
                    make(
                        &sub_outers[idx],
                        &sub_outers[idx + g.cols],
                        false,
                        y1,
                        y1 + g.spacing,
                        x0,
                        x1,
                        TabSide::BothBoards,
                    ),
                    &mut tabs,
                );
            }
            if c == 0
                && let Some(lr) = g.left_rail
            {
                collect_edge_tabs(
                    make(
                        lr,
                        &sub_outers[idx],
                        true,
                        g.rail_w,
                        x0,
                        y0,
                        y1,
                        TabSide::BoardAtEnd,
                    ),
                    &mut tabs,
                );
            }
            if c + 1 == g.cols
                && let Some(rr) = g.right_rail
            {
                collect_edge_tabs(
                    make(
                        &sub_outers[idx],
                        rr,
                        true,
                        x1,
                        g.panel_w - g.rail_w,
                        y0,
                        y1,
                        TabSide::BoardAtStart,
                    ),
                    &mut tabs,
                );
            }
            if r == 0
                && let Some(br) = g.bot_rail
            {
                collect_edge_tabs(
                    make(
                        br,
                        &sub_outers[idx],
                        false,
                        g.rail_w,
                        y0,
                        x0,
                        x1,
                        TabSide::BoardAtEnd,
                    ),
                    &mut tabs,
                );
            }
            if r + 1 == g.rows
                && let Some(tr) = g.top_rail
            {
                collect_edge_tabs(
                    make(
                        &sub_outers[idx],
                        tr,
                        false,
                        y1,
                        g.panel_h - g.rail_w,
                        x0,
                        x1,
                        TabSide::BoardAtStart,
                    ),
                    &mut tabs,
                );
            }
        }
    }
    tabs
}

pub(crate) fn union_tabs_outline(
    sub_outers: &mut [Vec<Pt>],
    sub_cutouts: &mut [Vec<Pt>],
    rails: &[Vec<Pt>],
    tabs: &[TabBridge],
) -> Result<(Vec<Pt>, Vec<Vec<Pt>>), String> {
    let overlap = 100_000;
    let mut subjects: Paths64 = Vec::with_capacity(sub_outers.len() + rails.len() + tabs.len());
    for poly in sub_outers.iter_mut() {
        ensure_ccw(poly);
        subjects.push(pts_to_path64(poly));
    }
    for cut in sub_cutouts.iter_mut() {
        ensure_ccw(cut);
    }
    for rail in rails {
        subjects.push(pts_to_path64(rail));
    }
    for t in tabs {
        let hw = t.width / 2;
        let rect = if t.horizontal {
            rect_pts(
                t.span_start - overlap,
                t.center - hw,
                t.span_end + overlap,
                t.center + hw,
            )
        } else {
            rect_pts(
                t.center - hw,
                t.span_start - overlap,
                t.center + hw,
                t.span_end + overlap,
            )
        };
        subjects.push(pts_to_path64(&rect));
    }
    let empty = Paths64::new();
    let unioned = union_64(&subjects, &empty, FillRule::NonZero);
    let final_paths = if sub_cutouts.is_empty() {
        unioned
    } else {
        let cuts = polys_to_paths64(sub_cutouts);
        difference_64(&unioned, &cuts, FillRule::NonZero)
    };
    let polys = paths_to_pour_polys(&final_paths);
    if polys.len() != 1 {
        return Err(format!(
            "panel tabs boolean produced {} disconnected outer contour(s); check spacing/tab settings",
            polys.len()
        ));
    }
    let poly = polys.into_iter().next().unwrap();
    Ok((poly.outer, poly.holes))
}

pub(crate) fn mouse_bite_footprint(name: &str, drill_nm: Nm) -> FootprintDef {
    FootprintDef {
        name: name.into(),
        pads: vec![PadDef {
            name: String::new(),
            kind: PadKind::Npth,
            shape: PadShape::Circle { diameter: drill_nm },
            pos: Pt::new(0, 0),
            rot_deg: 0.0,
            drill_nm: Some(drill_nm),
            drill_size_nm: None,
            layers: vec!["*.Mask".into()],
            mask_margin_nm: Some(0),
            paste_margin_nm: None,
        }],
        courtyard: rect_poly(2_000, 2_000),
        graphics: Vec::new(),
        keepouts: Vec::new(),
        models: Vec::new(),
        height_nm: Some(0),
        cpl_offset_nm: None,
        via_at_smd: None,
        pin_types: Default::default(),
        pin_labels: Default::default(),
    }
}

pub(crate) fn add_mouse_bite_holes(
    board: &BoardIr,
    tabs: &[TabBridge],
    drill_nm: Nm,
    pitch_nm: Nm,
    fp_name: &str,
    placements: &mut Vec<Placement>,
) -> usize {
    let edge_clr = board.rules.edge_clearance_nm.max(mm(0.35));
    let hole_r = drill_nm / 2;
    let side_inset = hole_r + edge_clr;
    let eff_pitch = pitch_nm.max(drill_nm + board.rules.hole_to_hole_nm);
    let mut count = 0usize;
    let mut seq = 1usize;

    for t in tabs {
        let usable = t.width - 2 * side_inset;
        if usable < 0 {
            continue;
        }
        let n_holes = if usable == 0 {
            1
        } else {
            (usable / eff_pitch) as usize + 1
        };
        let span = (n_holes.saturating_sub(1) as Nm) * eff_pitch;
        let spacing = t.span_end - t.span_start;
        let dx = hole_r + 50_000;
        let min_pos = t.span_start + dx;
        let max_pos = t.span_end - dx;
        let (rows, n_rows) = match t.side {
            TabSide::BoardAtStart => ([(t.span_start + dx).clamp(min_pos, max_pos), 0], 1),
            TabSide::BoardAtEnd => ([(t.span_end - dx).clamp(min_pos, max_pos), 0], 1),
            TabSide::BothBoards => {
                if spacing - 2 * dx - drill_nm >= board.rules.hole_to_hole_nm {
                    ([t.span_start + dx, t.span_end - dx], 2)
                } else {
                    ([(t.span_start + t.span_end) / 2, 0], 1)
                }
            }
        };

        for &row_coord in &rows[..n_rows] {
            for k in 0..n_holes {
                let ortho = t.center - span / 2 + k as Nm * eff_pitch;
                let pos = if t.horizontal {
                    Pt::new(row_coord, ortho)
                } else {
                    Pt::new(ortho, row_coord)
                };
                placements.push(Placement {
                    refdes: format!("PANEL_MB{seq}"),
                    footprint: fp_name.into(),
                    pos,
                    locked: true,
                    exclude_from_bom: true,
                    exclude_from_pos: true,
                    ..Default::default()
                });
                seq += 1;
                count += 1;
            }
        }
    }
    count
}

pub(crate) fn board_outline_is_axis_rect(outline: &[Pt], bb: BBoxNm) -> bool {
    let pts = if outline.len() > 1 && outline.first() == outline.last() {
        &outline[..outline.len() - 1]
    } else {
        outline
    };
    if pts.len() < 4 || bb.width() <= 0 || bb.height() <= 0 {
        return false;
    }
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        let on_boundary =
            (a.x == bb.min_x || a.x == bb.max_x || a.y == bb.min_y || a.y == bb.max_y)
                && bb.contains_pt(a);
        if !on_boundary || (a.x != b.x && a.y != b.y) {
            return false;
        }
    }
    let expected = 2i128
        .saturating_mul(bb.width() as i128)
        .saturating_mul(bb.height() as i128);
    polygon_signed_area_2(pts).abs() == expected
}
