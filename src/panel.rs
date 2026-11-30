use serde::{Deserialize, Serialize};

use crate::ir::{BBoxNm, BoardIr, Graphic, Nm, Pt, VSCORE_LAYER, mm};
use crate::panel_clone::{
    PanelAccum, RailDims, add_rail_mechanicals, clone_board_copy, compute_rail_clearances,
    unique_fp_name,
};
use crate::panel_tabs::{
    PanelTabGrid, add_mouse_bite_holes, board_outline_is_axis_rect, collect_all_tabs,
    mouse_bite_footprint, rect_pts, union_tabs_outline,
};

pub(crate) const PANEL_FP_PREFIX: &str = "__panel_";

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PanelMode {
    #[default]
    #[serde(rename = "vscore", alias = "v_score")]
    VScore,
    Tabs,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RailSides {
    #[default]
    TopBottom,
    LeftRight,
    All,
    None,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct PanelConfig {
    pub rows: usize,
    pub cols: usize,
    pub mode: PanelMode,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub spacing_nm: Option<Nm>,
    pub rail_width_nm: Nm,
    pub rail_sides: RailSides,
    pub tab_width_nm: Nm,
    pub tabs_per_edge: usize,
    pub mouse_bite_drill_nm: Nm,
    pub mouse_bite_pitch_nm: Nm,
    pub tooling_holes: bool,
    pub tooling_hole_drill_nm: Nm,
    pub fiducials: bool,
    pub fiducial_pad_nm: Nm,
    pub fiducial_mask_nm: Nm,
}

impl Default for PanelConfig {
    fn default() -> Self {
        Self {
            rows: 2,
            cols: 2,
            mode: PanelMode::VScore,
            spacing_nm: None,
            rail_width_nm: mm(5.0),
            rail_sides: RailSides::TopBottom,
            tab_width_nm: mm(4.0),
            tabs_per_edge: 2,
            mouse_bite_drill_nm: mm(0.5),
            mouse_bite_pitch_nm: mm(0.8),
            tooling_holes: true,
            tooling_hole_drill_nm: mm(2.0),
            fiducials: true,
            fiducial_pad_nm: mm(1.0),
            fiducial_mask_nm: mm(2.0),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PanelReport {
    pub panel_name: String,
    pub rows: usize,
    pub cols: usize,
    pub board_count: usize,
    pub mode: PanelMode,
    pub panel_width_nm: Nm,
    pub panel_height_nm: Nm,
    pub spacing_nm: Nm,
    pub vscore_lines: usize,
    pub tab_count: usize,
    pub mouse_bite_holes: usize,
    pub tooling_hole_count: usize,
    pub fiducial_count: usize,
}

struct ValidatedPanel {
    src_bb: BBoxNm,
    spacing: Nm,
    has_lr: bool,
    has_tb: bool,
    lr_off: Nm,
    tb_off: Nm,
    panel_w: Nm,
    panel_h: Nm,
    min_tab_w: Nm,
}

fn validate_panel_config(board: &BoardIr, cfg: &PanelConfig) -> Result<ValidatedPanel, String> {
    if board.outline.len() < 3 {
        return Err("panelize_board requires a board outline with at least 3 vertices".into());
    }
    let src_bb = BBoxNm::from_pts(&board.outline);
    if src_bb.width() <= 0 || src_bb.height() <= 0 {
        return Err("panelize_board requires positive board outline width and height".into());
    }
    if cfg.rows == 0 || cfg.cols == 0 {
        return Err("panel rows and cols must both be >= 1".into());
    }
    if cfg.rows.saturating_mul(cfg.cols) > 400 {
        return Err(format!(
            "panel board count {}x{} exceeds maximum of 400",
            cfg.rows, cfg.cols
        ));
    }
    if cfg.rail_width_nm < 0 {
        return Err("rail_width_nm must be >= 0".into());
    }
    let has_lr =
        cfg.rail_width_nm > 0 && matches!(cfg.rail_sides, RailSides::LeftRight | RailSides::All);
    let has_tb =
        cfg.rail_width_nm > 0 && matches!(cfg.rail_sides, RailSides::TopBottom | RailSides::All);
    let edge_clr = board.rules.edge_clearance_nm.max(mm(0.5));
    let two_edge = edge_clr
        .checked_mul(2)
        .ok_or_else(|| "edge clearance overflows i64".to_string())?;
    if has_lr || has_tb {
        if cfg.tooling_holes {
            if cfg.tooling_hole_drill_nm <= 0 {
                return Err("tooling_hole_drill_nm must be > 0".into());
            }
            let min_rw = cfg
                .tooling_hole_drill_nm
                .checked_add(two_edge)
                .ok_or_else(|| "tooling_hole_drill_nm overflows i64".to_string())?;
            if cfg.rail_width_nm < min_rw {
                return Err(format!(
                    "rail_width_nm ({}) must be >= tooling_hole_drill_nm + 2*edge_clearance ({min_rw})",
                    cfg.rail_width_nm
                ));
            }
        }
        if cfg.fiducials {
            if cfg.fiducial_pad_nm < 2
                || cfg
                    .fiducial_pad_nm
                    .checked_add(2)
                    .is_none_or(|m| cfg.fiducial_mask_nm < m)
            {
                return Err("fiducial_pad_nm >= 2 and fiducial_mask_nm >= pad + 2 required".into());
            }
            let min_rw = cfg
                .fiducial_mask_nm
                .checked_add(two_edge)
                .ok_or_else(|| "fiducial_mask_nm overflows i64".to_string())?;
            if cfg.rail_width_nm < min_rw {
                return Err(format!(
                    "rail_width_nm ({}) must be >= fiducial_mask_nm + 2*edge_clearance ({min_rw})",
                    cfg.rail_width_nm
                ));
            }
        }
    }

    let mb_edge_clr = board.rules.edge_clearance_nm.max(mm(0.35));
    let min_tab_w = cfg
        .mouse_bite_drill_nm
        .checked_add(mb_edge_clr.saturating_mul(2))
        .ok_or_else(|| "mouse_bite_drill_nm overflows i64".to_string())?;
    let spacing = match cfg.mode {
        PanelMode::VScore => {
            let s = cfg.spacing_nm.unwrap_or(0);
            if s != 0 {
                return Err("V-score panelization requires spacing_nm = 0 (use tabs mode for routed spacing)".into());
            }
            if !board_outline_is_axis_rect(&board.outline, src_bb) {
                return Err("V-score mode requires a rectangular axis-aligned outline; use tabs mode for non-rectangular boards".into());
            }
            0
        }
        PanelMode::Tabs => {
            let s = cfg.spacing_nm.unwrap_or(mm(2.0));
            if s < mm(1.0) {
                return Err("tabs mode requires spacing_nm >= 1.0mm".into());
            }
            if cfg.tabs_per_edge == 0 {
                return Err("tabs mode requires tabs_per_edge >= 1".into());
            }
            if cfg.tab_width_nm < mm(1.5) {
                return Err("tabs mode requires tab_width_nm >= 1.5mm".into());
            }
            if cfg.mouse_bite_drill_nm < mm(0.2)
                || cfg.mouse_bite_pitch_nm <= cfg.mouse_bite_drill_nm
            {
                return Err("mouse_bite_drill_nm >= 0.2mm and pitch > drill required".into());
            }
            let min_spacing = cfg
                .mouse_bite_drill_nm
                .checked_add(100_000)
                .ok_or_else(|| "mouse_bite_drill_nm overflows i64".to_string())?;
            if s < min_spacing {
                return Err(format!(
                    "tabs mode requires spacing_nm ({s}) >= mouse_bite_drill_nm + 0.1mm ({min_spacing})"
                ));
            }
            if cfg.tab_width_nm < min_tab_w {
                return Err(format!(
                    "tab_width_nm ({}) must be >= mouse_bite_drill_nm + 2*edge_clearance ({min_tab_w})",
                    cfg.tab_width_nm
                ));
            }
            s
        }
    };

    let rail_gap = if cfg.mode == PanelMode::Tabs {
        spacing
    } else {
        0
    };
    let lr_off = if has_lr {
        cfg.rail_width_nm
            .checked_add(rail_gap)
            .ok_or_else(|| "panel width overflows i64".to_string())?
    } else {
        0
    };
    let tb_off = if has_tb {
        cfg.rail_width_nm
            .checked_add(rail_gap)
            .ok_or_else(|| "panel height overflows i64".to_string())?
    } else {
        0
    };
    let cols_nm = Nm::try_from(cfg.cols).map_err(|_| "panel cols overflows i64".to_string())?;
    let rows_nm = Nm::try_from(cfg.rows).map_err(|_| "panel rows overflows i64".to_string())?;
    let panel_w = cols_nm
        .checked_mul(src_bb.width())
        .and_then(|v| {
            (cols_nm - 1)
                .checked_mul(spacing)
                .and_then(|g| v.checked_add(g))
        })
        .and_then(|v| lr_off.checked_mul(2).and_then(|o| v.checked_add(o)))
        .ok_or_else(|| "panel width overflows i64".to_string())?;
    let panel_h = rows_nm
        .checked_mul(src_bb.height())
        .and_then(|v| {
            (rows_nm - 1)
                .checked_mul(spacing)
                .and_then(|g| v.checked_add(g))
        })
        .and_then(|v| tb_off.checked_mul(2).and_then(|o| v.checked_add(o)))
        .ok_or_else(|| "panel height overflows i64".to_string())?;

    if (has_tb || has_lr) && (cfg.tooling_holes || cfg.fiducials) {
        let clr = compute_rail_clearances(board, cfg);
        let (rail_span, cross_span) = if has_tb {
            (panel_w, panel_h)
        } else {
            (panel_h, panel_w)
        };
        if rail_span < clr.min_rail_span {
            return Err(format!(
                "panel rail span ({rail_span} nm) is too short for tooling holes/fiducials (requires >= {} nm)",
                clr.min_rail_span
            ));
        }
        if cross_span < clr.min_cross_span {
            return Err(format!(
                "panel opposing-rail span ({cross_span} nm) is too narrow for tooling holes/fiducials (requires >= {} nm)",
                clr.min_cross_span
            ));
        }
    }

    Ok(ValidatedPanel {
        src_bb,
        spacing,
        has_lr,
        has_tb,
        lr_off,
        tb_off,
        panel_w,
        panel_h,
        min_tab_w,
    })
}

/// Tiles `board` into a manufacturing panel with V-score or mouse-bite tab routing and rails.
pub fn panelize_board(
    board: &BoardIr,
    cfg: &PanelConfig,
) -> Result<(BoardIr, PanelReport), String> {
    let v = validate_panel_config(board, cfg)?;
    let (w, h) = (v.src_bb.width(), v.src_bb.height());
    let (spacing, has_lr, has_tb, lr_off, tb_off, panel_w, panel_h) = (
        v.spacing, v.has_lr, v.has_tb, v.lr_off, v.tb_off, v.panel_w, v.panel_h,
    );

    let mut footprints = board.footprints.clone();
    let mut acc = PanelAccum {
        sub_outers: Vec::with_capacity(cfg.rows * cfg.cols),
        ..Default::default()
    };

    for r in 0..cfg.rows {
        for c in 0..cfg.cols {
            let idx = r * cfg.cols + c + 1;
            let dx = lr_off + c as Nm * (w + spacing) - v.src_bb.min_x;
            let dy = tb_off + r as Nm * (h + spacing) - v.src_bb.min_y;
            clone_board_copy(board, idx, dx, dy, &mut acc);
        }
    }
    for r in &board.constraints.impedance {
        if r.nets.is_empty() && r.net_class.is_some() {
            acc.constraints.impedance.push(r.clone());
        }
    }

    let mut vscore_lines = 0usize;
    let mut tab_count = 0usize;
    let mut mouse_bite_holes = 0usize;
    let (outline, cutouts) = match cfg.mode {
        PanelMode::VScore => {
            for c in 0..=cfg.cols {
                let x = lr_off + c as Nm * w;
                if x > 0 && x < panel_w {
                    acc.graphics.push(Graphic::Line {
                        layer: VSCORE_LAYER.into(),
                        a: Pt::new(x, 0),
                        b: Pt::new(x, panel_h),
                        width: 100_000,
                    });
                    vscore_lines += 1;
                }
            }
            for r in 0..=cfg.rows {
                let y = tb_off + r as Nm * h;
                if y > 0 && y < panel_h {
                    acc.graphics.push(Graphic::Line {
                        layer: VSCORE_LAYER.into(),
                        a: Pt::new(0, y),
                        b: Pt::new(panel_w, y),
                        width: 100_000,
                    });
                    vscore_lines += 1;
                }
            }
            (rect_pts(0, 0, panel_w, panel_h), acc.sub_cutouts)
        }
        PanelMode::Tabs => {
            let mut rails = Vec::new();
            let rw = cfg.rail_width_nm;
            let left_rail = has_lr.then(|| rect_pts(0, 0, rw, panel_h));
            let right_rail = has_lr.then(|| rect_pts(panel_w - rw, 0, panel_w, panel_h));
            let bot_rail = has_tb.then(|| rect_pts(0, 0, panel_w, rw));
            let top_rail = has_tb.then(|| rect_pts(0, panel_h - rw, panel_w, panel_h));
            rails.extend(left_rail.iter().cloned());
            rails.extend(right_rail.iter().cloned());
            rails.extend(bot_rail.iter().cloned());
            rails.extend(top_rail.iter().cloned());

            let tabs = collect_all_tabs(
                &PanelTabGrid {
                    rows: cfg.rows,
                    cols: cfg.cols,
                    w,
                    h,
                    spacing,
                    lr_off,
                    tb_off,
                    panel_w,
                    panel_h,
                    rail_w: rw,
                    tabs_per_edge: cfg.tabs_per_edge,
                    tab_width_nm: cfg.tab_width_nm,
                    min_tab_w: v.min_tab_w,
                    left_rail: left_rail.as_deref(),
                    right_rail: right_rail.as_deref(),
                    bot_rail: bot_rail.as_deref(),
                    top_rail: top_rail.as_deref(),
                },
                &acc.sub_outers,
            );
            tab_count = tabs.len();
            let mb_base = format!("{PANEL_FP_PREFIX}mouse_bite");
            let mb_name = unique_fp_name(&footprints, &mb_base);
            if !tabs.is_empty() {
                footprints.insert(
                    mb_name.clone(),
                    mouse_bite_footprint(&mb_name, cfg.mouse_bite_drill_nm),
                );
                mouse_bite_holes = add_mouse_bite_holes(
                    board,
                    &tabs,
                    cfg.mouse_bite_drill_nm,
                    cfg.mouse_bite_pitch_nm,
                    &mb_name,
                    &mut acc.placements,
                );
            }
            union_tabs_outline(&mut acc.sub_outers, &mut acc.sub_cutouts, &rails, &tabs)?
        }
    };

    let (tooling_hole_count, fiducial_count) = add_rail_mechanicals(
        board,
        cfg,
        RailDims {
            panel_w,
            panel_h,
            has_lr,
            has_tb,
        },
        &mut footprints,
        &mut acc.placements,
    )?;

    let panel_name = format!("{}_panel_{}x{}", board.name, cfg.rows, cfg.cols);
    let panel = BoardIr {
        name: panel_name.clone(),
        title: board.title.clone(),
        revision: board.revision.clone(),
        outline,
        cutouts,
        layers: board.layers.clone(),
        footprints,
        placements: acc.placements,
        keepouts: acc.keepouts,
        pours: acc.pours,
        filled_pours: acc.filled_pours,
        tracks: acc.tracks,
        vias: acc.vias,
        via_stitching: acc.via_stitching,
        teardrops: board.teardrops.clone(),
        filled_teardrops: acc.filled_teardrops,
        net_classes: board.net_classes.clone(),
        nets: acc.nets,
        rules: board.rules.clone(),
        constraints: acc.constraints,
        graphics: acc.graphics,
        stackup: board.stackup.clone(),
        fab: board.fab.clone(),
    };
    let report = PanelReport {
        panel_name,
        rows: cfg.rows,
        cols: cfg.cols,
        board_count: cfg.rows * cfg.cols,
        mode: cfg.mode,
        panel_width_nm: panel_w,
        panel_height_nm: panel_h,
        spacing_nm: spacing,
        vscore_lines,
        tab_count,
        mouse_bite_holes,
        tooling_hole_count,
        fiducial_count,
    };
    Ok((panel, report))
}
