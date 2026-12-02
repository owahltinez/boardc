use std::f64::consts::PI;

use crate::geom::polygon_signed_area_2;
use crate::ir::{BoardIr, INNER_COPPER_THICKNESS_NM, LayerKind, Nm, OUTER_COPPER_THICKNESS_NM};

const MIL_NM: f64 = 25_400.0;
const OZ_NM: f64 = 35_000.0;
const K_UNIV: f64 = 0.0385;
const B_TEMP: f64 = 0.44;
const C_AREA: f64 = 0.725;
pub const MAX_ELECTRICAL_NM: Nm = 1_000_000_000_000;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TraceThermalContext {
    pub copper_thickness_nm: Nm,
    pub board_thickness_nm: Nm,
    pub plane_dist_nm: Option<Nm>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ConductorSurface {
    Internal,
    ExternalCoated,
    ExternalUncoated,
}

pub(crate) fn is_outer_layer(cu_layers: &[String], layer: &str) -> bool {
    cu_layers.iter().position(|l| l == layer).map_or_else(
        || layer == "F.Cu" || layer == "B.Cu",
        |i| i == 0 || i + 1 == cu_layers.len(),
    )
}

fn layer_is_thermal_plane(board: &BoardIr, layer: &str, idx: usize, board_area_2: i128) -> bool {
    if board
        .layers
        .get(idx)
        .is_some_and(|l| l.kind == LayerKind::Plane)
    {
        return true;
    }
    if board_area_2 <= 0 {
        return false;
    }
    let mut has_filled = false;
    let mut filled_area_2: i128 = 0;
    for fp in &board.filled_pours {
        if fp.layer == layer {
            has_filled = true;
            for poly in &fp.polys {
                if poly.outer.len() >= 3 {
                    filled_area_2 += polygon_signed_area_2(&poly.outer).abs();
                }
                for hole in &poly.holes {
                    if hole.len() >= 3 {
                        filled_area_2 -= polygon_signed_area_2(hole).abs();
                    }
                }
            }
        }
    }
    let total_area_2 = if has_filled {
        filled_area_2.max(0)
    } else {
        board
            .pours
            .iter()
            .filter(|p| p.layer == layer && p.outline.len() >= 3)
            .map(|p| polygon_signed_area_2(&p.outline).abs())
            .sum()
    };
    total_area_2 * 2 >= board_area_2
}

/// Resolves stackup copper thickness, board thickness, and nearest thermal plane distance for `layer`.
pub fn resolve_thermal_context(board: &BoardIr, layer: &str) -> TraceThermalContext {
    let (cu, diel_nm) = board.resolved_stackup_thicknesses();
    let layer_idx = cu.iter().position(|(name, _)| *name == layer);
    let is_external = layer_idx.map_or_else(
        || layer == "F.Cu" || layer == "B.Cu",
        |i| i == 0 || i + 1 == cu.len(),
    );
    let copper_thickness_nm = layer_idx.map_or(
        if is_external {
            OUTER_COPPER_THICKNESS_NM
        } else {
            INNER_COPPER_THICKNESS_NM
        },
        |i| cu[i].1,
    );
    let board_thickness_nm = board.effective_board_thickness_nm();
    let board_area_2 = if board.outline.len() >= 3 {
        polygon_signed_area_2(&board.outline).abs()
    } else {
        0
    };
    let plane_dist_nm = layer_idx.and_then(|i| {
        let mut best: Option<Nm> = None;
        for (j, (other_name, _)) in cu.iter().enumerate() {
            if j == i || !layer_is_thermal_plane(board, other_name, j, board_area_2) {
                continue;
            }
            let (a, b) = (i.min(j), i.max(j));
            let diel_sum: Nm = diel_nm[a..b].iter().sum();
            let inter_cu: Nm = cu[(a + 1)..b].iter().map(|(_, t)| *t).sum();
            let dist = diel_sum + inter_cu;
            best = Some(best.map_or(dist, |cur| cur.min(dist)));
        }
        best
    });
    TraceThermalContext {
        copper_thickness_nm,
        board_thickness_nm,
        plane_dist_nm,
    }
}

fn ipc2152_area_modifier(ctx: &TraceThermalContext) -> f64 {
    let board_mm = (ctx.board_thickness_nm as f64 / 1e6).clamp(0.4, 6.4);
    let cu_oz = (ctx.copper_thickness_nm as f64 / OZ_NM).clamp(0.25, 6.0);
    let m_board = (1.778 / board_mm).powf(0.50);
    let m_cu = (cu_oz / 3.0).powf(0.20);
    let m_plane = match ctx.plane_dist_nm {
        Some(d_nm) => {
            let d_mm = (d_nm.max(0) as f64) / 1e6;
            0.65 + 0.35 * (d_mm / (d_mm + 1.4))
        }
        None => 1.0,
    };
    m_board * m_cu * m_plane
}

fn ipc2152_current_ma(area_mil2: f64, temp_rise_c: f64) -> f64 {
    1000.0 * K_UNIV * temp_rise_c.powf(B_TEMP) * area_mil2.powf(C_AREA)
}

/// Computes minimum IPC-2152 trace width in nanometers for `current_ma` and `temp_rise_c`.
pub fn ipc2152_min_trace_width_nm(
    ctx: &TraceThermalContext,
    current_ma: f64,
    temp_rise_c: f64,
) -> Nm {
    if !current_ma.is_finite()
        || current_ma <= 0.0
        || !temp_rise_c.is_finite()
        || temp_rise_c <= 0.0
        || ctx.copper_thickness_nm <= 0
    {
        return 0;
    }
    let i_a = current_ma / 1000.0;
    let a_unadj = (i_a / (K_UNIV * temp_rise_c.powf(B_TEMP))).powf(1.0 / C_AREA);
    let a_req = a_unadj * ipc2152_area_modifier(ctx);
    let t_mil = ctx.copper_thickness_nm as f64 / MIL_NM;
    let nm = (a_req / t_mil) * MIL_NM;
    if !nm.is_finite() || nm >= MAX_ELECTRICAL_NM as f64 {
        return MAX_ELECTRICAL_NM;
    }
    (nm.ceil().max(1.0) as Nm).min(MAX_ELECTRICAL_NM)
}

/// Computes maximum IPC-2152 current capacity in milliamps for `width_nm` and `temp_rise_c`.
pub fn ipc2152_trace_max_current_ma(
    ctx: &TraceThermalContext,
    width_nm: Nm,
    temp_rise_c: f64,
) -> f64 {
    if width_nm <= 0
        || ctx.copper_thickness_nm <= 0
        || !temp_rise_c.is_finite()
        || temp_rise_c <= 0.0
    {
        return 0.0;
    }
    let w_mil = width_nm as f64 / MIL_NM;
    let t_mil = ctx.copper_thickness_nm as f64 / MIL_NM;
    ipc2152_current_ma((w_mil * t_mil) / ipc2152_area_modifier(ctx), temp_rise_c)
}

/// Computes maximum IPC-2152 barrel current capacity in milliamps for circular or slotted drills.
pub fn ipc2152_barrel_max_current_ma(
    drill_size_nm: [Nm; 2],
    plating_nm: Nm,
    temp_rise_c: f64,
) -> f64 {
    let [w, h] = drill_size_nm;
    if w <= 0 || h <= 0 || plating_nm <= 0 || !temp_rise_c.is_finite() || temp_rise_c <= 0.0 {
        return 0.0;
    }
    let lo = w.min(h) as f64;
    let hi = w.max(h) as f64;
    let perimeter_nm = PI * lo + 2.0 * (hi - lo);
    let a_mil2 = (perimeter_nm / MIL_NM) * (plating_nm as f64 / MIL_NM);
    ipc2152_current_ma(a_mil2, temp_rise_c)
}

/// Computes maximum IPC-2152 circular via barrel current capacity in milliamps.
pub fn ipc2152_via_max_current_ma(drill_nm: Nm, plating_nm: Nm, temp_rise_c: f64) -> f64 {
    ipc2152_barrel_max_current_ma([drill_nm, drill_nm], plating_nm, temp_rise_c)
}

/// Computes IPC-2221B Table 6-1 minimum conductor clearance/creepage in nanometers.
pub fn ipc2221_min_clearance_nm(delta_v: f64, surface: ConductorSurface) -> Nm {
    if delta_v.is_nan() || delta_v <= 0.0 {
        return 0;
    }
    if !delta_v.is_finite() {
        return MAX_ELECTRICAL_NM;
    }
    let (rows, slope): (&[(f64, Nm); 4], f64) = match surface {
        ConductorSurface::Internal => (
            &[
                (30.0, 50_000),
                (100.0, 100_000),
                (300.0, 200_000),
                (500.0, 250_000),
            ],
            2_500.0,
        ),
        ConductorSurface::ExternalCoated => (
            &[
                (30.0, 50_000),
                (100.0, 130_000),
                (300.0, 400_000),
                (500.0, 800_000),
            ],
            3_050.0,
        ),
        ConductorSurface::ExternalUncoated => (
            &[
                (30.0, 100_000),
                (150.0, 600_000),
                (300.0, 1_250_000),
                (500.0, 2_500_000),
            ],
            5_000.0,
        ),
    };
    for &(v_max, clr) in rows {
        if delta_v <= v_max {
            return clr;
        }
    }
    let base = rows[3].1;
    let extra = ((delta_v - 500.0) * slope)
        .ceil()
        .min(MAX_ELECTRICAL_NM as f64) as Nm;
    base.saturating_add(extra).min(MAX_ELECTRICAL_NM)
}

pub(crate) fn compute_net_voltage_deltas(
    board: &BoardIr,
    net_names: &[String],
    has_nonet_copper: bool,
) -> Vec<f64> {
    if !board.has_voltage_rules() {
        return Vec::new();
    }
    let ranges: Vec<Option<(f64, f64)>> = net_names
        .iter()
        .map(|n| board.net_voltage_range_v(n))
        .collect();
    if !ranges.iter().any(Option::is_some) {
        return Vec::new();
    }
    let mut deltas = vec![0.0_f64; net_names.len()];
    let peaks: Vec<f64> = ranges
        .iter()
        .map(|r| r.map_or(0.0, |(lo, hi)| lo.abs().max(hi.abs())))
        .collect();
    for i in 0..net_names.len() {
        let Some((a_lo, a_hi)) = ranges[i] else {
            continue;
        };
        if has_nonet_copper {
            deltas[i] = deltas[i].max(peaks[i]);
        }
        for j in 0..net_names.len() {
            if i != j && (j > i || ranges[j].is_none()) {
                let (b_lo, b_hi) = ranges[j].unwrap_or((0.0, 0.0));
                let dv = (a_hi - b_lo).abs().max((b_hi - a_lo).abs());
                if dv > 0.0 {
                    if peaks[i] >= peaks[j] {
                        deltas[i] = deltas[i].max(dv);
                    }
                    if peaks[j] >= peaks[i] {
                        deltas[j] = deltas[j].max(dv);
                    }
                }
            }
        }
    }
    deltas
}

pub(crate) fn net_min_current_width_nm(
    board: &BoardIr,
    net: &str,
    routable_ctxs: impl Iterator<Item = TraceThermalContext>,
) -> Nm {
    let Some(req_ma) = board.net_max_current_ma(net) else {
        return 0;
    };
    let dt = board.net_max_temp_rise_c(net);
    routable_ctxs
        .map(|ctx| ipc2152_min_trace_width_nm(&ctx, req_ma, dt))
        .max()
        .unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ir::{
        DEFAULT_TEMP_RISE_C, DEFAULT_VIA_PLATING_NM, LayerDef, PourSpec, Pt, Side, mm,
    };

    fn ctx_1oz_no_plane() -> TraceThermalContext {
        TraceThermalContext {
            copper_thickness_nm: 35_000,
            board_thickness_nm: 1_600_000,
            plane_dist_nm: None,
        }
    }

    #[test]
    fn ipc2152_trace_width_benchmarks_and_round_trip() {
        let no_plane = ctx_1oz_no_plane();
        let with_plane = TraceThermalContext {
            plane_dist_nm: Some(200_000),
            ..no_plane
        };
        let w1 = ipc2152_min_trace_width_nm(&no_plane, 1000.0, DEFAULT_TEMP_RISE_C);
        let w2 = ipc2152_min_trace_width_nm(&no_plane, 2000.0, DEFAULT_TEMP_RISE_C);
        let w5 = ipc2152_min_trace_width_nm(&no_plane, 5000.0, DEFAULT_TEMP_RISE_C);
        assert!(w1 > 100_000 && w1 < 1_000_000, "1A 1oz width={w1}");
        assert!(w2 > w1 && w5 > w2);
        assert!(ipc2152_min_trace_width_nm(&with_plane, 2000.0, DEFAULT_TEMP_RISE_C) < w2);

        for cur in [500.0, 1000.0, 2000.0, 5000.0] {
            let w = ipc2152_min_trace_width_nm(&no_plane, cur, DEFAULT_TEMP_RISE_C);
            assert!(ipc2152_trace_max_current_ma(&no_plane, w, DEFAULT_TEMP_RISE_C) >= cur);
            assert!(ipc2152_trace_max_current_ma(&no_plane, w - 1, DEFAULT_TEMP_RISE_C) < cur);
        }
        assert_eq!(ipc2152_min_trace_width_nm(&no_plane, 0.0, 10.0), 0);
        assert_eq!(ipc2152_min_trace_width_nm(&no_plane, f64::NAN, 10.0), 0);
        assert_eq!(ipc2152_trace_max_current_ma(&no_plane, 0, 10.0), 0.0);
    }

    #[test]
    fn ipc2152_monotonicity_across_all_parameters() {
        let base = ctx_1oz_no_plane();
        let w_base = ipc2152_min_trace_width_nm(&base, 2000.0, 10.0);
        assert!(ipc2152_min_trace_width_nm(&base, 2000.0, 20.0) < w_base);

        let cu_half = TraceThermalContext {
            copper_thickness_nm: 17_500,
            ..base
        };
        let cu_two = TraceThermalContext {
            copper_thickness_nm: 70_000,
            ..base
        };
        assert!(ipc2152_min_trace_width_nm(&cu_half, 2000.0, 10.0) > w_base);
        assert!(ipc2152_min_trace_width_nm(&cu_two, 2000.0, 10.0) < w_base);

        let thin = TraceThermalContext {
            board_thickness_nm: 800_000,
            ..base
        };
        let thick = TraceThermalContext {
            board_thickness_nm: 3_200_000,
            ..base
        };
        assert!(ipc2152_min_trace_width_nm(&thin, 2000.0, 10.0) > w_base);
        assert!(ipc2152_min_trace_width_nm(&thick, 2000.0, 10.0) < w_base);

        let near_p = TraceThermalContext {
            plane_dist_nm: Some(100_000),
            ..base
        };
        let far_p = TraceThermalContext {
            plane_dist_nm: Some(1_000_000),
            ..base
        };
        assert!(
            ipc2152_min_trace_width_nm(&near_p, 2000.0, 10.0)
                < ipc2152_min_trace_width_nm(&far_p, 2000.0, 10.0)
        );
    }

    #[test]
    fn ipc2152_via_and_slotted_barrel_benchmarks() {
        let c02 = ipc2152_via_max_current_ma(200_000, DEFAULT_VIA_PLATING_NM, 10.0);
        let c03 = ipc2152_via_max_current_ma(300_000, DEFAULT_VIA_PLATING_NM, 10.0);
        let c04 = ipc2152_via_max_current_ma(400_000, DEFAULT_VIA_PLATING_NM, 10.0);
        assert!(c02 > 800.0 && c02 < 1400.0, "0.2mm via={c02}");
        assert!(c03 > c02 && c04 > c03);
        let c_slot =
            ipc2152_barrel_max_current_ma([400_000, 1_200_000], DEFAULT_VIA_PLATING_NM, 10.0);
        assert!(c_slot > c04);
    }

    #[test]
    fn ipc2221b_table_rows_and_edge_cases() {
        let cases = [
            (0.0, ConductorSurface::Internal, 0),
            (-5.0, ConductorSurface::ExternalUncoated, 0),
            (f64::NAN, ConductorSurface::ExternalCoated, 0),
            (f64::INFINITY, ConductorSurface::Internal, MAX_ELECTRICAL_NM),
            (24.0, ConductorSurface::Internal, 50_000),
            (50.0, ConductorSurface::Internal, 100_000),
            (200.0, ConductorSurface::Internal, 200_000),
            (400.0, ConductorSurface::Internal, 250_000),
            (600.0, ConductorSurface::Internal, 500_000),
            (24.0, ConductorSurface::ExternalCoated, 50_000),
            (50.0, ConductorSurface::ExternalCoated, 130_000),
            (200.0, ConductorSurface::ExternalCoated, 400_000),
            (400.0, ConductorSurface::ExternalCoated, 800_000),
            (600.0, ConductorSurface::ExternalCoated, 1_105_000),
            (24.0, ConductorSurface::ExternalUncoated, 100_000),
            (100.0, ConductorSurface::ExternalUncoated, 600_000),
            (200.0, ConductorSurface::ExternalUncoated, 1_250_000),
            (400.0, ConductorSurface::ExternalUncoated, 2_500_000),
            (600.0, ConductorSurface::ExternalUncoated, 3_000_000),
        ];
        for (dv, surf, expected) in cases {
            assert_eq!(ipc2221_min_clearance_nm(dv, surf), expected);
        }
    }

    #[test]
    fn thermal_context_requires_large_pour_or_plane_layer() {
        let mut board: BoardIr = serde_json::from_str(
            r#"{"name":"t","outline":[{"x":0,"y":0},{"x":20000000,"y":0},{"x":20000000,"y":20000000},{"x":0,"y":20000000}],"layers":[],"footprints":{},"placements":[]}"#,
        )
        .unwrap();
        board.layers = vec![
            LayerDef {
                name: "F.Cu".into(),
                kind: LayerKind::Signal,
                side: Some(Side::Top),
                thickness_nm: None,
            },
            LayerDef {
                name: "B.Cu".into(),
                kind: LayerKind::Signal,
                side: Some(Side::Bottom),
                thickness_nm: None,
            },
        ];
        board.pours.push(PourSpec {
            name: "SMALL".into(),
            net: "GND".into(),
            layer: "B.Cu".into(),
            outline: vec![
                Pt::new(0, 0),
                Pt::new(mm(5.0), 0),
                Pt::new(mm(5.0), mm(5.0)),
                Pt::new(0, mm(5.0)),
            ],
            ..Default::default()
        });
        assert_eq!(resolve_thermal_context(&board, "F.Cu").plane_dist_nm, None);

        board.pours.push(PourSpec {
            name: "BIG".into(),
            net: "GND".into(),
            layer: "B.Cu".into(),
            outline: vec![
                Pt::new(0, 0),
                Pt::new(mm(15.0), 0),
                Pt::new(mm(15.0), mm(15.0)),
                Pt::new(0, mm(15.0)),
            ],
            ..Default::default()
        });
        assert!(
            resolve_thermal_context(&board, "F.Cu")
                .plane_dist_nm
                .is_some()
        );
    }
}
