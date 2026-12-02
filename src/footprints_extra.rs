use crate::footprints::{
    MAX_GENERATED_PADS, checked_courtyard_half, fab_circle, fab_rect, fp_def, rect_courtyard,
    silk_pin1_dot, smd_pad, tht_layers,
};
use crate::ir::{
    FootprintDef, Graphic, Keepout, KeepoutKind, MM, Nm, PadDef, PadKind, PadShape, Pt,
};
use crate::shapes::circle_poly;

const SILK_CLEAR_NM: Nm = 280_000;
const PIN1_DOT_RADIUS_NM: Nm = 120_000;

/// Replaces solid `"EP"` solder paste with a segmented aperture grid with zero paste margin.
pub fn segment_ep_paste(
    fp: &mut FootprintDef,
    grid: Option<[usize; 2]>,
    ratio: Option<f64>,
) -> Result<(), String> {
    if grid.is_none() && ratio.is_none() {
        return Ok(());
    }
    let Some(ep_idx) = fp.pads.iter().position(|p| p.name == "EP") else {
        return Err("ep_paste_* requires an exposed pad (\"EP\")".into());
    };
    let (ep_w, ep_h, ep_pos) = match fp.pads[ep_idx].shape {
        PadShape::Rect { width, height } if width > 0 && height > 0 => {
            (width, height, fp.pads[ep_idx].pos)
        }
        _ => return Err("ep_paste_* requires a positive rectangular \"EP\" pad".into()),
    };
    let r = ratio.unwrap_or(0.60);
    if !r.is_finite() || r <= 0.0 || r > 1.0 {
        return Err(format!("ep_paste_ratio ({r}) must be finite and in (0, 1]"));
    }
    let [cols, rows] = match grid {
        Some(g) => g,
        None if r == 1.0 => [1, 1],
        None => [2, 2],
    };
    if cols == 0 || rows == 0 {
        return Err("ep_paste_grid dimensions must be >= 1".into());
    }
    if (cols > 1 || rows > 1) && r >= 1.0 {
        return Err("ep_paste_ratio must be < 1.0 for multi-cell ep_paste_grid".into());
    }
    let add_count = cols
        .checked_mul(rows)
        .filter(|&n| {
            fp.pads
                .len()
                .checked_add(n)
                .is_some_and(|t| t <= MAX_GENERATED_PADS)
        })
        .ok_or_else(|| {
            format!("segmented EP paste pad count exceeds limit {MAX_GENERATED_PADS}")
        })?;
    let scale = r.sqrt();
    let win_w = ((ep_w as f64) * scale / (cols as f64)).floor() as Nm;
    let win_h = ((ep_h as f64) * scale / (rows as f64)).floor() as Nm;
    if win_w < 2 || win_h < 2 {
        return Err(format!(
            "segmented EP paste window ({win_w} x {win_h} nm) must be >= 2 nm"
        ));
    }
    let xs = ep_axis_coords(ep_w, cols, win_w, "X")?;
    let ys = ep_axis_coords(ep_h, rows, win_h, "Y")?;
    for (base, cs, axis) in [(ep_pos.x, &xs, "X"), (ep_pos.y, &ys, "Y")] {
        if base.checked_add(cs[0]).is_none() || base.checked_add(cs[cs.len() - 1]).is_none() {
            return Err(format!("segmented EP paste {axis} overflows i64"));
        }
    }
    fp.pads[ep_idx].layers.retain(|l| l != "F.Paste");
    fp.pads.reserve(add_count);
    let shape = PadShape::Rect {
        width: win_w,
        height: win_h,
    };
    for &cy in &ys {
        for &cx in &xs {
            let mut pad = smd_pad("", shape.clone(), Pt::new(ep_pos.x + cx, ep_pos.y + cy));
            pad.layers = vec!["F.Paste".into()];
            pad.paste_margin_nm = Some(0);
            fp.pads.push(pad);
        }
    }
    Ok(())
}

fn ep_axis_coords(size: Nm, count: usize, win: Nm, axis: &str) -> Result<Vec<Nm>, String> {
    if count > 1
        && i64::try_from(count)
            .ok()
            .and_then(|n| n.checked_mul(win))
            .is_none_or(|t| t >= size)
    {
        return Err(format!("segmented EP paste {axis} windows leave no web"));
    }
    let coords: Vec<Nm> = (0..count)
        .map(|i| ((((i as f64 + 0.5) / count as f64) - 0.5) * size as f64).round() as Nm)
        .collect();
    let (half, w) = (i128::from(size), i128::from(win));
    let in_bounds = coords
        .iter()
        .all(|&c| i128::from(c) * 2 - w >= -half && i128::from(c) * 2 + w <= half);
    let separated = coords
        .windows(2)
        .all(|p| i128::from(p[1]) - i128::from(p[0]) - w >= 1);
    if !in_bounds || !separated {
        return Err(format!(
            "segmented EP paste {axis} windows overlap or overhang EP"
        ));
    }
    Ok(coords)
}

pub(crate) struct QuadIcPads {
    pub pins_per_side: usize,
    pub pitch_nm: Nm,
    pub span: Nm,
    pub pad_center: Nm,
    pub pad_w: Nm,
    pub pad_len: Nm,
    pub corner_r: Nm,
    pub ep_nm: Nm,
}

pub(crate) fn quad_ic_pads(q: QuadIcPads) -> Vec<PadDef> {
    let total_pads = q.pins_per_side * 4 + usize::from(q.ep_nm > 0);
    let horiz = PadShape::RoundRect {
        width: q.pad_len,
        height: q.pad_w,
        corner_radius: q.corner_r,
    };
    let vert = PadShape::RoundRect {
        width: q.pad_w,
        height: q.pad_len,
        corner_radius: q.corner_r,
    };
    let mut pads = Vec::with_capacity(total_pads);
    let mut pin_num = 1usize;
    // Sides in standard CCW pin-1 order: Left (top->bot), Bottom (L->R), Right (bot->top), Top (R->L).
    let sides = [
        (&horiz, Pt::new(-q.pad_center, q.span / 2), (0, -q.pitch_nm)),
        (&vert, Pt::new(-q.span / 2, -q.pad_center), (q.pitch_nm, 0)),
        (&horiz, Pt::new(q.pad_center, -q.span / 2), (0, q.pitch_nm)),
        (&vert, Pt::new(q.span / 2, q.pad_center), (-q.pitch_nm, 0)),
    ];
    for (shape, start, (dx, dy)) in sides {
        for i in 0..q.pins_per_side {
            let step = i as i64;
            pads.push(smd_pad(
                pin_num.to_string(),
                shape.clone(),
                Pt::new(start.x + step * dx, start.y + step * dy),
            ));
            pin_num += 1;
        }
    }
    if q.ep_nm > 0 {
        pads.push(smd_pad(
            "EP",
            PadShape::Rect {
                width: q.ep_nm,
                height: q.ep_nm,
            },
            Pt::new(0, 0),
        ));
    }
    pads
}

struct GullWingDims {
    pad_w: Nm,
    pad_len: Nm,
    pad_center: Nm,
    pad_outer: Nm,
    pad_inner: Nm,
    corner_r: Nm,
}

fn gull_wing_dims(
    pitch_nm: Nm,
    body_span_nm: Nm,
    lead_span_nm: Nm,
) -> Result<GullWingDims, String> {
    if pitch_nm <= 0 || body_span_nm <= 0 || lead_span_nm <= body_span_nm {
        return Err(
            "gull-wing dimensions invalid (require pitch > 0, body > 0, lead_span > body)".into(),
        );
    }
    let pad_w = pitch_nm
        .checked_mul(55)
        .map(|v| (v / 100).min(pitch_nm - 150_000))
        .ok_or_else(|| "gull-wing pitch_nm overflows i64".to_string())?;
    if pad_w < 2 {
        return Err(format!(
            "gull-wing pitch_nm ({pitch_nm}) too small for pad width and 150 um clearance"
        ));
    }
    let lead_overhang = (lead_span_nm - body_span_nm) / 2;
    let pad_len = lead_overhang
        .checked_add(450_000)
        .ok_or_else(|| "gull-wing lead_span_nm overflows i64".to_string())?
        .clamp(600_000, 1_800_000);
    let pad_outer = (lead_span_nm / 2)
        .checked_add(250_000)
        .ok_or_else(|| "gull-wing lead_span_nm overflows i64".to_string())?;
    let pad_inner = pad_outer - pad_len;
    if pad_inner < 75_000 {
        return Err("gull-wing opposing pads violate 150 um center clearance".into());
    }
    let pad_center = pad_outer - pad_len / 2;
    let corner_r = (pad_w.min(pad_len) / 8).min(80_000);
    Ok(GullWingDims {
        pad_w,
        pad_len,
        pad_center,
        pad_outer,
        pad_inner,
        corner_r,
    })
}

fn copper_keepout_circle(layer: &str, dia_nm: Nm, placement: bool) -> Keepout {
    // Circumscribe the 24-gon (+1 nm for vertex rounding) so every chord midpoint stays >= dia_nm / 2.
    let r_circ = ((dia_nm as f64 * 0.5) / (std::f64::consts::PI / 24.0).cos()).ceil() as Nm + 1;
    let kind = KeepoutKind::Custom {
        tracks: true,
        vias: true,
        copper: true,
        placement,
    };
    Keepout {
        kind,
        layers: vec![layer.into()],
        poly: circle_poly(Pt::new(0, 0), r_circ, 24),
        max_height_nm: None,
    }
}

/// Parametric IPC-7351B dual-row gull-wing IC footprint (SOIC, SOP, SSOP, TSSOP, MSOP).
pub fn soic(
    pins: usize,
    pitch_nm: Nm,
    body_width_nm: Nm,
    lead_span_nm: Nm,
    ep_width_nm: Nm,
    ep_height_nm: Nm,
) -> Result<FootprintDef, String> {
    if pins < 2 || !pins.is_multiple_of(2) {
        return Err(format!("SOIC pins ({pins}) must be even and >= 2"));
    }
    if ep_width_nm < 0 || ep_height_nm < 0 || (ep_width_nm == 0) != (ep_height_nm == 0) {
        return Err("SOIC ep_width_nm and ep_height_nm must both be > 0 or both be 0".into());
    }
    let has_ep = ep_width_nm > 0;
    let total_pads = pins
        .checked_add(usize::from(has_ep))
        .filter(|&n| n <= MAX_GENERATED_PADS)
        .ok_or_else(|| format!("SOIC pad count exceeds limit {MAX_GENERATED_PADS}"))?;
    let d = gull_wing_dims(pitch_nm, body_width_nm, lead_span_nm)?;
    if has_ep
        && (ep_width_nm / 2)
            .checked_add(150_000)
            .is_none_or(|v| v > d.pad_inner)
    {
        return Err("SOIC exposed pad overlaps or violates clearance to perimeter pads".into());
    }
    let half = pins / 2;
    let span_y = (half as i64 - 1)
        .checked_mul(pitch_nm)
        .ok_or_else(|| "SOIC pin span overflows i64".to_string())?;
    let y_top = span_y / 2;
    let y_bot = y_top - span_y;
    let pad_shape = PadShape::RoundRect {
        width: d.pad_len,
        height: d.pad_w,
        corner_radius: d.corner_r,
    };
    let mut pads = Vec::with_capacity(total_pads);
    for (x, y0, dy, base) in [
        (-d.pad_center, y_top, -pitch_nm, 1),
        (d.pad_center, y_bot, pitch_nm, half + 1),
    ] {
        for i in 0..half {
            pads.push(smd_pad(
                (base + i).to_string(),
                pad_shape.clone(),
                Pt::new(x, y0 + (i as i64) * dy),
            ));
        }
    }
    if has_ep {
        pads.push(smd_pad(
            "EP",
            PadShape::Rect {
                width: ep_width_nm,
                height: ep_height_nm,
            },
            Pt::new(0, 0),
        ));
    }
    let body_height_nm = span_y
        .checked_add(pitch_nm)
        .ok_or_else(|| "SOIC body height overflows i64".to_string())?
        .max(ep_height_nm);
    let dot_y = (y_top + d.pad_w / 2)
        .checked_add(330_000)
        .ok_or("SOIC pin-1 dot overflows i64")?;
    let dot_top = dot_y
        .checked_add(PIN1_DOT_RADIUS_NM)
        .ok_or("SOIC pin-1 dot overflows i64")?;
    let half_cx = checked_courtyard_half(d.pad_outer, 250_000, "SOIC")?;
    let half_cy = checked_courtyard_half((body_height_nm / 2).max(dot_top), 250_000, "SOIC")?;
    let mut graphics = vec![
        fab_rect(body_width_nm / 2, body_height_nm / 2),
        silk_pin1_dot(Pt::new(-d.pad_center, dot_y), PIN1_DOT_RADIUS_NM),
    ];
    let silk_x = d.pad_inner - SILK_CLEAR_NM;
    let silk_y = (body_height_nm / 2).max(if has_ep {
        (ep_height_nm / 2)
            .checked_add(SILK_CLEAR_NM)
            .ok_or("SOIC silkscreen overflows i64")?
    } else {
        0
    });
    if silk_x >= 100_000 && silk_y.checked_add(60_000).is_some_and(|y| y <= half_cy) {
        for sy in [silk_y, -silk_y] {
            graphics.push(Graphic::Line {
                layer: "F.Silk".into(),
                a: Pt::new(-silk_x, sy),
                b: Pt::new(silk_x, sy),
                width: 120_000,
            });
        }
    }
    Ok(fp_def(
        format!("SOIC-{pins}_P{:.2}mm", pitch_nm as f64 / MM as f64),
        pads,
        rect_courtyard(half_cx, half_cy),
        graphics,
        Vec::new(),
        Some(1_750_000),
    ))
}

/// Parametric IPC-7351B quad flat gull-wing IC footprint (LQFP, TQFP, QFP).
pub fn lqfp(
    pins_per_side: usize,
    pitch_nm: Nm,
    body_nm: Nm,
    lead_span_nm: Nm,
    ep_nm: Nm,
) -> Result<FootprintDef, String> {
    if pins_per_side == 0 {
        return Err("LQFP pins_per_side must be >= 1".into());
    }
    if ep_nm < 0 {
        return Err("LQFP ep_nm must be >= 0".into());
    }
    let has_ep = ep_nm > 0;
    let _total_pads = pins_per_side
        .checked_mul(4)
        .and_then(|n| n.checked_add(usize::from(has_ep)))
        .filter(|&n| n <= MAX_GENERATED_PADS)
        .ok_or_else(|| format!("LQFP pad count exceeds limit {MAX_GENERATED_PADS}"))?;
    let d = gull_wing_dims(pitch_nm, body_nm, lead_span_nm)?;
    let span = (pins_per_side as i64 - 1)
        .checked_mul(pitch_nm)
        .ok_or_else(|| "LQFP pin span overflows i64".to_string())?;
    let corner_extent = (span / 2)
        .checked_add(d.pad_w / 2)
        .ok_or_else(|| "LQFP corner extent overflows i64".to_string())?;
    let corner_gap = d.pad_inner - corner_extent;
    if (corner_gap as f64) * std::f64::consts::SQRT_2 < 150_000.0 {
        return Err("LQFP adjacent side pads collide or violate 150 um corner clearance".into());
    }
    if has_ep
        && (ep_nm / 2)
            .checked_add(150_000)
            .is_none_or(|v| v > d.pad_inner)
    {
        return Err("LQFP exposed pad overlaps or violates clearance to perimeter pads".into());
    }
    let pads = quad_ic_pads(QuadIcPads {
        pins_per_side,
        pitch_nm,
        span,
        pad_center: d.pad_center,
        pad_w: d.pad_w,
        pad_len: d.pad_len,
        corner_r: d.corner_r,
        ep_nm,
    });
    let outer_half = checked_courtyard_half(d.pad_outer, 250_000, "LQFP")?;
    let graphics = vec![
        fab_rect(body_nm / 2, body_nm / 2),
        silk_pin1_dot(Pt::new(-d.pad_center, d.pad_center), PIN1_DOT_RADIUS_NM),
    ];
    Ok(fp_def(
        format!(
            "LQFP-{}_{:.2}mm",
            pins_per_side * 4,
            body_nm as f64 / MM as f64
        ),
        pads,
        rect_courtyard(outer_half, outer_half),
        graphics,
        Vec::new(),
        Some(1_600_000),
    ))
}

/// Parametric plated THT or unplated NPTH mounting hole with optional copper/routing keepout.
pub fn mounting_hole(
    drill_nm: Nm,
    pad_dia_nm: Option<Nm>,
    keepout_dia_nm: Option<Nm>,
) -> Result<FootprintDef, String> {
    if drill_nm < 2 {
        return Err("mounting_hole drill_nm must be >= 2".into());
    }
    if let Some(d) = pad_dia_nm
        && d <= drill_nm
    {
        return Err(format!(
            "mounting_hole pad_dia_nm ({d}) must be > drill_nm ({drill_nm})"
        ));
    }
    let base_dia = pad_dia_nm.unwrap_or(drill_nm);
    if let Some(k) = keepout_dia_nm
        && k < base_dia
    {
        return Err(format!(
            "mounting_hole keepout_dia_nm ({k}) must be >= {base_dia}"
        ));
    }
    let half = checked_courtyard_half(
        keepout_dia_nm.unwrap_or(base_dia) / 2,
        250_000,
        "mounting_hole",
    )?;
    let (name, kind, diameter, layers) = match pad_dia_nm {
        Some(d) => ("1", PadKind::Tht, d, tht_layers()),
        None => ("", PadKind::Npth, drill_nm, vec!["*.Mask".into()]),
    };
    let mut pad = smd_pad(name, PadShape::Circle { diameter }, Pt::new(0, 0));
    pad.kind = kind;
    pad.drill_nm = Some(drill_nm);
    pad.layers = layers;
    let mut keepouts = Vec::new();
    let mut graphics = vec![fab_circle(drill_nm / 2)];
    if let Some(k) = keepout_dia_nm {
        let mut ko = copper_keepout_circle("*.Cu", k, true);
        if pad_dia_nm.is_some() {
            ko.kind = KeepoutKind::Placement;
        }
        keepouts.push(ko);
        if k > drill_nm {
            graphics.push(fab_circle(k / 2));
        }
    }
    let suffix = if pad_dia_nm.is_some() { "_Pad" } else { "" };
    Ok(fp_def(
        format!("MountingHole_{:.2}mm{suffix}", drill_nm as f64 / MM as f64),
        vec![pad],
        rect_courtyard(half, half),
        graphics,
        keepouts,
        Some(0),
    ))
}

/// Parametric optical alignment fiducial with copper disc, solder-mask opening, and copper keepout.
pub fn fiducial(pad_dia_nm: Nm, mask_dia_nm: Nm) -> Result<FootprintDef, String> {
    if pad_dia_nm < 2 || pad_dia_nm.checked_add(2).is_none_or(|m| mask_dia_nm < m) {
        return Err("fiducial requires pad_dia_nm >= 2 and mask_dia_nm >= pad_dia_nm + 2".into());
    }
    let half = checked_courtyard_half(mask_dia_nm / 2, 250_000, "fiducial")?;
    let mut pad = smd_pad(
        "",
        PadShape::Circle {
            diameter: pad_dia_nm,
        },
        Pt::new(0, 0),
    );
    pad.layers = vec!["F.Cu".into(), "F.Mask".into()];
    pad.mask_margin_nm = Some((mask_dia_nm - pad_dia_nm) / 2);
    Ok(fp_def(
        format!("Fiducial_{:.2}mm", pad_dia_nm as f64 / MM as f64),
        vec![pad],
        rect_courtyard(half, half),
        vec![fab_circle(mask_dia_nm / 2)],
        vec![copper_keepout_circle("F.Cu", mask_dia_nm, false)],
        Some(0),
    ))
}
