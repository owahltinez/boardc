use std::collections::BTreeMap;

use crate::footprints::{
    MAX_GENERATED_PADS, fab_circle, fab_rect, rect_courtyard, silk_pin1_dot, smd_pad, tht_layers,
};
use crate::ir::{
    FootprintDef, Graphic, Keepout, KeepoutKind, MM, Nm, PadDef, PadKind, PadShape, Pt,
};
use crate::shapes::circle_poly;

const SILK_CLEAR_NM: Nm = 280_000;
const PIN1_DOT_RADIUS_NM: Nm = 120_000;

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
    if pad_len < 2 {
        return Err("gull-wing pad_len must be >= 2 nm".into());
    }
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

fn keepout_circle(kind: KeepoutKind, layer: &str, dia_nm: Nm) -> Keepout {
    // Circumscribe the 24-gon (+1 nm for vertex rounding) so every chord midpoint stays >= dia_nm / 2.
    let r_circ = ((dia_nm as f64 * 0.5) / (std::f64::consts::PI / 24.0).cos()).ceil() as Nm + 1;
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
    for i in 0..half {
        pads.push(smd_pad(
            (i + 1).to_string(),
            pad_shape.clone(),
            Pt::new(-d.pad_center, y_top - (i as i64) * pitch_nm),
        ));
    }
    for i in 0..half {
        pads.push(smd_pad(
            (half + i + 1).to_string(),
            pad_shape.clone(),
            Pt::new(d.pad_center, y_bot + (i as i64) * pitch_nm),
        ));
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
    let dot_x = -d.pad_center;
    let dot_y = (y_top + d.pad_w / 2)
        .checked_add(330_000)
        .ok_or_else(|| "SOIC pin-1 dot overflows i64".to_string())?;
    let dot_top = dot_y
        .checked_add(PIN1_DOT_RADIUS_NM)
        .ok_or_else(|| "SOIC pin-1 dot overflows i64".to_string())?;
    let half_cx = d
        .pad_outer
        .checked_add(250_000)
        .filter(|h| h.checked_mul(2).is_some())
        .ok_or_else(|| "SOIC courtyard overflows i64".to_string())?;
    let half_cy = (body_height_nm / 2)
        .max(dot_top)
        .checked_add(250_000)
        .filter(|h| h.checked_mul(2).is_some())
        .ok_or_else(|| "SOIC courtyard overflows i64".to_string())?;
    let mut graphics = vec![
        fab_rect(body_width_nm / 2, body_height_nm / 2),
        silk_pin1_dot(Pt::new(dot_x, dot_y), PIN1_DOT_RADIUS_NM),
    ];
    let silk_x = d.pad_inner - SILK_CLEAR_NM;
    let silk_y = (body_height_nm / 2).max(if has_ep {
        (ep_height_nm / 2)
            .checked_add(SILK_CLEAR_NM)
            .ok_or_else(|| "SOIC silkscreen overflows i64".to_string())?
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
    Ok(FootprintDef {
        name: format!("SOIC-{pins}_P{:.2}mm", pitch_nm as f64 / MM as f64),
        pads,
        courtyard: rect_courtyard(half_cx, half_cy),
        graphics,
        keepouts: Vec::new(),
        models: Vec::new(),
        height_nm: Some(1_750_000),
        pin_types: BTreeMap::new(),
        pin_labels: Default::default(),
    })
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
    let outer_half = d
        .pad_outer
        .checked_add(250_000)
        .filter(|h| h.checked_mul(2).is_some())
        .ok_or_else(|| "LQFP courtyard overflows i64".to_string())?;
    let graphics = vec![
        fab_rect(body_nm / 2, body_nm / 2),
        silk_pin1_dot(Pt::new(-d.pad_center, d.pad_center), PIN1_DOT_RADIUS_NM),
    ];
    Ok(FootprintDef {
        name: format!(
            "LQFP-{}_{:.2}mm",
            pins_per_side * 4,
            body_nm as f64 / MM as f64
        ),
        pads,
        courtyard: rect_courtyard(outer_half, outer_half),
        graphics,
        keepouts: Vec::new(),
        models: Vec::new(),
        height_nm: Some(1_600_000),
        pin_types: BTreeMap::new(),
        pin_labels: Default::default(),
    })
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
    let outer_dia = keepout_dia_nm.unwrap_or(base_dia);
    let half = (outer_dia / 2)
        .checked_add(250_000)
        .filter(|h| h.checked_mul(2).is_some())
        .ok_or_else(|| "mounting_hole diameter overflows i64".to_string())?;
    let (name, kind, diameter, layers) = match pad_dia_nm {
        Some(d) => ("1".into(), PadKind::Tht, d, tht_layers()),
        None => (
            String::new(),
            PadKind::Npth,
            drill_nm,
            vec!["*.Mask".into()],
        ),
    };
    let pad = PadDef {
        name,
        kind,
        shape: PadShape::Circle { diameter },
        pos: Pt::new(0, 0),
        rot_deg: 0.0,
        drill_nm: Some(drill_nm),
        drill_size_nm: None,
        layers,
        mask_margin_nm: None,
        paste_margin_nm: None,
    };
    let mut keepouts = Vec::new();
    let mut graphics = vec![fab_circle(drill_nm / 2)];
    if let Some(k) = keepout_dia_nm {
        let ko_kind = if pad_dia_nm.is_some() {
            KeepoutKind::Placement
        } else {
            KeepoutKind::Custom {
                tracks: true,
                vias: true,
                copper: true,
                placement: true,
            }
        };
        keepouts.push(keepout_circle(ko_kind, "*.Cu", k));
        if k > drill_nm {
            graphics.push(fab_circle(k / 2));
        }
    }
    let suffix = if pad_dia_nm.is_some() { "_Pad" } else { "" };
    Ok(FootprintDef {
        name: format!("MountingHole_{:.2}mm{suffix}", drill_nm as f64 / MM as f64),
        pads: vec![pad],
        courtyard: rect_courtyard(half, half),
        graphics,
        keepouts,
        models: Vec::new(),
        height_nm: Some(0),
        pin_types: BTreeMap::new(),
        pin_labels: Default::default(),
    })
}

/// Parametric optical alignment fiducial with copper disc, solder-mask opening, and copper keepout.
pub fn fiducial(pad_dia_nm: Nm, mask_dia_nm: Nm) -> Result<FootprintDef, String> {
    if pad_dia_nm < 2 || pad_dia_nm.checked_add(2).is_none_or(|m| mask_dia_nm < m) {
        return Err("fiducial requires pad_dia_nm >= 2 and mask_dia_nm >= pad_dia_nm + 2".into());
    }
    let half = (mask_dia_nm / 2)
        .checked_add(250_000)
        .filter(|h| h.checked_mul(2).is_some())
        .ok_or_else(|| "fiducial mask_dia_nm overflows i64".to_string())?;
    let pad = PadDef {
        name: String::new(),
        kind: PadKind::Smd,
        shape: PadShape::Circle {
            diameter: pad_dia_nm,
        },
        pos: Pt::new(0, 0),
        rot_deg: 0.0,
        drill_nm: None,
        drill_size_nm: None,
        layers: vec!["F.Cu".into(), "F.Mask".into()],
        mask_margin_nm: Some((mask_dia_nm - pad_dia_nm) / 2),
        paste_margin_nm: None,
    };
    let ko_kind = KeepoutKind::Custom {
        tracks: true,
        vias: true,
        copper: true,
        placement: false,
    };
    Ok(FootprintDef {
        name: format!("Fiducial_{:.2}mm", pad_dia_nm as f64 / MM as f64),
        pads: vec![pad],
        courtyard: rect_courtyard(half, half),
        graphics: vec![fab_circle(mask_dia_nm / 2)],
        keepouts: vec![keepout_circle(ko_kind, "F.Cu", mask_dia_nm)],
        models: Vec::new(),
        height_nm: Some(0),
        pin_types: BTreeMap::new(),
        pin_labels: Default::default(),
    })
}
