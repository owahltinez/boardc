use std::collections::BTreeMap;

use crate::footprints_extra::{QuadIcPads, quad_ic_pads};
pub use crate::footprints_extra::{fiducial, lqfp, mounting_hole, segment_ep_paste, soic};
use crate::ir::{FootprintDef, Graphic, Keepout, MM, Nm, PadDef, PadKind, PadShape, Pt};

const BGA_ROW_LETTERS: &[u8] = b"ABCDEFGHJKLMNPRTUVWY";
pub(crate) const MAX_GENERATED_PADS: usize = 65_536;

fn smd_layers() -> Vec<String> {
    vec!["F.Cu".into(), "F.Mask".into(), "F.Paste".into()]
}

pub(crate) fn tht_layers() -> Vec<String> {
    vec!["*.Cu".into(), "*.Mask".into()]
}

pub(crate) fn smd_pad(name: impl Into<String>, shape: PadShape, pos: Pt) -> PadDef {
    PadDef {
        name: name.into(),
        kind: PadKind::Smd,
        shape,
        pos,
        rot_deg: 0.0,
        drill_nm: None,
        drill_size_nm: None,
        layers: smd_layers(),
        mask_margin_nm: None,
        paste_margin_nm: None,
    }
}

pub(crate) fn rect_courtyard(half_w: Nm, half_h: Nm) -> Vec<Pt> {
    vec![
        Pt::new(-half_w, -half_h),
        Pt::new(half_w, -half_h),
        Pt::new(half_w, half_h),
        Pt::new(-half_w, half_h),
    ]
}

pub(crate) fn fab_rect(half_w: Nm, half_h: Nm) -> Graphic {
    Graphic::Rect {
        layer: "F.Fab".into(),
        min: Pt::new(-half_w, -half_h),
        max: Pt::new(half_w, half_h),
        width: 100_000,
        fill: false,
    }
}

pub(crate) fn fab_circle(radius: Nm) -> Graphic {
    Graphic::Circle {
        layer: "F.Fab".into(),
        center: Pt::new(0, 0),
        radius,
        width: 100_000,
        fill: false,
    }
}

pub(crate) fn silk_pin1_dot(center: Pt, radius: Nm) -> Graphic {
    Graphic::Circle {
        layer: "F.Silk".into(),
        center,
        radius,
        width: 120_000,
        fill: true,
    }
}

pub(crate) fn checked_courtyard_half(v: Nm, margin: Nm, label: &str) -> Result<Nm, String> {
    v.checked_add(margin)
        .filter(|h| h.checked_mul(2).is_some())
        .ok_or_else(|| format!("{label} courtyard overflows i64"))
}

pub(crate) fn fp_def(
    name: String,
    pads: Vec<PadDef>,
    courtyard: Vec<Pt>,
    graphics: Vec<Graphic>,
    keepouts: Vec<Keepout>,
    height_nm: Option<Nm>,
) -> FootprintDef {
    FootprintDef {
        name,
        pads,
        courtyard,
        graphics,
        keepouts,
        models: Vec::new(),
        height_nm,
        cpl_offset_nm: None,
        via_at_smd: None,
        pin_types: BTreeMap::new(),
        pin_labels: Default::default(),
    }
}

fn bga_row_name(row: usize) -> String {
    let base = BGA_ROW_LETTERS.len();
    if row < base {
        return (BGA_ROW_LETTERS[row] as char).to_string();
    }
    let hi = (row / base) - 1;
    let lo = row % base;
    format!(
        "{}{}",
        BGA_ROW_LETTERS[hi % base] as char,
        BGA_ROW_LETTERS[lo] as char
    )
}

/// Parametric IPC-7351B two-terminal chip footprint (`0201`, `0402`, `0603`, `0805`, `1206`, `1210`, `2010`, `2512`).
pub fn chip_2pin(package: &str) -> Result<FootprintDef, String> {
    let (pad_w, pad_h, center_x, body_w, body_h, crtyd_margin, height_nm) = match package {
        "0201" => (
            300_000, 320_000, 280_000, 600_000, 300_000, 150_000, 300_000,
        ),
        "0402" => (
            500_000, 560_000, 480_000, 1_000_000, 500_000, 150_000, 450_000,
        ),
        "0603" => (
            800_000, 900_000, 750_000, 1_600_000, 800_000, 250_000, 600_000,
        ),
        "0805" => (
            1_000_000, 1_300_000, 950_000, 2_000_000, 1_250_000, 250_000, 800_000,
        ),
        "1206" => (
            1_100_000, 1_750_000, 1_450_000, 3_200_000, 1_600_000, 250_000, 850_000,
        ),
        "1210" => (
            1_100_000, 2_650_000, 1_450_000, 3_200_000, 2_500_000, 250_000, 1_000_000,
        ),
        "2010" => (
            1_300_000, 2_650_000, 2_250_000, 5_000_000, 2_500_000, 250_000, 850_000,
        ),
        "2512" => (
            1_400_000, 3_350_000, 2_850_000, 6_300_000, 3_200_000, 250_000, 850_000,
        ),
        other => return Err(format!("unsupported 2-pin chip package '{other}'")),
    };
    let corner_r = (pad_w.min(pad_h) / 8).min(100_000);
    let shape = PadShape::RoundRect {
        width: pad_w,
        height: pad_h,
        corner_radius: corner_r,
    };
    let pads = vec![
        smd_pad("1", shape.clone(), Pt::new(-center_x, 0)),
        smd_pad("2", shape, Pt::new(center_x, 0)),
    ];
    let half_cx = (center_x + pad_w / 2).max(body_w / 2) + crtyd_margin;
    let half_cy = (pad_h / 2).max(body_h / 2) + crtyd_margin;
    let silk_y = pad_h / 2 + 180_000;
    let silk_x = center_x - pad_w / 2 - 300_000;
    let mut graphics = vec![fab_rect(body_w / 2, body_h / 2)];
    if silk_x >= 50_000 && silk_y + 60_000 <= half_cy {
        let sx = silk_x.max(100_000);
        for sy in [silk_y, -silk_y] {
            graphics.push(Graphic::Line {
                layer: "F.Silk".into(),
                a: Pt::new(-sx, sy),
                b: Pt::new(sx, sy),
                width: 120_000,
            });
        }
    }
    Ok(fp_def(
        format!("C_{package}"),
        pads,
        rect_courtyard(half_cx, half_cy),
        graphics,
        Vec::new(),
        Some(height_nm),
    ))
}

/// Optional overrides for parametric BGA footprints.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct BgaOptions {
    pub ball_dia_nm: Option<Nm>,
    pub pad_dia_nm: Option<Nm>,
    pub mask_margin_nm: Option<Nm>,
    pub paste_margin_nm: Option<Nm>,
}

/// Parametric IPC-7351B NSMD BGA footprint; row A is top (+Y), col 1 is left (-X).
pub fn bga(
    rows: usize,
    cols: usize,
    pitch_nm: Nm,
    ball_dia_nm: Nm,
) -> Result<FootprintDef, String> {
    bga_with_options(
        rows,
        cols,
        pitch_nm,
        BgaOptions {
            ball_dia_nm: Some(ball_dia_nm),
            ..Default::default()
        },
    )
}

/// Parametric BGA footprint with optional pad diameter, solder mask margin, and paste margin.
pub fn bga_with_options(
    rows: usize,
    cols: usize,
    pitch_nm: Nm,
    opts: BgaOptions,
) -> Result<FootprintDef, String> {
    if rows == 0 || cols == 0 {
        return Err("BGA rows and cols must be >= 1".into());
    }
    let total_pads = rows
        .checked_mul(cols)
        .filter(|&n| n <= MAX_GENERATED_PADS)
        .ok_or_else(|| format!("BGA pad count {rows}x{cols} exceeds limit {MAX_GENERATED_PADS}"))?;
    if pitch_nm <= 0 {
        return Err("BGA pitch_nm must be > 0".into());
    }
    if let Some(b) = opts.ball_dia_nm
        && b <= 0
    {
        return Err("BGA ball_dia_nm must be > 0".into());
    }
    let pad_dia = match (opts.pad_dia_nm, opts.ball_dia_nm) {
        (Some(d), _) => {
            if d < 2 || d >= pitch_nm {
                return Err(format!(
                    "BGA pad_dia_nm ({d}) must be >= 2 and < pitch_nm ({pitch_nm})"
                ));
            }
            d
        }
        (None, Some(b)) => {
            // IPC-7351B NSMD ball pad is ~80% of nominal ball diameter, bounded >= 2 nm.
            let d = b
                .checked_mul(4)
                .map(|v| (v / 5).max(120_000).min(pitch_nm - 100_000))
                .ok_or_else(|| "BGA ball_dia_nm overflows i64".to_string())?;
            if d < 2 || d >= pitch_nm {
                return Err(format!("BGA pitch_nm ({pitch_nm}) too small for pad"));
            }
            d
        }
        (None, None) => return Err("BGA requires ball_dia_nm or pad_dia_nm".into()),
    };
    for (field, margin) in [
        ("mask_margin_nm", opts.mask_margin_nm),
        ("paste_margin_nm", opts.paste_margin_nm),
    ] {
        if let Some(m) = margin
            && m.checked_mul(2)
                .and_then(|d| pad_dia.checked_add(d))
                .is_none_or(|eff| eff < 2)
        {
            return Err(format!(
                "BGA {field} ({m}) collapses pad opening for pad_dia_nm ({pad_dia})"
            ));
        }
    }
    let cols_span = i64::try_from(cols - 1)
        .ok()
        .and_then(|n| n.checked_mul(pitch_nm))
        .ok_or_else(|| "BGA cols span overflows i64".to_string())?;
    let rows_span = i64::try_from(rows - 1)
        .ok()
        .and_then(|n| n.checked_mul(pitch_nm))
        .ok_or_else(|| "BGA rows span overflows i64".to_string())?;
    let x0 = -(cols_span / 2);
    let y0 = rows_span / 2;
    let body_half_w = i64::try_from(cols)
        .ok()
        .and_then(|c| c.checked_mul(pitch_nm))
        .and_then(|w| (w / 2).checked_add(pitch_nm / 2))
        .ok_or_else(|| "BGA body width overflows i64".to_string())?;
    let body_half_h = i64::try_from(rows)
        .ok()
        .and_then(|r| r.checked_mul(pitch_nm))
        .and_then(|h| (h / 2).checked_add(pitch_nm / 2))
        .ok_or_else(|| "BGA body height overflows i64".to_string())?;
    let crtyd_w = checked_courtyard_half(body_half_w, 500_000, "BGA")?;
    let crtyd_h = checked_courtyard_half(body_half_h, 500_000, "BGA")?;
    let dot_x = body_half_w
        .checked_add(250_000)
        .and_then(i64::checked_neg)
        .ok_or_else(|| "BGA pin-1 dot overflows i64".to_string())?;
    let dot_y = body_half_h
        .checked_add(250_000)
        .ok_or_else(|| "BGA pin-1 dot overflows i64".to_string())?;
    let mut pads = Vec::with_capacity(total_pads);
    for r in 0..rows {
        let row_lbl = bga_row_name(r);
        let y = y0 - (r as i64) * pitch_nm;
        for c in 0..cols {
            let x = x0 + (c as i64) * pitch_nm;
            let mut pad = smd_pad(
                format!("{row_lbl}{}", c + 1),
                PadShape::Circle { diameter: pad_dia },
                Pt::new(x, y),
            );
            pad.mask_margin_nm = opts.mask_margin_nm;
            pad.paste_margin_nm = opts.paste_margin_nm;
            pads.push(pad);
        }
    }
    let graphics = vec![
        fab_rect(body_half_w, body_half_h),
        silk_pin1_dot(Pt::new(dot_x, dot_y), 125_000),
    ];
    Ok(fp_def(
        format!("BGA_{rows}x{cols}_P{:.2}", pitch_nm as f64 / MM as f64),
        pads,
        rect_courtyard(crtyd_w, crtyd_h),
        graphics,
        Vec::new(),
        Some(1_200_000),
    ))
}

/// Parametric IPC-7351B square QFN footprint with optional centered exposed pad.
pub fn qfn(
    pins_per_side: usize,
    pitch_nm: Nm,
    body_nm: Nm,
    ep_nm: Nm,
) -> Result<FootprintDef, String> {
    const QFN_DOT_R: Nm = 120_000;
    if pins_per_side == 0 {
        return Err("QFN pins_per_side must be >= 1".into());
    }
    if pitch_nm <= 0 || body_nm <= 0 || ep_nm < 0 {
        return Err("QFN dimensions invalid".into());
    }
    let _total_pads = pins_per_side
        .checked_mul(4)
        .and_then(|n| n.checked_add(usize::from(ep_nm > 0)))
        .filter(|&n| n <= MAX_GENERATED_PADS)
        .ok_or_else(|| format!("QFN pin count exceeds limit {MAX_GENERATED_PADS}"))?;
    let pad_w = pitch_nm
        .checked_mul(55)
        .map(|v| {
            (v / 100)
                .min((pitch_nm - 120_000).max(1))
                .max(150_000.min(pitch_nm - 1).max(1))
        })
        .ok_or_else(|| "QFN pitch_nm overflows i64".to_string())?;
    let pad_len = pitch_nm
        .checked_mul(16)
        .map(|v| (v / 10).clamp(550_000, 900_000))
        .ok_or_else(|| "QFN pitch_nm overflows i64".to_string())?;
    let corner_r = (pad_w.min(pad_len) / 8).min(80_000);
    let span = (pins_per_side as i64 - 1)
        .checked_mul(pitch_nm)
        .ok_or_else(|| "QFN span overflows i64".to_string())?;
    let edge_offset = body_nm / 2;
    if ep_nm > 0 && ep_nm / 2 + 150_000 > edge_offset - pad_len / 2 {
        return Err("QFN exposed pad overlaps perimeter pads".into());
    }
    let pads = quad_ic_pads(QuadIcPads {
        pins_per_side,
        pitch_nm,
        span,
        pad_center: edge_offset,
        pad_w,
        pad_len,
        corner_r,
        ep_nm,
    });
    // Clear every pad copper edge by >= 250 um and keep outside the body corner.
    let dot_coord = (span / 2)
        .checked_add(pad_w / 2)
        .and_then(|v| v.checked_add(QFN_DOT_R + 250_000))
        .ok_or_else(|| "QFN pin-1 dot overflows i64".to_string())?
        .max(
            edge_offset
                .checked_add(QFN_DOT_R + 80_000)
                .ok_or_else(|| "QFN pin-1 dot overflows i64".to_string())?,
        );
    let dot_outer = dot_coord
        .checked_add(QFN_DOT_R)
        .ok_or_else(|| "QFN pin-1 dot overflows i64".to_string())?;
    let outer_half = checked_courtyard_half(
        (edge_offset + pad_len / 2).max(body_nm / 2).max(dot_outer),
        250_000,
        "QFN",
    )?;
    let graphics = vec![
        fab_rect(body_nm / 2, body_nm / 2),
        silk_pin1_dot(Pt::new(-dot_coord, dot_coord), QFN_DOT_R),
    ];
    Ok(fp_def(
        format!(
            "QFN-{}_{:.2}mm",
            pins_per_side * 4,
            body_nm as f64 / MM as f64
        ),
        pads,
        rect_courtyard(outer_half, outer_half),
        graphics,
        Vec::new(),
        Some(900_000),
    ))
}

/// Parametric IPC-7351B SOT-23 footprint for 3, 5, or 6 pins.
pub fn sot23(pin_count: usize) -> Result<FootprintDef, String> {
    let (pad_w, coords): (Nm, Vec<(&str, Nm, Nm)>) = match pin_count {
        3 => (
            800_000,
            vec![
                ("1", -950_000, -1_100_000),
                ("2", 950_000, -1_100_000),
                ("3", 0, 1_100_000),
            ],
        ),
        5 => (
            600_000,
            vec![
                ("1", -950_000, -1_100_000),
                ("2", 0, -1_100_000),
                ("3", 950_000, -1_100_000),
                ("4", 950_000, 1_100_000),
                ("5", -950_000, 1_100_000),
            ],
        ),
        6 => (
            600_000,
            vec![
                ("1", -950_000, -1_100_000),
                ("2", 0, -1_100_000),
                ("3", 950_000, -1_100_000),
                ("4", 950_000, 1_100_000),
                ("5", 0, 1_100_000),
                ("6", -950_000, 1_100_000),
            ],
        ),
        other => {
            return Err(format!(
                "unsupported SOT-23 pin count {other} (expected 3, 5, or 6)"
            ));
        }
    };
    let pad_h = 1_000_000;
    let shape = PadShape::RoundRect {
        width: pad_w,
        height: pad_h,
        corner_radius: 75_000,
    };
    let pads = coords
        .into_iter()
        .map(|(name, x, y)| smd_pad(name, shape.clone(), Pt::new(x, y)))
        .collect();
    let graphics = vec![
        fab_rect(1_450_000, 800_000),
        silk_pin1_dot(Pt::new(-1_650_000, -1_100_000), 120_000),
    ];
    Ok(fp_def(
        format!("SOT-23-{pin_count}"),
        pads,
        rect_courtyard(1_700_000, 1_850_000),
        graphics,
        Vec::new(),
        Some(1_100_000),
    ))
}

/// Parametric single-row THT pin header; pin 1 sits at origin, pins step along -Y.
pub fn pin_header(pins: usize, pitch_nm: Nm) -> Result<FootprintDef, String> {
    pin_header_grid(1, pins, pitch_nm, None)
}

/// Parametric single-row or multi-row THT pin header; pin 1 sits at origin, rows step +X, pins -Y.
pub fn pin_header_grid(
    rows: usize,
    pins: usize,
    pitch_nm: Nm,
    row_pitch_nm: Option<Nm>,
) -> Result<FootprintDef, String> {
    if rows == 0 || pins == 0 {
        return Err("pin_header rows and pins must be >= 1".into());
    }
    if rows == 1 && row_pitch_nm.is_some() {
        return Err("pin_header row_pitch_nm is only valid when rows > 1".into());
    }
    let total_pads = rows
        .checked_mul(pins)
        .filter(|&n| n <= MAX_GENERATED_PADS)
        .ok_or_else(|| format!("pin_header pad count exceeds limit {MAX_GENERATED_PADS}"))?;
    if pitch_nm <= 0 {
        return Err("pin_header pitch_nm must be > 0".into());
    }
    let eff_row_pitch = row_pitch_nm.unwrap_or(pitch_nm);
    if eff_row_pitch <= 0 {
        return Err("pin_header row_pitch_nm must be > 0".into());
    }
    let min_pitch = pitch_nm.min(eff_row_pitch);
    let drill_nm = min_pitch
        .checked_mul(40)
        .map(|v| (v / 100).clamp(350_000, 1_100_000))
        .ok_or_else(|| "pin_header pitch_nm overflows i64".to_string())?;
    let pad_dia = (drill_nm + 700_000).min(min_pitch - 250_000);
    if pad_dia < drill_nm + 200_000 {
        return Err(format!(
            "pin_header pitch ({min_pitch} nm) too small for THT pad and annular ring"
        ));
    }
    let span_x = (rows as i64 - 1)
        .checked_mul(eff_row_pitch)
        .ok_or_else(|| "pin_header row span overflows i64".to_string())?;
    let span_y = (pins as i64 - 1)
        .checked_mul(pitch_nm)
        .ok_or_else(|| "pin_header pin span overflows i64".to_string())?;
    let pad_silk_clear = pad_dia / 2 + 280_000;
    let margin_x = (eff_row_pitch / 2)
        .checked_add(100_000)
        .ok_or_else(|| "pin_header pitch overflows i64".to_string())?
        .max(pad_silk_clear);
    let margin_y = (pitch_nm / 2)
        .checked_add(100_000)
        .ok_or_else(|| "pin_header pitch overflows i64".to_string())?
        .max(pad_silk_clear);
    let silk_left = -margin_x;
    let silk_right = span_x
        .checked_add(margin_x)
        .ok_or_else(|| "pin_header silk bounds overflow i64".to_string())?;
    let silk_top = margin_y;
    let silk_bot = span_y
        .checked_add(margin_y)
        .and_then(i64::checked_neg)
        .ok_or_else(|| "pin_header silk bounds overflow i64".to_string())?;
    let cl = silk_left
        .checked_sub(150_000)
        .ok_or_else(|| "pin_header courtyard overflows i64".to_string())?;
    let cr = silk_right
        .checked_add(150_000)
        .ok_or_else(|| "pin_header courtyard overflows i64".to_string())?;
    let cb = silk_bot
        .checked_sub(150_000)
        .ok_or_else(|| "pin_header courtyard overflows i64".to_string())?;
    let ct = silk_top
        .checked_add(150_000)
        .ok_or_else(|| "pin_header courtyard overflows i64".to_string())?;
    let mut pads = Vec::with_capacity(total_pads);
    for i in 0..pins {
        for r in 0..rows {
            let pin_num = i * rows + r + 1;
            let shape = if pin_num == 1 {
                PadShape::RoundRect {
                    width: pad_dia,
                    height: pad_dia,
                    corner_radius: pad_dia / 6,
                }
            } else {
                PadShape::Circle { diameter: pad_dia }
            };
            pads.push(PadDef {
                name: pin_num.to_string(),
                kind: PadKind::Tht,
                shape,
                pos: Pt::new((r as i64) * eff_row_pitch, -((i as i64) * pitch_nm)),
                rot_deg: 0.0,
                drill_nm: Some(drill_nm),
                drill_size_nm: None,
                layers: tht_layers(),
                mask_margin_nm: None,
                paste_margin_nm: None,
            });
        }
    }
    let crtyd = vec![
        Pt::new(cl, cb),
        Pt::new(cr, cb),
        Pt::new(cr, ct),
        Pt::new(cl, ct),
    ];
    let graphics = vec![Graphic::Rect {
        layer: "F.Silk".into(),
        min: Pt::new(silk_left, silk_bot),
        max: Pt::new(silk_right, silk_top),
        width: 120_000,
        fill: false,
    }];
    Ok(fp_def(
        format!(
            "PinHeader_{rows}x{pins:02}_P{:.2}mm",
            pitch_nm as f64 / MM as f64
        ),
        pads,
        crtyd,
        graphics,
        Vec::new(),
        Some(if pitch_nm <= 1_500_000 {
            5_000_000
        } else {
            8_500_000
        }),
    ))
}
