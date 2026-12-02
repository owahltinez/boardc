use std::collections::BTreeMap;
use std::fmt::Write as _;

use crate::ir::{BoardIr, PinType};
use crate::schematic_extract::{build_electrical_rows, extract_schematic_data};
use crate::schematic_layout::{
    BOLD10_CHAR_W, FIRST_PIN_Y, PIN_ROW_H, RouteSeg, STUB_LEN, layout_group,
};
use crate::svg::xml_escape;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum PinSide {
    Left,
    Right,
}

impl PinSide {
    fn dir(self) -> f64 {
        if self == Self::Left { -1.0 } else { 1.0 }
    }

    fn out_anchor(self) -> &'static str {
        if self == Self::Left { "end" } else { "start" }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum NetRole {
    Ground,
    Power,
    LocalWired,
    GlobalFlag,
}

#[derive(Debug, Clone)]
pub(crate) struct SchPin {
    pub num: String,
    pub label: Option<String>,
    pub pin_type: Option<PinType>,
    pub net: Option<String>,
}

#[derive(Debug, Clone)]
pub(crate) struct SchComponent {
    pub refdes: String,
    pub value: String,
    pub footprint: String,
    pub dnp: bool,
    pub left_pins: Vec<SchPin>,
    pub right_pins: Vec<SchPin>,
}

#[derive(Debug, Clone)]
pub(crate) struct SchGroup {
    pub title: String,
    pub has_frame: bool,
    pub is_subcircuit: bool,
    pub comp_indices: Vec<usize>,
}

#[derive(Debug, Clone)]
pub(crate) struct NetMeta {
    pub role: NetRole,
    pub tag: Option<String>,
    pub color: &'static str,
    pub pin_count: usize,
}

pub(crate) fn pin_type_badge(pt: Option<PinType>) -> &'static str {
    match pt {
        Some(PinType::In) => "IN",
        Some(PinType::Out) => "OUT",
        Some(PinType::Bidir) => "IO",
        Some(PinType::Tri) => "TRI",
        Some(PinType::OpenCollector) => "OD",
        Some(PinType::OpenEmitter) => "OE",
        Some(PinType::PowerIn) => "PWR",
        Some(PinType::PowerOut) => "PWRO",
        Some(PinType::Nc) => "NC",
        _ => "",
    }
}

fn format_net_label(label: &str, tag: Option<&str>) -> String {
    match tag {
        Some(t) => format!("{label} ({t})"),
        None => label.to_string(),
    }
}

fn render_gnd_symbol(out: &mut String, x: f64, y: f64, side: PinSide, label: &str) {
    let dir = side.dir();
    let gx = x + dir * 6.0;
    let (y1, y2, y3) = (y + 5.0, y + 8.0, y + 11.0);
    let (x1a, x1b, x2a, x2b, x3a, x3b) =
        (gx - 9.0, gx + 9.0, gx - 6.0, gx + 6.0, gx - 3.0, gx + 3.0);
    let (tx, ty, anc, esc) = (
        gx + dir * 11.0,
        y + 3.5,
        side.out_anchor(),
        xml_escape(label),
    );
    let _ = writeln!(
        out,
        r##"    <path d="M{x:.1},{y:.1} H{gx:.1} V{y1:.1} M{x1a:.1},{y1:.1} H{x1b:.1} M{x2a:.1},{y2:.1} H{x2b:.1} M{x3a:.1},{y3:.1} H{x3b:.1}" fill="none" stroke="#15803d" stroke-width="1.6" />"##
    );
    let _ = writeln!(
        out,
        r##"    <text x="{tx:.1}" y="{ty:.1}" text-anchor="{anc}" fill="#15803d" font-size="10.5" font-weight="700">{esc}</text>"##
    );
}

fn render_power_symbol(
    out: &mut String,
    x: f64,
    y: f64,
    side: PinSide,
    label: &str,
    tag: Option<&str>,
) {
    let dir = side.dir();
    let px = x + dir * 7.0;
    let (py, x0, x1) = (y - 7.0, px - 8.0, px + 8.0);
    let (tx, ty, anc, esc) = (
        px + dir * 11.0,
        y + 3.5,
        side.out_anchor(),
        xml_escape(&format_net_label(label, tag)),
    );
    let _ = writeln!(
        out,
        r##"    <path d="M{x:.1},{y:.1} H{px:.1} V{py:.1}" fill="none" stroke="#dc2626" stroke-width="1.6" />"##
    );
    let _ = writeln!(
        out,
        r##"    <line x1="{x0:.1}" y1="{py:.1}" x2="{x1:.1}" y2="{py:.1}" stroke="#dc2626" stroke-width="2.4" stroke-linecap="round" />"##
    );
    let _ = writeln!(
        out,
        r##"    <text x="{tx:.1}" y="{ty:.1}" text-anchor="{anc}" fill="#dc2626" font-size="10.5" font-weight="700">{esc}</text>"##
    );
}

fn render_net_flag(
    out: &mut String,
    x: f64,
    y: f64,
    side: PinSide,
    label: &str,
    tag: Option<&str>,
    color: &str,
) {
    let full = format_net_label(label, tag);
    let text_w = (full.chars().count().max(1) as f64) * BOLD10_CHAR_W + 14.0;
    let neck = x + side.dir() * 6.0;
    let far = neck + side.dir() * text_w;
    let (y0, y1, tx, ty, esc) = (
        y - 7.5,
        y + 7.5,
        (neck + far) * 0.5,
        y + 3.5,
        xml_escape(&full),
    );
    let _ = writeln!(
        out,
        r##"    <polygon points="{x:.1},{y:.1} {neck:.1},{y0:.1} {far:.1},{y0:.1} {far:.1},{y1:.1} {neck:.1},{y1:.1}" fill="#ffffff" stroke="{color}" stroke-width="1.3" />"##
    );
    let _ = writeln!(
        out,
        r#"    <text x="{tx:.1}" y="{ty:.1}" text-anchor="middle" fill="{color}" font-size="10" font-weight="700">{esc}</text>"#
    );
}

fn render_nc_marker(out: &mut String, x: f64, y: f64, side: PinSide, is_nc: bool) {
    let r = 3.5;
    let (x0, x1, y0, y1) = (x - r, x + r, y - r, y + r);
    let _ = writeln!(
        out,
        r##"    <path d="M{x0:.1},{y0:.1} L{x1:.1},{y1:.1} M{x0:.1},{y1:.1} L{x1:.1},{y0:.1}" stroke="#94a3b8" stroke-width="1.3" />"##
    );
    if is_nc {
        let (tx, ty, anc) = (x + side.dir() * 7.0, y + 3.0, side.out_anchor());
        let _ = writeln!(
            out,
            r##"    <text x="{tx:.1}" y="{ty:.1}" text-anchor="{anc}" fill="#94a3b8" font-size="9">NC</text>"##
        );
    }
}

fn render_wire_routes(out: &mut String, gi: usize, gx: f64, gy: f64, routes: &[RouteSeg]) {
    if routes.is_empty() {
        return;
    }
    let _ = writeln!(
        out,
        r#"  <g id="local_wires_{gi}" transform="translate({gx:.1},{gy:.1})">"#
    );
    for r in routes {
        let col = r.color;
        for &(ax, ay, bx, by) in &r.segments {
            let _ = writeln!(
                out,
                r#"    <path d="M{ax:.1},{ay:.1} L{bx:.1},{by:.1}" fill="none" stroke="{col}" stroke-width="1.6" stroke-linecap="round" stroke-linejoin="round" />"#
            );
        }
        for &(jx, jy) in &r.junctions {
            let _ = writeln!(
                out,
                r#"    <circle cx="{jx:.1}" cy="{jy:.1}" r="3.0" fill="{col}" />"#
            );
        }
        let lw = (r.label.chars().count().max(1) as f64) * BOLD10_CHAR_W + 8.0;
        let (lx, ly) = r.label_pos;
        let (rx, ry, esc) = (lx - lw * 0.5, ly - 9.5, xml_escape(&r.label));
        let _ = writeln!(
            out,
            r##"    <rect x="{rx:.1}" y="{ry:.1}" width="{lw:.1}" height="13.0" rx="2" fill="#ffffff" fill-opacity="0.92" />"##
        );
        let _ = writeln!(
            out,
            r#"    <text x="{lx:.1}" y="{ly:.1}" text-anchor="middle" fill="{col}" font-size="10" font-weight="700">{esc}</text>"#
        );
    }
    out.push_str("  </g>\n");
}

fn render_component(
    out: &mut String,
    c: &SchComponent,
    bx: f64,
    by: f64,
    bw: f64,
    bh: f64,
    nets: &BTreeMap<String, NetMeta>,
) {
    let (stroke, fill, dash) = if c.dnp {
        ("#94a3b8", "#f8fafc", r#" stroke-dasharray="5,3""#)
    } else {
        ("#1e293b", "#fefce8", "")
    };
    let _ = writeln!(
        out,
        r#"  <g class="component" data-refdes="{}">"#,
        xml_escape(&c.refdes)
    );
    let _ = writeln!(
        out,
        r#"    <rect x="{bx:.1}" y="{by:.1}" width="{bw:.1}" height="{bh:.1}" rx="4" fill="{fill}" stroke="{stroke}" stroke-width="1.6"{dash} />"#
    );
    let (sep_y, bx2, cx) = (by + 44.0, bx + bw, bx + bw * 0.5);
    let _ = writeln!(
        out,
        r##"    <line x1="{bx:.1}" y1="{sep_y:.1}" x2="{bx2:.1}" y2="{sep_y:.1}" stroke="#cbd5e1" stroke-width="1.0" />"##
    );
    let dnp_tag = if c.dnp {
        r##" <tspan fill="#dc2626">[DNP]</tspan>"##
    } else {
        ""
    };
    let (y_ref, esc_ref) = (by + 16.0, xml_escape(&c.refdes));
    let _ = writeln!(
        out,
        r##"    <text x="{cx:.1}" y="{y_ref:.1}" text-anchor="middle" fill="#0f172a" font-size="12.5" font-weight="700">{esc_ref}{dnp_tag}</text>"##
    );
    if !c.value.is_empty() {
        let (y_val, esc_val) = (by + 29.0, xml_escape(&c.value));
        let _ = writeln!(
            out,
            r##"    <text x="{cx:.1}" y="{y_val:.1}" text-anchor="middle" fill="#334155" font-size="10.5">{esc_val}</text>"##
        );
    }
    let (y_fp, esc_fp) = (by + 40.0, xml_escape(&c.footprint));
    let _ = writeln!(
        out,
        r##"    <text x="{cx:.1}" y="{y_fp:.1}" text-anchor="middle" fill="#64748b" font-size="9.5">{esc_fp}</text>"##
    );

    let draw_pins = |out: &mut String, pins: &[SchPin], side: PinSide| {
        let dir = side.dir();
        let (x_edge, lbl_anchor) = if side == PinSide::Left {
            (bx, "start")
        } else {
            (bx + bw, "end")
        };
        let x_stub = x_edge + dir * STUB_LEN;
        let (x_num, x_lbl, num_anc) = (x_edge + dir * 4.0, x_edge - dir * 6.0, side.out_anchor());
        for (pi, p) in pins.iter().enumerate() {
            let py = by + FIRST_PIN_Y + (pi as f64) * PIN_ROW_H;
            let (py_num, py_lbl, esc_num) = (py - 3.5, py + 3.5, xml_escape(&p.num));
            let _ = writeln!(
                out,
                r#"    <line x1="{x_edge:.1}" y1="{py:.1}" x2="{x_stub:.1}" y2="{py:.1}" stroke="{stroke}" stroke-width="1.4" />"#
            );
            let _ = writeln!(
                out,
                r##"    <text x="{x_num:.1}" y="{py_num:.1}" text-anchor="{num_anc}" fill="#475569" font-size="9.5">{esc_num}</text>"##
            );
            let badge = pin_type_badge(p.pin_type);
            let inside = match (&p.label, badge.is_empty()) {
                (Some(lbl), true) => lbl.clone(),
                (Some(lbl), false) if side == PinSide::Left => format!("{lbl} [{badge}]"),
                (Some(lbl), false) => format!("[{badge}] {lbl}"),
                (None, false) => format!("[{badge}]"),
                (None, true) => String::new(),
            };
            if !inside.is_empty() {
                let esc_in = xml_escape(&inside);
                let _ = writeln!(
                    out,
                    r##"    <text x="{x_lbl:.1}" y="{py_lbl:.1}" text-anchor="{lbl_anchor}" fill="#0f172a" font-size="10">{esc_in}</text>"##
                );
            }
            match &p.net {
                Some(net) => {
                    if let Some(meta) = nets.get(net) {
                        match meta.role {
                            NetRole::Ground => render_gnd_symbol(out, x_stub, py, side, net),
                            NetRole::Power => {
                                render_power_symbol(out, x_stub, py, side, net, meta.tag.as_deref())
                            }
                            NetRole::GlobalFlag => render_net_flag(
                                out,
                                x_stub,
                                py,
                                side,
                                net,
                                meta.tag.as_deref(),
                                meta.color,
                            ),
                            NetRole::LocalWired => {}
                        }
                    }
                }
                None => render_nc_marker(out, x_stub, py, side, p.pin_type == Some(PinType::Nc)),
            }
        }
    };
    draw_pins(out, &c.left_pins, PinSide::Left);
    draw_pins(out, &c.right_pins, PinSide::Right);
    out.push_str("  </g>\n");
}

type ElecRow<'a> = (&'a str, &'a str, String, String, String, usize);

fn render_electrical_table(out: &mut String, rows: &[ElecRow<'_>], x: f64, y: f64, w: f64) {
    let row_h = 20.0;
    let total_h = 28.0 + 22.0 + (rows.len() as f64) * row_h + 8.0;
    out.push_str("  <g id=\"electrical_summary\">\n");
    let _ = writeln!(
        out,
        r##"    <rect x="{x:.1}" y="{y:.1}" width="{w:.1}" height="{total_h:.1}" rx="4" fill="#f8fafc" stroke="#cbd5e1" stroke-width="1.2" />"##
    );
    let (tx0, ty0, hy) = (x + 12.0, y + 18.0, y + 40.0);
    let _ = writeln!(
        out,
        r##"    <text x="{tx0:.1}" y="{ty0:.1}" fill="#0f172a" font-size="12" font-weight="700">Electrical Net Constraints</text>"##
    );
    let cols = [0.0, 0.28, 0.46, 0.64, 0.80, 0.92];
    for (hi, h) in [
        "Net",
        "Class",
        "Voltage",
        "Max Current",
        "Temp Rise",
        "Pins",
    ]
    .iter()
    .enumerate()
    {
        let hx = x + 12.0 + cols[hi] * (w - 24.0);
        let _ = writeln!(
            out,
            r##"    <text x="{hx:.1}" y="{hy:.1}" fill="#475569" font-size="10.5" font-weight="700">{h}</text>"##
        );
    }
    for (ri, (name, cls, volt, cur, dt, pins)) in rows.iter().enumerate() {
        let ry = hy + 20.0 + (ri as f64) * row_h;
        let (lx1, lx2, ly) = (x + 8.0, x + w - 8.0, ry - 13.0);
        let _ = writeln!(
            out,
            r##"    <line x1="{lx1:.1}" y1="{ly:.1}" x2="{lx2:.1}" y2="{ly:.1}" stroke="#e2e8f0" stroke-width="0.8" />"##
        );
        let pin_str = pins.to_string();
        for (ci, val) in [
            *name,
            *cls,
            volt.as_str(),
            cur.as_str(),
            dt.as_str(),
            &pin_str,
        ]
        .iter()
        .enumerate()
        {
            let (vx, esc) = (x + 12.0 + cols[ci] * (w - 24.0), xml_escape(val));
            let _ = writeln!(
                out,
                r##"    <text x="{vx:.1}" y="{ry:.1}" fill="#0f172a" font-size="10.5">{esc}</text>"##
            );
        }
    }
    out.push_str("  </g>\n");
}

/// Renders a deterministic visual schematic SVG of the board's logical connectivity and subcircuits.
pub fn render_schematic_svg(board: &BoardIr) -> String {
    let (comps, groups, nets) = extract_schematic_data(board);
    let layouts: Vec<_> = groups
        .iter()
        .map(|g| layout_group(&comps, g, &nets))
        .collect();
    let content_w = layouts.iter().map(|g| g.width).fold(520.0_f64, f64::max);
    let (margin, header_h) = (24.0, 54.0);
    let total_w = content_w + 2.0 * margin;
    let groups_start_y = margin + header_h + 16.0;
    let groups_h: f64 = if layouts.is_empty() {
        60.0
    } else {
        layouts.iter().map(|g| g.height + 24.0).sum()
    };
    let table_y = groups_start_y + groups_h;
    let elec_rows = build_electrical_rows(board, &nets);
    let table_h = if elec_rows.is_empty() {
        0.0
    } else {
        58.0 + (elec_rows.len() as f64) * 20.0 + 16.0
    };
    let total_h = (table_y + table_h + margin).max(200.0);
    let sub_count = groups.iter().filter(|g| g.is_subcircuit).count();
    let subtitle = format!(
        "Rev {} | {} components, {} nets, {sub_count} subcircuits",
        board.effective_revision(),
        comps.len(),
        nets.len()
    );
    let scale = (3200.0 / total_w.max(total_h)).min(1.0);
    let (px_w, px_h) = ((total_w * scale).max(1.0), (total_h * scale).max(1.0));
    let (esc_title, esc_sub) = (xml_escape(board.effective_title()), xml_escape(&subtitle));
    let (hx, hy1, hy2) = (margin + 14.0, margin + 24.0, margin + 43.0);

    let mut out = String::new();
    let _ = writeln!(
        out,
        "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 {total_w:.1} {total_h:.1}\" width=\"{px_w:.0}px\" height=\"{px_h:.0}px\" font-family=\"monospace\">\n  <title>{esc_title}</title>\n  <rect x=\"0\" y=\"0\" width=\"{total_w:.1}\" height=\"{total_h:.1}\" fill=\"#ffffff\" />\n  <rect x=\"{margin:.1}\" y=\"{margin:.1}\" width=\"{content_w:.1}\" height=\"{header_h:.1}\" rx=\"4\" fill=\"#f8fafc\" stroke=\"#1e293b\" stroke-width=\"1.4\" />\n  <text x=\"{hx:.1}\" y=\"{hy1:.1}\" fill=\"#0f172a\" font-size=\"16\" font-weight=\"700\">{esc_title}</text>\n  <text x=\"{hx:.1}\" y=\"{hy2:.1}\" fill=\"#475569\" font-size=\"11.5\">{esc_sub}</text>"
    );

    if comps.is_empty() {
        let (ex, ey) = (total_w * 0.5, margin + header_h + 44.0);
        let _ = writeln!(
            out,
            r##"  <text x="{ex:.1}" y="{ey:.1}" text-anchor="middle" fill="#64748b" font-size="13">No components placed</text>"##
        );
    } else {
        let mut gy = groups_start_y;
        for (gi, gl) in layouts.iter().enumerate() {
            let grp = &groups[gi];
            if grp.has_frame {
                let (gh, tx, ty, esc_g) =
                    (gl.height, margin + 12.0, gy + 17.0, xml_escape(&grp.title));
                let _ = writeln!(
                    out,
                    r#"  <g id="subcircuit_{gi}" data-subcircuit="{esc_g}">"#
                );
                let _ = writeln!(
                    out,
                    r##"    <rect x="{margin:.1}" y="{gy:.1}" width="{content_w:.1}" height="{gh:.1}" rx="6" fill="#f8fafc" fill-opacity="0.45" stroke="#64748b" stroke-width="1.4" stroke-dasharray="6,4" />"##
                );
                let _ = writeln!(
                    out,
                    r##"    <rect x="{margin:.1}" y="{gy:.1}" width="{content_w:.1}" height="26.0" rx="6" fill="#e2e8f0" stroke="#64748b" stroke-width="1.0" />"##
                );
                let _ = writeln!(
                    out,
                    r##"    <text x="{tx:.1}" y="{ty:.1}" fill="#0f172a" font-size="12" font-weight="700">{esc_g}</text>"##
                );
            }
            render_wire_routes(&mut out, gi, margin, gy, &gl.routes);
            for cb in &gl.boxes {
                render_component(
                    &mut out,
                    &comps[cb.comp_idx],
                    margin + cb.x,
                    gy + cb.y,
                    cb.w,
                    cb.h,
                    &nets,
                );
            }
            if grp.has_frame {
                out.push_str("  </g>\n");
            }
            gy += gl.height + 24.0;
        }
    }

    if !elec_rows.is_empty() {
        render_electrical_table(&mut out, &elec_rows, margin, table_y, content_w);
    }

    out.push_str("</svg>\n");
    out
}
