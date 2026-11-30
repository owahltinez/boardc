use std::collections::{BTreeMap, HashMap};
use std::fmt::Write as _;

use crate::erc::{net_def_pin_index, resolve_pad_net};
use crate::fab_drills::DrillSection;
use crate::fab_gerber::{pad_anchor_world, pad_world_shape_with_margin};
use crate::fab_ipc2581_dict::{DictBuilder, write_polygon_elem};
use crate::fab_silk::{SilkElement, for_each_silk_element, graphic_world_geom};
use crate::geom::{pad_copper_layers, pad_world_layers, remap_layer_for_side};
use crate::ir::{
    BoardIr, Graphic, Nm, PadDef, PadKind, PadShape, Placement, PourPoly, Pt, Side, Track,
    VSCORE_LAYER, Via, nm_to_mm, safe_slug,
};
use crate::shapes::ResolvedShape;
use crate::svg::xml_escape;

pub(crate) fn ipc2581_xform(pl_rot_deg: f64, pad_rot_deg: f64, side: Side) -> (f64, bool) {
    match side {
        Side::Top => ((pl_rot_deg + pad_rot_deg).rem_euclid(360.0), false),
        Side::Bottom => ((180.0 - pl_rot_deg + pad_rot_deg).rem_euclid(360.0), true),
    }
}

fn capsule_oval_params(a: Pt, b: Pt, diameter: Nm) -> (Pt, Nm, f64) {
    let mid = a.midpoint(b);
    let len = a.dist(b).round() as Nm + diameter;
    let ang = ((b.y - a.y) as f64)
        .atan2((b.x - a.x) as f64)
        .to_degrees()
        .rem_euclid(360.0);
    (mid, len, ang)
}

fn write_pad_feature(out: &mut String, pos: Pt, rot_deg: f64, mirror: bool, prim_id: &str) {
    out.push_str("          <Pad>\n");
    let _ = writeln!(
        out,
        "            <Xform rotation=\"{rot_deg:.2}\" mirror=\"{mirror}\"/>"
    );
    let _ = writeln!(
        out,
        "            <Location x=\"{:.4}\" y=\"{:.4}\"/>",
        nm_to_mm(pos.x),
        nm_to_mm(pos.y)
    );
    let _ = writeln!(out, "            <StandardPrimitiveRef id=\"{prim_id}\"/>");
    out.push_str("          </Pad>\n");
}

fn write_line_feature(out: &mut String, dict: &mut DictBuilder, a: Pt, b: Pt, width: Nm) {
    let lid = dict.line_desc(width);
    out.push_str("          <Features>\n");
    let _ = writeln!(
        out,
        "            <Line startX=\"{:.4}\" startY=\"{:.4}\" endX=\"{:.4}\" endY=\"{:.4}\"><LineDescRef id=\"{lid}\"/></Line>",
        nm_to_mm(a.x),
        nm_to_mm(a.y),
        nm_to_mm(b.x),
        nm_to_mm(b.y)
    );
    out.push_str("          </Features>\n");
}

fn write_contour_poly(out: &mut String, outer: &[Pt], holes: &[Vec<Pt>]) {
    if outer.len() < 3 {
        return;
    }
    out.push_str("          <Features>\n            <Contour>\n");
    write_polygon_elem(out, outer, "Polygon", "              ");
    for hole in holes {
        if hole.len() >= 3 {
            write_polygon_elem(out, hole, "Cutout", "              ");
        }
    }
    out.push_str("            </Contour>\n          </Features>\n");
}

fn write_resolved_shape_feature(
    out: &mut String,
    dict: &mut DictBuilder,
    shape: &ResolvedShape,
    anchor: Pt,
) {
    match shape {
        ResolvedShape::Circle { center, radius } if *radius > 0 => {
            let pid = dict.prim_circle(*radius * 2);
            write_pad_feature(out, *center, 0.0, false, pid);
        }
        ResolvedShape::Capsule { a, b, radius } if *radius > 0 => {
            let (mid, len, ang) = capsule_oval_params(*a, *b, *radius * 2);
            let pid = dict.prim_oval(len, *radius * 2);
            write_pad_feature(out, mid, ang, false, pid);
        }
        _ => {
            let poly = shape.to_polygon(16);
            if poly.len() >= 3 {
                let rel: Vec<Pt> = poly
                    .iter()
                    .map(|p| Pt::new(p.x - anchor.x, p.y - anchor.y))
                    .collect();
                let pid = dict.prim_for_shape(&PadShape::Poly { verts: rel });
                write_pad_feature(out, anchor, 0.0, false, pid);
            }
        }
    }
}

fn write_graphic_features(
    out: &mut String,
    dict: &mut DictBuilder,
    g: &Graphic,
    pl: Option<&Placement>,
) {
    let mut segs = Vec::new();
    if let Some(sh) = graphic_world_geom(g, pl, &mut segs) {
        match sh {
            ResolvedShape::Poly { verts, .. } => write_contour_poly(out, &verts, &[]),
            other => write_resolved_shape_feature(out, dict, &other, other.center()),
        }
    }
    for (a, b, w) in segs {
        write_line_feature(out, dict, a, b, w);
    }
}

pub(crate) fn drill_layer_name(sec: &DrillSection) -> String {
    match (&sec.span, sec.plated) {
        (None, true) => "DRILL_PTH".into(),
        (None, false) => "DRILL_NPTH".into(),
        (Some((l0, l1)), _) => format!("DRILL_{}_{}", safe_slug(l0), safe_slug(l1)),
    }
}

#[derive(Default)]
struct CopperNetBucket<'a> {
    pours: Vec<&'a PourPoly>,
    teardrops: Vec<&'a [Pt]>,
    tracks: Vec<&'a Track>,
    vias: Vec<&'a Via>,
    pads: Vec<(&'a Placement, &'a PadDef)>,
    graphics: Vec<(&'a Graphic, Option<&'a Placement>)>,
}

fn emit_wrapped_set(out: &mut String, layer_ref: &str, body: &str) {
    let _ = writeln!(
        out,
        "      <LayerFeature layerRef=\"{}\">",
        xml_escape(layer_ref)
    );
    if !body.is_empty() {
        out.push_str("        <Set>\n");
        out.push_str(body);
        out.push_str("        </Set>\n");
    }
    out.push_str("      </LayerFeature>\n");
}

pub(crate) fn write_all_layer_features(
    out: &mut String,
    board: &BoardIr,
    cu_layers: &[String],
    top_cu: &str,
    bot_cu: &str,
    drill_sections: &[DrillSection],
    dict: &mut DictBuilder,
) {
    let pin_index = net_def_pin_index(board);
    let layer_idx: HashMap<&str, usize> = cu_layers
        .iter()
        .enumerate()
        .map(|(i, l)| (l.as_str(), i))
        .collect();
    let mut buckets: Vec<BTreeMap<&str, CopperNetBucket<'_>>> =
        (0..cu_layers.len()).map(|_| BTreeMap::new()).collect();

    for fp in &board.filled_pours {
        if let Some(&idx) = layer_idx.get(fp.layer.as_str()) {
            let b = buckets[idx].entry(fp.net.as_str()).or_default();
            b.pours.extend(fp.polys.iter());
        }
    }
    for td in &board.filled_teardrops {
        if td.poly.len() >= 3
            && let Some(&idx) = layer_idx.get(td.layer.as_str())
        {
            buckets[idx]
                .entry(td.net.as_str())
                .or_default()
                .teardrops
                .push(td.poly.as_slice());
        }
    }
    for tr in &board.tracks {
        if let Some(&idx) = layer_idx.get(tr.layer.as_str()) {
            buckets[idx]
                .entry(tr.net.as_str())
                .or_default()
                .tracks
                .push(tr);
        }
    }
    for v in &board.vias {
        for (idx, lname) in cu_layers.iter().enumerate() {
            if v.touches_layer(lname, &board.layers) {
                buckets[idx].entry(v.net.as_str()).or_default().vias.push(v);
            }
        }
    }
    for pl in &board.placements {
        let Some(fp) = board.footprints.get(&pl.footprint) else {
            continue;
        };
        for pad in &fp.pads {
            if pad.kind == PadKind::Npth {
                continue;
            }
            let net = resolve_pad_net(pl, pad, &pin_index).unwrap_or("");
            for lname in pad_copper_layers(pad, pl.side, cu_layers) {
                if let Some(&idx) = layer_idx.get(lname.as_str()) {
                    buckets[idx].entry(net).or_default().pads.push((pl, pad));
                }
            }
        }
        for g in &fp.graphics {
            let mapped = remap_layer_for_side(g.layer(), pl.side);
            if let Some(&idx) = layer_idx.get(mapped.as_str()) {
                buckets[idx]
                    .entry("")
                    .or_default()
                    .graphics
                    .push((g, Some(pl)));
            }
        }
    }
    for g in &board.graphics {
        if let Some(&idx) = layer_idx.get(g.layer()) {
            buckets[idx].entry("").or_default().graphics.push((g, None));
        }
    }

    for (idx, layer) in cu_layers.iter().enumerate() {
        let _ = writeln!(
            out,
            "      <LayerFeature layerRef=\"{}\">",
            xml_escape(layer)
        );
        for (net, bucket) in &buckets[idx] {
            if net.is_empty() {
                out.push_str("        <Set>\n");
            } else {
                let _ = writeln!(out, "        <Set net=\"{}\">", xml_escape(net));
            }
            for poly in &bucket.pours {
                write_contour_poly(out, &poly.outer, &poly.holes);
            }
            for poly in &bucket.teardrops {
                write_contour_poly(out, poly, &[]);
            }
            for &(g, pl) in &bucket.graphics {
                write_graphic_features(out, dict, g, pl);
            }
            for tr in &bucket.tracks {
                write_line_feature(out, dict, tr.a, tr.b, tr.width);
            }
            for v in &bucket.vias {
                let pid = dict.prim_circle(v.diameter);
                write_pad_feature(out, v.pos, 0.0, false, pid);
            }
            for &(pl, pad) in &bucket.pads {
                let (rot, mirror) = ipc2581_xform(pl.rot_deg, pad.rot_deg, pl.side);
                let pid = dict.prim_for_shape(&pad.shape);
                write_pad_feature(out, pad_anchor_world(pad, pl), rot, mirror, pid);
            }
            out.push_str("        </Set>\n");
        }
        out.push_str("      </LayerFeature>\n");
    }

    let mut body = String::new();
    for side in [Side::Top, Side::Bottom] {
        let mask_name = side.mask_layer();
        let side_cu = match side {
            Side::Top => top_cu,
            Side::Bottom => bot_cu,
        };
        body.clear();
        for pl in &board.placements {
            let Some(fp) = board.footprints.get(&pl.footprint) else {
                continue;
            };
            for pad in &fp.pads {
                if !pad_world_layers(pad, pl.side, cu_layers)
                    .iter()
                    .any(|l| l == mask_name)
                {
                    continue;
                }
                let margin = pad.mask_margin_nm.unwrap_or(board.rules.mask_expansion_nm);
                if let Some(sh) = pad_world_shape_with_margin(pad, pl, margin) {
                    write_resolved_shape_feature(&mut body, dict, &sh, pad_anchor_world(pad, pl));
                }
            }
            for g in &fp.graphics {
                if remap_layer_for_side(g.layer(), pl.side) == mask_name {
                    write_graphic_features(&mut body, dict, g, Some(pl));
                }
            }
        }
        for g in &board.graphics {
            if g.layer() == mask_name {
                write_graphic_features(&mut body, dict, g, None);
            }
        }
        for v in &board.vias {
            if !v.tented && v.touches_layer(side_cu, &board.layers) {
                let dia = v.diameter + 2 * board.rules.mask_expansion_nm;
                if dia > 0 {
                    let pid = dict.prim_circle(dia);
                    write_pad_feature(&mut body, v.pos, 0.0, false, pid);
                }
            }
        }
        emit_wrapped_set(out, mask_name, &body);

        let paste_name = side.paste_layer();
        body.clear();
        for pl in &board.placements {
            if pl.dnp {
                continue;
            }
            let Some(fp) = board.footprints.get(&pl.footprint) else {
                continue;
            };
            for pad in &fp.pads {
                if pad.kind == PadKind::Smd
                    && pad_world_layers(pad, pl.side, cu_layers)
                        .iter()
                        .any(|l| l == paste_name)
                {
                    let margin = pad.paste_margin_nm.unwrap_or(board.rules.paste_margin_nm);
                    if let Some(sh) = pad_world_shape_with_margin(pad, pl, margin) {
                        write_resolved_shape_feature(
                            &mut body,
                            dict,
                            &sh,
                            pad_anchor_world(pad, pl),
                        );
                    }
                }
            }
            for g in &fp.graphics {
                if remap_layer_for_side(g.layer(), pl.side) == paste_name {
                    write_graphic_features(&mut body, dict, g, Some(pl));
                }
            }
        }
        for g in &board.graphics {
            if g.layer() == paste_name {
                write_graphic_features(&mut body, dict, g, None);
            }
        }
        emit_wrapped_set(out, paste_name, &body);

        let silk_name = side.silk_layer();
        body.clear();
        for_each_silk_element(board, side, &board.fab, |el| match el {
            SilkElement::Graphic { pl, graphic, .. } => {
                write_graphic_features(&mut body, dict, graphic, pl.map(|(_, p)| p));
            }
            SilkElement::Pin1Dot { center, radius, .. } => {
                let pid = dict.prim_circle(radius * 2);
                write_pad_feature(&mut body, center, 0.0, false, pid);
            }
            SilkElement::Refdes {
                segs, stroke_nm, ..
            } => {
                for (a, b) in segs {
                    write_line_feature(&mut body, dict, a, b, stroke_nm);
                }
            }
        });
        emit_wrapped_set(out, silk_name, &body);
    }

    if board.has_vscore() {
        body.clear();
        for g in &board.graphics {
            if g.layer() == VSCORE_LAYER {
                write_graphic_features(&mut body, dict, g, None);
            }
        }
        emit_wrapped_set(out, VSCORE_LAYER, &body);
    }

    body.clear();
    for poly in std::iter::once(&board.outline).chain(board.cutouts.iter()) {
        for i in 0..poly.len() {
            write_line_feature(&mut body, dict, poly[i], poly[(i + 1) % poly.len()], 50_000);
        }
    }
    emit_wrapped_set(out, "Edge.Cuts", &body);

    for sec in drill_sections {
        let lname = drill_layer_name(sec);
        let plating = if sec.plated { "PLATED" } else { "NONPLATED" };
        body.clear();
        for (i, (dia, pt)) in sec.flat_holes().into_iter().enumerate() {
            let _ = writeln!(
                body,
                "          <Hole name=\"H{}\" diameter=\"{:.4}\" platingStatus=\"{plating}\" x=\"{:.4}\" y=\"{:.4}\"/>",
                i + 1,
                nm_to_mm(dia),
                nm_to_mm(pt.x),
                nm_to_mm(pt.y)
            );
        }
        for (i, (dia, a, b)) in sec.flat_slots().into_iter().enumerate() {
            let (mid, len, ang) = capsule_oval_params(a, b, dia);
            let pid = dict.prim_oval(len, dia);
            let _ = writeln!(
                body,
                "          <SlotCavity name=\"S{}\" platingStatus=\"{plating}\"><Xform rotation=\"{ang:.2}\"/><Location x=\"{:.4}\" y=\"{:.4}\"/><StandardPrimitiveRef id=\"{pid}\"/></SlotCavity>",
                i + 1,
                nm_to_mm(mid.x),
                nm_to_mm(mid.y)
            );
        }
        emit_wrapped_set(out, &lname, &body);
    }
}
