use std::collections::{BTreeMap, BTreeSet, HashSet};
use std::fmt::Write as _;
use std::fs;
use std::path::Path;

use crate::fab_bom::{footprint_mount_type, placement_comment};
use crate::fab_drills::collect_drill_sections;
use crate::fab_ipc2581_dict::{DictBuilder, write_polygon_elem};
use crate::fab_ipc2581_features::{drill_layer_name, ipc2581_xform, write_all_layer_features};
use crate::ir::{
    BBoxNm, BoardIr, LayerKind, Pt, SOLDER_MASK_THICKNESS_NM, Side, VSCORE_LAYER, nm_to_mm,
    safe_slug,
};
use crate::shapes::fp_pads_local_bbox;
use crate::svg::xml_escape;

fn resolve_outer_cu_layers<'a>(board: &'a BoardIr, cu_layers: &'a [String]) -> (&'a str, &'a str) {
    let top_cu = board
        .layers
        .iter()
        .find(|l| l.side == Some(Side::Top))
        .map(|l| l.name.as_str())
        .or_else(|| cu_layers.first().map(String::as_str))
        .unwrap_or("F.Cu");
    let bot_cu = board
        .layers
        .iter()
        .find(|l| l.side == Some(Side::Bottom))
        .map(|l| l.name.as_str())
        .or_else(|| {
            if cu_layers.len() > 1 {
                cu_layers.last().map(String::as_str)
            } else {
                cu_layers.first().map(String::as_str)
            }
        })
        .unwrap_or("B.Cu");
    (top_cu, bot_cu)
}

fn write_bom_section(
    out: &mut String,
    board: &BoardIr,
    step_name: &str,
    top_cu: &str,
    bot_cu: &str,
) {
    let bom_name = format!("{step_name}_BOM");
    let _ = writeln!(out, "  <Bom name=\"{}\">", xml_escape(&bom_name));
    let _ = writeln!(
        out,
        "    <BomHeader assembly=\"{}\" revision=\"{}\" affect=\"TRUE\"/>",
        xml_escape(&board.name),
        xml_escape(board.effective_revision())
    );

    #[derive(PartialEq, Eq, PartialOrd, Ord)]
    struct Key<'a> {
        comment: &'a str,
        footprint: &'a str,
        mpn: &'a str,
        lcsc: &'a str,
        dnp: bool,
    }
    let mut groups: BTreeMap<Key<'_>, Vec<&crate::ir::Placement>> = BTreeMap::new();
    for pl in &board.placements {
        if pl.exclude_from_bom {
            continue;
        }
        let key = Key {
            comment: placement_comment(pl),
            footprint: &pl.footprint,
            mpn: pl.mpn.as_deref().unwrap_or(""),
            lcsc: pl.lcsc.as_deref().unwrap_or(""),
            dnp: pl.dnp,
        };
        groups.entry(key).or_default().push(pl);
    }

    for (k, mut pls) in groups {
        pls.sort_by(|a, b| a.refdes.cmp(&b.refdes));
        let oem_ref = if k.mpn.is_empty() { k.footprint } else { k.mpn };
        let _ = writeln!(
            out,
            "    <BomItem OEMDesignNumberRef=\"{}\" quantity=\"{}\" category=\"ELECTRICAL\" internalPartNumber=\"{}\" description=\"{}\">",
            xml_escape(oem_ref),
            pls.len(),
            xml_escape(k.lcsc),
            xml_escape(k.comment)
        );
        for pl in pls {
            let pop = if pl.dnp { "false" } else { "true" };
            let layer_ref = match pl.side {
                Side::Top => top_cu,
                Side::Bottom => bot_cu,
            };
            if board.footprints.contains_key(&pl.footprint) {
                let _ = writeln!(
                    out,
                    "      <RefDes name=\"{}\" packageRef=\"{}\" populate=\"{pop}\" layerRef=\"{}\"/>",
                    xml_escape(&pl.refdes),
                    xml_escape(&pl.footprint),
                    xml_escape(layer_ref)
                );
            } else {
                let _ = writeln!(
                    out,
                    "      <RefDes name=\"{}\" populate=\"{pop}\" layerRef=\"{}\"/>",
                    xml_escape(&pl.refdes),
                    xml_escape(layer_ref)
                );
            }
        }
        out.push_str("      <Characteristics category=\"ELECTRICAL\">\n");
        let _ = writeln!(
            out,
            "        <Textual definitionSource=\"boardc\" textualCharacteristicName=\"Value\" textualCharacteristicValue=\"{}\"/>",
            xml_escape(k.comment)
        );
        if !k.mpn.is_empty() {
            let _ = writeln!(
                out,
                "        <Textual definitionSource=\"boardc\" textualCharacteristicName=\"MPN\" textualCharacteristicValue=\"{}\"/>",
                xml_escape(k.mpn)
            );
        }
        if !k.lcsc.is_empty() {
            let _ = writeln!(
                out,
                "        <Textual definitionSource=\"boardc\" textualCharacteristicName=\"LCSC\" textualCharacteristicValue=\"{}\"/>",
                xml_escape(k.lcsc)
            );
        }
        out.push_str("      </Characteristics>\n");
        out.push_str("    </BomItem>\n");
    }
    out.push_str("  </Bom>\n");
}

fn write_ecad_section(
    board: &BoardIr,
    step_name: &str,
    cu_layers: &[String],
    top_cu: &str,
    bot_cu: &str,
    dict: &mut DictBuilder,
) -> (String, Vec<String>) {
    let mut out = String::new();
    let drill_sections = collect_drill_sections(board, cu_layers);
    let has_vscore = board.has_vscore();
    let (copper_t, diel_t) = board.resolved_stackup_thicknesses();
    let (diel_er, diel_tan) = board.resolved_dielectric_props();
    let mut declared_layers: Vec<String> = Vec::new();

    let _ = writeln!(out, "  <Ecad name=\"{}\">", xml_escape(&board.name));
    out.push_str("    <CadHeader units=\"MILLIMETER\"/>\n");
    out.push_str("    <CadData>\n");

    for (idx, layer_name) in cu_layers.iter().enumerate() {
        let side = if idx == 0 {
            "TOP"
        } else if idx + 1 == cu_layers.len() {
            "BOTTOM"
        } else {
            "INTERNAL"
        };
        let func = board
            .layers
            .iter()
            .find(|l| &l.name == layer_name)
            .map(|l| match l.kind {
                LayerKind::Signal => "SIGNAL",
                LayerKind::Plane => "PLANE",
                LayerKind::Mixed => "MIXED",
            })
            .unwrap_or("SIGNAL");
        let _ = writeln!(
            out,
            "      <Layer name=\"{}\" layerFunction=\"{func}\" side=\"{side}\" polarity=\"POSITIVE\"/>",
            xml_escape(layer_name)
        );
        declared_layers.push(layer_name.clone());
    }
    for (name, func, side, pol) in [
        (Side::Top.mask_layer(), "SOLDERMASK", "TOP", "NEGATIVE"),
        (
            Side::Bottom.mask_layer(),
            "SOLDERMASK",
            "BOTTOM",
            "NEGATIVE",
        ),
        (Side::Top.paste_layer(), "SOLDERPASTE", "TOP", "POSITIVE"),
        (
            Side::Bottom.paste_layer(),
            "SOLDERPASTE",
            "BOTTOM",
            "POSITIVE",
        ),
        (Side::Top.silk_layer(), "SILKSCREEN", "TOP", "POSITIVE"),
        (
            Side::Bottom.silk_layer(),
            "SILKSCREEN",
            "BOTTOM",
            "POSITIVE",
        ),
        ("Edge.Cuts", "ROUT", "ALL", "POSITIVE"),
    ] {
        let _ = writeln!(
            out,
            "      <Layer name=\"{name}\" layerFunction=\"{func}\" side=\"{side}\" polarity=\"{pol}\"/>"
        );
        declared_layers.push(name.into());
    }
    if has_vscore {
        let _ = writeln!(
            out,
            "      <Layer name=\"{VSCORE_LAYER}\" layerFunction=\"VCUT\" side=\"ALL\" polarity=\"POSITIVE\"/>"
        );
        declared_layers.push(VSCORE_LAYER.into());
    }
    for i in 0..diel_t.len() {
        let dname = format!("DIEL_{}", i + 1);
        let _ = writeln!(
            out,
            "      <Layer name=\"{dname}\" layerFunction=\"DIELCORE\" side=\"INTERNAL\" polarity=\"POSITIVE\"/>"
        );
        declared_layers.push(dname);
    }
    for sec in &drill_sections {
        let dname = drill_layer_name(sec);
        let (from_l, to_l) = sec
            .span
            .as_ref()
            .map_or((top_cu, bot_cu), |(a, b)| (a.as_str(), b.as_str()));
        let _ = writeln!(
            out,
            "      <Layer name=\"{dname}\" layerFunction=\"DRILL\" side=\"ALL\" polarity=\"POSITIVE\"><Span fromLayer=\"{}\" toLayer=\"{}\"/></Layer>",
            xml_escape(from_l),
            xml_escape(to_l)
        );
        declared_layers.push(dname);
    }

    let overall_mm = nm_to_mm(board.effective_board_thickness_nm());
    let finish_attr = board.stackup.finish_trimmed().unwrap_or("None");
    let _ = writeln!(
        out,
        "      <Stackup name=\"PRIMARY\" overallThickness=\"{overall_mm:.4}\">"
    );
    let _ = writeln!(
        out,
        "        <StackupGroup name=\"PRIMARY\" thickness=\"{overall_mm:.4}\">"
    );
    let _ = writeln!(
        out,
        "          <StackupLayer layerOrGroupRef=\"F.Mask\" thickness=\"{:.4}\"/>",
        nm_to_mm(SOLDER_MASK_THICKNESS_NM)
    );
    for (idx, &(cname, cthick)) in copper_t.iter().enumerate() {
        let fin = if idx == 0 || idx + 1 == copper_t.len() {
            format!(" finish=\"{}\"", xml_escape(finish_attr))
        } else {
            String::new()
        };
        let _ = writeln!(
            out,
            "          <StackupLayer layerOrGroupRef=\"{}\" thickness=\"{:.4}\"{fin}/>",
            xml_escape(cname),
            nm_to_mm(cthick)
        );
        if let Some(&dt) = diel_t.get(idx) {
            let _ = writeln!(
                out,
                "          <StackupLayer layerOrGroupRef=\"DIEL_{}\" thickness=\"{:.4}\" dielectricConstant=\"{:.4}\" lossTangent=\"{:.4}\"/>",
                idx + 1,
                nm_to_mm(dt),
                diel_er[idx],
                diel_tan[idx]
            );
        }
    }
    let _ = writeln!(
        out,
        "          <StackupLayer layerOrGroupRef=\"B.Mask\" thickness=\"{:.4}\"/>",
        nm_to_mm(SOLDER_MASK_THICKNESS_NM)
    );
    out.push_str("        </StackupGroup>\n      </Stackup>\n");

    let _ = writeln!(out, "      <Step name=\"{}\">", xml_escape(step_name));
    out.push_str("        <Datum x=\"0.0000\" y=\"0.0000\"/>\n");
    out.push_str("        <Profile>\n");
    write_polygon_elem(&mut out, &board.outline, "Polygon", "          ");
    for cut in &board.cutouts {
        write_polygon_elem(&mut out, cut, "Cutout", "          ");
    }
    out.push_str("        </Profile>\n");

    let outline_lid = dict.line_desc(100_000).to_string();
    for (fp_name, fp) in &board.footprints {
        let pkg_type = footprint_mount_type(board, fp_name);
        let _ = writeln!(
            out,
            "        <Package name=\"{}\" type=\"{pkg_type}\">",
            xml_escape(fp_name)
        );
        let cy = if !fp.courtyard.is_empty() {
            fp.courtyard.clone()
        } else {
            let bb =
                fp_pads_local_bbox(fp).unwrap_or(BBoxNm::new(-500_000, -500_000, 500_000, 500_000));
            vec![
                Pt::new(bb.min_x, bb.min_y),
                Pt::new(bb.max_x, bb.min_y),
                Pt::new(bb.max_x, bb.max_y),
                Pt::new(bb.min_x, bb.max_y),
            ]
        };
        out.push_str("          <Outline>\n");
        write_polygon_elem(&mut out, &cy, "Polygon", "            ");
        let _ = writeln!(out, "            <LineDescRef id=\"{outline_lid}\"/>");
        out.push_str("          </Outline>\n");
        for pad in &fp.pads {
            if pad.name.is_empty() {
                continue;
            }
            let pid = dict.prim_for_shape(&pad.shape);
            let rot = pad.rot_deg.rem_euclid(360.0);
            let xform = if rot > 1e-4 && 360.0 - rot > 1e-4 {
                format!("<Xform rotation=\"{rot:.2}\"/>")
            } else {
                String::new()
            };
            let _ = writeln!(
                out,
                "          <Pin number=\"{}\" x=\"{:.4}\" y=\"{:.4}\">{xform}<StandardPrimitiveRef id=\"{pid}\"/></Pin>",
                xml_escape(&pad.name),
                nm_to_mm(pad.pos.x),
                nm_to_mm(pad.pos.y)
            );
        }
        out.push_str("        </Package>\n");
    }

    for pl in &board.placements {
        let mount = match footprint_mount_type(board, &pl.footprint) {
            "Through-Hole" => "THMT",
            _ => "SMT",
        };
        let (rot, mirror) = ipc2581_xform(pl.rot_deg, 0.0, pl.side);
        let layer_ref = match pl.side {
            Side::Top => top_cu,
            Side::Bottom => bot_cu,
        };
        if board.footprints.contains_key(&pl.footprint) {
            let _ = writeln!(
                out,
                "        <Component refDes=\"{}\" packageRef=\"{}\" layerRef=\"{}\" mountType=\"{mount}\">",
                xml_escape(&pl.refdes),
                xml_escape(&pl.footprint),
                xml_escape(layer_ref)
            );
        } else {
            let _ = writeln!(
                out,
                "        <Component refDes=\"{}\" layerRef=\"{}\" mountType=\"{mount}\">",
                xml_escape(&pl.refdes),
                xml_escape(layer_ref)
            );
        }
        let _ = writeln!(
            out,
            "          <Xform rotation=\"{rot:.2}\" mirror=\"{mirror}\"/>"
        );
        let _ = writeln!(
            out,
            "          <Location x=\"{:.4}\" y=\"{:.4}\"/>",
            nm_to_mm(pl.pos.x),
            nm_to_mm(pl.pos.y)
        );
        out.push_str("        </Component>\n");
    }

    let known_refdes: HashSet<&str> = board.placements.iter().map(|p| p.refdes.as_str()).collect();
    let mut logical_nets: BTreeMap<&str, BTreeSet<(&str, &str)>> = BTreeMap::new();
    for (net_name, def) in &board.nets {
        if net_name.is_empty() {
            continue;
        }
        let entry = logical_nets.entry(net_name.as_str()).or_default();
        for (r, p) in &def.pins {
            if known_refdes.contains(r.as_str()) {
                entry.insert((r.as_str(), p.as_str()));
            }
        }
    }
    for pl in &board.placements {
        for (pin, net) in &pl.pin_nets {
            if !net.is_empty() && !pin.is_empty() {
                logical_nets
                    .entry(net.as_str())
                    .or_default()
                    .insert((pl.refdes.as_str(), pin.as_str()));
            }
        }
    }
    for net in board
        .tracks
        .iter()
        .map(|t| t.net.as_str())
        .chain(board.vias.iter().map(|v| v.net.as_str()))
        .chain(board.filled_pours.iter().map(|p| p.net.as_str()))
        .chain(board.filled_teardrops.iter().map(|t| t.net.as_str()))
    {
        if !net.is_empty() {
            logical_nets.entry(net).or_default();
        }
    }
    for (net, pins) in logical_nets {
        let _ = writeln!(out, "        <LogicalNet name=\"{}\">", xml_escape(net));
        for (r, p) in pins {
            let _ = writeln!(
                out,
                "          <PinRef componentRef=\"{}\" pin=\"{}\"/>",
                xml_escape(r),
                xml_escape(p)
            );
        }
        out.push_str("        </LogicalNet>\n");
    }

    write_all_layer_features(
        &mut out,
        board,
        cu_layers,
        top_cu,
        bot_cu,
        &drill_sections,
        dict,
    );
    out.push_str("      </Step>\n    </CadData>\n  </Ecad>\n");
    (out, declared_layers)
}

/// Renders an IPC-2581 Revision B XML manufacturing package for `board`.
pub fn render_ipc2581(board: &BoardIr) -> Result<String, String> {
    if board.outline.len() < 3 {
        return Err("render_ipc2581 requires a board outline with at least 3 vertices".into());
    }
    let step_name = safe_slug(&board.name);
    let cu_layers = board.copper_layer_names();
    let (top_cu, bot_cu) = resolve_outer_cu_layers(board, &cu_layers);
    let mut dict = DictBuilder::default();
    let (ecad_xml, declared_layers) =
        write_ecad_section(board, &step_name, &cu_layers, top_cu, bot_cu, &mut dict);

    let mut out = String::with_capacity(ecad_xml.len() + 4096);
    out.push_str("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
    out.push_str("<IPC-2581 revision=\"B\" xmlns=\"http://webstds.ipc.org/2581\">\n");
    out.push_str("  <Content roleRef=\"Owner\">\n");
    out.push_str("    <FunctionMode mode=\"ASSEMBLY\" level=\"1\"/>\n");
    let _ = writeln!(out, "    <StepRef name=\"{}\"/>", xml_escape(&step_name));
    for lname in &declared_layers {
        let _ = writeln!(out, "    <LayerRef name=\"{}\"/>", xml_escape(lname));
    }
    let _ = writeln!(
        out,
        "    <BomRef name=\"{}\"/>",
        xml_escape(&format!("{step_name}_BOM"))
    );
    dict.write_dictionaries(&mut out);
    out.push_str("  </Content>\n");
    out.push_str("  <LogisticHeader>\n");
    out.push_str("    <Role id=\"Owner\" roleFunction=\"DESIGNER\"/>\n");
    out.push_str("    <Enterprise id=\"boardc\" code=\"boardc\"/>\n");
    out.push_str("    <Person name=\"boardc\" enterpriseRef=\"boardc\" roleRef=\"Owner\"/>\n");
    out.push_str("  </LogisticHeader>\n");
    let _ = writeln!(
        out,
        "  <HistoryRecord number=\"1\" origination=\"1980-01-01T00:00:00Z\" lastChange=\"1980-01-01T00:00:00Z\" software=\"boardc {}\" comment=\"{}\"/>",
        env!("CARGO_PKG_VERSION"),
        xml_escape(&board.name)
    );
    write_bom_section(&mut out, board, &step_name, top_cu, bot_cu);
    out.push_str(&ecad_xml);
    out.push_str("</IPC-2581>\n");
    Ok(out)
}

/// Exports an IPC-2581 Revision B XML file for `board` to `out_path`.
pub fn export_ipc2581(board: &BoardIr, out_path: &Path) -> Result<(), String> {
    let xml = render_ipc2581(board)?;
    fs::write(out_path, xml)
        .map_err(|e| format!("failed to write IPC-2581 '{}': {e}", out_path.display()))
}
