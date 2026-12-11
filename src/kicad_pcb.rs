use std::collections::{BTreeMap, HashMap, HashSet};
use std::fs;
use std::path::Path;

use viahop::sexp::SExp;

use crate::geom::{ensure_ccw, local_to_board, pad_copper_layers, point_in_polygon, polygon_area};
use crate::ir::{
    BBoxNm, BoardIr, Constraints, DEFAULT_DIELECTRIC_ER, DEFAULT_DIELECTRIC_LOSS_TANGENT,
    DesignRules, FilledPour, FootprintDef, Keepout, LayerDef, LayerKind, NetDef, Nm, PadKind,
    Placement, PourPoly, PourSpec, Pt, Side, Stackup, Teardrop, TeardropConfig, TeardropTarget,
    Track, Via, default_net_class, default_two_layer_stackup, mm, trim_nonempty,
};
use crate::kicad_geom::{
    atom_at, chain_segments, child_atom, collect_poly_or_segment, discretize_arc, f64_at,
    fp_text_value, has_flag, parse_at, parse_graphic_node, parse_kicad_sexp, parse_layers_list,
    parse_net_ref, parse_pt, parse_pts,
};
use crate::kicad_io::{parse_footprint_node, parse_keepout_zone};
use crate::kicad_pro::parse_kicad_pro;

/// Imports a read-only `.kicad_pcb` (and optional `.kicad_pro`) into canonical `BoardIr`.
pub fn import_kicad_pcb(pcb_path: &Path, pro_path_opt: Option<&Path>) -> Result<BoardIr, String> {
    let src = fs::read_to_string(pcb_path)
        .map_err(|e| format!("failed to read '{}': {e}", pcb_path.display()))?;
    let pro_json = if let Some(pro_path) = pro_path_opt {
        Some(
            fs::read_to_string(pro_path)
                .map_err(|e| format!("failed to read '{}': {e}", pro_path.display()))?,
        )
    } else {
        let sibling = pcb_path.with_extension("kicad_pro");
        if sibling.exists() {
            Some(
                fs::read_to_string(&sibling)
                    .map_err(|e| format!("failed to read '{}': {e}", sibling.display()))?,
            )
        } else {
            None
        }
    };
    let mut ir = parse_kicad_pcb(&src, pro_json.as_deref())?;
    if ir.name == "kicad_board"
        && let Some(stem) = pcb_path.file_stem().and_then(|s| s.to_str())
    {
        ir.name = stem.to_string();
    }
    Ok(ir)
}

/// Parses `.kicad_pcb` S-expression text (and optional `.kicad_pro` JSON) into `BoardIr`.
pub fn parse_kicad_pcb(src: &str, pro_json_opt: Option<&str>) -> Result<BoardIr, String> {
    let root = parse_kicad_sexp(src)?;
    if root.tag() != Some("kicad_pcb") {
        return Err("expected top-level '(kicad_pcb ...)'".into());
    }
    let items = root.as_list().ok_or("invalid kicad_pcb list")?;

    let mut title: Option<String> = None;
    let mut revision: Option<String> = None;
    let mut layers = Vec::new();
    let mut net_id_map: HashMap<i64, String> = HashMap::new();
    let mut footprints: BTreeMap<String, FootprintDef> = BTreeMap::new();
    let mut placements = Vec::new();
    let mut seen_refdes: HashSet<String> = HashSet::new();
    let mut keepouts = Vec::new();
    let mut pours = Vec::new();
    let mut filled_pours = Vec::new();
    let mut filled_teardrops = Vec::new();
    let mut tracks = Vec::new();
    let mut parsed_vias = Vec::new();
    let mut graphics = Vec::new();
    let mut edge_open: Vec<Vec<Pt>> = Vec::new();
    let mut edge_closed: Vec<Vec<Pt>> = Vec::new();
    let mut layer_thickness: HashMap<String, Nm> = HashMap::new();
    let mut stackup = Stackup::default();
    let mut setup_default_tented: Option<(bool, bool)> = None;
    let mut setup_mask_expansion: Option<Nm> = None;

    for node in items.iter().skip(1) {
        match node.tag() {
            Some("general") => {
                if let Some(t) = node.find_child("thickness").and_then(positive_mm_nm) {
                    stackup.thickness_nm = t;
                }
            }
            Some("title_block") => {
                if let Some(t) = trim_nonempty(child_atom(node, "title")) {
                    title = Some(t.to_string());
                }
                if let Some(r) = trim_nonempty(child_atom(node, "rev")) {
                    revision = Some(r.to_string());
                }
            }
            Some("layers") => layers = parse_layers_block(node),
            Some("setup") => parse_setup(
                node,
                &mut layer_thickness,
                &mut stackup,
                &mut setup_default_tented,
                &mut setup_mask_expansion,
            ),
            Some("net") => {
                if let (Some(id), Some(n)) = (f64_at(node, 1).map(|v| v as i64), atom_at(node, 2))
                    && !n.is_empty()
                {
                    net_id_map.insert(id, n.to_string());
                }
            }
            Some("footprint") | Some("module") => parse_placed_footprint(
                node,
                &net_id_map,
                &mut footprints,
                &mut placements,
                &mut seen_refdes,
                &mut edge_open,
                &mut edge_closed,
            )?,
            Some("segment") => tracks.push(parse_segment(node, &net_id_map)?),
            Some("arc") => tracks.extend(parse_track_arc(node, &net_id_map)?),
            Some("via") => parsed_vias.push(parse_via(node, &net_id_map)?),
            Some("zone") => parse_board_zone(
                node,
                &net_id_map,
                &mut keepouts,
                &mut pours,
                &mut filled_pours,
                &mut filled_teardrops,
            ),
            Some("gr_line") | Some("gr_arc") | Some("gr_rect") | Some("gr_circle")
            | Some("gr_poly") | Some("gr_text") => {
                if child_atom(node, "layer") == Some("Edge.Cuts") {
                    collect_poly_or_segment(node, -1, &mut edge_open, &mut edge_closed);
                } else {
                    graphics.extend(parse_graphic_node(node, -1, None, None));
                }
            }
            _ => {}
        }
    }

    for layer in &mut layers {
        if let Some(&t) = layer_thickness.get(&layer.name) {
            layer.thickness_nm = Some(t);
        }
    }
    if layers.is_empty() {
        layers = default_two_layer_stackup();
    }
    let (setup_f, setup_b) = setup_default_tented.unwrap_or((true, true));
    let vias: Vec<Via> = parsed_vias
        .into_iter()
        .map(|(mut via, (vf, vb))| {
            let f = vf.unwrap_or(setup_f);
            let b = vb.unwrap_or(setup_b);
            let touches_f = via.touches_layer("F.Cu", &layers);
            let touches_b = via.touches_layer("B.Cu", &layers);
            via.tented = (!touches_f || f) && (!touches_b || b);
            via
        })
        .collect();
    let expected_gaps = layers.len().saturating_sub(1).max(1);
    if stackup.dielectric_nm.len() != expected_gaps {
        stackup.dielectric_nm.clear();
    }
    if stackup.dielectric_er.len() != expected_gaps {
        stackup.dielectric_er.clear();
    }
    if stackup.dielectric_loss_tangent.len() != expected_gaps {
        stackup.dielectric_loss_tangent.clear();
    }

    chain_segments(edge_open, &mut edge_closed);
    if edge_closed.is_empty() {
        return Err("no closed Edge.Cuts board outline found".into());
    }
    edge_closed.sort_by(|a, b| polygon_area(b).total_cmp(&polygon_area(a)));
    let outline = edge_closed.remove(0);
    let cutouts = edge_closed;

    let mut net_classes = BTreeMap::new();
    let mut rules = DesignRules::default();
    if let Some(m) = setup_mask_expansion {
        rules.mask_expansion_nm = m;
    }
    if stackup.pofv {
        rules.via_at_smd = true;
    }
    let mut net_class_assignments: HashMap<String, String> = HashMap::new();
    if let Some(pro_json) = pro_json_opt {
        parse_kicad_pro(
            pro_json,
            &mut rules,
            &mut net_classes,
            &mut net_class_assignments,
        )?;
    }

    let mut nets: BTreeMap<String, NetDef> = BTreeMap::new();
    for pl in &placements {
        for (pin, net_name) in &pl.pin_nets {
            let entry = nets.entry(net_name.clone()).or_insert_with(|| NetDef {
                name: net_name.clone(),
                class: net_class_assignments
                    .get(net_name)
                    .cloned()
                    .unwrap_or_else(default_net_class),
                ..Default::default()
            });
            entry.pins.push((pl.refdes.clone(), pin.clone()));
        }
    }
    for net_name in tracks
        .iter()
        .map(|t| &t.net)
        .chain(vias.iter().map(|v| &v.net))
        .chain(pours.iter().map(|p| &p.net))
        .chain(filled_teardrops.iter().map(|t| &t.net))
    {
        if !net_name.is_empty() {
            nets.entry(net_name.clone()).or_insert_with(|| NetDef {
                name: net_name.clone(),
                class: net_class_assignments
                    .get(net_name)
                    .cloned()
                    .unwrap_or_else(default_net_class),
                ..Default::default()
            });
        }
    }

    let cu_names: Vec<String> = layers.iter().map(|l| l.name.clone()).collect();
    if filled_teardrops.iter().any(|td| td.layer == "*.Cu") {
        let mut expanded = Vec::with_capacity(filled_teardrops.len());
        for td in filled_teardrops {
            if td.layer == "*.Cu" {
                for l in &cu_names {
                    let mut copy = td.clone();
                    copy.layer = l.clone();
                    expanded.push(copy);
                }
            } else {
                expanded.push(td);
            }
        }
        filled_teardrops = expanded;
    }

    let mut pad_anchors: Vec<(String, Vec<String>, Pt)> = Vec::new();
    for pl in &placements {
        let Some(fp) = footprints.get(&pl.footprint) else {
            continue;
        };
        for pad in &fp.pads {
            if pad.kind == PadKind::Npth {
                continue;
            }
            let Some(net) = pl.pin_nets.get(&pad.name) else {
                continue;
            };
            let center = local_to_board(pad.pos, pl.pos.x, pl.pos.y, pl.rot_deg, pl.side);
            let p_layers = pad_copper_layers(pad, pl.side, &cu_names);
            pad_anchors.push((net.clone(), p_layers, center));
        }
    }

    for td in &mut filled_teardrops {
        let td_bb = BBoxNm::from_pts(&td.poly);
        let matches_pt = |pt: Pt, exact: bool| {
            td_bb.contains_pt(pt)
                && if exact {
                    td.poly.contains(&pt)
                } else {
                    point_in_polygon(pt, &td.poly)
                }
        };
        let find_pad = |exact: bool| {
            pad_anchors
                .iter()
                .find(|(p_net, p_layers, center)| {
                    p_net == &td.net
                        && p_layers.iter().any(|l| l == &td.layer)
                        && matches_pt(*center, exact)
                })
                .map(|(_, _, c)| *c)
        };
        let find_via = |exact: bool| {
            vias.iter()
                .find(|v| {
                    v.net == td.net
                        && v.touches_layer(&td.layer, &layers)
                        && matches_pt(v.pos, exact)
                })
                .map(|v| v.pos)
        };
        let order = match td.target {
            TeardropTarget::Via => [TeardropTarget::Via, TeardropTarget::Pad],
            TeardropTarget::Pad => [TeardropTarget::Pad, TeardropTarget::Via],
        };
        // Prefer exact vertex match so a non-concentric via teardrop overlapping a pad center keeps its via anchor.
        let hit = [true, false].into_iter().find_map(|exact| {
            order.into_iter().find_map(|tgt| match tgt {
                TeardropTarget::Via => find_via(exact).map(|p| (tgt, p)),
                TeardropTarget::Pad => find_pad(exact).map(|p| (tgt, p)),
            })
        });
        if let Some((target, pos)) = hit {
            td.target = target;
            td.anchor = pos;
        }
    }

    Ok(BoardIr {
        name: title.clone().unwrap_or_else(|| "kicad_board".into()),
        title,
        revision,
        outline,
        cutouts,
        layers,
        footprints,
        placements,
        keepouts,
        pours,
        filled_pours,
        tracks,
        vias,
        via_stitching: Vec::new(),
        teardrops: TeardropConfig::default(),
        filled_teardrops,
        net_classes,
        nets,
        rules,
        constraints: Constraints::default(),
        graphics,
        stackup,
        fab: Default::default(),
    })
}

fn parse_board_zone(
    node: &SExp,
    net_id_map: &HashMap<i64, String>,
    keepouts: &mut Vec<Keepout>,
    pours: &mut Vec<PourSpec>,
    filled_pours: &mut Vec<FilledPour>,
    filled_teardrops: &mut Vec<Teardrop>,
) {
    if let Some(ko) = parse_keepout_zone(node, None) {
        keepouts.push(ko);
        return;
    }
    let net = parse_net_ref(node, net_id_map);
    let layers = parse_layers_list(node, None);
    if let Some(td_attr) = node
        .find_child("attr")
        .and_then(|a| a.find_child("teardrop"))
    {
        let type_str = child_atom(td_attr, "type").unwrap_or("padvia");
        let target = if type_str == "via" {
            TeardropTarget::Via
        } else {
            TeardropTarget::Pad
        };
        let push_td = |layer: String, mut poly: Vec<Pt>, out: &mut Vec<Teardrop>| -> bool {
            if poly.len() >= 3 {
                ensure_ccw(&mut poly);
                let anchor = BBoxNm::from_pts(&poly).center();
                out.push(Teardrop {
                    net: net.clone(),
                    layer,
                    target,
                    anchor,
                    poly,
                });
                return true;
            }
            false
        };
        let mut emitted = false;
        for fp in node.children_with_tag("filled_polygon") {
            let Some(layer) = child_atom(fp, "layer") else {
                continue;
            };
            emitted |= push_td(layer.to_string(), parse_pts(fp, -1), filled_teardrops);
        }
        if !emitted {
            let poly = node
                .find_child("polygon")
                .map(|p| parse_pts(p, -1))
                .unwrap_or_default();
            for layer in layers {
                push_td(layer, poly.clone(), filled_teardrops);
            }
        }
        return;
    }
    let mut outline = node
        .find_child("polygon")
        .map(|p| parse_pts(p, -1))
        .unwrap_or_default();
    if outline.len() < 3 {
        return;
    }
    ensure_ccw(&mut outline);
    let priority = node
        .find_child("priority")
        .and_then(|n| n.as_list()?.get(1)?.as_i64())
        .unwrap_or(0) as i32;
    let clearance_nm = node
        .find_child("connect_pads")
        .and_then(|cp| cp.find_child("clearance"))
        .and_then(|c| f64_at(c, 1))
        .map(mm);
    let thermal_relief = node
        .find_child("connect_pads")
        .and_then(|cp| atom_at(cp, 1))
        != Some("yes");
    let min_width_nm = node
        .find_child("min_thickness")
        .and_then(|n| f64_at(n, 1))
        .map(mm)
        .unwrap_or(200_000);
    let fill = node.find_child("fill");
    let thermal_gap_nm = fill
        .and_then(|f| f.find_child("thermal_gap"))
        .and_then(|n| f64_at(n, 1))
        .map(mm)
        .unwrap_or(250_000);
    let thermal_spoke_nm = fill
        .and_then(|f| f.find_child("thermal_bridge_width"))
        .and_then(|n| f64_at(n, 1))
        .map(mm)
        .unwrap_or(300_000);
    let remove_islands = fill
        .and_then(|f| f.find_child("island_removal_mode"))
        .and_then(|n| n.as_list()?.get(1)?.as_i64())
        != Some(1);
    let zone_name = child_atom(node, "name").unwrap_or("").to_string();

    for layer in &layers {
        pours.push(PourSpec {
            name: if zone_name.is_empty() {
                format!("{net}_{layer}")
            } else {
                zone_name.clone()
            },
            net: net.clone(),
            layer: layer.clone(),
            outline: outline.clone(),
            priority,
            clearance_nm,
            min_width_nm,
            min_neck_nm: None,
            thermal_relief,
            thermal_gap_nm,
            thermal_spoke_nm,
            remove_islands,
        });
    }

    let mut by_layer: BTreeMap<String, Vec<PourPoly>> = BTreeMap::new();
    for fp in node.children_with_tag("filled_polygon") {
        let Some(layer) = child_atom(fp, "layer") else {
            continue;
        };
        let mut outer = parse_pts(fp, -1);
        if outer.len() >= 3 {
            ensure_ccw(&mut outer);
            by_layer
                .entry(layer.to_string())
                .or_default()
                .push(PourPoly {
                    outer,
                    holes: Vec::new(),
                });
        }
    }
    for (layer, polys) in by_layer {
        filled_pours.push(FilledPour {
            net: net.clone(),
            layer,
            priority,
            polys,
        });
    }
}

fn parse_layers_block(node: &SExp) -> Vec<LayerDef> {
    let mut out = Vec::new();
    for item in node.as_list().into_iter().flatten().skip(1) {
        let Some(name) = atom_at(item, 1) else {
            continue;
        };
        let kind_str = atom_at(item, 2).unwrap_or("");
        if !name.ends_with(".Cu") && !matches!(kind_str, "signal" | "power" | "mixed") {
            continue;
        }
        out.push(LayerDef {
            name: name.to_string(),
            kind: match kind_str {
                "power" => LayerKind::Plane,
                "mixed" => LayerKind::Mixed,
                _ => LayerKind::Signal,
            },
            side: match name {
                "F.Cu" => Some(Side::Top),
                "B.Cu" => Some(Side::Bottom),
                _ => None,
            },
            thickness_nm: None,
        });
    }
    out
}

fn positive_mm_nm(node: &SExp) -> Option<Nm> {
    f64_at(node, 1).filter(|&v| v > 0.0).map(mm)
}

fn is_dielectric_stackup_layer(node: &SExp, layer_type: &str) -> bool {
    layer_type.eq_ignore_ascii_case("core")
        || layer_type.eq_ignore_ascii_case("prepreg")
        || atom_at(node, 1).is_some_and(|n| {
            n.get(..10)
                .is_some_and(|p| p.eq_ignore_ascii_case("dielectric"))
        })
}

fn parse_setup_tenting(node: &SExp) -> Option<(bool, bool)> {
    if let Some(attr) = node.find_child("tenting") {
        let f_atom = child_atom(attr, "front");
        let b_atom = child_atom(attr, "back");
        if f_atom.is_some() || b_atom.is_some() {
            return Some((f_atom == Some("yes"), b_atom == Some("yes")));
        }
        let atoms = attr.as_list().and_then(|l| l.get(1..)).unwrap_or(&[]);
        return Some((
            atoms.iter().any(|t| t.as_atom() == Some("front")),
            atoms.iter().any(|t| t.as_atom() == Some("back")),
        ));
    }
    if matches!(
        node.find_child("pcbplotparams")
            .and_then(|p| child_atom(p, "viasonmask")),
        Some("true" | "yes")
    ) {
        return Some((false, false));
    }
    None
}

type TentOverride = (Option<bool>, Option<bool>);

fn parse_via_tenting_override(node: &SExp) -> TentOverride {
    let Some(attr) = node.find_child("tenting") else {
        return (None, None);
    };
    if attr.find_child("front").is_some() || attr.find_child("back").is_some() {
        let side = |key| match child_atom(attr, key) {
            Some("yes") => Some(true),
            Some("no") => Some(false),
            _ => None,
        };
        return (side("front"), side("back"));
    }
    let atoms = attr.as_list().and_then(|l| l.get(1..)).unwrap_or(&[]);
    (
        atoms
            .iter()
            .any(|t| t.as_atom() == Some("front"))
            .then_some(true),
        atoms
            .iter()
            .any(|t| t.as_atom() == Some("back"))
            .then_some(true),
    )
}

fn parse_dielectric_plies(node: &SExp, out: &mut Vec<(Nm, f64, f64)>) {
    let mut t: Option<Nm> = None;
    let mut er: Option<f64> = None;
    let mut tan_d: Option<f64> = None;
    let mut flush = |t: &mut Option<Nm>, er: &mut Option<f64>, tan_d: &mut Option<f64>| {
        if let Some(thick) = t.take() {
            out.push((
                thick,
                er.take().unwrap_or(DEFAULT_DIELECTRIC_ER),
                tan_d.take().unwrap_or(DEFAULT_DIELECTRIC_LOSS_TANGENT),
            ));
        } else {
            *er = None;
            *tan_d = None;
        }
    };
    for item in node.as_list().into_iter().flatten().skip(1) {
        if item
            .as_atom()
            .is_some_and(|a| a.eq_ignore_ascii_case("addsublayer"))
        {
            flush(&mut t, &mut er, &mut tan_d);
            continue;
        }
        match item.tag() {
            Some("thickness") => t = positive_mm_nm(item),
            Some("epsilon_r") => {
                if let Some(v) = f64_at(item, 1).filter(|v| v.is_finite() && *v >= 1.0) {
                    er = Some(v);
                }
            }
            Some("loss_tangent") => {
                if let Some(v) = f64_at(item, 1).filter(|v| v.is_finite() && *v >= 0.0) {
                    tan_d = Some(v);
                }
            }
            _ => {}
        }
    }
    flush(&mut t, &mut er, &mut tan_d);
}

fn push_dielectric_gap(
    plies: &mut Vec<(Nm, f64, f64)>,
    dielectrics: &mut Vec<Nm>,
    ers: &mut Vec<f64>,
    tan_ds: &mut Vec<f64>,
) {
    let gap_sum: Nm = plies.iter().map(|(t, _, _)| *t).sum();
    if gap_sum > 0 {
        let (er_eff, td_eff) = crate::ir::series_dielectric_props(plies.iter().copied());
        dielectrics.push(gap_sum);
        ers.push(er_eff);
        tan_ds.push(td_eff);
    }
    plies.clear();
}

fn parse_setup(
    node: &SExp,
    thickness: &mut HashMap<String, Nm>,
    stackup: &mut Stackup,
    default_tented: &mut Option<(bool, bool)>,
    mask_expansion: &mut Option<Nm>,
) {
    if let Some(m) = node
        .find_child("pad_to_mask_clearance")
        .and_then(|n| f64_at(n, 1))
    {
        *mask_expansion = Some(mm(m));
    }
    if let Some(t) = parse_setup_tenting(node) {
        *default_tented = Some(t);
    }
    if child_atom(node, "filling") == Some("yes") || child_atom(node, "capping") == Some("yes") {
        stackup.pofv = true;
    }
    let Some(st) = node.find_child("stackup") else {
        return;
    };
    if let Some(fin) = child_atom(st, "copper_finish").and_then(Stackup::normalize_finish) {
        stackup.finish = Some(fin.to_string());
    }
    let mut copper_seen = 0usize;
    let mut gap_plies: Vec<(Nm, f64, f64)> = Vec::new();
    let mut dielectrics: Vec<Nm> = Vec::new();
    let mut gap_ers: Vec<f64> = Vec::new();
    let mut gap_tan_ds: Vec<f64> = Vec::new();
    for child in st.children_with_tag("layer") {
        let layer_type = child_atom(child, "type").unwrap_or("");
        if layer_type.eq_ignore_ascii_case("copper") {
            if copper_seen > 0 {
                push_dielectric_gap(
                    &mut gap_plies,
                    &mut dielectrics,
                    &mut gap_ers,
                    &mut gap_tan_ds,
                );
            }
            copper_seen += 1;
            if let Some(name) = atom_at(child, 1)
                && let Some(t) = child.find_child("thickness").and_then(positive_mm_nm)
            {
                thickness.insert(name.to_string(), t);
            }
        } else if copper_seen > 0 && is_dielectric_stackup_layer(child, layer_type) {
            // KiCad multi-ply dielectrics put sibling nodes after bare `addsublayer`.
            parse_dielectric_plies(child, &mut gap_plies);
        }
    }
    if copper_seen == 1 && !gap_plies.is_empty() && dielectrics.is_empty() {
        push_dielectric_gap(
            &mut gap_plies,
            &mut dielectrics,
            &mut gap_ers,
            &mut gap_tan_ds,
        );
    }
    if copper_seen >= 1 && dielectrics.len() == copper_seen.saturating_sub(1).max(1) {
        stackup.dielectric_nm = dielectrics;
        if gap_ers
            .iter()
            .any(|&v| (v - DEFAULT_DIELECTRIC_ER).abs() > 1e-6)
        {
            stackup.dielectric_er = gap_ers;
        }
        if gap_tan_ds
            .iter()
            .any(|&v| (v - DEFAULT_DIELECTRIC_LOSS_TANGENT).abs() > 1e-6)
        {
            stackup.dielectric_loss_tangent = gap_tan_ds;
        }
    }
}

fn parse_footprint_prop(node: &SExp, key: &str, legacy_type: &str) -> Option<String> {
    for prop in node.children_with_tag("property") {
        if atom_at(prop, 1) == Some(key) {
            return atom_at(prop, 2).map(str::to_string);
        }
    }
    for txt in node.children_with_tag("fp_text") {
        if atom_at(txt, 1) == Some(legacy_type) {
            return fp_text_value(txt).map(str::to_string);
        }
    }
    None
}

fn parse_placed_footprint(
    node: &SExp,
    net_id_map: &HashMap<i64, String>,
    footprints: &mut BTreeMap<String, FootprintDef>,
    placements: &mut Vec<Placement>,
    seen_refdes: &mut HashSet<String>,
    edge_open: &mut Vec<Vec<Pt>>,
    edge_closed: &mut Vec<Vec<Pt>>,
) -> Result<(), String> {
    let (fp_def, pad_nets) = parse_footprint_node(node, true, net_id_map)?;
    let side = if child_atom(node, "layer") == Some("B.Cu") {
        Side::Bottom
    } else {
        Side::Top
    };
    let (pos, rot_deg) = node
        .find_child("at")
        .and_then(|at| parse_at(at, -1))
        .unwrap_or((Pt::new(0, 0), 0.0));
    let mut refdes = parse_footprint_prop(node, "Reference", "reference").unwrap_or_default();
    if refdes.is_empty() || seen_refdes.contains(&refdes) {
        let base = if refdes.is_empty() {
            "FP".to_string()
        } else {
            refdes
        };
        let mut n = placements.len() + 1;
        loop {
            let cand = format!("{base}#{n}");
            if !seen_refdes.contains(&cand) {
                refdes = cand;
                break;
            }
            n += 1;
        }
    }
    seen_refdes.insert(refdes.clone());
    let value = parse_footprint_prop(node, "Value", "value").unwrap_or_default();

    for child in node.as_list().into_iter().flatten().skip(1) {
        if child_atom(child, "layer") == Some("Edge.Cuts") {
            let mut local_open = Vec::new();
            let mut local_closed = Vec::new();
            let y_sign = if side == Side::Bottom { 1 } else { -1 };
            collect_poly_or_segment(child, y_sign, &mut local_open, &mut local_closed);
            for pts in local_open {
                edge_open.push(
                    pts.into_iter()
                        .map(|p| local_to_board(p, pos.x, pos.y, rot_deg, side))
                        .collect(),
                );
            }
            for pts in local_closed {
                edge_closed.push(
                    pts.into_iter()
                        .map(|p| local_to_board(p, pos.x, pos.y, rot_deg, side))
                        .collect(),
                );
            }
        }
    }

    let fp_key = match footprints.get(&fp_def.name) {
        Some(existing) if existing == &fp_def => fp_def.name.clone(),
        Some(_) => {
            // Preserve the original KiCad footprint ID in `fp_def.name` while disambiguating the map key.
            let unique = format!("{}#{refdes}", fp_def.name);
            footprints.insert(unique.clone(), fp_def);
            unique
        }
        None => {
            let key = fp_def.name.clone();
            footprints.insert(key.clone(), fp_def);
            key
        }
    };

    let mut dnp = false;
    let mut exclude_from_bom = false;
    let mut exclude_from_pos = false;
    for attr in node.children_with_tag("attr") {
        for tok in attr.as_list().into_iter().flatten().skip(1) {
            match tok.as_atom() {
                Some("dnp") => dnp = true,
                Some("exclude_from_bom") => exclude_from_bom = true,
                Some("exclude_from_pos_files") => exclude_from_pos = true,
                Some("virtual") => {
                    exclude_from_bom = true;
                    exclude_from_pos = true;
                }
                _ => {}
            }
        }
    }

    let mut mpn = None;
    let mut lcsc = None;
    for prop in node.children_with_tag("property") {
        let Some(k) = atom_at(prop, 1).filter(|s| !s.is_empty()) else {
            continue;
        };
        let Some(v) = atom_at(prop, 2).filter(|s| !s.is_empty()) else {
            continue;
        };
        if k.eq_ignore_ascii_case("mpn") {
            mpn = Some(v.to_string());
        } else if k.eq_ignore_ascii_case("lcsc") {
            lcsc = Some(v.to_string());
        }
    }

    let mut pin_nets = BTreeMap::new();
    for (pin, net) in pad_nets {
        pin_nets.insert(pin, net);
    }
    placements.push(Placement {
        refdes,
        footprint: fp_key,
        value,
        pos,
        unplaced: false,
        rot_deg: rot_deg.rem_euclid(360.0),
        side,
        locked: has_flag(node, "locked"),
        allow_edge_overhang: false,
        pin_nets,
        pin_types: BTreeMap::new(),
        pin_labels: BTreeMap::new(),
        subcircuit: None,
        mpn,
        lcsc,
        dnp,
        exclude_from_bom,
        exclude_from_pos,
        cpl_rotation_offset_deg: 0.0,
        height_nm: None,
        cpl_offset_nm: None,
        via_at_smd: None,
    });
    Ok(())
}

fn parse_segment(node: &SExp, net_id_map: &HashMap<i64, String>) -> Result<Track, String> {
    Ok(Track {
        net: parse_net_ref(node, net_id_map),
        layer: child_atom(node, "layer").unwrap_or("F.Cu").to_string(),
        a: node
            .find_child("start")
            .and_then(|n| parse_pt(n, -1))
            .ok_or("segment missing start")?,
        b: node
            .find_child("end")
            .and_then(|n| parse_pt(n, -1))
            .ok_or("segment missing end")?,
        width: node
            .find_child("width")
            .and_then(|n| f64_at(n, 1))
            .map(mm)
            .unwrap_or(0),
        locked: has_flag(node, "locked"),
    })
}

fn parse_track_arc(node: &SExp, net_id_map: &HashMap<i64, String>) -> Result<Vec<Track>, String> {
    let s = node
        .find_child("start")
        .and_then(|n| parse_pt(n, -1))
        .ok_or("arc missing start")?;
    let m = node
        .find_child("mid")
        .and_then(|n| parse_pt(n, -1))
        .ok_or("arc missing mid")?;
    let e = node
        .find_child("end")
        .and_then(|n| parse_pt(n, -1))
        .ok_or("arc missing end")?;
    let width = node
        .find_child("width")
        .and_then(|n| f64_at(n, 1))
        .map(mm)
        .unwrap_or(0);
    let layer = child_atom(node, "layer").unwrap_or("F.Cu").to_string();
    let net = parse_net_ref(node, net_id_map);
    let locked = has_flag(node, "locked");
    Ok(discretize_arc(s, m, e)
        .windows(2)
        .map(|w| Track {
            net: net.clone(),
            layer: layer.clone(),
            a: w[0],
            b: w[1],
            width,
            locked,
        })
        .collect())
}

fn parse_via(
    node: &SExp,
    net_id_map: &HashMap<i64, String>,
) -> Result<(Via, TentOverride), String> {
    let layers_vec = parse_layers_list(node, None);
    let layers = match layers_vec.as_slice() {
        [a, b, ..] => (a.clone(), b.clone()),
        [a] => (a.clone(), a.clone()),
        _ => ("F.Cu".into(), "B.Cu".into()),
    };
    let via = Via {
        net: parse_net_ref(node, net_id_map),
        pos: node
            .find_child("at")
            .and_then(|n| parse_pt(n, -1))
            .ok_or("via missing at")?,
        diameter: node
            .find_child("size")
            .and_then(|n| f64_at(n, 1))
            .map(mm)
            .unwrap_or(0),
        drill: node
            .find_child("drill")
            .and_then(|n| f64_at(n, 1))
            .map(mm)
            .unwrap_or(0),
        layers,
        locked: has_flag(node, "locked"),
        tented: true,
    };
    Ok((via, parse_via_tenting_override(node)))
}
