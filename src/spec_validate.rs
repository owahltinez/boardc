use std::collections::hash_map::Entry;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::path::Path;

use crate::geom::polygon_signed_area_2;
use crate::ir::{
    BoardIr, DesignRules, DiffPairRule, FootprintDef, Graphic, ImpedanceRule, Keepout, KeepoutKind,
    MatchGroupRule, Model3d, NetClass, NetDef, Nm, PadDef, PadKind, PinType, Placement, PourSpec,
    Pt, Stackup, TeardropConfig, ViaStitchSpec,
};

pub const MAX_HEIGHT_NM: Nm = 1_000_000_000;
pub const MAX_CPL_OFFSET_NM: Nm = 1_000_000_000;

pub(crate) fn validate_height_nm(owner: &str, field: &str, h: Nm) -> Result<(), String> {
    if !(0..=MAX_HEIGHT_NM).contains(&h) {
        return Err(format!(
            "{owner} {field} ({h}) must be in [0, {MAX_HEIGHT_NM}]"
        ));
    }
    Ok(())
}

pub(crate) fn validate_cpl_offset_nm(owner: &str, field: &str, off: Pt) -> Result<(), String> {
    if !(-MAX_CPL_OFFSET_NM..=MAX_CPL_OFFSET_NM).contains(&off.x)
        || !(-MAX_CPL_OFFSET_NM..=MAX_CPL_OFFSET_NM).contains(&off.y)
    {
        return Err(format!(
            "{owner} {field} ({}, {}) must be within [-{MAX_CPL_OFFSET_NM}, {MAX_CPL_OFFSET_NM}]",
            off.x, off.y
        ));
    }
    Ok(())
}

pub(crate) fn validate_keepouts(owner: &str, keepouts: &[Keepout]) -> Result<(), String> {
    for (i, ko) in keepouts.iter().enumerate() {
        if ko.kind == KeepoutKind::Height && ko.max_height_nm.is_none() {
            return Err(format!(
                "{owner} keepout#{i} with kind 'height' requires max_height_nm"
            ));
        }
        if let Some(h) = ko.max_height_nm {
            if !matches!(ko.kind, KeepoutKind::Height | KeepoutKind::Placement) {
                return Err(format!(
                    "{owner} keepout#{i} with max_height_nm must use kind 'height' or 'placement'"
                ));
            }
            validate_height_nm(&format!("{owner} keepout#{i}"), "max_height_nm", h)?;
        }
    }
    Ok(())
}

pub(crate) fn validate_pads(owner: &str, pads: &[PadDef]) -> Result<(), String> {
    for (i, pad) in pads.iter().enumerate() {
        if pad.kind == PadKind::Smd && pad.drill_size_nm.is_some() {
            return Err(format!(
                "{owner} SMD pad '{}' (#{i}) cannot set drill_size_nm",
                pad.name
            ));
        }
        if matches!(pad.kind, PadKind::Npth | PadKind::Tht)
            && pad.drill_nm.is_none()
            && pad.drill_size_nm.is_none()
        {
            let kind_str = if pad.kind == PadKind::Npth {
                "npth"
            } else {
                "tht"
            };
            return Err(format!(
                "{owner} {kind_str} pad '{}' (#{i}) must specify drill_nm or drill_size_nm",
                pad.name
            ));
        }
        if pad.drill_nm.is_some() && pad.drill_size_nm.is_some() {
            return Err(format!(
                "{owner} pad '{}' (#{i}) sets both drill_nm and drill_size_nm",
                pad.name
            ));
        }
        if let Some(d) = pad.drill_nm
            && d <= 0
        {
            return Err(format!(
                "{owner} pad '{}' (#{i}) drill_nm must be > 0 (got {d})",
                pad.name
            ));
        }
        if let Some([w, h]) = pad.drill_size_nm
            && (w <= 0 || h <= 0)
        {
            return Err(format!(
                "{owner} pad '{}' (#{i}) drill_size_nm dimensions must be > 0 (got [{w}, {h}])",
                pad.name
            ));
        }
    }
    Ok(())
}

pub(crate) fn validate_courtyard(owner: &str, pts: &[Pt]) -> Result<(), String> {
    if pts.len() < 3 {
        return Err(format!("{owner} courtyard must have at least 3 vertices"));
    }
    if polygon_signed_area_2(pts) == 0 {
        return Err(format!("{owner} courtyard polygon must have non-zero area"));
    }
    Ok(())
}

pub(crate) fn validate_models(owner: &str, models: &[Model3d]) -> Result<(), String> {
    for (i, m) in models.iter().enumerate() {
        if m.path.trim().is_empty() {
            return Err(format!("{owner} model#{i} has empty path"));
        }
        if m.offset_mm.iter().any(|v| !v.is_finite())
            || m.scale.iter().any(|v| !v.is_finite())
            || m.rotate_deg.iter().any(|v| !v.is_finite())
        {
            return Err(format!("{owner} model#{i} has non-finite transform value"));
        }
        if m.scale.contains(&0.0) {
            return Err(format!(
                "{owner} model#{i} scale components must be non-zero"
            ));
        }
    }
    Ok(())
}

fn electrical_pad_names(fp: &FootprintDef) -> HashSet<&str> {
    fp.pads
        .iter()
        .filter(|p| p.kind != PadKind::Npth && !p.name.is_empty())
        .map(|p| p.name.as_str())
        .collect()
}

pub(crate) fn validate_pin_names(
    fp_name: &str,
    fp: &FootprintDef,
    pin_names: &BTreeMap<String, Vec<String>>,
) -> Result<(), String> {
    if pin_names.is_empty() {
        return Ok(());
    }
    let known = electrical_pad_names(fp);
    for (alias, targets) in pin_names {
        if alias.trim().is_empty() || alias != alias.trim() {
            return Err(format!(
                "footprint '{fp_name}' pin_names has empty or untrimmed alias '{alias}'"
            ));
        }
        if targets.is_empty() {
            return Err(format!(
                "footprint '{fp_name}' pin_names alias '{alias}' must map to at least one pad"
            ));
        }
        if known.contains(alias.as_str()) && !(targets.len() == 1 && targets[0] == *alias) {
            return Err(format!(
                "footprint '{fp_name}' pin_names alias '{alias}' collides with physical pad name"
            ));
        }
        let mut seen_targets = HashSet::with_capacity(targets.len());
        for t in targets {
            if t.trim().is_empty() || t != t.trim() {
                return Err(format!(
                    "footprint '{fp_name}' pin_names alias '{alias}' has empty or untrimmed target pad '{t}'"
                ));
            }
            if !known.contains(t.as_str()) {
                return Err(format!(
                    "footprint '{fp_name}' pin_names alias '{alias}' references unknown electrical pad '{t}'"
                ));
            }
            if !seen_targets.insert(t.as_str()) {
                return Err(format!(
                    "footprint '{fp_name}' pin_names alias '{alias}' lists duplicate pad '{t}'"
                ));
            }
        }
    }
    Ok(())
}

pub(crate) fn validate_pin_types_for_footprint(
    owner_kind: &str,
    owner_name: &str,
    fp: &FootprintDef,
    pin_types: &BTreeMap<String, PinType>,
) -> Result<(), String> {
    if pin_types.is_empty() {
        return Ok(());
    }
    let known = electrical_pad_names(fp);
    for pin in pin_types.keys() {
        if !known.contains(pin.as_str()) {
            return Err(format!(
                "{owner_kind} '{owner_name}' pin_types references unknown electrical pin '{pin}' on footprint '{}'",
                fp.name
            ));
        }
    }
    Ok(())
}

pub(crate) fn finalize_footprint_pins(
    fp: &mut FootprintDef,
    pin_names: &BTreeMap<String, Vec<String>>,
) -> Result<(), String> {
    validate_pin_names(&fp.name, fp, pin_names)?;
    for (alias, targets) in pin_names {
        for pad in targets {
            if alias == pad {
                continue;
            }
            fp.pin_labels
                .entry(pad.clone())
                .and_modify(|cur| {
                    if !cur.split('/').any(|part| part == alias) {
                        cur.push('/');
                        cur.push_str(alias);
                    }
                })
                .or_insert_with(|| alias.clone());
        }
    }
    lower_pin_types(
        "footprint",
        &fp.name,
        &fp.name,
        &mut fp.pin_types,
        pin_names,
    )?;
    validate_pin_types_for_footprint("footprint", &fp.name, fp, &fp.pin_types)
}

fn expand_pin<'a>(
    pin: &'a String,
    pin_names: Option<&'a BTreeMap<String, Vec<String>>>,
) -> &'a [String] {
    if let Some(map) = pin_names
        && let Some(targets) = map.get(pin.as_str())
    {
        return targets.as_slice();
    }
    std::slice::from_ref(pin)
}

pub(crate) fn lower_pin_types(
    owner_kind: &str,
    owner_name: &str,
    fp_name: &str,
    pin_types: &mut BTreeMap<String, PinType>,
    pin_names: &BTreeMap<String, Vec<String>>,
) -> Result<(), String> {
    if pin_names.is_empty() || pin_types.is_empty() {
        return Ok(());
    }
    let mut out = BTreeMap::new();
    for (key, &pt) in pin_types.iter() {
        for pad in expand_pin(key, Some(pin_names)) {
            if let Some(&prev) = out.get(pad.as_str())
                && prev != pt
            {
                return Err(format!(
                    "{owner_kind} '{owner_name}' pin_types assigns conflicting types to pad '{pad}' on footprint '{fp_name}'"
                ));
            }
            out.insert(pad.clone(), pt);
        }
    }
    *pin_types = out;
    Ok(())
}

pub(crate) fn lower_placement_pin_nets(
    refdes: &str,
    pin_nets: &mut BTreeMap<String, String>,
    pin_names: &BTreeMap<String, Vec<String>>,
) -> Result<(), String> {
    if pin_names.is_empty() || pin_nets.is_empty() {
        return Ok(());
    }
    let mut out: BTreeMap<String, String> = BTreeMap::new();
    for (key, net) in pin_nets.iter() {
        for pad in expand_pin(key, Some(pin_names)) {
            if let Some(prev) = out.get(pad.as_str()) {
                if prev.trim() != net.trim() {
                    return Err(format!(
                        "placement '{refdes}' pin_nets assigns conflicting nets '{prev}' and '{net}' to pad '{pad}'"
                    ));
                }
            } else {
                out.insert(pad.clone(), net.clone());
            }
        }
    }
    *pin_nets = out;
    Ok(())
}

pub(crate) fn check_subcircuit_pin_net_conflicts(
    placements: &[Placement],
    fp_pin_names: &HashMap<String, &BTreeMap<String, Vec<String>>>,
    sub_net_pins: &[(String, String, String)],
) -> Result<(), String> {
    if sub_net_pins.is_empty() {
        return Ok(());
    }
    let by_ref: HashMap<&str, &Placement> = placements
        .iter()
        .filter(|p| !p.refdes.trim().is_empty())
        .map(|p| (p.refdes.as_str(), p))
        .collect();
    for (sub_net, refdes, raw_pin) in sub_net_pins {
        let Some(&pl) = by_ref.get(refdes.as_str()) else {
            continue;
        };
        let pin_names = fp_pin_names.get(&pl.footprint).copied();
        for pad in expand_pin(raw_pin, pin_names) {
            if let Some(pl_net) = pl.pin_nets.get(pad.as_str())
                && pl_net.trim() != sub_net
            {
                return Err(format!(
                    "subcircuit placement '{refdes}' pin_nets assigns '{pl_net}' to pad '{pad}', conflicting with subcircuit net '{sub_net}'"
                ));
            }
        }
    }
    Ok(())
}

pub(crate) fn lower_nets_pin_aliases(
    placements: &[Placement],
    fp_pin_names: &HashMap<String, &BTreeMap<String, Vec<String>>>,
    nets: &mut BTreeMap<String, NetDef>,
) -> Result<(), String> {
    if nets.is_empty() {
        return Ok(());
    }
    let by_ref: HashMap<&str, &Placement> = placements
        .iter()
        .filter(|p| !p.refdes.trim().is_empty())
        .map(|p| (p.refdes.as_str(), p))
        .collect();
    let mut claimed: HashMap<(String, String), &str> = HashMap::new();
    for (net_name, nd) in nets.iter_mut() {
        if net_name.trim().is_empty() {
            continue;
        }
        let mut expanded = Vec::with_capacity(nd.pins.len());
        for (refdes, pin) in &nd.pins {
            let pl = by_ref.get(refdes.as_str()).copied();
            let pin_names = pl.and_then(|p| fp_pin_names.get(&p.footprint).copied());
            let pads = expand_pin(pin, pin_names);
            let multi_alias = pads.len() > 1;
            for pad in pads {
                if multi_alias
                    && let Some(pl_net) = pl.and_then(|p| p.pin_nets.get(pad.as_str()))
                    && pl_net.trim() != net_name
                {
                    return Err(format!(
                        "placement '{refdes}' pin_nets assigns '{pl_net}' to pad '{pad}', conflicting with multi-pad alias '{refdes}.{pin}' on net '{net_name}'"
                    ));
                }
                let key = (refdes.clone(), pad.clone());
                match claimed.entry(key.clone()) {
                    Entry::Occupied(e) => {
                        let prev_net = *e.get();
                        if prev_net != net_name.as_str() {
                            return Err(format!(
                                "conflicting net assignment for '{refdes}.{pad}': claimed by both '{prev_net}' and '{net_name}'"
                            ));
                        }
                    }
                    Entry::Vacant(e) => {
                        e.insert(net_name.as_str());
                        expanded.push(key);
                    }
                }
            }
        }
        nd.pins = expanded;
    }
    Ok(())
}

pub(crate) fn validate_graphics(owner: &str, graphics: &[Graphic]) -> Result<(), String> {
    for g in graphics {
        if let Graphic::Text {
            height_nm,
            stroke_nm,
            rot_deg,
            ..
        } = g
        {
            if *height_nm <= 0 {
                return Err(format!("{owner} text graphic height_nm must be > 0"));
            }
            if *stroke_nm <= 0 {
                return Err(format!("{owner} text graphic stroke_nm must be > 0"));
            }
            if !rot_deg.is_finite() {
                return Err(format!("{owner} text graphic rot_deg must be finite"));
            }
        }
    }
    Ok(())
}

pub(crate) fn validate_net_names(nets: &BTreeMap<String, NetDef>) -> Result<(), String> {
    for (key, nd) in nets {
        if !nd.name.trim().is_empty() && nd.name != *key {
            return Err(format!("net '{key}' has mismatched name '{}'", nd.name));
        }
    }
    Ok(())
}

pub(crate) fn backfill_net_names(nets: &mut BTreeMap<String, NetDef>) {
    for (key, nd) in nets {
        if nd.name.trim().is_empty() {
            nd.name = key.clone();
        }
    }
}

pub(crate) fn validate_optional_rule_clearances(rules: &DesignRules) -> Result<(), String> {
    for (name, val) in [
        ("mask_to_copper_nm", rules.mask_to_copper_nm),
        ("min_mask_bridge_nm", rules.min_mask_bridge_nm),
        ("silk_to_mask_nm", rules.silk_to_mask_nm),
        ("silk_to_edge_nm", rules.silk_to_edge_nm),
        ("silk_to_silk_nm", rules.silk_to_silk_nm),
        ("min_silk_text_height_nm", rules.min_silk_text_height_nm),
        ("min_silk_stroke_nm", rules.min_silk_stroke_nm),
    ] {
        if val.is_some_and(|v| v < 0) {
            return Err(format!("design rules {name} must be >= 0"));
        }
    }
    for (name, val) in [
        ("max_top_height_nm", rules.max_top_height_nm),
        ("max_bottom_height_nm", rules.max_bottom_height_nm),
    ] {
        if let Some(h) = val {
            validate_height_nm("design rules", name, h)?;
        }
    }
    Ok(())
}

const MAX_CURRENT_MA: f64 = 1e6;
const MAX_TEMP_RISE_C: f64 = 500.0;
const MAX_VOLTAGE_V: f64 = 100_000.0;

fn validate_electrical_fields(
    owner: &str,
    max_current_ma: Option<f64>,
    max_temp_rise_c: Option<f64>,
    voltage_v: Option<f64>,
    min_voltage_v: Option<f64>,
) -> Result<(), String> {
    if let Some(v) = max_current_ma
        && (!v.is_finite() || v <= 0.0 || v > MAX_CURRENT_MA)
    {
        return Err(format!(
            "{owner} max_current_ma must be finite and in (0, {MAX_CURRENT_MA}]"
        ));
    }
    if let Some(v) = max_temp_rise_c
        && (!v.is_finite() || v <= 0.0 || v > MAX_TEMP_RISE_C)
    {
        return Err(format!(
            "{owner} max_temp_rise_c must be finite and in (0, {MAX_TEMP_RISE_C}]"
        ));
    }
    if let Some(v) = voltage_v
        && (!v.is_finite() || v.abs() > MAX_VOLTAGE_V)
    {
        return Err(format!(
            "{owner} voltage_v must be finite and within +/-{MAX_VOLTAGE_V}"
        ));
    }
    if let Some(lo) = min_voltage_v {
        if !lo.is_finite() || lo.abs() > MAX_VOLTAGE_V {
            return Err(format!(
                "{owner} min_voltage_v must be finite and within +/-{MAX_VOLTAGE_V}"
            ));
        }
        let Some(hi) = voltage_v else {
            return Err(format!(
                "{owner} min_voltage_v requires voltage_v to be set"
            ));
        };
        if lo > hi {
            return Err(format!(
                "{owner} min_voltage_v ({lo}) must be <= voltage_v ({hi})"
            ));
        }
    }
    Ok(())
}

pub(crate) fn validate_net_classes(net_classes: &BTreeMap<String, NetClass>) -> Result<(), String> {
    for (name, nc) in net_classes {
        if nc.diff_pair_width_nm.is_some_and(|v| v <= 0) {
            return Err(format!("net_class '{name}' diff_pair_width_nm must be > 0"));
        }
        if nc.diff_pair_gap_nm.is_some_and(|v| v <= 0) {
            return Err(format!("net_class '{name}' diff_pair_gap_nm must be > 0"));
        }
        validate_electrical_fields(
            &format!("net_class '{name}'"),
            nc.max_current_ma,
            nc.max_temp_rise_c,
            nc.voltage_v,
            nc.min_voltage_v,
        )?;
    }
    Ok(())
}

pub(crate) fn validate_nets(nets: &BTreeMap<String, NetDef>) -> Result<(), String> {
    for (name, nd) in nets {
        validate_electrical_fields(
            &format!("net '{name}'"),
            nd.max_current_ma,
            nd.max_temp_rise_c,
            nd.voltage_v,
            nd.min_voltage_v,
        )?;
    }
    Ok(())
}

fn validate_flight_endpoints(
    owner: &str,
    from_refdes: Option<&str>,
    to_refdes: &[String],
    known_refs: Option<&HashSet<&str>>,
) -> Result<(), String> {
    let Some(src) = from_refdes else {
        if !to_refdes.is_empty() {
            return Err(format!(
                "{owner} cannot specify to_refdes without from_refdes"
            ));
        }
        return Ok(());
    };
    let src_trimmed = src.trim();
    if src_trimmed.is_empty() || src_trimmed != src {
        return Err(format!(
            "{owner} from_refdes '{src}' must be non-empty without leading/trailing whitespace"
        ));
    }
    validate_trimmed_list(&format!("{owner} to_refdes"), to_refdes)?;
    if to_refdes.iter().any(|dst| dst == src) {
        return Err(format!(
            "{owner} to_refdes cannot contain from_refdes '{src}'"
        ));
    }
    if let Some(known) = known_refs {
        if !known.contains(src) {
            return Err(format!(
                "{owner} from_refdes references unknown placement '{src}'"
            ));
        }
        for dst in to_refdes {
            if !known.contains(dst.as_str()) {
                return Err(format!(
                    "{owner} to_refdes references unknown placement '{dst}'"
                ));
            }
        }
    }
    Ok(())
}

pub(crate) fn validate_match_groups(
    rules: &[MatchGroupRule],
    placements: Option<&[Placement]>,
) -> Result<(), String> {
    let known_refs: Option<HashSet<&str>> = placements
        .filter(|_| rules.iter().any(|r| r.from_refdes.is_some()))
        .map(|pls| pls.iter().map(|p| p.refdes.as_str()).collect());
    for r in rules {
        validate_flight_endpoints(
            &format!("match_group '{}'", r.name),
            r.from_refdes.as_deref(),
            &r.to_refdes,
            known_refs.as_ref(),
        )?;
    }
    Ok(())
}

pub(crate) fn validate_diff_pairs(
    rules: &[DiffPairRule],
    placements: Option<&[Placement]>,
) -> Result<(), String> {
    let mut seen_names: HashSet<&str> = HashSet::with_capacity(rules.len());
    let mut seen_nets: HashMap<&str, &str> = HashMap::with_capacity(rules.len() * 2);
    let known_refs: Option<HashSet<&str>> = placements
        .filter(|_| rules.iter().any(|r| r.from_refdes.is_some()))
        .map(|pls| pls.iter().map(|p| p.refdes.as_str()).collect());
    for r in rules {
        let name = r.name.trim();
        if name.is_empty() {
            return Err("diff_pair rule name cannot be empty".into());
        }
        if name != r.name {
            return Err(format!(
                "diff_pair rule name '{}' cannot have leading/trailing whitespace",
                r.name
            ));
        }
        if !seen_names.insert(name) {
            return Err(format!("duplicate diff_pair name '{name}'"));
        }
        let pos = r.pos_net.trim();
        let neg = r.neg_net.trim();
        if pos.is_empty() || neg.is_empty() {
            return Err(format!(
                "diff_pair '{name}' pos_net and neg_net must be non-empty"
            ));
        }
        if pos != r.pos_net || neg != r.neg_net {
            return Err(format!(
                "diff_pair '{name}' pos_net and neg_net cannot have leading/trailing whitespace"
            ));
        }
        if pos == neg {
            return Err(format!(
                "diff_pair '{name}' pos_net and neg_net must be distinct ('{pos}')"
            ));
        }
        for net in [pos, neg] {
            if let Some(prev) = seen_nets.insert(net, name) {
                return Err(format!(
                    "net '{net}' appears in multiple diff_pairs ('{prev}' and '{name}')"
                ));
            }
        }
        if r.width_nm.is_some_and(|v| v <= 0) {
            return Err(format!("diff_pair '{name}' width_nm must be > 0"));
        }
        if r.gap_nm.is_some_and(|v| v <= 0) {
            return Err(format!("diff_pair '{name}' gap_nm must be > 0"));
        }
        for (field, val) in [
            ("max_skew_nm", r.max_skew_nm),
            ("gap_tolerance_nm", r.gap_tolerance_nm),
            ("max_uncoupled_nm", r.max_uncoupled_nm),
        ] {
            if val.is_some_and(|v| v < 0) {
                return Err(format!("diff_pair '{name}' {field} must be >= 0"));
            }
        }
        if r.target_zdiff_ohm
            .is_some_and(|z| !z.is_finite() || z <= 0.0)
        {
            return Err(format!(
                "diff_pair '{name}' target_zdiff_ohm must be finite and > 0"
            ));
        }
        if r.zdiff_tolerance_pct
            .is_some_and(|t| !(0.0..100.0).contains(&t))
        {
            return Err(format!(
                "diff_pair '{name}' zdiff_tolerance_pct must be finite and in [0, 100)"
            ));
        }
        validate_trimmed_list(&format!("diff_pair '{name}' layers"), &r.layers)?;
        validate_trimmed_list(&format!("diff_pair '{name}' ref_layers"), &r.ref_layers)?;
        validate_flight_endpoints(
            &format!("diff_pair '{name}'"),
            r.from_refdes.as_deref(),
            &r.to_refdes,
            known_refs.as_ref(),
        )?;
    }
    Ok(())
}

fn validate_trimmed_list(owner: &str, items: &[String]) -> Result<(), String> {
    for s in items {
        let t = s.trim();
        if t.is_empty() || t != s {
            return Err(format!("{owner} contains empty or untrimmed entry '{s}'"));
        }
    }
    Ok(())
}

pub(crate) fn validate_impedance_rules(rules: &[ImpedanceRule]) -> Result<(), String> {
    let mut seen_names: HashSet<&str> = HashSet::with_capacity(rules.len());
    for r in rules {
        let name = r.name.trim();
        if name.is_empty() || name != r.name {
            return Err(format!(
                "impedance rule name '{}' must be non-empty without leading/trailing whitespace",
                r.name
            ));
        }
        if !seen_names.insert(name) {
            return Err(format!("duplicate impedance rule name '{name}'"));
        }
        if !r.target_ohm.is_finite() || r.target_ohm <= 0.0 {
            return Err(format!(
                "impedance rule '{name}' target_ohm must be finite and > 0"
            ));
        }
        if !(0.0..100.0).contains(&r.tolerance_pct) {
            return Err(format!(
                "impedance rule '{name}' tolerance_pct must be finite and in [0, 100)"
            ));
        }
        if let Some(ref nc) = r.net_class {
            let t = nc.trim();
            if t.is_empty() || t != nc {
                return Err(format!(
                    "impedance rule '{name}' net_class '{nc}' must be non-empty and trimmed"
                ));
            }
        }
        if r.nets.is_empty() && r.net_class.is_none() {
            return Err(format!(
                "impedance rule '{name}' must specify non-empty nets and/or net_class"
            ));
        }
        validate_trimmed_list(&format!("impedance rule '{name}' nets"), &r.nets)?;
        validate_trimmed_list(&format!("impedance rule '{name}' layers"), &r.layers)?;
        validate_trimmed_list(
            &format!("impedance rule '{name}' ref_layers"),
            &r.ref_layers,
        )?;
    }
    Ok(())
}

fn validate_layer_and_ref_lists(
    owner: &str,
    copper_layers: &[String],
    layers: &[String],
    ref_layers: &[String],
) -> Result<(), String> {
    for l in layers {
        if !copper_layers.contains(l) {
            return Err(format!("{owner} references unknown copper layer '{l}'"));
        }
    }
    for rl in ref_layers {
        if !copper_layers.contains(rl) {
            return Err(format!(
                "{owner} ref_layers references unknown copper layer '{rl}'"
            ));
        }
    }
    if !ref_layers.is_empty() {
        for l in layers {
            if !ref_layers.iter().any(|rl| rl != l) {
                return Err(format!(
                    "{owner} layer '{l}' has no valid reference layer in ref_layers distinct from itself"
                ));
            }
        }
    }
    Ok(())
}

pub(crate) fn validate_impedance_board_refs(
    copper_layers: &[String],
    net_classes: &BTreeMap<String, NetClass>,
    impedance: &[ImpedanceRule],
    diff_pairs: &[DiffPairRule],
) -> Result<(), String> {
    for r in impedance {
        validate_layer_and_ref_lists(
            &format!("impedance rule '{}'", r.name),
            copper_layers,
            &r.layers,
            &r.ref_layers,
        )?;
        if let Some(ref nc) = r.net_class
            && nc != "Default"
            && !net_classes.contains_key(nc)
        {
            return Err(format!(
                "impedance rule '{}' references unknown net_class '{nc}'",
                r.name
            ));
        }
    }
    for r in diff_pairs {
        validate_layer_and_ref_lists(
            &format!("diff_pair '{}'", r.name),
            copper_layers,
            &r.layers,
            &r.ref_layers,
        )?;
    }
    Ok(())
}

pub(crate) fn validate_stackup(stackup: &Stackup, layer_count: usize) -> Result<(), String> {
    if stackup.thickness_nm <= 0 {
        return Err("stackup.thickness_nm must be > 0".into());
    }
    if stackup.dielectric_nm.iter().any(|&d| d <= 0) {
        return Err("stackup.dielectric_nm entries must be > 0".into());
    }
    let expected_dielectrics = layer_count.saturating_sub(1).max(1);
    if !stackup.dielectric_nm.is_empty() && stackup.dielectric_nm.len() != expected_dielectrics {
        return Err(format!(
            "stackup.dielectric_nm length ({}) must equal {expected_dielectrics}",
            stackup.dielectric_nm.len()
        ));
    }
    for (name, vals, min_val) in [
        ("dielectric_er", &stackup.dielectric_er, 1.0),
        (
            "dielectric_loss_tangent",
            &stackup.dielectric_loss_tangent,
            0.0,
        ),
    ] {
        if vals.iter().any(|&v| !v.is_finite() || v < min_val) {
            return Err(format!(
                "stackup.{name} entries must be finite and >= {min_val:.1}"
            ));
        }
        if !vals.is_empty() && vals.len() != 1 && vals.len() != expected_dielectrics {
            return Err(format!(
                "stackup.{name} length ({}) must be 0, 1, or {expected_dielectrics}",
                vals.len()
            ));
        }
    }
    Ok(())
}

pub(crate) fn validate_via_spans(
    rules: &DesignRules,
    net_classes: &BTreeMap<String, NetClass>,
    cu_layers: &[String],
) -> Result<(), String> {
    let min_ring_2x = rules.min_annular_ring_nm.saturating_mul(2);
    let mut seen: HashSet<(usize, usize)> = HashSet::new();
    for (i, s) in rules.via_spans.iter().enumerate() {
        let label = if s.name.is_empty() {
            format!("via_spans[{i}]")
        } else {
            format!("via_spans[{i}] ('{}')", s.name)
        };
        let Some(i0) = cu_layers.iter().position(|l| l == &s.layers.0) else {
            return Err(format!(
                "{label} references unknown copper layer '{}'",
                s.layers.0
            ));
        };
        let Some(i1) = cu_layers.iter().position(|l| l == &s.layers.1) else {
            return Err(format!(
                "{label} references unknown copper layer '{}'",
                s.layers.1
            ));
        };
        if i0 == i1 {
            return Err(format!(
                "{label} layers '{}' and '{}' must be distinct",
                s.layers.0, s.layers.1
            ));
        }
        let (lo, hi) = (i0.min(i1), i0.max(i1));
        if !seen.insert((lo, hi)) {
            return Err(format!(
                "{label} duplicates span ({}, {})",
                cu_layers[lo], cu_layers[hi]
            ));
        }
        if s.microvia && hi - lo != 1 {
            return Err(format!(
                "{label} microvia span ({}, {}) must connect adjacent layers",
                s.layers.0, s.layers.1
            ));
        }
        if s.via_dia_nm.is_some_and(|d| d <= 0) {
            return Err(format!("{label} via_dia_nm must be > 0"));
        }
        if s.via_drill_nm.is_some_and(|d| d <= 0) {
            return Err(format!("{label} via_drill_nm must be > 0"));
        }
        let eff_drill = s.via_drill_nm.unwrap_or(rules.via_drill_nm);
        let eff_dia = s.via_dia_nm.unwrap_or(rules.via_dia_nm);
        if eff_dia <= eff_drill || eff_dia < eff_drill.saturating_add(min_ring_2x) {
            return Err(format!(
                "{label} via_dia_nm ({eff_dia}) must exceed drill ({eff_drill}) by at least 2 * min_annular_ring_nm ({min_ring_2x})"
            ));
        }
    }
    for (name, nc) in net_classes {
        if let Some((ref a, ref b)) = nc.via_layers {
            let Some(i0) = cu_layers.iter().position(|l| l == a) else {
                return Err(format!(
                    "net_class '{name}' via_layers references unknown copper layer '{a}'"
                ));
            };
            let Some(i1) = cu_layers.iter().position(|l| l == b) else {
                return Err(format!(
                    "net_class '{name}' via_layers references unknown copper layer '{b}'"
                ));
            };
            if i0 == i1 {
                return Err(format!(
                    "net_class '{name}' via_layers '{a}' and '{b}' must be distinct"
                ));
            }
        }
    }
    Ok(())
}

pub(crate) fn validate_via_stitching(
    specs: &[ViaStitchSpec],
    cu_layers: &[String],
    rules: &DesignRules,
    net_classes: &BTreeMap<String, NetClass>,
    nets: &BTreeMap<String, NetDef>,
) -> Result<(), String> {
    let min_ring_2x = rules.min_annular_ring_nm.saturating_mul(2);
    for (i, s) in specs.iter().enumerate() {
        if s.net.trim().is_empty() || s.net != s.net.trim() {
            return Err(format!(
                "via_stitching[{i}] net cannot be empty or have leading/trailing whitespace"
            ));
        }
        if s.pitch_nm < 10_000 {
            return Err(format!(
                "via_stitching[{i}] pitch_nm ({}) must be >= 10000",
                s.pitch_nm
            ));
        }
        if s.via_dia_nm.is_some_and(|d| d <= 0) {
            return Err(format!("via_stitching[{i}] via_dia_nm must be > 0"));
        }
        if s.via_drill_nm.is_some_and(|d| d <= 0) {
            return Err(format!("via_stitching[{i}] via_drill_nm must be > 0"));
        }
        let nc = nets.get(&s.net).and_then(|nd| net_classes.get(&nd.class));
        let base_drill = nc.map_or(rules.via_drill_nm, |c| c.via_drill_nm);
        let base_dia = nc
            .map_or(rules.via_dia_nm, |c| c.via_dia_nm)
            .max(base_drill.saturating_add(min_ring_2x));
        let eff_drill = s.via_drill_nm.unwrap_or(base_drill);
        let eff_dia = s.via_dia_nm.unwrap_or(base_dia);
        if s.via_dia_nm.is_some()
            && (eff_dia <= eff_drill || eff_dia < eff_drill.saturating_add(min_ring_2x))
        {
            return Err(format!(
                "via_stitching[{i}] via_dia_nm ({eff_dia}) must exceed drill ({eff_drill}) by at least 2 * min_annular_ring_nm ({min_ring_2x})"
            ));
        }
        if s.clearance_nm.is_some_and(|c| c < 0) {
            return Err(format!("via_stitching[{i}] clearance_nm must be >= 0"));
        }
        if s.edge_offset_nm.is_some_and(|o| o < 0) {
            return Err(format!("via_stitching[{i}] edge_offset_nm must be >= 0"));
        }
        if !s.layers.is_empty() {
            let mut distinct: HashSet<&str> = HashSet::new();
            for l in &s.layers {
                if !cu_layers.contains(l) {
                    return Err(format!(
                        "via_stitching[{i}] references unknown copper layer '{l}'"
                    ));
                }
                distinct.insert(l.as_str());
            }
            if distinct.len() < 2 {
                return Err(format!(
                    "via_stitching[{i}] layers must include at least 2 distinct copper layers"
                ));
            }
        }
        if !s.region.is_empty() {
            if s.region.len() < 3 {
                return Err(format!(
                    "via_stitching[{i}] region must have at least 3 vertices"
                ));
            }
            if polygon_signed_area_2(&s.region) == 0 {
                return Err(format!(
                    "via_stitching[{i}] region polygon must have non-zero area"
                ));
            }
        }
    }
    Ok(())
}

pub(crate) fn validate_pours(pours: &[PourSpec]) -> Result<(), String> {
    for (i, p) in pours.iter().enumerate() {
        if let Some(neck) = p.min_neck_nm
            && neck < 0
        {
            let label = if p.name.trim().is_empty() {
                format!("pours[{i}]")
            } else {
                format!("pour '{}'", p.name)
            };
            return Err(format!("{label} min_neck_nm ({neck}) must be >= 0"));
        }
    }
    Ok(())
}

pub(crate) fn validate_teardrops(cfg: &TeardropConfig) -> Result<(), String> {
    if !cfg.length_ratio.is_finite() || cfg.length_ratio <= 0.0 || cfg.length_ratio > 5.0 {
        return Err(format!(
            "teardrops.length_ratio ({}) must be finite and in (0, 5.0]",
            cfg.length_ratio
        ));
    }
    if !cfg.width_ratio.is_finite() || cfg.width_ratio <= 0.0 || cfg.width_ratio > 1.0 {
        return Err(format!(
            "teardrops.width_ratio ({}) must be finite and in (0, 1.0]",
            cfg.width_ratio
        ));
    }
    if cfg.max_length_nm <= 0 || cfg.max_width_nm <= 0 {
        return Err("teardrops max_length_nm and max_width_nm must be > 0".into());
    }
    Ok(())
}

pub fn validate_board_ir_pins(ir: &BoardIr, path: &Path) -> Result<(), String> {
    let cu_layers = ir.copper_layer_names();
    validate_optional_rule_clearances(&ir.rules)
        .map_err(|e| format!("board IR '{}': {e}", path.display()))?;
    validate_via_spans(&ir.rules, &ir.net_classes, &cu_layers)
        .map_err(|e| format!("board IR '{}': {e}", path.display()))?;
    validate_via_stitching(
        &ir.via_stitching,
        &cu_layers,
        &ir.rules,
        &ir.net_classes,
        &ir.nets,
    )
    .map_err(|e| format!("board IR '{}': {e}", path.display()))?;
    validate_teardrops(&ir.teardrops).map_err(|e| format!("board IR '{}': {e}", path.display()))?;
    validate_pours(&ir.pours).map_err(|e| format!("board IR '{}': {e}", path.display()))?;
    validate_net_classes(&ir.net_classes)
        .map_err(|e| format!("board IR '{}': {e}", path.display()))?;
    validate_diff_pairs(&ir.constraints.diff_pairs, Some(&ir.placements))
        .map_err(|e| format!("board IR '{}': {e}", path.display()))?;
    validate_match_groups(&ir.constraints.match_groups, Some(&ir.placements))
        .map_err(|e| format!("board IR '{}': {e}", path.display()))?;
    validate_impedance_rules(&ir.constraints.impedance)
        .map_err(|e| format!("board IR '{}': {e}", path.display()))?;
    validate_impedance_board_refs(
        &ir.copper_layer_names(),
        &ir.net_classes,
        &ir.constraints.impedance,
        &ir.constraints.diff_pairs,
    )
    .map_err(|e| format!("board IR '{}': {e}", path.display()))?;
    validate_stackup(&ir.stackup, ir.layers.len())
        .map_err(|e| format!("board IR '{}': {e}", path.display()))?;
    validate_net_names(&ir.nets).map_err(|e| format!("board IR '{}': {e}", path.display()))?;
    validate_nets(&ir.nets).map_err(|e| format!("board IR '{}': {e}", path.display()))?;
    ir.fab
        .validate()
        .map_err(|e| format!("board IR '{}': {e}", path.display()))?;
    validate_graphics("board", &ir.graphics)
        .map_err(|e| format!("board IR '{}': {e}", path.display()))?;
    validate_keepouts("board", &ir.keepouts)
        .map_err(|e| format!("board IR '{}': {e}", path.display()))?;
    for (name, fp) in &ir.footprints {
        let owner = format!("footprint '{name}'");
        if let Some(h) = fp.height_nm {
            validate_height_nm(&owner, "height_nm", h)
                .map_err(|e| format!("board IR '{}': {e}", path.display()))?;
        }
        if let Some(off) = fp.cpl_offset_nm {
            validate_cpl_offset_nm(&owner, "cpl_offset_nm", off)
                .map_err(|e| format!("board IR '{}': {e}", path.display()))?;
        }
        validate_pads(&owner, &fp.pads)
            .map_err(|e| format!("board IR '{}': {e}", path.display()))?;
        if !fp.courtyard.is_empty() {
            validate_courtyard(&owner, &fp.courtyard)
                .map_err(|e| format!("board IR '{}': {e}", path.display()))?;
        }
        validate_models(&owner, &fp.models)
            .map_err(|e| format!("board IR '{}': {e}", path.display()))?;
        validate_keepouts(&owner, &fp.keepouts)
            .map_err(|e| format!("board IR '{}': {e}", path.display()))?;
        validate_pin_types_for_footprint("footprint", name, fp, &fp.pin_types)
            .map_err(|e| format!("board IR '{}': {e}", path.display()))?;
        validate_graphics(&format!("footprint '{name}'"), &fp.graphics)
            .map_err(|e| format!("board IR '{}': {e}", path.display()))?;
    }
    for p in &ir.placements {
        if p.locked && p.unplaced {
            return Err(format!(
                "board IR '{}' placement '{}' cannot be both locked and unplaced",
                path.display(),
                p.refdes
            ));
        }
        if let Some(h) = p.height_nm {
            validate_height_nm(&format!("placement '{}'", p.refdes), "height_nm", h)
                .map_err(|e| format!("board IR '{}': {e}", path.display()))?;
        }
        if let Some(off) = p.cpl_offset_nm {
            validate_cpl_offset_nm(&format!("placement '{}'", p.refdes), "cpl_offset_nm", off)
                .map_err(|e| format!("board IR '{}': {e}", path.display()))?;
        }
        if p.footprint.trim().is_empty() {
            return Err(format!(
                "board IR '{}' placement '{}' has empty footprint",
                path.display(),
                p.refdes
            ));
        }
        if !p.pin_types.is_empty()
            && let Some(fp) = ir.footprints.get(&p.footprint)
        {
            validate_pin_types_for_footprint("placement", &p.refdes, fp, &p.pin_types)
                .map_err(|e| format!("board IR '{}': {e}", path.display()))?;
        }
    }
    Ok(())
}
