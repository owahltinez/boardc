use std::collections::{BTreeMap, HashMap};

use serde_json::Value;

use crate::ir::{DesignRules, NetClass, Nm, mm};

fn json_mm(val: &Value, key: &str) -> Option<Nm> {
    val.get(key)
        .and_then(Value::as_f64)
        .filter(|&v| v > 0.0)
        .map(mm)
}

fn json_opt_mm_under_sev(
    val: &Value,
    key: &str,
    sev: Option<&str>,
    error_only: bool,
) -> Option<Nm> {
    if (error_only && sev != Some("error")) || sev == Some("ignore") {
        return None;
    }
    let v = val.get(key).and_then(Value::as_f64)?;
    if v > 0.0 {
        Some(mm(v))
    } else if v == 0.0 && matches!(sev, Some("error" | "warning")) {
        Some(0)
    } else {
        None
    }
}

pub(crate) fn parse_kicad_pro(
    src: &str,
    rules: &mut DesignRules,
    net_classes: &mut BTreeMap<String, NetClass>,
    assignments: &mut HashMap<String, String>,
) -> Result<(), String> {
    let root: Value =
        serde_json::from_str(src).map_err(|e| format!("failed to parse .kicad_pro JSON: {e}"))?;
    let mut has_min_via_dia = false;
    let mut has_min_via_drill = false;
    let design_settings = root.get("board").and_then(|b| b.get("design_settings"));
    let rule_sevs = design_settings.and_then(|d| d.get("rule_severities"));
    let sev = |key: &str| rule_sevs.and_then(|s| s.get(key)).and_then(Value::as_str);
    if matches!(sev("silk_overlap"), Some("error" | "warning")) {
        rules.silk_to_silk_nm = Some(0);
    }
    if let Some(r) = design_settings.and_then(|d| d.get("rules")) {
        for (key, dst) in [
            ("min_track_width", &mut rules.track_width_nm),
            ("min_clearance", &mut rules.clearance_nm),
            ("min_via_annular_width", &mut rules.min_annular_ring_nm),
            ("min_hole_to_hole", &mut rules.hole_to_hole_nm),
            ("min_copper_edge_clearance", &mut rules.edge_clearance_nm),
            ("min_silk_clearance", &mut rules.silk_clearance_nm),
        ] {
            if let Some(v) = json_mm(r, key) {
                *dst = v;
            }
        }
        if let Some(v) = json_mm(r, "min_via_diameter") {
            rules.via_dia_nm = v;
            has_min_via_dia = true;
        }
        if let Some(v) = json_mm(r, "min_through_hole_diameter") {
            rules.via_drill_nm = v;
            has_min_via_drill = true;
        }
        if let Some(v) = json_mm(r, "min_hole_clearance") {
            rules.hole_clearance_nm = Some(v);
        }
        for (key, sev_key, error_only, dst) in [
            (
                "solder_mask_to_copper_clearance",
                "solder_mask_bridge",
                false,
                &mut rules.mask_to_copper_nm,
            ),
            (
                "solder_mask_min_width",
                "solder_mask_bridge",
                false,
                &mut rules.min_mask_bridge_nm,
            ),
            (
                "min_text_height",
                "text_height",
                true,
                &mut rules.min_silk_text_height_nm,
            ),
            (
                "min_text_thickness",
                "text_thickness",
                true,
                &mut rules.min_silk_stroke_nm,
            ),
        ] {
            if let Some(v) = json_opt_mm_under_sev(r, key, sev(sev_key), error_only) {
                *dst = Some(v);
            }
        }
    }
    if let Some(ns) = root.get("net_settings") {
        if let Some(classes) = ns.get("classes").and_then(Value::as_array) {
            for c in classes {
                let Some(name) = c.get("name").and_then(Value::as_str) else {
                    continue;
                };
                let nc = NetClass {
                    name: name.to_string(),
                    track_width_nm: json_mm(c, "track_width").unwrap_or(rules.track_width_nm),
                    clearance_nm: json_mm(c, "clearance").unwrap_or(rules.clearance_nm),
                    via_dia_nm: json_mm(c, "via_diameter").unwrap_or(rules.via_dia_nm),
                    via_drill_nm: json_mm(c, "via_drill").unwrap_or(rules.via_drill_nm),
                    diff_pair_width_nm: json_mm(c, "diff_pair_width"),
                    diff_pair_gap_nm: json_mm(c, "diff_pair_gap"),
                    via_layers: None,
                    max_current_ma: None,
                    max_temp_rise_c: None,
                    voltage_v: None,
                    min_voltage_v: None,
                };
                if name == "Default" {
                    if !has_min_via_dia {
                        rules.via_dia_nm = nc.via_dia_nm;
                    }
                    if !has_min_via_drill {
                        rules.via_drill_nm = nc.via_drill_nm;
                    }
                }
                net_classes.insert(name.to_string(), nc);
            }
        }
        if let Some(map) = ns.get("netclass_assignments").and_then(Value::as_object) {
            for (net, cls) in map {
                if let Some(cls_name) = cls.as_str() {
                    assignments.insert(net.clone(), cls_name.to_string());
                } else if let Some(arr) = cls.as_array()
                    && let Some(first) = arr.first().and_then(Value::as_str)
                {
                    assignments.insert(net.clone(), first.to_string());
                }
            }
        }
    }
    Ok(())
}
