use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use crate::erc::{is_unconnected_net, net_def_pin_index};
use crate::ir::{BoardIr, PadKind, PinType, Placement};
use crate::schematic::{NetMeta, NetRole, SchComponent, SchGroup, SchPin};

const FLAG_PALETTE: [&str; 8] = [
    "#1d4ed8", "#0369a1", "#0f766e", "#6d28d9", "#9333ea", "#b45309", "#047857", "#4338ca",
];

fn net_color(name: &str) -> &'static str {
    let mut h: u32 = 2166136261;
    for &b in name.as_bytes() {
        h ^= b as u32;
        h = h.wrapping_mul(16777619);
    }
    FLAG_PALETTE[(h as usize) % FLAG_PALETTE.len()]
}

fn nat_cmp(a: &str, b: &str) -> std::cmp::Ordering {
    let (ab, bb) = (a.as_bytes(), b.as_bytes());
    let (mut i, mut j) = (0usize, 0usize);
    while i < ab.len() && j < bb.len() {
        if ab[i].is_ascii_digit() && bb[j].is_ascii_digit() {
            let (sa, sb) = (i, j);
            while i < ab.len() && ab[i].is_ascii_digit() {
                i += 1;
            }
            while j < bb.len() && bb[j].is_ascii_digit() {
                j += 1;
            }
            let (na, nb) = (&a[sa..i], &b[sb..j]);
            let (ta, tb) = (na.trim_start_matches('0'), nb.trim_start_matches('0'));
            let ord = ta
                .len()
                .cmp(&tb.len())
                .then_with(|| ta.cmp(tb))
                .then_with(|| na.len().cmp(&nb.len()));
            if ord != std::cmp::Ordering::Equal {
                return ord;
            }
        } else {
            let ord = ab[i].to_ascii_lowercase().cmp(&bb[j].to_ascii_lowercase());
            if ord != std::cmp::Ordering::Equal {
                return ord;
            }
            i += 1;
            j += 1;
        }
    }
    ab.len().cmp(&bb.len()).then_with(|| a.cmp(b))
}

fn is_ground_net(name: &str) -> bool {
    let u = name.trim().to_ascii_uppercase();
    matches!(
        u.as_str(),
        "GND" | "AGND" | "DGND" | "PGND" | "VSS" | "AVSS" | "DVSS"
    ) || u.starts_with("GND_")
        || u.ends_with("_GND")
        || u.starts_with("VSS_")
        || u.ends_with("_VSS")
}

fn has_power_prefix(name: &str) -> bool {
    let u = name.trim().to_ascii_uppercase();
    const PREFIXES: [&str; 14] = [
        "VCC", "VDD", "VBUS", "VBAT", "+3V3", "+5V", "3V3", "5V", "12V", "24V", "V33", "V5", "VIN",
        "VOUT",
    ];
    PREFIXES.iter().any(|p| {
        u.strip_prefix(p).is_some_and(|rest| {
            rest.is_empty()
                || rest.starts_with('_')
                || rest.starts_with('+')
                || rest.starts_with('-')
                || rest.as_bytes()[0].is_ascii_digit()
        })
    })
}

pub(crate) fn format_voltage_compact(lo: f64, hi: f64) -> String {
    let fmt_v = |v: f64| {
        if v.fract().abs() < 1e-6 {
            format!("{v:.0}V")
        } else {
            format!("{v:.1}V")
        }
    };
    if (hi - lo).abs() < 1e-6 {
        fmt_v(hi)
    } else {
        format!("{}..{}", fmt_v(lo), fmt_v(hi))
    }
}

pub(crate) fn format_current_compact(ma: f64) -> String {
    if ma >= 1000.0 {
        let a = ma / 1000.0;
        if a.fract().abs() < 1e-6 {
            format!("{a:.0}A")
        } else {
            format!("{a:.2}A")
        }
    } else {
        format!("{ma:.0}mA")
    }
}

fn net_electrical_tag(board: &BoardIr, net: &str) -> Option<String> {
    let v = board
        .net_voltage_range_v(net)
        .map(|(lo, hi)| format_voltage_compact(lo, hi));
    let i = board.net_max_current_ma(net).map(format_current_compact);
    match (v, i) {
        (Some(vs), Some(is)) => Some(format!("{vs} {is}")),
        (Some(vs), None) => Some(vs),
        (None, Some(is)) => Some(is),
        (None, None) => None,
    }
}

fn assign_pin_sides(mut pins: Vec<SchPin>) -> (Vec<SchPin>, Vec<SchPin>) {
    if pins.len() == 2 {
        let right = pins.split_off(1);
        return (pins, right);
    }
    let (mut left, mut right, mut neutral) = (Vec::new(), Vec::new(), Vec::new());
    for p in pins {
        match p.pin_type {
            Some(PinType::In | PinType::PowerIn) => left.push(p),
            Some(
                PinType::Out
                | PinType::PowerOut
                | PinType::Tri
                | PinType::OpenCollector
                | PinType::OpenEmitter
                | PinType::Bidir,
            ) => right.push(p),
            _ => neutral.push(p),
        }
    }
    for p in neutral {
        if left.len() <= right.len() {
            left.push(p);
        } else {
            right.push(p);
        }
    }
    (left, right)
}

fn resolve_pin_net<'a>(
    pl: &'a Placement,
    pin: &str,
    net_def_pins: &HashMap<(&'a str, &'a str), &'a str>,
) -> Option<&'a str> {
    pl.pin_nets
        .get(pin)
        .map(String::as_str)
        .or_else(|| net_def_pins.get(&(pl.refdes.as_str(), pin)).copied())
        .filter(|s| !s.trim().is_empty())
}

pub(crate) fn build_electrical_rows<'a>(
    board: &'a BoardIr,
    nets: &'a BTreeMap<String, NetMeta>,
) -> Vec<(&'a str, &'a str, String, String, String, usize)> {
    let mut rows = Vec::new();
    for (name, meta) in nets {
        let max_i = board.net_max_current_ma(name);
        let volt_r = board.net_voltage_range_v(name);
        if max_i.is_none() && volt_r.is_none() {
            continue;
        }
        let class = board
            .nets
            .get(name.as_str())
            .map_or("Default", |nd| nd.class.as_str());
        let volt = volt_r.map_or_else(|| "-".into(), |(lo, hi)| format_voltage_compact(lo, hi));
        let cur = max_i.map_or_else(|| "-".into(), format_current_compact);
        let dt = if max_i.is_some() {
            format!("{:.0} C", board.net_max_temp_rise_c(name))
        } else {
            "-".into()
        };
        rows.push((name.as_str(), class, volt, cur, dt, meta.pin_count));
    }
    rows
}

pub(crate) fn extract_schematic_data(
    board: &BoardIr,
) -> (Vec<SchComponent>, Vec<SchGroup>, BTreeMap<String, NetMeta>) {
    let net_def_pins = net_def_pin_index(board);
    let copper_nets: HashSet<&str> = board
        .pours
        .iter()
        .map(|p| p.net.as_str())
        .chain(board.filled_pours.iter().map(|p| p.net.as_str()))
        .chain(board.tracks.iter().map(|t| t.net.as_str()))
        .filter(|s| !s.trim().is_empty())
        .collect();

    let mut raw_pin_counts: HashMap<String, usize> = HashMap::new();
    let mut comp_pins_raw: Vec<(usize, Vec<String>)> = Vec::with_capacity(board.placements.len());
    for (idx, pl) in board.placements.iter().enumerate() {
        let mut pin_names: Vec<String> = Vec::new();
        let mut seen = HashSet::new();
        if let Some(fp) = board.footprints.get(&pl.footprint) {
            for pad in &fp.pads {
                if pad.kind != PadKind::Npth
                    && !pad.name.is_empty()
                    && seen.insert(pad.name.clone())
                {
                    pin_names.push(pad.name.clone());
                }
            }
        } else {
            for pin in pl.pin_nets.keys() {
                if !pin.is_empty() && seen.insert(pin.clone()) {
                    pin_names.push(pin.clone());
                }
            }
            for &(refdes, pin) in net_def_pins.keys() {
                if refdes == pl.refdes && !pin.is_empty() && seen.insert(pin.to_string()) {
                    pin_names.push(pin.to_string());
                }
            }
        }
        pin_names.sort_by(|a, b| nat_cmp(a, b));
        for pin in &pin_names {
            if let Some(net) = resolve_pin_net(pl, pin, &net_def_pins) {
                *raw_pin_counts.entry(net.to_string()).or_insert(0) += 1;
            }
        }
        comp_pins_raw.push((idx, pin_names));
    }

    let mut comps = Vec::with_capacity(board.placements.len());
    let mut top_indices = Vec::new();
    let mut sub_map: BTreeMap<String, Vec<usize>> = BTreeMap::new();
    for (idx, pin_names) in comp_pins_raw {
        let pl = &board.placements[idx];
        let fp = board.footprints.get(&pl.footprint);
        let pins: Vec<SchPin> = pin_names
            .into_iter()
            .map(|num| {
                let net = resolve_pin_net(pl, &num, &net_def_pins).and_then(|n| {
                    let power_driven = board.nets.get(n).is_some_and(|nd| nd.power_driven);
                    if is_unconnected_net(n)
                        && raw_pin_counts.get(n).copied().unwrap_or(0) <= 1
                        && !copper_nets.contains(n)
                        && !power_driven
                    {
                        None
                    } else {
                        Some(n.to_string())
                    }
                });
                let label = pl
                    .pin_labels
                    .get(&num)
                    .or_else(|| fp.and_then(|f| f.pin_labels.get(&num)))
                    .cloned();
                let pin_type = pl
                    .pin_types
                    .get(&num)
                    .or_else(|| fp.and_then(|f| f.pin_types.get(&num)))
                    .copied();
                SchPin {
                    num,
                    label,
                    pin_type,
                    net,
                }
            })
            .collect();
        let (left_pins, right_pins) = assign_pin_sides(pins);
        let ci = comps.len();
        match pl
            .subcircuit
            .as_deref()
            .map(str::trim)
            .filter(|s| !s.is_empty())
        {
            Some(s) => sub_map.entry(s.to_string()).or_default().push(ci),
            None => top_indices.push(ci),
        }
        comps.push(SchComponent {
            refdes: if pl.refdes.trim().is_empty() {
                "<unnamed>".into()
            } else {
                pl.refdes.clone()
            },
            value: pl.value.clone(),
            footprint: pl.footprint.clone(),
            dnp: pl.dnp,
            left_pins,
            right_pins,
        });
    }

    let has_subcircuits = !sub_map.is_empty();
    let mut groups = Vec::new();
    if !top_indices.is_empty() {
        top_indices.sort_by(|&a, &b| nat_cmp(&comps[a].refdes, &comps[b].refdes));
        groups.push(SchGroup {
            title: if has_subcircuits {
                "Top Level".into()
            } else {
                String::new()
            },
            has_frame: has_subcircuits,
            is_subcircuit: false,
            comp_indices: top_indices,
        });
    }
    for (name, mut idxs) in sub_map {
        idxs.sort_by(|&a, &b| nat_cmp(&comps[a].refdes, &comps[b].refdes));
        groups.push(SchGroup {
            title: name,
            has_frame: true,
            is_subcircuit: true,
            comp_indices: idxs,
        });
    }

    let mut comp_group = vec![0usize; comps.len()];
    for (gi, g) in groups.iter().enumerate() {
        for &ci in &g.comp_indices {
            comp_group[ci] = gi;
        }
    }

    let mut net_stats: BTreeMap<String, (usize, BTreeSet<usize>, bool)> = BTreeMap::new();
    for (ci, c) in comps.iter().enumerate() {
        for p in c.left_pins.iter().chain(&c.right_pins) {
            if let Some(ref net) = p.net {
                let e = net_stats
                    .entry(net.clone())
                    .or_insert_with(|| (0, BTreeSet::new(), false));
                e.0 += 1;
                e.1.insert(comp_group[ci]);
                if p.pin_type == Some(PinType::PowerOut) {
                    e.2 = true;
                }
            }
        }
    }

    let mut nets_meta = BTreeMap::new();
    for (net, (pin_count, grp_set, has_pwr_out)) in net_stats {
        let power_driven = board.nets.get(&net).is_some_and(|nd| nd.power_driven);
        let has_elec_meta =
            board.net_max_current_ma(&net).is_some() || board.net_voltage_range_v(&net).is_some();
        let role = if is_ground_net(&net) {
            NetRole::Ground
        } else if power_driven
            || (has_elec_meta && pin_count >= 3)
            || (has_pwr_out && pin_count >= 3)
            || (pin_count >= 3 && has_power_prefix(&net))
        {
            NetRole::Power
        } else if (2..=3).contains(&pin_count) && grp_set.len() == 1 {
            NetRole::LocalWired
        } else {
            NetRole::GlobalFlag
        };
        let color = match role {
            NetRole::Ground => "#15803d",
            NetRole::Power => "#dc2626",
            NetRole::LocalWired => "#1d4ed8",
            NetRole::GlobalFlag => net_color(&net),
        };
        nets_meta.insert(
            net.clone(),
            NetMeta {
                role,
                tag: net_electrical_tag(board, &net),
                color,
                pin_count,
            },
        );
    }

    (comps, groups, nets_meta)
}
