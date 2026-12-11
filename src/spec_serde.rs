use std::collections::{BTreeMap, HashMap, HashSet};
use std::fs;
use std::path::Path;

use serde::Deserialize;

use crate::geom::polygon_signed_area_2;
use crate::ir::{BoardIr, NetDef};
use crate::spec::{BoardSpec, FootprintSpec};
use crate::spec_validate::{backfill_net_names, validate_board_ir_pins};

#[derive(Deserialize)]
#[serde(untagged)]
enum RawPinRef {
    Str(String),
    Pair([String; 2]),
}

fn parse_pin_pair(raw_ref: &str, raw_pin: &str) -> Result<(String, String), String> {
    let r = raw_ref.trim();
    let p = raw_pin.trim();
    if r.is_empty() || p.is_empty() {
        return Err("pin reference refdes and pin must be non-empty".into());
    }
    Ok((r.to_string(), p.to_string()))
}

fn deserialize_net_pins<'de, D: serde::Deserializer<'de>>(
    de: D,
) -> Result<Vec<(String, String)>, D::Error> {
    let raw = Vec::<RawPinRef>::deserialize(de)?;
    raw.into_iter()
        .map(|item| {
            let res = match item {
                RawPinRef::Str(ref s) => match s.split_once('.') {
                    Some((r, p)) => parse_pin_pair(r, p),
                    None => Err(format!("invalid pin reference '{s}': expected 'REF.PIN'")),
                },
                RawPinRef::Pair([ref r, ref p]) => parse_pin_pair(r, p),
            };
            res.map_err(serde::de::Error::custom)
        })
        .collect()
}

#[derive(Deserialize)]
#[serde(default, deny_unknown_fields)]
struct SpecNetDef {
    name: String,
    class: String,
    #[serde(deserialize_with = "deserialize_net_pins")]
    pins: Vec<(String, String)>,
    ignore_route: bool,
    power_driven: bool,
    max_current_ma: Option<f64>,
    max_temp_rise_c: Option<f64>,
    voltage_v: Option<f64>,
    min_voltage_v: Option<f64>,
}

impl Default for SpecNetDef {
    fn default() -> Self {
        Self {
            name: String::new(),
            class: crate::ir::default_net_class(),
            pins: Vec::new(),
            ignore_route: false,
            power_driven: false,
            max_current_ma: None,
            max_temp_rise_c: None,
            voltage_v: None,
            min_voltage_v: None,
        }
    }
}

impl From<SpecNetDef> for NetDef {
    fn from(s: SpecNetDef) -> Self {
        Self {
            name: s.name,
            class: s.class,
            pins: s.pins,
            ignore_route: s.ignore_route,
            power_driven: s.power_driven,
            max_current_ma: s.max_current_ma,
            max_temp_rise_c: s.max_temp_rise_c,
            voltage_v: s.voltage_v,
            min_voltage_v: s.min_voltage_v,
        }
    }
}

struct NetEntry(NetDef);

impl<'de> Deserialize<'de> for NetEntry {
    fn deserialize<D: serde::Deserializer<'de>>(de: D) -> Result<Self, D::Error> {
        struct NetEntryVisitor;
        impl<'de> serde::de::Visitor<'de> for NetEntryVisitor {
            type Value = NetEntry;

            fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
                f.write_str("a pin array or a NetDef table")
            }

            fn visit_seq<A: serde::de::SeqAccess<'de>>(
                self,
                seq: A,
            ) -> Result<Self::Value, A::Error> {
                let pins = deserialize_net_pins(serde::de::value::SeqAccessDeserializer::new(seq))?;
                Ok(NetEntry(NetDef {
                    pins,
                    ..Default::default()
                }))
            }

            fn visit_map<A: serde::de::MapAccess<'de>>(
                self,
                map: A,
            ) -> Result<Self::Value, A::Error> {
                let nd =
                    SpecNetDef::deserialize(serde::de::value::MapAccessDeserializer::new(map))?;
                Ok(NetEntry(nd.into()))
            }
        }
        de.deserialize_any(NetEntryVisitor)
    }
}

pub(crate) fn deserialize_nets<'de, D: serde::Deserializer<'de>>(
    de: D,
) -> Result<BTreeMap<String, NetDef>, D::Error> {
    let raw = BTreeMap::<String, NetEntry>::deserialize(de)?;
    Ok(raw.into_iter().map(|(k, NetEntry(nd))| (k, nd)).collect())
}

pub(crate) fn deserialize_f64_or_vec<'de, D: serde::Deserializer<'de>>(
    de: D,
) -> Result<Vec<f64>, D::Error> {
    struct F64OrVecVisitor;
    impl<'de> serde::de::Visitor<'de> for F64OrVecVisitor {
        type Value = Vec<f64>;

        fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            f.write_str("a number or an array of numbers")
        }

        fn visit_i64<E: serde::de::Error>(self, v: i64) -> Result<Self::Value, E> {
            Ok(vec![v as f64])
        }

        fn visit_u64<E: serde::de::Error>(self, v: u64) -> Result<Self::Value, E> {
            Ok(vec![v as f64])
        }

        fn visit_f64<E: serde::de::Error>(self, v: f64) -> Result<Self::Value, E> {
            Ok(vec![v])
        }

        fn visit_seq<A: serde::de::SeqAccess<'de>>(self, seq: A) -> Result<Self::Value, A::Error> {
            Vec::<f64>::deserialize(serde::de::value::SeqAccessDeserializer::new(seq))
        }
    }
    de.deserialize_any(F64OrVecVisitor)
}

#[derive(Deserialize)]
#[serde(untagged)]
enum StringOrVec {
    One(String),
    Many(Vec<String>),
}

pub(crate) fn deserialize_string_or_vec<'de, D: serde::Deserializer<'de>>(
    de: D,
) -> Result<Vec<String>, D::Error> {
    Ok(match StringOrVec::deserialize(de)? {
        StringOrVec::One(s) => vec![s],
        StringOrVec::Many(vs) => vs,
    })
}

pub(crate) fn deserialize_pin_names<'de, D: serde::Deserializer<'de>>(
    de: D,
) -> Result<BTreeMap<String, Vec<String>>, D::Error> {
    let raw = BTreeMap::<String, StringOrVec>::deserialize(de)?;
    Ok(raw
        .into_iter()
        .map(|(k, v)| {
            let list = match v {
                StringOrVec::One(s) => vec![s],
                StringOrVec::Many(vs) => vs,
            };
            (k, list)
        })
        .collect())
}

impl BoardSpec {
    /// Converts a canonical `BoardIr` into a self-contained `BoardSpec` (omitting derived fills).
    pub fn from_ir(ir: BoardIr) -> Self {
        let mut placements = ir.placements;
        for p in &mut placements {
            if let Some(fp) = ir.footprints.get(&p.footprint) {
                for (pin, lbl) in &fp.pin_labels {
                    p.pin_labels
                        .entry(pin.clone())
                        .or_insert_with(|| lbl.clone());
                }
            }
        }
        let footprints = ir
            .footprints
            .into_iter()
            .map(|(name, fp)| {
                let courtyard =
                    if fp.courtyard.len() >= 3 && polygon_signed_area_2(&fp.courtyard) != 0 {
                        fp.courtyard
                    } else {
                        Vec::new()
                    };
                (
                    name,
                    FootprintSpec::Custom {
                        pads: fp.pads,
                        courtyard,
                        graphics: fp.graphics,
                        keepouts: fp.keepouts,
                        models: fp.models,
                        height_nm: fp.height_nm,
                        cpl_offset_nm: fp.cpl_offset_nm,
                        via_at_smd: fp.via_at_smd,
                        pin_types: fp.pin_types,
                        pin_names: BTreeMap::new(),
                    },
                )
            })
            .collect();

        // Keep `[nets]` non-redundant: placement `pin_nets` already rebuilds pin connections.
        let mut pl_pin_nets: HashMap<(&str, &str), &str> = HashMap::new();
        let mut nets_on_placements: HashSet<&str> = HashSet::new();
        for p in &placements {
            for (pin, net) in &p.pin_nets {
                pl_pin_nets.insert((p.refdes.as_str(), pin.as_str()), net.as_str());
                nets_on_placements.insert(net.as_str());
            }
        }
        let mut nets = BTreeMap::new();
        for (name, mut nd) in ir.nets {
            nd.pins.retain(|(refdes, pin)| {
                pl_pin_nets.get(&(refdes.as_str(), pin.as_str())).copied() != Some(name.as_str())
            });
            nd.name.clear();
            if nd != NetDef::default() || !nets_on_placements.contains(name.as_str()) {
                nd.name = name.clone();
                nets.insert(name, nd);
            }
        }

        let mut teardrops = ir.teardrops;
        if !ir.filled_teardrops.is_empty() {
            teardrops.enabled = true;
        }

        Self {
            name: ir.name,
            title: ir.title,
            revision: ir.revision,
            outline: ir.outline,
            size_nm: None,
            cutouts: ir.cutouts,
            layers: ir.layers,
            footprints,
            placements,
            keepouts: ir.keepouts,
            pours: ir.pours,
            tracks: ir.tracks,
            vias: ir.vias,
            via_stitching: ir.via_stitching,
            teardrops,
            net_classes: ir.net_classes,
            nets,
            subcircuits: BTreeMap::new(),
            instances: Vec::new(),
            rules: ir.rules,
            constraints: ir.constraints,
            graphics: ir.graphics,
            stackup: ir.stackup,
            fab: ir.fab,
        }
    }
}

/// Serializes a `BoardSpec` to TOML via `toml::Value` so table/scalar ordering always succeeds.
pub fn render_spec_toml(spec: &BoardSpec) -> Result<String, String> {
    let val = toml::Value::try_from(spec)
        .map_err(|e| format!("failed to convert BoardSpec to TOML: {e}"))?;
    toml::to_string_pretty(&val).map_err(|e| format!("failed to serialize TOML spec: {e}"))
}

/// Saves a `BoardSpec` as JSON (for `.json`) or TOML (all other extensions).
pub fn save_spec_file(spec: &BoardSpec, path: &Path) -> Result<(), String> {
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent)
            .map_err(|e| format!("failed to create dir '{}': {e}", parent.display()))?;
    }
    let is_json = path
        .extension()
        .and_then(|s| s.to_str())
        .is_some_and(|e| e.eq_ignore_ascii_case("json"));
    let text = if is_json {
        serde_json::to_string_pretty(spec)
            .map_err(|e| format!("failed to serialize JSON spec: {e}"))?
    } else {
        render_spec_toml(spec)?
    };
    fs::write(path, text).map_err(|e| format!("failed to write '{}': {e}", path.display()))
}

pub fn load_spec_file(path: &Path) -> Result<BoardSpec, String> {
    let text = fs::read_to_string(path)
        .map_err(|e| format!("failed to read spec '{}': {e}", path.display()))?;
    let ext = path
        .extension()
        .and_then(|s| s.to_str())
        .map(str::to_ascii_lowercase);
    match ext.as_deref() {
        Some("toml") => toml::from_str(&text)
            .map_err(|e| format!("failed to parse TOML spec '{}': {e}", path.display())),
        Some("json") => serde_json::from_str(&text)
            .map_err(|e| format!("failed to parse JSON spec '{}': {e}", path.display())),
        _ => serde_json::from_str(&text)
            .or_else(|_| toml::from_str(&text))
            .map_err(|e| format!("failed to parse spec '{}': {e}", path.display())),
    }
}

pub fn save_board_json(board: &BoardIr, path: &Path) -> Result<(), String> {
    let json = serde_json::to_string_pretty(board)
        .map_err(|e| format!("failed to serialize board IR: {e}"))?;
    fs::write(path, json).map_err(|e| format!("failed to write '{}': {e}", path.display()))
}

pub fn load_board_json(path: &Path) -> Result<BoardIr, String> {
    let text = fs::read_to_string(path)
        .map_err(|e| format!("failed to read board IR '{}': {e}", path.display()))?;
    let mut ir: BoardIr = serde_json::from_str(&text)
        .map_err(|e| format!("failed to parse board IR '{}': {e}", path.display()))?;
    validate_board_ir_pins(&ir, path)?;
    backfill_net_names(&mut ir.nets);
    Ok(ir)
}
