use std::collections::{BTreeMap, HashMap};

use serde::{Deserialize, Serialize};

use crate::footprints;
use crate::ir::{
    BoardIr, Constraints, DesignRules, FabConfig, FootprintDef, Graphic, Keepout, LayerDef,
    Model3d, NetClass, NetDef, Nm, PadDef, PinType, Placement, PourSpec, Pt, Stackup,
    TeardropConfig, Track, Via, ViaStitchSpec, default_two_layer_stackup, trim_nonempty,
};
use crate::spec_expand::expand_subcircuits;
pub use crate::spec_expand::{SubcircuitInstance, SubcircuitSpec};
use crate::spec_serde::{deserialize_nets, deserialize_pin_names};
pub use crate::spec_serde::{
    load_board_json, load_spec_file, render_spec_toml, save_board_json, save_spec_file,
};
pub use crate::spec_validate::validate_board_ir_pins;
use crate::spec_validate::{
    check_subcircuit_pin_net_conflicts, finalize_footprint_pins, lower_nets_pin_aliases,
    lower_pin_types, lower_placement_pin_nets, validate_courtyard, validate_cpl_offset_nm,
    validate_diff_pairs, validate_graphics, validate_height_nm, validate_impedance_board_refs,
    validate_impedance_rules, validate_keepouts, validate_match_groups, validate_models,
    validate_net_classes, validate_nets, validate_optional_rule_clearances, validate_pads,
    validate_pin_types_for_footprint, validate_pours, validate_stackup, validate_teardrops,
    validate_via_spans, validate_via_stitching,
};

fn default_one() -> usize {
    1
}

fn is_one(v: &usize) -> bool {
    *v == 1
}

fn default_fiducial_pad_nm() -> Nm {
    1_000_000
}

fn default_fiducial_mask_nm() -> Nm {
    2_000_000
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum FootprintSpec {
    Chip2Pin {
        package: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        height_nm: Option<Nm>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        cpl_offset_nm: Option<Pt>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        via_at_smd: Option<bool>,
        #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
        pin_types: BTreeMap<String, PinType>,
        #[serde(
            default,
            deserialize_with = "deserialize_pin_names",
            skip_serializing_if = "BTreeMap::is_empty"
        )]
        pin_names: BTreeMap<String, Vec<String>>,
    },
    Bga {
        rows: usize,
        cols: usize,
        pitch_nm: Nm,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        ball_dia_nm: Option<Nm>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        pad_dia_nm: Option<Nm>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        mask_margin_nm: Option<Nm>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        paste_margin_nm: Option<Nm>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        height_nm: Option<Nm>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        cpl_offset_nm: Option<Pt>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        via_at_smd: Option<bool>,
        #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
        pin_types: BTreeMap<String, PinType>,
        #[serde(
            default,
            deserialize_with = "deserialize_pin_names",
            skip_serializing_if = "BTreeMap::is_empty"
        )]
        pin_names: BTreeMap<String, Vec<String>>,
    },
    Qfn {
        pins_per_side: usize,
        pitch_nm: Nm,
        body_nm: Nm,
        #[serde(default)]
        ep_nm: Nm,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        ep_paste_grid: Option<[usize; 2]>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        ep_paste_ratio: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        height_nm: Option<Nm>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        cpl_offset_nm: Option<Pt>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        via_at_smd: Option<bool>,
        #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
        pin_types: BTreeMap<String, PinType>,
        #[serde(
            default,
            deserialize_with = "deserialize_pin_names",
            skip_serializing_if = "BTreeMap::is_empty"
        )]
        pin_names: BTreeMap<String, Vec<String>>,
    },
    Soic {
        pins: usize,
        pitch_nm: Nm,
        body_width_nm: Nm,
        lead_span_nm: Nm,
        #[serde(default)]
        ep_width_nm: Nm,
        #[serde(default)]
        ep_height_nm: Nm,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        ep_paste_grid: Option<[usize; 2]>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        ep_paste_ratio: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        height_nm: Option<Nm>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        cpl_offset_nm: Option<Pt>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        via_at_smd: Option<bool>,
        #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
        pin_types: BTreeMap<String, PinType>,
        #[serde(
            default,
            deserialize_with = "deserialize_pin_names",
            skip_serializing_if = "BTreeMap::is_empty"
        )]
        pin_names: BTreeMap<String, Vec<String>>,
    },
    Lqfp {
        pins_per_side: usize,
        pitch_nm: Nm,
        body_nm: Nm,
        lead_span_nm: Nm,
        #[serde(default)]
        ep_nm: Nm,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        ep_paste_grid: Option<[usize; 2]>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        ep_paste_ratio: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        height_nm: Option<Nm>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        cpl_offset_nm: Option<Pt>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        via_at_smd: Option<bool>,
        #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
        pin_types: BTreeMap<String, PinType>,
        #[serde(
            default,
            deserialize_with = "deserialize_pin_names",
            skip_serializing_if = "BTreeMap::is_empty"
        )]
        pin_names: BTreeMap<String, Vec<String>>,
    },
    Sot23 {
        pin_count: usize,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        height_nm: Option<Nm>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        cpl_offset_nm: Option<Pt>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        via_at_smd: Option<bool>,
        #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
        pin_types: BTreeMap<String, PinType>,
        #[serde(
            default,
            deserialize_with = "deserialize_pin_names",
            skip_serializing_if = "BTreeMap::is_empty"
        )]
        pin_names: BTreeMap<String, Vec<String>>,
    },
    PinHeader {
        pins: usize,
        pitch_nm: Nm,
        #[serde(default = "default_one", skip_serializing_if = "is_one")]
        rows: usize,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        row_pitch_nm: Option<Nm>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        height_nm: Option<Nm>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        cpl_offset_nm: Option<Pt>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        via_at_smd: Option<bool>,
        #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
        pin_types: BTreeMap<String, PinType>,
        #[serde(
            default,
            deserialize_with = "deserialize_pin_names",
            skip_serializing_if = "BTreeMap::is_empty"
        )]
        pin_names: BTreeMap<String, Vec<String>>,
    },
    MountingHole {
        drill_nm: Nm,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        pad_dia_nm: Option<Nm>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        keepout_dia_nm: Option<Nm>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        height_nm: Option<Nm>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        cpl_offset_nm: Option<Pt>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        via_at_smd: Option<bool>,
        #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
        pin_types: BTreeMap<String, PinType>,
        #[serde(
            default,
            deserialize_with = "deserialize_pin_names",
            skip_serializing_if = "BTreeMap::is_empty"
        )]
        pin_names: BTreeMap<String, Vec<String>>,
    },
    Fiducial {
        #[serde(default = "default_fiducial_pad_nm")]
        pad_dia_nm: Nm,
        #[serde(default = "default_fiducial_mask_nm")]
        mask_dia_nm: Nm,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        height_nm: Option<Nm>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        cpl_offset_nm: Option<Pt>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        via_at_smd: Option<bool>,
    },
    Custom {
        pads: Vec<PadDef>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        courtyard: Vec<Pt>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        graphics: Vec<Graphic>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        keepouts: Vec<Keepout>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        models: Vec<Model3d>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        height_nm: Option<Nm>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        cpl_offset_nm: Option<Pt>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        via_at_smd: Option<bool>,
        #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
        pin_types: BTreeMap<String, PinType>,
        #[serde(
            default,
            deserialize_with = "deserialize_pin_names",
            skip_serializing_if = "BTreeMap::is_empty"
        )]
        pin_names: BTreeMap<String, Vec<String>>,
    },
}

struct FootprintMeta<'a> {
    pin_types: &'a BTreeMap<String, PinType>,
    pin_names: &'a BTreeMap<String, Vec<String>>,
    height_nm: Option<Nm>,
    cpl_offset_nm: Option<Pt>,
    via_at_smd: Option<bool>,
}

impl FootprintSpec {
    fn pin_meta(&self) -> FootprintMeta<'_> {
        static EMPTY_PIN_TYPES: BTreeMap<String, PinType> = BTreeMap::new();
        static EMPTY_PIN_NAMES: BTreeMap<String, Vec<String>> = BTreeMap::new();
        match self {
            Self::Chip2Pin {
                height_nm,
                cpl_offset_nm,
                via_at_smd,
                pin_types,
                pin_names,
                ..
            }
            | Self::Bga {
                height_nm,
                cpl_offset_nm,
                via_at_smd,
                pin_types,
                pin_names,
                ..
            }
            | Self::Qfn {
                height_nm,
                cpl_offset_nm,
                via_at_smd,
                pin_types,
                pin_names,
                ..
            }
            | Self::Soic {
                height_nm,
                cpl_offset_nm,
                via_at_smd,
                pin_types,
                pin_names,
                ..
            }
            | Self::Lqfp {
                height_nm,
                cpl_offset_nm,
                via_at_smd,
                pin_types,
                pin_names,
                ..
            }
            | Self::Sot23 {
                height_nm,
                cpl_offset_nm,
                via_at_smd,
                pin_types,
                pin_names,
                ..
            }
            | Self::PinHeader {
                height_nm,
                cpl_offset_nm,
                via_at_smd,
                pin_types,
                pin_names,
                ..
            }
            | Self::MountingHole {
                height_nm,
                cpl_offset_nm,
                via_at_smd,
                pin_types,
                pin_names,
                ..
            }
            | Self::Custom {
                height_nm,
                cpl_offset_nm,
                via_at_smd,
                pin_types,
                pin_names,
                ..
            } => FootprintMeta {
                pin_types,
                pin_names,
                height_nm: *height_nm,
                cpl_offset_nm: *cpl_offset_nm,
                via_at_smd: *via_at_smd,
            },
            Self::Fiducial {
                height_nm,
                cpl_offset_nm,
                via_at_smd,
                ..
            } => FootprintMeta {
                pin_types: &EMPTY_PIN_TYPES,
                pin_names: &EMPTY_PIN_NAMES,
                height_nm: *height_nm,
                cpl_offset_nm: *cpl_offset_nm,
                via_at_smd: *via_at_smd,
            },
        }
    }

    pub fn pin_names(&self) -> &BTreeMap<String, Vec<String>> {
        self.pin_meta().pin_names
    }

    pub fn resolve(&self, name: &str) -> Result<FootprintDef, String> {
        let mut fp = match self {
            Self::Chip2Pin { package, .. } => footprints::chip_2pin(package)?,
            Self::Bga {
                rows,
                cols,
                pitch_nm,
                ball_dia_nm,
                pad_dia_nm,
                mask_margin_nm,
                paste_margin_nm,
                ..
            } => footprints::bga_with_options(
                *rows,
                *cols,
                *pitch_nm,
                footprints::BgaOptions {
                    ball_dia_nm: *ball_dia_nm,
                    pad_dia_nm: *pad_dia_nm,
                    mask_margin_nm: *mask_margin_nm,
                    paste_margin_nm: *paste_margin_nm,
                },
            )?,
            Self::Qfn {
                pins_per_side,
                pitch_nm,
                body_nm,
                ep_nm,
                ..
            } => footprints::qfn(*pins_per_side, *pitch_nm, *body_nm, *ep_nm)?,
            Self::Soic {
                pins,
                pitch_nm,
                body_width_nm,
                lead_span_nm,
                ep_width_nm,
                ep_height_nm,
                ..
            } => footprints::soic(
                *pins,
                *pitch_nm,
                *body_width_nm,
                *lead_span_nm,
                *ep_width_nm,
                *ep_height_nm,
            )?,
            Self::Lqfp {
                pins_per_side,
                pitch_nm,
                body_nm,
                lead_span_nm,
                ep_nm,
                ..
            } => footprints::lqfp(*pins_per_side, *pitch_nm, *body_nm, *lead_span_nm, *ep_nm)?,
            Self::Sot23 { pin_count, .. } => footprints::sot23(*pin_count)?,
            Self::PinHeader {
                pins,
                pitch_nm,
                rows,
                row_pitch_nm,
                ..
            } => footprints::pin_header_grid(*rows, *pins, *pitch_nm, *row_pitch_nm)?,
            Self::MountingHole {
                drill_nm,
                pad_dia_nm,
                keepout_dia_nm,
                ..
            } => footprints::mounting_hole(*drill_nm, *pad_dia_nm, *keepout_dia_nm)?,
            Self::Fiducial {
                pad_dia_nm,
                mask_dia_nm,
                ..
            } => footprints::fiducial(*pad_dia_nm, *mask_dia_nm)?,
            Self::Custom {
                pads,
                courtyard,
                graphics,
                keepouts,
                models,
                ..
            } => {
                let owner = format!("footprint '{name}'");
                validate_pads(&owner, pads)?;
                if !courtyard.is_empty() {
                    validate_courtyard(&owner, courtyard)?;
                }
                validate_graphics(&owner, graphics)?;
                validate_keepouts(&owner, keepouts)?;
                validate_models(&owner, models)?;
                FootprintDef {
                    name: String::new(),
                    pads: pads.clone(),
                    courtyard: courtyard.clone(),
                    graphics: graphics.clone(),
                    keepouts: keepouts.clone(),
                    models: models.clone(),
                    height_nm: None,
                    cpl_offset_nm: None,
                    via_at_smd: None,
                    pin_types: BTreeMap::new(),
                    pin_labels: BTreeMap::new(),
                }
            }
        };
        if let Self::Qfn {
            ep_paste_grid,
            ep_paste_ratio,
            ..
        }
        | Self::Soic {
            ep_paste_grid,
            ep_paste_ratio,
            ..
        }
        | Self::Lqfp {
            ep_paste_grid,
            ep_paste_ratio,
            ..
        } = self
        {
            footprints::segment_ep_paste(&mut fp, *ep_paste_grid, *ep_paste_ratio)?;
        }
        let meta = self.pin_meta();
        if let Some(h) = meta.height_nm {
            validate_height_nm(&format!("footprint '{name}'"), "height_nm", h)?;
            fp.height_nm = Some(h);
        }
        if let Some(off) = meta.cpl_offset_nm {
            validate_cpl_offset_nm(&format!("footprint '{name}'"), "cpl_offset_nm", off)?;
            fp.cpl_offset_nm = Some(off);
        }
        fp.via_at_smd = meta.via_at_smd;
        fp.name = name.to_string();
        fp.pin_types = meta.pin_types.clone();
        finalize_footprint_pins(&mut fp, meta.pin_names)?;
        Ok(fp)
    }
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BoardSpec {
    pub name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub title: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub revision: Option<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub outline: Vec<Pt>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub size_nm: Option<[Nm; 2]>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cutouts: Vec<Vec<Pt>>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub layers: Vec<LayerDef>,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub footprints: BTreeMap<String, FootprintSpec>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub placements: Vec<Placement>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub keepouts: Vec<Keepout>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pours: Vec<PourSpec>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub tracks: Vec<Track>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub vias: Vec<Via>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub via_stitching: Vec<ViaStitchSpec>,
    #[serde(default, skip_serializing_if = "TeardropConfig::is_default")]
    pub teardrops: TeardropConfig,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub net_classes: BTreeMap<String, NetClass>,
    #[serde(
        default,
        deserialize_with = "deserialize_nets",
        skip_serializing_if = "BTreeMap::is_empty"
    )]
    pub nets: BTreeMap<String, NetDef>,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub subcircuits: BTreeMap<String, SubcircuitSpec>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub instances: Vec<SubcircuitInstance>,
    #[serde(default)]
    pub rules: DesignRules,
    #[serde(default)]
    pub constraints: Constraints,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub graphics: Vec<Graphic>,
    #[serde(default)]
    pub stackup: Stackup,
    #[serde(default, skip_serializing_if = "FabConfig::is_default")]
    pub fab: FabConfig,
}

fn sync_spec_nets(placements: &mut [Placement], nets: &mut BTreeMap<String, NetDef>) {
    let by_ref: HashMap<String, usize> = placements
        .iter()
        .enumerate()
        .filter(|(_, p)| !p.refdes.trim().is_empty())
        .map(|(i, p)| (p.refdes.clone(), i))
        .collect();

    for (net_name, net_def) in nets.iter() {
        if net_name.trim().is_empty() {
            continue;
        }
        for (refdes, pin) in &net_def.pins {
            if let Some(&idx) = by_ref.get(refdes.as_str()) {
                placements[idx]
                    .pin_nets
                    .entry(pin.clone())
                    .or_insert_with(|| net_name.clone());
            }
        }
    }

    for p in placements.iter_mut() {
        p.pin_nets.retain(|_, net| !net.trim().is_empty());
    }

    nets.retain(|k, _| !k.trim().is_empty());
    for (net_name, nd) in nets.iter_mut() {
        if nd.name.trim().is_empty() {
            nd.name = net_name.clone();
        }
        nd.pins
            .retain(|(refdes, pin)| match by_ref.get(refdes.as_str()) {
                Some(&idx) => {
                    placements[idx].pin_nets.get(pin).map(String::as_str) == Some(net_name.as_str())
                }
                None => true,
            });
    }

    for p in placements.iter() {
        for (pin, net_name) in &p.pin_nets {
            let entry = nets.entry(net_name.clone()).or_insert_with(|| NetDef {
                name: net_name.clone(),
                ..Default::default()
            });
            let pair = (p.refdes.clone(), pin.clone());
            if !entry.pins.contains(&pair) {
                entry.pins.push(pair);
            }
        }
    }
}

impl BoardIr {
    /// Lowers a self-contained `BoardSpec` into canonical `BoardIr` with zero filesystem I/O.
    pub fn from_spec(spec: &BoardSpec) -> Result<Self, String> {
        let outline = if !spec.outline.is_empty() {
            spec.outline.clone()
        } else if let Some([w, h]) = spec.size_nm {
            if w <= 0 || h <= 0 {
                return Err("size_nm dimensions must be > 0".into());
            }
            vec![Pt::new(0, 0), Pt::new(w, 0), Pt::new(w, h), Pt::new(0, h)]
        } else {
            return Err("BoardSpec requires either non-empty outline or size_nm".into());
        };
        if outline.len() < 3 {
            return Err("board outline must have at least 3 vertices".into());
        }
        let layers = if spec.layers.is_empty() {
            default_two_layer_stackup()
        } else {
            spec.layers.clone()
        };

        let expanded = expand_subcircuits(spec)?;
        validate_net_classes(&spec.net_classes)?;
        validate_nets(&spec.nets)?;
        validate_diff_pairs(&expanded.constraints.diff_pairs, Some(&expanded.placements))?;
        validate_impedance_rules(&expanded.constraints.impedance)?;
        let copper_layers: Vec<String> = layers.iter().map(|l| l.name.clone()).collect();
        validate_impedance_board_refs(
            &copper_layers,
            &spec.net_classes,
            &expanded.constraints.impedance,
            &expanded.constraints.diff_pairs,
        )?;

        let mut footprints = BTreeMap::new();
        let mut fp_pin_names: HashMap<String, &BTreeMap<String, Vec<String>>> = HashMap::new();
        for (name, fp_spec) in &spec.footprints {
            let fp = fp_spec.resolve(name)?;
            if !fp_spec.pin_names().is_empty() {
                fp_pin_names.insert(name.clone(), fp_spec.pin_names());
            }
            footprints.insert(name.clone(), fp);
        }
        let mut placements = expanded.placements;
        let mut nets = expanded.nets;
        validate_match_groups(&expanded.constraints.match_groups, Some(&placements))?;

        for p in &mut placements {
            if p.locked && p.unplaced {
                return Err(format!(
                    "placement '{}' cannot be both locked and unplaced",
                    p.refdes
                ));
            }
            if let Some(h) = p.height_nm {
                validate_height_nm(&format!("placement '{}'", p.refdes), "height_nm", h)?;
            }
            if let Some(off) = p.cpl_offset_nm {
                validate_cpl_offset_nm(&format!("placement '{}'", p.refdes), "cpl_offset_nm", off)?;
            }
            p.mpn = p.mpn.take().filter(|s| !s.trim().is_empty());
            p.lcsc = p.lcsc.take().filter(|s| !s.trim().is_empty());
            if p.footprint.trim().is_empty() {
                return Err(format!("placement '{}' has no footprint", p.refdes));
            }
            let Some(fp) = footprints.get(&p.footprint) else {
                return Err(format!(
                    "placement '{}' references unknown footprint '{}'",
                    p.refdes, p.footprint
                ));
            };
            if let Some(pin_names) = fp_pin_names.get(&p.footprint) {
                lower_pin_types(
                    "placement",
                    &p.refdes,
                    &fp.name,
                    &mut p.pin_types,
                    pin_names,
                )?;
                lower_placement_pin_nets(&p.refdes, &mut p.pin_nets, pin_names)?;
            }
            if !p.pin_types.is_empty() {
                validate_pin_types_for_footprint("placement", &p.refdes, fp, &p.pin_types)?;
            }
        }
        validate_graphics("board", &spec.graphics)?;
        validate_keepouts("board", &spec.keepouts)?;

        check_subcircuit_pin_net_conflicts(&placements, &fp_pin_names, &expanded.sub_net_pins)?;
        lower_nets_pin_aliases(&placements, &fp_pin_names, &mut nets)?;
        sync_spec_nets(&mut placements, &mut nets);
        if spec.rules.track_width_nm <= 0
            || spec.rules.via_dia_nm <= 0
            || spec.rules.via_drill_nm <= 0
        {
            return Err(
                "design rules track_width_nm, via_dia_nm, and via_drill_nm must be > 0".into(),
            );
        }
        validate_optional_rule_clearances(&spec.rules)?;
        validate_via_spans(&spec.rules, &spec.net_classes, &copper_layers)?;
        validate_via_stitching(
            &spec.via_stitching,
            &copper_layers,
            &spec.rules,
            &spec.net_classes,
            &nets,
        )?;
        validate_teardrops(&spec.teardrops)?;
        validate_pours(&spec.pours)?;
        validate_stackup(&spec.stackup, layers.len())?;
        spec.fab.validate()?;
        let mut rules = spec.rules.clone();
        let mut stackup = spec.stackup.clone();
        // Legacy `[stackup] pofv = true` enables global `via_at_smd` only when no footprint or placement scopes it.
        let has_scoped_via_at_smd = footprints.values().any(|fp| fp.via_at_smd.is_some())
            || placements.iter().any(|p| p.via_at_smd.is_some());
        let any_scoped_pofv = footprints.values().any(|fp| fp.via_at_smd == Some(true))
            || placements.iter().any(|p| p.via_at_smd == Some(true));
        if stackup.pofv && !has_scoped_via_at_smd {
            rules.via_at_smd = true;
        }
        if rules.via_at_smd || any_scoped_pofv {
            stackup.pofv = true;
        }
        Ok(Self {
            name: spec.name.clone(),
            title: trim_nonempty(spec.title.as_deref()).map(str::to_string),
            revision: trim_nonempty(spec.revision.as_deref()).map(str::to_string),
            outline,
            cutouts: spec.cutouts.clone(),
            layers,
            footprints,
            placements,
            keepouts: spec.keepouts.clone(),
            pours: spec.pours.clone(),
            filled_pours: Vec::new(),
            tracks: spec.tracks.clone(),
            vias: spec.vias.clone(),
            via_stitching: spec.via_stitching.clone(),
            teardrops: spec.teardrops.clone(),
            filled_teardrops: Vec::new(),
            net_classes: spec.net_classes.clone(),
            nets,
            rules,
            constraints: expanded.constraints,
            graphics: spec.graphics.clone(),
            stackup,
            fab: spec.fab.clone(),
        })
    }
}
