use std::collections::{BTreeMap, HashMap, HashSet};
use std::fs;
use std::path::Path;

use serde::{Deserialize, Serialize};

use crate::footprints;
use crate::ir::{
    BoardIr, Constraints, DesignRules, FabConfig, FootprintDef, Graphic, Keepout, LayerDef,
    Model3d, NetClass, NetDef, Nm, PadDef, PinType, Placement, PourSpec, Pt, Stackup,
    TeardropConfig, Track, Via, ViaStitchSpec, default_two_layer_stackup, trim_nonempty,
};
use crate::kicad_io::load_kicad_net;
use crate::spec_expand::expand_subcircuits;
pub use crate::spec_expand::{SubcircuitInstance, SubcircuitSpec};
use crate::spec_kicad::{
    apply_netlist_components, apply_netlist_pin_labels, apply_netlist_pin_types,
    bare_footprint_name, resolve_footprint_from_libs, resolve_footprint_libs, resolve_spec_path,
    sync_spec_and_netlist_nets,
};
use crate::spec_serde::{deserialize_footprints, deserialize_nets, deserialize_pin_names};
pub use crate::spec_validate::validate_board_ir_pins;
use crate::spec_validate::{
    backfill_net_names, check_subcircuit_pin_net_conflicts, finalize_footprint_pins,
    lower_nets_pin_aliases, lower_pin_types, lower_placement_pin_nets, validate_courtyard,
    validate_diff_pairs, validate_graphics, validate_height_nm, validate_impedance_board_refs,
    validate_impedance_rules, validate_keepouts, validate_models, validate_net_classes,
    validate_nets, validate_optional_rule_clearances, validate_pads,
    validate_pin_types_for_footprint, validate_stackup, validate_teardrops, validate_via_spans,
    validate_via_stitching,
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
        ball_dia_nm: Nm,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        height_nm: Option<Nm>,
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
        height_nm: Option<Nm>,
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
        height_nm: Option<Nm>,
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
        height_nm: Option<Nm>,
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
    },
    Custom {
        pads: Vec<PadDef>,
        #[serde(default)]
        courtyard: Vec<Pt>,
        #[serde(default)]
        graphics: Vec<Graphic>,
        #[serde(default)]
        keepouts: Vec<Keepout>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        models: Vec<Model3d>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        height_nm: Option<Nm>,
        #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
        pin_types: BTreeMap<String, PinType>,
        #[serde(
            default,
            deserialize_with = "deserialize_pin_names",
            skip_serializing_if = "BTreeMap::is_empty"
        )]
        pin_names: BTreeMap<String, Vec<String>>,
    },
    /// Pin-type, pin-alias, height, and/or courtyard overlay for a `.kicad_mod` footprint loaded from `footprint_libs`.
    Lib {
        #[serde(default, skip_serializing_if = "Option::is_none")]
        courtyard: Option<Vec<Pt>>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        height_nm: Option<Nm>,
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
}

impl FootprintSpec {
    fn pin_meta(&self) -> FootprintMeta<'_> {
        static EMPTY_PIN_TYPES: BTreeMap<String, PinType> = BTreeMap::new();
        static EMPTY_PIN_NAMES: BTreeMap<String, Vec<String>> = BTreeMap::new();
        match self {
            Self::Chip2Pin {
                height_nm,
                pin_types,
                pin_names,
                ..
            }
            | Self::Bga {
                height_nm,
                pin_types,
                pin_names,
                ..
            }
            | Self::Qfn {
                height_nm,
                pin_types,
                pin_names,
                ..
            }
            | Self::Soic {
                height_nm,
                pin_types,
                pin_names,
                ..
            }
            | Self::Lqfp {
                height_nm,
                pin_types,
                pin_names,
                ..
            }
            | Self::Sot23 {
                height_nm,
                pin_types,
                pin_names,
                ..
            }
            | Self::PinHeader {
                height_nm,
                pin_types,
                pin_names,
                ..
            }
            | Self::MountingHole {
                height_nm,
                pin_types,
                pin_names,
                ..
            }
            | Self::Custom {
                height_nm,
                pin_types,
                pin_names,
                ..
            }
            | Self::Lib {
                height_nm,
                pin_types,
                pin_names,
                ..
            } => FootprintMeta {
                pin_types,
                pin_names,
                height_nm: *height_nm,
            },
            Self::Fiducial { height_nm, .. } => FootprintMeta {
                pin_types: &EMPTY_PIN_TYPES,
                pin_names: &EMPTY_PIN_NAMES,
                height_nm: *height_nm,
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
                ..
            } => footprints::bga(*rows, *cols, *pitch_nm, *ball_dia_nm)?,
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
                    pin_types: BTreeMap::new(),
                    pin_labels: BTreeMap::new(),
                }
            }
            Self::Lib { .. } => {
                return Err(format!(
                    "footprint '{name}' is a library overlay and requires footprint_libs"
                ));
            }
        };
        let meta = self.pin_meta();
        if let Some(h) = meta.height_nm {
            validate_height_nm(&format!("footprint '{name}'"), "height_nm", h)?;
            fp.height_nm = Some(h);
        }
        fp.name = name.to_string();
        fp.pin_types = meta.pin_types.clone();
        finalize_footprint_pins(name, &mut fp, meta.pin_names)?;
        Ok(fp)
    }
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct BoardSpec {
    pub name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub title: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub revision: Option<String>,
    #[serde(default)]
    pub outline: Vec<Pt>,
    #[serde(default)]
    pub size_nm: Option<[Nm; 2]>,
    #[serde(default)]
    pub cutouts: Vec<Vec<Pt>>,
    #[serde(default)]
    pub layers: Vec<LayerDef>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub footprint_libs: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub netlist: Option<String>,
    #[serde(default, deserialize_with = "deserialize_footprints")]
    pub footprints: BTreeMap<String, FootprintSpec>,
    #[serde(default)]
    pub placements: Vec<Placement>,
    #[serde(default)]
    pub keepouts: Vec<Keepout>,
    #[serde(default)]
    pub pours: Vec<PourSpec>,
    #[serde(default)]
    pub tracks: Vec<Track>,
    #[serde(default)]
    pub vias: Vec<Via>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub via_stitching: Vec<ViaStitchSpec>,
    #[serde(default, skip_serializing_if = "TeardropConfig::is_default")]
    pub teardrops: TeardropConfig,
    #[serde(default)]
    pub net_classes: BTreeMap<String, NetClass>,
    #[serde(default, deserialize_with = "deserialize_nets")]
    pub nets: BTreeMap<String, NetDef>,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub subcircuits: BTreeMap<String, SubcircuitSpec>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub instances: Vec<SubcircuitInstance>,
    #[serde(default)]
    pub rules: DesignRules,
    #[serde(default)]
    pub constraints: Constraints,
    #[serde(default)]
    pub graphics: Vec<Graphic>,
    #[serde(default)]
    pub stackup: Stackup,
    #[serde(default, skip_serializing_if = "FabConfig::is_default")]
    pub fab: FabConfig,
}

impl BoardIr {
    pub fn from_spec(spec: &BoardSpec) -> Result<Self, String> {
        Self::from_spec_with_base(spec, None)
    }

    /// Resolves `BoardSpec` into `BoardIr`, resolving relative `footprint_libs` and `netlist` paths against `base_dir`.
    pub fn from_spec_with_base(spec: &BoardSpec, base_dir: Option<&Path>) -> Result<Self, String> {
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
        validate_diff_pairs(&expanded.constraints.diff_pairs)?;
        validate_impedance_rules(&expanded.constraints.impedance)?;
        let copper_layers: Vec<String> = layers.iter().map(|l| l.name.clone()).collect();
        validate_impedance_board_refs(
            &copper_layers,
            &spec.net_classes,
            &expanded.constraints.impedance,
            &expanded.constraints.diff_pairs,
        )?;
        let resolved_libs = resolve_footprint_libs(&spec.footprint_libs, base_dir)?;
        let netlist = match spec.netlist.as_deref() {
            Some(raw_net) => Some(load_kicad_net(&resolve_spec_path(
                raw_net, base_dir, "netlist",
            )?)?),
            None => None,
        };

        let mut footprints = BTreeMap::new();
        let mut fp_pin_names: HashMap<String, &BTreeMap<String, Vec<String>>> = HashMap::new();
        for (name, fp_spec) in &spec.footprints {
            if !matches!(fp_spec, FootprintSpec::Lib { .. }) {
                let fp = fp_spec.resolve(name)?;
                if !fp_spec.pin_names().is_empty() {
                    fp_pin_names.insert(name.clone(), fp_spec.pin_names());
                }
                footprints.insert(name.clone(), fp);
            }
        }
        let mut matched_overlays: HashSet<&str> = HashSet::new();
        let mut placements = expanded.placements;
        let mut nets = expanded.nets;

        if let Some(ref nl) = netlist {
            apply_netlist_components(&mut placements, nl)?;
        }

        for p in &mut placements {
            if p.footprint.trim().is_empty() {
                return Err(format!("placement '{}' has no footprint", p.refdes));
            }
            let nl_comp = netlist.as_ref().and_then(|nl| nl.components.get(&p.refdes));
            if !footprints.contains_key(&p.footprint) {
                let qual_fallback = nl_comp
                    .map(|c| c.footprint.as_str())
                    .filter(|sf| !sf.is_empty() && bare_footprint_name(sf) == p.footprint);
                if let Some(mut fp) =
                    resolve_footprint_from_libs(&p.footprint, qual_fallback, &resolved_libs)?
                {
                    if let Some((key, courtyard, height_nm, pin_types, pin_names)) = [
                        Some(p.footprint.as_str()),
                        qual_fallback,
                        Some(bare_footprint_name(&p.footprint)),
                    ]
                    .into_iter()
                    .flatten()
                    .find_map(|k| match spec.footprints.get_key_value(k) {
                        Some((
                            key,
                            FootprintSpec::Lib {
                                courtyard,
                                height_nm,
                                pin_types,
                                pin_names,
                            },
                        )) => Some((key.as_str(), courtyard, height_nm, pin_types, pin_names)),
                        _ => None,
                    }) {
                        matched_overlays.insert(key);
                        if let Some(cy) = courtyard {
                            fp.courtyard = cy.clone();
                        }
                        if let Some(h) = height_nm {
                            fp.height_nm = Some(*h);
                        }
                        fp.pin_types = pin_types.clone();
                        finalize_footprint_pins(key, &mut fp, pin_names)?;
                        if !pin_names.is_empty() {
                            fp_pin_names.insert(p.footprint.clone(), pin_names);
                        }
                    }
                    footprints.insert(p.footprint.clone(), fp);
                } else {
                    return Err(format!(
                        "placement '{}' references unknown footprint '{}'",
                        p.refdes, p.footprint
                    ));
                }
            }
            let fp = &footprints[&p.footprint];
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
            if let Some(comp) = nl_comp {
                if !comp.pin_types.is_empty() {
                    apply_netlist_pin_types(p, fp, &comp.pin_types);
                }
                if !comp.pin_labels.is_empty() {
                    apply_netlist_pin_labels(p, fp, &comp.pin_labels);
                }
            }
        }
        for (name, fp_spec) in &spec.footprints {
            if let FootprintSpec::Lib {
                courtyard,
                height_nm,
                pin_types,
                pin_names,
            } = fp_spec
            {
                if courtyard.is_none()
                    && height_nm.is_none()
                    && pin_types.is_empty()
                    && pin_names.is_empty()
                {
                    return Err(format!(
                        "footprint '{name}' library overlay must specify courtyard, height_nm, pin_types, and/or pin_names"
                    ));
                }
                if let Some(cy) = courtyard {
                    validate_courtyard(&format!("footprint '{name}'"), cy)?;
                }
                if !matched_overlays.contains(name.as_str()) {
                    return Err(format!(
                        "footprint '{name}' library overlay did not match any library footprint placement"
                    ));
                }
            }
        }

        for p in &placements {
            if p.locked && p.unplaced {
                return Err(format!(
                    "placement '{}' cannot be both locked and unplaced",
                    p.refdes
                ));
            }
            if let Some(h) = p.height_nm {
                validate_height_nm(&format!("placement '{}'", p.refdes), "height_nm", h)?;
            }
        }
        for fp in footprints.values() {
            if let Some(h) = fp.height_nm {
                validate_height_nm(&format!("footprint '{}'", fp.name), "height_nm", h)?;
            }
            validate_pads(&format!("footprint '{}'", fp.name), &fp.pads)?;
            validate_graphics(&format!("footprint '{}'", fp.name), &fp.graphics)?;
            validate_keepouts(&format!("footprint '{}'", fp.name), &fp.keepouts)?;
        }
        validate_graphics("board", &spec.graphics)?;
        validate_keepouts("board", &spec.keepouts)?;

        check_subcircuit_pin_net_conflicts(&placements, &fp_pin_names, &expanded.sub_net_pins)?;
        lower_nets_pin_aliases(&placements, &fp_pin_names, &mut nets)?;
        sync_spec_and_netlist_nets(&mut placements, &mut nets, netlist.as_ref());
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
        validate_stackup(&spec.stackup, layers.len())?;
        spec.fab.validate()?;
        let mut rules = spec.rules.clone();
        let mut stackup = spec.stackup.clone();
        // Keep stackup POFV and via-in-pad DRC/routing flags consistent across the pipeline and fab exports.
        if stackup.pofv || rules.via_at_smd {
            rules.via_at_smd = true;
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
