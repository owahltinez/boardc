use std::collections::{BTreeMap, BTreeSet, HashSet, VecDeque};

use serde::{Deserialize, Serialize};

pub use crate::spec::{
    BoardSpec, FootprintSpec, SubcircuitInstance, SubcircuitSpec, load_board_json, load_spec_file,
    render_spec_toml, save_board_json, save_spec_file,
};

pub fn same_named_net(a: &str, b: &str) -> bool {
    !a.is_empty() && a == b
}

pub fn safe_slug(name: &str) -> String {
    let s: String = name
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                c
            } else {
                '_'
            }
        })
        .collect();
    if s.is_empty() { "board".into() } else { s }
}

pub(crate) fn trim_nonempty(raw: Option<&str>) -> Option<&str> {
    raw.map(str::trim).filter(|s| !s.is_empty())
}

pub(crate) fn fnv1a_128(bytes: &[u8]) -> u128 {
    let mut hash: u128 = 0x6c62_272e_07bb_0142_62b8_2175_6295_c58d;
    for &b in bytes {
        hash ^= b as u128;
        hash = hash.wrapping_mul(0x0000_0000_0100_0000_0000_0000_0000_013b);
    }
    hash
}

pub fn default_two_layer_stackup() -> Vec<LayerDef> {
    vec![
        LayerDef {
            name: "F.Cu".into(),
            kind: LayerKind::Signal,
            side: Some(Side::Top),
            thickness_nm: None,
        },
        LayerDef {
            name: "B.Cu".into(),
            kind: LayerKind::Signal,
            side: Some(Side::Bottom),
            thickness_nm: None,
        },
    ]
}

/// Canonical internal length unit: 1 nanometer (`1 mm = 1_000_000 nm`).
pub type Nm = i64;

pub const UM: Nm = 1_000;
pub const MM: Nm = 1_000_000;
pub const DEFAULT_BOARD_THICKNESS_NM: Nm = 1_600_000;
pub const SOLDER_MASK_THICKNESS_NM: Nm = 10_000;
pub const OUTER_COPPER_THICKNESS_NM: Nm = 35_000;
pub const INNER_COPPER_THICKNESS_NM: Nm = 17_500;
pub const DEFAULT_DIELECTRIC_ER: f64 = 4.5;
pub const DEFAULT_DIELECTRIC_LOSS_TANGENT: f64 = 0.02;
pub const DEFAULT_IMPEDANCE_TOLERANCE_PCT: f64 = 10.0;
pub const DEFAULT_TEMP_RISE_C: f64 = 10.0;
pub const DEFAULT_VIA_PLATING_NM: Nm = 25_000;
pub const VSCORE_LAYER: &str = "V.Score";

pub fn mm(v: f64) -> Nm {
    (v * MM as f64).round() as Nm
}

pub fn um(v: f64) -> Nm {
    (v * UM as f64).round() as Nm
}

pub fn nm_to_mm(v: Nm) -> f64 {
    v as f64 / MM as f64
}

pub fn nm_to_um(v: Nm) -> f64 {
    v as f64 / UM as f64
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Pt {
    pub x: Nm,
    pub y: Nm,
}

impl Pt {
    pub const fn new(x: Nm, y: Nm) -> Self {
        Self { x, y }
    }

    pub fn dist_sq(self, other: Self) -> f64 {
        let dx = (self.x - other.x) as f64;
        let dy = (self.y - other.y) as f64;
        dx * dx + dy * dy
    }

    pub fn dist(self, other: Self) -> f64 {
        self.dist_sq(other).sqrt()
    }

    pub fn midpoint(self, other: Self) -> Self {
        Self::new((self.x + other.x) / 2, (self.y + other.y) / 2)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct BBoxNm {
    pub min_x: Nm,
    pub min_y: Nm,
    pub max_x: Nm,
    pub max_y: Nm,
}

impl BBoxNm {
    pub const fn new(min_x: Nm, min_y: Nm, max_x: Nm, max_y: Nm) -> Self {
        Self {
            min_x,
            min_y,
            max_x,
            max_y,
        }
    }

    pub fn from_pt(p: Pt, margin: Nm) -> Self {
        Self::new(p.x - margin, p.y - margin, p.x + margin, p.y + margin)
    }

    pub fn from_pts(pts: &[Pt]) -> Self {
        if pts.is_empty() {
            return Self::new(0, 0, 0, 0);
        }
        let mut b = Self::new(pts[0].x, pts[0].y, pts[0].x, pts[0].y);
        for &p in &pts[1..] {
            b.min_x = b.min_x.min(p.x);
            b.min_y = b.min_y.min(p.y);
            b.max_x = b.max_x.max(p.x);
            b.max_y = b.max_y.max(p.y);
        }
        b
    }

    pub fn expand(self, margin: Nm) -> Self {
        Self::new(
            self.min_x.saturating_sub(margin),
            self.min_y.saturating_sub(margin),
            self.max_x.saturating_add(margin),
            self.max_y.saturating_add(margin),
        )
    }

    pub fn union(self, other: Self) -> Self {
        Self::new(
            self.min_x.min(other.min_x),
            self.min_y.min(other.min_y),
            self.max_x.max(other.max_x),
            self.max_y.max(other.max_y),
        )
    }

    pub fn intersect(self, other: Self) -> Option<Self> {
        let b = Self::new(
            self.min_x.max(other.min_x),
            self.min_y.max(other.min_y),
            self.max_x.min(other.max_x),
            self.max_y.min(other.max_y),
        );
        (b.min_x <= b.max_x && b.min_y <= b.max_y).then_some(b)
    }

    pub fn intersects(self, other: Self) -> bool {
        self.min_x <= other.max_x
            && self.max_x >= other.min_x
            && self.min_y <= other.max_y
            && self.max_y >= other.min_y
    }

    pub fn contains_pt(self, p: Pt) -> bool {
        p.x >= self.min_x && p.x <= self.max_x && p.y >= self.min_y && p.y <= self.max_y
    }

    pub fn width(self) -> Nm {
        self.max_x - self.min_x
    }

    pub fn height(self) -> Nm {
        self.max_y - self.min_y
    }

    pub fn center(self) -> Pt {
        Pt::new((self.min_x + self.max_x) / 2, (self.min_y + self.max_y) / 2)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Side {
    #[default]
    Top,
    Bottom,
}

impl Side {
    pub fn flip(self) -> Self {
        match self {
            Self::Top => Self::Bottom,
            Self::Bottom => Self::Top,
        }
    }

    pub fn cu_layer(self) -> &'static str {
        match self {
            Self::Top => "F.Cu",
            Self::Bottom => "B.Cu",
        }
    }

    pub fn mask_layer(self) -> &'static str {
        match self {
            Self::Top => "F.Mask",
            Self::Bottom => "B.Mask",
        }
    }

    pub fn paste_layer(self) -> &'static str {
        match self {
            Self::Top => "F.Paste",
            Self::Bottom => "B.Paste",
        }
    }

    pub fn silk_layer(self) -> &'static str {
        match self {
            Self::Top => "F.SilkS",
            Self::Bottom => "B.SilkS",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LayerKind {
    #[default]
    Signal,
    Plane,
    Mixed,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LayerDef {
    pub name: String,
    #[serde(default)]
    pub kind: LayerKind,
    #[serde(default)]
    pub side: Option<Side>,
    #[serde(default)]
    pub thickness_nm: Option<Nm>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Stackup {
    pub thickness_nm: Nm,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub finish: Option<String>,
    pub pofv: bool,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub dielectric_nm: Vec<Nm>,
    #[serde(
        deserialize_with = "crate::spec_serde::deserialize_f64_or_vec",
        skip_serializing_if = "Vec::is_empty"
    )]
    pub dielectric_er: Vec<f64>,
    #[serde(
        deserialize_with = "crate::spec_serde::deserialize_f64_or_vec",
        skip_serializing_if = "Vec::is_empty"
    )]
    pub dielectric_loss_tangent: Vec<f64>,
}

impl Default for Stackup {
    fn default() -> Self {
        Self {
            thickness_nm: DEFAULT_BOARD_THICKNESS_NM,
            finish: None,
            pofv: false,
            dielectric_nm: Vec::new(),
            dielectric_er: Vec::new(),
            dielectric_loss_tangent: Vec::new(),
        }
    }
}

impl Stackup {
    pub fn normalize_finish(raw: &str) -> Option<&str> {
        let trimmed = raw.trim();
        (!trimmed.is_empty() && !trimmed.eq_ignore_ascii_case("none")).then_some(trimmed)
    }

    pub fn finish_trimmed(&self) -> Option<&str> {
        self.finish.as_deref().and_then(Self::normalize_finish)
    }
}

pub const MIN_REFDES_STROKE_NM: Nm = 10_000;
pub const DEFAULT_REFDES_STROKE_NM: Nm = 120_000;
pub const MIN_REFDES_HEIGHT_NM: Nm = 100_000;
pub const DEFAULT_REFDES_HEIGHT_NM: Nm = 700_000;

fn default_refdes_height_nm() -> Nm {
    DEFAULT_REFDES_HEIGHT_NM
}

fn is_default_refdes_height(v: &Nm) -> bool {
    *v == DEFAULT_REFDES_HEIGHT_NM
}

/// Mode controlling auto-generated component refdes text in silkscreen output.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum AutoRefdes {
    #[default]
    Rotate,
    Upright,
    Off,
}

impl<'de> Deserialize<'de> for AutoRefdes {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        struct AutoRefdesVisitor;

        impl<'de> serde::de::Visitor<'de> for AutoRefdesVisitor {
            type Value = AutoRefdes;

            fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
                f.write_str("a boolean or one of \"rotate\", \"upright\", \"off\"")
            }

            fn visit_bool<E: serde::de::Error>(self, v: bool) -> Result<Self::Value, E> {
                Ok(if v {
                    AutoRefdes::Rotate
                } else {
                    AutoRefdes::Off
                })
            }

            fn visit_str<E: serde::de::Error>(self, v: &str) -> Result<Self::Value, E> {
                match v.trim().to_ascii_lowercase().as_str() {
                    "rotate" => Ok(AutoRefdes::Rotate),
                    "upright" => Ok(AutoRefdes::Upright),
                    "off" => Ok(AutoRefdes::Off),
                    _ => Err(E::invalid_value(serde::de::Unexpected::Str(v), &self)),
                }
            }
        }

        deserializer.deserialize_any(AutoRefdesVisitor)
    }
}

/// Preset BOM/CPL CSV column layouts for common PCB assemblers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AssemblyPreset {
    #[default]
    Jlcpcb,
    Pcbway,
    Macrofab,
    Ipc,
}

impl AssemblyPreset {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }
}

/// Supported fields for custom BOM CSV column templates.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BomField {
    Item,
    Designator,
    Qty,
    Value,
    Comment,
    Footprint,
    Mpn,
    Lcsc,
    MountType,
    Side,
    Dnp,
    Populate,
    Subcircuit,
}

/// Supported fields for custom CPL/pick-and-place CSV column templates.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CplField {
    Designator,
    Value,
    Footprint,
    Mpn,
    Lcsc,
    XMm,
    YMm,
    XMil,
    YMil,
    Layer,
    LayerShort,
    SideLower,
    Rotation,
    MountType,
    MountTypeShort,
    WidthMm,
    HeightMm,
    WidthMil,
    HeightMil,
    Populate,
}

/// Custom BOM CSV column mapping header text to a `BomField`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BomColumnSpec {
    pub header: String,
    pub field: BomField,
}

/// Custom CPL CSV column mapping header text to a `CplField`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CplColumnSpec {
    pub header: String,
    pub field: CplField,
}

/// Fabrication silkscreen and assembly CSV settings (`[fab]` in `BoardSpec` and `BoardIr`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct FabConfig {
    pub auto_refdes: AutoRefdes,
    pub refdes_stroke_nm: Nm,
    #[serde(
        default = "default_refdes_height_nm",
        skip_serializing_if = "is_default_refdes_height"
    )]
    pub refdes_height_nm: Nm,
    #[serde(default, skip_serializing_if = "AssemblyPreset::is_default")]
    pub bom_preset: AssemblyPreset,
    #[serde(default, skip_serializing_if = "AssemblyPreset::is_default")]
    pub cpl_preset: AssemblyPreset,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub bom_columns: Vec<BomColumnSpec>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cpl_columns: Vec<CplColumnSpec>,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub bom_include_dnp: bool,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub cpl_include_dnp: bool,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub cpl_preset_offsets: bool,
}

impl Default for FabConfig {
    fn default() -> Self {
        Self {
            auto_refdes: AutoRefdes::default(),
            refdes_stroke_nm: DEFAULT_REFDES_STROKE_NM,
            refdes_height_nm: DEFAULT_REFDES_HEIGHT_NM,
            bom_preset: AssemblyPreset::default(),
            cpl_preset: AssemblyPreset::default(),
            bom_columns: Vec::new(),
            cpl_columns: Vec::new(),
            bom_include_dnp: false,
            cpl_include_dnp: false,
            cpl_preset_offsets: false,
        }
    }
}

impl FabConfig {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }

    pub fn validate(&self) -> Result<(), String> {
        if self.refdes_stroke_nm < MIN_REFDES_STROKE_NM {
            return Err(format!(
                "fab.refdes_stroke_nm ({}) must be >= {MIN_REFDES_STROKE_NM}",
                self.refdes_stroke_nm
            ));
        }
        if self.refdes_height_nm < MIN_REFDES_HEIGHT_NM {
            return Err(format!(
                "fab.refdes_height_nm ({}) must be >= {MIN_REFDES_HEIGHT_NM}",
                self.refdes_height_nm
            ));
        }
        for (idx, col) in self.bom_columns.iter().enumerate() {
            if col.header.trim().is_empty() {
                return Err(format!("fab.bom_columns[{idx}].header must not be empty"));
            }
        }
        for (idx, col) in self.cpl_columns.iter().enumerate() {
            if col.header.trim().is_empty() {
                return Err(format!("fab.cpl_columns[{idx}].header must not be empty"));
            }
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PadKind {
    Smd,
    Tht,
    Npth,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "shape", rename_all = "snake_case", deny_unknown_fields)]
pub enum PadShape {
    Circle {
        diameter: Nm,
    },
    Rect {
        width: Nm,
        height: Nm,
    },
    RoundRect {
        width: Nm,
        height: Nm,
        corner_radius: Nm,
    },
    Oval {
        width: Nm,
        height: Nm,
    },
    Poly {
        verts: Vec<Pt>,
    },
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PadDef {
    pub name: String,
    pub kind: PadKind,
    pub shape: PadShape,
    pub pos: Pt,
    #[serde(default)]
    pub rot_deg: f64,
    #[serde(default)]
    pub drill_nm: Option<Nm>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub drill_size_nm: Option<[Nm; 2]>,
    pub layers: Vec<String>,
    #[serde(default)]
    pub mask_margin_nm: Option<Nm>,
    #[serde(default)]
    pub paste_margin_nm: Option<Nm>,
}

impl PadDef {
    pub fn effective_drill_size(&self) -> Option<[Nm; 2]> {
        if self.kind == PadKind::Smd {
            return None;
        }
        if let Some([w, h]) = self.drill_size_nm
            && w > 0
            && h > 0
        {
            Some([w, h])
        } else {
            self.drill_nm.filter(|&d| d > 0).map(|d| [d, d])
        }
    }
}

pub const DEFAULT_TEXT_HEIGHT_NM: Nm = 1_000_000;
pub const DEFAULT_TEXT_STROKE_NM: Nm = 150_000;

fn default_text_height_nm() -> Nm {
    DEFAULT_TEXT_HEIGHT_NM
}

fn default_text_stroke_nm() -> Nm {
    DEFAULT_TEXT_STROKE_NM
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Graphic {
    Line {
        layer: String,
        a: Pt,
        b: Pt,
        width: Nm,
    },
    Rect {
        layer: String,
        min: Pt,
        max: Pt,
        width: Nm,
        #[serde(default)]
        fill: bool,
    },
    Circle {
        layer: String,
        center: Pt,
        radius: Nm,
        width: Nm,
        #[serde(default)]
        fill: bool,
    },
    Poly {
        layer: String,
        verts: Vec<Pt>,
        width: Nm,
        #[serde(default)]
        fill: bool,
    },
    Text {
        layer: String,
        text: String,
        pos: Pt,
        #[serde(default = "default_text_height_nm")]
        height_nm: Nm,
        #[serde(default = "default_text_stroke_nm")]
        stroke_nm: Nm,
        #[serde(default)]
        rot_deg: f64,
    },
}

impl Graphic {
    pub fn layer(&self) -> &str {
        match self {
            Self::Line { layer, .. }
            | Self::Rect { layer, .. }
            | Self::Circle { layer, .. }
            | Self::Poly { layer, .. }
            | Self::Text { layer, .. } => layer,
        }
    }
}

fn default_model_scale() -> [f64; 3] {
    [1.0, 1.0, 1.0]
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Model3d {
    pub path: String,
    #[serde(default)]
    pub offset_mm: [f64; 3],
    #[serde(default = "default_model_scale")]
    pub scale: [f64; 3],
    #[serde(default)]
    pub rotate_deg: [f64; 3],
}

/// Electrical pin type used by native ERC checks.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PinType {
    In,
    Out,
    Bidir,
    Tri,
    #[serde(alias = "open_drain")]
    OpenCollector,
    #[serde(alias = "open_source")]
    OpenEmitter,
    PowerIn,
    PowerOut,
    Passive,
    Free,
    Nc,
}

impl PinType {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::In => "in",
            Self::Out => "out",
            Self::Bidir => "bidir",
            Self::Tri => "tri",
            Self::OpenCollector => "open_collector",
            Self::OpenEmitter => "open_emitter",
            Self::PowerIn => "power_in",
            Self::PowerOut => "power_out",
            Self::Passive => "passive",
            Self::Free => "free",
            Self::Nc => "nc",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FootprintDef {
    pub name: String,
    pub pads: Vec<PadDef>,
    #[serde(default)]
    pub courtyard: Vec<Pt>,
    #[serde(default)]
    pub graphics: Vec<Graphic>,
    #[serde(default)]
    pub keepouts: Vec<Keepout>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub models: Vec<Model3d>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub height_nm: Option<Nm>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cpl_offset_nm: Option<Pt>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub via_at_smd: Option<bool>,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub pin_types: BTreeMap<String, PinType>,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub pin_labels: BTreeMap<String, String>,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize)]
pub struct Placement {
    pub refdes: String,
    #[serde(default)]
    pub footprint: String,
    #[serde(default)]
    pub value: String,
    pub pos: Pt,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub unplaced: bool,
    #[serde(default)]
    pub rot_deg: f64,
    #[serde(default)]
    pub side: Side,
    #[serde(default)]
    pub locked: bool,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub allow_edge_overhang: bool,
    #[serde(default)]
    pub pin_nets: BTreeMap<String, String>,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub pin_types: BTreeMap<String, PinType>,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub pin_labels: BTreeMap<String, String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub subcircuit: Option<String>,
    #[serde(default)]
    pub mpn: Option<String>,
    #[serde(default)]
    pub lcsc: Option<String>,
    #[serde(default)]
    pub dnp: bool,
    #[serde(default)]
    pub exclude_from_bom: bool,
    #[serde(default)]
    pub exclude_from_pos: bool,
    #[serde(default)]
    pub cpl_rotation_offset_deg: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub height_nm: Option<Nm>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cpl_offset_nm: Option<Pt>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub via_at_smd: Option<bool>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct PlacementRaw {
    refdes: String,
    #[serde(default)]
    footprint: String,
    #[serde(default)]
    value: String,
    #[serde(default)]
    pos: Option<Pt>,
    #[serde(default)]
    unplaced: Option<bool>,
    #[serde(default)]
    rot_deg: f64,
    #[serde(default)]
    side: Side,
    #[serde(default)]
    locked: bool,
    #[serde(default)]
    allow_edge_overhang: bool,
    #[serde(default)]
    pin_nets: BTreeMap<String, String>,
    #[serde(default)]
    pin_types: BTreeMap<String, PinType>,
    #[serde(default)]
    pin_labels: BTreeMap<String, String>,
    #[serde(default)]
    subcircuit: Option<String>,
    #[serde(default)]
    mpn: Option<String>,
    #[serde(default)]
    lcsc: Option<String>,
    #[serde(default)]
    dnp: bool,
    #[serde(default)]
    exclude_from_bom: bool,
    #[serde(default)]
    exclude_from_pos: bool,
    #[serde(default)]
    cpl_rotation_offset_deg: f64,
    #[serde(default)]
    height_nm: Option<Nm>,
    #[serde(default)]
    cpl_offset_nm: Option<Pt>,
    #[serde(default)]
    via_at_smd: Option<bool>,
}

impl<'de> Deserialize<'de> for Placement {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let raw = PlacementRaw::deserialize(deserializer)?;
        let (pos, unplaced) = match (raw.pos, raw.unplaced) {
            (None, None) => (Pt::default(), true),
            (Some(p), None) => (p, false),
            (p, Some(u)) => (p.unwrap_or_default(), u),
        };
        Ok(Self {
            refdes: raw.refdes,
            footprint: raw.footprint,
            value: raw.value,
            pos,
            unplaced,
            rot_deg: raw.rot_deg,
            side: raw.side,
            locked: raw.locked,
            allow_edge_overhang: raw.allow_edge_overhang,
            pin_nets: raw.pin_nets,
            pin_types: raw.pin_types,
            pin_labels: raw.pin_labels,
            subcircuit: raw.subcircuit,
            mpn: raw.mpn,
            lcsc: raw.lcsc,
            dnp: raw.dnp,
            exclude_from_bom: raw.exclude_from_bom,
            exclude_from_pos: raw.exclude_from_pos,
            cpl_rotation_offset_deg: raw.cpl_rotation_offset_deg,
            height_nm: raw.height_nm,
            cpl_offset_nm: raw.cpl_offset_nm,
            via_at_smd: raw.via_at_smd,
        })
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum KeepoutKind {
    #[default]
    All,
    Copper,
    Via,
    Track,
    Placement,
    Height,
    Custom {
        tracks: bool,
        vias: bool,
        copper: bool,
        placement: bool,
    },
}

impl KeepoutKind {
    pub const fn blocks_tracks(self) -> bool {
        matches!(
            self,
            Self::All | Self::Track | Self::Custom { tracks: true, .. }
        )
    }

    pub const fn blocks_vias(self) -> bool {
        matches!(
            self,
            Self::All | Self::Via | Self::Custom { vias: true, .. }
        )
    }

    pub const fn blocks_copper(self) -> bool {
        matches!(
            self,
            Self::All | Self::Copper | Self::Custom { copper: true, .. }
        )
    }

    pub const fn blocks_placement(self) -> bool {
        matches!(
            self,
            Self::All
                | Self::Placement
                | Self::Custom {
                    placement: true,
                    ..
                }
        )
    }

    pub const fn blocks_pads(self) -> bool {
        matches!(self, Self::All)
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Keepout {
    #[serde(default)]
    pub kind: KeepoutKind,
    #[serde(default)]
    pub layers: Vec<String>,
    pub poly: Vec<Pt>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_height_nm: Option<Nm>,
}

fn default_true() -> bool {
    true
}

fn default_pour_min_width() -> Nm {
    200_000
}

fn default_thermal_gap() -> Nm {
    250_000
}

fn default_thermal_spoke() -> Nm {
    300_000
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PourSpec {
    #[serde(default)]
    pub name: String,
    pub net: String,
    pub layer: String,
    pub outline: Vec<Pt>,
    #[serde(default)]
    pub priority: i32,
    #[serde(default)]
    pub clearance_nm: Option<Nm>,
    #[serde(default = "default_pour_min_width")]
    pub min_width_nm: Nm,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_neck_nm: Option<Nm>,
    #[serde(default = "default_true")]
    pub thermal_relief: bool,
    #[serde(default = "default_thermal_gap")]
    pub thermal_gap_nm: Nm,
    #[serde(default = "default_thermal_spoke")]
    pub thermal_spoke_nm: Nm,
    #[serde(default = "default_true")]
    pub remove_islands: bool,
}

impl Default for PourSpec {
    fn default() -> Self {
        Self {
            name: String::new(),
            net: String::new(),
            layer: String::new(),
            outline: Vec::new(),
            priority: 0,
            clearance_nm: None,
            min_width_nm: default_pour_min_width(),
            min_neck_nm: None,
            thermal_relief: true,
            thermal_gap_nm: default_thermal_gap(),
            thermal_spoke_nm: default_thermal_spoke(),
            remove_islands: true,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PourPoly {
    pub outer: Vec<Pt>,
    #[serde(default)]
    pub holes: Vec<Vec<Pt>>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct FilledPour {
    pub net: String,
    pub layer: String,
    pub priority: i32,
    pub polys: Vec<PourPoly>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Track {
    pub net: String,
    pub layer: String,
    pub a: Pt,
    pub b: Pt,
    pub width: Nm,
    #[serde(default)]
    pub locked: bool,
}

fn default_via_layers() -> (String, String) {
    ("F.Cu".into(), "B.Cu".into())
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Via {
    pub net: String,
    pub pos: Pt,
    pub diameter: Nm,
    pub drill: Nm,
    #[serde(default = "default_via_layers")]
    pub layers: (String, String),
    #[serde(default)]
    pub locked: bool,
    #[serde(default = "default_true")]
    pub tented: bool,
}

impl Via {
    pub(crate) fn layers_touch(
        via_layers: &(String, String),
        layer: &str,
        layers: &[LayerDef],
    ) -> bool {
        if let Some(idx) = layers.iter().position(|l| l.name == layer) {
            let i0 = layers.iter().position(|l| l.name == via_layers.0);
            let i1 = layers.iter().position(|l| l.name == via_layers.1);
            return match (i0, i1) {
                (Some(a), Some(b)) => idx >= a.min(b) && idx <= a.max(b),
                _ if (via_layers.0 == "F.Cu" && via_layers.1 == "B.Cu")
                    || (via_layers.0 == "B.Cu" && via_layers.1 == "F.Cu")
                    || via_layers.0 == "*.Cu"
                    || via_layers.1 == "*.Cu" =>
                {
                    true
                }
                _ => layer == via_layers.0 || layer == via_layers.1,
            };
        }
        layer == via_layers.0
            || layer == via_layers.1
            || via_layers.0 == "*.Cu"
            || via_layers.1 == "*.Cu"
    }

    pub fn touches_layer(&self, layer: &str, layers: &[LayerDef]) -> bool {
        Self::layers_touch(&self.layers, layer, layers)
    }

    pub(crate) fn spanned_layers_of(
        via_layers: &(String, String),
        cu_layers: &[String],
        layers: &[LayerDef],
    ) -> Vec<String> {
        let mut out = Vec::new();
        for l in cu_layers {
            if Self::layers_touch(via_layers, l, layers) {
                out.push(l.clone());
            }
        }
        if out.is_empty() {
            out.push(via_layers.0.clone());
            if via_layers.1 != via_layers.0 {
                out.push(via_layers.1.clone());
            }
        }
        out
    }

    pub fn spanned_layers(&self, cu_layers: &[String], layers: &[LayerDef]) -> Vec<String> {
        Self::spanned_layers_of(&self.layers, cu_layers, layers)
    }

    /// Canonical `(top_layer, bottom_layer)` endpoints ordered by stackup index.
    pub fn span_layer_pair(&self, cu_layers: &[String], layers: &[LayerDef]) -> (String, String) {
        let spanned = self.spanned_layers(cu_layers, layers);
        match (spanned.first(), spanned.last()) {
            (Some(a), Some(b)) => (a.clone(), b.clone()),
            _ => self.layers.clone(),
        }
    }

    pub fn is_through_hole(&self, cu_layers: &[String], layers: &[LayerDef]) -> bool {
        cu_layers.len() <= 2 || cu_layers.iter().all(|l| self.touches_layer(l, layers))
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ViaSpanSpec {
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub name: String,
    pub layers: (String, String),
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub via_dia_nm: Option<Nm>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub via_drill_nm: Option<Nm>,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub microvia: bool,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ResolvedViaSpan {
    pub lo: usize,
    pub hi: usize,
    pub layers: (String, String),
    pub via_dia_nm: Nm,
    pub via_drill_nm: Nm,
    pub microvia: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NetClass {
    pub name: String,
    pub track_width_nm: Nm,
    pub clearance_nm: Nm,
    pub via_dia_nm: Nm,
    pub via_drill_nm: Nm,
    #[serde(default)]
    pub diff_pair_width_nm: Option<Nm>,
    #[serde(default)]
    pub diff_pair_gap_nm: Option<Nm>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub via_layers: Option<(String, String)>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_current_ma: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_temp_rise_c: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub voltage_v: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_voltage_v: Option<f64>,
}

pub(crate) fn default_net_class() -> String {
    "Default".into()
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct NetDef {
    pub name: String,
    pub class: String,
    pub pins: Vec<(String, String)>,
    pub ignore_route: bool,
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub power_driven: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_current_ma: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_temp_rise_c: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub voltage_v: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_voltage_v: Option<f64>,
}

impl Default for NetDef {
    fn default() -> Self {
        Self {
            name: String::new(),
            class: default_net_class(),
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

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct DesignRules {
    pub track_width_nm: Nm,
    pub clearance_nm: Nm,
    pub via_dia_nm: Nm,
    pub via_drill_nm: Nm,
    pub min_annular_ring_nm: Nm,
    pub hole_to_hole_nm: Nm,
    pub hole_clearance_nm: Option<Nm>,
    pub edge_clearance_nm: Nm,
    pub silk_clearance_nm: Nm,
    pub courtyard_clearance_nm: Nm,
    pub smd_to_smd_nm: Option<Nm>,
    pub via_to_smd_nm: Option<Nm>,
    pub via_to_via_nm: Option<Nm>,
    pub via_to_track_nm: Option<Nm>,
    pub via_at_smd: bool,
    pub mask_expansion_nm: Nm,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mask_to_copper_nm: Option<Nm>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_mask_bridge_nm: Option<Nm>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub silk_to_mask_nm: Option<Nm>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub silk_to_edge_nm: Option<Nm>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub silk_to_silk_nm: Option<Nm>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_silk_text_height_nm: Option<Nm>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_silk_stroke_nm: Option<Nm>,
    pub paste_margin_nm: Nm,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_top_height_nm: Option<Nm>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_bottom_height_nm: Option<Nm>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub via_spans: Vec<ViaSpanSpec>,
}

impl Default for DesignRules {
    fn default() -> Self {
        Self {
            track_width_nm: 150_000,
            clearance_nm: 150_000,
            via_dia_nm: 450_000,
            via_drill_nm: 200_000,
            min_annular_ring_nm: 100_000,
            hole_to_hole_nm: 200_000,
            hole_clearance_nm: None,
            edge_clearance_nm: 300_000,
            silk_clearance_nm: 150_000,
            courtyard_clearance_nm: 0,
            smd_to_smd_nm: None,
            via_to_smd_nm: None,
            via_to_via_nm: None,
            via_to_track_nm: None,
            via_at_smd: false,
            mask_expansion_nm: 50_000,
            mask_to_copper_nm: None,
            min_mask_bridge_nm: None,
            silk_to_mask_nm: None,
            silk_to_edge_nm: None,
            silk_to_silk_nm: None,
            min_silk_text_height_nm: None,
            min_silk_stroke_nm: None,
            paste_margin_nm: 0,
            max_top_height_nm: None,
            max_bottom_height_nm: None,
            via_spans: Vec::new(),
        }
    }
}

impl DesignRules {
    pub fn effective_hole_clearance_nm(&self) -> Nm {
        self.hole_clearance_nm.unwrap_or(self.clearance_nm)
    }

    pub(crate) fn smd_mask_dam_reach_nm(&self) -> Nm {
        self.min_mask_bridge_nm
            .filter(|&v| v >= 0)
            .unwrap_or(0)
            .saturating_add(self.mask_expansion_nm.max(0))
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MaxLengthRule {
    pub nets: Vec<String>,
    pub max_nm: Nm,
}

#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MatchGroupRule {
    pub name: String,
    pub nets: Vec<String>,
    pub tolerance_nm: Nm,
    #[serde(default)]
    pub target_nm: Option<Nm>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub from_refdes: Option<String>,
    #[serde(
        default,
        deserialize_with = "crate::spec_serde::deserialize_string_or_vec",
        skip_serializing_if = "Vec::is_empty"
    )]
    pub to_refdes: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CapProximityRule {
    pub cap_refdes: String,
    pub ic_refdes: String,
    #[serde(default)]
    pub net: String,
    pub max_dist_nm: Nm,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MinViasRule {
    pub net: String,
    #[serde(default)]
    pub refdes: Option<String>,
    pub min_vias: usize,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MaxViasRule {
    pub nets: Vec<String>,
    pub max_vias: usize,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BgaShadowRule {
    pub bga_refdes: String,
    #[serde(default)]
    pub min_clearance_nm: Nm,
    #[serde(default)]
    pub allow_passives: bool,
}

fn default_impedance_tolerance_pct() -> f64 {
    DEFAULT_IMPEDANCE_TOLERANCE_PCT
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ImpedanceRule {
    pub name: String,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub nets: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub net_class: Option<String>,
    pub target_ohm: f64,
    #[serde(default = "default_impedance_tolerance_pct")]
    pub tolerance_pct: f64,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub layers: Vec<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub ref_layers: Vec<String>,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub check_ref_plane: bool,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DiffPairRule {
    pub name: String,
    pub pos_net: String,
    pub neg_net: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub width_nm: Option<Nm>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gap_nm: Option<Nm>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_skew_nm: Option<Nm>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub from_refdes: Option<String>,
    #[serde(
        default,
        deserialize_with = "crate::spec_serde::deserialize_string_or_vec",
        skip_serializing_if = "Vec::is_empty"
    )]
    pub to_refdes: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gap_tolerance_nm: Option<Nm>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_uncoupled_nm: Option<Nm>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub target_zdiff_ohm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub zdiff_tolerance_pct: Option<f64>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub layers: Vec<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub ref_layers: Vec<String>,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub check_ref_plane: bool,
}

impl DiffPairRule {
    pub(crate) fn effective_max_uncoupled_nm(&self) -> Nm {
        self.max_uncoupled_nm.unwrap_or(5_000_000)
    }
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Constraints {
    pub max_lengths: Vec<MaxLengthRule>,
    pub match_groups: Vec<MatchGroupRule>,
    pub cap_proximity: Vec<CapProximityRule>,
    pub min_vias: Vec<MinViasRule>,
    pub max_vias: Vec<MaxViasRule>,
    pub bga_shadows: Vec<BgaShadowRule>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub diff_pairs: Vec<DiffPairRule>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub impedance: Vec<ImpedanceRule>,
}

impl Constraints {
    pub(crate) fn has_tune_rules(&self) -> bool {
        !self.match_groups.is_empty() || self.diff_pairs.iter().any(|r| r.max_skew_nm.is_some())
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ViaStitchMode {
    #[default]
    Grid,
    Staggered,
    Perimeter,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct ViaStitchSpec {
    pub net: String,
    pub mode: ViaStitchMode,
    pub pitch_nm: Nm,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub via_dia_nm: Option<Nm>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub via_drill_nm: Option<Nm>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub clearance_nm: Option<Nm>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub edge_offset_nm: Option<Nm>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub layers: Vec<String>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub region: Vec<Pt>,
    pub tented: bool,
    pub avoid_plane_chokes: bool,
}

impl Default for ViaStitchSpec {
    fn default() -> Self {
        Self {
            net: String::new(),
            mode: ViaStitchMode::Grid,
            pitch_nm: 2_500_000,
            via_dia_nm: None,
            via_drill_nm: None,
            clearance_nm: None,
            edge_offset_nm: None,
            layers: Vec::new(),
            region: Vec::new(),
            tented: true,
            avoid_plane_chokes: true,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct TeardropConfig {
    pub enabled: bool,
    pub pads: bool,
    pub vias: bool,
    pub length_ratio: f64,
    pub width_ratio: f64,
    pub max_length_nm: Nm,
    pub max_width_nm: Nm,
}

impl Default for TeardropConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            pads: true,
            vias: true,
            length_ratio: 0.5,
            width_ratio: 0.9,
            max_length_nm: 1_000_000,
            max_width_nm: 2_000_000,
        }
    }
}

impl TeardropConfig {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TeardropTarget {
    Pad,
    Via,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Teardrop {
    pub net: String,
    pub layer: String,
    pub target: TeardropTarget,
    pub anchor: Pt,
    pub poly: Vec<Pt>,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct BoardIr {
    pub name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub title: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub revision: Option<String>,
    pub outline: Vec<Pt>,
    #[serde(default)]
    pub cutouts: Vec<Vec<Pt>>,
    pub layers: Vec<LayerDef>,
    pub footprints: BTreeMap<String, FootprintDef>,
    pub placements: Vec<Placement>,
    #[serde(default)]
    pub keepouts: Vec<Keepout>,
    #[serde(default)]
    pub pours: Vec<PourSpec>,
    #[serde(default)]
    pub filled_pours: Vec<FilledPour>,
    #[serde(default)]
    pub tracks: Vec<Track>,
    #[serde(default)]
    pub vias: Vec<Via>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub via_stitching: Vec<ViaStitchSpec>,
    #[serde(default, skip_serializing_if = "TeardropConfig::is_default")]
    pub teardrops: TeardropConfig,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub filled_teardrops: Vec<Teardrop>,
    #[serde(default)]
    pub net_classes: BTreeMap<String, NetClass>,
    #[serde(default)]
    pub nets: BTreeMap<String, NetDef>,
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

/// Computes series-effective `(epsilon_r, loss_tangent)` across stacked `(thickness_nm, er, tan_d)` plies.
pub(crate) fn series_dielectric_props(
    plies: impl IntoIterator<Item = (Nm, f64, f64)>,
) -> (f64, f64) {
    let (mut sum_t, mut sum_t_over_er, mut sum_t_td_over_er) = (0.0_f64, 0.0_f64, 0.0_f64);
    for (t_nm, er, td) in plies {
        let t = t_nm as f64;
        sum_t += t;
        sum_t_over_er += t / er;
        sum_t_td_over_er += t * td / er;
    }
    if sum_t_over_er > 0.0 {
        (sum_t / sum_t_over_er, sum_t_td_over_er / sum_t_over_er)
    } else {
        (DEFAULT_DIELECTRIC_ER, DEFAULT_DIELECTRIC_LOSS_TANGENT)
    }
}

impl BoardIr {
    pub fn effective_title(&self) -> &str {
        trim_nonempty(self.title.as_deref()).unwrap_or(&self.name)
    }

    pub fn revision_trimmed(&self) -> Option<&str> {
        trim_nonempty(self.revision.as_deref())
    }

    pub fn effective_revision(&self) -> &str {
        self.revision_trimmed().unwrap_or("1")
    }

    pub fn effective_layers(&self) -> Vec<LayerDef> {
        if self.layers.is_empty() {
            default_two_layer_stackup()
        } else {
            self.layers.clone()
        }
    }

    pub fn effective_board_thickness_nm(&self) -> Nm {
        if self.stackup.thickness_nm > 0 {
            self.stackup.thickness_nm
        } else {
            DEFAULT_BOARD_THICKNESS_NM
        }
    }

    pub fn pofv_enabled(&self) -> bool {
        self.stackup.pofv
            || self.rules.via_at_smd
            || self
                .placements
                .iter()
                .any(|pl| self.effective_placement_via_at_smd(pl))
    }

    pub fn effective_placement_via_at_smd_with(
        &self,
        pl: &Placement,
        board_via_at_smd: bool,
    ) -> bool {
        pl.via_at_smd
            .or_else(|| {
                self.footprints
                    .get(&pl.footprint)
                    .and_then(|fp| fp.via_at_smd)
            })
            .unwrap_or(board_via_at_smd)
    }

    pub fn effective_placement_via_at_smd(&self, pl: &Placement) -> bool {
        self.effective_placement_via_at_smd_with(pl, self.rules.via_at_smd)
    }

    pub fn has_vscore(&self) -> bool {
        self.graphics.iter().any(|g| g.layer() == VSCORE_LAYER)
    }

    pub fn effective_placement_height_nm(&self, pl: &Placement) -> Option<Nm> {
        pl.height_nm.or_else(|| {
            self.footprints
                .get(&pl.footprint)
                .and_then(|fp| fp.height_nm)
        })
    }

    pub fn effective_placement_cpl_offset_nm(&self, pl: &Placement) -> Pt {
        pl.cpl_offset_nm
            .or_else(|| {
                self.footprints
                    .get(&pl.footprint)
                    .and_then(|fp| fp.cpl_offset_nm)
            })
            .unwrap_or_default()
    }

    pub fn keepout_matches_side(&self, layers: &[String], side: Side) -> bool {
        if layers.is_empty() {
            return true;
        }
        let outer = match side {
            Side::Top => self.layers.first(),
            Side::Bottom => (self.layers.len() > 1)
                .then(|| self.layers.last())
                .flatten(),
        }
        .filter(|l| l.side.is_none_or(|s| s == side))
        .map(|l| l.name.as_str());
        layers.iter().any(|l| {
            l == "*.Cu"
                || l == side.cu_layer()
                || outer == Some(l.as_str())
                || self
                    .layers
                    .iter()
                    .any(|ld| ld.name == *l && ld.side == Some(side))
        })
    }

    /// Resolves `(copper_layer_name, thickness_nm)` and dielectric thicknesses (in nm) top-to-bottom.
    pub fn resolved_stackup_thicknesses(&self) -> (Vec<(&str, Nm)>, Vec<Nm>) {
        let cu: Vec<(&str, Nm)> = if self.layers.is_empty() {
            vec![
                ("F.Cu", OUTER_COPPER_THICKNESS_NM),
                ("B.Cu", OUTER_COPPER_THICKNESS_NM),
            ]
        } else {
            let n = self.layers.len();
            self.layers
                .iter()
                .enumerate()
                .map(|(i, l)| {
                    let thick =
                        l.thickness_nm
                            .filter(|&t| t > 0)
                            .unwrap_or(if i == 0 || i + 1 == n {
                                OUTER_COPPER_THICKNESS_NM
                            } else {
                                INNER_COPPER_THICKNESS_NM
                            });
                    (l.name.as_str(), thick)
                })
                .collect()
        };
        let gap_count = cu.len().saturating_sub(1).max(1);
        if self.stackup.dielectric_nm.len() == gap_count
            && self.stackup.dielectric_nm.iter().all(|&d| d > 0)
        {
            return (cu, self.stackup.dielectric_nm.clone());
        }
        let total_cu: Nm = cu.iter().map(|(_, t)| *t).sum();
        let rem = (self.effective_board_thickness_nm() - total_cu - 2 * SOLDER_MASK_THICKNESS_NM)
            .max(gap_count as Nm * 1_000);
        let base = rem / gap_count as Nm;
        let mut diel_nm = vec![base; gap_count];
        diel_nm[gap_count / 2] += rem % gap_count as Nm;
        (cu, diel_nm)
    }

    /// Resolves `(dielectric_er, dielectric_loss_tangent)` per dielectric gap top-to-bottom.
    pub fn resolved_dielectric_props(&self) -> (Vec<f64>, Vec<f64>) {
        let gap_count = self.layers.len().saturating_sub(1).max(1);
        let resolve = |vals: &[f64], default: f64, valid: fn(f64) -> bool| -> Vec<f64> {
            if vals.len() == gap_count && vals.iter().all(|&v| valid(v)) {
                vals.to_vec()
            } else if vals.len() == 1 && valid(vals[0]) {
                vec![vals[0]; gap_count]
            } else {
                vec![default; gap_count]
            }
        };
        (
            resolve(&self.stackup.dielectric_er, DEFAULT_DIELECTRIC_ER, |v| {
                v.is_finite() && v >= 1.0
            }),
            resolve(
                &self.stackup.dielectric_loss_tangent,
                DEFAULT_DIELECTRIC_LOSS_TANGENT,
                |v| v.is_finite() && v >= 0.0,
            ),
        )
    }

    pub fn copper_layer_names(&self) -> Vec<String> {
        if self.layers.is_empty() {
            vec!["F.Cu".into(), "B.Cu".into()]
        } else {
            self.layers.iter().map(|l| l.name.clone()).collect()
        }
    }

    fn effective_net_class(&self, net: &str) -> Option<&NetClass> {
        if net.is_empty() {
            return None;
        }
        let cls = self
            .nets
            .get(net)
            .filter(|nd| !nd.class.is_empty())
            .map_or("Default", |nd| nd.class.as_str());
        self.net_classes.get(cls)
    }

    pub fn net_class(&self, net: &str) -> Option<&NetClass> {
        self.nets
            .get(net)
            .and_then(|nd| self.net_classes.get(&nd.class))
    }

    pub fn has_current_rules(&self) -> bool {
        self.nets.values().any(|nd| nd.max_current_ma.is_some())
            || self
                .net_classes
                .values()
                .any(|nc| nc.max_current_ma.is_some())
    }

    pub fn has_voltage_rules(&self) -> bool {
        self.nets.values().any(|nd| nd.voltage_v.is_some())
            || self.net_classes.values().any(|nc| nc.voltage_v.is_some())
    }

    pub fn net_max_current_ma(&self, net: &str) -> Option<f64> {
        self.nets
            .get(net)
            .and_then(|nd| nd.max_current_ma)
            .or_else(|| {
                self.effective_net_class(net)
                    .and_then(|nc| nc.max_current_ma)
            })
    }

    pub fn net_max_temp_rise_c(&self, net: &str) -> f64 {
        self.nets
            .get(net)
            .and_then(|nd| nd.max_temp_rise_c)
            .or_else(|| {
                self.effective_net_class(net)
                    .and_then(|nc| nc.max_temp_rise_c)
            })
            .unwrap_or(DEFAULT_TEMP_RISE_C)
    }

    pub fn net_voltage_range_v(&self, net: &str) -> Option<(f64, f64)> {
        if let Some(nd) = self.nets.get(net)
            && let Some(hi) = nd.voltage_v
        {
            return Some((nd.min_voltage_v.unwrap_or(hi), hi));
        }
        if let Some(nc) = self.effective_net_class(net)
            && let Some(hi) = nc.voltage_v
        {
            return Some((nc.min_voltage_v.unwrap_or(hi), hi));
        }
        None
    }

    pub fn pair_voltage_diff_v(&self, net_a: &str, net_b: &str) -> Option<f64> {
        let ra = self.net_voltage_range_v(net_a);
        let rb = self.net_voltage_range_v(net_b);
        if ra.is_none() && rb.is_none() {
            return None;
        }
        let (a_lo, a_hi) = ra.unwrap_or((0.0, 0.0));
        let (b_lo, b_hi) = rb.unwrap_or((0.0, 0.0));
        Some((a_hi - b_lo).abs().max((b_hi - a_lo).abs()))
    }

    pub fn explicit_net_class_clearance(&self, net: &str) -> Option<Nm> {
        self.net_class(net).map(|nc| nc.clearance_nm)
    }

    pub fn non_default_net_class_clearance(&self, net: &str) -> Option<Nm> {
        let nd = self.nets.get(net)?;
        if nd.class == "Default" {
            return None;
        }
        self.net_classes.get(&nd.class).map(|nc| nc.clearance_nm)
    }

    pub fn net_clearance(&self, net: &str) -> Nm {
        self.explicit_net_class_clearance(net)
            .unwrap_or(self.rules.clearance_nm)
    }

    pub fn net_track_width(&self, net: &str) -> Nm {
        self.net_class(net)
            .map_or(self.rules.track_width_nm, |nc| nc.track_width_nm)
    }

    pub fn net_via_dims(&self, net: &str) -> (Nm, Nm) {
        let nc = self.net_class(net);
        let drill = nc.map_or(self.rules.via_drill_nm, |c| c.via_drill_nm);
        let dia = nc
            .map_or(self.rules.via_dia_nm, |c| c.via_dia_nm)
            .max(drill + 2 * self.rules.min_annular_ring_nm);
        (dia, drill)
    }

    pub fn has_custom_via_spans(&self) -> bool {
        !self.rules.via_spans.is_empty()
            || self.net_classes.values().any(|nc| nc.via_layers.is_some())
    }

    pub fn resolved_via_spans(&self, net: &str) -> Vec<ResolvedViaSpan> {
        self.resolved_via_spans_with(net, &self.copper_layer_names())
    }

    pub fn resolved_via_spans_with(&self, net: &str, cu_layers: &[String]) -> Vec<ResolvedViaSpan> {
        let (base_dia, base_drill) = self.net_via_dims(net);
        if cu_layers.len() < 2 {
            let l0 = cu_layers.first().cloned().unwrap_or_else(|| "F.Cu".into());
            return vec![ResolvedViaSpan {
                lo: 0,
                hi: 0,
                layers: (l0.clone(), l0),
                via_dia_nm: base_dia,
                via_drill_nm: base_drill,
                microvia: false,
            }];
        }
        let nc = self.net_class(net);
        let non_default_nc = nc.is_some_and(|c| c.name != "Default");
        let min_ring2 = self.rules.min_annular_ring_nm.saturating_mul(2);
        let resolve_pair = |a: &str, b: &str| -> Option<(usize, usize)> {
            let ia = cu_layers.iter().position(|l| l == a)?;
            let ib = cu_layers.iter().position(|l| l == b)?;
            (ia != ib).then_some((ia.min(ib), ia.max(ib)))
        };
        let make_span = |lo: usize, hi: usize, spec: Option<&ViaSpanSpec>| -> ResolvedViaSpan {
            let (drill, dia, microvia) = if let Some(s) = spec {
                let mut dr = s.via_drill_nm.unwrap_or(base_drill);
                let mut d = s.via_dia_nm.unwrap_or(base_dia);
                if !s.microvia && non_default_nc {
                    if s.via_drill_nm.is_some() {
                        dr = dr.max(base_drill);
                    }
                    if s.via_dia_nm.is_some() {
                        d = d.max(base_dia);
                    }
                }
                (dr, d.max(dr.saturating_add(min_ring2)), s.microvia)
            } else {
                (base_drill, base_dia, false)
            };
            ResolvedViaSpan {
                lo,
                hi,
                layers: (cu_layers[lo].clone(), cu_layers[hi].clone()),
                via_dia_nm: dia,
                via_drill_nm: drill,
                microvia,
            }
        };
        let nc_bounds = nc
            .and_then(|c| c.via_layers.as_ref())
            .and_then(|(a, b)| resolve_pair(a, b));
        if !self.rules.via_spans.is_empty() {
            let mut spans: Vec<ResolvedViaSpan> = self
                .rules
                .via_spans
                .iter()
                .filter_map(|s| {
                    let (lo, hi) = resolve_pair(&s.layers.0, &s.layers.1)?;
                    if let Some((nlo, nhi)) = nc_bounds
                        && (lo < nlo || hi > nhi)
                    {
                        return None;
                    }
                    Some(make_span(lo, hi, Some(s)))
                })
                .collect();
            if !spans.is_empty() {
                spans.sort_by_key(|s| (s.hi - s.lo, !s.microvia, s.via_dia_nm, s.lo, s.hi));
                return spans;
            }
        }
        if let Some((lo, hi)) = nc_bounds {
            let matched = self
                .rules
                .via_spans
                .iter()
                .find(|s| resolve_pair(&s.layers.0, &s.layers.1) == Some((lo, hi)));
            return vec![make_span(lo, hi, matched)];
        }
        vec![make_span(0, cu_layers.len() - 1, None)]
    }

    pub fn select_via_span_chain(
        &self,
        net: &str,
        lo: usize,
        hi: usize,
    ) -> Option<Vec<ResolvedViaSpan>> {
        self.select_via_span_chain_with(net, &self.copper_layer_names(), lo, hi)
    }

    pub fn select_via_span_chain_with(
        &self,
        net: &str,
        cu_layers: &[String],
        lo: usize,
        hi: usize,
    ) -> Option<Vec<ResolvedViaSpan>> {
        let (lo, hi) = (lo.min(hi), lo.max(hi));
        if lo == hi {
            return None;
        }
        let spans = self.resolved_via_spans_with(net, cu_layers);
        if let Some(single) = spans.iter().find(|s| s.lo <= lo && hi <= s.hi) {
            return Some(vec![single.clone()]);
        }
        let mut queue: VecDeque<(usize, Vec<usize>)> = VecDeque::new();
        let mut visited: HashSet<usize> = HashSet::new();
        for (idx, s) in spans.iter().enumerate() {
            if s.lo <= lo && s.hi > lo && visited.insert(s.hi) {
                queue.push_back((s.hi, vec![idx]));
            }
        }
        while let Some((cur_hi, path)) = queue.pop_front() {
            for (idx, s) in spans.iter().enumerate() {
                if s.lo == cur_hi && s.hi > cur_hi && visited.insert(s.hi) {
                    let mut next_path = path.clone();
                    next_path.push(idx);
                    if s.hi >= hi {
                        return Some(next_path.into_iter().map(|i| spans[i].clone()).collect());
                    }
                    queue.push_back((s.hi, next_path));
                }
            }
        }
        None
    }

    pub fn pair_clearance(&self, net_a: &str, net_b: &str, rule_override: Option<Nm>) -> Nm {
        if let Some(ov) = rule_override {
            let ca = self.non_default_net_class_clearance(net_a).unwrap_or(ov);
            let cb = self.non_default_net_class_clearance(net_b).unwrap_or(ov);
            ov.max(ca).max(cb)
        } else {
            let base = self.rules.clearance_nm;
            let ca = self.explicit_net_class_clearance(net_a).unwrap_or(base);
            let cb = self.explicit_net_class_clearance(net_b).unwrap_or(base);
            base.max(ca).max(cb)
        }
    }

    pub fn pour_pair_clearance(
        &self,
        pour_net: &str,
        pour_clr_override: Option<Nm>,
        other_net: &str,
    ) -> Nm {
        let base = pour_clr_override.unwrap_or_else(|| self.net_clearance(pour_net));
        if pour_clr_override.is_some() {
            self.non_default_net_class_clearance(other_net)
                .map_or(base, |c| base.max(c))
        } else {
            base.max(self.net_clearance(other_net))
        }
    }

    pub fn diff_pair_width_nm(&self, rule: &DiffPairRule) -> Nm {
        rule.width_nm
            .filter(|&v| v > 0)
            .or_else(|| {
                self.net_class(&rule.pos_net)
                    .and_then(|c| c.diff_pair_width_nm.filter(|&v| v > 0))
            })
            .or_else(|| {
                self.net_class(&rule.neg_net)
                    .and_then(|c| c.diff_pair_width_nm.filter(|&v| v > 0))
            })
            .unwrap_or_else(|| self.net_track_width(&rule.pos_net))
    }

    pub fn diff_pair_gap_nm(&self, rule: &DiffPairRule) -> Nm {
        rule.gap_nm
            .filter(|&v| v > 0)
            .or_else(|| {
                self.net_class(&rule.pos_net)
                    .and_then(|c| c.diff_pair_gap_nm.filter(|&v| v > 0))
            })
            .or_else(|| {
                self.net_class(&rule.neg_net)
                    .and_then(|c| c.diff_pair_gap_nm.filter(|&v| v > 0))
            })
            .unwrap_or_else(|| self.pair_clearance(&rule.pos_net, &rule.neg_net, None))
    }

    pub fn diff_pair_for_nets(&self, net_a: &str, net_b: &str) -> Option<&DiffPairRule> {
        if net_a.is_empty() || net_b.is_empty() || net_a == net_b {
            return None;
        }
        self.constraints.diff_pairs.iter().find(|r| {
            (r.pos_net == net_a && r.neg_net == net_b) || (r.pos_net == net_b && r.neg_net == net_a)
        })
    }

    pub fn diff_pair_for_net(&self, net: &str) -> Option<&DiffPairRule> {
        if net.is_empty() {
            return None;
        }
        self.constraints
            .diff_pairs
            .iter()
            .find(|r| r.pos_net == net || r.neg_net == net)
    }

    pub(crate) fn net_in_filter(&self, net: &str, filter: &HashSet<String>) -> bool {
        let class_name = self.nets.get(net).map_or("Default", |d| d.class.as_str());
        filter.contains(net) || filter.contains(class_name)
    }

    pub(crate) fn is_net_ignored(&self, net: &str, ignored: &HashSet<String>) -> bool {
        if net.is_empty() {
            return false;
        }
        let nd = self.nets.get(net);
        let class_name = nd.map_or("Default", |d| d.class.as_str());
        ignored.contains(net) || ignored.contains(class_name) || nd.is_some_and(|d| d.ignore_route)
    }

    pub fn all_net_names(&self) -> Vec<String> {
        let mut names: BTreeSet<&str> = BTreeSet::new();
        let iter = self
            .nets
            .keys()
            .map(String::as_str)
            .chain(
                self.placements
                    .iter()
                    .flat_map(|pl| pl.pin_nets.values().map(String::as_str)),
            )
            .chain(self.tracks.iter().map(|t| t.net.as_str()))
            .chain(self.vias.iter().map(|v| v.net.as_str()))
            .chain(self.pours.iter().map(|p| p.net.as_str()))
            .chain(self.filled_pours.iter().map(|fp| fp.net.as_str()))
            .chain(self.filled_teardrops.iter().map(|t| t.net.as_str()));
        for name in iter {
            if !name.is_empty() {
                names.insert(name);
            }
        }
        names.into_iter().map(str::to_string).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn via_is_through_hole_and_all_net_names_edge_cases() {
        let one_layer = vec![LayerDef {
            name: "F.Cu".into(),
            kind: LayerKind::Signal,
            side: Some(Side::Top),
            thickness_nm: None,
        }];
        let one_cu = vec!["F.Cu".to_string()];
        let blind = Via {
            net: "GND".into(),
            pos: Pt::new(0, 0),
            diameter: 400_000,
            drill: 200_000,
            layers: ("F.Cu".into(), "In1.Cu".into()),
            locked: false,
            tented: true,
        };
        assert!(blind.is_through_hole(&one_cu, &one_layer));

        let four_layers: Vec<LayerDef> = ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"]
            .into_iter()
            .map(|n| LayerDef {
                name: n.into(),
                kind: LayerKind::Signal,
                side: None,
                thickness_nm: None,
            })
            .collect();
        let four_cu: Vec<String> = four_layers.iter().map(|l| l.name.clone()).collect();
        assert!(!blind.is_through_hole(&four_cu, &four_layers));

        let reversed_tht = Via {
            layers: ("B.Cu".into(), "F.Cu".into()),
            ..blind.clone()
        };
        assert!(reversed_tht.is_through_hole(&four_cu, &four_layers));

        let wildcard = Via {
            layers: ("*.Cu".into(), "In1.Cu".into()),
            ..blind.clone()
        };
        assert!(wildcard.is_through_hole(&four_cu, &four_layers));

        let reversed_blind = Via {
            layers: ("In2.Cu".into(), "F.Cu".into()),
            ..blind
        };
        assert!(!reversed_blind.is_through_hole(&four_cu, &four_layers));

        let mut board: BoardIr = serde_json::from_str(
            r#"{"name":"t","outline":[],"layers":[],"footprints":{},"placements":[]}"#,
        )
        .unwrap();
        board.nets.insert(
            "VCC".into(),
            NetDef {
                name: "VCC".into(),
                ..Default::default()
            },
        );
        board.placements.push(Placement {
            refdes: "U1".into(),
            pin_nets: [("1".into(), "GND".into()), ("2".into(), String::new())]
                .into_iter()
                .collect(),
            ..Default::default()
        });
        board.tracks.push(Track {
            net: "SIG_B".into(),
            layer: "F.Cu".into(),
            a: Pt::new(0, 0),
            b: Pt::new(100, 0),
            width: 100,
            locked: false,
        });
        board.vias.push(reversed_tht);
        board.pours.push(PourSpec {
            net: "SIG_A".into(),
            layer: "F.Cu".into(),
            ..Default::default()
        });
        board.filled_pours.push(FilledPour {
            net: "SIG_A".into(),
            layer: "F.Cu".into(),
            priority: 0,
            polys: Vec::new(),
        });
        assert_eq!(board.all_net_names(), vec!["GND", "SIG_A", "SIG_B", "VCC"]);
    }
}
