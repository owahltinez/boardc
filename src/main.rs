use std::collections::{BTreeMap, HashSet};
use std::fs;
use std::path::{Path, PathBuf};
use std::process;

use clap::{Args, Parser, Subcommand, ValueEnum};
use serde::{Deserialize, Serialize};

use boardc::drc::{Severity, check_board_drc};
use boardc::erc::check_board_erc;
use boardc::fab::{AssemblyPreset, FabOptions, export_fab};
use boardc::impedance::{ImpedanceResult, effective_rule_refs, resolve_layer_geometry};
use boardc::ir::{
    AutoRefdes, BoardIr, BoardSpec, Constraints, FootprintSpec, LayerDef, LayerKind, MaxLengthRule,
    Nm, Placement, PourSpec, Pt, Side, ViaStitchMode, ViaStitchSpec, load_spec_file, mm, nm_to_mm,
    render_spec_toml, save_board_json,
};
use boardc::kicad_export::export_kicad_pcb;
use boardc::kicad_io::{KicadImportOptions, import_kicad_project};
use boardc::panel::{PanelConfig, PanelMode, RailSides, panelize_board};
use boardc::pipeline::{BuildOptions, compile_board};
use boardc::place::{
    PlaceOptions, PlaceReport, PowerViaOptions, PowerViaReport, legalize_placement,
    solve_power_vias,
};
use boardc::preflight::run_preflight;
use boardc::route::{RouteOptions, route_board_ir};
use boardc::schematic::render_schematic_svg;
use boardc::step::{MAX_HEIGHT_NM, StepOptions, export_board_step};
use boardc::stitch::{ViaStitchReport, stitch_vias_with_options};
use boardc::svg::{SvgOptions, SvgView, render_board_svg, write_board_svgs};
use boardc::teardrops::{TeardropReport, generate_teardrops_with_options};
use boardc::tune::{TuneOptions, tune_match_groups, validate_tune_targets};
use boardc::verify::{VerifyReport, verify_fab_outputs};
use boardc::zones::fill_zones;

#[derive(Parser)]
#[command(name = "boardc", version, about = "Headless native Rust PCB compiler")]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Clone, Copy, ValueEnum)]
enum SpecFormat {
    Json,
    Toml,
}

impl SpecFormat {
    fn render(self, spec: &BoardSpec) -> Result<String, String> {
        match self {
            Self::Json => serde_json::to_string_pretty(spec)
                .map_err(|e| format!("failed to serialize JSON spec: {e}")),
            Self::Toml => render_spec_toml(spec),
        }
    }
}

#[derive(Clone, Copy, ValueEnum)]
enum ViaStitchModeArg {
    Grid,
    Staggered,
    Perimeter,
}

impl From<ViaStitchModeArg> for ViaStitchMode {
    fn from(v: ViaStitchModeArg) -> Self {
        match v {
            ViaStitchModeArg::Grid => Self::Grid,
            ViaStitchModeArg::Staggered => Self::Staggered,
            ViaStitchModeArg::Perimeter => Self::Perimeter,
        }
    }
}

#[derive(Clone, Copy, ValueEnum)]
enum AutoRefdesArg {
    Rotate,
    Upright,
    Off,
}

impl From<AutoRefdesArg> for AutoRefdes {
    fn from(v: AutoRefdesArg) -> Self {
        match v {
            AutoRefdesArg::Rotate => Self::Rotate,
            AutoRefdesArg::Upright => Self::Upright,
            AutoRefdesArg::Off => Self::Off,
        }
    }
}

#[derive(Clone, Copy, ValueEnum)]
enum AssemblyPresetArg {
    Jlcpcb,
    Pcbway,
    Macrofab,
    Ipc,
}

impl From<AssemblyPresetArg> for AssemblyPreset {
    fn from(v: AssemblyPresetArg) -> Self {
        match v {
            AssemblyPresetArg::Jlcpcb => Self::Jlcpcb,
            AssemblyPresetArg::Pcbway => Self::Pcbway,
            AssemblyPresetArg::Macrofab => Self::Macrofab,
            AssemblyPresetArg::Ipc => Self::Ipc,
        }
    }
}

#[derive(Clone, Copy, ValueEnum)]
enum PanelModeArg {
    Vscore,
    Tabs,
}

impl From<PanelModeArg> for PanelMode {
    fn from(v: PanelModeArg) -> Self {
        match v {
            PanelModeArg::Vscore => Self::VScore,
            PanelModeArg::Tabs => Self::Tabs,
        }
    }
}

#[derive(Clone, Copy, ValueEnum)]
enum RailSidesArg {
    TopBottom,
    LeftRight,
    All,
    None,
}

impl From<RailSidesArg> for RailSides {
    fn from(v: RailSidesArg) -> Self {
        match v {
            RailSidesArg::TopBottom => Self::TopBottom,
            RailSidesArg::LeftRight => Self::LeftRight,
            RailSidesArg::All => Self::All,
            RailSidesArg::None => Self::None,
        }
    }
}

#[derive(Args)]
struct PanelArgs {
    input: PathBuf,
    #[arg(short, long)]
    out: Option<PathBuf>,
    #[arg(long, default_value_t = 2)]
    rows: usize,
    #[arg(long, default_value_t = 2)]
    cols: usize,
    #[arg(long, value_enum, default_value_t = PanelModeArg::Vscore)]
    mode: PanelModeArg,
    #[arg(long, allow_negative_numbers = true)]
    spacing_mm: Option<f64>,
    #[arg(long, default_value_t = 5.0)]
    rail_mm: f64,
    #[arg(long, value_enum, default_value_t = RailSidesArg::TopBottom)]
    rail_sides: RailSidesArg,
    #[arg(long, default_value_t = 4.0)]
    tab_width_mm: f64,
    #[arg(long, default_value_t = 2)]
    tabs_per_edge: usize,
    #[arg(long, default_value_t = 0.5)]
    mouse_bite_drill_mm: f64,
    #[arg(long, default_value_t = 0.8)]
    mouse_bite_pitch_mm: f64,
    #[arg(long, default_value_t = 2.0)]
    tooling_hole_mm: f64,
    #[arg(long)]
    no_tooling_holes: bool,
    #[arg(long)]
    no_fiducials: bool,
    #[arg(long)]
    json: bool,
}

#[derive(Args)]
struct RouteArgs {
    #[arg(long, value_delimiter = ',')]
    ignore: Vec<String>,
    #[arg(long, value_delimiter = ',')]
    reroute_nets: Vec<String>,
    #[arg(long)]
    reroute_pad_mm: Option<f64>,
    #[arg(long, default_value_t = 20)]
    max_passes: usize,
    #[arg(long, default_value_t = 4)]
    multi_start: usize,
    #[arg(long, default_value_t = 1)]
    threads: usize,
    #[arg(long)]
    timeout: Option<u64>,
    #[arg(long, num_args = 0..=1, default_missing_value = "true")]
    via_at_smd: Option<bool>,
    /// Skip automatic trombone length-matching for constraints.match_groups and constraints.diff_pairs.
    #[arg(long)]
    no_tune: bool,
}

impl RouteArgs {
    fn into_options(self) -> RouteOptions {
        let reroute_set = to_net_set(self.reroute_nets);
        RouteOptions {
            max_passes: self.max_passes,
            multi_start: self.multi_start,
            threads: self.threads,
            timeout_secs: self.timeout,
            optimize: true,
            via_at_smd: self.via_at_smd,
            ignored_nets: to_net_set(self.ignore),
            reroute_nets: (!reroute_set.is_empty()).then_some(reroute_set),
            reroute_pad_mm: self.reroute_pad_mm,
            resume: false,
            tune_match_groups: !self.no_tune,
        }
    }
}

const EMBEDDED_SKILL: &str = include_str!("../SKILL.md");

#[derive(Subcommand)]
enum SkillAction {
    /// Install the embedded agent skill into ~/.agents/skills/boardc/SKILL.md (or --to <DIR>).
    Install {
        #[arg(long)]
        to: Option<PathBuf>,
    },
    /// Remove the installed agent skill from ~/.agents/skills/boardc (or --to <DIR>).
    Uninstall {
        #[arg(long)]
        to: Option<PathBuf>,
    },
    /// Print the embedded SKILL.md to stdout.
    Show,
}

#[derive(Subcommand)]
enum Command {
    /// Run full compilation pipeline (place -> power-via -> preflight -> route -> zones -> drc).
    Build {
        input: PathBuf,
        #[arg(long = "out-dir", short = 'o', visible_alias = "out")]
        out_dir: Option<PathBuf>,
        #[arg(long = "cache-dir", default_value = ".boardc-cache")]
        cache_dir: PathBuf,
        #[arg(long)]
        no_cache: bool,
        #[arg(long)]
        fail_on_preflight: bool,
        /// Bounded post-route hotspot auto-repair passes before final zone fill and length tuning.
        #[arg(long, default_value_t = 0)]
        repair_passes: usize,
        /// Run global wirelength-driven floorplanning over all unlocked placements.
        #[arg(long)]
        floorplan: bool,
        #[command(flatten)]
        route: RouteArgs,
        #[arg(long)]
        json: bool,
    },
    /// Run sub-second pre-routing feasibility gate.
    Preflight {
        input: PathBuf,
        #[arg(long, value_delimiter = ',')]
        ignore: Vec<String>,
        #[arg(long)]
        json: bool,
    },
    /// Run global floorplanner, deterministic placement legalizer, and power-via solver.
    Place {
        input: PathBuf,
        #[arg(short, long)]
        out: Option<PathBuf>,
        #[arg(long)]
        power_vias: bool,
        /// Run global wirelength-driven floorplanning over all unlocked placements.
        #[arg(long)]
        floorplan: bool,
        /// Iteration budget factor for global floorplanner simulated annealing.
        #[arg(long, default_value_t = boardc::place::DEFAULT_FLOORPLAN_ITERS)]
        floorplan_iters: usize,
        /// Deterministic seed for global floorplanner simulated annealing.
        #[arg(long, default_value_t = boardc::place::DEFAULT_FLOORPLAN_SEED)]
        floorplan_seed: u64,
        #[arg(long)]
        json: bool,
    },
    /// Route board in-memory using viahop.
    Route {
        input: PathBuf,
        #[arg(short, long)]
        out: Option<PathBuf>,
        #[command(flatten)]
        route: RouteArgs,
        #[arg(long)]
        json: bool,
    },
    /// Insert DRC-clean trombone meanders for constraints.match_groups and constraints.diff_pairs.
    Tune {
        input: PathBuf,
        #[arg(short, long)]
        out: Option<PathBuf>,
        #[arg(long, value_delimiter = ',')]
        only: Vec<String>,
        #[arg(long, value_delimiter = ',')]
        ignore: Vec<String>,
        #[arg(long)]
        json: bool,
    },
    /// Fill copper zones and analyze islands/chokes/necks.
    Zones {
        input: PathBuf,
        #[arg(short, long)]
        out: Option<PathBuf>,
        #[arg(long)]
        report: Option<PathBuf>,
    },
    /// Add same-net via stitching or board-perimeter ground via fencing.
    Stitch(StitchArgs),
    /// Generate DRC-clean copper teardrops at track-to-pad and track-to-via junctions.
    Teardrops(TeardropsArgs),
    /// Run electrical rules check (single-pin nets, driver conflicts, undriven/unconnected pins).
    Erc {
        input: PathBuf,
        #[arg(long)]
        json: bool,
    },
    /// Run continuous DRC engine and spatial hotspot clusterer.
    Drc {
        input: PathBuf,
        #[arg(long)]
        json: bool,
    },
    /// Compute controlled impedance and solve trace widths from board stackup.
    Impedance(ImpedanceArgs),
    /// Export RS-274X Gerbers, Gerber job file, Excellon drills, BOM, CPL, and optional drawings.
    Fab {
        input: PathBuf,
        #[arg(short, long)]
        out: PathBuf,
        /// Clip silkscreen against solder mask openings (enabled by default).
        #[arg(long, conflicts_with = "no_clip_silk")]
        subtract_soldermask: bool,
        #[arg(long)]
        no_clip_silk: bool,
        /// Suppress auto-generated component refdes text and pin-1 dots on silkscreen.
        #[arg(long, conflicts_with = "auto_refdes")]
        no_auto_refdes: bool,
        /// Auto-generated refdes silkscreen mode (rotate, upright, off).
        #[arg(long, value_enum)]
        auto_refdes: Option<AutoRefdesArg>,
        /// Stroke width in nanometers for auto-generated refdes silkscreen text (>= 10000).
        #[arg(long, allow_negative_numbers = true)]
        refdes_stroke_nm: Option<Nm>,
        /// Emit top (and mirrored bottom for 2-sided boards) assembly drawing SVGs.
        #[arg(long)]
        assembly: bool,
        /// Emit drill map SVG with per-tool symbols and legend.
        #[arg(long)]
        drill_map: bool,
        /// Emit text drill report (<name>-drl.rpt).
        #[arg(long)]
        drill_report: bool,
        /// Emit 3D STEP AP214 assembly (<name>.step).
        #[arg(long)]
        step: bool,
        /// Bundle Gerbers, drills, Gerber job, and optional IPC-D-356A into <name>-gerbers.zip.
        #[arg(long)]
        zip: bool,
        /// Emit IPC-D-356A bare-board test netlist (<name>.ipc).
        #[arg(long)]
        ipc356: bool,
        /// Emit IPC-2581B XML manufacturing package (<name>-ipc2581.xml).
        #[arg(long)]
        ipc2581: bool,
        /// BOM CSV column preset (jlcpcb, pcbway, macrofab, ipc).
        #[arg(long, value_enum)]
        bom_format: Option<AssemblyPresetArg>,
        /// CPL CSV column preset (jlcpcb, pcbway, macrofab, ipc).
        #[arg(long, value_enum)]
        cpl_format: Option<AssemblyPresetArg>,
        /// Apply default footprint rotation offsets for the active CPL preset (e.g. +270 deg for JLCPCB SOT-23-3 -BR; verify per LCSC part).
        #[arg(long, conflicts_with = "no_cpl_preset_offsets")]
        cpl_preset_offsets: bool,
        /// Disable preset-specific CPL footprint rotation offsets even if enabled in [fab].
        #[arg(long)]
        no_cpl_preset_offsets: bool,
        /// Verify emitted CPL poses against LCSC assembly-library 0-deg pad coordinates JSON.
        #[arg(long, value_name = "FOOTPRINTS_JSON")]
        cpl_check: Option<PathBuf>,
        #[arg(long)]
        json: bool,
    },
    /// Tile a board into a V-score or mouse-bite tab-routed manufacturing panel.
    Panel(PanelArgs),
    /// Export 3D mechanical STEP AP214 (ISO 10303-21) model of the PCB and populated components.
    Step {
        input: PathBuf,
        #[arg(short, long)]
        out: PathBuf,
        /// Exclude plated and non-plated pad drill holes from the PCB solid.
        #[arg(long)]
        no_drills: bool,
        /// Include through-hole via barrels as drill holes in the PCB solid.
        #[arg(long)]
        vias: bool,
        /// Include DNP placements in the 3D STEP assembly.
        #[arg(long)]
        include_dnp: bool,
        /// Fallback component height in millimeters for parts without height_nm.
        #[arg(long, allow_negative_numbers = true)]
        default_height_mm: Option<f64>,
        #[arg(long)]
        json: bool,
    },
    /// Render 2D SVG layer, assembly, drill map, schematic, and DRC hotspot views.
    Svg {
        input: PathBuf,
        #[arg(short, long)]
        out: PathBuf,
        #[arg(long)]
        layer: Option<String>,
        /// View mode: top, bottom, assembly-top, assembly-bottom, drill-map, or schematic.
        #[arg(long, conflicts_with = "layer")]
        view: Option<String>,
        #[arg(long)]
        no_hotspots: bool,
    },
    /// Export a logical visual schematic SVG with subcircuit grouping and net flags.
    Schematic {
        input: PathBuf,
        #[arg(short, long)]
        out: PathBuf,
    },
    /// Independently verify generated Gerbers, Excellon drills, and copper connectivity.
    Verify {
        input: PathBuf,
        #[arg(long)]
        fab_dir: PathBuf,
        #[arg(long)]
        json: bool,
    },
    /// Import a KiCad project directory or files (.kicad_pcb, .kicad_pro, .net, .pretty/.kicad_mod) into a standalone BoardSpec.
    ImportKicad(ImportKicadArgs),
    /// Export a BoardSpec or BoardIr into KiCad .kicad_pcb (and sibling .kicad_pro).
    ExportKicad {
        input: PathBuf,
        #[arg(short, long)]
        out: PathBuf,
        #[arg(long)]
        no_pro: bool,
    },
    /// Emit a starter BoardSpec or validate/dump an existing spec to BoardIr JSON.
    DumpSpec {
        #[arg(short, long)]
        input: Option<PathBuf>,
        #[arg(short, long, value_enum, default_value_t = SpecFormat::Toml)]
        format: SpecFormat,
        #[arg(short, long)]
        out: Option<PathBuf>,
    },
    /// Install, remove, or display the embedded agent skill (SKILL.md).
    Skill {
        #[command(subcommand)]
        action: SkillAction,
    },
}

fn sample_spec() -> BoardSpec {
    let footprints = BTreeMap::from([
        (
            "C_0402".into(),
            FootprintSpec::Chip2Pin {
                package: "0402".into(),
                height_nm: None,
                cpl_offset_nm: None,
                via_at_smd: None,
                pin_types: BTreeMap::new(),
                pin_names: BTreeMap::new(),
            },
        ),
        (
            "U_QFN16".into(),
            FootprintSpec::Qfn {
                pins_per_side: 4,
                pitch_nm: mm(0.5),
                body_nm: mm(3.0),
                ep_nm: mm(1.6),
                ep_paste_grid: None,
                ep_paste_ratio: None,
                height_nm: None,
                cpl_offset_nm: None,
                via_at_smd: None,
                pin_types: BTreeMap::new(),
                pin_names: BTreeMap::new(),
            },
        ),
    ]);
    BoardSpec {
        name: "example".into(),
        size_nm: Some([mm(30.0), mm(20.0)]),
        layers: vec![
            LayerDef {
                name: "F.Cu".into(),
                kind: LayerKind::Signal,
                side: Some(Side::Top),
                thickness_nm: None,
            },
            LayerDef {
                name: "B.Cu".into(),
                kind: LayerKind::Plane,
                side: Some(Side::Bottom),
                thickness_nm: None,
            },
        ],
        footprints,
        placements: vec![
            Placement {
                refdes: "U1".into(),
                footprint: "U_QFN16".into(),
                value: "IC".into(),
                pos: Pt::new(mm(15.0), mm(10.0)),
                pin_nets: BTreeMap::from([("1".into(), "VCC".into()), ("EP".into(), "GND".into())]),
                ..Default::default()
            },
            Placement {
                refdes: "C1".into(),
                footprint: "C_0402".into(),
                value: "100nF".into(),
                pos: Pt::new(mm(10.0), mm(10.0)),
                rot_deg: 90.0,
                pin_nets: BTreeMap::from([("1".into(), "VCC".into()), ("2".into(), "GND".into())]),
                ..Default::default()
            },
        ],
        pours: vec![PourSpec {
            name: "GND_BOT".into(),
            net: "GND".into(),
            layer: "B.Cu".into(),
            outline: vec![
                Pt::new(0, 0),
                Pt::new(mm(30.0), 0),
                Pt::new(mm(30.0), mm(20.0)),
                Pt::new(0, mm(20.0)),
            ],
            ..Default::default()
        }],
        constraints: Constraints {
            max_lengths: vec![MaxLengthRule {
                nets: vec!["VCC".into()],
                max_nm: mm(25.0),
            }],
            ..Default::default()
        },
        ..Default::default()
    }
}

fn dir_has_kicad_project(dir: &Path) -> bool {
    let Ok(entries) = fs::read_dir(dir) else {
        return false;
    };
    entries.flatten().any(|e| {
        let p = e.path();
        p.is_file()
            && p.extension().and_then(|s| s.to_str()).is_some_and(|ext| {
                ext.eq_ignore_ascii_case("kicad_pcb")
                    || ext.eq_ignore_ascii_case("kicad_pro")
                    || ext.eq_ignore_ascii_case("net")
                    || ext.eq_ignore_ascii_case("kicad_net")
            })
    })
}

fn reject_kicad_input(path: &Path) -> Result<Option<String>, String> {
    if path.is_dir() {
        if dir_has_kicad_project(path) {
            return Err(format!(
                "KiCad project directory '{}' is not accepted directly; run 'boardc import-kicad {} -o board.toml' first",
                path.display(),
                path.display()
            ));
        }
        return Err(format!(
            "'{}' is a directory; expected a BoardSpec (.toml/.json) or BoardIr JSON file",
            path.display()
        ));
    }
    let ext = path
        .extension()
        .and_then(|s| s.to_str())
        .map(str::to_ascii_lowercase);
    match ext.as_deref() {
        Some("kicad_mod") => Err(format!(
            "KiCad footprint file '{}' cannot be compiled directly; pass it via 'boardc import-kicad <PROJECT> --footprint-lib {} -o board.toml'",
            path.display(),
            path.display()
        )),
        Some("kicad_pcb" | "kicad_pro" | "net" | "kicad_net") => Err(format!(
            "KiCad input '{}' is not accepted directly; run 'boardc import-kicad {} -o board.toml' first",
            path.display(),
            path.display()
        )),
        _ => Ok(ext),
    }
}

fn load_spec_as_ir(path: &Path) -> Result<BoardIr, String> {
    reject_kicad_input(path)?;
    let spec = load_spec_file(path)?;
    BoardIr::from_spec(&spec)
}

#[derive(Default, Deserialize)]
struct JsonBoardProbe {
    size_nm: Option<serde::de::IgnoredAny>,
    subcircuits: Option<serde::de::IgnoredAny>,
    instances: Option<serde::de::IgnoredAny>,
    footprints: Option<serde_json::Value>,
    filled_pours: Option<serde::de::IgnoredAny>,
    filled_teardrops: Option<serde::de::IgnoredAny>,
}

fn validate_loaded_ir(mut ir: BoardIr, path: &Path) -> Result<BoardIr, String> {
    boardc::spec::validate_board_ir_pins(&ir, path)?;
    for (key, nd) in &mut ir.nets {
        if nd.name.trim().is_empty() {
            nd.name = key.clone();
        }
    }
    Ok(ir)
}

fn write_text_file(path: &Path, content: &str) -> Result<(), String> {
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent)
            .map_err(|e| format!("failed to create dir '{}': {e}", parent.display()))?;
    }
    fs::write(path, content).map_err(|e| format!("failed to write '{}': {e}", path.display()))
}

fn load_board_input(path: &Path) -> Result<BoardIr, String> {
    let ext = reject_kicad_input(path)?;
    if ext.as_deref() == Some("toml") {
        return BoardIr::from_spec(&load_spec_file(path)?);
    }

    let text = fs::read_to_string(path)
        .map_err(|e| format!("failed to read '{}': {e}", path.display()))?;
    if let Ok(probe) = serde_json::from_str::<JsonBoardProbe>(&text) {
        let has_fp_kind = probe
            .footprints
            .as_ref()
            .and_then(|v| v.as_object())
            .is_some_and(|fps| {
                fps.values()
                    .any(|fp| fp.as_object().is_some_and(|obj| obj.contains_key("kind")))
            });
        let is_spec = probe.size_nm.is_some()
            || probe.subcircuits.is_some()
            || probe.instances.is_some()
            || has_fp_kind;
        if is_spec {
            let spec: BoardSpec = serde_json::from_str(&text)
                .map_err(|e| format!("failed to parse JSON spec '{}': {e}", path.display()))?;
            return BoardIr::from_spec(&spec);
        }
        if probe.filled_pours.is_some() || probe.filled_teardrops.is_some() {
            let ir: BoardIr = serde_json::from_str(&text)
                .map_err(|e| format!("failed to parse board IR '{}': {e}", path.display()))?;
            return validate_loaded_ir(ir, path);
        }
        match serde_json::from_str::<BoardSpec>(&text) {
            Ok(spec) => return BoardIr::from_spec(&spec),
            Err(spec_err) => {
                if let Ok(ir) = serde_json::from_str::<BoardIr>(&text) {
                    return validate_loaded_ir(ir, path);
                }
                return Err(format!(
                    "failed to parse JSON spec '{}': {spec_err}",
                    path.display()
                ));
            }
        }
    }

    let spec: BoardSpec = toml::from_str(&text)
        .map_err(|e| format!("failed to parse spec '{}': {e}", path.display()))?;
    BoardIr::from_spec(&spec)
}

fn to_net_set(items: Vec<String>) -> HashSet<String> {
    items
        .into_iter()
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .collect()
}

fn print_json<T: Serialize>(value: &T, label: &str) -> Result<(), String> {
    let text = serde_json::to_string_pretty(value)
        .map_err(|e| format!("failed to serialize {label}: {e}"))?;
    println!("{text}");
    Ok(())
}

fn run(cli: Cli) -> Result<(), String> {
    match cli.command {
        Command::DumpSpec { input, format, out } => {
            let text = if let Some(path) = input {
                let ir = load_spec_as_ir(&path)?;
                serde_json::to_string_pretty(&ir)
                    .map_err(|e| format!("failed to serialize BoardIr: {e}"))?
            } else {
                format.render(&sample_spec())?
            };
            if let Some(out_path) = out {
                write_text_file(&out_path, &text)
            } else {
                println!("{text}");
                Ok(())
            }
        }
        Command::Build {
            input,
            out_dir,
            cache_dir,
            no_cache,
            fail_on_preflight,
            repair_passes,
            floorplan,
            route,
            json,
        } => {
            let ir = load_board_input(&input)?;
            let place = PlaceOptions {
                floorplan,
                ..Default::default()
            };
            let cfg = BuildOptions {
                out_dir,
                cache_dir,
                use_cache: !no_cache,
                fail_on_preflight,
                repair_passes,
                place,
                route: route.into_options(),
                ..Default::default()
            };
            let report = compile_board(ir, &cfg)?;
            if json {
                print_json(&report, "BuildReport")?;
            } else {
                let hits = report.stages.iter().filter(|s| s.cache_hit).count();
                let erc_errs = report
                    .preflight
                    .erc_violations
                    .iter()
                    .filter(|v| v.severity == Severity::Error)
                    .count();
                let mut extras = String::new();
                if let Some(ref st) = report.stitch {
                    extras.push_str(&format!(", {} stitch vias", st.total_vias_added));
                }
                if let Some(ref td) = report.teardrops {
                    extras.push_str(&format!(", {} teardrops", td.teardrops_added));
                }
                println!(
                    "Build {}: {}/{} nets routed ({} unconnected){extras}, {} chokes, {} ERC errors, {} DRC errors, {}/{} stages cached ({}ms)",
                    if report.ok { "OK" } else { "FAILED" },
                    report.route.routed_nets,
                    report.route.routable_nets,
                    report.route.unconnected_pairs,
                    report.zones.chokes.len(),
                    erc_errs,
                    report.drc.error_count,
                    hits,
                    report.stages.len(),
                    report.elapsed_ms,
                );
            }
            if !report.ok {
                return Err("build failed".into());
            }
            Ok(())
        }
        Command::Preflight {
            input,
            ignore,
            json,
        } => {
            let ir = load_board_input(&input)?;
            let summary = run_preflight(&ir, &to_net_set(ignore))?;
            if json {
                print_json(&summary, "PreflightSummary")?;
            } else {
                let erc_errs = summary
                    .erc_violations
                    .iter()
                    .filter(|v| v.severity == Severity::Error)
                    .count();
                let erc_warns = summary.erc_violations.len() - erc_errs;
                println!(
                    "Preflight {}: {}/{} routable nets, {} layout violations, {} zone chokes, {} sealed pads, {} blocked nets, {} fixed violations, {} ERC errors ({} warnings), grid={:.1}um ({}ms)",
                    if summary.ok { "PASSED" } else { "FAILED" },
                    summary.routable_nets,
                    summary.total_nets,
                    summary.layout_violations.len(),
                    summary.zone_chokes.len(),
                    summary.sealed_pads.len(),
                    summary.blocked_nets.len(),
                    summary.fixed_violations.len(),
                    erc_errs,
                    erc_warns,
                    summary.grid_step_um,
                    summary.elapsed_ms,
                );
            }
            if !summary.ok {
                return Err("preflight failed".into());
            }
            Ok(())
        }
        Command::Place {
            input,
            out,
            power_vias,
            floorplan,
            floorplan_iters,
            floorplan_seed,
            json,
        } => {
            let mut ir = load_board_input(&input)?;
            let place_cfg = PlaceOptions {
                floorplan,
                floorplan_iters,
                floorplan_seed,
                ..Default::default()
            };
            let place_report = legalize_placement(&mut ir, &place_cfg)?;
            let power_via_report = if power_vias {
                Some(solve_power_vias(&mut ir, &PowerViaOptions::default())?)
            } else {
                None
            };
            if let Some(out_path) = out {
                save_board_json(&ir, &out_path)?;
            }
            if json {
                #[derive(Serialize)]
                struct PlaceCliOutput {
                    placement: PlaceReport,
                    #[serde(skip_serializing_if = "Option::is_none")]
                    power_vias: Option<PowerViaReport>,
                }
                print_json(
                    &PlaceCliOutput {
                        placement: place_report,
                        power_vias: power_via_report,
                    },
                    "place report",
                )?;
            } else {
                let fp_info = if place_report.floorplanned_count > 0 {
                    format!(
                        ", {} floorplanned (HPWL {} -> {} nm)",
                        place_report.floorplanned_count,
                        place_report.initial_hpwl_nm.unwrap_or(0),
                        place_report.final_hpwl_nm.unwrap_or(0)
                    )
                } else {
                    String::new()
                };
                println!(
                    "Place {}: {}/{} fixed, {} moved, {} unresolvable{fp_info} ({}ms)",
                    if place_report.ok { "OK" } else { "FAILED" },
                    place_report.fixed_count,
                    place_report.total_placements,
                    place_report.moved_parts.len(),
                    place_report.unresolvable.len(),
                    place_report.elapsed_ms,
                );
                if let Some(pv) = power_via_report {
                    println!(
                        "PowerVias {}: {} thermal, {} plane ({} POFV), {} stubs, {} unresolved, {} chokes ({}ms)",
                        if pv.ok { "OK" } else { "FAILED" },
                        pv.thermal_vias_added,
                        pv.plane_vias_added,
                        pv.pofv_count,
                        pv.stubs_added,
                        pv.unresolved.len(),
                        pv.chokes_after,
                        pv.elapsed_ms,
                    );
                }
            }
            Ok(())
        }
        Command::Route {
            input,
            out,
            route,
            json,
        } => {
            let mut ir = load_board_input(&input)?;
            let summary = route_board_ir(&mut ir, &route.into_options())?;
            if let Some(out_path) = out {
                save_board_json(&ir, &out_path)?;
            }
            if json {
                print_json(&summary, "RouteSummary")?;
            } else {
                println!(
                    "Routed {}/{} nets ({} unconnected pairs), {} segs, {} vias, {:.2} mm wire, {} passes ({} starts), {} DRC issues, {} length issues, {}ms",
                    summary.routed_nets,
                    summary.routable_nets,
                    summary.unconnected_pairs,
                    summary.total_segments,
                    summary.total_vias,
                    summary.total_wirelength_um / 1000.0,
                    summary.passes_run,
                    summary.starts_run,
                    summary.drc_violations,
                    summary.length_violations,
                    summary.elapsed_ms,
                );
            }
            Ok(())
        }
        Command::Tune {
            input,
            out,
            only,
            ignore,
            json,
        } => {
            let mut ir = load_board_input(&input)?;
            let only_set = to_net_set(only);
            validate_tune_targets(&ir, &only_set)?;
            let report = tune_match_groups(
                &mut ir,
                &TuneOptions {
                    only_nets: (!only_set.is_empty()).then_some(only_set),
                    ignored_nets: to_net_set(ignore),
                },
            );
            if let Some(out_path) = out {
                save_board_json(&ir, &out_path)?;
            }
            if json {
                print_json(&report, "TuneReport")?;
            } else {
                println!(
                    "Tune {}: {} groups, {} nets tuned, {} meanders (+{} segs), {} unmet ({}ms)",
                    if report.ok { "OK" } else { "INCOMPLETE" },
                    report.groups.len(),
                    report.tuned_nets,
                    report.added_meanders,
                    report.added_segments,
                    report.unmet_nets.len(),
                    report.elapsed_ms,
                );
            }
            Ok(())
        }
        Command::Zones { input, out, report } => {
            let mut ir = load_board_input(&input)?;
            let zone_report = fill_zones(&mut ir);
            if let Some(report_path) = report {
                let rep_text = serde_json::to_string_pretty(&zone_report)
                    .map_err(|e| format!("failed to serialize ZoneReport: {e}"))?;
                fs::write(&report_path, rep_text)
                    .map_err(|e| format!("failed to write '{}': {e}", report_path.display()))?;
            }
            if let Some(out_path) = out {
                save_board_json(&ir, &out_path)?;
            } else {
                print_json(&ir, "BoardIr")?;
            }
            Ok(())
        }
        Command::Stitch(args) => run_stitch_cmd(args),
        Command::Teardrops(args) => run_teardrops_cmd(args),
        Command::Erc { input, json } => {
            let ir = load_board_input(&input)?;
            let report = check_board_erc(&ir);
            if json {
                print_json(&report, "ErcReport")?;
            } else {
                println!(
                    "ERC {}: {} errors, {} warnings ({} nets, {} typed pins)",
                    if report.passed { "PASSED" } else { "FAILED" },
                    report.error_count,
                    report.warning_count,
                    report.checked_nets,
                    report.typed_pins
                );
                for (i, v) in report.violations.iter().enumerate() {
                    let sev = match v.severity {
                        Severity::Error => "ERROR",
                        Severity::Warning => "WARN",
                    };
                    println!("  [{}] {sev} {:?}: {}", i + 1, v.kind, v.message);
                }
            }
            if !report.passed {
                return Err("ERC failed".into());
            }
            Ok(())
        }
        Command::Drc { input, json } => {
            let ir = load_board_input(&input)?;
            let report = check_board_drc(&ir);
            if json {
                print_json(&report, "DrcReport")?;
            } else {
                println!(
                    "DRC {}: {} errors, {} warnings, {} hotspots",
                    if report.passed { "PASSED" } else { "FAILED" },
                    report.error_count,
                    report.warning_count,
                    report.hotspots.len()
                );
                for (i, hs) in report.hotspots.iter().enumerate() {
                    println!(
                        "  hotspot {}: ({:.3}, {:.3}) mm r={:.3} mm count={} root={} | {}",
                        i + 1,
                        nm_to_mm(hs.centroid_nm.x),
                        nm_to_mm(hs.centroid_nm.y),
                        nm_to_mm(hs.radius_nm),
                        hs.violation_count,
                        hs.root_cause_item,
                        hs.action_hint
                    );
                }
            }
            if !report.passed {
                return Err("DRC failed".into());
            }
            Ok(())
        }
        Command::Impedance(args) => run_impedance_cmd(args),
        Command::Fab {
            input,
            out,
            subtract_soldermask: _,
            no_clip_silk,
            no_auto_refdes,
            auto_refdes,
            refdes_stroke_nm,
            assembly,
            drill_map,
            drill_report,
            step,
            zip,
            ipc356,
            ipc2581,
            bom_format,
            cpl_format,
            cpl_preset_offsets,
            no_cpl_preset_offsets,
            cpl_check,
            json,
        } => {
            let ir = load_board_input(&input)?;
            let resolved_auto_refdes = if no_auto_refdes {
                Some(AutoRefdes::Off)
            } else {
                auto_refdes.map(Into::into)
            };
            let resolved_cpl_preset_offsets = if cpl_preset_offsets {
                Some(true)
            } else if no_cpl_preset_offsets {
                Some(false)
            } else {
                None
            };
            let manifest = export_fab(
                &ir,
                &out,
                &FabOptions {
                    clip_silk_to_mask: !no_clip_silk,
                    assembly,
                    drill_map,
                    drill_report,
                    step,
                    zip,
                    ipc356,
                    ipc2581,
                    bom_preset: bom_format.map(Into::into),
                    cpl_preset: cpl_format.map(Into::into),
                    cpl_preset_offsets: resolved_cpl_preset_offsets,
                    cpl_check,
                    auto_refdes: resolved_auto_refdes,
                    refdes_stroke_nm,
                    ..Default::default()
                },
            )?;
            if json {
                print_json(&manifest, "FabManifest")?;
            } else {
                let mut extras = String::new();
                if !manifest.assembly_svgs.is_empty() {
                    let noun = if manifest.assembly_svgs.len() == 1 {
                        "SVG"
                    } else {
                        "SVGs"
                    };
                    extras.push_str(&format!(
                        ", {} assembly {noun}",
                        manifest.assembly_svgs.len()
                    ));
                }
                if let Some(ref p) = manifest.drill_map_svg {
                    extras.push_str(&format!(", drill_map={}", p.display()));
                }
                if let Some(ref p) = manifest.drill_report {
                    extras.push_str(&format!(", drill_report={}", p.display()));
                }
                if let Some(ref p) = manifest.step_file {
                    extras.push_str(&format!(", step={}", p.display()));
                }
                if let Some(ref p) = manifest.ipc356_file {
                    extras.push_str(&format!(", ipc356={}", p.display()));
                }
                if let Some(ref p) = manifest.ipc2581_file {
                    extras.push_str(&format!(", ipc2581={}", p.display()));
                }
                if let Some(ref p) = manifest.zip_file {
                    extras.push_str(&format!(", zip={}", p.display()));
                }
                println!(
                    "Fab exported to '{}': {} gerbers, {} drills, job={}, BOM={}, CPL={}{extras}",
                    out.display(),
                    manifest.gerber_files.len(),
                    manifest.drill_files.len(),
                    manifest.gbrjob.display(),
                    manifest.bom_csv.display(),
                    manifest.cpl_csv.display()
                );
            }
            Ok(())
        }
        Command::Panel(args) => run_panel_cmd(args),
        Command::Step {
            input,
            out,
            no_drills,
            vias,
            include_dnp,
            default_height_mm,
            json,
        } => {
            let default_height_nm = match default_height_mm {
                Some(v) => {
                    if !v.is_finite() || v <= 0.0 {
                        return Err(format!("--default-height-mm ({v}) must be finite and > 0"));
                    }
                    let h = mm(v);
                    if !(1..=MAX_HEIGHT_NM).contains(&h) {
                        return Err(format!(
                            "--default-height-mm ({v}) converts to {h} nm outside (0, {MAX_HEIGHT_NM}]"
                        ));
                    }
                    Some(h)
                }
                None => None,
            };
            let ir = load_board_input(&input)?;
            let summary = export_board_step(
                &ir,
                &out,
                &StepOptions {
                    include_drills: !no_drills,
                    include_vias: vias,
                    include_dnp,
                    default_height_nm,
                },
            )?;
            if json {
                print_json(&summary, "StepSummary")?;
            } else {
                println!(
                    "STEP exported to '{}': {} board solid(s), {} cutout(s), {} drill(s), {} component(s) ({} skipped)",
                    out.display(),
                    summary.board_solids,
                    summary.cutout_count,
                    summary.drill_count,
                    summary.component_count,
                    summary.skipped_components
                );
            }
            Ok(())
        }
        Command::Svg {
            input,
            out,
            layer,
            view,
            no_hotspots,
        } => {
            let ir = load_board_input(&input)?;
            let is_svg_file = out
                .extension()
                .and_then(|s| s.to_str())
                .is_some_and(|e| e.eq_ignore_ascii_case("svg"));
            if is_svg_file {
                let svg_view = if let Some(l) = layer {
                    SvgView::Layer(l)
                } else {
                    match view
                        .as_deref()
                        .unwrap_or("top")
                        .to_ascii_lowercase()
                        .as_str()
                    {
                        "top" => SvgView::Top,
                        "bottom" => SvgView::Bottom,
                        "assembly-top" | "assembly_top" => SvgView::AssemblyTop,
                        "assembly-bottom" | "assembly_bottom" => SvgView::AssemblyBottom,
                        "drill-map" | "drill_map" => SvgView::DrillMap,
                        "schematic" => SvgView::Schematic,
                        other => {
                            return Err(format!(
                                "unknown SVG view '{other}' (expected top, bottom, assembly-top, assembly-bottom, drill-map, schematic)"
                            ));
                        }
                    }
                };
                let needs_drc = !no_hotspots
                    && !matches!(
                        svg_view,
                        SvgView::AssemblyTop
                            | SvgView::AssemblyBottom
                            | SvgView::DrillMap
                            | SvgView::Schematic
                    );
                let drc = needs_drc.then(|| check_board_drc(&ir));
                let svg = render_board_svg(
                    &ir,
                    drc.as_ref(),
                    &SvgOptions {
                        view: svg_view,
                        show_hotspots: needs_drc,
                        ..Default::default()
                    },
                );
                write_text_file(&out, &svg)?;
                println!("SVG written to '{}'", out.display());
            } else {
                if layer.is_some() || view.is_some() {
                    return Err("--view and --layer require an output path ending in '.svg'".into());
                }
                let drc = (!no_hotspots).then(|| check_board_drc(&ir));
                let files = write_board_svgs(&ir, drc.as_ref(), &out)?;
                println!("SVGs written to '{}': {} files", out.display(), files.len());
            }
            Ok(())
        }
        Command::Schematic { input, out } => {
            let ir = load_board_input(&input)?;
            let svg = render_schematic_svg(&ir);
            write_text_file(&out, &svg)?;
            println!("Schematic SVG written to '{}'", out.display());
            Ok(())
        }
        Command::Verify {
            input,
            fab_dir,
            json,
        } => {
            let ir = load_board_input(&input)?;
            let fab_report = verify_fab_outputs(&ir, &fab_dir)?;
            let ok = fab_report.passed;
            if json {
                #[derive(Serialize)]
                struct VerifyCliOutput {
                    ok: bool,
                    fab: VerifyReport,
                }
                print_json(
                    &VerifyCliOutput {
                        ok,
                        fab: fab_report,
                    },
                    "VerifyReport",
                )?;
            } else {
                println!(
                    "Verify {}: {} gerbers, drills PTH {}/{} NPTH {}/{} ({} mismatches), connectivity {} ({} islands, {} nets, {} shorts, {} opens)",
                    if ok { "PASSED" } else { "FAILED" },
                    fab_report.gerber_files.len(),
                    fab_report.drills.pth_matched,
                    fab_report.drills.pth_expected,
                    fab_report.drills.npth_matched,
                    fab_report.drills.npth_expected,
                    fab_report.drills.mismatches,
                    if fab_report.connectivity.passed {
                        "OK"
                    } else {
                        "FAILED"
                    },
                    fab_report.connectivity.island_count,
                    fab_report.connectivity.checked_nets,
                    fab_report.connectivity.shorts.len(),
                    fab_report.connectivity.opens.len(),
                );
            }
            if !ok {
                return Err("verification failed".into());
            }
            Ok(())
        }
        Command::ImportKicad(args) => run_import_kicad_cmd(args),
        Command::ExportKicad { input, out, no_pro } => {
            let ir = load_board_input(&input)?;
            export_kicad_pcb(&ir, &out, !no_pro)?;
            println!("KiCad PCB written to '{}'", out.display());
            Ok(())
        }
        Command::Skill { action } => run_skill(action),
    }
}

fn default_skills_dir() -> Result<PathBuf, String> {
    let home = std::env::var_os("HOME")
        .or_else(|| std::env::var_os("USERPROFILE"))
        .filter(|v| !v.is_empty())
        .ok_or_else(|| "HOME/USERPROFILE not set; pass --to <DIR>".to_string())?;
    Ok(PathBuf::from(home).join(".agents").join("skills"))
}

fn run_skill(action: SkillAction) -> Result<(), String> {
    match action {
        SkillAction::Show => {
            print!("{EMBEDDED_SKILL}");
            Ok(())
        }
        SkillAction::Install { to } => {
            let base = match to {
                Some(dir) => dir,
                None => default_skills_dir()?,
            };
            let dir = base.join("boardc");
            fs::create_dir_all(&dir)
                .map_err(|e| format!("failed to create '{}': {e}", dir.display()))?;
            let dest = dir.join("SKILL.md");
            let tmp = dir.join(format!("SKILL.md.tmp.{}", process::id()));
            fs::write(&tmp, EMBEDDED_SKILL)
                .map_err(|e| format!("failed to write '{}': {e}", tmp.display()))?;
            fs::rename(&tmp, &dest)
                .map_err(|e| format!("failed to install '{}': {e}", dest.display()))?;
            println!("{}", dest.display());
            Ok(())
        }
        SkillAction::Uninstall { to } => {
            let base = match to {
                Some(dir) => dir,
                None => default_skills_dir()?,
            };
            let dir = base.join("boardc");
            let dest = dir.join("SKILL.md");
            if dest.exists() {
                fs::remove_file(&dest)
                    .map_err(|e| format!("failed to remove '{}': {e}", dest.display()))?;
            }
            let _ = fs::remove_dir(&dir);
            println!("removed {}", dest.display());
            Ok(())
        }
    }
}

#[derive(Args)]
struct StitchArgs {
    input: PathBuf,
    #[arg(short, long)]
    out: Option<PathBuf>,
    #[arg(long)]
    net: Option<String>,
    #[arg(long, value_enum)]
    mode: Option<ViaStitchModeArg>,
    #[arg(long, allow_negative_numbers = true)]
    pitch_mm: Option<f64>,
    #[arg(long, allow_negative_numbers = true)]
    edge_offset_mm: Option<f64>,
    #[arg(long, allow_negative_numbers = true)]
    clearance_mm: Option<f64>,
    #[arg(long, allow_negative_numbers = true)]
    via_dia_mm: Option<f64>,
    #[arg(long, allow_negative_numbers = true)]
    via_drill_mm: Option<f64>,
    #[arg(long, value_delimiter = ',')]
    layers: Vec<String>,
    #[arg(long)]
    untented: bool,
    #[arg(long)]
    no_refill: bool,
    #[arg(long)]
    json: bool,
}

#[derive(Args)]
struct TeardropsArgs {
    input: PathBuf,
    #[arg(short, long)]
    out: Option<PathBuf>,
    #[arg(long, allow_negative_numbers = true)]
    length_ratio: Option<f64>,
    #[arg(long, allow_negative_numbers = true)]
    width_ratio: Option<f64>,
    #[arg(long, allow_negative_numbers = true)]
    max_length_mm: Option<f64>,
    #[arg(long, allow_negative_numbers = true)]
    max_width_mm: Option<f64>,
    #[arg(long)]
    no_pads: bool,
    #[arg(long)]
    no_vias: bool,
    #[arg(long)]
    no_refill: bool,
    #[arg(long)]
    json: bool,
}

fn parse_mm(v: f64, flag: &str, positive: bool) -> Result<Nm, String> {
    let ok = v.is_finite() && v <= 1e6 && if positive { v > 0.0 } else { v >= 0.0 };
    if !ok {
        let cmp = if positive { "> 0" } else { ">= 0" };
        return Err(format!("--{flag} ({v}) must be finite, <= 1e6, and {cmp}"));
    }
    Ok(mm(v))
}

fn parse_mm_opt(val: Option<f64>, flag: &str, positive: bool) -> Result<Option<Nm>, String> {
    val.map(|v| parse_mm(v, flag, positive)).transpose()
}

fn run_stitch_cmd(args: StitchArgs) -> Result<(), String> {
    let pitch_nm = parse_mm_opt(args.pitch_mm, "pitch-mm", true)?;
    let edge_offset_nm = parse_mm_opt(args.edge_offset_mm, "edge-offset-mm", false)?;
    let clearance_nm = parse_mm_opt(args.clearance_mm, "clearance-mm", false)?;
    let via_dia_nm = parse_mm_opt(args.via_dia_mm, "via-dia-mm", true)?;
    let via_drill_nm = parse_mm_opt(args.via_drill_mm, "via-drill-mm", true)?;
    let layers_clean: Vec<String> = args
        .layers
        .into_iter()
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .collect();

    let mut ir = load_board_input(&args.input)?;
    let mut specs = if let Some(net) = args.net {
        vec![ViaStitchSpec {
            net,
            pitch_nm: 2_500_000,
            ..Default::default()
        }]
    } else if !ir.via_stitching.is_empty() {
        ir.via_stitching.clone()
    } else {
        return Err("board has no via_stitching specs (pass --net <NET>)".into());
    };
    for s in &mut specs {
        if let Some(m) = args.mode {
            s.mode = m.into();
        }
        if let Some(p) = pitch_nm {
            s.pitch_nm = p;
        }
        if let Some(e) = edge_offset_nm {
            s.edge_offset_nm = Some(e);
        }
        if let Some(c) = clearance_nm {
            s.clearance_nm = Some(c);
        }
        if let Some(d) = via_dia_nm {
            s.via_dia_nm = Some(d);
        }
        if let Some(d) = via_drill_nm {
            s.via_drill_nm = Some(d);
        }
        if !layers_clean.is_empty() {
            s.layers = layers_clean.clone();
        }
        if args.untented {
            s.tented = false;
        }
    }
    let report: ViaStitchReport = stitch_vias_with_options(&mut ir, &specs, args.no_refill)?;
    if !args.no_refill && !ir.pours.is_empty() {
        fill_zones(&mut ir);
    }
    if let Some(out_path) = args.out {
        save_board_json(&ir, &out_path)?;
    }
    if args.json {
        print_json(&report, "ViaStitchReport")?;
    } else {
        println!(
            "Stitch: {} via(s) added across {} spec(s), {} chokes ({}ms)",
            report.total_vias_added,
            report.specs.len(),
            report.chokes_after,
            report.elapsed_ms,
        );
    }
    Ok(())
}

fn run_teardrops_cmd(args: TeardropsArgs) -> Result<(), String> {
    let max_len = parse_mm_opt(args.max_length_mm, "max-length-mm", true)?;
    let max_wid = parse_mm_opt(args.max_width_mm, "max-width-mm", true)?;
    let mut ir = load_board_input(&args.input)?;
    let mut cfg = ir.teardrops.clone();
    cfg.enabled = true;
    if let Some(r) = args.length_ratio {
        cfg.length_ratio = r;
    }
    if let Some(r) = args.width_ratio {
        cfg.width_ratio = r;
    }
    if let Some(v) = max_len {
        cfg.max_length_nm = v;
    }
    if let Some(v) = max_wid {
        cfg.max_width_nm = v;
    }
    if args.no_pads {
        cfg.pads = false;
    }
    if args.no_vias {
        cfg.vias = false;
    }
    let report: TeardropReport = generate_teardrops_with_options(&mut ir, &cfg, args.no_refill)?;
    if !args.no_refill && !ir.pours.is_empty() {
        fill_zones(&mut ir);
    }
    if let Some(out_path) = args.out {
        save_board_json(&ir, &out_path)?;
    }
    if args.json {
        print_json(&report, "TeardropReport")?;
    } else {
        println!(
            "Teardrops: {} added ({} pad, {} via, {} shrunk, {} skipped clearance, {} skipped too wide) ({}ms)",
            report.teardrops_added,
            report.pad_teardrops,
            report.via_teardrops,
            report.shrunk_count,
            report.skipped_clearance,
            report.skipped_too_wide,
            report.elapsed_ms,
        );
    }
    Ok(())
}

#[derive(Args)]
struct ImpedanceArgs {
    input: PathBuf,
    #[arg(long)]
    layer: Option<String>,
    #[arg(long, value_delimiter = ',')]
    ref_layer: Vec<String>,
    #[arg(long, conflicts_with_all = ["class", "diff_pair"])]
    net: Option<String>,
    #[arg(long, conflicts_with_all = ["net", "diff_pair"])]
    class: Option<String>,
    #[arg(long, conflicts_with_all = ["net", "class"])]
    diff_pair: Option<String>,
    #[arg(long, allow_negative_numbers = true, conflicts_with = "width_mm")]
    width_nm: Option<Nm>,
    #[arg(long, allow_negative_numbers = true, conflicts_with = "width_nm")]
    width_mm: Option<f64>,
    #[arg(long, allow_negative_numbers = true, conflicts_with = "gap_mm")]
    gap_nm: Option<Nm>,
    #[arg(long, allow_negative_numbers = true, conflicts_with = "gap_nm")]
    gap_mm: Option<f64>,
    #[arg(long, allow_negative_numbers = true)]
    target_ohm: Option<f64>,
    #[arg(long)]
    diff: bool,
    #[arg(long)]
    json: bool,
}

fn run_impedance_cmd(args: ImpedanceArgs) -> Result<(), String> {
    let parse_dim =
        |nm_opt: Option<Nm>, mm_opt: Option<f64>, label: &str| -> Result<Option<Nm>, String> {
            if let Some(v) = nm_opt {
                if v <= 0 {
                    return Err(format!("--{label}-nm ({v}) must be > 0"));
                }
                return Ok(Some(v));
            }
            if let Some(v) = mm_opt {
                if !v.is_finite() || v <= 0.0 {
                    return Err(format!("--{label}-mm ({v}) must be finite and > 0"));
                }
                let conv = mm(v);
                if conv <= 0 {
                    return Err(format!("--{label}-mm ({v}) rounds to <= 0 nm"));
                }
                return Ok(Some(conv));
            }
            Ok(None)
        };
    let explicit_w = parse_dim(args.width_nm, args.width_mm, "width")?;
    let explicit_g = parse_dim(args.gap_nm, args.gap_mm, "gap")?;
    if let Some(t) = args.target_ohm
        && (!t.is_finite() || t <= 0.0)
    {
        return Err(format!("--target-ohm ({t}) must be finite and > 0"));
    }

    let ir = load_board_input(&args.input)?;
    let is_diff = args.diff || args.diff_pair.is_some();
    if !is_diff && explicit_g.is_some() {
        return Err("--gap-nm/--gap-mm requires --diff or --diff-pair".into());
    }
    for rl in &args.ref_layer {
        if rl.trim().is_empty() {
            return Err("--ref-layer entries must be non-empty".into());
        }
    }

    let (def_w, def_g, dp_target, dp_refs, dp_layers) = if let Some(ref dp_name) = args.diff_pair {
        let rule = ir
            .constraints
            .diff_pairs
            .iter()
            .find(|r| r.name == *dp_name)
            .ok_or_else(|| format!("unknown diff_pair '{dp_name}'"))?;
        (
            ir.diff_pair_width_nm(rule),
            ir.diff_pair_gap_nm(rule),
            rule.target_zdiff_ohm,
            rule.ref_layers.clone(),
            rule.layers.clone(),
        )
    } else if let Some(ref net_name) = args.net {
        let dp_match = ir
            .constraints
            .diff_pairs
            .iter()
            .find(|r| r.pos_net == *net_name || r.neg_net == *net_name);
        if dp_match.is_none()
            && !ir.nets.contains_key(net_name)
            && !ir.all_net_names().contains(net_name)
        {
            return Err(format!("unknown net '{net_name}'"));
        }
        let (w, g) = if is_diff {
            if let Some(dp) = dp_match {
                (ir.diff_pair_width_nm(dp), ir.diff_pair_gap_nm(dp))
            } else if let Some(nc) = ir.net_class(net_name) {
                (
                    nc.diff_pair_width_nm.unwrap_or(nc.track_width_nm),
                    nc.diff_pair_gap_nm.unwrap_or(nc.clearance_nm),
                )
            } else {
                (ir.net_track_width(net_name), ir.net_clearance(net_name))
            }
        } else {
            (ir.net_track_width(net_name), ir.net_clearance(net_name))
        };
        (w, g, None, Vec::new(), Vec::new())
    } else if let Some(ref cls_name) = args.class {
        let nc = ir
            .net_classes
            .get(cls_name)
            .ok_or_else(|| format!("unknown net class '{cls_name}'"))?;
        (
            if is_diff {
                nc.diff_pair_width_nm.unwrap_or(nc.track_width_nm)
            } else {
                nc.track_width_nm
            },
            nc.diff_pair_gap_nm.unwrap_or(nc.clearance_nm),
            None,
            Vec::new(),
            Vec::new(),
        )
    } else {
        (
            ir.rules.track_width_nm,
            ir.rules.clearance_nm,
            None,
            Vec::new(),
            Vec::new(),
        )
    };

    let eff_w = explicit_w.unwrap_or(def_w);
    let eff_g = explicit_g.unwrap_or(def_g);
    let eff_target = args.target_ohm.or(dp_target);
    let cli_refs_given = !args.ref_layer.is_empty();
    let eff_refs = if cli_refs_given {
        args.ref_layer
    } else {
        dp_refs
    };

    let cu_names = ir.copper_layer_names();
    for rl in &eff_refs {
        if !cu_names.contains(rl) {
            return Err(format!("unknown reference layer '{rl}'"));
        }
    }
    let unscoped_multi_layer = !cli_refs_given && dp_layers.is_empty();
    let target_layers: Vec<String> = if let Some(l) = args.layer {
        if !cu_names.contains(&l) {
            return Err(format!("unknown copper layer '{l}'"));
        }
        vec![l]
    } else if !dp_layers.is_empty() {
        let mut deduped = Vec::with_capacity(dp_layers.len());
        for l in dp_layers {
            if !deduped.contains(&l) && (eff_refs.is_empty() || eff_refs.iter().any(|r| r != &l)) {
                deduped.push(l);
            }
        }
        if deduped.is_empty() {
            return Err("no signal layers remain after excluding --ref-layer".into());
        }
        deduped
    } else {
        let non_plane: Vec<String> = ir
            .effective_layers()
            .into_iter()
            .filter(|l| l.kind != LayerKind::Plane && !eff_refs.contains(&l.name))
            .map(|l| l.name)
            .collect();
        if !non_plane.is_empty() {
            non_plane
        } else {
            let rem: Vec<String> = cu_names
                .into_iter()
                .filter(|l| !eff_refs.contains(l))
                .collect();
            if rem.is_empty() {
                return Err("no signal layers remain after excluding --ref-layer".into());
            }
            rem
        }
    };

    let mut results: Vec<ImpedanceResult> = Vec::with_capacity(target_layers.len());
    for l in &target_layers {
        let layer_refs = effective_rule_refs(&ir, l, unscoped_multi_layer, &eff_refs);
        let geom = resolve_layer_geometry(&ir, l, &layer_refs, true)?;
        let mut res = if is_diff {
            geom.eval_diff(eff_w, eff_g)?
        } else {
            geom.eval_single(eff_w)?
        };
        if let Some(tgt) = eff_target {
            res.target_ohm = Some(tgt);
            res.solved_width_nm = Some(geom.solve_width_for_target(tgt, is_diff.then_some(eff_g))?);
        }
        results.push(res);
    }

    if args.json {
        print_json(&results, "ImpedanceResult")?;
    } else {
        for r in &results {
            let refs = r.ref_layers.join(",");
            let solved = r
                .solved_width_nm
                .map(|w| {
                    format!(
                        ", target={:.2} ohm -> width={:.3} mm",
                        r.target_ohm.unwrap_or(0.0),
                        nm_to_mm(w)
                    )
                })
                .unwrap_or_default();
            if let Some(zdiff) = r.zdiff_ohm {
                println!(
                    "{}: {:?} refs=[{refs}] w={:.3} mm s={:.3} mm -> Zdiff={zdiff:.2} ohm (Z0={:.2}, Ze={:.2}, Zo={:.2}, Er_eff={:.3}, {:.2} ps/mm){solved}",
                    r.layer,
                    r.topology,
                    nm_to_mm(r.width_nm),
                    nm_to_mm(r.gap_nm.unwrap_or(0)),
                    r.z0_ohm,
                    r.zeven_ohm.unwrap_or(0.0),
                    r.zodd_ohm.unwrap_or(0.0),
                    r.er_eff,
                    r.delay_ps_per_mm
                );
            } else {
                println!(
                    "{}: {:?} refs=[{refs}] w={:.3} mm -> Z0={:.2} ohm (Er_eff={:.3}, {:.2} ps/mm){solved}",
                    r.layer,
                    r.topology,
                    nm_to_mm(r.width_nm),
                    r.z0_ohm,
                    r.er_eff,
                    r.delay_ps_per_mm
                );
            }
        }
    }
    Ok(())
}

fn run_panel_cmd(args: PanelArgs) -> Result<(), String> {
    let spacing_nm = parse_mm_opt(args.spacing_mm, "spacing-mm", false)?;
    let cfg = PanelConfig {
        rows: args.rows,
        cols: args.cols,
        mode: args.mode.into(),
        spacing_nm,
        rail_width_nm: parse_mm(args.rail_mm, "rail-mm", false)?,
        rail_sides: args.rail_sides.into(),
        tab_width_nm: parse_mm(args.tab_width_mm, "tab-width-mm", false)?,
        tabs_per_edge: args.tabs_per_edge,
        mouse_bite_drill_nm: parse_mm(args.mouse_bite_drill_mm, "mouse-bite-drill-mm", false)?,
        mouse_bite_pitch_nm: parse_mm(args.mouse_bite_pitch_mm, "mouse-bite-pitch-mm", false)?,
        tooling_holes: !args.no_tooling_holes,
        tooling_hole_drill_nm: parse_mm(args.tooling_hole_mm, "tooling-hole-mm", false)?,
        fiducials: !args.no_fiducials,
        ..Default::default()
    };
    let ir = load_board_input(&args.input)?;
    let (panel, report) = panelize_board(&ir, &cfg)?;
    if let Some(out_path) = args.out {
        save_board_json(&panel, &out_path)?;
        if args.json {
            print_json(&report, "PanelReport")?;
        } else {
            println!(
                "Panelized '{}' ({}x{}, {:?}): {:.2} x {:.2} mm -> '{}'",
                report.panel_name,
                report.rows,
                report.cols,
                report.mode,
                nm_to_mm(report.panel_width_nm),
                nm_to_mm(report.panel_height_nm),
                out_path.display()
            );
        }
    } else {
        print_json(&panel, "BoardIr")?;
    }
    Ok(())
}

#[derive(Args)]
struct ImportKicadArgs {
    /// KiCad project directory, .kicad_pcb, .net/.kicad_net, or .kicad_pro file.
    input: PathBuf,
    /// Output BoardSpec path (.toml or .json); omit to print to stdout.
    #[arg(short, long)]
    out: Option<PathBuf>,
    /// Explicit .kicad_pcb path (overrides directory auto-discovery).
    #[arg(long)]
    pcb: Option<PathBuf>,
    /// Explicit .kicad_pro path (overrides auto-discovery).
    #[arg(long)]
    pro: Option<PathBuf>,
    /// Explicit .net / .kicad_net netlist path (overrides auto-discovery).
    #[arg(long)]
    net: Option<PathBuf>,
    /// Extra .pretty directory or .kicad_mod file to resolve footprints from (repeatable).
    #[arg(long = "footprint-lib")]
    footprint_libs: Vec<PathBuf>,
    /// Board size in millimeters (<W>x<H>, e.g. 50x40) when importing without a .kicad_pcb.
    #[arg(long)]
    size_mm: Option<String>,
    /// Output format (defaults to -o extension, or toml on stdout).
    #[arg(long, value_enum)]
    format: Option<SpecFormat>,
    /// Print JSON import summary when writing to -o.
    #[arg(long)]
    json: bool,
}

fn parse_size_mm_pair(raw: &str) -> Result<[Nm; 2], String> {
    let trimmed = raw.trim();
    let (w_str, h_str) = trimmed
        .split_once('x')
        .or_else(|| trimmed.split_once('X'))
        .ok_or_else(|| format!("invalid --size-mm '{raw}': expected <W>x<H> (e.g. 50x40)"))?;
    let w: f64 = w_str
        .trim()
        .parse()
        .map_err(|_| format!("invalid width in --size-mm '{raw}'"))?;
    let h: f64 = h_str
        .trim()
        .parse()
        .map_err(|_| format!("invalid height in --size-mm '{raw}'"))?;
    Ok([parse_mm(w, "size-mm", true)?, parse_mm(h, "size-mm", true)?])
}

fn run_import_kicad_cmd(args: ImportKicadArgs) -> Result<(), String> {
    if args.json && args.out.is_none() {
        return Err("--json requires -o/--out".into());
    }
    let board_size_nm = args
        .size_mm
        .as_deref()
        .map(parse_size_mm_pair)
        .transpose()?;
    let opts = KicadImportOptions {
        pcb: args.pcb,
        pro: args.pro,
        net: args.net,
        footprint_libs: args.footprint_libs,
        board_size_nm,
    };
    let (spec, report) = import_kicad_project(&args.input, &opts)?;
    let fmt = args.format.unwrap_or_else(|| {
        if args
            .out
            .as_deref()
            .and_then(|p| p.extension())
            .and_then(|s| s.to_str())
            .is_some_and(|e| e.eq_ignore_ascii_case("json"))
        {
            SpecFormat::Json
        } else {
            SpecFormat::Toml
        }
    });
    let text = fmt.render(&spec)?;
    if let Some(out_path) = args.out {
        write_text_file(&out_path, &text)?;
        if args.json {
            print_json(&report, "KicadImportReport")?;
        } else {
            println!(
                "Imported '{}' ({} footprints, {} placements ({} unplaced), {} nets) -> '{}'",
                report.board_name,
                report.footprints,
                report.placements,
                report.unplaced,
                report.nets,
                out_path.display()
            );
        }
    } else {
        println!("{text}");
    }
    Ok(())
}

fn main() {
    let cli = Cli::parse();
    if let Err(err) = run(cli) {
        eprintln!("error: {err}");
        process::exit(1);
    }
}
