use std::collections::{BTreeMap, BTreeSet, HashSet};
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Instant;

use serde::de::DeserializeOwned;
use serde::{Deserialize, Serialize};

use crate::drc::{DrcReport, Severity, check_board_drc};
use crate::erc::ErcViolation;
use crate::fab::{FabOptions, export_fab};
use crate::geom::point_in_polygon;
use crate::ir::{
    AutoRefdes, BgaShadowRule, BoardIr, CapProximityRule, Constraints, DesignRules, DiffPairRule,
    FilledPour, FootprintDef, Graphic, Keepout, LayerDef, LayerKind, MatchGroupRule, MaxLengthRule,
    MaxViasRule, MinViasRule, NetClass, NetDef, Nm, PadKind, Placement, PourSpec, Pt, Stackup,
    Teardrop, TeardropConfig, Track, Via, ViaStitchSpec, fnv1a_128, load_board_json, safe_slug,
    save_board_json,
};
use crate::pipeline_repair::route_with_repair_and_zones;
use crate::place::{
    PlaceOptions, PlaceReport, PowerViaOptions, PowerViaReport, legalize_placement,
    solve_power_vias,
};
use crate::preflight::{
    PreflightBlockedNet, PreflightFixedViolation, PreflightSealedPad, PreflightSummary,
    run_preflight,
};
use crate::route::{
    PrunePours, RouteOptions, RouteSummary, expand_diff_pair_only_nets, expand_net_filter,
    prune_dead_end_stubs_on_board,
};
use crate::shapes::transform_pad_local_pt;
use crate::stitch::{ViaStitchReport, stitch_vias};
use crate::svg::write_board_svgs;
use crate::teardrops::{TeardropReport, generate_teardrops};
use crate::zones::{ChokeKind, ZoneChoke, ZoneReport, fill_zones};

const CACHE_SCHEMA: &str = "v27";
static CACHE_TMP_SEQ: AtomicU64 = AtomicU64::new(0);

/// Pipeline stage identifier in execution order.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StageKind {
    Place,
    PowerVia,
    Preflight,
    Route,
    Zones,
    Drc,
}

/// Per-stage execution and cache hit record.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct StageRecord {
    pub stage: StageKind,
    pub cache_key: String,
    pub cache_hit: bool,
    pub elapsed_ms: u128,
}

/// Options configuring the staged compiler pipeline.
#[derive(Debug, Clone)]
pub struct BuildOptions {
    pub out_dir: Option<PathBuf>,
    pub cache_dir: PathBuf,
    pub use_cache: bool,
    pub fail_on_preflight: bool,
    pub repair_passes: usize,
    pub place: PlaceOptions,
    pub power_via: PowerViaOptions,
    pub route: RouteOptions,
    pub emit_outputs: bool,
}

impl Default for BuildOptions {
    fn default() -> Self {
        Self {
            out_dir: None,
            cache_dir: PathBuf::from(".boardc-cache"),
            use_cache: true,
            fail_on_preflight: false,
            repair_passes: 0,
            place: PlaceOptions::default(),
            power_via: PowerViaOptions::default(),
            route: RouteOptions::default(),
            emit_outputs: true,
        }
    }
}

/// Complete report and resulting compiled board emitted by `compile_board`.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct BuildReport {
    pub board_name: String,
    pub ok: bool,
    pub place: Option<PlaceReport>,
    pub power_via: PowerViaReport,
    pub preflight: PreflightSummary,
    pub route: RouteSummary,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stitch: Option<ViaStitchReport>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub teardrops: Option<TeardropReport>,
    pub zones: ZoneReport,
    pub drc: DrcReport,
    #[serde(skip_serializing)]
    pub board: BoardIr,
    pub stages: Vec<StageRecord>,
    pub emitted_files: Vec<PathBuf>,
    pub elapsed_ms: u128,
}

impl BuildReport {
    /// Returns the `StageRecord` for a given stage if present.
    pub fn stage_record(&self, stage: StageKind) -> Option<&StageRecord> {
        self.stages.iter().find(|s| s.stage == stage)
    }

    /// Returns whether a given stage was served from cache.
    pub fn stage_hit(&self, stage: StageKind) -> bool {
        self.stage_record(stage).is_some_and(|s| s.cache_hit)
    }
}

#[derive(Serialize)]
struct PreflightBlockers<'a> {
    ok: bool,
    stopped_early: bool,
    layout_violations: &'a [crate::drc::Violation],
    zone_chokes: &'a [ZoneChoke],
    sealed_pads: &'a [PreflightSealedPad],
    blocked_nets: &'a [PreflightBlockedNet],
    fixed_violations: &'a [PreflightFixedViolation],
    erc_violations: &'a [ErcViolation],
}

fn normalize_neg_zero(val: &mut serde_json::Value) {
    match val {
        serde_json::Value::Number(n) => {
            if n.as_i64().is_none()
                && n.as_u64().is_none()
                && n.as_f64() == Some(0.0)
                && let Some(zero) = serde_json::Number::from_f64(0.0)
            {
                *n = zero;
            }
        }
        serde_json::Value::Array(items) => items.iter_mut().for_each(normalize_neg_zero),
        serde_json::Value::Object(map) => map.values_mut().for_each(normalize_neg_zero),
        _ => {}
    }
}

/// Computes a deterministic 128-bit FNV-1a hex digest over canonical JSON of `value`.
pub fn content_hash_hex<T: Serialize>(value: &T) -> Result<String, String> {
    let mut val = serde_json::to_value(value)
        .map_err(|e| format!("failed to convert value for hashing: {e}"))?;
    normalize_neg_zero(&mut val);
    // `serde_json::Map` uses `BTreeMap` without `preserve_order`, so keys serialize sorted.
    let bytes =
        serde_json::to_vec(&val).map_err(|e| format!("canonical JSON serialization error: {e}"))?;
    Ok(format!("{:032x}", fnv1a_128(&bytes)))
}

fn stage_cache_path(cache_dir: &Path, stage: StageKind, key: &str) -> PathBuf {
    let prefix = match stage {
        StageKind::Place => "place",
        StageKind::PowerVia => "power_via",
        StageKind::Preflight => "preflight",
        StageKind::Route => "route",
        StageKind::Zones => "zones",
        StageKind::Drc => "drc",
    };
    cache_dir.join(format!("{prefix}_{key}.json"))
}

fn load_cached<T: DeserializeOwned>(path: &Path) -> Option<T> {
    let text = fs::read_to_string(path).ok()?;
    serde_json::from_str(&text).ok()
}

fn save_cached<T: Serialize>(cache_dir: &Path, path: &Path, value: &T) -> Result<(), String> {
    fs::create_dir_all(cache_dir)
        .map_err(|e| format!("failed to create cache dir '{}': {e}", cache_dir.display()))?;
    let text = serde_json::to_string(value)
        .map_err(|e| format!("failed to serialize cache entry: {e}"))?;
    let seq = CACHE_TMP_SEQ.fetch_add(1, Ordering::Relaxed);
    let tmp = path.with_extension(format!("json.tmp.{}.{seq}", std::process::id()));
    fs::write(&tmp, text)
        .map_err(|e| format!("failed to write cache temp '{}': {e}", tmp.display()))?;
    fs::rename(&tmp, path)
        .map_err(|e| format!("failed to commit cache '{}': {e}", path.display()))?;
    Ok(())
}

fn run_cached_stage<T, F>(
    cfg: &BuildOptions,
    stage: StageKind,
    key: String,
    stages: &mut Vec<StageRecord>,
    compute: F,
) -> Result<T, String>
where
    T: Serialize + DeserializeOwned,
    F: FnOnce() -> Result<T, String>,
{
    let t0 = Instant::now();
    let path = stage_cache_path(&cfg.cache_dir, stage, &key);
    let mut hit = false;
    let val = if cfg.use_cache
        && let Some(cached) = load_cached::<T>(&path)
    {
        hit = true;
        cached
    } else {
        let computed = compute()?;
        if cfg.use_cache {
            save_cached(&cfg.cache_dir, &path, &computed)?;
        }
        computed
    };
    stages.push(StageRecord {
        stage,
        cache_key: key,
        cache_hit: hit,
        elapsed_ms: t0.elapsed().as_millis(),
    });
    Ok(val)
}

#[derive(Serialize)]
struct PlaceKeyInput<'a> {
    schema: &'static str,
    outline: &'a [Pt],
    cutouts: &'a [Vec<Pt>],
    layers: &'a [LayerDef],
    footprints: &'a BTreeMap<String, FootprintDef>,
    placements: &'a [Placement],
    keepouts: &'a [Keepout],
    courtyard_clearance_nm: Nm,
    edge_clearance_nm: Nm,
    clearance_nm: Nm,
    smd_to_smd_nm: Option<Nm>,
    hole_to_hole_nm: Nm,
    hole_clearance_nm: Option<Nm>,
    via_to_smd_nm: Option<Nm>,
    net_classes: &'a BTreeMap<String, NetClass>,
    nets: &'a BTreeMap<String, NetDef>,
    tracks: &'a [Track],
    vias: &'a [Via],
    cap_proximity: &'a [CapProximityRule],
    bga_shadows: &'a [BgaShadowRule],
    max_top_height_nm: Option<Nm>,
    max_bottom_height_nm: Option<Nm>,
    #[serde(skip_serializing_if = "<[_]>::is_empty")]
    max_lengths: &'a [MaxLengthRule],
    #[serde(skip_serializing_if = "<[_]>::is_empty")]
    match_groups: &'a [MatchGroupRule],
    #[serde(skip_serializing_if = "<[_]>::is_empty")]
    diff_pairs: &'a [DiffPairRule],
    cfg: &'a PlaceOptions,
}

#[derive(Serialize, Deserialize)]
struct PlaceCache {
    placements: Vec<Placement>,
    report: Option<PlaceReport>,
}

#[derive(Serialize)]
struct PowerViaKeyInput<'a> {
    schema: &'static str,
    place_key: &'a str,
    tracks: &'a [Track],
    vias: &'a [Via],
    pours: &'a [PourSpec],
    net_classes: &'a BTreeMap<String, NetClass>,
    nets: &'a BTreeMap<String, NetDef>,
    rules: &'a DesignRules,
    min_vias: &'a [MinViasRule],
    cfg: &'a PowerViaOptions,
}

#[derive(Serialize, Deserialize)]
struct PowerViaCache {
    tracks: Vec<Track>,
    vias: Vec<Via>,
    report: PowerViaReport,
}

#[derive(Serialize)]
struct PreflightKeyInput<'a> {
    schema: &'static str,
    power_via_key: &'a str,
    ignored_nets: &'a BTreeSet<String>,
    filled_pours: &'a [FilledPour],
    filled_teardrops: &'a [Teardrop],
}

#[derive(Serialize)]
struct RouteKeyInput<'a> {
    schema: &'static str,
    power_via_key: &'a str,
    max_lengths: &'a [MaxLengthRule],
    max_vias: &'a [MaxViasRule],
    match_groups: &'a [MatchGroupRule],
    #[serde(default, skip_serializing_if = "<[_]>::is_empty")]
    diff_pairs: &'a [DiffPairRule],
    filled_pours: &'a [FilledPour],
    filled_teardrops: &'a [Teardrop],
    cfg: &'a RouteOptions,
    repair_passes: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    seed_hash: Option<&'a str>,
}

#[derive(Serialize, Deserialize)]
struct RouteCache {
    tracks: Vec<Track>,
    vias: Vec<Via>,
    summary: RouteSummary,
}

#[derive(Serialize, Deserialize)]
struct RouteSeed {
    tracks: Vec<Track>,
    vias: Vec<Via>,
}

fn normalize_route_seed(
    seed: RouteSeed,
    board: &BoardIr,
    ignored: &HashSet<String>,
    targets: &HashSet<String>,
    input_unlocked_nets: &HashSet<String>,
) -> Option<RouteSeed> {
    let valid_nets: HashSet<String> = board.all_net_names().into_iter().collect();
    let valid_layers: HashSet<String> = board.copper_layer_names().into_iter().collect();
    let keep_net = |net: &str| {
        !net.is_empty()
            && valid_nets.contains(net)
            && !board.is_net_ignored(net, ignored)
            && !board.net_in_filter(net, targets)
            && !input_unlocked_nets.contains(net)
    };
    let tracks: Vec<Track> = seed
        .tracks
        .into_iter()
        .filter(|t| !t.locked && keep_net(&t.net) && valid_layers.contains(&t.layer))
        .collect();
    let vias: Vec<Via> = seed
        .vias
        .into_iter()
        .filter(|v| {
            !v.locked
                && keep_net(&v.net)
                && (v.layers.0 == "*.Cu" || valid_layers.contains(&v.layers.0))
                && (v.layers.1 == "*.Cu" || valid_layers.contains(&v.layers.1))
        })
        .collect();
    (!tracks.is_empty() || !vias.is_empty()).then_some(RouteSeed { tracks, vias })
}

fn unrouted_non_target_nets(
    board: &BoardIr,
    ignored: &HashSet<String>,
    targets: &HashSet<String>,
    seed: Option<&RouteSeed>,
) -> Vec<String> {
    let mut routed: HashSet<&str> = HashSet::new();
    routed.extend(board.pours.iter().map(|p| p.net.as_str()));
    routed.extend(board.filled_pours.iter().map(|p| p.net.as_str()));
    routed.extend(board.tracks.iter().map(|t| t.net.as_str()));
    routed.extend(board.vias.iter().map(|v| v.net.as_str()));
    if let Some(s) = seed {
        routed.extend(s.tracks.iter().map(|t| t.net.as_str()));
        routed.extend(s.vias.iter().map(|v| v.net.as_str()));
    }
    let mut missing: Vec<String> = crate::drc_cluster::routable_board_nets(board)
        .into_iter()
        .filter(|&net| {
            !board.is_net_ignored(net, ignored)
                && !board.net_in_filter(net, targets)
                && !routed.contains(net)
        })
        .map(str::to_string)
        .collect();
    missing.sort();
    missing
}

#[derive(Serialize)]
struct SilkFabKey {
    auto_refdes: AutoRefdes,
    refdes_height_nm: Nm,
    refdes_stroke_nm: Nm,
}

#[derive(Serialize)]
struct ZonesKeyInput<'a> {
    schema: &'static str,
    route_key: &'a str,
    pours: &'a [PourSpec],
    tracks: &'a [Track],
    vias: &'a [Via],
    via_stitching: &'a [ViaStitchSpec],
    teardrops: &'a TeardropConfig,
    filled_teardrops: &'a [Teardrop],
    #[serde(skip_serializing_if = "Option::is_none")]
    fab: Option<SilkFabKey>,
    #[serde(skip_serializing_if = "Option::is_none")]
    graphics: Option<&'a [Graphic]>,
}

#[derive(Serialize, Deserialize)]
struct ZonesCache {
    tracks: Vec<Track>,
    vias: Vec<Via>,
    filled_teardrops: Vec<Teardrop>,
    filled_pours: Vec<FilledPour>,
    stitch: Option<ViaStitchReport>,
    teardrops: Option<TeardropReport>,
    report: ZoneReport,
}

#[derive(Serialize)]
struct DrcKeyInput<'a> {
    schema: &'static str,
    zones_key: &'a str,
    constraints: &'a Constraints,
    rules: &'a DesignRules,
    stackup: &'a Stackup,
    #[serde(skip_serializing_if = "Option::is_none")]
    fab: Option<SilkFabKey>,
    #[serde(skip_serializing_if = "Option::is_none")]
    graphics: Option<&'a [Graphic]>,
}

fn all_tht_pads_in_plane_pours(board: &BoardIr, net: &str, plane_pours: &[&PourSpec]) -> bool {
    for pl in &board.placements {
        let Some(fp) = board.footprints.get(&pl.footprint) else {
            continue;
        };
        for pad in &fp.pads {
            if pad.kind != PadKind::Tht {
                continue;
            }
            if pl.pin_nets.get(&pad.name).map(String::as_str) != Some(net) {
                continue;
            }
            let center = transform_pad_local_pt(Pt::new(0, 0), pad, pl);
            if !plane_pours
                .iter()
                .any(|p| point_in_polygon(center, &p.outline))
            {
                return false;
            }
        }
    }
    true
}

fn effective_ignored_nets(
    board: &BoardIr,
    base_ignored: &HashSet<String>,
    pv_report: &PowerViaReport,
) -> BTreeSet<String> {
    let mut ignored: BTreeSet<String> = base_ignored.iter().cloned().collect();
    let constrained_nets: HashSet<&str> = board
        .constraints
        .max_lengths
        .iter()
        .flat_map(|r| r.nets.iter().map(String::as_str))
        .chain(
            board
                .constraints
                .match_groups
                .iter()
                .flat_map(|r| r.nets.iter().map(String::as_str)),
        )
        .chain(
            board
                .constraints
                .diff_pairs
                .iter()
                .flat_map(|r| [r.pos_net.as_str(), r.neg_net.as_str()]),
        )
        .chain(
            board
                .constraints
                .impedance
                .iter()
                .flat_map(|r| r.nets.iter().map(String::as_str)),
        )
        .chain(board.constraints.impedance.iter().flat_map(|r| {
            r.net_class.as_deref().into_iter().flat_map(|nc| {
                board
                    .nets
                    .iter()
                    .filter(move |(_, nd)| nd.class == nc)
                    .map(|(name, _)| name.as_str())
            })
        }))
        .collect();
    let unresolved_nets: HashSet<&str> = pv_report
        .unresolved
        .iter()
        .map(|u| u.net.as_str())
        .collect();
    let plane_layers: HashSet<&str> = board
        .layers
        .iter()
        .filter(|l| l.kind == LayerKind::Plane)
        .map(|l| l.name.as_str())
        .collect();
    for net in &pv_report.plane_nets {
        let plane_pours: Vec<&PourSpec> = board
            .pours
            .iter()
            .filter(|p| &p.net == net && plane_layers.contains(p.layer.as_str()))
            .collect();
        if !plane_pours.is_empty()
            && !unresolved_nets.contains(net.as_str())
            && !constrained_nets.contains(net.as_str())
            && all_tht_pads_in_plane_pours(board, net, &plane_pours)
        {
            ignored.insert(net.clone());
        }
    }
    ignored
}

fn emit_fab_and_svg(
    board: &BoardIr,
    drc: &DrcReport,
    out_dir: &Path,
) -> Result<Vec<PathBuf>, String> {
    let manifest = export_fab(board, &out_dir.join("fab"), &FabOptions::default())?;
    let mut files = manifest.all_files();
    files.extend(write_board_svgs(board, Some(drc), &out_dir.join("svg"))?);
    Ok(files)
}

/// Runs the cached staged compiler (`place -> power_via -> preflight -> route -> zones -> drc`).
pub fn compile_board(mut board: BoardIr, cfg: &BuildOptions) -> Result<BuildReport, String> {
    let total_start = Instant::now();
    let mut stages = Vec::with_capacity(6);

    // 1. Place (legalize movable placements if any exist).
    let floorplan_active =
        cfg.place.floorplan || board.placements.iter().any(|p| p.unplaced && !p.locked);
    let place_key = content_hash_hex(&PlaceKeyInput {
        schema: CACHE_SCHEMA,
        outline: &board.outline,
        cutouts: &board.cutouts,
        layers: &board.layers,
        footprints: &board.footprints,
        placements: &board.placements,
        keepouts: &board.keepouts,
        courtyard_clearance_nm: board.rules.courtyard_clearance_nm,
        edge_clearance_nm: board.rules.edge_clearance_nm,
        clearance_nm: board.rules.clearance_nm,
        smd_to_smd_nm: board.rules.smd_to_smd_nm,
        hole_to_hole_nm: board.rules.hole_to_hole_nm,
        hole_clearance_nm: board.rules.hole_clearance_nm,
        via_to_smd_nm: board.rules.via_to_smd_nm,
        net_classes: &board.net_classes,
        nets: &board.nets,
        tracks: &board.tracks,
        vias: &board.vias,
        cap_proximity: &board.constraints.cap_proximity,
        bga_shadows: &board.constraints.bga_shadows,
        max_top_height_nm: board.rules.max_top_height_nm,
        max_bottom_height_nm: board.rules.max_bottom_height_nm,
        max_lengths: if floorplan_active {
            &board.constraints.max_lengths
        } else {
            &[]
        },
        match_groups: if floorplan_active {
            &board.constraints.match_groups
        } else {
            &[]
        },
        diff_pairs: if floorplan_active {
            &board.constraints.diff_pairs
        } else {
            &[]
        },
        cfg: &cfg.place,
    })?;
    let place_cache = run_cached_stage(
        cfg,
        StageKind::Place,
        place_key.clone(),
        &mut stages,
        || {
            let report = if board.placements.iter().any(|p| !p.locked) {
                Some(legalize_placement(&mut board, &cfg.place)?)
            } else {
                None
            };
            Ok(PlaceCache {
                placements: board.placements.clone(),
                report,
            })
        },
    )?;
    board.placements = place_cache.placements;
    let place_report = place_cache.report;

    // 2. Power vias (thermal arrays + plane drops for plane nets).
    let power_via_key = content_hash_hex(&PowerViaKeyInput {
        schema: CACHE_SCHEMA,
        place_key: &place_key,
        tracks: &board.tracks,
        vias: &board.vias,
        pours: &board.pours,
        net_classes: &board.net_classes,
        nets: &board.nets,
        rules: &board.rules,
        min_vias: &board.constraints.min_vias,
        cfg: &cfg.power_via,
    })?;
    let pv_cache = run_cached_stage(
        cfg,
        StageKind::PowerVia,
        power_via_key.clone(),
        &mut stages,
        || {
            let report = solve_power_vias(&mut board, &cfg.power_via)?;
            Ok(PowerViaCache {
                tracks: board.tracks.clone(),
                vias: board.vias.clone(),
                report,
            })
        },
    )?;
    board.tracks = pv_cache.tracks;
    board.vias = pv_cache.vias;
    let pv_report = pv_cache.report;

    let eff_ignored_sorted = effective_ignored_nets(&board, &cfg.route.ignored_nets, &pv_report);
    let eff_ignored_set: HashSet<String> = eff_ignored_sorted.iter().cloned().collect();

    // 3. Preflight feasibility gate.
    let preflight_key = content_hash_hex(&PreflightKeyInput {
        schema: CACHE_SCHEMA,
        power_via_key: &power_via_key,
        ignored_nets: &eff_ignored_sorted,
        filled_pours: &board.filled_pours,
        filled_teardrops: &board.filled_teardrops,
    })?;
    let preflight = run_cached_stage(
        cfg,
        StageKind::Preflight,
        preflight_key,
        &mut stages,
        || run_preflight(&board, &eff_ignored_set),
    )?;
    if cfg.fail_on_preflight && !preflight.ok {
        let blockers = PreflightBlockers {
            ok: preflight.ok,
            stopped_early: preflight.stopped_early,
            layout_violations: &preflight.layout_violations,
            zone_chokes: &preflight.zone_chokes,
            sealed_pads: &preflight.sealed_pads,
            blocked_nets: &preflight.blocked_nets,
            fixed_violations: &preflight.fixed_violations,
            erc_violations: &preflight.erc_violations,
        };
        let json = serde_json::to_string_pretty(&blockers)
            .map_err(|e| format!("failed to serialize preflight blockers: {e}"))?;
        return Err(format!("preflight failed with hard blockers:\n{json}"));
    }

    // 4. Route (in-memory viahop routing, honoring --reroute-nets over cached/initial routed board).
    let mut eff_route_cfg = cfg.route.clone();
    eff_route_cfg.ignored_nets = eff_ignored_set;
    let mut base_route_cfg = eff_route_cfg.clone();
    base_route_cfg.reroute_nets = None;
    base_route_cfg.reroute_pad_mm = None;
    // Clear stale filled_pours/filled_teardrops when dynamic stages will regenerate them.
    let route_filled_pours: &[FilledPour] = if board.pours.is_empty() {
        &board.filled_pours
    } else {
        &[]
    };
    let route_filled_teardrops: &[Teardrop] = if board.teardrops.enabled {
        &[]
    } else {
        &board.filled_teardrops
    };
    let route_key_for = |route_cfg: &RouteOptions, passes: usize, seed_hash: Option<&str>| {
        content_hash_hex(&RouteKeyInput {
            schema: CACHE_SCHEMA,
            power_via_key: &power_via_key,
            max_lengths: &board.constraints.max_lengths,
            max_vias: &board.constraints.max_vias,
            match_groups: &board.constraints.match_groups,
            diff_pairs: &board.constraints.diff_pairs,
            filled_pours: route_filled_pours,
            filled_teardrops: route_filled_teardrops,
            cfg: route_cfg,
            repair_passes: passes,
            seed_hash,
        })
    };
    let base_route_key = route_key_for(&base_route_cfg, cfg.repair_passes, None)?;
    let seed_path = cfg
        .cache_dir
        .join(format!("route_seed_{base_route_key}.json"));
    let expanded_targets = expand_diff_pair_only_nets(&board, eff_route_cfg.reroute_nets.clone());
    let loaded_seed = if let Some(ref target_set) = expanded_targets {
        let input_unlocked_nets: HashSet<String> = board
            .tracks
            .iter()
            .filter(|t| !t.locked && !t.net.is_empty())
            .map(|t| t.net.clone())
            .chain(
                board
                    .vias
                    .iter()
                    .filter(|v| !v.locked && !v.net.is_empty())
                    .map(|v| v.net.clone()),
            )
            .collect();
        let from_out_board = cfg
            .out_dir
            .as_ref()
            .map(|d| d.join(format!("{}.board.json", safe_slug(&board.name))))
            .filter(|p| p.exists())
            .and_then(|p| load_board_json(&p).ok())
            .map(|prev| RouteSeed {
                tracks: prev.tracks,
                vias: prev.vias,
            });
        let raw_seed = from_out_board.or_else(|| {
            if !cfg.use_cache {
                return None;
            }
            let fallback_0 = || {
                (cfg.repair_passes > 0)
                    .then(|| route_key_for(&base_route_cfg, 0, None).ok())
                    .flatten()
                    .and_then(|k0| {
                        load_cached::<RouteSeed>(
                            &cfg.cache_dir.join(format!("route_seed_{k0}.json")),
                        )
                    })
            };
            load_cached::<RouteSeed>(&seed_path).or_else(fallback_0)
        });
        let normalized = raw_seed.and_then(|seed| {
            normalize_route_seed(
                seed,
                &board,
                &eff_route_cfg.ignored_nets,
                target_set,
                &input_unlocked_nets,
            )
        });
        let missing = unrouted_non_target_nets(
            &board,
            &eff_route_cfg.ignored_nets,
            target_set,
            normalized.as_ref(),
        );
        if !missing.is_empty() {
            return Err(format!(
                "--reroute-nets requires an already-routed board or a prior build in --out-dir (no prior routes for non-target net(s): {})",
                missing.join(", ")
            ));
        }
        normalized
    } else {
        None
    };
    let seed_hash = loaded_seed.as_ref().map(content_hash_hex).transpose()?;
    let route_key = route_key_for(&eff_route_cfg, cfg.repair_passes, seed_hash.as_deref())?;
    let mut precomputed_zones: Option<(Vec<FilledPour>, ZoneReport)> = None;
    let route_cache = run_cached_stage(
        cfg,
        StageKind::Route,
        route_key.clone(),
        &mut stages,
        || {
            if let Some(seed) = loaded_seed {
                board.tracks.extend(seed.tracks);
                board.vias.extend(seed.vias);
            }
            if !board.pours.is_empty() && cfg.repair_passes > 0 {
                board.filled_pours.clear();
            }
            if board.teardrops.enabled {
                board.filled_teardrops.clear();
            }
            let repaired =
                route_with_repair_and_zones(&mut board, &eff_route_cfg, cfg.repair_passes)?;
            precomputed_zones = repaired.zones;
            let summary = repaired.summary;
            if cfg.use_cache && eff_route_cfg.reroute_nets.is_none() {
                save_cached(
                    &cfg.cache_dir,
                    &seed_path,
                    &RouteSeed {
                        tracks: board.tracks.clone(),
                        vias: board.vias.clone(),
                    },
                )?;
            }
            Ok(RouteCache {
                tracks: board.tracks.clone(),
                vias: board.vias.clone(),
                summary,
            })
        },
    )?;
    board.tracks = route_cache.tracks;
    board.vias = route_cache.vias;
    let route_summary = route_cache.summary;

    // 5. Zones (via stitching + teardrops + Clipper2 pour fill + choke check).
    let expanded_exact_targets = expand_net_filter(&board, expanded_targets.as_ref());
    let any_untented = board.via_stitching.iter().any(|s| !s.tented);
    let stitch_needs_fab = any_untented && board.rules.silk_to_mask_nm.is_some();
    let stitch_needs_graphics = any_untented
        && (board.rules.min_mask_bridge_nm.is_some() || board.rules.silk_to_mask_nm.is_some());
    let zones_key = content_hash_hex(&ZonesKeyInput {
        schema: CACHE_SCHEMA,
        route_key: &route_key,
        pours: &board.pours,
        tracks: &board.tracks,
        vias: &board.vias,
        via_stitching: &board.via_stitching,
        teardrops: &board.teardrops,
        filled_teardrops: &board.filled_teardrops,
        fab: stitch_needs_fab.then_some(SilkFabKey {
            auto_refdes: board.fab.auto_refdes,
            refdes_height_nm: board.fab.refdes_height_nm,
            refdes_stroke_nm: board.fab.refdes_stroke_nm,
        }),
        graphics: stitch_needs_graphics.then_some(board.graphics.as_slice()),
    })?;
    let zones_cache = run_cached_stage(
        cfg,
        StageKind::Zones,
        zones_key.clone(),
        &mut stages,
        || {
            if board.via_stitching.is_empty()
                && !board.teardrops.enabled
                && let Some((filled_pours, report)) = precomputed_zones.take()
            {
                return Ok(ZonesCache {
                    tracks: board.tracks.clone(),
                    vias: board.vias.clone(),
                    filled_teardrops: board.filled_teardrops.clone(),
                    filled_pours,
                    stitch: None,
                    teardrops: None,
                    report,
                });
            }
            let stitch = if !board.via_stitching.is_empty() {
                Some(stitch_vias(&mut board)?)
            } else {
                None
            };
            let mut teardrops = if board.teardrops.enabled {
                Some(generate_teardrops(&mut board)?)
            } else {
                None
            };
            let mut report = fill_zones(&mut board);
            if !board.pours.is_empty() {
                // Temporarily hide dynamic teardrops so a via-teardrop cannot block peeling its dead feeder stub.
                let saved_tds = board
                    .teardrops
                    .enabled
                    .then(|| std::mem::take(&mut board.filled_teardrops));
                let (pt, pv) = prune_dead_end_stubs_on_board(
                    &mut board,
                    &eff_route_cfg.ignored_nets,
                    expanded_exact_targets.as_ref(),
                    PrunePours::Filled,
                    false,
                );
                if pt > 0 || pv > 0 {
                    if board.teardrops.enabled {
                        teardrops = Some(generate_teardrops(&mut board)?);
                    }
                    report = fill_zones(&mut board);
                } else if let Some(tds) = saved_tds {
                    board.filled_teardrops = tds;
                }
            }
            Ok(ZonesCache {
                tracks: board.tracks.clone(),
                vias: board.vias.clone(),
                filled_teardrops: board.filled_teardrops.clone(),
                filled_pours: board.filled_pours.clone(),
                stitch,
                teardrops,
                report,
            })
        },
    )?;
    board.tracks = zones_cache.tracks;
    board.vias = zones_cache.vias;
    board.filled_teardrops = zones_cache.filled_teardrops;
    board.filled_pours = zones_cache.filled_pours;
    let stitch_report = zones_cache.stitch;
    let teardrop_report = zones_cache.teardrops;
    let zone_report = zones_cache.report;

    // 6. DRC (exact continuous DRC + spatial hotspot clustering).
    let fab_drc_active = board.rules.silk_to_mask_nm.is_some()
        || board.rules.silk_to_edge_nm.is_some()
        || board.rules.silk_to_silk_nm.is_some()
        || board.rules.min_silk_text_height_nm.is_some()
        || board.rules.min_silk_stroke_nm.is_some();
    let graphics_drc_active = fab_drc_active || board.rules.min_mask_bridge_nm.is_some();
    let drc_key = content_hash_hex(&DrcKeyInput {
        schema: CACHE_SCHEMA,
        zones_key: &zones_key,
        constraints: &board.constraints,
        rules: &board.rules,
        stackup: &board.stackup,
        fab: fab_drc_active.then_some(SilkFabKey {
            auto_refdes: board.fab.auto_refdes,
            refdes_height_nm: board.fab.refdes_height_nm,
            refdes_stroke_nm: board.fab.refdes_stroke_nm,
        }),
        graphics: graphics_drc_active.then_some(board.graphics.as_slice()),
    })?;
    let drc_report = run_cached_stage(cfg, StageKind::Drc, drc_key, &mut stages, || {
        Ok(check_board_drc(&board))
    })?;

    // Optional output emission (writes compiled BoardIr + fab/svg outputs).
    let mut emitted_files = Vec::new();
    if let Some(ref out_dir) = cfg.out_dir {
        fs::create_dir_all(out_dir)
            .map_err(|e| format!("failed to create out dir '{}': {e}", out_dir.display()))?;
        let board_out = out_dir.join(format!("{}.board.json", safe_slug(&board.name)));
        save_board_json(&board, &board_out)?;
        emitted_files.push(board_out);
        if cfg.emit_outputs {
            emitted_files.extend(emit_fab_and_svg(&board, &drc_report, out_dir)?);
        }
    }

    let erc_ok = !preflight
        .erc_violations
        .iter()
        .any(|v| v.severity == Severity::Error);
    let ok = place_report.as_ref().is_none_or(|p| p.ok)
        && pv_report.ok
        && erc_ok
        && route_summary.unconnected_pairs == 0
        && !zone_report
            .chokes
            .iter()
            .any(|c| c.kind == ChokeKind::SplitPour)
        && drc_report.passed;

    Ok(BuildReport {
        board_name: board.name.clone(),
        ok,
        place: place_report,
        power_via: pv_report,
        preflight,
        route: route_summary,
        stitch: stitch_report,
        teardrops: teardrop_report,
        zones: zone_report,
        drc: drc_report,
        board,
        stages,
        emitted_files,
        elapsed_ms: total_start.elapsed().as_millis(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ir::{
        BoardSpec, FootprintSpec, ImpedanceRule, KeepoutKind, LayerDef, NetClass, NetDef, PadDef,
        PadShape, Pt, Side, mm, um,
    };

    #[test]
    fn effective_ignored_nets_includes_impedance_net_class() {
        let mut spec = BoardSpec {
            name: "ign".into(),
            size_nm: Some([mm(20.0), mm(20.0)]),
            layers: vec![
                LayerDef {
                    name: "F.Cu".into(),
                    kind: LayerKind::Signal,
                    side: Some(Side::Top),
                    thickness_nm: None,
                },
                LayerDef {
                    name: "In1.Cu".into(),
                    kind: LayerKind::Plane,
                    side: None,
                    thickness_nm: None,
                },
                LayerDef {
                    name: "B.Cu".into(),
                    kind: LayerKind::Signal,
                    side: Some(Side::Bottom),
                    thickness_nm: None,
                },
            ],
            pours: vec![PourSpec {
                name: "PWR".into(),
                net: "VCC_IMP".into(),
                layer: "In1.Cu".into(),
                outline: vec![
                    Pt::new(0, 0),
                    Pt::new(mm(20.0), 0),
                    Pt::new(mm(20.0), mm(20.0)),
                    Pt::new(0, mm(20.0)),
                ],
                ..Default::default()
            }],
            ..Default::default()
        };
        spec.net_classes.insert(
            "IMP50".into(),
            NetClass {
                name: "IMP50".into(),
                track_width_nm: 300_000,
                clearance_nm: 150_000,
                via_dia_nm: 450_000,
                via_drill_nm: 200_000,
                diff_pair_width_nm: None,
                diff_pair_gap_nm: None,
                via_layers: None,
                max_current_ma: None,
                max_temp_rise_c: None,
                voltage_v: None,
                min_voltage_v: None,
            },
        );
        spec.nets.insert(
            "VCC_IMP".into(),
            NetDef {
                name: "VCC_IMP".into(),
                class: "IMP50".into(),
                ..Default::default()
            },
        );
        spec.constraints.impedance.push(ImpedanceRule {
            name: "NC50".into(),
            nets: vec![],
            net_class: Some("IMP50".into()),
            target_ohm: 50.0,
            tolerance_pct: 10.0,
            layers: vec![],
            ref_layers: vec![],
            check_ref_plane: false,
        });
        let board = BoardIr::from_spec(&spec).unwrap();
        let pv = PowerViaReport {
            plane_nets: vec!["VCC_IMP".into()],
            thermal_vias_added: 0,
            plane_vias_added: 0,
            stubs_added: 0,
            pofv_count: 0,
            drops: Vec::new(),
            unresolved: Vec::new(),
            chokes_after: 0,
            ok: true,
            elapsed_ms: 0,
        };
        assert!(!effective_ignored_nets(&board, &HashSet::new(), &pv).contains("VCC_IMP"));
    }

    #[test]
    fn stage5_compile_board_repair_passes_zero_prunes_voided_via_and_dogbone() {
        let pad_fp = FootprintSpec::Custom {
            pads: vec![PadDef {
                name: "1".into(),
                kind: PadKind::Smd,
                shape: PadShape::Circle { diameter: mm(0.6) },
                pos: Pt::new(0, 0),
                rot_deg: 0.0,
                drill_nm: None,
                drill_size_nm: None,
                layers: vec!["F.Cu".into()],
                mask_margin_nm: None,
                paste_margin_nm: None,
            }],
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        };
        let place = |refdes: &str, x: f64, y: f64, net: &str| Placement {
            refdes: refdes.into(),
            footprint: "PAD".into(),
            pos: Pt::new(mm(x), mm(y)),
            side: Side::Top,
            locked: true,
            pin_nets: BTreeMap::from([("1".into(), net.into())]),
            ..Default::default()
        };
        let spec = BoardSpec {
            name: "stage5_prune_rp0".into(),
            size_nm: Some([mm(24.0), mm(18.0)]),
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
            footprints: BTreeMap::from([("PAD".into(), pad_fp)]),
            placements: vec![
                place("G1", 4.0, 12.0, "GND"),
                place("G2", 20.0, 12.0, "GND"),
                place("S1", 4.0, 6.0, "SIG"),
                place("S2", 20.0, 6.0, "SIG"),
            ],
            pours: vec![PourSpec {
                name: "GND_BOT".into(),
                net: "GND".into(),
                layer: "B.Cu".into(),
                outline: vec![
                    Pt::new(mm(0.5), mm(0.5)),
                    Pt::new(mm(23.5), mm(0.5)),
                    Pt::new(mm(23.5), mm(17.5)),
                    Pt::new(mm(0.5), mm(17.5)),
                ],
                min_width_nm: um(200.0),
                thermal_relief: false,
                remove_islands: true,
                ..Default::default()
            }],
            keepouts: vec![Keepout {
                kind: KeepoutKind::Copper,
                layers: vec!["B.Cu".into()],
                poly: vec![
                    Pt::new(mm(11.0), mm(11.0)),
                    Pt::new(mm(13.5), mm(11.0)),
                    Pt::new(mm(13.5), mm(14.0)),
                    Pt::new(mm(11.0), mm(14.0)),
                ],
                max_height_nm: None,
            }],
            rules: DesignRules {
                clearance_nm: um(150.0),
                edge_clearance_nm: um(300.0),
                track_width_nm: um(200.0),
                via_dia_nm: um(450.0),
                via_drill_nm: um(200.0),
                min_annular_ring_nm: um(100.0),
                hole_to_hole_nm: um(200.0),
                via_at_smd: true,
                ..Default::default()
            },
            ..Default::default()
        };
        let mk_via = |x: f64, y: f64| Via {
            net: "GND".into(),
            pos: Pt::new(mm(x), mm(y)),
            diameter: um(450.0),
            drill: um(200.0),
            layers: ("F.Cu".into(), "B.Cu".into()),
            locked: false,
            tented: true,
        };
        let dogbone = Track {
            net: "GND".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(12.0), mm(12.0)),
            b: Pt::new(mm(12.0), mm(12.4)),
            width: um(200.0),
            locked: false,
        };
        let ko_via = mk_via(12.0, 12.4);

        for enable_teardrops in [false, true] {
            let mut board = BoardIr::from_spec(&spec).unwrap();
            // Keep GND out of effective_ignored_nets so Stage 5 tests pruning an unlocked plane-net via + dogbone.
            board.constraints.max_lengths.push(MaxLengthRule {
                nets: vec!["GND".into()],
                max_nm: mm(50.0),
            });
            board.teardrops.enabled = enable_teardrops;
            board.tracks = vec![
                Track {
                    net: "SIG".into(),
                    layer: "F.Cu".into(),
                    a: Pt::new(mm(4.0), mm(6.0)),
                    b: Pt::new(mm(20.0), mm(6.0)),
                    width: um(200.0),
                    locked: false,
                },
                Track {
                    net: "GND".into(),
                    layer: "F.Cu".into(),
                    a: Pt::new(mm(4.0), mm(12.0)),
                    b: Pt::new(mm(20.0), mm(12.0)),
                    width: um(200.0),
                    locked: false,
                },
                dogbone.clone(),
            ];
            board.vias = vec![mk_via(4.0, 12.0), mk_via(20.0, 12.0), ko_via.clone()];

            let cfg = BuildOptions {
                use_cache: false,
                emit_outputs: false,
                repair_passes: 0,
                route: RouteOptions {
                    resume: true,
                    max_passes: 0,
                    multi_start: 1,
                    optimize: false,
                    tune_match_groups: false,
                    ..Default::default()
                },
                ..Default::default()
            };
            let report = compile_board(board, &cfg).unwrap();
            assert!(
                report.ok && report.drc.passed,
                "Stage 5 rp=0 (teardrops={enable_teardrops}) must pass DRC: {:?}",
                report.drc.violations
            );
            assert!(!report.board.vias.contains(&ko_via));
            assert!(!report.board.tracks.contains(&dogbone));
            assert!(report.board.vias.contains(&mk_via(4.0, 12.0)));
            assert!(report.board.vias.contains(&mk_via(20.0, 12.0)));
        }
    }
}
