use std::collections::BTreeMap;
use std::fmt;
use std::fs;
use std::path::Path;

use serde::de;

use crate::fab::FabOptions;
use crate::fab_bom::{active_cpl_placements, placement_cpl_pose, resolve_fab_config};
use crate::geom::{EPS_NM, local_to_board_checked};
use crate::ir::{BoardIr, FabConfig, MM, Nm, PadKind, Pt, Side, mm, nm_to_mm, trim_nonempty};
use crate::shapes::pad_to_world_shape;

const CPL_CHECK_TOL_NM: Nm = 150_000;
const MAX_CPL_PAD_MM: f64 = 1_000.0;

/// Mapping from LCSC part number to assembly-library 0-deg pad coordinates `[x_mm, y_mm]` (Y-up).
pub type CplFootprintMap = BTreeMap<String, BTreeMap<String, [f64; 2]>>;

type ValidatedMap<'a> = BTreeMap<String, BTreeMap<&'a str, Pt>>;

struct PadMapSeed<'a>(&'a str);

impl<'de> de::DeserializeSeed<'de> for PadMapSeed<'_> {
    type Value = BTreeMap<String, [f64; 2]>;

    fn deserialize<D: de::Deserializer<'de>>(self, d: D) -> Result<Self::Value, D::Error> {
        d.deserialize_map(self)
    }
}

impl<'de> de::Visitor<'de> for PadMapSeed<'_> {
    type Value = BTreeMap<String, [f64; 2]>;

    fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "a map of pad names to [x_mm, y_mm] coordinates")
    }

    fn visit_map<A: de::MapAccess<'de>>(self, mut access: A) -> Result<Self::Value, A::Error> {
        let mut pads = BTreeMap::new();
        while let Some(raw_pad) = access.next_key::<String>()? {
            let pad = raw_pad.trim();
            if pad.is_empty() {
                return Err(de::Error::custom(format!(
                    "CPL check LCSC '{}' contains empty pad name",
                    self.0
                )));
            }
            if pads.contains_key(pad) {
                return Err(de::Error::custom(format!(
                    "CPL check LCSC '{}' contains duplicate pad '{pad}'",
                    self.0
                )));
            }
            let coords = access.next_value::<[f64; 2]>()?;
            pads.insert(pad.to_string(), coords);
        }
        Ok(pads)
    }
}

struct RawCplFootprintMap(CplFootprintMap);

impl<'de> de::Deserialize<'de> for RawCplFootprintMap {
    fn deserialize<D: de::Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        struct CplMapVisitor;

        impl<'de> de::Visitor<'de> for CplMapVisitor {
            type Value = CplFootprintMap;

            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                write!(f, "a map of LCSC part numbers to pad coordinate maps")
            }

            fn visit_map<A: de::MapAccess<'de>>(
                self,
                mut access: A,
            ) -> Result<Self::Value, A::Error> {
                let mut map = CplFootprintMap::new();
                while let Some(raw_lcsc) = access.next_key::<String>()? {
                    let lcsc = raw_lcsc.trim().to_ascii_uppercase();
                    if lcsc.is_empty() {
                        return Err(de::Error::custom(
                            "CPL check map contains empty LCSC part key",
                        ));
                    }
                    if map.contains_key(&lcsc) {
                        return Err(de::Error::custom(format!(
                            "CPL check map contains duplicate LCSC key '{lcsc}'"
                        )));
                    }
                    let pads = access.next_value_seed(PadMapSeed(&lcsc))?;
                    map.insert(lcsc, pads);
                }
                Ok(map)
            }
        }

        d.deserialize_map(CplMapVisitor).map(RawCplFootprintMap)
    }
}

fn validate_cpl_footprints(footprints: &CplFootprintMap) -> Result<ValidatedMap<'_>, String> {
    if footprints.is_empty() {
        return Err("CPL check map is empty".into());
    }
    let mut by_lcsc: ValidatedMap<'_> = BTreeMap::new();
    for (raw_lcsc, raw_pads) in footprints {
        let lcsc = raw_lcsc.trim().to_ascii_uppercase();
        if lcsc.is_empty() {
            return Err("CPL check map contains empty LCSC part key".into());
        }
        if by_lcsc.contains_key(&lcsc) {
            return Err(format!(
                "CPL check map contains duplicate LCSC key '{lcsc}'"
            ));
        }
        if raw_pads.is_empty() {
            return Err(format!("CPL check LCSC '{lcsc}' has empty pad map"));
        }
        let mut pads: BTreeMap<&str, Pt> = BTreeMap::new();
        for (raw_pad, &[px_mm, py_mm]) in raw_pads {
            let pad = raw_pad.trim();
            if pad.is_empty() {
                return Err(format!("CPL check LCSC '{lcsc}' contains empty pad name"));
            }
            if pads.contains_key(pad) {
                return Err(format!(
                    "CPL check LCSC '{lcsc}' contains duplicate pad '{pad}'"
                ));
            }
            if !px_mm.is_finite() || !py_mm.is_finite() {
                return Err(format!(
                    "CPL check LCSC '{lcsc}' pad '{pad}' has non-finite coordinate [{px_mm}, {py_mm}]"
                ));
            }
            if px_mm.abs() > MAX_CPL_PAD_MM || py_mm.abs() > MAX_CPL_PAD_MM {
                return Err(format!(
                    "CPL check LCSC '{lcsc}' pad '{pad}' coordinate [{px_mm}, {py_mm}] mm exceeds +/-{MAX_CPL_PAD_MM} mm"
                ));
            }
            pads.insert(pad, Pt::new(mm(px_mm), mm(py_mm)));
        }
        by_lcsc.insert(lcsc, pads);
    }
    Ok(by_lcsc)
}

/// Loads and validates a `--cpl-check` JSON map of LCSC library pad positions.
pub fn load_cpl_footprints(path: &Path) -> Result<CplFootprintMap, String> {
    let text = fs::read_to_string(path)
        .map_err(|e| format!("failed to read CPL check file '{}': {e}", path.display()))?;
    let RawCplFootprintMap(map) = serde_json::from_str(&text)
        .map_err(|e| format!("failed to parse CPL check JSON '{}': {e}", path.display()))?;
    validate_cpl_footprints(&map)?;
    Ok(map)
}

pub(crate) fn check_cpl_footprints_with(
    board: &BoardIr,
    fab: &FabConfig,
    footprints: &CplFootprintMap,
) -> Result<(), String> {
    let by_lcsc = validate_cpl_footprints(footprints)?;
    let active = active_cpl_placements(board, fab);
    let tol_nm = CPL_CHECK_TOL_NM as f64 + EPS_NM;
    let mut mismatches = Vec::new();

    for pl in active {
        let Some(lcsc_raw) = trim_nonempty(pl.lcsc.as_deref()) else {
            continue;
        };
        let lcsc = lcsc_raw.to_ascii_uppercase();
        let Some(ref_pads) = by_lcsc.get(&lcsc) else {
            continue;
        };
        let (cpl_pos, cpl_rot) = placement_cpl_pose(board, fab, pl)?;
        let Some(fp) = board.footprints.get(&pl.footprint) else {
            mismatches.push(format!(
                "  {} ({lcsc}): footprint '{}' not found",
                pl.refdes, pl.footprint
            ));
            continue;
        };
        // Bottom CPL rot is CCW from bottom (X-flipped); board frame flips Y, so 180 - cpl_rot aligns them.
        let board_rot = match pl.side {
            Side::Top => cpl_rot,
            Side::Bottom => 180.0 - cpl_rot,
        };

        for (&pad_name, &lib_pad_pt) in ref_pads {
            let Some(pred) =
                local_to_board_checked(lib_pad_pt, cpl_pos.x, cpl_pos.y, board_rot, pl.side)
            else {
                mismatches.push(format!(
                    "  {} ({lcsc}) pad '{pad_name}': predicted CPL position overflows i64",
                    pl.refdes
                ));
                continue;
            };
            let best = fp
                .pads
                .iter()
                .filter(|p| p.kind != PadKind::Npth && p.name == pad_name)
                .map(|pad| {
                    let shape = pad_to_world_shape(pad, pl, 0);
                    let center = shape.center();
                    (shape.dist_to_point(pred), center.dist(pred), center)
                })
                .min_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.total_cmp(&b.1)));
            let Some((best_edge_dist, _, best_center)) = best else {
                mismatches.push(format!(
                    "  {} ({lcsc}) pad '{pad_name}': pad not found on footprint '{}'",
                    pl.refdes, pl.footprint
                ));
                continue;
            };
            if best_edge_dist > tol_nm {
                mismatches.push(format!(
                    "  {} ({lcsc}) pad '{pad_name}': predicted ({:.4}, {:.4}) mm, expected pad center ({:.4}, {:.4}) mm, dist {:.4} mm from pad (tol {:.4} mm), cpl_rot={cpl_rot:.2} deg",
                    pl.refdes,
                    nm_to_mm(pred.x),
                    nm_to_mm(pred.y),
                    nm_to_mm(best_center.x),
                    nm_to_mm(best_center.y),
                    best_edge_dist / MM as f64,
                    nm_to_mm(CPL_CHECK_TOL_NM),
                ));
            }
        }
    }

    if !mismatches.is_empty() {
        let n = mismatches.len();
        let noun = if n == 1 { "mismatch" } else { "mismatches" };
        return Err(format!(
            "CPL check failed ({n} {noun}):\n{}",
            mismatches.join("\n")
        ));
    }
    Ok(())
}

/// Checks emitted CPL positions and rotations against assembly-library 0-deg pad coordinates.
pub fn check_cpl_footprints(
    board: &BoardIr,
    cfg: &FabOptions,
    footprints: &CplFootprintMap,
) -> Result<(), String> {
    let fab = resolve_fab_config(board, cfg);
    check_cpl_footprints_with(board, &fab, footprints)
}
