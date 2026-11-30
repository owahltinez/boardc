use std::collections::HashSet;
use std::fs;
use std::path::Path;

use clipper2_rust::{ClipType, EndType, JoinType, Paths64, inflate_paths_64};
use serde::{Deserialize, Serialize};

use crate::geom::{
    ensure_ccw, local_to_board, pad_drill_world_shape, point_in_polygon, polygon_area,
};
use crate::ir::{
    BBoxNm, BoardIr, FootprintDef, Graphic, Nm, Placement, PourPoly, Pt, Side, nm_to_mm,
};
use crate::shapes::{
    ResolvedShape, fp_pads_local_bbox, local_bbox_world_rect, polys_to_paths64,
    push_graphic_local_pts,
};
pub use crate::spec_validate::MAX_HEIGHT_NM;
use crate::step_brep::{
    StepHole, emit_extruded_cylinder_solid, emit_extruded_poly_solid, sanitize_ccw_ring,
};
use crate::step_writer::{StepAssembly, StepWriter, escape_step_str};
use crate::zone_scene::{boolean_op_to_pour_polys, paths_to_pour_polys, pour_poly_to_paths64};

const MIN_ANALYTIC_CLEAR_NM: f64 = 10_000.0;
const FALLBACK_DRILL_ARC_SEGS: usize = 6;
const PCB_GREEN_RGB: [f64; 3] = [0.08, 0.38, 0.18];

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StepOptions {
    pub include_drills: bool,
    pub include_vias: bool,
    pub include_dnp: bool,
    pub default_height_nm: Option<Nm>,
}

impl Default for StepOptions {
    fn default() -> Self {
        Self {
            include_drills: true,
            include_vias: false,
            include_dnp: false,
            default_height_nm: None,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StepSummary {
    pub board_thickness_mm: f64,
    pub board_solids: usize,
    pub cutout_count: usize,
    pub drill_count: usize,
    pub component_count: usize,
    pub skipped_components: usize,
    pub bbox_min_mm: [f64; 3],
    pub bbox_max_mm: [f64; 3],
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
enum DrillGeom {
    Circle(Pt, Nm),
    Slot(Pt, Pt, Nm),
}

impl DrillGeom {
    fn from_shape(shape: &ResolvedShape) -> Option<Self> {
        match *shape {
            ResolvedShape::Circle { center, radius } if radius > 0 => {
                Some(Self::Circle(center, radius))
            }
            ResolvedShape::Capsule { a, b, radius } if radius > 0 => Some(if a == b {
                Self::Circle(a, radius)
            } else if (a.x, a.y) <= (b.x, b.y) {
                Self::Slot(a, b, radius)
            } else {
                Self::Slot(b, a, radius)
            }),
            _ => None,
        }
    }

    fn as_shape(self) -> ResolvedShape {
        match self {
            Self::Circle(center, radius) => ResolvedShape::Circle { center, radius },
            Self::Slot(a, b, radius) => ResolvedShape::Capsule { a, b, radius },
        }
    }

    fn to_step_hole(self) -> StepHole {
        match self {
            Self::Circle(center, radius_nm) => StepHole::Circle { center, radius_nm },
            Self::Slot(a, b, radius_nm) => StepHole::Slot { a, b, radius_nm },
        }
    }

    fn strictly_inside_region(self, reg: &PourPoly) -> bool {
        let shape = self.as_shape();
        let ok = |ring: &[Pt], want: bool| {
            let inside = match self {
                Self::Circle(c, _) => point_in_polygon(c, ring) == want,
                Self::Slot(a, b, _) => {
                    point_in_polygon(a, ring) == want && point_in_polygon(b, ring) == want
                }
            };
            inside && shape.dist_to_polygon_edge(ring) >= MIN_ANALYTIC_CLEAR_NM
        };
        ok(&reg.outer, true) && reg.holes.iter().all(|h| ok(h, false))
    }
}

fn collect_drills(board: &BoardIr, cfg: &StepOptions) -> Vec<DrillGeom> {
    let mut drills = Vec::new();
    let mut seen = HashSet::new();
    if cfg.include_drills {
        for pl in &board.placements {
            if let Some(fp) = board.footprints.get(&pl.footprint) {
                for pad in &fp.pads {
                    if let Some(shape) = pad_drill_world_shape(pad, pl)
                        && let Some(d) = DrillGeom::from_shape(&shape)
                        && seen.insert(d)
                    {
                        drills.push(d);
                    }
                }
            }
        }
    }
    if cfg.include_vias {
        let cu_layers = board.copper_layer_names();
        for via in &board.vias {
            if via.drill / 2 > 0 && via.is_through_hole(&cu_layers, &board.layers) {
                let d = DrillGeom::Circle(via.pos, via.drill / 2);
                if seen.insert(d) {
                    drills.push(d);
                }
            }
        }
    }
    drills
}

fn has_pinch_vertex(reg: &PourPoly) -> bool {
    let mut seen = HashSet::new();
    std::iter::once(&reg.outer)
        .chain(&reg.holes)
        .filter_map(|r| sanitize_ccw_ring(r))
        .flatten()
        .any(|p| !seen.insert(p))
}

fn diff_without_pinches(subj: &Paths64, clips: &Paths64) -> Vec<PourPoly> {
    let regions = boolean_op_to_pour_polys(ClipType::Difference, subj, clips);
    if !clips.is_empty() && regions.iter().any(has_pinch_vertex) {
        let inflated = inflate_paths_64(clips, 100.0, JoinType::Miter, EndType::Polygon, 2.0, 1.0);
        return boolean_op_to_pour_polys(ClipType::Difference, subj, &inflated);
    }
    regions
}

fn partition_drills(regions: &mut Vec<PourPoly>, drills: &[DrillGeom]) -> Vec<Vec<StepHole>> {
    let mut analytic = Vec::new();
    let mut pending_clips = Vec::new();
    for &d in drills {
        if regions.iter().any(|r| d.strictly_inside_region(r))
            && analytic.iter().all(|a: &DrillGeom| {
                d.as_shape().dist_to_shape(&a.as_shape()) >= MIN_ANALYTIC_CLEAR_NM
            })
        {
            analytic.push(d);
        } else {
            pending_clips.push(d.as_shape().to_polygon(FALLBACK_DRILL_ARC_SEGS));
        }
    }
    while !pending_clips.is_empty() {
        let subj: Paths64 = regions.iter().flat_map(pour_poly_to_paths64).collect();
        *regions = diff_without_pinches(&subj, &polys_to_paths64(&pending_clips));
        pending_clips.clear();
        analytic.retain(|d| {
            let keep = regions.iter().any(|r| d.strictly_inside_region(r));
            if !keep {
                pending_clips.push(d.as_shape().to_polygon(FALLBACK_DRILL_ARC_SEGS));
            }
            keep
        });
    }
    let mut out = vec![Vec::new(); regions.len()];
    for d in analytic {
        if let Some(ri) = regions.iter().position(|r| d.strictly_inside_region(r)) {
            out[ri].push(d.to_step_hole());
        }
    }
    out
}

fn component_rgb(refdes: &str) -> [f64; 3] {
    let mut buf = [0u8; 4];
    let mut n = 0;
    for b in refdes.bytes().take_while(u8::is_ascii_alphabetic) {
        if n == buf.len() {
            return [0.35, 0.38, 0.42];
        }
        buf[n] = b.to_ascii_uppercase();
        n += 1;
    }
    match &buf[..n] {
        b"U" | b"IC" | b"Q" | b"D" => [0.18, 0.19, 0.21],
        b"C" => [0.72, 0.56, 0.34],
        b"R" => [0.22, 0.24, 0.28],
        b"L" | b"FB" => [0.42, 0.44, 0.48],
        b"J" | b"P" | b"H" | b"CN" => [0.55, 0.58, 0.62],
        _ => [0.35, 0.38, 0.42],
    }
}

fn extend_bbox(bbox: &mut ([f64; 3], [f64; 3]), x: f64, y: f64, z: [f64; 2]) {
    bbox.0[0] = bbox.0[0].min(x);
    bbox.0[1] = bbox.0[1].min(y);
    bbox.0[2] = bbox.0[2].min(z[0]);
    bbox.1[0] = bbox.1[0].max(x);
    bbox.1[1] = bbox.1[1].max(y);
    bbox.1[2] = bbox.1[2].max(z[1]);
}

enum ComponentBody {
    Cylinder { center: Pt, radius_nm: Nm },
    Polys(Vec<PourPoly>),
}

fn simplify_world_poly(pts: &[Pt], pl: &Placement) -> Vec<PourPoly> {
    let mut world: Vec<Pt> = pts
        .iter()
        .map(|&p| local_to_board(p, pl.pos.x, pl.pos.y, pl.rot_deg, pl.side))
        .collect();
    ensure_ccw(&mut world);
    paths_to_pour_polys(&polys_to_paths64(&[world]))
}

fn rect_body(bb: BBoxNm, pl: &Placement) -> ComponentBody {
    ComponentBody::Polys(vec![PourPoly {
        outer: local_bbox_world_rect(bb, pl),
        holes: Vec::new(),
    }])
}

fn extract_component_body(fp: &FootprintDef, pl: &Placement) -> Option<ComponentBody> {
    let (mut fab_count, mut first_fab, mut fab_pts) = (0usize, None, Vec::new());
    for g in &fp.graphics {
        if g.layer() == "F.Fab" && !matches!(g, Graphic::Text { .. }) {
            fab_count += 1;
            first_fab.get_or_insert(g);
            push_graphic_local_pts(g, &mut fab_pts, false);
        }
    }
    let poly_body = |pts: &[Pt]| {
        let polys = simplify_world_poly(pts, pl);
        (!polys.is_empty()).then_some(ComponentBody::Polys(polys))
    };
    if fab_count == 1
        && let Some(g) = first_fab
    {
        match g {
            Graphic::Circle { center, radius, .. } if *radius > 0 => {
                return Some(ComponentBody::Cylinder {
                    center: local_to_board(*center, pl.pos.x, pl.pos.y, pl.rot_deg, pl.side),
                    radius_nm: *radius,
                });
            }
            Graphic::Poly { verts, .. }
                if verts.len() >= 3
                    && polygon_area(verts) > 0.0
                    && let Some(b) = poly_body(verts) =>
            {
                return Some(b);
            }
            _ => {}
        }
    }
    if let Some(bb) = (!fab_pts.is_empty())
        .then(|| BBoxNm::from_pts(&fab_pts))
        .filter(|b| b.min_x < b.max_x && b.min_y < b.max_y)
    {
        return Some(rect_body(bb, pl));
    }
    if !fp.courtyard.is_empty()
        && let Some(b) = poly_body(&fp.courtyard)
    {
        return Some(b);
    }
    fp_pads_local_bbox(fp)
        .filter(|b| b.min_x < b.max_x && b.min_y < b.max_y)
        .map(|bb| rect_body(bb, pl))
}

fn unique_part_name(raw: &str, used_escaped: &mut HashSet<String>) -> String {
    let base = if raw.trim().is_empty() { "COMP" } else { raw };
    std::iter::once(base.to_string())
        .chain((2usize..).map(|i| format!("{base}_{i}")))
        .find(|c| used_escaped.insert(escape_step_str(c)))
        .unwrap()
}

fn emit_pour_solids(
    w: &mut StepWriter,
    base_name: &str,
    polys: &[PourPoly],
    extra_holes: &[Vec<StepHole>],
    z: [f64; 2],
    rgb: [f64; 3],
    bbox: &mut ([f64; 3], [f64; 3]),
) -> Vec<u32> {
    let mut solids = Vec::new();
    for (i, p) in polys.iter().enumerate() {
        let mut holes: Vec<StepHole> = p.holes.iter().cloned().map(StepHole::Poly).collect();
        if let Some(extra) = extra_holes.get(i) {
            holes.extend(extra.iter().cloned());
        }
        let sname = if polys.len() == 1 {
            base_name.to_string()
        } else {
            format!("{base_name}_{}", i + 1)
        };
        let Some(sid) = emit_extruded_poly_solid(w, &sname, &p.outer, &holes, z[0], z[1]) else {
            continue;
        };
        w.style_solid(sid, rgb);
        for &pt in &p.outer {
            extend_bbox(bbox, nm_to_mm(pt.x), nm_to_mm(pt.y), z);
        }
        solids.push(sid);
    }
    solids
}

fn ccw_copy(pts: &[Pt]) -> Vec<Pt> {
    let mut out = pts.to_vec();
    ensure_ccw(&mut out);
    out
}

pub fn render_board_step(
    board: &BoardIr,
    cfg: &StepOptions,
) -> Result<(String, StepSummary), String> {
    if let Some(h) = cfg.default_height_nm
        && !(1..=MAX_HEIGHT_NM).contains(&h)
    {
        return Err(format!(
            "STEP default_height_nm ({h}) must be in [1, {MAX_HEIGHT_NM}]"
        ));
    }
    if board.outline.len() < 3 || polygon_area(&board.outline) <= 0.0 {
        return Err(
            "STEP export requires a board outline with >= 3 vertices and non-zero area".into(),
        );
    }
    let board_thickness_mm = nm_to_mm(board.effective_board_thickness_nm());

    let outline_ccw = ccw_copy(&board.outline);
    let valid_cutouts: Vec<Vec<Pt>> = board
        .cutouts
        .iter()
        .filter(|c| c.len() >= 3 && polygon_area(c) > 0.0)
        .map(|c| ccw_copy(c))
        .collect();
    let cutout_count = valid_cutouts.len();
    let mut regions = diff_without_pinches(
        &polys_to_paths64(&[outline_ccw]),
        &polys_to_paths64(&valid_cutouts),
    );
    if regions.is_empty() {
        return Err("STEP export: board outline has no remaining area after cutouts".into());
    }
    let drills = collect_drills(board, cfg);
    let drill_count = drills.len();
    let region_drills = partition_drills(&mut regions, &drills);
    if regions.is_empty() {
        return Err("STEP export: board has no remaining area after drills".into());
    }

    let root_name = if board.name.trim().is_empty() {
        "BOARD"
    } else {
        board.name.as_str()
    };
    let mut asm = StepAssembly::new(root_name);
    let mut used_names = HashSet::from([escape_step_str(root_name)]);
    let pcb_part_name = unique_part_name("PCB", &mut used_names);
    let mut bbox = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    let pcb_solids = emit_pour_solids(
        &mut asm.writer,
        &pcb_part_name,
        &regions,
        &region_drills,
        [0.0, board_thickness_mm],
        PCB_GREEN_RGB,
        &mut bbox,
    );
    let board_solids = pcb_solids.len();
    if board_solids == 0 {
        return Err("STEP export: failed to generate PCB solid".into());
    }
    asm.add_part(&pcb_part_name, &pcb_solids);
    let (mut component_count, mut skipped_components) = (0usize, 0usize);
    for pl in &board.placements {
        if pl.dnp && !cfg.include_dnp {
            continue;
        }
        let Some(h_nm) = board
            .effective_placement_height_nm(pl)
            .or(cfg.default_height_nm)
        else {
            skipped_components += 1;
            continue;
        };
        if h_nm <= 0 {
            continue;
        }
        let Some(body) = board
            .footprints
            .get(&pl.footprint)
            .and_then(|fp| extract_component_body(fp, pl))
        else {
            skipped_components += 1;
            continue;
        };
        let z = match pl.side {
            Side::Top => [board_thickness_mm, board_thickness_mm + nm_to_mm(h_nm)],
            Side::Bottom => [-nm_to_mm(h_nm), 0.0],
        };
        let part_name = unique_part_name(&pl.refdes, &mut used_names);
        let rgb = component_rgb(&pl.refdes);
        let solids = match body {
            ComponentBody::Cylinder { center, radius_nm } => emit_extruded_cylinder_solid(
                &mut asm.writer,
                &part_name,
                center,
                radius_nm,
                z[0],
                z[1],
            )
            .map(|sid| {
                asm.writer.style_solid(sid, rgb);
                let (cx, cy, r) = (nm_to_mm(center.x), nm_to_mm(center.y), nm_to_mm(radius_nm));
                extend_bbox(&mut bbox, cx - r, cy - r, z);
                extend_bbox(&mut bbox, cx + r, cy + r, z);
                vec![sid]
            })
            .unwrap_or_default(),
            ComponentBody::Polys(polys) => {
                emit_pour_solids(&mut asm.writer, &part_name, &polys, &[], z, rgb, &mut bbox)
            }
        };
        if solids.is_empty() {
            skipped_components += 1;
        } else {
            asm.add_part(&part_name, &solids);
            component_count += 1;
        }
    }

    Ok((
        asm.finish(),
        StepSummary {
            board_thickness_mm,
            board_solids,
            cutout_count,
            drill_count,
            component_count,
            skipped_components,
            bbox_min_mm: bbox.0,
            bbox_max_mm: bbox.1,
        },
    ))
}

pub fn export_board_step(
    board: &BoardIr,
    out_path: &Path,
    cfg: &StepOptions,
) -> Result<StepSummary, String> {
    let (step_text, summary) = render_board_step(board, cfg)?;
    if let Some(parent) = out_path.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent)
            .map_err(|e| format!("failed to create dir '{}': {e}", parent.display()))?;
    }
    fs::write(out_path, step_text)
        .map_err(|e| format!("failed to write STEP '{}': {e}", out_path.display()))?;
    Ok(summary)
}
