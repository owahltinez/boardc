use std::collections::HashMap;
use std::f64::consts::TAU;
use std::fs::File;
use std::io::BufReader;
use std::path::Path;

use clipper2_rust::{ClipType, FillRule, Path64, Paths64, difference_64, union_64};
use gerber_types::{
    Aperture, ApertureMacro, Command as GCmd, Coordinates, DCode, ExtendedCode, FunctionCode,
    GCode, MacroBoolean, MacroContent, MacroDecimal, Operation, OutlinePrimitive, Polarity, Unit,
};

use crate::geom::{ensure_ccw, pts_to_path64, sin_cos_deg};
use crate::ir::{BBoxNm, Nm, Pt};
use crate::poly_index::IndexedPour;
use crate::shapes::{capsule_poly, circle_poly, oval_poly, rect_poly};
use crate::verify::GerberFileCheck;
use crate::verify_excellon::GerberIsland;
use crate::zone_scene::{boolean_op_to_pour_polys, paths_to_pour_polys};

fn unit_scale_to_nm(unit: Option<Unit>) -> f64 {
    match unit {
        Some(Unit::Inches) => 25_400_000.0,
        _ => 1_000_000.0,
    }
}

fn coord_to_pt(c: &Coordinates, prev: Pt, scale_nm: f64) -> Pt {
    let x =
        c.x.map(|v| (f64::from(v) * scale_nm).round() as Nm)
            .unwrap_or(prev.x);
    let y =
        c.y.map(|v| (f64::from(v) * scale_nm).round() as Nm)
            .unwrap_or(prev.y);
    Pt::new(x, y)
}

fn mm_to_nm_scaled(v: f64, scale_nm: f64) -> Nm {
    (v * scale_nm).round() as Nm
}

fn outline_local_pts(out: &OutlinePrimitive, scale_nm: f64) -> Vec<Pt> {
    if matches!(out.exposure, MacroBoolean::Value(false)) {
        return Vec::new();
    }
    let angle = match out.angle {
        MacroDecimal::Value(a) if a.is_finite() => a,
        MacroDecimal::Value(_) => return Vec::new(),
        _ => 0.0,
    };
    let (s, c) = sin_cos_deg(angle);
    let mut pts = Vec::with_capacity(out.points.len());
    for (mx, my) in &out.points {
        let (MacroDecimal::Value(x), MacroDecimal::Value(y)) = (mx, my) else {
            return Vec::new();
        };
        if !x.is_finite() || !y.is_finite() {
            return Vec::new();
        }
        pts.push(Pt::new(
            mm_to_nm_scaled(x * c - y * s, scale_nm),
            mm_to_nm_scaled(x * s + y * c, scale_nm),
        ));
    }
    pts
}

fn aperture_local_bbox(
    ap: &Aperture,
    macros: &HashMap<String, ApertureMacro>,
    scale_nm: f64,
) -> Option<BBoxNm> {
    match ap {
        Aperture::Circle(c) => {
            if !c.diameter.is_finite() {
                return None;
            }
            let r = mm_to_nm_scaled(c.diameter * 0.5, scale_nm).max(0);
            Some(BBoxNm::new(-r, -r, r, r))
        }
        Aperture::Rectangle(r) | Aperture::Obround(r) => {
            if !r.x.is_finite() || !r.y.is_finite() {
                return None;
            }
            let rx = mm_to_nm_scaled(r.x * 0.5, scale_nm).max(0);
            let ry = mm_to_nm_scaled(r.y * 0.5, scale_nm).max(0);
            Some(BBoxNm::new(-rx, -ry, rx, ry))
        }
        Aperture::Polygon(p) => {
            let rot_deg = p.rotation.unwrap_or(0.0);
            if !p.diameter.is_finite() || !rot_deg.is_finite() {
                return None;
            }
            let n = (p.vertices as usize).clamp(3, 64);
            let r = (p.diameter * 0.5).max(0.0);
            let rot = rot_deg.to_radians();
            (0..n)
                .map(|k| {
                    let theta = rot + TAU * (k as f64) / (n as f64);
                    let (s, c) = theta.sin_cos();
                    let pt = Pt::new(
                        mm_to_nm_scaled(r * c, scale_nm),
                        mm_to_nm_scaled(r * s, scale_nm),
                    );
                    BBoxNm::from_pt(pt, 0)
                })
                .reduce(BBoxNm::union)
        }
        Aperture::Macro(name, _) => {
            let am = macros.get(name)?;
            am.content
                .iter()
                .filter_map(|item| match item {
                    MacroContent::Outline(out) => {
                        let pts = outline_local_pts(out, scale_nm);
                        (!pts.is_empty()).then(|| BBoxNm::from_pts(&pts))
                    }
                    _ => None,
                })
                .reduce(BBoxNm::union)
        }
    }
}

fn flash_to_path64(
    ap: &Aperture,
    pt: Pt,
    macros: &HashMap<String, ApertureMacro>,
    scale_nm: f64,
) -> Option<Path64> {
    let mut verts = match ap {
        Aperture::Circle(c) => {
            circle_poly(pt, mm_to_nm_scaled(c.diameter * 0.5, scale_nm).max(1), 16)
        }
        Aperture::Rectangle(r) => rect_poly(
            mm_to_nm_scaled(r.x, scale_nm).max(1),
            mm_to_nm_scaled(r.y, scale_nm).max(1),
        )
        .into_iter()
        .map(|p| Pt::new(pt.x + p.x, pt.y + p.y))
        .collect(),
        Aperture::Obround(r) => oval_poly(
            mm_to_nm_scaled(r.x, scale_nm).max(1),
            mm_to_nm_scaled(r.y, scale_nm).max(1),
            8,
        )
        .into_iter()
        .map(|p| Pt::new(pt.x + p.x, pt.y + p.y))
        .collect(),
        Aperture::Polygon(p) => circle_poly(
            pt,
            mm_to_nm_scaled(p.diameter * 0.5, scale_nm).max(1),
            (p.vertices as usize).clamp(3, 64),
        ),
        Aperture::Macro(name, _) => {
            let am = macros.get(name)?;
            let mut verts = am.content.iter().find_map(|item| match item {
                MacroContent::Outline(out) => {
                    let pts = outline_local_pts(out, scale_nm);
                    (!pts.is_empty()).then_some(pts)
                }
                _ => None,
            })?;
            for p in &mut verts {
                *p = Pt::new(pt.x.saturating_add(p.x), pt.y.saturating_add(p.y));
            }
            if verts.len() > 1 && verts.first() == verts.last() {
                verts.pop();
            }
            if verts.len() < 3 {
                return None;
            }
            verts
        }
    };
    ensure_ccw(&mut verts);
    Some(pts_to_path64(&verts))
}

fn stroke_to_path64(
    ap: &Aperture,
    a: Pt,
    b: Pt,
    macros: &HashMap<String, ApertureMacro>,
    scale_nm: f64,
) -> Option<Path64> {
    if a == b {
        return flash_to_path64(ap, a, macros, scale_nm);
    }
    let radius = match ap {
        Aperture::Circle(c) => mm_to_nm_scaled(c.diameter * 0.5, scale_nm).max(1),
        Aperture::Rectangle(r) | Aperture::Obround(r) => {
            mm_to_nm_scaled(r.x.min(r.y) * 0.5, scale_nm).max(1)
        }
        Aperture::Polygon(p) => mm_to_nm_scaled(p.diameter * 0.5, scale_nm).max(1),
        Aperture::Macro(_, _) => 10_000,
    };
    let mut verts = capsule_poly(a, b, radius, 8);
    ensure_ccw(&mut verts);
    Some(pts_to_path64(&verts))
}

fn update_bbox(bbox: &mut Option<BBoxNm>, pt: Pt, ext: BBoxNm) {
    let b = BBoxNm::new(
        pt.x.saturating_add(ext.min_x),
        pt.y.saturating_add(ext.min_y),
        pt.x.saturating_add(ext.max_x),
        pt.y.saturating_add(ext.max_y),
    );
    *bbox = Some(match *bbox {
        Some(prev) => prev.union(b),
        None => b,
    });
}

fn failed_gerber_check(
    path: &Path,
    parse_errors: usize,
    command_count: usize,
    msg: String,
) -> (GerberFileCheck, Vec<GerberIsland>) {
    (
        GerberFileCheck {
            file: path.to_path_buf(),
            parse_errors,
            command_count,
            within_bounds: false,
            bbox_nm: None,
            error: Some(msg),
        },
        Vec::new(),
    )
}

fn push_polarity(
    p: Path64,
    polarity: Polarity,
    dark_batch: &mut Paths64,
    clear_batch: &mut Paths64,
) {
    if polarity == Polarity::Dark {
        dark_batch.push(p);
    } else {
        clear_batch.push(p);
    }
}

fn flush_region_poly(
    region_pts: &mut Vec<Pt>,
    collect_copper: bool,
    polarity: Polarity,
    bbox: &mut Option<BBoxNm>,
    dark_batch: &mut Paths64,
    clear_batch: &mut Paths64,
) {
    let mut poly = std::mem::take(region_pts);
    if poly.first() == poly.last() {
        poly.pop();
    }
    if poly.len() < 3 {
        return;
    }
    if polarity == Polarity::Dark {
        update_bbox(bbox, Pt::new(0, 0), BBoxNm::from_pts(&poly));
    }
    if collect_copper {
        ensure_ccw(&mut poly);
        push_polarity(pts_to_path64(&poly), polarity, dark_batch, clear_batch);
    }
}

pub(crate) fn parse_gerber_file(
    path: &Path,
    layer_name: Option<&str>,
    collect_copper: bool,
    outline_bbox: BBoxNm,
    tol_nm: Nm,
) -> (GerberFileCheck, Vec<GerberIsland>) {
    let file = match File::open(path) {
        Ok(f) => f,
        Err(e) => {
            return failed_gerber_check(
                path,
                1,
                0,
                format!("failed to open '{}': {e}", path.display()),
            );
        }
    };
    let doc = match gerber_parser::parse(BufReader::new(file)) {
        Ok(d) => d,
        Err((_partial, err)) => {
            return failed_gerber_check(
                path,
                1,
                0,
                format!("parse error in '{}': {err}", path.display()),
            );
        }
    };

    let parse_errors = doc.errors().len();
    if parse_errors > 0 {
        let first = doc.errors()[0].to_string();
        return failed_gerber_check(
            path,
            parse_errors,
            doc.commands.len(),
            format!("gerber errors in '{}': {first}", path.display()),
        );
    }
    if doc.units.is_none() || doc.format_specification.is_none() {
        return failed_gerber_check(
            path,
            0,
            doc.commands.len(),
            format!("missing units or format spec in '{}'", path.display()),
        );
    }

    let scale_nm = unit_scale_to_nm(doc.units);
    let mut macros: HashMap<String, ApertureMacro> = HashMap::new();
    let mut apertures = doc.apertures.clone();
    let mut cur_pt = Pt::new(0, 0);
    let mut cur_ap: Option<i32> = None;
    let mut cur_ext: Option<BBoxNm> = None;
    let resolve_ext = |code: Option<i32>,
                       apertures: &HashMap<i32, Aperture>,
                       macros: &HashMap<String, ApertureMacro>| {
        code.and_then(|c| apertures.get(&c))
            .and_then(|ap| aperture_local_bbox(ap, macros, scale_nm))
    };
    let mut polarity = Polarity::Dark;
    let mut in_region = false;
    let mut region_pts: Vec<Pt> = Vec::new();
    let mut bbox: Option<BBoxNm> = None;

    let mut copper_paths = Paths64::new();
    let mut dark_batch = Paths64::new();
    let mut clear_batch = Paths64::new();

    for cmd in doc.commands() {
        match cmd {
            GCmd::ExtendedCode(ExtendedCode::ApertureMacro(am)) => {
                macros.insert(am.name.clone(), am.clone());
                cur_ext = resolve_ext(cur_ap, &apertures, &macros);
            }
            GCmd::ExtendedCode(ExtendedCode::ApertureDefinition(def)) => {
                apertures.insert(def.code, def.aperture.clone());
                if cur_ap == Some(def.code) {
                    cur_ext = resolve_ext(cur_ap, &apertures, &macros);
                }
            }
            GCmd::ExtendedCode(ExtendedCode::LoadPolarity(pol)) => {
                if *pol != polarity {
                    if collect_copper {
                        if polarity == Polarity::Dark && !dark_batch.is_empty() {
                            copper_paths = union_64(&copper_paths, &dark_batch, FillRule::NonZero);
                            dark_batch.clear();
                        } else if polarity == Polarity::Clear && !clear_batch.is_empty() {
                            copper_paths =
                                difference_64(&copper_paths, &clear_batch, FillRule::NonZero);
                            clear_batch.clear();
                        }
                    }
                    polarity = *pol;
                }
            }
            GCmd::FunctionCode(FunctionCode::GCode(GCode::RegionMode(on))) => {
                if *on {
                    in_region = true;
                    region_pts.clear();
                } else {
                    flush_region_poly(
                        &mut region_pts,
                        collect_copper,
                        polarity,
                        &mut bbox,
                        &mut dark_batch,
                        &mut clear_batch,
                    );
                    in_region = false;
                }
            }
            GCmd::FunctionCode(FunctionCode::DCode(DCode::SelectAperture(code))) => {
                cur_ap = Some(*code);
                cur_ext = resolve_ext(cur_ap, &apertures, &macros);
            }
            GCmd::FunctionCode(FunctionCode::DCode(DCode::Operation(op))) => match op {
                Operation::Move(coords_opt) => {
                    if let Some(c) = coords_opt {
                        cur_pt = coord_to_pt(c, cur_pt, scale_nm);
                    }
                    if in_region {
                        flush_region_poly(
                            &mut region_pts,
                            collect_copper,
                            polarity,
                            &mut bbox,
                            &mut dark_batch,
                            &mut clear_batch,
                        );
                        region_pts.push(cur_pt);
                    }
                }
                Operation::Interpolate(coords_opt, _) => {
                    let prev = cur_pt;
                    if let Some(c) = coords_opt {
                        cur_pt = coord_to_pt(c, cur_pt, scale_nm);
                    }
                    if in_region {
                        if region_pts.is_empty() {
                            region_pts.push(prev);
                        }
                        if region_pts.last() != Some(&cur_pt) {
                            region_pts.push(cur_pt);
                        }
                    } else {
                        if polarity == Polarity::Dark
                            && let Some(ext) = cur_ext
                        {
                            update_bbox(&mut bbox, prev, ext);
                            update_bbox(&mut bbox, cur_pt, ext);
                        }
                        if collect_copper
                            && let Some(ap) = cur_ap.and_then(|c| apertures.get(&c))
                            && let Some(p) = stroke_to_path64(ap, prev, cur_pt, &macros, scale_nm)
                        {
                            push_polarity(p, polarity, &mut dark_batch, &mut clear_batch);
                        }
                    }
                }
                Operation::Flash(coords_opt) => {
                    if let Some(c) = coords_opt {
                        cur_pt = coord_to_pt(c, cur_pt, scale_nm);
                    }
                    if polarity == Polarity::Dark
                        && let Some(ext) = cur_ext
                    {
                        update_bbox(&mut bbox, cur_pt, ext);
                    }
                    if collect_copper
                        && let Some(ap) = cur_ap.and_then(|c| apertures.get(&c))
                        && let Some(p) = flash_to_path64(ap, cur_pt, &macros, scale_nm)
                    {
                        push_polarity(p, polarity, &mut dark_batch, &mut clear_batch);
                    }
                }
            },
            _ => {}
        }
    }

    let mut islands = Vec::new();
    if collect_copper {
        let pour_polys = match polarity {
            Polarity::Dark if !dark_batch.is_empty() => {
                if copper_paths.is_empty() {
                    paths_to_pour_polys(&dark_batch)
                } else {
                    boolean_op_to_pour_polys(ClipType::Union, &copper_paths, &dark_batch)
                }
            }
            Polarity::Clear if !clear_batch.is_empty() => {
                boolean_op_to_pour_polys(ClipType::Difference, &copper_paths, &clear_batch)
            }
            _ => paths_to_pour_polys(&copper_paths),
        };
        let layer = layer_name.unwrap_or("F.Cu");
        for poly in pour_polys {
            islands.push(GerberIsland {
                layer: layer.to_string(),
                indexed: IndexedPour::new(&poly),
            });
        }
    }

    let expanded = outline_bbox.expand(tol_nm);
    let within_bounds = bbox.is_none_or(|b| {
        b.min_x >= expanded.min_x
            && b.max_x <= expanded.max_x
            && b.min_y >= expanded.min_y
            && b.max_y <= expanded.max_y
    });
    let err = (!within_bounds).then(|| {
        format!(
            "geometry in '{}' exceeds board outline bounds {:?} (tol {:.3}mm)",
            path.display(),
            bbox,
            tol_nm as f64 / 1e6
        )
    });

    (
        GerberFileCheck {
            file: path.to_path_buf(),
            parse_errors: 0,
            command_count: doc.commands.len(),
            within_bounds,
            bbox_nm: bbox,
            error: err,
        },
        islands,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use gerber_types::{Circle, CirclePrimitive, OutlinePrimitive, Polygon, Rectangular};

    fn outline(exposure: bool, angle: f64, pts: &[(f64, f64)]) -> OutlinePrimitive {
        OutlinePrimitive {
            exposure: MacroBoolean::Value(exposure),
            points: pts
                .iter()
                .map(|&(x, y)| (MacroDecimal::Value(x), MacroDecimal::Value(y)))
                .collect(),
            angle: MacroDecimal::Value(angle),
        }
    }

    #[test]
    fn aperture_local_bbox_covers_all_variants_and_all_clear_macro() {
        let s = 1_000_000.0;
        let none_map = HashMap::new();
        assert_eq!(
            aperture_local_bbox(&Aperture::Circle(Circle::new(2.5)), &none_map, s),
            Some(BBoxNm::new(-1_250_000, -1_250_000, 1_250_000, 1_250_000))
        );
        assert_eq!(
            aperture_local_bbox(&Aperture::Circle(Circle::new(f64::NAN)), &none_map, s),
            None
        );
        assert_eq!(
            aperture_local_bbox(
                &Aperture::Rectangle(Rectangular::new(1.0, 4.0)),
                &none_map,
                s
            ),
            Some(BBoxNm::new(-500_000, -2_000_000, 500_000, 2_000_000))
        );
        assert_eq!(
            aperture_local_bbox(&Aperture::Obround(Rectangular::new(3.0, 1.2)), &none_map, s),
            Some(BBoxNm::new(-1_500_000, -600_000, 1_500_000, 600_000))
        );
        let d = (std::f64::consts::FRAC_1_SQRT_2 * s).round() as Nm;
        assert_eq!(
            aperture_local_bbox(
                &Aperture::Polygon(Polygon::new(2.0, 4).with_rotation(45.0)),
                &none_map,
                s
            ),
            Some(BBoxNm::new(-d, -d, d, d))
        );

        let mut macros = HashMap::new();
        let am = ApertureMacro::new("M_ROT")
            .add_content(outline(
                false,
                0.0,
                &[(-10.0, -10.0), (10.0, 10.0), (-10.0, -10.0)],
            ))
            .add_content(outline(
                true,
                90.0,
                &[
                    (-0.5, -2.0),
                    (0.5, -2.0),
                    (0.5, 0.2),
                    (-0.5, 0.2),
                    (-0.5, -2.0),
                ],
            ))
            .add_content(CirclePrimitive::new(MacroDecimal::Value(0.2)));
        macros.insert("M_ROT".into(), am);
        assert_eq!(
            aperture_local_bbox(&Aperture::Macro("M_ROT".into(), None), &macros, s),
            Some(BBoxNm::new(-200_000, -500_000, 2_000_000, 500_000))
        );
        macros.insert(
            "M_CLEAR".into(),
            ApertureMacro::new("M_CLEAR").add_content(outline(
                false,
                0.0,
                &[(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, -1.0)],
            )),
        );
        assert_eq!(
            aperture_local_bbox(&Aperture::Macro("M_CLEAR".into(), None), &macros, s),
            None
        );
    }

    #[test]
    fn parse_gerber_file_ignores_d02_move_and_clear_polarity_for_bbox() {
        let dir = std::env::temp_dir().join(format!("boardc_vg_unit_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let gbr = dir.join("polarity_move.gbr");
        let content = concat!(
            "%FSLAX46Y46*%\n%MOMM*%\n%ADD10C,1.0*%\n%LPD*%\nD10*\n",
            "X2000000Y2000000D03*\nX50000000Y50000000D02*\n%LPC*%\n",
            "X50000000Y50000000D03*\nG36*\nX40000000Y40000000D02*\n",
            "X60000000Y40000000D01*\nX60000000Y60000000D01*\nX40000000Y40000000D01*\nG37*\n",
            "%LPD*%\nG36*\nX3000000Y3000000D02*\n",
            "X4000000Y3000000D01*\nX4000000Y4000000D01*\nX3000000Y3000000D01*\nG37*\nM02*\n",
        );
        std::fs::write(&gbr, content).unwrap();
        let outline = BBoxNm::new(0, 0, 10_000_000, 10_000_000);
        let (chk, islands) = parse_gerber_file(&gbr, Some("F.Cu"), false, outline, 0);
        assert!(
            chk.within_bounds,
            "unexpected bounds error: {:?}",
            chk.error
        );
        assert!(islands.is_empty());
        assert_eq!(
            chk.bbox_nm,
            Some(BBoxNm::new(1_500_000, 1_500_000, 4_000_000, 4_000_000))
        );
        let _ = std::fs::remove_dir_all(&dir);
    }
}
