use std::collections::{BTreeMap, HashMap, HashSet};
use std::fs;
use std::path::PathBuf;
use std::process::Command;

use boardc::drc::{Severity, ViolationKind, check_board_drc};
use boardc::fab::{FabManifest, FabOptions, export_fab};
use boardc::ir::{
    BoardIr, BoardSpec, DesignRules, FootprintDef, FootprintSpec, Graphic, Keepout, KeepoutKind,
    LayerDef, LayerKind, Nm, PadDef, PadKind, PadShape, Placement, Pt, Side, Stackup,
    load_board_json, load_spec_file, mm, save_board_json,
};
use boardc::kicad_export::export_kicad_pcb;
use boardc::kicad_io::import_kicad_pcb;
use boardc::place::{PlaceOptions, legalize_placement};
use boardc::preflight::run_preflight;
use boardc::step::{MAX_HEIGHT_NM, StepOptions, StepSummary, render_board_step};

fn fresh_tmp_dir(tag: &str) -> PathBuf {
    static SEQ: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
    let n = SEQ.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let dir =
        std::env::temp_dir().join(format!("boardc_step3d_{tag}_{}_{}", std::process::id(), n));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

fn boardc_bin() -> &'static str {
    env!("CARGO_BIN_EXE_boardc")
}

fn chip_spec(pkg: &str, height_nm: Option<Nm>) -> FootprintSpec {
    FootprintSpec::Chip2Pin {
        package: pkg.into(),
        height_nm,
        cpl_offset_nm: None,
        via_at_smd: None,
        pin_types: BTreeMap::new(),
        pin_names: BTreeMap::new(),
    }
}

fn basic_rect_spec(name: &str, w_mm: f64, h_mm: f64) -> BoardSpec {
    BoardSpec {
        name: name.into(),
        size_nm: Some([mm(w_mm), mm(h_mm)]),
        ..Default::default()
    }
}

struct StepEntity<'a> {
    kind: &'a str,
    args: &'a str,
}

fn skip_step_string(bytes: &[u8], start: usize) -> usize {
    let mut i = start + 1;
    while i < bytes.len() {
        if bytes[i] == b'\'' {
            if i + 1 < bytes.len() && bytes[i + 1] == b'\'' {
                i += 2;
                continue;
            }
            return i + 1;
        }
        i += 1;
    }
    i
}

fn split_top_args(s: &str) -> Vec<&str> {
    let mut out = Vec::new();
    let mut depth = 0usize;
    let mut start = 0usize;
    let bytes = s.as_bytes();
    let mut i = 0usize;
    while i < bytes.len() {
        match bytes[i] {
            b'\'' => {
                i = skip_step_string(bytes, i);
                continue;
            }
            b'(' => depth += 1,
            b')' => depth = depth.saturating_sub(1),
            b',' if depth == 0 => {
                out.push(s[start..i].trim());
                start = i + 1;
            }
            _ => {}
        }
        i += 1;
    }
    if start < s.len() {
        out.push(s[start..].trim());
    }
    out
}

fn parse_ref(tok: &str) -> u32 {
    tok.trim()
        .strip_prefix('#')
        .expect("expected #id ref")
        .parse()
        .expect("invalid #id")
}

fn parse_ref_list(tok: &str) -> Vec<u32> {
    let inner = tok
        .trim()
        .strip_prefix('(')
        .unwrap()
        .strip_suffix(')')
        .unwrap()
        .trim();
    if inner.is_empty() {
        return Vec::new();
    }
    split_top_args(inner).into_iter().map(parse_ref).collect()
}

fn parse_vec3(tok: &str) -> [f64; 3] {
    let inner = tok
        .trim()
        .strip_prefix('(')
        .unwrap()
        .strip_suffix(')')
        .unwrap();
    let parts = split_top_args(inner);
    assert_eq!(parts.len(), 3, "expected 3D vector, got {tok}");
    [
        parts[0].parse().unwrap(),
        parts[1].parse().unwrap(),
        parts[2].parse().unwrap(),
    ]
}

fn scan_all_refs(s: &str) -> Vec<u32> {
    let mut refs = Vec::new();
    let bytes = s.as_bytes();
    let mut i = 0usize;
    while i < bytes.len() {
        if bytes[i] == b'\'' {
            i = skip_step_string(bytes, i);
            continue;
        }
        if bytes[i] == b'#' {
            let start = i + 1;
            let mut end = start;
            while end < bytes.len() && bytes[end].is_ascii_digit() {
                end += 1;
            }
            if end > start {
                refs.push(s[start..end].parse().unwrap());
                i = end;
                continue;
            }
        }
        i += 1;
    }
    refs
}

fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn add3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn scale3(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn len3(a: [f64; 3]) -> f64 {
    dot3(a, a).sqrt()
}

fn parse_step_entities(step: &str) -> HashMap<u32, StepEntity<'_>> {
    assert!(step.starts_with("ISO-10303-21;\nHEADER;\n"));
    assert!(step.contains("FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));"));
    assert!(step.ends_with("ENDSEC;\nEND-ISO-10303-21;\n"));
    let data_start = step.find("\nDATA;\n").expect("missing DATA;") + "\nDATA;\n".len();
    let data_end = step[data_start..]
        .find("\nENDSEC;")
        .expect("missing ENDSEC;")
        + data_start;
    let mut entities: HashMap<u32, StepEntity<'_>> = HashMap::new();
    for line in step[data_start..data_end].lines() {
        let line = line.trim();
        if line.is_empty() {
            continue;
        }
        assert!(line.ends_with(';'), "entity missing semicolon: {line}");
        let body = &line[..line.len() - 1];
        let eq = body.find('=').expect("missing =");
        let id: u32 = body[1..eq].parse().expect("bad entity id");
        let rhs = body[eq + 1..].trim();
        let (kind, args) = if rhs.starts_with('(') {
            ("COMPLEX", rhs)
        } else {
            let lp = rhs.find('(').expect("missing (");
            assert!(rhs.ends_with(')'), "missing ): {rhs}");
            (&rhs[..lp], &rhs[lp + 1..rhs.len() - 1])
        };
        assert!(
            entities.insert(id, StepEntity { kind, args }).is_none(),
            "dup #{id}"
        );
    }
    entities
}

fn verify_step_manifold(step: &str) -> usize {
    let entities = parse_step_entities(step);
    for (&id, ent) in &entities {
        for r in scan_all_refs(ent.args) {
            assert!(
                entities.contains_key(&r),
                "entity #{id} ({}) has dangling ref #{r}",
                ent.kind
            );
        }
    }

    let get_pt = |id: u32| -> [f64; 3] {
        let e = &entities[&id];
        let p_id = if e.kind == "VERTEX_POINT" {
            parse_ref(split_top_args(e.args)[1])
        } else {
            assert_eq!(e.kind, "CARTESIAN_POINT");
            id
        };
        let pe = &entities[&p_id];
        assert_eq!(pe.kind, "CARTESIAN_POINT");
        parse_vec3(split_top_args(pe.args)[1])
    };
    let get_dir = |id: u32| -> [f64; 3] {
        let e = &entities[&id];
        assert_eq!(e.kind, "DIRECTION");
        parse_vec3(split_top_args(e.args)[1])
    };
    let get_axis2 = |id: u32| -> ([f64; 3], [f64; 3]) {
        let e = &entities[&id];
        assert_eq!(e.kind, "AXIS2_PLACEMENT_3D");
        let parts = split_top_args(e.args);
        (get_pt(parse_ref(parts[1])), get_dir(parse_ref(parts[2])))
    };

    for (&id, ent) in &entities {
        if ent.kind == "DIRECTION" {
            let v = parse_vec3(split_top_args(ent.args)[1]);
            assert!(
                (len3(v) - 1.0).abs() < 1e-12,
                "non-unit DIRECTION #{id}: {v:?}"
            );
        } else if ent.kind == "AXIS2_PLACEMENT_3D" {
            let parts = split_top_args(ent.args);
            let a = get_dir(parse_ref(parts[2]));
            let r = get_dir(parse_ref(parts[3]));
            let dot = dot3(a, r);
            assert!(
                dot.abs() < 1e-12,
                "non-orthogonal AXIS2_PLACEMENT_3D #{id}: dot={dot}"
            );
        } else if ent.kind == "EDGE_CURVE" {
            let parts = split_top_args(ent.args);
            let (v0, v1, cid) = (
                parse_ref(parts[1]),
                parse_ref(parts[2]),
                parse_ref(parts[3]),
            );
            assert_ne!(v0, v1, "degenerate EDGE_CURVE #{id}");
            let (p0, p1) = (get_pt(v0), get_pt(v1));
            let ce = &entities[&cid];
            if ce.kind == "LINE" {
                let cparts = split_top_args(ce.args);
                let lp = get_pt(parse_ref(cparts[1]));
                let vec_e = &entities[&parse_ref(cparts[2])];
                let d = get_dir(parse_ref(split_top_args(vec_e.args)[1]));
                for p in [p0, p1] {
                    let err = len3(cross3(sub3(p, lp), d));
                    assert!(err < 1e-5, "vertex {p:?} not on LINE #{cid}: err={err}");
                }
            } else if ce.kind == "CIRCLE" {
                let cparts = split_top_args(ce.args);
                let (center, normal) = get_axis2(parse_ref(cparts[1]));
                let r: f64 = cparts[2].parse().unwrap();
                for p in [p0, p1] {
                    let v = sub3(p, center);
                    let axial = dot3(v, normal).abs();
                    assert!(
                        (len3(v) - r).abs() < 1e-5 && axial < 1e-5,
                        "vertex {p:?} off CIRCLE #{cid}"
                    );
                }
            }
        } else if ent.kind == "STYLED_ITEM" {
            let target = parse_ref(split_top_args(ent.args)[2]);
            assert_eq!(
                entities[&target].kind, "MANIFOLD_SOLID_BREP",
                "STYLED_ITEM #{id} target #{target} is not a MANIFOLD_SOLID_BREP"
            );
        }
    }

    // Verify assembly graph integrity and PRODUCT.id / NAUO.id uniqueness.
    let mut prod_ids = HashSet::new();
    let mut prod_to_pd: HashMap<u32, u32> = HashMap::new();
    let mut pdf_to_prod: HashMap<u32, u32> = HashMap::new();
    let mut pd_to_pdf: Vec<(u32, u32)> = Vec::new();
    let mut pd_to_rep: HashMap<u32, u32> = HashMap::new();
    let mut pds_to_pd: HashMap<u32, u32> = HashMap::new();
    let mut nauo_pds_map: HashMap<u32, u32> = HashMap::new();
    for (&id, ent) in &entities {
        match ent.kind {
            "PRODUCT" => {
                let pid = split_top_args(ent.args)[0];
                assert!(prod_ids.insert(pid), "duplicate PRODUCT.id {pid}");
            }
            "PRODUCT_DEFINITION_FORMATION" => {
                pdf_to_prod.insert(id, parse_ref(split_top_args(ent.args)[2]));
            }
            "PRODUCT_DEFINITION" => {
                pd_to_pdf.push((id, parse_ref(split_top_args(ent.args)[2])));
            }
            "PRODUCT_DEFINITION_SHAPE" => {
                let target = parse_ref(split_top_args(ent.args)[2]);
                if entities[&target].kind == "PRODUCT_DEFINITION" {
                    pds_to_pd.insert(id, target);
                } else if entities[&target].kind == "NEXT_ASSEMBLY_USAGE_OCCURRENCE" {
                    nauo_pds_map.insert(id, target);
                }
            }
            _ => {}
        }
    }
    for (pd, pdf) in pd_to_pdf {
        prod_to_pd.insert(pdf_to_prod[&pdf], pd);
    }
    for ent in entities.values() {
        if ent.kind == "SHAPE_DEFINITION_REPRESENTATION" {
            let parts = split_top_args(ent.args);
            let pds = parse_ref(parts[0]);
            let rep = parse_ref(parts[1]);
            if let Some(&pd) = pds_to_pd.get(&pds) {
                pd_to_rep.insert(pd, rep);
            }
        }
    }
    assert!(!prod_ids.is_empty());
    let mut nauo_ids = HashSet::new();
    let mut linked_pds: HashSet<u32> = HashSet::new();
    let mut linked_nauos: HashSet<u32> = HashSet::new();
    let mut root_pd: Option<u32> = None;
    for ent in entities.values() {
        if ent.kind == "NEXT_ASSEMBLY_USAGE_OCCURRENCE" {
            let parts = split_top_args(ent.args);
            assert!(nauo_ids.insert(parts[0]), "duplicate NAUO.id {}", parts[0]);
            let (rel_ing, rel_ed) = (parse_ref(parts[3]), parse_ref(parts[4]));
            if let Some(prev) = root_pd {
                assert_eq!(prev, rel_ing, "multiple root PDs in assembly");
            } else {
                root_pd = Some(rel_ing);
            }
            assert!(
                linked_pds.insert(rel_ed),
                "duplicate NAUO link for #{rel_ed}"
            );
        } else if ent.kind == "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION" {
            let parts = split_top_args(ent.args);
            let srr_refs = scan_all_refs(entities[&parse_ref(parts[0])].args);
            let nauo = nauo_pds_map[&parse_ref(parts[1])];
            let nauo_parts = split_top_args(entities[&nauo].args);
            let (root_sr, part_rep) = (
                pd_to_rep[&parse_ref(nauo_parts[3])],
                pd_to_rep[&parse_ref(nauo_parts[4])],
            );
            assert!(srr_refs.contains(&part_rep) && srr_refs.contains(&root_sr));
            linked_nauos.insert(nauo);
        }
    }
    let root_pd_id = root_pd.expect("assembly must have root NAUO");
    for &pd in prod_to_pd.values() {
        assert!(
            pd_to_rep.contains_key(&pd),
            "PD #{pd} missing SHAPE_DEFINITION_REPRESENTATION"
        );
        if pd != root_pd_id {
            assert!(linked_pds.contains(&pd), "non-root PD #{pd} missing NAUO");
        }
    }
    assert_eq!(linked_nauos.len(), nauo_ids.len());

    const ARC_SEGS: usize = 16;
    let sample_edge = |ec_id: u32, oe_sense: bool| -> Vec<[f64; 3]> {
        let ecp = split_top_args(entities[&ec_id].args);
        let (p0, p1) = (get_pt(parse_ref(ecp[1])), get_pt(parse_ref(ecp[2])));
        let (start, end) = if oe_sense { (p0, p1) } else { (p1, p0) };
        let ce = &entities[&parse_ref(ecp[3])];
        if ce.kind != "CIRCLE" {
            return vec![start, end];
        }
        let cparts = split_top_args(ce.args);
        let (center, ax_n) = get_axis2(parse_ref(cparts[1]));
        let d0 = sub3(start, center);
        let d_mid = scale3(cross3(ax_n, d0), if oe_sense { 1.0 } else { -1.0 });
        (0..=ARC_SEGS)
            .map(|k| {
                let t = std::f64::consts::PI * (k as f64) / (ARC_SEGS as f64);
                add3(center, add3(scale3(d0, t.cos()), scale3(d_mid, t.sin())))
            })
            .collect()
    };

    let mut solid_count = 0usize;
    for ent in entities.values() {
        if ent.kind == "MANIFOLD_SOLID_BREP" {
            solid_count += 1;
            let sh_id = parse_ref(split_top_args(ent.args)[1]);
            let sh = &entities[&sh_id];
            assert_eq!(sh.kind, "CLOSED_SHELL");
            let faces = parse_ref_list(split_top_args(sh.args)[1]);
            let mut verts = HashSet::new();
            let mut edge_uses: HashMap<u32, (usize, usize)> = HashMap::new();
            let mut inner_bounds = 0usize;
            let mut solid_ref: Option<[f64; 3]> = None;
            let mut vol6 = 0.0f64;

            for fid in &faces {
                let fe = &entities[fid];
                assert_eq!(fe.kind, "ADVANCED_FACE");
                let fargs = split_top_args(fe.args);
                let bounds = parse_ref_list(fargs[1]);
                let surf = &entities[&parse_ref(fargs[2])];
                let face_sense = match fargs[3] {
                    ".T." => 1.0f64,
                    ".F." => -1.0f64,
                    other => panic!("bad face sense {other}"),
                };
                let mut face_pts_for_ref = Vec::new();
                let mut cyl_edges: Vec<(u32, bool)> = Vec::new();

                for bid in bounds {
                    let be = &entities[&bid];
                    let is_inner = if be.kind == "FACE_BOUND" {
                        inner_bounds += 1;
                        true
                    } else {
                        assert_eq!(be.kind, "FACE_OUTER_BOUND");
                        false
                    };
                    let bargs = split_top_args(be.args);
                    let bound_sense = if bargs[2] == ".T." { 1.0 } else { -1.0 };
                    let loop_id = parse_ref(bargs[1]);
                    let le = &entities[&loop_id];
                    assert_eq!(le.kind, "EDGE_LOOP");
                    let oes = parse_ref_list(split_top_args(le.args)[1]);
                    assert!(!oes.is_empty());
                    let mut chain: Vec<(u32, u32)> = Vec::with_capacity(oes.len());
                    let mut loop_poly: Vec<[f64; 3]> = Vec::new();
                    for oe_id in oes {
                        let oee = &entities[&oe_id];
                        assert_eq!(oee.kind, "ORIENTED_EDGE");
                        let op = split_top_args(oee.args);
                        let ec_id = parse_ref(op[3]);
                        let sense = match op[4] {
                            ".T." => true,
                            ".F." => false,
                            other => panic!("bad sense {other}"),
                        };
                        let ecp = split_top_args(entities[&ec_id].args);
                        let (va, vb) = (parse_ref(ecp[1]), parse_ref(ecp[2]));
                        verts.insert(va);
                        verts.insert(vb);
                        let counts = edge_uses.entry(ec_id).or_insert((0, 0));
                        if sense {
                            counts.0 += 1;
                            chain.push((va, vb));
                        } else {
                            counts.1 += 1;
                            chain.push((vb, va));
                        }
                        let seg_pts = sample_edge(ec_id, sense);
                        for &pt in &seg_pts[..seg_pts.len() - 1] {
                            loop_poly.push(pt);
                        }
                        face_pts_for_ref.push(get_pt(va));
                        face_pts_for_ref.push(get_pt(vb));
                        cyl_edges.push((ec_id, sense));
                    }
                    for i in 0..chain.len() {
                        let j = (i + 1) % chain.len();
                        assert_eq!(chain[i].1, chain[j].0, "EDGE_LOOP #{loop_id} disconnected");
                    }
                    if surf.kind == "PLANE" {
                        let (orig, plane_n) = get_axis2(parse_ref(split_top_args(surf.args)[1]));
                        let fnorm = scale3(plane_n, face_sense);
                        for &p in &loop_poly {
                            assert!(
                                dot3(sub3(p, orig), plane_n).abs() < 1e-5,
                                "vertex {p:?} off PLANE on face #{fid}"
                            );
                        }
                        let mut area_vec = [0.0f64; 3];
                        for i in 0..loop_poly.len() {
                            let a = sub3(loop_poly[i], orig);
                            let b = sub3(loop_poly[(i + 1) % loop_poly.len()], orig);
                            area_vec = add3(area_vec, cross3(a, b));
                        }
                        let proj_area2 = dot3(area_vec, fnorm) * bound_sense;
                        if is_inner {
                            assert!(
                                proj_area2 < -1e-9,
                                "inner loop not CW on face #{fid}: {proj_area2}"
                            );
                        } else {
                            assert!(
                                proj_area2 > 1e-9,
                                "outer loop not CCW on face #{fid}: {proj_area2}"
                            );
                        }
                        let ref_pt = *solid_ref.get_or_insert(orig);
                        vol6 += dot3(sub3(orig, ref_pt), fnorm) * proj_area2;
                    }
                }
                if surf.kind == "CYLINDRICAL_SURFACE" {
                    let sparts = split_top_args(surf.args);
                    let (cyl_orig, cyl_n) = get_axis2(parse_ref(sparts[1]));
                    let cyl_r: f64 = sparts[2].parse().unwrap();
                    let ref_pt = *solid_ref.get_or_insert(cyl_orig);
                    for p in &face_pts_for_ref {
                        let v = sub3(*p, cyl_orig);
                        let rad = sub3(v, scale3(cyl_n, dot3(v, cyl_n)));
                        assert!(
                            (len3(rad) - cyl_r).abs() < 1e-5,
                            "vertex {p:?} off CYLINDRICAL_SURFACE on face #{fid}"
                        );
                    }
                    assert_eq!(cyl_edges.len(), 4);
                    let bot = sample_edge(cyl_edges[0].0, cyl_edges[0].1);
                    let top_rev = sample_edge(cyl_edges[2].0, !cyl_edges[2].1);
                    let b_mid = bot[ARC_SEGS / 2];
                    let t_mid = top_rev[ARC_SEGS / 2];
                    let rad_dir = |p: [f64; 3]| {
                        let v = sub3(p, cyl_orig);
                        sub3(v, scale3(cyl_n, dot3(v, cyl_n)))
                    };
                    let (r_bot, r_top) = (rad_dir(b_mid), rad_dir(t_mid));
                    assert!(
                        dot3(cross3(r_bot, sub3(bot[ARC_SEGS], bot[0])), cyl_n) * face_sense > 0.0,
                        "cylinder arc sweep disagrees with same_sense on face #{fid}"
                    );
                    assert!(
                        dot3(r_bot, r_top) > 0.0,
                        "antipodal cylinder arc mismatch on face #{fid}"
                    );
                    for k in 0..ARC_SEGS {
                        let (b0, b1, t1, t0) = (
                            sub3(bot[k], ref_pt),
                            sub3(bot[k + 1], ref_pt),
                            sub3(top_rev[k + 1], ref_pt),
                            sub3(top_rev[k], ref_pt),
                        );
                        vol6 += dot3(b0, cross3(b1, t1)) + dot3(b0, cross3(t1, t0));
                    }
                }
            }
            for (ec_id, (t_cnt, f_cnt)) in &edge_uses {
                assert_eq!(
                    (*t_cnt, *f_cnt),
                    (1, 1),
                    "non-manifold EDGE_CURVE #{ec_id}: ({t_cnt}, {f_cnt})"
                );
            }
            assert!(
                vol6 > 1e-6,
                "solid signed volume must be positive, got {vol6}"
            );
            assert_eq!(inner_bounds % 2, 0, "odd inner bounds {inner_bounds}");
            let v = verts.len() as isize;
            let e = edge_uses.len() as isize;
            let f = faces.len() as isize;
            let r = inner_bounds as isize;
            let g = r / 2;
            assert_eq!(
                v - e + f - r,
                2 * (1 - g),
                "Euler-Poincare failed: V={v} E={e} F={f} R={r}"
            );
        }
    }
    assert!(solid_count > 0);
    solid_count
}

#[test]
fn spec_ir_heights_validation_custom_and_subcircuit_propagation() {
    let tmp = fresh_tmp_dir("spec_val");
    let toml_spec = r#"
name = "h_spec"
size_nm = [30000000, 20000000]

[rules]
max_top_height_nm = 5000000
max_bottom_height_nm = 2000000

[footprints.MyPart]
kind = "custom"
height_nm = 4200000
[[footprints.MyPart.pads]]
name = "1"
kind = "smd"
shape = { shape = "rect", width = 1000000, height = 1000000 }
pos = { x = 0, y = 0 }
layers = ["F.Cu", "F.Mask"]

[footprints.C_0402]
kind = "chip2_pin"
package = "0402"
height_nm = 700000

[[subcircuits.Buck.placements]]
refdes = "U1"
footprint = "C_0402"
pos = { x = 1000000, y = 1000000 }
height_nm = 1800000

[[placements]]
refdes = "J1"
footprint = "MyPart"
pos = { x = 5000000, y = 5000000 }

[[instances]]
subcircuit = "Buck"
prefix = "P1"
pos = { x = 10000000, y = 10000000 }
"#;
    let spec_path = tmp.join("board.toml");
    fs::write(&spec_path, toml_spec).unwrap();
    let spec = load_spec_file(&spec_path).unwrap();
    let board = BoardIr::from_spec(&spec).unwrap();
    assert_eq!(board.footprints["MyPart"].height_nm, Some(4_200_000));
    assert_eq!(board.footprints["C_0402"].height_nm, Some(700_000));
    let u1 = board
        .placements
        .iter()
        .find(|p| p.refdes == "P1_U1")
        .unwrap();
    assert_eq!(board.effective_placement_height_nm(u1), Some(1_800_000));

    let ir_path = tmp.join("board.ir.json");
    save_board_json(&board, &ir_path).unwrap();
    let step_out = tmp.join("out.step");
    let out = Command::new(boardc_bin())
        .args([
            "step",
            ir_path.to_str().unwrap(),
            "-o",
            step_out.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let summary: StepSummary = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(summary.component_count, 2);

    let mut bad = basic_rect_spec("neg_h", 20.0, 20.0);
    bad.footprints
        .insert("C".into(), chip_spec("0402", Some(-1)));
    assert!(BoardIr::from_spec(&bad).is_err());

    let mut huge = basic_rect_spec("huge_h", 20.0, 20.0);
    huge.rules.max_top_height_nm = Some(1_000_000_001);
    assert!(BoardIr::from_spec(&huge).is_err());

    let mut missing_max = basic_rect_spec("ko_no_max", 20.0, 20.0);
    missing_max.keepouts.push(Keepout {
        kind: KeepoutKind::Height,
        layers: vec!["F.Cu".into()],
        poly: vec![
            Pt::new(0, 0),
            Pt::new(mm(5.0), 0),
            Pt::new(mm(5.0), mm(5.0)),
        ],
        max_height_nm: None,
    });
    assert!(BoardIr::from_spec(&missing_max).is_err());

    for bad_kind in [KeepoutKind::All, KeepoutKind::Track] {
        let mut bad_ko = basic_rect_spec("ko_bad_kind", 20.0, 20.0);
        bad_ko.keepouts.push(Keepout {
            kind: bad_kind,
            layers: vec!["F.Cu".into()],
            poly: vec![
                Pt::new(0, 0),
                Pt::new(mm(5.0), 0),
                Pt::new(mm(5.0), mm(5.0)),
            ],
            max_height_nm: Some(mm(1.0)),
        });
        assert!(BoardIr::from_spec(&bad_ko).is_err());
    }
}

#[test]
fn parametric_heights_and_placement_override() {
    let mut spec = basic_rect_spec("param_h", 30.0, 20.0);
    spec.footprints
        .insert("C0402".into(), chip_spec("0402", None));
    spec.footprints
        .insert("C0805".into(), chip_spec("0805", Some(950_000)));
    spec.footprints.insert(
        "MH".into(),
        FootprintSpec::MountingHole {
            drill_nm: mm(3.2),
            pad_dia_nm: None,
            keepout_dia_nm: None,
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
        },
    );
    spec.placements.push(Placement {
        refdes: "C1".into(),
        footprint: "C0402".into(),
        pos: Pt::new(mm(8.0), mm(10.0)),
        ..Default::default()
    });
    spec.placements.push(Placement {
        refdes: "C2".into(),
        footprint: "C0805".into(),
        pos: Pt::new(mm(16.0), mm(10.0)),
        height_nm: Some(0),
        ..Default::default()
    });
    spec.placements.push(Placement {
        refdes: "H1".into(),
        footprint: "MH".into(),
        pos: Pt::new(mm(24.0), mm(10.0)),
        ..Default::default()
    });
    let board = BoardIr::from_spec(&spec).unwrap();
    assert_eq!(board.footprints["C0402"].height_nm, Some(450_000));
    assert_eq!(board.footprints["C0805"].height_nm, Some(950_000));
    assert_eq!(board.footprints["MH"].height_nm, Some(0));
    assert_eq!(
        board.effective_placement_height_nm(&board.placements[0]),
        Some(450_000)
    );
    assert_eq!(
        board.effective_placement_height_nm(&board.placements[1]),
        Some(0)
    );

    let (_step, summary) = render_board_step(&board, &StepOptions::default()).unwrap();
    assert_eq!(summary.component_count, 1);
    assert_eq!(summary.skipped_components, 0);
}

#[test]
fn z_height_drc_preflight_place_legalize_and_kicad_skip() {
    let mut spec = basic_rect_spec("z_drc", 40.0, 30.0);
    spec.layers = vec![
        LayerDef {
            name: "TopCu".into(),
            kind: LayerKind::Signal,
            side: Some(Side::Top),
            thickness_nm: None,
        },
        LayerDef {
            name: "BotCu".into(),
            kind: LayerKind::Signal,
            side: Some(Side::Bottom),
            thickness_nm: None,
        },
    ];
    spec.rules = DesignRules {
        max_top_height_nm: Some(mm(2.0)),
        max_bottom_height_nm: Some(mm(1.0)),
        ..Default::default()
    };
    spec.footprints
        .insert("C0402".into(), chip_spec("0402", None));
    spec.footprints.insert(
        "NO_H".into(),
        FootprintSpec::Custom {
            pads: vec![PadDef {
                name: "1".into(),
                kind: PadKind::Smd,
                shape: PadShape::Rect {
                    width: mm(1.0),
                    height: mm(1.0),
                },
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
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
        },
    );
    spec.footprints.insert(
        "NPTH_NO_H".into(),
        FootprintSpec::Custom {
            pads: vec![PadDef {
                name: String::new(),
                kind: PadKind::Npth,
                shape: PadShape::Circle { diameter: mm(3.0) },
                pos: Pt::new(0, 0),
                rot_deg: 0.0,
                drill_nm: Some(mm(3.0)),
                drill_size_nm: None,
                layers: vec!["*.Mask".into()],
                mask_margin_nm: None,
                paste_margin_nm: None,
            }],
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
        },
    );
    spec.placements = vec![
        Placement {
            refdes: "U_UNK".into(),
            footprint: "NO_H".into(),
            pos: Pt::new(mm(5.0), mm(25.0)),
            ..Default::default()
        },
        Placement {
            refdes: "H_NPTH".into(),
            footprint: "NPTH_NO_H".into(),
            pos: Pt::new(mm(35.0), mm(25.0)),
            ..Default::default()
        },
        Placement {
            refdes: "C_DNP".into(),
            footprint: "C0402".into(),
            pos: Pt::new(mm(30.0), mm(25.0)),
            height_nm: Some(mm(9.0)),
            dnp: true,
            ..Default::default()
        },
    ];
    let board_warn_only = BoardIr::from_spec(&spec).unwrap();
    let drc_warn = check_board_drc(&board_warn_only);
    assert!(drc_warn.passed);
    assert_eq!(drc_warn.warning_count, 1);
    assert_eq!(drc_warn.violations[0].kind, ViolationKind::HeightClearance);
    assert_eq!(drc_warn.violations[0].item_a, "U_UNK");
    let pf_warn = run_preflight(&board_warn_only, &HashSet::new()).unwrap();
    assert!(
        pf_warn.ok,
        "preflight must not fail on missing-height warnings"
    );

    let mut board = board_warn_only;
    board.keepouts.push(Keepout {
        kind: KeepoutKind::Height,
        layers: vec!["TopCu".into()],
        poly: vec![
            Pt::new(mm(10.0), mm(5.0)),
            Pt::new(mm(22.0), mm(5.0)),
            Pt::new(mm(22.0), mm(18.0)),
            Pt::new(mm(10.0), mm(18.0)),
        ],
        max_height_nm: Some(mm(1.0)),
    });
    board.footprints.insert(
        "OWNED_KO_FP".into(),
        FootprintDef {
            name: "OWNED_KO_FP".into(),
            pads: vec![PadDef {
                name: "1".into(),
                kind: PadKind::Smd,
                shape: PadShape::Rect {
                    width: mm(1.0),
                    height: mm(1.0),
                },
                pos: Pt::new(0, 0),
                rot_deg: 0.0,
                drill_nm: None,
                drill_size_nm: None,
                layers: vec!["F.Cu".into()],
                mask_margin_nm: None,
                paste_margin_nm: None,
            }],
            courtyard: vec![
                Pt::new(mm(-1.0), mm(-1.0)),
                Pt::new(mm(1.0), mm(-1.0)),
                Pt::new(mm(1.0), mm(1.0)),
                Pt::new(mm(-1.0), mm(1.0)),
            ],
            graphics: Vec::new(),
            keepouts: vec![Keepout {
                kind: KeepoutKind::Placement,
                layers: vec!["F.Cu".into()],
                poly: vec![
                    Pt::new(mm(-4.0), mm(-4.0)),
                    Pt::new(mm(4.0), mm(-4.0)),
                    Pt::new(mm(4.0), mm(4.0)),
                    Pt::new(mm(-4.0), mm(4.0)),
                ],
                max_height_nm: Some(mm(0.5)),
            }],
            models: Vec::new(),
            height_nm: Some(mm(1.8)),
            cpl_offset_nm: None,
            via_at_smd: None,
            pin_types: BTreeMap::new(),
            pin_labels: BTreeMap::new(),
        },
    );
    board.placements.push(Placement {
        refdes: "U_SELF".into(),
        footprint: "OWNED_KO_FP".into(),
        pos: Pt::new(mm(32.0), mm(6.0)),
        ..Default::default()
    });
    board.placements.push(Placement {
        refdes: "C_NEIGH".into(),
        footprint: "C0402".into(),
        pos: Pt::new(mm(34.5), mm(6.0)),
        height_nm: Some(mm(1.2)),
        ..Default::default()
    });
    board.placements.push(Placement {
        refdes: "C_SHORT".into(),
        footprint: "C0402".into(),
        pos: Pt::new(mm(13.0), mm(10.0)),
        ..Default::default()
    });
    board.placements.push(Placement {
        refdes: "C_TALL".into(),
        footprint: "C0402".into(),
        pos: Pt::new(mm(18.0), mm(10.0)),
        height_nm: Some(mm(1.5)),
        ..Default::default()
    });
    board.placements.push(Placement {
        refdes: "C_BOT_OK".into(),
        footprint: "C0402".into(),
        pos: Pt::new(mm(18.0), mm(14.0)),
        side: Side::Bottom,
        height_nm: Some(mm(0.8)),
        ..Default::default()
    });
    board.placements.push(Placement {
        refdes: "C_BOT_TALL".into(),
        footprint: "C0402".into(),
        pos: Pt::new(mm(28.0), mm(14.0)),
        side: Side::Bottom,
        height_nm: Some(mm(1.5)),
        ..Default::default()
    });
    let drc = check_board_drc(&board);
    assert!(!drc.passed);
    let h_errs: Vec<_> = drc
        .violations
        .iter()
        .filter(|v| v.kind == ViolationKind::HeightClearance && v.severity == Severity::Error)
        .collect();
    assert_eq!(h_errs.len(), 3);
    assert!(h_errs.iter().any(|v| v.item_a == "C_TALL"));
    assert!(h_errs.iter().any(|v| v.item_a == "C_BOT_TALL"));
    assert!(
        h_errs
            .iter()
            .any(|v| v.item_a == "C_NEIGH" && v.item_b.as_deref() == Some("U_SELF.keepout#0"))
    );
    assert!(h_errs.iter().all(|v| v.item_a != "U_SELF"));
    assert!(
        drc.violations
            .iter()
            .all(|v| v.kind != ViolationKind::Keepout)
    );
    let pf_err = run_preflight(&board, &HashSet::new()).unwrap();
    assert!(!pf_err.ok);

    let mut place_board = board.clone();
    place_board
        .placements
        .retain(|p| p.refdes == "C_SHORT" || p.refdes == "C_TALL");
    let rep = legalize_placement(&mut place_board, &PlaceOptions::default()).unwrap();
    assert_eq!(rep.moved_parts.len(), 1);
    assert_eq!(rep.moved_parts[0].refdes, "C_TALL");
    let drc_after = check_board_drc(&place_board);
    assert!(drc_after.passed, "{:?}", drc_after.violations);

    let tmp = fresh_tmp_dir("kicad_ko");
    let kpath = tmp.join("out.kicad_pcb");
    export_kicad_pcb(&board, &kpath, false).unwrap();
    let reimported = import_kicad_pcb(&kpath, None).unwrap();
    assert!(reimported.keepouts.is_empty());
}

#[test]
fn step_export_manifold_holes_slots_components_and_cli() {
    let mut board = BoardIr {
        name: "mech_test".into(),
        title: None,
        revision: None,
        outline: vec![
            Pt::new(0, 0),
            Pt::new(mm(40.0), 0),
            Pt::new(mm(40.0), mm(20.0)),
            Pt::new(mm(25.0), mm(20.0)),
            Pt::new(mm(25.0), mm(30.0)),
            Pt::new(0, mm(30.0)),
        ],
        cutouts: vec![
            vec![
                Pt::new(mm(15.0), mm(10.0)),
                Pt::new(mm(20.0), mm(10.0)),
                Pt::new(mm(20.0), mm(15.0)),
                Pt::new(mm(15.0), mm(15.0)),
            ],
            vec![
                Pt::new(mm(10.0), mm(-1.0)),
                Pt::new(mm(12.0), mm(-1.0)),
                Pt::new(mm(12.0), mm(2.0)),
                Pt::new(mm(10.0), mm(2.0)),
            ],
        ],
        layers: vec![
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
        ],
        footprints: BTreeMap::new(),
        placements: Vec::new(),
        keepouts: Vec::new(),
        pours: Vec::new(),
        filled_pours: Vec::new(),
        tracks: Vec::new(),
        vias: vec![boardc::ir::Via {
            net: "GND".into(),
            pos: Pt::new(mm(22.0), mm(5.0)),
            diameter: mm(0.6),
            drill: mm(0.3),
            layers: ("F.Cu".into(), "B.Cu".into()),
            locked: true,
            tented: true,
        }],
        via_stitching: Vec::new(),
        teardrops: Default::default(),
        filled_teardrops: Vec::new(),
        net_classes: BTreeMap::new(),
        nets: BTreeMap::new(),
        rules: DesignRules::default(),
        constraints: Default::default(),
        graphics: Vec::new(),
        stackup: Stackup::default(),
        fab: Default::default(),
    };
    board.footprints.insert(
        "MH".into(),
        boardc::footprints::mounting_hole(mm(3.0), None, None).unwrap(),
    );
    board.footprints.insert(
        "SLOT_FP".into(),
        FootprintDef {
            name: "SLOT_FP".into(),
            pads: vec![PadDef {
                name: "1".into(),
                kind: PadKind::Tht,
                shape: PadShape::Oval {
                    width: mm(3.0),
                    height: mm(1.6),
                },
                pos: Pt::new(0, 0),
                rot_deg: 0.0,
                drill_nm: None,
                drill_size_nm: Some([mm(2.2), mm(0.8)]),
                layers: vec!["*.Cu".into(), "*.Mask".into()],
                mask_margin_nm: None,
                paste_margin_nm: None,
            }],
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            height_nm: Some(mm(2.5)),
            cpl_offset_nm: None,
            via_at_smd: None,
            pin_types: BTreeMap::new(),
            pin_labels: BTreeMap::new(),
        },
    );
    board.footprints.insert(
        "CYL".into(),
        FootprintDef {
            name: "CYL".into(),
            pads: Vec::new(),
            courtyard: Vec::new(),
            graphics: vec![Graphic::Circle {
                layer: "F.Fab".into(),
                center: Pt::new(0, 0),
                radius: mm(2.0),
                width: mm(0.1),
                fill: false,
            }],
            keepouts: Vec::new(),
            models: Vec::new(),
            height_nm: Some(mm(4.0)),
            cpl_offset_nm: None,
            via_at_smd: None,
            pin_types: BTreeMap::new(),
            pin_labels: BTreeMap::new(),
        },
    );
    board.footprints.insert(
        "CHIP".into(),
        boardc::footprints::chip_2pin("0603").unwrap(),
    );
    board.footprints.insert(
        "NO_H_FP".into(),
        FootprintDef {
            name: "NO_H_FP".into(),
            pads: vec![PadDef {
                name: "1".into(),
                kind: PadKind::Smd,
                shape: PadShape::Rect {
                    width: mm(1.2),
                    height: mm(0.8),
                },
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
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
            pin_types: BTreeMap::new(),
            pin_labels: BTreeMap::new(),
        },
    );
    board.placements = vec![
        Placement {
            refdes: "H1".into(),
            footprint: "MH".into(),
            pos: Pt::new(mm(5.0), mm(25.0)),
            ..Default::default()
        },
        Placement {
            refdes: "H_OV1".into(),
            footprint: "MH".into(),
            pos: Pt::new(mm(36.0), mm(15.0)),
            ..Default::default()
        },
        Placement {
            refdes: "H_OV2".into(),
            footprint: "MH".into(),
            pos: Pt::new(mm(37.5), mm(15.0)),
            ..Default::default()
        },
        Placement {
            refdes: "J1".into(),
            footprint: "SLOT_FP".into(),
            pos: Pt::new(mm(32.0), mm(10.0)),
            ..Default::default()
        },
        Placement {
            refdes: "H_EDGE".into(),
            footprint: "MH".into(),
            pos: Pt::new(mm(0.5), mm(15.0)),
            ..Default::default()
        },
        Placement {
            refdes: "C_CYL".into(),
            footprint: "CYL".into(),
            pos: Pt::new(mm(8.0), mm(8.0)),
            ..Default::default()
        },
        Placement {
            refdes: "C_BOT".into(),
            footprint: "CHIP".into(),
            pos: Pt::new(mm(20.0), mm(24.0)),
            side: Side::Bottom,
            ..Default::default()
        },
        Placement {
            refdes: "U_NO_H".into(),
            footprint: "NO_H_FP".into(),
            pos: Pt::new(mm(12.0), mm(24.0)),
            ..Default::default()
        },
        Placement {
            refdes: "C_DNP".into(),
            footprint: "CHIP".into(),
            pos: Pt::new(mm(28.0), mm(5.0)),
            dnp: true,
            ..Default::default()
        },
    ];

    let (step_text, sum) = render_board_step(
        &board,
        &StepOptions {
            include_drills: true,
            include_vias: true,
            include_dnp: false,
            default_height_nm: None,
        },
    )
    .unwrap();
    assert_eq!(sum.board_solids, 1);
    assert_eq!(sum.cutout_count, 2);
    assert_eq!(sum.drill_count, 6);
    assert_eq!(sum.component_count, 3);
    assert_eq!(sum.skipped_components, 1);
    assert!((sum.bbox_min_mm[2] - (-0.6)).abs() < 1e-6);
    assert!((sum.bbox_max_mm[2] - 5.6).abs() < 1e-6);
    let solids = verify_step_manifold(&step_text);
    assert_eq!(solids, 4);

    // Verify the PCB solid itself owns analytic CYLINDRICAL_SURFACE faces (H1 + J1 slot + via).
    let entities = parse_step_entities(&step_text);
    let pcb_solid = entities
        .values()
        .find(|e| e.kind == "MANIFOLD_SOLID_BREP" && split_top_args(e.args)[0] == "'PCB'")
        .expect("missing PCB solid");
    let pcb_shell = &entities[&parse_ref(split_top_args(pcb_solid.args)[1])];
    let pcb_cyl_faces = parse_ref_list(split_top_args(pcb_shell.args)[1])
        .into_iter()
        .filter(|fid| {
            let surf_id = parse_ref(split_top_args(entities[fid].args)[2]);
            entities[&surf_id].kind == "CYLINDRICAL_SURFACE"
        })
        .count();
    assert_eq!(pcb_cyl_faces, 6);

    let (step_dnp, sum_dnp) = render_board_step(
        &board,
        &StepOptions {
            include_dnp: true,
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(sum_dnp.component_count, 4);
    assert_eq!(sum_dnp.skipped_components, 1);
    verify_step_manifold(&step_dnp);

    for bad_h in [Some(0), Some(-1), Some(MAX_HEIGHT_NM + 1)] {
        assert!(
            render_board_step(
                &board,
                &StepOptions {
                    default_height_nm: bad_h,
                    ..Default::default()
                }
            )
            .is_err()
        );
    }

    let tmp = fresh_tmp_dir("fab_step");
    let manifest = export_fab(
        &board,
        &tmp,
        &FabOptions {
            step: true,
            ..Default::default()
        },
    )
    .unwrap();
    let sf = manifest.step_file.as_ref().unwrap();
    assert!(sf.exists());
    assert!(manifest.all_files().contains(sf));
    let disk_step = fs::read_to_string(sf).unwrap();
    verify_step_manifold(&disk_step);

    let json_path = tmp.join("board.json");
    save_board_json(&board, &json_path).unwrap();
    let cli_fab_dir = tmp.join("cli_fab");
    let out = Command::new(boardc_bin())
        .args([
            "fab",
            json_path.to_str().unwrap(),
            "-o",
            cli_fab_dir.to_str().unwrap(),
            "--step",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let cli_man: FabManifest = serde_json::from_slice(&out.stdout).unwrap();
    assert!(cli_man.step_file.as_ref().unwrap().exists());

    let no_drill_step = tmp.join("no_drills.step");
    let out_nd = Command::new(boardc_bin())
        .args([
            "step",
            json_path.to_str().unwrap(),
            "-o",
            no_drill_step.to_str().unwrap(),
            "--no-drills",
            "--default-height-mm",
            "1.0",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_nd.status.success(),
        "{}",
        String::from_utf8_lossy(&out_nd.stderr)
    );
    let nd_sum: StepSummary = serde_json::from_slice(&out_nd.stdout).unwrap();
    assert_eq!(nd_sum.drill_count, 0);
    assert_eq!(nd_sum.component_count, 4);
    assert_eq!(nd_sum.skipped_components, 0);
    assert_eq!(
        verify_step_manifold(&fs::read_to_string(&no_drill_step).unwrap()),
        5
    );

    for bad_arg in ["0", "-1", "1001", "NaN"] {
        let out_bad = Command::new(boardc_bin())
            .args([
                "step",
                json_path.to_str().unwrap(),
                "-o",
                tmp.join("bad.step").to_str().unwrap(),
                "--default-height-mm",
                bad_arg,
            ])
            .output()
            .unwrap();
        assert!(
            !out_bad.status.success(),
            "CLI accepted invalid --default-height-mm {bad_arg}"
        );
    }
}

fn minimal_board(name: &str, outline: Vec<Pt>) -> BoardIr {
    BoardIr {
        name: name.into(),
        title: None,
        revision: None,
        outline,
        cutouts: Vec::new(),
        layers: vec![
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
        ],
        footprints: BTreeMap::new(),
        placements: Vec::new(),
        keepouts: Vec::new(),
        pours: Vec::new(),
        filled_pours: Vec::new(),
        tracks: Vec::new(),
        vias: Vec::new(),
        via_stitching: Vec::new(),
        teardrops: Default::default(),
        filled_teardrops: Vec::new(),
        net_classes: BTreeMap::new(),
        nets: BTreeMap::new(),
        rules: DesignRules::default(),
        constraints: Default::default(),
        graphics: Vec::new(),
        stackup: Stackup::default(),
        fab: Default::default(),
    }
}

#[test]
fn step_adversarial_geometry_naming_and_errors() {
    // 1. Long angled edge (250 mm x 125 mm) passes < 1e-5 mm DIRECTION/LINE/PLANE incidence.
    let angled = minimal_board(
        "angled",
        vec![Pt::new(0, 0), Pt::new(mm(250.0), 0), Pt::new(0, mm(125.0))],
    );
    let (step_ang, sum_ang) = render_board_step(&angled, &StepOptions::default()).unwrap();
    assert_eq!(sum_ang.board_solids, 1);
    assert_eq!(verify_step_manifold(&step_ang), 1);

    // 2. Overlapping mixed-winding (CW + CCW) cutouts merge cleanly into 1 hole.
    let mut mixed_cut = minimal_board(
        "mixed_cut",
        vec![
            Pt::new(0, 0),
            Pt::new(mm(40.0), 0),
            Pt::new(mm(40.0), mm(40.0)),
            Pt::new(0, mm(40.0)),
        ],
    );
    mixed_cut.cutouts = vec![
        vec![
            Pt::new(mm(10.0), mm(10.0)),
            Pt::new(mm(20.0), mm(10.0)),
            Pt::new(mm(20.0), mm(20.0)),
            Pt::new(mm(10.0), mm(20.0)),
        ],
        vec![
            Pt::new(mm(15.0), mm(15.0)),
            Pt::new(mm(15.0), mm(25.0)),
            Pt::new(mm(25.0), mm(25.0)),
            Pt::new(mm(25.0), mm(15.0)),
        ],
    ];
    let (step_mix, _) = render_board_step(&mixed_cut, &StepOptions::default()).unwrap();
    assert_eq!(verify_step_manifold(&step_mix), 1);

    // 3. Corner-touching cutouts (pinch vertex) and 180-deg partial-backtrack spike in outline.
    let mut pinch_board = minimal_board(
        "pinch_spike",
        vec![
            Pt::new(0, 0),
            Pt::new(mm(40.0), 0),
            Pt::new(mm(30.0), 0),
            Pt::new(mm(40.0), 0),
            Pt::new(mm(40.0), mm(40.0)),
            Pt::new(0, mm(40.0)),
        ],
    );
    pinch_board.cutouts = vec![
        vec![
            Pt::new(mm(10.0), mm(10.0)),
            Pt::new(mm(15.0), mm(10.0)),
            Pt::new(mm(15.0), mm(15.0)),
            Pt::new(mm(10.0), mm(15.0)),
        ],
        vec![
            Pt::new(mm(15.0), mm(15.0)),
            Pt::new(mm(20.0), mm(15.0)),
            Pt::new(mm(20.0), mm(20.0)),
            Pt::new(mm(15.0), mm(20.0)),
        ],
    ];
    let (step_pinch, _) = render_board_step(&pinch_board, &StepOptions::default()).unwrap();
    assert_eq!(verify_step_manifold(&step_pinch), 1);

    // 4. Rotated slotted drill (37 deg), rotated bottom component, and 1 nm via drill skip.
    let mut rot_board = minimal_board(
        "rot_slot_bot",
        vec![
            Pt::new(0, 0),
            Pt::new(mm(30.0), 0),
            Pt::new(mm(30.0), mm(30.0)),
            Pt::new(0, mm(30.0)),
        ],
    );
    rot_board.vias.push(boardc::ir::Via {
        net: "GND".into(),
        pos: Pt::new(mm(25.0), mm(25.0)),
        diameter: mm(0.4),
        drill: 1,
        layers: ("F.Cu".into(), "B.Cu".into()),
        locked: true,
        tented: true,
    });
    rot_board.footprints.insert(
        "SLOT37".into(),
        FootprintDef {
            name: "SLOT37".into(),
            pads: vec![PadDef {
                name: "1".into(),
                kind: PadKind::Tht,
                shape: PadShape::Oval {
                    width: mm(3.0),
                    height: mm(1.4),
                },
                pos: Pt::new(0, 0),
                rot_deg: 37.0,
                drill_nm: None,
                drill_size_nm: Some([mm(2.2), mm(0.8)]),
                layers: vec!["*.Cu".into(), "*.Mask".into()],
                mask_margin_nm: None,
                paste_margin_nm: None,
            }],
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            height_nm: Some(mm(2.0)),
            cpl_offset_nm: None,
            via_at_smd: None,
            pin_types: BTreeMap::new(),
            pin_labels: BTreeMap::new(),
        },
    );
    rot_board.footprints.insert(
        "CHIP".into(),
        boardc::footprints::chip_2pin("0603").unwrap(),
    );
    rot_board.placements = vec![
        Placement {
            refdes: "J1".into(),
            footprint: "SLOT37".into(),
            pos: Pt::new(mm(15.0), mm(15.0)),
            rot_deg: 20.0,
            ..Default::default()
        },
        Placement {
            refdes: "C1".into(),
            footprint: "CHIP".into(),
            pos: Pt::new(mm(8.0), mm(8.0)),
            rot_deg: 33.0,
            side: Side::Bottom,
            ..Default::default()
        },
    ];
    let (step_rot, sum_rot) = render_board_step(
        &rot_board,
        &StepOptions {
            include_vias: true,
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(sum_rot.drill_count, 1);
    assert_eq!(verify_step_manifold(&step_rot), 3);

    // 5. Multi-island PCB (board_solids == 2) + empty-area error.
    let mut split = minimal_board(
        "split",
        vec![
            Pt::new(0, 0),
            Pt::new(mm(30.0), 0),
            Pt::new(mm(30.0), mm(10.0)),
            Pt::new(0, mm(10.0)),
        ],
    );
    split.cutouts.push(vec![
        Pt::new(mm(12.0), mm(-1.0)),
        Pt::new(mm(18.0), mm(-1.0)),
        Pt::new(mm(18.0), mm(11.0)),
        Pt::new(mm(12.0), mm(11.0)),
    ]);
    let (step_split, sum_split) = render_board_step(&split, &StepOptions::default()).unwrap();
    assert_eq!(sum_split.board_solids, 2);
    assert_eq!(verify_step_manifold(&step_split), 2);

    split.cutouts.push(vec![
        Pt::new(mm(-1.0), mm(-1.0)),
        Pt::new(mm(31.0), mm(-1.0)),
        Pt::new(mm(31.0), mm(11.0)),
        Pt::new(mm(-1.0), mm(11.0)),
    ]);
    assert!(render_board_step(&split, &StepOptions::default()).is_err());

    // 6. PRODUCT.id uniqueness: board.name == "PCB", empty board.name, and Unicode/special refdeses.
    for bname in ["", "   ", "PCB"] {
        let mut nb = minimal_board(
            bname,
            vec![
                Pt::new(0, 0),
                Pt::new(mm(20.0), 0),
                Pt::new(mm(20.0), mm(20.0)),
                Pt::new(0, mm(20.0)),
            ],
        );
        nb.footprints.insert(
            "CHIP".into(),
            boardc::footprints::chip_2pin("0402").unwrap(),
        );
        nb.placements = vec![
            Placement {
                refdes: "Ué".into(),
                footprint: "CHIP".into(),
                pos: Pt::new(mm(4.0), mm(4.0)),
                ..Default::default()
            },
            Placement {
                refdes: "U_".into(),
                footprint: "CHIP".into(),
                pos: Pt::new(mm(8.0), mm(4.0)),
                ..Default::default()
            },
            Placement {
                refdes: "U'1\\a".into(),
                footprint: "CHIP".into(),
                pos: Pt::new(mm(12.0), mm(4.0)),
                ..Default::default()
            },
            Placement {
                refdes: "U'1\\a".into(),
                footprint: "CHIP".into(),
                pos: Pt::new(mm(16.0), mm(4.0)),
                ..Default::default()
            },
        ];
        let (step_nb, _) = render_board_step(&nb, &StepOptions::default()).unwrap();
        assert_eq!(verify_step_manifold(&step_nb), 5);
        if bname.trim().is_empty() {
            assert!(step_nb.contains("FILE_NAME('BOARD.step'"));
        }
    }
}

#[test]
fn board_ir_validation_and_legalize_height_keepout_edge_cases() {
    let tmp = fresh_tmp_dir("ir_val");
    // 1. validate_board_ir_pins rejects invalid height / keepout in direct BoardIr JSON.
    let mut bad_h = minimal_board(
        "bad_h",
        vec![
            Pt::new(0, 0),
            Pt::new(mm(20.0), 0),
            Pt::new(mm(20.0), mm(20.0)),
            Pt::new(0, mm(20.0)),
        ],
    );
    bad_h.rules.max_top_height_nm = Some(-5);
    let p_h = tmp.join("bad_h.json");
    save_board_json(&bad_h, &p_h).unwrap();
    assert!(load_board_json(&p_h).is_err());

    let mut bad_ko = minimal_board(
        "bad_ko",
        vec![
            Pt::new(0, 0),
            Pt::new(mm(20.0), 0),
            Pt::new(mm(20.0), mm(20.0)),
            Pt::new(0, mm(20.0)),
        ],
    );
    bad_ko.keepouts.push(Keepout {
        kind: KeepoutKind::Height,
        layers: vec!["F.Cu".into()],
        poly: vec![
            Pt::new(0, 0),
            Pt::new(mm(5.0), 0),
            Pt::new(mm(5.0), mm(5.0)),
        ],
        max_height_nm: None,
    });
    let p_ko = tmp.join("bad_ko.json");
    save_board_json(&bad_ko, &p_ko).unwrap();
    assert!(load_board_json(&p_ko).is_err());

    // 2. Graphic-only F.Fab footprint (empty courtyard & pads) moves out of height keepout.
    let mut gfx_board = minimal_board(
        "gfx_ko",
        vec![
            Pt::new(0, 0),
            Pt::new(mm(40.0), 0),
            Pt::new(mm(40.0), mm(30.0)),
            Pt::new(0, mm(30.0)),
        ],
    );
    gfx_board.footprints.insert(
        "GFX_TALL".into(),
        FootprintDef {
            name: "GFX_TALL".into(),
            pads: Vec::new(),
            courtyard: Vec::new(),
            graphics: vec![Graphic::Rect {
                layer: "F.Fab".into(),
                min: Pt::new(mm(-4.0), mm(-4.0)),
                max: Pt::new(mm(4.0), mm(4.0)),
                width: mm(0.1),
                fill: false,
            }],
            keepouts: Vec::new(),
            models: Vec::new(),
            height_nm: Some(mm(3.0)),
            cpl_offset_nm: None,
            via_at_smd: None,
            pin_types: BTreeMap::new(),
            pin_labels: BTreeMap::new(),
        },
    );
    gfx_board.keepouts.push(Keepout {
        kind: KeepoutKind::Height,
        layers: vec!["F.Cu".into()],
        poly: vec![
            Pt::new(mm(12.0), mm(8.0)),
            Pt::new(mm(20.0), mm(8.0)),
            Pt::new(mm(20.0), mm(22.0)),
            Pt::new(mm(12.0), mm(22.0)),
        ],
        max_height_nm: Some(mm(1.0)),
    });
    // Placed at x=10mm: bogus 0.5mm courtyard wouldn't hit [12,20], but F.Fab [-4,+4] extends to 14mm.
    gfx_board.placements.push(Placement {
        refdes: "G1".into(),
        footprint: "GFX_TALL".into(),
        pos: Pt::new(mm(10.0), mm(15.0)),
        ..Default::default()
    });
    let rep_gfx = legalize_placement(&mut gfx_board, &PlaceOptions::default()).unwrap();
    assert_eq!(rep_gfx.moved_parts.len(), 1);
    let drc_gfx = check_board_drc(&gfx_board);
    assert!(drc_gfx.passed, "{:?}", drc_gfx.violations);

    // 3. Owned footprint height keepout blocks neighbor, and dotted refdes U1 vs U1.A does not false self-exclude.
    let mut owned = minimal_board(
        "owned_ko",
        vec![
            Pt::new(0, 0),
            Pt::new(mm(40.0), 0),
            Pt::new(mm(40.0), mm(30.0)),
            Pt::new(0, mm(30.0)),
        ],
    );
    owned.footprints.insert(
        "C0402".into(),
        boardc::footprints::chip_2pin("0402").unwrap(),
    );
    owned.footprints.insert(
        "HOST".into(),
        FootprintDef {
            name: "HOST".into(),
            pads: vec![PadDef {
                name: "1".into(),
                kind: PadKind::Smd,
                shape: PadShape::Rect {
                    width: mm(1.0),
                    height: mm(1.0),
                },
                pos: Pt::new(0, 0),
                rot_deg: 0.0,
                drill_nm: None,
                drill_size_nm: None,
                layers: vec!["F.Cu".into()],
                mask_margin_nm: None,
                paste_margin_nm: None,
            }],
            courtyard: vec![
                Pt::new(mm(-1.0), mm(-1.0)),
                Pt::new(mm(1.0), mm(-1.0)),
                Pt::new(mm(1.0), mm(1.0)),
                Pt::new(mm(-1.0), mm(1.0)),
            ],
            graphics: Vec::new(),
            keepouts: vec![Keepout {
                kind: KeepoutKind::Height,
                layers: vec!["F.Cu".into()],
                poly: vec![
                    Pt::new(mm(-4.0), mm(-4.0)),
                    Pt::new(mm(4.0), mm(-4.0)),
                    Pt::new(mm(4.0), mm(4.0)),
                    Pt::new(mm(-4.0), mm(4.0)),
                ],
                max_height_nm: Some(mm(0.5)),
            }],
            models: Vec::new(),
            height_nm: Some(mm(2.0)),
            cpl_offset_nm: None,
            via_at_smd: None,
            pin_types: BTreeMap::new(),
            pin_labels: BTreeMap::new(),
        },
    );
    owned.placements = vec![
        Placement {
            refdes: "U1.A".into(),
            footprint: "HOST".into(),
            pos: Pt::new(mm(15.0), mm(15.0)),
            locked: true,
            ..Default::default()
        },
        Placement {
            refdes: "U1".into(),
            footprint: "C0402".into(),
            pos: Pt::new(mm(17.5), mm(15.0)),
            height_nm: Some(mm(1.5)),
            ..Default::default()
        },
    ];
    let drc_before = check_board_drc(&owned);
    assert!(
        drc_before
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::HeightClearance && v.item_a == "U1"),
        "U1 must NOT falsely self-exclude from U1.A's footprint keepout"
    );
    let rep_owned = legalize_placement(&mut owned, &PlaceOptions::default()).unwrap();
    assert_eq!(rep_owned.moved_parts.len(), 1);
    assert_eq!(rep_owned.moved_parts[0].refdes, "U1");
    let drc_after = check_board_drc(&owned);
    assert!(drc_after.passed, "{:?}", drc_after.violations);
}
