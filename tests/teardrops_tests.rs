use std::collections::BTreeMap;
use std::fs;
use std::io::ErrorKind;
use std::path::PathBuf;
use std::process::Command;

use boardc::drc::{ViolationKind, check_board_drc};
use boardc::fab::{FabOptions, export_fab};
use boardc::geom::{point_in_polygon, polygon_signed_area_2};
use boardc::ir::{
    BBoxNm, BoardIr, BoardSpec, DesignRules, DiffPairRule, FootprintDef, FootprintSpec, Keepout,
    KeepoutKind, LayerDef, LayerKind, PadDef, PadKind, PadShape, Placement, PourSpec, Pt, Side,
    Teardrop, TeardropConfig, TeardropTarget, Track, Via, mm,
};
use boardc::kicad_export::{export_kicad_pcb, render_kicad_pcb};
use boardc::kicad_io::{import_kicad_pcb, parse_kicad_pcb};
use boardc::svg::{SvgOptions, render_board_svg};
use boardc::teardrops::generate_teardrops;
use boardc::verify::verify_fab_outputs;
use boardc::zones::fill_zones;

fn rect_pts(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<Pt> {
    vec![
        Pt::new(mm(x0), mm(y0)),
        Pt::new(mm(x1), mm(y0)),
        Pt::new(mm(x1), mm(y1)),
        Pt::new(mm(x0), mm(y1)),
    ]
}

fn tmp_dir(tag: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("boardc_td_{tag}_{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

fn smd_pad(shape: PadShape) -> PadDef {
    PadDef {
        name: "1".into(),
        kind: PadKind::Smd,
        shape,
        pos: Pt::new(0, 0),
        rot_deg: 0.0,
        drill_nm: None,
        drill_size_nm: None,
        layers: vec!["F.Cu".into(), "F.Mask".into()],
        mask_margin_nm: None,
        paste_margin_nm: None,
    }
}

fn smd_fp_spec(shape: PadShape) -> FootprintSpec {
    FootprintSpec::Custom {
        pads: vec![smd_pad(shape)],
        courtyard: Vec::new(),
        graphics: Vec::new(),
        keepouts: Vec::new(),
        models: Vec::new(),
        height_nm: None,
        cpl_offset_nm: None,
        via_at_smd: None,
        pin_types: BTreeMap::new(),
        pin_names: BTreeMap::new(),
    }
}

fn smd_fp_def(name: &str, shape: PadShape) -> FootprintDef {
    FootprintDef {
        name: name.into(),
        pads: vec![smd_pad(shape)],
        courtyard: Vec::new(),
        graphics: Vec::new(),
        keepouts: Vec::new(),
        models: Vec::new(),
        height_nm: None,
        cpl_offset_nm: None,
        via_at_smd: None,
        pin_types: BTreeMap::new(),
        pin_labels: BTreeMap::new(),
    }
}

fn layer(name: &str, kind: LayerKind, side: Option<Side>) -> LayerDef {
    LayerDef {
        name: name.into(),
        kind,
        side,
        thickness_nm: None,
    }
}

fn place(refdes: &str, fp: &str, x: f64, y: f64, net: &str) -> Placement {
    Placement {
        refdes: refdes.into(),
        footprint: fp.into(),
        pos: Pt::new(mm(x), mm(y)),
        pin_nets: BTreeMap::from([("1".into(), net.into())]),
        ..Default::default()
    }
}

fn track(net: &str, layer_name: &str, a: (f64, f64), b: (f64, f64), w: f64) -> Track {
    Track {
        net: net.into(),
        layer: layer_name.into(),
        a: Pt::new(mm(a.0), mm(a.1)),
        b: Pt::new(mm(b.0), mm(b.1)),
        width: mm(w),
        locked: true,
    }
}

fn two_layer_board(name: &str) -> BoardIr {
    let footprints = BTreeMap::from([(
        "PAD".into(),
        smd_fp_spec(PadShape::Circle { diameter: mm(0.8) }),
    )]);
    let spec = BoardSpec {
        name: name.into(),
        outline: rect_pts(0.0, 0.0, 20.0, 15.0),
        layers: vec![
            layer("F.Cu", LayerKind::Signal, Some(Side::Top)),
            layer("B.Cu", LayerKind::Signal, Some(Side::Bottom)),
        ],
        footprints,
        rules: DesignRules {
            clearance_nm: mm(0.2),
            edge_clearance_nm: mm(0.3),
            via_dia_nm: mm(0.5),
            via_drill_nm: mm(0.25),
            min_annular_ring_nm: mm(0.1),
            hole_to_hole_nm: mm(0.25),
            ..Default::default()
        },
        ..Default::default()
    };
    BoardIr::from_spec(&spec).unwrap()
}

#[test]
fn teardrops_geometry_passthrough_shrink_and_too_wide() {
    let mut footprints = BTreeMap::new();
    footprints.insert(
        "THT".into(),
        FootprintSpec::Custom {
            pads: vec![PadDef {
                name: "1".into(),
                kind: PadKind::Tht,
                shape: PadShape::Circle { diameter: mm(1.6) },
                pos: Pt::new(0, 0),
                rot_deg: 0.0,
                drill_nm: Some(mm(0.8)),
                drill_size_nm: None,
                layers: vec!["*.Cu".into(), "*.Mask".into()],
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
    footprints.insert(
        "SMD_RR".into(),
        smd_fp_spec(PadShape::RoundRect {
            width: mm(1.8),
            height: mm(1.0),
            corner_radius: mm(0.2),
        }),
    );
    let spec = BoardSpec {
        name: "td_geom".into(),
        outline: rect_pts(0.0, 0.0, 30.0, 20.0),
        layers: vec![
            layer("F.Cu", LayerKind::Signal, Some(Side::Top)),
            layer("B.Cu", LayerKind::Signal, Some(Side::Bottom)),
        ],
        footprints,
        placements: vec![
            place("J1", "THT", 5.0, 10.0, "SIG"),
            place("U1", "SMD_RR", 24.0, 10.0, "SIG"),
            place("U2", "SMD_RR", 5.0, 4.0, "WIDE"),
            place("U3", "SMD_RR", 15.0, 4.0, "WIDE"),
            place("O1", "SMD_RR", 16.0, 11.4, "OTHER"),
            place("O2", "SMD_RR", 12.5, 13.0, "OTHER"),
        ],
        vias: vec![
            Via {
                net: "SIG".into(),
                pos: Pt::new(mm(12.0), mm(10.0)),
                diameter: mm(0.8),
                drill: mm(0.3),
                layers: ("F.Cu".into(), "B.Cu".into()),
                locked: true,
                tented: true,
            },
            Via {
                net: "SIG".into(),
                pos: Pt::new(mm(18.0), mm(14.0)),
                diameter: mm(0.8),
                drill: mm(0.3),
                layers: ("F.Cu".into(), "B.Cu".into()),
                locked: true,
                tented: true,
            },
        ],
        tracks: vec![
            track("SIG", "F.Cu", (5.0, 10.0), (15.0, 10.0), 0.2),
            track("SIG", "F.Cu", (15.0, 10.0), (24.0, 10.0), 0.2),
            track("SIG", "B.Cu", (12.0, 10.0), (18.0, 14.0), 0.2),
            track("SIG", "F.Cu", (18.0, 14.0), (24.0, 10.0), 0.2),
            track("WIDE", "F.Cu", (5.0, 4.0), (15.0, 4.0), 1.0),
            track("OTHER", "F.Cu", (12.5, 10.43), (16.0, 11.4), 0.2),
            track("OTHER", "F.Cu", (12.5, 10.43), (12.5, 13.0), 0.2),
        ],
        teardrops: TeardropConfig {
            enabled: true,
            ..Default::default()
        },
        rules: DesignRules {
            clearance_nm: mm(0.15),
            ..Default::default()
        },
        ..Default::default()
    };

    let mut board = BoardIr::from_spec(&spec).unwrap();
    let rep = generate_teardrops(&mut board).unwrap();
    assert!(rep.pad_teardrops >= 2);
    assert!(rep.via_teardrops >= 3);
    assert!(rep.skipped_too_wide >= 2);
    assert!(rep.shrunk_count >= 1);
    for td in &board.filled_teardrops {
        assert!(polygon_signed_area_2(&td.poly) > 0);
    }
    let via_passthrough_tds: Vec<&Teardrop> = board
        .filled_teardrops
        .iter()
        .filter(|t| {
            t.layer == "F.Cu"
                && t.target == TeardropTarget::Via
                && t.anchor == Pt::new(mm(12.0), mm(10.0))
        })
        .collect();
    assert_eq!(via_passthrough_tds.len(), 2);

    let drc = check_board_drc(&board);
    assert!(drc.passed, "teardrop DRC errors: {:?}", drc.violations);
}

#[test]
fn drc_catches_colliding_teardrops_and_zones_clear_them() {
    let mut base = two_layer_board("td_drc");
    base.pours.push(PourSpec {
        name: "GND_TOP".into(),
        net: "GND".into(),
        layer: "F.Cu".into(),
        outline: rect_pts(0.0, 0.0, 20.0, 15.0),
        thermal_relief: false,
        ..Default::default()
    });
    base.placements.push(place("P1", "PAD", 4.0, 7.5, "SIG"));
    base.placements.push(place("P1B", "PAD", 9.0, 7.5, "SIG"));
    base.tracks
        .push(track("SIG", "F.Cu", (4.0, 7.5), (9.0, 7.5), 0.2));
    base.teardrops.enabled = true;
    generate_teardrops(&mut base).unwrap();
    fill_zones(&mut base);
    assert!(check_board_drc(&base).passed);

    let make_td = |net: &str, poly: Vec<Pt>| Teardrop {
        net: net.into(),
        layer: "F.Cu".into(),
        target: TeardropTarget::Pad,
        anchor: poly[0],
        poly,
    };

    let mut b_track = base.clone();
    b_track.pours.clear();
    b_track.filled_pours.clear();
    b_track.tracks.push(Track {
        net: "OTHER".into(),
        layer: "F.Cu".into(),
        a: Pt::new(mm(4.5), mm(8.5)),
        b: Pt::new(mm(6.0), mm(8.5)),
        width: mm(0.2),
        locked: true,
    });
    b_track
        .filled_teardrops
        .push(make_td("SIG", rect_pts(4.5, 7.6, 5.5, 8.35)));
    assert!(
        check_board_drc(&b_track)
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::Clearance)
    );

    let mut b_drill = base.clone();
    b_drill.pours.clear();
    b_drill.filled_pours.clear();
    b_drill.vias.push(Via {
        net: "OTHER".into(),
        pos: Pt::new(mm(14.0), mm(10.0)),
        diameter: mm(0.45),
        drill: mm(0.25),
        layers: ("F.Cu".into(), "B.Cu".into()),
        locked: true,
        tented: true,
    });
    b_drill
        .filled_teardrops
        .push(make_td("SIG", rect_pts(13.2, 9.8, 13.85, 10.2)));
    assert!(
        check_board_drc(&b_drill)
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::DrillToCopper)
    );

    let mut b_edge = base.clone();
    b_edge.pours.clear();
    b_edge.filled_pours.clear();
    b_edge
        .filled_teardrops
        .push(make_td("SIG", rect_pts(0.05, 2.0, 1.0, 2.5)));
    assert!(
        check_board_drc(&b_edge)
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::EdgeClearance)
    );

    let mut b_ko = base.clone();
    b_ko.pours.clear();
    b_ko.filled_pours.clear();
    b_ko.keepouts.push(Keepout {
        kind: KeepoutKind::Track,
        layers: vec!["F.Cu".into()],
        poly: rect_pts(10.0, 2.0, 12.0, 4.0),
        max_height_nm: None,
    });
    b_ko.filled_teardrops
        .push(make_td("SIG", rect_pts(10.5, 2.5, 11.5, 3.5)));
    assert!(
        check_board_drc(&b_ko)
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::Keepout)
    );

    let mut b_mask = base.clone();
    b_mask.pours.clear();
    b_mask.filled_pours.clear();
    b_mask.rules.mask_to_copper_nm = Some(mm(0.2));
    b_mask.placements.push(Placement {
        refdes: "P2".into(),
        footprint: "PAD".into(),
        pos: Pt::new(mm(15.0), mm(5.0)),
        pin_nets: BTreeMap::from([("1".into(), "OTHER".into())]),
        ..Default::default()
    });
    b_mask
        .filled_teardrops
        .push(make_td("SIG", rect_pts(14.0, 4.8, 14.48, 5.2)));
    assert!(
        check_board_drc(&b_mask)
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::SolderMaskToCopper)
    );
}

#[test]
fn fab_verify_catches_missing_rect_pad_teardrop_and_kicad_roundtrip() {
    let mut board = two_layer_board("td_fab");
    board.footprints.insert(
        "RECT".into(),
        smd_fp_def(
            "RECT",
            PadShape::Rect {
                width: mm(1.6),
                height: mm(1.2),
            },
        ),
    );
    board.placements.push(place("U1", "RECT", 4.0, 7.5, "SIG"));
    board.placements.push(place("U2", "RECT", 16.0, 7.5, "SIG"));
    board
        .placements
        .push(place("U3", "PAD", 10.0, 12.0, "OTHER"));
    board
        .tracks
        .push(track("SIG", "F.Cu", (4.0, 7.5), (16.0, 7.5), 0.2));
    board.teardrops.enabled = true;
    generate_teardrops(&mut board).unwrap();
    assert_eq!(board.filled_teardrops.len(), 2);

    let svg = render_board_svg(&board, None, &SvgOptions::default());
    assert!(svg.contains("<path d=\"M"));

    let fab_dir = tmp_dir("td_fab_ok");
    export_fab(&board, &fab_dir, &FabOptions::default()).unwrap();
    let ver_ok = verify_fab_outputs(&board, &fab_dir).unwrap();
    assert!(ver_ok.passed, "verify failed: {:?}", ver_ok.errors);

    let fab_tamper = tmp_dir("td_fab_missing");
    let mut no_td = board.clone();
    no_td.filled_teardrops.clear();
    export_fab(&no_td, &fab_tamper, &FabOptions::default()).unwrap();
    let ver_missing = verify_fab_outputs(&board, &fab_tamper).unwrap();
    assert!(!ver_missing.passed);
    assert!(!ver_missing.connectivity.missing_teardrop_copper.is_empty());

    let kicad_path = tmp_dir("kicad_rt").join("board.kicad_pcb");
    export_kicad_pcb(&board, &kicad_path, true).unwrap();
    let imported = import_kicad_pcb(&kicad_path, None).unwrap();
    assert_eq!(
        imported.filled_teardrops.len(),
        board.filled_teardrops.len()
    );
    assert_eq!(imported.filled_teardrops[0].target, TeardropTarget::Pad);
    assert_eq!(imported.filled_teardrops[0].net, "SIG");
}

#[test]
fn off_center_circle_tight_rect_shrink_and_diff_pair_parity() {
    let mut board = two_layer_board("td_edge_cases");
    board.footprints.insert(
        "BIG_CIRC".into(),
        smd_fp_def("BIG_CIRC", PadShape::Circle { diameter: mm(1.6) }),
    );
    board.footprints.insert(
        "TIGHT_RECT".into(),
        smd_fp_def(
            "TIGHT_RECT",
            PadShape::Rect {
                width: mm(1.2),
                height: mm(0.8),
            },
        ),
    );
    let place_p = |board: &mut BoardIr, refdes: &str, fp: &str, x: f64, y: f64, net: &str| {
        board.placements.push(place(refdes, fp, x, y, net));
    };
    place_p(&mut board, "C1", "BIG_CIRC", 4.0, 11.0, "CIRC");
    place_p(&mut board, "C2", "PAD", 8.0, 11.0, "CIRC");
    board
        .tracks
        .push(track("CIRC", "F.Cu", (4.7, 11.0), (8.0, 11.0), 0.2));
    place_p(&mut board, "R1", "TIGHT_RECT", 4.0, 7.0, "TIGHT");
    place_p(&mut board, "R2", "PAD", 8.0, 7.0, "TIGHT");
    board
        .tracks
        .push(track("TIGHT", "F.Cu", (4.0, 7.0), (8.0, 7.0), 0.6));
    place_p(&mut board, "B1", "PAD", 4.88, 8.7, "BLK");
    place_p(&mut board, "B2", "PAD", 7.0, 8.7, "BLK");
    for (a, b) in [
        ((4.88, 8.7), (4.88, 7.580)),
        ((4.88, 7.580), (7.0, 7.580)),
        ((7.0, 7.580), (7.0, 8.7)),
    ] {
        board.tracks.push(track("BLK", "F.Cu", a, b, 0.15));
    }
    board.constraints.diff_pairs.push(DiffPairRule {
        name: "DP".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_nm: Some(mm(0.2)),
        gap_nm: Some(mm(0.12)),
        ..Default::default()
    });
    place_p(&mut board, "DP1", "PAD", 12.0, 4.0, "DP_P");
    place_p(&mut board, "DP2", "PAD", 16.8, 4.0, "DP_P");
    board
        .tracks
        .push(track("DP_P", "F.Cu", (12.0, 4.0), (16.8, 4.0), 0.2));
    place_p(&mut board, "DN1", "PAD", 13.0, 5.5, "DP_N");
    place_p(&mut board, "DN2", "PAD", 15.8, 5.5, "DP_N");
    for (a, b) in [
        ((13.0, 5.5), (13.0, 4.44)),
        ((13.0, 4.44), (15.8, 4.44)),
        ((15.8, 4.44), (15.8, 5.5)),
    ] {
        board.tracks.push(track("DP_N", "F.Cu", a, b, 0.2));
    }
    board.teardrops = TeardropConfig {
        enabled: true,
        length_ratio: 1.5,
        width_ratio: 0.85,
        ..Default::default()
    };
    let rep = generate_teardrops(&mut board).unwrap();
    assert!(rep.teardrops_added >= 2);
    let circ_td = board
        .filled_teardrops
        .iter()
        .find(|t| t.net == "CIRC")
        .unwrap();
    assert!(BBoxNm::from_pts(&circ_td.poly).max_x <= mm(6.2));
    assert!(
        !board
            .filled_teardrops
            .iter()
            .any(|t| t.net == "TIGHT" && t.anchor == Pt::new(mm(4.0), mm(7.0)))
    );
    assert!(board.filled_teardrops.iter().any(|t| t.net == "DP_P"));
    let drc = check_board_drc(&board);
    assert!(drc.passed, "edge-case DRC errors: {:?}", drc.violations);
}

struct DirGuard(PathBuf);

impl Drop for DirGuard {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

#[test]
fn kicad_export_via_and_pad_teardrops_roundtrip_and_kicad_cli_load() {
    let mut board = two_layer_board("td_kicad_cli");
    board.placements.push(place("U1", "PAD", 4.0, 7.5, "SIG"));
    board.placements.push(place("U2", "PAD", 16.0, 7.5, "SIG"));
    for x in [8.0, 12.0] {
        board.vias.push(Via {
            net: "SIG".into(),
            pos: Pt::new(mm(x), mm(7.5)),
            diameter: mm(0.8),
            drill: mm(0.3),
            layers: ("F.Cu".into(), "B.Cu".into()),
            locked: true,
            tented: true,
        });
    }
    board
        .tracks
        .push(track("SIG", "F.Cu", (4.0, 7.5), (8.0, 7.5), 0.2));
    board
        .tracks
        .push(track("SIG", "B.Cu", (8.0, 7.5), (12.0, 7.5), 0.2));
    board
        .tracks
        .push(track("SIG", "F.Cu", (12.0, 7.5), (16.0, 7.5), 0.2));
    board.teardrops.enabled = true;

    let rep = generate_teardrops(&mut board).unwrap();
    assert!(rep.pad_teardrops >= 2);
    assert!(rep.via_teardrops >= 4);
    let drc = check_board_drc(&board);
    assert!(drc.passed, "teardrop DRC errors: {:?}", drc.violations);

    let dir = DirGuard(tmp_dir("kicad_via_td"));
    let kicad_path = dir.0.join("board.kicad_pcb");
    export_kicad_pcb(&board, &kicad_path, true).unwrap();

    let pcb_text = fs::read_to_string(&kicad_path).unwrap();
    assert_eq!(
        pcb_text.matches("(attr (teardrop (type padvia)))").count(),
        board.filled_teardrops.len()
    );
    assert!(!pcb_text.contains("(type via)"));

    let imported = import_kicad_pcb(&kicad_path, None).unwrap();
    assert_eq!(
        imported.filled_teardrops.len(),
        board.filled_teardrops.len()
    );
    let count_target = |t| {
        imported
            .filled_teardrops
            .iter()
            .filter(|td| td.target == t)
            .count()
    };
    assert_eq!(count_target(TeardropTarget::Pad), rep.pad_teardrops);
    assert_eq!(count_target(TeardropTarget::Via), rep.via_teardrops);

    let kicad_home = dir.0.join("kicad_home");
    fs::create_dir_all(&kicad_home).unwrap();
    let kicad_cmd = || {
        let mut cmd = Command::new("kicad-cli");
        cmd.env("HOME", &kicad_home)
            .env("XDG_CONFIG_HOME", &kicad_home)
            .env("XDG_CACHE_HOME", &kicad_home)
            .env("XDG_DATA_HOME", &kicad_home);
        cmd
    };
    let ver_out = match kicad_cmd().arg("--version").output() {
        Ok(out) => out,
        Err(e) if e.kind() == ErrorKind::NotFound => return,
        Err(e) => panic!("failed to invoke kicad-cli --version: {e}"),
    };
    let major: Option<u32> = String::from_utf8_lossy(&ver_out.stdout)
        .trim()
        .split('.')
        .next()
        .and_then(|s| s.parse().ok());
    if !ver_out.status.success() || major.is_none_or(|m| m < 9) {
        return;
    }

    let drc_out = dir.0.join("drc.json");
    let out = kicad_cmd()
        .args(["pcb", "drc", "--format", "json", "--output"])
        .arg(&drc_out)
        .arg(&kicad_path)
        .output()
        .expect("failed to invoke kicad-cli pcb drc");
    assert!(
        out.status.success(),
        "kicad-cli failed to load exported board: status={}\nstdout={}\nstderr={}",
        out.status,
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr),
    );
    let drc_text = fs::read_to_string(&drc_out).expect("kicad-cli did not write DRC report");
    let drc_json: serde_json::Value =
        serde_json::from_str(&drc_text).expect("invalid kicad-cli DRC JSON");
    let errors: Vec<_> = drc_json["violations"]
        .as_array()
        .expect("DRC JSON missing violations array")
        .iter()
        .filter(|v| v["severity"].as_str() == Some("error"))
        .collect();
    assert!(errors.is_empty(), "kicad-cli DRC errors: {errors:#?}");
    let unconnected = drc_json["unconnected_items"]
        .as_array()
        .expect("DRC JSON missing unconnected_items array");
    assert!(
        unconnected.is_empty(),
        "kicad-cli unconnected items: {unconnected:#?}"
    );
}

#[test]
fn kicad_import_prefers_exact_vertex_anchor_for_via_teardrop_overlapping_pad() {
    let mut board = two_layer_board("td_nonconcentric_via");
    board.footprints.insert(
        "BIG_RECT".into(),
        smd_fp_def(
            "BIG_RECT",
            PadShape::Rect {
                width: mm(2.4),
                height: mm(1.6),
            },
        ),
    );
    board
        .placements
        .push(place("U1", "BIG_RECT", 5.0, 7.5, "SIG"));
    board.placements.push(place("U2", "PAD", 2.0, 7.5, "SIG"));
    let via_pos = Pt::new(mm(5.6), mm(7.5));
    board.vias.push(Via {
        net: "SIG".into(),
        pos: via_pos,
        diameter: mm(0.8),
        drill: mm(0.3),
        layers: ("F.Cu".into(), "B.Cu".into()),
        locked: true,
        tented: true,
    });
    board
        .tracks
        .push(track("SIG", "F.Cu", (5.6, 7.5), (2.0, 7.5), 0.2));
    board.teardrops.enabled = true;

    let rep = generate_teardrops(&mut board).unwrap();
    assert_eq!(rep.via_teardrops, 1);
    assert_eq!(rep.pad_teardrops, 2);

    let imported = parse_kicad_pcb(&render_kicad_pcb(&board), None).unwrap();
    let via_tds: Vec<_> = imported
        .filled_teardrops
        .iter()
        .filter(|td| td.target == TeardropTarget::Via)
        .collect();
    assert_eq!(via_tds.len(), 1);
    assert_eq!(via_tds[0].anchor, via_pos);
    assert!(point_in_polygon(
        Pt::new(mm(5.0), mm(7.5)),
        &via_tds[0].poly
    ));
    assert_eq!(
        imported
            .filled_teardrops
            .iter()
            .filter(|td| td.target == TeardropTarget::Pad)
            .count(),
        rep.pad_teardrops
    );
}
