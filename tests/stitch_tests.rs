use std::collections::{BTreeMap, HashSet};
use std::fs;
use std::path::PathBuf;
use std::process::Command;

use boardc::drc::{ViolationKind, check_board_drc};
use boardc::fab::{FabOptions, export_fab};
use boardc::ir::{
    BoardIr, BoardSpec, DesignRules, FilledPour, FootprintSpec, Graphic, Keepout, KeepoutKind,
    LayerDef, LayerKind, MaxViasRule, PadDef, PadKind, PadShape, Placement, PourPoly, PourSpec, Pt,
    Side, Track, Via, ViaStitchMode, ViaStitchSpec, mm, save_board_json, um,
};
use boardc::pipeline::{BuildOptions, StageKind, compile_board};
use boardc::stitch::{stitch_vias, stitch_vias_with_options};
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
    let dir = std::env::temp_dir().join(format!("boardc_stitch_{tag}_{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

fn layer(name: &str, kind: LayerKind, side: Option<Side>) -> LayerDef {
    LayerDef {
        name: name.into(),
        kind,
        side,
        thickness_nm: None,
    }
}

fn pour(name: &str, net: &str, layer_name: &str, outline: Vec<Pt>) -> PourSpec {
    PourSpec {
        name: name.into(),
        net: net.into(),
        layer: layer_name.into(),
        outline,
        thermal_relief: false,
        ..Default::default()
    }
}

fn place(refdes: &str, fp: &str, x: f64, y: f64, net: &str) -> Placement {
    Placement {
        refdes: refdes.into(),
        footprint: fp.into(),
        pos: Pt::new(mm(x), mm(y)),
        locked: true,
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

fn two_layer_pour_board(name: &str, outline: Vec<Pt>) -> BoardIr {
    let mut footprints = BTreeMap::new();
    footprints.insert(
        "PAD".into(),
        FootprintSpec::Custom {
            pads: vec![PadDef {
                name: "1".into(),
                kind: PadKind::Smd,
                shape: PadShape::Circle { diameter: mm(0.8) },
                pos: Pt::new(0, 0),
                rot_deg: 0.0,
                drill_nm: None,
                drill_size_nm: None,
                layers: vec!["F.Cu".into(), "F.Mask".into()],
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
    let spec = BoardSpec {
        name: name.into(),
        outline: outline.clone(),
        layers: vec![
            layer("F.Cu", LayerKind::Signal, Some(Side::Top)),
            layer("B.Cu", LayerKind::Signal, Some(Side::Bottom)),
        ],
        footprints,
        pours: vec![
            pour("GND_TOP", "GND", "F.Cu", outline.clone()),
            pour("GND_BOT", "GND", "B.Cu", outline),
        ],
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
fn grid_and_staggered_via_stitching_respects_obstacles_and_is_idempotent() {
    let mut board = two_layer_pour_board("stitch_grid", rect_pts(0.0, 0.0, 20.0, 15.0));
    board.cutouts.push(rect_pts(9.0, 6.0, 11.0, 9.0));
    board.keepouts.push(Keepout {
        kind: KeepoutKind::Via,
        layers: Vec::new(),
        poly: rect_pts(13.0, 3.0, 17.0, 7.0),
        max_height_nm: None,
    });
    board.placements.push(place("J1", "PAD", 4.0, 4.0, "GND"));
    board.placements.push(place("S1", "PAD", 2.0, 11.0, "SIG"));
    board.placements.push(place("S2", "PAD", 18.0, 11.0, "SIG"));
    board
        .tracks
        .push(track("SIG", "F.Cu", (2.0, 11.0), (18.0, 11.0), 0.3));
    board.vias.push(Via {
        net: "GND".into(),
        pos: Pt::new(mm(5.0), mm(7.5)),
        diameter: mm(0.5),
        drill: mm(0.25),
        layers: ("F.Cu".into(), "B.Cu".into()),
        locked: true,
        tented: true,
    });
    board.via_stitching.push(ViaStitchSpec {
        net: "GND".into(),
        mode: ViaStitchMode::Grid,
        pitch_nm: mm(3.0),
        ..Default::default()
    });

    let rep1 = stitch_vias(&mut board).unwrap();
    assert!(rep1.total_vias_added >= 8);
    assert!(rep1.specs[0].skipped_keepout > 0 || rep1.specs[0].skipped_edge > 0);
    fill_zones(&mut board);
    let drc = check_board_drc(&board);
    assert!(drc.passed, "unexpected DRC errors: {:?}", drc.violations);
    assert!(
        !drc.violations
            .iter()
            .any(|v| v.kind == ViolationKind::ViaDangling)
    );

    let rep2 = stitch_vias(&mut board).unwrap();
    assert_eq!(rep2.total_vias_added, 0);

    let mut stag = two_layer_pour_board("stitch_stag", rect_pts(0.0, 0.0, 20.0, 16.0));
    stag.via_stitching.push(ViaStitchSpec {
        net: "GND".into(),
        mode: ViaStitchMode::Staggered,
        pitch_nm: mm(3.0),
        ..Default::default()
    });
    let srep = stitch_vias(&mut stag).unwrap();
    assert!(srep.total_vias_added >= 10);
    for (i, va) in stag.vias.iter().enumerate() {
        for vb in &stag.vias[i + 1..] {
            assert!(va.pos.dist(vb.pos) >= mm(3.0) as f64 - 2_000.0);
        }
    }
    let ys: HashSet<i64> = stag.vias.iter().map(|v| v.pos.y).collect();
    assert!(ys.len() >= 3);
    fill_zones(&mut stag);
    assert!(check_board_drc(&stag).passed);
}

#[test]
fn stitching_layers_and_region_filter_and_choke_avoidance() {
    let spec = BoardSpec {
        name: "four_layer_choke".into(),
        outline: rect_pts(0.0, 0.0, 24.0, 14.0),
        layers: vec![
            layer("F.Cu", LayerKind::Signal, Some(Side::Top)),
            layer("In1.Cu", LayerKind::Plane, None),
            layer("In2.Cu", LayerKind::Plane, None),
            layer("B.Cu", LayerKind::Signal, Some(Side::Bottom)),
        ],
        pours: vec![
            pour("GND_TOP", "GND", "F.Cu", rect_pts(0.0, 0.0, 24.0, 14.0)),
            pour("GND_IN2", "GND", "In2.Cu", rect_pts(0.0, 0.0, 24.0, 14.0)),
            PourSpec {
                name: "VCC_NECK".into(),
                net: "VCC".into(),
                layer: "In1.Cu".into(),
                outline: vec![
                    Pt::new(mm(1.0), mm(2.0)),
                    Pt::new(mm(10.0), mm(2.0)),
                    Pt::new(mm(10.0), mm(6.5)),
                    Pt::new(mm(14.0), mm(6.5)),
                    Pt::new(mm(14.0), mm(2.0)),
                    Pt::new(mm(23.0), mm(2.0)),
                    Pt::new(mm(23.0), mm(12.0)),
                    Pt::new(mm(14.0), mm(12.0)),
                    Pt::new(mm(14.0), mm(7.5)),
                    Pt::new(mm(10.0), mm(7.5)),
                    Pt::new(mm(10.0), mm(12.0)),
                    Pt::new(mm(1.0), mm(12.0)),
                ],
                min_width_nm: mm(0.3),
                thermal_relief: false,
                remove_islands: false,
                ..Default::default()
            },
        ],
        via_stitching: vec![ViaStitchSpec {
            net: "GND".into(),
            mode: ViaStitchMode::Grid,
            pitch_nm: mm(2.0),
            layers: vec!["F.Cu".into(), "In2.Cu".into()],
            region: rect_pts(2.0, 3.0, 22.0, 11.0),
            avoid_plane_chokes: true,
            ..Default::default()
        }],
        ..Default::default()
    };
    let mut board = BoardIr::from_spec(&spec).unwrap();
    let rep = stitch_vias(&mut board).unwrap();
    assert!(rep.total_vias_added > 0);
    assert!(rep.specs[0].skipped_choke > 0);
    assert_eq!(rep.chokes_after, 0);
    for v in &board.vias {
        assert!(v.pos.x >= mm(2.0) && v.pos.x <= mm(22.0));
        assert!(v.pos.y >= mm(2.0) && v.pos.y <= mm(12.0));
    }
    let zrep = fill_zones(&mut board);
    assert!(zrep.chokes.is_empty());
    assert!(check_board_drc(&board).passed);
}

#[test]
fn perimeter_via_fencing_rect_and_l_shape_passes_drc_and_verify() {
    let l_outline = vec![
        Pt::new(0, 0),
        Pt::new(mm(24.0), 0),
        Pt::new(mm(24.0), mm(10.0)),
        Pt::new(mm(12.0), mm(10.0)),
        Pt::new(mm(12.0), mm(20.0)),
        Pt::new(0, mm(20.0)),
    ];
    let mut board = two_layer_pour_board("fence_l", l_outline);
    board.placements.push(place("S1", "PAD", 2.5, 5.0, "SIG"));
    board.placements.push(place("S2", "PAD", 10.0, 5.0, "SIG"));
    board
        .tracks
        .push(track("SIG", "F.Cu", (2.5, 5.0), (10.0, 5.0), 0.25));
    board.via_stitching.push(ViaStitchSpec {
        net: "GND".into(),
        mode: ViaStitchMode::Perimeter,
        pitch_nm: mm(2.5),
        edge_offset_nm: Some(mm(0.8)),
        ..Default::default()
    });
    let rep = stitch_vias(&mut board).unwrap();
    assert!(rep.total_vias_added >= 20);
    fill_zones(&mut board);
    let drc = check_board_drc(&board);
    assert!(drc.passed, "perimeter DRC errors: {:?}", drc.violations);

    let dir = tmp_dir("fence");
    export_fab(&board, &dir, &FabOptions::default()).unwrap();
    let ver = verify_fab_outputs(&board, &dir).unwrap();
    assert!(ver.passed, "verify failed: {:?}", ver.errors);
}

#[test]
fn self_net_dead_pocket_choke_avoidance_and_region_inset() {
    let mut board = two_layer_pour_board("self_choke", rect_pts(0.0, 0.0, 20.0, 12.0));
    board.pours[0].remove_islands = true;
    board.pours[1].remove_islands = true;
    board.placements.push(Placement {
        refdes: "G1".into(),
        footprint: "PAD".into(),
        pos: Pt::new(mm(4.0), mm(6.0)),
        locked: true,
        pin_nets: BTreeMap::from([("1".into(), "GND".into())]),
        ..Default::default()
    });
    board.placements.push(Placement {
        refdes: "G2".into(),
        footprint: "PAD".into(),
        side: Side::Bottom,
        pos: Pt::new(mm(16.0), mm(6.0)),
        locked: true,
        pin_nets: BTreeMap::from([("1".into(), "GND".into())]),
        ..Default::default()
    });
    board.keepouts.push(Keepout {
        kind: KeepoutKind::Copper,
        layers: vec!["F.Cu".into()],
        poly: rect_pts(9.5, 0.0, 10.5, 12.0),
        max_height_nm: None,
    });
    board.via_stitching.push(ViaStitchSpec {
        net: "GND".into(),
        mode: ViaStitchMode::Grid,
        pitch_nm: mm(3.0),
        avoid_plane_chokes: true,
        ..Default::default()
    });
    let mut unsafe_b = board.clone();
    unsafe_b.via_stitching[0].avoid_plane_chokes = false;
    stitch_vias(&mut unsafe_b).unwrap();
    assert!(!fill_zones(&mut unsafe_b).chokes.is_empty());

    let rep = stitch_vias(&mut board).unwrap();
    assert_eq!(rep.chokes_after, 0);
    assert!(rep.specs[0].skipped_choke > 0);
    assert!(fill_zones(&mut board).chokes.is_empty());

    let mut reg_b = two_layer_pour_board("reg_inset", rect_pts(0.0, 0.0, 20.0, 20.0));
    reg_b.via_stitching.push(ViaStitchSpec {
        net: "GND".into(),
        mode: ViaStitchMode::Grid,
        pitch_nm: mm(2.0),
        edge_offset_nm: Some(mm(3.0)),
        region: rect_pts(8.0, 8.0, 12.0, 12.0),
        ..Default::default()
    });
    let r_rep = stitch_vias(&mut reg_b).unwrap();
    assert!(r_rep.total_vias_added >= 4);
    for v in &reg_b.vias {
        assert!(v.pos.x >= mm(8.0) && v.pos.x <= mm(12.0));
        assert!(v.pos.y >= mm(8.0) && v.pos.y <= mm(12.0));
    }
}

#[test]
fn untented_mask_bridge_multi_spec_m2c_and_silk_to_mask() {
    let mut board = two_layer_pour_board("untented_mask", rect_pts(0.0, 0.0, 24.0, 16.0));
    board.rules.min_mask_bridge_nm = Some(mm(0.25));
    board.rules.mask_to_copper_nm = Some(mm(0.2));
    board.rules.silk_to_mask_nm = Some(mm(0.2));
    board.graphics.push(Graphic::Line {
        layer: "F.Silk".into(),
        a: Pt::new(mm(2.0), mm(8.0)),
        b: Pt::new(mm(22.0), mm(8.0)),
        width: mm(0.15),
    });
    board.pours.push(PourSpec {
        name: "VCC_TOP".into(),
        net: "VCC".into(),
        layer: "F.Cu".into(),
        outline: rect_pts(15.0, 2.0, 22.0, 14.0),
        priority: 1,
        thermal_relief: false,
        ..Default::default()
    });
    board.pours.push(PourSpec {
        name: "VCC_BOT".into(),
        net: "VCC".into(),
        layer: "B.Cu".into(),
        outline: rect_pts(15.0, 2.0, 22.0, 14.0),
        priority: 1,
        thermal_relief: false,
        ..Default::default()
    });
    board.via_stitching = vec![
        ViaStitchSpec {
            net: "GND".into(),
            mode: ViaStitchMode::Grid,
            pitch_nm: mm(0.75),
            tented: false,
            ..Default::default()
        },
        ViaStitchSpec {
            net: "VCC".into(),
            mode: ViaStitchMode::Grid,
            pitch_nm: mm(2.0),
            tented: true,
            ..Default::default()
        },
    ];
    let rep = stitch_vias(&mut board).unwrap();
    assert!(rep.total_vias_added > 0);
    fill_zones(&mut board);
    let drc = check_board_drc(&board);
    assert!(drc.passed, "untented mask DRC errors: {:?}", drc.violations);
}

#[test]
fn no_refill_respects_prebaked_pours_and_max_vias_caps_stitching() {
    let mut board = two_layer_pour_board("no_refill_cap", rect_pts(0.0, 0.0, 20.0, 14.0));
    board.filled_pours.push(FilledPour {
        net: "OTHER".into(),
        layer: "F.Cu".into(),
        priority: 5,
        polys: vec![PourPoly {
            outer: rect_pts(8.0, 4.0, 14.0, 10.0),
            holes: Vec::new(),
        }],
    });
    let specs = vec![ViaStitchSpec {
        net: "GND".into(),
        mode: ViaStitchMode::Grid,
        pitch_nm: mm(2.0),
        ..Default::default()
    }];
    let rep = stitch_vias_with_options(&mut board, &specs, true).unwrap();
    assert!(rep.total_vias_added > 0);
    for v in &board.vias {
        let in_other =
            v.pos.x >= mm(7.8) && v.pos.x <= mm(14.2) && v.pos.y >= mm(3.8) && v.pos.y <= mm(10.2);
        assert!(
            !in_other,
            "via placed inside prebaked OTHER pour: {:?}",
            v.pos
        );
    }

    let mut capped = two_layer_pour_board("max_vias", rect_pts(0.0, 0.0, 20.0, 14.0));
    capped.constraints.max_vias.push(MaxViasRule {
        nets: vec!["GND".into()],
        max_vias: 3,
    });
    capped.via_stitching = specs;
    let c_rep = stitch_vias(&mut capped).unwrap();
    assert_eq!(c_rep.total_vias_added, 3);
    assert_eq!(capped.vias.len(), 3);
    fill_zones(&mut capped);
    let drc = check_board_drc(&capped);
    assert!(
        !drc.violations
            .iter()
            .any(|v| v.kind == ViolationKind::MaxVias)
    );
}

#[test]
fn pipeline_caching_and_cli_stitch_validation() {
    let dir = tmp_dir("pipeline_cache");
    let cache_dir = dir.join("cache");
    let mut spec = BoardSpec {
        name: "pipe_stitch_td".into(),
        size_nm: Some([mm(24.0), mm(16.0)]),
        layers: vec![
            layer("F.Cu", LayerKind::Signal, Some(Side::Top)),
            layer("B.Cu", LayerKind::Signal, Some(Side::Bottom)),
        ],
        pours: vec![
            pour("G1", "GND", "F.Cu", rect_pts(0.0, 0.0, 24.0, 16.0)),
            pour("G2", "GND", "B.Cu", rect_pts(0.0, 0.0, 24.0, 16.0)),
        ],
        footprints: BTreeMap::from([(
            "PAD".into(),
            FootprintSpec::Custom {
                pads: vec![PadDef {
                    name: "1".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Circle { diameter: mm(1.0) },
                    pos: Pt::new(0, 0),
                    rot_deg: 0.0,
                    drill_nm: None,
                    drill_size_nm: None,
                    layers: vec!["F.Cu".into(), "F.Mask".into()],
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
        )]),
        placements: vec![
            place("U1", "PAD", 4.0, 8.0, "SIG"),
            place("U2", "PAD", 20.0, 8.0, "SIG"),
        ],
        tracks: vec![track("SIG", "F.Cu", (4.0, 8.0), (20.0, 8.0), 0.2)],
        ..Default::default()
    };

    let cfg = BuildOptions {
        cache_dir,
        use_cache: true,
        emit_outputs: false,
        ..Default::default()
    };
    let r1 = compile_board(BoardIr::from_spec(&spec).unwrap(), &cfg).unwrap();
    assert!(r1.ok);
    spec.via_stitching.push(ViaStitchSpec {
        net: "GND".into(),
        mode: ViaStitchMode::Perimeter,
        pitch_nm: mm(4.0),
        ..Default::default()
    });
    spec.teardrops.enabled = true;
    let r2 = compile_board(BoardIr::from_spec(&spec).unwrap(), &cfg).unwrap();
    assert!(r2.ok);
    assert!(r2.stage_hit(StageKind::Route));
    assert!(!r2.stage_hit(StageKind::Zones));
    assert!(r2.stitch.as_ref().unwrap().total_vias_added > 0);
    assert_eq!(r2.teardrops.as_ref().unwrap().teardrops_added, 2);

    let r3 = compile_board(BoardIr::from_spec(&spec).unwrap(), &cfg).unwrap();
    assert!(r3.stage_hit(StageKind::Zones));
    assert!(r3.stage_hit(StageKind::Drc));

    let cli_in = dir.join("in.board.json");
    let cli_stitched = dir.join("stitched.board.json");
    let cli_td = dir.join("td.board.json");
    save_board_json(&r1.board, &cli_in).unwrap();
    let bin = env!("CARGO_BIN_EXE_boardc");
    let out_stitch = Command::new(bin)
        .args([
            "stitch",
            cli_in.to_str().unwrap(),
            "-o",
            cli_stitched.to_str().unwrap(),
            "--net",
            "GND",
            "--mode",
            "grid",
            "--pitch-mm",
            "4.0",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(out_stitch.status.success());
    let out_td = Command::new(bin)
        .args([
            "teardrops",
            cli_stitched.to_str().unwrap(),
            "-o",
            cli_td.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(out_td.status.success());

    let mut bad = spec.clone();
    bad.via_stitching = vec![ViaStitchSpec {
        net: " GND".into(),
        ..Default::default()
    }];
    assert!(BoardIr::from_spec(&bad).is_err());
    bad.via_stitching = vec![ViaStitchSpec {
        net: "GND".into(),
        pitch_nm: 1_000,
        ..Default::default()
    }];
    assert!(BoardIr::from_spec(&bad).is_err());
    bad.via_stitching = vec![ViaStitchSpec {
        net: "GND".into(),
        layers: vec!["F.Cu".into()],
        ..Default::default()
    }];
    assert!(BoardIr::from_spec(&bad).is_err());
    bad.via_stitching = vec![ViaStitchSpec {
        net: "GND".into(),
        layers: vec!["Nope.Cu".into(), "F.Cu".into()],
        ..Default::default()
    }];
    assert!(BoardIr::from_spec(&bad).is_err());
}

#[test]
fn issue97_same_net_stitching_via_respects_smd_mask_dam() {
    let smd_gnd_fp = FootprintSpec::Custom {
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
            layers: vec!["F.Cu".into(), "F.Mask".into()],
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
    };

    for (label, tented, min_bridge, mask_exp_um) in [
        ("tented_bridge", true, Some(um(250.0)), 50.0),
        ("untented_default", false, None, 200.0),
    ] {
        let mut board = two_layer_pour_board(label, rect_pts(0.0, 0.0, 16.0, 16.0));
        board.rules.clearance_nm = um(80.0);
        board.rules.via_dia_nm = um(300.0);
        board.rules.via_drill_nm = um(150.0);
        board.rules.min_annular_ring_nm = um(50.0);
        board.rules.mask_expansion_nm = um(mask_exp_um);
        board.rules.min_mask_bridge_nm = min_bridge;
        board
            .footprints
            .insert("GND_PAD".into(), smd_gnd_fp.resolve("GND_PAD").unwrap());
        board
            .placements
            .push(place("U1", "GND_PAD", 8.0, 8.0, "GND"));
        board.via_stitching.push(ViaStitchSpec {
            net: "GND".into(),
            mode: ViaStitchMode::Grid,
            pitch_nm: um(350.0),
            via_dia_nm: Some(um(300.0)),
            via_drill_nm: Some(um(150.0)),
            clearance_nm: Some(um(50.0)),
            tented,
            region: rect_pts(6.0, 6.0, 10.0, 10.0),
            ..Default::default()
        });
        let rep = stitch_vias(&mut board).unwrap();
        assert!(rep.total_vias_added > 0, "{label}: expected stitching vias");
        assert!(
            rep.specs[0].skipped_clearance > 0,
            "{label}: expected mask-dam candidates near SMD pad to be rejected"
        );
        fill_zones(&mut board);
        let drc = check_board_drc(&board);
        assert!(
            drc.passed
                && drc
                    .violations
                    .iter()
                    .all(|v| v.kind != ViolationKind::ViaAtSmd),
            "{label} stitching produced DRC violations: {:?}",
            drc.violations
        );
    }
}
