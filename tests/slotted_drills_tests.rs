use std::collections::BTreeMap;
use std::fs;
use std::path::PathBuf;

use boardc::drc::{ViolationKind, check_board_drc};
use boardc::fab::{FabOptions, export_fab, render_drill_report};
use boardc::geom::{
    courtyard_world_polygon, pad_drill_world_shape, pad_to_world_shape, point_in_polygon,
};
use boardc::ir::{
    BoardIr, BoardSpec, Constraints, DesignRules, FootprintDef, FootprintSpec, Keepout,
    KeepoutKind, LayerDef, LayerKind, MatchGroupRule, NetDef, PadDef, PadKind, PadShape, Placement,
    PourPoly, PourSpec, Pt, Side, Track, load_board_json, mm, save_board_json,
};
use boardc::kicad_export::export_kicad_pcb;
use boardc::kicad_io::{parse_kicad_mod, parse_kicad_pcb};
use boardc::place::{PlaceOptions, PowerViaOptions, legalize_placement, solve_power_vias};
use boardc::route::{RouteOptions, route_board_ir};
use boardc::shapes::ResolvedShape;
use boardc::spec::validate_board_ir_pins;
use boardc::svg::{SvgOptions, SvgView, render_board_svg};
use boardc::tune::{TuneOptions, tune_match_groups};
use boardc::verify::verify_fab_outputs;
use boardc::zones::fill_zones;

fn fresh_tmp_dir(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("boardc_slot_{name}_{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

fn rect_pts(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<Pt> {
    vec![
        Pt::new(mm(x0), mm(y0)),
        Pt::new(mm(x1), mm(y0)),
        Pt::new(mm(x1), mm(y1)),
        Pt::new(mm(x0), mm(y1)),
    ]
}

fn point_in_filled_pour(p: Pt, polys: &[PourPoly]) -> bool {
    polys.iter().any(|poly| {
        point_in_polygon(p, &poly.outer) && !poly.holes.iter().any(|h| point_in_polygon(p, h))
    })
}

fn base_board(w_mm: f64, h_mm: f64) -> BoardIr {
    let mut ir = BoardIr::from_spec(&BoardSpec {
        name: "slot_test".into(),
        outline: rect_pts(0.0, 0.0, w_mm, h_mm),
        rules: DesignRules {
            clearance_nm: mm(0.15),
            hole_to_hole_nm: mm(0.5),
            hole_clearance_nm: Some(mm(0.25)),
            edge_clearance_nm: mm(0.5),
            min_annular_ring_nm: mm(0.15),
            ..Default::default()
        },
        ..Default::default()
    })
    .unwrap();
    ir.layers = vec![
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
    ];
    ir
}

fn make_pad(
    name: &str,
    kind: PadKind,
    shape: PadShape,
    pos: Pt,
    rot_deg: f64,
    drill_size_nm: Option<[i64; 2]>,
    layers: Vec<&str>,
) -> PadDef {
    PadDef {
        name: name.into(),
        kind,
        shape,
        pos,
        rot_deg,
        drill_nm: None,
        drill_size_nm,
        layers: layers.into_iter().map(String::from).collect(),
        mask_margin_nm: None,
        paste_margin_nm: None,
    }
}

#[test]
fn toml_json_drill_size_nm_parsing_and_validation() {
    let toml_src = r#"
name = "slot_toml"
size_nm = [20000000, 20000000]

[footprints.SLOT]
kind = "custom"
[[footprints.SLOT.pads]]
name = "1"
kind = "tht"
shape = { shape = "oval", width = 1400000, height = 2600000 }
pos = { x = 0, y = 0 }
drill_size_nm = [600000, 1800000]
layers = ["*.Cu", "*.Mask"]

[[placements]]
refdes = "J1"
footprint = "SLOT"
pos = { x = 10000000, y = 10000000 }
"#;
    let spec: BoardSpec = toml::from_str(toml_src).expect("parse toml");
    let ir = BoardIr::from_spec(&spec).expect("valid slotted spec");
    let pad = &ir.footprints["SLOT"].pads[0];
    assert_eq!(pad.drill_nm, None);
    assert_eq!(pad.drill_size_nm, Some([mm(0.6), mm(1.8)]));
    assert_eq!(pad.effective_drill_size(), Some([mm(0.6), mm(1.8)]));

    let dir = fresh_tmp_dir("json_rt");
    let json_path = dir.join("board.json");
    save_board_json(&ir, &json_path).unwrap();
    let loaded = load_board_json(&json_path).unwrap();
    assert_eq!(
        loaded.footprints["SLOT"].pads[0].drill_size_nm,
        Some([mm(0.6), mm(1.8)])
    );
    validate_board_ir_pins(&loaded, &json_path).unwrap();

    // Reject non-positive drill_size_nm.
    let mut bad_zero = spec.clone();
    if let FootprintSpec::Custom { pads, .. } = bad_zero.footprints.get_mut("SLOT").unwrap() {
        pads[0].drill_size_nm = Some([0, mm(1.8)]);
    }
    assert!(BoardIr::from_spec(&bad_zero).is_err());

    let mut bad_neg = spec.clone();
    if let FootprintSpec::Custom { pads, .. } = bad_neg.footprints.get_mut("SLOT").unwrap() {
        pads[0].drill_size_nm = Some([mm(0.6), -mm(1.0)]);
    }
    assert!(BoardIr::from_spec(&bad_neg).is_err());

    // Reject both drill_nm and drill_size_nm set on the same pad.
    let mut bad_both = spec;
    if let FootprintSpec::Custom { pads, .. } = bad_both.footprints.get_mut("SLOT").unwrap() {
        pads[0].drill_nm = Some(mm(0.6));
    }
    assert!(BoardIr::from_spec(&bad_both).is_err());

    let mut ir_both = ir;
    ir_both.footprints.get_mut("SLOT").unwrap().pads[0].drill_nm = Some(mm(0.6));
    assert!(validate_board_ir_pins(&ir_both, &json_path).is_err());
}

#[test]
fn rotated_and_bottom_flipped_slotted_pad_world_capsule() {
    let pad = make_pad(
        "1",
        PadKind::Tht,
        PadShape::Oval {
            width: mm(1.2),
            height: mm(2.6),
        },
        Pt::new(mm(1.5), mm(0.8)),
        37.0,
        Some([mm(0.6), mm(2.0)]),
        vec!["*.Cu", "*.Mask"],
    );
    for side in [Side::Top, Side::Bottom] {
        let pl = Placement {
            refdes: "J1".into(),
            footprint: "SLOT".into(),
            pos: Pt::new(mm(10.0), mm(20.0)),
            rot_deg: 28.0,
            side,
            ..Default::default()
        };
        let copper_shape = pad_to_world_shape(&pad, &pl, 16);
        let drill_shape = pad_drill_world_shape(&pad, &pl).expect("drill shape");
        match (copper_shape, drill_shape) {
            (
                ResolvedShape::Capsule {
                    a: ca,
                    b: cb,
                    radius: cr,
                },
                ResolvedShape::Capsule {
                    a: da,
                    b: db,
                    radius: dr,
                },
            ) => {
                assert_eq!(cr, mm(0.6));
                assert_eq!(dr, mm(0.3));
                // Same orientation and half-span (0.7 mm), so endpoints must match within 2 nm.
                assert!(ca.dist(da) <= 2.0, "{side:?}: ca={ca:?} da={da:?}");
                assert!(cb.dist(db) <= 2.0, "{side:?}: cb={cb:?} db={db:?}");
                assert!((da.dist(db) - mm(1.4) as f64).abs() <= 2.0);
            }
            other => panic!("expected Capsule pair, got {other:?}"),
        }
    }
}

#[test]
fn kicad_mod_and_kicad_pcb_oval_drill_round_trip() {
    let mod_src = r#"(footprint "SlotMod"
        (version 20241229)
        (layer "F.Cu")
        (pad "1" thru_hole oval (at 0 0 15) (size 1.4 2.6) (drill oval 0.7 1.8) (layers "*.Cu" "*.Mask"))
        (pad "2" np_thru_hole oval (at 3.0 0) (size 0.8 0.8) (drill 0.8 0.8) (layers "*.Cu" "*.Mask"))
    )"#;
    let fp = parse_kicad_mod(mod_src).unwrap();
    assert_eq!(fp.pads[0].drill_nm, None);
    assert_eq!(fp.pads[0].drill_size_nm, Some([mm(0.7), mm(1.8)]));
    assert_eq!(fp.pads[1].drill_nm, Some(mm(0.8)));
    assert_eq!(fp.pads[1].drill_size_nm, None);

    let mut board = base_board(30.0, 20.0);
    board.footprints.insert("SlotMod".into(), fp);
    board.placements.push(Placement {
        refdes: "J1".into(),
        footprint: "SlotMod".into(),
        pos: Pt::new(mm(10.0), mm(10.0)),
        rot_deg: 25.0,
        side: Side::Bottom,
        ..Default::default()
    });
    let dir = fresh_tmp_dir("kicad_rt");
    let pcb_path = dir.join("slot.kicad_pcb");
    export_kicad_pcb(&board, &pcb_path, false).unwrap();
    let pcb_text = fs::read_to_string(&pcb_path).unwrap();
    assert!(pcb_text.contains("(drill oval 0.700000 1.800000)"));

    let reimported = parse_kicad_pcb(&pcb_text, None).unwrap();
    let fp_key = &reimported.placements[0].footprint;
    let repad = &reimported.footprints[fp_key].pads[0];
    assert_eq!(repad.drill_nm, None);
    assert_eq!(repad.drill_size_nm, Some([mm(0.7), mm(1.8)]));
    assert_eq!(
        pad_drill_world_shape(repad, &reimported.placements[0]),
        pad_drill_world_shape(&board.footprints["SlotMod"].pads[0], &board.placements[0])
    );
}

#[test]
fn drc_slotted_drills_h2h_copper_annular_and_edge() {
    // 1) HoleToHole: slot-to-hole and slot-to-slot near ends (centers are far apart!).
    let mut board = base_board(30.0, 20.0);
    // Build FootprintDef directly on BoardIr.
    board.footprints.insert(
        "SLOT_NPTH".into(),
        boardc::ir::FootprintDef {
            name: "SLOT_NPTH".into(),
            pads: vec![make_pad(
                "",
                PadKind::Npth,
                PadShape::Oval {
                    width: mm(4.0),
                    height: mm(0.8),
                },
                Pt::new(0, 0),
                0.0,
                Some([mm(4.0), mm(0.8)]),
                vec!["*.Cu", "*.Mask"],
            )],
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            pin_types: BTreeMap::new(),
            pin_labels: Default::default(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    board.footprints.insert(
        "HOLE".into(),
        boardc::ir::FootprintDef {
            name: "HOLE".into(),
            pads: vec![PadDef {
                name: "".into(),
                kind: PadKind::Npth,
                shape: PadShape::Circle { diameter: mm(0.8) },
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
            pin_types: BTreeMap::new(),
            pin_labels: Default::default(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    // Slot at x=10, spanning x=[8.0, 12.0]. Round hole at x=12.6 (edge dist 0.2 < 0.5).
    // Second slot at x=5.5, spanning x=[3.5, 7.5] (edge dist to first slot = 0.5? make 5.7 -> dist 0.3 < 0.5).
    board.placements.push(Placement {
        refdes: "H1".into(),
        footprint: "SLOT_NPTH".into(),
        pos: Pt::new(mm(10.0), mm(10.0)),
        ..Default::default()
    });
    board.placements.push(Placement {
        refdes: "H2".into(),
        footprint: "HOLE".into(),
        pos: Pt::new(mm(12.6), mm(10.0)),
        ..Default::default()
    });
    board.placements.push(Placement {
        refdes: "H3".into(),
        footprint: "SLOT_NPTH".into(),
        pos: Pt::new(mm(5.7), mm(10.0)),
        ..Default::default()
    });
    // Track near H1's top-right slot edge: slot top edge is y=10.4, x=8.4..11.6. Track at y=10.65 (dist=0.15 < 0.25).
    board.tracks.push(Track {
        net: "N1".into(),
        layer: "F.Cu".into(),
        width: mm(0.2),
        a: Pt::new(mm(11.4), mm(10.65)),
        b: Pt::new(mm(11.4), mm(14.0)),
        locked: false,
    });
    let rep = check_board_drc(&board);
    let h2h_count = rep
        .violations
        .iter()
        .filter(|v| v.kind == ViolationKind::HoleToHole)
        .count();
    assert_eq!(
        h2h_count, 2,
        "expected slot-hole + slot-slot HoleToHole: {:?}",
        rep.violations
    );
    assert!(
        rep.violations
            .iter()
            .any(|v| v.kind == ViolationKind::DrillToCopper),
        "expected DrillToCopper near slot end: {:?}",
        rep.violations
    );

    // 2) MinAnnularRing: minor axis passes (0.4 mm >= 0.15 mm) while major axis fails (0.05 mm < 0.15 mm).
    let mut ring_board = base_board(20.0, 20.0);
    ring_board.footprints.insert(
        "BAD_RING".into(),
        boardc::ir::FootprintDef {
            name: "BAD_RING".into(),
            pads: vec![make_pad(
                "1",
                PadKind::Tht,
                PadShape::Oval {
                    width: mm(1.4),
                    height: mm(2.5),
                },
                Pt::new(0, 0),
                0.0,
                Some([mm(0.6), mm(2.4)]),
                vec!["*.Cu", "*.Mask"],
            )],
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            pin_types: BTreeMap::new(),
            pin_labels: Default::default(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    ring_board.footprints.insert(
        "POLY_BAD".into(),
        boardc::ir::FootprintDef {
            name: "POLY_BAD".into(),
            pads: vec![make_pad(
                "1",
                PadKind::Tht,
                PadShape::Poly {
                    verts: rect_pts(-1.0, -1.0, 1.0, 1.0),
                },
                Pt::new(0, 0),
                0.0,
                Some([mm(1.9), mm(0.6)]),
                vec!["*.Cu", "*.Mask"],
            )],
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            pin_types: BTreeMap::new(),
            pin_labels: Default::default(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    ring_board.placements.push(Placement {
        refdes: "J1".into(),
        footprint: "BAD_RING".into(),
        pos: Pt::new(mm(5.0), mm(10.0)),
        ..Default::default()
    });
    ring_board.placements.push(Placement {
        refdes: "J2".into(),
        footprint: "POLY_BAD".into(),
        pos: Pt::new(mm(12.0), mm(10.0)),
        ..Default::default()
    });
    let ring_rep = check_board_drc(&ring_board);
    let ring_fails: Vec<_> = ring_rep
        .violations
        .iter()
        .filter(|v| v.kind == ViolationKind::MinAnnularRing)
        .collect();
    assert_eq!(
        ring_fails.len(),
        2,
        "expected 2 MinAnnularRing fails: {ring_fails:?}"
    );
    assert_eq!(ring_fails[0].measured_nm, mm(0.05));
    assert_eq!(ring_fails[1].measured_nm, mm(0.05));

    // 3) EdgeClearance to slot end (center is 2.0 mm inside, end reaches 0.2 mm from edge < 0.5 mm).
    let mut edge_board = base_board(20.0, 20.0);
    edge_board.footprints.insert(
        "EDGE_SLOT".into(),
        boardc::ir::FootprintDef {
            name: "EDGE_SLOT".into(),
            pads: vec![make_pad(
                "",
                PadKind::Npth,
                PadShape::Oval {
                    width: mm(3.6),
                    height: mm(0.8),
                },
                Pt::new(0, 0),
                0.0,
                Some([mm(3.6), mm(0.8)]),
                vec!["*.Cu", "*.Mask"],
            )],
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            pin_types: BTreeMap::new(),
            pin_labels: Default::default(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    edge_board.placements.push(Placement {
        refdes: "H1".into(),
        footprint: "EDGE_SLOT".into(),
        pos: Pt::new(mm(2.0), mm(10.0)),
        ..Default::default()
    });
    let edge_rep = check_board_drc(&edge_board);
    assert!(
        edge_rep
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::EdgeClearance),
        "expected EdgeClearance to slot end: {:?}",
        edge_rep.violations
    );
}

#[test]
fn zone_antipad_and_router_avoid_slotted_npth() {
    let mut board = base_board(24.0, 16.0);
    board.rules.hole_clearance_nm = None;
    board.footprints.insert(
        "SLOT".into(),
        boardc::ir::FootprintDef {
            name: "SLOT".into(),
            pads: vec![make_pad(
                "",
                PadKind::Npth,
                PadShape::Circle { diameter: 0 },
                Pt::new(0, 0),
                90.0,
                Some([mm(4.0), mm(0.8)]),
                vec!["*.Cu", "*.Mask"],
            )],
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            pin_types: BTreeMap::new(),
            pin_labels: Default::default(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    board.footprints.insert(
        "PAD".into(),
        boardc::ir::FootprintDef {
            name: "PAD".into(),
            pads: vec![make_pad(
                "1",
                PadKind::Smd,
                PadShape::Rect {
                    width: mm(0.8),
                    height: mm(0.8),
                },
                Pt::new(0, 0),
                0.0,
                None,
                vec!["F.Cu", "F.Mask", "F.Paste"],
            )],
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            pin_types: BTreeMap::new(),
            pin_labels: Default::default(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    // Vertical NPTH slot at (12, 8), spanning y=[6.0, 10.0], width 0.8 (x=[11.6, 12.4]).
    board.placements.push(Placement {
        refdes: "H1".into(),
        footprint: "SLOT".into(),
        pos: Pt::new(mm(12.0), mm(8.0)),
        ..Default::default()
    });
    board.placements.push(Placement {
        refdes: "U1".into(),
        footprint: "PAD".into(),
        pos: Pt::new(mm(6.0), mm(8.0)),
        pin_nets: BTreeMap::from([("1".into(), "SIG".into())]),
        ..Default::default()
    });
    board.placements.push(Placement {
        refdes: "U2".into(),
        footprint: "PAD".into(),
        pos: Pt::new(mm(18.0), mm(8.0)),
        pin_nets: BTreeMap::from([("1".into(), "SIG".into())]),
        ..Default::default()
    });
    board.nets.insert(
        "SIG".into(),
        NetDef {
            name: "SIG".into(),
            class: "Default".into(),
            pins: vec![("U1".into(), "1".into()), ("U2".into(), "1".into())],
            ignore_route: false,
            power_driven: false,
            ..Default::default()
        },
    );

    // Route around vertical slot barrier.
    let summary = route_board_ir(&mut board, &RouteOptions::default()).expect("route_board_ir");
    assert_eq!(summary.unconnected_pairs, 0);

    // Fill B.Cu GND zone over board and verify antipad clears slot ends (y=6.0 and y=10.0).
    board.pours.push(PourSpec {
        name: "GND_B".into(),
        net: "GND".into(),
        layer: "B.Cu".into(),
        outline: rect_pts(1.0, 1.0, 23.0, 15.0),
        remove_islands: false,
        ..Default::default()
    });
    fill_zones(&mut board);
    let b_pour = &board.filled_pours[0].polys;
    assert!(!point_in_filled_pour(Pt::new(mm(12.0), mm(6.1)), b_pour));
    assert!(!point_in_filled_pour(Pt::new(mm(12.0), mm(10.1)), b_pour));
    assert!(point_in_filled_pour(Pt::new(mm(12.0), mm(12.5)), b_pour));

    let drc = check_board_drc(&board);
    assert!(
        drc.violations.is_empty(),
        "expected 0 DRC violations after routing & zone fill around NPTH slot: {:?}",
        drc.violations
    );
}

#[test]
fn export_fab_and_verify_g85_slots_and_plated_connectivity() {
    let mut board = base_board(30.0, 20.0);
    board.layers = vec![
        LayerDef {
            name: "F.Cu".into(),
            kind: LayerKind::Signal,
            side: Some(Side::Top),
            thickness_nm: None,
        },
        LayerDef {
            name: "In1.Cu".into(),
            kind: LayerKind::Signal,
            side: None,
            thickness_nm: None,
        },
        LayerDef {
            name: "In2.Cu".into(),
            kind: LayerKind::Signal,
            side: None,
            thickness_nm: None,
        },
        LayerDef {
            name: "B.Cu".into(),
            kind: LayerKind::Signal,
            side: Some(Side::Bottom),
            thickness_nm: None,
        },
    ];
    // THT slotted pad (only F.Cu/B.Cu copper; inner In1.Cu connects strictly through plated slot end!).
    board.footprints.insert(
        "THT_SLOT".into(),
        boardc::ir::FootprintDef {
            name: "THT_SLOT".into(),
            pads: vec![
                make_pad(
                    "1",
                    PadKind::Tht,
                    PadShape::Oval {
                        width: mm(3.2),
                        height: mm(1.4),
                    },
                    Pt::new(0, 0),
                    0.0,
                    Some([mm(2.6), mm(0.6)]),
                    vec!["F.Cu", "B.Cu", "*.Mask"],
                ),
                // Round THT sharing same 0.6 mm tool.
                PadDef {
                    name: "2".into(),
                    kind: PadKind::Tht,
                    shape: PadShape::Circle { diameter: mm(1.4) },
                    pos: Pt::new(mm(5.0), 0),
                    rot_deg: 0.0,
                    drill_nm: Some(mm(0.6)),
                    drill_size_nm: None,
                    layers: vec!["*.Cu".into(), "*.Mask".into()],
                    mask_margin_nm: None,
                    paste_margin_nm: None,
                },
                // Larger round THT tool (T02) after T01 mixed tool to test G05 restore.
                PadDef {
                    name: "3".into(),
                    kind: PadKind::Tht,
                    shape: PadShape::Circle { diameter: mm(1.8) },
                    pos: Pt::new(mm(10.0), 0),
                    rot_deg: 0.0,
                    drill_nm: Some(mm(1.0)),
                    drill_size_nm: None,
                    layers: vec!["*.Cu".into(), "*.Mask".into()],
                    mask_margin_nm: None,
                    paste_margin_nm: None,
                },
            ],
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            pin_types: BTreeMap::new(),
            pin_labels: Default::default(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    board.footprints.insert(
        "NPTH_SLOT".into(),
        boardc::ir::FootprintDef {
            name: "NPTH_SLOT".into(),
            pads: vec![make_pad(
                "",
                PadKind::Npth,
                PadShape::Oval {
                    width: mm(3.0),
                    height: mm(0.8),
                },
                Pt::new(0, 0),
                0.0,
                Some([mm(3.0), mm(0.8)]),
                vec!["*.Cu", "*.Mask"],
            )],
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            pin_types: BTreeMap::new(),
            pin_labels: Default::default(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    board.footprints.insert(
        "SMD".into(),
        boardc::ir::FootprintDef {
            name: "SMD".into(),
            pads: vec![make_pad(
                "1",
                PadKind::Smd,
                PadShape::Rect {
                    width: mm(0.8),
                    height: mm(0.8),
                },
                Pt::new(0, 0),
                0.0,
                None,
                vec!["F.Cu", "F.Mask", "F.Paste"],
            )],
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            pin_types: BTreeMap::new(),
            pin_labels: Default::default(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );

    board.placements.push(Placement {
        refdes: "J1".into(),
        footprint: "THT_SLOT".into(),
        pos: Pt::new(mm(6.0), mm(10.0)),
        pin_nets: BTreeMap::from([
            ("1".into(), "VCC".into()),
            ("2".into(), "GND".into()),
            ("3".into(), "NET3".into()),
        ]),
        ..Default::default()
    });
    board.placements.push(Placement {
        refdes: "U1".into(),
        footprint: "SMD".into(),
        pos: Pt::new(mm(6.0), mm(15.0)),
        pin_nets: BTreeMap::from([("1".into(), "VCC".into())]),
        ..Default::default()
    });
    board.placements.push(Placement {
        refdes: "H1".into(),
        footprint: "NPTH_SLOT".into(),
        pos: Pt::new(mm(20.0), mm(15.0)),
        ..Default::default()
    });
    board.nets.insert(
        "VCC".into(),
        NetDef {
            name: "VCC".into(),
            class: "Default".into(),
            pins: vec![("J1".into(), "1".into()), ("U1".into(), "1".into())],
            ignore_route: false,
            power_driven: false,
            ..Default::default()
        },
    );
    // Connect U1.1 (F.Cu) to In1.Cu track touching ONLY the right end of J1.1 slot (x=7.0, y=10.0),
    // wait: U1.1 is on F.Cu, so route U1.1 -> via at (4.0, 15.0) -> In1.Cu -> J1.1 right slot end (7.0, 10.0)!
    // That way F.Cu U1.1 connects to J1.1 ONLY through In1.Cu touching the slot barrel!
    board.tracks.push(Track {
        net: "VCC".into(),
        layer: "F.Cu".into(),
        width: mm(0.3),
        a: Pt::new(mm(6.0), mm(15.0)),
        b: Pt::new(mm(4.0), mm(15.0)),
        locked: false,
    });
    board.vias.push(boardc::ir::Via {
        net: "VCC".into(),
        pos: Pt::new(mm(4.0), mm(15.0)),
        diameter: mm(0.6),
        drill: mm(0.3),
        layers: ("F.Cu".into(), "B.Cu".into()),
        locked: false,
        tented: true,
    });
    // Slot J1.1 center is (6.0, 10.0), span is [5.0, 7.0] at y=10.0. Connect In1.Cu to (7.0, 10.0).
    board.tracks.push(Track {
        net: "VCC".into(),
        layer: "In1.Cu".into(),
        width: mm(0.3),
        a: Pt::new(mm(4.0), mm(15.0)),
        b: Pt::new(mm(7.0), mm(12.0)),
        locked: false,
    });
    board.tracks.push(Track {
        net: "VCC".into(),
        layer: "In1.Cu".into(),
        width: mm(0.3),
        a: Pt::new(mm(7.0), mm(12.0)),
        b: Pt::new(mm(7.0), mm(10.0)),
        locked: false,
    });

    let fab_dir = fresh_tmp_dir("fab_verify");
    let manifest = export_fab(
        &board,
        &fab_dir,
        &FabOptions {
            assembly: true,
            drill_map: true,
            drill_report: true,
            ..Default::default()
        },
    )
    .unwrap();

    // Check PTH and NPTH Excellon outputs.
    let pth_text = fs::read_to_string(&manifest.drill_files[0]).unwrap();
    assert!(pth_text.contains("X5.0000Y10.0000G85X7.0000Y10.0000"));
    assert!(pth_text.contains("X11.0000Y10.0000\n"));
    // Verify G05 is restored after G85 before T03's round hole at X16.0000Y10.0000.
    let g85_idx = pth_text.find("G85").unwrap();
    let t3_idx = pth_text.find("X16.0000Y10.0000").unwrap();
    assert!(
        pth_text[g85_idx..t3_idx].contains("G05"),
        "expected G05 before next tool round hit:\n{pth_text}"
    );

    let npth_text = fs::read_to_string(&manifest.drill_files[1]).unwrap();
    assert!(npth_text.contains("X18.9000Y15.0000G85X21.1000Y15.0000"));

    let rpt = render_drill_report(&board);
    assert!(rpt.contains("slot"));

    let drill_map = fs::read_to_string(manifest.drill_map_svg.as_ref().unwrap()).unwrap();
    assert!(drill_map.contains("<path d=\"M"));
    let asm_top = fs::read_to_string(manifest.assembly_svgs[0].clone()).unwrap();
    assert!(asm_top.contains("<path d=\"M"));
    let board_svg = render_board_svg(
        &board,
        None,
        &SvgOptions {
            view: SvgView::Top,
            ..Default::default()
        },
    );
    assert!(board_svg.contains("<path d=\"M"));

    // Verify independent Gerber + Excellon check passes (including plated slot barrel connectivity!).
    let verify_ok = verify_fab_outputs(&board, &fab_dir).unwrap();
    assert!(verify_ok.passed, "verify failed: {:?}", verify_ok.errors);
    assert_eq!(verify_ok.drills.pth_matched, 4);
    assert_eq!(verify_ok.drills.npth_matched, 1);

    // Tamper NPTH slot endpoint and verify it is caught!
    let tampered_npth = npth_text.replace("X21.1000Y15.0000", "X21.5000Y15.0000");
    fs::write(&manifest.drill_files[1], tampered_npth).unwrap();
    let verify_shifted = verify_fab_outputs(&board, &fab_dir).unwrap();
    assert!(!verify_shifted.drills.passed);
    assert!(verify_shifted.drills.mismatches > 0);

    // Restore NPTH and delete PTH G85 slot -> verify catches missing slot!
    fs::write(&manifest.drill_files[1], npth_text).unwrap();
    let missing_pth = pth_text.replace("X5.0000Y10.0000G85X7.0000Y10.0000\n", "");
    fs::write(&manifest.drill_files[0], missing_pth).unwrap();
    let verify_missing = verify_fab_outputs(&board, &fab_dir).unwrap();
    assert!(!verify_missing.drills.passed);
    assert!(verify_missing.drills.mismatches > 0);
}

#[test]
fn smd_drill_rejected_and_ignored_and_nonpositive_drill_nm_rejected() {
    let smd_with_drill = PadDef {
        name: "1".into(),
        kind: PadKind::Smd,
        shape: PadShape::Rect {
            width: mm(1.0),
            height: mm(1.0),
        },
        pos: Pt::new(0, 0),
        rot_deg: 0.0,
        drill_nm: Some(mm(0.5)),
        drill_size_nm: None,
        layers: vec!["F.Cu".into(), "F.Mask".into()],
        mask_margin_nm: None,
        paste_margin_nm: None,
    };
    assert_eq!(smd_with_drill.effective_drill_size(), None);
    assert_eq!(
        pad_drill_world_shape(&smd_with_drill, &Placement::default()),
        None
    );

    let mut smd_with_slot = smd_with_drill.clone();
    smd_with_slot.drill_nm = None;
    smd_with_slot.drill_size_nm = Some([mm(0.5), mm(1.0)]);
    assert_eq!(smd_with_slot.effective_drill_size(), None);

    let spec_smd_slot = BoardSpec {
        name: "bad_smd_slot".into(),
        size_nm: Some([mm(10.0), mm(10.0)]),
        footprints: BTreeMap::from([(
            "FP".into(),
            FootprintSpec::Custom {
                pads: vec![smd_with_slot],
                courtyard: Vec::new(),
                graphics: Vec::new(),
                keepouts: Vec::new(),
                models: Vec::new(),
                pin_types: BTreeMap::new(),
                pin_names: BTreeMap::new(),
                height_nm: None,
                cpl_offset_nm: None,
                via_at_smd: None,
            },
        )]),
        ..Default::default()
    };
    assert!(BoardIr::from_spec(&spec_smd_slot).is_err());

    for bad_d in [0, -500_000] {
        let bad_tht = PadDef {
            name: "1".into(),
            kind: PadKind::Tht,
            shape: PadShape::Circle { diameter: mm(1.4) },
            pos: Pt::new(0, 0),
            rot_deg: 0.0,
            drill_nm: Some(bad_d),
            drill_size_nm: None,
            layers: vec!["*.Cu".into(), "*.Mask".into()],
            mask_margin_nm: None,
            paste_margin_nm: None,
        };
        let spec_bad_drill = BoardSpec {
            name: "bad_drill".into(),
            size_nm: Some([mm(10.0), mm(10.0)]),
            footprints: BTreeMap::from([(
                "FP".into(),
                FootprintSpec::Custom {
                    pads: vec![bad_tht.clone()],
                    courtyard: Vec::new(),
                    graphics: Vec::new(),
                    keepouts: Vec::new(),
                    models: Vec::new(),
                    pin_types: BTreeMap::new(),
                    pin_names: BTreeMap::new(),
                    height_nm: None,
                    cpl_offset_nm: None,
                    via_at_smd: None,
                },
            )]),
            ..Default::default()
        };
        assert!(BoardIr::from_spec(&spec_bad_drill).is_err());

        let mut ir = base_board(10.0, 10.0);
        ir.footprints.insert(
            "FP".into(),
            FootprintDef {
                name: "FP".into(),
                pads: vec![bad_tht],
                courtyard: Vec::new(),
                graphics: Vec::new(),
                keepouts: Vec::new(),
                models: Vec::new(),
                pin_types: BTreeMap::new(),
                pin_labels: Default::default(),
                height_nm: None,
                cpl_offset_nm: None,
                via_at_smd: None,
            },
        );
        assert!(validate_board_ir_pins(&ir, &PathBuf::from("board.json")).is_err());
    }
}

#[test]
fn route_4layer_avoids_outer_only_tht_slot_barrel_and_connects_in1() {
    let mut board = base_board(30.0, 22.0);
    board.rules.via_dia_nm = mm(0.6);
    board.rules.via_drill_nm = mm(0.3);
    board.layers = vec![
        LayerDef {
            name: "F.Cu".into(),
            kind: LayerKind::Signal,
            side: Some(Side::Top),
            thickness_nm: None,
        },
        LayerDef {
            name: "In1.Cu".into(),
            kind: LayerKind::Signal,
            side: None,
            thickness_nm: None,
        },
        LayerDef {
            name: "In2.Cu".into(),
            kind: LayerKind::Signal,
            side: None,
            thickness_nm: None,
        },
        LayerDef {
            name: "B.Cu".into(),
            kind: LayerKind::Signal,
            side: Some(Side::Bottom),
            thickness_nm: None,
        },
    ];
    board.footprints.insert(
        "THT_SLOT".into(),
        FootprintDef {
            name: "THT_SLOT".into(),
            pads: vec![make_pad(
                "1",
                PadKind::Tht,
                PadShape::Oval {
                    width: mm(1.4),
                    height: mm(3.4),
                },
                Pt::new(0, 0),
                0.0,
                Some([mm(0.6), mm(2.6)]),
                vec!["F.Cu", "B.Cu", "*.Mask"],
            )],
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            pin_types: BTreeMap::new(),
            pin_labels: Default::default(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    board.footprints.insert(
        "SMD".into(),
        FootprintDef {
            name: "SMD".into(),
            pads: vec![make_pad(
                "1",
                PadKind::Smd,
                PadShape::Rect {
                    width: mm(0.8),
                    height: mm(0.8),
                },
                Pt::new(0, 0),
                0.0,
                None,
                vec!["F.Cu", "F.Mask", "F.Paste"],
            )],
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            pin_types: BTreeMap::new(),
            pin_labels: Default::default(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    // J1.1 slot barrel sits at x=15, y=[9.0, 11.0] (outer copper F.Cu/B.Cu only).
    board.placements.push(Placement {
        refdes: "J1".into(),
        footprint: "THT_SLOT".into(),
        pos: Pt::new(mm(15.0), mm(10.0)),
        pin_nets: BTreeMap::from([("1".into(), "VCC".into())]),
        ..Default::default()
    });
    board.placements.push(Placement {
        refdes: "U1".into(),
        footprint: "SMD".into(),
        pos: Pt::new(mm(6.0), mm(10.0)),
        pin_nets: BTreeMap::from([("1".into(), "SIG".into())]),
        ..Default::default()
    });
    board.placements.push(Placement {
        refdes: "U2".into(),
        footprint: "SMD".into(),
        pos: Pt::new(mm(24.0), mm(10.0)),
        pin_nets: BTreeMap::from([("1".into(), "SIG".into())]),
        ..Default::default()
    });
    board.placements.push(Placement {
        refdes: "U3".into(),
        footprint: "SMD".into(),
        pos: Pt::new(mm(15.0), mm(17.0)),
        pin_nets: BTreeMap::from([("1".into(), "VCC".into())]),
        ..Default::default()
    });
    board.nets.insert(
        "SIG".into(),
        NetDef {
            name: "SIG".into(),
            class: "Default".into(),
            pins: vec![("U1".into(), "1".into()), ("U2".into(), "1".into())],
            ignore_route: false,
            power_driven: false,
            ..Default::default()
        },
    );
    board.nets.insert(
        "VCC".into(),
        NetDef {
            name: "VCC".into(),
            class: "Default".into(),
            pins: vec![("J1".into(), "1".into()), ("U3".into(), "1".into())],
            ignore_route: false,
            power_driven: false,
            ..Default::default()
        },
    );
    // Block F.Cu, In2.Cu, B.Cu across the middle so both SIG and VCC must traverse In1.Cu around/to J1.1.
    for layer in ["F.Cu", "In2.Cu", "B.Cu"] {
        board.keepouts.push(Keepout {
            kind: KeepoutKind::Track,
            layers: vec![layer.into()],
            poly: rect_pts(11.0, 2.0, 19.0, 14.5),
            max_height_nm: None,
        });
    }

    let summary = route_board_ir(&mut board, &RouteOptions::default()).expect("route 4-layer");
    assert_eq!(summary.unconnected_pairs, 0);
    assert!(
        board
            .tracks
            .iter()
            .any(|t| t.net == "SIG" && t.layer == "In1.Cu"),
        "expected SIG routed on In1.Cu"
    );
    assert!(
        board
            .tracks
            .iter()
            .any(|t| t.net == "VCC" && t.layer == "In1.Cu"),
        "expected VCC routed on In1.Cu"
    );
    let drc = check_board_drc(&board);
    assert!(
        drc.violations.is_empty(),
        "expected 0 DRC violations on 4-layer inner THT slot routing: {:?}",
        drc.violations
    );
}

#[test]
fn route_around_npth_slot_respects_hole_clearance_nm() {
    let mut board = base_board(24.0, 16.0);
    // Keep hole_clearance_nm = Some(mm(0.25)) > clearance_nm (mm(0.15)) enabled!
    board.footprints.insert(
        "SLOT".into(),
        FootprintDef {
            name: "SLOT".into(),
            pads: vec![make_pad(
                "",
                PadKind::Npth,
                PadShape::Circle { diameter: 0 },
                Pt::new(0, 0),
                90.0,
                Some([mm(4.0), mm(0.8)]),
                vec!["*.Cu", "*.Mask"],
            )],
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            pin_types: BTreeMap::new(),
            pin_labels: Default::default(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    board.footprints.insert(
        "PAD".into(),
        FootprintDef {
            name: "PAD".into(),
            pads: vec![make_pad(
                "1",
                PadKind::Smd,
                PadShape::Rect {
                    width: mm(0.8),
                    height: mm(0.8),
                },
                Pt::new(0, 0),
                0.0,
                None,
                vec!["F.Cu", "F.Mask", "F.Paste"],
            )],
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            pin_types: BTreeMap::new(),
            pin_labels: Default::default(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    board.placements.push(Placement {
        refdes: "H1".into(),
        footprint: "SLOT".into(),
        pos: Pt::new(mm(12.0), mm(8.0)),
        ..Default::default()
    });
    board.placements.push(Placement {
        refdes: "U1".into(),
        footprint: "PAD".into(),
        pos: Pt::new(mm(6.0), mm(8.0)),
        pin_nets: BTreeMap::from([("1".into(), "SIG".into())]),
        ..Default::default()
    });
    board.placements.push(Placement {
        refdes: "U2".into(),
        footprint: "PAD".into(),
        pos: Pt::new(mm(18.0), mm(8.0)),
        pin_nets: BTreeMap::from([("1".into(), "SIG".into())]),
        ..Default::default()
    });
    board.nets.insert(
        "SIG".into(),
        NetDef {
            name: "SIG".into(),
            class: "Default".into(),
            pins: vec![("U1".into(), "1".into()), ("U2".into(), "1".into())],
            ignore_route: false,
            power_driven: false,
            ..Default::default()
        },
    );
    let summary =
        route_board_ir(&mut board, &RouteOptions::default()).expect("route with hole_clr");
    assert_eq!(summary.unconnected_pairs, 0);
    let drc = check_board_drc(&board);
    assert!(
        drc.violations.is_empty(),
        "expected 0 DRC violations with hole_clearance_nm > clearance_nm: {:?}",
        drc.violations
    );
}

#[test]
fn degenerate_and_sub_100nm_slots_emit_round_hits() {
    let mut board = base_board(25.0, 12.0);
    for (idx, dims) in [[600_000, 600_001], [600_000, 600_040], [600_000, 600_000]]
        .into_iter()
        .enumerate()
    {
        let fp_name = format!("H_{idx}");
        board.footprints.insert(
            fp_name.clone(),
            FootprintDef {
                name: fp_name.clone(),
                pads: vec![make_pad(
                    "",
                    PadKind::Npth,
                    PadShape::Oval {
                        width: dims[0],
                        height: dims[1],
                    },
                    Pt::new(0, 0),
                    0.0,
                    Some(dims),
                    vec!["*.Cu", "*.Mask"],
                )],
                courtyard: Vec::new(),
                graphics: Vec::new(),
                keepouts: Vec::new(),
                models: Vec::new(),
                pin_types: BTreeMap::new(),
                pin_labels: Default::default(),
                height_nm: None,
                cpl_offset_nm: None,
                via_at_smd: None,
            },
        );
        board.placements.push(Placement {
            refdes: format!("MH{}", idx + 1),
            footprint: fp_name,
            pos: Pt::new(mm(5.0 + idx as f64 * 5.0), mm(6.0)),
            ..Default::default()
        });
    }

    let dir = fresh_tmp_dir("sub100nm_round");
    let manifest = export_fab(&board, &dir, &FabOptions::default()).unwrap();
    let npth_text = fs::read_to_string(&manifest.drill_files[1]).unwrap();
    assert!(
        !npth_text.contains("G85"),
        "sub-100nm slots must emit round hits, not G85:\n{npth_text}"
    );
    assert!(npth_text.contains("X5.0000Y6.0000\n"));
    assert!(npth_text.contains("X10.0000Y6.0000\n"));
    assert!(npth_text.contains("X15.0000Y6.0000\n"));

    let verify = verify_fab_outputs(&board, &dir).unwrap();
    assert!(verify.passed, "verify failed: {:?}", verify.errors);
    assert_eq!(verify.drills.npth_matched, 3);
}

#[test]
fn verify_excellon_modal_g85_and_error_cases() {
    let mut board = base_board(25.0, 20.0);
    board.footprints.insert(
        "NPTH_MIX".into(),
        FootprintDef {
            name: "NPTH_MIX".into(),
            pads: vec![
                PadDef {
                    name: "".into(),
                    kind: PadKind::Npth,
                    shape: PadShape::Circle { diameter: mm(0.8) },
                    pos: Pt::new(0, 0),
                    rot_deg: 0.0,
                    drill_nm: Some(mm(0.8)),
                    drill_size_nm: None,
                    layers: vec!["*.Cu".into(), "*.Mask".into()],
                    mask_margin_nm: None,
                    paste_margin_nm: None,
                },
                make_pad(
                    "",
                    PadKind::Npth,
                    PadShape::Oval {
                        width: mm(2.8),
                        height: mm(0.8),
                    },
                    Pt::new(mm(1.0), mm(4.0)),
                    0.0,
                    Some([mm(2.8), mm(0.8)]),
                    vec!["*.Cu", "*.Mask"],
                ),
                PadDef {
                    name: "".into(),
                    kind: PadKind::Npth,
                    shape: PadShape::Circle { diameter: mm(1.0) },
                    pos: Pt::new(mm(8.0), mm(4.0)),
                    rot_deg: 0.0,
                    drill_nm: Some(mm(1.0)),
                    drill_size_nm: None,
                    layers: vec!["*.Cu".into(), "*.Mask".into()],
                    mask_margin_nm: None,
                    paste_margin_nm: None,
                },
            ],
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            pin_types: BTreeMap::new(),
            pin_labels: Default::default(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    board.placements.push(Placement {
        refdes: "H1".into(),
        footprint: "NPTH_MIX".into(),
        pos: Pt::new(mm(5.0), mm(6.0)),
        ..Default::default()
    });

    let dir = fresh_tmp_dir("verify_excellon_modal");
    let manifest = export_fab(&board, &dir, &FabOptions::default()).unwrap();
    let npth_path = &manifest.drill_files[1];
    let orig_npth = fs::read_to_string(npth_path).unwrap();

    // Rewrite explicit slot as modal X-carryover G85 slot after X5.0000Y6.0000.
    let modal_npth = orig_npth.replace("X5.0000Y10.0000G85X7.0000Y10.0000", "Y10.0000G85X7.0000");
    assert_ne!(modal_npth, orig_npth);
    fs::write(npth_path, &modal_npth).unwrap();
    let modal_ok = verify_fab_outputs(&board, &dir).unwrap();
    assert!(modal_ok.passed, "modal G85 failed: {:?}", modal_ok.errors);

    // Reject truncated, malformed, and zero-length G85 lines, and round hits after G85 without G05.
    for (bad_from, bad_to) in [
        ("X5.0000Y10.0000G85X7.0000Y10.0000", "X5.0000Y10.0000G85"),
        ("X5.0000Y10.0000G85X7.0000Y10.0000", "X5.0000Y10.0000G85BAD"),
        (
            "X5.0000Y10.0000G85X7.0000Y10.0000",
            "X5.0000Y10.0000G85X5.0000Y10.0000",
        ),
        ("T02\nG05\n", "T02\n"),
    ] {
        let bad = orig_npth.replace(bad_from, bad_to);
        assert_ne!(bad, orig_npth, "pattern '{bad_from}' not found");
        fs::write(npth_path, bad).unwrap();
        assert!(
            verify_fab_outputs(&board, &dir).is_err(),
            "expected Excellon parse error for '{bad_to}'"
        );
    }
}

#[test]
fn diagonal_slot_kicad_precision_place_tune_and_auto_courtyard() {
    // 1) Diagonal 45-degree G85 slot end-to-end fab + verify.
    let mut diag_board = base_board(20.0, 20.0);
    diag_board.footprints.insert(
        "DIAG".into(),
        FootprintDef {
            name: "DIAG".into(),
            pads: vec![make_pad(
                "",
                PadKind::Npth,
                PadShape::Oval {
                    width: mm(2.8),
                    height: mm(0.8),
                },
                Pt::new(0, 0),
                45.0,
                Some([mm(2.8), mm(0.8)]),
                vec!["*.Cu", "*.Mask"],
            )],
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            pin_types: BTreeMap::new(),
            pin_labels: Default::default(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    diag_board.placements.push(Placement {
        refdes: "H1".into(),
        footprint: "DIAG".into(),
        pos: Pt::new(mm(10.0), mm(10.0)),
        ..Default::default()
    });
    let diag_dir = fresh_tmp_dir("diag_slot");
    let diag_manifest = export_fab(&diag_board, &diag_dir, &FabOptions::default()).unwrap();
    let diag_npth = fs::read_to_string(&diag_manifest.drill_files[1]).unwrap();
    assert!(diag_npth.contains("X9.2929Y9.2929G85X10.7071Y10.7071"));
    let diag_verify = verify_fab_outputs(&diag_board, &diag_dir).unwrap();
    assert!(diag_verify.passed, "diag verify: {:?}", diag_verify.errors);

    // 2) KiCad sub-100nm drill precision round-trip.
    let mut kicad_board = base_board(20.0, 20.0);
    kicad_board.footprints.insert(
        "PREC".into(),
        FootprintDef {
            name: "PREC".into(),
            pads: vec![
                make_pad(
                    "1",
                    PadKind::Tht,
                    PadShape::Oval {
                        width: mm(1.4),
                        height: mm(2.6),
                    },
                    Pt::new(0, 0),
                    0.0,
                    Some([600_025, 1_800_075]),
                    vec!["*.Cu", "*.Mask"],
                ),
                PadDef {
                    name: "2".into(),
                    kind: PadKind::Npth,
                    shape: PadShape::Circle { diameter: mm(1.0) },
                    pos: Pt::new(mm(4.0), 0),
                    rot_deg: 0.0,
                    drill_nm: Some(800_035),
                    drill_size_nm: None,
                    layers: vec!["*.Cu".into(), "*.Mask".into()],
                    mask_margin_nm: None,
                    paste_margin_nm: None,
                },
            ],
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            pin_types: BTreeMap::new(),
            pin_labels: Default::default(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    kicad_board.placements.push(Placement {
        refdes: "J1".into(),
        footprint: "PREC".into(),
        pos: Pt::new(mm(8.0), mm(10.0)),
        ..Default::default()
    });
    let pcb_path = diag_dir.join("prec.kicad_pcb");
    export_kicad_pcb(&kicad_board, &pcb_path, false).unwrap();
    let pcb_text = fs::read_to_string(&pcb_path).unwrap();
    assert!(pcb_text.contains("(drill oval 0.600025 1.800075)"));
    assert!(pcb_text.contains("(drill 0.800035)"));
    let re = parse_kicad_pcb(&pcb_text, None).unwrap();
    let rfp = &re.footprints[&re.placements[0].footprint];
    assert_eq!(
        rfp.pads[0].effective_drill_size(),
        Some([600_025, 1_800_075])
    );
    assert_eq!(rfp.pads[1].effective_drill_size(), Some([800_035, 800_035]));

    // 3) Auto-courtyard, place_legalize, place_vias, and tune_match_groups with zero-pad-shape NPTH slot.
    let mut pt_board = base_board(32.0, 22.0);
    pt_board.rules.via_dia_nm = mm(0.6);
    pt_board.rules.via_drill_nm = mm(0.3);
    let zero_slot_fp = FootprintDef {
        name: "ZERO_SLOT".into(),
        pads: vec![make_pad(
            "",
            PadKind::Npth,
            PadShape::Circle { diameter: 0 },
            Pt::new(0, 0),
            0.0,
            Some([mm(4.0), mm(0.8)]),
            vec!["*.Cu", "*.Mask"],
        )],
        courtyard: Vec::new(),
        graphics: Vec::new(),
        keepouts: Vec::new(),
        models: Vec::new(),
        pin_types: BTreeMap::new(),
        pin_labels: Default::default(),
        height_nm: None,
        cpl_offset_nm: None,
        via_at_smd: None,
    };
    let cy = courtyard_world_polygon(&zero_slot_fp, &Placement::default());
    let cy_bb = boardc::ir::BBoxNm::from_pts(&cy);
    assert_eq!(cy_bb.width(), mm(4.5));
    assert_eq!(cy_bb.height(), mm(1.3));

    pt_board.footprints.insert("ZERO_SLOT".into(), zero_slot_fp);
    pt_board.footprints.insert(
        "PWR_PAD".into(),
        FootprintDef {
            name: "PWR_PAD".into(),
            pads: vec![make_pad(
                "1",
                PadKind::Smd,
                PadShape::Rect {
                    width: mm(1.6),
                    height: mm(1.6),
                },
                Pt::new(0, 0),
                0.0,
                None,
                vec!["F.Cu", "F.Mask", "F.Paste"],
            )],
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            pin_types: BTreeMap::new(),
            pin_labels: Default::default(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    pt_board.footprints.insert(
        "SIG_PAD".into(),
        FootprintDef {
            name: "SIG_PAD".into(),
            pads: vec![make_pad(
                "1",
                PadKind::Smd,
                PadShape::Rect {
                    width: mm(0.6),
                    height: mm(0.6),
                },
                Pt::new(0, 0),
                0.0,
                None,
                vec!["F.Cu", "F.Mask", "F.Paste"],
            )],
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            pin_types: BTreeMap::new(),
            pin_labels: Default::default(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    pt_board.layers = vec![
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
    ];
    pt_board.pours.push(PourSpec {
        name: "GND_P".into(),
        net: "GND".into(),
        layer: "In1.Cu".into(),
        outline: rect_pts(1.0, 1.0, 31.0, 21.0),
        remove_islands: false,
        ..Default::default()
    });
    pt_board.placements.push(Placement {
        refdes: "H1".into(),
        footprint: "ZERO_SLOT".into(),
        pos: Pt::new(mm(14.0), mm(11.0)),
        locked: true,
        ..Default::default()
    });
    // Movable PWR overlaps H1 slot end at x=16.0 -> legalize_placement must move it clear.
    pt_board.placements.push(Placement {
        refdes: "U_PWR".into(),
        footprint: "PWR_PAD".into(),
        pos: Pt::new(mm(16.0), mm(11.0)),
        pin_nets: BTreeMap::from([("1".into(), "GND".into())]),
        ..Default::default()
    });
    for (refdes, x, y, net) in [
        ("A1", 4.0, 16.0, "D0"),
        ("A2", 24.0, 16.0, "D0"),
        ("B1", 4.0, 6.0, "D1"),
        ("B2", 26.0, 6.0, "D1"),
    ] {
        pt_board.placements.push(Placement {
            refdes: refdes.into(),
            footprint: "SIG_PAD".into(),
            pos: Pt::new(mm(x), mm(y)),
            pin_nets: BTreeMap::from([("1".into(), net.into())]),
            locked: true,
            ..Default::default()
        });
    }
    pt_board.tracks.push(Track {
        net: "D0".into(),
        layer: "F.Cu".into(),
        width: mm(0.2),
        a: Pt::new(mm(4.0), mm(16.0)),
        b: Pt::new(mm(24.0), mm(16.0)),
        locked: false,
    });
    pt_board.tracks.push(Track {
        net: "D1".into(),
        layer: "F.Cu".into(),
        width: mm(0.2),
        a: Pt::new(mm(4.0), mm(6.0)),
        b: Pt::new(mm(26.0), mm(6.0)),
        locked: false,
    });
    pt_board.constraints = Constraints {
        match_groups: vec![MatchGroupRule {
            name: "BUS".into(),
            nets: vec!["D0".into(), "D1".into()],
            tolerance_nm: mm(0.5),
            target_nm: None,
            ..Default::default()
        }],
        ..Default::default()
    };

    let place_rep = legalize_placement(&mut pt_board, &PlaceOptions::default()).unwrap();
    assert!(place_rep.ok, "legalize failed: {place_rep:?}");
    let u_pwr = pt_board
        .placements
        .iter()
        .find(|p| p.refdes == "U_PWR")
        .unwrap();
    assert_ne!(u_pwr.pos, Pt::new(mm(16.0), mm(11.0)));

    let via_rep = solve_power_vias(
        &mut pt_board,
        &PowerViaOptions {
            plane_nets: vec!["GND".into()],
            ..Default::default()
        },
    )
    .unwrap();
    assert!(via_rep.ok, "solve_power_vias failed: {via_rep:?}");
    assert!(!via_rep.drops.is_empty());

    fill_zones(&mut pt_board);

    let tune_rep = tune_match_groups(&mut pt_board, &TuneOptions::default());
    assert!(tune_rep.ok, "tune_match_groups failed: {tune_rep:?}");

    let drc = check_board_drc(&pt_board);
    assert!(
        drc.violations.is_empty(),
        "expected 0 DRC violations after place+vias+tune near zero-pad NPTH slot: {:?}",
        drc.violations
    );
}

#[test]
fn npth_tht_require_positive_drill_and_reject_unknown_pad_drill_field() {
    // Exact reproduction from #69: `drill = 800000` on custom npth pad fails at TOML parse time.
    let bad_field_toml = r#"
name = "issue69_repro"
size_nm = [20000000, 20000000]

[footprints.MH]
kind = "custom"
[[footprints.MH.pads]]
name = "1"
kind = "npth"
shape = { shape = "circle", diameter = 800000 }
pos = { x = 0, y = 0 }
drill = 800000
layers = ["*.Cu", "*.Mask"]
"#;
    let err = toml::from_str::<BoardSpec>(bad_field_toml)
        .unwrap_err()
        .to_string();
    assert!(
        err.contains("unknown field") && err.contains("drill"),
        "{err}"
    );

    // Missing drill_nm / drill_size_nm on npth and tht pads fails validation.
    for kind in ["npth", "tht"] {
        let missing_drill_toml = format!(
            r#"
name = "missing_drill"
size_nm = [20000000, 20000000]

[footprints.FP]
kind = "custom"
[[footprints.FP.pads]]
name = "1"
kind = "{kind}"
shape = {{ shape = "circle", diameter = 1200000 }}
pos = {{ x = 0, y = 0 }}
layers = ["*.Cu", "*.Mask"]
"#
        );
        let spec: BoardSpec = toml::from_str(&missing_drill_toml).unwrap();
        let val_err = BoardIr::from_spec(&spec).unwrap_err();
        assert!(
            val_err.contains(kind) && val_err.contains("drill_nm"),
            "{val_err}"
        );

        // Also rejected via BoardIr JSON validation.
        let dir = fresh_tmp_dir(&format!("missing_{kind}"));
        let json_path = dir.join("bad.board.json");
        let ir = BoardIr {
            name: "missing_drill_ir".into(),
            outline: rect_pts(0.0, 0.0, 20.0, 20.0),
            footprints: BTreeMap::from([(
                "FP".into(),
                FootprintDef {
                    name: "FP".into(),
                    pads: vec![make_pad(
                        "1",
                        if kind == "npth" {
                            PadKind::Npth
                        } else {
                            PadKind::Tht
                        },
                        PadShape::Circle { diameter: mm(1.2) },
                        Pt::new(0, 0),
                        0.0,
                        None,
                        vec!["*.Cu", "*.Mask"],
                    )],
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
            )]),
            ..Default::default()
        };
        save_board_json(&ir, &json_path).unwrap();
        assert!(load_board_json(&json_path).is_err());
        let _ = fs::remove_dir_all(&dir);
    }
}
