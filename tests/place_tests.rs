use std::collections::BTreeMap;
use std::process::Command;

use boardc::drc::{ViolationKind, check_board_drc};
use boardc::ir::{
    BgaShadowRule, BoardIr, BoardSpec, CapProximityRule, Constraints, DesignRules, FootprintSpec,
    Keepout, KeepoutKind, LayerDef, LayerKind, MinViasRule, PadDef, PadKind, PadShape, Placement,
    PourSpec, Pt, Side, Track, Via, mm, um,
};
use boardc::place::{PlaceOptions, PowerViaOptions, legalize_placement, solve_power_vias};
use boardc::preflight::run_preflight;
use boardc::zones::{ChokeKind, fill_zones};

fn rect_pts(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<Pt> {
    vec![
        Pt::new(mm(x0), mm(y0)),
        Pt::new(mm(x1), mm(y0)),
        Pt::new(mm(x1), mm(y1)),
        Pt::new(mm(x0), mm(y1)),
    ]
}

fn layer_sig(name: &str, side: Option<Side>) -> LayerDef {
    LayerDef {
        name: name.into(),
        kind: LayerKind::Signal,
        side,
        thickness_nm: None,
    }
}

fn layer_plane(name: &str) -> LayerDef {
    LayerDef {
        name: name.into(),
        kind: LayerKind::Plane,
        side: None,
        thickness_nm: None,
    }
}

fn cap_placement(
    refdes: &str,
    pos_mm: (f64, f64),
    rot_deg: f64,
    side: Side,
    n1: &str,
    n2: &str,
) -> Placement {
    let mut pin_nets = BTreeMap::new();
    pin_nets.insert("1".into(), n1.into());
    pin_nets.insert("2".into(), n2.into());
    Placement {
        refdes: refdes.into(),
        footprint: "C_0402".into(),
        value: "100nF".into(),
        pos: Pt::new(mm(pos_mm.0), mm(pos_mm.1)),
        rot_deg,
        side,
        locked: false,
        pin_nets,
        mpn: None,
        lcsc: None,
        dnp: false,
        exclude_from_bom: false,
        exclude_from_pos: false,
        cpl_rotation_offset_deg: 0.0,
        ..Default::default()
    }
}

#[test]
fn overlapping_decoupling_caps_legalized_with_cap_proximity_and_zero_overlaps() {
    let mut footprints = BTreeMap::new();
    footprints.insert(
        "C_0402".into(),
        FootprintSpec::Chip2Pin {
            package: "0402".into(),
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    footprints.insert(
        "U_QFN16".into(),
        FootprintSpec::Qfn {
            pins_per_side: 4,
            pitch_nm: mm(0.5),
            body_nm: mm(3.0),
            ep_nm: mm(1.6),
            ep_paste_grid: None,
            ep_paste_ratio: None,
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );

    let mut u1_nets = BTreeMap::new();
    u1_nets.insert("1".into(), "VDD".into());
    u1_nets.insert("EP".into(), "GND".into());

    let spec = BoardSpec {
        name: "cap_legalize".into(),
        outline: Vec::new(),
        size_nm: Some([mm(30.0), mm(20.0)]),
        cutouts: Vec::new(),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints,
        placements: vec![
            Placement {
                refdes: "U1".into(),
                footprint: "U_QFN16".into(),
                value: "IC".into(),
                pos: Pt::new(mm(15.0), mm(10.0)),
                rot_deg: 0.0,
                side: Side::Top,
                locked: true,
                pin_nets: u1_nets,
                mpn: None,
                lcsc: None,
                dnp: false,
                exclude_from_bom: false,
                exclude_from_pos: false,
                cpl_rotation_offset_deg: 0.0,
                ..Default::default()
            },
            // All three caps initially overlap each other (and C1/C2 sit on top of U1 / far away).
            cap_placement("C1", (15.0, 10.0), 0.0, Side::Top, "VDD", "GND"),
            cap_placement("C2", (15.0, 10.0), 0.0, Side::Top, "VDD", "GND"),
            cap_placement("C3", (6.0, 4.0), 90.0, Side::Top, "VDD", "GND"),
        ],
        keepouts: Vec::new(),
        pours: Vec::new(),
        tracks: Vec::new(),
        vias: Vec::new(),
        net_classes: Default::default(),
        nets: Default::default(),
        rules: DesignRules {
            courtyard_clearance_nm: um(100.0),
            ..Default::default()
        },
        constraints: Constraints {
            cap_proximity: vec![
                CapProximityRule {
                    cap_refdes: "C1".into(),
                    ic_refdes: "U1".into(),
                    net: "VDD".into(),
                    max_dist_nm: mm(2.5),
                },
                CapProximityRule {
                    cap_refdes: "C2".into(),
                    ic_refdes: "U1".into(),
                    net: "VDD".into(),
                    max_dist_nm: mm(3.2),
                },
                CapProximityRule {
                    cap_refdes: "C3".into(),
                    ic_refdes: "U1".into(),
                    net: "VDD".into(),
                    max_dist_nm: mm(4.2),
                },
            ],
            ..Default::default()
        },
        graphics: Vec::new(),
        stackup: Default::default(),
        ..Default::default()
    };

    let mut board = BoardIr::from_spec(&spec).unwrap();
    let report = legalize_placement(&mut board, &PlaceOptions::default()).unwrap();
    assert!(report.ok, "place report failed: {report:?}");
    assert!(report.unresolvable.is_empty(), "{:?}", report.unresolvable);
    assert_eq!(report.fixed_count, 1);
    assert_eq!(report.moved_parts.len(), 3);
    assert_eq!(report.cap_proximity.len(), 3);
    assert!(
        report.cap_proximity.iter().all(|c| c.satisfied),
        "{:?}",
        report.cap_proximity
    );
    assert_eq!(board.placements[0].pos, Pt::new(mm(15.0), mm(10.0)));

    let drc = check_board_drc(&board);
    let layout_errs: Vec<_> = drc
        .violations
        .iter()
        .filter(|v| {
            matches!(
                v.kind,
                ViolationKind::CourtyardOverlap
                    | ViolationKind::CapProximity
                    | ViolationKind::Keepout
                    | ViolationKind::ComponentToEdge
                    | ViolationKind::EdgeClearance
                    | ViolationKind::Clearance
            )
        })
        .collect();
    assert!(
        layout_errs.is_empty(),
        "unexpected layout DRC errors: {layout_errs:?}"
    );

    // Idempotency check: running again moves nothing.
    let second = legalize_placement(&mut board, &PlaceOptions::default()).unwrap();
    assert!(second.ok);
    assert!(second.moved_parts.is_empty(), "{:?}", second.moved_parts);
}

#[test]
fn movable_cap_pushed_out_of_bga_shadow_and_keepout() {
    let mut footprints = BTreeMap::new();
    footprints.insert(
        "C_0402".into(),
        FootprintSpec::Chip2Pin {
            package: "0402".into(),
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    footprints.insert(
        "BGA16".into(),
        FootprintSpec::Bga {
            rows: 4,
            cols: 4,
            pitch_nm: mm(0.8),
            ball_dia_nm: Some(mm(0.4)),
            pad_dia_nm: None,
            mask_margin_nm: None,
            paste_margin_nm: None,
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );

    let mut u1_nets = BTreeMap::new();
    u1_nets.insert("A1".into(), "VDD".into());

    let spec = BoardSpec {
        name: "bga_shadow_keepout".into(),
        outline: Vec::new(),
        size_nm: Some([mm(30.0), mm(20.0)]),
        cutouts: Vec::new(),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints,
        placements: vec![
            Placement {
                refdes: "U1".into(),
                footprint: "BGA16".into(),
                value: "BGA".into(),
                pos: Pt::new(mm(15.0), mm(10.0)),
                rot_deg: 0.0,
                side: Side::Top,
                locked: true,
                pin_nets: u1_nets,
                mpn: None,
                lcsc: None,
                dnp: false,
                exclude_from_bom: false,
                exclude_from_pos: false,
                cpl_rotation_offset_deg: 0.0,
                ..Default::default()
            },
            // Seeded directly inside U1's opposite-side BGA shadow on Bottom.
            cap_placement("C1", (15.0, 10.0), 0.0, Side::Bottom, "VDD", "GND"),
            // Seeded inside a Top-side placement keepout.
            cap_placement("C2", (6.0, 10.0), 0.0, Side::Top, "SIG1", "SIG2"),
        ],
        keepouts: vec![
            Keepout {
                kind: KeepoutKind::Placement,
                layers: vec!["F.Cu".into()],
                poly: rect_pts(4.0, 8.0, 8.0, 12.0),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Placement,
                layers: vec!["B.Cu".into()],
                poly: rect_pts(10.5, 8.0, 13.0, 12.0),
                max_height_nm: None,
            },
        ],
        pours: Vec::new(),
        tracks: Vec::new(),
        vias: Vec::new(),
        net_classes: Default::default(),
        nets: Default::default(),
        rules: DesignRules {
            courtyard_clearance_nm: um(100.0),
            ..Default::default()
        },
        constraints: Constraints {
            bga_shadows: vec![BgaShadowRule {
                bga_refdes: "U1".into(),
                min_clearance_nm: mm(0.5),
                allow_passives: false,
            }],
            ..Default::default()
        },
        graphics: Vec::new(),
        stackup: Default::default(),
        ..Default::default()
    };

    let mut board = BoardIr::from_spec(&spec).unwrap();
    let report = legalize_placement(&mut board, &PlaceOptions::default()).unwrap();
    assert!(report.ok, "{report:?}");
    assert_eq!(report.moved_parts.len(), 2);

    let drc = check_board_drc(&board);
    let violations: Vec<_> = drc
        .violations
        .iter()
        .filter(|v| {
            matches!(
                v.kind,
                ViolationKind::BgaShadow
                    | ViolationKind::Keepout
                    | ViolationKind::CourtyardOverlap
                    | ViolationKind::EdgeClearance
                    | ViolationKind::ComponentToEdge
            )
        })
        .collect();
    assert!(
        violations.is_empty(),
        "expected 0 layout/BGA shadow violations, got {violations:?}"
    );
}

#[test]
fn power_via_solver_thermal_array_and_plane_drops_clean_drc_and_no_chokes() {
    let mut footprints = BTreeMap::new();
    footprints.insert(
        "C_0402".into(),
        FootprintSpec::Chip2Pin {
            package: "0402".into(),
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    footprints.insert(
        "U_QFN16".into(),
        FootprintSpec::Qfn {
            pins_per_side: 4,
            pitch_nm: mm(0.65),
            body_nm: mm(4.0),
            ep_nm: mm(2.0),
            ep_paste_grid: None,
            ep_paste_ratio: None,
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );

    let mut u1_nets = BTreeMap::new();
    u1_nets.insert("1".into(), "VDD".into());
    u1_nets.insert("EP".into(), "GND".into());

    let spec = BoardSpec {
        name: "power_vias".into(),
        outline: Vec::new(),
        size_nm: Some([mm(35.0), mm(25.0)]),
        cutouts: Vec::new(),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_plane("In1.Cu"),
            layer_plane("In2.Cu"),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints,
        placements: vec![
            Placement {
                refdes: "U1".into(),
                footprint: "U_QFN16".into(),
                value: "IC".into(),
                pos: Pt::new(mm(17.5), mm(12.5)),
                rot_deg: 0.0,
                side: Side::Top,
                locked: true,
                pin_nets: u1_nets,
                mpn: None,
                lcsc: None,
                dnp: false,
                exclude_from_bom: false,
                exclude_from_pos: false,
                cpl_rotation_offset_deg: 0.0,
                ..Default::default()
            },
            cap_placement("C1", (12.0, 14.0), 0.0, Side::Top, "VDD", "GND"),
            cap_placement("C2", (12.0, 10.5), 0.0, Side::Top, "VDD", "GND"),
        ],
        keepouts: Vec::new(),
        pours: vec![
            PourSpec {
                name: "GND_PLANE".into(),
                net: "GND".into(),
                layer: "In1.Cu".into(),
                outline: rect_pts(0.0, 0.0, 35.0, 25.0),
                priority: 0,
                clearance_nm: None,
                min_width_nm: mm(0.2),
                min_neck_nm: None,
                thermal_relief: false,
                thermal_gap_nm: mm(0.2),
                thermal_spoke_nm: mm(0.3),
                remove_islands: true,
            },
            PourSpec {
                name: "VDD_PLANE".into(),
                net: "VDD".into(),
                layer: "In2.Cu".into(),
                outline: rect_pts(0.0, 0.0, 35.0, 25.0),
                priority: 0,
                clearance_nm: None,
                min_width_nm: mm(0.2),
                min_neck_nm: None,
                thermal_relief: false,
                thermal_gap_nm: mm(0.2),
                thermal_spoke_nm: mm(0.3),
                remove_islands: true,
            },
        ],
        tracks: Vec::new(),
        vias: Vec::new(),
        net_classes: Default::default(),
        nets: Default::default(),
        rules: DesignRules {
            courtyard_clearance_nm: um(100.0),
            via_at_smd: false,
            ..Default::default()
        },
        constraints: Constraints {
            cap_proximity: vec![
                CapProximityRule {
                    cap_refdes: "C1".into(),
                    ic_refdes: "U1".into(),
                    net: "VDD".into(),
                    max_dist_nm: mm(4.0),
                },
                CapProximityRule {
                    cap_refdes: "C2".into(),
                    ic_refdes: "U1".into(),
                    net: "VDD".into(),
                    max_dist_nm: mm(4.0),
                },
            ],
            min_vias: vec![MinViasRule {
                net: "GND".into(),
                refdes: Some("U1".into()),
                min_vias: 4,
            }],
            ..Default::default()
        },
        graphics: Vec::new(),
        stackup: Default::default(),
        ..Default::default()
    };

    let mut board = BoardIr::from_spec(&spec).unwrap();
    let place_rep = legalize_placement(&mut board, &PlaceOptions::default()).unwrap();
    assert!(place_rep.ok, "{place_rep:?}");

    let pv_rep = solve_power_vias(&mut board, &PowerViaOptions::default()).unwrap();
    assert!(pv_rep.ok, "{pv_rep:?}");
    assert!(pv_rep.unresolved.is_empty(), "{:?}", pv_rep.unresolved);
    assert!(
        pv_rep.thermal_vias_added >= 4,
        "expected >=4 thermal vias in 2.0mm EP, got {}",
        pv_rep.thermal_vias_added
    );
    assert!(
        pv_rep.plane_vias_added >= 5,
        "expected plane vias for U1.1 + C1 + C2, got {}",
        pv_rep.plane_vias_added
    );
    assert_eq!(pv_rep.stubs_added, pv_rep.plane_vias_added);
    assert_eq!(pv_rep.chokes_after, 0);
    assert!(board.vias.iter().all(|v| v.locked));
    assert!(board.tracks.iter().all(|t| t.locked));

    let zone_rep = fill_zones(&mut board);
    assert!(zone_rep.chokes.is_empty(), "{:?}", zone_rep.chokes);

    let drc = check_board_drc(&board);
    assert!(
        drc.passed,
        "expected 0 DRC errors, got {:?}",
        drc.violations
    );

    // Idempotency: re-running solve_power_vias adds nothing new.
    let pv_rep2 = solve_power_vias(&mut board, &PowerViaOptions::default()).unwrap();
    assert!(pv_rep2.ok);
    assert_eq!(pv_rep2.thermal_vias_added, 0);
    assert_eq!(pv_rep2.plane_vias_added, 0);
    assert_eq!(pv_rep2.stubs_added, 0);
}

#[test]
fn power_via_solver_does_not_seal_adjacent_bga_pads_and_cli_place_works() {
    let mut footprints = BTreeMap::new();
    footprints.insert(
        "C_0402".into(),
        FootprintSpec::Chip2Pin {
            package: "0402".into(),
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    footprints.insert(
        "BGA16".into(),
        FootprintSpec::Bga {
            rows: 4,
            cols: 4,
            pitch_nm: mm(0.8),
            ball_dia_nm: Some(mm(0.4)),
            pad_dia_nm: None,
            mask_margin_nm: None,
            paste_margin_nm: None,
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );

    let mut u1_nets = BTreeMap::new();
    u1_nets.insert("A1".into(), "SIG0".into());
    u1_nets.insert("A2".into(), "SIG1".into());
    u1_nets.insert("B2".into(), "VDD".into());
    u1_nets.insert("B3".into(), "GND".into());

    let spec = BoardSpec {
        name: "bga_pofv_cli".into(),
        outline: Vec::new(),
        size_nm: Some([mm(30.0), mm(20.0)]),
        cutouts: Vec::new(),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_plane("In1.Cu"),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints,
        placements: vec![
            Placement {
                refdes: "U1".into(),
                footprint: "BGA16".into(),
                value: "BGA".into(),
                pos: Pt::new(mm(15.0), mm(10.0)),
                rot_deg: 0.0,
                side: Side::Top,
                locked: true,
                pin_nets: u1_nets,
                mpn: None,
                lcsc: None,
                dnp: false,
                exclude_from_bom: false,
                exclude_from_pos: false,
                cpl_rotation_offset_deg: 0.0,
                ..Default::default()
            },
            cap_placement("C1", (15.0, 10.0), 0.0, Side::Top, "VDD", "GND"),
        ],
        keepouts: Vec::new(),
        pours: vec![PourSpec {
            name: "GND_IN1".into(),
            net: "GND".into(),
            layer: "In1.Cu".into(),
            outline: rect_pts(0.0, 0.0, 30.0, 20.0),
            priority: 0,
            clearance_nm: None,
            min_width_nm: mm(0.2),
            min_neck_nm: None,
            thermal_relief: false,
            thermal_gap_nm: mm(0.2),
            thermal_spoke_nm: mm(0.3),
            remove_islands: true,
        }],
        tracks: Vec::new(),
        vias: Vec::new(),
        net_classes: Default::default(),
        nets: Default::default(),
        rules: DesignRules {
            via_at_smd: true,
            via_dia_nm: um(350.0),
            via_drill_nm: um(150.0),
            min_annular_ring_nm: um(75.0),
            clearance_nm: um(120.0),
            ..Default::default()
        },
        constraints: Constraints {
            cap_proximity: vec![CapProximityRule {
                cap_refdes: "C1".into(),
                ic_refdes: "U1".into(),
                net: "VDD".into(),
                max_dist_nm: mm(3.5),
            }],
            ..Default::default()
        },
        graphics: Vec::new(),
        stackup: Default::default(),
        ..Default::default()
    };

    let mut board = BoardIr::from_spec(&spec).unwrap();
    let place_rep = legalize_placement(&mut board, &PlaceOptions::default()).unwrap();
    assert!(place_rep.ok, "{place_rep:?}");
    let pv_rep = solve_power_vias(&mut board, &PowerViaOptions::default()).unwrap();
    assert!(pv_rep.ok, "{pv_rep:?}");
    assert!(pv_rep.pofv_count >= 1, "expected POFV drop on BGA GND ball");

    let pre = run_preflight(&board, &Default::default()).unwrap();
    assert!(
        pre.sealed_pads.is_empty(),
        "power via sealed a BGA signal pad: {:?}",
        pre.sealed_pads
    );

    // CLI test: `boardc place <BOARD> -o <OUT.json> --power-vias --json`
    let tmp_dir = std::env::temp_dir().join("boardc_test_place_cli");
    std::fs::create_dir_all(&tmp_dir).unwrap();
    let in_path = tmp_dir.join("in.json");
    let out_path = tmp_dir.join("out.json");
    std::fs::write(&in_path, serde_json::to_string_pretty(&spec).unwrap()).unwrap();

    let out = Command::new(env!("CARGO_BIN_EXE_boardc"))
        .args([
            "place",
            in_path.to_str().unwrap(),
            "-o",
            out_path.to_str().unwrap(),
            "--power-vias",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "cli failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    let json: serde_json::Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(json["placement"]["ok"], true);
    assert_eq!(json["power_vias"]["ok"], true);
    let saved: BoardIr =
        serde_json::from_str(&std::fs::read_to_string(&out_path).unwrap()).unwrap();
    assert!(!saved.vias.is_empty());

    let _ = std::fs::remove_dir_all(&tmp_dir);
}

#[test]
fn legalize_placement_honors_allow_edge_overhang_while_enforcing_pads_and_courtyard() {
    use boardc::ir::{PadDef, PadKind, PadShape};

    let mut footprints = BTreeMap::new();
    footprints.insert(
        "EDGE_CONN".into(),
        FootprintSpec::Custom {
            pads: vec![PadDef {
                name: "1".into(),
                kind: PadKind::Smd,
                shape: PadShape::Rect {
                    width: mm(1.0),
                    height: mm(1.0),
                },
                pos: Pt::new(0, mm(2.0)),
                rot_deg: 0.0,
                drill_nm: None,
                drill_size_nm: None,
                layers: vec!["F.Cu".into(), "F.Mask".into()],
                mask_margin_nm: None,
                paste_margin_nm: None,
            }],
            courtyard: rect_pts(-2.0, -3.0, 2.0, 3.0),
            graphics: vec![],
            keepouts: vec![],
            models: vec![],
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );

    // Movable J1 starts with pad at y=0.5 (violating edge_clearance 0.3mm since pad bottom is 0.0)
    // and overhanging courtyard; legalizer must push J1 inward until pad clears edge, while allowing
    // its courtyard to continue overhanging the y=0 board edge.
    let spec = BoardSpec {
        name: "place_overhang".into(),
        size_nm: Some([mm(20.0), mm(20.0)]),
        layers: vec![layer_sig("F.Cu", Some(Side::Top))],
        footprints,
        placements: vec![Placement {
            refdes: "J1".into(),
            footprint: "EDGE_CONN".into(),
            pos: Pt::new(mm(10.0), mm(-1.5)),
            allow_edge_overhang: true,
            pin_nets: BTreeMap::from([("1".into(), "SIG".into())]),
            ..Default::default()
        }],
        rules: DesignRules {
            edge_clearance_nm: mm(0.3),
            courtyard_clearance_nm: mm(0.2),
            ..Default::default()
        },
        ..Default::default()
    };

    let mut board = BoardIr::from_spec(&spec).unwrap();
    let rep = legalize_placement(&mut board, &PlaceOptions::default()).unwrap();
    assert!(rep.ok, "{rep:?}");
    assert_eq!(rep.moved_parts.len(), 1);
    // Pad bottom = pos.y + 2.0 - 0.5 >= 0.3 => pos.y >= -1.2mm, so courtyard bottom (-3.0) still overhangs < 0.
    assert!(
        board.placements[0].pos.y >= mm(-1.2) && board.placements[0].pos.y < mm(3.0),
        "expected J1 to settle near edge with overhanging courtyard, got {:?}",
        board.placements[0].pos
    );
    let drc = check_board_drc(&board);
    assert!(
        drc.passed,
        "expected clean DRC after overhang placement legalization: {:?}",
        drc.violations
    );
}

#[test]
fn legalize_placement_overhang_enforces_courtyard_keepout_npth_cutout_and_stays_on_board() {
    use boardc::ir::{PadDef, PadKind, PadShape};

    let mut footprints = BTreeMap::new();
    footprints.insert(
        "EDGE_CONN".into(),
        FootprintSpec::Custom {
            pads: vec![PadDef {
                name: "1".into(),
                kind: PadKind::Smd,
                shape: PadShape::Rect {
                    width: mm(1.0),
                    height: mm(1.0),
                },
                pos: Pt::new(0, mm(2.0)),
                rot_deg: 0.0,
                drill_nm: None,
                drill_size_nm: None,
                layers: vec!["F.Cu".into(), "F.Mask".into()],
                mask_margin_nm: None,
                paste_margin_nm: None,
            }],
            courtyard: rect_pts(-2.0, -3.0, 2.0, 3.0),
            graphics: vec![],
            keepouts: vec![],
            models: vec![],
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    footprints.insert(
        "EDGE_NPTH".into(),
        FootprintSpec::Custom {
            pads: vec![
                PadDef {
                    name: "1".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect {
                        width: mm(1.0),
                        height: mm(1.0),
                    },
                    pos: Pt::new(0, mm(2.0)),
                    rot_deg: 0.0,
                    drill_nm: None,
                    drill_size_nm: None,
                    layers: vec!["F.Cu".into(), "F.Mask".into()],
                    mask_margin_nm: None,
                    paste_margin_nm: None,
                },
                PadDef {
                    name: "H1".into(),
                    kind: PadKind::Npth,
                    shape: PadShape::Circle { diameter: mm(1.0) },
                    pos: Pt::new(0, 0),
                    rot_deg: 0.0,
                    drill_nm: Some(mm(1.0)),
                    drill_size_nm: None,
                    layers: vec!["*.Mask".into()],
                    mask_margin_nm: None,
                    paste_margin_nm: None,
                },
            ],
            courtyard: rect_pts(-2.0, -3.0, 2.0, 3.0),
            graphics: vec![],
            keepouts: vec![],
            models: vec![],
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    footprints.insert(
        "BOX".into(),
        FootprintSpec::Custom {
            pads: vec![],
            courtyard: rect_pts(-1.0, -1.0, 1.0, 1.0),
            graphics: vec![],
            keepouts: vec![],
            models: vec![],
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    footprints.insert(
        "C_0402".into(),
        FootprintSpec::Chip2Pin {
            package: "0402".into(),
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );

    let base_spec =
        |placements: Vec<Placement>, keepouts: Vec<Keepout>, cutouts: Vec<Vec<Pt>>| BoardSpec {
            name: "overhang_place_guards".into(),
            outline: rect_pts(0.0, 0.0, 30.0, 20.0),
            cutouts,
            layers: vec![layer_sig("F.Cu", Some(Side::Top))],
            footprints: footprints.clone(),
            placements,
            keepouts,
            rules: DesignRules {
                edge_clearance_nm: mm(0.3),
                courtyard_clearance_nm: mm(0.2),
                ..Default::default()
            },
            ..Default::default()
        };

    // 1. Courtyard-to-courtyard overlap + placement keepout push movable overhang part clear.
    let mut b1 = BoardIr::from_spec(&base_spec(
        vec![
            Placement {
                refdes: "U_LOCK".into(),
                footprint: "C_0402".into(),
                pos: Pt::new(mm(10.0), mm(2.5)),
                locked: true,
                pin_nets: BTreeMap::from([("1".into(), "A".into()), ("2".into(), "B".into())]),
                ..Default::default()
            },
            Placement {
                refdes: "J1".into(),
                footprint: "EDGE_CONN".into(),
                pos: Pt::new(mm(10.0), mm(0.0)),
                allow_edge_overhang: true,
                pin_nets: BTreeMap::from([("1".into(), "SIG".into())]),
                ..Default::default()
            },
        ],
        vec![Keepout {
            kind: KeepoutKind::Placement,
            layers: vec!["F.Cu".into()],
            poly: rect_pts(8.0, 0.0, 12.0, 1.5),
            max_height_nm: None,
        }],
        vec![],
    ))
    .unwrap();
    let rep1 = legalize_placement(&mut b1, &PlaceOptions::default()).unwrap();
    assert!(rep1.ok, "{rep1:?}");
    let drc1 = check_board_drc(&b1);
    assert!(drc1.passed, "{:?}", drc1.violations);

    // 2. NPTH drill edge clearance pushes movable overhang part inward until drill clears 0.3mm.
    let mut b2 = BoardIr::from_spec(&base_spec(
        vec![Placement {
            refdes: "J_NPTH".into(),
            footprint: "EDGE_NPTH".into(),
            pos: Pt::new(mm(10.0), mm(0.2)), // drill radius 0.5 => needs pos.y >= 0.8mm
            allow_edge_overhang: true,
            pin_nets: BTreeMap::from([("1".into(), "SIG".into())]),
            ..Default::default()
        }],
        vec![],
        vec![],
    ))
    .unwrap();
    let rep2 = legalize_placement(&mut b2, &PlaceOptions::default()).unwrap();
    assert!(rep2.ok, "{rep2:?}");
    assert!(
        b2.placements[0].pos.y >= mm(0.8),
        "expected NPTH drill pushed inward to >= 0.8mm, got {:?}",
        b2.placements[0].pos
    );
    let drc2 = check_board_drc(&b2);
    assert!(drc2.passed, "{:?}", drc2.violations);

    // 3. Interior cutout rejects courtyard overhang and padless part stays anchored to board.
    let mut b3 = BoardIr::from_spec(&base_spec(
        vec![
            Placement {
                refdes: "J_CUT".into(),
                footprint: "EDGE_CONN".into(),
                pos: Pt::new(mm(15.0), mm(11.2)), // pad clears cutout, courtyard top y=14.2 hits cutout [14..16]
                allow_edge_overhang: true,
                pin_nets: BTreeMap::from([("1".into(), "SIG".into())]),
                ..Default::default()
            },
            Placement {
                refdes: "MECH1".into(),
                footprint: "BOX".into(),
                pos: Pt::new(mm(5.0), mm(-2.0)), // completely off-board initially
                allow_edge_overhang: true,
                ..Default::default()
            },
        ],
        vec![],
        vec![rect_pts(14.0, 14.0, 16.0, 16.0)],
    ))
    .unwrap();
    let rep3 = legalize_placement(&mut b3, &PlaceOptions::default()).unwrap();
    assert!(rep3.ok, "{rep3:?}");
    assert!(
        b3.placements[1].pos.y > mm(-1.0),
        "expected padless part moved back onto board, got {:?}",
        b3.placements[1].pos
    );
    let drc3 = check_board_drc(&b3);
    assert!(drc3.passed, "{:?}", drc3.violations);
}

#[test]
fn six_layer_04mm_bga_pofv_gnd_allows_advisory_narrow_neck_on_vddcore() {
    let mut footprints = BTreeMap::new();
    footprints.insert(
        "BGA49_04MM".into(),
        FootprintSpec::Bga {
            rows: 7,
            cols: 7,
            pitch_nm: um(400.0),
            ball_dia_nm: Some(um(250.0)),
            pad_dia_nm: Some(um(220.0)),
            mask_margin_nm: None,
            paste_margin_nm: None,
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );

    footprints.insert(
        "VDD_PAD".into(),
        FootprintSpec::Custom {
            pads: vec![PadDef {
                name: "1".into(),
                kind: PadKind::Smd,
                shape: PadShape::Circle {
                    diameter: um(300.0),
                },
                pos: Pt::new(0, 0),
                rot_deg: 0.0,
                drill_nm: None,
                drill_size_nm: None,
                layers: vec!["F.Cu".into()],
                mask_margin_nm: None,
                paste_margin_nm: None,
            }],
            courtyard: rect_pts(-0.3, -0.3, 0.3, 0.3),
            graphics: vec![],
            keepouts: vec![],
            models: vec![],
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );

    let gnd_balls = ["B3", "B5", "C4", "D3", "D5", "E4", "F3", "F5"];
    let mut u1_nets: BTreeMap<String, String> = gnd_balls
        .iter()
        .map(|&ball| (ball.into(), "GND".into()))
        .collect();
    u1_nets.insert("D4".into(), "VDDCORE".into());

    let outline = rect_pts(0.0, 0.0, 30.0, 20.0);
    let pours = [
        ("GND_IN1", "GND", "In1.Cu", None),
        ("VDDCORE_IN3", "VDDCORE", "In3.Cu", Some(um(250.0))),
        ("GND_IN4", "GND", "In4.Cu", None),
    ]
    .into_iter()
    .map(|(name, net, layer, min_neck_nm)| PourSpec {
        name: name.into(),
        net: net.into(),
        layer: layer.into(),
        outline: outline.clone(),
        min_width_nm: um(100.0),
        min_neck_nm,
        thermal_relief: false,
        ..Default::default()
    })
    .collect();

    // Pre-place VDDCORE terminals (D4 center ball + external via) so VDDCORE has >= 2 terminals.
    let vias = [15.0, 22.0]
        .into_iter()
        .map(|x| Via {
            net: "VDDCORE".into(),
            pos: Pt::new(mm(x), mm(10.0)),
            diameter: um(200.0),
            drill: um(100.0),
            layers: ("F.Cu".into(), "B.Cu".into()),
            locked: true,
            tented: true,
        })
        .collect();

    let spec = BoardSpec {
        name: "bga_04mm_6l_pofv".into(),
        size_nm: Some([mm(30.0), mm(20.0)]),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_plane("In1.Cu"),
            layer_sig("In2.Cu", None),
            layer_plane("In3.Cu"),
            layer_plane("In4.Cu"),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints,
        placements: vec![
            Placement {
                refdes: "U1".into(),
                footprint: "BGA49_04MM".into(),
                pos: Pt::new(mm(15.0), mm(10.0)),
                side: Side::Top,
                locked: true,
                pin_nets: u1_nets,
                ..Default::default()
            },
            Placement {
                refdes: "J_VDD".into(),
                footprint: "VDD_PAD".into(),
                pos: Pt::new(mm(22.0), mm(10.0)),
                side: Side::Top,
                locked: true,
                pin_nets: BTreeMap::from([("1".into(), "VDDCORE".into())]),
                ..Default::default()
            },
        ],
        pours,
        vias,
        rules: DesignRules {
            via_at_smd: true,
            via_dia_nm: um(200.0),
            via_drill_nm: um(100.0),
            min_annular_ring_nm: um(50.0),
            clearance_nm: um(100.0),
            hole_clearance_nm: Some(um(100.0)),
            hole_to_hole_nm: um(150.0),
            track_width_nm: um(130.0),
            ..Default::default()
        },
        ..Default::default()
    };

    let mut board = BoardIr::from_spec(&spec).unwrap();
    let rep = solve_power_vias(&mut board, &PowerViaOptions::default()).unwrap();
    assert!(rep.ok, "solve_power_vias failed: {rep:?}");
    assert!(rep.unresolved.is_empty(), "{:?}", rep.unresolved);
    assert_eq!(rep.pofv_count, gnd_balls.len(), "{rep:?}");
    assert_eq!(rep.plane_vias_added, gnd_balls.len());
    assert_eq!(rep.stubs_added, 0);

    let zone_rep = fill_zones(&mut board);
    assert!(
        zone_rep
            .chokes
            .iter()
            .any(|c| c.kind == ChokeKind::NarrowNeck && c.layer == "In3.Cu" && c.net == "VDDCORE"),
        "expected NarrowNeck on In3.Cu VDDCORE, got {:?}",
        zone_rep.chokes
    );
    assert!(
        !zone_rep
            .chokes
            .iter()
            .any(|c| c.kind == ChokeKind::SplitPour),
        "unexpected SplitPour choke: {:?}",
        zone_rep.chokes
    );
    let vdd_pour = zone_rep
        .pours
        .iter()
        .find(|p| p.layer == "In3.Cu" && p.net == "VDDCORE")
        .expect("missing In3.Cu VDDCORE pour summary");
    assert_eq!(vdd_pour.island_count, 1);
    assert!(
        zone_rep.pours.iter().all(|p| p.unconnected_terminals == 0),
        "unexpected unconnected terminals: {:?}",
        zone_rep.pours
    );

    let drc = check_board_drc(&board);
    assert!(
        drc.passed,
        "expected 0 DRC errors, got {:?}",
        drc.violations
    );
}

fn bga_pad_center(board: &BoardIr, refdes: &str, pad_name: &str) -> Pt {
    let pl = board
        .placements
        .iter()
        .find(|p| p.refdes == refdes)
        .unwrap();
    let fp = board.footprints.get(&pl.footprint).unwrap();
    let pad = fp.pads.iter().find(|p| p.name == pad_name).unwrap();
    Pt::new(pl.pos.x + pad.pos.x, pl.pos.y + pad.pos.y)
}

#[test]
fn bga_inner_pads_tied_via_multihop_locked_mesh_to_pofv_are_skipped() {
    // 7x7 0.4mm BGA: inner GND balls tied via 2+ locked F.Cu hops to outer POFV GND vias.
    let mut footprints = BTreeMap::new();
    footprints.insert(
        "BGA49_04MM".into(),
        FootprintSpec::Bga {
            rows: 7,
            cols: 7,
            pitch_nm: um(400.0),
            ball_dia_nm: Some(um(200.0)),
            pad_dia_nm: Some(um(200.0)),
            mask_margin_nm: None,
            paste_margin_nm: None,
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );

    let gnd_balls = ["B2", "B6", "F2", "C3", "C4", "D4", "E4", "D3", "D5"];
    let mut u1_nets: BTreeMap<String, String> = gnd_balls
        .iter()
        .map(|&ball| (ball.into(), "GND".into()))
        .collect();
    // Surround inner GND balls with signal nets so radial drops cannot escape at 0.4mm pitch.
    for row in ["B", "C", "D", "E", "F"] {
        for col in 2..=6 {
            let ball = format!("{row}{col}");
            u1_nets
                .entry(ball.clone())
                .or_insert_with(|| format!("SIG_{ball}"));
        }
    }

    let spec = BoardSpec {
        name: "bga_multihop_mesh".into(),
        size_nm: Some([mm(24.0), mm(20.0)]),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_plane("In1.Cu"),
            layer_sig("In2.Cu", None),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints,
        placements: vec![Placement {
            refdes: "U1".into(),
            footprint: "BGA49_04MM".into(),
            pos: Pt::new(mm(12.0), mm(10.0)),
            side: Side::Top,
            locked: true,
            pin_nets: u1_nets,
            ..Default::default()
        }],
        // Block direct POFV on the inner 3x3 region (C3..E5) while leaving outer ring B2/B6/F2 open.
        keepouts: vec![Keepout {
            kind: KeepoutKind::Via,
            layers: vec!["F.Cu".into()],
            poly: rect_pts(11.45, 9.45, 12.55, 10.55),
            max_height_nm: None,
        }],
        pours: vec![PourSpec {
            name: "GND_IN1".into(),
            net: "GND".into(),
            layer: "In1.Cu".into(),
            outline: rect_pts(0.0, 0.0, 24.0, 20.0),
            min_width_nm: um(60.0),
            thermal_relief: false,
            ..Default::default()
        }],
        rules: DesignRules {
            via_at_smd: true,
            via_dia_nm: um(180.0),
            via_drill_nm: um(90.0),
            min_annular_ring_nm: um(45.0),
            clearance_nm: um(60.0),
            hole_clearance_nm: Some(um(60.0)),
            hole_to_hole_nm: um(150.0),
            track_width_nm: um(60.0),
            ..Default::default()
        },
        ..Default::default()
    };

    let mut board = BoardIr::from_spec(&spec).unwrap();
    let p_b2 = bga_pad_center(&board, "U1", "B2");
    let p_b6 = bga_pad_center(&board, "U1", "B6");
    let p_f2 = bga_pad_center(&board, "U1", "F2");
    let p_c3 = bga_pad_center(&board, "U1", "C3");
    let p_c4 = bga_pad_center(&board, "U1", "C4");
    let p_d4 = bga_pad_center(&board, "U1", "D4");
    let p_e4 = bga_pad_center(&board, "U1", "E4");
    let p_d3 = bga_pad_center(&board, "U1", "D3");
    let p_d5 = bga_pad_center(&board, "U1", "D5");

    for pos in [p_b2, p_b6, p_f2] {
        board.vias.push(Via {
            net: "GND".into(),
            pos,
            diameter: um(180.0),
            drill: um(90.0),
            layers: ("F.Cu".into(), "B.Cu".into()),
            locked: true,
            tented: true,
        });
    }

    let locked_seg = |a: Pt, b: Pt| Track {
        net: "GND".into(),
        layer: "F.Cu".into(),
        a,
        b,
        width: um(60.0),
        locked: true,
    };
    // Hop chain through intermediate pad C3: D4 -> C4 -> C3 -> B2 (3 pad hops).
    board.tracks.push(locked_seg(p_d4, p_c4));
    board.tracks.push(locked_seg(p_c4, p_c3));
    board.tracks.push(locked_seg(p_c3, p_b2));
    // Multi-segment polyline in open channel between C4/C5 and B5/B6, plus T-junction at mid_d4_c4.
    let bend1 = Pt::new(p_d5.x - um(200.0), p_d5.y);
    let bend2 = Pt::new(p_d5.x - um(200.0), p_b6.y - um(200.0));
    let bend3 = Pt::new(p_b6.x, p_b6.y - um(200.0));
    board.tracks.push(locked_seg(p_d5, bend1));
    board.tracks.push(locked_seg(bend1, bend2));
    board.tracks.push(locked_seg(bend2, bend3));
    board.tracks.push(locked_seg(bend3, p_b6));
    let mid_d4_c4 = p_d4.midpoint(p_c4);
    board.tracks.push(locked_seg(p_d3, mid_d4_c4));
    // Branch from D4 -> E4 -> F2 (2 hops across pads, routed cleanly in E/F channel).
    let f_b1 = Pt::new(p_f2.x + um(200.0), p_f2.y + um(200.0));
    let f_b2 = Pt::new(p_e4.x, p_f2.y + um(200.0));
    board.tracks.push(locked_seg(p_e4, p_d4));
    board.tracks.push(locked_seg(p_e4, f_b2));
    board.tracks.push(locked_seg(f_b2, f_b1));
    board.tracks.push(locked_seg(f_b1, p_f2));

    let rep = solve_power_vias(&mut board, &PowerViaOptions::default()).unwrap();
    assert!(
        rep.ok,
        "expected ok=true, got unresolved: {:?}",
        rep.unresolved
    );
    assert!(rep.unresolved.is_empty(), "{:?}", rep.unresolved);
    assert_eq!(
        rep.plane_vias_added, 0,
        "expected all inner balls skipped: {rep:?}"
    );
    fill_zones(&mut board);
    let drc = check_board_drc(&board);
    assert!(
        drc.passed,
        "expected clean DRC after skipping multi-hop inner pads: {:?}",
        drc.violations
    );
}

fn gnd_pad_fp() -> FootprintSpec {
    FootprintSpec::Custom {
        pads: vec![PadDef {
            name: "1".into(),
            kind: PadKind::Smd,
            shape: PadShape::Rect {
                width: um(400.0),
                height: um(400.0),
            },
            pos: Pt::new(0, 0),
            rot_deg: 0.0,
            drill_nm: None,
            drill_size_nm: None,
            layers: vec!["F.Cu".into()],
            mask_margin_nm: None,
            paste_margin_nm: None,
        }],
        courtyard: rect_pts(-0.3, -0.3, 0.3, 0.3),
        graphics: vec![],
        keepouts: vec![],
        models: vec![],
        pin_types: Default::default(),
        pin_names: BTreeMap::new(),
        height_nm: None,
        cpl_offset_nm: None,
        via_at_smd: None,
    }
}

fn locked_pad(refdes: &str, x: f64, y: f64, net: &str) -> Placement {
    Placement {
        refdes: refdes.into(),
        footprint: "PAD".into(),
        pos: Pt::new(mm(x), mm(y)),
        side: Side::Top,
        locked: true,
        pin_nets: BTreeMap::from([("1".into(), net.into())]),
        ..Default::default()
    }
}

#[test]
fn power_via_does_not_skip_island_with_no_via_or_non_plane_blind_via() {
    let footprints = BTreeMap::from([("PAD".into(), gnd_pad_fp())]);

    // Case 1: locked chain of pads/tracks with NO via and NO same-layer pour, all blocked from vias.
    let mut no_via_board = BoardIr::from_spec(&BoardSpec {
        name: "island_no_via".into(),
        size_nm: Some([mm(20.0), mm(20.0)]),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_plane("In1.Cu"),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints: footprints.clone(),
        placements: vec![
            locked_pad("P1", 5.0, 10.0, "GND"),
            locked_pad("P2", 7.0, 10.0, "GND"),
            locked_pad("P3", 9.0, 10.0, "GND"),
        ],
        keepouts: vec![Keepout {
            kind: KeepoutKind::Via,
            layers: vec!["F.Cu".into()],
            poly: rect_pts(0.0, 0.0, 20.0, 20.0),
            max_height_nm: None,
        }],
        pours: vec![PourSpec {
            name: "GND_IN1".into(),
            net: "GND".into(),
            layer: "In1.Cu".into(),
            outline: rect_pts(0.0, 0.0, 20.0, 20.0),
            min_width_nm: um(200.0),
            ..Default::default()
        }],
        tracks: vec![
            Track {
                net: "GND".into(),
                layer: "F.Cu".into(),
                a: Pt::new(mm(5.0), mm(10.0)),
                b: Pt::new(mm(7.0), mm(10.0)),
                width: um(200.0),
                locked: true,
            },
            Track {
                net: "GND".into(),
                layer: "F.Cu".into(),
                a: Pt::new(mm(7.0), mm(10.0)),
                b: Pt::new(mm(9.0), mm(10.0)),
                width: um(200.0),
                locked: true,
            },
        ],
        rules: DesignRules {
            via_at_smd: true,
            ..Default::default()
        },
        ..Default::default()
    })
    .unwrap();
    let rep1 = solve_power_vias(&mut no_via_board, &PowerViaOptions::default()).unwrap();
    assert!(
        !rep1.ok,
        "island with no plane via must not be skipped: {rep1:?}"
    );
    assert_eq!(rep1.unresolved.len(), 3, "{rep1:?}");

    // Case 2: locked chain connected to a blind via F.Cu..In1.Cu when GND pour is only on In2.Cu.
    let mut blind_board = BoardIr::from_spec(&BoardSpec {
        name: "island_blind_miss".into(),
        size_nm: Some([mm(20.0), mm(20.0)]),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_sig("In1.Cu", None),
            layer_plane("In2.Cu"),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints,
        placements: vec![
            locked_pad("P1", 5.0, 10.0, "GND"),
            locked_pad("P2", 8.0, 10.0, "GND"),
        ],
        keepouts: vec![Keepout {
            kind: KeepoutKind::Via,
            layers: vec!["F.Cu".into()],
            poly: rect_pts(0.0, 0.0, 20.0, 20.0),
            max_height_nm: None,
        }],
        pours: vec![PourSpec {
            name: "GND_IN2".into(),
            net: "GND".into(),
            layer: "In2.Cu".into(),
            outline: rect_pts(0.0, 0.0, 20.0, 20.0),
            min_width_nm: um(200.0),
            ..Default::default()
        }],
        tracks: vec![Track {
            net: "GND".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(5.0), mm(10.0)),
            b: Pt::new(mm(8.0), mm(10.0)),
            width: um(200.0),
            locked: true,
        }],
        vias: vec![Via {
            net: "GND".into(),
            pos: Pt::new(mm(8.0), mm(10.0)),
            diameter: um(300.0),
            drill: um(150.0),
            layers: ("F.Cu".into(), "In1.Cu".into()),
            locked: true,
            tented: true,
        }],
        rules: DesignRules {
            via_at_smd: true,
            ..Default::default()
        },
        ..Default::default()
    })
    .unwrap();
    let rep2 = solve_power_vias(&mut blind_board, &PowerViaOptions::default()).unwrap();
    assert!(
        !rep2.ok,
        "blind via missing target plane must not skip pads: {rep2:?}"
    );
    assert_eq!(rep2.unresolved.len(), 2, "{rep2:?}");
}

fn same_layer_pour_multihop_board(tie_f_to_in1: bool) -> BoardIr {
    let footprints = BTreeMap::from([("PAD".into(), gnd_pad_fp())]);
    let vias = if tie_f_to_in1 {
        vec![Via {
            net: "GND".into(),
            pos: Pt::new(mm(15.0), mm(10.0)),
            diameter: um(450.0),
            drill: um(200.0),
            layers: ("F.Cu".into(), "B.Cu".into()),
            locked: true,
            tented: true,
        }]
    } else {
        Vec::new()
    };
    BoardIr::from_spec(&BoardSpec {
        name: "same_layer_pour_multihop".into(),
        size_nm: Some([mm(20.0), mm(20.0)]),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_plane("In1.Cu"),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints,
        placements: vec![
            locked_pad("P1", 3.0, 10.0, "GND"),
            locked_pad("P2", 7.0, 10.0, "GND"),
        ],
        keepouts: vec![Keepout {
            kind: KeepoutKind::Via,
            layers: vec!["F.Cu".into()],
            poly: rect_pts(0.0, 0.0, 10.5, 20.0),
            max_height_nm: None,
        }],
        pours: vec![
            PourSpec {
                name: "GND_F".into(),
                net: "GND".into(),
                layer: "F.Cu".into(),
                outline: rect_pts(11.0, 2.0, 19.0, 18.0),
                min_width_nm: um(200.0),
                remove_islands: false,
                ..Default::default()
            },
            PourSpec {
                name: "GND_IN1".into(),
                net: "GND".into(),
                layer: "In1.Cu".into(),
                outline: rect_pts(0.0, 0.0, 20.0, 20.0),
                min_width_nm: um(200.0),
                ..Default::default()
            },
        ],
        tracks: vec![
            Track {
                net: "GND".into(),
                layer: "F.Cu".into(),
                a: Pt::new(mm(3.0), mm(10.0)),
                b: Pt::new(mm(7.0), mm(10.0)),
                width: um(200.0),
                locked: true,
            },
            Track {
                net: "GND".into(),
                layer: "F.Cu".into(),
                a: Pt::new(mm(7.0), mm(10.0)),
                b: Pt::new(mm(12.0), mm(10.0)),
                width: um(200.0),
                locked: true,
            },
        ],
        vias,
        rules: DesignRules {
            via_at_smd: true,
            ..Default::default()
        },
        ..Default::default()
    })
    .unwrap()
}

#[test]
fn pads_tied_to_same_layer_pour_via_multihop_locked_tracks_are_skipped() {
    let mut board = same_layer_pour_multihop_board(true);
    let rep = solve_power_vias(&mut board, &PowerViaOptions::default()).unwrap();
    assert!(
        rep.ok,
        "expected ok=true, got unresolved: {:?}",
        rep.unresolved
    );
    assert!(rep.unresolved.is_empty(), "{:?}", rep.unresolved);
    assert_eq!(rep.plane_vias_added, 0, "{rep:?}");
    fill_zones(&mut board);
    let drc = check_board_drc(&board);
    assert!(
        drc.passed,
        "expected clean DRC after skipping same-layer-pour multi-hop pads: {:?}",
        drc.violations
    );
}

#[test]
fn floating_same_layer_signal_pour_island_does_not_skip_pads() {
    let mut board = same_layer_pour_multihop_board(false);
    let rep = solve_power_vias(&mut board, &PowerViaOptions::default()).unwrap();
    assert!(
        !rep.ok,
        "floating F.Cu signal pour must not skip pads: {rep:?}"
    );
    assert_eq!(rep.unresolved.len(), 2, "{rep:?}");
}

#[test]
fn unlocked_track_and_via_do_not_falsely_skip_power_vias() {
    let footprints = BTreeMap::from([("PAD".into(), gnd_pad_fp())]);
    let mut board = BoardIr::from_spec(&BoardSpec {
        name: "unlocked_copper_no_skip".into(),
        size_nm: Some([mm(24.0), mm(20.0)]),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_plane("In1.Cu"),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints,
        placements: vec![
            locked_pad("P1", 5.0, 10.0, "GND"),
            locked_pad("P2", 14.0, 10.0, "GND"),
        ],
        pours: vec![PourSpec {
            name: "GND_IN1".into(),
            net: "GND".into(),
            layer: "In1.Cu".into(),
            outline: rect_pts(0.0, 0.0, 24.0, 20.0),
            min_width_nm: um(200.0),
            ..Default::default()
        }],
        tracks: vec![Track {
            net: "GND".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(5.0), mm(10.0)),
            b: Pt::new(mm(8.0), mm(10.0)),
            width: um(200.0),
            locked: false,
        }],
        vias: vec![
            Via {
                net: "GND".into(),
                pos: Pt::new(mm(8.0), mm(10.0)),
                diameter: um(450.0),
                drill: um(200.0),
                layers: ("F.Cu".into(), "B.Cu".into()),
                locked: true,
                tented: true,
            },
            Via {
                net: "GND".into(),
                pos: Pt::new(mm(14.0), mm(10.0)),
                diameter: um(450.0),
                drill: um(200.0),
                layers: ("F.Cu".into(), "B.Cu".into()),
                locked: false,
                tented: true,
            },
        ],
        rules: DesignRules {
            via_at_smd: true,
            ..Default::default()
        },
        ..Default::default()
    })
    .unwrap();

    let rep = solve_power_vias(&mut board, &PowerViaOptions::default()).unwrap();
    assert!(rep.ok, "unexpected unresolved: {:?}", rep.unresolved);
    assert_eq!(rep.plane_vias_added, 2, "{rep:?}");
}

#[test]
fn locked_mesh_without_previas_resolves_blocked_pad_and_avoids_starvation() {
    let two_pad_fp = FootprintSpec::Custom {
        pads: vec![
            PadDef {
                name: "C3".into(),
                kind: PadKind::Smd,
                shape: PadShape::Rect {
                    width: um(400.0),
                    height: um(400.0),
                },
                pos: Pt::new(mm(-2.0), 0),
                rot_deg: 0.0,
                drill_nm: None,
                drill_size_nm: None,
                layers: vec!["F.Cu".into()],
                mask_margin_nm: None,
                paste_margin_nm: None,
            },
            PadDef {
                name: "F2".into(),
                kind: PadKind::Smd,
                shape: PadShape::Rect {
                    width: um(400.0),
                    height: um(400.0),
                },
                pos: Pt::new(mm(2.0), 0),
                rot_deg: 0.0,
                drill_nm: None,
                drill_size_nm: None,
                layers: vec!["F.Cu".into()],
                mask_margin_nm: None,
                paste_margin_nm: None,
            },
        ],
        courtyard: rect_pts(-3.0, -1.0, 3.0, 1.0),
        graphics: vec![],
        keepouts: vec![],
        models: vec![],
        pin_types: Default::default(),
        pin_names: BTreeMap::new(),
        height_nm: None,
        cpl_offset_nm: None,
        via_at_smd: None,
    };

    // Part A: C3 is alphabetically before F2 and blocked by keepout, tied via locked track to open F2.
    let mut blocked_first = BoardIr::from_spec(&BoardSpec {
        name: "blocked_before_open".into(),
        size_nm: Some([mm(24.0), mm(20.0)]),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_plane("In1.Cu"),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints: BTreeMap::from([("U1FP".into(), two_pad_fp.clone())]),
        placements: vec![Placement {
            refdes: "U1".into(),
            footprint: "U1FP".into(),
            pos: Pt::new(mm(12.0), mm(10.0)),
            side: Side::Top,
            locked: true,
            pin_nets: BTreeMap::from([("C3".into(), "GND".into()), ("F2".into(), "GND".into())]),
            ..Default::default()
        }],
        keepouts: vec![Keepout {
            kind: KeepoutKind::Via,
            layers: vec!["F.Cu".into()],
            poly: rect_pts(0.0, 0.0, 12.5, 20.0),
            max_height_nm: None,
        }],
        pours: vec![PourSpec {
            name: "GND_IN1".into(),
            net: "GND".into(),
            layer: "In1.Cu".into(),
            outline: rect_pts(0.0, 0.0, 24.0, 20.0),
            min_width_nm: um(200.0),
            ..Default::default()
        }],
        tracks: vec![Track {
            net: "GND".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(10.0), mm(10.0)),
            b: Pt::new(mm(14.0), mm(10.0)),
            width: um(200.0),
            locked: true,
        }],
        rules: DesignRules {
            via_at_smd: true,
            ..Default::default()
        },
        ..Default::default()
    })
    .unwrap();
    let rep_a = solve_power_vias(&mut blocked_first, &PowerViaOptions::default()).unwrap();
    assert!(rep_a.ok, "C3 should resolve via F2: {:?}", rep_a.unresolved);
    assert!(rep_a.unresolved.is_empty());
    assert_eq!(rep_a.plane_vias_added, 1);
    assert_eq!(blocked_first.vias[0].pos, Pt::new(mm(14.0), mm(10.0)));

    // Part B: two open pads on a locked mesh with no pre-existing vias both get POFV vias.
    let mut both_open = BoardIr::from_spec(&BoardSpec {
        name: "open_mesh_no_starve".into(),
        size_nm: Some([mm(24.0), mm(20.0)]),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_plane("In1.Cu"),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints: BTreeMap::from([("U1FP".into(), two_pad_fp)]),
        placements: vec![Placement {
            refdes: "U1".into(),
            footprint: "U1FP".into(),
            pos: Pt::new(mm(12.0), mm(10.0)),
            side: Side::Top,
            locked: true,
            pin_nets: BTreeMap::from([("C3".into(), "GND".into()), ("F2".into(), "GND".into())]),
            ..Default::default()
        }],
        pours: vec![PourSpec {
            name: "GND_IN1".into(),
            net: "GND".into(),
            layer: "In1.Cu".into(),
            outline: rect_pts(0.0, 0.0, 24.0, 20.0),
            min_width_nm: um(200.0),
            ..Default::default()
        }],
        tracks: vec![Track {
            net: "GND".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(10.0), mm(10.0)),
            b: Pt::new(mm(14.0), mm(10.0)),
            width: um(200.0),
            locked: true,
        }],
        rules: DesignRules {
            via_at_smd: true,
            ..Default::default()
        },
        ..Default::default()
    })
    .unwrap();
    let rep_b = solve_power_vias(&mut both_open, &PowerViaOptions::default()).unwrap();
    assert!(rep_b.ok, "{:?}", rep_b.unresolved);
    assert_eq!(rep_b.plane_vias_added, 2, "{rep_b:?}");
    assert_eq!(rep_b.pofv_count, 2, "{rep_b:?}");
}

#[test]
fn via_inside_split_plane_void_or_keepout_cutout_does_not_skip_pads() {
    let footprints = BTreeMap::from([("PAD".into(), gnd_pad_fp())]);
    let mut board = BoardIr::from_spec(&BoardSpec {
        name: "via_in_plane_cutout".into(),
        size_nm: Some([mm(24.0), mm(20.0)]),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_plane("In1.Cu"),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints,
        placements: vec![locked_pad("P1", 5.0, 10.0, "GND")],
        keepouts: vec![
            Keepout {
                kind: KeepoutKind::Via,
                layers: vec!["F.Cu".into()],
                poly: rect_pts(0.0, 0.0, 8.0, 20.0),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Copper,
                layers: vec!["In1.Cu".into()],
                poly: rect_pts(9.0, 8.0, 13.0, 12.0),
                max_height_nm: None,
            },
        ],
        pours: vec![PourSpec {
            name: "GND_IN1".into(),
            net: "GND".into(),
            layer: "In1.Cu".into(),
            outline: rect_pts(0.0, 0.0, 24.0, 20.0),
            min_width_nm: um(200.0),
            ..Default::default()
        }],
        tracks: vec![Track {
            net: "GND".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(5.0), mm(10.0)),
            b: Pt::new(mm(11.0), mm(10.0)),
            width: um(200.0),
            locked: true,
        }],
        vias: vec![Via {
            net: "GND".into(),
            pos: Pt::new(mm(11.0), mm(10.0)),
            diameter: um(450.0),
            drill: um(200.0),
            layers: ("F.Cu".into(), "B.Cu".into()),
            locked: true,
            tented: true,
        }],
        rules: DesignRules {
            via_at_smd: true,
            ..Default::default()
        },
        ..Default::default()
    })
    .unwrap();

    let rep = solve_power_vias(&mut board, &PowerViaOptions::default()).unwrap();
    assert!(
        !rep.ok,
        "via inside In1.Cu keepout void must not skip P1: {rep:?}"
    );
    assert_eq!(rep.unresolved.len(), 1);
    assert_eq!(rep.unresolved[0].pad_label, "P1.1");
}

#[test]
fn outer_only_tht_pad_in_isolated_inner_pocket_does_not_skip_pads() {
    let mut footprints = BTreeMap::from([("PAD".into(), gnd_pad_fp())]);
    footprints.insert(
        "OUTER_THT".into(),
        FootprintSpec::Custom {
            pads: vec![PadDef {
                name: "1".into(),
                kind: PadKind::Tht,
                shape: PadShape::Circle {
                    diameter: um(800.0),
                },
                pos: Pt::new(0, 0),
                rot_deg: 0.0,
                drill_nm: Some(um(400.0)),
                drill_size_nm: None,
                layers: vec!["F.Cu".into(), "B.Cu".into()],
                mask_margin_nm: None,
                paste_margin_nm: None,
            }],
            courtyard: rect_pts(-0.5, -0.5, 0.5, 0.5),
            graphics: vec![],
            keepouts: vec![],
            models: vec![],
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );

    let mut board = BoardIr::from_spec(&BoardSpec {
        name: "outer_tht_dead_pocket".into(),
        size_nm: Some([mm(24.0), mm(20.0)]),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_plane("In1.Cu"),
            layer_sig("In2.Cu", None),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints,
        placements: vec![
            locked_pad("P1", 5.0, 10.0, "GND"),
            Placement {
                refdes: "J1".into(),
                footprint: "OUTER_THT".into(),
                pos: Pt::new(mm(11.0), mm(10.0)),
                side: Side::Top,
                locked: true,
                pin_nets: BTreeMap::from([("1".into(), "GND".into())]),
                ..Default::default()
            },
        ],
        keepouts: vec![
            Keepout {
                kind: KeepoutKind::Via,
                layers: vec!["F.Cu".into()],
                poly: rect_pts(0.0, 0.0, 8.0, 20.0),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Copper,
                layers: vec!["In1.Cu".into()],
                poly: rect_pts(9.0, 8.0, 10.0, 12.0),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Copper,
                layers: vec!["In1.Cu".into()],
                poly: rect_pts(12.0, 8.0, 13.0, 12.0),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Copper,
                layers: vec!["In1.Cu".into()],
                poly: rect_pts(9.0, 8.0, 13.0, 9.0),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Copper,
                layers: vec!["In1.Cu".into()],
                poly: rect_pts(9.0, 11.0, 13.0, 12.0),
                max_height_nm: None,
            },
        ],
        pours: vec![PourSpec {
            name: "GND_IN1".into(),
            net: "GND".into(),
            layer: "In1.Cu".into(),
            outline: rect_pts(0.0, 0.0, 24.0, 20.0),
            min_width_nm: um(200.0),
            remove_islands: true,
            ..Default::default()
        }],
        tracks: vec![Track {
            net: "GND".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(5.0), mm(10.0)),
            b: Pt::new(mm(11.0), mm(10.0)),
            width: um(200.0),
            locked: true,
        }],
        rules: DesignRules {
            via_at_smd: true,
            ..Default::default()
        },
        ..Default::default()
    })
    .unwrap();

    let rep = solve_power_vias(&mut board, &PowerViaOptions::default()).unwrap();
    assert!(
        !rep.ok,
        "outer-only THT in isolated In1.Cu pocket must not skip P1: {rep:?}"
    );
    assert_eq!(rep.unresolved.len(), 1);
    assert_eq!(rep.unresolved[0].pad_label, "P1.1");
}

#[test]
fn issue84_power_via_rejects_oversized_drill_and_nsmd_overhang_pofv() {
    use boardc::ir::ViaSpanSpec;

    let mut footprints = BTreeMap::new();
    footprints.insert(
        "NARROW_LEAD".into(),
        FootprintSpec::Custom {
            pads: vec![PadDef {
                name: "1".into(),
                kind: PadKind::Smd,
                shape: PadShape::Rect {
                    width: um(120.0),
                    height: um(600.0),
                },
                pos: Pt::new(0, 0),
                rot_deg: 0.0,
                drill_nm: None,
                drill_size_nm: None,
                layers: vec!["F.Cu".into(), "F.Mask".into()],
                mask_margin_nm: Some(0),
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
        },
    );
    footprints.insert(
        "BGA_230".into(),
        FootprintSpec::Bga {
            rows: 3,
            cols: 3,
            pitch_nm: um(400.0),
            ball_dia_nm: None,
            pad_dia_nm: Some(um(230.0)),
            mask_margin_nm: Some(30_000),
            paste_margin_nm: None,
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );

    // Case A: 120 um pad with 150 um drill cannot fit POFV -> must fall back to radial via.
    let mut narrow_board = BoardIr::from_spec(&BoardSpec {
        name: "pv_narrow_drill".into(),
        size_nm: Some([mm(20.0), mm(16.0)]),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_plane("In1.Cu"),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints: footprints.clone(),
        placements: vec![Placement {
            refdes: "U1".into(),
            footprint: "NARROW_LEAD".into(),
            pos: Pt::new(mm(10.0), mm(8.0)),
            side: Side::Top,
            locked: true,
            pin_nets: BTreeMap::from([("1".into(), "GND".into())]),
            ..Default::default()
        }],
        pours: vec![PourSpec {
            name: "GND_IN1".into(),
            net: "GND".into(),
            layer: "In1.Cu".into(),
            outline: rect_pts(0.0, 0.0, 20.0, 16.0),
            min_width_nm: um(150.0),
            ..Default::default()
        }],
        rules: DesignRules {
            via_at_smd: true,
            via_dia_nm: um(250.0),
            via_drill_nm: um(150.0),
            min_annular_ring_nm: um(50.0),
            clearance_nm: um(100.0),
            ..Default::default()
        },
        ..Default::default()
    })
    .unwrap();
    narrow_board.placements[0].footprint = "NARROW_LEAD".into();
    let rep_a = solve_power_vias(&mut narrow_board, &PowerViaOptions::default()).unwrap();
    assert!(rep_a.ok, "radial fallback failed: {:?}", rep_a.unresolved);
    assert_eq!(rep_a.pofv_count, 0, "must not place POFV on 120 um pad");
    assert_eq!(rep_a.stubs_added, 1);
    fill_zones(&mut narrow_board);
    let drc_a = check_board_drc(&narrow_board);
    assert!(drc_a.passed, "DRC failed: {:?}", drc_a.violations);

    // Case B: outer BGA ball with radial room still chooses uVia Contained POFV even when THT is listed first.
    let mut bga_board = BoardIr::from_spec(&BoardSpec {
        name: "pv_bga_nsmd_span".into(),
        size_nm: Some([mm(20.0), mm(16.0)]),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_plane("In1.Cu"),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints: footprints.clone(),
        placements: vec![Placement {
            refdes: "U1".into(),
            footprint: "BGA_230".into(),
            pos: Pt::new(mm(10.0), mm(8.0)),
            side: Side::Top,
            locked: true,
            pin_nets: BTreeMap::from([("A1".into(), "GND".into())]),
            ..Default::default()
        }],
        pours: vec![PourSpec {
            name: "GND_IN1".into(),
            net: "GND".into(),
            layer: "In1.Cu".into(),
            outline: rect_pts(0.0, 0.0, 20.0, 16.0),
            min_width_nm: um(100.0),
            ..Default::default()
        }],
        rules: DesignRules {
            via_at_smd: true,
            via_dia_nm: um(250.0),
            via_drill_nm: um(125.0),
            min_annular_ring_nm: um(50.0),
            clearance_nm: um(90.0),
            via_spans: vec![
                ViaSpanSpec {
                    name: "THT".into(),
                    layers: ("F.Cu".into(), "B.Cu".into()),
                    via_dia_nm: Some(um(250.0)),
                    via_drill_nm: Some(um(125.0)),
                    microvia: false,
                },
                ViaSpanSpec {
                    name: "uVia".into(),
                    layers: ("F.Cu".into(), "In1.Cu".into()),
                    via_dia_nm: Some(um(200.0)),
                    via_drill_nm: Some(um(100.0)),
                    microvia: true,
                },
            ],
            ..Default::default()
        },
        ..Default::default()
    })
    .unwrap();
    let rep_b = solve_power_vias(&mut bga_board, &PowerViaOptions::default()).unwrap();
    assert!(rep_b.ok, "BGA uVia POFV failed: {:?}", rep_b.unresolved);
    assert_eq!(rep_b.pofv_count, 1);
    assert_eq!(rep_b.stubs_added, 0);
    assert_eq!(bga_board.vias[0].diameter, um(200.0));
    fill_zones(&mut bga_board);
    let drc_b = check_board_drc(&bga_board);
    assert!(drc_b.passed, "DRC failed: {:?}", drc_b.violations);
    assert!(
        drc_b
            .violations
            .iter()
            .all(|v| v.kind != ViolationKind::ViaAtSmd),
        "unexpected ViaAtSmd on 200 um uVia in 230 um pad: {:?}",
        drc_b.violations
    );

    // Case C: interior 0.4 mm NSMD BGA ball (230 um pad, 30 um mask margin, 250/125 THT only, no radial escape) succeeds with Warning-only POFV.
    let mut interior_bga = BoardIr::from_spec(&BoardSpec {
        name: "pv_bga_interior_nsmd_warn".into(),
        size_nm: Some([mm(20.0), mm(16.0)]),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_plane("In1.Cu"),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints: footprints.clone(),
        placements: vec![Placement {
            refdes: "U1".into(),
            footprint: "BGA_230".into(),
            pos: Pt::new(mm(10.0), mm(8.0)),
            side: Side::Top,
            locked: true,
            pin_nets: BTreeMap::from([
                ("A1".into(), "SIG_1".into()),
                ("A2".into(), "SIG_2".into()),
                ("A3".into(), "SIG_3".into()),
                ("B1".into(), "SIG_4".into()),
                ("B2".into(), "GND".into()),
                ("B3".into(), "SIG_5".into()),
                ("C1".into(), "SIG_6".into()),
                ("C2".into(), "SIG_7".into()),
                ("C3".into(), "SIG_8".into()),
            ]),
            ..Default::default()
        }],
        pours: vec![PourSpec {
            name: "GND_IN1".into(),
            net: "GND".into(),
            layer: "In1.Cu".into(),
            outline: rect_pts(0.0, 0.0, 20.0, 16.0),
            min_width_nm: um(100.0),
            ..Default::default()
        }],
        rules: DesignRules {
            via_at_smd: true,
            via_dia_nm: um(250.0),
            via_drill_nm: um(125.0),
            min_annular_ring_nm: um(50.0),
            clearance_nm: um(90.0),
            ..Default::default()
        },
        ..Default::default()
    })
    .unwrap();
    let rep_c = solve_power_vias(&mut interior_bga, &PowerViaOptions::default()).unwrap();
    assert!(
        rep_c.ok,
        "interior NSMD BGA ball failed: {:?}",
        rep_c.unresolved
    );
    assert_eq!(rep_c.pofv_count, 1);
    fill_zones(&mut interior_bga);
    let drc_c = check_board_drc(&interior_bga);
    assert!(drc_c.passed, "DRC failed: {:?}", drc_c.violations);
    assert!(
        drc_c.warning_count >= 1,
        "expected Warning-only ViaAtSmd on 250/125 NSMD POFV: {:?}",
        drc_c.violations
    );

    // Case D: 2.5 mm circular thermal pad (0 corner drill breakouts) and 1.9 mm circular NSMD thermal pad (0 mask breaches).
    let make_circ_thermal = |dia_mm: f64, mask_margin: Option<i64>| FootprintSpec::Custom {
        pads: vec![PadDef {
            name: "1".into(),
            kind: PadKind::Smd,
            shape: PadShape::Circle {
                diameter: mm(dia_mm),
            },
            pos: Pt::new(0, 0),
            rot_deg: 0.0,
            drill_nm: None,
            drill_size_nm: None,
            layers: vec!["F.Cu".into(), "F.Mask".into()],
            mask_margin_nm: mask_margin,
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
    let mut fps_d = footprints;
    fps_d.insert("TH_25".into(), make_circ_thermal(2.5, Some(0)));
    fps_d.insert("TH_19_NSMD".into(), make_circ_thermal(1.9, Some(50_000)));
    for (fp_name, expect_zero_warnings) in [("TH_25", true), ("TH_19_NSMD", true)] {
        let mut th_board = BoardIr::from_spec(&BoardSpec {
            name: format!("circ_thermal_{fp_name}"),
            size_nm: Some([mm(20.0), mm(16.0)]),
            layers: vec![
                layer_sig("F.Cu", Some(Side::Top)),
                layer_plane("In1.Cu"),
                layer_sig("B.Cu", Some(Side::Bottom)),
            ],
            footprints: fps_d.clone(),
            placements: vec![Placement {
                refdes: "U1".into(),
                footprint: fp_name.into(),
                pos: Pt::new(mm(10.0), mm(8.0)),
                side: Side::Top,
                locked: true,
                pin_nets: BTreeMap::from([("1".into(), "GND".into())]),
                ..Default::default()
            }],
            pours: vec![PourSpec {
                name: "GND_IN1".into(),
                net: "GND".into(),
                layer: "In1.Cu".into(),
                outline: rect_pts(0.0, 0.0, 20.0, 16.0),
                min_width_nm: um(150.0),
                ..Default::default()
            }],
            rules: DesignRules {
                via_at_smd: true,
                via_dia_nm: um(300.0),
                via_drill_nm: um(150.0),
                min_annular_ring_nm: um(75.0),
                clearance_nm: um(100.0),
                ..Default::default()
            },
            ..Default::default()
        })
        .unwrap();
        let rep_th = solve_power_vias(&mut th_board, &PowerViaOptions::default()).unwrap();
        assert!(
            rep_th.ok,
            "{fp_name} thermal failed: {:?}",
            rep_th.unresolved
        );
        assert!(rep_th.thermal_vias_added >= 1);
        fill_zones(&mut th_board);
        let drc_th = check_board_drc(&th_board);
        assert!(
            drc_th.passed,
            "{fp_name} DRC failed: {:?}",
            drc_th.violations
        );
        if expect_zero_warnings {
            assert!(
                drc_th
                    .violations
                    .iter()
                    .all(|v| v.kind != ViolationKind::ViaAtSmd),
                "{fp_name} unexpected ViaAtSmd: {:?}",
                drc_th.violations
            );
        }
    }
}

fn issue90_tht_fp(layers: &[&str]) -> FootprintSpec {
    FootprintSpec::Custom {
        pads: vec![PadDef {
            name: "1".into(),
            kind: PadKind::Tht,
            shape: PadShape::Circle {
                diameter: um(800.0),
            },
            pos: Pt::new(0, 0),
            rot_deg: 0.0,
            drill_nm: Some(um(400.0)),
            drill_size_nm: None,
            layers: layers.iter().map(|s| (*s).into()).collect(),
            mask_margin_nm: None,
            paste_margin_nm: None,
        }],
        courtyard: rect_pts(-0.5, -0.5, 0.5, 0.5),
        graphics: vec![],
        keepouts: vec![],
        models: vec![],
        pin_types: Default::default(),
        pin_names: BTreeMap::new(),
        height_nm: None,
        cpl_offset_nm: None,
        via_at_smd: None,
    }
}

fn issue90_base_spec(name: &str, pours: Vec<PourSpec>) -> BoardSpec {
    let footprints = BTreeMap::from([
        ("PAD".into(), gnd_pad_fp()),
        ("THT_PAD".into(), issue90_tht_fp(&["*.Cu"])),
        ("THT_OUTER".into(), issue90_tht_fp(&["F.Cu", "B.Cu"])),
    ]);
    BoardSpec {
        name: name.into(),
        size_nm: Some([mm(24.0), mm(20.0)]),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_sig("In1.Cu", None),
            layer_sig("In2.Cu", None),
            layer_plane("In3.Cu"),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints,
        pours,
        rules: DesignRules {
            via_at_smd: true,
            via_dia_nm: um(300.0),
            via_drill_nm: um(150.0),
            min_annular_ring_nm: um(75.0),
            clearance_nm: um(100.0),
            hole_clearance_nm: Some(um(100.0)),
            hole_to_hole_nm: um(200.0),
            track_width_nm: um(200.0),
            ..Default::default()
        },
        ..Default::default()
    }
}

fn issue90_pour(name: &str, net: &str, layer: &str, bounds: (f64, f64, f64, f64)) -> PourSpec {
    PourSpec {
        name: name.into(),
        net: net.into(),
        layer: layer.into(),
        outline: rect_pts(bounds.0, bounds.1, bounds.2, bounds.3),
        min_width_nm: um(150.0),
        ..Default::default()
    }
}

fn issue90_pad(refdes: &str, footprint: &str, side: Side, pos: (f64, f64), net: &str) -> Placement {
    Placement {
        refdes: refdes.into(),
        footprint: footprint.into(),
        pos: Pt::new(mm(pos.0), mm(pos.1)),
        side,
        locked: true,
        pin_nets: BTreeMap::from([("1".into(), net.into())]),
        ..Default::default()
    }
}

fn issue90_via(net: &str, x: f64, y: f64, from: &str, to: &str, locked: bool) -> Via {
    Via {
        net: net.into(),
        pos: Pt::new(mm(x), mm(y)),
        diameter: um(300.0),
        drill: um(150.0),
        layers: (from.into(), to.into()),
        locked,
        tented: true,
    }
}

fn issue90_track(net: &str, layer: &str, a: (f64, f64), b: (f64, f64), locked: bool) -> Track {
    Track {
        net: net.into(),
        layer: layer.into(),
        a: Pt::new(mm(a.0), mm(a.1)),
        b: Pt::new(mm(b.0), mm(b.1)),
        width: um(200.0),
        locked,
    }
}

fn assert_issue90_clean(spec: &BoardSpec, expected_vias: usize, label: &str) {
    let mut board = BoardIr::from_spec(spec).unwrap();
    let rep = solve_power_vias(&mut board, &PowerViaOptions::default()).unwrap();
    assert!(rep.ok, "{label}: unresolved {:?}", rep.unresolved);
    assert!(rep.unresolved.is_empty(), "{label}: {:?}", rep.unresolved);
    assert_eq!(rep.plane_vias_added, expected_vias, "{label}: {rep:?}");
    fill_zones(&mut board);
    let drc = check_board_drc(&board);
    assert!(drc.passed, "{label}: DRC failed {:?}", drc.violations);
}

#[test]
fn issue90_kelvin_sense_fcu_pad_follows_locked_via_and_bcu_track_to_in3_pour() {
    let mut spec = issue90_base_spec(
        "issue90_kelvin_bcu_chain",
        vec![issue90_pour(
            "VDD_IN3",
            "VDD",
            "In3.Cu",
            (12.0, 0.0, 24.0, 20.0),
        )],
    );
    spec.placements = vec![
        locked_pad("U1", 4.0, 10.0, "VDD"),
        locked_pad("U2", 4.0, 14.0, "VDD"),
        issue90_pad("C1", "PAD", Side::Bottom, (8.0, 10.0), "VDD"),
    ];
    spec.vias = vec![
        issue90_via("VDD", 4.0, 10.0, "F.Cu", "B.Cu", true),
        issue90_via("VDD", 16.0, 10.0, "F.Cu", "B.Cu", true),
        issue90_via("VDD", 4.0, 14.0, "F.Cu", "B.Cu", true),
        issue90_via("VDD", 16.0, 14.0, "F.Cu", "B.Cu", true),
    ];
    spec.tracks = vec![
        issue90_track("VDD", "B.Cu", (4.0, 10.0), (8.0, 10.0), true),
        issue90_track("VDD", "B.Cu", (8.0, 10.0), (16.0, 10.0), true),
        issue90_track("VDD", "B.Cu", (4.0, 14.0), (16.0, 14.0), true),
    ];

    assert_issue90_clean(&spec, 0, "kelvin_bcu_chain");

    let build_cfg = boardc::pipeline::BuildOptions {
        use_cache: false,
        emit_outputs: false,
        ..Default::default()
    };
    let build_rep =
        boardc::pipeline::compile_board(BoardIr::from_spec(&spec).unwrap(), &build_cfg).unwrap();
    assert!(build_rep.ok, "expected BuildReport.ok=true: {build_rep:?}");
    assert!(build_rep.power_via.ok);
    assert!(build_rep.power_via.unresolved.is_empty());
    assert_eq!(build_rep.power_via.plane_vias_added, 0);
}

#[test]
fn issue90_multilayer_chain_reaches_bcu_pour_and_tht_pad() {
    // Part A: F.Cu pad -> locked POFV via outside B.Cu pour -> locked B.Cu track -> B.Cu pour.
    let mut bcu_pour_spec = issue90_base_spec(
        "issue90_bcu_pour",
        vec![issue90_pour(
            "GND_B",
            "GND",
            "B.Cu",
            (12.0, 0.0, 24.0, 20.0),
        )],
    );
    bcu_pour_spec.placements = vec![locked_pad("P1", 4.0, 10.0, "GND")];
    bcu_pour_spec.vias = vec![issue90_via("GND", 4.0, 10.0, "F.Cu", "B.Cu", true)];
    bcu_pour_spec.tracks = vec![issue90_track(
        "GND",
        "B.Cu",
        (4.0, 10.0),
        (14.0, 10.0),
        true,
    )];
    assert_issue90_clean(&bcu_pour_spec, 0, "bcu_pour");

    // Part B: chains reaching In3.Cu via full-stack THT, outer-only THT barrel, and THT layer bridge.
    let mut tht_spec = issue90_base_spec(
        "issue90_tht_chain",
        vec![issue90_pour(
            "VDD_IN3",
            "VDD",
            "In3.Cu",
            (12.0, 0.0, 24.0, 20.0),
        )],
    );
    tht_spec.placements = vec![
        locked_pad("P1", 4.0, 8.0, "VDD"),
        issue90_pad("J1", "THT_PAD", Side::Top, (16.0, 8.0), "VDD"),
        locked_pad("P2", 4.0, 14.0, "VDD"),
        issue90_pad("J2", "THT_PAD", Side::Top, (8.0, 14.0), "VDD"),
        locked_pad("P3", 4.0, 4.0, "VDD"),
        issue90_pad("J3", "THT_OUTER", Side::Top, (16.0, 4.0), "VDD"),
    ];
    tht_spec.vias = vec![
        issue90_via("VDD", 4.0, 8.0, "F.Cu", "B.Cu", true),
        issue90_via("VDD", 16.0, 14.0, "F.Cu", "B.Cu", true),
        issue90_via("VDD", 4.0, 4.0, "F.Cu", "B.Cu", true),
    ];
    tht_spec.tracks = vec![
        issue90_track("VDD", "B.Cu", (4.0, 8.0), (16.0, 8.0), true),
        issue90_track("VDD", "F.Cu", (4.0, 14.0), (8.0, 14.0), true),
        issue90_track("VDD", "B.Cu", (8.0, 14.0), (16.0, 14.0), true),
        issue90_track("VDD", "B.Cu", (4.0, 4.0), (16.0, 4.0), true),
    ];
    assert_issue90_clean(&tht_spec, 0, "tht_chain");

    // Part C: floating B.Cu/F.Cu pours must not fake inner plane or inner signal pour reachability, unless stitched by via or THT barrel.
    for in3_kind in [LayerKind::Plane, LayerKind::Signal] {
        for stitch_mode in ["none", "via", "tht"] {
            let mut bcu_pour = issue90_pour("VDD_B", "VDD", "B.Cu", (8.0, 4.0, 20.0, 16.0));
            bcu_pour.remove_islands = false;
            let mut fcu_pour = issue90_pour("VDD_F", "VDD", "F.Cu", (7.0, 4.0, 11.0, 16.0));
            fcu_pour.remove_islands = false;
            let mut mixed_spec = issue90_base_spec(
                "issue90_mixed_bcu_pour",
                vec![
                    issue90_pour("VDD_IN3", "VDD", "In3.Cu", (12.0, 0.0, 24.0, 20.0)),
                    bcu_pour,
                    fcu_pour,
                ],
            );
            mixed_spec.layers[3].kind = in3_kind;
            mixed_spec.placements = vec![
                locked_pad("P1", 4.0, 10.0, "VDD"),
                locked_pad("P_REF", 22.0, 10.0, "VDD"),
            ];
            mixed_spec.vias = vec![
                issue90_via("VDD", 4.0, 10.0, "F.Cu", "B.Cu", true),
                issue90_via("VDD", 9.5, 10.0, "F.Cu", "B.Cu", true),
                issue90_via("VDD", 22.0, 10.0, "F.Cu", "B.Cu", true),
            ];
            match stitch_mode {
                "via" => mixed_spec
                    .vias
                    .push(issue90_via("VDD", 16.0, 10.0, "F.Cu", "B.Cu", true)),
                "tht" => mixed_spec.placements.push(issue90_pad(
                    "J1",
                    "THT_OUTER",
                    Side::Top,
                    (16.0, 10.0),
                    "VDD",
                )),
                _ => {}
            }
            mixed_spec.tracks = vec![issue90_track("VDD", "B.Cu", (4.0, 10.0), (9.5, 10.0), true)];
            if stitch_mode != "none" {
                assert_issue90_clean(
                    &mixed_spec,
                    0,
                    &format!("in3={in3_kind:?} stitch={stitch_mode}"),
                );
            } else {
                let mut mixed_board = BoardIr::from_spec(&mixed_spec).unwrap();
                let rep = solve_power_vias(&mut mixed_board, &PowerViaOptions::default()).unwrap();
                assert!(!rep.ok, "in3={in3_kind:?} stitch=none: {rep:?}");
                assert_eq!(rep.unresolved.len(), 1, "{rep:?}");
            }
        }
    }

    // Part D: F.Cu signal pour -> locked via inside it -> locked B.Cu track -> locked via in In3.Cu.
    let mut fcu_bridge = issue90_base_spec(
        "issue90_fcu_pour_bridge",
        vec![
            issue90_pour("VDD_IN3", "VDD", "In3.Cu", (12.0, 0.0, 24.0, 20.0)),
            issue90_pour("VDD_F", "VDD", "F.Cu", (2.0, 4.0, 10.0, 16.0)),
        ],
    );
    fcu_bridge.placements = vec![locked_pad("P1", 4.0, 10.0, "VDD")];
    fcu_bridge.vias = vec![
        issue90_via("VDD", 8.0, 10.0, "F.Cu", "B.Cu", true),
        issue90_via("VDD", 16.0, 10.0, "F.Cu", "B.Cu", true),
    ];
    fcu_bridge.tracks = vec![issue90_track(
        "VDD",
        "B.Cu",
        (8.0, 10.0),
        (16.0, 10.0),
        true,
    )];
    assert_issue90_clean(&fcu_bridge, 0, "fcu_pour_bridge");
}

#[test]
fn issue90_blind_via_span_unlocked_track_and_other_net_do_not_bridge() {
    let cases: &[(&str, Vec<Via>, Vec<Track>, bool)] = &[
        (
            "blind_miss_bcu",
            vec![
                issue90_via("VDD", 4.0, 10.0, "F.Cu", "In1.Cu", true),
                issue90_via("VDD", 16.0, 10.0, "F.Cu", "B.Cu", true),
            ],
            vec![issue90_track(
                "VDD",
                "B.Cu",
                (4.0, 10.0),
                (16.0, 10.0),
                true,
            )],
            false,
        ),
        (
            "blind_in1_buried_in1_in3",
            vec![
                issue90_via("VDD", 4.0, 10.0, "F.Cu", "In1.Cu", true),
                issue90_via("VDD", 16.0, 10.0, "In1.Cu", "In3.Cu", true),
            ],
            vec![issue90_track(
                "VDD",
                "In1.Cu",
                (4.0, 10.0),
                (16.0, 10.0),
                true,
            )],
            true,
        ),
        (
            "blind_in1_buried_in2_bcu",
            vec![
                issue90_via("VDD", 4.0, 10.0, "F.Cu", "In1.Cu", true),
                issue90_via("VDD", 16.0, 10.0, "In2.Cu", "B.Cu", true),
            ],
            vec![issue90_track(
                "VDD",
                "In1.Cu",
                (4.0, 10.0),
                (16.0, 10.0),
                true,
            )],
            false,
        ),
        (
            "unlocked_track",
            vec![
                issue90_via("VDD", 4.0, 10.0, "F.Cu", "B.Cu", true),
                issue90_via("VDD", 16.0, 10.0, "F.Cu", "B.Cu", true),
            ],
            vec![issue90_track(
                "VDD",
                "B.Cu",
                (4.0, 10.0),
                (16.0, 10.0),
                false,
            )],
            false,
        ),
        (
            "diff_net_track",
            vec![
                issue90_via("VDD", 4.0, 10.0, "F.Cu", "B.Cu", true),
                issue90_via("VDD", 16.0, 10.0, "F.Cu", "B.Cu", true),
            ],
            vec![issue90_track(
                "GND",
                "B.Cu",
                (4.0, 10.0),
                (16.0, 10.0),
                true,
            )],
            false,
        ),
        (
            "unlocked_start_via",
            vec![
                issue90_via("VDD", 4.0, 10.0, "F.Cu", "B.Cu", false),
                issue90_via("VDD", 16.0, 10.0, "F.Cu", "B.Cu", true),
            ],
            vec![issue90_track(
                "VDD",
                "B.Cu",
                (4.0, 10.0),
                (16.0, 10.0),
                true,
            )],
            false,
        ),
        (
            "unlocked_end_via",
            vec![
                issue90_via("VDD", 4.0, 10.0, "F.Cu", "B.Cu", true),
                issue90_via("VDD", 16.0, 10.0, "F.Cu", "B.Cu", false),
            ],
            vec![issue90_track(
                "VDD",
                "B.Cu",
                (4.0, 10.0),
                (16.0, 10.0),
                true,
            )],
            false,
        ),
        (
            "stacked_overlapping_blind_buried",
            vec![
                issue90_via("VDD", 16.0, 10.0, "F.Cu", "In1.Cu", true),
                issue90_via("VDD", 16.0, 10.0, "In1.Cu", "In3.Cu", true),
            ],
            vec![issue90_track(
                "VDD",
                "F.Cu",
                (4.0, 10.0),
                (16.0, 10.0),
                true,
            )],
            true,
        ),
        (
            "stacked_non_overlapping_blind_buried",
            vec![
                issue90_via("VDD", 16.0, 10.0, "F.Cu", "In1.Cu", true),
                issue90_via("VDD", 16.0, 10.0, "In2.Cu", "B.Cu", true),
            ],
            vec![issue90_track(
                "VDD",
                "F.Cu",
                (4.0, 10.0),
                (16.0, 10.0),
                true,
            )],
            false,
        ),
    ];

    for (name, vias, tracks, expect_ok) in cases {
        let mut spec = issue90_base_spec(
            name,
            vec![issue90_pour(
                "VDD_IN3",
                "VDD",
                "In3.Cu",
                (12.0, 0.0, 24.0, 20.0),
            )],
        );
        spec.placements = vec![locked_pad("P1", 4.0, 10.0, "VDD")];
        spec.vias = vias.clone();
        spec.tracks = tracks.clone();
        let mut board = BoardIr::from_spec(&spec).unwrap();
        let rep = solve_power_vias(&mut board, &PowerViaOptions::default()).unwrap();
        assert_eq!(rep.ok, *expect_ok, "{name}: {rep:?}");
        if *expect_ok {
            assert_eq!(rep.plane_vias_added, 0, "{name}: {rep:?}");
        } else {
            assert_eq!(rep.unresolved.len(), 1, "{name}: {rep:?}");
        }
    }
}

#[test]
fn issue90_locked_pours_and_phase4_cross_layer_resolution() {
    // Part A: unlocked SIG track pinching a B.Cu pour edge must not break locked cross-layer track resolution.
    for sig_locked in [true, false] {
        let mut bcu_pour = issue90_pour("VDD_B", "VDD", "B.Cu", (12.0, 0.0, 24.0, 20.0));
        bcu_pour.min_width_nm = um(250.0);
        let mut spec = issue90_base_spec("issue90_locked_pour", vec![bcu_pour]);
        spec.placements = vec![locked_pad("P1", 4.0, 10.0, "VDD")];
        spec.vias = vec![issue90_via("VDD", 4.0, 10.0, "F.Cu", "B.Cu", true)];
        spec.tracks = vec![
            issue90_track("VDD", "B.Cu", (4.0, 10.0), (12.1, 10.0), true),
            issue90_track("SIG", "B.Cu", (12.4, 1.0), (12.4, 19.0), sig_locked),
        ];
        let mut board = BoardIr::from_spec(&spec).unwrap();
        let rep = solve_power_vias(&mut board, &PowerViaOptions::default()).unwrap();
        assert_eq!(rep.ok, !sig_locked, "sig_locked={sig_locked}: {rep:?}");
        if sig_locked {
            assert_eq!(rep.unresolved.len(), 1, "{rep:?}");
        } else {
            assert_eq!(rep.plane_vias_added, 0, "{rep:?}");
        }
    }

    // Part B: blocked F.Cu pad re-resolves in Phase 4 once Phase 2 drops a via for its B.Cu peer inside In3.Cu.
    let mut p4_spec = issue90_base_spec(
        "issue90_phase4_cross_layer",
        vec![issue90_pour(
            "VDD_IN3",
            "VDD",
            "In3.Cu",
            (12.0, 0.0, 24.0, 20.0),
        )],
    );
    p4_spec.placements = vec![
        locked_pad("A_BLOCKED", 4.0, 10.0, "VDD"),
        issue90_pad("Z_OPEN", "PAD", Side::Bottom, (16.0, 10.0), "VDD"),
    ];
    p4_spec.vias = vec![issue90_via("VDD", 4.0, 10.0, "F.Cu", "B.Cu", true)];
    p4_spec.tracks = vec![issue90_track(
        "VDD",
        "B.Cu",
        (4.0, 10.0),
        (16.0, 10.0),
        true,
    )];
    assert_issue90_clean(&p4_spec, 1, "phase4_cross_layer");
}

#[test]
fn issue97_power_vias_honor_per_footprint_via_at_smd_and_mask_dam() {
    let smd_fp = |w_um: f64, h_um: f64, via_at_smd: Option<bool>| FootprintSpec::Custom {
        pads: vec![PadDef {
            name: "1".into(),
            kind: PadKind::Smd,
            shape: PadShape::Rect {
                width: um(w_um),
                height: um(h_um),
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
        via_at_smd,
        pin_types: Default::default(),
        pin_names: BTreeMap::new(),
    };
    let make_board = |rules_vas: bool, bga_vas: Option<bool>, sot_pl_vas: Option<bool>| {
        let mut pl_sot = Placement {
            refdes: "U_SOT".into(),
            footprint: "SOT".into(),
            pos: Pt::new(mm(14.0), mm(8.0)),
            side: Side::Top,
            locked: true,
            pin_nets: BTreeMap::from([("1".into(), "GND".into())]),
            ..Default::default()
        };
        pl_sot.via_at_smd = sot_pl_vas;
        BoardIr::from_spec(&BoardSpec {
            name: "issue97_power_via_scoped".into(),
            size_nm: Some([mm(24.0), mm(16.0)]),
            layers: vec![
                layer_sig("F.Cu", Some(Side::Top)),
                layer_plane("In1.Cu"),
                layer_sig("B.Cu", Some(Side::Bottom)),
            ],
            footprints: BTreeMap::from([
                ("BGA".into(), smd_fp(400.0, 400.0, bga_vas)),
                ("SOT".into(), smd_fp(600.0, 1000.0, None)),
            ]),
            placements: vec![
                Placement {
                    refdes: "U_BGA".into(),
                    footprint: "BGA".into(),
                    pos: Pt::new(mm(6.0), mm(8.0)),
                    side: Side::Top,
                    locked: true,
                    pin_nets: BTreeMap::from([("1".into(), "GND".into())]),
                    ..Default::default()
                },
                pl_sot,
            ],
            pours: vec![PourSpec {
                name: "GND_IN1".into(),
                net: "GND".into(),
                layer: "In1.Cu".into(),
                outline: rect_pts(0.0, 0.0, 24.0, 16.0),
                min_width_nm: um(100.0),
                ..Default::default()
            }],
            rules: DesignRules {
                via_at_smd: rules_vas,
                via_dia_nm: um(250.0),
                via_drill_nm: um(150.0),
                min_annular_ring_nm: um(50.0),
                clearance_nm: um(90.0),
                mask_expansion_nm: um(25.0),
                min_mask_bridge_nm: Some(um(120.0)),
                ..Default::default()
            },
            ..Default::default()
        })
        .unwrap()
    };

    for (label, rules_vas, bga_vas, sot_vas) in [
        ("opt-in", false, Some(true), None),
        ("opt-out", true, None, Some(false)),
    ] {
        let mut board = make_board(rules_vas, bga_vas, sot_vas);
        let rep = solve_power_vias(&mut board, &PowerViaOptions::default()).unwrap();
        assert!(rep.ok, "{label}: {:?}", rep.unresolved);
        assert_eq!(rep.pofv_count, 1, "{label}");
        assert_eq!(rep.stubs_added, 1, "{label}");
        assert!(
            rep.drops
                .iter()
                .any(|d| d.pad_label == "U_BGA.1" && d.is_pofv),
            "{label}"
        );
        assert!(
            rep.drops
                .iter()
                .any(|d| d.pad_label == "U_SOT.1" && !d.is_pofv),
            "{label}"
        );
        fill_zones(&mut board);
        let drc = check_board_drc(&board);
        assert!(
            drc.passed
                && drc
                    .violations
                    .iter()
                    .all(|v| v.kind != ViolationKind::ViaAtSmd),
            "{label} power vias failed DRC: {:?}",
            drc.violations
        );
    }
}

#[test]
fn issue97_elongated_pad_power_via_escapes_long_axis_with_large_mask_bridge() {
    let pad_fp = |w_um: f64, h_um: f64| FootprintSpec::Custom {
        pads: vec![PadDef {
            name: "1".into(),
            kind: PadKind::Smd,
            shape: PadShape::Rect {
                width: um(w_um),
                height: um(h_um),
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
        pin_types: Default::default(),
        pin_names: BTreeMap::new(),
    };
    let mut board = BoardIr::from_spec(&BoardSpec {
        name: "elongated_pad_large_bridge".into(),
        size_nm: Some([mm(20.0), mm(20.0)]),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_plane("In1.Cu"),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints: BTreeMap::from([("QFN_LEAD".into(), pad_fp(300.0, 1400.0))]),
        placements: vec![
            Placement {
                refdes: "U_PWR".into(),
                footprint: "QFN_LEAD".into(),
                pos: Pt::new(mm(10.0), mm(10.0)),
                side: Side::Top,
                locked: true,
                pin_nets: BTreeMap::from([("1".into(), "GND".into())]),
                ..Default::default()
            },
            Placement {
                refdes: "U_BLK_L".into(),
                footprint: "QFN_LEAD".into(),
                pos: Pt::new(mm(9.0), mm(10.0)),
                side: Side::Top,
                locked: true,
                pin_nets: BTreeMap::from([("1".into(), "SIG_L".into())]),
                ..Default::default()
            },
            Placement {
                refdes: "U_BLK_R".into(),
                footprint: "QFN_LEAD".into(),
                pos: Pt::new(mm(11.0), mm(10.0)),
                side: Side::Top,
                locked: true,
                pin_nets: BTreeMap::from([("1".into(), "SIG_R".into())]),
                ..Default::default()
            },
        ],
        keepouts: vec![
            // Block -X/+X short-axis escape channels so the via must clear the 450 um mask dam along the Y long axis.
            Keepout {
                kind: KeepoutKind::Via,
                layers: vec!["F.Cu".into()],
                poly: rect_pts(6.0, 8.5, 9.8, 11.5),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Via,
                layers: vec!["F.Cu".into()],
                poly: rect_pts(10.2, 8.5, 14.0, 11.5),
                max_height_nm: None,
            },
        ],
        pours: vec![PourSpec {
            name: "GND_IN1".into(),
            net: "GND".into(),
            layer: "In1.Cu".into(),
            outline: rect_pts(0.0, 0.0, 20.0, 20.0),
            min_width_nm: um(100.0),
            ..Default::default()
        }],
        rules: DesignRules {
            via_at_smd: false,
            via_dia_nm: um(250.0),
            via_drill_nm: um(150.0),
            min_annular_ring_nm: um(50.0),
            clearance_nm: um(90.0),
            mask_expansion_nm: um(25.0),
            min_mask_bridge_nm: Some(um(450.0)),
            ..Default::default()
        },
        ..Default::default()
    })
    .unwrap();

    let rep = solve_power_vias(
        &mut board,
        &PowerViaOptions {
            max_stub_len_nm: um(800.0),
            ..Default::default()
        },
    )
    .unwrap();
    assert!(rep.ok, "elongated pad unresolved: {:?}", rep.unresolved);
    assert_eq!(rep.stubs_added, 1);
    assert!(
        rep.drops
            .iter()
            .any(|d| d.pad_label == "U_PWR.1" && !d.is_pofv)
    );
    fill_zones(&mut board);
    let drc = check_board_drc(&board);
    assert!(
        drc.passed
            && drc
                .violations
                .iter()
                .all(|v| v.kind != ViolationKind::ViaAtSmd),
        "elongated pad power via failed DRC: {:?}",
        drc.violations
    );
}
