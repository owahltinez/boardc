use std::collections::{BTreeMap, HashSet};
use std::process::Command;
use std::time::Instant;

use boardc::drc::{ViolationKind, check_board_drc};
use boardc::ir::{
    BoardIr, BoardSpec, CapProximityRule, Constraints, DesignRules, DiffPairRule, FilledPour,
    FootprintSpec, Keepout, KeepoutKind, LayerDef, LayerKind, MatchGroupRule, MaxLengthRule,
    NetClass, NetDef, PadDef, PadKind, PadShape, Placement, PourPoly, PourSpec, Pt, Side, Track,
    Via, ViaSpanSpec, mm, um,
};
use boardc::preflight::{PreflightSummary, run_preflight};
use boardc::route::{RouteOptions, RouteSummary, route_board_ir, to_viahop_board};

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

fn custom_fp(pads: Vec<PadDef>) -> FootprintSpec {
    FootprintSpec::Custom {
        pads,
        courtyard: Vec::new(),
        graphics: Vec::new(),
        keepouts: Vec::new(),
        models: Vec::new(),
        pin_types: Default::default(),
        pin_names: BTreeMap::new(),
        height_nm: None,
        cpl_offset_nm: None,
        via_at_smd: None,
    }
}

fn term_fp(dia_nm: i64, layers: &[&str]) -> FootprintSpec {
    custom_fp(vec![PadDef {
        name: "1".into(),
        kind: PadKind::Smd,
        shape: PadShape::Circle { diameter: dia_nm },
        pos: Pt::new(0, 0),
        rot_deg: 0.0,
        drill_nm: None,
        drill_size_nm: None,
        layers: layers.iter().map(|&s| s.into()).collect(),
        mask_margin_nm: None,
        paste_margin_nm: None,
    }])
}

fn place_1pin(refdes: &str, fp: &str, pos_mm: (f64, f64), side: Side, net: &str) -> Placement {
    let mut pin_nets = BTreeMap::new();
    if !net.is_empty() {
        pin_nets.insert("1".into(), net.into());
    }
    Placement {
        refdes: refdes.into(),
        footprint: fp.into(),
        pos: Pt::new(mm(pos_mm.0), mm(pos_mm.1)),
        side,
        locked: true,
        pin_nets,
        ..Default::default()
    }
}

fn place_2pin(
    refdes: &str,
    fp: &str,
    pos_mm: (f64, f64),
    rot_deg: f64,
    side: Side,
    n1: &str,
    n2: &str,
) -> Placement {
    let mut pin_nets = BTreeMap::new();
    if !n1.is_empty() {
        pin_nets.insert("1".into(), n1.into());
    }
    if !n2.is_empty() {
        pin_nets.insert("2".into(), n2.into());
    }
    Placement {
        refdes: refdes.into(),
        footprint: fp.into(),
        value: String::new(),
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

fn build_2layer_board() -> BoardIr {
    let mut footprints = BTreeMap::new();
    footprints.insert(
        "R_0603".into(),
        FootprintSpec::Chip2Pin {
            package: "0603".into(),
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
            pitch_nm: mm(0.8),
            body_nm: mm(4.0),
            ep_nm: 0,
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
    u1_nets.insert("1".into(), "SIG_A".into());
    u1_nets.insert("2".into(), "SIG_B".into());
    u1_nets.insert("5".into(), "SIG_C".into());
    u1_nets.insert("9".into(), "VCC".into());

    let spec = BoardSpec {
        name: "two_layer_route".into(),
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
                locked: false,
                pin_nets: u1_nets,
                mpn: None,
                lcsc: None,
                dnp: false,
                exclude_from_bom: false,
                exclude_from_pos: false,
                cpl_rotation_offset_deg: 0.0,
                ..Default::default()
            },
            place_2pin("R1", "R_0603", (23.0, 14.0), 0.0, Side::Top, "SIG_A", "VCC"),
            place_2pin(
                "R2",
                "R_0603",
                (23.0, 6.0),
                0.0,
                Side::Top,
                "SIG_B",
                "SIG_C",
            ),
            place_2pin("R3", "R_0603", (7.0, 10.0), 90.0, Side::Top, "SIG_C", "VCC"),
        ],
        keepouts: Vec::new(),
        pours: Vec::new(),
        tracks: Vec::new(),
        vias: Vec::new(),
        net_classes: BTreeMap::new(),
        nets: BTreeMap::new(),
        rules: DesignRules::default(),
        constraints: Constraints::default(),
        graphics: Vec::new(),
        stackup: Default::default(),
        ..Default::default()
    };
    BoardIr::from_spec(&spec).unwrap()
}

#[test]
fn route_2layer_board_ir_clean_drc() {
    let mut board = build_2layer_board();
    let summary = route_board_ir(&mut board, &RouteOptions::default()).unwrap();
    assert_eq!(summary.unconnected_pairs, 0);
    assert_eq!(summary.drc_violations, 0);
    assert_eq!(summary.routed_nets, summary.routable_nets);
    assert!(!board.tracks.is_empty());

    let drc = check_board_drc(&board);
    assert!(drc.passed, "expected clean DRC, got {:?}", drc.violations);
    assert_eq!(
        drc.warning_count, 0,
        "routed 2-layer board must have no dangling tracks/vias: {:?}",
        drc.violations
    );
}

#[test]
fn route_4layer_board_ir_with_inner_planes_clean_drc() {
    let mut footprints = BTreeMap::new();
    footprints.insert(
        "R_0603".into(),
        FootprintSpec::Chip2Pin {
            package: "0603".into(),
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    let mut nets = BTreeMap::new();
    for (name, ignore) in [("GND", true), ("VCC", true)] {
        nets.insert(
            name.into(),
            NetDef {
                name: name.into(),
                ignore_route: ignore,
                ..Default::default()
            },
        );
    }

    let spec = BoardSpec {
        name: "four_layer_route".into(),
        outline: Vec::new(),
        size_nm: Some([mm(30.0), mm(20.0)]),
        cutouts: Vec::new(),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_plane("In1.Cu"),
            layer_plane("In2.Cu"),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints,
        placements: vec![
            place_2pin("R1", "R_0603", (6.0, 12.0), 0.0, Side::Top, "SIG1", "SIG2"),
            place_2pin(
                "R2",
                "R_0603",
                (22.0, 8.0),
                0.0,
                Side::Bottom,
                "SIG1",
                "SIG3",
            ),
            place_2pin("R3", "R_0603", (22.0, 14.0), 0.0, Side::Top, "SIG2", "SIG3"),
        ],
        keepouts: Vec::new(),
        pours: vec![
            PourSpec {
                name: "GND_IN1".into(),
                net: "GND".into(),
                layer: "In1.Cu".into(),
                outline: rect_pts(0.5, 0.5, 29.5, 19.5),
                priority: 0,
                clearance_nm: None,
                min_width_nm: mm(0.2),
                min_neck_nm: None,
                thermal_relief: true,
                thermal_gap_nm: mm(0.25),
                thermal_spoke_nm: mm(0.3),
                remove_islands: true,
            },
            PourSpec {
                name: "VCC_IN2".into(),
                net: "VCC".into(),
                layer: "In2.Cu".into(),
                outline: rect_pts(0.5, 0.5, 29.5, 19.5),
                priority: 0,
                clearance_nm: None,
                min_width_nm: mm(0.2),
                min_neck_nm: None,
                thermal_relief: true,
                thermal_gap_nm: mm(0.25),
                thermal_spoke_nm: mm(0.3),
                remove_islands: true,
            },
        ],
        tracks: Vec::new(),
        vias: Vec::new(),
        net_classes: BTreeMap::new(),
        nets,
        rules: DesignRules::default(),
        constraints: Constraints::default(),
        graphics: Vec::new(),
        stackup: Default::default(),
        ..Default::default()
    };
    let mut board = BoardIr::from_spec(&spec).unwrap();
    let vboard = to_viahop_board(&board, &HashSet::new(), None).unwrap();
    assert_eq!(vboard.signal_layers, vec![0, 3]);
    assert_eq!(vboard.planes.len(), 2);

    let summary = route_board_ir(&mut board, &RouteOptions::default()).unwrap();
    assert_eq!(summary.unconnected_pairs, 0);
    assert_eq!(summary.drc_violations, 0);
    assert!(
        !board.vias.is_empty(),
        "top-to-bottom 4-layer signals must use vias"
    );

    let drc = check_board_drc(&board);
    assert!(
        drc.passed,
        "expected clean 4-layer DRC, got {:?}",
        drc.violations
    );
}

#[test]
fn reroute_nets_preserves_frozen_nets_and_locked_items() {
    let mut board = build_2layer_board();
    board.footprints.insert(
        "PAD_AUX".into(),
        term_fp(mm(0.6), &["F.Cu"]).resolve("PAD_AUX").unwrap(),
    );
    board.placements.push(place_1pin(
        "AUX1",
        "PAD_AUX",
        (2.0, 2.0),
        Side::Top,
        "LOCKED_AUX",
    ));
    board.placements.push(place_1pin(
        "AUX2",
        "PAD_AUX",
        (4.0, 2.0),
        Side::Top,
        "LOCKED_AUX",
    ));
    board.tracks.push(Track {
        net: "LOCKED_AUX".into(),
        layer: "F.Cu".into(),
        a: Pt::new(mm(2.0), mm(2.0)),
        b: Pt::new(mm(4.0), mm(2.0)),
        width: um(200.0),
        locked: true,
    });
    let summary = route_board_ir(&mut board, &RouteOptions::default()).unwrap();
    assert_eq!(summary.unconnected_pairs, 0);

    let frozen_a_tracks: Vec<_> = board
        .tracks
        .iter()
        .filter(|t| t.net == "SIG_A")
        .cloned()
        .collect();
    let frozen_a_vias: Vec<_> = board
        .vias
        .iter()
        .filter(|v| v.net == "SIG_A")
        .cloned()
        .collect();
    assert!(!frozen_a_tracks.is_empty());

    // Remove SIG_B tracks/vias and reroute only SIG_B via CLI `boardc route --reroute-nets`.
    board.tracks.retain(|t| t.net != "SIG_B");
    board.vias.retain(|v| v.net != "SIG_B");

    let tmp_dir = std::env::temp_dir().join("boardc_test_reroute_cli");
    std::fs::create_dir_all(&tmp_dir).unwrap();
    let in_path = tmp_dir.join("in.json");
    let out_path = tmp_dir.join("out.json");
    std::fs::write(&in_path, serde_json::to_string_pretty(&board).unwrap()).unwrap();

    let out = Command::new(env!("CARGO_BIN_EXE_boardc"))
        .args([
            "route",
            in_path.to_str().unwrap(),
            "-o",
            out_path.to_str().unwrap(),
            "--reroute-nets",
            "SIG_B",
            "--max-passes",
            "15",
            "--multi-start",
            "2",
            "--threads",
            "2",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "cli failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    let cli_summary: RouteSummary = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(cli_summary.unconnected_pairs, 0);

    let rerouted: BoardIr =
        serde_json::from_str(&std::fs::read_to_string(&out_path).unwrap()).unwrap();
    let after_a_tracks: Vec<_> = rerouted
        .tracks
        .iter()
        .filter(|t| t.net == "SIG_A")
        .cloned()
        .collect();
    let after_a_vias: Vec<_> = rerouted
        .vias
        .iter()
        .filter(|v| v.net == "SIG_A")
        .cloned()
        .collect();
    assert_eq!(frozen_a_tracks, after_a_tracks);
    assert_eq!(frozen_a_vias, after_a_vias);
    assert!(
        rerouted
            .tracks
            .iter()
            .any(|t| t.net == "LOCKED_AUX" && t.locked),
        "locked track must be preserved"
    );
    assert!(rerouted.tracks.iter().any(|t| t.net == "SIG_B"));
    let drc = check_board_drc(&rerouted);
    assert!(drc.passed, "rerouted DRC failed: {:?}", drc.violations);

    let _ = std::fs::remove_dir_all(&tmp_dir);
}

#[test]
fn length_constraints_propagate_to_viahop() {
    let mut footprints = BTreeMap::new();
    footprints.insert(
        "R_0603".into(),
        FootprintSpec::Chip2Pin {
            package: "0603".into(),
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    let mut net_classes = BTreeMap::new();
    net_classes.insert(
        "HS".into(),
        NetClass {
            name: "HS".into(),
            track_width_nm: mm(0.15),
            clearance_nm: mm(0.15),
            via_dia_nm: mm(0.45),
            via_drill_nm: mm(0.2),
            diff_pair_width_nm: None,
            diff_pair_gap_nm: None,
            via_layers: None,
            max_current_ma: None,
            max_temp_rise_c: None,
            voltage_v: None,
            min_voltage_v: None,
        },
    );
    let mut nets = BTreeMap::new();
    for n in ["CLK_A", "CLK_B"] {
        nets.insert(
            n.into(),
            NetDef {
                name: n.into(),
                class: "HS".into(),
                ..Default::default()
            },
        );
    }

    let make_board = |max_mm: f64, match_tol_mm: f64| -> BoardIr {
        let spec = BoardSpec {
            name: "len_test".into(),
            outline: Vec::new(),
            size_nm: Some([mm(35.0), mm(20.0)]),
            cutouts: Vec::new(),
            layers: vec![
                layer_sig("F.Cu", Some(Side::Top)),
                layer_sig("B.Cu", Some(Side::Bottom)),
            ],
            footprints: footprints.clone(),
            placements: vec![
                place_2pin(
                    "R1",
                    "R_0603",
                    (5.0, 12.0),
                    90.0,
                    Side::Top,
                    "CLK_A",
                    "CLK_B",
                ),
                place_2pin("R2", "R_0603", (18.0, 12.0), 90.0, Side::Top, "CLK_A", ""),
                place_2pin("R3", "R_0603", (14.0, 6.0), 90.0, Side::Top, "", "CLK_B"),
            ],
            keepouts: Vec::new(),
            pours: Vec::new(),
            tracks: Vec::new(),
            vias: Vec::new(),
            net_classes: net_classes.clone(),
            nets: nets.clone(),
            rules: DesignRules::default(),
            constraints: Constraints {
                max_lengths: vec![MaxLengthRule {
                    nets: vec!["CLK_A".into()],
                    max_nm: mm(max_mm),
                }],
                match_groups: vec![MatchGroupRule {
                    name: "CLK_BUS".into(),
                    nets: vec!["CLK_A".into(), "CLK_B".into()],
                    tolerance_nm: mm(match_tol_mm),
                    target_nm: None,
                    ..Default::default()
                }],
                ..Default::default()
            },
            graphics: Vec::new(),
            stackup: Default::default(),
            ..Default::default()
        };
        BoardIr::from_spec(&spec).unwrap()
    };

    // Achievable max_length (25mm) + match_group (0.5mm tolerance): must pass both viahop & boardc DRC.
    let mut ok_board = make_board(25.0, 0.5);
    let ok_summary = route_board_ir(&mut ok_board, &RouteOptions::default()).unwrap();
    assert_eq!(ok_summary.unconnected_pairs, 0);
    assert_eq!(ok_summary.length_violations, 0);
    let drc = check_board_drc(&ok_board);
    assert!(
        drc.passed,
        "expected clean DRC with length tuning, got {:?}",
        drc.violations
    );

    // Impossible max_length (5mm for 13mm span): viahop must report length_violations > 0.
    let mut bad_board = make_board(5.0, 0.5);
    let bad_summary = route_board_ir(
        &mut bad_board,
        &RouteOptions {
            max_passes: 4,
            multi_start: 1,
            ..Default::default()
        },
    )
    .unwrap();
    assert!(
        bad_summary.length_violations > 0,
        "expected length violation when max_length=5mm for 13mm span"
    );
}

#[test]
fn preflight_catches_courtyard_cap_proximity_pinched_zone_and_sealed_bga_fast() {
    let mut footprints = BTreeMap::new();
    footprints.insert(
        "C_0603".into(),
        FootprintSpec::Chip2Pin {
            package: "0603".into(),
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    footprints.insert(
        "U_BGA9".into(),
        FootprintSpec::Bga {
            rows: 3,
            cols: 3,
            pitch_nm: mm(0.5),
            ball_dia_nm: Some(mm(0.3)),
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
    footprints.insert("PAD".into(), term_fp(mm(0.4), &["F.Cu"]));

    // Connect all 9 balls of the 0.5mm-pitch BGA so center ball B2 is surrounded and sealed.
    let rows = ["A", "B", "C"];
    let mut bga_nets = BTreeMap::new();
    let mut placements = Vec::new();
    for (ri, r) in rows.iter().enumerate() {
        for ci in 1..=3 {
            let pin = format!("{r}{ci}");
            let net = format!("BGA_{pin}");
            bga_nets.insert(pin.clone(), net.clone());
            placements.push(place_1pin(
                &format!("TP_{pin}"),
                "PAD",
                (1.5 + (ci as f64) * 1.1, 1.5 + (ri as f64) * 1.1),
                Side::Top,
                &net,
            ));
        }
    }
    placements.push(Placement {
        refdes: "U1".into(),
        footprint: "U_BGA9".into(),
        value: "BGA9".into(),
        pos: Pt::new(mm(8.0), mm(4.0)),
        side: Side::Top,
        pin_nets: bga_nets,
        ..Default::default()
    });

    // Overlapping 0603 courtyards (C1 and C2, pads don't short) + C1 violates cap_proximity to U1 (> 3mm).
    placements.push(place_2pin(
        "C1",
        "C_0603",
        (12.5, 4.0),
        0.0,
        Side::Top,
        "VCC",
        "",
    ));
    placements.push(place_2pin(
        "C2",
        "C_0603",
        (14.8, 4.0),
        0.0,
        Side::Top,
        "",
        "",
    ));

    // Pinched zone: GND pour on B.Cu narrowed to ~0.24mm (< 0.4mm required neck) by two keepouts.
    placements.push(place_1pin("G1", "PAD", (3.0, 9.5), Side::Bottom, "GND"));
    placements.push(place_1pin("G2", "PAD", (11.0, 9.5), Side::Bottom, "GND"));

    let spec = BoardSpec {
        name: "preflight_fail".into(),
        outline: Vec::new(),
        size_nm: Some([mm(16.5), mm(12.0)]),
        cutouts: Vec::new(),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints,
        placements,
        keepouts: vec![
            Keepout {
                kind: KeepoutKind::Copper,
                layers: vec!["B.Cu".into()],
                poly: rect_pts(6.5, 7.2, 7.5, 9.38),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Copper,
                layers: vec!["B.Cu".into()],
                poly: rect_pts(6.5, 9.62, 7.5, 11.8),
                max_height_nm: None,
            },
        ],
        pours: vec![PourSpec {
            name: "GND_BOT".into(),
            net: "GND".into(),
            layer: "B.Cu".into(),
            outline: rect_pts(1.5, 7.2, 13.0, 11.8),
            priority: 0,
            clearance_nm: Some(mm(0.15)),
            min_width_nm: mm(0.2),
            min_neck_nm: None,
            thermal_relief: false,
            thermal_gap_nm: mm(0.25),
            thermal_spoke_nm: mm(0.3),
            remove_islands: true,
        }],
        tracks: Vec::new(),
        vias: Vec::new(),
        net_classes: BTreeMap::new(),
        nets: BTreeMap::new(),
        rules: DesignRules {
            via_at_smd: false,
            via_dia_nm: mm(0.45),
            via_drill_nm: mm(0.2),
            ..Default::default()
        },
        constraints: Constraints {
            cap_proximity: vec![CapProximityRule {
                cap_refdes: "C1".into(),
                ic_refdes: "U1".into(),
                net: String::new(),
                max_dist_nm: mm(3.0),
            }],
            ..Default::default()
        },
        graphics: Vec::new(),
        stackup: Default::default(),
        ..Default::default()
    };
    let board = BoardIr::from_spec(&spec).unwrap();

    let t0 = Instant::now();
    let summary = run_preflight(&board, &HashSet::new()).unwrap();
    let wall_ms = t0.elapsed().as_millis();
    assert!(wall_ms < 500, "preflight took {wall_ms}ms >= 500ms");
    assert!(!summary.ok);
    assert!(
        summary
            .layout_violations
            .iter()
            .any(|v| v.kind == ViolationKind::CourtyardOverlap),
        "expected CourtyardOverlap, got {:?}",
        summary.layout_violations
    );
    assert!(
        summary
            .layout_violations
            .iter()
            .any(|v| v.kind == ViolationKind::CapProximity),
        "expected CapProximity, got {:?}",
        summary.layout_violations
    );
    assert!(
        !summary.zone_chokes.is_empty(),
        "expected pinched zone choke"
    );
    assert!(
        !summary.sealed_pads.is_empty(),
        "expected sealed BGA pads, clusters={:?}",
        summary.bga_clusters
    );

    // Also smoke-check `boardc preflight --json` CLI.
    let tmp_dir = std::env::temp_dir().join("boardc_test_preflight_cli");
    std::fs::create_dir_all(&tmp_dir).unwrap();
    let board_path = tmp_dir.join("board.json");
    std::fs::write(&board_path, serde_json::to_string_pretty(&board).unwrap()).unwrap();
    let cli_out = Command::new(env!("CARGO_BIN_EXE_boardc"))
        .args(["preflight", board_path.to_str().unwrap(), "--json"])
        .output()
        .unwrap();
    assert!(!cli_out.status.success());
    assert!(
        String::from_utf8_lossy(&cli_out.stderr).contains("preflight failed"),
        "stderr: {}",
        String::from_utf8_lossy(&cli_out.stderr)
    );
    let cli_summary: PreflightSummary = serde_json::from_slice(&cli_out.stdout).unwrap();
    assert!(!cli_summary.ok);
    assert!(!cli_summary.sealed_pads.is_empty());
    assert!(!cli_summary.zone_chokes.is_empty());

    let _ = std::fs::remove_dir_all(&tmp_dir);
}

#[test]
fn preflight_catches_edge_keepout_blocked_net_and_fixed_violation() {
    let mut footprints = BTreeMap::new();
    footprints.insert("PAD".into(), term_fp(mm(0.5), &["F.Cu"]));

    let spec = BoardSpec {
        name: "preflight_extra".into(),
        outline: Vec::new(),
        size_nm: Some([mm(12.0), mm(8.0)]),
        cutouts: Vec::new(),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints,
        placements: vec![
            place_1pin("P1", "PAD", (0.3, 4.0), Side::Top, "EDGE_NET"), // Violates 0.3mm edge clearance (center 0.3mm, r=0.25mm => 0.05mm).
            place_1pin("P2", "PAD", (3.0, 4.0), Side::Top, "BLK"),
            place_1pin("P3", "PAD", (9.0, 4.0), Side::Top, "BLK"),
        ],
        keepouts: vec![
            // Enclose P3 on all layers so BLK is statically blocked.
            Keepout {
                kind: KeepoutKind::All,
                layers: Vec::new(),
                poly: rect_pts(8.3, 3.3, 9.7, 4.7),
                max_height_nm: None,
            },
        ],
        pours: Vec::new(),
        tracks: vec![
            // Two locked tracks on different nets overlapping on F.Cu => fixed_violations.
            Track {
                net: "FX_A".into(),
                layer: "F.Cu".into(),
                a: Pt::new(mm(4.0), mm(2.0)),
                b: Pt::new(mm(6.0), mm(2.0)),
                width: um(200.0),
                locked: true,
            },
            Track {
                net: "FX_B".into(),
                layer: "F.Cu".into(),
                a: Pt::new(mm(4.0), mm(2.1)),
                b: Pt::new(mm(6.0), mm(2.1)),
                width: um(200.0),
                locked: true,
            },
        ],
        vias: Vec::new(),
        net_classes: BTreeMap::new(),
        nets: BTreeMap::new(),
        rules: DesignRules::default(),
        constraints: Constraints::default(),
        graphics: Vec::new(),
        stackup: Default::default(),
        ..Default::default()
    };
    let board = BoardIr::from_spec(&spec).unwrap();
    let summary = run_preflight(&board, &HashSet::new()).unwrap();
    assert!(!summary.ok);
    assert!(
        summary
            .layout_violations
            .iter()
            .any(|v| v.kind == ViolationKind::EdgeClearance)
    );
    assert!(
        summary
            .layout_violations
            .iter()
            .any(|v| v.kind == ViolationKind::Keepout)
    );
    assert!(!summary.blocked_nets.is_empty());
    assert!(!summary.fixed_violations.is_empty());
}

#[test]
fn regression_ignore_and_reroute_preserve_unlocked_copper_and_copper_keepout_allows_tracks() {
    let mut footprints = BTreeMap::new();
    footprints.insert("PAD".into(), term_fp(mm(0.6), &["F.Cu"]));

    // Unlocked GND track runs horizontally across the middle; SIG_A and SIG_B must route around it
    // without wiping it when GND is ignored, and a pour-only KeepoutKind::Copper must NOT block tracks.
    let gnd_track = Track {
        net: "GND".into(),
        layer: "F.Cu".into(),
        a: Pt::new(mm(5.0), mm(8.0)),
        b: Pt::new(mm(15.0), mm(8.0)),
        width: mm(0.25),
        locked: false,
    };
    let spec = BoardSpec {
        name: "ignore_reroute_regression".into(),
        size_nm: Some([mm(22.0), mm(16.0)]),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints,
        placements: vec![
            place_1pin("G1", "PAD", (5.0, 8.0), Side::Top, "GND"),
            place_1pin("G2", "PAD", (15.0, 8.0), Side::Top, "GND"),
            place_1pin("A1", "PAD", (8.0, 4.0), Side::Top, "SIG_A"),
            place_1pin("A2", "PAD", (8.0, 12.0), Side::Top, "SIG_A"),
            place_1pin("B1", "PAD", (12.0, 4.0), Side::Top, "SIG_B"),
            place_1pin("B2", "PAD", (12.0, 12.0), Side::Top, "SIG_B"),
        ],
        keepouts: vec![Keepout {
            kind: KeepoutKind::Copper,
            layers: vec!["F.Cu".into()],
            poly: rect_pts(6.0, 2.0, 14.0, 14.0),
            max_height_nm: None,
        }],
        tracks: vec![gnd_track.clone()],
        rules: DesignRules::default(),
        ..Default::default()
    };
    let mut board = BoardIr::from_spec(&spec).unwrap();
    let cfg = RouteOptions {
        max_passes: 20,
        multi_start: 2,
        ignored_nets: HashSet::from(["GND".to_string()]),
        ..Default::default()
    };

    let sum1 = route_board_ir(&mut board, &cfg).unwrap();
    assert_eq!(sum1.unconnected_pairs, 0);
    assert!(
        board.tracks.contains(&gnd_track),
        "unlocked ignored-net track must be preserved after routing"
    );
    let drc1 = check_board_drc(&board);
    assert!(
        drc1.passed,
        "routed nets must clear unlocked ignored-net track: {:?}",
        drc1.violations
    );

    // Partial reroute of SIG_B must preserve both unlocked GND and unlocked SIG_A without shorts.
    let sig_a_before: Vec<Track> = board
        .tracks
        .iter()
        .filter(|t| t.net == "SIG_A")
        .cloned()
        .collect();
    let mut cfg2 = cfg.clone();
    cfg2.reroute_nets = Some(HashSet::from(["SIG_B".to_string()]));
    let sum2 = route_board_ir(&mut board, &cfg2).unwrap();
    assert_eq!(sum2.unconnected_pairs, 0);
    assert!(
        board.tracks.contains(&gnd_track),
        "unlocked ignored-net track must survive --reroute-nets"
    );
    let sig_a_after: Vec<Track> = board
        .tracks
        .iter()
        .filter(|t| t.net == "SIG_A")
        .cloned()
        .collect();
    assert_eq!(sig_a_before, sig_a_after);
    let drc2 = check_board_drc(&board);
    assert!(
        drc2.passed,
        "rerouted net must clear preserved unlocked tracks: {:?}",
        drc2.violations
    );
}

#[test]
fn route_outer_layer_mask_to_copper_bga_and_same_net() {
    let mut footprints = BTreeMap::new();
    let bga_pad = |name: &str, x_um: f64, y_um: f64| PadDef {
        name: name.into(),
        kind: PadKind::Smd,
        shape: PadShape::Circle {
            diameter: um(230.0),
        },
        pos: Pt::new(um(x_um), um(y_um)),
        rot_deg: 0.0,
        drill_nm: None,
        drill_size_nm: None,
        layers: vec!["F.Cu".into(), "F.Mask".into(), "F.Paste".into()],
        mask_margin_nm: None,
        paste_margin_nm: None,
    };
    footprints.insert(
        "BGA_04".into(),
        custom_fp(vec![
            bga_pad("A1", -200.0, 200.0),
            bga_pad("A2", 200.0, 200.0),
            bga_pad("B1", -200.0, -200.0),
            bga_pad("B2", 200.0, -200.0),
        ]),
    );
    footprints.insert("TERM".into(), term_fp(um(300.0), &["F.Cu", "F.Mask"]));

    // 2-layer board with track_width = 0.20mm, clearance = 0.09mm, mask_expansion = 0.03mm,
    // mask_to_copper = 0.08mm. BYPASS passes tightly near BGA A1/B1; A1 connects on F.Cu.
    let make_board = |m2c: Option<i64>| -> BoardIr {
        let spec = BoardSpec {
            name: "bga_m2c_route".into(),
            size_nm: Some([mm(12.0), mm(8.0)]),
            layers: vec![
                layer_sig("F.Cu", Some(Side::Top)),
                layer_sig("B.Cu", Some(Side::Bottom)),
            ],
            footprints: footprints.clone(),
            placements: vec![
                Placement {
                    refdes: "U1".into(),
                    footprint: "BGA_04".into(),
                    pos: Pt::new(mm(6.0), mm(4.0)),
                    locked: true,
                    pin_nets: BTreeMap::from([
                        ("A1".into(), "SIG_PAD".into()),
                        ("A2".into(), "ADJ_1".into()),
                        ("B1".into(), "ADJ_2".into()),
                        ("B2".into(), "ADJ_3".into()),
                    ]),
                    ..Default::default()
                },
                place_1pin("P_L", "TERM", (3.0, 4.2), Side::Top, "SIG_PAD"),
                place_1pin("P_B1", "TERM", (5.7, 2.5), Side::Top, "BYPASS"),
                place_1pin("P_B2", "TERM", (5.7, 5.5), Side::Top, "BYPASS"),
            ],
            keepouts: vec![Keepout {
                kind: KeepoutKind::All,
                layers: vec!["B.Cu".into()],
                poly: rect_pts(0.0, 0.0, 12.0, 8.0),
                max_height_nm: None,
            }],
            rules: DesignRules {
                track_width_nm: um(200.0),
                clearance_nm: um(90.0),
                mask_expansion_nm: um(30.0),
                mask_to_copper_nm: m2c,
                ..Default::default()
            },
            ..Default::default()
        };
        BoardIr::from_spec(&spec).unwrap()
    };

    // Without mask_to_copper_nm, router hugs 90um copper clearance and fails post-hoc 80um m2c DRC.
    let mut unguarded = make_board(None);
    let vb_none = to_viahop_board(&unguarded, &HashSet::new(), None).unwrap();
    assert!(vb_none.planes.is_empty());
    let sum_none = route_board_ir(&mut unguarded, &RouteOptions::default()).unwrap();
    assert_eq!(sum_none.unconnected_pairs, 0);
    let mut check_m2c = unguarded.clone();
    check_m2c.rules.mask_to_copper_nm = Some(um(80.0));
    let post_hoc_drc = check_board_drc(&check_m2c);
    assert!(
        post_hoc_drc
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::SolderMaskToCopper),
        "expected unguarded route near 0.4mm BGA to fail post-hoc SolderMaskToCopper check"
    );

    // With mask_to_copper_nm = 80um, router keeps 110um copper clearance to adjacent mask openings
    // while still connecting same-net SIG_PAD into U1.A1.
    let mut guarded = make_board(Some(um(80.0)));
    let sum_guarded = route_board_ir(&mut guarded, &RouteOptions::default()).unwrap();
    assert_eq!(sum_guarded.unconnected_pairs, 0);
    let drc = check_board_drc(&guarded);
    assert!(
        drc.passed,
        "expected zero DRC violations with mask_to_copper_nm enabled, got {:?}",
        drc.violations
    );
}

#[test]
fn route_inner_layer_and_unmasked_pad_do_not_inflate_clearance() {
    // Two THT pads inside one footprint at x = 4.75mm and x = 5.25mm (500um pitch, 200um dia => 300um gap).
    // With track_width = 60um, clearance = 90um: 60 + 2*90 = 240um <= 300um (fits on In1.Cu).
    // With mask_expansion = 50um, mask_to_copper = 120um: 60 + 2*170 = 400um > 300um (blocked on F.Cu/B.Cu).
    let mut footprints = BTreeMap::new();
    let tht_pad = |name: &str, x_um: f64| PadDef {
        name: name.into(),
        kind: PadKind::Tht,
        shape: PadShape::Circle {
            diameter: um(200.0),
        },
        pos: Pt::new(um(x_um), 0),
        rot_deg: 0.0,
        drill_nm: Some(um(100.0)),
        drill_size_nm: None,
        layers: vec!["*.Cu".into(), "*.Mask".into()],
        mask_margin_nm: None,
        paste_margin_nm: None,
    };
    footprints.insert(
        "THT_WALL_PAIR".into(),
        custom_fp(vec![tht_pad("1", -250.0), tht_pad("2", 250.0)]),
    );
    footprints.insert("THT_SINGLE".into(), custom_fp(vec![tht_pad("1", 0.0)]));
    footprints.insert("SMD_NOMASK".into(), term_fp(um(200.0), &["F.Cu"]));

    let spec = BoardSpec {
        name: "inner_no_inflate".into(),
        size_nm: Some([mm(10.0), mm(8.0)]),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_sig("In1.Cu", None),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints,
        placements: vec![
            Placement {
                refdes: "W12".into(),
                footprint: "THT_WALL_PAIR".into(),
                pos: Pt::new(mm(5.0), mm(4.0)),
                locked: true,
                pin_nets: BTreeMap::from([
                    ("1".into(), "WALL_A".into()),
                    ("2".into(), "WALL_B".into()),
                ]),
                ..Default::default()
            },
            place_1pin("NM1", "SMD_NOMASK", (2.0, 4.0), Side::Top, "NM_A"),
            place_1pin("J1", "THT_SINGLE", (5.0, 2.0), Side::Top, "THRU"),
            place_1pin("J2", "THT_SINGLE", (5.0, 6.0), Side::Top, "THRU"),
        ],
        // Force THRU tracks onto In1.Cu through the x=4.75..5.25 corridor without blocking pads.
        keepouts: vec![
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["F.Cu".into(), "B.Cu".into()],
                poly: rect_pts(0.0, 3.0, 10.0, 5.0),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["In1.Cu".into()],
                poly: rect_pts(0.0, 3.0, 4.6, 5.0),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["In1.Cu".into()],
                poly: rect_pts(5.4, 3.0, 10.0, 5.0),
                max_height_nm: None,
            },
        ],
        rules: DesignRules {
            track_width_nm: um(60.0),
            clearance_nm: um(90.0),
            via_dia_nm: um(300.0),
            via_drill_nm: um(150.0),
            min_annular_ring_nm: um(50.0),
            mask_expansion_nm: um(50.0),
            mask_to_copper_nm: Some(um(120.0)),
            ..Default::default()
        },
        ..Default::default()
    };
    let mut board = BoardIr::from_spec(&spec).unwrap();
    let vboard = to_viahop_board(&board, &HashSet::new(), None).unwrap();
    // Only F.Cu (0) and B.Cu (2) should have mask guards; In1.Cu (1) must have none;
    // SMD_NOMASK (at x=2.0) must generate no mask guard at all.
    assert!(vboard.planes.iter().all(|p| p.layer == 0 || p.layer == 2));
    assert!(
        !vboard
            .planes
            .iter()
            .any(|p| { p.net_id == vboard.net_name_to_id.get("NM_A").copied() })
    );

    let summary = route_board_ir(&mut board, &RouteOptions::default()).unwrap();
    assert_eq!(summary.unconnected_pairs, 0);
    assert!(board.tracks.iter().any(|t| t.layer == "In1.Cu"));
    let drc = check_board_drc(&board);
    assert!(
        drc.passed,
        "expected clean DRC on inner-layer corridor: {:?}",
        drc.violations
    );
}

#[test]
fn route_bottom_side_bga_and_dense_4layer_bga_with_mask_to_copper() {
    let mut footprints = BTreeMap::new();
    footprints.insert(
        "U_BGA9".into(),
        FootprintSpec::Bga {
            rows: 3,
            cols: 3,
            pitch_nm: mm(0.4),
            ball_dia_nm: Some(mm(0.25)),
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
    footprints.insert("TERM".into(), term_fp(mm(0.3), &["F.Cu", "F.Mask"]));

    let rows = ["A", "B", "C"];
    let mut bga_nets = BTreeMap::new();
    let mut placements = Vec::new();
    for (ri, r) in rows.iter().enumerate() {
        for ci in 1..=3 {
            let pin = format!("{r}{ci}");
            let net = format!("N_{pin}");
            bga_nets.insert(pin.clone(), net.clone());
            placements.push(place_1pin(
                &format!("TP_{pin}"),
                "TERM",
                (2.0 + ci as f64 * 1.5, 2.0 + ri as f64 * 1.5),
                Side::Bottom,
                &net,
            ));
        }
    }
    placements.push(Placement {
        refdes: "U1".into(),
        footprint: "U_BGA9".into(),
        pos: Pt::new(mm(10.0), mm(5.0)),
        side: Side::Bottom,
        locked: true,
        pin_nets: bga_nets,
        ..Default::default()
    });

    let spec = BoardSpec {
        name: "dense_bottom_bga_m2c".into(),
        size_nm: Some([mm(15.0), mm(10.0)]),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_sig("In1.Cu", None),
            layer_sig("In2.Cu", None),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints,
        placements,
        rules: DesignRules {
            track_width_nm: um(80.0),
            clearance_nm: um(90.0),
            via_dia_nm: um(200.0),
            via_drill_nm: um(100.0),
            min_annular_ring_nm: um(50.0),
            hole_to_hole_nm: um(150.0),
            via_at_smd: true,
            mask_expansion_nm: um(30.0),
            mask_to_copper_nm: Some(um(80.0)),
            ..Default::default()
        },
        ..Default::default()
    };
    let mut board = BoardIr::from_spec(&spec).unwrap();
    let pre = run_preflight(&board, &HashSet::new()).unwrap();
    assert!(pre.ok, "expected preflight ok, got {pre:?}");

    let summary = route_board_ir(&mut board, &RouteOptions::default()).unwrap();
    assert_eq!(summary.unconnected_pairs, 0);
    let drc = check_board_drc(&board);
    assert!(
        drc.passed
            && drc
                .violations
                .iter()
                .all(|v| v.kind != ViolationKind::ViaAtSmd),
        "expected clean DRC without ViaAtSmd warnings for dense bottom-side 0.4mm BGA, got {:?}",
        drc.violations
    );
}

#[test]
fn route_mask_guards_cover_untented_via_npth_rect_and_per_pad_margin() {
    let mut footprints = BTreeMap::new();
    footprints.insert("TERM".into(), term_fp(mm(0.3), &["F.Cu", "F.Mask"]));
    footprints.insert(
        "RECT_OV".into(),
        custom_fp(vec![PadDef {
            name: "1".into(),
            kind: PadKind::Smd,
            shape: PadShape::Rect {
                width: um(240.0),
                height: um(240.0),
            },
            pos: Pt::new(0, 0),
            rot_deg: 0.0,
            drill_nm: None,
            drill_size_nm: None,
            layers: vec!["F.Cu".into(), "F.Mask".into()],
            mask_margin_nm: Some(um(60.0)),
            paste_margin_nm: None,
        }]),
    );
    footprints.insert(
        "NPTH_MASK".into(),
        custom_fp(vec![PadDef {
            name: "".into(),
            kind: PadKind::Npth,
            shape: PadShape::Circle { diameter: mm(1.2) },
            pos: Pt::new(0, 0),
            rot_deg: 0.0,
            drill_nm: Some(mm(0.8)),
            drill_size_nm: None,
            layers: vec!["*.Mask".into()],
            mask_margin_nm: None,
            paste_margin_nm: None,
        }]),
    );

    let spec = BoardSpec {
        name: "mask_variants".into(),
        size_nm: Some([mm(14.0), mm(10.0)]),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints,
        placements: vec![
            place_1pin("P1", "TERM", (2.0, 5.0), Side::Top, "SIG"),
            place_1pin("P2", "TERM", (12.0, 5.0), Side::Top, "SIG"),
            place_1pin("R_OV", "RECT_OV", (5.0, 5.0), Side::Top, "AUX"),
            place_1pin("R_OV2", "TERM", (2.0, 2.0), Side::Top, "AUX"),
            place_1pin("H1", "NPTH_MASK", (9.0, 5.0), Side::Top, ""),
        ],
        nets: BTreeMap::from([(
            "AUX".into(),
            NetDef {
                name: "AUX".into(),
                ignore_route: true,
                ..Default::default()
            },
        )]),
        vias: vec![
            Via {
                net: String::new(),
                pos: Pt::new(mm(7.0), mm(5.0)),
                diameter: um(400.0),
                drill: um(200.0),
                layers: ("F.Cu".into(), "B.Cu".into()),
                locked: true,
                tented: false,
            },
            Via {
                net: "AUX".into(),
                pos: Pt::new(mm(7.0), mm(3.0)),
                diameter: um(400.0),
                drill: um(200.0),
                layers: ("F.Cu".into(), "B.Cu".into()),
                locked: true,
                tented: true,
            },
        ],
        // Force SIG through a tight F.Cu corridor directly past R_OV, the no-net untented via, and H1.
        keepouts: vec![
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["B.Cu".into()],
                poly: rect_pts(0.0, 0.0, 14.0, 10.0),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["F.Cu".into()],
                poly: rect_pts(0.0, 0.0, 14.0, 4.8),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["F.Cu".into()],
                poly: rect_pts(0.0, 6.2, 14.0, 10.0),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["F.Cu".into()],
                poly: rect_pts(4.3, 5.75, 7.7, 6.2),
                max_height_nm: None,
            },
        ],
        rules: DesignRules {
            track_width_nm: um(150.0),
            clearance_nm: um(90.0),
            mask_expansion_nm: um(40.0),
            mask_to_copper_nm: Some(um(80.0)),
            ..Default::default()
        },
        ..Default::default()
    };

    let mut board = BoardIr::from_spec(&spec).unwrap();
    let pre = run_preflight(&board, &HashSet::new()).unwrap();
    assert!(
        pre.ok,
        "expected preflight ok with no-net untented via: {pre:?}"
    );
    assert!(pre.fixed_violations.is_empty());

    let vb = to_viahop_board(&board, &HashSet::new(), None).unwrap();
    // Untented via produces F.Cu + B.Cu guards; tented via at (7.0, 3.0) produces none.
    assert!(
        vb.planes.iter().any(|p| p.layer == 0
            && (p.bbox.min_x - 6770.0).abs() < 5.0
            && (p.bbox.min_y - 4770.0).abs() < 5.0),
        "expected untented via guard around (7000, 5000)"
    );
    assert!(
        !vb.planes
            .iter()
            .any(|p| p.bbox.min_y < 3500.0 && p.bbox.max_y > 2500.0),
        "tented via must not emit mask guard"
    );

    let summary = route_board_ir(&mut board, &RouteOptions::default()).unwrap();
    assert_eq!(summary.unconnected_pairs, 0);
    let drc = check_board_drc(&board);
    assert!(
        drc.violations
            .iter()
            .all(|v| v.kind == ViolationKind::ViaDangling
                && (v.item_a == "via#0" || v.item_a == "via#1")),
        "expected no non-dangling DRC errors across untented via, NPTH mask, and rect override, got {:?}",
        drc.violations
    );
}

#[test]
fn preflight_filters_mask_guard_false_positives_but_keeps_real_fixed_violations() {
    let mut footprints = BTreeMap::new();
    footprints.insert("TERM".into(), term_fp(mm(0.3), &["F.Cu", "F.Mask"]));

    let base_spec = || BoardSpec {
        name: "preflight_mask_filter".into(),
        size_nm: Some([mm(12.0), mm(8.0)]),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_plane("In1.Cu"),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints: footprints.clone(),
        placements: vec![
            place_1pin("P1", "TERM", (2.0, 4.0), Side::Top, "SIG"),
            place_1pin("P2", "TERM", (10.0, 4.0), Side::Top, "SIG"),
        ],
        vias: vec![Via {
            net: String::new(),
            pos: Pt::new(mm(6.0), mm(4.0)),
            diameter: um(400.0),
            drill: um(200.0),
            layers: ("F.Cu".into(), "B.Cu".into()),
            locked: true,
            tented: false,
        }],
        rules: DesignRules {
            track_width_nm: um(150.0),
            clearance_nm: um(90.0),
            mask_expansion_nm: um(40.0),
            mask_to_copper_nm: Some(um(80.0)),
            ..Default::default()
        },
        ..Default::default()
    };

    // No-net untented via must not self-collide with its synthetic mask guard FixedPlane.
    let clean_board = BoardIr::from_spec(&base_spec()).unwrap();
    let clean_pre = run_preflight(&clean_board, &HashSet::new()).unwrap();
    assert!(clean_pre.ok, "expected clean preflight, got {clean_pre:?}");
    assert!(clean_pre.fixed_violations.is_empty());

    // Real fixed-wire violation on F.Cu and real Plane violation on In1.Cu must still be reported.
    let mut bad_spec = base_spec();
    bad_spec.pours.push(PourSpec {
        name: "GND_IN1".into(),
        net: "GND".into(),
        layer: "In1.Cu".into(),
        outline: rect_pts(1.0, 1.0, 11.0, 7.0),
        ..Default::default()
    });
    bad_spec.tracks = vec![
        Track {
            net: "FX_A".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(3.0), mm(2.0)),
            b: Pt::new(mm(5.0), mm(2.0)),
            width: um(200.0),
            locked: true,
        },
        Track {
            net: "FX_B".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(3.0), mm(2.1)),
            b: Pt::new(mm(5.0), mm(2.1)),
            width: um(200.0),
            locked: true,
        },
        Track {
            net: "FX_A".into(),
            layer: "In1.Cu".into(),
            a: Pt::new(mm(3.0), mm(6.0)),
            b: Pt::new(mm(5.0), mm(6.0)),
            width: um(200.0),
            locked: true,
        },
    ];
    let bad_board = BoardIr::from_spec(&bad_spec).unwrap();
    let bad_pre = run_preflight(&bad_board, &HashSet::new()).unwrap();
    assert!(!bad_pre.ok);
    assert!(
        bad_pre
            .fixed_violations
            .iter()
            .any(|v| v.layer.as_deref() == Some("F.Cu") && v.blocker.starts_with("fixed_wire")),
        "expected F.Cu fixed_wire violation, got {:?}",
        bad_pre.fixed_violations
    );
}

#[test]
fn route_via_clearance_overrides_respect_mask_to_copper() {
    let mut footprints = BTreeMap::new();
    footprints.insert("TERM".into(), term_fp(mm(0.3), &["F.Cu", "F.Mask"]));
    footprints.insert(
        "BLK".into(),
        custom_fp(vec![PadDef {
            name: "1".into(),
            kind: PadKind::Smd,
            shape: PadShape::Rect {
                width: um(600.0),
                height: um(600.0),
            },
            pos: Pt::new(0, 0),
            rot_deg: 0.0,
            drill_nm: None,
            drill_size_nm: None,
            layers: vec!["F.Cu".into(), "F.Mask".into()],
            mask_margin_nm: None,
            paste_margin_nm: None,
        }]),
    );

    let spec = BoardSpec {
        name: "via_clr_override_m2c".into(),
        size_nm: Some([mm(14.0), mm(10.0)]),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints,
        placements: vec![
            place_1pin("P1", "TERM", (2.0, 5.0), Side::Top, "SIG"),
            place_1pin("P2", "TERM", (12.0, 5.0), Side::Bottom, "SIG"),
            place_1pin("B1", "BLK", (7.0, 5.0), Side::Top, "OTHER"),
        ],
        // Force SIG through a tight F.Cu/B.Cu corridor past B1 so the transition via approaches B1.
        keepouts: vec![
            Keepout {
                kind: KeepoutKind::All,
                layers: vec!["F.Cu".into(), "B.Cu".into()],
                poly: rect_pts(0.0, 0.0, 14.0, 4.4),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::All,
                layers: vec!["F.Cu".into(), "B.Cu".into()],
                poly: rect_pts(0.0, 6.2, 14.0, 10.0),
                max_height_nm: None,
            },
        ],
        rules: DesignRules {
            track_width_nm: um(120.0),
            clearance_nm: um(150.0),
            via_dia_nm: um(300.0),
            via_drill_nm: um(150.0),
            min_annular_ring_nm: um(50.0),
            via_to_smd_nm: Some(um(60.0)),
            via_to_track_nm: Some(um(60.0)),
            via_to_via_nm: Some(um(60.0)),
            mask_expansion_nm: um(40.0),
            mask_to_copper_nm: Some(um(80.0)),
            ..Default::default()
        },
        ..Default::default()
    };

    let mut board = BoardIr::from_spec(&spec).unwrap();
    let summary = route_board_ir(&mut board, &RouteOptions::default()).unwrap();
    assert_eq!(summary.unconnected_pairs, 0);
    assert!(
        !board.vias.is_empty(),
        "top-to-bottom route must place a via"
    );
    let drc = check_board_drc(&board);
    assert!(
        drc.passed,
        "routed via with via_to_smd < clearance must pass SolderMaskToCopper DRC: {:?}",
        drc.violations
    );
}

#[test]
fn route_mask_solder_mask_defined_zero_m2c_roundrect_and_poly() {
    let mut footprints = BTreeMap::new();
    footprints.insert("TERM".into(), term_fp(mm(0.3), &["F.Cu", "F.Mask"]));
    footprints.insert(
        "SMD_NEG".into(),
        custom_fp(vec![PadDef {
            name: "1".into(),
            kind: PadKind::Smd,
            shape: PadShape::RoundRect {
                width: um(400.0),
                height: um(400.0),
                corner_radius: um(60.0),
            },
            pos: Pt::new(0, 0),
            rot_deg: 0.0,
            drill_nm: None,
            drill_size_nm: None,
            layers: vec!["F.Cu".into(), "F.Mask".into()],
            mask_margin_nm: Some(um(-50.0)),
            paste_margin_nm: None,
        }]),
    );
    footprints.insert(
        "POLY_L".into(),
        custom_fp(vec![PadDef {
            name: "1".into(),
            kind: PadKind::Smd,
            shape: PadShape::Poly {
                verts: vec![
                    Pt::new(um(-200.0), um(-200.0)),
                    Pt::new(um(200.0), um(-200.0)),
                    Pt::new(um(200.0), um(0.0)),
                    Pt::new(um(0.0), um(0.0)),
                    Pt::new(um(0.0), um(200.0)),
                    Pt::new(um(-200.0), um(200.0)),
                ],
            },
            pos: Pt::new(0, 0),
            rot_deg: 0.0,
            drill_nm: None,
            drill_size_nm: None,
            layers: vec!["F.Cu".into(), "F.Mask".into()],
            mask_margin_nm: Some(um(30.0)),
            paste_margin_nm: None,
        }]),
    );
    footprints.insert(
        "MASK_TINY".into(),
        custom_fp(vec![PadDef {
            name: "".into(),
            kind: PadKind::Smd,
            shape: PadShape::Circle { diameter: um(80.0) },
            pos: Pt::new(0, 0),
            rot_deg: 0.0,
            drill_nm: None,
            drill_size_nm: None,
            layers: vec!["F.Mask".into()],
            mask_margin_nm: Some(um(0.0)),
            paste_margin_nm: None,
        }]),
    );

    let make_board = |m2c: i64, clr: f64| -> BoardIr {
        let spec = BoardSpec {
            name: "mask_shapes_edge".into(),
            size_nm: Some([mm(14.0), mm(8.0)]),
            layers: vec![
                layer_sig("F.Cu", Some(Side::Top)),
                layer_sig("B.Cu", Some(Side::Bottom)),
            ],
            footprints: footprints.clone(),
            placements: vec![
                place_1pin("P1", "TERM", (2.0, 4.0), Side::Top, "SIG"),
                place_1pin("P2", "TERM", (12.0, 4.0), Side::Top, "SIG"),
                place_1pin("S_NEG", "SMD_NEG", (5.0, 4.0), Side::Top, "AUX_NEG"),
                place_1pin("S_POLY", "POLY_L", (7.5, 4.0), Side::Top, "AUX_POLY"),
                place_1pin("S_TINY", "MASK_TINY", (9.5, 4.0), Side::Top, ""),
            ],
            keepouts: vec![
                Keepout {
                    kind: KeepoutKind::Track,
                    layers: vec!["B.Cu".into()],
                    poly: rect_pts(0.0, 0.0, 14.0, 8.0),
                    max_height_nm: None,
                },
                Keepout {
                    kind: KeepoutKind::Track,
                    layers: vec!["F.Cu".into()],
                    poly: rect_pts(0.0, 0.0, 14.0, 3.8),
                    max_height_nm: None,
                },
            ],
            rules: DesignRules {
                track_width_nm: um(120.0),
                clearance_nm: um(clr),
                mask_expansion_nm: um(40.0),
                mask_to_copper_nm: Some(m2c),
                ..Default::default()
            },
            ..Default::default()
        };
        BoardIr::from_spec(&spec).unwrap()
    };

    // Negative mask margin (-50um) with m2c=80um, clr=90um (-50+80=30<=90) skips guard; tiny no-net mask-only uses Keepout.
    let mut b_neg = make_board(um(80.0), 90.0);
    let vb_neg = to_viahop_board(&b_neg, &HashSet::new(), None).unwrap();
    let neg_id = vb_neg.net_name_to_id.get("AUX_NEG").copied();
    assert!(
        !vb_neg.planes.iter().any(|p| p.net_id == neg_id),
        "solder-mask-defined pad already protected by copper must skip FixedPlane guard"
    );
    assert!(
        vb_neg
            .keepouts
            .iter()
            .any(|k| !k.is_structure && k.layers == vec![0] && (k.bbox.min_x - 9385.0).abs() < 5.0),
        "small no-net mask-only pad with delta_nm < 0 should emit Keepout instead of bloated FixedPlane"
    );
    let sum_neg = route_board_ir(&mut b_neg, &RouteOptions::default()).unwrap();
    assert_eq!(sum_neg.unconnected_pairs, 0);
    let drc_neg = check_board_drc(&b_neg);
    assert!(
        drc_neg.passed,
        "expected clean DRC: {:?}",
        drc_neg.violations
    );

    // Negative mask margin (-50um) with m2c=160um, clr=90um (-50+160=110>90, delta>0) emits RoundRect guard.
    let mut b_pos = make_board(um(160.0), 90.0);
    let vb_pos = to_viahop_board(&b_pos, &HashSet::new(), None).unwrap();
    let neg_id2 = vb_pos.net_name_to_id.get("AUX_NEG").copied();
    assert!(
        vb_pos.planes.iter().any(|p| p.net_id == neg_id2),
        "solder-mask-defined pad with margin + m2c > clr must emit guard"
    );
    let sum_pos = route_board_ir(&mut b_pos, &RouteOptions::default()).unwrap();
    assert_eq!(sum_pos.unconnected_pairs, 0);
    let drc_pos = check_board_drc(&b_pos);
    assert!(
        drc_pos.passed,
        "expected clean DRC: {:?}",
        drc_pos.violations
    );

    // Zero mask_to_copper_nm = Some(0) across RoundRect, Poly, and tiny mask-only pad.
    let mut b_zero = make_board(0, 90.0);
    let sum_zero = route_board_ir(&mut b_zero, &RouteOptions::default()).unwrap();
    assert_eq!(sum_zero.unconnected_pairs, 0);
    let drc_zero = check_board_drc(&b_zero);
    assert!(
        drc_zero.passed,
        "expected clean DRC with m2c=Some(0): {:?}",
        drc_zero.violations
    );
}

#[test]
fn route_prunes_dead_end_grid_snap_stubs_and_respects_guards() {
    let mk_tr = |net: &str, layer: &str, ax: f64, ay: f64, bx: f64, by: f64, locked: bool| Track {
        net: net.into(),
        layer: layer.into(),
        a: Pt::new(mm(ax), mm(ay)),
        b: Pt::new(mm(bx), mm(by)),
        width: um(200.0),
        locked,
    };
    let mk_via = |net: &str, x: f64, y: f64| Via {
        net: net.into(),
        pos: Pt::new(mm(x), mm(y)),
        diameter: um(400.0),
        drill: um(200.0),
        layers: ("F.Cu".into(), "B.Cu".into()),
        locked: false,
        tented: true,
    };

    let mut footprints = BTreeMap::new();
    footprints.insert("PAD".into(), term_fp(mm(0.6), &["F.Cu", "F.Mask"]));
    footprints.insert("PAD_B".into(), term_fp(mm(0.6), &["B.Cu", "B.Mask"]));

    let mut net_classes = BTreeMap::new();
    net_classes.insert(
        "FAST".into(),
        NetClass {
            name: "FAST".into(),
            track_width_nm: um(200.0),
            clearance_nm: um(150.0),
            via_dia_nm: um(400.0),
            via_drill_nm: um(200.0),
            diff_pair_width_nm: None,
            diff_pair_gap_nm: None,
            via_layers: None,
            max_current_ma: None,
            max_temp_rise_c: None,
            voltage_v: None,
            min_voltage_v: None,
        },
    );
    let mut nets = BTreeMap::new();
    nets.insert(
        "SIG_IGN".into(),
        NetDef {
            name: "SIG_IGN".into(),
            ignore_route: true,
            ..Default::default()
        },
    );
    nets.insert(
        "SIG_FAST".into(),
        NetDef {
            name: "SIG_FAST".into(),
            class: "FAST".into(),
            ..Default::default()
        },
    );

    let spec = BoardSpec {
        name: "stub_prune".into(),
        size_nm: Some([mm(26.0), mm(20.0)]),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints,
        placements: vec![
            place_1pin("P_A1", "PAD", (4.0, 12.0), Side::Top, "SIG_A"),
            place_1pin("P_A2", "PAD", (14.0, 12.0), Side::Top, "SIG_A"),
            // SIG_VIA via at (4.05, 6.0) is > 0.3mm pad radius outside P_A3 at (3.0, 6.0).
            place_1pin("P_A3", "PAD", (3.0, 6.0), Side::Top, "SIG_VIA"),
            place_1pin("P_A4", "PAD_B", (10.0, 6.0), Side::Top, "SIG_VIA"),
            // SIG_TJ T-junction at (16.03, 6.0) is > 0.3mm pad radius outside P_A5 at (15.0, 6.0).
            place_1pin("P_A5", "PAD", (15.0, 6.0), Side::Top, "SIG_TJ"),
            place_1pin("P_A6", "PAD", (16.03, 3.0), Side::Top, "SIG_TJ"),
            place_1pin("P_B1", "PAD", (4.0, 15.0), Side::Top, "SIG_B"),
            place_1pin("P_B2", "PAD", (14.0, 15.0), Side::Top, "SIG_B"),
            // Copper-width bridges (anchor == None and anchor == Some).
            place_1pin("P_BR1", "PAD", (2.0, 9.0), Side::Top, "SIG_BR"),
            place_1pin("P_BR2", "PAD_B", (6.0, 9.0), Side::Top, "SIG_BR"),
            place_1pin("P_BA1", "PAD", (2.0, 7.5), Side::Top, "SIG_BA"),
            place_1pin("P_BA2", "PAD_B", (6.0, 7.5), Side::Top, "SIG_BA"),
            // Via whose B.Cu branch is only a 40um stub -> via pruned too.
            place_1pin("P_VP1", "PAD", (12.0, 2.0), Side::Top, "SIG_VP"),
            place_1pin("P_VP2", "PAD", (15.0, 2.0), Side::Top, "SIG_VP"),
            // Net-class reroute target.
            place_1pin("P_F1", "PAD", (4.0, 17.5), Side::Top, "SIG_FAST"),
            place_1pin("P_F2", "PAD", (14.0, 17.5), Side::Top, "SIG_FAST"),
        ],
        tracks: vec![
            mk_tr("SIG_A", "F.Cu", 4.0, 12.0, 14.0, 12.0, false),
            // Cascading 40um + 40um (= 80um) -> both pruned.
            mk_tr("SIG_A", "F.Cu", 10.0, 12.0, 10.0, 12.04, false),
            mk_tr("SIG_A", "F.Cu", 10.0, 12.04, 10.04, 12.04, false),
            // Cascading 45um + 45um (= 90um) -> tip pruned, base preserved.
            mk_tr("SIG_A", "F.Cu", 5.0, 12.0, 5.0, 12.045, false),
            mk_tr("SIG_A", "F.Cu", 5.0, 12.045, 5.045, 12.045, false),
            // Exact 80um stub -> pruned.
            mk_tr("SIG_A", "F.Cu", 8.0, 12.0, 8.0, 12.08, false),
            // 90um (> 80um) dead-end -> preserved.
            mk_tr("SIG_A", "F.Cu", 6.0, 12.0, 6.0, 12.09, false),
            // Locked 40um stub -> preserved.
            mk_tr("SIG_A", "F.Cu", 12.0, 12.0, 12.0, 11.96, true),
            // Ignored-net 40um stub -> preserved.
            mk_tr("SIG_IGN", "F.Cu", 2.0, 2.0, 2.04, 2.0, false),
            // SIG_VIA: trunk + 50um segment to via outside pad radius + B.Cu trunk -> preserved.
            mk_tr("SIG_VIA", "F.Cu", 3.0, 6.0, 4.0, 6.0, false),
            mk_tr("SIG_VIA", "F.Cu", 4.0, 6.0, 4.05, 6.0, false),
            mk_tr("SIG_VIA", "B.Cu", 4.05, 6.0, 10.0, 6.0, false),
            // SIG_TJ: trunk + 60um segment with locked T-junction outside pad radius -> preserved via track_has_external_touch(Some(anc)).
            mk_tr("SIG_TJ", "F.Cu", 15.0, 6.0, 16.0, 6.0, false),
            mk_tr("SIG_TJ", "F.Cu", 16.0, 6.0, 16.06, 6.0, false),
            mk_tr("SIG_TJ", "F.Cu", 16.03, 6.0, 16.03, 3.0, true),
            // SIG_BR: isolated 40um copper bridge (anchor == None) between P_BR1 (edge 2.30) and via (edge 2.36).
            mk_tr("SIG_BR", "F.Cu", 2.31, 9.0, 2.35, 9.0, false),
            mk_tr("SIG_BR", "B.Cu", 2.56, 9.0, 6.0, 9.0, false),
            // SIG_BA: anchored 40um copper bridge (anchor = (2.31, 7.5)) to via (edge 2.36).
            mk_tr("SIG_BA", "F.Cu", 2.0, 7.5, 2.31, 7.5, false),
            mk_tr("SIG_BA", "F.Cu", 2.31, 7.5, 2.35, 7.5, false),
            mk_tr("SIG_BA", "B.Cu", 2.56, 7.5, 6.0, 7.5, false),
            // SIG_VP: F.Cu trunk + via with 60um B.Cu dead-end stub exiting via rim -> stub & via pruned.
            mk_tr("SIG_VP", "F.Cu", 12.0, 2.0, 15.0, 2.0, false),
            mk_tr("SIG_VP", "B.Cu", 13.5, 2.18, 13.5, 2.24, false),
            // SIG_B & SIG_FAST trunks + 40um stubs.
            mk_tr("SIG_B", "F.Cu", 4.0, 15.0, 14.0, 15.0, false),
            mk_tr("SIG_B", "F.Cu", 9.0, 15.0, 9.0, 15.04, false),
            mk_tr("SIG_FAST", "F.Cu", 4.0, 17.5, 14.0, 17.5, false),
            mk_tr("SIG_FAST", "F.Cu", 9.0, 17.5, 9.0, 17.54, false),
        ],
        vias: vec![
            mk_via("SIG_VIA", 4.05, 6.0),
            mk_via("SIG_BR", 2.56, 9.0),
            mk_via("SIG_BA", 2.56, 7.5),
            mk_via("SIG_VP", 13.5, 2.0),
        ],
        net_classes,
        nets,
        rules: DesignRules {
            track_width_nm: um(150.0),
            clearance_nm: um(150.0),
            ..Default::default()
        },
        ..Default::default()
    };

    // 1. Rerouting by net class ("FAST") prunes SIG_FAST's stub while leaving SIG_B's stub untouched.
    let mut reroute_board = BoardIr::from_spec(&spec).unwrap();
    let sig_b_stub = mk_tr("SIG_B", "F.Cu", 9.0, 15.0, 9.0, 15.04, false);
    let sig_fast_stub = mk_tr("SIG_FAST", "F.Cu", 9.0, 17.5, 9.0, 17.54, false);
    let rr_sum = route_board_ir(
        &mut reroute_board,
        &RouteOptions {
            reroute_nets: Some(HashSet::from(["FAST".into()])),
            max_passes: 0,
            multi_start: 1,
            optimize: false,
            tune_match_groups: false,
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(rr_sum.unconnected_pairs, 0);
    assert!(
        reroute_board.tracks.contains(&sig_b_stub),
        "non-target SIG_B stub must stay untouched during --reroute-nets FAST"
    );
    assert!(
        !reroute_board.tracks.contains(&sig_fast_stub),
        "target net class FAST stub must be pruned"
    );

    // 2. Resume mode (0 passes) prunes dead-end stubs + newly-dangling via and updates RouteSummary.
    let mut board = BoardIr::from_spec(&spec).unwrap();
    let sum = route_board_ir(
        &mut board,
        &RouteOptions {
            resume: true,
            max_passes: 0,
            multi_start: 1,
            optimize: false,
            tune_match_groups: false,
            ..Default::default()
        },
    )
    .unwrap();

    let unlocked_routed_after: Vec<&Track> = board
        .tracks
        .iter()
        .filter(|t| !t.locked && t.net != "SIG_IGN")
        .collect();
    let actual_len_um: f64 = unlocked_routed_after
        .iter()
        .map(|t| t.a.dist(t.b) / 1000.0)
        .sum();
    assert_eq!(sum.total_segments, unlocked_routed_after.len());
    assert_eq!(sum.total_vias, board.vias.len());
    assert_eq!(board.vias.len(), 3, "dangling SIG_VP via must be pruned");
    assert!(
        (sum.total_wirelength_um - actual_len_um).abs() < 1e-3,
        "expected summary wirelength {actual_len_um}, got {}",
        sum.total_wirelength_um
    );

    let has_seg = |ax: f64, ay: f64, bx: f64, by: f64| {
        board
            .tracks
            .iter()
            .any(|t| t.a == Pt::new(mm(ax), mm(ay)) && t.b == Pt::new(mm(bx), mm(by)))
    };
    // Pruned: 40+40um, tip of 45+45um, 80um, SIG_B stub, SIG_FAST stub, SIG_VP B.Cu stub.
    assert!(!has_seg(10.0, 12.0, 10.0, 12.04));
    assert!(!has_seg(10.0, 12.04, 10.04, 12.04));
    assert!(!has_seg(5.0, 12.045, 5.045, 12.045));
    assert!(!has_seg(8.0, 12.0, 8.0, 12.08));
    assert!(!has_seg(13.5, 2.18, 13.5, 2.24));
    assert!(!board.tracks.contains(&sig_b_stub));
    assert!(!board.tracks.contains(&sig_fast_stub));
    // Preserved: base of 45+45um, 90um, locked, ignored, SIG_VIA, SIG_TJ, and both copper bridges.
    assert!(
        has_seg(5.0, 12.0, 5.0, 12.045),
        "45+45um cap must preserve base"
    );
    assert!(has_seg(6.0, 12.0, 6.0, 12.09));
    assert!(has_seg(12.0, 12.0, 12.0, 11.96));
    assert!(board.tracks.iter().any(|t| t.net == "SIG_IGN"));
    assert!(
        has_seg(4.0, 6.0, 4.05, 6.0),
        "pad-to-via 50um segment must be preserved"
    );
    assert!(
        has_seg(16.0, 6.0, 16.06, 6.0),
        "SIG_TJ T-junction segment must be preserved"
    );
    assert!(
        has_seg(2.31, 9.0, 2.35, 9.0),
        "isolated copper-width bridge must be preserved"
    );
    assert!(
        has_seg(2.31, 7.5, 2.35, 7.5),
        "anchored copper-width bridge must be preserved"
    );
    assert!(
        check_board_drc(&board)
            .violations
            .iter()
            .all(|v| v.kind != ViolationKind::OpenNet && v.kind != ViolationKind::ViaDangling),
        "stub pruning must never leave OpenNet or ViaDangling"
    );

    // 3. Unfilled board.pours stub protection during route_board_ir (before fill_zones).
    let mut pour_fps = BTreeMap::new();
    pour_fps.insert("PAD".into(), term_fp(mm(0.6), &["F.Cu", "F.Mask"]));
    let pour_spec = BoardSpec {
        name: "unfilled_pour_stub".into(),
        size_nm: Some([mm(16.0), mm(10.0)]),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints: pour_fps,
        placements: vec![
            place_1pin("P1", "PAD", (3.0, 5.0), Side::Top, "SIG_P"),
            place_1pin("P2", "PAD", (10.0, 5.0), Side::Top, "SIG_P"),
        ],
        pours: vec![PourSpec {
            name: "P_POUR".into(),
            net: "SIG_P".into(),
            layer: "F.Cu".into(),
            outline: rect_pts(6.0, 3.0, 12.0, 7.0),
            ..Default::default()
        }],
        tracks: vec![
            mk_tr("SIG_P", "F.Cu", 3.0, 5.0, 5.95, 5.0, false),
            // 40um segment ending 10um shy of pour edge at x=6.0; copper half-width bridges into unfilled pour.
            mk_tr("SIG_P", "F.Cu", 5.95, 5.0, 5.99, 5.0, false),
        ],
        ..Default::default()
    };
    let mut pour_board = BoardIr::from_spec(&pour_spec).unwrap();
    assert!(pour_board.filled_pours.is_empty());
    route_board_ir(
        &mut pour_board,
        &RouteOptions {
            resume: true,
            max_passes: 0,
            multi_start: 1,
            optimize: false,
            tune_match_groups: false,
            ..Default::default()
        },
    )
    .unwrap();
    assert!(
        pour_board
            .tracks
            .iter()
            .any(|t| t.a == Pt::new(mm(5.95), mm(5.0)) && t.b == Pt::new(mm(5.99), mm(5.0))),
        "40um bridge into unfilled board.pours must be preserved"
    );
}

#[test]
fn route_bridge_circumscribes_roundrect_pads_to_match_exact_drc() {
    let mut footprints = BTreeMap::new();
    footprints.insert("TERM".into(), term_fp(mm(0.3), &["F.Cu"]));
    footprints.insert(
        "WSON_PAD".into(),
        custom_fp(vec![PadDef {
            name: "1".into(),
            kind: PadKind::Smd,
            shape: PadShape::RoundRect {
                width: um(800.0),
                height: um(500.0),
                corner_radius: um(125.0),
            },
            pos: Pt::new(0, 0),
            rot_deg: 0.0,
            drill_nm: None,
            drill_size_nm: None,
            layers: vec!["F.Cu".into(), "F.Mask".into()],
            mask_margin_nm: Some(um(80.0)),
            paste_margin_nm: None,
        }]),
    );
    // Odd near-capsule pad (width = 2*r + 1) with double rotation collapses corners under Nm rounding.
    footprints.insert(
        "NEAR_CAP".into(),
        custom_fp(vec![PadDef {
            name: "1".into(),
            kind: PadKind::Smd,
            shape: PadShape::RoundRect {
                width: 200_001,
                height: 400_000,
                corner_radius: 100_000,
            },
            pos: Pt::new(150_000, -100_000),
            rot_deg: 17.3,
            drill_nm: None,
            drill_size_nm: None,
            layers: vec!["F.Cu".into()],
            mask_margin_nm: None,
            paste_margin_nm: None,
        }]),
    );

    let placements = vec![
        place_1pin("P1", "TERM", (2.0, 5.0), Side::Top, "SIG"),
        place_1pin("P2", "TERM", (12.0, 5.0), Side::Top, "SIG"),
        place_1pin("U0", "WSON_PAD", (5.0, 5.0), Side::Top, "BLK0"),
        Placement {
            rot_deg: 37.0,
            ..place_1pin("U1", "WSON_PAD", (7.5, 5.0), Side::Top, "BLK1")
        },
        Placement {
            rot_deg: 125.0,
            ..place_1pin("U2", "WSON_PAD", (9.5, 5.0), Side::Bottom, "BLK2")
        },
        Placement {
            rot_deg: 7.13,
            ..place_1pin("NC1", "NEAR_CAP", (3.0, 8.0), Side::Bottom, "BLK3")
        },
        Placement {
            rot_deg: 28.63,
            ..place_1pin("NC2", "NEAR_CAP", (6.0, 8.0), Side::Top, "BLK4")
        },
    ];
    let spec = BoardSpec {
        name: "roundrect_circumscribe".into(),
        size_nm: Some([mm(14.0), mm(10.0)]),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints,
        placements,
        keepouts: vec![
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["B.Cu".into()],
                poly: rect_pts(0.0, 0.0, 14.0, 10.0),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["F.Cu".into()],
                poly: rect_pts(0.0, 0.0, 14.0, 4.9),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["F.Cu".into()],
                poly: rect_pts(0.0, 5.7, 14.0, 10.0),
                max_height_nm: None,
            },
        ],
        rules: DesignRules {
            track_width_nm: um(100.0),
            clearance_nm: um(90.0),
            edge_clearance_nm: um(300.0),
            ..Default::default()
        },
        ..Default::default()
    };

    let mut board = BoardIr::from_spec(&spec).unwrap();
    let vboard = to_viahop_board(&board, &HashSet::new(), None).unwrap();
    let sig_id = vboard.net_name_to_id["SIG"];

    // Track ending 89.87 um from U0's corner arc (130 nm short of 90 um DRC) must be rejected by viahop.
    let sub_clr_a = viahop::geometry::Point::new(5525.0, 5212.5);
    let sub_clr_b = viahop::geometry::Point::new(6200.0, 5212.5);
    assert!(
        !vboard.check_segment_static(sig_id, 0, sub_clr_a, sub_clr_b, 100.0, 0.0),
        "viahop must reject track 89.87um from RoundRect corner arc (inscribed chord dip bug)"
    );
    // Straight edge stays accurate: a track 90.05 um clear of U0's right straight edge must remain legal.
    let straight_a = viahop::geometry::Point::new(5540.05, 5000.0);
    let straight_b = viahop::geometry::Point::new(5540.05, 5080.0);
    assert!(
        vboard.check_segment_static(sig_id, 0, straight_a, straight_b, 100.0, 0.0),
        "circumscribing corner arcs must not over-bloat straight edges"
    );

    // Every polygon edge midpoint must stay outside exact RoundRect and remain convex CCW; collapsed near-capsules degrade cleanly.
    for refdes in ["U0", "U1", "U2", "NC1", "NC2"] {
        let pl = board
            .placements
            .iter()
            .find(|p| p.refdes == refdes)
            .unwrap();
        let fp = &board.footprints[&pl.footprint];
        let exact = boardc::geom::pad_to_world_shape(&fp.pads[0], pl, 16);
        let vpad = vboard.pads.iter().find(|p| p.refdes == refdes).unwrap();
        match &vpad.layer_shapes[0].1 {
            viahop::geometry::Shape::Poly { verts, .. } => {
                assert!(verts.len() >= 16);
                let n = verts.len();
                for i in 0..n {
                    let a = verts[i];
                    let b = verts[(i + 1) % n];
                    let c = verts[(i + 2) % n];
                    let cross = (b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x);
                    assert!(
                        cross >= -1e-6,
                        "viahop polygon on {refdes} must stay convex CCW at vertex {i}, cross={cross}"
                    );
                    let mid = Pt::new(um((a.x + b.x) * 0.5), um((a.y + b.y) * 0.5));
                    assert!(
                        !exact.contains_pt(mid),
                        "viahop edge {i} midpoint on {refdes} dipped inside exact RoundRect"
                    );
                    let vpt = Pt::new(um(a.x), um(a.y));
                    assert!(
                        exact.dist_to_point(vpt) < 250.0,
                        "viahop vertex {i} on {refdes} inflated too far: {} nm",
                        exact.dist_to_point(vpt)
                    );
                }
            }
            viahop::geometry::Shape::Capsule { radius, .. }
            | viahop::geometry::Shape::Circle { radius, .. } => {
                assert!(refdes == "NC1" || refdes == "NC2");
                assert!(*radius >= 100.0005);
            }
        }
    }

    // Negative-offset RoundRect mask guard (m2c=60um < clr=110um, mask_margin=80um => delta=-50um, guard r=155um) must stay circumscribed.
    let mut mask_board = board.clone();
    mask_board.rules.clearance_nm = um(110.0);
    mask_board.rules.mask_to_copper_nm = Some(um(60.0));
    let vboard_mask = to_viahop_board(&mask_board, &HashSet::new(), None).unwrap();
    let sig_mask_id = vboard_mask.net_name_to_id["SIG"];
    let sub_m2c_a = viahop::geometry::Point::new(5572.4, 5228.45);
    let sub_m2c_b = viahop::geometry::Point::new(6200.0, 5228.45);
    assert!(
        !vboard_mask.check_segment_static(sig_mask_id, 0, sub_m2c_a, sub_m2c_b, 100.0, 0.0),
        "viahop must reject track 59.88um from RoundRect mask corner when offset_nm < 0"
    );

    let summary = route_board_ir(&mut board, &RouteOptions::default()).unwrap();
    assert_eq!(summary.unconnected_pairs, 0);
    let drc = check_board_drc(&board);
    assert!(
        drc.passed,
        "routed track past RoundRect pads must pass exact DRC: {:?}",
        drc.violations
    );
}

#[test]
fn issue71_route_enforces_ipc2152_width_and_ipc2221_clearance_without_inflating_0v_nets() {
    let layer_t = |name: &str, kind: LayerKind, side: Option<Side>, thickness_nm: i64| LayerDef {
        name: name.into(),
        kind,
        side,
        thickness_nm: Some(thickness_nm),
    };
    let mut footprints = BTreeMap::new();
    footprints.insert("P1".into(), term_fp(mm(0.8), &["F.Cu", "F.Mask"]));

    let mut nets = BTreeMap::new();
    nets.insert(
        "PWR".into(),
        NetDef {
            max_current_ma: Some(500.0),
            voltage_v: Some(5.0),
            ..Default::default()
        },
    );
    nets.insert(
        "SIG_A".into(),
        NetDef {
            voltage_v: Some(0.0),
            ..Default::default()
        },
    );
    nets.insert(
        "SIG_B".into(),
        NetDef {
            voltage_v: Some(0.0),
            ..Default::default()
        },
    );

    let spec = BoardSpec {
        name: "issue71".into(),
        outline: rect_pts(0.0, 0.0, 20.0, 15.0),
        layers: vec![
            layer_t("F.Cu", LayerKind::Signal, Some(Side::Top), 35_000),
            layer_t("In1.Cu", LayerKind::Signal, None, 17_500),
            layer_t("In2.Cu", LayerKind::Plane, None, 17_500),
            layer_t("B.Cu", LayerKind::Signal, Some(Side::Bottom), 35_000),
        ],
        footprints,
        placements: vec![
            place_1pin("U1", "P1", (4.0, 7.0), Side::Top, "PWR"),
            place_1pin("U2", "P1", (16.0, 7.0), Side::Top, "PWR"),
            place_1pin("U3", "P1", (10.0, 7.0), Side::Top, "SIG_A"),
            place_1pin("U4", "P1", (10.0, 11.0), Side::Top, "SIG_A"),
            place_1pin("U5", "P1", (4.0, 11.0), Side::Top, "SIG_B"),
            place_1pin("U6", "P1", (16.0, 11.0), Side::Top, "SIG_B"),
        ],
        nets,
        rules: DesignRules {
            track_width_nm: um(90.0),
            clearance_nm: um(75.0),
            via_dia_nm: um(300.0),
            via_drill_nm: um(150.0),
            min_annular_ring_nm: um(75.0),
            hole_to_hole_nm: um(200.0),
            edge_clearance_nm: um(300.0),
            ..Default::default()
        },
        ..Default::default()
    };

    let mut board = BoardIr::from_spec(&spec).unwrap();
    let vboard = to_viahop_board(&board, &HashSet::new(), None).unwrap();
    let pwr_rules = &vboard.nets[vboard.net_name_to_id["PWR"]].rules;
    let siga_rules = &vboard.nets[vboard.net_name_to_id["SIG_A"]].rules;
    let sigb_rules = &vboard.nets[vboard.net_name_to_id["SIG_B"]].rules;
    assert!(
        pwr_rules.width > 105.0 && pwr_rules.clearance >= 100.0,
        "PWR rules should enforce IPC-2152 width and B2 voltage clearance: width={}, clr={}",
        pwr_rules.width,
        pwr_rules.clearance
    );
    assert!(
        (siga_rules.clearance - 75.0).abs() < 1e-6 && (sigb_rules.clearance - 75.0).abs() < 1e-6,
        "0V nets must keep base 75 um clearance without voltage inflation: a={}, b={}",
        siga_rules.clearance,
        sigb_rules.clearance
    );

    let summary = route_board_ir(&mut board, &RouteOptions::default()).unwrap();
    assert_eq!(summary.unconnected_pairs, 0);
    assert_eq!(summary.drc_violations, 0);
    let drc = check_board_drc(&board);
    assert!(
        drc.passed,
        "issue #71 repro must pass full DRC with 0 current_capacity/voltage_clearance errors: {:?}",
        drc.violations
    );
}

fn rect_pad_fp(w_nm: i64, h_nm: i64) -> FootprintSpec {
    custom_fp(vec![PadDef {
        name: "1".into(),
        kind: PadKind::Smd,
        shape: PadShape::Rect {
            width: w_nm,
            height: h_nm,
        },
        pos: Pt::new(0, 0),
        rot_deg: 0.0,
        drill_nm: None,
        drill_size_nm: None,
        layers: vec!["F.Cu".into(), "F.Mask".into()],
        mask_margin_nm: None,
        paste_margin_nm: None,
    }])
}

fn build_offgrid_pofv_board(pad_h_nm: i64, in2_corridor_top_mm: f64) -> BoardIr {
    let mut footprints = BTreeMap::new();
    footprints.insert("P_RECT".into(), rect_pad_fp(um(250.0), pad_h_nm));
    footprints.insert("P_SM".into(), term_fp(um(600.0), &["F.Cu", "F.Mask"]));

    let mut net_classes = BTreeMap::new();
    net_classes.insert(
        "Power".into(),
        NetClass {
            name: "Power".into(),
            track_width_nm: um(220.0),
            clearance_nm: um(102.0),
            via_dia_nm: um(300.0),
            via_drill_nm: um(150.0),
            diff_pair_width_nm: None,
            diff_pair_gap_nm: None,
            via_layers: None,
            max_current_ma: None,
            max_temp_rise_c: None,
            voltage_v: None,
            min_voltage_v: None,
        },
    );
    let mut nets = BTreeMap::new();
    nets.insert(
        "PWR".into(),
        NetDef {
            class: "Power".into(),
            ..Default::default()
        },
    );
    nets.insert(
        "SIG".into(),
        NetDef {
            class: "Default".into(),
            ..Default::default()
        },
    );

    let spec = BoardSpec {
        name: "offgrid_pofv".into(),
        outline: rect_pts(0.0, 0.0, 16.0, 14.0),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_plane("In1.Cu"),
            layer_sig("In2.Cu", None),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints,
        placements: vec![
            place_1pin("U3", "P_RECT", (7.25, 7.3625), Side::Top, "SIG"),
            place_1pin("U4", "P_SM", (10.0, 10.5), Side::Top, "SIG"),
            place_1pin("P1", "P_SM", (4.0, 7.05), Side::Top, "PWR"),
            place_1pin("P2", "P_SM", (11.0, 7.05), Side::Top, "PWR"),
        ],
        keepouts: vec![
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["F.Cu".into(), "B.Cu".into()],
                poly: rect_pts(5.5, 1.0, 7.12, 13.0),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["F.Cu".into(), "B.Cu".into()],
                poly: rect_pts(7.38, 1.0, 9.0, 13.0),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["F.Cu".into(), "B.Cu".into()],
                poly: rect_pts(7.12, 1.0, 7.38, 7.01),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["F.Cu".into(), "B.Cu".into()],
                poly: rect_pts(7.12, 7.72, 7.38, 13.0),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::All,
                layers: vec!["In2.Cu".into()],
                poly: rect_pts(5.5, 0.0, 9.0, 6.90),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::All,
                layers: vec!["In2.Cu".into()],
                poly: rect_pts(5.5, in2_corridor_top_mm, 9.0, 14.0),
                max_height_nm: None,
            },
        ],
        net_classes,
        nets,
        rules: DesignRules {
            track_width_nm: um(95.0),
            clearance_nm: um(90.0),
            via_dia_nm: um(250.0),
            via_drill_nm: um(125.0),
            min_annular_ring_nm: um(50.0),
            hole_to_hole_nm: um(150.0),
            edge_clearance_nm: um(300.0),
            via_at_smd: true,
            ..Default::default()
        },
        ..Default::default()
    };
    BoardIr::from_spec(&spec).unwrap()
}

#[test]
fn issue73_offgrid_pofv_tight_corridor_routes_drc_clean() {
    let mut board = build_offgrid_pofv_board(um(700.0), 7.70);
    let summary = route_board_ir(
        &mut board,
        &RouteOptions {
            via_at_smd: Some(true),
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(summary.unconnected_pairs, 0);
    assert_eq!(summary.drc_violations, 0);
    let drc = check_board_drc(&board);
    assert!(
        drc.passed,
        "issue #73 offgrid POFV tight corridor must pass DRC: {:?}",
        drc.violations
    );
}

#[test]
fn issue73_small_pad_offgrid_pofv_detours_wide_inner_track() {
    // 250x250 um pad pins the POFV via at (7.25, 7.3625), so PWR must detour through y > 7.70 on In2.Cu.
    let mut board = build_offgrid_pofv_board(um(250.0), 8.20);
    let summary = route_board_ir(
        &mut board,
        &RouteOptions {
            via_at_smd: Some(true),
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(summary.unconnected_pairs, 0);
    assert_eq!(summary.drc_violations, 0);
    let drc = check_board_drc(&board);
    assert!(
        drc.passed,
        "small-pad offgrid POFV must pass DRC by detouring wide inner track: {:?}",
        drc.violations
    );
}

#[test]
fn high_voltage_48v_separates_b2_b4_and_handles_swing_and_nonet_pour() {
    let mut footprints = BTreeMap::new();
    footprints.insert("P1".into(), term_fp(mm(0.8), &["F.Cu", "F.Mask"]));

    let mut nets = BTreeMap::new();
    nets.insert(
        "HV".into(),
        NetDef {
            voltage_v: Some(48.0),
            ..Default::default()
        },
    );
    nets.insert(
        "SWING".into(),
        NetDef {
            min_voltage_v: Some(-12.0),
            voltage_v: Some(12.0),
            ..Default::default()
        },
    );
    nets.insert(
        "POS12".into(),
        NetDef {
            voltage_v: Some(12.0),
            ..Default::default()
        },
    );
    nets.insert(
        "SIG".into(),
        NetDef {
            voltage_v: Some(0.0),
            ..Default::default()
        },
    );

    let spec = BoardSpec {
        name: "hv48".into(),
        outline: rect_pts(0.0, 0.0, 24.0, 18.0),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_plane("In1.Cu"),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints,
        placements: vec![
            place_1pin("U1", "P1", (4.0, 6.0), Side::Top, "HV"),
            place_1pin("U2", "P1", (20.0, 6.0), Side::Top, "HV"),
            place_1pin("U3", "P1", (4.0, 12.0), Side::Top, "SWING"),
            place_1pin("U4", "P1", (12.0, 12.0), Side::Top, "POS12"),
            place_1pin("U5", "P1", (12.0, 15.0), Side::Top, "SIG"),
        ],
        pours: vec![PourSpec {
            name: "NONET_PLANE".into(),
            net: String::new(),
            layer: "In1.Cu".into(),
            outline: rect_pts(1.0, 1.0, 23.0, 17.0),
            ..Default::default()
        }],
        nets,
        rules: DesignRules {
            track_width_nm: um(120.0),
            clearance_nm: um(80.0),
            via_dia_nm: um(300.0),
            via_drill_nm: um(150.0),
            min_annular_ring_nm: um(75.0),
            hole_to_hole_nm: um(200.0),
            edge_clearance_nm: um(300.0),
            ..Default::default()
        },
        ..Default::default()
    };

    let mut board = BoardIr::from_spec(&spec).unwrap();
    let vboard = to_viahop_board(&board, &HashSet::new(), None).unwrap();
    let hv = &vboard.nets[vboard.net_name_to_id["HV"]].rules;
    let swing = &vboard.nets[vboard.net_name_to_id["SWING"]].rules;
    let pos12 = &vboard.nets[vboard.net_name_to_id["POS12"]].rules;

    // 48V: B2 = 600um (pad clearance), B4 = 130um (via_wire / via_via with tented vias).
    assert!(
        hv.clearance >= 600.0 - 1e-3 && hv.smd_smd >= 600.0 - 1e-3,
        "HV pad clearance must use B2 (>=600um): {:?}",
        hv
    );
    assert!(
        (hv.via_wire - 130.0).abs() < 1e-3 && (hv.via_via - 130.0).abs() < 1e-3,
        "HV via_wire/via_via must use B4 (130um) without B2 clobbering: {:?}",
        hv
    );
    // SWING (-12..12V) vs POS12 (+12V) has dV=24V (B2=100um) even though both peak at 12V.
    assert!(
        swing.clearance >= 100.0 - 1e-3 && pos12.clearance >= 100.0 - 1e-3,
        "equal-peak swinging nets must both receive 24V B2 floor: swing={}, pos12={}",
        swing.clearance,
        pos12.clearance
    );

    // Also verify routing HV next to no-net plane pour passes full DRC.
    let summary = route_board_ir(&mut board, &RouteOptions::default()).unwrap();
    assert_eq!(summary.unconnected_pairs, 0);
    assert_eq!(summary.drc_violations, 0);
    let drc = check_board_drc(&board);
    assert!(drc.passed, "HV board DRC failed: {:?}", drc.violations);
}

#[test]
fn diff_pair_current_voltage_and_npth_tuning_match_drc() {
    let layer_t = |name: &str, kind: LayerKind, side: Option<Side>, thickness_nm: i64| LayerDef {
        name: name.into(),
        kind,
        side,
        thickness_nm: Some(thickness_nm),
    };
    let mut footprints = BTreeMap::new();
    footprints.insert(
        "PAIR_HDR".into(),
        custom_fp(vec![
            PadDef {
                name: "1".into(),
                kind: PadKind::Smd,
                shape: PadShape::Rect {
                    width: um(400.0),
                    height: um(500.0),
                },
                pos: Pt::new(0, um(600.0)),
                rot_deg: 0.0,
                drill_nm: None,
                drill_size_nm: None,
                layers: vec!["F.Cu".into(), "F.Mask".into()],
                mask_margin_nm: None,
                paste_margin_nm: None,
            },
            PadDef {
                name: "2".into(),
                kind: PadKind::Smd,
                shape: PadShape::Rect {
                    width: um(400.0),
                    height: um(500.0),
                },
                pos: Pt::new(0, um(-600.0)),
                rot_deg: 0.0,
                drill_nm: None,
                drill_size_nm: None,
                layers: vec!["F.Cu".into(), "F.Mask".into()],
                mask_margin_nm: None,
                paste_margin_nm: None,
            },
        ]),
    );
    footprints.insert("P1".into(), term_fp(um(600.0), &["F.Cu", "F.Mask"]));
    footprints.insert(
        "MH".into(),
        custom_fp(vec![PadDef {
            name: "1".into(),
            kind: PadKind::Npth,
            shape: PadShape::Circle {
                diameter: um(1000.0),
            },
            pos: Pt::new(0, 0),
            rot_deg: 0.0,
            drill_nm: Some(um(1000.0)),
            drill_size_nm: None,
            layers: Vec::new(),
            mask_margin_nm: None,
            paste_margin_nm: None,
        }]),
    );

    let mut nets = BTreeMap::new();
    nets.insert(
        "DP_P".into(),
        NetDef {
            max_current_ma: Some(1200.0),
            voltage_v: Some(48.0),
            ..Default::default()
        },
    );
    nets.insert(
        "DP_N".into(),
        NetDef {
            max_current_ma: Some(1200.0),
            voltage_v: Some(0.0),
            ..Default::default()
        },
    );
    nets.insert(
        "MG_A".into(),
        NetDef {
            voltage_v: Some(48.0),
            ..Default::default()
        },
    );
    nets.insert(
        "MG_B".into(),
        NetDef {
            voltage_v: Some(48.0),
            ..Default::default()
        },
    );

    let spec = BoardSpec {
        name: "dp_curr_volt_npth".into(),
        outline: rect_pts(0.0, 0.0, 30.0, 20.0),
        layers: vec![
            layer_t("F.Cu", LayerKind::Signal, Some(Side::Top), 35_000),
            layer_t("In1.Cu", LayerKind::Signal, None, 17_500),
            layer_t("In2.Cu", LayerKind::Plane, None, 17_500),
            layer_t("B.Cu", LayerKind::Signal, Some(Side::Bottom), 35_000),
        ],
        footprints,
        placements: vec![
            place_2pin("J1", "PAIR_HDR", (4.0, 6.0), 0.0, Side::Top, "DP_P", "DP_N"),
            place_2pin(
                "J2",
                "PAIR_HDR",
                (22.0, 6.0),
                0.0,
                Side::Top,
                "DP_P",
                "DP_N",
            ),
            place_1pin("U1", "P1", (4.0, 14.0), Side::Top, "MG_A"),
            place_1pin("U2", "P1", (16.0, 14.0), Side::Top, "MG_A"),
            place_1pin("U3", "P1", (4.0, 17.0), Side::Top, "MG_B"),
            place_1pin("U4", "P1", (24.0, 17.0), Side::Top, "MG_B"),
            // NPTH mounting hole placed above the MG_A straight line so tuning meanders pass near it.
            place_1pin("H1", "MH", (10.0, 15.05), Side::Top, ""),
        ],
        nets,
        constraints: Constraints {
            diff_pairs: vec![DiffPairRule {
                name: "DP".into(),
                pos_net: "DP_P".into(),
                neg_net: "DP_N".into(),
                width_nm: Some(um(100.0)),
                gap_nm: Some(um(100.0)),
                gap_tolerance_nm: None,
                max_uncoupled_nm: Some(mm(4.0)),
                max_skew_nm: Some(um(500.0)),
                from_refdes: None,
                to_refdes: Vec::new(),
                target_zdiff_ohm: None,
                zdiff_tolerance_pct: None,
                layers: Vec::new(),
                ref_layers: Vec::new(),
                check_ref_plane: false,
            }],
            match_groups: vec![MatchGroupRule {
                name: "MG".into(),
                nets: vec!["MG_A".into(), "MG_B".into()],
                tolerance_nm: um(200.0),
                target_nm: None,
                ..Default::default()
            }],
            ..Default::default()
        },
        rules: DesignRules {
            track_width_nm: um(100.0),
            clearance_nm: um(100.0),
            via_dia_nm: um(300.0),
            via_drill_nm: um(150.0),
            min_annular_ring_nm: um(75.0),
            hole_to_hole_nm: um(200.0),
            hole_clearance_nm: Some(um(150.0)),
            edge_clearance_nm: um(300.0),
            ..Default::default()
        },
        ..Default::default()
    };

    let mut board = BoardIr::from_spec(&spec).unwrap();
    let summary = route_board_ir(&mut board, &RouteOptions::default()).unwrap();
    assert_eq!(summary.unconnected_pairs, 0);
    assert_eq!(summary.drc_violations, 0);
    let drc = check_board_drc(&board);
    assert!(
        drc.passed,
        "diff-pair with current+voltage and 48V tuning near NPTH must pass DRC: {:?}",
        drc.violations
    );
    assert_eq!(
        drc.violations
            .iter()
            .filter(|v| matches!(
                v.kind,
                ViolationKind::DiffPairGap
                    | ViolationKind::CurrentCapacity
                    | ViolationKind::VoltageClearance
            ))
            .count(),
        0
    );
}

#[test]
fn step2_pofv_skips_unmovable_first_via_and_fixes_second_via() {
    // Cluster 1 at y=4.0: tiny 250um unmovable pad with PWR1 detour blocked (unmovable).
    // Cluster 2 at y=10.0: 700um movable pad with PWR2 tight corridor (must still be fixed!).
    let mut footprints = BTreeMap::new();
    footprints.insert("P_TINY".into(), rect_pad_fp(um(250.0), um(250.0)));
    footprints.insert("P_LARGE".into(), rect_pad_fp(um(250.0), um(700.0)));
    footprints.insert("P_SM".into(), term_fp(um(600.0), &["F.Cu", "F.Mask"]));

    let mut net_classes = BTreeMap::new();
    net_classes.insert(
        "Power".into(),
        NetClass {
            name: "Power".into(),
            track_width_nm: um(220.0),
            clearance_nm: um(102.0),
            via_dia_nm: um(300.0),
            via_drill_nm: um(150.0),
            diff_pair_width_nm: None,
            diff_pair_gap_nm: None,
            via_layers: None,
            max_current_ma: None,
            max_temp_rise_c: None,
            voltage_v: None,
            min_voltage_v: None,
        },
    );
    let mut nets = BTreeMap::new();
    for pwr in ["PWR1", "PWR2"] {
        nets.insert(
            pwr.into(),
            NetDef {
                class: "Power".into(),
                ..Default::default()
            },
        );
    }
    for sig in ["SIG1", "SIG2"] {
        nets.insert(
            sig.into(),
            NetDef {
                class: "Default".into(),
                ..Default::default()
            },
        );
    }

    let spec = BoardSpec {
        name: "two_pofv_clusters".into(),
        outline: rect_pts(0.0, 0.0, 16.0, 16.0),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_plane("In1.Cu"),
            layer_sig("In2.Cu", None),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints,
        placements: vec![
            // Cluster 1 (y=4.0): tiny unmovable pad
            place_1pin("U1", "P_TINY", (7.25, 4.3625), Side::Top, "SIG1"),
            place_1pin("U1B", "P_SM", (10.0, 2.0), Side::Top, "SIG1"),
            place_1pin("P1A", "P_SM", (4.0, 4.05), Side::Top, "PWR1"),
            place_1pin("P1B", "P_SM", (11.0, 4.05), Side::Top, "PWR1"),
            // Cluster 2 (y=11.0): movable large pad
            place_1pin("U2", "P_LARGE", (7.25, 11.3625), Side::Top, "SIG2"),
            place_1pin("U2B", "P_SM", (10.0, 14.0), Side::Top, "SIG2"),
            place_1pin("P2A", "P_SM", (4.0, 11.05), Side::Top, "PWR2"),
            place_1pin("P2B", "P_SM", (11.0, 11.05), Side::Top, "PWR2"),
        ],
        keepouts: vec![
            // Block F.Cu/B.Cu around U1 & U2 and pinch In2.Cu corridors at both clusters.
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["F.Cu".into(), "B.Cu".into()],
                poly: rect_pts(5.5, 0.5, 7.12, 15.5),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["F.Cu".into(), "B.Cu".into()],
                poly: rect_pts(7.38, 0.5, 9.0, 15.5),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["F.Cu".into(), "B.Cu".into()],
                poly: rect_pts(7.12, 0.5, 7.38, 4.01),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["F.Cu".into(), "B.Cu".into()],
                poly: rect_pts(7.12, 4.72, 7.38, 11.01),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["F.Cu".into(), "B.Cu".into()],
                poly: rect_pts(7.12, 11.72, 7.38, 15.5),
                max_height_nm: None,
            },
            // Cluster 1 In2.Cu corridor too tight for PWR1 + U1 via, forcing unresolvable conflict on SIG1/PWR1.
            Keepout {
                kind: KeepoutKind::All,
                layers: vec!["In2.Cu".into()],
                poly: rect_pts(5.5, 0.0, 9.0, 3.85),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::All,
                layers: vec!["In2.Cu".into()],
                poly: rect_pts(5.5, 4.25, 9.0, 10.90),
                max_height_nm: None,
            },
            // Cluster 2 In2.Cu corridor allows U2 POFV nudge inside 700um pad.
            Keepout {
                kind: KeepoutKind::All,
                layers: vec!["In2.Cu".into()],
                poly: rect_pts(5.5, 11.70, 9.0, 16.0),
                max_height_nm: None,
            },
        ],
        net_classes,
        nets,
        rules: DesignRules {
            track_width_nm: um(95.0),
            clearance_nm: um(90.0),
            via_dia_nm: um(250.0),
            via_drill_nm: um(125.0),
            min_annular_ring_nm: um(50.0),
            hole_to_hole_nm: um(150.0),
            edge_clearance_nm: um(300.0),
            via_at_smd: true,
            ..Default::default()
        },
        ..Default::default()
    };

    let mut board = BoardIr::from_spec(&spec).unwrap();
    let _summary = route_board_ir(
        &mut board,
        &RouteOptions {
            via_at_smd: Some(true),
            ..Default::default()
        },
    )
    .unwrap();
    let drc = check_board_drc(&board);
    let cluster2_viols: Vec<_> = drc
        .violations
        .iter()
        .filter(|v| {
            v.net_a == "SIG2" || v.net_a == "PWR2" || v.net_b == "SIG2" || v.net_b == "PWR2"
        })
        .collect();
    assert!(
        cluster2_viols.is_empty(),
        "Step 2 must not starve on Cluster 1 and must fix Cluster 2: {:?}",
        cluster2_viols
    );
}

#[test]
fn reroute_ignored_locked_via_and_stale_signal_pour_summary_accuracy() {
    let mut footprints = BTreeMap::new();
    footprints.insert("P1".into(), term_fp(mm(0.8), &["F.Cu", "F.Mask"]));

    let spec = BoardSpec {
        name: "reroute_stale_pour".into(),
        outline: rect_pts(0.0, 0.0, 20.0, 15.0),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints,
        placements: vec![
            place_1pin("U1", "P1", (3.0, 5.0), Side::Top, "SIG"),
            place_1pin("U2", "P1", (15.0, 5.0), Side::Top, "SIG"),
            place_1pin("U3", "P1", (3.0, 10.0), Side::Top, "IGN"),
            place_1pin("U4", "P1", (15.0, 10.0), Side::Top, "IGN"),
        ],
        rules: DesignRules {
            track_width_nm: um(150.0),
            clearance_nm: um(150.0),
            via_dia_nm: um(300.0),
            via_drill_nm: um(150.0),
            min_annular_ring_nm: um(75.0),
            hole_to_hole_nm: um(200.0),
            edge_clearance_nm: um(300.0),
            ..Default::default()
        },
        ..Default::default()
    };

    let mut board = BoardIr::from_spec(&spec).unwrap();
    // Pre-existing locked via on SIG (must remain locked!).
    board.vias.push(Via {
        net: "SIG".into(),
        pos: Pt::new(mm(9.0), mm(3.0)),
        diameter: um(300.0),
        drill: um(150.0),
        layers: ("F.Cu".into(), "B.Cu".into()),
        locked: true,
        tented: true,
    });
    // Unlocked IGN tracks violating clearance against each other / pads.
    board.tracks.push(Track {
        net: "IGN".into(),
        layer: "F.Cu".into(),
        a: Pt::new(mm(3.0), mm(10.0)),
        b: Pt::new(mm(15.0), mm(10.0)),
        width: um(150.0),
        locked: false,
    });
    board.tracks.push(Track {
        net: "OTHER_IGN".into(),
        layer: "F.Cu".into(),
        a: Pt::new(mm(6.0), mm(10.05)),
        b: Pt::new(mm(12.0), mm(10.05)),
        width: um(150.0),
        locked: false,
    });
    // Stale signal-layer filled pour on F.Cu across the SIG route path.
    board.filled_pours.push(FilledPour {
        net: "GND".into(),
        layer: "F.Cu".into(),
        priority: 0,
        polys: vec![PourPoly {
            outer: rect_pts(1.0, 1.0, 19.0, 14.0),
            holes: Vec::new(),
        }],
    });

    let cfg = RouteOptions {
        reroute_nets: Some(HashSet::from(["SIG".into()])),
        ignored_nets: HashSet::from(["IGN".into(), "OTHER_IGN".into()]),
        ..Default::default()
    };
    let summary = route_board_ir(&mut board, &cfg).unwrap();
    assert_eq!(summary.unconnected_pairs, 0);
    assert_eq!(
        summary.drc_violations, 0,
        "ignored nets and stale signal pours must not inflate summary.drc_violations"
    );
    assert!(
        board
            .vias
            .iter()
            .any(|v| v.net == "SIG" && v.pos == Pt::new(mm(9.0), mm(3.0)) && v.locked),
        "pre-existing locked via must remain locked"
    );
    assert_eq!(
        board.filled_pours.len(),
        1,
        "stale signal-layer filled_pours must be restored after conflict resolution"
    );
}

fn wson10_04mm_fp() -> FootprintSpec {
    let mut pads = Vec::new();
    for i in 0..5 {
        let y = um(-800.0 + (i as f64) * 400.0);
        pads.push(PadDef {
            name: format!("{}", i + 1),
            kind: PadKind::Smd,
            shape: PadShape::RoundRect {
                width: um(450.0),
                height: um(220.0),
                corner_radius: um(40.0),
            },
            pos: Pt::new(um(-900.0), y),
            rot_deg: 0.0,
            drill_nm: None,
            drill_size_nm: None,
            layers: vec!["F.Cu".into(), "F.Mask".into()],
            mask_margin_nm: None,
            paste_margin_nm: None,
        });
        pads.push(PadDef {
            name: format!("{}", 10 - i),
            kind: PadKind::Smd,
            shape: PadShape::RoundRect {
                width: um(450.0),
                height: um(220.0),
                corner_radius: um(40.0),
            },
            pos: Pt::new(um(900.0), y),
            rot_deg: 0.0,
            drill_nm: None,
            drill_size_nm: None,
            layers: vec!["F.Cu".into(), "F.Mask".into()],
            mask_margin_nm: None,
            paste_margin_nm: None,
        });
    }
    custom_fp(pads)
}

fn build_issue83_6layer_board(
    pwr_track_width_override_nm: Option<i64>,
    block_fcu: bool,
    block_bcu: bool,
) -> BoardIr {
    let layer_t = |name: &str, kind: LayerKind, side: Option<Side>, thickness_nm: i64| LayerDef {
        name: name.into(),
        kind,
        side,
        thickness_nm: Some(thickness_nm),
    };
    let mut footprints = BTreeMap::new();
    footprints.insert("WSON10".into(), wson10_04mm_fp());
    footprints.insert("P1".into(), term_fp(mm(0.6), &["F.Cu", "F.Mask"]));

    let mut net_classes = BTreeMap::new();
    if let Some(w_nm) = pwr_track_width_override_nm {
        net_classes.insert(
            "PwrWide".into(),
            NetClass {
                name: "PwrWide".into(),
                track_width_nm: w_nm,
                clearance_nm: um(80.0),
                via_dia_nm: um(300.0),
                via_drill_nm: um(150.0),
                diff_pair_width_nm: None,
                diff_pair_gap_nm: None,
                via_layers: None,
                max_current_ma: Some(500.0),
                max_temp_rise_c: None,
                voltage_v: None,
                min_voltage_v: None,
            },
        );
    }

    let mut nets = BTreeMap::new();
    nets.insert(
        "PWR_500".into(),
        NetDef {
            class: if pwr_track_width_override_nm.is_some() {
                "PwrWide".into()
            } else {
                "Default".into()
            },
            max_current_ma: Some(500.0),
            ..Default::default()
        },
    );

    let mut u1_nets = BTreeMap::new();
    u1_nets.insert("1".into(), "PWR_500".into());
    u1_nets.insert("2".into(), "BLK_PAD".into());
    u1_nets.insert("5".into(), "SIG_A".into());
    u1_nets.insert("6".into(), "SIG_B".into());

    let mut keepouts = Vec::new();
    if block_fcu {
        keepouts.push(Keepout {
            kind: KeepoutKind::Track,
            layers: vec!["F.Cu".into()],
            poly: rect_pts(9.0, 0.0, 11.0, 14.0),
            max_height_nm: None,
        });
    }
    if block_bcu {
        keepouts.push(Keepout {
            kind: KeepoutKind::Track,
            layers: vec!["B.Cu".into()],
            poly: rect_pts(9.0, 0.0, 11.0, 14.0),
            max_height_nm: None,
        });
    }

    let spec = BoardSpec {
        name: "issue83_6layer".into(),
        outline: rect_pts(0.0, 0.0, 22.0, 14.0),
        layers: vec![
            layer_t("F.Cu", LayerKind::Signal, Some(Side::Top), 35_000),
            layer_t("In1.Cu", LayerKind::Plane, None, 17_500),
            layer_t("In2.Cu", LayerKind::Signal, None, 17_500),
            layer_t("In3.Cu", LayerKind::Plane, None, 17_500),
            layer_t("In4.Cu", LayerKind::Signal, None, 17_500),
            layer_t("B.Cu", LayerKind::Signal, Some(Side::Bottom), 35_000),
        ],
        footprints,
        placements: vec![
            Placement {
                refdes: "U1".into(),
                footprint: "WSON10".into(),
                pos: Pt::new(mm(5.0), mm(7.0)),
                side: Side::Top,
                locked: true,
                pin_nets: u1_nets,
                ..Default::default()
            },
            place_1pin("J1", "P1", (17.0, 7.0), Side::Top, "PWR_500"),
            place_1pin("J2", "P1", (17.0, 9.0), Side::Top, "SIG_A"),
            place_1pin("J3", "P1", (17.0, 5.0), Side::Top, "SIG_B"),
        ],
        keepouts,
        net_classes,
        nets,
        rules: DesignRules {
            track_width_nm: um(120.0),
            clearance_nm: um(80.0),
            via_dia_nm: um(300.0),
            via_drill_nm: um(150.0),
            min_annular_ring_nm: um(75.0),
            hole_to_hole_nm: um(200.0),
            edge_clearance_nm: um(300.0),
            ..Default::default()
        },
        ..Default::default()
    };
    BoardIr::from_spec(&spec).unwrap()
}

#[test]
fn issue83_tight_pad_500ma_keeps_tracks_off_half_oz_inner_layers() {
    // F.Cu track keepout forces layer transition; PWR_500 must use 1oz B.Cu, not 0.5oz In2/In4.Cu.
    let mut board = build_issue83_6layer_board(None, true, false);
    let summary = route_board_ir(&mut board, &RouteOptions::default()).unwrap();
    assert_eq!(summary.unconnected_pairs, 0);

    let pwr_inner: Vec<_> = board
        .tracks
        .iter()
        .filter(|t| t.net == "PWR_500" && (t.layer == "In2.Cu" || t.layer == "In4.Cu"))
        .collect();
    assert!(
        pwr_inner.is_empty(),
        "tight-pad 500mA net at 120um must not route on 0.5oz inner layers: {pwr_inner:?}"
    );
    assert!(
        board
            .tracks
            .iter()
            .any(|t| t.net == "PWR_500" && t.layer == "B.Cu"),
        "PWR_500 should route on 1oz B.Cu when F.Cu corridor is blocked"
    );

    let drc = check_board_drc(&board);
    assert!(
        drc.passed,
        "tight-pad 500mA DRC failed: {:?}",
        drc.violations
    );
}

#[test]
fn issue83_manual_wide_netclass_keeps_half_oz_inner_layers_routable() {
    // Both F.Cu and B.Cu blocked in middle; 250um NetClass >= all_min_w allows 0.5oz In2/In4.Cu.
    let mut board = build_issue83_6layer_board(Some(um(250.0)), true, true);
    let summary = route_board_ir(&mut board, &RouteOptions::default()).unwrap();
    assert_eq!(summary.unconnected_pairs, 0);
    assert!(
        board
            .tracks
            .iter()
            .any(|t| t.net == "PWR_500" && (t.layer == "In2.Cu" || t.layer == "In4.Cu")),
        "manual track_width_nm >= all_min_w must keep 0.5oz inner layers available"
    );
    let drc = check_board_drc(&board);
    assert!(
        drc.passed,
        "manual wide NetClass DRC failed: {:?}",
        drc.violations
    );
}

#[test]
fn issue83_non_contiguous_active_layers_respect_inner_layer_via_obstacles() {
    let mut board = build_issue83_6layer_board(None, true, false);
    if let Some(j1) = board.placements.iter_mut().find(|p| p.refdes == "J1") {
        j1.side = Side::Bottom;
    }
    board.keepouts.push(Keepout {
        kind: KeepoutKind::Track,
        layers: vec!["B.Cu".into()],
        poly: rect_pts(0.0, 0.0, 6.6, 14.0),
        max_height_nm: None,
    });
    for (y0, y1) in [(0.0, 4.8), (9.2, 14.0)] {
        board.keepouts.push(Keepout {
            kind: KeepoutKind::Via,
            layers: vec!["F.Cu".into()],
            poly: rect_pts(6.5, y0, 9.2, y1),
            max_height_nm: None,
        });
    }
    board.footprints.insert(
        "SM_INNER".into(),
        term_fp(mm(0.6), &["In2.Cu"]).resolve("SM_INNER").unwrap(),
    );
    board.footprints.insert(
        "SM_IN4".into(),
        term_fp(mm(0.6), &["In4.Cu"]).resolve("SM_IN4").unwrap(),
    );
    // Force F.Cu->B.Cu transition into [6.6..9.0] x [4.8..9.2] across all four In2.Cu obstacles.
    board.placements.push(place_1pin(
        "IN2_A",
        "SM_INNER",
        (7.0, 2.0),
        Side::Top,
        "LOCKED_IN2",
    ));
    board.placements.push(place_1pin(
        "IN2_B",
        "SM_INNER",
        (7.0, 12.0),
        Side::Top,
        "LOCKED_IN2",
    ));
    board.placements.push(place_1pin(
        "IN4_A",
        "SM_IN4",
        (12.5, 5.6),
        Side::Top,
        "LOCKED_IN2",
    ));
    board.tracks.push(Track {
        net: "LOCKED_IN2".into(),
        layer: "In2.Cu".into(),
        a: Pt::new(mm(7.0), mm(2.0)),
        b: Pt::new(mm(7.0), mm(12.0)),
        width: um(150.0),
        locked: true,
    });
    board.tracks.push(Track {
        net: "LOCKED_IN2".into(),
        layer: "In2.Cu".into(),
        a: Pt::new(mm(7.0), mm(5.6)),
        b: Pt::new(mm(7.6), mm(5.6)),
        width: um(150.0),
        locked: true,
    });
    board.tracks.push(Track {
        net: "LOCKED_IN2".into(),
        layer: "In4.Cu".into(),
        a: Pt::new(mm(12.5), mm(5.6)),
        b: Pt::new(mm(7.6), mm(5.6)),
        width: um(150.0),
        locked: true,
    });
    board.vias.push(Via {
        net: "LOCKED_IN2".into(),
        pos: Pt::new(mm(7.6), mm(5.6)),
        diameter: um(300.0),
        drill: um(150.0),
        layers: ("In2.Cu".into(), "In4.Cu".into()),
        locked: true,
        tented: true,
    });
    board.keepouts.push(Keepout {
        kind: KeepoutKind::Via,
        layers: vec!["In2.Cu".into()],
        poly: rect_pts(7.4, 6.5, 8.1, 7.5),
        max_height_nm: None,
    });
    board.placements.push(place_1pin(
        "IN2_PAD",
        "SM_INNER",
        (8.1, 8.3),
        Side::Top,
        "IGN_IN2",
    ));

    let summary = route_board_ir(
        &mut board,
        &RouteOptions {
            ignored_nets: HashSet::from(["IGN_IN2".into(), "LOCKED_IN2".into()]),
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(summary.unconnected_pairs, 0);
    assert!(
        board
            .vias
            .iter()
            .any(|v| v.net == "PWR_500" && v.pos.x >= mm(6.5) && v.pos.x <= mm(9.2)),
        "PWR_500 transition via should sit inside forced corridor: {:?}",
        board.vias
    );

    let drc = check_board_drc(&board);
    assert!(
        drc.passed,
        "non-contiguous [F.Cu, B.Cu] vias must respect In2.Cu obstacles: {:?}",
        drc.violations
    );
}

#[test]
fn issue83_tht_plus_tight_smd_keeps_500ma_off_half_oz_inner_layers() {
    let mut board = build_issue83_6layer_board(None, true, false);
    let tht_fp = FootprintSpec::Custom {
        pads: vec![PadDef {
            name: "1".into(),
            kind: PadKind::Tht,
            shape: PadShape::Circle { diameter: mm(1.2) },
            pos: Pt::new(0, 0),
            rot_deg: 0.0,
            drill_nm: Some(mm(0.7)),
            drill_size_nm: None,
            layers: vec!["*.Cu".into(), "*.Mask".into()],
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
    }
    .resolve("THT1")
    .unwrap();
    board.footprints.insert("THT1".into(), tht_fp);
    if let Some(j1) = board.placements.iter_mut().find(|p| p.refdes == "J1") {
        j1.footprint = "THT1".into();
    }

    let summary = route_board_ir(&mut board, &RouteOptions::default()).unwrap();
    assert_eq!(summary.unconnected_pairs, 0);
    assert!(
        board
            .tracks
            .iter()
            .all(|t| t.net != "PWR_500" || (t.layer != "In2.Cu" && t.layer != "In4.Cu")),
        "THT + tight SMD 500mA net must keep tracks off 0.5oz inner layers: {:?}",
        board.tracks
    );
    let drc = check_board_drc(&board);
    assert!(
        drc.passed,
        "THT + tight SMD DRC failed: {:?}",
        drc.violations
    );
}

#[test]
fn issue83_asymmetric_600ma_picks_bcu_width_and_excludes_half_oz_inner() {
    let mut board = build_issue83_6layer_board(None, true, false);
    // 0.5mm-pitch SMD pads (280um tall, 500um pitch -> 220um gap) allows 1oz B.Cu (~128.3um) but not 0.5oz In2/In4 (~210.3um).
    let pitch05_fp = FootprintSpec::Custom {
        pads: vec![
            PadDef {
                name: "1".into(),
                kind: PadKind::Smd,
                shape: PadShape::RoundRect {
                    width: um(450.0),
                    height: um(280.0),
                    corner_radius: um(40.0),
                },
                pos: Pt::new(um(-900.0), um(-250.0)),
                rot_deg: 0.0,
                drill_nm: None,
                drill_size_nm: None,
                layers: vec!["F.Cu".into(), "F.Mask".into()],
                mask_margin_nm: None,
                paste_margin_nm: None,
            },
            PadDef {
                name: "2".into(),
                kind: PadKind::Smd,
                shape: PadShape::RoundRect {
                    width: um(450.0),
                    height: um(280.0),
                    corner_radius: um(40.0),
                },
                pos: Pt::new(um(-900.0), um(250.0)),
                rot_deg: 0.0,
                drill_nm: None,
                drill_size_nm: None,
                layers: vec!["F.Cu".into(), "F.Mask".into()],
                mask_margin_nm: None,
                paste_margin_nm: None,
            },
        ],
        courtyard: Vec::new(),
        graphics: Vec::new(),
        keepouts: Vec::new(),
        models: Vec::new(),
        pin_types: Default::default(),
        pin_names: BTreeMap::new(),
        height_nm: None,
        cpl_offset_nm: None,
        via_at_smd: None,
    }
    .resolve("PITCH05")
    .unwrap();
    board.footprints.insert("PITCH05".into(), pitch05_fp);
    if let Some(u1) = board.placements.iter_mut().find(|p| p.refdes == "U1") {
        u1.footprint = "PITCH05".into();
        u1.pin_nets = BTreeMap::from([
            ("1".into(), "PWR_600".into()),
            ("2".into(), "BLK_PAD".into()),
        ]);
    }
    board
        .placements
        .retain(|p| p.refdes != "J2" && p.refdes != "J3");
    if let Some(j1) = board.placements.iter_mut().find(|p| p.refdes == "J1") {
        j1.pin_nets = BTreeMap::from([("1".into(), "PWR_600".into())]);
    }
    board.nets.clear();
    board.nets.insert(
        "PWR_600".into(),
        NetDef {
            max_current_ma: Some(600.0),
            ..Default::default()
        },
    );

    let vboard = to_viahop_board(&board, &HashSet::new(), None).unwrap();
    let pwr_w = vboard.nets[vboard.net_name_to_id["PWR_600"]].rules.width;
    assert!(
        (125.0..=140.0).contains(&pwr_w),
        "expected B.Cu ~128.3um width for 600mA on 0.5mm pitch, got {pwr_w}um"
    );

    let summary = route_board_ir(&mut board, &RouteOptions::default()).unwrap();
    assert_eq!(summary.unconnected_pairs, 0);
    assert!(
        board
            .tracks
            .iter()
            .any(|t| t.net == "PWR_600" && t.layer == "B.Cu")
    );
    assert!(
        board
            .tracks
            .iter()
            .all(|t| t.net != "PWR_600" || (t.layer != "In2.Cu" && t.layer != "In4.Cu")),
        "600mA net must not route on 0.5oz inner layers: {:?}",
        board.tracks
    );
    let drc = check_board_drc(&board);
    assert!(
        drc.passed,
        "600mA asymmetric DRC failed: {:?}",
        drc.violations
    );
}

#[test]
fn issue83_reroute_nets_strips_illegal_inner_layer_track() {
    let mut board = build_issue83_6layer_board(None, true, false);
    let init = route_board_ir(&mut board, &RouteOptions::default()).unwrap();
    assert_eq!(init.unconnected_pairs, 0);

    board.tracks.retain(|t| t.net != "PWR_500");
    board.vias.retain(|v| v.net != "PWR_500");
    board.tracks.push(Track {
        net: "PWR_500".into(),
        layer: "In2.Cu".into(),
        a: Pt::new(mm(4.1), mm(6.2)),
        b: Pt::new(mm(17.0), mm(7.0)),
        width: um(120.0),
        locked: false,
    });

    let summary = route_board_ir(
        &mut board,
        &RouteOptions {
            reroute_nets: Some(HashSet::from(["PWR_500".into()])),
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(summary.unconnected_pairs, 0);
    assert!(
        board
            .tracks
            .iter()
            .all(|t| t.net != "PWR_500" || (t.layer != "In2.Cu" && t.layer != "In4.Cu")),
        "--reroute-nets must strip disallowed 0.5oz inner track: {:?}",
        board.tracks
    );
    assert!(
        board
            .tracks
            .iter()
            .any(|t| t.net == "PWR_500" && t.layer == "B.Cu")
    );
    let drc = check_board_drc(&board);
    assert!(
        drc.passed,
        "--reroute-nets tight-pad DRC failed: {:?}",
        drc.violations
    );
}

#[test]
fn issue83_preflight_catches_blocked_current_restricted_net() {
    // Both F.Cu and B.Cu blocked while 0.5oz In2/In4.Cu are open: preflight must flag PWR_500 as blocked.
    let board = build_issue83_6layer_board(None, true, true);
    let summary = run_preflight(&board, &HashSet::new()).unwrap();
    assert!(!summary.ok);
    assert!(
        summary.blocked_nets.iter().any(|b| b.net == "PWR_500"),
        "preflight must report PWR_500 blocked when only 0.5oz inner layers are open: {:?}",
        summary.blocked_nets
    );
}

#[test]
fn issue84_fine_pitch_wson_qfn_routes_via_at_smd_with_zero_drill_breakouts() {
    let mut footprints = BTreeMap::new();
    footprints.insert(
        "WSON10".into(),
        FootprintSpec::Qfn {
            pins_per_side: 3,
            pitch_nm: um(400.0),
            body_nm: um(2400.0),
            ep_nm: um(1000.0),
            ep_paste_grid: None,
            ep_paste_ratio: None,
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    footprints.insert("TERM".into(), term_fp(um(500.0), &["B.Cu", "B.Mask"]));

    let mut qfn_nets = BTreeMap::new();
    let mut placements = Vec::new();
    for pin in 1..=6 {
        let net = format!("SIG_{pin}");
        qfn_nets.insert(pin.to_string(), net.clone());
        let x = if pin <= 3 { 4.0 } else { 16.0 };
        let y = 5.0 + ((pin - 1) % 3) as f64 * 2.0;
        placements.push(place_1pin(
            &format!("J{pin}"),
            "TERM",
            (x, y),
            Side::Top,
            &net,
        ));
    }
    // Offset WSON by 37 um off any 50/100 um routing grid to provoke off-center grid snaps.
    placements.push(Placement {
        refdes: "U1".into(),
        footprint: "WSON10".into(),
        pos: Pt::new(mm(10.0) + um(37.0), mm(8.0) + um(19.0)),
        side: Side::Top,
        locked: true,
        pin_nets: qfn_nets,
        ..Default::default()
    });

    let spec = BoardSpec {
        name: "issue84_wson_pofv".into(),
        outline: rect_pts(0.0, 0.0, 20.0, 16.0),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints,
        placements,
        // Force POFV vias inside U1 pads by blocking F.Cu tracks right outside U1's pad perimeter.
        keepouts: vec![
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["F.Cu".into()],
                poly: rect_pts(6.5, 0.0, 8.45, 16.0),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["F.Cu".into()],
                poly: rect_pts(11.65, 0.0, 13.5, 16.0),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["F.Cu".into()],
                poly: rect_pts(8.45, 4.5, 11.65, 6.45),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["F.Cu".into()],
                poly: rect_pts(8.45, 9.65, 11.65, 11.5),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Via,
                layers: vec!["F.Cu".into(), "B.Cu".into()],
                poly: rect_pts(3.0, 4.0, 5.0, 12.0),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Via,
                layers: vec!["F.Cu".into(), "B.Cu".into()],
                poly: rect_pts(15.0, 4.0, 17.0, 12.0),
                max_height_nm: None,
            },
        ],
        rules: DesignRules {
            track_width_nm: um(100.0),
            clearance_nm: um(90.0),
            via_dia_nm: um(250.0),
            via_drill_nm: um(150.0),
            min_annular_ring_nm: um(50.0),
            hole_to_hole_nm: um(150.0),
            edge_clearance_nm: um(300.0),
            via_at_smd: true,
            ..Default::default()
        },
        ..Default::default()
    };

    let mut board = BoardIr::from_spec(&spec).unwrap();
    let summary = route_board_ir(
        &mut board,
        &RouteOptions {
            via_at_smd: Some(true),
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(summary.unconnected_pairs, 0);
    let pofv_vias = board
        .vias
        .iter()
        .filter(|v| {
            v.pos.x >= mm(8.45)
                && v.pos.x <= mm(11.65)
                && v.pos.y >= mm(6.45)
                && v.pos.y <= mm(9.65)
        })
        .count();
    assert!(
        pofv_vias >= 4,
        "expected POFV vias to be exercised inside WSON pads, got {pofv_vias} in {:?}",
        board.vias
    );
    let drc = check_board_drc(&board);
    assert!(
        drc.passed,
        "fine-pitch WSON/QFN POFV routing must have 0 drill breakouts: {:?}",
        drc.violations
    );
    assert!(
        drc.violations.iter().all(
            |v| v.kind != ViolationKind::ViaAtSmd || v.severity != boardc::drc::Severity::Error
        ),
        "unexpected ViaAtSmd error: {:?}",
        drc.violations
    );
}

#[test]
fn issue84_narrow_pad_below_via_drill_blocks_pofv_and_uses_dogbone() {
    let mut footprints = BTreeMap::new();
    footprints.insert("NARROW".into(), rect_pad_fp(um(120.0), um(600.0)));
    footprints.insert("BOT_PAD".into(), term_fp(um(500.0), &["B.Cu", "B.Mask"]));

    let spec = BoardSpec {
        name: "issue84_narrow_pad".into(),
        outline: rect_pts(0.0, 0.0, 20.0, 14.0),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints,
        placements: vec![
            place_1pin("U1", "NARROW", (5.0, 7.0), Side::Top, "SIG"),
            place_1pin("U2", "BOT_PAD", (15.0, 7.0), Side::Top, "SIG"),
        ],
        keepouts: vec![
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["F.Cu".into()],
                poly: rect_pts(6.5, 0.0, 13.5, 14.0),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Via,
                layers: vec!["F.Cu".into(), "B.Cu".into()],
                poly: rect_pts(14.0, 6.0, 16.0, 8.0),
                max_height_nm: None,
            },
        ],
        rules: DesignRules {
            track_width_nm: um(100.0),
            clearance_nm: um(100.0),
            via_dia_nm: um(250.0),
            via_drill_nm: um(150.0),
            min_annular_ring_nm: um(50.0),
            hole_to_hole_nm: um(150.0),
            edge_clearance_nm: um(300.0),
            via_at_smd: true,
            ..Default::default()
        },
        ..Default::default()
    };

    let mut board = BoardIr::from_spec(&spec).unwrap();
    let summary = route_board_ir(
        &mut board,
        &RouteOptions {
            via_at_smd: Some(true),
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(summary.unconnected_pairs, 0);
    assert!(
        board
            .vias
            .iter()
            .all(|v| v.pos.dist(Pt::new(mm(5.0), mm(7.0))) >= um(135.0) as f64),
        "router placed POFV via on 120 um pad with 150 um drill: {:?}",
        board.vias
    );
    let drc = check_board_drc(&board);
    assert!(
        drc.passed,
        "narrow pad dogbone route must pass DRC: {:?}",
        drc.violations
    );
}

#[test]
fn issue84_narrow_roundrect_and_circle_pofv_guard_and_mixed_blind_via_isolation() {
    // Part A: 140x600 um RoundRect + 140 um Circle pads with 150 um drill cannot fit POFV (tests full-pad keepout vs old 0.001 um spine bug).
    let rr_fp = custom_fp(vec![PadDef {
        name: "1".into(),
        kind: PadKind::Smd,
        shape: PadShape::RoundRect {
            width: um(140.0),
            height: um(600.0),
            corner_radius: um(20.0),
        },
        pos: Pt::new(0, 0),
        rot_deg: 0.0,
        drill_nm: None,
        drill_size_nm: None,
        layers: vec!["F.Cu".into(), "F.Mask".into()],
        mask_margin_nm: Some(0),
        paste_margin_nm: None,
    }]);
    let mut fps = BTreeMap::new();
    fps.insert("NARROW_RR".into(), rr_fp);
    fps.insert(
        "NARROW_CIRC".into(),
        term_fp(um(140.0), &["F.Cu", "F.Mask"]),
    );
    fps.insert("BOT_PAD".into(), term_fp(um(500.0), &["B.Cu", "B.Mask"]));

    let spec_a = BoardSpec {
        name: "narrow_rr_and_circle".into(),
        outline: rect_pts(0.0, 0.0, 20.0, 16.0),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints: fps,
        placements: vec![
            place_1pin("U1", "NARROW_RR", (5.0, 5.0), Side::Top, "SIG_RR"),
            place_1pin("U2", "BOT_PAD", (15.0, 5.0), Side::Top, "SIG_RR"),
            place_1pin("C1", "NARROW_CIRC", (5.0, 11.0), Side::Top, "SIG_CIRC"),
            place_1pin("C2", "BOT_PAD", (15.0, 11.0), Side::Top, "SIG_CIRC"),
        ],
        keepouts: vec![
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["F.Cu".into()],
                poly: rect_pts(7.0, 0.0, 13.0, 16.0),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Via,
                layers: vec!["F.Cu".into(), "B.Cu".into()],
                poly: rect_pts(14.0, 4.0, 16.0, 12.0),
                max_height_nm: None,
            },
        ],
        rules: DesignRules {
            track_width_nm: um(100.0),
            clearance_nm: um(100.0),
            via_dia_nm: um(250.0),
            via_drill_nm: um(150.0),
            min_annular_ring_nm: um(50.0),
            hole_to_hole_nm: um(150.0),
            edge_clearance_nm: um(300.0),
            via_at_smd: true,
            ..Default::default()
        },
        ..Default::default()
    };
    let mut board_a = BoardIr::from_spec(&spec_a).unwrap();
    let sum_a = route_board_ir(
        &mut board_a,
        &RouteOptions {
            via_at_smd: Some(true),
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(sum_a.unconnected_pairs, 0);
    let drc_a = check_board_drc(&board_a);
    assert!(
        drc_a.passed,
        "narrow RoundRect/Circle dogbone route failed DRC: {:?}",
        drc_a.violations
    );

    // Part B: mixed-via board (BIG 500/250 via + SMALL 200/100 via) does not over-block SMALL near BIG's narrow pad.
    let tight_fp = |w_um: f64, h_um: f64, shape: PadShape| FootprintSpec::Custom {
        pads: vec![PadDef {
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
        }],
        courtyard: vec![
            Pt::new(um(-w_um * 0.5 - 20.0), um(-h_um * 0.5 - 20.0)),
            Pt::new(um(w_um * 0.5 + 20.0), um(-h_um * 0.5 - 20.0)),
            Pt::new(um(w_um * 0.5 + 20.0), um(h_um * 0.5 + 20.0)),
            Pt::new(um(-w_um * 0.5 - 20.0), um(h_um * 0.5 + 20.0)),
        ],
        graphics: Vec::new(),
        keepouts: Vec::new(),
        models: Vec::new(),
        pin_types: Default::default(),
        pin_names: BTreeMap::new(),
        height_nm: None,
        cpl_offset_nm: None,
        via_at_smd: None,
    };
    let mut fps_b = BTreeMap::new();
    fps_b.insert(
        "NARROW_RR".into(),
        tight_fp(
            140.0,
            600.0,
            PadShape::Rect {
                width: um(140.0),
                height: um(600.0),
            },
        ),
    );
    fps_b.insert(
        "PAD240".into(),
        tight_fp(
            240.0,
            240.0,
            PadShape::Circle {
                diameter: um(240.0),
            },
        ),
    );
    fps_b.insert("BOT".into(), term_fp(um(500.0), &["B.Cu", "B.Mask"]));
    let spec_b = BoardSpec {
        name: "mixed_via_no_overblock".into(),
        outline: rect_pts(0.0, 0.0, 20.0, 14.0),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints: fps_b,
        placements: vec![
            place_1pin("U1", "NARROW_RR", (5.0, 7.0), Side::Top, "BIG"),
            place_1pin("U2", "BOT", (15.0, 7.0), Side::Top, "BIG"),
            place_1pin("S1", "PAD240", (5.35, 7.0), Side::Top, "SMALL"),
            place_1pin("S2", "BOT", (15.0, 9.0), Side::Top, "SMALL"),
        ],
        keepouts: vec![
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["F.Cu".into()],
                poly: rect_pts(7.0, 0.0, 13.0, 14.0),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["F.Cu".into()],
                poly: rect_pts(5.15, 6.2, 5.7, 7.8),
                max_height_nm: None,
            },
        ],
        net_classes: BTreeMap::from([(
            "BigClass".into(),
            NetClass {
                name: "BigClass".into(),
                track_width_nm: um(100.0),
                clearance_nm: um(90.0),
                via_dia_nm: um(500.0),
                via_drill_nm: um(250.0),
                diff_pair_width_nm: None,
                diff_pair_gap_nm: None,
                via_layers: None,
                max_current_ma: None,
                max_temp_rise_c: None,
                voltage_v: None,
                min_voltage_v: None,
            },
        )]),
        nets: BTreeMap::from([(
            "BIG".into(),
            NetDef {
                class: "BigClass".into(),
                ..Default::default()
            },
        )]),
        rules: DesignRules {
            track_width_nm: um(100.0),
            clearance_nm: um(90.0),
            via_dia_nm: um(200.0),
            via_drill_nm: um(100.0),
            min_annular_ring_nm: um(50.0),
            hole_to_hole_nm: um(150.0),
            edge_clearance_nm: um(300.0),
            via_at_smd: true,
            ..Default::default()
        },
        ..Default::default()
    };
    let mut board_b = BoardIr::from_spec(&spec_b).unwrap();
    let vb_b = to_viahop_board(&board_b, &HashSet::new(), Some(true)).unwrap();
    assert!(
        vb_b.keepouts
            .iter()
            .all(|k| k.kind != viahop::dsn::KeepoutKind::Via),
        "mixed-via board must skip upfront global Via keepout"
    );
    let sum_b = route_board_ir(
        &mut board_b,
        &RouteOptions {
            via_at_smd: Some(true),
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(sum_b.unconnected_pairs, 0);
    let drc_b = check_board_drc(&board_b);
    assert!(
        drc_b.passed,
        "mixed-via board failed DRC: {:?}",
        drc_b.violations
    );

    // Part C: opposite-side blind via passes underneath a narrow F.Cu pad without being blocked.
    let mut fps_c = BTreeMap::new();
    fps_c.insert("NARROW_TOP".into(), rect_pad_fp(um(140.0), um(600.0)));
    fps_c.insert("PAD_IN1".into(), term_fp(um(400.0), &["In1.Cu"]));
    fps_c.insert("PAD_BOT".into(), term_fp(um(400.0), &["F.Cu", "F.Mask"]));
    fps_c.insert("PAD_IN2".into(), term_fp(um(400.0), &["In2.Cu"]));
    let spec_c = BoardSpec {
        name: "opposite_blind_under_narrow".into(),
        outline: rect_pts(0.0, 0.0, 20.0, 14.0),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_sig("In1.Cu", None),
            layer_sig("In2.Cu", None),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints: fps_c,
        placements: vec![
            place_1pin("T1", "NARROW_TOP", (5.0, 7.0), Side::Top, "TOP_BLIND"),
            place_1pin("T2", "PAD_IN1", (15.0, 7.0), Side::Top, "TOP_BLIND"),
            place_1pin("B1", "PAD_BOT", (5.0, 7.0), Side::Bottom, "BOT_BLIND"),
            place_1pin("B2", "PAD_IN2", (15.0, 9.0), Side::Bottom, "BOT_BLIND"),
        ],
        keepouts: vec![
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["F.Cu".into(), "B.Cu".into()],
                poly: rect_pts(6.0, 0.0, 14.0, 14.0),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Via,
                layers: vec!["B.Cu".into(), "In2.Cu".into()],
                poly: rect_pts(1.0, 1.0, 4.7, 13.0),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Via,
                layers: vec!["B.Cu".into(), "In2.Cu".into()],
                poly: rect_pts(5.3, 1.0, 19.0, 13.0),
                max_height_nm: None,
            },
        ],
        net_classes: BTreeMap::from([
            (
                "TopBlind".into(),
                NetClass {
                    name: "TopBlind".into(),
                    track_width_nm: um(100.0),
                    clearance_nm: um(90.0),
                    via_dia_nm: um(250.0),
                    via_drill_nm: um(150.0),
                    diff_pair_width_nm: None,
                    diff_pair_gap_nm: None,
                    via_layers: Some(("F.Cu".into(), "In1.Cu".into())),
                    max_current_ma: None,
                    max_temp_rise_c: None,
                    voltage_v: None,
                    min_voltage_v: None,
                },
            ),
            (
                "BotBlind".into(),
                NetClass {
                    name: "BotBlind".into(),
                    track_width_nm: um(100.0),
                    clearance_nm: um(90.0),
                    via_dia_nm: um(250.0),
                    via_drill_nm: um(150.0),
                    diff_pair_width_nm: None,
                    diff_pair_gap_nm: None,
                    via_layers: Some(("In2.Cu".into(), "B.Cu".into())),
                    max_current_ma: None,
                    max_temp_rise_c: None,
                    voltage_v: None,
                    min_voltage_v: None,
                },
            ),
        ]),
        nets: BTreeMap::from([
            (
                "TOP_BLIND".into(),
                NetDef {
                    class: "TopBlind".into(),
                    ..Default::default()
                },
            ),
            (
                "BOT_BLIND".into(),
                NetDef {
                    class: "BotBlind".into(),
                    ..Default::default()
                },
            ),
        ]),
        rules: DesignRules {
            track_width_nm: um(100.0),
            clearance_nm: um(90.0),
            via_dia_nm: um(250.0),
            via_drill_nm: um(150.0),
            min_annular_ring_nm: um(50.0),
            hole_to_hole_nm: um(150.0),
            edge_clearance_nm: um(300.0),
            via_at_smd: true,
            ..Default::default()
        },
        ..Default::default()
    };
    let mut board_c = BoardIr::from_spec(&spec_c).unwrap();
    let sum_c = route_board_ir(
        &mut board_c,
        &RouteOptions {
            via_at_smd: Some(true),
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(sum_c.unconnected_pairs, 0);
    let drc_c = check_board_drc(&board_c);
    assert!(
        drc_c.passed,
        "opposite-side blind via under narrow pad failed DRC: {:?}",
        drc_c.violations
    );
}

#[test]
fn issue92_narrow_nsmd_pads_avoid_pofv_warnings_while_wide_and_locked_preserved() {
    let ko = |kind: KeepoutKind, layers: &[&str], (x0, y0, x1, y1): (f64, f64, f64, f64)| Keepout {
        kind,
        layers: layers.iter().map(|&s| s.into()).collect(),
        poly: rect_pts(x0, y0, x1, y1),
        max_height_nm: None,
    };
    let has_via_ko_at = |vb: &viahop::Board, x_mm: f64, y_mm: f64| {
        let (x, y) = (x_mm * 1000.0, y_mm * 1000.0);
        vb.keepouts.iter().any(|k| {
            k.kind == viahop::dsn::KeepoutKind::Via
                && k.bbox.min_x <= x
                && x <= k.bbox.max_x
                && k.bbox.min_y <= y
                && y <= k.bbox.max_y
        })
    };
    let layers = vec![
        layer_sig("F.Cu", Some(Side::Top)),
        layer_sig("B.Cu", Some(Side::Bottom)),
    ];
    let base_rules = DesignRules {
        track_width_nm: um(100.0),
        clearance_nm: um(90.0),
        via_dia_nm: um(250.0),
        via_drill_nm: um(150.0),
        min_annular_ring_nm: um(50.0),
        hole_to_hole_nm: um(150.0),
        edge_clearance_nm: um(300.0),
        mask_expansion_nm: um(25.0),
        via_at_smd: true,
        ..Default::default()
    };

    let fps = BTreeMap::from([
        ("LEAD230".into(), rect_pad_fp(um(230.0), um(600.0))),
        ("WIDE300".into(), rect_pad_fp(um(300.0), um(600.0))),
        ("BOT".into(), term_fp(um(500.0), &["B.Cu", "B.Mask"])),
    ]);
    let locked_pos = Pt::new(mm(5.0), mm(14.0));
    let spec_a = BoardSpec {
        name: "issue92_narrow_nsmd".into(),
        outline: rect_pts(0.0, 0.0, 20.0, 18.0),
        layers: layers.clone(),
        footprints: fps,
        placements: vec![
            place_1pin("U1", "LEAD230", (5.0, 4.0), Side::Top, "N230"),
            place_1pin("B1", "BOT", (15.0, 4.0), Side::Top, "N230"),
            place_1pin("U3", "WIDE300", (5.0, 10.0), Side::Top, "NWIDE"),
            place_1pin("B3", "BOT", (15.0, 10.0), Side::Top, "NWIDE"),
            place_1pin("U4", "LEAD230", (5.0, 14.0), Side::Top, "NLOCK"),
            place_1pin("B4", "BOT", (15.0, 14.0), Side::Top, "NLOCK"),
        ],
        keepouts: vec![
            // Force F.Cu -> B.Cu transition near U1 and force POFV specifically on U3 (300 um).
            ko(KeepoutKind::Track, &["F.Cu"], (7.5, 0.0, 13.0, 18.0)),
            ko(KeepoutKind::Track, &["F.Cu"], (4.2, 9.2, 4.82, 10.8)),
            ko(KeepoutKind::Track, &["F.Cu"], (5.18, 9.2, 5.8, 10.8)),
            ko(KeepoutKind::Track, &["F.Cu"], (4.82, 9.2, 5.18, 9.68)),
            ko(KeepoutKind::Track, &["F.Cu"], (4.82, 10.32, 5.18, 10.8)),
            ko(KeepoutKind::Via, &["F.Cu", "B.Cu"], (14.0, 2.0, 16.0, 16.0)),
        ],
        rules: base_rules.clone(),
        ..Default::default()
    };
    let mut board_a = BoardIr::from_spec(&spec_a).unwrap();
    board_a.vias.push(Via {
        net: "NLOCK".into(),
        pos: locked_pos,
        diameter: um(250.0),
        drill: um(150.0),
        layers: ("F.Cu".into(), "B.Cu".into()),
        locked: true,
        tented: true,
    });
    board_a.tracks.push(Track {
        net: "NLOCK".into(),
        layer: "B.Cu".into(),
        a: locked_pos,
        b: Pt::new(mm(15.0), mm(14.0)),
        width: um(100.0),
        locked: true,
    });

    let vb_a = to_viahop_board(&board_a, &HashSet::new(), Some(true)).unwrap();
    assert!(
        has_via_ko_at(&vb_a, 5.0, 4.0),
        "LEAD230 U1 must get upfront pad via keepout"
    );
    assert!(
        !has_via_ko_at(&vb_a, 5.0, 10.0),
        "WIDE300 U3 must not get upfront pad via keepout"
    );
    assert!(
        !has_via_ko_at(&vb_a, 5.0, 14.0),
        "locked-via U4 must not get upfront pad via keepout"
    );

    let sum_a = route_board_ir(
        &mut board_a,
        &RouteOptions {
            via_at_smd: Some(true),
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(sum_a.unconnected_pairs, 0);
    let pad_shape = |refdes: &str| {
        let pl = board_a
            .placements
            .iter()
            .find(|p| p.refdes == refdes)
            .unwrap();
        boardc::shapes::pad_to_world_shape(&board_a.footprints[&pl.footprint].pads[0], pl, 16)
    };
    let u1_shape = pad_shape("U1");
    let n230_vias: Vec<&Via> = board_a.vias.iter().filter(|v| v.net == "N230").collect();
    assert!(
        !n230_vias.is_empty()
            && n230_vias.iter().all(|v| {
                u1_shape.dist_to_point(v.pos) > 0.0
                    && u1_shape.dist_to_circle(v.pos, v.drill / 2) > 0.0
            }),
        "router placed POFV via touching 230 um NSMD pad U1: {:?}",
        n230_vias
    );
    let u3_shape = pad_shape("U3");
    assert!(
        board_a
            .vias
            .iter()
            .any(|v| v.net == "NWIDE" && u3_shape.contains_pt(v.pos)),
        "expected POFV via inside contained 300 um NSMD pad U3: {:?}",
        board_a.vias
    );
    let drc_a = check_board_drc(&board_a);
    assert!(
        drc_a.passed,
        "unexpected DRC errors: {:?}",
        drc_a.violations
    );
    assert!(
        drc_a
            .violations
            .iter()
            .all(|v| v.kind != ViolationKind::ViaAtSmd || v.net_a == "NLOCK"),
        "routed nets must have zero ViaAtSmd warnings/errors: {:?}",
        drc_a.violations
    );
    assert!(
        drc_a.violations.iter().any(|v| {
            v.kind == ViolationKind::ViaAtSmd
                && v.severity == boardc::drc::Severity::Warning
                && v.net_a == "NLOCK"
        }),
        "manual locked overhanging via must still emit ViaAtSmd Warning: {:?}",
        drc_a.violations
    );

    // Part B: mixed-via board (upfront_via_ko_safe == false) still clears 480 um NSMD overhang via Step 0.
    let spec_b = BoardSpec {
        name: "issue92_mixed_via_step0".into(),
        outline: rect_pts(0.0, 0.0, 20.0, 14.0),
        layers,
        footprints: BTreeMap::from([
            ("PAD480".into(), rect_pad_fp(um(480.0), um(800.0))),
            ("PAD300".into(), rect_pad_fp(um(300.0), um(600.0))),
            ("BOT".into(), term_fp(um(600.0), &["B.Cu", "B.Mask"])),
        ]),
        placements: vec![
            place_1pin("U1", "PAD480", (5.0, 5.0), Side::Top, "BIG"),
            place_1pin("B1", "BOT", (15.0, 5.0), Side::Top, "BIG"),
            place_1pin("U2", "PAD300", (5.0, 9.0), Side::Top, "SMALL"),
            place_1pin("B2", "BOT", (15.0, 9.0), Side::Top, "SMALL"),
        ],
        keepouts: vec![
            ko(KeepoutKind::Track, &["F.Cu"], (7.5, 0.0, 13.0, 14.0)),
            ko(KeepoutKind::Via, &["F.Cu", "B.Cu"], (14.0, 3.0, 16.0, 11.0)),
        ],
        net_classes: BTreeMap::from([(
            "BigClass".into(),
            NetClass {
                name: "BigClass".into(),
                track_width_nm: um(120.0),
                clearance_nm: um(90.0),
                via_dia_nm: um(500.0),
                via_drill_nm: um(250.0),
                diff_pair_width_nm: None,
                diff_pair_gap_nm: None,
                via_layers: None,
                max_current_ma: None,
                max_temp_rise_c: None,
                voltage_v: None,
                min_voltage_v: None,
            },
        )]),
        nets: BTreeMap::from([(
            "BIG".into(),
            NetDef {
                class: "BigClass".into(),
                ..Default::default()
            },
        )]),
        rules: DesignRules {
            via_dia_nm: um(200.0),
            via_drill_nm: um(100.0),
            ..base_rules
        },
        ..Default::default()
    };
    let mut board_b = BoardIr::from_spec(&spec_b).unwrap();
    let vb_b = to_viahop_board(&board_b, &HashSet::new(), Some(true)).unwrap();
    assert_eq!(
        vb_b.keepouts
            .iter()
            .filter(|k| k.kind == viahop::dsn::KeepoutKind::Via)
            .count(),
        1,
        "mixed-via board must skip upfront global pad Via keepout"
    );
    let sum_b = route_board_ir(
        &mut board_b,
        &RouteOptions {
            via_at_smd: Some(true),
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(sum_b.unconnected_pairs, 0);
    let drc_b = check_board_drc(&board_b);
    assert!(
        drc_b.passed
            && drc_b
                .violations
                .iter()
                .all(|v| v.kind != ViolationKind::ViaAtSmd),
        "mixed-via narrow NSMD pad must finish with zero ViaAtSmd warnings/errors: {:?}",
        drc_b.violations
    );
}

#[test]
fn issue92_hdi_via_spans_do_not_block_contained_outer_nsmd_pads() {
    let ko = |kind: KeepoutKind, layers: &[&str], (x0, y0, x1, y1): (f64, f64, f64, f64)| Keepout {
        kind,
        layers: layers.iter().map(|&s| s.into()).collect(),
        poly: rect_pts(x0, y0, x1, y1),
        max_height_nm: None,
    };
    let span = |name: &str, l0: &str, l1: &str, dia: f64, drill: f64, microvia: bool| ViaSpanSpec {
        name: name.into(),
        layers: (l0.into(), l1.into()),
        via_dia_nm: Some(um(dia)),
        via_drill_nm: Some(um(drill)),
        microvia,
    };
    let has_via_ko_at = |vb: &viahop::Board, x_mm: f64, y_mm: f64| {
        let (x, y) = (x_mm * 1000.0, y_mm * 1000.0);
        vb.keepouts.iter().any(|k| {
            k.kind == viahop::dsn::KeepoutKind::Via
                && k.bbox.min_x <= x
                && x <= k.bbox.max_x
                && k.bbox.min_y <= y
                && y <= k.bbox.max_y
        })
    };
    let layers = vec![
        layer_sig("F.Cu", Some(Side::Top)),
        layer_sig("In1.Cu", None),
        layer_sig("In2.Cu", None),
        layer_sig("B.Cu", Some(Side::Bottom)),
    ];
    let base_rules = DesignRules {
        track_width_nm: um(100.0),
        clearance_nm: um(90.0),
        via_dia_nm: um(250.0),
        via_drill_nm: um(125.0),
        min_annular_ring_nm: um(50.0),
        hole_to_hole_nm: um(150.0),
        edge_clearance_nm: um(300.0),
        mask_expansion_nm: um(25.0),
        via_at_smd: true,
        ..Default::default()
    };

    // Part A: THT (250/125) + uVia (F.Cu..In1.Cu, 200/100) allows POFV on F.Cu 230 um pad, blocks B.Cu.
    let spec_a = BoardSpec {
        name: "issue92_hdi_tht_uvia".into(),
        outline: rect_pts(0.0, 0.0, 20.0, 12.0),
        layers: layers.clone(),
        footprints: BTreeMap::from([
            ("LEAD230".into(), rect_pad_fp(um(230.0), um(600.0))),
            ("TERM".into(), term_fp(um(500.0), &["F.Cu", "F.Mask"])),
        ]),
        placements: vec![
            place_1pin("U1", "LEAD230", (5.0, 4.0), Side::Top, "SIG"),
            place_1pin("U2", "TERM", (15.0, 4.0), Side::Top, "SIG"),
            place_1pin("B1", "LEAD230", (5.0, 8.5), Side::Bottom, "BOT_SIG"),
            place_1pin("B2", "LEAD230", (15.0, 8.5), Side::Bottom, "BOT_SIG"),
        ],
        keepouts: vec![
            // Box U1 on F.Cu so it must escape via POFV straight down to In1.Cu.
            ko(KeepoutKind::Track, &["F.Cu"], (4.2, 3.2, 4.82, 4.8)),
            ko(KeepoutKind::Track, &["F.Cu"], (5.18, 3.2, 5.8, 4.8)),
            ko(KeepoutKind::Track, &["F.Cu"], (4.82, 3.2, 5.18, 3.68)),
            ko(KeepoutKind::Track, &["F.Cu"], (4.82, 4.32, 5.18, 4.8)),
            ko(
                KeepoutKind::Track,
                &["F.Cu", "In2.Cu", "B.Cu"],
                (7.5, 0.0, 12.5, 6.5),
            ),
        ],
        rules: DesignRules {
            via_spans: vec![
                span("THT", "F.Cu", "B.Cu", 250.0, 125.0, false),
                span("uVia", "F.Cu", "In1.Cu", 200.0, 100.0, true),
            ],
            ..base_rules.clone()
        },
        ..Default::default()
    };
    let mut board_a = BoardIr::from_spec(&spec_a).unwrap();
    let vb_a = to_viahop_board(&board_a, &HashSet::new(), Some(true)).unwrap();
    assert!(
        !has_via_ko_at(&vb_a, 5.0, 4.0),
        "F.Cu 230 um pad with Contained 200/100 uVia must not get upfront pad via keepout"
    );
    assert!(
        has_via_ko_at(&vb_a, 5.0, 8.5),
        "B.Cu 230 um pad touched only by 250/125 THT must still get upfront pad via keepout"
    );
    let pf_a = run_preflight(&board_a, &HashSet::new()).unwrap();
    assert!(
        pf_a.sealed_pads.is_empty() && pf_a.blocked_nets.is_empty(),
        "HDI microvia POFV pad must pass preflight unsealed: sealed={:?} blocked={:?}",
        pf_a.sealed_pads,
        pf_a.blocked_nets
    );
    let sum_a = route_board_ir(
        &mut board_a,
        &RouteOptions {
            via_at_smd: Some(true),
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(sum_a.unconnected_pairs, 0);
    let u1_pl = board_a
        .placements
        .iter()
        .find(|p| p.refdes == "U1")
        .unwrap();
    let u1_shape =
        boardc::shapes::pad_to_world_shape(&board_a.footprints["LEAD230"].pads[0], u1_pl, 16);
    assert!(
        board_a.vias.iter().any(|v| {
            v.net == "SIG"
                && u1_shape.contains_pt(v.pos)
                && v.diameter == um(200.0)
                && v.drill == um(100.0)
                && v.layers == ("F.Cu".into(), "In1.Cu".into())
        }),
        "expected contained 200/100 F.Cu..In1.Cu uVia on U1: {:?}",
        board_a.vias
    );
    let drc_a = check_board_drc(&board_a);
    assert!(
        drc_a.passed
            && drc_a
                .violations
                .iter()
                .all(|v| v.kind != ViolationKind::ViaAtSmd),
        "HDI uVia route must finish with zero ViaAtSmd warnings/errors: {:?}",
        drc_a.violations
    );

    // Part B: 1-N-1 HDI (uViaTop/Bot 200/100 + Buried 250/150) must not block outer 230 um pads.
    let spec_b = BoardSpec {
        name: "issue92_hdi_1n1".into(),
        outline: rect_pts(0.0, 0.0, 20.0, 12.0),
        layers,
        footprints: BTreeMap::from([("LEAD230".into(), rect_pad_fp(um(230.0), um(600.0)))]),
        placements: vec![
            place_1pin("U1", "LEAD230", (5.0, 4.0), Side::Top, "SIG"),
            place_1pin("U2", "LEAD230", (15.0, 4.0), Side::Bottom, "SIG"),
        ],
        rules: DesignRules {
            via_spans: vec![
                span("uViaTop", "F.Cu", "In1.Cu", 200.0, 100.0, true),
                span("Buried", "In1.Cu", "In2.Cu", 250.0, 150.0, false),
                span("uViaBot", "In2.Cu", "B.Cu", 200.0, 100.0, true),
            ],
            ..base_rules
        },
        ..Default::default()
    };
    let board_b = BoardIr::from_spec(&spec_b).unwrap();
    let vb_b = to_viahop_board(&board_b, &HashSet::new(), Some(true)).unwrap();
    assert!(
        !has_via_ko_at(&vb_b, 5.0, 4.0) && !has_via_ko_at(&vb_b, 15.0, 4.0),
        "1-N-1 Buried 250/150 span must not emit upfront pad via keepout on outer 230 um pads"
    );
}

#[test]
fn issue97_scoped_via_at_smd_routing_preflight_and_rim_mask_dam_prevention() {
    let ko = |kind: KeepoutKind, layers: &[&str], (x0, y0, x1, y1): (f64, f64, f64, f64)| Keepout {
        kind,
        layers: layers.iter().map(|&s| s.into()).collect(),
        poly: rect_pts(x0, y0, x1, y1),
        max_height_nm: None,
    };
    let rect_fp = |w_um: f64, h_um: f64, via_at_smd: Option<bool>| FootprintSpec::Custom {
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
    let bot_term = FootprintSpec::Custom {
        pads: vec![PadDef {
            name: "1".into(),
            kind: PadKind::Smd,
            shape: PadShape::Circle {
                diameter: um(600.0),
            },
            pos: Pt::new(0, 0),
            rot_deg: 0.0,
            drill_nm: None,
            drill_size_nm: None,
            layers: vec!["B.Cu".into(), "B.Mask".into()],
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
    let layers = vec![
        layer_sig("F.Cu", Some(Side::Top)),
        layer_sig("B.Cu", Some(Side::Bottom)),
    ];
    let base_rules = DesignRules {
        track_width_nm: um(100.0),
        clearance_nm: um(90.0),
        via_dia_nm: um(250.0),
        via_drill_nm: um(150.0),
        min_annular_ring_nm: um(50.0),
        hole_to_hole_nm: um(150.0),
        edge_clearance_nm: um(300.0),
        mask_expansion_nm: um(25.0),
        min_mask_bridge_nm: Some(um(80.0)),
        via_at_smd: false,
        ..Default::default()
    };

    // Part A: rules.via_at_smd=false, BGA_PAD opts in (boxed on F.Cu), SOT/WSON stay protected against POFV, rim-clip, and mask-dam.
    let spec_a = BoardSpec {
        name: "issue97_opt_in".into(),
        outline: rect_pts(0.0, 0.0, 24.0, 18.0),
        layers: layers.clone(),
        footprints: BTreeMap::from([
            ("BGA_PAD".into(), rect_fp(320.0, 320.0, Some(true))),
            ("SOT_PAD".into(), rect_fp(600.0, 1000.0, None)),
            ("WSON_PAD".into(), rect_fp(250.0, 500.0, None)),
            ("BOT".into(), bot_term.clone()),
        ]),
        placements: vec![
            place_1pin("U_BGA", "BGA_PAD", (5.0, 4.0), Side::Top, "NBGA"),
            place_1pin("B_BGA", "BOT", (18.0, 4.0), Side::Top, "NBGA"),
            place_1pin("U_SOT", "SOT_PAD", (5.0, 9.0), Side::Top, "NSOT"),
            place_1pin("B_SOT", "BOT", (18.0, 9.0), Side::Top, "NSOT"),
            place_1pin("U_WSON", "WSON_PAD", (5.0, 14.0), Side::Top, "NWSON"),
            place_1pin("B_WSON", "BOT", (18.0, 14.0), Side::Top, "NWSON"),
        ],
        keepouts: vec![
            // Box U_BGA on F.Cu so it must escape via POFV straight down.
            ko(KeepoutKind::Track, &["F.Cu"], (4.2, 3.2, 4.75, 4.8)),
            ko(KeepoutKind::Track, &["F.Cu"], (5.25, 3.2, 5.8, 4.8)),
            ko(KeepoutKind::Track, &["F.Cu"], (4.75, 3.2, 5.25, 3.75)),
            ko(KeepoutKind::Track, &["F.Cu"], (4.75, 4.25, 5.25, 4.8)),
            ko(KeepoutKind::Track, &["F.Cu"], (10.0, 0.0, 13.0, 18.0)),
            ko(KeepoutKind::Via, &["F.Cu", "B.Cu"], (17.0, 2.0, 19.0, 16.0)),
        ],
        rules: base_rules.clone(),
        ..Default::default()
    };
    let mut board_a = BoardIr::from_spec(&spec_a).unwrap();
    let vb_a = to_viahop_board(&board_a, &HashSet::new(), None).unwrap();
    assert!(
        vb_a.via_at_smd,
        "per-footprint opt-in must enable viahop via_at_smd"
    );
    let pf_a = run_preflight(&board_a, &HashSet::new()).unwrap();
    assert!(
        pf_a.sealed_pads.is_empty() && pf_a.blocked_nets.is_empty(),
        "BGA opt-in pad must pass preflight unsealed: {:?}",
        pf_a
    );
    let sum_a = route_board_ir(&mut board_a, &RouteOptions::default()).unwrap();
    assert_eq!(sum_a.unconnected_pairs, 0);
    let pad_shape = |b: &BoardIr, rd: &str| {
        let pl = b.placements.iter().find(|p| p.refdes == rd).unwrap();
        boardc::shapes::pad_to_world_shape(&b.footprints[&pl.footprint].pads[0], pl, 16)
    };
    let bga_sh = pad_shape(&board_a, "U_BGA");
    let sot_sh = pad_shape(&board_a, "U_SOT");
    let wson_sh = pad_shape(&board_a, "U_WSON");
    assert!(
        board_a
            .vias
            .iter()
            .any(|v| v.net == "NBGA" && bga_sh.contains_pt(v.pos)),
        "expected POFV via inside U_BGA: {:?}",
        board_a.vias
    );
    assert!(
        board_a
            .vias
            .iter()
            .filter(|v| v.net == "NSOT")
            .all(|v| sot_sh.dist_to_circle(v.pos, v.diameter / 2) > 0.0),
        "NSOT via must stay completely outside SOT pad: {:?}",
        board_a.vias
    );
    assert!(
        board_a
            .vias
            .iter()
            .filter(|v| v.net == "NWSON")
            .all(|v| wson_sh.dist_to_circle(v.pos, v.diameter / 2) > 0.0),
        "NWSON via must stay completely outside WSON pad: {:?}",
        board_a.vias
    );
    let drc_a = check_board_drc(&board_a);
    assert!(
        drc_a.passed
            && drc_a
                .violations
                .iter()
                .all(|v| v.kind != ViolationKind::ViaAtSmd),
        "Part A must pass DRC with zero ViaAtSmd: {:?}",
        drc_a.violations
    );

    // Part B: rules.via_at_smd=true with footprint opt-out (WSON_OFF) and placement override (U_OV=true).
    let mut pl_ov = place_1pin("U_OV", "SOT_OFF", (5.0, 12.0), Side::Top, "NOV");
    pl_ov.via_at_smd = Some(true);
    let spec_b = BoardSpec {
        name: "issue97_opt_out".into(),
        outline: rect_pts(0.0, 0.0, 24.0, 16.0),
        layers,
        footprints: BTreeMap::from([
            ("SOT_OFF".into(), rect_fp(600.0, 1000.0, Some(false))),
            ("BOT".into(), bot_term),
        ]),
        placements: vec![
            place_1pin("U_OFF", "SOT_OFF", (5.0, 5.0), Side::Top, "NOFF"),
            place_1pin("B_OFF", "BOT", (18.0, 5.0), Side::Top, "NOFF"),
            pl_ov,
            place_1pin("B_OV", "BOT", (18.0, 12.0), Side::Top, "NOV"),
        ],
        keepouts: vec![
            // Box U_OV on F.Cu so placement via_at_smd=true overrides footprint via_at_smd=false.
            ko(KeepoutKind::Track, &["F.Cu"], (4.0, 10.8, 4.55, 13.2)),
            ko(KeepoutKind::Track, &["F.Cu"], (5.45, 10.8, 6.0, 13.2)),
            ko(KeepoutKind::Track, &["F.Cu"], (4.55, 10.8, 5.45, 11.35)),
            ko(KeepoutKind::Track, &["F.Cu"], (4.55, 12.65, 5.45, 13.2)),
            ko(KeepoutKind::Track, &["F.Cu"], (10.0, 0.0, 13.0, 16.0)),
            ko(KeepoutKind::Via, &["F.Cu", "B.Cu"], (17.0, 2.0, 19.0, 14.0)),
        ],
        rules: DesignRules {
            via_at_smd: true,
            ..base_rules
        },
        ..Default::default()
    };
    let mut board_b = BoardIr::from_spec(&spec_b).unwrap();
    let sum_b = route_board_ir(&mut board_b, &RouteOptions::default()).unwrap();
    assert_eq!(sum_b.unconnected_pairs, 0);
    let off_sh = pad_shape(&board_b, "U_OFF");
    let ov_sh = pad_shape(&board_b, "U_OV");
    assert!(
        board_b
            .vias
            .iter()
            .filter(|v| v.net == "NOFF")
            .all(|v| off_sh.dist_to_circle(v.pos, v.diameter / 2) > 0.0),
        "footprint via_at_smd=false must forbid POFV on U_OFF: {:?}",
        board_b.vias
    );
    assert!(
        board_b
            .vias
            .iter()
            .any(|v| v.net == "NOV" && ov_sh.contains_pt(v.pos)),
        "placement via_at_smd=true must override footprint via_at_smd=false on U_OV: {:?}",
        board_b.vias
    );
    let drc_b = check_board_drc(&board_b);
    assert!(
        drc_b.passed
            && drc_b
                .violations
                .iter()
                .all(|v| v.kind != ViolationKind::ViaAtSmd),
        "Part B must pass DRC with zero ViaAtSmd: {:?}",
        drc_b.violations
    );
}

#[test]
fn issue97_hdi_blind_mixed_via_and_large_mask_bridge_keepouts() {
    let ko = |kind: KeepoutKind, layers: &[&str], (x0, y0, x1, y1): (f64, f64, f64, f64)| Keepout {
        kind,
        layers: layers.iter().map(|&s| s.into()).collect(),
        poly: rect_pts(x0, y0, x1, y1),
        max_height_nm: None,
    };
    let rect_fp =
        |w_um: f64, h_um: f64, layer: &str, mask: &str, vas: Option<bool>| FootprintSpec::Custom {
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
                layers: vec![layer.into(), mask.into()],
                mask_margin_nm: None,
                paste_margin_nm: None,
            }],
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: vas,
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
        };
    let has_via_ko_at = |vb: &viahop::Board, x_mm: f64, y_mm: f64, layer_idx: usize| {
        let p = viahop::geometry::Point::new(x_mm * 1000.0, y_mm * 1000.0);
        vb.keepouts.iter().any(|k| {
            k.kind == viahop::dsn::KeepoutKind::Via
                && k.layers.contains(&layer_idx)
                && k.shape.dist_to_circle(p, 0.0) <= 0.0
        })
    };
    let pad_shape = |b: &BoardIr, rd: &str| {
        let pl = b.placements.iter().find(|p| p.refdes == rd).unwrap();
        boardc::shapes::pad_to_world_shape(&b.footprints[&pl.footprint].pads[0], pl, 16)
    };

    // Part A: HDI blind spans (F.Cu..In1.Cu and In2.Cu..B.Cu) with single-footprint BGA opt-in still protect F.Cu and B.Cu non-POFV pads.
    let spec_hdi = BoardSpec {
        name: "issue97_hdi_scoped".into(),
        outline: rect_pts(0.0, 0.0, 24.0, 18.0),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_sig("In1.Cu", None),
            layer_sig("In2.Cu", None),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints: BTreeMap::from([
            (
                "BGA_FP".into(),
                rect_fp(320.0, 320.0, "F.Cu", "F.Mask", Some(true)),
            ),
            (
                "SOT_TOP".into(),
                rect_fp(600.0, 1000.0, "F.Cu", "F.Mask", None),
            ),
            (
                "SOT_BOT".into(),
                rect_fp(600.0, 1000.0, "B.Cu", "B.Mask", None),
            ),
            ("IN1_TERM".into(), term_fp(um(500.0), &["In1.Cu"])),
            ("IN2_TERM".into(), term_fp(um(500.0), &["In2.Cu"])),
        ]),
        placements: vec![
            place_1pin("U_BGA", "BGA_FP", (5.0, 4.0), Side::Top, "NBGA"),
            place_1pin("I_BGA", "IN1_TERM", (18.0, 4.0), Side::Top, "NBGA"),
            place_1pin("U_SOT_T", "SOT_TOP", (5.0, 9.0), Side::Top, "NTOP"),
            place_1pin("I_SOT_T", "IN1_TERM", (18.0, 9.0), Side::Top, "NTOP"),
            place_1pin("U_SOT_B", "SOT_BOT", (5.0, 14.0), Side::Top, "NBOT"),
            place_1pin("I_SOT_B", "IN2_TERM", (18.0, 14.0), Side::Top, "NBOT"),
        ],
        keepouts: vec![
            ko(KeepoutKind::Track, &["F.Cu"], (4.2, 3.2, 4.75, 4.8)),
            ko(KeepoutKind::Track, &["F.Cu"], (5.25, 3.2, 5.8, 4.8)),
            ko(KeepoutKind::Track, &["F.Cu"], (4.75, 3.2, 5.25, 3.75)),
            ko(KeepoutKind::Track, &["F.Cu"], (4.75, 4.25, 5.25, 4.8)),
            ko(
                KeepoutKind::Track,
                &["F.Cu", "B.Cu"],
                (10.0, 0.0, 13.0, 18.0),
            ),
        ],
        net_classes: BTreeMap::from([
            (
                "TopBlind".into(),
                NetClass {
                    name: "TopBlind".into(),
                    track_width_nm: um(100.0),
                    clearance_nm: um(90.0),
                    via_dia_nm: um(200.0),
                    via_drill_nm: um(100.0),
                    diff_pair_width_nm: None,
                    diff_pair_gap_nm: None,
                    via_layers: Some(("F.Cu".into(), "In1.Cu".into())),
                    max_current_ma: None,
                    max_temp_rise_c: None,
                    voltage_v: None,
                    min_voltage_v: None,
                },
            ),
            (
                "BotBlind".into(),
                NetClass {
                    name: "BotBlind".into(),
                    track_width_nm: um(100.0),
                    clearance_nm: um(90.0),
                    via_dia_nm: um(200.0),
                    via_drill_nm: um(100.0),
                    diff_pair_width_nm: None,
                    diff_pair_gap_nm: None,
                    via_layers: Some(("In2.Cu".into(), "B.Cu".into())),
                    max_current_ma: None,
                    max_temp_rise_c: None,
                    voltage_v: None,
                    min_voltage_v: None,
                },
            ),
        ]),
        nets: BTreeMap::from([
            (
                "NBGA".into(),
                NetDef {
                    class: "TopBlind".into(),
                    ..Default::default()
                },
            ),
            (
                "NTOP".into(),
                NetDef {
                    class: "TopBlind".into(),
                    ..Default::default()
                },
            ),
            (
                "NBOT".into(),
                NetDef {
                    class: "BotBlind".into(),
                    ..Default::default()
                },
            ),
        ]),
        rules: DesignRules {
            track_width_nm: um(100.0),
            clearance_nm: um(90.0),
            via_dia_nm: um(250.0),
            via_drill_nm: um(150.0),
            min_annular_ring_nm: um(50.0),
            hole_to_hole_nm: um(150.0),
            edge_clearance_nm: um(300.0),
            mask_expansion_nm: um(25.0),
            via_at_smd: false,
            ..Default::default()
        },
        ..Default::default()
    };
    let mut board_hdi = BoardIr::from_spec(&spec_hdi).unwrap();
    let vb_hdi = to_viahop_board(&board_hdi, &HashSet::new(), None).unwrap();
    assert!(vb_hdi.via_at_smd);
    assert!(!has_via_ko_at(&vb_hdi, 5.0, 4.0, 0));
    assert!(
        has_via_ko_at(&vb_hdi, 5.0, 9.0, 0),
        "HDI blind spans must not drop F.Cu pad_via_keepout on via_at_smd=false pad"
    );
    assert!(
        has_via_ko_at(&vb_hdi, 5.0, 14.0, 3),
        "HDI blind spans must not drop B.Cu pad_via_keepout on via_at_smd=false pad"
    );
    let sum_hdi = route_board_ir(&mut board_hdi, &RouteOptions::default()).unwrap();
    assert_eq!(sum_hdi.unconnected_pairs, 0);
    let bga_sh = pad_shape(&board_hdi, "U_BGA");
    assert!(
        board_hdi
            .vias
            .iter()
            .any(|v| v.net == "NBGA" && bga_sh.contains_pt(v.pos))
    );
    let drc_hdi = check_board_drc(&board_hdi);
    assert!(
        drc_hdi.passed
            && drc_hdi
                .violations
                .iter()
                .all(|v| v.kind != ViolationKind::ViaAtSmd),
        "HDI scoped routing failed DRC: {:?}",
        drc_hdi.violations
    );

    // Part B: Mixed-via-size board (max_safe_extra < 0) with single-footprint BGA opt-in still protects via_at_smd=false pads.
    let spec_mix = BoardSpec {
        name: "issue97_mixed_via_scoped".into(),
        outline: rect_pts(0.0, 0.0, 24.0, 18.0),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints: BTreeMap::from([
            (
                "BGA_FP".into(),
                rect_fp(320.0, 320.0, "F.Cu", "F.Mask", Some(true)),
            ),
            (
                "SOT_FP".into(),
                rect_fp(600.0, 1000.0, "F.Cu", "F.Mask", None),
            ),
            ("BOT".into(), term_fp(um(600.0), &["B.Cu", "B.Mask"])),
        ]),
        placements: vec![
            place_1pin("U_BGA", "BGA_FP", (5.0, 4.0), Side::Top, "NBGA"),
            place_1pin("B_BGA", "BOT", (18.0, 4.0), Side::Top, "NBGA"),
            place_1pin("U_SOT", "SOT_FP", (5.0, 9.0), Side::Top, "NSOT"),
            place_1pin("B_SOT", "BOT", (18.0, 9.0), Side::Top, "NSOT"),
            place_1pin("U_BIG", "SOT_FP", (5.0, 14.0), Side::Top, "NBIG"),
            place_1pin("B_BIG", "BOT", (18.0, 14.0), Side::Top, "NBIG"),
        ],
        keepouts: vec![
            ko(KeepoutKind::Track, &["F.Cu"], (4.2, 3.2, 4.75, 4.8)),
            ko(KeepoutKind::Track, &["F.Cu"], (5.25, 3.2, 5.8, 4.8)),
            ko(KeepoutKind::Track, &["F.Cu"], (4.75, 3.2, 5.25, 3.75)),
            ko(KeepoutKind::Track, &["F.Cu"], (4.75, 4.25, 5.25, 4.8)),
            ko(KeepoutKind::Track, &["F.Cu"], (10.0, 0.0, 13.0, 18.0)),
            ko(KeepoutKind::Via, &["F.Cu", "B.Cu"], (17.0, 2.0, 19.0, 16.0)),
        ],
        net_classes: BTreeMap::from([(
            "BigClass".into(),
            NetClass {
                name: "BigClass".into(),
                track_width_nm: um(120.0),
                clearance_nm: um(90.0),
                via_dia_nm: um(500.0),
                via_drill_nm: um(250.0),
                diff_pair_width_nm: None,
                diff_pair_gap_nm: None,
                via_layers: None,
                max_current_ma: None,
                max_temp_rise_c: None,
                voltage_v: None,
                min_voltage_v: None,
            },
        )]),
        nets: BTreeMap::from([(
            "NBIG".into(),
            NetDef {
                class: "BigClass".into(),
                ..Default::default()
            },
        )]),
        rules: DesignRules {
            track_width_nm: um(100.0),
            clearance_nm: um(90.0),
            via_dia_nm: um(200.0),
            via_drill_nm: um(100.0),
            min_annular_ring_nm: um(50.0),
            hole_to_hole_nm: um(150.0),
            edge_clearance_nm: um(300.0),
            mask_expansion_nm: um(25.0),
            via_at_smd: false,
            ..Default::default()
        },
        ..Default::default()
    };
    let mut board_mix = BoardIr::from_spec(&spec_mix).unwrap();
    let vb_mix = to_viahop_board(&board_mix, &HashSet::new(), None).unwrap();
    assert!(vb_mix.via_at_smd);
    assert!(!has_via_ko_at(&vb_mix, 5.0, 4.0, 0));
    assert!(
        has_via_ko_at(&vb_mix, 5.0, 9.0, 0) && has_via_ko_at(&vb_mix, 5.0, 14.0, 0),
        "mixed-via board must still protect via_at_smd=false pads"
    );
    let sum_mix = route_board_ir(&mut board_mix, &RouteOptions::default()).unwrap();
    assert_eq!(sum_mix.unconnected_pairs, 0);
    let sot_sh = pad_shape(&board_mix, "U_SOT");
    assert!(
        board_mix
            .vias
            .iter()
            .filter(|v| v.net == "NSOT")
            .all(|v| sot_sh.dist_to_circle(v.pos, v.diameter / 2) > 0.0)
    );
    let drc_mix = check_board_drc(&board_mix);
    assert!(
        drc_mix.passed
            && drc_mix
                .violations
                .iter()
                .all(|v| v.kind != ViolationKind::ViaAtSmd),
        "mixed-via scoped routing failed DRC: {:?}",
        drc_mix.violations
    );

    // Part C: viahop_via_at_smd=false with min_mask_bridge_nm > via_to_smd_nm emits upfront mask-dam keepout.
    let spec_dam = BoardSpec {
        name: "issue97_no_pofv_large_bridge".into(),
        outline: rect_pts(0.0, 0.0, 24.0, 14.0),
        layers: vec![
            layer_sig("F.Cu", Some(Side::Top)),
            layer_sig("B.Cu", Some(Side::Bottom)),
        ],
        footprints: BTreeMap::from([
            (
                "SOT_FP".into(),
                rect_fp(600.0, 1000.0, "F.Cu", "F.Mask", None),
            ),
            ("BOT".into(), term_fp(um(600.0), &["B.Cu", "B.Mask"])),
        ]),
        placements: vec![
            place_1pin("U_SOT", "SOT_FP", (5.0, 7.0), Side::Top, "SIG"),
            place_1pin("B_SOT", "BOT", (18.0, 7.0), Side::Top, "SIG"),
        ],
        keepouts: vec![
            ko(KeepoutKind::Track, &["F.Cu"], (10.0, 0.0, 13.0, 14.0)),
            ko(KeepoutKind::Via, &["F.Cu", "B.Cu"], (17.0, 2.0, 19.0, 12.0)),
        ],
        rules: DesignRules {
            track_width_nm: um(100.0),
            clearance_nm: um(90.0),
            via_dia_nm: um(250.0),
            via_drill_nm: um(150.0),
            min_annular_ring_nm: um(50.0),
            hole_to_hole_nm: um(150.0),
            edge_clearance_nm: um(300.0),
            mask_expansion_nm: um(30.0),
            min_mask_bridge_nm: Some(um(200.0)),
            via_at_smd: false,
            ..Default::default()
        },
        ..Default::default()
    };
    let mut board_dam = BoardIr::from_spec(&spec_dam).unwrap();
    let vb_dam = to_viahop_board(&board_dam, &HashSet::new(), None).unwrap();
    assert!(!vb_dam.via_at_smd);
    let sig_id = vb_dam.net_name_to_id["SIG"];
    // Pad right edge is x=5.300, mask x=5.330; via at x=5.550 clears copper by 125 um (> 90 um via_to_smd) but dam is 145 um < 200 um.
    assert!(
        !vb_dam.check_via_static(sig_id, viahop::geometry::Point::new(5550.0, 7000.0), 0.0),
        "upfront mask-dam keepout must reject via inside 200 um dam band when via_at_smd=false"
    );
    let sum_dam = route_board_ir(&mut board_dam, &RouteOptions::default()).unwrap();
    assert_eq!(sum_dam.unconnected_pairs, 0);
    let drc_dam = check_board_drc(&board_dam);
    assert!(
        drc_dam.passed
            && drc_dam
                .violations
                .iter()
                .all(|v| v.kind != ViolationKind::ViaAtSmd),
        "large min_mask_bridge routing failed DRC: {:?}",
        drc_dam.violations
    );
}

#[test]
fn issue97_route_options_via_at_smd_respects_scoped_overrides() {
    let ko = |kind: KeepoutKind, layers: &[&str], (x0, y0, x1, y1): (f64, f64, f64, f64)| Keepout {
        kind,
        layers: layers.iter().map(|&s| s.into()).collect(),
        poly: rect_pts(x0, y0, x1, y1),
        max_height_nm: None,
    };
    let rect_fp = |w_um: f64, h_um: f64, vas: Option<bool>| FootprintSpec::Custom {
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
        via_at_smd: vas,
        pin_types: Default::default(),
        pin_names: BTreeMap::new(),
    };
    let pad_shape = |b: &BoardIr, rd: &str| {
        let pl = b.placements.iter().find(|p| p.refdes == rd).unwrap();
        boardc::shapes::pad_to_world_shape(&b.footprints[&pl.footprint].pads[0], pl, 16)
    };
    let layers = vec![
        layer_sig("F.Cu", Some(Side::Top)),
        layer_sig("B.Cu", Some(Side::Bottom)),
    ];
    let base_rules = DesignRules {
        track_width_nm: um(100.0),
        clearance_nm: um(90.0),
        via_dia_nm: um(250.0),
        via_drill_nm: um(150.0),
        min_annular_ring_nm: um(50.0),
        hole_to_hole_nm: um(150.0),
        edge_clearance_nm: um(300.0),
        mask_expansion_nm: um(25.0),
        ..Default::default()
    };

    // RouteOptions via_at_smd=Some(true) enables unset pad (U_DEF) while honoring fp/placement opt-outs.
    let mut pl_off = place_1pin("U_PL_OFF", "FP_ON", (5.0, 14.0), Side::Top, "NPLOFF");
    pl_off.via_at_smd = Some(false);
    let spec_true = BoardSpec {
        name: "issue97_ro_true".into(),
        outline: rect_pts(0.0, 0.0, 24.0, 18.0),
        layers: layers.clone(),
        footprints: BTreeMap::from([
            ("FP_DEF".into(), rect_fp(400.0, 400.0, None)),
            ("FP_OFF".into(), rect_fp(600.0, 1000.0, Some(false))),
            ("FP_ON".into(), rect_fp(600.0, 1000.0, Some(true))),
            ("BOT".into(), term_fp(um(600.0), &["B.Cu", "B.Mask"])),
        ]),
        placements: vec![
            place_1pin("U_DEF", "FP_DEF", (5.0, 4.0), Side::Top, "NDEF"),
            place_1pin("B_DEF", "BOT", (18.0, 4.0), Side::Top, "NDEF"),
            place_1pin("U_FP_OFF", "FP_OFF", (5.0, 9.0), Side::Top, "NFPOFF"),
            place_1pin("B_FP_OFF", "BOT", (18.0, 9.0), Side::Top, "NFPOFF"),
            pl_off,
            place_1pin("B_PL_OFF", "BOT", (18.0, 14.0), Side::Top, "NPLOFF"),
        ],
        keepouts: vec![
            ko(KeepoutKind::Track, &["F.Cu"], (4.2, 3.2, 4.7, 4.8)),
            ko(KeepoutKind::Track, &["F.Cu"], (5.3, 3.2, 5.8, 4.8)),
            ko(KeepoutKind::Track, &["F.Cu"], (4.7, 3.2, 5.3, 3.7)),
            ko(KeepoutKind::Track, &["F.Cu"], (4.7, 4.3, 5.3, 4.8)),
            ko(KeepoutKind::Track, &["F.Cu"], (10.0, 0.0, 13.0, 18.0)),
            ko(KeepoutKind::Via, &["F.Cu", "B.Cu"], (17.0, 2.0, 19.0, 16.0)),
        ],
        rules: DesignRules {
            via_at_smd: false,
            ..base_rules.clone()
        },
        ..Default::default()
    };
    let mut b_true = BoardIr::from_spec(&spec_true).unwrap();
    let s_true = route_board_ir(
        &mut b_true,
        &RouteOptions {
            via_at_smd: Some(true),
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(s_true.unconnected_pairs, 0);
    let def_sh = pad_shape(&b_true, "U_DEF");
    let fp_off_sh = pad_shape(&b_true, "U_FP_OFF");
    let pl_off_sh = pad_shape(&b_true, "U_PL_OFF");
    assert!(
        b_true
            .vias
            .iter()
            .any(|v| v.net == "NDEF" && def_sh.contains_pt(v.pos))
    );
    assert!(
        b_true
            .vias
            .iter()
            .filter(|v| v.net == "NFPOFF")
            .all(|v| fp_off_sh.dist_to_circle(v.pos, v.diameter / 2) > 0.0)
    );
    assert!(
        b_true
            .vias
            .iter()
            .filter(|v| v.net == "NPLOFF")
            .all(|v| pl_off_sh.dist_to_circle(v.pos, v.diameter / 2) > 0.0)
    );

    // RouteOptions via_at_smd=Some(false) disables unset pad (U_DEF) while honoring fp/placement opt-ins.
    let mut pl_on = place_1pin("U_PL_ON", "FP_OFF", (5.0, 14.0), Side::Top, "NPLON");
    pl_on.via_at_smd = Some(true);
    let spec_false = BoardSpec {
        name: "issue97_ro_false".into(),
        outline: rect_pts(0.0, 0.0, 24.0, 18.0),
        layers,
        footprints: BTreeMap::from([
            ("FP_ON".into(), rect_fp(400.0, 400.0, Some(true))),
            ("FP_DEF".into(), rect_fp(600.0, 1000.0, None)),
            ("FP_OFF".into(), rect_fp(400.0, 400.0, Some(false))),
            ("BOT".into(), term_fp(um(600.0), &["B.Cu", "B.Mask"])),
        ]),
        placements: vec![
            place_1pin("U_FP_ON", "FP_ON", (5.0, 4.0), Side::Top, "NFPON"),
            place_1pin("B_FP_ON", "BOT", (18.0, 4.0), Side::Top, "NFPON"),
            place_1pin("U_DEF", "FP_DEF", (5.0, 9.0), Side::Top, "NDEF"),
            place_1pin("B_DEF", "BOT", (18.0, 9.0), Side::Top, "NDEF"),
            pl_on,
            place_1pin("B_PL_ON", "BOT", (18.0, 14.0), Side::Top, "NPLON"),
        ],
        keepouts: vec![
            ko(KeepoutKind::Track, &["F.Cu"], (4.2, 3.2, 4.7, 4.8)),
            ko(KeepoutKind::Track, &["F.Cu"], (5.3, 3.2, 5.8, 4.8)),
            ko(KeepoutKind::Track, &["F.Cu"], (4.7, 3.2, 5.3, 3.7)),
            ko(KeepoutKind::Track, &["F.Cu"], (4.7, 4.3, 5.3, 4.8)),
            ko(KeepoutKind::Track, &["F.Cu"], (4.2, 13.2, 4.7, 14.8)),
            ko(KeepoutKind::Track, &["F.Cu"], (5.3, 13.2, 5.8, 14.8)),
            ko(KeepoutKind::Track, &["F.Cu"], (4.7, 13.2, 5.3, 13.7)),
            ko(KeepoutKind::Track, &["F.Cu"], (4.7, 14.3, 5.3, 14.8)),
            ko(KeepoutKind::Track, &["F.Cu"], (10.0, 0.0, 13.0, 18.0)),
            ko(KeepoutKind::Via, &["F.Cu", "B.Cu"], (17.0, 2.0, 19.0, 16.0)),
        ],
        rules: DesignRules {
            via_at_smd: true,
            ..base_rules
        },
        ..Default::default()
    };
    let mut b_false = BoardIr::from_spec(&spec_false).unwrap();
    let s_false = route_board_ir(
        &mut b_false,
        &RouteOptions {
            via_at_smd: Some(false),
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(s_false.unconnected_pairs, 0);
    let fp_on_sh = pad_shape(&b_false, "U_FP_ON");
    let def_off_sh = pad_shape(&b_false, "U_DEF");
    let pl_on_sh = pad_shape(&b_false, "U_PL_ON");
    assert!(
        b_false
            .vias
            .iter()
            .any(|v| v.net == "NFPON" && fp_on_sh.contains_pt(v.pos))
    );
    assert!(
        b_false
            .vias
            .iter()
            .any(|v| v.net == "NPLON" && pl_on_sh.contains_pt(v.pos))
    );
    assert!(
        b_false
            .vias
            .iter()
            .filter(|v| v.net == "NDEF")
            .all(|v| def_off_sh.dist_to_circle(v.pos, v.diameter / 2) > 0.0)
    );
}
