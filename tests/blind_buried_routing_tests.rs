use std::collections::{BTreeMap, HashSet};
use std::fs;
use std::path::PathBuf;

use boardc::drc::{ViolationKind, check_board_drc};
use boardc::fab::{FabOptions, export_fab};
use boardc::ir::{
    BoardIr, BoardSpec, DiffPairRule, LayerDef, LayerKind, NetClass, NetDef, PadDef, PadKind,
    PadShape, Placement, PourSpec, Pt, Side, ViaSpanSpec, mm,
};
use boardc::pipeline::{BuildOptions, StageKind, compile_board};
use boardc::place::{PlaceOptions, PowerViaOptions, solve_power_vias};
use boardc::route::{RouteOptions, route_board_ir};
use boardc::spec::FootprintSpec;
use boardc::verify::verify_fab_outputs;
use boardc::zones::fill_zones;

fn fresh_tmp_dir(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("boardc_hdi_{name}_{}", std::process::id()));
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

fn four_layer_stack(inner1_plane: bool, inner2_plane: bool) -> Vec<LayerDef> {
    vec![
        layer("F.Cu", LayerKind::Signal, Some(Side::Top)),
        layer(
            "In1.Cu",
            if inner1_plane {
                LayerKind::Plane
            } else {
                LayerKind::Signal
            },
            None,
        ),
        layer(
            "In2.Cu",
            if inner2_plane {
                LayerKind::Plane
            } else {
                LayerKind::Signal
            },
            None,
        ),
        layer("B.Cu", LayerKind::Signal, Some(Side::Bottom)),
    ]
}

fn via_span(
    name: &str,
    a: &str,
    b: &str,
    dia: Option<i64>,
    drill: Option<i64>,
    microvia: bool,
) -> ViaSpanSpec {
    ViaSpanSpec {
        name: name.into(),
        layers: (a.into(), b.into()),
        via_dia_nm: dia,
        via_drill_nm: drill,
        microvia,
    }
}

fn net_class(name: &str, dia: i64, drill: i64, via_layers: Option<(&str, &str)>) -> NetClass {
    NetClass {
        name: name.into(),
        track_width_nm: 150_000,
        clearance_nm: 150_000,
        via_dia_nm: dia,
        via_drill_nm: drill,
        diff_pair_width_nm: None,
        diff_pair_gap_nm: None,
        via_layers: via_layers.map(|(a, b)| (a.into(), b.into())),
        max_current_ma: None,
        max_temp_rise_c: None,
        voltage_v: None,
        min_voltage_v: None,
    }
}

fn place_at(
    refdes: &str,
    fp: &str,
    x_mm: f64,
    y_mm: f64,
    side: Side,
    pins: &[(&str, &str)],
) -> Placement {
    Placement {
        refdes: refdes.into(),
        footprint: fp.into(),
        pos: Pt::new(mm(x_mm), mm(y_mm)),
        side,
        locked: true,
        pin_nets: pins.iter().map(|&(k, v)| (k.into(), v.into())).collect(),
        ..Default::default()
    }
}

fn smd_2pin_fp(pad_w: i64, pad_h: i64, span: i64) -> FootprintSpec {
    let mk_pad = |name: &str, x: i64| PadDef {
        name: name.into(),
        kind: PadKind::Smd,
        shape: PadShape::Rect {
            width: pad_w,
            height: pad_h,
        },
        pos: Pt::new(x, 0),
        rot_deg: 0.0,
        drill_nm: None,
        drill_size_nm: None,
        layers: vec!["F.Cu".into(), "F.Mask".into(), "F.Paste".into()],
        mask_margin_nm: None,
        paste_margin_nm: None,
    };
    FootprintSpec::Custom {
        pads: vec![mk_pad("1", -span / 2), mk_pad("2", span / 2)],
        courtyard: vec![
            Pt::new(-span / 2 - pad_w, -pad_h),
            Pt::new(span / 2 + pad_w, -pad_h),
            Pt::new(span / 2 + pad_w, pad_h),
            Pt::new(-span / 2 - pad_w, pad_h),
        ],
        graphics: Vec::new(),
        keepouts: Vec::new(),
        models: Vec::new(),
        pin_types: BTreeMap::new(),
        pin_names: BTreeMap::new(),
        height_nm: None,
        cpl_offset_nm: None,
        via_at_smd: None,
    }
}

#[test]
fn power_vias_use_blind_microvias_and_avoid_opposite_side_and_inner_choke() {
    let dir = fresh_tmp_dir("power_blind");
    let mut spec = BoardSpec {
        name: "hdi_power".into(),
        size_nm: Some([mm(24.0), mm(20.0)]),
        layers: four_layer_stack(true, true),
        footprints: BTreeMap::from([("SMD2".into(), smd_2pin_fp(mm(0.7), mm(0.7), mm(2.0)))]),
        placements: vec![
            place_at(
                "U_TOP",
                "SMD2",
                12.0,
                10.0,
                Side::Top,
                &[("1", "GND"), ("2", "GND")],
            ),
            place_at(
                "U_BOT",
                "SMD2",
                12.0,
                10.0,
                Side::Bottom,
                &[("1", "VCC"), ("2", "VCC")],
            ),
        ],
        pours: vec![
            PourSpec {
                name: "GND_IN1".into(),
                net: "GND".into(),
                layer: "In1.Cu".into(),
                outline: vec![
                    Pt::new(mm(1.0), mm(1.0)),
                    Pt::new(mm(23.0), mm(1.0)),
                    Pt::new(mm(23.0), mm(19.0)),
                    Pt::new(mm(1.0), mm(19.0)),
                ],
                ..Default::default()
            },
            PourSpec {
                name: "VCC_IN2_NECK".into(),
                net: "VCC".into(),
                layer: "In2.Cu".into(),
                outline: vec![
                    Pt::new(mm(1.0), mm(9.2)),
                    Pt::new(mm(23.0), mm(9.2)),
                    Pt::new(mm(23.0), mm(10.8)),
                    Pt::new(mm(1.0), mm(10.8)),
                ],
                ..Default::default()
            },
        ],
        ..Default::default()
    };
    spec.rules.via_at_smd = true;
    spec.rules.min_annular_ring_nm = 50_000;
    spec.rules.via_spans = vec![
        via_span(
            "uViaTop",
            "F.Cu",
            "In1.Cu",
            Some(250_000),
            Some(100_000),
            true,
        ),
        via_span(
            "uViaBot",
            "In2.Cu",
            "B.Cu",
            Some(250_000),
            Some(100_000),
            true,
        ),
        via_span("THT", "F.Cu", "B.Cu", None, None, false),
    ];

    let mut board = BoardIr::from_spec(&spec).unwrap();
    let pv = solve_power_vias(&mut board, &PowerViaOptions::default()).unwrap();
    assert!(pv.ok, "power vias failed: {:?}", pv.unresolved);
    assert!(
        pv.drops
            .iter()
            .any(|d| d.layers == Some(("F.Cu".into(), "In1.Cu".into())))
    );
    assert!(
        pv.drops
            .iter()
            .any(|d| d.layers == Some(("In2.Cu".into(), "B.Cu".into())))
    );
    assert!(board.vias.iter().any(|v| v.net == "GND"
        && v.layers == ("F.Cu".into(), "In1.Cu".into())
        && v.drill == 100_000));
    assert!(board.vias.iter().any(|v| v.net == "VCC"
        && v.layers == ("In2.Cu".into(), "B.Cu".into())
        && v.drill == 100_000));
    fill_zones(&mut board);
    let drc = check_board_drc(&board);
    assert_eq!(drc.error_count, 0, "DRC errors: {:?}", drc.violations);

    let manifest = export_fab(&board, &dir, &FabOptions::default()).unwrap();
    assert!(manifest.drill_files.iter().any(|p| {
        p.file_name()
            .unwrap()
            .to_str()
            .unwrap()
            .contains("PTH-F_Cu-In1_Cu.drl")
    }));
    assert!(verify_fab_outputs(&board, &dir).unwrap().passed);
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn per_class_blind_spans_route_stacked_top_and_bottom_circuits_independently() {
    let dir = fresh_tmp_dir("per_class_blind");
    let net_classes = BTreeMap::from([
        (
            "TOP_HDI".into(),
            net_class("TOP_HDI", 300_000, 120_000, Some(("F.Cu", "In1.Cu"))),
        ),
        (
            "BOT_HDI".into(),
            net_class("BOT_HDI", 300_000, 120_000, Some(("In2.Cu", "B.Cu"))),
        ),
    ]);
    let nets = [
        ("TOP_A", "TOP_HDI"),
        ("TOP_B", "TOP_HDI"),
        ("BOT_A", "BOT_HDI"),
        ("BOT_B", "BOT_HDI"),
    ]
    .into_iter()
    .map(|(n, c)| {
        (
            n.into(),
            NetDef {
                name: n.into(),
                class: c.into(),
                ..Default::default()
            },
        )
    })
    .collect();
    let mut spec = BoardSpec {
        name: "hdi_per_class".into(),
        size_nm: Some([mm(24.0), mm(18.0)]),
        layers: four_layer_stack(false, false),
        footprints: BTreeMap::from([("SMD2".into(), smd_2pin_fp(mm(0.6), mm(0.6), mm(1.6)))]),
        placements: vec![
            place_at(
                "U1",
                "SMD2",
                6.0,
                9.0,
                Side::Top,
                &[("1", "TOP_A"), ("2", "TOP_B")],
            ),
            place_at(
                "U2",
                "SMD2",
                18.0,
                9.0,
                Side::Top,
                &[("1", "TOP_B"), ("2", "TOP_A")],
            ),
            place_at(
                "U3",
                "SMD2",
                6.0,
                9.0,
                Side::Bottom,
                &[("1", "BOT_A"), ("2", "BOT_B")],
            ),
            place_at(
                "U4",
                "SMD2",
                18.0,
                9.0,
                Side::Bottom,
                &[("1", "BOT_B"), ("2", "BOT_A")],
            ),
        ],
        net_classes,
        nets,
        ..Default::default()
    };
    spec.rules.min_annular_ring_nm = 50_000;
    let mut board = BoardIr::from_spec(&spec).unwrap();
    let summary = route_board_ir(&mut board, &RouteOptions::default()).unwrap();
    assert_eq!(
        summary.unconnected_pairs, 0,
        "unconnected pairs: {summary:?}"
    );
    assert!(
        board
            .tracks
            .iter()
            .filter(|t| t.net.starts_with("TOP_"))
            .all(|t| t.layer == "F.Cu" || t.layer == "In1.Cu")
    );
    assert!(
        board
            .tracks
            .iter()
            .filter(|t| t.net.starts_with("BOT_"))
            .all(|t| t.layer == "In2.Cu" || t.layer == "B.Cu")
    );
    assert!(
        board
            .vias
            .iter()
            .filter(|v| v.net.starts_with("TOP_"))
            .all(|v| v.layers == ("F.Cu".into(), "In1.Cu".into()))
    );
    assert!(
        board
            .vias
            .iter()
            .filter(|v| v.net.starts_with("BOT_"))
            .all(|v| v.layers == ("In2.Cu".into(), "B.Cu".into()))
    );
    assert_eq!(check_board_drc(&board).error_count, 0);
    let _ = export_fab(&board, &dir, &FabOptions::default()).unwrap();
    assert!(verify_fab_outputs(&board, &dir).unwrap().passed);
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn stacked_blind_buried_via_synthesis_and_narrowing_without_through_hole() {
    let dir = fresh_tmp_dir("stacked_hdi");
    let mut spec = BoardSpec {
        name: "stacked_hdi".into(),
        size_nm: Some([mm(24.0), mm(18.0)]),
        layers: four_layer_stack(false, false),
        footprints: BTreeMap::from([("SMD2".into(), smd_2pin_fp(mm(0.6), mm(0.6), mm(1.8)))]),
        placements: vec![
            place_at("U1", "SMD2", 6.0, 9.0, Side::Top, &[("1", "T2B")]),
            place_at("U2", "SMD2", 18.0, 9.0, Side::Bottom, &[("1", "T2B")]),
        ],
        ..Default::default()
    };
    spec.rules.min_annular_ring_nm = 50_000;
    spec.rules.via_dia_nm = 300_000;
    spec.rules.via_drill_nm = 120_000;
    spec.rules.via_spans = vec![
        via_span(
            "L1_L2",
            "F.Cu",
            "In1.Cu",
            Some(250_000),
            Some(100_000),
            true,
        ),
        via_span(
            "L2_L3",
            "In1.Cu",
            "In2.Cu",
            Some(300_000),
            Some(120_000),
            false,
        ),
        via_span(
            "L3_L4",
            "In2.Cu",
            "B.Cu",
            Some(250_000),
            Some(100_000),
            true,
        ),
    ];

    let mut board = BoardIr::from_spec(&spec).unwrap();
    let summary = route_board_ir(&mut board, &RouteOptions::default()).unwrap();
    assert_eq!(summary.unconnected_pairs, 0);
    assert!(!board.vias.is_empty());
    assert!(
        board
            .vias
            .iter()
            .all(|v| v.layers != ("F.Cu".into(), "B.Cu".into()))
    );
    assert!(
        board
            .vias
            .iter()
            .any(|v| v.layers == ("F.Cu".into(), "In1.Cu".into()))
    );
    assert!(
        board
            .vias
            .iter()
            .any(|v| v.layers == ("In1.Cu".into(), "In2.Cu".into()))
    );
    assert!(
        board
            .vias
            .iter()
            .any(|v| v.layers == ("In2.Cu".into(), "B.Cu".into()))
    );
    assert_eq!(check_board_drc(&board).error_count, 0);
    let _ = export_fab(&board, &dir, &FabOptions::default()).unwrap();
    assert!(verify_fab_outputs(&board, &dir).unwrap().passed);
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn diff_pair_routing_uses_narrowest_covering_blind_span() {
    use boardc::ir::{Keepout, KeepoutKind};
    let mut spec = BoardSpec {
        name: "diff_blind".into(),
        size_nm: Some([mm(30.0), mm(20.0)]),
        layers: four_layer_stack(false, false),
        footprints: BTreeMap::from([("HDR2".into(), smd_2pin_fp(mm(0.5), mm(0.5), mm(1.2)))]),
        placements: vec![
            Placement {
                rot_deg: 90.0,
                ..place_at(
                    "J1",
                    "HDR2",
                    5.0,
                    10.0,
                    Side::Top,
                    &[("1", "DP+"), ("2", "DP-")],
                )
            },
            Placement {
                rot_deg: 90.0,
                ..place_at(
                    "J2",
                    "HDR2",
                    25.0,
                    10.0,
                    Side::Top,
                    &[("1", "DP+"), ("2", "DP-")],
                )
            },
        ],
        keepouts: vec![Keepout {
            kind: KeepoutKind::Track,
            layers: vec!["F.Cu".into()],
            poly: vec![
                Pt::new(mm(14.0), mm(0.0)),
                Pt::new(mm(16.0), mm(0.0)),
                Pt::new(mm(16.0), mm(20.0)),
                Pt::new(mm(14.0), mm(20.0)),
            ],
            max_height_nm: None,
        }],
        ..Default::default()
    };
    spec.rules.min_annular_ring_nm = 50_000;
    spec.rules.via_spans = vec![
        via_span(
            "uViaTop",
            "F.Cu",
            "In1.Cu",
            Some(250_000),
            Some(100_000),
            true,
        ),
        via_span("THT", "F.Cu", "B.Cu", None, None, false),
    ];
    spec.constraints.diff_pairs = vec![DiffPairRule {
        name: "DP".into(),
        pos_net: "DP+".into(),
        neg_net: "DP-".into(),
        width_nm: Some(150_000),
        gap_nm: Some(150_000),
        ..Default::default()
    }];

    let mut board = BoardIr::from_spec(&spec).unwrap();
    let summary = route_board_ir(&mut board, &RouteOptions::default()).unwrap();
    assert_eq!(summary.unconnected_pairs, 0);
    assert!(!board.vias.is_empty());
    assert!(
        board
            .vias
            .iter()
            .all(|v| v.layers == ("F.Cu".into(), "In1.Cu".into()) && v.drill == 100_000)
    );
    assert_eq!(check_board_drc(&board).error_count, 0);
}

#[test]
fn via_span_validation_rejects_invalid_specs() {
    let mut base = BoardSpec {
        name: "span_val".into(),
        size_nm: Some([mm(20.0), mm(20.0)]),
        layers: four_layer_stack(false, false),
        ..Default::default()
    };
    for bad_spans in [
        vec![via_span("", "F.Cu", "In99.Cu", None, None, false)],
        vec![via_span("", "F.Cu", "F.Cu", None, None, false)],
        vec![
            via_span("", "F.Cu", "In1.Cu", None, None, false),
            via_span("", "In1.Cu", "F.Cu", None, None, false),
        ],
        vec![via_span("", "F.Cu", "In2.Cu", None, None, true)],
        vec![via_span(
            "bad_ring",
            "F.Cu",
            "In1.Cu",
            Some(250_000),
            Some(200_000),
            true,
        )],
    ] {
        let mut s = base.clone();
        s.rules.via_spans = bad_spans;
        assert!(BoardIr::from_spec(&s).is_err());
    }
    base.net_classes.insert(
        "BAD".into(),
        net_class("BAD", 450_000, 200_000, Some(("F.Cu", "Nope.Cu"))),
    );
    assert!(BoardIr::from_spec(&base).is_err());
}

#[test]
fn pipeline_cache_invalidates_on_via_spans_and_floorplan_option() {
    let dir = fresh_tmp_dir("cache_inval");
    let spec = BoardSpec {
        name: "cache_test".into(),
        size_nm: Some([mm(24.0), mm(18.0)]),
        layers: four_layer_stack(false, false),
        footprints: BTreeMap::from([("SMD2".into(), smd_2pin_fp(mm(0.6), mm(0.6), mm(1.6)))]),
        placements: vec![
            Placement {
                locked: false,
                ..place_at("U1", "SMD2", 6.0, 9.0, Side::Top, &[("1", "SIG")])
            },
            Placement {
                locked: false,
                ..place_at("U2", "SMD2", 18.0, 9.0, Side::Bottom, &[("1", "SIG")])
            },
        ],
        ..Default::default()
    };
    let board = BoardIr::from_spec(&spec).unwrap();
    let cfg1 = BuildOptions {
        cache_dir: dir.join(".cache"),
        use_cache: true,
        emit_outputs: false,
        ..Default::default()
    };
    let r1 = compile_board(board.clone(), &cfg1).unwrap();
    assert!(!r1.stage_hit(StageKind::Place) && !r1.stage_hit(StageKind::Route));

    let mut board2 = board.clone();
    board2.rules.min_annular_ring_nm = 50_000;
    board2.rules.via_spans = vec![via_span(
        "THT",
        "F.Cu",
        "B.Cu",
        Some(350_000),
        Some(150_000),
        false,
    )];
    let r2 = compile_board(board2, &cfg1).unwrap();
    assert!(
        r2.stage_hit(StageKind::Place)
            && !r2.stage_hit(StageKind::PowerVia)
            && !r2.stage_hit(StageKind::Route)
    );

    let mut cfg3 = cfg1;
    cfg3.place = PlaceOptions {
        floorplan: true,
        ..Default::default()
    };
    let r3 = compile_board(board, &cfg3).unwrap();
    assert!(!r3.stage_hit(StageKind::Place) && !r3.stage_hit(StageKind::Route));
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn one_layer_board_hole_to_hole_drc_catches_overlapping_holes() {
    let mut spec = BoardSpec {
        name: "one_layer_h2h".into(),
        size_nm: Some([mm(20.0), mm(20.0)]),
        layers: vec![layer("F.Cu", LayerKind::Signal, Some(Side::Top))],
        footprints: BTreeMap::from([(
            "NPTH1".into(),
            FootprintSpec::Custom {
                pads: vec![PadDef {
                    name: "1".into(),
                    kind: PadKind::Npth,
                    shape: PadShape::Circle { diameter: mm(1.0) },
                    pos: Pt::new(0, 0),
                    rot_deg: 0.0,
                    drill_nm: Some(mm(1.0)),
                    drill_size_nm: None,
                    layers: vec!["*.Cu".into()],
                    mask_margin_nm: None,
                    paste_margin_nm: None,
                }],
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
        placements: vec![
            place_at("H1", "NPTH1", 10.0, 10.0, Side::Top, &[]),
            place_at("H2", "NPTH1", 10.8, 10.0, Side::Top, &[]),
        ],
        ..Default::default()
    };
    spec.rules.hole_to_hole_nm = mm(0.5);
    let board = BoardIr::from_spec(&spec).unwrap();
    let drc = check_board_drc(&board);
    assert!(
        drc.violations
            .iter()
            .any(|v| v.kind == ViolationKind::HoleToHole)
    );
}

#[test]
fn bottom_only_net_routes_cleanly_when_only_top_blind_spans_exist() {
    let mut spec = BoardSpec {
        name: "bot_planar".into(),
        size_nm: Some([mm(24.0), mm(18.0)]),
        layers: four_layer_stack(false, false),
        footprints: BTreeMap::from([("SMD2".into(), smd_2pin_fp(mm(0.6), mm(0.6), mm(1.6)))]),
        placements: vec![
            place_at("U1", "SMD2", 6.0, 9.0, Side::Top, &[("1", "TOP_SIG")]),
            place_at("U2", "SMD2", 18.0, 9.0, Side::Top, &[("1", "TOP_SIG")]),
            place_at("U3", "SMD2", 6.0, 6.0, Side::Bottom, &[("1", "BOT_SIG")]),
            place_at("U4", "SMD2", 18.0, 6.0, Side::Bottom, &[("1", "BOT_SIG")]),
        ],
        ..Default::default()
    };
    spec.rules.min_annular_ring_nm = 50_000;
    spec.rules.via_spans = vec![via_span(
        "uViaTop",
        "F.Cu",
        "In1.Cu",
        Some(250_000),
        Some(100_000),
        true,
    )];
    let mut board = BoardIr::from_spec(&spec).unwrap();
    let summary = route_board_ir(&mut board, &RouteOptions::default()).unwrap();
    assert_eq!(
        summary.unconnected_pairs, 0,
        "failed bottom net: {summary:?}"
    );
    assert!(
        board
            .tracks
            .iter()
            .any(|t| t.net == "BOT_SIG" && t.layer == "B.Cu")
    );
    assert_eq!(check_board_drc(&board).error_count, 0);
}

#[test]
fn sequential_hdi_power_via_chaining_drops_to_in2() {
    let mut spec = BoardSpec {
        name: "hdi_power_chain".into(),
        size_nm: Some([mm(24.0), mm(20.0)]),
        layers: four_layer_stack(false, true),
        footprints: BTreeMap::from([("SMD2".into(), smd_2pin_fp(mm(0.7), mm(0.7), mm(2.0)))]),
        placements: vec![place_at(
            "U1",
            "SMD2",
            12.0,
            10.0,
            Side::Top,
            &[("1", "GND")],
        )],
        pours: vec![PourSpec {
            name: "GND_IN2".into(),
            net: "GND".into(),
            layer: "In2.Cu".into(),
            outline: vec![
                Pt::new(mm(1.0), mm(1.0)),
                Pt::new(mm(23.0), mm(1.0)),
                Pt::new(mm(23.0), mm(19.0)),
                Pt::new(mm(1.0), mm(19.0)),
            ],
            ..Default::default()
        }],
        ..Default::default()
    };
    spec.rules.via_at_smd = true;
    spec.rules.min_annular_ring_nm = 50_000;
    spec.rules.via_spans = vec![
        via_span("u1", "F.Cu", "In1.Cu", Some(250_000), Some(100_000), true),
        via_span("u2", "In1.Cu", "In2.Cu", Some(250_000), Some(100_000), true),
    ];
    let mut board = BoardIr::from_spec(&spec).unwrap();
    let pv = solve_power_vias(&mut board, &PowerViaOptions::default()).unwrap();
    assert!(pv.ok, "chained HDI power vias failed: {:?}", pv.unresolved);
    assert!(
        board
            .vias
            .iter()
            .any(|v| v.layers == ("F.Cu".into(), "In1.Cu".into()))
    );
    assert!(
        board
            .vias
            .iter()
            .any(|v| v.layers == ("In1.Cu".into(), "In2.Cu".into()))
    );
    fill_zones(&mut board);
    assert_eq!(check_board_drc(&board).error_count, 0);
}

#[test]
fn phased_reroute_nets_preserves_global_route_summary() {
    let mut spec = BoardSpec {
        name: "phased_reroute".into(),
        size_nm: Some([mm(24.0), mm(18.0)]),
        layers: four_layer_stack(false, false),
        footprints: BTreeMap::from([("SMD2".into(), smd_2pin_fp(mm(0.6), mm(0.6), mm(1.6)))]),
        placements: vec![
            place_at("U1", "SMD2", 6.0, 12.0, Side::Top, &[("1", "NET_A")]),
            place_at("U2", "SMD2", 18.0, 12.0, Side::Top, &[("1", "NET_A")]),
            place_at("U3", "SMD2", 6.0, 6.0, Side::Bottom, &[("1", "NET_B")]),
            place_at("U4", "SMD2", 18.0, 6.0, Side::Bottom, &[("1", "NET_B")]),
        ],
        ..Default::default()
    };
    spec.rules.min_annular_ring_nm = 50_000;
    spec.rules.via_spans = vec![
        via_span("TOP", "F.Cu", "In1.Cu", Some(250_000), Some(100_000), true),
        via_span("BOT", "In2.Cu", "B.Cu", Some(250_000), Some(100_000), true),
    ];
    let mut board = BoardIr::from_spec(&spec).unwrap();
    let s1 = route_board_ir(&mut board, &RouteOptions::default()).unwrap();
    assert_eq!(
        (s1.routable_nets, s1.routed_nets, s1.unconnected_pairs),
        (2, 2, 0)
    );

    let s2 = route_board_ir(
        &mut board,
        &RouteOptions {
            reroute_nets: Some(HashSet::from(["NET_A".into()])),
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(
        (s2.routable_nets, s2.routed_nets, s2.unconnected_pairs),
        (2, 2, 0)
    );
}
