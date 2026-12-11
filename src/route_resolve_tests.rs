use std::collections::{BTreeMap, HashSet};

use super::*;
use crate::drc::check_board_drc;
use crate::ir::{
    BoardSpec, DesignRules, DiffPairRule, FootprintSpec, Keepout, KeepoutKind, LayerDef, NetDef,
    PadDef, PadKind, PadShape, Placement, PourPoly, PourSpec, Side, Teardrop, TeardropTarget,
    Track, Via, mm, um,
};
use crate::route::{route_board_ir, to_viahop_board};
use crate::zones::fill_zones;

fn layer_def(
    name: &str,
    kind: LayerKind,
    side: Option<Side>,
    thickness_nm: Option<Nm>,
) -> LayerDef {
    LayerDef {
        name: name.into(),
        kind,
        side,
        thickness_nm,
    }
}

fn two_layers() -> Vec<LayerDef> {
    vec![
        layer_def("F.Cu", LayerKind::Signal, Some(Side::Top), None),
        layer_def("B.Cu", LayerKind::Signal, Some(Side::Bottom), None),
    ]
}

fn rect_outline(w_mm: f64, h_mm: f64) -> Vec<Pt> {
    vec![
        Pt::new(0, 0),
        Pt::new(mm(w_mm), 0),
        Pt::new(mm(w_mm), mm(h_mm)),
        Pt::new(0, mm(h_mm)),
    ]
}

fn rect_poly(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<Pt> {
    vec![
        Pt::new(mm(x0), mm(y0)),
        Pt::new(mm(x1), mm(y0)),
        Pt::new(mm(x1), mm(y1)),
        Pt::new(mm(x0), mm(y1)),
    ]
}

fn smd_pad(
    name: &str,
    shape: PadShape,
    y_um: f64,
    layers: &[&str],
    mask_margin: Option<Nm>,
) -> PadDef {
    PadDef {
        name: name.into(),
        kind: PadKind::Smd,
        shape,
        pos: Pt::new(0, um(y_um)),
        rot_deg: 0.0,
        drill_nm: None,
        drill_size_nm: None,
        layers: layers.iter().map(|&l| l.into()).collect(),
        mask_margin_nm: mask_margin,
        paste_margin_nm: None,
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

fn circle_fp(dia_mm: f64, layer: &str) -> FootprintSpec {
    custom_fp(vec![smd_pad(
        "1",
        PadShape::Circle {
            diameter: mm(dia_mm),
        },
        0.0,
        &[layer],
        None,
    )])
}

fn roundrect_fp(w_um: f64, h_um: f64) -> FootprintSpec {
    custom_fp(vec![smd_pad(
        "1",
        PadShape::RoundRect {
            width: um(w_um),
            height: um(h_um),
            corner_radius: um(20.0),
        },
        0.0,
        &["F.Cu", "F.Mask"],
        Some(0),
    )])
}

fn place_nm(refdes: &str, fp: &str, pos: Pt, side: Side, pins: &[(&str, &str)]) -> Placement {
    Placement {
        refdes: refdes.into(),
        footprint: fp.into(),
        pos,
        side,
        locked: true,
        pin_nets: pins.iter().map(|&(k, v)| (k.into(), v.into())).collect(),
        ..Default::default()
    }
}

fn place_mm(refdes: &str, fp: &str, x: f64, y: f64, net: &str) -> Placement {
    place_nm(refdes, fp, Pt::new(mm(x), mm(y)), Side::Top, &[("1", net)])
}

fn mk_track(net: &str, layer: &str, a: Pt, b: Pt, width: Nm, locked: bool) -> Track {
    Track {
        net: net.into(),
        layer: layer.into(),
        a,
        b,
        width,
        locked,
    }
}

fn mk_via(net: &str, pos: Pt, dia: Nm, drill: Nm, l0: &str, l1: &str, locked: bool) -> Via {
    Via {
        net: net.into(),
        pos,
        diameter: dia,
        drill,
        layers: (l0.into(), l1.into()),
        locked,
        tented: true,
    }
}

fn std_rules(via_at_smd: bool) -> DesignRules {
    DesignRules {
        track_width_nm: um(150.0),
        clearance_nm: um(150.0),
        via_dia_nm: um(400.0),
        via_drill_nm: um(200.0),
        min_annular_ring_nm: um(100.0),
        hole_to_hole_nm: um(200.0),
        edge_clearance_nm: um(300.0),
        via_at_smd,
        ..Default::default()
    }
}

fn run_resolve(
    board: &mut BoardIr,
    cfg: &RouteOptions,
    ignored: &HashSet<String>,
    targets: Option<&HashSet<String>>,
) -> usize {
    let vboard = to_viahop_board(board, ignored, cfg.via_at_smd).unwrap();
    let mut acc = PhaseAccum::default();
    resolve_post_route_conflicts(
        board,
        &vboard,
        cfg,
        ignored,
        targets,
        &LengthConstraints::default(),
        None,
        None,
        &mut acc,
    )
    .unwrap()
}

#[test]
fn conflict_reroute_respects_current_restricted_layers() {
    let smd_tight = PadShape::RoundRect {
        width: um(450.0),
        height: um(220.0),
        corner_radius: um(40.0),
    };
    let spec = BoardSpec {
        name: "resolve_curr_layers".into(),
        outline: rect_outline(22.0, 14.0),
        layers: vec![
            layer_def("F.Cu", LayerKind::Signal, Some(Side::Top), Some(35_000)),
            layer_def("In1.Cu", LayerKind::Plane, None, Some(17_500)),
            layer_def("In2.Cu", LayerKind::Signal, None, Some(17_500)),
            layer_def("In3.Cu", LayerKind::Plane, None, Some(17_500)),
            layer_def("In4.Cu", LayerKind::Signal, None, Some(17_500)),
            layer_def("B.Cu", LayerKind::Signal, Some(Side::Bottom), Some(35_000)),
        ],
        footprints: BTreeMap::from([
            (
                "TIGHT2".into(),
                custom_fp(vec![
                    smd_pad("1", smd_tight.clone(), -200.0, &["F.Cu", "F.Mask"], None),
                    smd_pad("2", smd_tight, 200.0, &["F.Cu", "F.Mask"], None),
                ]),
            ),
            ("P1".into(), circle_fp(0.6, "F.Cu")),
        ]),
        placements: vec![
            place_nm(
                "U1",
                "TIGHT2",
                Pt::new(mm(4.1), mm(7.0)),
                Side::Top,
                &[("1", "PWR_500"), ("2", "BLK_PAD")],
            ),
            place_mm("J1", "P1", 17.0, 7.0, "PWR_500"),
            place_mm("L1", "P1", 12.0, 6.2, "LOCKED_F"),
            place_mm("L2", "P1", 12.0, 7.8, "LOCKED_F"),
        ],
        keepouts: vec![Keepout {
            kind: KeepoutKind::Track,
            layers: vec!["F.Cu".into()],
            poly: rect_poly(9.0, 0.0, 11.0, 14.0),
            max_height_nm: None,
        }],
        nets: BTreeMap::from([(
            "PWR_500".into(),
            NetDef {
                max_current_ma: Some(500.0),
                ..Default::default()
            },
        )]),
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
    board.tracks = vec![
        mk_track(
            "LOCKED_F",
            "F.Cu",
            Pt::new(mm(12.0), mm(6.2)),
            Pt::new(mm(12.0), mm(7.8)),
            um(150.0),
            true,
        ),
        mk_track(
            "PWR_500",
            "F.Cu",
            Pt::new(mm(4.1), mm(6.8)),
            Pt::new(mm(17.0), mm(7.0)),
            um(120.0),
            false,
        ),
    ];

    let ignored = HashSet::from(["LOCKED_F".into()]);
    let vboard = to_viahop_board(&board, &ignored, None).unwrap();
    let batches = partition_targets_by_span(&board, &vboard, HashSet::from(["PWR_500".into()]));
    assert_eq!(batches.len(), 1);
    assert_eq!(batches[0].0.as_deref(), Some([0usize, 5usize].as_slice()));

    run_resolve(&mut board, &RouteOptions::default(), &ignored, None);
    assert!(
        board
            .tracks
            .iter()
            .all(|t| t.net != "PWR_500" || (t.layer == "F.Cu" || t.layer == "B.Cu"))
    );
    let drc = check_board_drc(&board);
    assert!(
        drc.passed,
        "conflict-rerouted board must pass DRC: {:?}",
        drc.violations
    );
}

#[test]
fn step0_recenters_offcenter_pofv_drill_breakout_and_reroutes_narrow_pad() {
    let pad_center = Pt::new(mm(5.0) + um(37.0), mm(7.0));
    let spec = BoardSpec {
        name: "step0_recenter".into(),
        outline: rect_outline(20.0, 14.0),
        layers: two_layers(),
        footprints: BTreeMap::from([
            ("LEAD200".into(), roundrect_fp(200.0, 600.0)),
            ("BOT".into(), roundrect_fp(600.0, 600.0)),
        ]),
        placements: vec![
            place_nm("U1", "LEAD200", pad_center, Side::Top, &[("1", "SIG")]),
            place_nm(
                "U2",
                "BOT",
                Pt::new(mm(15.0), mm(7.0)),
                Side::Bottom,
                &[("1", "SIG")],
            ),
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
    let pofv_cfg = RouteOptions {
        via_at_smd: Some(true),
        ..Default::default()
    };

    // Case 1: 200 um x 600 um lead with off-center 150 um drill breaking outside edge.
    let mut board = BoardIr::from_spec(&spec).unwrap();
    let breakout_pos = Pt::new(pad_center.x + um(130.0), pad_center.y);
    board.vias.push(mk_via(
        "SIG",
        breakout_pos,
        um(250.0),
        um(150.0),
        "F.Cu",
        "B.Cu",
        false,
    ));
    board.tracks.push(mk_track(
        "SIG",
        "B.Cu",
        breakout_pos,
        Pt::new(mm(15.0), mm(7.0)),
        um(100.0),
        false,
    ));
    assert!(
        check_board_drc(&board)
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::ViaAtSmd && v.severity == Severity::Error)
    );
    run_resolve(&mut board, &pofv_cfg, &HashSet::new(), None);
    let drc = check_board_drc(&board);
    assert!(
        drc.passed,
        "Step 0 recenter failed DRC: {:?}",
        drc.violations
    );
    assert_eq!(board.vias[0].pos, pad_center);

    // Case 1b: recentering stretches B.Cu track across a keepout -> Step 0 reroutes SIG to pinned center.
    let mut board_1b = BoardIr::from_spec(&spec).unwrap();
    let breakout_1b = Pt::new(pad_center.x, pad_center.y + um(280.0));
    board_1b.keepouts = vec![
        Keepout {
            kind: KeepoutKind::Track,
            layers: vec!["F.Cu".into()],
            poly: rect_poly(6.5, 0.0, 13.5, 14.0),
            max_height_nm: None,
        },
        Keepout {
            kind: KeepoutKind::Via,
            layers: vec!["F.Cu".into(), "B.Cu".into()],
            poly: rect_poly(14.0, 6.0, 16.0, 8.0),
            max_height_nm: None,
        },
        Keepout {
            kind: KeepoutKind::Track,
            layers: vec!["B.Cu".into()],
            poly: rect_poly(5.2, 6.95, 5.4, 7.05),
            max_height_nm: None,
        },
    ];
    board_1b.vias.push(mk_via(
        "SIG",
        breakout_1b,
        um(250.0),
        um(150.0),
        "F.Cu",
        "B.Cu",
        false,
    ));
    board_1b.tracks.push(mk_track(
        "SIG",
        "B.Cu",
        breakout_1b,
        Pt::new(mm(15.0), mm(7.0)),
        um(100.0),
        false,
    ));
    run_resolve(&mut board_1b, &pofv_cfg, &HashSet::new(), None);
    let drc_1b = check_board_drc(&board_1b);
    assert!(
        drc_1b.passed,
        "Step 0 stretched-track reroute failed DRC: {:?}",
        drc_1b.violations
    );
    assert!(!board_1b.tracks.is_empty() && !board_1b.vias.is_empty());

    // Case 2: narrow 120 um pad cannot contain 150 um drill -> Step 0 BlockPadVia reroutes outside pad.
    let mut narrow_spec = spec;
    narrow_spec.name = "step0_narrow_block".into();
    narrow_spec
        .footprints
        .insert("LEAD120".into(), roundrect_fp(120.0, 600.0));
    narrow_spec.placements[0].footprint = "LEAD120".into();
    let mut board_2 = BoardIr::from_spec(&narrow_spec).unwrap();
    board_2.vias.push(mk_via(
        "SIG",
        pad_center,
        um(250.0),
        um(150.0),
        "F.Cu",
        "B.Cu",
        false,
    ));
    board_2.tracks.push(mk_track(
        "SIG",
        "B.Cu",
        pad_center,
        Pt::new(mm(15.0), mm(7.0)),
        um(100.0),
        false,
    ));
    run_resolve(&mut board_2, &pofv_cfg, &HashSet::new(), None);
    let drc_2 = check_board_drc(&board_2);
    assert!(
        drc_2.passed,
        "Step 0 narrow-pad BlockPadVia failed DRC: {:?}",
        drc_2.violations
    );
    assert!(
        board_2
            .vias
            .iter()
            .all(|v| v.pos.dist(pad_center) >= um(135.0) as f64),
        "Step 0 left via inside 120 um pad: {:?}",
        board_2.vias
    );
}

#[test]
fn step0_shift_collapse_prunes_resulting_single_layer_via() {
    let spec = BoardSpec {
        name: "step0_collapse_prune".into(),
        outline: rect_outline(20.0, 14.0),
        layers: two_layers(),
        footprints: BTreeMap::from([
            ("LEAD200".into(), roundrect_fp(200.0, 600.0)),
            ("PAD600".into(), roundrect_fp(600.0, 600.0)),
        ]),
        placements: vec![
            place_mm("U1", "LEAD200", 5.0, 7.0, "SIG"),
            place_mm("U2", "PAD600", 15.0, 7.0, "SIG"),
        ],
        rules: DesignRules {
            track_width_nm: um(100.0),
            clearance_nm: um(90.0),
            via_dia_nm: um(280.0),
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
    let pad_center = Pt::new(mm(5.0), mm(7.0));
    let breakout_pos = Pt::new(pad_center.x + um(130.0), pad_center.y);
    board.vias.push(mk_via(
        "SIG",
        breakout_pos,
        um(280.0),
        um(150.0),
        "F.Cu",
        "B.Cu",
        false,
    ));
    // F.Cu connects U1.1 and U2.1; B.Cu 130 um stub sits inside via radius so it collapses on shift.
    board.tracks = vec![
        mk_track(
            "SIG",
            "F.Cu",
            pad_center,
            Pt::new(mm(15.0), mm(7.0)),
            um(100.0),
            false,
        ),
        mk_track("SIG", "B.Cu", breakout_pos, pad_center, um(100.0), false),
    ];
    let pre = check_board_drc(&board);
    assert!(
        pre.violations
            .iter()
            .all(|v| v.kind == ViolationKind::ViaAtSmd)
            && !pre.violations.is_empty(),
        "expected only ViaAtSmd before Step 0, got {:?}",
        pre.violations
    );

    run_resolve(
        &mut board,
        &RouteOptions {
            via_at_smd: Some(true),
            ..Default::default()
        },
        &HashSet::new(),
        None,
    );
    let drc = check_board_drc(&board);
    assert!(
        drc.passed,
        "Step 0 collapse must prune 1-layer via cleanly: {:?}",
        drc.violations
    );
    assert!(
        board.vias.is_empty(),
        "collapsed 1-layer via must be pruned"
    );
}

#[test]
fn resolve_prunes_unlocked_dangling_via_with_zero_copper_errors_and_respects_scope() {
    let rect = rect_poly(0.5, 13.5, 19.5, 17.5);
    let spec = BoardSpec {
        name: "zero_copper_dangling_scope".into(),
        outline: rect_outline(20.0, 18.0),
        layers: vec![
            layer_def("F.Cu", LayerKind::Signal, Some(Side::Top), None),
            layer_def("In1.Cu", LayerKind::Plane, None, None),
            layer_def("In2.Cu", LayerKind::Signal, None, None),
            layer_def("B.Cu", LayerKind::Signal, Some(Side::Bottom), None),
        ],
        footprints: BTreeMap::from([
            ("PF".into(), circle_fp(0.6, "F.Cu")),
            ("PI2".into(), circle_fp(0.6, "In2.Cu")),
        ]),
        placements: vec![
            place_mm("A1", "PF", 3.0, 4.0, "SIG"),
            place_mm("A2", "PF", 17.0, 4.0, "SIG"),
            place_mm("B1", "PF", 3.0, 8.0, "OTHER"),
            place_mm("B2", "PF", 17.0, 8.0, "OTHER"),
            place_mm("I1", "PF", 3.0, 12.0, "IGN"),
            place_mm("I2", "PF", 17.0, 12.0, "IGN"),
            place_mm("G1", "PI2", 5.0, 15.0, "GND"),
            place_mm("G2", "PI2", 15.0, 15.0, "GND"),
        ],
        pours: vec![
            PourSpec {
                name: "GND_PLANE".into(),
                net: "GND".into(),
                layer: "In1.Cu".into(),
                outline: rect.clone(),
                ..Default::default()
            },
            PourSpec {
                name: "GND_BOT".into(),
                net: "GND".into(),
                layer: "B.Cu".into(),
                outline: rect.clone(),
                ..Default::default()
            },
        ],
        rules: std_rules(true),
        ..Default::default()
    };
    let mut board = BoardIr::from_spec(&spec).unwrap();
    board.tracks = vec![
        mk_track(
            "SIG",
            "F.Cu",
            Pt::new(mm(3.0), mm(4.0)),
            Pt::new(mm(17.0), mm(4.0)),
            um(150.0),
            false,
        ),
        mk_track(
            "OTHER",
            "F.Cu",
            Pt::new(mm(3.0), mm(8.0)),
            Pt::new(mm(17.0), mm(8.0)),
            um(150.0),
            false,
        ),
        mk_track(
            "IGN",
            "F.Cu",
            Pt::new(mm(3.0), mm(12.0)),
            Pt::new(mm(17.0), mm(12.0)),
            um(150.0),
            false,
        ),
    ];
    // Populate both plane and signal filled_pours so SignalPourGuard strips B.Cu while keeping In1.Cu.
    board.filled_pours = vec![
        FilledPour {
            net: "GND".into(),
            layer: "In1.Cu".into(),
            priority: 0,
            polys: vec![PourPoly {
                outer: rect.clone(),
                holes: Vec::new(),
            }],
        },
        FilledPour {
            net: "GND".into(),
            layer: "B.Cu".into(),
            priority: 0,
            polys: vec![PourPoly {
                outer: rect,
                holes: Vec::new(),
            }],
        },
    ];
    let sig_unlocked = mk_via(
        "SIG",
        Pt::new(mm(10.0), mm(4.0)),
        um(400.0),
        um(200.0),
        "F.Cu",
        "B.Cu",
        false,
    );
    let sig_locked = mk_via(
        "SIG",
        Pt::new(mm(6.0), mm(4.0)),
        um(400.0),
        um(200.0),
        "F.Cu",
        "B.Cu",
        true,
    );
    let other_unlocked = mk_via(
        "OTHER",
        Pt::new(mm(10.0), mm(8.0)),
        um(400.0),
        um(200.0),
        "F.Cu",
        "B.Cu",
        false,
    );
    let ign_unlocked = mk_via(
        "IGN",
        Pt::new(mm(10.0), mm(12.0)),
        um(400.0),
        um(200.0),
        "F.Cu",
        "B.Cu",
        false,
    );
    let gnd_bot_1 = mk_via(
        "GND",
        Pt::new(mm(5.0), mm(15.0)),
        um(400.0),
        um(200.0),
        "In2.Cu",
        "B.Cu",
        false,
    );
    let gnd_bot_2 = mk_via(
        "GND",
        Pt::new(mm(15.0), mm(15.0)),
        um(400.0),
        um(200.0),
        "In2.Cu",
        "B.Cu",
        false,
    );
    board.vias = vec![
        sig_unlocked.clone(),
        sig_locked.clone(),
        other_unlocked.clone(),
        ign_unlocked.clone(),
        gnd_bot_1.clone(),
        gnd_bot_2.clone(),
    ];

    let ignored = HashSet::from(["IGN".into()]);
    let targets = HashSet::from(["SIG".into(), "GND".into()]);
    run_resolve(
        &mut board,
        &RouteOptions {
            via_at_smd: Some(true),
            ..Default::default()
        },
        &ignored,
        Some(&targets),
    );

    assert!(!board.vias.contains(&sig_unlocked));
    assert!(board.vias.contains(&sig_locked));
    assert!(board.vias.contains(&other_unlocked));
    assert!(board.vias.contains(&ign_unlocked));
    assert!(board.vias.contains(&gnd_bot_1) && board.vias.contains(&gnd_bot_2));
}

#[test]
fn same_layer_bridge_via_not_pruned_to_open_net_and_rerouted_cleanly() {
    let spec = BoardSpec {
        name: "same_layer_bridge".into(),
        outline: rect_outline(14.0, 10.0),
        layers: two_layers(),
        footprints: BTreeMap::from([("PAD".into(), circle_fp(0.4, "F.Cu"))]),
        placements: vec![
            place_mm("P1", "PAD", 2.0, 5.0, "SIG"),
            place_mm("P2", "PAD", 10.0, 5.0, "SIG"),
        ],
        rules: std_rules(false),
        ..Default::default()
    };
    let mut board = BoardIr::from_spec(&spec).unwrap();
    // Via at x=2.30 (r=0.20) bridges P1 at x=2.0 (r=0.20) and track starting at x=2.40 (r=0.075).
    board.vias.push(mk_via(
        "SIG",
        Pt::new(mm(2.30), mm(5.0)),
        mm(0.4),
        mm(0.2),
        "F.Cu",
        "B.Cu",
        false,
    ));
    board.tracks.push(mk_track(
        "SIG",
        "F.Cu",
        Pt::new(mm(2.40), mm(5.0)),
        Pt::new(mm(10.0), mm(5.0)),
        um(150.0),
        false,
    ));
    assert!(
        check_board_drc(&board)
            .violations
            .iter()
            .all(|v| v.kind != ViolationKind::OpenNet)
    );

    let mut prune_only = board.clone();
    run_resolve(
        &mut prune_only,
        &RouteOptions {
            max_passes: 0,
            multi_start: 1,
            optimize: false,
            ..Default::default()
        },
        &HashSet::new(),
        None,
    );
    assert!(
        check_board_drc(&prune_only)
            .violations
            .iter()
            .all(|v| v.kind != ViolationKind::OpenNet),
        "pruning a 1-layer same-layer bridge via must never create OpenNet"
    );

    run_resolve(&mut board, &RouteOptions::default(), &HashSet::new(), None);
    let drc = check_board_drc(&board);
    assert!(
        drc.passed,
        "resolve_post_route_conflicts must reroute same-layer bridge via cleanly: {:?}",
        drc.violations
    );
}

#[test]
fn dogbone_over_80um_peels_on_via_prune_while_standalone_stub_stays() {
    let spec = BoardSpec {
        name: "dogbone_peel".into(),
        outline: rect_outline(20.0, 16.0),
        layers: two_layers(),
        footprints: BTreeMap::from([("PAD".into(), circle_fp(0.6, "F.Cu"))]),
        placements: vec![
            place_mm("S1", "PAD", 3.0, 4.0, "SIG"),
            place_mm("S2", "PAD", 17.0, 4.0, "SIG"),
            place_mm("K1", "PAD", 3.0, 8.0, "KEEP"),
            place_mm("K2", "PAD", 17.0, 8.0, "KEEP"),
            place_mm("G1", "PAD", 3.0, 12.0, "GND"),
            place_mm("G2", "PAD", 17.0, 12.0, "GND"),
        ],
        pours: vec![PourSpec {
            name: "GND_BOT".into(),
            net: "GND".into(),
            layer: "B.Cu".into(),
            outline: rect_poly(0.5, 10.0, 19.5, 15.5),
            min_width_nm: um(200.0),
            thermal_relief: false,
            remove_islands: true,
            ..Default::default()
        }],
        keepouts: vec![Keepout {
            kind: KeepoutKind::Copper,
            layers: vec!["B.Cu".into()],
            poly: rect_poly(9.5, 11.5, 11.5, 13.5),
            max_height_nm: None,
        }],
        rules: std_rules(true),
        ..Default::default()
    };
    let mut board = BoardIr::from_spec(&spec).unwrap();
    let keep_stub = mk_track(
        "KEEP",
        "F.Cu",
        Pt::new(mm(10.0), mm(8.0)),
        Pt::new(mm(10.0), mm(8.25)),
        um(150.0),
        false,
    );
    let sig_dog_1 = mk_track(
        "SIG",
        "F.Cu",
        Pt::new(mm(10.0), mm(4.0)),
        Pt::new(mm(10.0), mm(4.3)),
        um(150.0),
        false,
    );
    let sig_dog_2 = mk_track(
        "SIG",
        "F.Cu",
        Pt::new(mm(10.0), mm(4.3)),
        Pt::new(mm(10.3), mm(4.3)),
        um(150.0),
        false,
    );
    let gnd_dog = mk_track(
        "GND",
        "F.Cu",
        Pt::new(mm(10.0), mm(12.0)),
        Pt::new(mm(10.0), mm(12.35)),
        um(150.0),
        false,
    );
    board.tracks = vec![
        mk_track(
            "SIG",
            "F.Cu",
            Pt::new(mm(3.0), mm(4.0)),
            Pt::new(mm(17.0), mm(4.0)),
            um(150.0),
            false,
        ),
        sig_dog_1.clone(),
        sig_dog_2.clone(),
        mk_track(
            "KEEP",
            "F.Cu",
            Pt::new(mm(3.0), mm(8.0)),
            Pt::new(mm(17.0), mm(8.0)),
            um(150.0),
            false,
        ),
        keep_stub.clone(),
        mk_track(
            "GND",
            "F.Cu",
            Pt::new(mm(3.0), mm(12.0)),
            Pt::new(mm(17.0), mm(12.0)),
            um(150.0),
            false,
        ),
        gnd_dog.clone(),
    ];
    let sig_dead_via = mk_via(
        "SIG",
        Pt::new(mm(10.3), mm(4.3)),
        um(400.0),
        um(200.0),
        "F.Cu",
        "B.Cu",
        false,
    );
    let gnd_v1 = mk_via(
        "GND",
        Pt::new(mm(3.0), mm(12.0)),
        um(400.0),
        um(200.0),
        "F.Cu",
        "B.Cu",
        false,
    );
    let gnd_v2 = mk_via(
        "GND",
        Pt::new(mm(17.0), mm(12.0)),
        um(400.0),
        um(200.0),
        "F.Cu",
        "B.Cu",
        false,
    );
    let gnd_ko_via = mk_via(
        "GND",
        Pt::new(mm(10.0), mm(12.35)),
        um(400.0),
        um(200.0),
        "F.Cu",
        "B.Cu",
        false,
    );
    board.vias = vec![
        sig_dead_via.clone(),
        gnd_v1.clone(),
        gnd_v2.clone(),
        gnd_ko_via.clone(),
    ];

    // Part A1: direct prune peels SIG via + both 300 um dogbone legs while leaving KEEP's standalone 250 um stub untouched.
    let mut direct = board.clone();
    let (pt_dir, pv_dir) = prune_dead_end_stubs_on_board(
        &mut direct,
        &HashSet::new(),
        Some(&HashSet::from(["SIG".into(), "KEEP".into()])),
        PrunePours::PreZone(&[]),
        true,
    );
    assert_eq!((pt_dir, pv_dir), (2, 1));
    assert!(!direct.vias.contains(&sig_dead_via));
    assert!(!direct.tracks.contains(&sig_dog_1) && !direct.tracks.contains(&sig_dog_2));
    assert!(
        direct.tracks.contains(&keep_stub),
        "standalone >80 um stub not attached to deleted via must remain untouched"
    );

    // Part A2: resolve_post_route_conflicts prunes SIG via + dogbone on entry while leaving non-target KEEP untouched.
    let mut prezone = board.clone();
    let drc_errs = run_resolve(
        &mut prezone,
        &RouteOptions {
            max_passes: 0,
            multi_start: 1,
            optimize: false,
            via_at_smd: Some(true),
            ..Default::default()
        },
        &HashSet::new(),
        Some(&HashSet::from(["SIG".into()])),
    );
    assert!(!prezone.vias.contains(&sig_dead_via));
    assert!(!prezone.tracks.contains(&sig_dog_1) && !prezone.tracks.contains(&sig_dog_2));
    assert!(prezone.tracks.contains(&keep_stub));
    assert_eq!(
        drc_errs, 1,
        "only KEEP's standalone TrackDangling should remain"
    );

    // Part A3: targeting KEEP exercises actionable TrackDangling reroute in Step 1.
    let mut resolve_keep = prezone.clone();
    run_resolve(
        &mut resolve_keep,
        &RouteOptions {
            via_at_smd: Some(true),
            ..Default::default()
        },
        &HashSet::new(),
        Some(&HashSet::from(["KEEP".into()])),
    );
    assert!(
        check_board_drc(&resolve_keep)
            .violations
            .iter()
            .all(|v| v.kind != ViolationKind::TrackDangling),
        "Step 1 must resolve actionable TrackDangling on KEEP"
    );

    // Part B: post-zone prune peels GND keepout-voided via + 350 um dogbone cleanly.
    board.tracks.retain(|t| t != &keep_stub);
    fill_zones(&mut board);
    let (pt, pv) =
        prune_dead_end_stubs_on_board(&mut board, &HashSet::new(), None, PrunePours::Filled, false);
    assert_eq!((pt, pv), (3, 2));
    assert!(!board.vias.contains(&gnd_ko_via));
    assert!(!board.tracks.contains(&gnd_dog));
    assert!(board.vias.contains(&gnd_v1) && board.vias.contains(&gnd_v2));
    fill_zones(&mut board);
    let drc = check_board_drc(&board);
    assert!(
        drc.passed,
        "post-zone dogbone peel must pass DRC: {:?}",
        drc.violations
    );
}

#[test]
fn bridge_via_in_voided_pour_spec_keepout_not_pruned() {
    let outline = rect_poly(0.5, 0.5, 13.5, 9.5);
    let spec = BoardSpec {
        name: "bridge_voided_pour".into(),
        outline: rect_outline(14.0, 10.0),
        layers: two_layers(),
        footprints: BTreeMap::from([("PAD".into(), circle_fp(0.4, "F.Cu"))]),
        placements: vec![
            place_mm("P1", "PAD", 2.0, 5.0, "GND"),
            place_mm("P2", "PAD", 10.0, 5.0, "GND"),
        ],
        pours: vec![PourSpec {
            name: "GND_TOP".into(),
            net: "GND".into(),
            layer: "F.Cu".into(),
            outline: outline.clone(),
            ..Default::default()
        }],
        keepouts: vec![Keepout {
            kind: KeepoutKind::Copper,
            layers: vec!["F.Cu".into()],
            poly: rect_poly(1.5, 4.0, 3.0, 6.0),
            max_height_nm: None,
        }],
        rules: std_rules(false),
        ..Default::default()
    };
    let mut board = BoardIr::from_spec(&spec).unwrap();
    board.vias.push(mk_via(
        "GND",
        Pt::new(mm(2.30), mm(5.0)),
        mm(0.4),
        mm(0.2),
        "F.Cu",
        "B.Cu",
        false,
    ));
    board.tracks.push(mk_track(
        "GND",
        "F.Cu",
        Pt::new(mm(2.40), mm(5.0)),
        Pt::new(mm(10.0), mm(5.0)),
        um(150.0),
        false,
    ));

    let (pt, pv) = prune_dead_end_stubs_on_board(
        &mut board,
        &HashSet::new(),
        None,
        PrunePours::PreZone(&[]),
        true,
    );
    assert_eq!(
        (pt, pv),
        (0, 0),
        "unfilled PourSpec must not act as a connectivity bridge"
    );
    assert_eq!(board.vias.len(), 1);
    assert!(
        check_board_drc(&board)
            .violations
            .iter()
            .all(|v| v.kind != ViolationKind::OpenNet)
    );

    // Stale stripped signal pour must likewise never be trusted as a bridge.
    let stale_stripped = vec![FilledPour {
        net: "GND".into(),
        layer: "F.Cu".into(),
        priority: 0,
        polys: vec![PourPoly {
            outer: outline,
            holes: Vec::new(),
        }],
    }];
    let mut no_spec = board.clone();
    no_spec.pours.clear();
    let (pt2, pv2) = prune_dead_end_stubs_on_board(
        &mut no_spec,
        &HashSet::new(),
        None,
        PrunePours::PreZone(&stale_stripped),
        true,
    );
    assert_eq!((pt2, pv2), (0, 0));
    assert_eq!(no_spec.vias.len(), 1);
}

#[test]
fn prezone_pour_filter_does_not_suppress_wrong_layer_or_outside_outline() {
    let spec = BoardSpec {
        name: "prezone_geom_filter".into(),
        outline: rect_outline(20.0, 12.0),
        layers: two_layers(),
        footprints: BTreeMap::from([("PAD".into(), circle_fp(0.6, "F.Cu"))]),
        placements: vec![
            place_mm("G1", "PAD", 3.0, 6.0, "GND"),
            place_mm("G2", "PAD", 17.0, 6.0, "GND"),
        ],
        pours: vec![PourSpec {
            name: "GND_PARTIAL_BOT".into(),
            net: "GND".into(),
            layer: "B.Cu".into(),
            outline: rect_poly(1.0, 1.0, 8.0, 11.0),
            ..Default::default()
        }],
        rules: std_rules(true),
        ..Default::default()
    };
    let mut board = BoardIr::from_spec(&spec).unwrap();
    board.tracks = vec![
        mk_track(
            "GND",
            "F.Cu",
            Pt::new(mm(3.0), mm(6.0)),
            Pt::new(mm(17.0), mm(6.0)),
            um(150.0),
            false,
        ),
        // Dangling F.Cu stub on pour net GND (pour is only on B.Cu!).
        mk_track(
            "GND",
            "F.Cu",
            Pt::new(mm(4.0), mm(6.0)),
            Pt::new(mm(4.0), mm(8.0)),
            um(150.0),
            false,
        ),
    ];
    board.vias = vec![
        // Inside partial B.Cu pour outline -> legitimately pending.
        mk_via(
            "GND",
            Pt::new(mm(3.0), mm(6.0)),
            um(400.0),
            um(200.0),
            "F.Cu",
            "B.Cu",
            false,
        ),
        // Outside partial B.Cu pour outline (x=14 > 8) -> real ViaDangling.
        mk_via(
            "GND",
            Pt::new(mm(14.0), mm(6.0)),
            um(400.0),
            um(200.0),
            "F.Cu",
            "B.Cu",
            false,
        ),
    ];

    let viols = check_board_drc(&board).violations;
    let f_track = viols
        .iter()
        .find(|v| v.kind == ViolationKind::TrackDangling && v.layer == "F.Cu")
        .expect("expected F.Cu TrackDangling");
    let inside_via = viols
        .iter()
        .find(|v| v.kind == ViolationKind::ViaDangling && v.pos_nm == Pt::new(mm(3.0), mm(6.0)))
        .expect("expected pre-zone ViaDangling inside pour outline");
    let outside_via = viols
        .iter()
        .find(|v| v.kind == ViolationKind::ViaDangling && v.pos_nm == Pt::new(mm(14.0), mm(6.0)))
        .expect("expected ViaDangling outside pour outline");

    assert!(!violation_covered_by_pending_pour(&board, f_track, &[]));
    assert!(violation_covered_by_pending_pour(&board, inside_via, &[]));
    assert!(!violation_covered_by_pending_pour(&board, outside_via, &[]));
    assert_eq!(
        count_unlocked_routed_drc_errors(&mut board, None, &HashSet::new(), Some(true)),
        2
    );
}

#[test]
fn existing_filled_teardrop_anchors_via_layer_against_pruning() {
    let spec = BoardSpec {
        name: "teardrop_via_anchor".into(),
        outline: rect_outline(20.0, 10.0),
        layers: two_layers(),
        footprints: BTreeMap::from([("PAD".into(), circle_fp(0.6, "F.Cu"))]),
        placements: vec![
            place_mm("P1", "PAD", 3.0, 5.0, "SIG"),
            place_mm("P2", "PAD", 17.0, 5.0, "SIG"),
        ],
        rules: std_rules(false),
        ..Default::default()
    };
    let mut board = BoardIr::from_spec(&spec).unwrap();
    board.tracks.push(mk_track(
        "SIG",
        "F.Cu",
        Pt::new(mm(3.0), mm(5.0)),
        Pt::new(mm(17.0), mm(5.0)),
        um(150.0),
        false,
    ));
    board.vias.push(mk_via(
        "SIG",
        Pt::new(mm(10.0), mm(5.0)),
        um(400.0),
        um(200.0),
        "F.Cu",
        "B.Cu",
        false,
    ));
    board.filled_teardrops.push(Teardrop {
        net: "SIG".into(),
        layer: "B.Cu".into(),
        target: TeardropTarget::Via,
        anchor: Pt::new(mm(10.0), mm(5.0)),
        poly: rect_poly(9.8, 4.8, 10.2, 5.2),
    });

    let (pt, pv) =
        prune_dead_end_stubs_on_board(&mut board, &HashSet::new(), None, PrunePours::Filled, true);
    assert_eq!(
        (pt, pv),
        (0, 0),
        "pre-existing B.Cu teardrop anchors via's second layer"
    );
    assert_eq!(board.vias.len(), 1);

    board.filled_teardrops.clear();
    let (_, pv2) =
        prune_dead_end_stubs_on_board(&mut board, &HashSet::new(), None, PrunePours::Filled, true);
    assert_eq!(pv2, 1);
    assert!(board.vias.is_empty());
}

#[test]
fn two_hop_uturn_meander_grazing_via_pruned_cleanly() {
    let spec = BoardSpec {
        name: "uturn_meander_via".into(),
        outline: rect_outline(18.0, 12.0),
        layers: two_layers(),
        footprints: BTreeMap::from([("PAD".into(), circle_fp(0.6, "F.Cu"))]),
        placements: vec![
            place_mm("P1", "PAD", 2.0, 5.0, "SIG"),
            place_mm("P2", "PAD", 14.0, 7.0, "SIG"),
        ],
        rules: std_rules(false),
        ..Default::default()
    };
    let mut board = BoardIr::from_spec(&spec).unwrap();
    // U-turn legs at y=5.0 and y=5.30 (150 um apart edge-to-edge) bridged via T1 at x=8.0.
    board.tracks = vec![
        mk_track(
            "SIG",
            "F.Cu",
            Pt::new(mm(2.0), mm(5.0)),
            Pt::new(mm(8.0), mm(5.0)),
            um(150.0),
            false,
        ),
        mk_track(
            "SIG",
            "F.Cu",
            Pt::new(mm(8.0), mm(5.0)),
            Pt::new(mm(8.0), mm(5.30)),
            um(150.0),
            false,
        ),
        mk_track(
            "SIG",
            "F.Cu",
            Pt::new(mm(8.0), mm(5.30)),
            Pt::new(mm(4.0), mm(5.30)),
            um(150.0),
            false,
        ),
        mk_track(
            "SIG",
            "F.Cu",
            Pt::new(mm(4.0), mm(5.30)),
            Pt::new(mm(4.0), mm(7.0)),
            um(150.0),
            false,
        ),
        mk_track(
            "SIG",
            "F.Cu",
            Pt::new(mm(4.0), mm(7.0)),
            Pt::new(mm(14.0), mm(7.0)),
            um(150.0),
            false,
        ),
    ];
    // Via at (6.0, 5.15) with r=200 um grazes both T0 and T2 without touching T1 at x=8.0.
    board.vias.push(mk_via(
        "SIG",
        Pt::new(mm(6.0), mm(5.15)),
        um(400.0),
        um(200.0),
        "F.Cu",
        "B.Cu",
        false,
    ));

    let (pt, pv) =
        prune_dead_end_stubs_on_board(&mut board, &HashSet::new(), None, PrunePours::Filled, false);
    assert_eq!(
        (pt, pv),
        (0, 1),
        "2-hop connected U-turn grazing via must be pruned"
    );
    assert!(board.vias.is_empty());
    let drc = check_board_drc(&board);
    assert!(
        drc.passed,
        "board after pruning U-turn grazing via must pass DRC: {:?}",
        drc.violations
    );

    // Negative check: redundant loop where removing via leaves a track endpoint unanchored must NOT prune.
    let mut loop_board = BoardIr::from_spec(&spec).unwrap();
    loop_board.tracks = vec![
        mk_track(
            "SIG",
            "F.Cu",
            Pt::new(mm(2.0), mm(5.0)),
            Pt::new(mm(6.0), mm(5.0)),
            um(150.0),
            false,
        ),
        mk_track(
            "SIG",
            "F.Cu",
            Pt::new(mm(2.0), mm(5.0)),
            Pt::new(mm(2.0), mm(5.30)),
            um(150.0),
            false,
        ),
        mk_track(
            "SIG",
            "F.Cu",
            Pt::new(mm(2.0), mm(5.30)),
            Pt::new(mm(14.0), mm(5.30)),
            um(150.0),
            false,
        ),
        mk_track(
            "SIG",
            "F.Cu",
            Pt::new(mm(14.0), mm(5.30)),
            Pt::new(mm(14.0), mm(7.0)),
            um(150.0),
            false,
        ),
    ];
    loop_board.vias.push(mk_via(
        "SIG",
        Pt::new(mm(6.0), mm(5.15)),
        um(400.0),
        um(200.0),
        "F.Cu",
        "B.Cu",
        false,
    ));
    let (_, pv_loop) = prune_dead_end_stubs_on_board(
        &mut loop_board,
        &HashSet::new(),
        None,
        PrunePours::Filled,
        false,
    );
    assert_eq!(
        pv_loop, 0,
        "must not break redundant loop into unanchored track end"
    );
    assert_eq!(loop_board.vias.len(), 1);
}

#[test]
fn diff_pair_protected_net_dangling_via_pruned_with_regular_nets() {
    let dp_fp = custom_fp(vec![
        smd_pad(
            "1",
            PadShape::Circle { diameter: mm(0.15) },
            -200.0,
            &["F.Cu"],
            None,
        ),
        smd_pad(
            "2",
            PadShape::Circle { diameter: mm(0.15) },
            200.0,
            &["F.Cu"],
            None,
        ),
    ]);
    let spec = BoardSpec {
        name: "dp_prune_with_reg".into(),
        outline: rect_outline(20.0, 16.0),
        layers: two_layers(),
        footprints: BTreeMap::from([
            ("DP2".into(), dp_fp),
            ("PAD".into(), circle_fp(0.5, "F.Cu")),
        ]),
        placements: vec![
            place_nm(
                "U1",
                "DP2",
                Pt::new(mm(3.0), mm(5.2)),
                Side::Top,
                &[("1", "USB_P"), ("2", "USB_N")],
            ),
            place_nm(
                "U2",
                "DP2",
                Pt::new(mm(17.0), mm(5.2)),
                Side::Top,
                &[("1", "USB_P"), ("2", "USB_N")],
            ),
            place_mm("R1", "PAD", 3.0, 12.0, "REG"),
            place_mm("R2", "PAD", 17.0, 12.0, "REG"),
        ],
        rules: std_rules(false),
        ..Default::default()
    };
    let mut board = BoardIr::from_spec(&spec).unwrap();
    board.constraints.diff_pairs.push(DiffPairRule {
        name: "USB".into(),
        pos_net: "USB_P".into(),
        neg_net: "USB_N".into(),
        width_nm: Some(um(150.0)),
        gap_nm: Some(um(250.0)),
        ..Default::default()
    });
    board.tracks = vec![
        mk_track(
            "USB_P",
            "F.Cu",
            Pt::new(mm(3.0), mm(5.0)),
            Pt::new(mm(17.0), mm(5.0)),
            um(150.0),
            false,
        ),
        mk_track(
            "USB_N",
            "F.Cu",
            Pt::new(mm(3.0), mm(5.4)),
            Pt::new(mm(17.0), mm(5.4)),
            um(150.0),
            false,
        ),
        mk_track(
            "REG",
            "F.Cu",
            Pt::new(mm(3.0), mm(12.0)),
            Pt::new(mm(17.0), mm(12.0)),
            um(150.0),
            false,
        ),
    ];
    let dp_dead_via = mk_via(
        "USB_P",
        Pt::new(mm(10.0), mm(5.0)),
        um(400.0),
        um(200.0),
        "F.Cu",
        "B.Cu",
        false,
    );
    board.vias.push(dp_dead_via.clone());

    // Scoped to REG only: protected diff-pair net must NOT be pruned.
    let mut scoped = board.clone();
    route_board_ir(
        &mut scoped,
        &RouteOptions {
            resume: true,
            max_passes: 0,
            multi_start: 1,
            optimize: false,
            tune_match_groups: false,
            reroute_nets: Some(HashSet::from(["REG".into()])),
            ..Default::default()
        },
    )
    .unwrap();
    assert!(scoped.vias.contains(&dp_dead_via));

    // Unscoped route with regular net present (has_viahop_work == true): protected USB_P dangling via must be pruned.
    let summary = route_board_ir(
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
    assert!(!board.vias.contains(&dp_dead_via));
    assert_eq!(summary.drc_violations, 0);
    let drc = check_board_drc(&board);
    assert!(
        drc.passed,
        "diff-pair dangling via must be pruned cleanly: {:?}",
        drc.violations
    );
}

#[test]
fn issue92_pofv_router_gates_reject_nsmd_overhang_warnings() {
    use crate::drc_scene::collect_pads;
    use crate::ir::ViaSpanSpec;
    use crate::route_diff_geom::DiffScene;
    use crate::route_spans::apply_post_route_via_spans;

    let nsmd_fp = |w_um: f64, h_um: f64| {
        custom_fp(vec![smd_pad(
            "1",
            PadShape::Rect {
                width: um(w_um),
                height: um(h_um),
            },
            0.0,
            &["F.Cu", "F.Mask"],
            None,
        )])
    };
    let pad_center = Pt::new(mm(5.0), mm(7.0));
    let mut spec = BoardSpec {
        name: "issue92_gates".into(),
        outline: rect_outline(20.0, 14.0),
        layers: two_layers(),
        footprints: BTreeMap::from([
            ("N230".into(), nsmd_fp(230.0, 600.0)),
            ("W280".into(), nsmd_fp(280.0, 600.0)),
            ("BOT".into(), nsmd_fp(600.0, 600.0)),
        ]),
        placements: vec![
            place_nm("U1", "N230", pad_center, Side::Top, &[("1", "SIG")]),
            place_nm(
                "U2",
                "BOT",
                Pt::new(mm(15.0), mm(7.0)),
                Side::Bottom,
                &[("1", "SIG")],
            ),
        ],
        rules: DesignRules {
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
        },
        ..Default::default()
    };
    let pofv_cfg = RouteOptions {
        via_at_smd: Some(true),
        ..Default::default()
    };
    let seed_board = |spec: &mut BoardSpec, fp: &str, via_pos: Pt| {
        spec.placements[0].footprint = fp.into();
        let mut board = BoardIr::from_spec(spec).unwrap();
        board.vias.push(mk_via(
            "SIG",
            via_pos,
            um(250.0),
            um(150.0),
            "F.Cu",
            "B.Cu",
            false,
        ));
        board.tracks.push(mk_track(
            "SIG",
            "B.Cu",
            via_pos,
            Pt::new(mm(15.0), mm(7.0)),
            um(100.0),
            false,
        ));
        board
    };

    // 1. 230 um NSMD pad + 250/150 via: containment & relocation return empty, Step 0 reroutes outside.
    let mut b_narrow = seed_board(&mut spec, "N230", pad_center);
    let cu = b_narrow.copper_layer_names();
    let pads = collect_pads(&b_narrow, &cu);
    let host = find_host_smd_pad(&b_narrow, &pads, 0, Some("U1.1")).unwrap();
    assert!(generate_pofv_containment_candidates(&b_narrow, host, 0, um(50.0)).is_empty());
    assert!(
        generate_pofv_relocation_candidates(&b_narrow, &cu, None, host, 0, None, um(50.0))
            .is_empty()
    );
    let pre = check_board_drc(&b_narrow);
    assert!(pre.passed);
    assert!(
        pre.violations
            .iter()
            .any(|v| v.kind == ViolationKind::ViaAtSmd && v.severity == Severity::Warning)
    );
    run_resolve(&mut b_narrow, &pofv_cfg, &HashSet::new(), None);
    let post = check_board_drc(&b_narrow);
    assert!(
        post.passed
            && post
                .violations
                .iter()
                .all(|v| v.kind != ViolationKind::ViaAtSmd),
        "Step 0 must reroute narrow NSMD overhang via outside pad: {:?}",
        post.violations
    );

    // 2. 280 um NSMD pad with off-center 250/150 via: Step 0 recenters into Contained; Step 2 stays Contained.
    let off_pos = Pt::new(pad_center.x + um(20.0), pad_center.y);
    let mut b_wide = seed_board(&mut spec, "W280", off_pos);
    assert!(
        check_board_drc(&b_wide)
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::ViaAtSmd && v.severity == Severity::Warning)
    );
    let w_pads = collect_pads(&b_wide, &cu);
    let w_host = find_host_smd_pad(&b_wide, &w_pads, 0, Some("U1.1")).unwrap();
    let reloc = generate_pofv_relocation_candidates(&b_wide, &cu, None, w_host, 0, None, um(50.0));
    assert!(
        !reloc.is_empty()
            && reloc
                .iter()
                .all(|&p| (p.x - pad_center.x).abs() <= um(15.0))
    );
    run_resolve(&mut b_wide, &pofv_cfg, &HashSet::new(), None);
    let post_w = check_board_drc(&b_wide);
    assert!(
        post_w.passed
            && post_w
                .violations
                .iter()
                .all(|v| v.kind != ViolationKind::ViaAtSmd),
        "Step 0 must recenter off-center NSMD warning via: {:?}",
        post_w.violations
    );
    assert_eq!(b_wide.vias[0].pos, pad_center);

    // 3. DiffScene::single_via_clean rejects 250/150 on 230 um NSMD pad and accepts it on 280 um pad.
    spec.placements[0].footprint = "N230".into();
    let b_diff_n = BoardIr::from_spec(&spec).unwrap();
    let mut sc_n = DiffScene::new(&b_diff_n, &cu, Vec::new(), Vec::new(), Some(true));
    assert!(!sc_n.single_via_clean("SIG", pad_center, um(250.0), um(150.0), (0, 1)));
    spec.placements[0].footprint = "W280".into();
    let b_diff_w = BoardIr::from_spec(&spec).unwrap();
    let mut sc_w = DiffScene::new(&b_diff_w, &cu, Vec::new(), Vec::new(), Some(true));
    assert!(sc_w.single_via_clean("SIG", pad_center, um(250.0), um(150.0), (0, 1)));

    // 4. apply_post_route_via_spans refuses expanding 200/100 via to 250/150 on 230 um NSMD pad.
    let mut span_spec = spec;
    span_spec.placements[0].footprint = "N230".into();
    span_spec.layers = vec![
        layer_def("F.Cu", LayerKind::Signal, Some(Side::Top), None),
        layer_def("In1.Cu", LayerKind::Signal, None, None),
        layer_def("B.Cu", LayerKind::Signal, Some(Side::Bottom), None),
    ];
    span_spec.rules.via_spans = vec![ViaSpanSpec {
        name: "WIDE_BLIND".into(),
        layers: ("F.Cu".into(), "In1.Cu".into()),
        via_dia_nm: Some(um(250.0)),
        via_drill_nm: Some(um(150.0)),
        microvia: false,
    }];
    let mut b_span = BoardIr::from_spec(&span_spec).unwrap();
    b_span.tracks.push(mk_track(
        "SIG",
        "In1.Cu",
        pad_center,
        Pt::new(mm(15.0), mm(7.0)),
        um(100.0),
        false,
    ));
    let seed_via = mk_via(
        "SIG",
        pad_center,
        um(200.0),
        um(100.0),
        "F.Cu",
        "B.Cu",
        false,
    );
    apply_post_route_via_spans(
        &mut b_span,
        &HashSet::from(["SIG".into()]),
        vec![seed_via],
        true,
    );
    assert_eq!(b_span.vias.len(), 1);
    assert_eq!(
        b_span.vias[0].diameter,
        um(200.0),
        "span synthesis must not expand via to 250 um overhanging 230 um NSMD pad: {:?}",
        b_span.vias
    );
}

#[test]
fn issue92_step0_pass2_retries_warning_and_fixes_via_at_smd_error() {
    let rect_fp = |w_um: f64, h_um: f64| {
        custom_fp(vec![smd_pad(
            "1",
            PadShape::Rect {
                width: um(w_um),
                height: um(h_um),
            },
            0.0,
            &["F.Cu", "F.Mask"],
            None,
        )])
    };
    let ko = |kind: KeepoutKind, layers: &[&str], (x0, y0, x1, y1): (f64, f64, f64, f64)| Keepout {
        kind,
        layers: layers.iter().map(|&s| s.into()).collect(),
        poly: rect_poly(x0, y0, x1, y1),
        max_height_nm: None,
    };
    let build = |via_dia_um: f64| {
        let pad_pos = Pt::new(mm(3.5), mm(3.0));
        let spec = BoardSpec {
            name: "issue92_pass2".into(),
            outline: rect_outline(10.0, 6.0),
            layers: two_layers(),
            footprints: BTreeMap::from([
                ("N230".into(), rect_fp(230.0, 600.0)),
                ("BOT".into(), rect_fp(600.0, 600.0)),
                ("PAD".into(), rect_fp(400.0, 400.0)),
            ]),
            placements: vec![
                place_nm("U1", "N230", pad_pos, Side::Top, &[("1", "SIG")]),
                place_nm(
                    "U2",
                    "BOT",
                    Pt::new(mm(8.0), mm(3.0)),
                    Side::Bottom,
                    &[("1", "SIG")],
                ),
                place_nm(
                    "B1",
                    "PAD",
                    Pt::new(mm(1.5), mm(1.2)),
                    Side::Top,
                    &[("1", "BLK")],
                ),
                place_nm(
                    "B2",
                    "PAD",
                    Pt::new(mm(1.5), mm(4.8)),
                    Side::Top,
                    &[("1", "BLK")],
                ),
            ],
            keepouts: vec![
                // Leave only x=3.75..4.75, y=2.65..3.35 as a valid via pocket outside U1.
                ko(KeepoutKind::Via, &["F.Cu", "B.Cu"], (0.0, 0.0, 3.30, 6.0)),
                ko(KeepoutKind::Via, &["F.Cu", "B.Cu"], (3.30, 0.0, 10.0, 2.65)),
                ko(KeepoutKind::Via, &["F.Cu", "B.Cu"], (3.30, 3.35, 10.0, 6.0)),
                ko(
                    KeepoutKind::Via,
                    &["F.Cu", "B.Cu"],
                    (4.75, 2.65, 10.0, 3.35),
                ),
                ko(KeepoutKind::Track, &["F.Cu"], (5.5, 0.0, 7.0, 6.0)),
            ],
            rules: DesignRules {
                track_width_nm: um(100.0),
                clearance_nm: um(90.0),
                via_dia_nm: um(via_dia_um),
                via_drill_nm: um(150.0),
                min_annular_ring_nm: um(50.0),
                hole_to_hole_nm: um(150.0),
                edge_clearance_nm: um(300.0),
                mask_expansion_nm: um(25.0),
                via_at_smd: true,
                ..Default::default()
            },
            ..Default::default()
        };
        let mut board = BoardIr::from_spec(&spec).unwrap();
        board.vias.push(mk_via(
            "SIG",
            pad_pos,
            um(via_dia_um),
            um(150.0),
            "F.Cu",
            "B.Cu",
            false,
        ));
        board.tracks = vec![
            mk_track(
                "SIG",
                "B.Cu",
                pad_pos,
                Pt::new(mm(8.0), mm(3.0)),
                um(100.0),
                false,
            ),
            mk_track(
                "BLK",
                "F.Cu",
                Pt::new(mm(1.5), mm(1.2)),
                Pt::new(mm(4.25), mm(1.2)),
                um(100.0),
                false,
            ),
            // 900 um wide BLK trunk seals the x=3.75..4.75 pocket until Step 1 fixes BLK's dangling stub.
            mk_track(
                "BLK",
                "F.Cu",
                Pt::new(mm(4.25), mm(1.2)),
                Pt::new(mm(4.25), mm(4.8)),
                um(900.0),
                false,
            ),
            mk_track(
                "BLK",
                "F.Cu",
                Pt::new(mm(4.25), mm(4.8)),
                Pt::new(mm(1.5), mm(4.8)),
                um(100.0),
                false,
            ),
            mk_track(
                "BLK",
                "F.Cu",
                Pt::new(mm(1.5), mm(1.2)),
                Pt::new(mm(1.5), mm(0.8)),
                um(100.0),
                false,
            ),
        ];
        board
    };

    let cfg = RouteOptions {
        max_passes: 4,
        multi_start: 1,
        optimize: false,
        via_at_smd: Some(true),
        ..Default::default()
    };
    // 250/150 on 230 um NSMD pad => Warning (pass 2 fresh retry); 300/150 => Error (pass 2 error check).
    for (via_dia_um, expected_sev) in [(250.0, Severity::Warning), (300.0, Severity::Error)] {
        let mut board = build(via_dia_um);
        let pre = check_board_drc(&board);
        assert!(
            pre.violations
                .iter()
                .any(|v| v.kind == ViolationKind::ViaAtSmd && v.severity == expected_sev),
            "expected initial {expected_sev:?} ViaAtSmd for {via_dia_um} um via: {:?}",
            pre.violations
        );
        // With only SIG eligible, Step 0 pass 1 must fail because BLK seals the pocket.
        let mut sig_only = board.clone();
        run_resolve(
            &mut sig_only,
            &cfg,
            &HashSet::new(),
            Some(&HashSet::from(["SIG".into()])),
        );
        assert!(
            check_board_drc(&sig_only)
                .violations
                .iter()
                .any(|v| v.kind == ViolationKind::ViaAtSmd && v.severity == expected_sev),
            "SIG alone must remain blocked while BLK occupies the via pocket"
        );
        // Full resolve clears BLK in Step 1, then Step 0 pass 2 retries and clears SIG cleanly.
        run_resolve(&mut board, &cfg, &HashSet::new(), None);
        let post = check_board_drc(&board);
        assert!(
            post.passed
                && post
                    .violations
                    .iter()
                    .all(|v| v.kind != ViolationKind::ViaAtSmd),
            "Step 0 pass 2 must resolve {expected_sev:?} ViaAtSmd after Step 1 clears BLK: {:?}",
            post.violations
        );
    }
}

#[test]
fn issue97_step0_diff_and_spans_reject_rim_clip_mask_dam_and_honor_scoped_via_at_smd() {
    use crate::drc_scene::collect_pads;
    use crate::ir::ViaSpanSpec;
    use crate::route_diff_geom::DiffScene;
    use crate::route_spans::apply_post_route_via_spans;

    let sot_fp = |via_at_smd: Option<bool>| FootprintSpec::Custom {
        pads: vec![smd_pad(
            "1",
            PadShape::Rect {
                width: um(600.0),
                height: um(1000.0),
            },
            0.0,
            &["F.Cu", "F.Mask"],
            None,
        )],
        courtyard: Vec::new(),
        graphics: Vec::new(),
        keepouts: Vec::new(),
        models: Vec::new(),
        pin_types: Default::default(),
        pin_names: BTreeMap::new(),
        height_nm: None,
        cpl_offset_nm: None,
        via_at_smd,
    };
    let bot_fp = custom_fp(vec![smd_pad(
        "1",
        PadShape::Circle {
            diameter: um(600.0),
        },
        0.0,
        &["B.Cu", "B.Mask"],
        None,
    )]);

    // 1. Seed #97 rim-clipping via (x=30.25) and mask-dam via (x=30.28, dam 30 um < 80 um) on SOT pad (edge x=30.15).
    for (via_x_mm, fp_vas, rules_vas) in [
        (30.25, None, true),
        (30.25, Some(false), true),
        (30.28, Some(false), true),
        (30.28, None, false),
    ] {
        let spec = BoardSpec {
            name: "issue97_step0".into(),
            outline: rect_outline(40.0, 20.0),
            layers: two_layers(),
            footprints: BTreeMap::from([
                ("SOT".into(), sot_fp(fp_vas)),
                ("BOT".into(), bot_fp.clone()),
            ]),
            placements: vec![
                place_mm("U1", "SOT", 29.85, 10.0, "SIG"),
                place_mm("U2", "BOT", 35.0, 10.0, "SIG"),
            ],
            rules: DesignRules {
                track_width_nm: um(100.0),
                clearance_nm: um(90.0),
                via_dia_nm: um(250.0),
                via_drill_nm: um(150.0),
                min_annular_ring_nm: um(50.0),
                mask_expansion_nm: um(25.0),
                min_mask_bridge_nm: Some(um(80.0)),
                via_at_smd: rules_vas,
                ..std_rules(rules_vas)
            },
            ..Default::default()
        };
        let mut board = BoardIr::from_spec(&spec).unwrap();
        let vpos = Pt::new(mm(via_x_mm), mm(10.0));
        board.tracks.push(mk_track(
            "SIG",
            "F.Cu",
            Pt::new(mm(29.85), mm(10.0)),
            vpos,
            um(100.0),
            false,
        ));
        board.tracks.push(mk_track(
            "SIG",
            "B.Cu",
            vpos,
            Pt::new(mm(35.0), mm(10.0)),
            um(100.0),
            false,
        ));
        board.vias.push(mk_via(
            "SIG",
            vpos,
            um(250.0),
            um(150.0),
            "F.Cu",
            "B.Cu",
            false,
        ));

        let cu = board.copper_layer_names();
        let pads = collect_pads(&board, &cu);
        assert!(
            find_host_smd_pad(&board, &pads, 0, Some("U1.1")).is_some(),
            "find_host_smd_pad must match via at x={via_x_mm}"
        );
        assert!(
            check_board_drc(&board)
                .violations
                .iter()
                .any(|v| v.kind == ViolationKind::ViaAtSmd && v.severity == Severity::Error)
        );
        let cfg = RouteOptions::default();
        run_resolve(&mut board, &cfg, &HashSet::new(), None);
        let post = check_board_drc(&board);
        assert!(
            post.passed
                && post
                    .violations
                    .iter()
                    .all(|v| v.kind != ViolationKind::ViaAtSmd),
            "Step 0 must resolve via_x={via_x_mm} fp_vas={fp_vas:?} rules_vas={rules_vas}: {:?}",
            post.violations
        );
    }

    // 2. DiffScene & apply_post_route_via_spans reject rim-clip/mask-dam and honor per-footprint opt-in/out.
    let spec_gate = BoardSpec {
        name: "issue97_gates".into(),
        outline: rect_outline(40.0, 20.0),
        layers: vec![
            layer_def("F.Cu", LayerKind::Signal, Some(Side::Top), None),
            layer_def("In1.Cu", LayerKind::Signal, None, None),
            layer_def("B.Cu", LayerKind::Signal, Some(Side::Bottom), None),
        ],
        footprints: BTreeMap::from([
            ("SOT_ON".into(), sot_fp(Some(true))),
            ("SOT_OFF".into(), sot_fp(Some(false))),
        ]),
        placements: vec![
            place_mm("U_ON", "SOT_ON", 29.85, 10.0, "SIG_ON"),
            place_mm("U_OFF", "SOT_OFF", 10.0, 10.0, "SIG_OFF"),
        ],
        rules: DesignRules {
            track_width_nm: um(100.0),
            clearance_nm: um(90.0),
            via_dia_nm: um(250.0),
            via_drill_nm: um(150.0),
            min_annular_ring_nm: um(50.0),
            mask_expansion_nm: um(25.0),
            min_mask_bridge_nm: Some(um(80.0)),
            via_at_smd: false,
            via_spans: vec![ViaSpanSpec {
                name: "BIG".into(),
                layers: ("F.Cu".into(), "B.Cu".into()),
                via_dia_nm: Some(um(300.0)),
                via_drill_nm: Some(um(180.0)),
                microvia: false,
            }],
            ..std_rules(false)
        },
        ..Default::default()
    };
    let b_gate = BoardIr::from_spec(&spec_gate).unwrap();
    let cu3 = b_gate.copper_layer_names();
    let mut sc = DiffScene::new(&b_gate, &cu3, Vec::new(), Vec::new(), None);
    // U_ON opts into via_at_smd=true (interior OK), rejects rim-clip (30.25) and mask-dam (30.28), allows 30.33.
    assert!(sc.single_via_clean(
        "SIG_ON",
        Pt::new(mm(29.85), mm(10.0)),
        um(250.0),
        um(150.0),
        (0, 2)
    ));
    assert!(!sc.single_via_clean(
        "SIG_ON",
        Pt::new(mm(30.25), mm(10.0)),
        um(250.0),
        um(150.0),
        (0, 2)
    ));
    assert!(!sc.single_via_clean(
        "SIG_ON",
        Pt::new(mm(30.28), mm(10.0)),
        um(250.0),
        um(150.0),
        (0, 2)
    ));
    assert!(sc.single_via_clean(
        "SIG_ON",
        Pt::new(mm(30.33), mm(10.0)),
        um(250.0),
        um(150.0),
        (0, 2)
    ));
    // U_OFF forbids POFV inside pad.
    assert!(!sc.single_via_clean(
        "SIG_OFF",
        Pt::new(mm(10.0), mm(10.0)),
        um(250.0),
        um(150.0),
        (0, 2)
    ));

    // apply_post_route_via_spans refuses expanding 200/100 via to 300/180 when expansion causes rim-clip or violates opt-out.
    let mut b_span = b_gate;
    b_span.tracks.push(mk_track(
        "SIG_ON",
        "F.Cu",
        Pt::new(mm(29.85), mm(10.0)),
        Pt::new(mm(30.29), mm(10.0)),
        um(100.0),
        false,
    ));
    b_span.tracks.push(mk_track(
        "SIG_ON",
        "B.Cu",
        Pt::new(mm(30.29), mm(10.0)),
        Pt::new(mm(35.0), mm(10.0)),
        um(100.0),
        false,
    ));
    b_span.tracks.push(mk_track(
        "SIG_OFF",
        "F.Cu",
        Pt::new(mm(10.0), mm(10.0)),
        Pt::new(mm(10.0), mm(10.0)),
        um(100.0),
        false,
    ));
    b_span.tracks.push(mk_track(
        "SIG_OFF",
        "B.Cu",
        Pt::new(mm(10.0), mm(10.0)),
        Pt::new(mm(14.0), mm(10.0)),
        um(100.0),
        false,
    ));
    let v_on = mk_via(
        "SIG_ON",
        Pt::new(mm(30.29), mm(10.0)),
        um(200.0),
        um(100.0),
        "F.Cu",
        "B.Cu",
        false,
    );
    let v_off = mk_via(
        "SIG_OFF",
        Pt::new(mm(10.0), mm(10.0)),
        um(200.0),
        um(100.0),
        "F.Cu",
        "B.Cu",
        false,
    );
    apply_post_route_via_spans(
        &mut b_span,
        &HashSet::from(["SIG_ON".into(), "SIG_OFF".into()]),
        vec![v_on, v_off],
        false,
    );
    assert_eq!(b_span.vias.len(), 2);
    assert_eq!(b_span.vias[0].diameter, um(200.0));
    assert_eq!(b_span.vias[1].diameter, um(200.0));
}

#[test]
fn issue97_step0_multi_pad_no_ping_pong_and_stale_via_dims() {
    let sot_fp = |vas: Option<bool>| FootprintSpec::Custom {
        pads: vec![smd_pad(
            "1",
            PadShape::Rect {
                width: mm(0.60),
                height: mm(1.00),
            },
            0.0,
            &["F.Cu", "F.Mask"],
            None,
        )],
        courtyard: Vec::new(),
        graphics: Vec::new(),
        keepouts: Vec::new(),
        models: Vec::new(),
        pin_types: Default::default(),
        pin_names: BTreeMap::new(),
        height_nm: None,
        cpl_offset_nm: None,
        via_at_smd: vas,
    };
    let bot_fp = custom_fp(vec![smd_pad(
        "1",
        PadShape::Circle { diameter: mm(0.60) },
        0.0,
        &["B.Cu", "B.Mask"],
        None,
    )]);

    // Part A: Mixed-via board (no upfront keepout on pad_allows_pofv narrow pads) with two violating pads on BIG converges without ping-pong.
    let narrow_fp = custom_fp(vec![smd_pad(
        "1",
        PadShape::Rect {
            width: um(480.0),
            height: um(800.0),
        },
        0.0,
        &["F.Cu", "F.Mask"],
        None,
    )]);
    let spec_multi = BoardSpec {
        name: "issue97_step0_multipad".into(),
        outline: rect_outline(40.0, 20.0),
        layers: two_layers(),
        footprints: BTreeMap::from([
            ("PAD480".into(), narrow_fp),
            ("PAD300".into(), sot_fp(None)),
            ("BOT".into(), bot_fp.clone()),
        ]),
        placements: vec![
            place_mm("U1", "PAD480", 8.0, 10.0, "BIG"),
            place_mm("U2", "PAD480", 22.0, 10.0, "BIG"),
            place_mm("U3", "BOT", 15.0, 10.0, "BIG"),
            place_mm("S1", "PAD300", 8.0, 4.0, "SMALL"),
            place_mm("S2", "BOT", 22.0, 4.0, "SMALL"),
        ],
        keepouts: vec![
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["F.Cu".into()],
                poly: rect_poly(12.0, 7.0, 18.0, 14.0),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Via,
                layers: vec!["F.Cu".into(), "B.Cu".into()],
                poly: rect_poly(13.5, 8.0, 16.5, 12.0),
                max_height_nm: None,
            },
        ],
        net_classes: BTreeMap::from([(
            "BigClass".into(),
            crate::ir::NetClass {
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
            track_width_nm: um(100.0),
            clearance_nm: um(90.0),
            via_dia_nm: um(200.0),
            via_drill_nm: um(100.0),
            min_annular_ring_nm: um(50.0),
            mask_expansion_nm: um(25.0),
            via_at_smd: true,
            ..std_rules(true)
        },
        ..Default::default()
    };
    let mut b_multi = BoardIr::from_spec(&spec_multi).unwrap();
    // Seed POFV vias inside both U1 and U2 (500 um dia overhangs 480 um NSMD pad by 10 um, causing 2 ViaAtSmd violations on BIG).
    let v1 = Pt::new(mm(8.0), mm(10.0));
    let v2 = Pt::new(mm(22.0), mm(10.0));
    b_multi.tracks.push(mk_track(
        "BIG",
        "B.Cu",
        v1,
        Pt::new(mm(15.0), mm(10.0)),
        um(120.0),
        false,
    ));
    b_multi.tracks.push(mk_track(
        "BIG",
        "B.Cu",
        v2,
        Pt::new(mm(15.0), mm(10.0)),
        um(120.0),
        false,
    ));
    b_multi.tracks.push(mk_track(
        "SMALL",
        "F.Cu",
        Pt::new(mm(8.0), mm(4.0)),
        Pt::new(mm(15.0), mm(4.0)),
        um(100.0),
        true,
    ));
    b_multi.tracks.push(mk_track(
        "SMALL",
        "B.Cu",
        Pt::new(mm(15.0), mm(4.0)),
        Pt::new(mm(22.0), mm(4.0)),
        um(100.0),
        true,
    ));
    b_multi.vias.push(mk_via(
        "SMALL",
        Pt::new(mm(15.0), mm(4.0)),
        um(200.0),
        um(100.0),
        "F.Cu",
        "B.Cu",
        true,
    ));
    b_multi.vias.push(mk_via(
        "BIG",
        v1,
        um(500.0),
        um(250.0),
        "F.Cu",
        "B.Cu",
        false,
    ));
    b_multi.vias.push(mk_via(
        "BIG",
        v2,
        um(500.0),
        um(250.0),
        "F.Cu",
        "B.Cu",
        false,
    ));
    let pre_multi = check_board_drc(&b_multi);
    assert_eq!(
        pre_multi
            .violations
            .iter()
            .filter(|v| v.kind == ViolationKind::ViaAtSmd)
            .count(),
        2
    );
    let cfg = RouteOptions::default();
    run_resolve(&mut b_multi, &cfg, &HashSet::new(), None);
    let post_multi = check_board_drc(&b_multi);
    assert!(
        post_multi.passed
            && post_multi
                .violations
                .iter()
                .all(|v| v.kind != ViolationKind::ViaAtSmd),
        "multi-pad Step 0 must resolve both pads without ping-pong: {:?}",
        post_multi.violations
    );

    // Part B: Stale oversized 500/200 via on narrow 240 um pad (no upfront keepout on mixed-via board) sizes BlockPadVias for routed 250/150.
    let narrow240_fp = custom_fp(vec![smd_pad(
        "1",
        PadShape::Rect {
            width: um(240.0),
            height: um(1000.0),
        },
        0.0,
        &["F.Cu", "F.Mask"],
        None,
    )]);
    let spec_stale = BoardSpec {
        name: "issue97_step0_stale_dims".into(),
        outline: rect_outline(40.0, 20.0),
        layers: two_layers(),
        footprints: BTreeMap::from([
            ("NARROW240".into(), narrow240_fp),
            ("SOT".into(), sot_fp(None)),
            ("BOT".into(), bot_fp),
        ]),
        placements: vec![
            place_mm("U1", "NARROW240", 10.0, 10.0, "SIG"),
            place_mm("U2", "BOT", 18.0, 10.0, "SIG"),
            place_mm("B1", "SOT", 10.0, 4.0, "BIG"),
            place_mm("B2", "BOT", 18.0, 4.0, "BIG"),
        ],
        keepouts: vec![
            Keepout {
                kind: KeepoutKind::Track,
                layers: vec!["F.Cu".into()],
                poly: rect_poly(12.0, 7.0, 15.0, 13.0),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Via,
                layers: vec!["F.Cu".into(), "B.Cu".into()],
                poly: rect_poly(11.1, 7.0, 19.0, 13.0),
                max_height_nm: None,
            },
        ],
        net_classes: BTreeMap::from([(
            "BigClass".into(),
            crate::ir::NetClass {
                name: "BigClass".into(),
                track_width_nm: um(120.0),
                clearance_nm: um(90.0),
                via_dia_nm: um(600.0),
                via_drill_nm: um(300.0),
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
            via_dia_nm: um(250.0),
            via_drill_nm: um(150.0),
            min_annular_ring_nm: um(50.0),
            mask_expansion_nm: um(25.0),
            min_mask_bridge_nm: Some(um(160.0)),
            via_at_smd: true,
            ..std_rules(true)
        },
        ..Default::default()
    };
    let mut b_stale = BoardIr::from_spec(&spec_stale).unwrap();
    // Stale 500/200 via at x=10.38 clears 240 um pad copper (edge 10.12, +10 um) but dam is 135 um < 160 um.
    let v_stale = Pt::new(mm(10.38), mm(10.0));
    b_stale.tracks.push(mk_track(
        "SIG",
        "F.Cu",
        Pt::new(mm(10.0), mm(10.0)),
        v_stale,
        um(100.0),
        false,
    ));
    b_stale.tracks.push(mk_track(
        "SIG",
        "B.Cu",
        v_stale,
        Pt::new(mm(18.0), mm(10.0)),
        um(100.0),
        false,
    ));
    b_stale.tracks.push(mk_track(
        "BIG",
        "F.Cu",
        Pt::new(mm(10.0), mm(4.0)),
        Pt::new(mm(14.0), mm(4.0)),
        um(120.0),
        true,
    ));
    b_stale.tracks.push(mk_track(
        "BIG",
        "B.Cu",
        Pt::new(mm(14.0), mm(4.0)),
        Pt::new(mm(18.0), mm(4.0)),
        um(120.0),
        true,
    ));
    b_stale.vias.push(mk_via(
        "BIG",
        Pt::new(mm(14.0), mm(4.0)),
        um(600.0),
        um(300.0),
        "F.Cu",
        "B.Cu",
        true,
    ));
    b_stale.vias.push(mk_via(
        "SIG",
        v_stale,
        um(500.0),
        um(200.0),
        "F.Cu",
        "B.Cu",
        false,
    ));
    assert!(
        check_board_drc(&b_stale)
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::ViaAtSmd && v.severity == Severity::Error)
    );
    run_resolve(&mut b_stale, &cfg, &HashSet::new(), None);
    let post_stale = check_board_drc(&b_stale);
    assert!(
        post_stale.passed
            && post_stale
                .violations
                .iter()
                .all(|v| v.kind != ViolationKind::ViaAtSmd),
        "stale oversized via Step 0 must converge to DRC-clean routed via: {:?}",
        post_stale.violations
    );
    assert!(
        b_stale
            .vias
            .iter()
            .any(|v| v.net == "SIG" && v.diameter == um(250.0) && v.drill == um(150.0)),
        "expected rerouted 250/150 via on SIG: {:?}",
        b_stale.vias
    );
}
