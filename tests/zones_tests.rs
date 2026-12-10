use std::collections::{BTreeMap, HashSet};
use std::process::Command;

use boardc::geom::{point_in_polygon, point_to_polygon_edge_dist};
use boardc::ir::{
    BoardIr, BoardSpec, DesignRules, FootprintSpec, Keepout, KeepoutKind, LayerDef, LayerKind,
    PadDef, PadKind, PadShape, Placement, PourPoly, PourSpec, Pt, Side, Track, Via,
    load_board_json, mm,
};
use boardc::preflight::run_preflight;
use boardc::zones::{BlockerKind, ChokeKind, ZoneReport, analyze_zone_chokes, fill_zones};

fn point_in_pour_poly(p: Pt, poly: &PourPoly) -> bool {
    point_in_polygon(p, &poly.outer) && !poly.holes.iter().any(|h| point_in_polygon(p, h))
}

fn point_in_filled_pour(p: Pt, polys: &[PourPoly]) -> bool {
    polys.iter().any(|poly| point_in_pour_poly(p, poly))
}

fn rect_pts(x0: f64, y0: f64, x1: f64, y1: f64) -> Vec<Pt> {
    vec![
        Pt::new(mm(x0), mm(y0)),
        Pt::new(mm(x1), mm(y0)),
        Pt::new(mm(x1), mm(y1)),
        Pt::new(mm(x0), mm(y1)),
    ]
}

fn single_pad_fp(size_mm: f64, kind: PadKind, layers: Vec<&str>) -> FootprintSpec {
    FootprintSpec::Custom {
        pads: vec![PadDef {
            name: "1".into(),
            kind,
            shape: PadShape::Rect {
                width: mm(size_mm),
                height: mm(size_mm),
            },
            pos: Pt::new(0, 0),
            rot_deg: 0.0,
            drill_nm: if kind == PadKind::Tht {
                Some(mm(0.4))
            } else {
                None
            },
            drill_size_nm: None,
            layers: layers.into_iter().map(String::from).collect(),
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
    }
}

fn pad_place(refdes: &str, fp: &str, x_mm: f64, y_mm: f64, net: &str) -> Placement {
    let mut pin_nets = BTreeMap::new();
    pin_nets.insert("1".into(), net.into());
    Placement {
        refdes: refdes.into(),
        footprint: fp.into(),
        value: String::new(),
        pos: Pt::new(mm(x_mm), mm(y_mm)),
        rot_deg: 0.0,
        side: Side::Top,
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
fn priority_pour_overlap_and_edge_cutout_keepout_clearance() {
    let mut footprints = BTreeMap::new();
    footprints.insert("PAD".into(), single_pad_fp(0.8, PadKind::Smd, vec!["F.Cu"]));

    let spec = BoardSpec {
        name: "priority_test".into(),
        outline: Vec::new(),
        size_nm: Some([mm(20.0), mm(20.0)]),
        cutouts: vec![rect_pts(1.5, 1.5, 3.0, 3.0)],
        layers: vec![LayerDef {
            name: "F.Cu".into(),
            kind: LayerKind::Signal,
            side: Some(Side::Top),
            thickness_nm: None,
        }],
        footprints,
        placements: vec![
            pad_place("P_GND", "PAD", 2.0, 18.0, "GND"),
            pad_place("P_PWR", "PAD", 10.0, 10.0, "PWR"),
        ],
        keepouts: vec![Keepout {
            kind: KeepoutKind::Copper,
            layers: vec!["F.Cu".into()],
            poly: rect_pts(12.0, 12.0, 14.0, 14.0),
            max_height_nm: None,
        }],
        pours: vec![
            PourSpec {
                name: "GND_LOW".into(),
                net: "GND".into(),
                layer: "F.Cu".into(),
                outline: rect_pts(0.0, 0.0, 20.0, 20.0),
                priority: 0,
                clearance_nm: Some(mm(0.2)),
                min_width_nm: mm(0.2),
                min_neck_nm: None,
                thermal_relief: false,
                thermal_gap_nm: mm(0.25),
                thermal_spoke_nm: mm(0.3),
                remove_islands: true,
            },
            PourSpec {
                name: "PWR_HIGH".into(),
                net: "PWR".into(),
                layer: "F.Cu".into(),
                outline: rect_pts(6.0, 6.0, 16.0, 16.0),
                priority: 5,
                clearance_nm: Some(mm(0.25)),
                min_width_nm: mm(0.2),
                min_neck_nm: None,
                thermal_relief: false,
                thermal_gap_nm: mm(0.25),
                thermal_spoke_nm: mm(0.3),
                remove_islands: true,
            },
        ],
        tracks: Vec::new(),
        vias: Vec::new(),
        net_classes: Default::default(),
        nets: Default::default(),
        rules: DesignRules {
            edge_clearance_nm: mm(0.3),
            clearance_nm: mm(0.15),
            ..Default::default()
        },
        constraints: Default::default(),
        graphics: Vec::new(),
        stackup: Default::default(),
        ..Default::default()
    };

    let mut ir = BoardIr::from_spec(&spec).unwrap();
    let report = fill_zones(&mut ir);
    assert_eq!(ir.filled_pours.len(), 2);

    // Higher-priority PWR pour comes first and claims (6..16, 6..16) minus keepout (12..14).
    let pwr = &ir.filled_pours[0];
    let gnd = &ir.filled_pours[1];
    assert_eq!(pwr.net, "PWR");
    assert_eq!(gnd.net, "GND");
    assert_eq!(pwr.polys.len(), 1);
    assert_eq!(gnd.polys.len(), 1);

    // PWR pad point is inside PWR pour, not GND pour; keepout center is excluded from both.
    assert!(point_in_filled_pour(Pt::new(mm(8.0), mm(8.0)), &pwr.polys));
    assert!(!point_in_filled_pour(Pt::new(mm(8.0), mm(8.0)), &gnd.polys));
    assert!(!point_in_filled_pour(
        Pt::new(mm(13.0), mm(13.0)),
        &pwr.polys
    ));
    assert!(!point_in_filled_pour(
        Pt::new(mm(13.0), mm(13.0)),
        &gnd.polys
    ));

    // Edge clearance >= 0.3 mm and cutout clearance >= 0.3 mm on GND pour.
    for pt in &gnd.polys[0].outer {
        assert!(pt.x >= mm(0.3) - 1 && pt.x <= mm(19.7) + 1);
        assert!(pt.y >= mm(0.3) - 1 && pt.y <= mm(19.7) + 1);
    }
    assert!(!point_in_filled_pour(Pt::new(mm(3.2), mm(2.2)), &gnd.polys));
    assert!(point_in_filled_pour(Pt::new(mm(3.4), mm(2.2)), &gnd.polys));

    // Clearance gap between PWR_HIGH and GND_LOW is >= 0.25 mm.
    assert!(!point_in_filled_pour(
        Pt::new(mm(5.76), mm(10.0)),
        &gnd.polys
    ));
    assert!(point_in_filled_pour(
        Pt::new(mm(5.74), mm(10.0)),
        &gnd.polys
    ));
    let pwr_hole = gnd.polys[0]
        .holes
        .iter()
        .find(|h| point_in_polygon(Pt::new(mm(8.0), mm(8.0)), h))
        .expect("expected hole in GND around PWR_HIGH");
    let gap = pwr.polys[0]
        .outer
        .iter()
        .map(|&p| point_to_polygon_edge_dist(p, pwr_hole))
        .fold(f64::INFINITY, f64::min);
    assert!(gap >= mm(0.249) as f64, "expected >= 0.25mm gap, got {gap}");
    assert_eq!(report.total_islands, 2);
}

#[test]
fn antipad_subtraction_around_other_net_via_outer_and_inner_layers() {
    let mut footprints = BTreeMap::new();
    footprints.insert("THT".into(), single_pad_fp(1.0, PadKind::Tht, vec!["*.Cu"]));

    let spec = BoardSpec {
        name: "antipad_test".into(),
        outline: Vec::new(),
        size_nm: Some([mm(20.0), mm(20.0)]),
        cutouts: Vec::new(),
        layers: vec![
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
        ],
        footprints,
        placements: vec![pad_place("J1", "THT", 3.0, 3.0, "GND")],
        keepouts: Vec::new(),
        pours: vec![
            PourSpec {
                name: "GND_TOP".into(),
                net: "GND".into(),
                layer: "F.Cu".into(),
                outline: rect_pts(0.0, 0.0, 20.0, 20.0),
                priority: 0,
                clearance_nm: Some(mm(0.15)),
                min_width_nm: mm(0.2),
                min_neck_nm: None,
                thermal_relief: false,
                thermal_gap_nm: mm(0.25),
                thermal_spoke_nm: mm(0.3),
                remove_islands: true,
            },
            PourSpec {
                name: "GND_IN1".into(),
                net: "GND".into(),
                layer: "In1.Cu".into(),
                outline: rect_pts(0.0, 0.0, 20.0, 20.0),
                priority: 0,
                clearance_nm: Some(mm(0.15)),
                min_width_nm: mm(0.2),
                min_neck_nm: None,
                thermal_relief: false,
                thermal_gap_nm: mm(0.25),
                thermal_spoke_nm: mm(0.3),
                remove_islands: true,
            },
        ],
        tracks: Vec::new(),
        vias: vec![
            // Pad-dominated on inner layer: dia/2 + clr = 0.30 + 0.15 = 0.45 mm > drill/2 + hole_clr (0.35 mm).
            Via {
                net: "SIG".into(),
                pos: Pt::new(mm(10.0), mm(10.0)),
                diameter: mm(0.6),
                drill: mm(0.2),
                layers: ("F.Cu".into(), "B.Cu".into()),
                locked: false,
                tented: true,
            },
            // Hole-dominated on inner layer: drill/2 + hole_clr = 0.10 + 0.25 = 0.35 mm > dia/2 + clr (0.30 mm).
            Via {
                net: "SIG2".into(),
                pos: Pt::new(mm(15.0), mm(10.0)),
                diameter: mm(0.3),
                drill: mm(0.2),
                layers: ("F.Cu".into(), "B.Cu".into()),
                locked: false,
                tented: true,
            },
        ],
        net_classes: Default::default(),
        nets: Default::default(),
        rules: DesignRules {
            clearance_nm: mm(0.15),
            hole_to_hole_nm: mm(0.25),
            hole_clearance_nm: Some(mm(0.25)),
            ..Default::default()
        },
        constraints: Default::default(),
        graphics: Vec::new(),
        stackup: Default::default(),
        ..Default::default()
    };

    let mut ir = BoardIr::from_spec(&spec).unwrap();
    fill_zones(&mut ir);

    // Outer layer F.Cu: via copper radius (0.30) + clearance (0.15) = 0.45 mm.
    let top_polys = &ir.filled_pours[0].polys;
    assert!(!point_in_filled_pour(
        Pt::new(mm(10.43), mm(10.0)),
        top_polys
    ));
    assert!(point_in_filled_pour(
        Pt::new(mm(10.47), mm(10.0)),
        top_polys
    ));

    // Inner layer In1.Cu: full via pad is flashed, so antipad is max(dia/2+clr, drill/2+hole_clr).
    let in1_polys = &ir.filled_pours[1].polys;
    // Pad-dominated via at x=10.0: max(0.30+0.15=0.45, 0.10+0.25=0.35) = 0.45 mm.
    assert!(!point_in_filled_pour(
        Pt::new(mm(10.43), mm(10.0)),
        in1_polys
    ));
    assert!(point_in_filled_pour(
        Pt::new(mm(10.47), mm(10.0)),
        in1_polys
    ));
    // Hole-dominated via at x=15.0: max(0.15+0.15=0.30, 0.10+0.25=0.35) = 0.35 mm.
    assert!(!point_in_filled_pour(
        Pt::new(mm(15.33), mm(10.0)),
        in1_polys
    ));
    assert!(point_in_filled_pour(
        Pt::new(mm(15.37), mm(10.0)),
        in1_polys
    ));
}

#[test]
fn dead_island_removal_prunes_unconnected_components() {
    let mut footprints = BTreeMap::new();
    footprints.insert("PAD".into(), single_pad_fp(1.0, PadKind::Smd, vec!["F.Cu"]));

    let mut spec = BoardSpec {
        name: "island_test".into(),
        outline: Vec::new(),
        size_nm: Some([mm(20.0), mm(10.0)]),
        cutouts: Vec::new(),
        layers: vec![LayerDef {
            name: "F.Cu".into(),
            kind: LayerKind::Signal,
            side: Some(Side::Top),
            thickness_nm: None,
        }],
        footprints,
        placements: vec![pad_place("P1", "PAD", 4.0, 5.0, "GND")],
        keepouts: Vec::new(),
        pours: vec![PourSpec {
            name: "GND_TOP".into(),
            net: "GND".into(),
            layer: "F.Cu".into(),
            outline: rect_pts(0.0, 0.0, 20.0, 10.0),
            priority: 0,
            clearance_nm: Some(mm(0.2)),
            min_width_nm: mm(0.2),
            min_neck_nm: None,
            thermal_relief: false,
            thermal_gap_nm: mm(0.25),
            thermal_spoke_nm: mm(0.3),
            remove_islands: true,
        }],
        tracks: vec![Track {
            net: "SIG".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(10.0), mm(0.0)),
            b: Pt::new(mm(10.0), mm(10.0)),
            width: mm(0.4),
            locked: false,
        }],
        vias: Vec::new(),
        net_classes: Default::default(),
        nets: Default::default(),
        rules: DesignRules::default(),
        constraints: Default::default(),
        graphics: Vec::new(),
        stackup: Default::default(),
        ..Default::default()
    };

    let mut ir = BoardIr::from_spec(&spec).unwrap();
    let report = fill_zones(&mut ir);
    assert_eq!(ir.filled_pours[0].polys.len(), 1);
    assert_eq!(report.total_removed_dead_islands, 1);
    assert!(point_in_filled_pour(
        Pt::new(mm(4.0), mm(5.0)),
        &ir.filled_pours[0].polys
    ));
    assert!(!point_in_filled_pour(
        Pt::new(mm(15.0), mm(5.0)),
        &ir.filled_pours[0].polys
    ));

    spec.pours[0].remove_islands = false;
    let mut ir_keep = BoardIr::from_spec(&spec).unwrap();
    let report_keep = fill_zones(&mut ir_keep);
    assert_eq!(ir_keep.filled_pours[0].polys.len(), 2);
    assert_eq!(report_keep.total_removed_dead_islands, 0);
}

#[test]
fn thermal_relief_connection_has_four_spokes_and_moat() {
    let mut footprints = BTreeMap::new();
    footprints.insert("PAD".into(), single_pad_fp(1.0, PadKind::Smd, vec!["F.Cu"]));

    let spec = BoardSpec {
        name: "thermal_test".into(),
        outline: Vec::new(),
        size_nm: Some([mm(20.0), mm(20.0)]),
        cutouts: Vec::new(),
        layers: vec![LayerDef {
            name: "F.Cu".into(),
            kind: LayerKind::Signal,
            side: Some(Side::Top),
            thickness_nm: None,
        }],
        footprints,
        placements: vec![pad_place("P1", "PAD", 10.0, 10.0, "GND")],
        keepouts: Vec::new(),
        pours: vec![PourSpec {
            name: "GND_THERM".into(),
            net: "GND".into(),
            layer: "F.Cu".into(),
            outline: rect_pts(0.0, 0.0, 20.0, 20.0),
            priority: 0,
            clearance_nm: Some(mm(0.2)),
            min_width_nm: mm(0.2),
            min_neck_nm: None,
            thermal_relief: true,
            thermal_gap_nm: mm(0.25),
            thermal_spoke_nm: mm(0.3),
            remove_islands: true,
        }],
        tracks: Vec::new(),
        vias: Vec::new(),
        net_classes: Default::default(),
        nets: Default::default(),
        rules: DesignRules::default(),
        constraints: Default::default(),
        graphics: Vec::new(),
        stackup: Default::default(),
        ..Default::default()
    };

    let mut ir = BoardIr::from_spec(&spec).unwrap();
    let report = fill_zones(&mut ir);
    assert_eq!(ir.filled_pours[0].polys.len(), 1);
    let polys = &ir.filled_pours[0].polys;

    // Pad center and all 4 orthogonal spokes across the 0.25 mm moat are connected.
    for pt in [
        Pt::new(mm(10.0), mm(10.0)),
        Pt::new(mm(10.65), mm(10.0)),
        Pt::new(mm(9.35), mm(10.0)),
        Pt::new(mm(10.0), mm(10.65)),
        Pt::new(mm(10.0), mm(9.35)),
    ] {
        assert!(
            point_in_filled_pour(pt, polys),
            "expected spoke copper at {pt:?}"
        );
    }

    // Corners inside the thermal gap moat (outside pad 0.5mm half-width, within 0.75mm) are cleared.
    for pt in [
        Pt::new(mm(10.6), mm(10.6)),
        Pt::new(mm(9.4), mm(10.6)),
        Pt::new(mm(10.6), mm(9.4)),
        Pt::new(mm(9.4), mm(9.4)),
    ] {
        assert!(
            !point_in_filled_pour(pt, polys),
            "expected moat clearance at {pt:?}"
        );
    }

    assert!(
        report.chokes.is_empty(),
        "thermal spokes must not cause false-positive chokes: {:?}",
        report.chokes
    );
}

#[test]
fn via_wall_chokes_power_pour_into_split_and_narrow_neck_naming_blockers() {
    let mut footprints = BTreeMap::new();
    footprints.insert("THT".into(), single_pad_fp(0.8, PadKind::Tht, vec!["*.Cu"]));

    // 1. Full via-wall splits VCC inner plane into two disconnected islands.
    let mut wall_vias = Vec::new();
    for i in 0..=15 {
        let y = 0.5 + i as f64 * 0.6;
        wall_vias.push(Via {
            net: "SIG_WALL".into(),
            pos: Pt::new(mm(15.0), mm(y)),
            diameter: mm(0.45),
            drill: mm(0.2),
            layers: ("F.Cu".into(), "B.Cu".into()),
            locked: false,
            tented: true,
        });
    }
    let mut split_spec = BoardSpec {
        name: "via_wall_split".into(),
        outline: Vec::new(),
        size_nm: Some([mm(30.0), mm(10.0)]),
        cutouts: Vec::new(),
        layers: vec![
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
        ],
        footprints: footprints.clone(),
        placements: vec![
            pad_place("U_LEFT", "THT", 4.0, 5.0, "VCC"),
            pad_place("U_RIGHT", "THT", 26.0, 5.0, "VCC"),
        ],
        keepouts: Vec::new(),
        pours: vec![PourSpec {
            name: "VCC_PLANE".into(),
            net: "VCC".into(),
            layer: "In1.Cu".into(),
            outline: rect_pts(0.0, 0.0, 30.0, 10.0),
            priority: 0,
            clearance_nm: Some(mm(0.2)),
            min_width_nm: mm(0.15),
            min_neck_nm: None,
            thermal_relief: false,
            thermal_gap_nm: mm(0.25),
            thermal_spoke_nm: mm(0.3),
            remove_islands: true,
        }],
        tracks: Vec::new(),
        vias: wall_vias,
        net_classes: Default::default(),
        nets: Default::default(),
        rules: DesignRules {
            clearance_nm: mm(0.2),
            hole_to_hole_nm: mm(0.25),
            hole_clearance_nm: Some(mm(0.25)),
            ..Default::default()
        },
        constraints: Default::default(),
        graphics: Vec::new(),
        stackup: Default::default(),
        ..Default::default()
    };

    let mut ir_split = BoardIr::from_spec(&split_spec).unwrap();
    let rep_split = fill_zones(&mut ir_split);
    assert_eq!(ir_split.filled_pours[0].polys.len(), 2);
    let split_chokes: Vec<_> = rep_split
        .chokes
        .iter()
        .filter(|c| c.kind == ChokeKind::SplitPour)
        .collect();
    assert_eq!(split_chokes.len(), 1);
    assert_eq!(split_chokes[0].island_count, 2);
    assert_eq!(split_chokes[0].separated_groups.len(), 2);
    assert!(
        split_chokes[0]
            .blockers
            .iter()
            .any(|b| b.kind == BlockerKind::Via && b.net == "SIG_WALL")
    );

    // 2. Partial via-wall leaves a single ~0.24 mm copper neck at y = 5.0 mm.
    // On In1.Cu: antipad r = max(dia/2 + clr = 0.425, drill/2 + hole_clr = 0.35) = 0.425 mm.
    // Vias at y = 4.455 and y = 5.545 leave 1.09 - 0.85 = 0.24 mm neck (< 0.40 mm threshold).
    let mut neck_vias = Vec::new();
    for &y in &[
        0.5, 1.15, 1.8, 2.45, 3.1, 3.75, 4.455, 5.545, 6.25, 6.9, 7.55, 8.2, 8.85, 9.5,
    ] {
        neck_vias.push(Via {
            net: "SIG_PINCH".into(),
            pos: Pt::new(mm(15.0), mm(y)),
            diameter: mm(0.45),
            drill: mm(0.2),
            layers: ("F.Cu".into(), "B.Cu".into()),
            locked: false,
            tented: true,
        });
    }
    split_spec.vias = neck_vias;
    split_spec.pours[0].min_width_nm = mm(0.18);
    split_spec.pours[0].thermal_relief = true;

    let mut ir_neck = BoardIr::from_spec(&split_spec).unwrap();
    fill_zones(&mut ir_neck);
    assert_eq!(ir_neck.filled_pours[0].polys.len(), 1);
    let chokes = analyze_zone_chokes(&ir_neck);
    let neck_chokes: Vec<_> = chokes
        .iter()
        .filter(|c| c.kind == ChokeKind::NarrowNeck)
        .collect();
    assert_eq!(
        neck_chokes.len(),
        1,
        "expected 1 narrow neck choke, got {chokes:?}"
    );
    let nc = neck_chokes[0];
    assert!(
        nc.min_neck_width_nm >= mm(0.20) && nc.min_neck_width_nm <= mm(0.28),
        "expected ~0.24mm neck width, got {} nm",
        nc.min_neck_width_nm
    );
    assert_eq!(nc.separated_groups.len(), 2);
    let blocker_ys: Vec<i64> = nc
        .blockers
        .iter()
        .filter(|b| b.kind == BlockerKind::Via && b.net == "SIG_PINCH")
        .map(|b| b.pos.y)
        .collect();
    assert!(
        blocker_ys.contains(&mm(4.455)) && blocker_ys.contains(&mm(5.545)),
        "expected pinching vias at y=4.455 and y=5.545 in {:?}",
        nc.blockers
    );
}

#[test]
fn cli_zones_writes_filled_board_and_report_json() {
    let tmp_dir = std::env::temp_dir().join("boardc_test_zones_cli");
    std::fs::create_dir_all(&tmp_dir).unwrap();
    let spec_path = tmp_dir.join("board.toml");
    let out_path = tmp_dir.join("filled.json");
    let report_path = tmp_dir.join("report.json");

    let mut footprints = BTreeMap::new();
    footprints.insert(
        "C_0402".into(),
        FootprintSpec::Chip2Pin {
            package: "0402".into(),
            pin_types: Default::default(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
        },
    );
    let mut c1_nets = BTreeMap::new();
    c1_nets.insert("1".into(), "VCC".into());
    c1_nets.insert("2".into(), "GND".into());

    let spec = BoardSpec {
        name: "cli_zones".into(),
        outline: Vec::new(),
        size_nm: Some([mm(20.0), mm(20.0)]),
        cutouts: Vec::new(),
        layers: vec![LayerDef {
            name: "F.Cu".into(),
            kind: LayerKind::Signal,
            side: Some(Side::Top),
            thickness_nm: None,
        }],
        footprints,
        placements: vec![Placement {
            refdes: "C1".into(),
            footprint: "C_0402".into(),
            value: "100n".into(),
            pos: Pt::new(mm(10.0), mm(10.0)),
            rot_deg: 0.0,
            side: Side::Top,
            locked: false,
            pin_nets: c1_nets,
            mpn: None,
            lcsc: None,
            dnp: false,
            exclude_from_bom: false,
            exclude_from_pos: false,
            cpl_rotation_offset_deg: 0.0,
            ..Default::default()
        }],
        keepouts: Vec::new(),
        pours: vec![PourSpec {
            name: "GND_F".into(),
            net: "GND".into(),
            layer: "F.Cu".into(),
            outline: rect_pts(0.0, 0.0, 20.0, 20.0),
            priority: 0,
            clearance_nm: None,
            min_width_nm: mm(0.2),
            min_neck_nm: None,
            thermal_relief: true,
            thermal_gap_nm: mm(0.25),
            thermal_spoke_nm: mm(0.3),
            remove_islands: true,
        }],
        tracks: Vec::new(),
        vias: Vec::new(),
        net_classes: Default::default(),
        nets: Default::default(),
        rules: DesignRules::default(),
        constraints: Default::default(),
        graphics: Vec::new(),
        stackup: Default::default(),
        ..Default::default()
    };
    std::fs::write(&spec_path, toml::to_string_pretty(&spec).unwrap()).unwrap();

    let status = Command::new(env!("CARGO_BIN_EXE_boardc"))
        .args([
            "zones",
            spec_path.to_str().unwrap(),
            "-o",
            out_path.to_str().unwrap(),
            "--report",
            report_path.to_str().unwrap(),
        ])
        .status()
        .unwrap();
    assert!(status.success());

    let ir = load_board_json(&out_path).unwrap();
    assert_eq!(ir.filled_pours.len(), 1);
    assert_eq!(ir.filled_pours[0].polys.len(), 1);

    let rep: ZoneReport =
        serde_json::from_str(&std::fs::read_to_string(&report_path).unwrap()).unwrap();
    assert_eq!(rep.total_islands, 1);
    assert_eq!(rep.pours[0].connected_terminals, 1);

    let _ = std::fs::remove_dir_all(&tmp_dir);
}

#[test]
fn higher_priority_antipad_does_not_spawn_lower_priority_island_or_split_pour() {
    let mut footprints = BTreeMap::new();
    footprints.insert("THT".into(), single_pad_fp(0.8, PadKind::Tht, vec!["*.Cu"]));

    let spec = BoardSpec {
        name: "issue_72_split_pour".into(),
        outline: Vec::new(),
        size_nm: Some([mm(20.0), mm(20.0)]),
        cutouts: Vec::new(),
        layers: vec![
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
        ],
        footprints,
        placements: vec![
            pad_place("J_CORE", "THT", 9.0, 9.0, "VDDCORE"),
            pad_place("J_1V8", "THT", 3.0, 3.0, "VDD1V8"),
        ],
        keepouts: Vec::new(),
        pours: vec![
            PourSpec {
                name: "VDDCORE_P".into(),
                net: "VDDCORE".into(),
                layer: "In1.Cu".into(),
                outline: rect_pts(8.0, 8.0, 12.0, 12.0),
                priority: 3,
                clearance_nm: None,
                min_width_nm: mm(0.2),
                min_neck_nm: None,
                thermal_relief: false,
                thermal_gap_nm: mm(0.25),
                thermal_spoke_nm: mm(0.3),
                remove_islands: true,
            },
            PourSpec {
                name: "VDD1V8_P".into(),
                net: "VDD1V8".into(),
                layer: "In1.Cu".into(),
                outline: rect_pts(1.0, 1.0, 19.0, 19.0),
                priority: 0,
                clearance_nm: None,
                min_width_nm: mm(0.2),
                min_neck_nm: None,
                thermal_relief: false,
                thermal_gap_nm: mm(0.25),
                thermal_spoke_nm: mm(0.3),
                remove_islands: true,
            },
        ],
        tracks: Vec::new(),
        vias: vec![Via {
            net: "VDD1V8".into(),
            pos: Pt::new(mm(10.0), mm(10.0)),
            diameter: mm(0.25),
            drill: mm(0.15),
            layers: ("F.Cu".into(), "B.Cu".into()),
            locked: false,
            tented: true,
        }],
        net_classes: Default::default(),
        nets: Default::default(),
        rules: DesignRules {
            clearance_nm: mm(0.12),
            hole_clearance_nm: Some(mm(0.12)),
            ..Default::default()
        },
        constraints: Default::default(),
        graphics: Vec::new(),
        stackup: Default::default(),
        ..Default::default()
    };

    let unfilled = BoardIr::from_spec(&spec).unwrap();
    let pre_unfilled = run_preflight(&unfilled, &HashSet::new()).unwrap();
    assert!(
        pre_unfilled.ok,
        "unfilled preflight failed: {pre_unfilled:?}"
    );
    assert!(pre_unfilled.zone_chokes.is_empty());

    let mut filled = unfilled.clone();
    let rep = fill_zones(&mut filled);
    assert_eq!(rep.pours.len(), 2);
    let vdd1v8_summary = rep
        .pours
        .iter()
        .find(|p| p.name == "VDD1V8_P")
        .expect("VDD1V8_P summary");
    assert_eq!(vdd1v8_summary.island_count, 1);
    assert_eq!(vdd1v8_summary.unconnected_terminals, 0);
    assert!(rep.chokes.is_empty(), "unexpected chokes: {:?}", rep.chokes);
    let vdd1v8_fp = filled
        .filled_pours
        .iter()
        .find(|p| p.net == "VDD1V8")
        .unwrap();
    assert!(!point_in_filled_pour(
        Pt::new(mm(10.0), mm(10.0)),
        &vdd1v8_fp.polys
    ));

    let pre_filled = run_preflight(&filled, &HashSet::new()).unwrap();
    assert!(pre_filled.ok, "filled preflight failed: {pre_filled:?}");
    assert!(pre_filled.zone_chokes.is_empty());

    // Same-net overlapping pours also avoid spawning islands inside higher-priority antipads.
    let mut same_net_spec = spec;
    same_net_spec.pours[0].net = "VDD1V8".into();
    same_net_spec.placements[0]
        .pin_nets
        .insert("1".into(), "VDD1V8".into());
    same_net_spec.vias[0].net = "SIG_OTHER".into();
    let mut same_ir = BoardIr::from_spec(&same_net_spec).unwrap();
    let same_rep = fill_zones(&mut same_ir);
    assert!(same_rep.chokes.is_empty(), "{:?}", same_rep.chokes);
    assert_eq!(same_rep.pours[0].island_count, 1);
    assert_eq!(same_rep.pours[1].island_count, 1);
    assert_eq!(same_rep.pours[0].unconnected_terminals, 0);
    assert_eq!(same_rep.pours[1].unconnected_terminals, 0);
}

#[test]
fn higher_priority_antipad_bay_and_keyhole_guard_ring_handled_cleanly() {
    let mut footprints = BTreeMap::new();
    footprints.insert("THT".into(), single_pad_fp(0.8, PadKind::Tht, vec!["*.Cu"]));

    // 1. Boundary-breaching antipad bay (SIG via near edge + VDD1V8 via inside VDDCORE_P).
    let bay_spec = BoardSpec {
        name: "antipad_bay".into(),
        outline: Vec::new(),
        size_nm: Some([mm(20.0), mm(20.0)]),
        cutouts: Vec::new(),
        layers: vec![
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
        ],
        footprints: footprints.clone(),
        placements: vec![
            pad_place("J_CORE", "THT", 11.0, 10.0, "VDDCORE"),
            pad_place("J_1V8", "THT", 3.0, 3.0, "VDD1V8"),
        ],
        keepouts: Vec::new(),
        pours: vec![
            PourSpec {
                name: "VDDCORE_P".into(),
                net: "VDDCORE".into(),
                layer: "In1.Cu".into(),
                outline: rect_pts(8.0, 8.0, 12.0, 12.0),
                priority: 3,
                clearance_nm: None,
                min_width_nm: mm(0.2),
                min_neck_nm: None,
                thermal_relief: false,
                thermal_gap_nm: mm(0.25),
                thermal_spoke_nm: mm(0.3),
                remove_islands: true,
            },
            PourSpec {
                name: "VDD1V8_P".into(),
                net: "VDD1V8".into(),
                layer: "In1.Cu".into(),
                outline: rect_pts(1.0, 1.0, 19.0, 19.0),
                priority: 0,
                clearance_nm: None,
                min_width_nm: mm(0.2),
                min_neck_nm: None,
                thermal_relief: false,
                thermal_gap_nm: mm(0.25),
                thermal_spoke_nm: mm(0.3),
                remove_islands: true,
            },
        ],
        tracks: Vec::new(),
        vias: vec![
            Via {
                net: "SIG".into(),
                pos: Pt::new(mm(8.15), mm(10.0)),
                diameter: mm(0.25),
                drill: mm(0.15),
                layers: ("F.Cu".into(), "B.Cu".into()),
                locked: false,
                tented: true,
            },
            Via {
                net: "VDD1V8".into(),
                pos: Pt::new(mm(8.60), mm(10.0)),
                diameter: mm(0.25),
                drill: mm(0.15),
                layers: ("F.Cu".into(), "B.Cu".into()),
                locked: false,
                tented: true,
            },
        ],
        net_classes: Default::default(),
        nets: Default::default(),
        rules: DesignRules {
            clearance_nm: mm(0.12),
            hole_clearance_nm: Some(mm(0.12)),
            ..Default::default()
        },
        constraints: Default::default(),
        graphics: Vec::new(),
        stackup: Default::default(),
        ..Default::default()
    };
    let mut bay_ir = BoardIr::from_spec(&bay_spec).unwrap();
    let bay_rep = fill_zones(&mut bay_ir);
    let bay_1v8 = bay_rep.pours.iter().find(|p| p.name == "VDD1V8_P").unwrap();
    assert_eq!(bay_1v8.island_count, 1);
    assert_eq!(bay_1v8.unconnected_terminals, 0);
    assert!(bay_rep.chokes.is_empty(), "{:?}", bay_rep.chokes);
    let bay_fp = bay_ir
        .filled_pours
        .iter()
        .find(|p| p.net == "VDD1V8")
        .unwrap();
    assert!(!point_in_filled_pour(
        Pt::new(mm(8.60), mm(10.0)),
        &bay_fp.polys
    ));

    // 2. Keyhole guard ring enclosing inner window [10..20, 10..20] allows nested priority-0 pour.
    let keyhole_outline = vec![
        Pt::new(mm(5.0), mm(5.0)),
        Pt::new(mm(15.0), mm(5.0)),
        Pt::new(mm(15.0), mm(10.0)),
        Pt::new(mm(10.0), mm(10.0)),
        Pt::new(mm(10.0), mm(20.0)),
        Pt::new(mm(20.0), mm(20.0)),
        Pt::new(mm(20.0), mm(10.0)),
        Pt::new(mm(15.0), mm(10.0)),
        Pt::new(mm(15.0), mm(5.0)),
        Pt::new(mm(25.0), mm(5.0)),
        Pt::new(mm(25.0), mm(25.0)),
        Pt::new(mm(5.0), mm(25.0)),
    ];
    let ring_spec = BoardSpec {
        name: "keyhole_ring".into(),
        outline: Vec::new(),
        size_nm: Some([mm(30.0), mm(30.0)]),
        cutouts: Vec::new(),
        layers: vec![LayerDef {
            name: "F.Cu".into(),
            kind: LayerKind::Signal,
            side: Some(Side::Top),
            thickness_nm: None,
        }],
        footprints,
        placements: vec![
            pad_place("J_RING", "THT", 7.0, 7.0, "GND"),
            pad_place("J_IN", "THT", 15.0, 15.0, "SIG_IN"),
        ],
        keepouts: Vec::new(),
        pours: vec![
            PourSpec {
                name: "GND_RING".into(),
                net: "GND".into(),
                layer: "F.Cu".into(),
                outline: keyhole_outline,
                priority: 3,
                clearance_nm: None,
                min_width_nm: mm(0.2),
                min_neck_nm: None,
                thermal_relief: false,
                thermal_gap_nm: mm(0.25),
                thermal_spoke_nm: mm(0.3),
                remove_islands: true,
            },
            PourSpec {
                name: "SIG_IN_P".into(),
                net: "SIG_IN".into(),
                layer: "F.Cu".into(),
                outline: rect_pts(11.0, 11.0, 19.0, 19.0),
                priority: 0,
                clearance_nm: None,
                min_width_nm: mm(0.2),
                min_neck_nm: None,
                thermal_relief: false,
                thermal_gap_nm: mm(0.25),
                thermal_spoke_nm: mm(0.3),
                remove_islands: true,
            },
        ],
        tracks: Vec::new(),
        vias: Vec::new(),
        net_classes: Default::default(),
        nets: Default::default(),
        rules: DesignRules {
            clearance_nm: mm(0.2),
            ..Default::default()
        },
        constraints: Default::default(),
        graphics: Vec::new(),
        stackup: Default::default(),
        ..Default::default()
    };
    let mut ring_ir = BoardIr::from_spec(&ring_spec).unwrap();
    let ring_rep = fill_zones(&mut ring_ir);
    let inner_sum = ring_rep
        .pours
        .iter()
        .find(|p| p.name == "SIG_IN_P")
        .unwrap();
    assert_eq!(inner_sum.island_count, 1);
    assert!(inner_sum.total_area_nm2 > 0.0);
    assert_eq!(inner_sum.connected_terminals, 1);
    assert_eq!(inner_sum.unconnected_terminals, 0);
    assert!(ring_rep.chokes.is_empty(), "{:?}", ring_rep.chokes);
}

#[test]
fn pour_min_neck_nm_overrides_disables_and_rejects_negative() {
    let mut footprints = BTreeMap::new();
    footprints.insert("THT".into(), single_pad_fp(0.8, PadKind::Tht, vec!["*.Cu"]));

    let mut spec = BoardSpec {
        name: "min_neck_override".into(),
        outline: Vec::new(),
        size_nm: Some([mm(30.0), mm(10.0)]),
        cutouts: Vec::new(),
        layers: vec![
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
        ],
        footprints,
        placements: vec![
            pad_place("U_LEFT", "THT", 4.0, 5.0, "VDD"),
            pad_place("U_RIGHT", "THT", 26.0, 5.0, "VDD"),
        ],
        keepouts: vec![
            Keepout {
                kind: KeepoutKind::Copper,
                layers: vec!["In1.Cu".into()],
                poly: rect_pts(14.0, 0.0, 16.0, 4.86),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Copper,
                layers: vec!["In1.Cu".into()],
                poly: rect_pts(14.0, 5.14, 16.0, 10.0),
                max_height_nm: None,
            },
        ],
        pours: vec![PourSpec {
            name: "VDD_P".into(),
            net: "VDD".into(),
            layer: "In1.Cu".into(),
            outline: rect_pts(0.0, 0.0, 30.0, 10.0),
            priority: 0,
            clearance_nm: Some(mm(0.2)),
            min_width_nm: mm(0.2),
            min_neck_nm: None,
            thermal_relief: false,
            thermal_gap_nm: mm(0.25),
            thermal_spoke_nm: mm(0.3),
            remove_islands: true,
        }],
        tracks: Vec::new(),
        vias: Vec::new(),
        net_classes: Default::default(),
        nets: Default::default(),
        rules: DesignRules {
            track_width_nm: mm(0.2),
            clearance_nm: mm(0.2),
            ..Default::default()
        },
        constraints: Default::default(),
        graphics: Vec::new(),
        stackup: Default::default(),
        ..Default::default()
    };

    let mut ir_def = BoardIr::from_spec(&spec).unwrap();
    let rep_def = fill_zones(&mut ir_def);
    assert_eq!(rep_def.chokes.len(), 1);
    assert_eq!(rep_def.chokes[0].kind, ChokeKind::NarrowNeck);
    assert_eq!(rep_def.chokes[0].required_width_nm, mm(0.4));

    spec.pours[0].min_neck_nm = Some(250_000);
    let mut ir_lower = BoardIr::from_spec(&spec).unwrap();
    let rep_lower = fill_zones(&mut ir_lower);
    assert!(rep_lower.chokes.is_empty(), "{:?}", rep_lower.chokes);
    assert!(analyze_zone_chokes(&ir_lower).is_empty());

    spec.pours[0].min_neck_nm = Some(0);
    let mut ir_off = BoardIr::from_spec(&spec).unwrap();
    let rep_off = fill_zones(&mut ir_off);
    assert!(rep_off.chokes.is_empty(), "{:?}", rep_off.chokes);
    assert!(analyze_zone_chokes(&ir_off).is_empty());

    spec.pours[0].min_neck_nm = Some(-1);
    assert!(BoardIr::from_spec(&spec).is_err());
    ir_off.pours[0].min_neck_nm = Some(-10);
    assert!(boardc::spec::validate_board_ir_pins(&ir_off, std::path::Path::new("x")).is_err());
}

#[test]
fn narrow_neck_dropped_terminal_picks_pinch_not_rounded_corner_and_names_blockers() {
    let mut footprints = BTreeMap::new();
    footprints.insert("THT".into(), single_pad_fp(0.8, PadKind::Tht, vec!["*.Cu"]));

    let mut obs_vias = Vec::new();
    for (vx, vy) in [
        (18.275, 31.40),
        (19.325, 31.40),
        (18.275, 30.80),
        (19.325, 30.80),
        (18.80, 31.925),
    ] {
        obs_vias.push(Via {
            net: "SIG_OBS".into(),
            pos: Pt::new(mm(vx), mm(vy)),
            diameter: mm(0.45),
            drill: mm(0.20),
            layers: ("F.Cu".into(), "B.Cu".into()),
            locked: false,
            tented: true,
        });
    }
    obs_vias.push(Via {
        net: "GND".into(),
        pos: Pt::new(mm(18.80), mm(31.40)),
        diameter: mm(0.28),
        drill: mm(0.15),
        layers: ("F.Cu".into(), "B.Cu".into()),
        locked: false,
        tented: true,
    });

    let spec = BoardSpec {
        name: "roundrect_dropped_terminal".into(),
        outline: Vec::new(),
        size_nm: Some([mm(46.0), mm(54.0)]),
        cutouts: Vec::new(),
        layers: vec![
            LayerDef {
                name: "F.Cu".into(),
                kind: LayerKind::Signal,
                side: Some(Side::Top),
                thickness_nm: None,
            },
            LayerDef {
                name: "In3.Cu".into(),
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
        ],
        footprints,
        placements: vec![pad_place("J_MAIN", "THT", 35.0, 10.0, "GND")],
        keepouts: Vec::new(),
        pours: vec![PourSpec {
            name: "GND_IN3".into(),
            net: "GND".into(),
            layer: "In3.Cu".into(),
            outline: boardc::geom::roundrect_poly(mm(45.0), mm(53.0), mm(2.0), 8)
                .into_iter()
                .map(|p| Pt::new(p.x + mm(23.0), p.y + mm(27.0)))
                .collect(),
            priority: 0,
            clearance_nm: Some(mm(0.15)),
            min_width_nm: mm(0.15),
            min_neck_nm: Some(mm(0.45)),
            thermal_relief: false,
            thermal_gap_nm: mm(0.20),
            thermal_spoke_nm: mm(0.25),
            remove_islands: true,
        }],
        tracks: Vec::new(),
        vias: obs_vias,
        net_classes: Default::default(),
        nets: Default::default(),
        rules: DesignRules {
            clearance_nm: mm(0.15),
            hole_clearance_nm: Some(mm(0.15)),
            ..Default::default()
        },
        constraints: Default::default(),
        graphics: Vec::new(),
        stackup: Default::default(),
        ..Default::default()
    };

    let mut ir = BoardIr::from_spec(&spec).unwrap();
    let rep = fill_zones(&mut ir);
    let neck_chokes: Vec<_> = rep
        .chokes
        .iter()
        .filter(|c| c.kind == ChokeKind::NarrowNeck)
        .collect();
    assert_eq!(
        neck_chokes.len(),
        1,
        "expected 1 narrow neck: {:?}",
        rep.chokes
    );
    let nc = neck_chokes[0];
    let inner_via = Pt::new(mm(18.80), mm(31.40));
    assert!(
        nc.pos.dist(inner_via) < mm(2.0) as f64,
        "choke_pos {:?} should be near inner dropped via {:?}, not a pour corner",
        nc.pos,
        inner_via
    );
    assert!(
        !nc.blockers.is_empty()
            && nc
                .blockers
                .iter()
                .any(|b| b.kind == BlockerKind::Via && b.net == "SIG_OBS"),
        "expected SIG_OBS via blockers, got {:?}",
        nc.blockers
    );
}

#[test]
fn narrow_neck_deduplicates_terminal_touching_multiple_opened_polygons() {
    let mut footprints = BTreeMap::new();
    footprints.insert(
        "PAD_SQ".into(),
        single_pad_fp(0.8, PadKind::Smd, vec!["F.Cu", "In1.Cu"]),
    );
    footprints.insert(
        "PAD_SM".into(),
        single_pad_fp(0.4, PadKind::Smd, vec!["F.Cu", "In1.Cu"]),
    );
    footprints.insert(
        "PAD_WIDE".into(),
        FootprintSpec::Custom {
            pads: vec![PadDef {
                name: "1".into(),
                kind: PadKind::Smd,
                shape: PadShape::Rect {
                    width: mm(1.6),
                    height: mm(0.4),
                },
                pos: Pt::new(0, 0),
                rot_deg: 0.0,
                drill_nm: None,
                drill_size_nm: None,
                layers: vec!["F.Cu".into(), "In1.Cu".into()],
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
        },
    );

    let spec = BoardSpec {
        name: "dedup_opened_terms".into(),
        outline: Vec::new(),
        size_nm: Some([mm(20.0), mm(10.0)]),
        cutouts: Vec::new(),
        layers: vec![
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
        ],
        footprints,
        placements: vec![
            pad_place("T_LEFT", "PAD_SQ", 3.0, 5.0, "GND"),
            pad_place("T_STRADDLE", "PAD_WIDE", 10.0, 5.0, "GND"),
            pad_place("T_DROPPED", "PAD_SM", 19.0, 9.7, "GND"),
        ],
        keepouts: vec![
            Keepout {
                kind: KeepoutKind::Copper,
                layers: vec!["In1.Cu".into()],
                poly: rect_pts(9.8, 0.0, 10.2, 4.6),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Copper,
                layers: vec!["In1.Cu".into()],
                poly: rect_pts(9.8, 5.4, 10.2, 10.0),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Copper,
                layers: vec!["In1.Cu".into()],
                poly: rect_pts(16.0, 8.0, 20.0, 9.4),
                max_height_nm: None,
            },
        ],
        pours: vec![PourSpec {
            name: "GND_P".into(),
            net: "GND".into(),
            layer: "In1.Cu".into(),
            outline: rect_pts(0.0, 0.0, 20.0, 10.0),
            priority: 0,
            clearance_nm: Some(mm(0.2)),
            min_width_nm: mm(0.2),
            min_neck_nm: Some(mm(1.0)),
            thermal_relief: false,
            thermal_gap_nm: mm(0.25),
            thermal_spoke_nm: mm(0.3),
            remove_islands: true,
        }],
        tracks: Vec::new(),
        vias: Vec::new(),
        net_classes: Default::default(),
        nets: Default::default(),
        rules: DesignRules {
            clearance_nm: mm(0.2),
            ..Default::default()
        },
        constraints: Default::default(),
        graphics: Vec::new(),
        stackup: Default::default(),
        ..Default::default()
    };

    let mut ir = BoardIr::from_spec(&spec).unwrap();
    let rep = fill_zones(&mut ir);
    let neck_chokes: Vec<_> = rep
        .chokes
        .iter()
        .filter(|c| c.kind == ChokeKind::NarrowNeck)
        .collect();
    assert_eq!(
        neck_chokes.len(),
        1,
        "expected 1 narrow neck: {:?}",
        rep.chokes
    );
    let nc = neck_chokes[0];
    let all_labels: Vec<&str> = nc
        .separated_groups
        .iter()
        .flat_map(|g| g.iter().map(String::as_str))
        .collect();
    let unique_labels: HashSet<&str> = all_labels.iter().copied().collect();
    assert_eq!(
        all_labels.len(),
        3,
        "each terminal must appear exactly once across separated_groups: {:?}",
        nc.separated_groups
    );
    assert_eq!(
        unique_labels.len(),
        3,
        "all 3 terminals including T_DROPPED must be present: {:?}",
        nc.separated_groups
    );
    assert!(
        nc.separated_groups
            .iter()
            .any(|g| g.iter().any(|l| l.starts_with("T_DROPPED"))),
        "dropped terminal T_DROPPED must not be masked: {:?}",
        nc.separated_groups
    );
    assert_eq!(nc.separated_groups.len(), 2, "{:?}", nc.separated_groups);
    let dropped_pt = Pt::new(mm(19.0), mm(9.7));
    assert!(
        nc.pos.dist(dropped_pt) < mm(2.5) as f64,
        "choke_pos {:?} should localize to T_DROPPED {:?}, not T_STRADDLE gap",
        nc.pos,
        dropped_pt
    );
    assert!(
        nc.blockers
            .iter()
            .any(|b| b.kind == BlockerKind::Keepout && b.pos.y > mm(7.5)),
        "expected keepout blocker near T_DROPPED, got {:?}",
        nc.blockers
    );
}

#[test]
fn narrow_neck_dropped_terminal_not_hijacked_by_zero_terminal_peninsula() {
    let mut footprints = BTreeMap::new();
    footprints.insert("THT".into(), single_pad_fp(0.8, PadKind::Tht, vec!["*.Cu"]));

    let mut vias = Vec::new();
    for (vx, vy) in [
        (17.50, 14.55),
        (18.50, 14.55),
        (17.50, 15.45),
        (18.50, 15.45),
        (18.55, 15.00),
    ] {
        vias.push(Via {
            net: "SIG_OBS".into(),
            pos: Pt::new(mm(vx), mm(vy)),
            diameter: mm(0.45),
            drill: mm(0.20),
            layers: ("F.Cu".into(), "B.Cu".into()),
            locked: false,
            tented: true,
        });
    }
    vias.push(Via {
        net: "GND".into(),
        pos: Pt::new(mm(18.00), mm(15.00)),
        diameter: mm(0.28),
        drill: mm(0.15),
        layers: ("F.Cu".into(), "B.Cu".into()),
        locked: false,
        tented: true,
    });

    let spec = BoardSpec {
        name: "zero_term_peninsula".into(),
        outline: Vec::new(),
        size_nm: Some([mm(32.0), mm(20.0)]),
        cutouts: Vec::new(),
        layers: vec![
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
        ],
        footprints,
        placements: vec![pad_place("J_MAIN", "THT", 5.0, 10.0, "GND")],
        keepouts: vec![
            Keepout {
                kind: KeepoutKind::Copper,
                layers: vec!["In1.Cu".into()],
                poly: rect_pts(22.0, 0.0, 23.0, 4.85),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Copper,
                layers: vec!["In1.Cu".into()],
                poly: rect_pts(22.0, 5.15, 23.0, 20.0),
                max_height_nm: None,
            },
        ],
        pours: vec![PourSpec {
            name: "GND_IN1".into(),
            net: "GND".into(),
            layer: "In1.Cu".into(),
            outline: rect_pts(1.0, 1.0, 31.0, 19.0),
            priority: 0,
            clearance_nm: Some(mm(0.15)),
            min_width_nm: mm(0.15),
            min_neck_nm: Some(mm(0.50)),
            thermal_relief: false,
            thermal_gap_nm: mm(0.20),
            thermal_spoke_nm: mm(0.25),
            remove_islands: true,
        }],
        tracks: Vec::new(),
        vias,
        net_classes: Default::default(),
        nets: Default::default(),
        rules: DesignRules {
            clearance_nm: mm(0.15),
            hole_clearance_nm: Some(mm(0.15)),
            ..Default::default()
        },
        constraints: Default::default(),
        graphics: Vec::new(),
        stackup: Default::default(),
        ..Default::default()
    };

    let mut ir = BoardIr::from_spec(&spec).unwrap();
    let rep = fill_zones(&mut ir);
    let neck_chokes: Vec<_> = rep
        .chokes
        .iter()
        .filter(|c| c.kind == ChokeKind::NarrowNeck)
        .collect();
    assert_eq!(neck_chokes.len(), 1, "{:?}", rep.chokes);
    let nc = neck_chokes[0];
    let inner_via = Pt::new(mm(18.0), mm(15.0));
    assert!(
        nc.pos.dist(inner_via) < mm(2.0) as f64,
        "choke_pos {:?} hijacked away from dropped terminal {:?}",
        nc.pos,
        inner_via
    );
    assert!(
        nc.blockers
            .iter()
            .any(|b| b.kind == BlockerKind::Via && b.net == "SIG_OBS"),
        "expected SIG_OBS blockers near dropped terminal, got {:?}",
        nc.blockers
    );
}

#[test]
fn narrow_neck_select_split_fallback_picks_pinch_not_rounded_corner() {
    let mut footprints = BTreeMap::new();
    footprints.insert("THT".into(), single_pad_fp(0.8, PadKind::Tht, vec!["*.Cu"]));

    let outline = boardc::geom::roundrect_poly(mm(28.0), mm(18.0), mm(2.0), 8)
        .into_iter()
        .map(|p| Pt::new(p.x + mm(15.0), p.y + mm(10.0)))
        .collect();

    let spec = BoardSpec {
        name: "split_fallback_roundrect".into(),
        outline: Vec::new(),
        size_nm: Some([mm(30.0), mm(20.0)]),
        cutouts: Vec::new(),
        layers: vec![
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
        ],
        footprints,
        placements: vec![pad_place("J_LEFT", "THT", 4.0, 10.0, "GND")],
        keepouts: vec![
            Keepout {
                kind: KeepoutKind::Copper,
                layers: vec!["In1.Cu".into()],
                poly: rect_pts(14.5, 0.0, 15.5, 9.85),
                max_height_nm: None,
            },
            Keepout {
                kind: KeepoutKind::Copper,
                layers: vec!["In1.Cu".into()],
                poly: rect_pts(14.5, 10.15, 15.5, 20.0),
                max_height_nm: None,
            },
        ],
        pours: vec![PourSpec {
            name: "GND_IN1".into(),
            net: "GND".into(),
            layer: "In1.Cu".into(),
            outline,
            priority: 0,
            clearance_nm: Some(mm(0.15)),
            min_width_nm: mm(0.15),
            min_neck_nm: Some(mm(0.50)),
            thermal_relief: false,
            thermal_gap_nm: mm(0.20),
            thermal_spoke_nm: mm(0.25),
            remove_islands: true,
        }],
        tracks: Vec::new(),
        vias: Vec::new(),
        net_classes: Default::default(),
        nets: Default::default(),
        rules: DesignRules {
            clearance_nm: mm(0.15),
            ..Default::default()
        },
        constraints: Default::default(),
        graphics: Vec::new(),
        stackup: Default::default(),
        ..Default::default()
    };

    let mut ir = BoardIr::from_spec(&spec).unwrap();
    let rep = fill_zones(&mut ir);
    let neck_chokes: Vec<_> = rep
        .chokes
        .iter()
        .filter(|c| c.kind == ChokeKind::NarrowNeck)
        .collect();
    assert_eq!(neck_chokes.len(), 1, "{:?}", rep.chokes);
    let nc = neck_chokes[0];
    let pinch = Pt::new(mm(15.0), mm(10.0));
    assert!(
        nc.pos.dist(pinch) < mm(1.0) as f64,
        "choke_pos {:?} should land at pinch {:?}, not a rounded corner",
        nc.pos,
        pinch
    );
    assert!(
        nc.blockers.iter().any(|b| b.kind == BlockerKind::Keepout),
        "expected keepout blockers at pinch, got {:?}",
        nc.blockers
    );
}

#[test]
fn narrow_neck_large_holed_dropped_poly_localizes_to_terminal_not_board_center() {
    let mut footprints = BTreeMap::new();
    footprints.insert("THT".into(), single_pad_fp(0.8, PadKind::Tht, vec!["*.Cu"]));

    let spec = BoardSpec {
        name: "large_holed_dropped_poly".into(),
        outline: Vec::new(),
        size_nm: Some([mm(30.0), mm(30.0)]),
        cutouts: Vec::new(),
        layers: vec![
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
        ],
        footprints,
        placements: vec![pad_place("J_MAIN", "THT", 4.0, 5.0, "GND")],
        keepouts: vec![Keepout {
            kind: KeepoutKind::Copper,
            layers: vec!["In1.Cu".into()],
            poly: rect_pts(8.0, 1.35, 28.65, 28.65),
            max_height_nm: None,
        }],
        pours: vec![PourSpec {
            name: "GND_IN1".into(),
            net: "GND".into(),
            layer: "In1.Cu".into(),
            outline: rect_pts(1.0, 1.0, 29.0, 29.0),
            priority: 0,
            clearance_nm: Some(mm(0.15)),
            min_width_nm: mm(0.15),
            min_neck_nm: Some(mm(0.50)),
            thermal_relief: false,
            thermal_gap_nm: mm(0.20),
            thermal_spoke_nm: mm(0.25),
            remove_islands: true,
        }],
        tracks: Vec::new(),
        vias: vec![
            Via {
                net: "GND".into(),
                pos: Pt::new(mm(28.8), mm(20.0)),
                diameter: mm(0.28),
                drill: mm(0.15),
                layers: ("F.Cu".into(), "B.Cu".into()),
                locked: false,
                tented: true,
            },
            Via {
                net: "SIG_LOCAL".into(),
                pos: Pt::new(mm(28.3), mm(20.0)),
                diameter: mm(0.30),
                drill: mm(0.15),
                layers: ("F.Cu".into(), "B.Cu".into()),
                locked: false,
                tented: true,
            },
        ],
        net_classes: Default::default(),
        nets: Default::default(),
        rules: DesignRules {
            clearance_nm: mm(0.15),
            hole_clearance_nm: Some(mm(0.15)),
            ..Default::default()
        },
        constraints: Default::default(),
        graphics: Vec::new(),
        stackup: Default::default(),
        ..Default::default()
    };

    let mut ir = BoardIr::from_spec(&spec).unwrap();
    let rep = fill_zones(&mut ir);
    let neck_chokes: Vec<_> = rep
        .chokes
        .iter()
        .filter(|c| c.kind == ChokeKind::NarrowNeck)
        .collect();
    assert_eq!(neck_chokes.len(), 1, "{:?}", rep.chokes);
    let nc = neck_chokes[0];
    let drop_via = Pt::new(mm(28.8), mm(20.0));
    assert!(
        nc.pos.dist(drop_via) < mm(2.0) as f64,
        "choke_pos {:?} should localize near dropped via {:?}, not board center",
        nc.pos,
        drop_via
    );
    assert!(
        !nc.blockers.is_empty(),
        "expected local blockers near dropped via, got {:?}",
        nc.blockers
    );
}

#[test]
fn narrow_neck_single_terminal_eroded_split_finds_pinch_not_terminal() {
    let mut footprints = BTreeMap::new();
    footprints.insert("THT".into(), single_pad_fp(0.8, PadKind::Tht, vec!["*.Cu"]));

    let mut vias = Vec::new();
    for &y in &[0.5, 1.4, 2.3, 3.2, 4.21, 5.79, 6.8, 7.7, 8.6, 9.5] {
        vias.push(Via {
            net: "SIG_PINCH".into(),
            pos: Pt::new(mm(15.0), mm(y)),
            diameter: mm(0.60),
            drill: mm(0.20),
            layers: ("F.Cu".into(), "B.Cu".into()),
            locked: false,
            tented: true,
        });
    }

    let spec = BoardSpec {
        name: "single_term_eroded_split".into(),
        outline: Vec::new(),
        size_nm: Some([mm(30.0), mm(10.0)]),
        cutouts: Vec::new(),
        layers: vec![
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
        ],
        footprints,
        placements: vec![pad_place("J_LEFT", "THT", 3.0, 5.0, "GND")],
        keepouts: Vec::new(),
        pours: vec![PourSpec {
            name: "GND_IN1".into(),
            net: "GND".into(),
            layer: "In1.Cu".into(),
            outline: rect_pts(0.5, 0.5, 29.5, 9.5),
            priority: 0,
            clearance_nm: Some(mm(0.20)),
            min_width_nm: mm(0.15),
            min_neck_nm: Some(mm(0.65)),
            thermal_relief: false,
            thermal_gap_nm: mm(0.20),
            thermal_spoke_nm: mm(0.25),
            remove_islands: true,
        }],
        tracks: Vec::new(),
        vias,
        net_classes: Default::default(),
        nets: Default::default(),
        rules: DesignRules {
            clearance_nm: mm(0.20),
            hole_clearance_nm: Some(mm(0.20)),
            ..Default::default()
        },
        constraints: Default::default(),
        graphics: Vec::new(),
        stackup: Default::default(),
        ..Default::default()
    };

    let mut ir = BoardIr::from_spec(&spec).unwrap();
    let rep = fill_zones(&mut ir);
    let neck_chokes: Vec<_> = rep
        .chokes
        .iter()
        .filter(|c| c.kind == ChokeKind::NarrowNeck)
        .collect();
    assert_eq!(neck_chokes.len(), 1, "{:?}", rep.chokes);
    let nc = neck_chokes[0];
    let pinch = Pt::new(mm(15.0), mm(5.0));
    assert!(
        nc.pos.dist(pinch) < mm(1.0) as f64,
        "choke_pos {:?} should land at eroded pinch {:?}, not near J_LEFT",
        nc.pos,
        pinch
    );
    let blocker_ys: Vec<i64> = nc
        .blockers
        .iter()
        .filter(|b| b.kind == BlockerKind::Via && b.net == "SIG_PINCH")
        .map(|b| b.pos.y)
        .collect();
    assert!(
        blocker_ys.contains(&mm(4.21)) && blocker_ys.contains(&mm(5.79)),
        "expected pinching vias at y=4.21 and y=5.79 in {:?}",
        nc.blockers
    );
}
