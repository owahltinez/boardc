use std::collections::BTreeMap;
use std::fs;
use std::path::PathBuf;

use boardc::drc::{Severity, ViolationKind, check_board_drc};
use boardc::fab::{FabOptions, export_fab};
use boardc::ir::{BoardIr, BoardSpec, Pt, mm};
use boardc::pipeline::{BuildOptions, compile_board};
use boardc::place::{PlaceOptions, legalize_placement};
use boardc::spec::validate_board_ir_pins;
use boardc::verify::verify_fab_outputs;

fn fresh_tmp_dir(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("boardc_floorplan_{name}_{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

#[test]
fn unplaced_netlist_floorplans_deterministically_with_obstacles_and_drc() {
    let toml_src = r#"
name = "unplaced_constraints"
size_nm = [42000000, 32000000]
cutouts = [
  [{ x = 32000000, y = 22000000 }, { x = 38000000, y = 22000000 }, { x = 38000000, y = 28000000 }, { x = 32000000, y = 28000000 }]
]

[[layers]]
name = "F.Cu"
kind = "signal"
side = "top"

[[layers]]
name = "B.Cu"
kind = "signal"
side = "bottom"

[rules]
clearance_nm = 150000
track_width_nm = 200000
edge_clearance_nm = 500000
courtyard_clearance_nm = 250000
via_dia_nm = 450000
via_drill_nm = 200000

[footprints.U_BGA]
kind = "bga"
rows = 3
cols = 3
pitch_nm = 1000000
ball_dia_nm = 400000
height_nm = 1200000

[footprints.R_0603]
kind = "chip2_pin"
package = "0603"
height_nm = 600000

[footprints.C_0402]
kind = "chip2_pin"
package = "0402"
height_nm = 500000

[footprints.TALL_IC]
kind = "soic"
pins = 8
pitch_nm = 1270000
body_width_nm = 3900000
lead_span_nm = 6000000
height_nm = 4000000

[[keepouts]]
kind = "placement"
layers = ["F.Cu"]
poly = [{ x = 2000000, y = 2000000 }, { x = 8000000, y = 2000000 }, { x = 8000000, y = 8000000 }, { x = 2000000, y = 8000000 }]

[[keepouts]]
kind = "height"
layers = ["F.Cu"]
max_height_nm = 2000000
poly = [{ x = 2000000, y = 18000000 }, { x = 14000000, y = 18000000 }, { x = 14000000, y = 28000000 }, { x = 2000000, y = 28000000 }]

[[placements]]
refdes = "U1"
footprint = "U_BGA"
side = "top"

[[placements]]
refdes = "U2"
footprint = "TALL_IC"
side = "top"

[[placements]]
refdes = "U3"
footprint = "TALL_IC"
side = "bottom"

[[placements]]
refdes = "C1"
footprint = "C_0402"
side = "top"

[[placements]]
refdes = "R1"
footprint = "R_0603"
side = "top"

[[placements]]
refdes = "R2"
footprint = "R_0603"
side = "bottom"

[nets]
VCC = ["U1.A1", "C1.1", "U2.1"]
GND = ["U1.B2", "C1.2", "U2.4", "U3.4"]
SIG1 = ["U1.A3", "R1.1"]
SIG2 = ["R1.2", "U2.2"]
SIG3 = ["U2.3", "R2.1", "U3.1"]

[[constraints.cap_proximity]]
cap_refdes = "C1"
ic_refdes = "U1"
net = "VCC"
max_dist_nm = 5000000

[[constraints.bga_shadows]]
bga_refdes = "U1"
min_clearance_nm = 400000
allow_passives = true
"#;

    let spec: BoardSpec = toml::from_str(toml_src).unwrap();
    assert!(spec.placements.iter().all(|p| p.unplaced));

    let mut b1 = BoardIr::from_spec(&spec).unwrap();
    let mut b2 = b1.clone();
    let cfg = PlaceOptions::default();

    let rep1 = legalize_placement(&mut b1, &cfg).unwrap();
    let rep2 = legalize_placement(&mut b2, &cfg).unwrap();

    assert!(rep1.ok, "place failed: {:?}", rep1.unresolvable);
    assert_eq!(rep1.floorplanned_count, spec.placements.len());
    assert!(b1.placements.iter().all(|p| !p.unplaced));
    let init_hpwl = rep1.initial_hpwl_nm.unwrap();
    let final_hpwl = rep1.final_hpwl_nm.unwrap();
    assert!(
        final_hpwl < init_hpwl,
        "expected floorplanner to reduce HPWL: init={init_hpwl} final={final_hpwl}"
    );
    assert!(rep1.cap_proximity.iter().all(|c| c.satisfied));

    // Determinism across identical seeds.
    assert_eq!(b1.placements, b2.placements);
    assert_eq!(rep1.final_hpwl_nm, rep2.final_hpwl_nm);

    let drc = check_board_drc(&b1);
    let layout_errs: Vec<_> = drc
        .violations
        .iter()
        .filter(|v| {
            v.severity == Severity::Error
                && matches!(
                    v.kind,
                    ViolationKind::CourtyardOverlap
                        | ViolationKind::ComponentToEdge
                        | ViolationKind::EdgeClearance
                        | ViolationKind::Keepout
                        | ViolationKind::HeightClearance
                        | ViolationKind::BgaShadow
                        | ViolationKind::CapProximity
                )
        })
        .collect();
    assert!(layout_errs.is_empty(), "layout DRC errors: {layout_errs:?}");
}

#[test]
fn fixed_connectors_order_chain_and_floorplan_flag_rescues_scrambled_board() {
    let toml_src = r#"
name = "chain_order"
size_nm = [50000000, 20000000]

[[layers]]
name = "F.Cu"
kind = "signal"
side = "top"

[[layers]]
name = "B.Cu"
kind = "signal"
side = "bottom"

[rules]
clearance_nm = 150000
track_width_nm = 200000
edge_clearance_nm = 500000
courtyard_clearance_nm = 300000
via_dia_nm = 450000
via_drill_nm = 200000

[footprints.CONN]
kind = "pin_header"
pins = 2
pitch_nm = 2540000

[footprints.RES]
kind = "chip2_pin"
package = "0603"

[footprints.MCU]
kind = "soic"
pins = 8
pitch_nm = 1270000
body_width_nm = 3900000
lead_span_nm = 6000000

[[placements]]
refdes = "J1"
footprint = "CONN"
pos = { x = 4000000, y = 10000000 }
locked = true

[[placements]]
refdes = "J2"
footprint = "CONN"
pos = { x = 46000000, y = 10000000 }
locked = true

[[placements]]
refdes = "R1"
footprint = "RES"

[[placements]]
refdes = "U1"
footprint = "MCU"

[[placements]]
refdes = "R2"
footprint = "RES"

[nets]
N1 = ["J1.1", "R1.1"]
N2 = ["R1.2", "U1.1"]
N3 = ["U1.5", "R2.1"]
N4 = ["R2.2", "J2.1"]
"#;

    let spec: BoardSpec = toml::from_str(toml_src).unwrap();
    let mut board = BoardIr::from_spec(&spec).unwrap();
    let rep = legalize_placement(&mut board, &PlaceOptions::default()).unwrap();
    assert!(rep.ok, "chain place failed: {:?}", rep.unresolvable);
    assert_eq!(rep.floorplanned_count, 3);
    assert_eq!(rep.moved_parts.len(), 3);

    let pos_of = |b: &BoardIr, rd: &str| b.placements.iter().find(|p| p.refdes == rd).unwrap().pos;
    let r1 = pos_of(&board, "R1");
    let u1 = pos_of(&board, "U1");
    let r2 = pos_of(&board, "R2");
    assert!(
        r1.x < u1.x && u1.x < r2.x,
        "expected left-to-right connectivity order R1({}) < U1({}) < R2({})",
        r1.x,
        u1.x,
        r2.x
    );

    // Scramble unlocked parts into opposite corners and re-floorplan with floorplan = true.
    let mut scrambled = board.clone();
    for pl in &mut scrambled.placements {
        match pl.refdes.as_str() {
            "R1" => pl.pos = Pt::new(mm(42.0), mm(17.0)),
            "U1" => pl.pos = Pt::new(mm(10.0), mm(3.0)),
            "R2" => pl.pos = Pt::new(mm(8.0), mm(17.0)),
            _ => {}
        }
    }
    let fp_rep = legalize_placement(
        &mut scrambled,
        &PlaceOptions {
            floorplan: true,
            ..Default::default()
        },
    )
    .unwrap();
    assert!(fp_rep.ok);
    assert_eq!(fp_rep.floorplanned_count, 3);
    assert!(
        fp_rep.final_hpwl_nm.unwrap() < fp_rep.initial_hpwl_nm.unwrap() / 2,
        "expected --floorplan to sharply cut scrambled HPWL: {:?}",
        fp_rep
    );
}

#[test]
fn unplaced_netlist_end_to_end_compile_and_verify() {
    let dir = fresh_tmp_dir("e2e");
    let toml_src = r#"
name = "unplaced_e2e"
size_nm = [36000000, 24000000]

[[layers]]
name = "F.Cu"
kind = "signal"
side = "top"

[[layers]]
name = "B.Cu"
kind = "signal"
side = "bottom"

[rules]
clearance_nm = 150000
track_width_nm = 200000
edge_clearance_nm = 500000
courtyard_clearance_nm = 300000
via_dia_nm = 450000
via_drill_nm = 200000

[footprints.HDR]
kind = "pin_header"
pins = 2
pitch_nm = 2540000

[footprints.RES]
kind = "chip2_pin"
package = "0603"

[[placements]]
refdes = "J1"
footprint = "HDR"
pos = { x = 5000000, y = 12000000 }
locked = true

[[placements]]
refdes = "J2"
footprint = "HDR"
pos = { x = 31000000, y = 12000000 }
locked = true

[[placements]]
refdes = "R1"
footprint = "RES"

[[placements]]
refdes = "R2"
footprint = "RES"

[nets]
SIG_A = ["J1.1", "R1.1"]
SIG_B = ["R1.2", "R2.1"]
SIG_C = ["R2.2", "J2.1"]
GND = ["J1.2", "J2.2"]
"#;
    let spec: BoardSpec = toml::from_str(toml_src).unwrap();
    let board = BoardIr::from_spec(&spec).unwrap();
    let report = compile_board(
        board,
        &BuildOptions {
            out_dir: Some(dir.clone()),
            cache_dir: dir.join(".cache"),
            use_cache: false,
            emit_outputs: true,
            ..Default::default()
        },
    )
    .unwrap();
    assert!(report.ok, "build failed: drc={:?}", report.drc.violations);
    assert_eq!(report.drc.error_count, 0);
    let fab_dir = dir.join("fab_check");
    let _manifest = export_fab(&report.board, &fab_dir, &FabOptions::default()).unwrap();
    let vr = verify_fab_outputs(&report.board, &fab_dir).unwrap();
    assert!(vr.passed, "verify failed: {vr:?}");
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn locked_and_unplaced_placement_rejected() {
    let toml_src = r#"
name = "bad_locked_unplaced"
size_nm = [20000000, 20000000]

[footprints.RES]
kind = "chip2_pin"
package = "0603"

[[placements]]
refdes = "R1"
footprint = "RES"
locked = true
unplaced = true
"#;
    let spec: BoardSpec = toml::from_str(toml_src).unwrap();
    let err = BoardIr::from_spec(&spec).unwrap_err();
    assert!(
        err.contains("cannot be both locked and unplaced"),
        "got: {err}"
    );

    let mut ir = BoardIr::from_spec(&BoardSpec {
        name: "bad_ir".into(),
        size_nm: Some([mm(20.0), mm(20.0)]),
        footprints: BTreeMap::new(),
        ..Default::default()
    })
    .unwrap();
    ir.placements.push(boardc::ir::Placement {
        refdes: "R1".into(),
        footprint: "RES".into(),
        locked: true,
        unplaced: true,
        ..Default::default()
    });
    let err_ir = validate_board_ir_pins(&ir, std::path::Path::new("bad.json")).unwrap_err();
    assert!(
        err_ir.contains("cannot be both locked and unplaced"),
        "got: {err_ir}"
    );
}

#[test]
fn l_shaped_outline_floorplans_strictly_inside_and_passes_drc() {
    let toml_src = r#"
name = "l_shape"
outline = [
  { x = 0, y = 0 },
  { x = 40000000, y = 0 },
  { x = 40000000, y = 12000000 },
  { x = 12000000, y = 12000000 },
  { x = 12000000, y = 40000000 },
  { x = 0, y = 40000000 },
]

[[layers]]
name = "F.Cu"
kind = "signal"
side = "top"

[[layers]]
name = "B.Cu"
kind = "signal"
side = "bottom"

[rules]
clearance_nm = 150000
track_width_nm = 200000
edge_clearance_nm = 500000
courtyard_clearance_nm = 300000
via_dia_nm = 450000
via_drill_nm = 200000

[footprints.RES]
kind = "chip2_pin"
package = "0603"

[[placements]]
refdes = "R1"
footprint = "RES"
pos = { x = 35000000, y = 35000000 }

[[placements]]
refdes = "R2"
footprint = "RES"

[[placements]]
refdes = "R3"
footprint = "RES"

[nets]
N1 = ["R1.1", "R2.1"]
N2 = ["R2.2", "R3.1"]
"#;
    let spec: BoardSpec = toml::from_str(toml_src).unwrap();
    let mut board = BoardIr::from_spec(&spec).unwrap();
    let rep = legalize_placement(
        &mut board,
        &PlaceOptions {
            floorplan: true,
            ..Default::default()
        },
    )
    .unwrap();
    assert!(rep.ok, "L-shape floorplan failed: {:?}", rep.unresolvable);
    assert!(board.placements.iter().all(|p| !p.unplaced));
    let drc = check_board_drc(&board);
    let edge_errs: Vec<_> = drc
        .violations
        .iter()
        .filter(|v| {
            v.severity == Severity::Error
                && matches!(
                    v.kind,
                    ViolationKind::ComponentToEdge
                        | ViolationKind::EdgeClearance
                        | ViolationKind::CourtyardOverlap
                )
        })
        .collect();
    assert!(
        edge_errs.is_empty(),
        "L-shape edge/courtyard DRC errors: {edge_errs:?}"
    );
}

#[test]
fn asymmetric_fp_bottom_keepout_movable_bga_and_unresolvable_restore() {
    use boardc::ir::{Keepout, KeepoutKind, PadDef, PadKind, PadShape, Side};
    use boardc::spec::FootprintSpec;

    let mut footprints = BTreeMap::new();
    footprints.insert(
        "ASYM".into(),
        FootprintSpec::Custom {
            pads: vec![
                PadDef {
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
                    layers: vec!["F.Cu".into(), "F.Mask".into(), "F.Paste".into()],
                    mask_margin_nm: None,
                    paste_margin_nm: None,
                },
                PadDef {
                    name: "2".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect {
                        width: mm(1.0),
                        height: mm(1.0),
                    },
                    pos: Pt::new(mm(8.0), 0),
                    rot_deg: 0.0,
                    drill_nm: None,
                    drill_size_nm: None,
                    layers: vec!["F.Cu".into(), "F.Mask".into(), "F.Paste".into()],
                    mask_margin_nm: None,
                    paste_margin_nm: None,
                },
            ],
            courtyard: vec![
                Pt::new(-mm(1.0), -mm(1.0)),
                Pt::new(mm(9.0), -mm(1.0)),
                Pt::new(mm(9.0), mm(1.0)),
                Pt::new(-mm(1.0), mm(1.0)),
            ],
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    footprints.insert(
        "BOT_KO_CARRIER".into(),
        FootprintSpec::Custom {
            pads: vec![PadDef {
                name: "1".into(),
                kind: PadKind::Smd,
                shape: PadShape::Circle { diameter: mm(0.8) },
                pos: Pt::new(0, 0),
                rot_deg: 0.0,
                drill_nm: None,
                drill_size_nm: None,
                layers: vec!["F.Cu".into()],
                mask_margin_nm: None,
                paste_margin_nm: None,
            }],
            courtyard: vec![
                Pt::new(-mm(1.0), -mm(1.0)),
                Pt::new(mm(1.0), -mm(1.0)),
                Pt::new(mm(1.0), mm(1.0)),
                Pt::new(-mm(1.0), mm(1.0)),
            ],
            graphics: Vec::new(),
            keepouts: vec![Keepout {
                kind: KeepoutKind::Placement,
                layers: vec!["F.Cu".into()],
                poly: vec![
                    Pt::new(-mm(4.0), -mm(4.0)),
                    Pt::new(mm(4.0), -mm(4.0)),
                    Pt::new(mm(4.0), mm(4.0)),
                    Pt::new(-mm(4.0), mm(4.0)),
                ],
                max_height_nm: None,
            }],
            models: Vec::new(),
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    footprints.insert(
        "U_BGA".into(),
        FootprintSpec::Bga {
            rows: 3,
            cols: 3,
            pitch_nm: mm(1.0),
            ball_dia_nm: Some(mm(0.4)),
            pad_dia_nm: None,
            mask_margin_nm: None,
            paste_margin_nm: None,
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
        },
    );
    footprints.insert(
        "TINY".into(),
        FootprintSpec::Chip2Pin {
            package: "0603".into(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
        },
    );

    let mut spec = BoardSpec {
        name: "asym_and_bga".into(),
        size_nm: Some([mm(30.0), mm(20.0)]),
        footprints,
        placements: vec![
            boardc::ir::Placement {
                refdes: "U_KO".into(),
                footprint: "BOT_KO_CARRIER".into(),
                pos: Pt::new(mm(10.0), mm(10.0)),
                side: Side::Bottom,
                locked: true,
                ..Default::default()
            },
            boardc::ir::Placement {
                refdes: "U_ASYM".into(),
                footprint: "ASYM".into(),
                side: Side::Top,
                ..Default::default()
            },
            boardc::ir::Placement {
                refdes: "U_BGA".into(),
                footprint: "U_BGA".into(),
                side: Side::Top,
                ..Default::default()
            },
            boardc::ir::Placement {
                refdes: "U_BOT".into(),
                footprint: "TINY".into(),
                pos: Pt::new(mm(24.0), mm(10.0)),
                side: Side::Bottom,
                locked: true,
                ..Default::default()
            },
        ],
        ..Default::default()
    };
    spec.rules.edge_clearance_nm = mm(0.5);
    spec.rules.courtyard_clearance_nm = mm(0.25);
    spec.constraints.bga_shadows = vec![boardc::ir::BgaShadowRule {
        bga_refdes: "U_BGA".into(),
        min_clearance_nm: mm(0.5),
        allow_passives: false,
    }];
    let mut board = BoardIr::from_spec(&spec).unwrap();
    let rep = legalize_placement(&mut board, &PlaceOptions::default()).unwrap();
    assert!(rep.ok, "unexpected failure: {:?}", rep.unresolvable);
    let drc = check_board_drc(&board);
    let layout_errs: Vec<_> = drc
        .violations
        .iter()
        .filter(|v| {
            v.severity == Severity::Error
                && matches!(
                    v.kind,
                    ViolationKind::ComponentToEdge
                        | ViolationKind::Keepout
                        | ViolationKind::BgaShadow
                )
        })
        .collect();
    assert!(layout_errs.is_empty(), "layout DRC errors: {layout_errs:?}");

    // Unresolvable part restores original (pos, rot_deg, unplaced).
    let mut tiny_board = BoardIr::from_spec(&BoardSpec {
        name: "unres_restore".into(),
        size_nm: Some([mm(6.0), mm(6.0)]),
        footprints: BTreeMap::from([(
            "BIG".into(),
            FootprintSpec::Custom {
                pads: Vec::new(),
                courtyard: vec![
                    Pt::new(-mm(5.0), -mm(5.0)),
                    Pt::new(mm(5.0), -mm(5.0)),
                    Pt::new(mm(5.0), mm(5.0)),
                    Pt::new(-mm(5.0), mm(5.0)),
                ],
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
        placements: vec![boardc::ir::Placement {
            refdes: "U_BIG".into(),
            footprint: "BIG".into(),
            pos: Pt::new(mm(1.0), mm(1.0)),
            rot_deg: 45.0,
            unplaced: true,
            ..Default::default()
        }],
        ..Default::default()
    })
    .unwrap();
    let unres_rep = legalize_placement(
        &mut tiny_board,
        &PlaceOptions {
            max_search_radius_nm: mm(1.0),
            ..Default::default()
        },
    )
    .unwrap();
    assert!(!unres_rep.ok);
    assert_eq!(tiny_board.placements[0].pos, Pt::new(mm(1.0), mm(1.0)));
    assert!((tiny_board.placements[0].rot_deg - 45.0).abs() < 1e-6);
    assert!(tiny_board.placements[0].unplaced);
}
