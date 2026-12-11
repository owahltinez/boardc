use std::collections::BTreeMap;
use std::fs;
use std::path::PathBuf;
use std::process::Command;

use boardc::drc::{ViolationKind, check_board_drc};
use boardc::fab::{FabOptions, export_fab};
use boardc::impedance::{
    ImpedanceResult, RefPlaneSource, TransmissionTopology, effective_rule_refs,
    resolve_layer_geometry, solve_differential, solve_single_ended, solve_width_for_target,
};
use boardc::ir::{
    BoardIr, BoardSpec, DEFAULT_DIELECTRIC_ER, DEFAULT_DIELECTRIC_LOSS_TANGENT, DiffPairRule,
    ImpedanceRule, Keepout, KeepoutKind, LayerDef, LayerKind, NetClass, NetDef, PadDef, PadKind,
    PadShape, Placement, PourSpec, Pt, Side, Stackup, SubcircuitInstance, SubcircuitSpec, Track,
    Via, load_board_json, mm, save_board_json, um,
};
use boardc::kicad_export::render_kicad_pcb;
use boardc::kicad_io::parse_kicad_pcb;
use boardc::pipeline::{BuildOptions, compile_board};
use boardc::spec::FootprintSpec;
use boardc::verify::verify_fab_outputs;
use boardc::zones::fill_zones;

fn temp_dir(tag: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("boardc_imp_{tag}_{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

fn layer(name: &str, kind: LayerKind, side: Option<Side>, thickness_nm: Option<i64>) -> LayerDef {
    LayerDef {
        name: name.into(),
        kind,
        side,
        thickness_nm,
    }
}

fn four_layer_jlc_spec(name: &str) -> BoardSpec {
    BoardSpec {
        name: name.into(),
        size_nm: Some([mm(40.0), mm(30.0)]),
        layers: vec![
            layer("F.Cu", LayerKind::Signal, Some(Side::Top), Some(35_000)),
            layer("In1.Cu", LayerKind::Plane, None, Some(17_500)),
            layer("In2.Cu", LayerKind::Plane, None, Some(17_500)),
            layer("B.Cu", LayerKind::Signal, Some(Side::Bottom), Some(35_000)),
        ],
        stackup: Stackup {
            thickness_nm: 1_600_000,
            dielectric_nm: vec![210_400, 1_065_000, 210_400],
            dielectric_er: vec![4.6],
            dielectric_loss_tangent: vec![0.02],
            ..Default::default()
        },
        ..Default::default()
    }
}

fn rect_outline(x0: i64, y0: i64, x1: i64, y1: i64) -> Vec<Pt> {
    vec![
        Pt::new(x0, y0),
        Pt::new(x1, y0),
        Pt::new(x1, y1),
        Pt::new(x0, y1),
    ]
}

#[test]
fn stackup_dielectric_and_impedance_rule_validation() {
    let base = four_layer_jlc_spec("val");
    assert!(BoardIr::from_spec(&base).is_ok());

    let mut per_gap = base.clone();
    per_gap.stackup.dielectric_er = vec![4.2, 4.6, 4.2];
    per_gap.stackup.dielectric_loss_tangent = vec![0.015, 0.02, 0.015];
    let ir = BoardIr::from_spec(&per_gap).unwrap();
    let (ers, tds) = ir.resolved_dielectric_props();
    assert_eq!(ers, vec![4.2, 4.6, 4.2]);
    assert_eq!(tds, vec![0.015, 0.02, 0.015]);

    for bad_er in [
        vec![0.99],
        vec![f64::NAN],
        vec![f64::INFINITY],
        vec![4.5, 4.5],
    ] {
        let mut s = base.clone();
        s.stackup.dielectric_er = bad_er;
        assert!(BoardIr::from_spec(&s).is_err());
    }
    for bad_td in [vec![-0.001], vec![f64::NAN], vec![0.02, 0.02]] {
        let mut s = base.clone();
        s.stackup.dielectric_loss_tangent = bad_td;
        assert!(BoardIr::from_spec(&s).is_err());
    }

    // BoardIr JSON validation catches tampered stackup and impedance rules.
    let dir = temp_dir("ir_val");
    let json_path = dir.join("bad.board.json");
    let mut bad_ir = ir.clone();
    bad_ir.stackup.dielectric_er = vec![0.5];
    save_board_json(&bad_ir, &json_path).unwrap();
    assert!(load_board_json(&json_path).is_err());

    let mut bad_imp = base.clone();
    bad_imp.constraints.impedance.push(ImpedanceRule {
        name: "R1".into(),
        nets: vec![],
        net_class: None,
        target_ohm: 50.0,
        tolerance_pct: 10.0,
        layers: vec![],
        ref_layers: vec![],
        check_ref_plane: false,
    });
    assert!(BoardIr::from_spec(&bad_imp).is_err());

    bad_imp.constraints.impedance[0].nets = vec!["CLK".into()];
    bad_imp.constraints.impedance[0].target_ohm = 0.0;
    assert!(BoardIr::from_spec(&bad_imp).is_err());

    bad_imp.constraints.impedance[0].target_ohm = 50.0;
    bad_imp.constraints.impedance[0].tolerance_pct = 100.0;
    assert!(BoardIr::from_spec(&bad_imp).is_err());

    let mut bad_dp = base.clone();
    bad_dp.constraints.diff_pairs.push(DiffPairRule {
        name: "DP".into(),
        pos_net: "P".into(),
        neg_net: "N".into(),
        target_zdiff_ohm: Some(-90.0),
        ..Default::default()
    });
    assert!(BoardIr::from_spec(&bad_dp).is_err());
}

#[test]
fn gbrjob_emits_and_verifies_dielectric_props() {
    let mut spec = four_layer_jlc_spec("gbr");
    spec.stackup.dielectric_er = vec![3.8, 4.4, 3.8];
    spec.stackup.dielectric_loss_tangent = vec![0.012, 0.018, 0.012];
    let board = BoardIr::from_spec(&spec).unwrap();
    let dir = temp_dir("gbrjob");
    let manifest = export_fab(&board, &dir, &FabOptions::default()).unwrap();
    let job_text = fs::read_to_string(&manifest.gbrjob).unwrap();
    assert!(job_text.contains("\"DielectricConstant\": 3.8"));
    assert!(job_text.contains("\"LossTangent\": 0.012"));
    let vrep = verify_fab_outputs(&board, &dir).unwrap();
    assert!(vrep.passed);

    // Tampering DielectricConstant must fail verify_fab_outputs.
    let tampered = job_text.replace("\"DielectricConstant\": 3.8", "\"DielectricConstant\": 5.5");
    fs::write(&manifest.gbrjob, tampered).unwrap();
    assert!(verify_fab_outputs(&board, &dir).is_err());
}

#[test]
fn kicad_pcb_dielectric_roundtrip_and_multiply_addsublayer() {
    let mut spec = four_layer_jlc_spec("kic");
    spec.stackup.dielectric_er = vec![3.66, 4.4, 3.66];
    spec.stackup.dielectric_loss_tangent = vec![0.004, 0.018, 0.004];
    let board = BoardIr::from_spec(&spec).unwrap();
    let rendered = render_kicad_pcb(&board);
    assert!(rendered.contains("(epsilon_r 3.66) (loss_tangent 0.004)"));
    let reimported = parse_kicad_pcb(&rendered, None).unwrap();
    assert_eq!(reimported.stackup, board.stackup);

    // Multi-ply addsublayer series-effective permittivity & loss tangent.
    let pcb = r#"(kicad_pcb (version 20240108) (generator "test")
        (general (thickness 1.6))
        (layers (0 "F.Cu" signal) (2 "B.Cu" signal))
        (setup (stackup
            (layer "F.Cu" (type "copper") (thickness 0.035))
            (layer "dielectric 1" (type "core") (thickness 0.2) (epsilon_r 4.0) (loss_tangent 0.01)
                addsublayer (thickness 0.4) (epsilon_r 5.0) (loss_tangent 0.02))
            (layer "B.Cu" (type "copper") (thickness 0.035))
        ))
        (gr_rect (start 0 0) (end 20 20) (layer "Edge.Cuts") (stroke (width 0.1)))
    )"#;
    let parsed = parse_kicad_pcb(pcb, None).unwrap();
    assert_eq!(parsed.stackup.dielectric_nm, vec![600_000]);
    let exp_er = 0.6 / (0.2 / 4.0 + 0.4 / 5.0);
    let exp_td = (0.2 * 0.01 / 4.0 + 0.4 * 0.02 / 5.0) / (0.2 / 4.0 + 0.4 / 5.0);
    assert!((parsed.stackup.dielectric_er[0] - exp_er).abs() < 1e-6);
    assert!((parsed.stackup.dielectric_loss_tangent[0] - exp_td).abs() < 1e-6);

    // Default FR4 values canonicalize back to empty vectors.
    let def_board = BoardIr::from_spec(&BoardSpec {
        name: "def".into(),
        size_nm: Some([mm(20.0), mm(20.0)]),
        ..Default::default()
    })
    .unwrap();
    let def_pcb = render_kicad_pcb(&def_board);
    let def_re = parse_kicad_pcb(&def_pcb, None).unwrap();
    assert!(def_re.stackup.dielectric_er.is_empty());
    assert!(def_re.stackup.dielectric_loss_tangent.is_empty());
    assert_eq!(
        def_re.resolved_dielectric_props(),
        (
            vec![DEFAULT_DIELECTRIC_ER],
            vec![DEFAULT_DIELECTRIC_LOSS_TANGENT]
        )
    );
}

#[test]
fn analytical_solver_topologies_reference_resolution_and_width_synthesis() {
    // 2-layer 1.6mm 50 ohm microstrip (~2.9mm)
    let two_l = BoardIr::from_spec(&BoardSpec {
        name: "two".into(),
        size_nm: Some([mm(30.0), mm(30.0)]),
        layers: vec![
            layer("F.Cu", LayerKind::Signal, Some(Side::Top), None),
            layer("B.Cu", LayerKind::Plane, Some(Side::Bottom), None),
        ],
        ..Default::default()
    })
    .unwrap();
    let r2 = solve_single_ended(&two_l, "F.Cu", mm(2.9), &[], false).unwrap();
    assert_eq!(r2.topology, TransmissionTopology::Microstrip);
    assert_eq!(r2.ref_source, RefPlaneSource::Plane);
    assert!((r2.z0_ohm - 49.0).abs() < 2.0, "2L z0={}", r2.z0_ohm);

    // 6-layer board testing Stripline, OffsetStripline, EmbeddedMicrostrip
    let six_l = BoardIr::from_spec(&BoardSpec {
        name: "six".into(),
        size_nm: Some([mm(30.0), mm(30.0)]),
        layers: vec![
            layer("F.Cu", LayerKind::Signal, Some(Side::Top), Some(35_000)),
            layer("In1.Cu", LayerKind::Plane, None, Some(17_500)),
            layer("In2.Cu", LayerKind::Signal, None, Some(17_500)),
            layer("In3.Cu", LayerKind::Plane, None, Some(17_500)),
            layer("In4.Cu", LayerKind::Signal, None, Some(17_500)),
            layer("B.Cu", LayerKind::Signal, Some(Side::Bottom), Some(35_000)),
        ],
        stackup: Stackup {
            thickness_nm: 1_600_000,
            dielectric_nm: vec![150_000, 200_000, 400_000, 200_000, 150_000],
            ..Default::default()
        },
        ..Default::default()
    })
    .unwrap();
    let sl_off = solve_single_ended(&six_l, "In2.Cu", um(150.0), &[], false).unwrap();
    assert_eq!(sl_off.topology, TransmissionTopology::OffsetStripline);
    assert_eq!(sl_off.ref_layers, vec!["In1.Cu", "In3.Cu"]);
    let emb = solve_single_ended(&six_l, "In4.Cu", um(250.0), &[], false).unwrap();
    assert_eq!(emb.topology, TransmissionTopology::EmbeddedMicrostrip);
    let surf = solve_single_ended(&six_l, "F.Cu", um(250.0), &[], false).unwrap();
    assert!(emb.er_eff > surf.er_eff && emb.er_eff < DEFAULT_DIELECTRIC_ER);

    // Reference fallback hierarchy: Pour when no Plane exists, Adjacent when allowed.
    let mut pour_spec = BoardSpec {
        name: "pour_ref".into(),
        size_nm: Some([mm(20.0), mm(20.0)]),
        pours: vec![PourSpec {
            name: "GND_B".into(),
            net: "GND".into(),
            layer: "B.Cu".into(),
            outline: rect_outline(0, 0, mm(20.0), mm(20.0)),
            ..Default::default()
        }],
        ..Default::default()
    };
    let pour_ir = BoardIr::from_spec(&pour_spec).unwrap();
    assert_eq!(
        resolve_layer_geometry(&pour_ir, "F.Cu", &[], false)
            .unwrap()
            .ref_source,
        RefPlaneSource::Pour
    );
    pour_spec.pours.clear();
    let no_plane = BoardIr::from_spec(&pour_spec).unwrap();
    assert!(resolve_layer_geometry(&no_plane, "F.Cu", &[], false).is_err());
    assert_eq!(
        resolve_layer_geometry(&no_plane, "F.Cu", &[], true)
            .unwrap()
            .ref_source,
        RefPlaneSource::Adjacent
    );

    // Out-of-range target impedance errors cleanly.
    assert!(solve_width_for_target(&two_l, "F.Cu", 1000.0, None, &[], false).is_err());
    let w90 = solve_width_for_target(
        &BoardIr::from_spec(&four_layer_jlc_spec("jlc")).unwrap(),
        "F.Cu",
        90.0,
        Some(um(150.0)),
        &[],
        false,
    )
    .unwrap();
    let chk90 = solve_differential(
        &BoardIr::from_spec(&four_layer_jlc_spec("jlc")).unwrap(),
        "F.Cu",
        w90,
        um(150.0),
        &[],
        false,
    )
    .unwrap();
    assert!((chk90.zdiff_ohm.unwrap() - 90.0).abs() < 0.25);
}

#[test]
fn cli_impedance_subcommand_json_and_errors() {
    let mut spec = four_layer_jlc_spec("cli");
    spec.net_classes.insert(
        "RF50".into(),
        NetClass {
            name: "RF50".into(),
            track_width_nm: um(350.0),
            clearance_nm: um(150.0),
            via_dia_nm: um(450.0),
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
    spec.nets.insert(
        "RF_IN".into(),
        NetDef {
            name: "RF_IN".into(),
            class: "RF50".into(),
            ..Default::default()
        },
    );
    spec.constraints.diff_pairs.push(DiffPairRule {
        name: "USB".into(),
        pos_net: "USB_P".into(),
        neg_net: "USB_N".into(),
        width_nm: Some(um(250.0)),
        gap_nm: Some(um(200.0)),
        target_zdiff_ohm: Some(100.0),
        ..Default::default()
    });
    let dir = temp_dir("cli");
    let spec_path = dir.join("board.json");
    fs::write(&spec_path, serde_json::to_string_pretty(&spec).unwrap()).unwrap();

    let bin = env!("CARGO_BIN_EXE_boardc");
    let out = Command::new(bin)
        .args([
            "impedance",
            spec_path.to_str().unwrap(),
            "--net",
            "RF_IN",
            "--target-ohm",
            "50",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let parsed: Vec<ImpedanceResult> = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(parsed.len(), 2); // F.Cu and B.Cu (non-Plane)
    assert!((parsed[0].z0_ohm - 50.7).abs() < 1.5);
    assert!(parsed[0].solved_width_nm.is_some());

    let dp_out = Command::new(bin)
        .args([
            "impedance",
            spec_path.to_str().unwrap(),
            "--diff-pair",
            "USB",
            "--layer",
            "F.Cu",
            "--ref-layer",
            "In1.Cu",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        dp_out.status.success(),
        "{}",
        String::from_utf8_lossy(&dp_out.stderr)
    );
    let dp_res: Vec<ImpedanceResult> = serde_json::from_slice(&dp_out.stdout).unwrap();
    assert_eq!(dp_res.len(), 1);
    assert!(dp_res[0].zdiff_ohm.is_some());
    assert_eq!(dp_res[0].target_ohm, Some(100.0));
    assert!(dp_res[0].solved_width_nm.is_some());

    // Error cases: negative width, unknown layer, gap without --diff, unknown class.
    for args in [
        vec![
            "impedance",
            spec_path.to_str().unwrap(),
            "--width-nm",
            "-10",
        ],
        vec![
            "impedance",
            spec_path.to_str().unwrap(),
            "--layer",
            "Missing.Cu",
        ],
        vec![
            "impedance",
            spec_path.to_str().unwrap(),
            "--gap-nm",
            "150000",
        ],
        vec!["impedance", spec_path.to_str().unwrap(), "--class", "NOPE"],
    ] {
        let bad = Command::new(bin).args(&args).output().unwrap();
        assert!(!bad.status.success(), "expected failure for {args:?}");
    }
}

#[test]
fn drc_impedance_mismatch_single_ended_and_diff_pair() {
    let mut spec = four_layer_jlc_spec("drc_imp");
    spec.net_classes.insert(
        "HS".into(),
        NetClass {
            name: "HS".into(),
            track_width_nm: um(350.0),
            clearance_nm: um(150.0),
            via_dia_nm: um(450.0),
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
    spec.nets.insert(
        "CLK".into(),
        NetDef {
            name: "CLK".into(),
            class: "HS".into(),
            ..Default::default()
        },
    );
    spec.constraints.impedance.push(ImpedanceRule {
        name: "RF50".into(),
        nets: vec!["SIG".into()],
        net_class: Some("HS".into()),
        target_ohm: 50.0,
        tolerance_pct: 10.0,
        layers: vec!["F.Cu".into()],
        ref_layers: vec![],
        check_ref_plane: false,
    });
    spec.constraints.diff_pairs.push(DiffPairRule {
        name: "DP100".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_nm: Some(um(250.0)),
        gap_nm: Some(um(200.0)),
        target_zdiff_ohm: Some(100.0),
        zdiff_tolerance_pct: Some(5.0),
        ..Default::default()
    });
    // SIG (350um -> ~50.7 ohm) and CLK (150um -> ~75 ohm!) + DP100 (250um/200um -> ~100.3 ohm)
    spec.tracks = vec![
        Track {
            net: "SIG".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(5.0), mm(10.0)),
            b: Pt::new(mm(20.0), mm(10.0)),
            width: um(350.0),
            locked: true,
        },
        Track {
            net: "CLK".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(5.0), mm(12.0)),
            b: Pt::new(mm(20.0), mm(12.0)),
            width: um(150.0),
            locked: true,
        },
        // On B.Cu, layer filter ["F.Cu"] skips impedance check.
        Track {
            net: "SIG".into(),
            layer: "B.Cu".into(),
            a: Pt::new(mm(5.0), mm(14.0)),
            b: Pt::new(mm(20.0), mm(14.0)),
            width: um(150.0),
            locked: true,
        },
        Track {
            net: "DP_P".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(5.0), mm(20.0)),
            b: Pt::new(mm(20.0), mm(20.0)),
            width: um(250.0),
            locked: true,
        },
        Track {
            net: "DP_N".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(5.0), mm(20.45)),
            b: Pt::new(mm(20.0), mm(20.45)),
            width: um(250.0),
            locked: true,
        },
    ];
    let board = BoardIr::from_spec(&spec).unwrap();
    let rep = check_board_drc(&board);
    let imp_errs: Vec<_> = rep
        .violations
        .iter()
        .filter(|v| v.kind == ViolationKind::ImpedanceMismatch)
        .collect();
    assert_eq!(
        imp_errs.len(),
        1,
        "expected only CLK mismatch: {imp_errs:?}"
    );
    assert_eq!(imp_errs[0].net_a, "CLK");
    assert!(imp_errs[0].required_nm > um(300.0));

    // Narrow DP_P/DP_N to 120um -> Zdiff jumps well above 105 ohm -> fails DP100.
    let mut bad_dp = spec.clone();
    bad_dp.tracks[3].width = um(120.0);
    bad_dp.tracks[4].width = um(120.0);
    bad_dp.tracks[1].width = um(350.0);
    let rep2 = check_board_drc(&BoardIr::from_spec(&bad_dp).unwrap());
    let dp_errs: Vec<_> = rep2
        .violations
        .iter()
        .filter(|v| v.kind == ViolationKind::ImpedanceMismatch)
        .collect();
    assert_eq!(dp_errs.len(), 1);
    assert_eq!(dp_errs[0].item_a, "diff_pair:DP100");
}

#[test]
fn drc_plane_split_crossing_void_split_and_launch_antipad_exemption() {
    let mut spec = four_layer_jlc_spec("split");
    spec.footprints.insert(
        "TH_PIN".into(),
        FootprintSpec::Custom {
            pads: vec![PadDef {
                name: "1".into(),
                kind: PadKind::Tht,
                shape: PadShape::Circle { diameter: mm(1.4) },
                pos: Pt::new(0, 0),
                rot_deg: 0.0,
                drill_nm: Some(mm(0.8)),
                drill_size_nm: None,
                layers: vec!["F.Cu".into(), "B.Cu".into()],
                mask_margin_nm: None,
                paste_margin_nm: None,
            }],
            courtyard: vec![],
            graphics: vec![],
            keepouts: vec![],
            models: vec![],
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    spec.placements.push(Placement {
        refdes: "J1".into(),
        footprint: "TH_PIN".into(),
        pos: Pt::new(mm(5.0), mm(15.0)),
        pin_nets: BTreeMap::from([("1".into(), "SIG".into())]),
        ..Default::default()
    });
    spec.pours = vec![PourSpec {
        name: "GND_PLANE".into(),
        net: "GND".into(),
        layer: "In1.Cu".into(),
        outline: rect_outline(mm(1.0), mm(1.0), mm(39.0), mm(29.0)),
        remove_islands: false,
        ..Default::default()
    }];
    // Launch via at (25, 15) on SIG + THT pad at (5, 15) on SIG; track connects them over solid GND.
    spec.vias.push(Via {
        net: "SIG".into(),
        pos: Pt::new(mm(25.0), mm(15.0)),
        diameter: um(500.0),
        drill: um(250.0),
        layers: ("F.Cu".into(), "B.Cu".into()),
        locked: true,
        tented: true,
    });
    spec.tracks = vec![
        Track {
            net: "SIG".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(5.0), mm(15.0)),
            b: Pt::new(mm(25.0), mm(15.0)),
            width: um(350.0),
            locked: true,
        },
        Track {
            net: "SIG".into(),
            layer: "B.Cu".into(),
            a: Pt::new(mm(25.0), mm(15.0)),
            b: Pt::new(mm(30.0), mm(15.0)),
            width: um(350.0),
            locked: true,
        },
    ];
    spec.constraints.impedance.push(ImpedanceRule {
        name: "SIG50".into(),
        nets: vec!["SIG".into()],
        net_class: None,
        target_ohm: 50.0,
        tolerance_pct: 10.0,
        layers: vec!["F.Cu".into()],
        ref_layers: vec![],
        check_ref_plane: true,
    });

    // 1. Solid GND plane with same-net THT pad + via antipads -> 0 PlaneSplitCrossing violations!
    let mut solid = BoardIr::from_spec(&spec).unwrap();
    fill_zones(&mut solid);
    let rep_solid = check_board_drc(&solid);
    assert!(
        !rep_solid
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::PlaneSplitCrossing),
        "unexpected split violation over solid plane: {:?}",
        rep_solid.violations
    );

    // 2. Opt-in disabled -> no PlaneSplitCrossing even with a void.
    let mut slot_spec = spec.clone();
    slot_spec.keepouts.push(Keepout {
        kind: KeepoutKind::Copper,
        layers: vec!["In1.Cu".into()],
        poly: rect_outline(mm(14.0), mm(10.0), mm(16.0), mm(20.0)),
        max_height_nm: None,
    });
    let mut opt_off = slot_spec.clone();
    opt_off.constraints.impedance[0].check_ref_plane = false;
    let mut ir_off = BoardIr::from_spec(&opt_off).unwrap();
    fill_zones(&mut ir_off);
    assert!(
        !check_board_drc(&ir_off)
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::PlaneSplitCrossing)
    );

    // 3. Slot/void in GND plane -> flags PlaneSplitCrossing!
    let mut ir_slot = BoardIr::from_spec(&slot_spec).unwrap();
    fill_zones(&mut ir_slot);
    let slot_errs: Vec<_> = check_board_drc(&ir_slot)
        .violations
        .into_iter()
        .filter(|v| v.kind == ViolationKind::PlaneSplitCrossing)
        .collect();
    assert_eq!(slot_errs.len(), 1);
    assert_eq!(slot_errs[0].item_b.as_deref(), Some("plane:In1.Cu"));
    assert!(slot_errs[0].measured_nm > mm(1.5));

    // 4. Split plane between GND and 3V3 -> flags PlaneSplitCrossing!
    let mut split_spec = spec.clone();
    split_spec.pours = vec![
        PourSpec {
            name: "GND_L".into(),
            net: "GND".into(),
            layer: "In1.Cu".into(),
            outline: rect_outline(mm(1.0), mm(1.0), mm(14.9), mm(29.0)),
            remove_islands: false,
            ..Default::default()
        },
        PourSpec {
            name: "P3V3_R".into(),
            net: "3V3".into(),
            layer: "In1.Cu".into(),
            outline: rect_outline(mm(15.1), mm(1.0), mm(39.0), mm(29.0)),
            remove_islands: false,
            ..Default::default()
        },
    ];
    let mut ir_split = BoardIr::from_spec(&split_spec).unwrap();
    fill_zones(&mut ir_split);
    assert!(
        check_board_drc(&ir_split)
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::PlaneSplitCrossing)
    );

    // 5. Other-net via antipad in GND plane along SIG track -> NOT exempt -> flags PlaneSplitCrossing!
    let mut other_via_spec = spec.clone();
    other_via_spec.vias.push(Via {
        net: "OTHER".into(),
        pos: Pt::new(mm(15.0), mm(15.0)),
        diameter: um(800.0),
        drill: um(400.0),
        layers: ("F.Cu".into(), "B.Cu".into()),
        locked: true,
        tented: true,
    });
    let mut ir_other_via = BoardIr::from_spec(&other_via_spec).unwrap();
    fill_zones(&mut ir_other_via);
    assert!(
        check_board_drc(&ir_other_via)
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::PlaneSplitCrossing)
    );
}

#[test]
fn subcircuit_expansion_and_pipeline_cache_invalidation_on_er() {
    let mut spec = four_layer_jlc_spec("sub_cache");
    spec.footprints.insert(
        "R0402".into(),
        FootprintSpec::Chip2Pin {
            package: "0402".into(),
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    spec.placements.extend([
        Placement {
            refdes: "R1".into(),
            footprint: "R0402".into(),
            pos: Pt::new(mm(10.0), mm(10.0)),
            locked: true,
            pin_nets: BTreeMap::from([
                ("1".into(), "LANE0_P".into()),
                ("2".into(), "LANE0_N".into()),
            ]),
            ..Default::default()
        },
        Placement {
            refdes: "R2".into(),
            footprint: "R0402".into(),
            pos: Pt::new(mm(25.0), mm(10.0)),
            locked: true,
            pin_nets: BTreeMap::from([
                ("1".into(), "LANE0_P".into()),
                ("2".into(), "LANE0_N".into()),
            ]),
            ..Default::default()
        },
        Placement {
            refdes: "R3".into(),
            footprint: "R0402".into(),
            pos: Pt::new(mm(10.0), mm(20.0)),
            locked: true,
            pin_nets: BTreeMap::from([("1".into(), "REFCLK".into()), ("2".into(), "GND".into())]),
            ..Default::default()
        },
    ]);
    spec.subcircuits.insert(
        "SERDES".into(),
        SubcircuitSpec {
            ports: vec!["TXP".into(), "TXN".into(), "CLK".into()],
            constraints: boardc::ir::Constraints {
                impedance: vec![ImpedanceRule {
                    name: "CLK50".into(),
                    nets: vec!["CLK".into()],
                    net_class: None,
                    target_ohm: 50.0,
                    tolerance_pct: 10.0,
                    layers: vec!["F.Cu".into()],
                    ref_layers: vec![],
                    check_ref_plane: true,
                }],
                diff_pairs: vec![DiffPairRule {
                    name: "TX".into(),
                    pos_net: "TXP".into(),
                    neg_net: "TXN".into(),
                    target_zdiff_ohm: Some(100.0),
                    zdiff_tolerance_pct: Some(5.0),
                    ref_layers: vec!["In1.Cu".into()],
                    check_ref_plane: true,
                    ..Default::default()
                }],
                ..Default::default()
            },
            ..Default::default()
        },
    );
    spec.instances.push(SubcircuitInstance {
        subcircuit: "SERDES".into(),
        prefix: "CH0".into(),
        ports: BTreeMap::from([
            ("TXP".into(), "LANE0_P".into()),
            ("TXN".into(), "LANE0_N".into()),
            ("CLK".into(), "REFCLK".into()),
        ]),
        ..Default::default()
    });
    let mut ir = BoardIr::from_spec(&spec).unwrap();
    assert_eq!(ir.constraints.impedance[0].name, "CH0_CLK50");
    assert_eq!(ir.constraints.impedance[0].nets, vec!["REFCLK"]);
    assert!(ir.constraints.impedance[0].check_ref_plane);
    assert_eq!(ir.constraints.diff_pairs[0].target_zdiff_ohm, Some(100.0));
    assert_eq!(ir.constraints.diff_pairs[0].ref_layers, vec!["In1.Cu"]);
    assert!(ir.constraints.diff_pairs[0].check_ref_plane);

    // Pipeline DRC stage must invalidate when stackup.dielectric_er changes.
    let cache_dir = temp_dir("cache_er");
    let cfg = BuildOptions {
        cache_dir,
        use_cache: true,
        emit_outputs: false,
        ..Default::default()
    };
    let r1 = compile_board(ir.clone(), &cfg).unwrap();
    assert!(!r1.stage_hit(boardc::pipeline::StageKind::Drc));
    let r2 = compile_board(ir.clone(), &cfg).unwrap();
    assert!(r2.stage_hit(boardc::pipeline::StageKind::Drc));

    ir.stackup.dielectric_er = vec![2.5];
    let r3 = compile_board(ir, &cfg).unwrap();
    assert!(!r3.stage_hit(boardc::pipeline::StageKind::Drc));
}

#[test]
fn roast_solver_closer_pour_and_loss_tangent_weighting() {
    // 4-layer F.Cu / In1(Plane) / In2(Mixed+pour) / B.Cu: B.Cu picks closer In2.Cu pour over In1.Cu plane.
    let mut spec = four_layer_jlc_spec("closer_pour");
    spec.layers[2].kind = LayerKind::Mixed;
    spec.pours.push(PourSpec {
        name: "PWR_IN2".into(),
        net: "3V3".into(),
        layer: "In2.Cu".into(),
        outline: rect_outline(0, 0, mm(40.0), mm(30.0)),
        ..Default::default()
    });
    let ir = BoardIr::from_spec(&spec).unwrap();
    let g_bot = resolve_layer_geometry(&ir, "B.Cu", &[], false).unwrap();
    assert_eq!(g_bot.ref_layers, vec!["In2.Cu"]);
    assert_eq!(g_bot.ref_source, RefPlaneSource::Pour);
    let g_top = resolve_layer_geometry(&ir, "F.Cu", &[], false).unwrap();
    assert_eq!(g_top.ref_layers, vec!["In1.Cu"]);
    assert_eq!(g_top.ref_source, RefPlaneSource::Plane);

    // Stripline parallel loss_tangent is energy-weighted: (er1*inv1*td1 + er2*inv2*td2)/(er1*inv1 + er2*inv2).
    let mut sl_spec = BoardSpec {
        name: "sl_td".into(),
        size_nm: Some([mm(20.0), mm(20.0)]),
        layers: vec![
            layer("F.Cu", LayerKind::Plane, Some(Side::Top), Some(35_000)),
            layer("In1.Cu", LayerKind::Signal, None, Some(17_500)),
            layer("B.Cu", LayerKind::Plane, Some(Side::Bottom), Some(35_000)),
        ],
        stackup: Stackup {
            thickness_nm: 1_000_000,
            dielectric_nm: vec![200_000, 200_000],
            dielectric_er: vec![2.0, 6.0],
            dielectric_loss_tangent: vec![0.002, 0.020],
            ..Default::default()
        },
        ..Default::default()
    };
    let sl_ir = BoardIr::from_spec(&sl_spec).unwrap();
    let g_sl = resolve_layer_geometry(&sl_ir, "In1.Cu", &[], false).unwrap();
    let expected_td = (2.0 * 0.002 + 6.0 * 0.020) / (2.0 + 6.0);
    assert!((g_sl.loss_tangent - expected_td).abs() < 1e-9);
    sl_spec.layers[2].kind = LayerKind::Signal;
    let _ = sl_spec;
}

#[test]
fn roast_drc_diff_pair_wide_gap_and_cross_layer() {
    let mut spec = four_layer_jlc_spec("dp_roast");
    spec.constraints.diff_pairs.push(DiffPairRule {
        name: "DP90".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_nm: Some(um(200.0)),
        gap_nm: Some(um(150.0)),
        target_zdiff_ohm: Some(90.0),
        zdiff_tolerance_pct: Some(5.0),
        ..Default::default()
    });
    // Wide 500um gap (center-to-center 700um at 200um width) on F.Cu raises Zdiff well above 90 ohm.
    spec.tracks = vec![
        Track {
            net: "DP_P".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(5.0), mm(10.0)),
            b: Pt::new(mm(25.0), mm(10.0)),
            width: um(200.0),
            locked: true,
        },
        Track {
            net: "DP_N".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(5.0), mm(10.7)),
            b: Pt::new(mm(25.0), mm(10.7)),
            width: um(200.0),
            locked: true,
        },
    ];
    let rep_wide = check_board_drc(&BoardIr::from_spec(&spec).unwrap());
    let wide_errs: Vec<_> = rep_wide
        .violations
        .iter()
        .filter(|v| v.kind == ViolationKind::ImpedanceMismatch)
        .collect();
    assert_eq!(
        wide_errs.len(),
        1,
        "expected wide-gap mismatch: {wide_errs:?}"
    );
    assert!(wide_errs[0].message.contains("gap 500000 nm"));

    // Cross-layer uncoupled routing (pos on F.Cu, neg on B.Cu): evaluated as 2*Z0, fails on both layers.
    let mut cross = spec.clone();
    cross.tracks[1].layer = "B.Cu".into();
    cross.tracks[1].a.y = mm(10.0);
    cross.tracks[1].b.y = mm(10.0);
    let rep_cross = check_board_drc(&BoardIr::from_spec(&cross).unwrap());
    let cross_errs: Vec<_> = rep_cross
        .violations
        .iter()
        .filter(|v| v.kind == ViolationKind::ImpedanceMismatch)
        .collect();
    assert_eq!(
        cross_errs.len(),
        2,
        "expected 2 cross-layer errors: {cross_errs:?}"
    );
    assert!(
        cross_errs
            .iter()
            .all(|v| v.message.contains("uncoupled single-leg routing"))
    );
}

#[test]
fn roast_drc_plane_split_antipads_slots_vertex_and_explicit_refs() {
    let mut spec = four_layer_jlc_spec("split_roast");
    spec.rules.hole_clearance_nm = Some(um(600.0));
    spec.footprints.insert(
        "TH_BIG_HOLE".into(),
        FootprintSpec::Custom {
            pads: vec![PadDef {
                name: "1".into(),
                kind: PadKind::Tht,
                shape: PadShape::Circle { diameter: mm(1.4) },
                pos: Pt::new(0, 0),
                rot_deg: 0.0,
                drill_nm: Some(mm(0.8)),
                drill_size_nm: None,
                layers: vec!["F.Cu".into(), "B.Cu".into()],
                mask_margin_nm: None,
                paste_margin_nm: None,
            }],
            courtyard: vec![],
            graphics: vec![],
            keepouts: vec![],
            models: vec![],
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    spec.placements.push(Placement {
        refdes: "J1".into(),
        footprint: "TH_BIG_HOLE".into(),
        pos: Pt::new(mm(5.0), mm(15.0)),
        pin_nets: BTreeMap::from([("1".into(), "SIG".into())]),
        ..Default::default()
    });
    spec.pours = vec![PourSpec {
        name: "GND_PLANE".into(),
        net: "GND".into(),
        layer: "In1.Cu".into(),
        outline: rect_outline(mm(1.0), mm(1.0), mm(28.0), mm(29.0)),
        remove_islands: false,
        ..Default::default()
    }];
    spec.vias.push(Via {
        net: "SIG".into(),
        pos: Pt::new(mm(20.0), mm(15.0)),
        diameter: um(500.0),
        drill: um(400.0),
        layers: ("F.Cu".into(), "B.Cu".into()),
        locked: true,
        tented: true,
    });
    spec.tracks = vec![Track {
        net: "SIG".into(),
        layer: "F.Cu".into(),
        a: Pt::new(mm(5.0), mm(15.0)),
        b: Pt::new(mm(20.0), mm(15.0)),
        width: um(350.0),
        locked: true,
    }];
    spec.constraints.impedance.push(ImpedanceRule {
        name: "SIG50".into(),
        nets: vec!["SIG".into()],
        net_class: None,
        target_ohm: 50.0,
        tolerance_pct: 10.0,
        layers: vec!["F.Cu".into()],
        ref_layers: vec!["In1.Cu".into(), "In2.Cu".into()],
        check_ref_plane: true,
    });

    // 1. Large hole_clearance_nm on outer-only THT pad + via, plus split In2.Cu (ignored by explicit ref_layers) -> 0 false positives!
    let mut with_split_in2 = spec.clone();
    with_split_in2.pours.push(PourSpec {
        name: "HV_FAR".into(),
        net: "HV".into(),
        layer: "In1.Cu".into(),
        outline: rect_outline(mm(30.0), mm(1.0), mm(39.0), mm(29.0)),
        clearance_nm: Some(mm(2.0)),
        remove_islands: false,
        ..Default::default()
    });
    with_split_in2.pours.push(PourSpec {
        name: "IN2_HALF".into(),
        net: "GND".into(),
        layer: "In2.Cu".into(),
        outline: rect_outline(mm(1.0), mm(1.0), mm(12.0), mm(29.0)),
        remove_islands: false,
        ..Default::default()
    });
    let mut ir_ok = BoardIr::from_spec(&with_split_in2).unwrap();
    fill_zones(&mut ir_ok);
    let ok_errs: Vec<_> = check_board_drc(&ir_ok)
        .violations
        .into_iter()
        .filter(|v| v.kind == ViolationKind::PlaneSplitCrossing)
        .collect();
    assert!(ok_errs.is_empty(), "unexpected split errors: {ok_errs:?}");

    // 2. Untented via on 2-layer board with mask_to_copper_nm over B.Cu pour -> 0 false positives!
    let mut two_l = BoardSpec {
        name: "two_m2c".into(),
        size_nm: Some([mm(30.0), mm(20.0)]),
        layers: vec![
            layer("F.Cu", LayerKind::Signal, Some(Side::Top), Some(35_000)),
            layer("B.Cu", LayerKind::Signal, Some(Side::Bottom), Some(35_000)),
        ],
        pours: vec![PourSpec {
            name: "GND_BOT".into(),
            net: "GND".into(),
            layer: "B.Cu".into(),
            outline: rect_outline(mm(1.0), mm(1.0), mm(29.0), mm(19.0)),
            remove_islands: false,
            ..Default::default()
        }],
        vias: vec![Via {
            net: "SIG".into(),
            pos: Pt::new(mm(15.0), mm(10.0)),
            diameter: um(500.0),
            drill: um(250.0),
            layers: ("F.Cu".into(), "B.Cu".into()),
            locked: true,
            tented: false,
        }],
        tracks: vec![Track {
            net: "SIG".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(5.0), mm(10.0)),
            b: Pt::new(mm(15.0), mm(10.0)),
            width: um(350.0),
            locked: true,
        }],
        ..Default::default()
    };
    two_l.rules.mask_to_copper_nm = Some(um(200.0));
    two_l.constraints.impedance.push(ImpedanceRule {
        name: "SIG2L".into(),
        nets: vec!["SIG".into()],
        net_class: None,
        target_ohm: 50.0,
        tolerance_pct: 10.0,
        layers: vec!["F.Cu".into()],
        ref_layers: vec![],
        check_ref_plane: true,
    });
    let mut ir_2l = BoardIr::from_spec(&two_l).unwrap();
    fill_zones(&mut ir_2l);
    assert!(
        !check_board_drc(&ir_2l)
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::PlaneSplitCrossing)
    );

    // 3. Distant 2mm HV pour does NOT mask a real 200um void near the signal launch via (at 19mm).
    let mut near_void = with_split_in2.clone();
    near_void.keepouts.push(Keepout {
        kind: KeepoutKind::Copper,
        layers: vec!["In1.Cu".into()],
        poly: rect_outline(mm(18.6), mm(10.0), mm(18.8), mm(20.0)),
        max_height_nm: None,
    });
    let mut ir_near = BoardIr::from_spec(&near_void).unwrap();
    fill_zones(&mut ir_near);
    assert!(
        check_board_drc(&ir_near)
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::PlaneSplitCrossing)
    );

    // 4. Narrow 50um slot in single-net plane is caught.
    let mut slot50 = spec.clone();
    slot50.keepouts.push(Keepout {
        kind: KeepoutKind::Copper,
        layers: vec!["In1.Cu".into()],
        poly: rect_outline(mm(12.0), mm(10.0), mm(12.05), mm(20.0)),
        max_height_nm: None,
    });
    let mut ir_slot50 = BoardIr::from_spec(&slot50).unwrap();
    fill_zones(&mut ir_slot50);
    assert!(
        check_board_drc(&ir_slot50)
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::PlaneSplitCrossing)
    );

    // 5. 140um split right at a two-segment vertex/bend is caught.
    let mut bend = spec.clone();
    bend.pours = vec![
        PourSpec {
            name: "GND_L".into(),
            net: "GND".into(),
            layer: "In1.Cu".into(),
            outline: rect_outline(mm(1.0), mm(1.0), mm(11.93), mm(29.0)),
            remove_islands: false,
            ..Default::default()
        },
        PourSpec {
            name: "P3V3_R".into(),
            net: "3V3".into(),
            layer: "In1.Cu".into(),
            outline: rect_outline(mm(12.07), mm(1.0), mm(28.0), mm(29.0)),
            remove_islands: false,
            ..Default::default()
        },
    ];
    bend.tracks = vec![
        Track {
            net: "SIG".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(5.0), mm(15.0)),
            b: Pt::new(mm(12.0), mm(15.0)),
            width: um(350.0),
            locked: true,
        },
        Track {
            net: "SIG".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(12.0), mm(15.0)),
            b: Pt::new(mm(20.0), mm(15.0)),
            width: um(350.0),
            locked: true,
        },
    ];
    let mut ir_bend = BoardIr::from_spec(&bend).unwrap();
    fill_zones(&mut ir_bend);
    assert!(
        check_board_drc(&ir_bend)
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::PlaneSplitCrossing)
    );

    // 6. Zero-gap abutting pour split at a two-segment vertex is caught via vertex continuity.
    let mut abutting = bend;
    abutting.pours[0].outline = rect_outline(mm(1.0), mm(1.0), mm(12.0), mm(29.0));
    abutting.pours[1].outline = rect_outline(mm(12.0), mm(1.0), mm(28.0), mm(29.0));
    let mut ir_abut = BoardIr::from_spec(&abutting).unwrap();
    ir_abut.filled_pours = abutting
        .pours
        .iter()
        .map(|p| boardc::ir::FilledPour {
            net: p.net.clone(),
            layer: p.layer.clone(),
            priority: p.priority,
            polys: vec![boardc::ir::PourPoly {
                outer: p.outline.clone(),
                holes: Vec::new(),
            }],
        })
        .collect();
    assert!(
        check_board_drc(&ir_abut)
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::PlaneSplitCrossing
                && v.pos_nm == Pt::new(mm(12.0), mm(15.0)))
    );
}

#[test]
fn roast_spec_validation_rejects_bad_layers_refs_and_net_class() {
    let base = four_layer_jlc_spec("val_refs");
    let mut bad_layer = base.clone();
    bad_layer.constraints.impedance.push(ImpedanceRule {
        name: "R".into(),
        nets: vec!["SIG".into()],
        net_class: None,
        target_ohm: 50.0,
        tolerance_pct: 10.0,
        layers: vec!["NoSuch.Cu".into()],
        ref_layers: vec![],
        check_ref_plane: false,
    });
    assert!(BoardIr::from_spec(&bad_layer).is_err());

    let mut bad_ref = base.clone();
    bad_ref.constraints.impedance.push(ImpedanceRule {
        name: "R".into(),
        nets: vec!["SIG".into()],
        net_class: None,
        target_ohm: 50.0,
        tolerance_pct: 10.0,
        layers: vec!["F.Cu".into()],
        ref_layers: vec!["MissingRef.Cu".into()],
        check_ref_plane: false,
    });
    assert!(BoardIr::from_spec(&bad_ref).is_err());

    let mut self_ref = base.clone();
    self_ref.constraints.impedance.push(ImpedanceRule {
        name: "R".into(),
        nets: vec!["SIG".into()],
        net_class: None,
        target_ohm: 50.0,
        tolerance_pct: 10.0,
        layers: vec!["F.Cu".into()],
        ref_layers: vec!["F.Cu".into()],
        check_ref_plane: false,
    });
    assert!(BoardIr::from_spec(&self_ref).is_err());

    let mut bad_nc = base.clone();
    bad_nc.constraints.impedance.push(ImpedanceRule {
        name: "R".into(),
        nets: vec![],
        net_class: Some("NoSuchClass".into()),
        target_ohm: 50.0,
        tolerance_pct: 10.0,
        layers: vec![],
        ref_layers: vec![],
        check_ref_plane: false,
    });
    assert!(BoardIr::from_spec(&bad_nc).is_err());

    let mut bad_dp_ref = base.clone();
    bad_dp_ref.constraints.diff_pairs.push(DiffPairRule {
        name: "DP".into(),
        pos_net: "P".into(),
        neg_net: "N".into(),
        ref_layers: vec!["NoSuch.Cu".into()],
        ..Default::default()
    });
    assert!(BoardIr::from_spec(&bad_dp_ref).is_err());
}

#[test]
fn roast_cli_impedance_ref_layer_exclusion_and_net_diff() {
    let dir = temp_dir("cli_roast");
    let two_spec = BoardSpec {
        name: "two_cli".into(),
        size_nm: Some([mm(20.0), mm(20.0)]),
        ..Default::default()
    };
    let two_path = dir.join("two.json");
    fs::write(&two_path, serde_json::to_string_pretty(&two_spec).unwrap()).unwrap();
    let bin = env!("CARGO_BIN_EXE_boardc");
    let two_out = Command::new(bin)
        .args([
            "impedance",
            two_path.to_str().unwrap(),
            "--ref-layer",
            "B.Cu",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        two_out.status.success(),
        "{}",
        String::from_utf8_lossy(&two_out.stderr)
    );
    let two_res: Vec<ImpedanceResult> = serde_json::from_slice(&two_out.stdout).unwrap();
    assert_eq!(two_res.len(), 1);
    assert_eq!(two_res[0].layer, "F.Cu");
    assert_eq!(two_res[0].ref_layers, vec!["B.Cu"]);

    let mut four = four_layer_jlc_spec("four_cli");
    four.net_classes.insert(
        "HS_DIFF".into(),
        NetClass {
            name: "HS_DIFF".into(),
            track_width_nm: um(350.0),
            clearance_nm: um(300.0),
            via_dia_nm: um(450.0),
            via_drill_nm: um(200.0),
            diff_pair_width_nm: Some(um(220.0)),
            diff_pair_gap_nm: Some(um(160.0)),
            via_layers: None,
            max_current_ma: None,
            max_temp_rise_c: None,
            voltage_v: None,
            min_voltage_v: None,
        },
    );
    four.nets.insert(
        "HS_SIG".into(),
        NetDef {
            name: "HS_SIG".into(),
            class: "HS_DIFF".into(),
            ..Default::default()
        },
    );
    four.nets.insert(
        "USB_P".into(),
        NetDef {
            name: "USB_P".into(),
            class: "Default".into(),
            ..Default::default()
        },
    );
    four.constraints.diff_pairs.push(DiffPairRule {
        name: "USB".into(),
        pos_net: "USB_P".into(),
        neg_net: "USB_N".into(),
        width_nm: Some(um(240.0)),
        gap_nm: Some(um(180.0)),
        ..Default::default()
    });
    let four_path = dir.join("four.json");
    fs::write(&four_path, serde_json::to_string_pretty(&four).unwrap()).unwrap();
    let net_diff = Command::new(bin)
        .args([
            "impedance",
            four_path.to_str().unwrap(),
            "--net",
            "HS_SIG",
            "--diff",
            "--layer",
            "F.Cu",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        net_diff.status.success(),
        "{}",
        String::from_utf8_lossy(&net_diff.stderr)
    );
    let net_res: Vec<ImpedanceResult> = serde_json::from_slice(&net_diff.stdout).unwrap();
    assert_eq!(net_res[0].width_nm, um(220.0));
    assert_eq!(net_res[0].gap_nm, Some(um(160.0)));

    let dp_net_diff = Command::new(bin)
        .args([
            "impedance",
            four_path.to_str().unwrap(),
            "--net",
            "USB_P",
            "--diff",
            "--layer",
            "F.Cu",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(dp_net_diff.status.success());
    let dp_net_res: Vec<ImpedanceResult> = serde_json::from_slice(&dp_net_diff.stdout).unwrap();
    assert_eq!(dp_net_res[0].width_nm, um(240.0));
    assert_eq!(dp_net_res[0].gap_nm, Some(um(180.0)));
}

#[test]
fn stackup_dielectric_scalar_float_int_and_array_serde_roundtrip() {
    let base_layers = r#"
name = "scalar_stackup"
size_nm = [30000000, 20000000]
[[layers]]
name = "F.Cu"
kind = "signal"
side = "top"
[[layers]]
name = "In1.Cu"
kind = "plane"
[[layers]]
name = "In2.Cu"
kind = "plane"
[[layers]]
name = "B.Cu"
kind = "signal"
side = "bottom"
"#;

    // Scalar float and integer in TOML.
    let toml_scalar = format!(
        "{base_layers}\n[stackup]\nthickness_nm = 1600000\ndielectric_er = 4.5\ndielectric_loss_tangent = 0.02\n"
    );
    let spec_f: BoardSpec = toml::from_str(&toml_scalar).unwrap();
    assert_eq!(spec_f.stackup.dielectric_er, vec![4.5]);
    assert_eq!(spec_f.stackup.dielectric_loss_tangent, vec![0.02]);
    let ir_f = BoardIr::from_spec(&spec_f).unwrap();
    assert_eq!(
        ir_f.resolved_dielectric_props(),
        (vec![4.5, 4.5, 4.5], vec![0.02, 0.02, 0.02])
    );

    let toml_int = format!(
        "{base_layers}\n[stackup]\nthickness_nm = 1600000\ndielectric_er = 4\ndielectric_loss_tangent = 0\n"
    );
    let spec_i: BoardSpec = toml::from_str(&toml_int).unwrap();
    assert_eq!(spec_i.stackup.dielectric_er, vec![4.0]);
    assert_eq!(spec_i.stackup.dielectric_loss_tangent, vec![0.0]);
    let ir_i = BoardIr::from_spec(&spec_i).unwrap();
    assert_eq!(
        ir_i.resolved_dielectric_props(),
        (vec![4.0, 4.0, 4.0], vec![0.0, 0.0, 0.0])
    );

    // Per-gap array in TOML.
    let toml_arr = format!(
        "{base_layers}\n[stackup]\nthickness_nm = 1600000\ndielectric_er = [4.5, 4.2, 4.5]\ndielectric_loss_tangent = [0.015, 0.02, 0.015]\n"
    );
    let spec_a: BoardSpec = toml::from_str(&toml_arr).unwrap();
    let ir_a = BoardIr::from_spec(&spec_a).unwrap();
    assert_eq!(
        ir_a.resolved_dielectric_props(),
        (vec![4.5, 4.2, 4.5], vec![0.015, 0.02, 0.015])
    );

    // JSON scalar + BoardIr serialization compatibility (always Vec<f64> arrays).
    let json_scalar = r#"{
        "name": "json_scalar",
        "size_nm": [20000000, 20000000],
        "stackup": { "thickness_nm": 1600000, "dielectric_er": 4, "dielectric_loss_tangent": 0.015 }
    }"#;
    let spec_j: BoardSpec = serde_json::from_str(json_scalar).unwrap();
    assert_eq!(spec_j.stackup.dielectric_er, vec![4.0]);
    assert_eq!(spec_j.stackup.dielectric_loss_tangent, vec![0.015]);
    let ir_j = BoardIr::from_spec(&spec_j).unwrap();
    let ir_json: serde_json::Value =
        serde_json::from_str(&serde_json::to_string(&ir_j).unwrap()).unwrap();
    assert_eq!(
        ir_json["stackup"]["dielectric_er"],
        serde_json::json!([4.0])
    );
    assert_eq!(
        ir_json["stackup"]["dielectric_loss_tangent"],
        serde_json::json!([0.015])
    );

    // Reject strings, booleans, and non-numeric sequence items.
    for bad in [
        r#"dielectric_er = "4.5""#,
        r#"dielectric_er = true"#,
        r#"dielectric_er = ["4.5"]"#,
        r#"dielectric_loss_tangent = "0.02""#,
        r#"dielectric_loss_tangent = false"#,
    ] {
        let bad_toml = format!("{base_layers}\n[stackup]\n{bad}\n");
        assert!(
            toml::from_str::<BoardSpec>(&bad_toml).is_err(),
            "expected parse error for {bad}"
        );
    }

    // render_spec_toml roundtrip of scalar, empty array [], and mixed int/float arrays.
    let rt_toml = boardc::ir::render_spec_toml(&spec_f).unwrap();
    let rt_spec: BoardSpec = toml::from_str(&rt_toml).unwrap();
    assert_eq!(rt_spec.stackup.dielectric_er, vec![4.5]);
    assert_eq!(rt_spec.stackup.dielectric_loss_tangent, vec![0.02]);

    let empty_toml = format!(
        "{base_layers}\n[stackup]\nthickness_nm = 1600000\ndielectric_er = []\ndielectric_loss_tangent = []\n"
    );
    let empty_spec: BoardSpec = toml::from_str(&empty_toml).unwrap();
    assert!(empty_spec.stackup.dielectric_er.is_empty());
    assert!(empty_spec.stackup.dielectric_loss_tangent.is_empty());
    assert!(BoardIr::from_spec(&empty_spec).is_ok());

    let mixed_toml = format!(
        "{base_layers}\n[stackup]\nthickness_nm = 1600000\ndielectric_er = [4, 4.5, 4]\ndielectric_loss_tangent = [0, 0.02, 0]\n"
    );
    let mixed_spec: BoardSpec = toml::from_str(&mixed_toml).unwrap();
    assert_eq!(mixed_spec.stackup.dielectric_er, vec![4.0, 4.5, 4.0]);
    assert_eq!(
        mixed_spec.stackup.dielectric_loss_tangent,
        vec![0.0, 0.02, 0.0]
    );
    assert!(BoardIr::from_spec(&mixed_spec).is_ok());

    // Invalid scalar values (0.5 er, -1.0 loss_tangent) deserialize cleanly then fail BoardIr::from_spec.
    let bad_scalar_er: BoardSpec = toml::from_str(&format!(
        "{base_layers}\n[stackup]\nthickness_nm = 1600000\ndielectric_er = 0.5\n"
    ))
    .unwrap();
    assert!(BoardIr::from_spec(&bad_scalar_er).is_err());

    let bad_scalar_td: BoardSpec = toml::from_str(&format!(
        "{base_layers}\n[stackup]\nthickness_nm = 1600000\ndielectric_loss_tangent = -1.0\n"
    ))
    .unwrap();
    assert!(BoardIr::from_spec(&bad_scalar_td).is_err());
}

fn six_layer_imp_spec(name: &str) -> BoardSpec {
    BoardSpec {
        name: name.into(),
        size_nm: Some([mm(40.0), mm(30.0)]),
        layers: vec![
            layer("F.Cu", LayerKind::Signal, Some(Side::Top), Some(35_000)),
            layer("In1.Cu", LayerKind::Plane, None, Some(17_500)),
            layer("In2.Cu", LayerKind::Signal, None, Some(17_500)),
            layer("In3.Cu", LayerKind::Plane, None, Some(17_500)),
            layer("In4.Cu", LayerKind::Signal, None, Some(17_500)),
            layer("B.Cu", LayerKind::Signal, Some(Side::Bottom), Some(35_000)),
        ],
        stackup: Stackup {
            thickness_nm: 1_600_000,
            dielectric_nm: vec![150_000, 150_000, 500_000, 150_000, 150_000],
            dielectric_er: vec![4.5],
            dielectric_loss_tangent: vec![0.02],
            ..Default::default()
        },
        pours: vec![PourSpec {
            name: "GND_IN1".into(),
            net: "GND".into(),
            layer: "In1.Cu".into(),
            outline: rect_outline(mm(1.0), mm(1.0), mm(39.0), mm(29.0)),
            remove_islands: false,
            ..Default::default()
        }],
        ..Default::default()
    }
}

#[test]
fn drc_ref_plane_via_bridged_stripline_hop_and_antipad_via_split() {
    // 1. In2.Cu (over In3.Cu VDD_1V8_IO) -> via -> F.Cu (over In1.Cu GND) across In3.Cu split -> via -> In2.Cu (over In3.Cu VDDCORE).
    let mut hop_spec = six_layer_imp_spec("via_hop");
    hop_spec.pours.extend([
        PourSpec {
            name: "VDD18_L".into(),
            net: "VDD_1V8_IO".into(),
            layer: "In3.Cu".into(),
            outline: rect_outline(mm(1.0), mm(1.0), mm(14.8), mm(29.0)),
            remove_islands: false,
            ..Default::default()
        },
        PourSpec {
            name: "VDDCORE_R".into(),
            net: "VDDCORE".into(),
            layer: "In3.Cu".into(),
            outline: rect_outline(mm(15.2), mm(1.0), mm(39.0), mm(29.0)),
            remove_islands: false,
            ..Default::default()
        },
    ]);
    hop_spec.tracks = vec![
        Track {
            net: "SIG".into(),
            layer: "In2.Cu".into(),
            a: Pt::new(mm(4.0), mm(15.0)),
            b: Pt::new(mm(12.0), mm(15.0)),
            width: um(150.0),
            locked: true,
        },
        Track {
            net: "SIG".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(12.0), mm(15.0)),
            b: Pt::new(mm(18.0), mm(15.0)),
            width: um(200.0),
            locked: true,
        },
        Track {
            net: "SIG".into(),
            layer: "In2.Cu".into(),
            a: Pt::new(mm(18.0), mm(15.0)),
            b: Pt::new(mm(28.0), mm(15.0)),
            width: um(150.0),
            locked: true,
        },
    ];
    hop_spec.vias = vec![
        Via {
            net: "SIG".into(),
            pos: Pt::new(mm(12.0), mm(15.0)),
            diameter: um(450.0),
            drill: um(200.0),
            layers: ("F.Cu".into(), "B.Cu".into()),
            locked: true,
            tented: true,
        },
        Via {
            net: "SIG".into(),
            pos: Pt::new(mm(18.0), mm(15.0)),
            diameter: um(450.0),
            drill: um(200.0),
            layers: ("F.Cu".into(), "B.Cu".into()),
            locked: true,
            tented: true,
        },
    ];
    hop_spec.constraints.impedance.push(ImpedanceRule {
        name: "SL50".into(),
        nets: vec!["SIG".into()],
        net_class: None,
        target_ohm: 50.0,
        tolerance_pct: 20.0,
        layers: vec!["In2.Cu".into()],
        ref_layers: vec!["In1.Cu".into(), "In3.Cu".into()],
        check_ref_plane: true,
    });

    for scoped in [true, false] {
        let mut s = hop_spec.clone();
        if !scoped {
            s.constraints.impedance[0].layers.clear();
        }
        let mut ir = BoardIr::from_spec(&s).unwrap();
        fill_zones(&mut ir);
        let splits: Vec<_> = check_board_drc(&ir)
            .violations
            .into_iter()
            .filter(|v| v.kind == ViolationKind::PlaneSplitCrossing)
            .collect();
        assert_eq!(
            splits.len(),
            1,
            "scoped={scoped}: expected 1 via-bridged split, got {splits:?}"
        );
        assert_eq!(splits[0].item_b.as_deref(), Some("plane:In3.Cu"));
        assert!(splits[0].message.contains("VDD_1V8_IO"));
        assert!(splits[0].message.contains("VDDCORE"));
    }

    // 2. Same-net via sitting directly over In3.Cu split masks endpoint pours via antipad, yet switch is still caught.
    let mut via_on_split = hop_spec.clone();
    via_on_split.tracks = vec![
        Track {
            net: "SIG".into(),
            layer: "In2.Cu".into(),
            a: Pt::new(mm(4.0), mm(15.0)),
            b: Pt::new(mm(15.0), mm(15.0)),
            width: um(150.0),
            locked: true,
        },
        Track {
            net: "SIG".into(),
            layer: "In2.Cu".into(),
            a: Pt::new(mm(15.0), mm(15.0)),
            b: Pt::new(mm(28.0), mm(15.0)),
            width: um(150.0),
            locked: true,
        },
    ];
    via_on_split.vias = vec![Via {
        net: "SIG".into(),
        pos: Pt::new(mm(15.0), mm(15.0)),
        diameter: um(600.0),
        drill: um(300.0),
        layers: ("F.Cu".into(), "B.Cu".into()),
        locked: true,
        tented: true,
    }];
    let mut ir_antipad = BoardIr::from_spec(&via_on_split).unwrap();
    fill_zones(&mut ir_antipad);
    let antipad_splits: Vec<_> = check_board_drc(&ir_antipad)
        .violations
        .into_iter()
        .filter(|v| v.kind == ViolationKind::PlaneSplitCrossing)
        .collect();
    assert_eq!(
        antipad_splits.len(),
        1,
        "expected 1 antipad-masked split: {antipad_splits:?}"
    );
    assert_eq!(antipad_splits[0].item_b.as_deref(), Some("plane:In3.Cu"));
    assert!(antipad_splits[0].message.contains("VDD_1V8_IO"));
    assert!(antipad_splits[0].message.contains("VDDCORE"));

    // 3. Normal 6-layer route F.Cu -> via -> In2.Cu (solid In1=GND, solid In3=VDDCORE) -> via -> F.Cu => 0 splits.
    let mut clean_spec = hop_spec.clone();
    clean_spec.pours = vec![
        PourSpec {
            name: "GND_IN1".into(),
            net: "GND".into(),
            layer: "In1.Cu".into(),
            outline: rect_outline(mm(1.0), mm(1.0), mm(39.0), mm(29.0)),
            remove_islands: false,
            ..Default::default()
        },
        PourSpec {
            name: "VDDCORE_SOLID".into(),
            net: "VDDCORE".into(),
            layer: "In3.Cu".into(),
            outline: rect_outline(mm(1.0), mm(1.0), mm(39.0), mm(29.0)),
            remove_islands: false,
            ..Default::default()
        },
    ];
    clean_spec.tracks = vec![
        Track {
            net: "SIG".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(4.0), mm(15.0)),
            b: Pt::new(mm(12.0), mm(15.0)),
            width: um(200.0),
            locked: true,
        },
        Track {
            net: "SIG".into(),
            layer: "In2.Cu".into(),
            a: Pt::new(mm(12.0), mm(15.0)),
            b: Pt::new(mm(18.0), mm(15.0)),
            width: um(150.0),
            locked: true,
        },
        Track {
            net: "SIG".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(18.0), mm(15.0)),
            b: Pt::new(mm(28.0), mm(15.0)),
            width: um(200.0),
            locked: true,
        },
    ];
    clean_spec.constraints.impedance[0].layers.clear();
    let mut ir_clean = BoardIr::from_spec(&clean_spec).unwrap();
    fill_zones(&mut ir_clean);
    let clean_splits: Vec<_> = check_board_drc(&ir_clean)
        .violations
        .into_iter()
        .filter(|v| v.kind == ViolationKind::PlaneSplitCrossing)
        .collect();
    assert!(
        clean_splits.is_empty(),
        "unexpected splits: {clean_splits:?}"
    );

    // Disconnected open segments over two different pours must NOT trigger via-bridged hop violation.
    let mut open_spec = hop_spec;
    open_spec.tracks.remove(1);
    open_spec.vias.clear();
    let mut ir_open = BoardIr::from_spec(&open_spec).unwrap();
    fill_zones(&mut ir_open);
    assert!(
        !check_board_drc(&ir_open)
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::PlaneSplitCrossing)
    );
}

#[test]
fn drc_diff_pair_layer_scoping_and_adjacent_ref_resolution() {
    let mut spec = six_layer_imp_spec("dp_scope");
    spec.pours.push(PourSpec {
        name: "PWR_IN3_L".into(),
        net: "VDD_IO".into(),
        layer: "In3.Cu".into(),
        outline: rect_outline(mm(1.0), mm(1.0), mm(10.0), mm(29.0)),
        remove_islands: false,
        ..Default::default()
    });
    spec.pours.push(PourSpec {
        name: "PWR_IN3_R".into(),
        net: "VDDCORE".into(),
        layer: "In3.Cu".into(),
        outline: rect_outline(mm(10.3), mm(1.0), mm(39.0), mm(29.0)),
        remove_islands: false,
        ..Default::default()
    });
    let base_ir = BoardIr::from_spec(&spec).unwrap();
    let gap = um(150.0);
    let w_fcu = solve_width_for_target(&base_ir, "F.Cu", 100.0, Some(gap), &[], false).unwrap();
    let w_in2_in3 = solve_width_for_target(
        &base_ir,
        "In2.Cu",
        100.0,
        Some(gap),
        &["In3.Cu".into()],
        false,
    )
    .unwrap();
    let w_in2_both = solve_width_for_target(
        &base_ir,
        "In2.Cu",
        100.0,
        Some(gap),
        &["In1.Cu".into(), "In3.Cu".into()],
        false,
    )
    .unwrap();

    // Helper builds F.Cu pad-escape stubs (crossing x=10.15 over In3.Cu split, solid In1.Cu GND) + In2.Cu trunk (x=14..28 over solid VDDCORE).
    let make_tracks = |w_top: i64, w_inner: i64| -> (Vec<Track>, Vec<Via>) {
        let cy_p = mm(15.0);
        let cy_n = mm(15.0) + w_inner + gap;
        let cy_top_n = mm(15.0) + w_top + gap;
        (
            vec![
                Track {
                    net: "DP_P".into(),
                    layer: "F.Cu".into(),
                    a: Pt::new(mm(4.0), cy_p),
                    b: Pt::new(mm(14.0), cy_p),
                    width: w_top,
                    locked: true,
                },
                Track {
                    net: "DP_N".into(),
                    layer: "F.Cu".into(),
                    a: Pt::new(mm(4.0), cy_top_n),
                    b: Pt::new(mm(14.0), cy_top_n),
                    width: w_top,
                    locked: true,
                },
                Track {
                    net: "DP_P".into(),
                    layer: "In2.Cu".into(),
                    a: Pt::new(mm(14.0), cy_p),
                    b: Pt::new(mm(28.0), cy_p),
                    width: w_inner,
                    locked: true,
                },
                Track {
                    net: "DP_N".into(),
                    layer: "In2.Cu".into(),
                    a: Pt::new(mm(14.0), cy_n),
                    b: Pt::new(mm(28.0), cy_n),
                    width: w_inner,
                    locked: true,
                },
            ],
            vec![
                Via {
                    net: "DP_P".into(),
                    pos: Pt::new(mm(14.0), cy_p),
                    diameter: um(450.0),
                    drill: um(200.0),
                    layers: ("F.Cu".into(), "B.Cu".into()),
                    locked: true,
                    tented: true,
                },
                Via {
                    net: "DP_N".into(),
                    pos: Pt::new(mm(14.0), cy_n),
                    diameter: um(450.0),
                    drill: um(200.0),
                    layers: ("F.Cu".into(), "B.Cu".into()),
                    locked: true,
                    tented: true,
                },
            ],
        )
    };

    // 4a. DiffPairRule with explicit layers = ["In2.Cu"] skips F.Cu escape stubs completely.
    let mut scoped = spec.clone();
    let (tracks, vias) = make_tracks(um(450.0), w_in2_both);
    scoped.tracks = tracks;
    scoped.vias = vias;
    scoped.constraints.diff_pairs.push(DiffPairRule {
        name: "DP".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_nm: Some(w_in2_both),
        gap_nm: Some(gap),
        target_zdiff_ohm: Some(100.0),
        zdiff_tolerance_pct: Some(5.0),
        layers: vec!["In2.Cu".into()],
        ref_layers: vec!["In1.Cu".into(), "In3.Cu".into()],
        check_ref_plane: true,
        ..Default::default()
    });
    let mut ir_scoped = BoardIr::from_spec(&scoped).unwrap();
    fill_zones(&mut ir_scoped);
    let rep_scoped = check_board_drc(&ir_scoped);
    let bad_scoped: Vec<_> = rep_scoped
        .violations
        .iter()
        .filter(|v| {
            matches!(
                v.kind,
                ViolationKind::ImpedanceMismatch | ViolationKind::PlaneSplitCrossing
            )
        })
        .collect();
    assert!(
        bad_scoped.is_empty(),
        "scoped layers=['In2.Cu'] should ignore F.Cu stubs: {bad_scoped:?}"
    );

    // Actual In2.Cu mismatch IS still caught when layers = ["In2.Cu"].
    let mut bad_in2 = scoped;
    bad_in2.tracks[2].width = um(60.0);
    bad_in2.tracks[3].width = um(60.0);
    let mut ir_bad_in2 = BoardIr::from_spec(&bad_in2).unwrap();
    fill_zones(&mut ir_bad_in2);
    let in2_errs: Vec<_> = check_board_drc(&ir_bad_in2)
        .violations
        .into_iter()
        .filter(|v| v.kind == ViolationKind::ImpedanceMismatch)
        .collect();
    assert_eq!(in2_errs.len(), 1);
    assert_eq!(in2_errs[0].layer, "In2.Cu");

    // 5. Unscoped DiffPairRule (layers = []) with ref_layers = ["In3.Cu"]: F.Cu escapes ignore non-adjacent In3.Cu and resolve In1.Cu.
    let mut unscoped = spec;
    let (tracks_u, vias_u) = make_tracks(w_fcu, w_in2_in3);
    unscoped.tracks = tracks_u;
    unscoped.vias = vias_u;
    unscoped.constraints.diff_pairs.push(DiffPairRule {
        name: "DP_U".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_nm: Some(w_in2_in3),
        gap_nm: Some(gap),
        target_zdiff_ohm: Some(100.0),
        zdiff_tolerance_pct: Some(5.0),
        layers: vec![],
        ref_layers: vec!["In3.Cu".into()],
        check_ref_plane: true,
        ..Default::default()
    });
    let mut ir_unscoped = BoardIr::from_spec(&unscoped).unwrap();
    fill_zones(&mut ir_unscoped);
    let rep_unscoped = check_board_drc(&ir_unscoped);
    let bad_unscoped: Vec<_> = rep_unscoped
        .violations
        .iter()
        .filter(|v| {
            matches!(
                v.kind,
                ViolationKind::ImpedanceMismatch | ViolationKind::PlaneSplitCrossing
            )
        })
        .collect();
    assert!(
        bad_unscoped.is_empty(),
        "unscoped F.Cu escape should resolve adjacent In1.Cu instead of In3.Cu: {bad_unscoped:?}"
    );

    // Mismatch on In2.Cu against In3.Cu is still caught when layers = [].
    let mut bad_unscoped = unscoped;
    bad_unscoped.tracks[2].width = um(60.0);
    bad_unscoped.tracks[3].width = um(60.0);
    let mut ir_bad_u = BoardIr::from_spec(&bad_unscoped).unwrap();
    fill_zones(&mut ir_bad_u);
    let u_errs: Vec<_> = check_board_drc(&ir_bad_u)
        .violations
        .into_iter()
        .filter(|v| v.kind == ViolationKind::ImpedanceMismatch)
        .collect();
    assert_eq!(u_errs.len(), 1);
    assert_eq!(u_errs[0].layer, "In2.Cu");
}

#[test]
fn diff_pair_layers_validation_serde_subcircuit_and_cli() {
    let base = six_layer_imp_spec("dp_layers_val");

    let mut bad_layer = base.clone();
    bad_layer.constraints.diff_pairs.push(DiffPairRule {
        name: "DP".into(),
        pos_net: "P".into(),
        neg_net: "N".into(),
        layers: vec!["NoSuch.Cu".into()],
        ..Default::default()
    });
    assert!(BoardIr::from_spec(&bad_layer).is_err());

    let mut self_ref = base.clone();
    self_ref.constraints.diff_pairs.push(DiffPairRule {
        name: "DP".into(),
        pos_net: "P".into(),
        neg_net: "N".into(),
        layers: vec!["In2.Cu".into()],
        ref_layers: vec!["In2.Cu".into()],
        ..Default::default()
    });
    assert!(BoardIr::from_spec(&self_ref).is_err());

    let mut untrimmed = base.clone();
    untrimmed.constraints.diff_pairs.push(DiffPairRule {
        name: "DP".into(),
        pos_net: "P".into(),
        neg_net: "N".into(),
        layers: vec![" In2.Cu ".into()],
        ..Default::default()
    });
    assert!(BoardIr::from_spec(&untrimmed).is_err());

    // TOML/JSON roundtrip and subcircuit expansion preserve DiffPairRule.layers.
    let mut rt_spec = base.clone();
    rt_spec.constraints.diff_pairs.push(DiffPairRule {
        name: "DP_SL".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_nm: Some(um(150.0)),
        gap_nm: Some(um(150.0)),
        target_zdiff_ohm: Some(100.0),
        layers: vec!["In2.Cu".into()],
        ref_layers: vec!["In1.Cu".into(), "In3.Cu".into()],
        check_ref_plane: true,
        ..Default::default()
    });
    let toml_text = boardc::ir::render_spec_toml(&rt_spec).unwrap();
    let from_toml: BoardSpec = toml::from_str(&toml_text).unwrap();
    assert_eq!(from_toml.constraints.diff_pairs[0].layers, vec!["In2.Cu"]);
    let json_text = serde_json::to_string(&rt_spec).unwrap();
    let from_json: BoardSpec = serde_json::from_str(&json_text).unwrap();
    assert_eq!(from_json.constraints.diff_pairs[0].layers, vec!["In2.Cu"]);

    let mut sub_spec = base;
    sub_spec.subcircuits.insert(
        "LINK".into(),
        SubcircuitSpec {
            ports: vec!["P".into(), "N".into()],
            constraints: boardc::ir::Constraints {
                diff_pairs: vec![DiffPairRule {
                    name: "PAIR".into(),
                    pos_net: "P".into(),
                    neg_net: "N".into(),
                    layers: vec!["In2.Cu".into()],
                    ref_layers: vec!["In1.Cu".into(), "In3.Cu".into()],
                    ..Default::default()
                }],
                ..Default::default()
            },
            ..Default::default()
        },
    );
    sub_spec.instances.push(SubcircuitInstance {
        subcircuit: "LINK".into(),
        prefix: "CH0".into(),
        ports: BTreeMap::from([
            ("P".into(), "LANE0_P".into()),
            ("N".into(), "LANE0_N".into()),
        ]),
        ..Default::default()
    });
    let sub_ir = BoardIr::from_spec(&sub_spec).unwrap();
    assert_eq!(sub_ir.constraints.diff_pairs[0].layers, vec!["In2.Cu"]);

    // CLI `boardc impedance --diff-pair` defaults target_layers to rule.layers when --layer is omitted.
    let dir = temp_dir("cli_dp_layers");
    let spec_path = dir.join("board.json");
    fs::write(&spec_path, serde_json::to_string_pretty(&rt_spec).unwrap()).unwrap();
    let bin = env!("CARGO_BIN_EXE_boardc");
    let out = Command::new(bin)
        .args([
            "impedance",
            spec_path.to_str().unwrap(),
            "--diff-pair",
            "DP_SL",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let res: Vec<ImpedanceResult> = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(res.len(), 1);
    assert_eq!(res[0].layer, "In2.Cu");
    assert_eq!(res[0].ref_layers, vec!["In1.Cu", "In3.Cu"]);
}

#[test]
fn roast_dual_stripline_unscoped_refs_and_split_detection() {
    let mut spec = BoardSpec {
        name: "dual_sl".into(),
        size_nm: Some([mm(40.0), mm(30.0)]),
        layers: vec![
            layer("F.Cu", LayerKind::Signal, Some(Side::Top), Some(35_000)),
            layer("In1.Cu", LayerKind::Plane, None, Some(17_500)),
            layer("In2.Cu", LayerKind::Signal, None, Some(17_500)),
            layer("In3.Cu", LayerKind::Signal, None, Some(17_500)),
            layer("In4.Cu", LayerKind::Plane, None, Some(17_500)),
            layer("B.Cu", LayerKind::Signal, Some(Side::Bottom), Some(35_000)),
        ],
        stackup: Stackup {
            thickness_nm: 1_600_000,
            dielectric_nm: vec![150_000, 150_000, 150_000, 150_000, 150_000],
            dielectric_er: vec![4.5],
            dielectric_loss_tangent: vec![0.02],
            ..Default::default()
        },
        pours: vec![
            PourSpec {
                name: "GND_IN1".into(),
                net: "GND".into(),
                layer: "In1.Cu".into(),
                outline: rect_outline(mm(1.0), mm(1.0), mm(39.0), mm(29.0)),
                remove_islands: false,
                ..Default::default()
            },
            PourSpec {
                name: "PWR_IN4".into(),
                net: "3V3".into(),
                layer: "In4.Cu".into(),
                outline: rect_outline(mm(1.0), mm(1.0), mm(39.0), mm(29.0)),
                remove_islands: false,
                ..Default::default()
            },
        ],
        ..Default::default()
    };
    let refs_raw = vec!["In1.Cu".into(), "In4.Cu".into()];
    spec.constraints.impedance.push(ImpedanceRule {
        name: "SL50".into(),
        nets: vec!["SIG".into()],
        net_class: None,
        target_ohm: 50.0,
        tolerance_pct: 5.0,
        layers: vec![],
        ref_layers: refs_raw.clone(),
        check_ref_plane: true,
    });

    let base_ir = BoardIr::from_spec(&spec).unwrap();
    let eff = effective_rule_refs(&base_ir, "In2.Cu", true, &refs_raw);
    assert_eq!(eff, vec!["In1.Cu", "In4.Cu"]);
    let geom = resolve_layer_geometry(&base_ir, "In2.Cu", &eff, false).unwrap();
    assert_eq!(geom.topology, TransmissionTopology::OffsetStripline);
    assert_eq!(geom.ref_layers, vec!["In1.Cu", "In4.Cu"]);

    let w_dual = solve_width_for_target(&base_ir, "In2.Cu", 50.0, None, &eff, false).unwrap();
    let w_single =
        solve_width_for_target(&base_ir, "In2.Cu", 50.0, None, &["In1.Cu".into()], false).unwrap();
    assert!((w_dual - w_single).abs() > 10_000);

    spec.tracks.push(Track {
        net: "SIG".into(),
        layer: "In2.Cu".into(),
        a: Pt::new(mm(5.0), mm(15.0)),
        b: Pt::new(mm(25.0), mm(15.0)),
        width: w_dual,
        locked: true,
    });
    let mut ir_ok = BoardIr::from_spec(&spec).unwrap();
    fill_zones(&mut ir_ok);
    let errs_ok: Vec<_> = check_board_drc(&ir_ok)
        .violations
        .into_iter()
        .filter(|v| {
            matches!(
                v.kind,
                ViolationKind::ImpedanceMismatch | ViolationKind::PlaneSplitCrossing
            )
        })
        .collect();
    assert!(errs_ok.is_empty(), "expected 0 errors: {errs_ok:?}");

    let mut wrong_w = spec.clone();
    wrong_w.tracks[0].width = w_single;
    let mut ir_wrong = BoardIr::from_spec(&wrong_w).unwrap();
    fill_zones(&mut ir_wrong);
    assert!(
        check_board_drc(&ir_wrong)
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::ImpedanceMismatch)
    );

    let mut split_in4 = spec;
    split_in4.pours[1].outline = rect_outline(mm(1.0), mm(1.0), mm(14.8), mm(29.0));
    split_in4.pours.push(PourSpec {
        name: "PWR_IN4_R".into(),
        net: "5V".into(),
        layer: "In4.Cu".into(),
        outline: rect_outline(mm(15.2), mm(1.0), mm(39.0), mm(29.0)),
        remove_islands: false,
        ..Default::default()
    });
    let mut ir_split = BoardIr::from_spec(&split_in4).unwrap();
    fill_zones(&mut ir_split);
    let splits: Vec<_> = check_board_drc(&ir_split)
        .violations
        .into_iter()
        .filter(|v| v.kind == ViolationKind::PlaneSplitCrossing)
        .collect();
    assert_eq!(splits.len(), 1, "expected In4.Cu split: {splits:?}");
    assert_eq!(splits[0].item_b.as_deref(), Some("plane:In4.Cu"));
}

#[test]
fn roast_overlapping_layers_and_ref_layers_no_self_reference() {
    let mut spec = BoardSpec {
        name: "overlap_refs".into(),
        size_nm: Some([mm(40.0), mm(30.0)]),
        layers: vec![
            layer("F.Cu", LayerKind::Signal, Some(Side::Top), Some(35_000)),
            layer("B.Cu", LayerKind::Signal, Some(Side::Bottom), Some(35_000)),
        ],
        stackup: Stackup {
            thickness_nm: 1_600_000,
            dielectric_nm: vec![1_530_000],
            dielectric_er: vec![4.5],
            dielectric_loss_tangent: vec![0.02],
            ..Default::default()
        },
        pours: vec![
            PourSpec {
                name: "GND_BOT_L".into(),
                net: "GND".into(),
                layer: "B.Cu".into(),
                outline: rect_outline(mm(1.0), mm(1.0), mm(19.0), mm(29.0)),
                remove_islands: false,
                ..Default::default()
            },
            PourSpec {
                name: "GND_TOP_R".into(),
                net: "GND".into(),
                layer: "F.Cu".into(),
                outline: rect_outline(mm(21.0), mm(1.0), mm(39.0), mm(29.0)),
                remove_islands: false,
                ..Default::default()
            },
        ],
        ..Default::default()
    };
    let tmp_ir = BoardIr::from_spec(&spec).unwrap();
    let w_se =
        solve_width_for_target(&tmp_ir, "F.Cu", 50.0, None, &["B.Cu".into()], false).unwrap();
    let gap = um(200.0);
    let w_dp =
        solve_width_for_target(&tmp_ir, "F.Cu", 100.0, Some(gap), &["B.Cu".into()], false).unwrap();

    spec.tracks = vec![
        Track {
            net: "SIG".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(2.0), mm(8.0)),
            b: Pt::new(mm(18.0), mm(8.0)),
            width: w_se,
            locked: true,
        },
        Track {
            net: "SIG".into(),
            layer: "B.Cu".into(),
            a: Pt::new(mm(22.0), mm(8.0)),
            b: Pt::new(mm(38.0), mm(8.0)),
            width: w_se,
            locked: true,
        },
        Track {
            net: "DP_P".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(2.0), mm(18.0)),
            b: Pt::new(mm(18.0), mm(18.0)),
            width: w_dp,
            locked: true,
        },
        Track {
            net: "DP_N".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(2.0), mm(18.0) + w_dp + gap),
            b: Pt::new(mm(18.0), mm(18.0) + w_dp + gap),
            width: w_dp,
            locked: true,
        },
        Track {
            net: "DP_P".into(),
            layer: "B.Cu".into(),
            a: Pt::new(mm(22.0), mm(18.0)),
            b: Pt::new(mm(38.0), mm(18.0)),
            width: w_dp,
            locked: true,
        },
        Track {
            net: "DP_N".into(),
            layer: "B.Cu".into(),
            a: Pt::new(mm(22.0), mm(18.0) + w_dp + gap),
            b: Pt::new(mm(38.0), mm(18.0) + w_dp + gap),
            width: w_dp,
            locked: true,
        },
    ];
    let both = vec!["F.Cu".into(), "B.Cu".into()];
    spec.constraints.impedance.push(ImpedanceRule {
        name: "SE_LAP".into(),
        nets: vec!["SIG".into()],
        net_class: None,
        target_ohm: 50.0,
        tolerance_pct: 5.0,
        layers: both.clone(),
        ref_layers: both.clone(),
        check_ref_plane: true,
    });
    spec.constraints.diff_pairs.push(DiffPairRule {
        name: "DP_LAP".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_nm: Some(w_dp),
        gap_nm: Some(gap),
        target_zdiff_ohm: Some(100.0),
        zdiff_tolerance_pct: Some(5.0),
        layers: both.clone(),
        ref_layers: both,
        check_ref_plane: true,
        ..Default::default()
    });
    let mut ir = BoardIr::from_spec(&spec).unwrap();
    fill_zones(&mut ir);
    let bad: Vec<_> = check_board_drc(&ir)
        .violations
        .into_iter()
        .filter(|v| {
            matches!(
                v.kind,
                ViolationKind::ImpedanceMismatch | ViolationKind::PlaneSplitCrossing
            )
        })
        .collect();
    assert!(bad.is_empty(), "unexpected self-ref DRC errors: {bad:?}");
}

#[test]
fn roast_stacked_hdi_microvia_and_pofv_via_in_pad_plane_hops() {
    let mut hdi = six_layer_imp_spec("hdi_hop");
    hdi.pours.extend([
        PourSpec {
            name: "VDD18_L".into(),
            net: "VDD_1V8_IO".into(),
            layer: "In3.Cu".into(),
            outline: rect_outline(mm(1.0), mm(1.0), mm(14.8), mm(29.0)),
            remove_islands: false,
            ..Default::default()
        },
        PourSpec {
            name: "VDDCORE_R".into(),
            net: "VDDCORE".into(),
            layer: "In3.Cu".into(),
            outline: rect_outline(mm(15.2), mm(1.0), mm(39.0), mm(29.0)),
            remove_islands: false,
            ..Default::default()
        },
    ]);
    hdi.constraints.impedance.push(ImpedanceRule {
        name: "SL50".into(),
        nets: vec!["SIG".into()],
        net_class: None,
        target_ohm: 50.0,
        tolerance_pct: 20.0,
        layers: vec!["In2.Cu".into()],
        ref_layers: vec!["In1.Cu".into(), "In3.Cu".into()],
        check_ref_plane: true,
    });
    hdi.tracks = vec![
        Track {
            net: "SIG".into(),
            layer: "In2.Cu".into(),
            a: Pt::new(mm(4.0), mm(15.0)),
            b: Pt::new(mm(12.0), mm(15.0)),
            width: um(150.0),
            locked: true,
        },
        Track {
            net: "SIG".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(12.0), mm(15.0)),
            b: Pt::new(mm(18.0), mm(15.0)),
            width: um(200.0),
            locked: true,
        },
        Track {
            net: "SIG".into(),
            layer: "In2.Cu".into(),
            a: Pt::new(mm(18.0), mm(15.0)),
            b: Pt::new(mm(28.0), mm(15.0)),
            width: um(150.0),
            locked: true,
        },
    ];
    hdi.vias = vec![
        Via {
            net: "SIG".into(),
            pos: Pt::new(mm(12.0), mm(15.0)),
            diameter: um(250.0),
            drill: um(100.0),
            layers: ("In2.Cu".into(), "In1.Cu".into()),
            locked: true,
            tented: true,
        },
        Via {
            net: "SIG".into(),
            pos: Pt::new(mm(12.0), mm(15.0)),
            diameter: um(250.0),
            drill: um(100.0),
            layers: ("In1.Cu".into(), "F.Cu".into()),
            locked: true,
            tented: true,
        },
        Via {
            net: "SIG".into(),
            pos: Pt::new(mm(18.0), mm(15.0)),
            diameter: um(250.0),
            drill: um(100.0),
            layers: ("F.Cu".into(), "In1.Cu".into()),
            locked: true,
            tented: true,
        },
        Via {
            net: "SIG".into(),
            pos: Pt::new(mm(18.0), mm(15.0)),
            diameter: um(250.0),
            drill: um(100.0),
            layers: ("In1.Cu".into(), "In2.Cu".into()),
            locked: true,
            tented: true,
        },
    ];
    let mut ir_hdi = BoardIr::from_spec(&hdi).unwrap();
    fill_zones(&mut ir_hdi);
    let hdi_splits: Vec<_> = check_board_drc(&ir_hdi)
        .violations
        .into_iter()
        .filter(|v| v.kind == ViolationKind::PlaneSplitCrossing)
        .collect();
    assert_eq!(hdi_splits.len(), 1, "stacked microvia hop: {hdi_splits:?}");
    assert_eq!(hdi_splits[0].item_b.as_deref(), Some("plane:In3.Cu"));

    let mut pofv = hdi;
    pofv.stackup.pofv = true;
    pofv.footprints.insert(
        "SMD_PAD".into(),
        FootprintSpec::Custom {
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
            courtyard: vec![],
            graphics: vec![],
            keepouts: vec![],
            models: vec![],
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    pofv.placements.push(Placement {
        refdes: "U1".into(),
        footprint: "SMD_PAD".into(),
        pos: Pt::new(mm(12.0), mm(15.0)),
        pin_nets: BTreeMap::from([("1".into(), "SIG".into())]),
        ..Default::default()
    });
    // F.Cu bridge exits pad edge at x=12.5mm (> 200um away from x=12.0mm via edge) -> only pad bridges them.
    pofv.tracks[1].a = Pt::new(mm(12.5), mm(15.0));
    pofv.vias = vec![
        Via {
            net: "SIG".into(),
            pos: Pt::new(mm(12.0), mm(15.0)),
            diameter: um(300.0),
            drill: um(150.0),
            layers: ("F.Cu".into(), "In2.Cu".into()),
            locked: true,
            tented: true,
        },
        Via {
            net: "SIG".into(),
            pos: Pt::new(mm(18.0), mm(15.0)),
            diameter: um(300.0),
            drill: um(150.0),
            layers: ("F.Cu".into(), "In2.Cu".into()),
            locked: true,
            tented: true,
        },
    ];
    let mut ir_pofv = BoardIr::from_spec(&pofv).unwrap();
    fill_zones(&mut ir_pofv);
    let pofv_splits: Vec<_> = check_board_drc(&ir_pofv)
        .violations
        .into_iter()
        .filter(|v| v.kind == ViolationKind::PlaneSplitCrossing)
        .collect();
    assert_eq!(pofv_splits.len(), 1, "POFV via-in-pad hop: {pofv_splits:?}");
    assert_eq!(pofv_splits[0].item_b.as_deref(), Some("plane:In3.Cu"));
}

#[test]
fn roast_direct_split_plus_via_hop_and_same_layer_t_junction() {
    // 1. Direct split A -> B on T0 followed by via-bridged hop to C on T2.
    let mut abc = six_layer_imp_spec("abc_hop");
    abc.pours.extend([
        PourSpec {
            name: "NET_A".into(),
            net: "A".into(),
            layer: "In3.Cu".into(),
            outline: rect_outline(mm(1.0), mm(1.0), mm(9.8), mm(29.0)),
            remove_islands: false,
            ..Default::default()
        },
        PourSpec {
            name: "NET_B".into(),
            net: "B".into(),
            layer: "In3.Cu".into(),
            outline: rect_outline(mm(10.2), mm(1.0), mm(19.8), mm(29.0)),
            remove_islands: false,
            ..Default::default()
        },
        PourSpec {
            name: "NET_C".into(),
            net: "C".into(),
            layer: "In3.Cu".into(),
            outline: rect_outline(mm(20.2), mm(1.0), mm(39.0), mm(29.0)),
            remove_islands: false,
            ..Default::default()
        },
    ]);
    abc.constraints.impedance.push(ImpedanceRule {
        name: "SL50".into(),
        nets: vec!["SIG".into()],
        net_class: None,
        target_ohm: 50.0,
        tolerance_pct: 20.0,
        layers: vec!["In2.Cu".into()],
        ref_layers: vec!["In1.Cu".into(), "In3.Cu".into()],
        check_ref_plane: true,
    });
    abc.tracks = vec![
        Track {
            net: "SIG".into(),
            layer: "In2.Cu".into(),
            a: Pt::new(mm(4.0), mm(15.0)),
            b: Pt::new(mm(16.0), mm(15.0)),
            width: um(150.0),
            locked: true,
        },
        Track {
            net: "SIG".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(16.0), mm(15.0)),
            b: Pt::new(mm(24.0), mm(15.0)),
            width: um(200.0),
            locked: true,
        },
        Track {
            net: "SIG".into(),
            layer: "In2.Cu".into(),
            a: Pt::new(mm(24.0), mm(15.0)),
            b: Pt::new(mm(34.0), mm(15.0)),
            width: um(150.0),
            locked: true,
        },
    ];
    abc.vias = vec![
        Via {
            net: "SIG".into(),
            pos: Pt::new(mm(16.0), mm(15.0)),
            diameter: um(450.0),
            drill: um(200.0),
            layers: ("F.Cu".into(), "B.Cu".into()),
            locked: true,
            tented: true,
        },
        Via {
            net: "SIG".into(),
            pos: Pt::new(mm(24.0), mm(15.0)),
            diameter: um(450.0),
            drill: um(200.0),
            layers: ("F.Cu".into(), "B.Cu".into()),
            locked: true,
            tented: true,
        },
    ];
    let mut ir_abc = BoardIr::from_spec(&abc).unwrap();
    fill_zones(&mut ir_abc);
    let abc_splits: Vec<_> = check_board_drc(&ir_abc)
        .violations
        .into_iter()
        .filter(|v| v.kind == ViolationKind::PlaneSplitCrossing)
        .collect();
    assert_eq!(abc_splits.len(), 2, "A->B + B->C: {abc_splits:?}");
    assert!(
        abc_splits
            .iter()
            .any(|v| v.message.contains("between A and B"))
    );
    assert!(abc_splits.iter().any(|v| {
        v.message
            .contains("from B to C across layer transition/via")
    }));

    // 2. Direct split A -> B at x=8mm + distant via-bridged hop B -> A at x=28mm.
    let mut aba = abc;
    aba.pours.truncate(1);
    aba.pours.extend([
        PourSpec {
            name: "NET_A_L".into(),
            net: "A".into(),
            layer: "In3.Cu".into(),
            outline: rect_outline(mm(1.0), mm(1.0), mm(7.8), mm(29.0)),
            remove_islands: false,
            ..Default::default()
        },
        PourSpec {
            name: "NET_B_M".into(),
            net: "B".into(),
            layer: "In3.Cu".into(),
            outline: rect_outline(mm(8.2), mm(1.0), mm(24.8), mm(29.0)),
            remove_islands: false,
            ..Default::default()
        },
        PourSpec {
            name: "NET_A_R".into(),
            net: "A".into(),
            layer: "In3.Cu".into(),
            outline: rect_outline(mm(25.2), mm(1.0), mm(39.0), mm(29.0)),
            remove_islands: false,
            ..Default::default()
        },
    ]);
    aba.tracks[1].b = Pt::new(mm(28.0), mm(15.0));
    aba.tracks[2].a = Pt::new(mm(28.0), mm(15.0));
    aba.vias[1].pos = Pt::new(mm(28.0), mm(15.0));
    let mut ir_aba = BoardIr::from_spec(&aba).unwrap();
    fill_zones(&mut ir_aba);
    let aba_splits: Vec<_> = check_board_drc(&ir_aba)
        .violations
        .into_iter()
        .filter(|v| v.kind == ViolationKind::PlaneSplitCrossing)
        .collect();
    assert_eq!(aba_splits.len(), 2, "A->B + distant B->A: {aba_splits:?}");
    assert!(
        aba_splits
            .iter()
            .any(|v| v.message.contains("between A and B"))
    );
    assert!(
        aba_splits
            .iter()
            .any(|v| v.message.contains("across layer transition/via")
                && v.pos_nm == Pt::new(mm(28.0), mm(15.0)))
    );

    // 3. Same-layer T-junction over an unexempt void (no vias, launch pad on T1) -> no via-hop duplicate.
    let mut tj = four_layer_jlc_spec("t_junc");
    tj.footprints.insert(
        "SMD_P".into(),
        FootprintSpec::Custom {
            pads: vec![PadDef {
                name: "1".into(),
                kind: PadKind::Smd,
                shape: PadShape::Rect {
                    width: mm(0.8),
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
            courtyard: vec![],
            graphics: vec![],
            keepouts: vec![],
            models: vec![],
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    tj.placements.push(Placement {
        refdes: "U1".into(),
        footprint: "SMD_P".into(),
        pos: Pt::new(mm(4.0), mm(15.0)),
        pin_nets: BTreeMap::from([("1".into(), "SIG".into())]),
        ..Default::default()
    });
    tj.pours = vec![
        PourSpec {
            name: "GND_L".into(),
            net: "GND".into(),
            layer: "In1.Cu".into(),
            outline: rect_outline(mm(1.0), mm(1.0), mm(14.5), mm(29.0)),
            remove_islands: false,
            ..Default::default()
        },
        PourSpec {
            name: "PWR_R".into(),
            net: "3V3".into(),
            layer: "In1.Cu".into(),
            outline: rect_outline(mm(15.5), mm(1.0), mm(39.0), mm(29.0)),
            remove_islands: false,
            ..Default::default()
        },
    ];
    tj.tracks = vec![
        Track {
            net: "SIG".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(4.0), mm(15.0)),
            b: Pt::new(mm(15.0), mm(15.0)),
            width: um(350.0),
            locked: true,
        },
        Track {
            net: "SIG".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(15.0), mm(15.0)),
            b: Pt::new(mm(28.0), mm(15.0)),
            width: um(350.0),
            locked: true,
        },
        Track {
            net: "SIG".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(15.0), mm(15.0)),
            b: Pt::new(mm(15.0), mm(22.0)),
            width: um(350.0),
            locked: true,
        },
    ];
    tj.constraints.impedance.push(ImpedanceRule {
        name: "SIG50".into(),
        nets: vec!["SIG".into()],
        net_class: None,
        target_ohm: 50.0,
        tolerance_pct: 10.0,
        layers: vec!["F.Cu".into()],
        ref_layers: vec!["In1.Cu".into()],
        check_ref_plane: true,
    });
    let mut ir_tj = BoardIr::from_spec(&tj).unwrap();
    fill_zones(&mut ir_tj);
    let tj_splits: Vec<_> = check_board_drc(&ir_tj)
        .violations
        .into_iter()
        .filter(|v| v.kind == ViolationKind::PlaneSplitCrossing)
        .collect();
    assert!(!tj_splits.is_empty());
    assert!(
        !tj_splits
            .iter()
            .any(|v| v.message.contains("across layer transition/via")),
        "unexpected via-hop duplicate on same-layer T-junction: {tj_splits:?}"
    );
}

#[test]
fn roast_cli_unscoped_diff_pair_and_overlapping_ref_layer() {
    let mut spec = six_layer_imp_spec("cli_dp_roast");
    spec.constraints.diff_pairs = vec![
        DiffPairRule {
            name: "DP_U".into(),
            pos_net: "DP_P".into(),
            neg_net: "DP_N".into(),
            width_nm: Some(um(150.0)),
            gap_nm: Some(um(150.0)),
            target_zdiff_ohm: Some(100.0),
            layers: vec![],
            ref_layers: vec!["In3.Cu".into()],
            ..Default::default()
        },
        DiffPairRule {
            name: "DP_LAP".into(),
            pos_net: "LP_P".into(),
            neg_net: "LP_N".into(),
            width_nm: Some(um(150.0)),
            gap_nm: Some(um(150.0)),
            target_zdiff_ohm: Some(100.0),
            layers: vec!["F.Cu".into(), "F.Cu".into(), "B.Cu".into()],
            ref_layers: vec!["F.Cu".into(), "B.Cu".into()],
            ..Default::default()
        },
        DiffPairRule {
            name: "DP_ONLY_F".into(),
            pos_net: "OF_P".into(),
            neg_net: "OF_N".into(),
            width_nm: Some(um(150.0)),
            gap_nm: Some(um(150.0)),
            target_zdiff_ohm: Some(100.0),
            layers: vec!["F.Cu".into()],
            ..Default::default()
        },
    ];
    let dir = temp_dir("cli_roast_dp");
    let spec_path = dir.join("board.json");
    fs::write(&spec_path, serde_json::to_string_pretty(&spec).unwrap()).unwrap();
    let bin = env!("CARGO_BIN_EXE_boardc");

    // 1. Unscoped DP_U: F.Cu resolves In1.Cu (shielded from In3.Cu), In2.Cu keeps In3.Cu.
    let out_u = Command::new(bin)
        .args([
            "impedance",
            spec_path.to_str().unwrap(),
            "--diff-pair",
            "DP_U",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_u.status.success(),
        "{}",
        String::from_utf8_lossy(&out_u.stderr)
    );
    let res_u: Vec<ImpedanceResult> = serde_json::from_slice(&out_u.stdout).unwrap();
    let f_res = res_u.iter().find(|r| r.layer == "F.Cu").unwrap();
    assert_eq!(f_res.ref_layers, vec!["In1.Cu"]);
    let in2_res = res_u.iter().find(|r| r.layer == "In2.Cu").unwrap();
    assert_eq!(in2_res.ref_layers, vec!["In3.Cu"]);

    // 2. Overlapping layers & ref_layers deduplicates and skips self-reference cleanly.
    let out_lap = Command::new(bin)
        .args([
            "impedance",
            spec_path.to_str().unwrap(),
            "--diff-pair",
            "DP_LAP",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_lap.status.success(),
        "{}",
        String::from_utf8_lossy(&out_lap.stderr)
    );
    let res_lap: Vec<ImpedanceResult> = serde_json::from_slice(&out_lap.stdout).unwrap();
    assert_eq!(res_lap.len(), 2);
    assert_eq!(res_lap[0].layer, "F.Cu");
    assert_eq!(res_lap[0].ref_layers, vec!["B.Cu"]);
    assert_eq!(res_lap[1].layer, "B.Cu");
    assert_eq!(res_lap[1].ref_layers, vec!["F.Cu"]);

    // 3. --diff-pair DP_LAP --ref-layer F.Cu filters F.Cu out cleanly.
    let out_filt = Command::new(bin)
        .args([
            "impedance",
            spec_path.to_str().unwrap(),
            "--diff-pair",
            "DP_LAP",
            "--ref-layer",
            "F.Cu",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_filt.status.success(),
        "{}",
        String::from_utf8_lossy(&out_filt.stderr)
    );
    let res_filt: Vec<ImpedanceResult> = serde_json::from_slice(&out_filt.stdout).unwrap();
    assert_eq!(res_filt.len(), 1);
    assert_eq!(res_filt[0].layer, "B.Cu");
    assert_eq!(res_filt[0].ref_layers, vec!["F.Cu"]);

    // 4. --diff-pair DP_ONLY_F --ref-layer F.Cu errors cleanly when no layers remain.
    let out_empty = Command::new(bin)
        .args([
            "impedance",
            spec_path.to_str().unwrap(),
            "--diff-pair",
            "DP_ONLY_F",
            "--ref-layer",
            "F.Cu",
        ])
        .output()
        .unwrap();
    assert!(!out_empty.status.success());
}
