use std::collections::BTreeMap;
use std::fs;
use std::path::PathBuf;
use std::process::Command;

use boardc::drc::check_board_drc;
use boardc::fab::{FabOptions, export_fab, render_ipc356};
use boardc::ir::{
    BoardIr, BoardSpec, DiffPairRule, FootprintSpec, ImpedanceRule, LayerDef, LayerKind,
    MatchGroupRule, NetClass, Placement, PourSpec, Pt, Side, Track, Via, mm,
};
use boardc::panel::{PanelConfig, PanelMode, PanelReport, RailSides, panelize_board};
use boardc::step::{StepOptions, export_board_step};
use boardc::svg::{SvgOptions, SvgView, render_board_svg};
use boardc::verify::verify_fab_outputs;
use boardc::zones::fill_zones;

fn fresh_tmp_dir(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("boardc_panel_{name}_{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

fn sample_routed_board(two_sided: bool, l_shaped: bool) -> BoardIr {
    let mut footprints = BTreeMap::new();
    footprints.insert(
        "R_0603".into(),
        FootprintSpec::Chip2Pin {
            package: "0603".into(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
        },
    );
    let outline = if l_shaped {
        vec![
            Pt::new(0, 0),
            Pt::new(mm(24.0), 0),
            Pt::new(mm(24.0), mm(10.0)),
            Pt::new(mm(12.0), mm(10.0)),
            Pt::new(mm(12.0), mm(20.0)),
            Pt::new(0, mm(20.0)),
        ]
    } else {
        vec![
            Pt::new(0, 0),
            Pt::new(mm(24.0), 0),
            Pt::new(mm(24.0), mm(20.0)),
            Pt::new(0, mm(20.0)),
        ]
    };
    let mut placements = vec![
        Placement {
            refdes: "R1".into(),
            footprint: "R_0603".into(),
            value: "1k".into(),
            pos: Pt::new(mm(5.0), mm(5.0)),
            pin_nets: BTreeMap::from([("1".into(), "SIG".into()), ("2".into(), "GND".into())]),
            ..Default::default()
        },
        Placement {
            refdes: "R2".into(),
            footprint: "R_0603".into(),
            value: "1k".into(),
            pos: Pt::new(mm(5.0), mm(14.0)),
            pin_nets: BTreeMap::from([("1".into(), "SIG".into()), ("2".into(), "GND".into())]),
            ..Default::default()
        },
    ];
    if two_sided {
        placements.push(Placement {
            refdes: "R3".into(),
            footprint: "R_0603".into(),
            value: "1k".into(),
            pos: Pt::new(mm(18.0), mm(5.0)),
            side: Side::Bottom,
            pin_nets: BTreeMap::from([("1".into(), "SIG".into()), ("2".into(), "GND".into())]),
            ..Default::default()
        });
    }
    let mut tracks = vec![
        Track {
            net: "SIG".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(4.25), mm(5.0)),
            b: Pt::new(mm(4.25), mm(14.0)),
            width: mm(0.25),
            locked: false,
        },
        Track {
            net: "GND".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(5.75), mm(5.0)),
            b: Pt::new(mm(5.75), mm(14.0)),
            width: mm(0.25),
            locked: false,
        },
    ];
    let mut vias = Vec::new();
    if two_sided {
        vias.push(Via {
            net: "SIG".into(),
            pos: Pt::new(mm(11.0), mm(5.0)),
            diameter: mm(0.5),
            drill: mm(0.25),
            layers: ("F.Cu".into(), "B.Cu".into()),
            locked: false,
            tented: true,
        });
        vias.push(Via {
            net: "GND".into(),
            pos: Pt::new(mm(11.0), mm(7.0)),
            diameter: mm(0.5),
            drill: mm(0.25),
            layers: ("F.Cu".into(), "B.Cu".into()),
            locked: false,
            tented: true,
        });
        tracks.push(Track {
            net: "SIG".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(4.25), mm(5.0)),
            b: Pt::new(mm(4.25), mm(3.0)),
            width: mm(0.25),
            locked: false,
        });
        tracks.push(Track {
            net: "SIG".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(4.25), mm(3.0)),
            b: Pt::new(mm(11.0), mm(3.0)),
            width: mm(0.25),
            locked: false,
        });
        tracks.push(Track {
            net: "SIG".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(11.0), mm(3.0)),
            b: Pt::new(mm(11.0), mm(5.0)),
            width: mm(0.25),
            locked: false,
        });
        tracks.push(Track {
            net: "SIG".into(),
            layer: "B.Cu".into(),
            a: Pt::new(mm(11.0), mm(5.0)),
            b: Pt::new(mm(17.25), mm(5.0)),
            width: mm(0.25),
            locked: false,
        });
        tracks.push(Track {
            net: "GND".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(5.75), mm(5.0)),
            b: Pt::new(mm(5.75), mm(7.0)),
            width: mm(0.25),
            locked: false,
        });
        tracks.push(Track {
            net: "GND".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(5.75), mm(7.0)),
            b: Pt::new(mm(11.0), mm(7.0)),
            width: mm(0.25),
            locked: false,
        });
        tracks.push(Track {
            net: "GND".into(),
            layer: "B.Cu".into(),
            a: Pt::new(mm(11.0), mm(7.0)),
            b: Pt::new(mm(18.75), mm(7.0)),
            width: mm(0.25),
            locked: false,
        });
        tracks.push(Track {
            net: "GND".into(),
            layer: "B.Cu".into(),
            a: Pt::new(mm(18.75), mm(7.0)),
            b: Pt::new(mm(18.75), mm(5.0)),
            width: mm(0.25),
            locked: false,
        });
    }

    let spec = BoardSpec {
        name: "mini_unit".into(),
        outline,
        layers: vec![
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
        ],
        footprints,
        placements,
        pours: if l_shaped {
            Vec::new()
        } else {
            vec![PourSpec {
                name: "GND_BOT".into(),
                net: "GND".into(),
                layer: "B.Cu".into(),
                outline: vec![
                    Pt::new(0, 0),
                    Pt::new(mm(24.0), 0),
                    Pt::new(mm(24.0), mm(20.0)),
                    Pt::new(0, mm(20.0)),
                ],
                ..Default::default()
            }]
        },
        tracks,
        vias,
        ..Default::default()
    };
    let mut board = BoardIr::from_spec(&spec).unwrap();
    if !board.pours.is_empty() {
        fill_zones(&mut board);
    }
    board
}

#[test]
fn vscore_2x2_panel_passes_drc_fab_verify_svg_and_step() {
    let base = sample_routed_board(true, false);
    let (panel, rep) = panelize_board(&base, &PanelConfig::default()).unwrap();
    assert_eq!(rep.board_count, 4);
    assert_eq!(rep.vscore_lines, 4);
    assert_eq!(rep.tooling_hole_count, 4);
    assert_eq!(rep.fiducial_count, 6);

    let drc = check_board_drc(&panel);
    assert!(drc.passed, "panel DRC failed: {:?}", drc.violations);

    let dir = fresh_tmp_dir("vscore_fab");
    let man = export_fab(
        &panel,
        &dir,
        &FabOptions {
            zip: true,
            ipc356: true,
            ipc2581: true,
            assembly: true,
            step: true,
            ..Default::default()
        },
    )
    .unwrap();
    assert!(man.gerber_files.iter().any(|p| p.ends_with("V_Score.gbr")));
    let verify = verify_fab_outputs(&panel, &dir).unwrap();
    assert!(verify.passed, "verify failed: {:?}", verify.errors);

    let bom = fs::read_to_string(&man.bom_csv).unwrap();
    assert!(bom.contains(
        "1k,\"P1_R1,P1_R2,P1_R3,P2_R1,P2_R2,P2_R3,P3_R1,P3_R2,P3_R3,P4_R1,P4_R2,P4_R3\",R_0603,,,12"
    ));
    assert!(!bom.contains("PANEL_"));
    let cpl = fs::read_to_string(&man.cpl_csv).unwrap();
    assert!(cpl.contains("P1_R1,5.0000,10.0000,Top,0.00"));
    assert!(cpl.contains("P2_R1,29.0000,10.0000,Top,0.00"));
    assert!(!cpl.contains("PANEL_"));

    let ipc = render_ipc356(&panel).unwrap();
    assert!(ipc.contains("P1/GND"));
    assert!(ipc.contains("P2/GND"));

    let svg_top = render_board_svg(&panel, None, &SvgOptions::default());
    assert!(svg_top.contains("id=\"vscore\""));
    let svg_asm = render_board_svg(
        &panel,
        None,
        &SvgOptions {
            view: SvgView::AssemblyTop,
            ..Default::default()
        },
    );
    assert!(svg_asm.contains("id=\"vscore\""));

    let step_path = dir.join("check.step");
    let step_sum = export_board_step(&panel, &step_path, &StepOptions::default()).unwrap();
    assert_eq!(step_sum.board_solids, 1);
}

#[test]
fn tabs_panel_rail_modes_and_l_shaped_board_pass_drc_verify_and_step() {
    let rect_board = sample_routed_board(false, false);
    for rail_sides in [RailSides::TopBottom, RailSides::All, RailSides::None] {
        let cfg = PanelConfig {
            mode: PanelMode::Tabs,
            rail_sides,
            ..Default::default()
        };
        let (panel, rep) = panelize_board(&rect_board, &cfg).unwrap();
        assert!(rep.tab_count > 0);
        assert!(rep.mouse_bite_holes > 0);
        let drc = check_board_drc(&panel);
        assert!(
            drc.passed,
            "{rail_sides:?} DRC failed: {:?}",
            drc.violations
        );
        let dir = fresh_tmp_dir(&format!("tabs_{rail_sides:?}"));
        export_fab(&panel, &dir, &FabOptions::default()).unwrap();
        let verify = verify_fab_outputs(&panel, &dir).unwrap();
        assert!(
            verify.passed,
            "{rail_sides:?} verify failed: {:?}",
            verify.errors
        );
        let step_sum =
            export_board_step(&panel, &dir.join("p.step"), &StepOptions::default()).unwrap();
        assert_eq!(step_sum.board_solids, 1);
    }

    let l_board = sample_routed_board(false, true);
    let (l_panel, l_rep) = panelize_board(
        &l_board,
        &PanelConfig {
            mode: PanelMode::Tabs,
            rail_sides: RailSides::All,
            ..Default::default()
        },
    )
    .unwrap();
    assert!(l_rep.tab_count > 0);
    assert!(l_rep.mouse_bite_holes > 0);
    let drc = check_board_drc(&l_panel);
    assert!(drc.passed, "L-shape DRC failed: {:?}", drc.violations);
    let dir = fresh_tmp_dir("tabs_lshape");
    export_fab(&l_panel, &dir, &FabOptions::default()).unwrap();
    let verify = verify_fab_outputs(&l_panel, &dir).unwrap();
    assert!(verify.passed, "L-shape verify failed: {:?}", verify.errors);
}

#[test]
fn panel_validation_errors_and_cli_roundtrip() {
    let l_board = sample_routed_board(false, true);
    assert!(panelize_board(&l_board, &PanelConfig::default()).is_err());

    let rect_board = sample_routed_board(false, false);
    assert!(
        panelize_board(
            &rect_board,
            &PanelConfig {
                rows: 0,
                ..Default::default()
            }
        )
        .is_err()
    );
    assert!(
        panelize_board(
            &rect_board,
            &PanelConfig {
                spacing_nm: Some(mm(2.0)),
                mode: PanelMode::VScore,
                ..Default::default()
            }
        )
        .is_err()
    );
    assert!(
        panelize_board(
            &rect_board,
            &PanelConfig {
                mode: PanelMode::Tabs,
                rail_width_nm: mm(2.0),
                tooling_holes: true,
                tooling_hole_drill_nm: mm(2.0),
                ..Default::default()
            }
        )
        .is_err()
    );
    assert!(
        panelize_board(
            &rect_board,
            &PanelConfig {
                mode: PanelMode::Tabs,
                tab_width_nm: mm(0.8),
                ..Default::default()
            }
        )
        .is_err()
    );

    let dir = fresh_tmp_dir("cli_panel");
    let in_json = dir.join("unit.json");
    let panel_json = dir.join("panel.json");
    let fab_dir = dir.join("fab");
    boardc::ir::save_board_json(&rect_board, &in_json).unwrap();

    let out = Command::new(env!("CARGO_BIN_EXE_boardc"))
        .args([
            "panel",
            in_json.to_str().unwrap(),
            "-o",
            panel_json.to_str().unwrap(),
            "--rows",
            "2",
            "--cols",
            "2",
            "--mode",
            "tabs",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let rep: PanelReport = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(rep.board_count, 4);

    let fab_out = Command::new(env!("CARGO_BIN_EXE_boardc"))
        .args([
            "fab",
            panel_json.to_str().unwrap(),
            "-o",
            fab_dir.to_str().unwrap(),
            "--zip",
            "--ipc356",
            "--ipc2581",
        ])
        .output()
        .unwrap();
    assert!(
        fab_out.status.success(),
        "{}",
        String::from_utf8_lossy(&fab_out.stderr)
    );
    assert!(fab_dir.join("mini_unit_panel_2x2-gerbers.zip").exists());
    assert!(fab_dir.join("mini_unit_panel_2x2.ipc").exists());
    assert!(fab_dir.join("mini_unit_panel_2x2-ipc2581.xml").exists());
}

#[test]
fn panel_roast_regressions_cw_collinear_rails_mousebites_and_impedance() {
    assert_eq!(
        serde_json::to_string(&PanelMode::VScore).unwrap(),
        "\"vscore\""
    );
    assert_eq!(
        serde_json::from_str::<PanelMode>("\"v_score\"").unwrap(),
        PanelMode::VScore
    );

    let mut cw_board = sample_routed_board(false, false);
    cw_board.outline.reverse();
    let (cw_panel, cw_rep) = panelize_board(
        &cw_board,
        &PanelConfig {
            mode: PanelMode::Tabs,
            rail_sides: RailSides::All,
            ..Default::default()
        },
    )
    .unwrap();
    assert!(cw_rep.tab_count > 0);
    let drc = check_board_drc(&cw_panel);
    assert!(drc.passed, "CW tabs DRC failed: {:?}", drc.violations);

    let mut collinear = sample_routed_board(false, false);
    collinear.outline = vec![
        Pt::new(0, 0),
        Pt::new(mm(12.0), 0),
        Pt::new(mm(24.0), 0),
        Pt::new(mm(24.0), mm(20.0)),
        Pt::new(0, mm(20.0)),
    ];
    collinear.net_classes.insert(
        "HS".into(),
        NetClass {
            name: "HS".into(),
            track_width_nm: mm(0.2),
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
    collinear.constraints.impedance.push(ImpedanceRule {
        name: "HS_50".into(),
        nets: Vec::new(),
        net_class: Some("HS".into()),
        target_ohm: 50.0,
        tolerance_pct: 10.0,
        layers: vec!["F.Cu".into()],
        ref_layers: vec!["B.Cu".into()],
        check_ref_plane: false,
    });
    let (vs_panel, _) = panelize_board(&collinear, &PanelConfig::default()).unwrap();
    assert_eq!(vs_panel.constraints.impedance.len(), 1);

    let mut tiny = sample_routed_board(false, false);
    tiny.outline = vec![
        Pt::new(0, 0),
        Pt::new(mm(8.0), 0),
        Pt::new(mm(8.0), mm(8.0)),
        Pt::new(0, mm(8.0)),
    ];
    assert!(
        panelize_board(
            &tiny,
            &PanelConfig {
                rows: 1,
                cols: 1,
                mode: PanelMode::VScore,
                rail_sides: RailSides::TopBottom,
                tooling_holes: true,
                fiducials: true,
                ..Default::default()
            }
        )
        .is_err()
    );

    let rect_board = sample_routed_board(false, false);
    assert!(
        panelize_board(
            &rect_board,
            &PanelConfig {
                mode: PanelMode::Tabs,
                spacing_nm: Some(mm(1.0)),
                mouse_bite_drill_nm: mm(0.95),
                mouse_bite_pitch_nm: mm(1.2),
                tab_width_nm: mm(4.0),
                ..Default::default()
            }
        )
        .is_err()
    );
    assert!(
        panelize_board(
            &rect_board,
            &PanelConfig {
                mode: PanelMode::Tabs,
                spacing_nm: Some(mm(2.0)),
                mouse_bite_drill_nm: mm(0.85),
                mouse_bite_pitch_nm: mm(1.1),
                tab_width_nm: mm(1.5),
                ..Default::default()
            }
        )
        .is_err()
    );
}

#[test]
fn panelize_prefixes_flyby_match_group_refdes() {
    let mut board = sample_routed_board(false, false);
    board.constraints.match_groups.push(MatchGroupRule {
        name: "FB".into(),
        nets: vec!["SIG".into()],
        tolerance_nm: mm(1.0),
        target_nm: Some(mm(9.0)),
        from_refdes: Some("R1".into()),
        to_refdes: vec!["R2".into()],
    });
    board.constraints.diff_pairs.push(DiffPairRule {
        name: "USB".into(),
        pos_net: "SIG".into(),
        neg_net: "GND".into(),
        width_nm: Some(mm(0.25)),
        gap_nm: Some(mm(1.25)),
        max_skew_nm: Some(mm(0.5)),
        from_refdes: Some("R1".into()),
        to_refdes: vec!["R2".into()],
        ..Default::default()
    });
    let (panel, _) = panelize_board(
        &board,
        &PanelConfig {
            rows: 1,
            cols: 2,
            mode: PanelMode::VScore,
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(panel.constraints.match_groups.len(), 2);
    assert_eq!(panel.constraints.diff_pairs.len(), 2);
    for (i, prefix) in ["P1", "P2"].into_iter().enumerate() {
        let mg = &panel.constraints.match_groups[i];
        assert_eq!(mg.name, format!("{prefix}_FB"));
        assert_eq!(
            mg.from_refdes.as_deref(),
            Some(format!("{prefix}_R1").as_str())
        );
        assert_eq!(mg.to_refdes, vec![format!("{prefix}_R2")]);
        let dp = &panel.constraints.diff_pairs[i];
        assert_eq!(dp.name, format!("{prefix}_USB"));
        assert_eq!(
            dp.from_refdes.as_deref(),
            Some(format!("{prefix}_R1").as_str())
        );
        assert_eq!(dp.to_refdes, vec![format!("{prefix}_R2")]);
    }
    let drc = check_board_drc(&panel);
    assert!(drc.passed, "panel DRC failed: {:?}", drc.violations);
}
