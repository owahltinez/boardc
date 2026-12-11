use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use boardc::fab::{
    AssemblyPreset, CplFootprintMap, FabManifest, FabOptions, check_cpl_footprints,
    load_cpl_footprints,
};
use boardc::ir::{
    BoardIr, BoardSpec, FootprintSpec, PadDef, PadKind, PadShape, Placement, Pt, Side, mm,
};

struct TmpDir(PathBuf);

impl TmpDir {
    fn new(name: &str) -> Self {
        let dir =
            std::env::temp_dir().join(format!("boardc_cpl_check_{name}_{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        Self(dir)
    }

    fn join(&self, name: &str) -> PathBuf {
        self.0.join(name)
    }
}

impl Drop for TmpDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

type PadCoord<'a> = (&'a str, [f64; 2]);

fn fp_map(entries: &[(&str, &[PadCoord<'_>])]) -> CplFootprintMap {
    entries
        .iter()
        .map(|&(lcsc, pads)| {
            (
                lcsc.to_string(),
                pads.iter().map(|&(p, xy)| (p.to_string(), xy)).collect(),
            )
        })
        .collect()
}

fn sot23_fp(pin_count: usize) -> FootprintSpec {
    FootprintSpec::Sot23 {
        pin_count,
        height_nm: None,
        cpl_offset_nm: None,
        via_at_smd: None,
        pin_types: BTreeMap::new(),
        pin_names: BTreeMap::new(),
    }
}

fn custom_fp(pads: Vec<PadDef>, cpl_offset_nm: Option<Pt>) -> FootprintSpec {
    FootprintSpec::Custom {
        pads,
        courtyard: Vec::new(),
        graphics: Vec::new(),
        keepouts: Vec::new(),
        models: Vec::new(),
        height_nm: None,
        cpl_offset_nm,
        via_at_smd: None,
        pin_types: BTreeMap::new(),
        pin_names: BTreeMap::new(),
    }
}

fn place(refdes: &str, fp: &str, x_mm: f64, y_mm: f64, lcsc: &str) -> Placement {
    Placement {
        refdes: refdes.into(),
        footprint: fp.into(),
        pos: Pt::new(mm(x_mm), mm(y_mm)),
        lcsc: Some(lcsc.into()),
        ..Default::default()
    }
}

fn make_board(footprints: BTreeMap<String, FootprintSpec>, placements: Vec<Placement>) -> BoardIr {
    let spec = BoardSpec {
        name: "cpl_check_test".into(),
        size_nm: Some([mm(40.0), mm(30.0)]),
        footprints,
        placements,
        ..Default::default()
    };
    BoardIr::from_spec(&spec).unwrap()
}

fn smd_pad(name: &str, x_mm: f64, y_mm: f64, shape: PadShape, rot_deg: f64) -> PadDef {
    PadDef {
        name: name.into(),
        kind: PadKind::Smd,
        shape,
        pos: Pt::new(mm(x_mm), mm(y_mm)),
        rot_deg,
        drill_nm: None,
        drill_size_nm: None,
        layers: vec!["F.Cu".into(), "F.Mask".into(), "F.Paste".into()],
        mask_margin_nm: None,
        paste_margin_nm: None,
    }
}

fn smd_rect_pad(name: &str, x_mm: f64, y_mm: f64, w_mm: f64, h_mm: f64) -> PadDef {
    smd_pad(
        name,
        x_mm,
        y_mm,
        PadShape::Rect {
            width: mm(w_mm),
            height: mm(h_mm),
        },
        0.0,
    )
}

fn write_json(dir: &TmpDir, name: &str, body: &str) -> PathBuf {
    let path = dir.join(name);
    fs::write(&path, body).unwrap();
    path
}

fn load_json_err(dir: &TmpDir, name: &str, body: &str) -> String {
    let path = write_json(dir, name, body);
    load_cpl_footprints(Path::new(&path)).unwrap_err()
}

#[test]
fn fab_cpl_check_sot23_bl_vs_br_sot23_3_preset_and_led_polarity() {
    let footprints = BTreeMap::from([
        ("SOT23_5".into(), sot23_fp(5)),
        ("SOT23_3".into(), sot23_fp(3)),
        (
            "LED_0603".into(),
            FootprintSpec::Chip2Pin {
                package: "0603".into(),
                height_nm: None,
                cpl_offset_nm: None,
                via_at_smd: None,
                pin_types: BTreeMap::new(),
                pin_names: BTreeMap::new(),
            },
        ),
    ]);
    let refs = fp_map(&[
        // Real JLCPCB -BL SOT-23-5 (C963430): pin 1 bottom-left, pin 4 top-right.
        ("C963430", &[("1", [-0.95, -1.15]), ("4", [0.95, 1.15])]),
        // Real JLCPCB -BR SOT-23-5 (C2869847): pin 1 bottom-right, needs +270 deg offset.
        ("C2869847", &[("1", [1.10, -0.95]), ("4", [-1.10, 0.95])]),
        // SOT-23-3 -BR vs -BL to confirm --cpl-preset-offsets still depends on the LCSC part.
        ("C_SOT3_BR", &[("1", [1.10, -0.95]), ("3", [-1.10, 0.0])]),
        ("C_SOT3_BL", &[("1", [-0.95, -1.10]), ("3", [0.0, 1.10])]),
        // C2286 LED mapped by function to chip2_pin (board pad 1 = cathode -X, pad 2 = anode +X).
        ("C2286", &[("1", [-0.75, 0.0]), ("2", [0.75, 0.0])]),
    ]);

    // -BL C963430 passes at 0 deg offset across rotations; -BR C2869847 fails at 0 deg and passes at +270 deg.
    for rot_deg in [0.0, 90.0, 180.0, 270.0] {
        let mut pl_bl = place("U1", "SOT23_5", 15.0, 12.0, "C963430");
        pl_bl.rot_deg = rot_deg;
        let board_bl = make_board(footprints.clone(), vec![pl_bl]);
        check_cpl_footprints(&board_bl, &FabOptions::default(), &refs).unwrap();

        let mut pl_br = place("U2", "SOT23_5", 25.0, 12.0, "C2869847");
        pl_br.rot_deg = rot_deg;
        let mut board_br = make_board(footprints.clone(), vec![pl_br]);
        let err = check_cpl_footprints(&board_br, &FabOptions::default(), &refs).unwrap_err();
        assert!(err.contains("U2 (C2869847) pad '1'"), "{err}");
        assert!(err.contains("U2 (C2869847) pad '4'"), "{err}");

        board_br.placements[0].cpl_rotation_offset_deg = 270.0;
        check_cpl_footprints(&board_br, &FabOptions::default(), &refs).unwrap();
    }

    // SOT-23-3: JLCPCB preset offsets align -BR but break -BL; non-JLCPCB presets never apply +270 deg.
    let board_sot3_br = make_board(
        footprints.clone(),
        vec![place("Q1", "SOT23_3", 10.0, 10.0, "C_SOT3_BR")],
    );
    let board_sot3_bl = make_board(
        footprints.clone(),
        vec![place("Q2", "SOT23_3", 10.0, 10.0, "C_SOT3_BL")],
    );
    let jlcpcb_on = FabOptions {
        cpl_preset: Some(AssemblyPreset::Jlcpcb),
        cpl_preset_offsets: Some(true),
        ..Default::default()
    };
    let pcbway_on = FabOptions {
        cpl_preset: Some(AssemblyPreset::Pcbway),
        cpl_preset_offsets: Some(true),
        ..Default::default()
    };
    assert!(check_cpl_footprints(&board_sot3_br, &FabOptions::default(), &refs).is_err());
    check_cpl_footprints(&board_sot3_br, &jlcpcb_on, &refs).unwrap();
    assert!(check_cpl_footprints(&board_sot3_br, &pcbway_on, &refs).is_err());

    check_cpl_footprints(&board_sot3_bl, &FabOptions::default(), &refs).unwrap();
    assert!(check_cpl_footprints(&board_sot3_bl, &jlcpcb_on, &refs).is_err());
    check_cpl_footprints(&board_sot3_bl, &pcbway_on, &refs).unwrap();

    // C2286 LED functional polarity passes at 0 deg and fails if reversed to 180 deg.
    let mut board_led = make_board(
        footprints,
        vec![place("D1", "LED_0603", 20.0, 10.0, "C2286")],
    );
    check_cpl_footprints(&board_led, &FabOptions::default(), &refs).unwrap();
    board_led.placements[0].cpl_rotation_offset_deg = 180.0;
    assert!(check_cpl_footprints(&board_led, &FabOptions::default(), &refs).is_err());
}

#[test]
fn fab_cpl_check_bottom_rotations_with_rotation_and_origin_offsets() {
    // Footprint whose library origin sits at (+0.50, -0.70) mm in local frame and rotated +90 deg (-BR -> +270 deg).
    let off = Pt::new(mm(0.50), mm(-0.70));
    let fp_with_off = |cpl_offset_nm| {
        BTreeMap::from([(
            "ASYM".into(),
            custom_fp(
                vec![
                    // p_fp = off + R_ccw(270) * p_lib: p_lib1=(1.10,-0.95) -> (-0.45,-1.80)
                    smd_rect_pad("1", -0.45, -1.80, 0.50, 0.80),
                    // p_lib2=(-0.80,1.20) -> (1.70,0.10)
                    smd_rect_pad("2", 1.70, 0.10, 0.50, 0.80),
                ],
                cpl_offset_nm,
            ),
        )])
    };
    let refs = fp_map(&[("C_ASYM", &[("1", [1.10, -0.95]), ("2", [-0.80, 1.20])])]);

    for rot_deg in [0.0, 90.0, 180.0, 270.0, 45.0] {
        let mut pl = place("U1", "ASYM", 20.0, 15.0, "C_ASYM");
        pl.rot_deg = rot_deg;
        pl.side = Side::Bottom;
        pl.cpl_rotation_offset_deg = 270.0;
        let mut board = make_board(fp_with_off(Some(off)), vec![pl]);
        check_cpl_footprints(&board, &FabOptions::default(), &refs)
            .unwrap_or_else(|e| panic!("bottom rot {rot_deg} failed unexpectedly: {e}"));

        // Wrong cpl_rotation_offset_deg fails.
        board.placements[0].cpl_rotation_offset_deg = 0.0;
        assert!(
            check_cpl_footprints(&board, &FabOptions::default(), &refs).is_err(),
            "bottom rot {rot_deg} should fail with wrong rotation offset"
        );

        // Wrong cpl_offset_nm (overridden to zero) fails even with right rotation offset.
        board.placements[0].cpl_rotation_offset_deg = 270.0;
        board.placements[0].cpl_offset_nm = Some(Pt::new(0, 0));
        assert!(
            check_cpl_footprints(&board, &FabOptions::default(), &refs).is_err(),
            "bottom rot {rot_deg} should fail with zeroed origin offset"
        );
    }
}

#[test]
fn fab_cpl_check_usb4110_origin_offset_and_bga_tolerance_and_split_pads() {
    // USB4110-style connector whose library center is shifted (0, +1.43) mm from footprint origin.
    let usb_fp = |cpl_offset_nm| {
        custom_fp(
            vec![
                smd_rect_pad("A1", -2.75, 3.00, 0.60, 1.10),
                smd_rect_pad("B1", 2.75, 3.00, 0.60, 1.10),
            ],
            cpl_offset_nm,
        )
    };
    let usb_refs = fp_map(&[("C_USB4110", &[("A1", [-2.75, 1.57]), ("B1", [2.75, 1.57])])]);

    let mut pl_j1 = place("J1", "USB4110", 20.0, 10.0, "C_USB4110");
    pl_j1.rot_deg = 90.0;
    let mut board = make_board(
        BTreeMap::from([("USB4110".into(), usb_fp(None))]),
        vec![pl_j1],
    );
    let err = check_cpl_footprints(&board, &FabOptions::default(), &usb_refs).unwrap_err();
    assert!(err.contains("J1 (C_USB4110) pad 'A1'"), "{err}");
    assert!(err.contains("J1 (C_USB4110) pad 'B1'"), "{err}");

    board.footprints.get_mut("USB4110").unwrap().cpl_offset_nm = Some(Pt::new(0, mm(1.43)));
    check_cpl_footprints(&board, &FabOptions::default(), &usb_refs).unwrap();

    // 0.4 mm pitch BGA: 0.10 mm tolerance passes, 1-pitch (0.40 mm) shift fails.
    let bga_board = make_board(
        BTreeMap::from([(
            "BGA4".into(),
            FootprintSpec::Bga {
                rows: 4,
                cols: 4,
                pitch_nm: mm(0.4),
                ball_dia_nm: Some(mm(0.25)),
                pad_dia_nm: None,
                mask_margin_nm: None,
                paste_margin_nm: None,
                height_nm: None,
                cpl_offset_nm: None,
                via_at_smd: None,
                pin_types: BTreeMap::new(),
                pin_names: BTreeMap::new(),
            },
        )]),
        vec![place("U_BGA", "BGA4", 15.0, 15.0, "C_BGA")],
    );
    // Ball A1 is at (-0.60, +0.60) mm with pad dia 0.20 mm (radius 0.10 mm).
    let bga_near = fp_map(&[("C_BGA", &[("A1", [-0.60, 0.80])])]);
    check_cpl_footprints(&bga_board, &FabOptions::default(), &bga_near).unwrap();
    let bga_shifted = fp_map(&[("C_BGA", &[("A1", [-0.20, 0.60])])]);
    assert!(check_cpl_footprints(&bga_board, &FabOptions::default(), &bga_shifted).is_err());

    // Split pads sharing one pad_name pass if pred lands on ANY matching pad.
    let split_board = make_board(
        BTreeMap::from([(
            "SPLIT".into(),
            custom_fp(
                vec![
                    smd_rect_pad("EP", -1.0, 0.0, 0.8, 0.8),
                    smd_rect_pad("EP", 1.0, 0.0, 0.8, 0.8),
                ],
                None,
            ),
        )]),
        vec![place("U_EP", "SPLIT", 10.0, 10.0, "C_SPLIT")],
    );
    check_cpl_footprints(
        &split_board,
        &FabOptions::default(),
        &fp_map(&[("C_SPLIT", &[("EP", [1.0, 0.0])])]),
    )
    .unwrap();
    assert!(
        check_cpl_footprints(
            &split_board,
            &FabOptions::default(),
            &fp_map(&[("C_SPLIT", &[("EP", [0.0, 0.0])])]),
        )
        .is_err()
    );
}

#[test]
fn fab_cpl_check_rotated_oval_poly_pads_and_npth_exclusion() {
    let oval_pad = smd_pad(
        "1",
        0.0,
        0.0,
        PadShape::Oval {
            width: mm(2.0),
            height: mm(0.4),
        },
        90.0,
    );
    let poly_pad = smd_pad(
        "2",
        0.0,
        0.0,
        PadShape::Poly {
            verts: vec![
                Pt::new(mm(0.0), mm(0.0)),
                Pt::new(mm(2.0), mm(0.0)),
                Pt::new(mm(2.0), mm(0.5)),
                Pt::new(mm(0.5), mm(0.5)),
                Pt::new(mm(0.5), mm(2.0)),
                Pt::new(mm(0.0), mm(2.0)),
            ],
        },
        0.0,
    );
    let npth_pad = |name: &str, x_mm: f64, y_mm: f64| PadDef {
        name: name.into(),
        kind: PadKind::Npth,
        shape: PadShape::Circle { diameter: mm(2.0) },
        pos: Pt::new(mm(x_mm), mm(y_mm)),
        rot_deg: 0.0,
        drill_nm: Some(mm(1.5)),
        drill_size_nm: None,
        layers: Vec::new(),
        mask_margin_nm: None,
        paste_margin_nm: None,
    };
    let mut pl = place("U_SHAPES", "SHAPES", 20.0, 15.0, "C_SHAPES");
    pl.rot_deg = 90.0;
    let board = make_board(
        BTreeMap::from([(
            "SHAPES".into(),
            custom_fp(
                vec![
                    oval_pad,
                    poly_pad,
                    npth_pad("H1", 0.0, 0.0),
                    npth_pad("P1", 0.0, 0.0),
                    smd_rect_pad("P1", 3.0, 0.0, 0.6, 0.6),
                ],
                None,
            ),
        )]),
        vec![pl],
    );

    // Rotated Oval spans Y in [-1, 1]; L-shaped Poly includes (1.5, 0.25) and excludes (1.5, 1.5); NPTH P1 is ignored.
    check_cpl_footprints(
        &board,
        &FabOptions::default(),
        &fp_map(&[(
            "C_SHAPES",
            &[("1", [0.0, 0.85]), ("2", [1.5, 0.25]), ("P1", [3.0, 0.0])],
        )]),
    )
    .unwrap();
    assert!(
        check_cpl_footprints(
            &board,
            &FabOptions::default(),
            &fp_map(&[("C_SHAPES", &[("1", [0.85, 0.0])])]),
        )
        .is_err()
    );
    assert!(
        check_cpl_footprints(
            &board,
            &FabOptions::default(),
            &fp_map(&[("C_SHAPES", &[("2", [1.5, 1.5])])]),
        )
        .is_err()
    );
    let err_npth_only = check_cpl_footprints(
        &board,
        &FabOptions::default(),
        &fp_map(&[("C_SHAPES", &[("H1", [0.0, 0.0])])]),
    )
    .unwrap_err();
    assert!(
        err_npth_only.contains("pad 'H1': pad not found"),
        "{err_npth_only}"
    );
    assert!(
        check_cpl_footprints(
            &board,
            &FabOptions::default(),
            &fp_map(&[("C_SHAPES", &[("P1", [0.0, 0.0])])]),
        )
        .is_err()
    );
}

#[test]
fn fab_cpl_check_filters_validation_and_collects_all_mismatches() {
    let footprints = BTreeMap::from([("SOT23_5".into(), sot23_fp(5))]);
    let mut pl_dnp = place("U_DNP", "SOT23_5", 20.0, 10.0, "c2869847");
    pl_dnp.dnp = true;
    let mut pl_excl = place("U_EXCL", "SOT23_5", 25.0, 10.0, "C2869847");
    pl_excl.exclude_from_pos = true;
    let mut board = make_board(
        footprints,
        vec![
            place("U_OK_CASE", "SOT23_5", 10.0, 10.0, "  c963430 "),
            place("U_UNKNOWN", "SOT23_5", 15.0, 10.0, "C_UNLISTED"),
            pl_dnp,
            pl_excl,
        ],
    );
    let refs = fp_map(&[
        (" C963430 ", &[("1", [-0.95, -1.15])]),
        ("C2869847", &[("1", [1.10, -0.95])]),
    ]);

    // Case-insensitive + trimmed LCSC matches; unknown, DNP, and exclude_from_pos are skipped.
    check_cpl_footprints(&board, &FabOptions::default(), &refs).unwrap();
    let lower_refs = fp_map(&[("c963430", &[("1", [-0.95, -1.15])])]);
    check_cpl_footprints(&board, &FabOptions::default(), &lower_refs).unwrap();

    // Enabling cpl_include_dnp checks U_DNP (lowercase "c2869847" matches "C2869847"), while U_EXCL stays skipped.
    let err_dnp = check_cpl_footprints(
        &board,
        &FabOptions {
            cpl_include_dnp: Some(true),
            ..Default::default()
        },
        &refs,
    )
    .unwrap_err();
    assert!(err_dnp.contains("U_DNP (C2869847)"), "{err_dnp}");
    assert!(!err_dnp.contains("U_EXCL"), "{err_dnp}");

    // Collects ALL mismatches across multiple placements and missing pad names in one error.
    board
        .placements
        .push(place("U_BAD1", "SOT23_5", 12.0, 20.0, "c2869847"));
    board
        .placements
        .push(place("U_BAD2", "SOT23_5", 22.0, 20.0, "C_MISSING_PAD"));
    let multi_refs = fp_map(&[
        ("C2869847", &[("1", [1.10, -0.95]), ("4", [-1.10, 0.95])]),
        ("C_MISSING_PAD", &[("99", [0.0, 0.0])]),
    ]);
    let multi_err = check_cpl_footprints(&board, &FabOptions::default(), &multi_refs).unwrap_err();
    assert!(multi_err.contains("3 mismatches"), "{multi_err}");
    assert!(
        multi_err.contains("U_BAD1 (C2869847) pad '1'"),
        "{multi_err}"
    );
    assert!(
        multi_err.contains("U_BAD1 (C2869847) pad '4'"),
        "{multi_err}"
    );
    assert!(
        multi_err.contains("U_BAD2 (C_MISSING_PAD) pad '99': pad not found on footprint 'SOT23_5'"),
        "{multi_err}"
    );
    assert!(multi_err.contains("cpl_rot=0.00 deg"), "{multi_err}");

    // Empty maps, duplicate keys, non-finite, out-of-bounds, and blank keys are rejected.
    for bad in [
        fp_map(&[]),
        fp_map(&[("C963430", &[])]),
        fp_map(&[
            ("C963430", &[("1", [0.0, 0.0])]),
            ("c963430", &[("1", [1.0, 0.0])]),
        ]),
        fp_map(&[("C963430", &[("1", [0.0, 0.0]), (" 1 ", [1.0, 0.0])])]),
        fp_map(&[("C963430", &[("1", [f64::NAN, 0.0])])]),
        fp_map(&[("C963430", &[("1", [0.0, f64::INFINITY])])]),
        fp_map(&[("C963430", &[("1", [0.0, f64::NEG_INFINITY])])]),
        fp_map(&[("C963430", &[("1", [2_000.0, 0.0])])]),
        fp_map(&[("   ", &[("1", [0.0, 0.0])])]),
        fp_map(&[("C963430", &[(" ", [0.0, 0.0])])]),
    ] {
        assert!(check_cpl_footprints(&board, &FabOptions::default(), &bad).is_err());
    }

    let tmp = TmpDir::new("bad_json");
    assert!(load_json_err(&tmp, "empty.json", "{}").contains("empty"));
    assert!(load_json_err(&tmp, "empty_pads.json", r#"{ "C1": {} }"#).contains("empty pad map"));
    assert!(
        load_json_err(
            &tmp,
            "dup_lcsc_exact.json",
            r#"{ "C1": { "1": [0.0, 0.0] }, "C1": { "1": [1.0, 0.0] } }"#
        )
        .contains("duplicate LCSC key 'C1'")
    );
    assert!(
        load_json_err(
            &tmp,
            "dup_lcsc_case.json",
            r#"{ "C1": { "1": [0.0, 0.0] }, " c1 ": { "1": [1.0, 0.0] } }"#
        )
        .contains("duplicate LCSC key 'C1'")
    );
    assert!(
        load_json_err(
            &tmp,
            "dup_pad_exact.json",
            r#"{ "C1": { "1": [0.0, 0.0], "1": [1.0, 0.0] } }"#
        )
        .contains("duplicate pad '1'")
    );
    assert!(
        load_json_err(
            &tmp,
            "dup_pad_ws.json",
            r#"{ "C1": { "1": [0.0, 0.0], " 1 ": [1.0, 0.0] } }"#
        )
        .contains("duplicate pad '1'")
    );
    assert!(
        load_json_err(&tmp, "huge.json", r#"{ "C963430": { "1": [1e20, 0.0] } }"#)
            .contains("exceeds")
    );
    let lower_path = write_json(
        &tmp,
        "lower.json",
        r#"{ "c963430": { " 1 ": [-0.95, -1.15] } }"#,
    );
    let loaded = load_cpl_footprints(&lower_path).unwrap();
    assert!(loaded.contains_key("C963430"));
    assert!(loaded["C963430"].contains_key("1"));
}

#[test]
fn fab_cpl_check_nonfinite_missing_footprint_and_i64_overflow() {
    let base = make_board(
        BTreeMap::from([("SOT23_5".into(), sot23_fp(5))]),
        vec![place("U1", "SOT23_5", 10.0, 10.0, "C963430")],
    );
    let refs = fp_map(&[("C963430", &[("1", [1.0, 0.0])])]);

    let mut bad_rot = base.clone();
    bad_rot.placements[0].rot_deg = f64::NAN;
    let err = check_cpl_footprints(&bad_rot, &FabOptions::default(), &refs).unwrap_err();
    assert!(err.contains("non-finite"), "{err}");

    let mut bad_off = base.clone();
    bad_off.placements[0].cpl_rotation_offset_deg = f64::INFINITY;
    let err = check_cpl_footprints(&bad_off, &FabOptions::default(), &refs).unwrap_err();
    assert!(err.contains("non-finite"), "{err}");

    let mut missing_fp = base.clone();
    missing_fp.placements[0].footprint = "NO_SUCH_FP".into();
    let err = check_cpl_footprints(&missing_fp, &FabOptions::default(), &refs).unwrap_err();
    assert!(err.contains("footprint 'NO_SUCH_FP' not found"), "{err}");

    let mut pad_ovf = base.clone();
    pad_ovf.placements[0].pos = Pt::new(i64::MAX - 10, 0);
    let err = check_cpl_footprints(&pad_ovf, &FabOptions::default(), &refs).unwrap_err();
    assert!(err.contains("overflows i64"), "{err}");

    let mut pose_ovf = base;
    pose_ovf.placements[0].pos = Pt::new(i64::MAX - 10, 0);
    pose_ovf.placements[0].cpl_offset_nm = Some(Pt::new(mm(1.0), 0));
    let err = check_cpl_footprints(&pose_ovf, &FabOptions::default(), &refs).unwrap_err();
    assert!(err.contains("overflows i64"), "{err}");
}

#[test]
fn fab_cpl_check_cli_pass_and_fail_without_writing_outputs() {
    let tmp = TmpDir::new("cli");
    let footprints = BTreeMap::from([("SOT23_5".into(), sot23_fp(5))]);
    let mut board = make_board(
        footprints,
        vec![
            place("U1", "SOT23_5", 12.0, 15.0, "C963430"),
            place("U2", "SOT23_5", 25.0, 15.0, "c2869847"),
        ],
    );
    let check_json = write_json(
        &tmp,
        "footprints.json",
        r#"{
  "C963430": { "1": [-0.95, -1.15], "4": [0.95, 1.15] },
  "C2869847": { "1": [1.10, -0.95], "4": [-1.10, 0.95] }
}"#,
    );

    // Failing case: U2 lacks +270 deg offset -> non-zero exit, clear stderr, no output dir written.
    let bad_board_path = tmp.join("bad.json");
    boardc::ir::save_board_json(&board, &bad_board_path).unwrap();
    let bad_out = tmp.join("fab_bad");
    let bad_res = Command::new(env!("CARGO_BIN_EXE_boardc"))
        .args([
            "fab",
            bad_board_path.to_str().unwrap(),
            "-o",
            bad_out.to_str().unwrap(),
            "--cpl-check",
            check_json.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(!bad_res.status.success(), "expected non-zero exit");
    let stderr = String::from_utf8_lossy(&bad_res.stderr);
    assert!(stderr.contains("CPL check failed"), "{stderr}");
    assert!(stderr.contains("U2 (C2869847) pad '1'"), "{stderr}");
    assert!(stderr.contains("cpl_rot=0.00 deg"), "{stderr}");
    assert!(
        !bad_out.exists(),
        "fab dir must not be written on CPL check failure"
    );

    // Passing case: fix U2 offset to +270 deg -> exit 0 and emits fab files.
    board.placements[1].cpl_rotation_offset_deg = 270.0;
    let ok_board_path = tmp.join("ok.json");
    boardc::ir::save_board_json(&board, &ok_board_path).unwrap();
    let ok_out = tmp.join("fab_ok");
    let ok_res = Command::new(env!("CARGO_BIN_EXE_boardc"))
        .args([
            "fab",
            ok_board_path.to_str().unwrap(),
            "-o",
            ok_out.to_str().unwrap(),
            "--cpl-check",
            check_json.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        ok_res.status.success(),
        "expected success, stderr: {}",
        String::from_utf8_lossy(&ok_res.stderr)
    );
    let man: FabManifest = serde_json::from_slice(&ok_res.stdout).unwrap();
    assert!(man.cpl_csv.exists());
}
