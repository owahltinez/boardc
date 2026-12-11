use std::collections::BTreeMap;
use std::fs;
use std::io::{BufReader, ErrorKind};
use std::path::{Path, PathBuf};
use std::process::Command;

use boardc::drc::{Severity, Violation, ViolationKind, check_board_drc, cluster_hotspots};
use boardc::fab::{FabOptions, export_fab};
use boardc::footprints::chip_2pin;
use boardc::ir::{
    AutoRefdes, BoardIr, BoardSpec, DEFAULT_REFDES_HEIGHT_NM, DesignRules, FabConfig, FootprintDef,
    Graphic, MIN_REFDES_HEIGHT_NM, PadDef, PadKind, PadShape, Placement, Pt, Side,
    default_two_layer_stackup, mm, um,
};
use boardc::kicad_export::{export_kicad_pcb, render_kicad_pcb, render_kicad_pro};
use boardc::kicad_io::parse_kicad_pcb;
use boardc::pipeline::{BuildOptions, StageKind, compile_board};
use boardc::spec::validate_board_ir_pins;
use boardc::svg::{SvgOptions, render_board_svg};

struct TempDir(PathBuf);

impl TempDir {
    fn new(tag: &str) -> Self {
        let dir =
            std::env::temp_dir().join(format!("boardc_silk_text_{tag}_{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        Self(dir)
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn base_board() -> BoardIr {
    let spec = BoardSpec {
        name: "silk_text_stroke_test".into(),
        size_nm: Some([mm(40.0), mm(30.0)]),
        layers: default_two_layer_stackup(),
        ..Default::default()
    };
    BoardIr::from_spec(&spec).unwrap()
}

fn single_pad_fp(name: &str, graphics: Vec<Graphic>) -> FootprintDef {
    FootprintDef {
        name: name.into(),
        pads: vec![PadDef {
            name: "1".into(),
            kind: PadKind::Smd,
            shape: PadShape::Circle { diameter: mm(0.8) },
            pos: Pt::new(0, 0),
            rot_deg: 0.0,
            drill_nm: None,
            drill_size_nm: None,
            layers: vec!["F.Cu".into(), "F.Mask".into()],
            mask_margin_nm: None,
            paste_margin_nm: None,
        }],
        courtyard: vec![
            Pt::new(mm(-0.8), mm(-0.8)),
            Pt::new(mm(0.8), mm(-0.8)),
            Pt::new(mm(0.8), mm(0.8)),
            Pt::new(mm(-0.8), mm(0.8)),
        ],
        graphics,
        keepouts: Vec::new(),
        models: Vec::new(),
        height_nm: None,
        cpl_offset_nm: None,
        via_at_smd: None,
        pin_types: BTreeMap::new(),
        pin_labels: Default::default(),
    }
}

fn text_graphic(
    layer: &str,
    text: &str,
    x_mm: f64,
    y_mm: f64,
    height_nm: i64,
    stroke_nm: i64,
) -> Graphic {
    Graphic::Text {
        layer: layer.into(),
        text: text.into(),
        pos: Pt::new(mm(x_mm), mm(y_mm)),
        height_nm,
        stroke_nm,
        rot_deg: 0.0,
    }
}

fn viols_of_kind(board: &BoardIr, kind: ViolationKind) -> Vec<Violation> {
    check_board_drc(board)
        .violations
        .into_iter()
        .filter(|v| v.kind == kind)
        .collect()
}

fn silk_y_span_svg(svg: &str) -> f64 {
    let sec = svg
        .split("<g id=\"silkscreen\">")
        .nth(1)
        .unwrap_or("")
        .split("</g>")
        .next()
        .unwrap_or("");
    let attr = |line: &str, key: &str| -> f64 {
        let pat = format!("{key}=\"");
        let start = line.find(&pat).unwrap() + pat.len();
        let end = start + line[start..].find('"').unwrap();
        line[start..end].parse().unwrap()
    };
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for line in sec.lines().filter(|l| l.contains("<line ")) {
        for k in ["y1", "y2"] {
            let y = attr(line, k);
            lo = lo.min(y);
            hi = hi.max(y);
        }
    }
    hi - lo
}

fn silk_y_span_gerber(path: &Path) -> f64 {
    use gerber_types::{Command as GCmd, DCode, FunctionCode, Operation};
    let doc = gerber_parser::parse(BufReader::new(fs::File::open(path).unwrap())).unwrap();
    assert!(doc.errors().is_empty(), "{:?}", doc.errors());
    let (mut y, mut lo, mut hi) = (0.0_f64, f64::INFINITY, f64::NEG_INFINITY);
    for cmd in doc.commands() {
        if let GCmd::FunctionCode(FunctionCode::DCode(DCode::Operation(op))) = cmd {
            let prev_y = y;
            let coords = match op {
                Operation::Move(c) | Operation::Interpolate(c, _) | Operation::Flash(c) => c,
            };
            if let Some(cy) = coords.as_ref().and_then(|c| c.y) {
                y = f64::from(cy);
            }
            if matches!(op, Operation::Interpolate(_, _)) {
                lo = lo.min(prev_y).min(y);
                hi = hi.max(prev_y).max(y);
            }
        }
    }
    hi - lo
}

#[test]
fn validation_serde_and_kicad_pro_roundtrip() {
    let def = DesignRules::default();
    assert_eq!(def.min_silk_text_height_nm, None);
    assert_eq!(def.min_silk_stroke_nm, None);
    let def_json = serde_json::to_string(&def).unwrap();
    assert!(!def_json.contains("min_silk_text_height_nm"));
    assert!(!def_json.contains("min_silk_stroke_nm"));

    let def_fab = FabConfig::default();
    assert_eq!(def_fab.refdes_height_nm, DEFAULT_REFDES_HEIGHT_NM);
    let non_def_stroke = FabConfig {
        refdes_stroke_nm: 150_000,
        ..Default::default()
    };
    assert!(
        !serde_json::to_string(&non_def_stroke)
            .unwrap()
            .contains("refdes_height_nm")
    );

    let toml_src = r#"
name = "silk_rt"
size_nm = [20000000, 20000000]
[[layers]]
name = "F.Cu"
kind = "signal"
side = "top"
[rules]
min_silk_text_height_nm = 800000
min_silk_stroke_nm = 150000
[fab]
refdes_height_nm = 800000
refdes_stroke_nm = 150000
"#;
    let spec: BoardSpec = toml::from_str(toml_src).unwrap();
    let ir = BoardIr::from_spec(&spec).unwrap();
    assert_eq!(ir.rules.min_silk_text_height_nm, Some(800_000));
    assert_eq!(ir.rules.min_silk_stroke_nm, Some(150_000));
    assert_eq!(ir.fab.refdes_height_nm, 800_000);

    let ir_rt: BoardIr = serde_json::from_str(&serde_json::to_string(&ir).unwrap()).unwrap();
    assert_eq!(ir_rt.rules.min_silk_text_height_nm, Some(800_000));
    assert_eq!(ir_rt.rules.min_silk_stroke_nm, Some(150_000));
    assert_eq!(ir_rt.fab.refdes_height_nm, 800_000);

    let mut zero_spec = spec.clone();
    zero_spec.rules.min_silk_text_height_nm = Some(0);
    zero_spec.rules.min_silk_stroke_nm = Some(0);
    zero_spec.fab.refdes_height_nm = MIN_REFDES_HEIGHT_NM;
    assert!(BoardIr::from_spec(&zero_spec).is_ok());

    let mut bad_h = spec.clone();
    bad_h.rules.min_silk_text_height_nm = Some(-1);
    assert!(BoardIr::from_spec(&bad_h).is_err());
    let mut bad_s = spec.clone();
    bad_s.rules.min_silk_stroke_nm = Some(-5);
    assert!(BoardIr::from_spec(&bad_s).is_err());
    for bad_rh in [0, -1, 800, MIN_REFDES_HEIGHT_NM - 1] {
        let mut bad_fab = spec.clone();
        bad_fab.fab.refdes_height_nm = bad_rh;
        assert!(BoardIr::from_spec(&bad_fab).is_err(), "bad_rh={bad_rh}");
    }

    let mut bad_ir_h = ir.clone();
    bad_ir_h.rules.min_silk_text_height_nm = Some(-1);
    assert!(validate_board_ir_pins(&bad_ir_h, Path::new("mem.json")).is_err());
    let mut bad_ir_s = ir.clone();
    bad_ir_s.rules.min_silk_stroke_nm = Some(-10);
    assert!(validate_board_ir_pins(&bad_ir_s, Path::new("mem.json")).is_err());
    let mut bad_ir_rh = ir;
    bad_ir_rh.fab.refdes_height_nm = MIN_REFDES_HEIGHT_NM - 1;
    assert!(validate_board_ir_pins(&bad_ir_rh, Path::new("mem.json")).is_err());

    let pcb_src = render_kicad_pcb(&base_board());
    for (h_opt, s_opt) in [
        (None, None),
        (Some(0), None),
        (None, Some(0)),
        (Some(um(800.0)), Some(um(150.0))),
    ] {
        let mut b = base_board();
        b.rules.min_silk_text_height_nm = h_opt;
        b.rules.min_silk_stroke_nm = s_opt;
        let pro = render_kicad_pro(&b);
        let expect_h = if h_opt.is_some() { "error" } else { "ignore" };
        let expect_s = if s_opt.is_some() { "error" } else { "ignore" };
        assert!(pro.contains(&format!("\"text_height\": \"{expect_h}\"")));
        assert!(pro.contains(&format!("\"text_thickness\": \"{expect_s}\"")));
        assert_eq!(pro.contains("min_text_height"), h_opt.is_some());
        assert_eq!(pro.contains("min_text_thickness"), s_opt.is_some());
        let imp = parse_kicad_pcb(&pcb_src, Some(&pro)).unwrap();
        assert_eq!(imp.rules.min_silk_text_height_nm, h_opt);
        assert_eq!(imp.rules.min_silk_stroke_nm, s_opt);
    }

    // Stock KiCad templates ship with "warning" severities, which must not become Error rules.
    for (pro_json, exp_h, exp_s) in [
        (
            r#"{"board":{"design_settings":{"rule_severities":{"text_height":"warning","text_thickness":"warning"},"rules":{"min_text_height":0.8,"min_text_thickness":0.15}}}}"#,
            None,
            None,
        ),
        (
            r#"{"board":{"design_settings":{"rule_severities":{"text_height":"ignore","text_thickness":"ignore"},"rules":{"min_text_height":0.8,"min_text_thickness":0.15}}}}"#,
            None,
            None,
        ),
        (
            r#"{"board":{"design_settings":{"rules":{"min_text_height":0.8,"min_text_thickness":0.15}}}}"#,
            None,
            None,
        ),
        (
            r#"{"board":{"design_settings":{"rule_severities":{"text_height":"error","text_thickness":"error"},"rules":{"min_text_height":0.8,"min_text_thickness":0.15}}}}"#,
            Some(800_000),
            Some(150_000),
        ),
    ] {
        let imp = parse_kicad_pcb(&pcb_src, Some(pro_json)).unwrap();
        assert_eq!(imp.rules.min_silk_text_height_nm, exp_h, "{pro_json}");
        assert_eq!(imp.rules.min_silk_stroke_nm, exp_s, "{pro_json}");
    }
}

#[test]
fn issue_98_repro_board_graphics_text_only() {
    let mut b = base_board();
    let layers = [
        "F.SilkS",
        "F.Silk",
        "F.Silkscreen",
        "B.SilkS",
        "B.Silk",
        "B.Silkscreen",
    ];
    for (i, layer) in layers.iter().enumerate() {
        b.graphics.push(text_graphic(
            layer,
            &format!("L{i}"),
            5.0 + i as f64 * 4.0,
            10.0,
            550_000,
            140_000,
        ));
    }

    assert!(viols_of_kind(&b, ViolationKind::SilkTextHeight).is_empty());
    assert!(viols_of_kind(&b, ViolationKind::SilkStrokeWidth).is_empty());

    b.rules.min_silk_text_height_nm = Some(800_000);
    b.rules.min_silk_stroke_nm = Some(150_000);

    let h_viols = viols_of_kind(&b, ViolationKind::SilkTextHeight);
    let s_viols = viols_of_kind(&b, ViolationKind::SilkStrokeWidth);
    assert_eq!(h_viols.len(), 6);
    assert_eq!(s_viols.len(), 6);
    assert_eq!(
        serde_json::to_value(h_viols[0].kind).unwrap(),
        "silk_text_height"
    );
    assert_eq!(
        serde_json::to_value(s_viols[0].kind).unwrap(),
        "silk_stroke_width"
    );
    for v in h_viols.iter().chain(&s_viols) {
        assert_eq!(v.severity, Severity::Error);
        assert_eq!(v.item_b, None);
        assert!(v.layer == "F.SilkS" || v.layer == "B.SilkS");
    }
    assert!(
        h_viols
            .iter()
            .all(|v| v.measured_nm == 550_000 && v.required_nm == 800_000)
    );
    assert!(
        s_viols
            .iter()
            .all(|v| v.measured_nm == 140_000 && v.required_nm == 150_000)
    );
    let mut h_items: Vec<(&str, &str)> = h_viols
        .iter()
        .map(|v| (v.layer.as_str(), v.item_a.as_str()))
        .collect();
    h_items.sort();
    assert_eq!(
        h_items,
        vec![
            ("B.SilkS", "silk#3"),
            ("B.SilkS", "silk#4"),
            ("B.SilkS", "silk#5"),
            ("F.SilkS", "silk#0"),
            ("F.SilkS", "silk#1"),
            ("F.SilkS", "silk#2"),
        ]
    );

    // Exact thresholds pass, and whitespace, non-silk, and non-text silkscreen outlines are ignored.
    b.graphics = vec![
        text_graphic("F.SilkS", "OK", 10.0, 10.0, 800_000, 150_000),
        text_graphic("F.SilkS", "   ", 12.0, 10.0, 300_000, 50_000),
        text_graphic("F.Fab", "FAB", 14.0, 10.0, 400_000, 80_000),
        text_graphic("F.Cu", "CU", 16.0, 10.0, 400_000, 80_000),
        Graphic::Line {
            layer: "F.SilkS".into(),
            a: Pt::new(mm(2.0), mm(20.0)),
            b: Pt::new(mm(6.0), mm(20.0)),
            width: 120_000,
        },
        Graphic::Rect {
            layer: "F.SilkS".into(),
            min: Pt::new(mm(8.0), mm(20.0)),
            max: Pt::new(mm(10.0), mm(22.0)),
            width: 110_000,
            fill: false,
        },
        Graphic::Circle {
            layer: "B.SilkS".into(),
            center: Pt::new(mm(14.0), mm(20.0)),
            radius: mm(1.0),
            width: 100_000,
            fill: false,
        },
        Graphic::Poly {
            layer: "B.SilkS".into(),
            verts: vec![Pt::new(mm(18.0), mm(20.0)), Pt::new(mm(20.0), mm(22.0))],
            width: 90_000,
            fill: false,
        },
    ];
    assert!(viols_of_kind(&b, ViolationKind::SilkTextHeight).is_empty());
    assert!(viols_of_kind(&b, ViolationKind::SilkStrokeWidth).is_empty());
}

#[test]
fn auto_refdes_height_stroke_parametric_footprint_and_fab_outputs() {
    let mut b = base_board();
    b.rules.min_silk_text_height_nm = Some(800_000);
    b.rules.min_silk_stroke_nm = Some(150_000);
    b.fab.auto_refdes = AutoRefdes::Rotate;
    b.fab.refdes_stroke_nm = 120_000;

    let fp = single_pad_fp(
        "TEST_FP",
        vec![
            text_graphic("F.SilkS", "PIN1", 1.0, 2.0, 550_000, 140_000),
            Graphic::Line {
                layer: "F.Silk".into(),
                a: Pt::new(mm(-1.0), mm(-1.0)),
                b: Pt::new(mm(1.0), mm(-1.0)),
                width: 100_000,
            },
            Graphic::Circle {
                layer: "F.Silk".into(),
                center: Pt::new(mm(-1.5), mm(0.0)),
                radius: um(120.0),
                width: 100_000,
                fill: true,
            },
        ],
    );
    b.footprints.insert("TEST_FP".into(), fp);
    b.placements = vec![
        Placement {
            refdes: "U1".into(),
            footprint: "TEST_FP".into(),
            pos: Pt::new(mm(10.0), mm(10.0)),
            side: Side::Top,
            ..Default::default()
        },
        Placement {
            refdes: "U2".into(),
            footprint: "TEST_FP".into(),
            pos: Pt::new(mm(25.0), mm(15.0)),
            rot_deg: 90.0,
            side: Side::Bottom,
            ..Default::default()
        },
    ];

    let h_viols = viols_of_kind(&b, ViolationKind::SilkTextHeight);
    let mut h_got: Vec<(&str, &str, i64)> = h_viols
        .iter()
        .map(|v| (v.layer.as_str(), v.item_a.as_str(), v.measured_nm))
        .collect();
    h_got.sort();
    assert_eq!(
        h_got,
        vec![
            ("B.SilkS", "U2.refdes", 700_000),
            ("B.SilkS", "U2.silk#0", 550_000),
            ("F.SilkS", "U1.refdes", 700_000),
            ("F.SilkS", "U1.silk#0", 550_000),
        ]
    );
    // Bottom placement flips ly -> -ly then rotates +90 CCW: (1, 2) -> (1, -2) -> (2, 1).
    let u2_text_v = h_viols.iter().find(|v| v.item_a == "U2.silk#0").unwrap();
    assert_eq!(u2_text_v.pos_nm, Pt::new(mm(27.0), mm(16.0)));

    // Non-text outline silk#1 (100um) must not trigger SilkStrokeWidth; only text and refdes do.
    let s_viols = viols_of_kind(&b, ViolationKind::SilkStrokeWidth);
    let mut s_got: Vec<(&str, &str, i64)> = s_viols
        .iter()
        .map(|v| (v.layer.as_str(), v.item_a.as_str(), v.measured_nm))
        .collect();
    s_got.sort();
    assert_eq!(
        s_got,
        vec![
            ("B.SilkS", "U2.refdes", 120_000),
            ("B.SilkS", "U2.silk#0", 140_000),
            ("F.SilkS", "U1.refdes", 120_000),
            ("F.SilkS", "U1.silk#0", 140_000),
        ]
    );

    // Raising fab.refdes_height_nm and fab.refdes_stroke_nm clears refdes violations with auto_refdes enabled.
    b.fab.refdes_height_nm = 800_000;
    b.fab.refdes_stroke_nm = 150_000;
    assert!(
        viols_of_kind(&b, ViolationKind::SilkTextHeight)
            .iter()
            .all(|v| !v.item_a.ends_with(".refdes"))
    );
    assert!(
        viols_of_kind(&b, ViolationKind::SilkStrokeWidth)
            .iter()
            .all(|v| !v.item_a.ends_with(".refdes"))
    );

    // DNP placement suppresses auto-refdes checks while keeping explicit footprint silkscreen checks.
    b.fab.refdes_height_nm = DEFAULT_REFDES_HEIGHT_NM;
    b.fab.refdes_stroke_nm = 120_000;
    b.placements[0].dnp = true;
    let h_after_dnp = viols_of_kind(&b, ViolationKind::SilkTextHeight);
    assert!(h_after_dnp.iter().all(|v| v.item_a != "U1.refdes"));
    assert!(h_after_dnp.iter().any(|v| v.item_a == "U1.silk#0"));
    assert!(h_after_dnp.iter().any(|v| v.item_a == "U2.refdes"));

    b.fab.auto_refdes = AutoRefdes::Off;
    assert!(
        viols_of_kind(&b, ViolationKind::SilkTextHeight)
            .iter()
            .all(|v| !v.item_a.ends_with(".refdes"))
    );
    assert!(
        viols_of_kind(&b, ViolationKind::SilkStrokeWidth)
            .iter()
            .all(|v| !v.item_a.ends_with(".refdes"))
    );

    // Standard parametric chip_2pin("0805") has 0.12mm silk lines and must pass 0.80mm/0.15mm JLCPCB rules cleanly.
    let fp_0805 = chip_2pin("0805").unwrap();
    assert!(
        fp_0805
            .graphics
            .iter()
            .any(|g| matches!(g, Graphic::Line { width: 120_000, .. }))
    );
    let mut jlc = base_board();
    jlc.rules.min_silk_text_height_nm = Some(800_000);
    jlc.rules.min_silk_stroke_nm = Some(150_000);
    jlc.fab.auto_refdes = AutoRefdes::Rotate;
    jlc.fab.refdes_height_nm = 800_000;
    jlc.fab.refdes_stroke_nm = 150_000;
    jlc.footprints.insert("C_0805".into(), fp_0805);
    jlc.placements.push(Placement {
        refdes: "C1".into(),
        footprint: "C_0805".into(),
        pos: Pt::new(mm(20.0), mm(15.0)),
        ..Default::default()
    });
    assert!(check_board_drc(&jlc).violations.is_empty());

    // Gerber and SVG emission both scale auto-refdes geometry to fab.refdes_height_nm.
    let mut render_b = base_board();
    render_b.fab.refdes_height_nm = 800_000;
    render_b.fab.refdes_stroke_nm = 150_000;
    render_b
        .footprints
        .insert("P".into(), single_pad_fp("P", Vec::new()));
    render_b.placements.push(Placement {
        refdes: "F".into(),
        footprint: "P".into(),
        pos: Pt::new(mm(20.0), mm(15.0)),
        ..Default::default()
    });
    let svg = render_board_svg(&render_b, None, &SvgOptions::default());
    assert!((silk_y_span_svg(&svg) - 0.80).abs() < 0.01);
    let tmp = TempDir::new("refdes_height_fab");
    export_fab(&render_b, &tmp.0, &FabOptions::default()).unwrap();
    assert!((silk_y_span_gerber(&tmp.0.join("F_Silkscreen.gto")) - 0.80).abs() < 0.01);
}

#[test]
fn pipeline_cache_invalidation_and_hotspot_hints() {
    let dir = TempDir::new("cache");
    let cfg = BuildOptions {
        cache_dir: dir.0.join("cache"),
        ..Default::default()
    };

    let mut b = base_board();
    b.rules.min_silk_text_height_nm = Some(800_000);
    b.rules.min_silk_stroke_nm = Some(150_000);
    b.fab.refdes_stroke_nm = 120_000;
    b.footprints
        .insert("P".into(), single_pad_fp("P", Vec::new()));
    b.placements.push(Placement {
        refdes: "U1".into(),
        footprint: "P".into(),
        pos: Pt::new(mm(10.0), mm(10.0)),
        locked: true,
        ..Default::default()
    });

    let r1 = compile_board(b.clone(), &cfg).unwrap();
    let ref_vh = r1
        .drc
        .violations
        .iter()
        .find(|v| v.kind == ViolationKind::SilkTextHeight)
        .unwrap()
        .clone();
    let ref_vs = r1
        .drc
        .violations
        .iter()
        .find(|v| v.kind == ViolationKind::SilkStrokeWidth)
        .unwrap()
        .clone();
    assert!(
        cluster_hotspots(&[ref_vh], mm(2.0))[0]
            .action_hint
            .contains("fab.refdes_height_nm")
    );
    assert!(
        cluster_hotspots(&[ref_vs], mm(2.0))[0]
            .action_hint
            .contains("fab.refdes_stroke_nm")
    );

    b.fab.refdes_height_nm = 800_000;
    let r2 = compile_board(b.clone(), &cfg).unwrap();
    assert!(!r2.stage_hit(StageKind::Drc));
    assert!(
        !r2.drc
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::SilkTextHeight)
    );
    assert!(
        r2.drc
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::SilkStrokeWidth)
    );

    b.fab.refdes_stroke_nm = 150_000;
    let r3 = compile_board(b.clone(), &cfg).unwrap();
    assert!(!r3.stage_hit(StageKind::Drc));
    assert!(r3.drc.violations.is_empty());

    b.graphics.push(text_graphic(
        "F.SilkS", "TINY", 20.0, 15.0, 550_000, 140_000,
    ));
    let r4 = compile_board(b, &cfg).unwrap();
    assert!(!r4.stage_hit(StageKind::Drc));
    let vh = r4
        .drc
        .violations
        .iter()
        .find(|v| v.kind == ViolationKind::SilkTextHeight)
        .unwrap()
        .clone();
    let vs = r4
        .drc
        .violations
        .iter()
        .find(|v| v.kind == ViolationKind::SilkStrokeWidth)
        .unwrap()
        .clone();

    assert!(
        cluster_hotspots(&[vh], mm(2.0))[0]
            .action_hint
            .contains("text height")
    );
    assert!(
        cluster_hotspots(&[vs], mm(2.0))[0]
            .action_hint
            .contains("stroke width")
    );
}

#[test]
fn kicad_cli_enforces_exported_min_text_height_and_thickness() {
    let dir = TempDir::new("kicad_cli");
    let kicad_home = dir.0.join("kicad_home");
    fs::create_dir_all(&kicad_home).unwrap();
    let kicad_cmd = || {
        let mut cmd = Command::new("kicad-cli");
        cmd.env("HOME", &kicad_home)
            .env("XDG_CONFIG_HOME", &kicad_home)
            .env("XDG_CACHE_HOME", &kicad_home)
            .env("XDG_DATA_HOME", &kicad_home);
        cmd
    };
    let ver_out = match kicad_cmd().arg("--version").output() {
        Ok(out) => out,
        Err(e) if e.kind() == ErrorKind::NotFound => return,
        Err(e) => panic!("failed to invoke kicad-cli --version: {e}"),
    };
    let major: Option<u32> = String::from_utf8_lossy(&ver_out.stdout)
        .trim()
        .split('.')
        .next()
        .and_then(|s| s.parse().ok());
    if !ver_out.status.success() || major.is_none_or(|m| m < 9) {
        return;
    }

    let mut b = base_board();
    b.fab.auto_refdes = AutoRefdes::Off;
    b.graphics = vec![
        text_graphic("F.SilkS", "SMALL", 10.0, 15.0, 550_000, 140_000),
        text_graphic("F.SilkS", "OK", 25.0, 15.0, 1_000_000, 150_000),
    ];

    let run_kicad_drc = |board: &BoardIr, name: &str| -> Vec<serde_json::Value> {
        let pcb_path = dir.0.join(format!("{name}.kicad_pcb"));
        let drc_path = dir.0.join(format!("{name}.drc.json"));
        export_kicad_pcb(board, &pcb_path, true).unwrap();
        let out = kicad_cmd()
            .args([
                "pcb",
                "drc",
                "--format",
                "json",
                "--severity-all",
                "--output",
            ])
            .arg(&drc_path)
            .arg(&pcb_path)
            .output()
            .expect("failed to invoke kicad-cli pcb drc");
        assert!(
            out.status.success(),
            "kicad-cli failed: {}\nstderr={}",
            out.status,
            String::from_utf8_lossy(&out.stderr)
        );
        let doc: serde_json::Value =
            serde_json::from_str(&fs::read_to_string(&drc_path).unwrap()).unwrap();
        doc["violations"].as_array().unwrap().clone()
    };

    // With rules disabled, exported .kicad_pro sets text_height/text_thickness to "ignore".
    let viols_off = run_kicad_drc(&b, "off");
    assert!(
        viols_off
            .iter()
            .all(|v| !matches!(v["type"].as_str(), Some("text_height" | "text_thickness"))),
        "unexpected KiCad text violations when rules are None: {viols_off:#?}"
    );

    // With rules enabled, KiCad flags only the 0.55mm/0.14mm label as error.
    b.rules.min_silk_text_height_nm = Some(800_000);
    b.rules.min_silk_stroke_nm = Some(150_000);
    let viols_on = run_kicad_drc(&b, "on");
    let text_errs: Vec<(&str, &str)> = viols_on
        .iter()
        .filter(|v| matches!(v["type"].as_str(), Some("text_height" | "text_thickness")))
        .map(|v| {
            (
                v["type"].as_str().unwrap_or(""),
                v["severity"].as_str().unwrap_or(""),
            )
        })
        .collect();
    assert_eq!(text_errs.len(), 2, "expected 2 text errors: {viols_on:#?}");
    assert!(text_errs.contains(&("text_height", "error")));
    assert!(text_errs.contains(&("text_thickness", "error")));
}
