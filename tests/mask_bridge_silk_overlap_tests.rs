use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

use boardc::drc::{Violation, ViolationKind, check_board_drc, cluster_hotspots};
use boardc::footprints::{
    BgaOptions, bga, bga_with_options, chip_2pin, lqfp, pin_header, qfn, soic, sot23,
};
use boardc::ir::{
    AutoRefdes, BoardIr, BoardSpec, FootprintDef, Graphic, PadDef, PadKind, PadShape, Placement,
    Pt, Side, Via, default_two_layer_stackup, mm, um,
};
use boardc::kicad_export::{render_kicad_pcb, render_kicad_pro};
use boardc::kicad_io::parse_kicad_pcb;
use boardc::pipeline::{BuildOptions, StageKind, compile_board};
use boardc::spec::validate_board_ir_pins;

fn temp_dir(tag: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("boardc_mb_silk_{tag}_{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

fn base_board() -> BoardIr {
    let spec = BoardSpec {
        name: "mask_silk_test".into(),
        size_nm: Some([mm(40.0), mm(30.0)]),
        layers: default_two_layer_stackup(),
        ..Default::default()
    };
    BoardIr::from_spec(&spec).unwrap()
}

fn pad_on(name: &str, kind: PadKind, shape: PadShape, pos: Pt, layers: &[&str]) -> PadDef {
    PadDef {
        name: name.into(),
        kind,
        shape,
        pos,
        rot_deg: 0.0,
        drill_nm: (kind != PadKind::Smd).then_some(um(300.0)),
        drill_size_nm: None,
        layers: layers.iter().map(|&s| s.into()).collect(),
        mask_margin_nm: None,
        paste_margin_nm: None,
    }
}

fn smd_pad(name: &str, shape: PadShape, pos: Pt) -> PadDef {
    pad_on(name, PadKind::Smd, shape, pos, &["F.Cu", "F.Mask"])
}

fn custom_fp(name: &str, pads: Vec<PadDef>, graphics: Vec<Graphic>) -> FootprintDef {
    FootprintDef {
        name: name.into(),
        pads,
        courtyard: Vec::new(),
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

fn place(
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
        pin_nets: pins.iter().map(|&(k, v)| (k.into(), v.into())).collect(),
        ..Default::default()
    }
}

fn via_at(net: &str, x_mm: f64, y_mm: f64, tented: bool) -> Via {
    Via {
        net: net.into(),
        pos: Pt::new(mm(x_mm), mm(y_mm)),
        diameter: um(400.0),
        drill: um(200.0),
        layers: ("F.Cu".into(), "B.Cu".into()),
        locked: false,
        tented,
    }
}

fn silk_text(layer: &str, text: &str, x_mm: f64, y_mm: f64, stroke_um: f64) -> Graphic {
    Graphic::Text {
        layer: layer.into(),
        text: text.into(),
        pos: Pt::new(mm(x_mm), mm(y_mm)),
        height_nm: mm(1.0),
        stroke_nm: um(stroke_um),
        rot_deg: 0.0,
    }
}

fn mask_rect(layer: &str, x0: f64, y0: f64, x1: f64, y1: f64, fill: bool) -> Graphic {
    Graphic::Rect {
        layer: layer.into(),
        min: Pt::new(mm(x0), mm(y0)),
        max: Pt::new(mm(x1), mm(y1)),
        width: if fill { 0 } else { um(100.0) },
        fill,
    }
}

fn viols_of_kind(b: &BoardIr, kind: ViolationKind) -> Vec<Violation> {
    check_board_drc(b)
        .violations
        .into_iter()
        .filter(|v| v.kind == kind)
        .collect()
}

#[test]
fn validation_serde_and_lossless_kicad_pro_round_trip() {
    let def = boardc::ir::DesignRules::default();
    assert_eq!(def.min_mask_bridge_nm, None);
    assert_eq!(def.silk_to_silk_nm, None);

    let toml_src = r#"
name = "rt"
size_nm = [20000000, 20000000]
[[layers]]
name = "F.Cu"
kind = "signal"
side = "top"
[rules]
min_mask_bridge_nm = 80000
silk_to_silk_nm = 120000
"#;
    let spec_toml: BoardSpec = toml::from_str(toml_src).unwrap();
    let ir = BoardIr::from_spec(&spec_toml).unwrap();
    assert_eq!(ir.rules.min_mask_bridge_nm, Some(80_000));
    assert_eq!(ir.rules.silk_to_silk_nm, Some(120_000));

    let ir_rt: BoardIr = serde_json::from_str(&serde_json::to_string(&ir).unwrap()).unwrap();
    assert_eq!(ir_rt.rules.min_mask_bridge_nm, Some(80_000));
    assert_eq!(ir_rt.rules.silk_to_silk_nm, Some(120_000));

    let mut bad_spec = spec_toml.clone();
    bad_spec.rules.min_mask_bridge_nm = Some(-1);
    assert!(BoardIr::from_spec(&bad_spec).is_err());
    let mut bad_spec2 = spec_toml;
    bad_spec2.rules.silk_to_silk_nm = Some(-5);
    assert!(BoardIr::from_spec(&bad_spec2).is_err());

    let mut bad_ir = ir.clone();
    bad_ir.rules.min_mask_bridge_nm = Some(-1);
    assert!(validate_board_ir_pins(&bad_ir, Path::new("mem.json")).is_err());
    let mut bad_ir2 = ir;
    bad_ir2.rules.silk_to_silk_nm = Some(-10);
    assert!(validate_board_ir_pins(&bad_ir2, Path::new("mem.json")).is_err());

    // Opt-in disabled rules stay silent even with overlapping pads and silkscreen.
    let mut b_dis = base_board();
    b_dis.footprints.insert(
        "PAD".into(),
        custom_fp(
            "PAD",
            vec![smd_pad(
                "1",
                PadShape::Circle { diameter: mm(1.0) },
                Pt::new(0, 0),
            )],
            Vec::new(),
        ),
    );
    b_dis.placements = vec![
        place("U1", "PAD", 10.0, 10.0, Side::Top, &[("1", "A")]),
        place("U2", "PAD", 10.2, 10.0, Side::Top, &[("1", "B")]),
    ];
    b_dis.graphics = vec![
        Graphic::Line {
            layer: "F.SilkS".into(),
            a: Pt::new(mm(5.0), mm(5.0)),
            b: Pt::new(mm(15.0), mm(5.0)),
            width: um(150.0),
        },
        silk_text("F.SilkS", "HI", 10.0, 5.0, 150.0),
    ];
    assert!(viols_of_kind(&b_dis, ViolationKind::SolderMaskBridge).is_empty());
    assert!(viols_of_kind(&b_dis, ViolationKind::SilkOverlap).is_empty());

    // All 9 combinations of (mask_to_copper_nm, min_mask_bridge_nm) round-trip losslessly.
    let pcb_src = render_kicad_pcb(&base_board());
    let m2c_opts = [None, Some(0), Some(um(80.0))];
    let mb_opts = [None, Some(0), Some(um(100.0))];
    for m2c in m2c_opts {
        for mb in mb_opts {
            let mut b = base_board();
            b.rules.mask_to_copper_nm = m2c;
            b.rules.min_mask_bridge_nm = mb;
            let pro = render_kicad_pro(&b);
            let expect_sev = if m2c.is_some() || mb.is_some() {
                "\"solder_mask_bridge\": \"error\""
            } else {
                "\"solder_mask_bridge\": \"ignore\""
            };
            assert!(pro.contains(expect_sev), "missing {expect_sev} in:\n{pro}");
            assert_eq!(
                pro.contains("solder_mask_to_copper_clearance"),
                m2c.is_some()
            );
            assert_eq!(pro.contains("solder_mask_min_width"), mb.is_some());
            let imp = parse_kicad_pcb(&pcb_src, Some(&pro)).unwrap();
            assert_eq!(
                imp.rules.mask_to_copper_nm, m2c,
                "m2c mismatch for ({m2c:?}, {mb:?})"
            );
            assert_eq!(
                imp.rules.min_mask_bridge_nm, mb,
                "mb mismatch for ({m2c:?}, {mb:?})"
            );
        }
    }

    // Silk overlap severity round-trips None vs Some(0), and "ignore" suppresses solder_mask_bridge.
    let mut b_silk0 = base_board();
    b_silk0.rules.silk_to_silk_nm = Some(0);
    let pro_silk0 = render_kicad_pro(&b_silk0);
    assert!(pro_silk0.contains("\"silk_overlap\": \"error\""));
    assert_eq!(
        parse_kicad_pcb(&pcb_src, Some(&pro_silk0))
            .unwrap()
            .rules
            .silk_to_silk_nm,
        Some(0)
    );
    let pro_none = render_kicad_pro(&base_board());
    assert!(pro_none.contains("\"silk_overlap\": \"ignore\""));
    assert_eq!(
        parse_kicad_pcb(&pcb_src, Some(&pro_none))
            .unwrap()
            .rules
            .silk_to_silk_nm,
        None
    );

    let ignored_pro = r#"{"board":{"design_settings":{"rule_severities":{"solder_mask_bridge":"ignore","silk_overlap":"ignore"},"rules":{"solder_mask_min_width":0.1,"solder_mask_to_copper_clearance":0.08}}}}"#;
    let imp_ign = parse_kicad_pcb(&pcb_src, Some(ignored_pro)).unwrap();
    assert_eq!(imp_ign.rules.min_mask_bridge_nm, None);
    assert_eq!(imp_ign.rules.mask_to_copper_nm, None);
    assert_eq!(imp_ign.rules.silk_to_silk_nm, None);
}

#[test]
fn solder_mask_bridge_pads_vias_graphics_and_zero_req() {
    let mut b = base_board();
    b.rules.mask_expansion_nm = um(50.0);
    b.rules.min_mask_bridge_nm = Some(um(100.0));
    b.footprints.insert(
        "P".into(),
        custom_fp(
            "P",
            vec![smd_pad(
                "1",
                PadShape::Circle {
                    diameter: um(400.0),
                },
                Pt::new(0, 0),
            )],
            Vec::new(),
        ),
    );

    // 1. Different-net pads: 550um pitch, 500um mask dia => 50um web < 100um; 450um => 0um merge.
    b.placements = vec![
        place("U1", "P", 10.0, 10.0, Side::Top, &[("1", "A")]),
        place("U2", "P", 10.55, 10.0, Side::Top, &[("1", "B")]),
    ];
    let v = viols_of_kind(&b, ViolationKind::SolderMaskBridge);
    assert_eq!(v.len(), 1);
    assert_eq!(v[0].layer, "F.Mask");
    assert_eq!(v[0].measured_nm, um(50.0));
    assert_eq!(v[0].required_nm, um(100.0));

    b.placements[1].pos = Pt::new(mm(10.45), mm(10.0));
    let v = viols_of_kind(&b, ViolationKind::SolderMaskBridge);
    assert_eq!(v.len(), 1);
    assert_eq!(v[0].measured_nm, 0);
    assert!(v[0].message.contains("0 nm"));

    // 2. Same-net overlapping pads + untented same-net via => 0 violations; 50um sliver => 1 violation; >=100um => 0.
    b.placements[1].pin_nets.insert("1".into(), "A".into());
    b.vias = vec![via_at("A", 10.225, 10.0, false)];
    assert!(viols_of_kind(&b, ViolationKind::SolderMaskBridge).is_empty());
    b.vias.clear();
    b.placements[1].pos = Pt::new(mm(10.55), mm(10.0));
    let v = viols_of_kind(&b, ViolationKind::SolderMaskBridge);
    assert_eq!(v.len(), 1);
    assert_eq!(v[0].measured_nm, um(50.0));
    b.placements[1].pos = Pt::new(mm(10.60), mm(10.0));
    assert!(viols_of_kind(&b, ViolationKind::SolderMaskBridge).is_empty());

    // 3. Untented via near different-net pad => 1 violation; tented via => 0 violations.
    b.placements = vec![place("U1", "P", 10.0, 10.0, Side::Top, &[("1", "A")])];
    b.vias = vec![via_at("B", 10.55, 10.0, false)];
    assert_eq!(viols_of_kind(&b, ViolationKind::SolderMaskBridge).len(), 1);
    b.vias[0].tented = true;
    assert!(viols_of_kind(&b, ViolationKind::SolderMaskBridge).is_empty());
    b.vias.clear();

    // 4. Unfilled F.Mask rect near pad => 1 violation; F.Mask sliver => 1 violation; bottom side => B.Mask.
    b.graphics = vec![mask_rect("F.Mask", 10.35, 9.8, 11.35, 10.2, false)];
    assert_eq!(viols_of_kind(&b, ViolationKind::SolderMaskBridge).len(), 1);
    b.placements.clear();
    b.graphics = vec![
        mask_rect("F.Mask", 5.0, 5.0, 6.0, 6.0, true),
        mask_rect("F.Mask", 6.05, 5.0, 7.0, 6.0, true),
    ];
    let v = viols_of_kind(&b, ViolationKind::SolderMaskBridge);
    assert_eq!(v.len(), 1);
    assert_eq!(v[0].measured_nm, um(50.0));

    b.graphics.clear();
    b.placements = vec![
        place("U1", "P", 10.0, 10.0, Side::Bottom, &[("1", "A")]),
        place("U2", "P", 10.55, 10.0, Side::Bottom, &[("1", "B")]),
    ];
    let v = viols_of_kind(&b, ViolationKind::SolderMaskBridge);
    assert_eq!(v.len(), 1);
    assert_eq!(v[0].layer, "B.Mask");

    // 5. Zero-req overlap vs tangency, split pins vs anonymous pads.
    b.rules.mask_expansion_nm = 0;
    b.rules.min_mask_bridge_nm = Some(0);
    b.footprints.insert(
        "R".into(),
        custom_fp(
            "R",
            vec![smd_pad(
                "1",
                PadShape::Rect {
                    width: mm(1.0),
                    height: mm(1.0),
                },
                Pt::new(0, 0),
            )],
            Vec::new(),
        ),
    );
    b.placements = vec![
        place("U1", "R", 10.0, 10.0, Side::Top, &[("1", "A")]),
        place("U2", "R", 10.8, 10.0, Side::Top, &[("1", "B")]),
    ];
    let v = viols_of_kind(&b, ViolationKind::SolderMaskBridge);
    assert_eq!(v.len(), 1);
    assert_eq!(v[0].measured_nm, 0);
    b.placements[1].pos = Pt::new(mm(11.0), mm(10.0));
    assert!(viols_of_kind(&b, ViolationKind::SolderMaskBridge).is_empty());

    b.rules.min_mask_bridge_nm = Some(um(100.0));
    let rect_1mm = PadShape::Rect {
        width: mm(1.0),
        height: mm(1.0),
    };
    b.footprints.insert(
        "SPLIT".into(),
        custom_fp(
            "SPLIT",
            vec![
                smd_pad("1", rect_1mm.clone(), Pt::new(0, 0)),
                smd_pad("1", rect_1mm.clone(), Pt::new(mm(0.8), 0)),
            ],
            Vec::new(),
        ),
    );
    b.placements = vec![place("U1", "SPLIT", 10.0, 10.0, Side::Top, &[])];
    assert!(viols_of_kind(&b, ViolationKind::SolderMaskBridge).is_empty());
    b.footprints.insert(
        "ANON".into(),
        custom_fp(
            "ANON",
            vec![
                smd_pad("", rect_1mm.clone(), Pt::new(0, 0)),
                smd_pad("", rect_1mm, Pt::new(mm(0.8), 0)),
            ],
            Vec::new(),
        ),
    );
    b.placements = vec![place("U1", "ANON", 10.0, 10.0, Side::Top, &[])];
    assert_eq!(viols_of_kind(&b, ViolationKind::SolderMaskBridge).len(), 1);
}

#[test]
fn solder_mask_bridge_union_find_islands_and_gang_masks() {
    let mut b = base_board();
    b.rules.mask_expansion_nm = um(50.0);
    b.rules.min_mask_bridge_nm = Some(um(100.0));

    // 1. Cleanly crossing F.Mask circle+line and overlapping unfilled+filled rects => 0 violations.
    b.graphics = vec![
        Graphic::Circle {
            layer: "F.Mask".into(),
            center: Pt::new(mm(6.0), mm(6.0)),
            radius: mm(1.0),
            width: um(100.0),
            fill: false,
        },
        Graphic::Line {
            layer: "F.Mask".into(),
            a: Pt::new(mm(4.0), mm(6.0)),
            b: Pt::new(mm(8.0), mm(6.0)),
            width: um(100.0),
        },
        mask_rect("F.Mask", 12.0, 5.0, 14.0, 7.0, false),
        mask_rect("F.Mask", 12.5, 5.5, 13.5, 6.5, true),
    ];
    assert!(viols_of_kind(&b, ViolationKind::SolderMaskBridge).is_empty());
    b.graphics.clear();

    // 2. QFN thermal pad (U1.EP, GND) with two untented GND thermal vias at 550um pitch => 0 violations.
    b.footprints
        .insert("QFN16".into(), qfn(4, mm(0.5), mm(4.0), mm(2.6)).unwrap());
    b.placements = vec![place(
        "U1",
        "QFN16",
        15.0,
        15.0,
        Side::Top,
        &[("EP", "GND")],
    )];
    b.vias = vec![
        via_at("GND", 14.725, 15.0, false),
        via_at("GND", 15.275, 15.0, false),
    ];
    let qfn_viols = viols_of_kind(&b, ViolationKind::SolderMaskBridge);
    assert!(
        qfn_viols.iter().all(|v| v.layer != "F.Mask"),
        "expected 0 violations inside F.Mask thermal pad, got: {qfn_viols:?}"
    );
    assert_eq!(qfn_viols.len(), 1);
    assert_eq!(qfn_viols[0].layer, "B.Mask");
    b.placements.clear();
    b.vias.clear();

    // 3. MASK_WIN, two-pad fiducial, custom F.Mask pad extension, and F.Mask spanning same-net vias => 0 violations.
    let circ_1 = PadShape::Circle { diameter: mm(1.0) };
    b.footprints.insert(
        "MASK_WIN".into(),
        custom_fp(
            "MASK_WIN",
            vec![
                smd_pad("1", circ_1.clone(), Pt::new(0, 0)),
                pad_on(
                    "",
                    PadKind::Smd,
                    PadShape::Circle { diameter: mm(1.6) },
                    Pt::new(0, 0),
                    &["F.Mask"],
                ),
            ],
            Vec::new(),
        ),
    );
    b.footprints.insert(
        "FID2".into(),
        custom_fp(
            "FID2",
            vec![
                pad_on("", PadKind::Smd, circ_1.clone(), Pt::new(0, 0), &["F.Cu"]),
                pad_on(
                    "",
                    PadKind::Smd,
                    PadShape::Circle { diameter: mm(2.0) },
                    Pt::new(0, 0),
                    &["F.Mask"],
                ),
            ],
            Vec::new(),
        ),
    );
    b.placements = vec![
        place("W1", "MASK_WIN", 5.0, 20.0, Side::Top, &[("1", "VCC")]),
        place("FD1", "FID2", 12.0, 20.0, Side::Top, &[]),
    ];
    b.vias = vec![
        via_at("GND", 20.0, 20.0, false),
        via_at("GND", 20.55, 20.0, false),
    ];
    b.graphics = vec![
        mask_rect("F.Mask", 4.8, 19.8, 6.2, 20.2, true),
        mask_rect("F.Mask", 19.7, 19.7, 20.85, 20.3, true),
        mask_rect("B.Mask", 19.7, 19.7, 20.85, 20.3, true),
    ];
    assert!(viols_of_kind(&b, ViolationKind::SolderMaskBridge).is_empty());

    // 4. Gang-mask F.Mask rect spanning two non-touching different-net pads => caught (measured_nm == 0).
    b.footprints.insert(
        "P".into(),
        custom_fp("P", vec![smd_pad("1", circ_1, Pt::new(0, 0))], Vec::new()),
    );
    b.placements = vec![
        place("U1", "P", 10.0, 10.0, Side::Top, &[("1", "SIG_A")]),
        place("U2", "P", 12.0, 10.0, Side::Top, &[("1", "SIG_B")]),
    ];
    b.vias.clear();
    b.graphics = vec![mask_rect("F.Mask", 9.8, 9.8, 12.2, 10.2, true)];
    let v = viols_of_kind(&b, ViolationKind::SolderMaskBridge);
    assert_eq!(v.len(), 1);
    assert_eq!(v[0].measured_nm, 0);
}

#[test]
fn solder_mask_variants_simultaneous_rules_and_hotspot_hint() {
    let mut b = base_board();
    b.rules.mask_expansion_nm = um(50.0);
    b.rules.mask_to_copper_nm = Some(um(80.0));
    b.rules.min_mask_bridge_nm = Some(um(100.0));

    let mut ov = smd_pad(
        "1",
        PadShape::Oval {
            width: mm(0.8),
            height: mm(1.4),
        },
        Pt::new(0, 0),
    );
    ov.mask_margin_nm = Some(um(10.0));
    b.footprints
        .insert("OVAL_OV".into(), custom_fp("OVAL_OV", vec![ov], Vec::new()));
    b.footprints.insert(
        "RR".into(),
        custom_fp(
            "RR",
            vec![smd_pad(
                "1",
                PadShape::RoundRect {
                    width: mm(0.8),
                    height: mm(1.2),
                    corner_radius: mm(0.15),
                },
                Pt::new(0, 0),
            )],
            Vec::new(),
        ),
    );
    b.footprints.insert(
        "THT_NPTH".into(),
        custom_fp(
            "THT_NPTH",
            vec![
                pad_on(
                    "1",
                    PadKind::Tht,
                    PadShape::Circle { diameter: mm(1.0) },
                    Pt::new(0, 0),
                    &["*.Cu", "*.Mask"],
                ),
                pad_on(
                    "",
                    PadKind::Npth,
                    PadShape::Circle { diameter: mm(1.0) },
                    Pt::new(mm(1.15), 0),
                    &["*.Mask"],
                ),
            ],
            Vec::new(),
        ),
    );
    // OVAL_OV has mask_margin_nm = 10um override => width 0.82mm; RR at +0.86mm (exp 50um => left edge at 0.41mm vs RR 0.41..0.46mm => 50um < 100um bridge & m2c).
    b.placements = vec![
        place("U1", "OVAL_OV", 10.0, 10.0, Side::Top, &[("1", "A")]),
        place("U2", "RR", 10.86, 10.0, Side::Top, &[("1", "B")]),
        place("J1", "THT_NPTH", 20.0, 10.0, Side::Top, &[("1", "C")]),
    ];
    let rep = check_board_drc(&b);
    let mb: Vec<_> = rep
        .violations
        .iter()
        .filter(|v| v.kind == ViolationKind::SolderMaskBridge)
        .collect();
    let m2c: Vec<_> = rep
        .violations
        .iter()
        .filter(|v| v.kind == ViolationKind::SolderMaskToCopper)
        .collect();
    assert!(!mb.is_empty());
    assert!(!m2c.is_empty());
    assert!(
        mb.iter()
            .any(|v| v.item_a == "U1.1" && v.item_b.as_deref() == Some("U2.1"))
    );
    assert!(mb.iter().any(|v| v.item_a.starts_with("J1.")));
    let hs = cluster_hotspots(&[mb[0].clone()], mm(2.0));
    assert!(hs[0].action_hint.contains("between ") && hs[0].action_hint.contains(" and "));

    // Footprint-level F.Mask graphic remapped to B.Mask when placed on Bottom side.
    let mut bf = base_board();
    bf.rules.min_mask_bridge_nm = Some(um(100.0));
    bf.footprints.insert(
        "FM".into(),
        custom_fp(
            "FM",
            vec![smd_pad(
                "1",
                PadShape::Circle { diameter: mm(0.5) },
                Pt::new(0, 0),
            )],
            vec![mask_rect("F.Mask", 0.35, -0.2, 0.9, 0.2, true)],
        ),
    );
    bf.placements = vec![place("U1", "FM", 10.0, 10.0, Side::Bottom, &[("1", "A")])];
    let v = viols_of_kind(&bf, ViolationKind::SolderMaskBridge);
    assert_eq!(v.len(), 1);
    assert_eq!(v[0].layer, "B.Mask");
}

#[test]
fn silk_overlap_refdes_graphics_sides_and_builtin_footprints() {
    let mut b = base_board();
    b.rules.silk_to_silk_nm = Some(um(100.0));
    b.footprints.insert(
        "P".into(),
        custom_fp(
            "P",
            vec![smd_pad(
                "1",
                PadShape::Circle { diameter: mm(0.8) },
                Pt::new(0, 0),
            )],
            Vec::new(),
        ),
    );

    // 1. Two placements with colliding auto-generated refdeses => 1 violation; AutoRefdes::Off => 0.
    b.placements = vec![
        place("U1", "P", 10.0, 10.0, Side::Top, &[("1", "A")]),
        place("U2", "P", 10.6, 10.0, Side::Top, &[("1", "B")]),
    ];
    let v = viols_of_kind(&b, ViolationKind::SilkOverlap);
    assert_eq!(v.len(), 1);
    assert_eq!(v[0].layer, "F.SilkS");
    assert_eq!(v[0].item_a, "U1.refdes");
    assert_eq!(v[0].item_b.as_deref(), Some("U2.refdes"));
    b.fab.auto_refdes = AutoRefdes::Off;
    assert!(viols_of_kind(&b, ViolationKind::SilkOverlap).is_empty());
    b.fab.auto_refdes = AutoRefdes::Rotate;

    // 2. Bottom-side B.SilkS overlap works independently of top side.
    b.placements = vec![
        place("U1", "P", 10.0, 10.0, Side::Bottom, &[("1", "A")]),
        place("U2", "P", 10.6, 10.0, Side::Bottom, &[("1", "B")]),
    ];
    let v = viols_of_kind(&b, ViolationKind::SilkOverlap);
    assert_eq!(v.len(), 1);
    assert_eq!(v[0].layer, "B.SilkS");

    // 3. FootprintText self-collision on same placement vs FootprintArt multi-line outline.
    b.footprints.insert(
        "FTEXT".into(),
        custom_fp(
            "FTEXT",
            Vec::new(),
            vec![
                silk_text("F.SilkS", "A", 0.0, 0.0, 120.0),
                silk_text("F.SilkS", "B", 0.0, 0.0, 120.0),
            ],
        ),
    );
    b.fab.auto_refdes = AutoRefdes::Off;
    b.placements = vec![place("U1", "FTEXT", 10.0, 10.0, Side::Top, &[])];
    let v = viols_of_kind(&b, ViolationKind::SilkOverlap);
    assert_eq!(v.len(), 1);
    assert_eq!(v[0].item_a, "U1.silk#0");
    assert_eq!(v[0].item_b.as_deref(), Some("U1.silk#1"));
    b.fab.auto_refdes = AutoRefdes::Rotate;

    b.footprints.insert(
        "OUTLINE".into(),
        FootprintDef {
            courtyard: vec![
                Pt::new(mm(-1.2), mm(-1.2)),
                Pt::new(mm(1.2), mm(-1.2)),
                Pt::new(mm(1.2), mm(1.2)),
                Pt::new(mm(-1.2), mm(1.2)),
            ],
            ..custom_fp(
                "OUTLINE",
                vec![smd_pad(
                    "1",
                    PadShape::Circle { diameter: mm(0.8) },
                    Pt::new(0, 0),
                )],
                vec![
                    Graphic::Line {
                        layer: "F.SilkS".into(),
                        a: Pt::new(mm(-1.0), mm(-1.0)),
                        b: Pt::new(mm(1.0), mm(-1.0)),
                        width: um(120.0),
                    },
                    Graphic::Line {
                        layer: "F.SilkS".into(),
                        a: Pt::new(mm(1.0), mm(-1.0)),
                        b: Pt::new(mm(1.0), mm(1.0)),
                        width: um(120.0),
                    },
                    Graphic::Line {
                        layer: "F.SilkS".into(),
                        a: Pt::new(mm(1.0), mm(1.0)),
                        b: Pt::new(mm(-1.0), mm(1.0)),
                        width: um(120.0),
                    },
                    Graphic::Line {
                        layer: "F.SilkS".into(),
                        a: Pt::new(mm(-1.0), mm(1.0)),
                        b: Pt::new(mm(-1.0), mm(-1.0)),
                        width: um(120.0),
                    },
                ],
            )
        },
    );
    b.placements = vec![place("U1", "OUTLINE", 10.0, 10.0, Side::Top, &[("1", "A")])];
    assert!(viols_of_kind(&b, ViolationKind::SilkOverlap).is_empty());
    b.placements = vec![
        place("U1", "OUTLINE", 10.0, 10.0, Side::Top, &[("1", "A")]),
        place("U2", "P", 10.8, 11.4, Side::Top, &[("1", "B")]),
    ];
    assert!(
        viols_of_kind(&b, ViolationKind::SilkOverlap)
            .iter()
            .any(|x| x.item_a == "U1.refdes" && x.item_b.as_deref() == Some("U2.pin1_dot"))
    );
    b.placements = vec![
        place("U1", "P", 10.0, 10.0, Side::Top, &[("1", "A")]),
        place("U2", "OUTLINE", 10.0, 11.85, Side::Top, &[("1", "B")]),
    ];
    assert!(
        viols_of_kind(&b, ViolationKind::SilkOverlap)
            .iter()
            .any(|x| x.item_a == "U1.refdes" && x.item_b.as_deref() == Some("U2.silk#0"))
    );

    // 4. Positive measured_nm > 0 check for silk_to_silk_nm = Some(150_000), plus zero-req filled rects.
    b.placements.clear();
    b.rules.silk_to_silk_nm = Some(um(150.0));
    b.graphics = vec![
        silk_text("F.SilkS", "A", 10.0, 10.0, 100.0),
        silk_text("F.SilkS", "B", 10.0, 11.18, 100.0),
    ];
    let v = viols_of_kind(&b, ViolationKind::SilkOverlap);
    assert_eq!(v.len(), 1);
    assert!(v[0].measured_nm > 0 && v[0].measured_nm < um(150.0));

    b.graphics.clear();
    b.rules.silk_to_silk_nm = Some(0);
    b.footprints.insert(
        "FRECT".into(),
        custom_fp(
            "FRECT",
            Vec::new(),
            vec![Graphic::Rect {
                layer: "F.SilkS".into(),
                min: Pt::new(mm(-1.0), mm(-1.0)),
                max: Pt::new(mm(1.0), mm(1.0)),
                width: 0,
                fill: true,
            }],
        ),
    );
    b.fab.auto_refdes = AutoRefdes::Off;
    b.placements = vec![
        place("U1", "FRECT", 5.0, 5.0, Side::Top, &[]),
        place("U2", "FRECT", 6.5, 5.0, Side::Top, &[]),
    ];
    assert_eq!(viols_of_kind(&b, ViolationKind::SilkOverlap).len(), 1);
    b.placements[1].pos = Pt::new(mm(7.0), mm(5.0));
    assert!(viols_of_kind(&b, ViolationKind::SilkOverlap).is_empty());

    // 5. Built-in parametric footprints with auto_refdes = Rotate and silk_to_silk_nm = 150um => 0 self-overlaps.
    b.fab.auto_refdes = AutoRefdes::Rotate;
    b.rules.silk_to_silk_nm = Some(um(150.0));
    b.graphics.clear();
    let mut builtins = vec![
        ("HDR", pin_header(4, mm(2.54)).unwrap()),
        ("QFN", qfn(4, mm(0.5), mm(4.0), mm(2.4)).unwrap()),
        ("SOIC", soic(8, mm(1.27), mm(3.9), mm(6.0), 0, 0).unwrap()),
        ("LQFP", lqfp(8, mm(0.5), mm(7.0), mm(9.0), 0).unwrap()),
        ("SOT23", sot23(3).unwrap()),
        ("BGA", bga(4, 4, mm(0.8), mm(0.4)).unwrap()),
    ];
    for pkg in [
        "0201", "0402", "0603", "0805", "1206", "1210", "2010", "2512",
    ] {
        builtins.push((pkg, chip_2pin(pkg).unwrap()));
    }
    for (name, fp) in builtins {
        for stroke in [um(120.0), um(180.0)] {
            b.fab.refdes_stroke_nm = stroke;
            b.footprints.insert(name.into(), fp.clone());
            b.placements = vec![place("U1", name, 20.0, 15.0, Side::Top, &[])];
            let sv = viols_of_kind(&b, ViolationKind::SilkOverlap);
            assert!(
                sv.is_empty(),
                "{name} at stroke {stroke} self-collided: {sv:?}"
            );
        }
    }
}

#[test]
fn pipeline_cache_invalidation_and_hotspot_hints() {
    let dir = temp_dir("cache");
    let cfg = BuildOptions {
        cache_dir: dir.join("cache"),
        ..Default::default()
    };

    let mut b = base_board();
    b.rules.silk_to_silk_nm = Some(um(100.0));
    b.footprints.insert(
        "P".into(),
        custom_fp(
            "P",
            vec![smd_pad(
                "1",
                PadShape::Circle { diameter: mm(0.8) },
                Pt::new(0, 0),
            )],
            Vec::new(),
        ),
    );
    b.placements = vec![
        place("U1", "P", 10.0, 10.0, Side::Top, &[("1", "A")]),
        place("U2", "P", 10.6, 10.0, Side::Top, &[("1", "A")]),
    ];
    b.placements[0].locked = true;
    b.placements[1].locked = true;
    let r1 = compile_board(b.clone(), &cfg).unwrap();
    assert!(
        r1.drc
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::SilkOverlap)
    );

    b.fab.auto_refdes = AutoRefdes::Off;
    let r2 = compile_board(b.clone(), &cfg).unwrap();
    assert!(!r2.stage_hit(StageKind::Drc));
    assert!(
        !r2.drc
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::SilkOverlap)
    );

    b.graphics
        .push(silk_text("F.SilkS", "A", 20.0, 20.0, 120.0));
    b.graphics
        .push(silk_text("F.SilkS", "B", 20.0, 20.0, 120.0));
    let r3 = compile_board(b, &cfg).unwrap();
    assert!(!r3.stage_hit(StageKind::Drc));
    let silk_v = r3
        .drc
        .violations
        .iter()
        .find(|v| v.kind == ViolationKind::SilkOverlap)
        .unwrap()
        .clone();

    let mut bm = base_board();
    bm.rules.min_mask_bridge_nm = Some(um(100.0));
    bm.graphics = vec![
        mask_rect("F.Mask", 5.0, 5.0, 6.0, 6.0, true),
        mask_rect("F.Mask", 6.5, 5.0, 7.5, 6.0, true),
    ];
    let rm1 = compile_board(bm.clone(), &cfg).unwrap();
    assert!(
        !rm1.drc
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::SolderMaskBridge)
    );
    bm.graphics[1] = mask_rect("F.Mask", 6.05, 5.0, 7.0, 6.0, true);
    let rm2 = compile_board(bm, &cfg).unwrap();
    assert!(!rm2.stage_hit(StageKind::Drc));
    let bridge_v = rm2
        .drc
        .violations
        .iter()
        .find(|v| v.kind == ViolationKind::SolderMaskBridge)
        .unwrap()
        .clone();

    let hs_bridge = cluster_hotspots(&[bridge_v], mm(2.0));
    assert!(hs_bridge[0].action_hint.contains("solder mask bridge"));
    let hs_silk = cluster_hotspots(&[silk_v], mm(2.0));
    assert!(hs_silk[0].action_hint.contains("silkscreen"));
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn vfbga169_mask_bridge() {
    // Issue #68: VFBGA169 (0.40mm pitch, 230um pad, 0 global expansion) passes 100um bridge at 30um margin and fails at 60um.
    let check_vfbga = |mask_margin_um: f64| {
        let mut vb = base_board();
        vb.rules.mask_expansion_nm = 0;
        vb.rules.min_mask_bridge_nm = Some(um(100.0));
        vb.footprints.insert(
            "VFBGA169".into(),
            bga_with_options(
                13,
                13,
                um(400.0),
                BgaOptions {
                    ball_dia_nm: Some(um(230.0)),
                    pad_dia_nm: Some(um(230.0)),
                    mask_margin_nm: Some(um(mask_margin_um)),
                    paste_margin_nm: None,
                },
            )
            .unwrap(),
        );
        vb.placements = vec![place("U1", "VFBGA169", 20.0, 15.0, Side::Top, &[])];
        viols_of_kind(&vb, ViolationKind::SolderMaskBridge)
    };
    let ok_viols = check_vfbga(30.0);
    assert!(
        ok_viols.is_empty(),
        "expected 0 SolderMaskBridge: {ok_viols:?}"
    );
    assert!(!check_vfbga(60.0).is_empty());
}
