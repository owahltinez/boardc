use std::collections::BTreeMap;
use std::fs;
use std::path::PathBuf;
use std::process::Command;

use boardc::drc::{ViolationKind, check_board_drc};
use boardc::electrical::{
    ConductorSurface, MAX_ELECTRICAL_NM, ipc2221_min_clearance_nm, resolve_thermal_context,
};
use boardc::ir::{
    BBoxNm, BoardIr, BoardSpec, FilledPour, FootprintDef, LayerDef, LayerKind, NetClass, NetDef,
    PadDef, PadKind, PadShape, Placement, PourPoly, PourSpec, Pt, Side, Track, Via, mm,
};
use boardc::schematic::render_schematic_svg;
use boardc::spec::validate_board_ir_pins;
use boardc::zones::fill_zones;

fn temp_dir(tag: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("boardc_test_{}_{tag}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

fn two_pad_fp(name: &str, kind: PadKind, mask: bool) -> FootprintDef {
    let mut layers = vec!["F.Cu".to_string()];
    if kind == PadKind::Tht {
        layers = vec!["*.Cu".to_string()];
    }
    if mask {
        layers.push(if kind == PadKind::Tht {
            "*.Mask".into()
        } else {
            "F.Mask".into()
        });
    }
    FootprintDef {
        name: name.into(),
        pads: vec![
            PadDef {
                name: "1".into(),
                kind,
                shape: PadShape::Circle { diameter: mm(1.0) },
                pos: Pt::new(-mm(1.0), 0),
                rot_deg: 0.0,
                drill_nm: (kind == PadKind::Tht).then_some(mm(0.5)),
                drill_size_nm: None,
                layers: layers.clone(),
                mask_margin_nm: None,
                paste_margin_nm: None,
            },
            PadDef {
                name: "2".into(),
                kind,
                shape: PadShape::Circle { diameter: mm(1.0) },
                pos: Pt::new(mm(1.0), 0),
                rot_deg: 0.0,
                drill_nm: (kind == PadKind::Tht).then_some(mm(0.5)),
                drill_size_nm: None,
                layers,
                mask_margin_nm: None,
                paste_margin_nm: None,
            },
        ],
        courtyard: Vec::new(),
        graphics: Vec::new(),
        keepouts: Vec::new(),
        models: Vec::new(),
        pin_types: BTreeMap::new(),
        pin_labels: BTreeMap::new(),
        height_nm: None,
        cpl_offset_nm: None,
        via_at_smd: None,
    }
}

fn base_board(layers: Vec<LayerDef>) -> BoardIr {
    let mut ir: BoardIr = serde_json::from_str(
        r#"{"name":"elec_test","outline":[{"x":0,"y":0},{"x":40000000,"y":0},{"x":40000000,"y":30000000},{"x":0,"y":30000000}],"layers":[],"footprints":{},"placements":[]}"#,
    )
    .unwrap();
    ir.layers = layers;
    ir
}

fn stack(names: &[(&str, LayerKind, Option<Side>)]) -> Vec<LayerDef> {
    names
        .iter()
        .map(|&(name, kind, side)| LayerDef {
            name: name.into(),
            kind,
            side,
            thickness_nm: None,
        })
        .collect()
}

fn two_layer_stack() -> Vec<LayerDef> {
    stack(&[
        ("F.Cu", LayerKind::Signal, Some(Side::Top)),
        ("B.Cu", LayerKind::Signal, Some(Side::Bottom)),
    ])
}

fn four_layer_stack() -> Vec<LayerDef> {
    stack(&[
        ("F.Cu", LayerKind::Signal, Some(Side::Top)),
        ("In1.Cu", LayerKind::Plane, None),
        ("In2.Cu", LayerKind::Signal, None),
        ("B.Cu", LayerKind::Signal, Some(Side::Bottom)),
    ])
}

fn track(net: &str, layer: &str, ax: f64, ay: f64, bx: f64, by: f64, w: f64) -> Track {
    Track {
        net: net.into(),
        layer: layer.into(),
        a: Pt::new(mm(ax), mm(ay)),
        b: Pt::new(mm(bx), mm(by)),
        width: mm(w),
        locked: false,
    }
}

fn via(net: &str, x: f64, y: f64, dia: f64, drill: f64, top: &str, bot: &str) -> Via {
    Via {
        net: net.into(),
        pos: Pt::new(mm(x), mm(y)),
        diameter: mm(dia),
        drill: mm(drill),
        layers: (top.into(), bot.into()),
        locked: false,
        tented: true,
    }
}

#[test]
fn schematic_subcircuit_grouping_nested_and_ungrouped() {
    let toml_src = r#"
name = "sch_sub"
title = "Amp & Drivers"
revision = "B2"
size_nm = [40000000, 30000000]

[footprints.R0603]
kind = "chip2_pin"
package = "0603"
pin_names = { IN = "1", OUT = "2" }

[footprints.U_SOT]
kind = "sot23"
pin_count = 3
pin_names = { GATE = "1", SRC = "2", DRN = "3" }
pin_types = { GATE = "in", SRC = "power_in", DRN = "out" }

[nets.VCC]
power_driven = true
voltage_v = 12.0
max_current_ma = 1500.0

[subcircuits.rc]
ports = ["IN", "OUT"]
[[subcircuits.rc.placements]]
refdes = "R1"
footprint = "R0603"
value = "100R"
pos = { x = 0, y = 0 }
pin_nets = { "1" = "IN", "2" = "OUT" }

[subcircuits.led_driver]
ports = ["VIN", "GND", "CTRL"]
[[subcircuits.led_driver.placements]]
refdes = "Q1"
footprint = "U_SOT"
value = "BSS138"
pos = { x = 0, y = 0 }
pin_nets = { "1" = "CTRL", "2" = "GND", "3" = "LED_SW" }
[[subcircuits.led_driver.placements]]
refdes = "R_LIM"
footprint = "R0603"
value = "1k"
pos = { x = 3000000, y = 0 }
pin_nets = { "1" = "VIN", "2" = "LED_SW" }

[subcircuits.pwr_stage]
ports = ["VIN", "VOUT"]
[[subcircuits.pwr_stage.instances]]
subcircuit = "rc"
prefix = "FILT"
ports = { IN = "VIN", OUT = "VOUT" }

[[placements]]
refdes = "R_TOP"
footprint = "R0603"
value = "10k"
dnp = true
pos = { x = 5000000, y = 5000000 }
pin_nets = { "1" = "VCC", "2" = "SIG_TOP" }

[[instances]]
subcircuit = "led_driver"
prefix = "CH1"
ports = { VIN = "VCC", GND = "GND", CTRL = "SIG_TOP" }

[[instances]]
subcircuit = "led_driver"
prefix = "CH2"
ports = { VIN = "VCC", GND = "GND", CTRL = "SIG_CH2" }

[[instances]]
subcircuit = "pwr_stage"
prefix = "PWR"
ports = { VIN = "VCC", VOUT = "VFILT" }
"#;
    let spec: BoardSpec = toml::from_str(toml_src).unwrap();
    let ir = BoardIr::from_spec(&spec).unwrap();
    let svg = render_schematic_svg(&ir);

    assert!(svg.contains("Amp &amp; Drivers"));
    assert!(svg.contains("Rev B2"));
    assert!(svg.contains("Top Level"));
    assert!(svg.contains("CH1 (led_driver)"));
    assert!(svg.contains("CH2 (led_driver)"));
    assert!(svg.contains("PWR/FILT (rc)"));
    assert!(svg.contains("[DNP]"));
    assert!(svg.contains("stroke-dasharray=\"5,3\""));
    assert!(svg.contains("GATE [IN]"));
    assert!(svg.contains("[OUT] DRN"));
    assert!(svg.contains("CH1_LED_SW"));
    assert!(svg.contains("id=\"local_wires_"));
    assert!(svg.contains("id=\"electrical_summary\""));
    assert!(svg.contains("1.50A"));

    let flat_spec: BoardSpec = toml::from_str(
        r#"
name = "flat"
size_nm = [20000000, 20000000]
[footprints.R0402]
kind = "chip2_pin"
package = "0402"
[[placements]]
refdes = "R1"
footprint = "R0402"
value = "10k"
pos = { x = 5000000, y = 5000000 }
pin_nets = { "1" = "SIG", "2" = "GND" }
"#,
    )
    .unwrap();
    let flat_ir = BoardIr::from_spec(&flat_spec).unwrap();
    let flat_svg = render_schematic_svg(&flat_ir);
    assert!(!flat_svg.contains("Top Level"));
    assert!(!flat_svg.contains("electrical_summary"));
}

#[test]
fn schematic_kicad_netlist_pinfunction_escaping_empty_board_and_cli() {
    let dir = temp_dir("sch_cli");
    fs::write(
        dir.join("SOIC8.kicad_mod"),
        r#"(footprint "SOIC8" (layer "F.Cu")
  (pad "1" smd rect (at -2.0 0) (size 0.6 1.2) (layers "F.Cu" "F.Mask" "F.Paste"))
  (pad "2" smd rect (at -0.7 0) (size 0.6 1.2) (layers "F.Cu" "F.Mask" "F.Paste"))
)"#,
    )
    .unwrap();
    let net_path = dir.join("design.net");
    fs::write(
        &net_path,
        r#"(export (version "E")
  (components
    (comp (ref "U1") (value "MCU<A&B>") (footprint "SOIC8")
      (libsource (lib "MCU") (part "Chip1")))
  )
  (libparts
    (libpart (lib "MCU") (part "Chip1")
      (pins
        (pin (num "1") (name "VDD_IN") (type "power_in"))
        (pin (num "2") (name "TXD") (type "output"))
      ))
  )
  (nets
    (net (code "1") (name "VCC")
      (node (ref "U1") (pin "1") (pintype "power_in")))
    (net (code "2") (name "UART_\"TX\"<1>")
      (node (ref "U1") (pin "2") (pinfunction "UART_TX_PIN") (pintype "output")))
  )
)"#,
    )
    .unwrap();

    let (mut spec, _) =
        boardc::kicad_io::import_kicad_project(&net_path, &Default::default()).unwrap();
    spec.name = "Net<Board>&\"1\"".into();
    let spec_path = dir.join("board.toml");
    boardc::ir::save_spec_file(&spec, &spec_path).unwrap();

    let loaded = boardc::ir::load_spec_file(&spec_path).unwrap();
    let ir = BoardIr::from_spec(&loaded).unwrap();
    let svg = render_schematic_svg(&ir);
    assert!(svg.contains("VDD_IN [PWR]"));
    assert!(svg.contains("[OUT] UART_TX_PIN"));
    assert!(svg.contains("MCU&lt;A&amp;B&gt;"));
    assert!(svg.contains("UART_&quot;TX&quot;&lt;1&gt;"));

    let empty = base_board(two_layer_stack());
    let empty_svg = render_schematic_svg(&empty);
    assert!(empty_svg.contains("<svg "));
    assert!(empty_svg.contains("No components placed"));

    let out_a = dir.join("nested/sch_cmd.svg");
    let res_a = Command::new(env!("CARGO_BIN_EXE_boardc"))
        .args([
            "schematic",
            spec_path.to_str().unwrap(),
            "-o",
            out_a.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(
        res_a.status.success(),
        "{:?}",
        String::from_utf8_lossy(&res_a.stderr)
    );
    let txt_a = fs::read_to_string(&out_a).unwrap();
    assert!(txt_a.contains("UART_TX_PIN"));

    let out_b = dir.join("nested/svg_view.svg");
    let res_b = Command::new(env!("CARGO_BIN_EXE_boardc"))
        .args([
            "svg",
            spec_path.to_str().unwrap(),
            "-o",
            out_b.to_str().unwrap(),
            "--view",
            "schematic",
        ])
        .output()
        .unwrap();
    assert!(
        res_b.status.success(),
        "{:?}",
        String::from_utf8_lossy(&res_b.stderr)
    );
    assert_eq!(txt_a, fs::read_to_string(&out_b).unwrap());

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn drc_trace_current_capacity_and_subcircuit_merge() {
    let mut ir = base_board(four_layer_stack());
    ir.net_classes.insert(
        "PWR".into(),
        NetClass {
            name: "PWR".into(),
            track_width_nm: 150_000,
            clearance_nm: 150_000,
            via_dia_nm: 450_000,
            via_drill_nm: 200_000,
            diff_pair_width_nm: None,
            diff_pair_gap_nm: None,
            via_layers: None,
            max_current_ma: Some(2500.0),
            max_temp_rise_c: Some(10.0),
            voltage_v: None,
            min_voltage_v: None,
        },
    );
    ir.nets.insert(
        "VBUS".into(),
        NetDef {
            name: "VBUS".into(),
            class: "PWR".into(),
            ..Default::default()
        },
    );
    ir.nets.insert(
        "VBUS_HOT".into(),
        NetDef {
            name: "VBUS_HOT".into(),
            class: "PWR".into(),
            max_temp_rise_c: Some(30.0),
            ..Default::default()
        },
    );
    ir.tracks.push(Track {
        net: "VBUS".into(),
        layer: "F.Cu".into(),
        a: Pt::new(mm(5.0), mm(5.0)),
        b: Pt::new(mm(15.0), mm(5.0)),
        width: mm(0.35),
        locked: false,
    });
    ir.tracks.push(Track {
        net: "VBUS".into(),
        layer: "In2.Cu".into(),
        a: Pt::new(mm(5.0), mm(10.0)),
        b: Pt::new(mm(15.0), mm(10.0)),
        width: mm(0.35),
        locked: false,
    });
    ir.tracks.push(Track {
        net: "VBUS_HOT".into(),
        layer: "F.Cu".into(),
        a: Pt::new(mm(5.0), mm(15.0)),
        b: Pt::new(mm(15.0), mm(15.0)),
        width: mm(0.55),
        locked: false,
    });

    let rep = check_board_drc(&ir);
    let cur_vs: Vec<_> = rep
        .violations
        .iter()
        .filter(|v| v.kind == ViolationKind::CurrentCapacity)
        .collect();
    assert_eq!(
        cur_vs.len(),
        2,
        "expected F.Cu and In2.Cu VBUS fails: {cur_vs:?}"
    );
    let req_f = cur_vs
        .iter()
        .find(|v| v.layer == "F.Cu")
        .unwrap()
        .required_nm;
    let req_in2 = cur_vs
        .iter()
        .find(|v| v.layer == "In2.Cu")
        .unwrap()
        .required_nm;
    assert!(
        req_in2 > req_f,
        "inner 0.5oz requires wider trace than outer 1oz"
    );

    ir.layers[0].thickness_nm = Some(70_000);
    ir.tracks[0].width = req_f;
    let rep2 = check_board_drc(&ir);
    assert!(
        !rep2
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::CurrentCapacity && v.layer == "F.Cu")
    );

    let sub_spec: BoardSpec = toml::from_str(
        r#"
name = "sub_merge"
size_nm = [20000000, 20000000]
[footprints.R0402]
kind = "chip2_pin"
package = "0402"
[subcircuits.ch]
ports = ["P"]
[[subcircuits.ch.placements]]
refdes = "R1"
footprint = "R0402"
pos = { x = 0, y = 0 }
pin_nets = { "1" = "P", "2" = "L" }
[subcircuits.ch.nets.P]
max_current_ma = 1200.0
max_temp_rise_c = 15.0
voltage_v = 24.0
[[instances]]
subcircuit = "ch"
prefix = "A"
ports = { P = "BUS" }
[[instances]]
subcircuit = "ch"
prefix = "B"
ports = { P = "BUS" }
[nets.BUS]
max_current_ma = 2000.0
max_temp_rise_c = 20.0
voltage_v = 48.0
"#,
    )
    .unwrap();
    let sub_ir = BoardIr::from_spec(&sub_spec).unwrap();
    assert_eq!(sub_ir.net_max_current_ma("BUS"), Some(2000.0));
    assert_eq!(sub_ir.net_max_temp_rise_c("BUS"), 15.0);
    assert_eq!(sub_ir.net_voltage_range_v("BUS"), Some((24.0, 48.0)));
}

#[test]
fn drc_via_current_capacity_parallel_series_bottleneck_tht_and_4layer() {
    let mut ir = base_board(two_layer_stack());
    ir.footprints
        .insert("SMD".into(), two_pad_fp("SMD", PadKind::Smd, true));
    ir.placements.push(Placement {
        refdes: "U1".into(),
        footprint: "SMD".into(),
        pos: Pt::new(mm(10.0), mm(10.0)),
        pin_nets: BTreeMap::from([("1".into(), "PWR".into())]),
        ..Default::default()
    });
    ir.placements.push(Placement {
        refdes: "U2".into(),
        footprint: "SMD".into(),
        pos: Pt::new(mm(25.0), mm(10.0)),
        pin_nets: BTreeMap::from([("1".into(), "PWR".into())]),
        ..Default::default()
    });
    ir.nets.insert(
        "PWR".into(),
        NetDef {
            name: "PWR".into(),
            max_current_ma: Some(2000.0),
            ..Default::default()
        },
    );
    ir.tracks.push(Track {
        net: "PWR".into(),
        layer: "F.Cu".into(),
        a: Pt::new(mm(9.0), mm(10.0)),
        b: Pt::new(mm(14.0), mm(10.0)),
        width: mm(2.0),
        locked: false,
    });
    ir.tracks.push(Track {
        net: "PWR".into(),
        layer: "B.Cu".into(),
        a: Pt::new(mm(14.0), mm(10.0)),
        b: Pt::new(mm(20.0), mm(10.0)),
        width: mm(2.0),
        locked: false,
    });
    ir.tracks.push(Track {
        net: "PWR".into(),
        layer: "F.Cu".into(),
        a: Pt::new(mm(20.0), mm(10.0)),
        b: Pt::new(mm(24.0), mm(10.0)),
        width: mm(2.0),
        locked: false,
    });

    // Zero vias: same-layer check passes.
    let same_layer_only = {
        let mut b = base_board(two_layer_stack());
        b.footprints
            .insert("SMD".into(), two_pad_fp("SMD", PadKind::Smd, true));
        b.placements = ir.placements.clone();
        b.nets = ir.nets.clone();
        b.tracks.push(Track {
            net: "PWR".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(9.0), mm(10.0)),
            b: Pt::new(mm(24.0), mm(10.0)),
            width: mm(2.0),
            locked: false,
        });
        b
    };
    assert!(
        !check_board_drc(&same_layer_only)
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::ViaCurrentCapacity)
    );

    // Two 1-via transitions in SERIES (at x=14 and x=20): min-cut is still 1 via (< 2A) -> MUST FAIL.
    let mut series = ir.clone();
    series.vias.push(Via {
        net: "PWR".into(),
        pos: Pt::new(mm(14.0), mm(10.0)),
        diameter: mm(0.5),
        drill: mm(0.2),
        layers: ("F.Cu".into(), "B.Cu".into()),
        locked: false,
        tented: true,
    });
    series.vias.push(Via {
        net: "PWR".into(),
        pos: Pt::new(mm(20.0), mm(10.0)),
        diameter: mm(0.5),
        drill: mm(0.2),
        layers: ("F.Cu".into(), "B.Cu".into()),
        locked: false,
        tented: true,
    });
    let series_rep = check_board_drc(&series);
    let series_via_v: Vec<_> = series_rep
        .violations
        .iter()
        .filter(|v| v.kind == ViolationKind::ViaCurrentCapacity)
        .collect();
    assert_eq!(series_via_v.len(), 1, "series 1-via transitions must fail");
    assert_eq!(series_via_v[0].measured_nm, 1);

    // 3-island bottleneck: 3 parallel vias at x=14, only 1 via at x=20 -> MUST FAIL on 1-via cut.
    let mut bottleneck = series.clone();
    for dy in [mm(0.8), -mm(0.8)] {
        bottleneck.tracks.push(Track {
            net: "PWR".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(14.0), mm(10.0)),
            b: Pt::new(mm(14.0), mm(10.0) + dy),
            width: mm(0.5),
            locked: false,
        });
        bottleneck.tracks.push(Track {
            net: "PWR".into(),
            layer: "B.Cu".into(),
            a: Pt::new(mm(14.0), mm(10.0)),
            b: Pt::new(mm(14.0), mm(10.0) + dy),
            width: mm(0.5),
            locked: false,
        });
        bottleneck.vias.push(Via {
            net: "PWR".into(),
            pos: Pt::new(mm(14.0), mm(10.0) + dy),
            diameter: mm(0.5),
            drill: mm(0.2),
            layers: ("F.Cu".into(), "B.Cu".into()),
            locked: false,
            tented: true,
        });
    }
    let bn_rep = check_board_drc(&bottleneck);
    assert!(
        bn_rep
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::ViaCurrentCapacity && v.measured_nm == 1)
    );

    // Add 1 parallel via at x=20 (2 vias each end, ~2.14A > 2.0A) -> PASS.
    let mut parallel_ok = bottleneck;
    parallel_ok.tracks.push(Track {
        net: "PWR".into(),
        layer: "F.Cu".into(),
        a: Pt::new(mm(20.0), mm(10.0)),
        b: Pt::new(mm(20.0), mm(10.8)),
        width: mm(0.5),
        locked: false,
    });
    parallel_ok.tracks.push(Track {
        net: "PWR".into(),
        layer: "B.Cu".into(),
        a: Pt::new(mm(20.0), mm(10.0)),
        b: Pt::new(mm(20.0), mm(10.8)),
        width: mm(0.5),
        locked: false,
    });
    parallel_ok.vias.push(Via {
        net: "PWR".into(),
        pos: Pt::new(mm(20.0), mm(10.8)),
        diameter: mm(0.5),
        drill: mm(0.2),
        layers: ("F.Cu".into(), "B.Cu".into()),
        locked: false,
        tented: true,
    });
    assert!(
        !check_board_drc(&parallel_ok)
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::ViaCurrentCapacity)
    );

    // 4-layer through-hole via does NOT double-count barrel capacity across inner layers.
    let mut four_l = base_board(four_layer_stack());
    four_l
        .footprints
        .insert("SMD".into(), two_pad_fp("SMD", PadKind::Smd, true));
    four_l.placements = ir.placements.clone();
    four_l.placements[1].side = Side::Bottom;
    four_l.nets = ir.nets.clone();
    four_l.tracks = vec![
        track("PWR", "F.Cu", 9.0, 10.0, 15.0, 10.0, 2.0),
        track("PWR", "B.Cu", 15.0, 10.0, 24.0, 10.0, 2.0),
    ];
    four_l
        .vias
        .push(via("PWR", 15.0, 10.0, 0.5, 0.2, "F.Cu", "B.Cu"));
    assert!(
        check_board_drc(&four_l)
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::ViaCurrentCapacity)
    );

    // Parallel THT barrel (0.6mm ~2.1A) + 1 via (0.2mm ~1.07A) carries 2A transition F.Cu <-> B.Cu.
    let mut tht_ir = base_board(two_layer_stack());
    tht_ir
        .footprints
        .insert("SMD".into(), two_pad_fp("SMD", PadKind::Smd, true));
    let mut tht_fp = two_pad_fp("THT06", PadKind::Tht, true);
    tht_fp.pads[0].drill_nm = Some(mm(0.6));
    tht_ir.footprints.insert("THT06".into(), tht_fp);
    tht_ir.placements.push(Placement {
        refdes: "U1".into(),
        footprint: "SMD".into(),
        pos: Pt::new(mm(10.0), mm(10.0)),
        pin_nets: BTreeMap::from([("1".into(), "PWR".into())]),
        ..Default::default()
    });
    tht_ir.placements.push(Placement {
        refdes: "U2".into(),
        footprint: "SMD".into(),
        pos: Pt::new(mm(25.0), mm(10.0)),
        side: Side::Bottom,
        pin_nets: BTreeMap::from([("1".into(), "PWR".into())]),
        ..Default::default()
    });
    tht_ir.nets = ir.nets;
    tht_ir.tracks = vec![
        track("PWR", "F.Cu", 9.0, 10.0, 18.0, 10.0, 2.0),
        track("PWR", "B.Cu", 15.0, 10.0, 24.0, 10.0, 2.0),
    ];
    tht_ir
        .vias
        .push(via("PWR", 15.0, 10.0, 0.5, 0.2, "F.Cu", "B.Cu"));
    assert!(
        check_board_drc(&tht_ir)
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::ViaCurrentCapacity)
    );
    tht_ir.placements.push(Placement {
        refdes: "J1".into(),
        footprint: "THT06".into(),
        pos: Pt::new(mm(19.0), mm(10.0)),
        pin_nets: BTreeMap::from([("1".into(), "PWR".into())]),
        ..Default::default()
    });
    assert!(
        !check_board_drc(&tht_ir)
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::ViaCurrentCapacity)
    );
}

#[test]
fn drc_ipc2221b_voltage_clearance_surfaces_intervals_and_overrides() {
    let mut ir = base_board(four_layer_stack());
    ir.footprints
        .insert("SMD".into(), two_pad_fp("SMD", PadKind::Smd, true));
    ir.net_classes.insert(
        "HV_CLS".into(),
        NetClass {
            name: "HV_CLS".into(),
            track_width_nm: 150_000,
            clearance_nm: 150_000,
            via_dia_nm: 450_000,
            via_drill_nm: 200_000,
            diff_pair_width_nm: None,
            diff_pair_gap_nm: None,
            via_layers: None,
            max_current_ma: None,
            max_temp_rise_c: None,
            voltage_v: Some(400.0),
            min_voltage_v: Some(0.0),
        },
    );
    ir.nets.insert(
        "HV".into(),
        NetDef {
            name: "HV".into(),
            class: "HV_CLS".into(),
            voltage_v: Some(400.0),
            min_voltage_v: None,
            ..Default::default()
        },
    );
    ir.nets.insert(
        "HV_SHUNT".into(),
        NetDef {
            name: "HV_SHUNT".into(),
            voltage_v: Some(400.0),
            ..Default::default()
        },
    );
    ir.nets.insert(
        "SW_NODE".into(),
        NetDef {
            name: "SW_NODE".into(),
            voltage_v: Some(400.0),
            min_voltage_v: Some(0.0),
            ..Default::default()
        },
    );
    ir.nets.insert(
        "POS48".into(),
        NetDef {
            name: "POS48".into(),
            voltage_v: Some(48.0),
            ..Default::default()
        },
    );
    ir.nets.insert(
        "NEG48".into(),
        NetDef {
            name: "NEG48".into(),
            voltage_v: Some(-48.0),
            ..Default::default()
        },
    );

    assert_eq!(ir.net_voltage_range_v("HV"), Some((400.0, 400.0)));
    assert_eq!(ir.pair_voltage_diff_v("HV", "HV_SHUNT"), Some(0.0));
    assert_eq!(ir.pair_voltage_diff_v("HV", "SW_NODE"), Some(400.0));
    assert_eq!(ir.pair_voltage_diff_v("POS48", "NEG48"), Some(96.0));
    assert_eq!(ir.pair_voltage_diff_v("HV", "GND"), Some(400.0));

    // Equal-potential shunt: HV vs HV_SHUNT at 0.25mm passes (> 0.15mm design rule, dV=0V).
    ir.tracks.push(Track {
        net: "HV".into(),
        layer: "F.Cu".into(),
        a: Pt::new(mm(5.0), mm(2.0)),
        b: Pt::new(mm(8.0), mm(2.0)),
        width: mm(0.2),
        locked: false,
    });
    ir.tracks.push(Track {
        net: "HV_SHUNT".into(),
        layer: "F.Cu".into(),
        a: Pt::new(mm(5.0), mm(2.45)),
        b: Pt::new(mm(8.0), mm(2.45)),
        width: mm(0.2),
        locked: false,
    });

    // External coated (B4): 400V requires 0.80mm; 0.50mm gap fails on F.Cu, passes on In2.Cu (B1=0.25mm).
    ir.tracks.push(Track {
        net: "SW_NODE".into(),
        layer: "F.Cu".into(),
        a: Pt::new(mm(5.0), mm(6.0)),
        b: Pt::new(mm(8.0), mm(6.0)),
        width: mm(0.2),
        locked: false,
    });
    ir.tracks.push(Track {
        net: "HV".into(),
        layer: "F.Cu".into(),
        a: Pt::new(mm(5.0), mm(6.7)),
        b: Pt::new(mm(8.0), mm(6.7)),
        width: mm(0.2),
        locked: false,
    });
    ir.tracks.push(Track {
        net: "SW_NODE".into(),
        layer: "In2.Cu".into(),
        a: Pt::new(mm(5.0), mm(6.0)),
        b: Pt::new(mm(8.0), mm(6.0)),
        width: mm(0.2),
        locked: false,
    });
    ir.tracks.push(Track {
        net: "HV".into(),
        layer: "In2.Cu".into(),
        a: Pt::new(mm(5.0), mm(6.7)),
        b: Pt::new(mm(8.0), mm(6.7)),
        width: mm(0.2),
        locked: false,
    });

    // External uncoated (B2) pad-to-pad: 400V requires 2.50mm; 1.00mm gap fails B2.
    ir.placements.push(Placement {
        refdes: "U1".into(),
        footprint: "SMD".into(),
        pos: Pt::new(mm(20.0), mm(15.0)),
        pin_nets: BTreeMap::from([("1".into(), "HV".into())]),
        ..Default::default()
    });
    ir.placements.push(Placement {
        refdes: "U2".into(),
        footprint: "SMD".into(),
        pos: Pt::new(mm(20.0), mm(17.0)),
        pin_nets: BTreeMap::from([("1".into(), "GND".into())]),
        ..Default::default()
    });

    // Bipolar +48V vs -48V (dV=96V): F.Cu coated requires B4=130um (<150um rule), untented via requires B2=600um.
    ir.vias.push(Via {
        net: "POS48".into(),
        pos: Pt::new(mm(30.0), mm(20.0)),
        diameter: mm(0.45),
        drill: mm(0.2),
        layers: ("F.Cu".into(), "B.Cu".into()),
        locked: false,
        tented: false,
    });
    ir.vias.push(Via {
        net: "NEG48".into(),
        pos: Pt::new(mm(30.0), mm(20.85)),
        diameter: mm(0.45),
        drill: mm(0.2),
        layers: ("F.Cu".into(), "B.Cu".into()),
        locked: false,
        tented: false,
    });

    // HV pour vs GND track on B.Cu: 0.40mm gap < B4(800um).
    ir.pours.push(PourSpec {
        name: "GND_P".into(),
        net: "GND".into(),
        layer: "B.Cu".into(),
        remove_islands: false,
        outline: vec![
            Pt::new(mm(2.0), mm(20.0)),
            Pt::new(mm(12.0), mm(20.0)),
            Pt::new(mm(12.0), mm(28.0)),
            Pt::new(mm(2.0), mm(28.0)),
        ],
        ..Default::default()
    });
    ir.tracks.push(Track {
        net: "HV".into(),
        layer: "B.Cu".into(),
        a: Pt::new(mm(12.5), mm(22.0)),
        b: Pt::new(mm(12.5), mm(26.0)),
        width: mm(0.2),
        locked: false,
    });
    fill_zones(&mut ir);

    let rep = check_board_drc(&ir);
    let vs: Vec<_> = rep
        .violations
        .iter()
        .filter(|v| v.kind == ViolationKind::VoltageClearance)
        .collect();
    assert!(
        vs.iter()
            .any(|v| v.layer == "F.Cu" && v.required_nm == 800_000),
        "expected B4 track violation on F.Cu: {vs:?}"
    );
    assert!(
        !vs.iter().any(|v| v.layer == "In2.Cu"),
        "In2.Cu B1 (250um) should pass 500um gap"
    );
    assert!(
        vs.iter().any(|v| v.required_nm
            == ipc2221_min_clearance_nm(400.0, ConductorSurface::ExternalUncoated)),
        "expected B2 pad-pad violation"
    );
    assert!(
        vs.iter()
            .any(|v| v.net_a == "POS48" && v.net_b == "NEG48" && v.required_nm == 600_000),
        "expected untented via B2 violation for 96V"
    );
    assert!(
        vs.iter()
            .any(|v| v.layer == "B.Cu" && v.required_nm == 800_000),
        "expected pour-to-track B4 violation on B.Cu"
    );
    assert!(
        !vs.iter().any(|v| v.net_a == "HV" && v.net_b == "HV_SHUNT"),
        "equal potential shunt must pass"
    );
}

#[test]
fn electrical_metadata_validation_rejects_invalid_values() {
    let cases = [
        ("neg_current", "max_current_ma = -10.0"),
        ("zero_current", "max_current_ma = 0.0"),
        ("neg_dt", "max_temp_rise_c = 0.0"),
        ("min_without_v", "min_voltage_v = 0.0"),
        ("min_gt_max", "voltage_v = 12.0\nmin_voltage_v = 24.0"),
    ];
    for (tag, extra) in cases {
        let toml_src = format!(
            r#"
name = "{tag}"
size_nm = [10000000, 10000000]
[nets.VCC]
{extra}
"#
        );
        let spec: BoardSpec = toml::from_str(&toml_src).unwrap();
        assert!(
            BoardIr::from_spec(&spec).is_err(),
            "expected error for {tag}"
        );
    }

    let mut ir = base_board(two_layer_stack());
    ir.nets.insert(
        "BAD".into(),
        NetDef {
            name: "BAD".into(),
            voltage_v: Some(f64::NAN),
            ..Default::default()
        },
    );
    assert!(validate_board_ir_pins(&ir, &PathBuf::from("test.json")).is_err());

    let mut ir2 = base_board(two_layer_stack());
    ir2.net_classes.insert(
        "BAD_CLS".into(),
        NetClass {
            name: "BAD_CLS".into(),
            track_width_nm: 150_000,
            clearance_nm: 150_000,
            via_dia_nm: 450_000,
            via_drill_nm: 200_000,
            diff_pair_width_nm: None,
            diff_pair_gap_nm: None,
            via_layers: None,
            max_current_ma: Some(f64::INFINITY),
            max_temp_rise_c: None,
            voltage_v: None,
            min_voltage_v: None,
        },
    );
    assert!(validate_board_ir_pins(&ir2, &PathBuf::from("test.json")).is_err());
}

#[test]
fn drc_tht_min_cut_does_not_shadow_via_failure() {
    let mut ir = base_board(two_layer_stack());
    ir.footprints
        .insert("SMD".into(), two_pad_fp("SMD", PadKind::Smd, true));
    ir.footprints
        .insert("THT".into(), two_pad_fp("THT", PadKind::Tht, true));
    ir.nets.insert(
        "PWR".into(),
        NetDef {
            name: "PWR".into(),
            max_current_ma: Some(3000.0),
            ..Default::default()
        },
    );
    ir.placements = vec![
        Placement {
            refdes: "J1".into(),
            footprint: "THT".into(),
            pos: Pt::new(mm(11.0), mm(10.0)),
            pin_nets: BTreeMap::from([("1".into(), "PWR".into())]),
            ..Default::default()
        },
        Placement {
            refdes: "U1".into(),
            footprint: "SMD".into(),
            pos: Pt::new(mm(25.0), mm(10.0)),
            side: Side::Bottom,
            pin_nets: BTreeMap::from([("1".into(), "PWR".into())]),
            ..Default::default()
        },
    ];
    ir.tracks = vec![
        track("PWR", "F.Cu", 10.0, 10.0, 15.0, 10.0, 2.5),
        track("PWR", "F.Cu", 15.0, 9.5, 15.0, 10.5, 0.8),
        track("PWR", "B.Cu", 15.0, 9.5, 15.0, 10.5, 0.8),
        track("PWR", "B.Cu", 15.0, 10.0, 24.0, 10.0, 2.5),
    ];
    ir.vias = vec![
        via("PWR", 15.0, 9.5, 0.5, 0.2, "F.Cu", "B.Cu"),
        via("PWR", 15.0, 10.5, 0.5, 0.2, "F.Cu", "B.Cu"),
    ];
    let vs: Vec<_> = check_board_drc(&ir)
        .violations
        .into_iter()
        .filter(|v| v.kind == ViolationKind::ViaCurrentCapacity)
        .collect();
    assert_eq!(vs.len(), 1, "unrouted THT side must not shadow 2-via cut");
    assert_eq!(vs[0].measured_nm, 2);

    // Series THT barrel (1.95A) ahead of 2 vias (2.13A < 3A) also must NOT mask the via cut.
    ir.placements[0].pos = Pt::new(mm(11.0), mm(15.0));
    ir.placements.push(Placement {
        refdes: "U0".into(),
        footprint: "SMD".into(),
        pos: Pt::new(mm(6.0), mm(10.0)),
        pin_nets: BTreeMap::from([("1".into(), "PWR".into())]),
        ..Default::default()
    });
    ir.tracks = vec![
        track("PWR", "F.Cu", 5.0, 10.0, 10.0, 15.0, 2.5),
        track("PWR", "B.Cu", 10.0, 15.0, 15.0, 10.0, 2.5),
        track("PWR", "B.Cu", 15.0, 9.5, 15.0, 10.5, 0.8),
        track("PWR", "F.Cu", 15.0, 9.5, 15.0, 10.5, 0.8),
        track("PWR", "F.Cu", 15.0, 10.0, 24.0, 10.0, 2.5),
    ];
    ir.placements[1].side = Side::Top;
    let vs2: Vec<_> = check_board_drc(&ir)
        .violations
        .into_iter()
        .filter(|v| v.kind == ViolationKind::ViaCurrentCapacity)
        .collect();
    assert_eq!(
        vs2.len(),
        1,
        "series THT bottleneck must not shadow downstream via cut"
    );
    assert_eq!(vs2[0].measured_nm, 2);
}

#[test]
fn drc_stitching_via_same_layer_pads_no_false_positive() {
    for use_tht in [false, true] {
        let mut ir = base_board(two_layer_stack());
        ir.footprints
            .insert("SMD".into(), two_pad_fp("SMD", PadKind::Smd, true));
        ir.footprints
            .insert("THT".into(), two_pad_fp("THT", PadKind::Tht, true));
        ir.nets.insert(
            "PWR".into(),
            NetDef {
                name: "PWR".into(),
                max_current_ma: Some(5000.0),
                ..Default::default()
            },
        );
        ir.placements = vec![
            Placement {
                refdes: "U1".into(),
                footprint: "SMD".into(),
                pos: Pt::new(mm(10.0), mm(10.0)),
                pin_nets: BTreeMap::from([("1".into(), "PWR".into())]),
                ..Default::default()
            },
            Placement {
                refdes: if use_tht { "J1" } else { "U2" }.into(),
                footprint: if use_tht { "THT" } else { "SMD" }.into(),
                pos: Pt::new(mm(25.0), mm(10.0)),
                pin_nets: BTreeMap::from([("1".into(), "PWR".into())]),
                ..Default::default()
            },
        ];
        ir.tracks
            .push(track("PWR", "F.Cu", 9.0, 10.0, 24.0, 10.0, 4.0));
        ir.vias
            .push(via("PWR", 15.0, 10.0, 0.5, 0.2, "F.Cu", "B.Cu"));
        ir.pours.push(PourSpec {
            name: "P_BOT".into(),
            net: "PWR".into(),
            layer: "B.Cu".into(),
            remove_islands: false,
            outline: vec![
                Pt::new(mm(12.0), mm(6.0)),
                Pt::new(mm(18.0), mm(6.0)),
                Pt::new(mm(18.0), mm(14.0)),
                Pt::new(mm(12.0), mm(14.0)),
            ],
            ..Default::default()
        });
        fill_zones(&mut ir);
        let vs: Vec<_> = check_board_drc(&ir)
            .violations
            .into_iter()
            .filter(|v| v.kind == ViolationKind::ViaCurrentCapacity)
            .collect();
        assert!(
            vs.is_empty(),
            "stitching via with shared F.Cu pads (tht={use_tht}) fired false positive: {vs:?}"
        );
    }
}

#[test]
fn electrical_overflow_bounds_and_saturating_safety() {
    for bad in [
        "max_current_ma = 2000000.0",
        "max_temp_rise_c = 600.0",
        "voltage_v = 200000.0",
        "voltage_v = 0.0\nmin_voltage_v = -200000.0",
    ] {
        let toml_src = format!("name = \"ov\"\nsize_nm = [10000000, 10000000]\n[nets.N]\n{bad}");
        let spec: BoardSpec = toml::from_str(&toml_src).unwrap();
        assert!(BoardIr::from_spec(&spec).is_err(), "expected err for {bad}");
    }
    assert_eq!(
        ipc2221_min_clearance_nm(f64::INFINITY, ConductorSurface::Internal),
        MAX_ELECTRICAL_NM
    );
    let expanded = BBoxNm::new(-10, -10, 10, 10).expand(i64::MAX);
    assert_eq!(expanded.min_x, i64::MIN);
    assert_eq!(expanded.max_x, i64::MAX);

    let mut ir = base_board(two_layer_stack());
    ir.nets.insert(
        "EXTREME".into(),
        NetDef {
            name: "EXTREME".into(),
            max_current_ma: Some(1e12),
            ..Default::default()
        },
    );
    ir.tracks
        .push(track("EXTREME", "F.Cu", 5.0, 5.0, 15.0, 5.0, 1.0));
    ir.tracks
        .push(track("EXTREME", "B.Cu", 15.0, 5.0, 25.0, 5.0, 1.0));
    ir.vias
        .push(via("EXTREME", 15.0, 5.0, 0.5, 0.2, "F.Cu", "B.Cu"));
    let rep = check_board_drc(&ir);
    assert!(
        rep.violations
            .iter()
            .any(|v| v.kind == ViolationKind::ViaCurrentCapacity)
    );
}

#[test]
fn drc_tht_barrel_inner_layer_voltage_clearance() {
    let mut ir = base_board(four_layer_stack());
    let mut outer_tht = two_pad_fp("THT_OUTER", PadKind::Tht, true);
    for p in &mut outer_tht.pads {
        p.layers = vec!["F.Cu".into(), "B.Cu".into(), "*.Mask".into()];
    }
    ir.footprints.insert("THT_OUTER".into(), outer_tht);
    ir.nets.insert(
        "HV".into(),
        NetDef {
            name: "HV".into(),
            voltage_v: Some(1000.0),
            ..Default::default()
        },
    );
    ir.placements.push(Placement {
        refdes: "J1".into(),
        footprint: "THT_OUTER".into(),
        pos: Pt::new(mm(11.0), mm(10.0)),
        pin_nets: BTreeMap::from([("1".into(), "HV".into())]),
        ..Default::default()
    });
    // Drill center at (10, 10), radius 0.25mm -> edge at x=10.25mm; In1.Cu track radius 0.1mm at x=10.65mm => 0.30mm gap (< B1 1.50mm).
    ir.tracks
        .push(track("GND", "In1.Cu", 10.65, 5.0, 10.65, 15.0, 0.2));
    let vs: Vec<_> = check_board_drc(&ir)
        .violations
        .into_iter()
        .filter(|v| v.kind == ViolationKind::VoltageClearance && v.layer == "In1.Cu")
        .collect();
    assert!(
        !vs.is_empty(),
        "inner-layer track near 1000V THT barrel must emit VoltageClearance on In1.Cu"
    );
    assert_eq!(vs[0].required_nm, 1_500_000);
}

#[test]
fn default_net_class_inheritance_and_subcircuit_port_class_merge() {
    let mut ir = base_board(two_layer_stack());
    ir.net_classes.insert(
        "Default".into(),
        NetClass {
            name: "Default".into(),
            track_width_nm: 150_000,
            clearance_nm: 150_000,
            via_dia_nm: 450_000,
            via_drill_nm: 200_000,
            diff_pair_width_nm: None,
            diff_pair_gap_nm: None,
            via_layers: None,
            max_current_ma: Some(2500.0),
            max_temp_rise_c: Some(10.0),
            voltage_v: Some(400.0),
            min_voltage_v: None,
        },
    );
    assert_eq!(ir.net_max_current_ma("UNLISTED"), Some(2500.0));
    assert_eq!(ir.net_voltage_range_v("UNLISTED"), Some((400.0, 400.0)));
    ir.tracks
        .push(track("UNLISTED", "F.Cu", 5.0, 5.0, 15.0, 5.0, 0.2));
    let rep = check_board_drc(&ir);
    assert!(
        rep.violations
            .iter()
            .any(|v| v.kind == ViolationKind::CurrentCapacity && v.net_a == "UNLISTED")
    );

    let spec: BoardSpec = toml::from_str(
        r#"
name = "sub_cls"
size_nm = [20000000, 20000000]
[footprints.R0402]
kind = "chip2_pin"
package = "0402"
[net_classes.HV]
name = "HV"
track_width_nm = 200000
clearance_nm = 200000
via_dia_nm = 450000
via_drill_nm = 200000
voltage_v = 400.0
max_current_ma = 5000.0
max_temp_rise_c = 10.0
[nets.BUS]
class = "HV"
[subcircuits.ch]
ports = ["P"]
[[subcircuits.ch.placements]]
refdes = "R1"
footprint = "R0402"
pos = { x = 0, y = 0 }
pin_nets = { "1" = "P", "2" = "L" }
[subcircuits.ch.nets.P]
voltage_v = 12.0
max_current_ma = 100.0
max_temp_rise_c = 30.0
[[instances]]
subcircuit = "ch"
prefix = "A"
ports = { P = "BUS" }
"#,
    )
    .unwrap();
    let sub_ir = BoardIr::from_spec(&spec).unwrap();
    assert_eq!(sub_ir.net_max_current_ma("BUS"), Some(5000.0));
    assert_eq!(sub_ir.net_max_temp_rise_c("BUS"), 10.0);
    assert_eq!(sub_ir.net_voltage_range_v("BUS"), Some((12.0, 400.0)));
}

#[test]
fn custom_outer_layer_names_enforce_b2_voltage_clearance() {
    let mut ir = base_board(stack(&[
        ("Top", LayerKind::Signal, Some(Side::Top)),
        ("Mid", LayerKind::Signal, None),
        ("Bottom", LayerKind::Signal, Some(Side::Bottom)),
    ]));
    let mut fp = two_pad_fp("CUSTOM_SMD", PadKind::Smd, true);
    for p in &mut fp.pads {
        p.layers = vec!["Top".into(), "F.Mask".into()];
    }
    ir.footprints.insert("CUSTOM_SMD".into(), fp);
    ir.nets.insert(
        "HV".into(),
        NetDef {
            name: "HV".into(),
            voltage_v: Some(400.0),
            ..Default::default()
        },
    );
    ir.placements = vec![
        Placement {
            refdes: "U1".into(),
            footprint: "CUSTOM_SMD".into(),
            pos: Pt::new(mm(10.0), mm(10.0)),
            pin_nets: BTreeMap::from([("1".into(), "HV".into())]),
            ..Default::default()
        },
        Placement {
            refdes: "U2".into(),
            footprint: "CUSTOM_SMD".into(),
            pos: Pt::new(mm(10.0), mm(12.0)),
            pin_nets: BTreeMap::from([("1".into(), "GND".into())]),
            ..Default::default()
        },
    ];
    let vs: Vec<_> = check_board_drc(&ir)
        .violations
        .into_iter()
        .filter(|v| v.kind == ViolationKind::VoltageClearance)
        .collect();
    assert!(
        vs.iter()
            .any(|v| v.layer == "Top" && v.required_nm == 2_500_000),
        "expected B2 (2.5mm) on custom outer layer 'Top': {vs:?}"
    );
}

#[test]
fn thermal_plane_credits_filled_pours_only_and_split_pours() {
    let mut fp_only = base_board(two_layer_stack());
    fp_only.filled_pours.push(FilledPour {
        net: "GND".into(),
        layer: "B.Cu".into(),
        priority: 0,
        polys: vec![PourPoly {
            outer: vec![
                Pt::new(0, 0),
                Pt::new(mm(30.0), 0),
                Pt::new(mm(30.0), mm(25.0)),
                Pt::new(0, mm(25.0)),
            ],
            holes: Vec::new(),
        }],
    });
    assert!(
        resolve_thermal_context(&fp_only, "F.Cu")
            .plane_dist_nm
            .is_some()
    );

    let mut split = base_board(two_layer_stack());
    for (name, x0, x1) in [("P1", 0.0, 12.0), ("P2", 14.0, 26.0)] {
        split.pours.push(PourSpec {
            name: name.into(),
            net: "GND".into(),
            layer: "B.Cu".into(),
            outline: vec![
                Pt::new(mm(x0), 0),
                Pt::new(mm(x1), 0),
                Pt::new(mm(x1), mm(30.0)),
                Pt::new(mm(x0), mm(30.0)),
            ],
            ..Default::default()
        });
    }
    assert!(
        resolve_thermal_context(&split, "F.Cu")
            .plane_dist_nm
            .is_some()
    );
}

#[test]
fn placement_pin_labels_override_footprint_pin_names() {
    let spec: BoardSpec = toml::from_str(
        r#"
name = "lbl_prec"
size_nm = [10000000, 10000000]
[footprints.FP]
kind = "chip2_pin"
package = "0603"
pin_names = { EXPLICIT_NAME = "1", OTHER = "2" }
[[placements]]
refdes = "U1"
footprint = "FP"
pos = { x = 5000000, y = 5000000 }
pin_nets = { "1" = "SIG", "2" = "GND" }
[[placements]]
refdes = "U2"
footprint = "FP"
pos = { x = 7000000, y = 5000000 }
pin_nets = { "1" = "SIG", "2" = "GND" }
pin_labels = { "1" = "PL_OVERRIDE" }
"#,
    )
    .unwrap();
    let ir = BoardIr::from_spec(&spec).unwrap();
    let svg = render_schematic_svg(&ir);
    assert!(svg.contains("EXPLICIT_NAME"));
    assert!(svg.contains("PL_OVERRIDE"));
}

#[test]
fn schematic_svg_unique_ids_and_outer_channel_label_bounds() {
    let spec: BoardSpec = toml::from_str(
        r#"
name = "svg_bounds"
size_nm = [30000000, 30000000]
[footprints.R]
kind = "chip2_pin"
package = "0603"
[subcircuits.blk]
ports = []
[[subcircuits.blk.placements]]
refdes = "R1"
footprint = "R"
pos = { x = 0, y = 0 }
pin_nets = { "1" = "VERY_LONG_OUTER_CHANNEL_LOCAL_NET_NAME_XYZ", "2" = "GND" }
[[subcircuits.blk.placements]]
refdes = "R2"
footprint = "R"
pos = { x = 3000000, y = 0 }
pin_nets = { "1" = "VERY_LONG_OUTER_CHANNEL_LOCAL_NET_NAME_XYZ", "2" = "GND" }
[[instances]]
subcircuit = "blk"
prefix = "A"
[[instances]]
subcircuit = "blk"
prefix = "B"
"#,
    )
    .unwrap();
    let ir = BoardIr::from_spec(&spec).unwrap();
    let svg = render_schematic_svg(&ir);

    let mut ids = std::collections::HashSet::new();
    for part in svg.split("id=\"").skip(1) {
        let id = part.split('"').next().unwrap();
        assert!(ids.insert(id), "duplicate XML id '{id}' in schematic SVG");
    }

    let vb = svg
        .split("viewBox=\"0 0 ")
        .nth(1)
        .unwrap()
        .split('"')
        .next()
        .unwrap();
    let total_w: f64 = vb.split_whitespace().next().unwrap().parse().unwrap();
    let label_line = svg
        .lines()
        .find(|l| l.contains("VERY_LONG_OUTER_CHANNEL_LOCAL_NET_NAME_XYZ") && l.contains("<text"))
        .unwrap();
    let tx: f64 = label_line
        .split("x=\"")
        .nth(1)
        .unwrap()
        .split('"')
        .next()
        .unwrap()
        .parse()
        .unwrap();
    let grp_line = svg
        .lines()
        .find(|l| l.contains("id=\"local_wires_0\""))
        .unwrap();
    let gx: f64 = grp_line
        .split("translate(")
        .nth(1)
        .unwrap()
        .split(',')
        .next()
        .unwrap()
        .parse()
        .unwrap();
    let half_w = ("A_VERY_LONG_OUTER_CHANNEL_LOCAL_NET_NAME_XYZ".len() as f64 * 7.2 + 8.0) * 0.5;
    assert!(gx + tx - half_w >= 0.0, "label clipped left edge");
    assert!(gx + tx + half_w <= total_w, "label clipped right edge");
}

#[test]
fn drc_multilayer_via_dedup_and_net_b_populated() {
    let mut ir = base_board(four_layer_stack());
    ir.footprints
        .insert("SMD".into(), two_pad_fp("SMD", PadKind::Smd, true));
    let mut inner_fp = two_pad_fp("MID", PadKind::Smd, false);
    for p in &mut inner_fp.pads {
        p.layers = vec!["In1.Cu".into()];
    }
    ir.footprints.insert("MID".into(), inner_fp);
    ir.nets.insert(
        "PWR".into(),
        NetDef {
            name: "PWR".into(),
            max_current_ma: Some(2500.0),
            ..Default::default()
        },
    );
    ir.placements = vec![
        Placement {
            refdes: "U1".into(),
            footprint: "SMD".into(),
            pos: Pt::new(mm(10.0), mm(10.0)),
            pin_nets: BTreeMap::from([("1".into(), "PWR".into())]),
            ..Default::default()
        },
        Placement {
            refdes: "U2".into(),
            footprint: "MID".into(),
            pos: Pt::new(mm(25.0), mm(10.0)),
            pin_nets: BTreeMap::from([("1".into(), "PWR".into())]),
            ..Default::default()
        },
        Placement {
            refdes: "U3".into(),
            footprint: "SMD".into(),
            pos: Pt::new(mm(10.0), mm(15.0)),
            side: Side::Bottom,
            pin_nets: BTreeMap::from([("1".into(), "PWR".into())]),
            ..Default::default()
        },
    ];
    // F.Cu and B.Cu pads both tie into via(15,10) on F.Cu/B.Cu while U2 is on In1.Cu -> single via crosses cut on 2 Z-segments.
    ir.tracks = vec![
        track("PWR", "F.Cu", 9.0, 10.0, 15.0, 10.0, 2.0),
        track("PWR", "B.Cu", 9.0, 15.0, 15.0, 10.0, 2.0),
        track("PWR", "In1.Cu", 15.0, 10.0, 24.0, 10.0, 2.0),
    ];
    ir.vias
        .push(via("PWR", 15.0, 10.0, 0.5, 0.2, "F.Cu", "B.Cu"));
    let vs: Vec<_> = check_board_drc(&ir)
        .violations
        .into_iter()
        .filter(|v| v.kind == ViolationKind::ViaCurrentCapacity)
        .collect();
    assert_eq!(vs.len(), 1);
    assert_eq!(
        vs[0].measured_nm, 1,
        "single physical via must not double-count"
    );
    assert_eq!(vs[0].net_b, "PWR");
}

fn svg_attr<'a>(line: &'a str, name: &str) -> &'a str {
    let pat = format!(" {name}=\"");
    line.split(&pat).nth(1).unwrap().split('"').next().unwrap()
}

fn parse_schematic_dims(svg: &str) -> (f64, f64, f64, f64) {
    let svg_line = svg.lines().find(|l| l.starts_with("<svg ")).unwrap();
    let vb: Vec<f64> = svg_attr(svg_line, "viewBox")
        .split_whitespace()
        .map(|s| s.parse().unwrap())
        .collect();
    let w = svg_attr(svg_line, "width")
        .trim_end_matches("px")
        .parse()
        .unwrap();
    let h = svg_attr(svg_line, "height")
        .trim_end_matches("px")
        .parse()
        .unwrap();
    (vb[2], vb[3], w, h)
}

#[test]
fn schematic_svg_preserves_viewbox_aspect_ratio() {
    // Tall schematic (139 resistors -> 35 rows) exceeding 3200px height scales width uniformly.
    let mut tall = base_board(two_layer_stack());
    tall.footprints
        .insert("R0603".into(), two_pad_fp("R0603", PadKind::Smd, true));
    for i in 0..139 {
        tall.placements.push(Placement {
            refdes: format!("R{}", i + 1),
            footprint: "R0603".into(),
            value: "10k".into(),
            pos: Pt::new(mm(5.0), mm(5.0)),
            pin_nets: BTreeMap::from([("1".into(), "VCC".into()), ("2".into(), "GND".into())]),
            ..Default::default()
        });
    }
    let tall_svg = render_schematic_svg(&tall);
    let (tvw, tvh, tpw, tph) = parse_schematic_dims(&tall_svg);
    assert!(
        tvh > 3200.0,
        "expected tall viewBox height > 3200, got {tvh}"
    );
    assert_eq!(tph, 3200.0);
    assert_eq!(tpw, (tvw * 3200.0 / tvh).round());
    assert!(
        ((tpw / tph) - (tvw / tvh)).abs() < 0.002,
        "tall aspect mismatch: {tpw}/{tph} vs {tvw}/{tvh}"
    );

    // Wide schematic exceeding 3200px width scales height uniformly.
    let mut wide = base_board(two_layer_stack());
    wide.footprints
        .insert("R0603".into(), two_pad_fp("R0603", PadKind::Smd, true));
    let long_net = "WIDE_NET_".to_string() + &"X".repeat(200);
    for i in 0..4 {
        wide.placements.push(Placement {
            refdes: format!("R{}", i + 1),
            footprint: "R0603".into(),
            pos: Pt::new(mm(5.0), mm(5.0)),
            pin_nets: BTreeMap::from([
                ("1".into(), format!("{long_net}_{i}")),
                ("2".into(), "GND".into()),
            ]),
            ..Default::default()
        });
    }
    let wide_svg = render_schematic_svg(&wide);
    let (wvw, wvh, wpw, wph) = parse_schematic_dims(&wide_svg);
    assert!(
        wvw > 3200.0,
        "expected wide viewBox width > 3200, got {wvw}"
    );
    assert_eq!(wpw, 3200.0);
    assert!(wph < 3200.0);
    assert!(
        ((wpw / wph) - (wvw / wvh)).abs() < 0.002,
        "wide aspect mismatch: {wpw}/{wph} vs {wvw}/{wvh}"
    );

    // Small schematic below 640x320 preserves 1:1 viewBox aspect ratio.
    let small = base_board(two_layer_stack());
    let small_svg = render_schematic_svg(&small);
    let (svw, svh, spw, sph) = parse_schematic_dims(&small_svg);
    assert!(svw < 640.0 && svh < 320.0);
    assert!((spw - svw).abs() < 1.0 && (sph - svh).abs() < 1.0);
    assert!(((spw / sph) - (svw / svh)).abs() < 0.003);
}

#[test]
fn schematic_dense_sheet_vertical_buses_clear_pin_and_power_labels() {
    let mut ir = base_board(two_layer_stack());
    ir.footprints
        .insert("R0603".into(), two_pad_fp("R0603", PadKind::Smd, true));
    let mut long_fp = two_pad_fp("R_LONG", PadKind::Smd, true);
    long_fp.pads[1].name = "PIN_LONG_12".into();
    ir.footprints.insert("R_LONG".into(), long_fp);
    ir.nets.insert(
        "+3V3_DIGITAL_AUX".into(),
        NetDef {
            name: "+3V3_DIGITAL_AUX".into(),
            power_driven: true,
            voltage_v: Some(3.3),
            max_current_ma: Some(2500.0),
            ..Default::default()
        },
    );
    ir.nets.insert(
        "VCC_CORE_REG".into(),
        NetDef {
            name: "VCC_CORE_REG".into(),
            power_driven: true,
            voltage_v: Some(1.8),
            max_current_ma: Some(1200.0),
            ..Default::default()
        },
    );

    // 14 components (4 cols x 4 rows): single-channel, multi-channel, GlobalFlag (4 pins), power/ground, long pin name.
    let specs: [(&str, &str, &str, &str, &str); 14] = [
        (
            "R1",
            "R0603",
            "LOC_CH0_LONG_BUS_NAME",
            "2",
            "LOC_CH1_LONG_BUS_A",
        ),
        (
            "R2",
            "R0603",
            "LOC_CH1_LONG_BUS_B",
            "2",
            "LOC_CH2_LONG_BUS_C",
        ),
        (
            "R3",
            "R0603",
            "LOC_CH2_LONG_BUS_D",
            "2",
            "LOC_CH3_LONG_BUS_E",
        ),
        (
            "R4",
            "R0603",
            "LOC_CH3_LONG_BUS_F",
            "2",
            "LOC_CH4_LONG_BUS_G",
        ),
        (
            "R5",
            "R_LONG",
            "+3V3_DIGITAL_AUX",
            "PIN_LONG_12",
            "SPI_CLK_MASTER_BUS",
        ),
        ("R6", "R0603", "GND_ANALOG_REF", "2", "SPI_CLK_MASTER_BUS"),
        ("R7", "R0603", "VCC_CORE_REG", "2", "SPI_CLK_MASTER_BUS"),
        ("R8", "R0603", "SPI_CLK_MASTER_BUS", "2", "GND_ANALOG_REF"),
        (
            "R9",
            "R0603",
            "LOC_CH0_LONG_BUS_NAME",
            "2",
            "LOC_CH1_LONG_BUS_A",
        ),
        (
            "R10",
            "R0603",
            "LOC_CH1_LONG_BUS_B",
            "2",
            "LOC_CH2_LONG_BUS_C",
        ),
        (
            "R11",
            "R0603",
            "LOC_CH2_LONG_BUS_D",
            "2",
            "LOC_CH3_LONG_BUS_E",
        ),
        (
            "R12",
            "R0603",
            "LOC_CH3_LONG_BUS_F",
            "2",
            "LOC_CH4_LONG_BUS_G",
        ),
        (
            "R13",
            "R_LONG",
            "LOC_MULTI_CHAN_BUS",
            "PIN_LONG_12",
            "+3V3_DIGITAL_AUX",
        ),
        ("R14", "R0603", "VCC_CORE_REG", "2", "LOC_MULTI_CHAN_BUS"),
    ];
    for (refdes, fp, net1, p2, net2) in specs {
        ir.placements.push(Placement {
            refdes: refdes.into(),
            footprint: fp.into(),
            value: "10k".into(),
            pos: Pt::new(mm(5.0), mm(5.0)),
            pin_nets: BTreeMap::from([("1".into(), net1.into()), (p2.into(), net2.into())]),
            ..Default::default()
        });
    }

    let svg = render_schematic_svg(&ir);
    assert!(
        svg.contains("PIN_LONG_12"),
        "expected long pin number in SVG"
    );

    let svg_attr_f64 = |line: &str, name: &str| -> f64 { svg_attr(line, name).parse().unwrap() };
    let parse_xy = |s: &str| -> (f64, f64) {
        let (a, b) = s.split_once(',').unwrap();
        (a.parse().unwrap(), b.parse().unwrap())
    };
    let rect_bbox = |line: &str, dx: f64, dy: f64| -> (f64, f64, f64, f64) {
        let x = dx + svg_attr_f64(line, "x");
        let y = dy + svg_attr_f64(line, "y");
        (
            x,
            y,
            x + svg_attr_f64(line, "width"),
            y + svg_attr_f64(line, "height"),
        )
    };
    let text_bbox = |line: &str, dx: f64, dy: f64| -> (String, f64, f64, f64, f64) {
        let anc = svg_attr(line, "text-anchor");
        let fs = svg_attr_f64(line, "font-size");
        let x = dx + svg_attr_f64(line, "x");
        let y = dy + svg_attr_f64(line, "y");
        let txt = line.split('>').nth(1).unwrap().split('<').next().unwrap();
        let char_w = if line.contains("font-weight=\"700\"") {
            fs * 0.72
        } else {
            fs * 0.62
        };
        let w = (txt.chars().count() as f64) * char_w;
        let (x0, x1) = match anc {
            "start" => (x, x + w),
            "end" => (x - w, x),
            _ => (x - w * 0.5, x + w * 0.5),
        };
        (txt.to_string(), x0, y - fs, x1, y + 2.0)
    };

    #[derive(Clone, Copy)]
    enum Scope {
        None,
        Comp,
        Wires(f64, f64),
    }

    let mut scope = Scope::None;
    let mut flag_count = 0usize;
    let mut protected: Vec<(String, f64, f64, f64, f64)> = Vec::new();
    let mut v_segs: Vec<(f64, f64, f64)> = Vec::new();
    let mut wire_boxes: Vec<(String, f64, f64, f64, f64)> = Vec::new();

    for line in svg.lines() {
        let t = line.trim();
        if t.starts_with("<g class=\"component\"") {
            scope = Scope::Comp;
        } else if t.contains("id=\"local_wires_0\"") {
            let tr = svg_attr(t, "transform");
            let (gx, gy) = parse_xy(tr.trim_start_matches("translate(").trim_end_matches(')'));
            scope = Scope::Wires(gx, gy);
        } else if t == "</g>" {
            scope = Scope::None;
        } else {
            match scope {
                Scope::Comp if t.starts_with("<rect ") => {
                    let (x0, y0, x1, y1) = rect_bbox(t, 0.0, 0.0);
                    protected.push(("box".into(), x0, y0, x1, y1));
                }
                Scope::Comp if t.starts_with("<polygon ") => {
                    flag_count += 1;
                    let (x0, y0, x1, y1) = svg_attr(t, "points")
                        .split_whitespace()
                        .map(&parse_xy)
                        .fold(
                            (
                                f64::INFINITY,
                                f64::INFINITY,
                                f64::NEG_INFINITY,
                                f64::NEG_INFINITY,
                            ),
                            |(a, b, c, d), (px, py)| (a.min(px), b.min(py), c.max(px), d.max(py)),
                        );
                    protected.push(("flag".into(), x0, y0, x1, y1));
                }
                Scope::Comp if t.starts_with("<text ") => {
                    let (txt, x0, y0, x1, y1) = text_bbox(t, 0.0, 0.0);
                    protected.push((format!("text:{txt}"), x0, y0, x1, y1));
                }
                Scope::Wires(gx, gy) if t.starts_with("<path ") => {
                    let parts: Vec<&str> = svg_attr(t, "d").split_whitespace().collect();
                    let (x0, y0) = parse_xy(&parts[0][1..]);
                    let (x1, y1) = parse_xy(&parts[1][1..]);
                    if (x0 - x1).abs() < 0.01 {
                        v_segs.push((gx + x0, gy + y0.min(y1), gy + y0.max(y1)));
                    }
                }
                Scope::Wires(gx, gy) if t.starts_with("<rect ") => {
                    let (x0, y0, x1, y1) = rect_bbox(t, gx, gy);
                    wire_boxes.push(("wire_rect".into(), x0, y0, x1, y1));
                }
                Scope::Wires(gx, gy) if t.starts_with("<text ") => {
                    let (txt, x0, y0, x1, y1) = text_bbox(t, gx, gy);
                    wire_boxes.push((format!("wire_text:{txt}"), x0, y0, x1, y1));
                }
                _ => {}
            }
        }
    }
    assert!(flag_count > 0, "expected GlobalFlag polygons");
    assert!(!v_segs.is_empty(), "expected vertical bus segments");
    assert!(
        wire_boxes.iter().any(|(k, ..)| k.starts_with("wire_text:")),
        "expected wire label <text> elements"
    );

    for &(vx, vy0, vy1) in &v_segs {
        for (kind, px0, py0, px1, py1) in &protected {
            assert!(
                !(vx >= *px0 && vx <= *px1 && vy1 >= *py0 && vy0 <= *py1),
                "vertical bus at x={vx:.1} ({vy0:.1}..{vy1:.1}) overlaps {kind} ({px0:.1},{py0:.1}..{px1:.1},{py1:.1})"
            );
        }
    }
    for (wkind, lx0, ly0, lx1, ly1) in &wire_boxes {
        for (kind, px0, py0, px1, py1) in &protected {
            assert!(
                !(lx1 > px0 && lx0 < px1 && ly1 > py0 && ly0 < py1),
                "{wkind} ({lx0:.1},{ly0:.1}..{lx1:.1},{ly1:.1}) overlaps {kind} ({px0:.1},{py0:.1}..{px1:.1},{py1:.1})"
            );
        }
    }
}
