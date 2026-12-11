use std::collections::BTreeMap;
use std::fs;
use std::path::PathBuf;
use std::process::Command;

use boardc::ir::{
    AssemblyPreset, BoardIr, BoardSpec, BomColumnSpec, BomField, Constraints, CplColumnSpec,
    CplField, DiffPairRule, FabConfig, FootprintDef, Graphic, ImpedanceRule, Keepout, KeepoutKind,
    LayerDef, LayerKind, Model3d, NetClass, NetDef, PadDef, PadKind, PadShape, PinType, Placement,
    PourSpec, Pt, Side, Stackup, TeardropConfig, Track, Via, ViaSpanSpec, ViaStitchMode,
    ViaStitchSpec, load_board_json, load_spec_file, mm, render_spec_toml, save_spec_file,
};
use boardc::kicad_export::render_kicad_pcb;
use boardc::kicad_io::{
    KicadImportOptions, KicadImportReport, import_kicad_project, parse_kicad_net, parse_kicad_pcb,
};

fn test_dir(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("boardc_kicad_imp_{name}_{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

fn sample_kicad_mod(name: &str, pad_names: &[&str]) -> String {
    let mut s = format!(
        "(footprint \"{name}\"\n  (version 20241229)\n  (layer \"F.Cu\")\n  (fp_rect (start -1.0 -0.5) (end 1.0 0.5) (stroke (width 0.1) (type solid)) (fill no) (layer \"F.Fab\"))\n  (fp_rect (start -1.4 -0.9) (end 1.4 0.9) (stroke (width 0.05) (type solid)) (fill no) (layer \"F.CrtYd\"))\n"
    );
    for (idx, pin) in pad_names.iter().enumerate() {
        let x = -0.6 + idx as f64 * 1.2;
        s.push_str(&format!(
            "  (pad \"{pin}\" smd rect (at {x:.3} 0) (size 0.5 0.6) (layers \"F.Cu\" \"F.Mask\" \"F.Paste\"))\n"
        ));
    }
    s.push_str(")\n");
    s
}

#[test]
fn parse_kicad_net_covers_components_subsheets_multi_unit_fields_and_nets() {
    let src = r#"(export
  (version "E")
  (design
    (source "draco.kicad_sch")
    (sheet
      (number "1")
      (name "/")
      (tstamps "/")
      (title_block (source "draco.kicad_sch"))
    )
    (sheet
      (number "2")
      (name "/Power/")
      (tstamps "/11111111-2222-3333-4444-555555555555/")
      (title_block (source "power.kicad_sch"))
    )
  )
  (components
    (comp
      (ref "U1")
      (value "STM32H7")
      (footprint "draco:ST_VFBGA-169_6x6mm_P0.4mm")
      (datasheet "https://example.com/stm32.pdf")
      (fields
        (field (name "Footprint") "draco:ST_VFBGA-169_6x6mm_P0.4mm")
        (field (name "Datasheet") "https://example.com/stm32.pdf")
        (field (name "Description") "ARM Cortex-M7 MCU")
        (field (name "MPN") "STM32H743")
        (field (name "LCSC") "C123456")
      )
      (property (name "MPN") (value "STM32H743"))
      (property (name "LCSC") (value "C123456"))
      (property (name "Sheetname") (value ""))
      (property (name "Sheetfile") (value "draco.kicad_sch"))
      (property (name "ki_keywords") (value "mcu arm"))
      (sheetpath (names "/") (tstamps "/"))
      (tstamps "aaaaaaaa-bbbb-cccc-dddd-eeeeeeeeeeee")
    )
    (comp
      (ref "R1")
      (value "10k")
      (footprint "draco:R_0402")
      (fields
        (field (name "Footprint") "draco:R_0402")
        (field (name "Datasheet"))
      )
      (property (name "Sheetname") (value "Power"))
      (property (name "Sheetfile") (value "power.kicad_sch"))
      (property (name "dnp"))
      (property (name "exclude_from_bom"))
      (sheetpath (names "/Power/") (tstamps "/11111111-2222-3333-4444-555555555555/"))
      (tstamps "bbbbbbbb-1111-2222-3333-444444444444" "cccccccc-1111-2222-3333-444444444444")
    )
    (comp
      (ref "C1")
      (value "100nF")
      (footprint "Capacitor_SMD:C_0402")
      (sheetpath (names "/") (tstamps "/"))
      (tstamp "5A238DF8")
    )
  )
  (nets
    (net (code "1") (name "+3V3") (class "POWER")
      (node (ref "U1") (pin "A1") (pintype "power_in"))
      (node (ref "R1") (pin "1") (pintype "passive"))
      (node (ref "R1") (pin "1") (pintype "passive"))
    )
    (net (code "2") (name "unconnected-(U1-NC-PadA2)") (class "Default")
      (node (ref "U1") (pin "A2") (pintype "no_connect"))
    )
  )
)"#;

    let netlist = parse_kicad_net(src).expect("parse_kicad_net");
    assert_eq!(netlist.components.len(), 3);

    let u1 = &netlist.components["U1"];
    assert_eq!(u1.value, "STM32H7");
    assert_eq!(u1.footprint, "draco:ST_VFBGA-169_6x6mm_P0.4mm");
    assert_eq!(u1.mpn.as_deref(), Some("STM32H743"));
    assert_eq!(u1.lcsc.as_deref(), Some("C123456"));
    assert!(!u1.dnp);
    assert!(!u1.exclude_from_bom);

    let r1 = &netlist.components["R1"];
    assert!(r1.dnp);
    assert!(r1.exclude_from_bom);

    let c1 = &netlist.components["C1"];
    assert_eq!(c1.value, "100nF");
    assert_eq!(c1.footprint, "Capacitor_SMD:C_0402");

    assert_eq!(netlist.nets.len(), 2);
    assert_eq!(netlist.nets[0].name, "+3V3");
    assert_eq!(netlist.nets[0].class, "POWER");
    assert_eq!(
        netlist.nets[0].nodes,
        vec![("U1".into(), "A1".into()), ("R1".into(), "1".into())]
    );
    assert_eq!(netlist.nets[1].name, "unconnected-(U1-NC-PadA2)");

    // Reject non-export root and duplicate component refs.
    assert!(parse_kicad_net("(kicad_pcb (version 20241229))").is_err());
    let dup = r#"(export (version "E") (components (comp (ref "R1") (value "1k")) (comp (ref "R1") (value "2k"))))"#;
    assert!(parse_kicad_net(dup).is_err());
}

#[test]
fn parse_kicad_net_vd_escapes_and_exclude_flags() {
    let vd_net = r#"(export
  (version D)
  (design
    (sheet (number 1) (name /A/B/C/) (tstamps /s1/s2/s3) (title_block (source deep.kicad_sch)))
  )
  (components
    (comp (ref #PWR01) (value GND) (footprint Power:GND) (sheetpath (names /) (tstamps //)) (tstamps "" "u_pwr1 u_pwr2"))
    (comp (ref " U1 ") (value "10k\\")
      (footprint "ACME_v1.2:R_0402")
      (fields
        (field (name "Dir") "C:\\proj\\")
        (field (name "Note") "line1\nline2\t\"q\"")
        (field (name "MPN") "OLD_MPN")
        (field (name "LCSC") "C11111")
      )
      (property (name "dnp") (value "no"))
      (property (name "exclude_from_bom") (value "false"))
      (property (name "exclude_from_board") (value "0"))
      (property (name "Sheetname") (value "SubSheet"))
      (sheetpath (names "") (tstamps "/s1/s2/s3/"))
      (tstamps "" "u_deep1")
    )
    (comp (ref "X1") (value "EXCL") (footprint "ACME_v1.2:R_0402")
      (property (name "exclude_from_board"))
      (sheetpath (names "/") (tstamps "/"))
      (tstamps "u_excl")
    )
  )
  (nets
    (net (code 1) (name " +5V ") (class "Default, POWER")
      (node (ref #PWR01) (pin 1))
      (node (ref " U1 ") (pin " 1 "))
    )
    (net (code 2) (name "SIG") (class ",,,")
      (node (ref " U1 ") (pin "2"))
    )
    (net (code 3) (name "   ") (class "Default")
      (node (ref " U1 ") (pin "3"))
    )
  )
)"#;
    let parsed = parse_kicad_net(vd_net).expect("parse vD + escapes");
    assert!(parsed.components.contains_key("#PWR01"));
    let u1 = &parsed.components["U1"];
    assert_eq!(u1.value, "10k\\");
    assert_eq!(u1.mpn.as_deref(), Some("OLD_MPN"));
    assert_eq!(u1.lcsc.as_deref(), Some("C11111"));
    assert!(!u1.dnp && !u1.exclude_from_bom && !u1.exclude_from_board);
    assert!(parsed.components["X1"].exclude_from_board);
    assert_eq!(parsed.nets.len(), 2);
    assert_eq!(parsed.nets[0].name, "+5V");
    assert_eq!(parsed.nets[0].class, "POWER");
    assert_eq!(parsed.nets[1].class, "Default");
}

#[test]
fn parse_kicad_net_libparts_maps_pin_electrical_types_and_duplicates() {
    let src = r#"(export
  (version "D")
  (components
    (comp (ref "U1") (value "ALL_TYPES") (footprint "lib:FP")
      (libsource (lib " draco ") (part " ALL_TYPES "))
      (sheetpath (names "/") (tstamps "/")) (tstamps "u1"))
    (comp (ref "U2") (value "LEGACY") (footprint "lib:FP")
      (libsource (lib "legacy") (part "LEGACY_PART"))
      (sheetpath (names "/") (tstamps "/")) (tstamps "u2"))
    (comp (ref "U3") (value "NOLIB") (footprint "lib:FP")
      (libsource (part "LOCAL_PART"))
      (sheetpath (names "/") (tstamps "/")) (tstamps "u3"))
    (comp (ref "U4") (value "AP1117-33") (footprint "lib:FP")
      (libsource (lib "Regulator") (part "AP1117-33"))
      (sheetpath (names "/") (tstamps "/")) (tstamps "u4"))
    (comp (ref "U5") (value "AP1117-50") (footprint "lib:FP")
      (libsource (lib "Regulator") (part "AP1117-50"))
      (sheetpath (names "/") (tstamps "/")) (tstamps "u5"))
  )
  (libparts
    (libpart (lib "draco") (part "ALL_TYPES")
      (pins
        (pin (num "1") (name "IN") (type "input"))
        (pin (num "2") (name "OUT") (type "output"))
        (pin (num "3") (name "IO") (type "bidirectional"))
        (pin (num "4") (name "TRI") (type "tri_state"))
        (pin (num "5") (name "PAS") (type "passive"))
        (pin (num "6") (name "VDD") (type "power_in"))
        (pin (num "7") (name "VOUT") (type "power_out"))
        (pin (num "8") (name "OC") (type "open_collector"))
        (pin (num "9") (name "OD") (type "open_drain"))
        (pin (num "10") (name "OE") (type "open_emitter"))
        (pin (num "11") (name "OS") (type "open_source"))
        (pin (num "12") (name "NC") (type "no_connect"))
        (pin (num "13") (name "UNSP") (type "unspecified"))
        (pin (num "14") (name "FREE") (type "free"))
      ))
    (libpart (lib "legacy") (part "LEGACY_PART")
      (pins
        (pin (num "1") (name "IN") (type "INPUT"))
        (pin (num "2") (name "BD") (type "BiDi"))
        (pin (num "3") (name "TS") (type "3state"))
        (pin (num "4") (name "TS2") (type "TRISTATE"))
        (pin (num "5") (name "OC") (type "openCol"))
        (pin (num "6") (name "OE") (type "openEm"))
        (pin (num "7") (name "OE2") (type "openemitter"))
        (pin (num "8") (name "NC1") (type "NotConnected"))
        (pin (num "9") (name "NC2") (type "not_connected"))
        (pin (num "10") (name "NC3") (type "unconnected"))
        (pin (num "11") (name "NC4") (type "NC"))
        (pin (num "12") (name "UN") (type "unspc"))
        (pin (num "13") (name "S1") (type "passive"))
        (pin (num "13") (name "S1") (type "power_out"))
        (pin (num "14") (name "S2") (type "power_out"))
        (pin (num "14") (name "S2") (type "passive"))
        (pin (num "15") (name "S3") (type "passive"))
        (pin (num "15") (name "S3") (type "power_in"))
        (pin (num "16") (name "S4") (type "passive"))
        (pin (num "16") (name "S4") (type "output"))
        (pin (num "17") (name "S5") (type "output"))
        (pin (num "17") (name "S5") (type "input"))
        (pin (num "18") (name "S6") (type "unspecified"))
        (pin (num "18") (name "S6") (type "power_in"))
      ))
    (libpart (part "LOCAL_PART")
      (pins
        (pin (num "1") (name "A") (type "bidi"))
      ))
    (libpart (lib "Regulator") (part "AP1117-15")
      (aliases
        (alias "AP1117-33")
        (alias "AP1117-50"))
      (pins
        (pin (num "1") (name "GND") (type "power_in"))
        (pin (num "2") (name "VO") (type "power_out"))
      ))
    (libpart (lib "Regulator") (part "AP1117-50")
      (pins
        (pin (num "1") (name "GND") (type "passive"))
        (pin (num "2") (name "VO") (type "output"))
      ))
  )
)"#;

    let nl = parse_kicad_net(src).expect("parse libparts");
    assert_eq!(
        nl.components["U1"].pin_types,
        BTreeMap::from([
            ("1".into(), PinType::In),
            ("2".into(), PinType::Out),
            ("3".into(), PinType::Bidir),
            ("4".into(), PinType::Tri),
            ("5".into(), PinType::Passive),
            ("6".into(), PinType::PowerIn),
            ("7".into(), PinType::PowerOut),
            ("8".into(), PinType::OpenCollector),
            ("9".into(), PinType::OpenCollector),
            ("10".into(), PinType::OpenEmitter),
            ("11".into(), PinType::OpenEmitter),
            ("12".into(), PinType::Nc),
            ("14".into(), PinType::Free),
        ])
    );
    assert_eq!(
        nl.components["U2"].pin_types,
        BTreeMap::from([
            ("1".into(), PinType::In),
            ("2".into(), PinType::Bidir),
            ("3".into(), PinType::Tri),
            ("4".into(), PinType::Tri),
            ("5".into(), PinType::OpenCollector),
            ("6".into(), PinType::OpenEmitter),
            ("7".into(), PinType::OpenEmitter),
            ("8".into(), PinType::Nc),
            ("9".into(), PinType::Nc),
            ("10".into(), PinType::Nc),
            ("11".into(), PinType::Nc),
            ("13".into(), PinType::PowerOut),
            ("14".into(), PinType::PowerOut),
            ("15".into(), PinType::PowerIn),
            ("16".into(), PinType::Out),
            ("17".into(), PinType::Out),
            ("18".into(), PinType::PowerIn),
        ])
    );
    assert_eq!(
        nl.components["U3"].pin_types,
        BTreeMap::from([("1".into(), PinType::Bidir)])
    );
    assert_eq!(
        nl.components["U4"].pin_types,
        BTreeMap::from([
            ("1".into(), PinType::PowerIn),
            ("2".into(), PinType::PowerOut)
        ])
    );
    assert_eq!(
        nl.components["U5"].pin_types,
        BTreeMap::from([("1".into(), PinType::Passive), ("2".into(), PinType::Out)])
    );
}

#[test]
fn parse_kicad_net_node_pintype_overrides_libparts_and_works_without_libparts() {
    let with_libparts = r#"(export (version "E")
  (components
    (comp (ref "U1") (value "MCU") (footprint "lib:FP") (libsource (lib "mcu") (part "MCU_A")))
  )
  (libparts
    (libpart (lib "mcu") (part "MCU_A")
      (pins
        (pin (num "1") (name "PA0") (type "input"))
        (pin (num "2") (name "PA1") (type "power_in"))
        (pin (num "3") (name "PA2") (type "bidirectional"))
      ))
  )
  (nets
    (net (code "1") (name "TX")
      (node (ref "U1") (pin "1") (pintype "output")))
    (net (code "2") (name "ALT")
      (node (ref "U1") (pin "2") (pintype "unspecified")))
    (net (code "3") (name "KEEP")
      (node (ref "U1") (pin "3")))
  )
)"#;
    let nl1 = parse_kicad_net(with_libparts).expect("parse node pintype overrides");
    assert_eq!(
        nl1.components["U1"].pin_types,
        BTreeMap::from([("1".into(), PinType::Out), ("3".into(), PinType::Bidir)])
    );

    let minimal_e = r#"(export (version "E")
  (components
    (comp (ref "U1") (value "BUF") (footprint "lib:FP"))
  )
  (nets
    (net (code "1") (name "N1")
      (node (ref "U1") (pin "1") (pintype "open_source"))
      (node (ref "U1") (pin "2") (pintype "free"))
      (node (ref "U1") (pin "3") (pintype "unspc")))
  )
)"#;
    let nl2 = parse_kicad_net(minimal_e).expect("parse minimal vE without libparts");
    assert_eq!(
        nl2.components["U1"].pin_types,
        BTreeMap::from([
            ("1".into(), PinType::OpenEmitter),
            ("2".into(), PinType::Free),
        ])
    );
}

#[test]
fn import_kicad_project_directory_ingests_pcb_pro_net_and_pretty_hermetically() {
    let dir = test_dir("proj_dir");
    let proj_dir = dir.join("my_board");
    let lib_dir = proj_dir.join("custom.pretty");
    let ext_root = dir.join("ext_libs");
    let cap_dir = ext_root.join("Capacitor_SMD.pretty");
    fs::create_dir_all(&lib_dir).unwrap();
    fs::create_dir_all(&cap_dir).unwrap();

    fs::write(
        lib_dir.join("R_0402.kicad_mod"),
        sample_kicad_mod("R_0402", &["1", "2"]),
    )
    .unwrap();
    fs::write(
        cap_dir.join("C_0402.kicad_mod"),
        sample_kicad_mod("C_0402", &["1", "2"]),
    )
    .unwrap();

    fs::write(
        proj_dir.join("my_board.kicad_pcb"),
        r#"(kicad_pcb (version 20241229)
  (layers (0 "F.Cu" signal) (2 "B.Cu" signal))
  (gr_rect (start 0 0) (end 30 20) (stroke (width 0.1)) (layer "Edge.Cuts"))
  (footprint "custom:R_0402" (layer "F.Cu") (at 10 10)
    (property "Reference" "R1")
    (property "Value" "")
    (pad "1" smd rect (at -0.6 0) (size 0.5 0.6) (layers "F.Cu" "F.Mask" "F.Paste") (net 1 "VCC"))
    (pad "2" smd rect (at 0.6 0) (size 0.5 0.6) (layers "F.Cu" "F.Mask" "F.Paste") (net 2 "GND"))
  )
)"#,
    )
    .unwrap();
    fs::write(
        proj_dir.join("my_board.kicad_pro"),
        r#"{"board":{"design_settings":{"rules":{"min_clearance":0.18}}}}"#,
    )
    .unwrap();
    fs::write(
        proj_dir.join("my_board.net"),
        r#"(export (version "E")
  (components
    (comp (ref "R1") (value "10k") (footprint "custom:R_0402")
      (property (name "MPN") (value "RC0402FR-0710KL"))
      (property (name "LCSC") (value "C25744"))
      (property (name "dnp"))
    )
    (comp (ref "C1") (value "100nF") (footprint "Capacitor_SMD:C_0402")
      (property (name "LCSC") (value "C1525"))
    )
    (comp (ref "H1") (value "DOC_ONLY") (footprint "custom:R_0402")
      (property (name "exclude_from_board"))
    )
  )
  (nets
    (net (code "1") (name "VCC") (class "POWER")
      (node (ref "R1") (pin "1") (pinfunction "A") (pintype "passive"))
      (node (ref "C1") (pin "1") (pintype "passive"))
    )
    (net (code "2") (name "GND") (class "Default")
      (node (ref "R1") (pin "2") (pinfunction "B") (pintype "passive"))
      (node (ref "C1") (pin "2") (pintype "passive"))
    )
  )
)"#,
    )
    .unwrap();

    let (spec, report) = import_kicad_project(
        &proj_dir,
        &KicadImportOptions {
            footprint_libs: vec![ext_root.clone()],
            ..Default::default()
        },
    )
    .expect("import_kicad_project directory");

    assert_eq!(report.board_name, "my_board");
    assert!(report.pcb.is_some());
    assert!(report.pro.is_some());
    assert!(report.net.is_some());
    assert_eq!(report.placements, 2);
    assert_eq!(report.unplaced, 1);
    assert_eq!(report.footprints, 2);

    // Save to standalone board.toml, DELETE the entire KiCad project, then compile hermetically.
    let out_toml = dir.join("standalone.toml");
    save_spec_file(&spec, &out_toml).unwrap();
    fs::remove_dir_all(&proj_dir).unwrap();
    fs::remove_dir_all(&ext_root).unwrap();

    let reloaded = load_spec_file(&out_toml).expect("reload standalone board.toml");
    let ir = BoardIr::from_spec(&reloaded).expect("lower standalone board.toml");
    assert_eq!(ir.rules.clearance_nm, mm(0.18));
    assert_eq!(ir.placements.len(), 2);
    assert!(ir.placements.iter().all(|p| p.refdes != "H1"));

    let r1 = ir.placements.iter().find(|p| p.refdes == "R1").unwrap();
    assert!(!r1.unplaced);
    assert_eq!(r1.pos, Pt::new(mm(10.0), mm(-10.0)));
    assert_eq!(r1.value, "10k");
    assert_eq!(r1.mpn.as_deref(), Some("RC0402FR-0710KL"));
    assert_eq!(r1.lcsc.as_deref(), Some("C25744"));
    assert!(r1.dnp);
    assert_eq!(r1.pin_types.get("1"), Some(&PinType::Passive));
    assert_eq!(r1.pin_labels.get("1").map(String::as_str), Some("A"));

    let c1 = ir.placements.iter().find(|p| p.refdes == "C1").unwrap();
    assert!(c1.unplaced);
    assert_eq!(c1.value, "100nF");
    assert_eq!(c1.lcsc.as_deref(), Some("C1525"));
    assert_eq!(c1.pin_nets.get("1").map(String::as_str), Some("VCC"));
    assert_eq!(ir.nets["VCC"].class, "POWER");

    // Round-trip through KiCad PCB export too.
    let rendered = render_kicad_pcb(&ir);
    let rt = parse_kicad_pcb(&rendered, None).unwrap();
    assert_eq!(rt.placements.len(), 2);

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn import_kicad_project_netlist_only_pro_libs_size_and_cli_pipeline() {
    let dir = test_dir("net_only");
    let dotted = dir.join("ACME_v1.2");
    let cap_root = dir.join("kicad_root/Capacitor_SMD.pretty");
    let single_mod = dir.join("Standalone_FP.kicad_mod");
    fs::create_dir_all(&dotted).unwrap();
    fs::create_dir_all(&cap_root).unwrap();
    fs::write(
        dotted.join("R_0402.KICAD_MOD"),
        sample_kicad_mod("R_0402", &["1", "2"]),
    )
    .unwrap();
    fs::write(
        cap_root.join("C_0402.kicad_mod"),
        sample_kicad_mod("C_0402", &["1", "2"]),
    )
    .unwrap();
    fs::write(&single_mod, sample_kicad_mod("Standalone_FP", &["1"])).unwrap();

    let pro_path = dir.join("fresh.kicad_pro");
    fs::write(
        &pro_path,
        r#"{
  "board": {"design_settings": {"rules": {"min_track_width": 0.2, "min_clearance": 0.16}}},
  "net_settings": {
    "classes": [{"name": "PWR", "track_width": 0.4, "clearance": 0.2, "via_diameter": 0.6, "via_drill": 0.3}],
    "netclass_assignments": {"VCC": "PWR"}
  }
}"#,
    )
    .unwrap();
    let net_path = dir.join("fresh.net");
    fs::write(
        &net_path,
        r#"(export (version "E")
  (components
    (comp (ref "R1") (value "10k") (footprint "ACME_v1.2:R_0402"))
    (comp (ref "C1") (value "100nF") (footprint "Capacitor_SMD:C_0402"))
    (comp (ref "J1") (value "TP") (footprint "Standalone_FP"))
  )
  (nets
    (net (code "1") (name "VCC") (node (ref "R1") (pin "1")) (node (ref "C1") (pin "1")) (node (ref "J1") (pin "1")))
    (net (code "2") (name "GND") (node (ref "R1") (pin "2")) (node (ref "C1") (pin "2")))
  )
)"#,
    )
    .unwrap();

    let out_toml = dir.join("out/fresh.toml");
    let imp_out = Command::new(env!("CARGO_BIN_EXE_boardc"))
        .args([
            "import-kicad",
            net_path.to_str().unwrap(),
            "--footprint-lib",
            dotted.to_str().unwrap(),
            "--footprint-lib",
            dir.join("kicad_root").to_str().unwrap(),
            "--size-mm",
            "45x30",
            "-o",
            out_toml.to_str().unwrap(),
            "--json",
        ])
        .output()
        .expect("run import-kicad");
    assert!(
        imp_out.status.success(),
        "stderr: {}",
        String::from_utf8_lossy(&imp_out.stderr)
    );
    let rep: KicadImportReport = serde_json::from_slice(&imp_out.stdout).unwrap();
    assert_eq!(rep.board_name, "fresh");
    assert!(rep.pcb.is_none());
    assert_eq!(rep.pro.as_deref(), Some(pro_path.as_path()));
    assert_eq!(rep.placements, 3);
    assert_eq!(rep.unplaced, 3);

    let spec = load_spec_file(&out_toml).unwrap();
    assert_eq!(spec.size_nm, Some([mm(45.0), mm(30.0)]));
    let ir = BoardIr::from_spec(&spec).unwrap();
    assert_eq!(ir.rules.track_width_nm, mm(0.2));
    assert_eq!(ir.nets["VCC"].class, "PWR");
    assert!(ir.net_classes.contains_key("PWR"));

    // End-to-end: the imported netlist-only board.toml compiles directly with `boardc build`.
    let build_dir = dir.join("build_out");
    let build = Command::new(env!("CARGO_BIN_EXE_boardc"))
        .args([
            "build",
            out_toml.to_str().unwrap(),
            "--out-dir",
            build_dir.to_str().unwrap(),
            "--no-cache",
        ])
        .output()
        .expect("run boardc build on imported board.toml");
    assert!(
        build.status.success(),
        "build failed: {}",
        String::from_utf8_lossy(&build.stderr)
    );

    // Also verify default auto-sized import (no --size-mm) via .kicad_pro entry point.
    let (auto_spec, _) = import_kicad_project(
        &pro_path,
        &KicadImportOptions {
            footprint_libs: vec![dotted, dir.join("kicad_root")],
            ..Default::default()
        },
    )
    .unwrap();
    let [w, h] = auto_spec.size_nm.expect("auto size_nm");
    assert!(w >= mm(30.0) && h >= mm(30.0));

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn import_kicad_library_isolation_security_and_cli_boundary_errors() {
    let dir = test_dir("isolation_err");
    let lib_a = dir.join("LibA.pretty");
    let lib_b = dir.join("LibB.pretty");
    fs::create_dir_all(&lib_a).unwrap();
    fs::create_dir_all(&lib_b).unwrap();
    fs::write(
        lib_b.join("R_0402.kicad_mod"),
        sample_kicad_mod("R_0402", &["1", "2"]),
    )
    .unwrap();
    fs::write(dir.join("not_a_mod.txt"), "hello").unwrap();

    // LibA.pretty exists without R_0402 -> must NOT steal LibB.pretty/R_0402.
    let cross_net = dir.join("cross.net");
    fs::write(
        &cross_net,
        r#"(export (version "E") (components (comp (ref "R1") (value "1k") (footprint "LibA:R_0402"))))"#,
    )
    .unwrap();
    assert!(
        import_kicad_project(
            &cross_net,
            &KicadImportOptions {
                footprint_libs: vec![lib_a.clone(), lib_b.clone()],
                ..Default::default()
            }
        )
        .is_err()
    );

    // Path traversal & invalid footprint segments rejected.
    for bad_fp in [
        "../evil",
        "LibB:../R_0402",
        "LibB:a/b",
        "LibB:a\\b",
        "LibB:a:b",
    ] {
        let p = dir.join("bad_seg.net");
        fs::write(
            &p,
            format!(
                r#"(export (version "E") (components (comp (ref "R1") (value "1k") (footprint "{bad_fp}"))))"#
            ),
        )
        .unwrap();
        assert!(
            import_kicad_project(
                &p,
                &KicadImportOptions {
                    footprint_libs: vec![lib_a.clone(), lib_b.clone()],
                    ..Default::default()
                }
            )
            .is_err(),
            "expected error for footprint '{bad_fp}'"
        );
    }

    // Non-.kicad_mod file or missing library rejected.
    let ok_net = dir.join("ok.net");
    fs::write(
        &ok_net,
        r#"(export (version "E") (components (comp (ref "R1") (value "1k") (footprint "LibB:R_0402"))))"#,
    )
    .unwrap();
    assert!(
        import_kicad_project(
            &ok_net,
            &KicadImportOptions {
                footprint_libs: vec![dir.join("not_a_mod.txt")],
                ..Default::default()
            }
        )
        .is_err()
    );
    assert!(
        import_kicad_project(
            &ok_net,
            &KicadImportOptions {
                footprint_libs: vec![dir.join("does_not_exist.pretty")],
                ..Default::default()
            }
        )
        .is_err()
    );

    // Multiple .kicad_pcb files in one directory rejected unless disambiguated.
    let multi_dir = dir.join("multi");
    fs::create_dir_all(&multi_dir).unwrap();
    let min_pcb = r#"(kicad_pcb (version 20241229) (layers (0 "F.Cu" signal) (2 "B.Cu" signal)) (gr_rect (start 0 0) (end 10 10) (stroke (width 0.1)) (layer "Edge.Cuts")))"#;
    fs::write(multi_dir.join("a.kicad_pcb"), min_pcb).unwrap();
    fs::write(multi_dir.join("b.kicad_pcb"), min_pcb).unwrap();
    assert!(import_kicad_project(&multi_dir, &Default::default()).is_err());
    // --size-mm rejected when importing a .kicad_pcb.
    assert!(
        import_kicad_project(
            &multi_dir.join("a.kicad_pcb"),
            &KicadImportOptions {
                board_size_nm: Some([mm(20.0), mm(20.0)]),
                ..Default::default()
            }
        )
        .is_err()
    );

    // Non-import CLI subcommands reject KiCad files directly and point users to import-kicad.
    for cmd in ["drc", "build", "export-kicad"] {
        let pcb_str = multi_dir.join("a.kicad_pcb").to_string_lossy().into_owned();
        let out_dummy = dir.join("dummy.kicad_pcb").to_string_lossy().into_owned();
        let mut args: Vec<&str> = vec![cmd, &pcb_str];
        if cmd == "export-kicad" {
            args.push("-o");
            args.push(&out_dummy);
        }
        let out = Command::new(env!("CARGO_BIN_EXE_boardc"))
            .args(&args)
            .output()
            .expect("run cli");
        assert!(!out.status.success(), "{cmd} must reject .kicad_pcb");
        let stderr = String::from_utf8_lossy(&out.stderr);
        assert!(
            stderr.contains("import-kicad"),
            "expected import-kicad hint for {cmd}, got: {stderr}"
        );
    }

    // Direct BoardIr JSON with an empty placement footprint is still rejected.
    let bad_ir = dir.join("bad_ir.json");
    fs::write(
        &bad_ir,
        r#"{
  "name": "bad",
  "outline": [{"x": 0, "y": 0}, {"x": 10000000, "y": 0}, {"x": 10000000, "y": 10000000}, {"x": 0, "y": 10000000}],
  "layers": [{"name": "F.Cu", "kind": "signal", "side": "top"}],
  "footprints": {},
  "filled_pours": [],
  "placements": [{"refdes": "U1", "pos": {"x": 5000000, "y": 5000000}}]
}"#,
    )
    .unwrap();
    assert!(load_board_json(&bad_ir).is_err());

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn board_spec_toml_roundtrip_all_rich_ir_fields() {
    let mut fp_pads = vec![
        PadDef {
            name: "1".into(),
            kind: PadKind::Smd,
            shape: PadShape::RoundRect {
                width: mm(0.8),
                height: mm(0.5),
                corner_radius: mm(0.1),
            },
            pos: Pt::new(mm(-1.0), 0),
            rot_deg: 15.0,
            drill_nm: None,
            drill_size_nm: None,
            layers: vec!["F.Cu".into(), "F.Mask".into(), "F.Paste".into()],
            mask_margin_nm: Some(50_000),
            paste_margin_nm: Some(-20_000),
        },
        PadDef {
            name: "2".into(),
            kind: PadKind::Tht,
            shape: PadShape::Oval {
                width: mm(2.0),
                height: mm(1.2),
            },
            pos: Pt::new(mm(1.0), 0),
            rot_deg: 0.0,
            drill_nm: None,
            drill_size_nm: Some([mm(1.2), mm(0.6)]),
            layers: vec!["*.Cu".into(), "*.Mask".into()],
            mask_margin_nm: None,
            paste_margin_nm: None,
        },
        PadDef {
            name: "3".into(),
            kind: PadKind::Smd,
            shape: PadShape::Poly {
                verts: vec![
                    Pt::new(-200_000, -200_000),
                    Pt::new(200_000, -200_000),
                    Pt::new(0, 300_000),
                ],
            },
            pos: Pt::new(0, mm(1.0)),
            rot_deg: 0.0,
            drill_nm: None,
            drill_size_nm: None,
            layers: vec!["F.Cu".into(), "F.Mask".into()],
            mask_margin_nm: None,
            paste_margin_nm: None,
        },
    ];
    let fp = FootprintDef {
        name: "Vendor:USB_C".into(),
        pads: std::mem::take(&mut fp_pads),
        courtyard: vec![
            Pt::new(mm(-2.5), mm(-1.5)),
            Pt::new(mm(2.5), mm(-1.5)),
            Pt::new(mm(2.5), mm(2.0)),
            Pt::new(mm(-2.5), mm(2.0)),
        ],
        graphics: vec![
            Graphic::Line {
                layer: "F.SilkS".into(),
                a: Pt::new(mm(-2.0), mm(-1.0)),
                b: Pt::new(mm(2.0), mm(-1.0)),
                width: 150_000,
            },
            Graphic::Text {
                layer: "F.SilkS".into(),
                text: "PIN1".into(),
                pos: Pt::new(0, mm(-1.2)),
                height_nm: 600_000,
                stroke_nm: 120_000,
                rot_deg: 90.0,
            },
        ],
        keepouts: vec![Keepout {
            kind: KeepoutKind::Custom {
                tracks: false,
                vias: true,
                copper: true,
                placement: false,
            },
            layers: vec!["F.Cu".into()],
            poly: vec![
                Pt::new(-500_000, -500_000),
                Pt::new(500_000, -500_000),
                Pt::new(500_000, 500_000),
            ],
            max_height_nm: None,
        }],
        models: vec![Model3d {
            path: "usb_c.step".into(),
            offset_mm: [0.0, 0.0, 0.5],
            scale: [1.0, 1.0, 1.0],
            rotate_deg: [0.0, 0.0, 90.0],
        }],
        height_nm: Some(mm(3.2)),
        cpl_offset_nm: None,
        via_at_smd: None,
        pin_types: BTreeMap::from([
            ("1".into(), PinType::PowerIn),
            ("2".into(), PinType::Passive),
        ]),
        pin_labels: BTreeMap::new(),
    };

    let mut ir = BoardIr {
        name: "rich_rt".into(),
        title: Some("Rich Roundtrip".into()),
        revision: Some("B2".into()),
        outline: vec![
            Pt::new(0, 0),
            Pt::new(mm(40.0), 0),
            Pt::new(mm(40.0), mm(30.0)),
            Pt::new(0, mm(30.0)),
        ],
        cutouts: vec![vec![
            Pt::new(mm(30.0), mm(20.0)),
            Pt::new(mm(35.0), mm(20.0)),
            Pt::new(mm(35.0), mm(25.0)),
            Pt::new(mm(30.0), mm(25.0)),
        ]],
        layers: vec![
            LayerDef {
                name: "F.Cu".into(),
                kind: LayerKind::Signal,
                side: Some(Side::Top),
                thickness_nm: Some(35_000),
            },
            LayerDef {
                name: "In1.Cu".into(),
                kind: LayerKind::Plane,
                side: None,
                thickness_nm: Some(17_500),
            },
            LayerDef {
                name: "In2.Cu".into(),
                kind: LayerKind::Signal,
                side: None,
                thickness_nm: Some(17_500),
            },
            LayerDef {
                name: "B.Cu".into(),
                kind: LayerKind::Signal,
                side: Some(Side::Bottom),
                thickness_nm: Some(35_000),
            },
        ],
        footprints: BTreeMap::from([("Vendor:USB_C".into(), fp)]),
        placements: vec![
            Placement {
                refdes: "J1".into(),
                footprint: "Vendor:USB_C".into(),
                value: "USB-C".into(),
                pos: Pt::new(mm(10.0), mm(15.0)),
                unplaced: false,
                rot_deg: 90.0,
                side: Side::Top,
                locked: true,
                allow_edge_overhang: true,
                pin_nets: BTreeMap::from([
                    ("1".into(), "VBUS".into()),
                    ("2".into(), "GND".into()),
                    ("3".into(), "DP".into()),
                ]),
                pin_types: BTreeMap::from([("3".into(), PinType::Bidir)]),
                pin_labels: BTreeMap::from([("3".into(), "D+".into())]),
                mpn: Some("USB4105".into()),
                lcsc: Some("C2765186".into()),
                dnp: false,
                cpl_rotation_offset_deg: 180.0,
                height_nm: Some(mm(3.4)),
                ..Default::default()
            },
            Placement {
                refdes: "J2".into(),
                footprint: "Vendor:USB_C".into(),
                value: "USB-C".into(),
                pos: Pt::new(0, 0),
                unplaced: true,
                side: Side::Bottom,
                pin_nets: BTreeMap::from([("1".into(), "VBUS".into()), ("2".into(), "GND".into())]),
                dnp: true,
                ..Default::default()
            },
        ],
        keepouts: vec![Keepout {
            kind: KeepoutKind::Height,
            layers: vec!["F.Cu".into()],
            poly: vec![
                Pt::new(mm(20.0), mm(5.0)),
                Pt::new(mm(25.0), mm(5.0)),
                Pt::new(mm(25.0), mm(10.0)),
            ],
            max_height_nm: Some(mm(2.0)),
        }],
        pours: vec![PourSpec {
            name: "GND_IN1".into(),
            net: "GND".into(),
            layer: "In1.Cu".into(),
            outline: vec![
                Pt::new(0, 0),
                Pt::new(mm(40.0), 0),
                Pt::new(mm(40.0), mm(30.0)),
                Pt::new(0, mm(30.0)),
            ],
            ..Default::default()
        }],
        filled_pours: Vec::new(),
        tracks: vec![Track {
            net: "VBUS".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(10.0), mm(14.0)),
            b: Pt::new(mm(15.0), mm(14.0)),
            width: 300_000,
            locked: true,
        }],
        vias: vec![Via {
            net: "GND".into(),
            pos: Pt::new(mm(12.0), mm(15.0)),
            diameter: 450_000,
            drill: 200_000,
            layers: ("F.Cu".into(), "In1.Cu".into()),
            locked: true,
            tented: false,
        }],
        via_stitching: vec![ViaStitchSpec {
            net: "GND".into(),
            mode: ViaStitchMode::Perimeter,
            pitch_nm: mm(3.0),
            ..Default::default()
        }],
        teardrops: TeardropConfig {
            enabled: true,
            ..Default::default()
        },
        filled_teardrops: Vec::new(),
        net_classes: BTreeMap::from([(
            "PWR".into(),
            NetClass {
                name: "PWR".into(),
                track_width_nm: 350_000,
                clearance_nm: 200_000,
                via_dia_nm: 500_000,
                via_drill_nm: 250_000,
                diff_pair_width_nm: None,
                diff_pair_gap_nm: None,
                via_layers: Some(("F.Cu".into(), "In1.Cu".into())),
                max_current_ma: Some(1500.0),
                max_temp_rise_c: Some(10.0),
                voltage_v: Some(5.0),
                min_voltage_v: None,
            },
        )]),
        nets: BTreeMap::from([
            (
                "VBUS".into(),
                NetDef {
                    name: "VBUS".into(),
                    class: "PWR".into(),
                    pins: vec![("J1".into(), "1".into()), ("J2".into(), "1".into())],
                    power_driven: true,
                    ..Default::default()
                },
            ),
            (
                "GND".into(),
                NetDef {
                    name: "GND".into(),
                    class: "Default".into(),
                    pins: vec![("J1".into(), "2".into()), ("J2".into(), "2".into())],
                    ..Default::default()
                },
            ),
            (
                "DP".into(),
                NetDef {
                    name: "DP".into(),
                    class: "Default".into(),
                    pins: vec![("J1".into(), "3".into())],
                    ..Default::default()
                },
            ),
            (
                "SHIELD_ONLY".into(),
                NetDef {
                    name: "SHIELD_ONLY".into(),
                    class: "Default".into(),
                    pins: vec![],
                    ..Default::default()
                },
            ),
        ]),
        rules: boardc::ir::DesignRules {
            via_spans: vec![ViaSpanSpec {
                name: "uVia12".into(),
                layers: ("F.Cu".into(), "In1.Cu".into()),
                via_dia_nm: Some(300_000),
                via_drill_nm: Some(100_000),
                microvia: true,
            }],
            ..Default::default()
        },
        constraints: Constraints {
            impedance: vec![ImpedanceRule {
                name: "SE50".into(),
                nets: vec!["DP".into()],
                net_class: None,
                target_ohm: 50.0,
                tolerance_pct: 10.0,
                layers: vec!["F.Cu".into()],
                ref_layers: vec!["In1.Cu".into()],
                check_ref_plane: true,
            }],
            diff_pairs: vec![DiffPairRule {
                name: "USB".into(),
                pos_net: "DP".into(),
                neg_net: "DN".into(),
                target_zdiff_ohm: Some(90.0),
                ..Default::default()
            }],
            ..Default::default()
        },
        graphics: vec![Graphic::Rect {
            layer: "F.SilkS".into(),
            min: Pt::new(mm(1.0), mm(1.0)),
            max: Pt::new(mm(39.0), mm(29.0)),
            width: 150_000,
            fill: false,
        }],
        stackup: Stackup {
            thickness_nm: mm(1.6),
            finish: Some("ENIG".into()),
            pofv: false,
            dielectric_nm: vec![mm(0.2), mm(1.0), mm(0.2)],
            dielectric_er: vec![4.2, 4.5, 4.2],
            dielectric_loss_tangent: vec![0.02],
        },
        fab: FabConfig {
            bom_preset: AssemblyPreset::Pcbway,
            cpl_preset: AssemblyPreset::Macrofab,
            bom_columns: vec![BomColumnSpec {
                header: "Ref".into(),
                field: BomField::Designator,
            }],
            cpl_columns: vec![CplColumnSpec {
                header: "Ref".into(),
                field: CplField::Designator,
            }],
            bom_include_dnp: true,
            cpl_include_dnp: true,
            ..Default::default()
        },
    };
    // Ensure net pins match placement order before equality check.
    ir.nets.get_mut("VBUS").unwrap().pins =
        vec![("J1".into(), "1".into()), ("J2".into(), "1".into())];

    let spec = BoardSpec::from_ir(ir.clone());
    // Default-metadata GND/DP nets are omitted from [nets] and rebuilt from placements.
    assert!(!spec.nets.contains_key("GND"));
    assert!(spec.nets.contains_key("VBUS"));
    assert!(spec.nets.contains_key("SHIELD_ONLY"));

    let toml_text = render_spec_toml(&spec).expect("serialize rich BoardSpec to TOML");
    let parsed_spec: BoardSpec = toml::from_str(&toml_text).expect("parse emitted TOML");
    let rt = BoardIr::from_spec(&parsed_spec).expect("lower round-tripped TOML spec");
    assert_eq!(rt, ir);
}

#[test]
fn roast_regressions_removed_fields_virtual_syms_isolation_pro_and_drills() {
    let dir = test_dir("roast_4135695");

    // 1. Removed BoardSpec fields (netlist, footprint_libs) are rejected in TOML and JSON (no silent data loss).
    let legacy_toml = r#"
name = "legacy"
size_nm = [20000000, 20000000]
netlist = "design.net"
"#;
    assert!(toml::from_str::<BoardSpec>(legacy_toml).is_err());
    let legacy_libs_toml = r#"
name = "legacy"
size_nm = [20000000, 20000000]
footprint_libs = ["custom.pretty"]
"#;
    assert!(toml::from_str::<BoardSpec>(legacy_libs_toml).is_err());
    let legacy_json = r#"{"name":"legacy","size_nm":[20000000,20000000],"netlist":"design.net"}"#;
    assert!(serde_json::from_str::<BoardSpec>(legacy_json).is_err());

    // 2. KiCad #PWR* / #FLG* virtual symbols are skipped (and #FLG power_out sets power_driven = true).
    let pwr_dir = dir.join("pwr_proj");
    let pwr_lib = pwr_dir.join("custom.pretty");
    fs::create_dir_all(&pwr_lib).unwrap();
    fs::write(
        pwr_lib.join("R_0402.kicad_mod"),
        sample_kicad_mod("R_0402", &["1", "2"]),
    )
    .unwrap();
    fs::write(
        pwr_dir.join("pwr.net"),
        r#"(export (version "D")
  (components
    (comp (ref #PWR01) (value GND) (footprint ""))
    (comp (ref #FLG01) (value PWR_FLAG) (footprint "Power:MissingFlag"))
    (comp (ref "R1") (value "10k") (footprint "custom:R_0402"))
  )
  (nets
    (net (code 1) (name "VCC")
      (node (ref #FLG01) (pin "1") (pintype "power_out"))
      (node (ref "R1") (pin "1") (pintype "power_in")))
    (net (code 2) (name "GND")
      (node (ref #PWR01) (pin "1") (pintype "power_in"))
      (node (ref "R1") (pin "2") (pintype "passive")))
  )
)"#,
    )
    .unwrap();
    let (pwr_spec, pwr_rep) = import_kicad_project(&pwr_dir, &Default::default())
        .expect("#PWR/#FLG virtual symbols must not fail import");
    assert_eq!(pwr_rep.placements, 1);
    let pwr_ir = BoardIr::from_spec(&pwr_spec).unwrap();
    assert!(pwr_ir.nets["VCC"].power_driven);
    assert!(!pwr_ir.nets["GND"].power_driven);

    // 3. Bare footprint in PCB does not let qualified LibB:R_0402 steal wrong lib or bypass traversal check.
    let iso_dir = dir.join("iso_proj");
    let lib_b_empty = iso_dir.join("LibB.pretty");
    let lib_c = iso_dir.join("LibC.pretty");
    fs::create_dir_all(&lib_b_empty).unwrap();
    fs::create_dir_all(&lib_c).unwrap();
    fs::write(
        lib_c.join("R_0402.kicad_mod"),
        sample_kicad_mod("R_0402", &["1", "2", "3"]),
    )
    .unwrap();
    let bare_pcb = iso_dir.join("bare.kicad_pcb");
    fs::write(
        &bare_pcb,
        r#"(kicad_pcb (version 20241229)
  (layers (0 "F.Cu" signal) (2 "B.Cu" signal))
  (gr_rect (start 0 0) (end 20 20) (stroke (width 0.1)) (layer "Edge.Cuts"))
  (footprint "R_0402" (layer "F.Cu") (at 5 5)
    (property "Reference" "R1")
    (pad "1" smd rect (at -0.5 0) (size 0.5 0.5) (layers "F.Cu"))
    (pad "2" smd rect (at 0.5 0) (size 0.5 0.5) (layers "F.Cu")))
)"#,
    )
    .unwrap();
    let steal_net = iso_dir.join("steal.net");
    fs::write(
        &steal_net,
        r#"(export (version "E") (components
  (comp (ref "R1") (value "1k") (footprint "R_0402"))
  (comp (ref "R2") (value "1k") (footprint "LibB:R_0402"))
))"#,
    )
    .unwrap();
    assert!(
        import_kicad_project(
            &bare_pcb,
            &KicadImportOptions {
                net: Some(steal_net),
                ..Default::default()
            }
        )
        .is_err(),
        "LibB:R_0402 must not steal bare R_0402 when LibB.pretty exists without it"
    );
    let trav_net = iso_dir.join("trav.net");
    fs::write(
        &trav_net,
        r#"(export (version "E") (components
  (comp (ref "R1") (value "1k") (footprint "R_0402"))
  (comp (ref "R2") (value "1k") (footprint "../evil:R_0402"))
))"#,
    )
    .unwrap();
    assert!(
        import_kicad_project(
            &bare_pcb,
            &KicadImportOptions {
                net: Some(trav_net),
                ..Default::default()
            }
        )
        .is_err(),
        "invalid traversal prefix must be rejected even when bare R_0402 is in PCB"
    );
    let libc_net = iso_dir.join("libc.net");
    fs::write(
        &libc_net,
        r#"(export (version "E") (components
  (comp (ref "R1") (value "1k") (footprint "R_0402"))
  (comp (ref "R2") (value "1k") (footprint "LibC:R_0402"))
))"#,
    )
    .unwrap();
    let (libc_spec, _) = import_kicad_project(
        &bare_pcb,
        &KicadImportOptions {
            net: Some(libc_net),
            ..Default::default()
        },
    )
    .expect("LibC:R_0402 resolves from LibC.pretty instead of stealing bare R_0402");
    let libc_ir = BoardIr::from_spec(&libc_spec).unwrap();
    assert_eq!(libc_ir.footprints["LibC:R_0402"].pads.len(), 3);
    assert_eq!(libc_ir.footprints["R_0402"].pads.len(), 2);

    // 4. Disambiguated KiCad footprint ID (Lib:R_0402#R2) does not leak on import -> TOML -> export (or panel).
    let dis_pcb = dir.join("disambig.kicad_pcb");
    fs::write(
        &dis_pcb,
        r#"(kicad_pcb (version 20241229)
  (layers (0 "F.Cu" signal) (2 "B.Cu" signal))
  (gr_rect (start 0 0) (end 30 20) (stroke (width 0.1)) (layer "Edge.Cuts"))
  (footprint "Lib:R_0402" (layer "F.Cu") (at 8 10)
    (property "Reference" "R1")
    (pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "F.Cu" "F.Mask")))
  (footprint "Lib:R_0402" (layer "F.Cu") (at 18 10)
    (property "Reference" "R2")
    (pad "1" smd rect (at 0 0) (size 0.8 0.6) (layers "F.Cu" "F.Mask")))
)"#,
    )
    .unwrap();
    let (dis_spec, _) = import_kicad_project(&dis_pcb, &Default::default()).unwrap();
    let dis_toml = render_spec_toml(&dis_spec).unwrap();
    let dis_ir = BoardIr::from_spec(&toml::from_str(&dis_toml).unwrap()).unwrap();
    let dis_exp = render_kicad_pcb(&dis_ir);
    assert!(!dis_exp.contains("Lib:R_0402#R2"), "{dis_exp}");
    assert_eq!(dis_exp.matches("(footprint \"Lib:R_0402\"").count(), 2);
    let (panel_ir, _) = boardc::panel::panelize_board(
        &dis_ir,
        &boardc::panel::PanelConfig {
            rows: 1,
            cols: 2,
            ..Default::default()
        },
    )
    .unwrap();
    let panel_exp = render_kicad_pcb(&panel_ir);
    assert!(!panel_exp.contains("Lib:R_0402#R2"), "{panel_exp}");

    // 5. Cross-directory --pcb discovers pcb's sibling .kicad_pro, reports it, and applies netclass_assignments.
    let sch_dir = dir.join("sch_only");
    let pcb_dir = dir.join("pcb_only");
    fs::create_dir_all(&sch_dir).unwrap();
    fs::create_dir_all(&pcb_dir).unwrap();
    fs::write(
        sch_dir.join("unrelated.kicad_pro"),
        r#"{"board":{"design_settings":{"rules":{"min_clearance":0.99}}}}"#,
    )
    .unwrap();
    fs::write(
        sch_dir.join("design.net"),
        r#"(export (version "E")
  (components
    (comp (ref "R1") (value "1k") (footprint "R_0402"))
    (comp (ref "R2") (value "2k") (footprint "R_0402"))
  )
  (nets
    (net (code 1) (name "NEW_PWR") (node (ref "R1") (pin "1")) (node (ref "R2") (pin "1")))
  )
)"#,
    )
    .unwrap();
    let other_pcb = pcb_dir.join("board.kicad_pcb");
    let other_pro = pcb_dir.join("board.kicad_pro");
    fs::write(
        &other_pcb,
        r#"(kicad_pcb (version 20241229)
  (layers (0 "F.Cu" signal) (2 "B.Cu" signal))
  (gr_rect (start 0 0) (end 20 20) (stroke (width 0.1)) (layer "Edge.Cuts"))
  (footprint "R_0402" (layer "F.Cu") (at 5 5)
    (property "Reference" "R1")
    (pad "1" smd rect (at 0 0) (size 0.5 0.5) (layers "F.Cu")))
)"#,
    )
    .unwrap();
    fs::write(
        &other_pro,
        r#"{
  "board": {"design_settings": {"rules": {"min_clearance": 0.22}}},
  "net_settings": {
    "classes": [{"name": "HV", "track_width": 0.3, "clearance": 0.4, "via_diameter": 0.6, "via_drill": 0.3}],
    "netclass_assignments": {"NEW_PWR": "HV"}
  }
}"#,
    )
    .unwrap();
    for entry in [sch_dir.join("design.net"), sch_dir.clone()] {
        let (x_spec, x_rep) = import_kicad_project(
            &entry,
            &KicadImportOptions {
                pcb: Some(other_pcb.clone()),
                ..Default::default()
            },
        )
        .unwrap();
        assert_eq!(x_rep.pro.as_deref(), Some(other_pro.as_path()));
        let x_ir = BoardIr::from_spec(&x_spec).unwrap();
        assert_eq!(x_ir.rules.clearance_nm, mm(0.22));
        assert_eq!(x_ir.nets["NEW_PWR"].class, "HV");
    }

    // 6. KiCad (drill 0) and undrilled thru_hole/np_thru_hole pads import cleanly without wildcards or fake copper.
    let quirk_pcb = dir.join("quirks.kicad_pcb");
    fs::write(
        &quirk_pcb,
        r#"(kicad_pcb (version 20241229)
  (layers (0 "F.Cu" signal) (2 "B.Cu" signal))
  (gr_rect (start 0 0) (end 20 20) (stroke (width 0.1)) (layer "Edge.Cuts"))
  (footprint "TP:Zero" (layer "F.Cu") (at 10 10)
    (property "Reference" "TP1")
    (pad "1" thru_hole circle (at 0 0) (size 1.0 1.0) (drill 0) (layers "*.Cu" "*.Mask" "*.Paste"))
    (pad "2" np_thru_hole circle (at 2 0) (size 1.0 1.0) (drill 0) (layers "*.Cu" "*.Mask"))
    (pad "3" np_thru_hole circle (at 4 0) (size 1.0 1.0) (layers "*.Cu"))
    (model "zero.step" (offset (xyz 0 0 0)) (scale (xyz 0 0 0)) (rotate (xyz 0 0 0))))
)"#,
    )
    .unwrap();
    let (quirk_spec, _) = import_kicad_project(&quirk_pcb, &Default::default())
        .expect("(drill 0) and zero-scale model must not abort import");
    let quirk_ir = BoardIr::from_spec(&quirk_spec).unwrap();
    let tp_fp = &quirk_ir.footprints["TP:Zero"];
    // Pad "1" (undrilled thru_hole) lowers to Smd with F.Cu/F.Mask/F.Paste and no wildcards.
    // Pad "2" (undrilled np_thru_hole with mask) lowers to non-copper Smd (name "", ["F.Mask"]).
    // Pad "3" (undrilled np_thru_hole with only copper) is skipped cleanly.
    assert_eq!(tp_fp.pads.len(), 2);
    assert_eq!(tp_fp.pads[0].kind, PadKind::Smd);
    assert_eq!(tp_fp.pads[0].drill_nm, None);
    assert_eq!(tp_fp.pads[0].layers, vec!["F.Cu", "F.Mask", "F.Paste"]);
    assert_eq!(tp_fp.pads[1].kind, PadKind::Smd);
    assert_eq!(tp_fp.pads[1].name, "");
    assert_eq!(tp_fp.pads[1].layers, vec!["F.Mask"]);
    assert!(tp_fp.models.is_empty());
    let quirk_exp = render_kicad_pcb(&quirk_ir);
    assert!(
        !quirk_exp.contains("\"*.Cu\"") && !quirk_exp.contains("\"*.Mask\""),
        "{quirk_exp}"
    );

    let mod_undrilled = boardc::kicad_io::parse_kicad_mod(
        r#"(footprint "ZeroMod" (layer "F.Cu")
  (pad "1" thru_hole rect (at 0 0) (size 1 1) (layers "*.Cu" "*.Mask"))
  (pad "2" np_thru_hole circle (at 2 0) (size 1 1) (drill 0) (layers "*.Cu" "*.Mask"))
)"#,
    )
    .unwrap();
    assert_eq!(mod_undrilled.pads.len(), 2);
    assert_eq!(mod_undrilled.pads[0].kind, PadKind::Smd);
    assert_eq!(mod_undrilled.pads[0].layers, vec!["F.Cu", "F.Mask"]);
    assert_eq!(mod_undrilled.pads[1].kind, PadKind::Smd);
    assert_eq!(mod_undrilled.pads[1].name, "");
    assert_eq!(mod_undrilled.pads[1].layers, vec!["F.Mask"]);

    // 7. Uppercase sibling extensions (Board.KICAD_PRO, Board.NET) are discovered on Linux.
    let upper_dir = dir.join("upper_sib");
    fs::create_dir_all(&upper_dir).unwrap();
    let upper_pcb = upper_dir.join("Board.kicad_pcb");
    fs::write(
        &upper_pcb,
        r#"(kicad_pcb (version 20241229)
  (layers (0 "F.Cu" signal) (2 "B.Cu" signal))
  (gr_rect (start 0 0) (end 20 20) (stroke (width 0.1)) (layer "Edge.Cuts"))
  (footprint "R_0402" (layer "F.Cu") (at 5 5)
    (property "Reference" "R1")
    (pad "1" smd rect (at 0 0) (size 0.5 0.5) (layers "F.Cu")))
)"#,
    )
    .unwrap();
    fs::write(
        upper_dir.join("Board.KICAD_PRO"),
        r#"{"board":{"design_settings":{"rules":{"min_clearance":0.25}}}}"#,
    )
    .unwrap();
    fs::write(
        upper_dir.join("Board.NET"),
        r#"(export (version "E")
  (components (comp (ref "R1") (value "47k") (footprint "R_0402")))
  (nets (net (code 1) (name "UPPER_SIG") (node (ref "R1") (pin "1"))))
)"#,
    )
    .unwrap();
    let (u_spec, u_rep) = import_kicad_project(&upper_pcb, &Default::default()).unwrap();
    assert!(u_rep.pro.is_some() && u_rep.net.is_some());
    let u_ir = BoardIr::from_spec(&u_spec).unwrap();
    assert_eq!(u_ir.rules.clearance_nm, mm(0.25));
    assert_eq!(u_ir.placements[0].value, "47k");
    assert!(u_ir.nets.contains_key("UPPER_SIG"));

    // 8. CLI gives accurate hints for .kicad_mod and non-KiCad directories.
    let mod_file = dir.join("Single.kicad_mod");
    fs::write(&mod_file, sample_kicad_mod("Single", &["1"])).unwrap();
    let mod_out = Command::new(env!("CARGO_BIN_EXE_boardc"))
        .args(["drc", mod_file.to_str().unwrap()])
        .output()
        .unwrap();
    assert!(!mod_out.status.success());
    let mod_err = String::from_utf8_lossy(&mod_out.stderr);
    assert!(mod_err.contains("--footprint-lib"), "{mod_err}");

    let empty_dir = dir.join("plain_dir");
    fs::create_dir_all(&empty_dir).unwrap();
    let dir_out = Command::new(env!("CARGO_BIN_EXE_boardc"))
        .args(["drc", empty_dir.to_str().unwrap()])
        .output()
        .unwrap();
    assert!(!dir_out.status.success());
    let dir_err = String::from_utf8_lossy(&dir_out.stderr);
    assert!(
        dir_err.contains("is a directory") && !dir_err.contains("import-kicad"),
        "{dir_err}"
    );

    let _ = fs::remove_dir_all(&dir);
}
