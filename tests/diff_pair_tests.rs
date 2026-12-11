use std::collections::{BTreeMap, HashSet};
use std::fs;

use boardc::drc::{ViolationKind, check_board_drc};
use boardc::fab::{FabOptions, export_fab};
use boardc::ir::{
    BoardIr, BoardSpec, DiffPairRule, Keepout, KeepoutKind, LayerDef, LayerKind, NetClass, NetDef,
    PadDef, PadKind, PadShape, Placement, PourSpec, Pt, Side, Track, mm, um,
};
use boardc::pipeline::{BuildOptions, compile_board};
use boardc::preflight::run_preflight;
use boardc::route::{RouteOptions, route_board_ir};
use boardc::spec::FootprintSpec;
use boardc::tune::{TuneOptions, tune_match_groups};
use boardc::verify::verify_fab_outputs;
use boardc::zones::fill_zones;

fn two_pin_hdr(pitch_nm: i64) -> FootprintSpec {
    FootprintSpec::Custom {
        pads: vec![
            PadDef {
                name: "1".into(),
                kind: PadKind::Smd,
                shape: PadShape::Rect {
                    width: mm(0.5),
                    height: mm(0.5),
                },
                pos: Pt::new(0, pitch_nm / 2),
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
                    width: mm(0.5),
                    height: mm(0.5),
                },
                pos: Pt::new(0, -pitch_nm / 2),
                rot_deg: 0.0,
                drill_nm: None,
                drill_size_nm: None,
                layers: vec!["F.Cu".into(), "F.Mask".into(), "F.Paste".into()],
                mask_margin_nm: None,
                paste_margin_nm: None,
            },
        ],
        courtyard: vec![
            Pt::new(-mm(0.6), -pitch_nm / 2 - mm(0.6)),
            Pt::new(mm(0.6), -pitch_nm / 2 - mm(0.6)),
            Pt::new(mm(0.6), pitch_nm / 2 + mm(0.6)),
            Pt::new(-mm(0.6), pitch_nm / 2 + mm(0.6)),
        ],
        graphics: Vec::new(),
        keepouts: Vec::new(),
        models: Vec::new(),
        pin_types: BTreeMap::new(),
        pin_names: BTreeMap::new(),
        height_nm: None,
        cpl_offset_nm: None,
        via_at_smd: None,
    }
}

fn base_spec(name: &str, w_mm: f64, h_mm: f64) -> BoardSpec {
    BoardSpec {
        name: name.into(),
        size_nm: Some([mm(w_mm), mm(h_mm)]),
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
        ..Default::default()
    }
}

#[test]
fn diff_pair_toml_json_fallback_validation_and_subcircuit_expansion() {
    let toml_src = r#"
name = "dp_parse"
size_nm = [40000000, 30000000]

[net_classes.USB]
name = "USB"
track_width_nm = 200000
clearance_nm = 200000
via_dia_nm = 450000
via_drill_nm = 200000
diff_pair_width_nm = 160000
diff_pair_gap_nm = 130000

[nets.USB_P]
class = "USB"
[nets.USB_N]
class = "USB"

[[constraints.diff_pairs]]
name = "USB_DP"
pos_net = "USB_P"
neg_net = "USB_N"
max_skew_nm = 100000
"#;
    let spec: BoardSpec = toml::from_str(toml_src).expect("parse toml");
    let ir = BoardIr::from_spec(&spec).expect("build ir");
    assert_eq!(ir.constraints.diff_pairs.len(), 1);
    let rule = &ir.constraints.diff_pairs[0];
    assert_eq!(ir.diff_pair_width_nm(rule), 160_000);
    assert_eq!(ir.diff_pair_gap_nm(rule), 130_000);
    assert_eq!(ir.diff_pair_for_nets("USB_N", "USB_P"), Some(rule));
    assert_eq!(ir.diff_pair_for_net("USB_N"), Some(rule));

    let json = serde_json::to_string(&ir).expect("serialize ir");
    let roundtrip: BoardIr = serde_json::from_str(&json).expect("deserialize ir");
    assert_eq!(roundtrip.constraints.diff_pairs, ir.constraints.diff_pairs);

    // Explicit rule overrides take precedence over NetClass fallback.
    let mut ov_spec = spec.clone();
    ov_spec.constraints.diff_pairs[0].width_nm = Some(180_000);
    ov_spec.constraints.diff_pairs[0].gap_nm = Some(140_000);
    let ov_ir = BoardIr::from_spec(&ov_spec).unwrap();
    assert_eq!(
        ov_ir.diff_pair_width_nm(&ov_ir.constraints.diff_pairs[0]),
        180_000
    );
    assert_eq!(
        ov_ir.diff_pair_gap_nm(&ov_ir.constraints.diff_pairs[0]),
        140_000
    );

    // Validation error: duplicate name.
    let mut dup_name = spec.clone();
    dup_name.constraints.diff_pairs.push(DiffPairRule {
        name: "USB_DP".into(),
        pos_net: "A_P".into(),
        neg_net: "A_N".into(),
        width_nm: None,
        gap_nm: None,
        max_skew_nm: None,
        gap_tolerance_nm: None,
        max_uncoupled_nm: None,
        ..Default::default()
    });
    assert!(BoardIr::from_spec(&dup_name).is_err());

    // Validation error: net in two diff pairs.
    let mut dup_net = spec.clone();
    dup_net.constraints.diff_pairs.push(DiffPairRule {
        name: "OTHER".into(),
        pos_net: "USB_P".into(),
        neg_net: "ALT_N".into(),
        width_nm: None,
        gap_nm: None,
        max_skew_nm: None,
        gap_tolerance_nm: None,
        max_uncoupled_nm: None,
        ..Default::default()
    });
    assert!(BoardIr::from_spec(&dup_net).is_err());

    // Validation error: pos_net == neg_net.
    let mut same_net = spec.clone();
    same_net.constraints.diff_pairs[0].neg_net = "USB_P".into();
    assert!(BoardIr::from_spec(&same_net).is_err());

    // Validation error: non-positive width/gap and negative tolerances.
    let mut bad_w = spec.clone();
    bad_w.constraints.diff_pairs[0].width_nm = Some(0);
    assert!(BoardIr::from_spec(&bad_w).is_err());

    let mut bad_g = spec.clone();
    bad_g.constraints.diff_pairs[0].gap_nm = Some(-10);
    assert!(BoardIr::from_spec(&bad_g).is_err());

    let mut bad_skew = spec.clone();
    bad_skew.constraints.diff_pairs[0].max_skew_nm = Some(-1);
    assert!(BoardIr::from_spec(&bad_skew).is_err());

    // Subcircuit expansion rewriting.
    let sub_toml = r#"
name = "sub_dp"
size_nm = [50000000, 40000000]

[footprints.PAD2]
kind = "custom"
[[footprints.PAD2.pads]]
name = "1"
kind = "smd"
shape = { shape = "circle", diameter = 400000 }
pos = { x = 0, y = 500000 }
layers = ["F.Cu", "F.Mask"]
[[footprints.PAD2.pads]]
name = "2"
kind = "smd"
shape = { shape = "circle", diameter = 400000 }
pos = { x = 0, y = -500000 }
layers = ["F.Cu", "F.Mask"]

[subcircuits.link]
ports = ["OUT_P", "OUT_N"]
[[subcircuits.link.placements]]
refdes = "J1"
footprint = "PAD2"
pos = { x = 0, y = 0 }
pin_nets = { "1" = "INT_P", "2" = "INT_N" }
[[subcircuits.link.placements]]
refdes = "J2"
footprint = "PAD2"
pos = { x = 5000000, y = 0 }
pin_nets = { "1" = "OUT_P", "2" = "OUT_N" }
[[subcircuits.link.constraints.diff_pairs]]
name = "LINK_INT"
pos_net = "INT_P"
neg_net = "INT_N"
[[subcircuits.link.constraints.diff_pairs]]
name = "LINK_OUT"
pos_net = "OUT_P"
neg_net = "OUT_N"

[[instances]]
subcircuit = "link"
prefix = "CH1"
ports = { OUT_P = "BUS_P", OUT_N = "BUS_N" }
pos = { x = 10000000, y = 20000000 }
"#;
    let sub_spec: BoardSpec = toml::from_str(sub_toml).unwrap();
    let sub_ir = BoardIr::from_spec(&sub_spec).unwrap();
    assert_eq!(sub_ir.constraints.diff_pairs.len(), 2);
    assert_eq!(sub_ir.constraints.diff_pairs[0].name, "CH1_LINK_INT");
    assert_eq!(sub_ir.constraints.diff_pairs[0].pos_net, "CH1_INT_P");
    assert_eq!(sub_ir.constraints.diff_pairs[0].neg_net, "CH1_INT_N");
    assert_eq!(sub_ir.constraints.diff_pairs[1].name, "CH1_LINK_OUT");
    assert_eq!(sub_ir.constraints.diff_pairs[1].pos_net, "BUS_P");
    assert_eq!(sub_ir.constraints.diff_pairs[1].neg_net, "BUS_N");
}

#[test]
fn same_layer_coupled_routing_around_obstacle_passes_full_drc() {
    let mut spec = base_spec("same_layer_dp", 40.0, 25.0);
    spec.footprints.insert("HDR2".into(), two_pin_hdr(mm(1.2)));
    spec.placements.push(Placement {
        refdes: "J1".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(6.0), mm(12.5)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.placements.push(Placement {
        refdes: "J2".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(34.0), mm(12.5)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    // Track keepout on F.Cu right in the middle forcing 45-degree detour around it.
    spec.keepouts.push(Keepout {
        kind: KeepoutKind::Track,
        layers: vec!["F.Cu".into()],
        poly: vec![
            Pt::new(mm(18.0), mm(9.5)),
            Pt::new(mm(22.0), mm(9.5)),
            Pt::new(mm(22.0), mm(15.5)),
            Pt::new(mm(18.0), mm(15.5)),
        ],
        max_height_nm: None,
    });
    spec.constraints.diff_pairs.push(DiffPairRule {
        name: "PAIR0".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_nm: Some(um(150.0)),
        gap_nm: Some(um(150.0)),
        max_skew_nm: Some(um(100.0)),
        gap_tolerance_nm: None,
        max_uncoupled_nm: None,
        ..Default::default()
    });

    let mut ir = BoardIr::from_spec(&spec).unwrap();
    let summary = route_board_ir(&mut ir, &RouteOptions::default()).unwrap();
    assert_eq!(summary.routed_nets, summary.routable_nets);
    assert_eq!(summary.unconnected_pairs, 0);
    assert_eq!(
        summary.total_vias, 0,
        "should stay on F.Cu around local keepout"
    );
    assert!(
        ir.tracks
            .iter()
            .any(|t| (t.a.x - t.b.x).abs() > 0 && (t.a.y - t.b.y).abs() > 0),
        "detour should include 45-degree mitered bends"
    );
    let drc = check_board_drc(&ir);
    assert!(
        drc.passed,
        "expected 0 DRC errors, got: {:?}",
        drc.violations
    );
}

#[test]
fn multilayer_coupled_routing_with_symmetric_vias_passes_full_drc() {
    let mut spec = base_spec("multilayer_dp", 40.0, 20.0);
    spec.footprints.insert("HDR2".into(), two_pin_hdr(mm(1.2)));
    spec.placements.push(Placement {
        refdes: "J1".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(6.0), mm(10.0)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.placements.push(Placement {
        refdes: "J2".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(34.0), mm(10.0)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    // Full-height obstacle wall on F.Cu only, forcing coupled transition to B.Cu and back.
    spec.keepouts.push(Keepout {
        kind: KeepoutKind::Track,
        layers: vec!["F.Cu".into()],
        poly: vec![
            Pt::new(mm(18.0), mm(0.0)),
            Pt::new(mm(22.0), mm(0.0)),
            Pt::new(mm(22.0), mm(20.0)),
            Pt::new(mm(18.0), mm(20.0)),
        ],
        max_height_nm: None,
    });
    spec.constraints.diff_pairs.push(DiffPairRule {
        name: "ML_PAIR".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_nm: Some(um(150.0)),
        gap_nm: Some(um(150.0)),
        max_skew_nm: Some(um(150.0)),
        gap_tolerance_nm: None,
        max_uncoupled_nm: None,
        ..Default::default()
    });

    let mut ir = BoardIr::from_spec(&spec).unwrap();
    let summary = route_board_ir(&mut ir, &RouteOptions::default()).unwrap();
    assert_eq!(summary.unconnected_pairs, 0);
    assert!(
        ir.vias.iter().any(|v| v.net == "DP_P") && ir.vias.iter().any(|v| v.net == "DP_N"),
        "expected paired vias on both legs"
    );
    assert!(
        ir.tracks.iter().any(|t| t.layer == "B.Cu"),
        "expected B.Cu segments crossing F.Cu wall"
    );
    let drc = check_board_drc(&ir);
    assert!(
        drc.passed,
        "expected 0 DRC errors, got: {:?}",
        drc.violations
    );
}

#[test]
fn tight_intrapair_gap_passes_while_aggressor_clearance_still_fails() {
    let mut spec = base_spec("tight_gap", 30.0, 20.0);
    spec.rules.clearance_nm = um(250.0);
    spec.footprints.insert("HDR2".into(), two_pin_hdr(mm(1.5)));
    spec.placements.push(Placement {
        refdes: "J1".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(5.0), mm(10.0)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.placements.push(Placement {
        refdes: "J2".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(25.0), mm(10.0)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.constraints.diff_pairs.push(DiffPairRule {
        name: "TIGHT".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_nm: Some(um(150.0)),
        gap_nm: Some(um(120.0)),
        max_skew_nm: Some(um(100.0)),
        gap_tolerance_nm: None,
        max_uncoupled_nm: None,
        ..Default::default()
    });

    let mut ir = BoardIr::from_spec(&spec).unwrap();
    route_board_ir(&mut ir, &RouteOptions::default()).unwrap();
    let drc_clean = check_board_drc(&ir);
    assert!(
        drc_clean.passed,
        "tight intra-pair gap 120um < 250um clearance must pass: {:?}",
        drc_clean.violations
    );

    // Add an aggressor track 180um away from DP_P (less than rules.clearance_nm = 250um).
    let mid_track = ir
        .tracks
        .iter()
        .find(|t| t.net == "DP_P" && t.a.y == t.b.y)
        .expect("horizontal DP_P segment")
        .clone();
    ir.tracks.push(Track {
        net: "AGG".into(),
        layer: "F.Cu".into(),
        a: Pt::new(mid_track.a.x, mid_track.a.y + um(330.0)),
        b: Pt::new(mid_track.b.x, mid_track.b.y + um(330.0)),
        width: um(150.0),
        locked: true,
    });
    let drc_agg = check_board_drc(&ir);
    assert!(
        drc_agg
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::Clearance && (v.net_a == "AGG" || v.net_b == "AGG")),
        "aggressor within 250um must fail Clearance: {:?}",
        drc_agg.violations
    );
}

#[test]
fn intrapair_skew_tuning_closes_skew_without_breaking_gap() {
    let mut spec = base_spec("skew_tune", 40.0, 20.0);
    spec.footprints.insert("HDR2".into(), two_pin_hdr(mm(1.0)));
    spec.placements.push(Placement {
        refdes: "J1".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(6.0), mm(10.0)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.placements.push(Placement {
        refdes: "J2".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(30.0), mm(10.0)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.constraints.diff_pairs.push(DiffPairRule {
        name: "SKEW_DP".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_nm: Some(um(150.0)),
        gap_nm: Some(um(150.0)),
        max_skew_nm: Some(um(100.0)),
        gap_tolerance_nm: None,
        max_uncoupled_nm: None,
        ..Default::default()
    });

    let mut ir = BoardIr::from_spec(&spec).unwrap();
    // Create coupled traces where DP_P has an extra ~600um detour at launch -> skew > 100um.
    let y_p = mm(10.0) + um(150.0);
    let y_n = mm(10.0) - um(150.0);
    ir.tracks.push(Track {
        net: "DP_P".into(),
        layer: "F.Cu".into(),
        a: Pt::new(mm(6.0), mm(10.5)),
        b: Pt::new(mm(6.5), mm(10.5)),
        width: um(150.0),
        locked: false,
    });
    ir.tracks.push(Track {
        net: "DP_P".into(),
        layer: "F.Cu".into(),
        a: Pt::new(mm(6.5), mm(10.5)),
        b: Pt::new(mm(6.5), mm(10.8)),
        width: um(150.0),
        locked: false,
    });
    ir.tracks.push(Track {
        net: "DP_P".into(),
        layer: "F.Cu".into(),
        a: Pt::new(mm(6.5), mm(10.8)),
        b: Pt::new(mm(7.2), mm(10.8)),
        width: um(150.0),
        locked: false,
    });
    ir.tracks.push(Track {
        net: "DP_P".into(),
        layer: "F.Cu".into(),
        a: Pt::new(mm(7.2), mm(10.8)),
        b: Pt::new(mm(7.2), y_p),
        width: um(150.0),
        locked: false,
    });
    ir.tracks.push(Track {
        net: "DP_P".into(),
        layer: "F.Cu".into(),
        a: Pt::new(mm(7.2), y_p),
        b: Pt::new(mm(29.5), y_p),
        width: um(150.0),
        locked: false,
    });
    ir.tracks.push(Track {
        net: "DP_P".into(),
        layer: "F.Cu".into(),
        a: Pt::new(mm(29.5), y_p),
        b: Pt::new(mm(30.0), mm(10.5)),
        width: um(150.0),
        locked: false,
    });

    ir.tracks.push(Track {
        net: "DP_N".into(),
        layer: "F.Cu".into(),
        a: Pt::new(mm(6.0), mm(9.5)),
        b: Pt::new(mm(7.2), y_n),
        width: um(150.0),
        locked: false,
    });
    ir.tracks.push(Track {
        net: "DP_N".into(),
        layer: "F.Cu".into(),
        a: Pt::new(mm(7.2), y_n),
        b: Pt::new(mm(29.5), y_n),
        width: um(150.0),
        locked: false,
    });
    ir.tracks.push(Track {
        net: "DP_N".into(),
        layer: "F.Cu".into(),
        a: Pt::new(mm(29.5), y_n),
        b: Pt::new(mm(30.0), mm(9.5)),
        width: um(150.0),
        locked: false,
    });

    let before_drc = check_board_drc(&ir);
    assert!(
        before_drc
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::DiffPairSkew)
    );

    let report = tune_match_groups(&mut ir, &TuneOptions::default());
    assert!(report.ok, "tune report should succeed: {report:?}");
    assert!(report.added_meanders > 0);

    let after_drc = check_board_drc(&ir);
    assert!(
        after_drc.passed,
        "post-tune DRC must pass with 0 DiffPairSkew and 0 DiffPairGap: {:?}",
        after_drc.violations
    );
}

#[test]
fn diff_pair_gap_detects_uncoupled_and_wrong_width_traces() {
    let mut spec = base_spec("bad_gap", 30.0, 20.0);
    spec.footprints.insert("HDR2".into(), two_pin_hdr(mm(1.2)));
    spec.placements.push(Placement {
        refdes: "J1".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(5.0), mm(10.0)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.placements.push(Placement {
        refdes: "J2".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(25.0), mm(10.0)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.constraints.diff_pairs.push(DiffPairRule {
        name: "GAP_CHK".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_nm: Some(um(150.0)),
        gap_nm: Some(um(150.0)),
        max_skew_nm: None,
        gap_tolerance_nm: None,
        max_uncoupled_nm: Some(mm(2.0)),
        ..Default::default()
    });

    let mut ir = BoardIr::from_spec(&spec).unwrap();
    // Deliberately uncoupled (5mm apart) + wrong width on DP_P (220um != 150um).
    ir.tracks.push(Track {
        net: "DP_P".into(),
        layer: "F.Cu".into(),
        a: Pt::new(mm(5.0), mm(10.6)),
        b: Pt::new(mm(25.0), mm(10.6)),
        width: um(220.0),
        locked: false,
    });
    ir.tracks.push(Track {
        net: "DP_N".into(),
        layer: "F.Cu".into(),
        a: Pt::new(mm(5.0), mm(5.6)),
        b: Pt::new(mm(25.0), mm(5.6)),
        width: um(150.0),
        locked: false,
    });

    let drc = check_board_drc(&ir);
    let gap_viols: Vec<_> = drc
        .violations
        .iter()
        .filter(|v| v.kind == ViolationKind::DiffPairGap)
        .collect();
    assert!(
        gap_viols.iter().any(|v| v.message.contains("width")),
        "expected width mismatch DiffPairGap: {gap_viols:?}"
    );
    assert!(
        gap_viols.iter().any(|v| v.message.contains("uncoupled")),
        "expected uncoupled length DiffPairGap: {gap_viols:?}"
    );
}

#[test]
fn reroute_nets_targeting_pos_net_reroutes_both_legs_and_preserves_other_nets() {
    let mut spec = base_spec("reroute_dp", 40.0, 25.0);
    spec.footprints.insert("HDR2".into(), two_pin_hdr(mm(1.2)));
    spec.placements.push(Placement {
        refdes: "J1".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(6.0), mm(16.0)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.placements.push(Placement {
        refdes: "J2".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(34.0), mm(16.0)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.placements.push(Placement {
        refdes: "J3".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(6.0), mm(6.0)),
        pin_nets: [("1".into(), "CLK".into()), ("2".into(), "DATA".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.placements.push(Placement {
        refdes: "J4".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(34.0), mm(6.0)),
        pin_nets: [("1".into(), "CLK".into()), ("2".into(), "DATA".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.constraints.diff_pairs.push(DiffPairRule {
        name: "USB".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_nm: Some(um(150.0)),
        gap_nm: Some(um(150.0)),
        max_skew_nm: Some(um(100.0)),
        gap_tolerance_nm: None,
        max_uncoupled_nm: None,
        ..Default::default()
    });

    let mut ir = BoardIr::from_spec(&spec).unwrap();
    let sum1 = route_board_ir(&mut ir, &RouteOptions::default()).unwrap();
    assert_eq!(sum1.routed_nets, sum1.routable_nets);
    assert!(check_board_drc(&ir).passed);

    let clk_tracks_before: Vec<Track> = ir
        .tracks
        .iter()
        .filter(|t| t.net == "CLK")
        .cloned()
        .collect();
    let data_tracks_before: Vec<Track> = ir
        .tracks
        .iter()
        .filter(|t| t.net == "DATA")
        .cloned()
        .collect();

    // Disrupt DP_N (so rerouting only DP_P must re-couple BOTH DP_P and DP_N).
    ir.tracks.retain(|t| t.net != "DP_N");
    ir.tracks.push(Track {
        net: "DP_N".into(),
        layer: "F.Cu".into(),
        a: Pt::new(mm(6.0), mm(15.4)),
        b: Pt::new(mm(34.0), mm(15.4)),
        width: um(150.0),
        locked: false,
    });

    let reroute_cfg = RouteOptions {
        reroute_nets: Some(HashSet::from(["DP_P".to_string()])),
        ..Default::default()
    };
    let sum2 = route_board_ir(&mut ir, &reroute_cfg).unwrap();
    assert_eq!(sum2.routed_nets, sum2.routable_nets);

    let clk_tracks_after: Vec<Track> = ir
        .tracks
        .iter()
        .filter(|t| t.net == "CLK")
        .cloned()
        .collect();
    let data_tracks_after: Vec<Track> = ir
        .tracks
        .iter()
        .filter(|t| t.net == "DATA")
        .cloned()
        .collect();
    assert_eq!(clk_tracks_before, clk_tracks_after);
    assert_eq!(data_tracks_before, data_tracks_after);
    let drc = check_board_drc(&ir);
    assert!(drc.passed, "post-reroute DRC failed: {:?}", drc.violations);
}

#[test]
fn end_to_end_compile_export_and_verify_fab_with_diff_pair() {
    let mut spec = base_spec("e2e_dp", 40.0, 24.0);
    spec.footprints.insert("HDR2".into(), two_pin_hdr(mm(1.2)));
    spec.placements.push(Placement {
        refdes: "J1".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(6.0), mm(15.0)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.placements.push(Placement {
        refdes: "J2".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(34.0), mm(15.0)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.placements.push(Placement {
        refdes: "J3".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(6.0), mm(7.0)),
        pin_nets: [("1".into(), "SIG_A".into()), ("2".into(), "SIG_B".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.placements.push(Placement {
        refdes: "J4".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(34.0), mm(7.0)),
        pin_nets: [("1".into(), "SIG_A".into()), ("2".into(), "SIG_B".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.constraints.diff_pairs.push(DiffPairRule {
        name: "HS_PAIR".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_nm: Some(um(150.0)),
        gap_nm: Some(um(120.0)),
        max_skew_nm: Some(um(100.0)),
        gap_tolerance_nm: None,
        max_uncoupled_nm: None,
        ..Default::default()
    });

    let ir = BoardIr::from_spec(&spec).unwrap();
    let out_dir = std::env::temp_dir().join("boardc_diff_pair_e2e_test");
    let _ = fs::remove_dir_all(&out_dir);
    let comp = compile_board(
        ir,
        &BuildOptions {
            out_dir: Some(out_dir.clone()),
            use_cache: false,
            ..Default::default()
        },
    )
    .expect("compile_board");
    assert!(
        comp.drc.passed,
        "compile DRC failed: {:?}",
        comp.drc.violations
    );

    let fab_dir = out_dir.join("fab");
    export_fab(&comp.board, &fab_dir, &FabOptions::default()).expect("export_fab");
    let verify = verify_fab_outputs(&comp.board, &fab_dir).expect("verify_fab_outputs");
    assert!(verify.passed, "verify_fab_outputs failed: {verify:?}");
    let _ = fs::remove_dir_all(&out_dir);
}

#[test]
fn y_offset_constrained_and_wide_pitch_pairs_route_cleanly() {
    // 1a. Y-offset pair constrained to East launch/entry via U-channel keepouts.
    let mut spec = base_spec("y_offset_dp", 40.0, 26.0);
    spec.footprints.insert("HDR2".into(), two_pin_hdr(mm(1.2)));
    spec.placements.push(Placement {
        refdes: "J1".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(6.0), mm(10.0)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.placements.push(Placement {
        refdes: "J2".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(34.0), mm(14.5)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    // Constrain J1 to launch East and J2 to enter East.
    for poly in [
        vec![
            Pt::new(mm(1.0), mm(7.0)),
            Pt::new(mm(5.0), mm(7.0)),
            Pt::new(mm(5.0), mm(13.0)),
            Pt::new(mm(1.0), mm(13.0)),
        ],
        vec![
            Pt::new(mm(35.0), mm(11.5)),
            Pt::new(mm(39.0), mm(11.5)),
            Pt::new(mm(39.0), mm(17.5)),
            Pt::new(mm(35.0), mm(17.5)),
        ],
    ] {
        spec.keepouts.push(Keepout {
            kind: KeepoutKind::Track,
            layers: vec!["F.Cu".into()],
            poly,
            max_height_nm: None,
        });
    }
    spec.constraints.diff_pairs.push(DiffPairRule {
        name: "YOFF".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_nm: Some(um(150.0)),
        gap_nm: Some(um(150.0)),
        max_skew_nm: None,
        gap_tolerance_nm: None,
        max_uncoupled_nm: None,
        ..Default::default()
    });
    let mut ir = BoardIr::from_spec(&spec).unwrap();
    let sum = route_board_ir(&mut ir, &RouteOptions::default()).unwrap();
    assert_eq!(sum.unconnected_pairs, 0);
    let drc = check_board_drc(&ir);
    assert!(drc.passed, "Y-offset DRC failed: {:?}", drc.violations);

    // 1b. Wide-pitch pair (width + gap = 1100 um > 965.685 um) detouring around obstacle.
    let mut wide_spec = base_spec("wide_pitch_dp", 50.0, 30.0);
    wide_spec
        .footprints
        .insert("HDR2".into(), two_pin_hdr(mm(2.0)));
    wide_spec.placements.push(Placement {
        refdes: "J1".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(6.0), mm(15.0)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    wide_spec.placements.push(Placement {
        refdes: "J2".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(44.0), mm(15.0)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    wide_spec.keepouts.push(Keepout {
        kind: KeepoutKind::Track,
        layers: vec!["F.Cu".into()],
        poly: vec![
            Pt::new(mm(22.0), mm(12.0)),
            Pt::new(mm(28.0), mm(12.0)),
            Pt::new(mm(28.0), mm(18.0)),
            Pt::new(mm(22.0), mm(18.0)),
        ],
        max_height_nm: None,
    });
    wide_spec.constraints.diff_pairs.push(DiffPairRule {
        name: "WIDE".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_nm: Some(um(500.0)),
        gap_nm: Some(um(600.0)),
        max_skew_nm: None,
        gap_tolerance_nm: None,
        max_uncoupled_nm: None,
        ..Default::default()
    });
    let mut wide_ir = BoardIr::from_spec(&wide_spec).unwrap();
    let wide_sum = route_board_ir(&mut wide_ir, &RouteOptions::default()).unwrap();
    assert_eq!(wide_sum.unconnected_pairs, 0);
    let wide_drc = check_board_drc(&wide_ir);
    assert!(
        wide_drc.passed,
        "wide-pitch DRC failed: {:?}",
        wide_drc.violations
    );
}

#[test]
fn asymmetric_pad_count_pair_falls_back_without_open_nets() {
    let mut spec = base_spec("asym_dp", 40.0, 25.0);
    spec.footprints.insert("HDR2".into(), two_pin_hdr(mm(1.2)));
    spec.placements.push(Placement {
        refdes: "J1".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(6.0), mm(12.5)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.placements.push(Placement {
        refdes: "J2".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(34.0), mm(12.5)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    // Pull-up resistor on DP_P only -> 3 pads on DP_P vs 2 pads on DP_N.
    spec.placements.push(Placement {
        refdes: "R1".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(20.0), mm(18.0)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "VCC".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.constraints.diff_pairs.push(DiffPairRule {
        name: "ASYM".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_nm: Some(um(150.0)),
        gap_nm: Some(um(150.0)),
        max_skew_nm: None,
        gap_tolerance_nm: None,
        max_uncoupled_nm: None,
        ..Default::default()
    });
    let mut ir = BoardIr::from_spec(&spec).unwrap();
    let sum = route_board_ir(&mut ir, &RouteOptions::default()).unwrap();
    assert_eq!(sum.routed_nets, sum.routable_nets);
    assert_eq!(sum.unconnected_pairs, 0);
    let drc = check_board_drc(&ir);
    assert!(
        !drc.violations
            .iter()
            .any(|v| v.kind == ViolationKind::OpenNet),
        "asymmetric pair must not drop any pad: {:?}",
        drc.violations
    );
}

#[test]
fn three_pin_daisy_chain_routes_without_self_collision() {
    let mut spec = base_spec("daisy_dp", 50.0, 30.0);
    spec.footprints.insert("HDR2".into(), two_pin_hdr(mm(1.2)));
    for (rd, x, y) in [("U1", 6.0, 15.0), ("D1", 25.0, 15.0), ("J1", 44.0, 15.0)] {
        spec.placements.push(Placement {
            refdes: rd.into(),
            footprint: "HDR2".into(),
            pos: Pt::new(mm(x), mm(y)),
            pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
                .into_iter()
                .collect(),
            ..Default::default()
        });
    }
    spec.constraints.diff_pairs.push(DiffPairRule {
        name: "DAISY".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_nm: Some(um(150.0)),
        gap_nm: Some(um(150.0)),
        max_skew_nm: None,
        gap_tolerance_nm: None,
        max_uncoupled_nm: None,
        ..Default::default()
    });
    let mut ir = BoardIr::from_spec(&spec).unwrap();
    let sum = route_board_ir(&mut ir, &RouteOptions::default()).unwrap();
    assert_eq!(sum.routed_nets, sum.routable_nets);
    assert_eq!(sum.unconnected_pairs, 0);
    let drc = check_board_drc(&ir);
    assert!(
        drc.passed,
        "3-pin daisy chain DRC failed: {:?}",
        drc.violations
    );
}

#[test]
fn multilayer_tight_gap_large_via_to_track_and_tht_drill_passes_drc() {
    let mut spec = base_spec("ml_tight_vt", 45.0, 24.0);
    spec.rules.clearance_nm = um(300.0);
    spec.rules.via_to_track_nm = Some(um(350.0));
    spec.rules.hole_to_hole_nm = um(300.0);
    spec.footprints.insert("HDR2".into(), two_pin_hdr(mm(1.5)));
    spec.footprints.insert(
        "HDR2_THT".into(),
        FootprintSpec::Custom {
            pads: vec![
                PadDef {
                    name: "1".into(),
                    kind: PadKind::Tht,
                    shape: PadShape::Circle { diameter: mm(1.1) },
                    pos: Pt::new(0, mm(1.0)),
                    rot_deg: 0.0,
                    drill_nm: Some(mm(0.6)),
                    drill_size_nm: None,
                    layers: vec![
                        "F.Cu".into(),
                        "B.Cu".into(),
                        "F.Mask".into(),
                        "B.Mask".into(),
                    ],
                    mask_margin_nm: None,
                    paste_margin_nm: None,
                },
                PadDef {
                    name: "2".into(),
                    kind: PadKind::Tht,
                    shape: PadShape::Circle { diameter: mm(1.1) },
                    pos: Pt::new(0, -mm(1.0)),
                    rot_deg: 0.0,
                    drill_nm: Some(mm(0.6)),
                    drill_size_nm: None,
                    layers: vec![
                        "F.Cu".into(),
                        "B.Cu".into(),
                        "F.Mask".into(),
                        "B.Mask".into(),
                    ],
                    mask_margin_nm: None,
                    paste_margin_nm: None,
                },
            ],
            courtyard: Vec::new(),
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
    spec.placements.push(Placement {
        refdes: "J1".into(),
        footprint: "HDR2_THT".into(),
        pos: Pt::new(mm(6.0), mm(12.0)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.placements.push(Placement {
        refdes: "J2".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(39.0), mm(12.0)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    // F.Cu wall near J1's THT drills forcing coupled transition to B.Cu and back.
    spec.keepouts.push(Keepout {
        kind: KeepoutKind::Track,
        layers: vec!["F.Cu".into()],
        poly: vec![
            Pt::new(mm(12.0), mm(0.0)),
            Pt::new(mm(16.0), mm(0.0)),
            Pt::new(mm(16.0), mm(24.0)),
            Pt::new(mm(12.0), mm(24.0)),
        ],
        max_height_nm: None,
    });
    spec.constraints.diff_pairs.push(DiffPairRule {
        name: "TIGHT_VT".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_nm: Some(um(150.0)),
        gap_nm: Some(um(120.0)),
        max_skew_nm: None,
        gap_tolerance_nm: None,
        max_uncoupled_nm: Some(mm(8.0)),
        ..Default::default()
    });
    let mut ir = BoardIr::from_spec(&spec).unwrap();
    let sum = route_board_ir(&mut ir, &RouteOptions::default()).unwrap();
    assert_eq!(sum.unconnected_pairs, 0);
    assert!(ir.tracks.iter().any(|t| t.layer == "B.Cu"));
    let drc = check_board_drc(&ir);
    assert!(
        drc.passed,
        "tight-gap + large via_to_track + same-net THT DRC failed: {:?}",
        drc.violations
    );
}

#[test]
fn prefilled_board_reroute_nets_keeps_coupled_pair_clean() {
    let mut spec = BoardSpec {
        name: "prefilled_dp".into(),
        size_nm: Some([mm(40.0), mm(25.0)]),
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
        ..Default::default()
    };
    spec.footprints.insert("HDR2".into(), two_pin_hdr(mm(1.2)));
    spec.placements.push(Placement {
        refdes: "J1".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(6.0), mm(12.5)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.placements.push(Placement {
        refdes: "J2".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(34.0), mm(12.5)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    let pour_rect = vec![
        Pt::new(mm(1.0), mm(1.0)),
        Pt::new(mm(39.0), mm(1.0)),
        Pt::new(mm(39.0), mm(24.0)),
        Pt::new(mm(1.0), mm(24.0)),
    ];
    spec.pours.push(PourSpec {
        name: "GND_TOP".into(),
        net: "GND".into(),
        layer: "F.Cu".into(),
        outline: pour_rect.clone(),
        ..Default::default()
    });
    spec.pours.push(PourSpec {
        name: "GND_PLANE".into(),
        net: "GND".into(),
        layer: "In1.Cu".into(),
        outline: pour_rect,
        ..Default::default()
    });
    spec.constraints.diff_pairs.push(DiffPairRule {
        name: "PREFILL".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_nm: Some(um(150.0)),
        gap_nm: Some(um(150.0)),
        max_skew_nm: None,
        gap_tolerance_nm: None,
        max_uncoupled_nm: None,
        ..Default::default()
    });

    let mut ir = BoardIr::from_spec(&spec).unwrap();
    route_board_ir(&mut ir, &RouteOptions::default()).unwrap();
    fill_zones(&mut ir);
    assert!(!ir.filled_pours.is_empty());

    // Now reroute DP_P on the pre-filled BoardIr.
    let reroute_cfg = RouteOptions {
        reroute_nets: Some(HashSet::from(["DP_P".to_string()])),
        ..Default::default()
    };
    let sum = route_board_ir(&mut ir, &reroute_cfg).unwrap();
    assert_eq!(sum.unconnected_pairs, 0);
    fill_zones(&mut ir);
    let drc = check_board_drc(&ir);
    assert!(
        drc.passed,
        "pre-filled reroute DRC failed: {:?}",
        drc.violations
    );
}

#[test]
fn compile_repair_preserves_coupled_pair_and_reports_real_unconnected() {
    let mut spec = base_spec("repair_dp", 40.0, 24.0);
    spec.footprints.insert("HDR2".into(), two_pin_hdr(mm(1.2)));
    spec.placements.push(Placement {
        refdes: "J1".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(6.0), mm(16.0)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.placements.push(Placement {
        refdes: "J2".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(34.0), mm(16.0)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.placements.push(Placement {
        refdes: "J3".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(6.0), mm(7.0)),
        pin_nets: [("1".into(), "SIG_A".into()), ("2".into(), "SIG_B".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.placements.push(Placement {
        refdes: "J4".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(34.0), mm(7.0)),
        pin_nets: [("1".into(), "SIG_A".into()), ("2".into(), "SIG_B".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.constraints.diff_pairs.push(DiffPairRule {
        name: "REP_DP".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_nm: Some(um(150.0)),
        gap_nm: Some(um(150.0)),
        max_skew_nm: Some(um(100.0)),
        gap_tolerance_nm: None,
        max_uncoupled_nm: None,
        ..Default::default()
    });
    let ir = BoardIr::from_spec(&spec).unwrap();
    let comp = compile_board(
        ir,
        &BuildOptions {
            repair_passes: 4,
            use_cache: false,
            ..Default::default()
        },
    )
    .unwrap();
    assert!(
        !comp
            .drc
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::DiffPairGap),
        "repair passes must preserve coupled diff pair: {:?}",
        comp.drc.violations
    );
    assert!(comp.drc.passed);

    // Non-viahop / resume path must compute real unconnected_pairs instead of hardcoding 0.
    let mut open_spec = base_spec("open_dp", 30.0, 20.0);
    open_spec
        .footprints
        .insert("HDR2".into(), two_pin_hdr(mm(1.2)));
    open_spec.placements.push(Placement {
        refdes: "J1".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(5.0), mm(10.0)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    open_spec.placements.push(Placement {
        refdes: "J2".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(25.0), mm(10.0)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    open_spec.constraints.diff_pairs.push(DiffPairRule {
        name: "OPEN_DP".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_nm: Some(um(150.0)),
        gap_nm: Some(um(150.0)),
        max_skew_nm: None,
        gap_tolerance_nm: None,
        max_uncoupled_nm: None,
        ..Default::default()
    });
    let mut open_ir = BoardIr::from_spec(&open_spec).unwrap();
    let sum = route_board_ir(
        &mut open_ir,
        &RouteOptions {
            resume: true,
            reroute_nets: Some(HashSet::from(["DP_P".into()])),
            // Force timeout_secs = Some(0) so stopped_by_diff triggers non-viahop path with open nets.
            timeout_secs: Some(0),
            ..Default::default()
        },
    )
    .unwrap();
    assert!(sum.stopped_early);
    assert_eq!(sum.unconnected_pairs, 2);
}

#[test]
fn tight_max_uncoupled_skew_tuning_respects_diff_pair_gap() {
    let mut spec = base_spec("tight_unc_tune", 40.0, 20.0);
    spec.footprints.insert("HDR2".into(), two_pin_hdr(mm(1.0)));
    spec.placements.push(Placement {
        refdes: "J1".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(6.0), mm(10.0)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.placements.push(Placement {
        refdes: "J2".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(30.0), mm(10.0)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.constraints.diff_pairs.push(DiffPairRule {
        name: "TIGHT_UNC".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_nm: Some(um(150.0)),
        gap_nm: Some(um(150.0)),
        max_skew_nm: Some(um(100.0)),
        gap_tolerance_nm: None,
        max_uncoupled_nm: Some(mm(1.5)),
        ..Default::default()
    });
    let mut ir = BoardIr::from_spec(&spec).unwrap();
    let y_p = mm(10.0) + um(150.0);
    let y_n = mm(10.0) - um(150.0);
    // Coupled horizontal traces where DP_P has a 500 um extra jog, leaving small uncoupled budget.
    ir.tracks.extend([
        Track {
            net: "DP_P".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(6.0), mm(10.5)),
            b: Pt::new(mm(6.2), y_p),
            width: um(150.0),
            locked: false,
        },
        Track {
            net: "DP_P".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(6.2), y_p),
            b: Pt::new(mm(12.0), y_p),
            width: um(150.0),
            locked: false,
        },
        Track {
            net: "DP_P".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(12.0), y_p),
            b: Pt::new(mm(12.0), y_p + um(250.0)),
            width: um(150.0),
            locked: false,
        },
        Track {
            net: "DP_P".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(12.0), y_p + um(250.0)),
            b: Pt::new(mm(12.3), y_p),
            width: um(150.0),
            locked: false,
        },
        Track {
            net: "DP_P".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(12.3), y_p),
            b: Pt::new(mm(29.8), y_p),
            width: um(150.0),
            locked: false,
        },
        Track {
            net: "DP_P".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(29.8), y_p),
            b: Pt::new(mm(30.0), mm(10.5)),
            width: um(150.0),
            locked: false,
        },
        Track {
            net: "DP_N".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(6.0), mm(9.5)),
            b: Pt::new(mm(6.2), y_n),
            width: um(150.0),
            locked: false,
        },
        Track {
            net: "DP_N".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(6.2), y_n),
            b: Pt::new(mm(29.8), y_n),
            width: um(150.0),
            locked: false,
        },
        Track {
            net: "DP_N".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(29.8), y_n),
            b: Pt::new(mm(30.0), mm(9.5)),
            width: um(150.0),
            locked: false,
        },
    ]);

    let _rep = tune_match_groups(&mut ir, &TuneOptions::default());
    let drc = check_board_drc(&ir);
    assert!(
        !drc.violations
            .iter()
            .any(|v| v.kind == ViolationKind::DiffPairGap),
        "tight max_uncoupled_nm tuning must never violate DiffPairGap: {:?}",
        drc.violations
    );
}

#[test]
fn locked_tight_gap_diff_pair_passes_preflight() {
    let mut spec = base_spec("preflight_dp", 30.0, 20.0);
    spec.rules.clearance_nm = um(250.0);
    spec.footprints.insert("HDR2".into(), two_pin_hdr(mm(1.2)));
    spec.placements.push(Placement {
        refdes: "J1".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(5.0), mm(10.0)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.placements.push(Placement {
        refdes: "J2".into(),
        footprint: "HDR2".into(),
        pos: Pt::new(mm(25.0), mm(10.0)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.constraints.diff_pairs.push(DiffPairRule {
        name: "LOCKED_TIGHT".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_nm: Some(um(150.0)),
        gap_nm: Some(um(120.0)),
        max_skew_nm: None,
        gap_tolerance_nm: None,
        max_uncoupled_nm: None,
        ..Default::default()
    });
    let mut ir = BoardIr::from_spec(&spec).unwrap();
    route_board_ir(&mut ir, &RouteOptions::default()).unwrap();
    for t in &mut ir.tracks {
        t.locked = true;
    }
    let pre = run_preflight(&ir, &HashSet::new()).unwrap();
    assert!(
        pre.fixed_violations.is_empty(),
        "locked tight-gap diff pair must have 0 fixed_violations: {:?}",
        pre.fixed_violations
    );
    assert!(pre.ok, "preflight should pass: {pre:?}");
}

#[test]
fn validation_rejects_nonpositive_netclass_diff_params_and_untrimmed_rule_strings() {
    let mut spec = base_spec("val_dp", 30.0, 20.0);
    spec.net_classes.insert(
        "HS".into(),
        NetClass {
            name: "HS".into(),
            track_width_nm: um(150.0),
            clearance_nm: um(150.0),
            via_dia_nm: um(450.0),
            via_drill_nm: um(200.0),
            diff_pair_width_nm: Some(0),
            diff_pair_gap_nm: Some(um(150.0)),
            via_layers: None,
            max_current_ma: None,
            max_temp_rise_c: None,
            voltage_v: None,
            min_voltage_v: None,
        },
    );
    spec.nets.insert(
        "DP_P".into(),
        NetDef {
            name: "DP_P".into(),
            class: "HS".into(),
            ..Default::default()
        },
    );
    assert!(BoardIr::from_spec(&spec).is_err());

    spec.net_classes.get_mut("HS").unwrap().diff_pair_width_nm = Some(um(150.0));
    spec.net_classes.get_mut("HS").unwrap().diff_pair_gap_nm = Some(-10);
    assert!(BoardIr::from_spec(&spec).is_err());

    spec.net_classes.get_mut("HS").unwrap().diff_pair_gap_nm = Some(um(150.0));
    spec.constraints.diff_pairs.push(DiffPairRule {
        name: " BAD".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_nm: None,
        gap_nm: None,
        max_skew_nm: None,
        gap_tolerance_nm: None,
        max_uncoupled_nm: None,
        ..Default::default()
    });
    assert!(BoardIr::from_spec(&spec).is_err());

    spec.constraints.diff_pairs[0].name = "OK".into();
    spec.constraints.diff_pairs[0].pos_net = "DP_P ".into();
    assert!(BoardIr::from_spec(&spec).is_err());

    spec.constraints.diff_pairs[0].pos_net = "DP_P".into();
    spec.constraints.diff_pairs[0].neg_net = " DP_N".into();
    assert!(BoardIr::from_spec(&spec).is_err());
}
