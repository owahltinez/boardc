use std::collections::{BTreeMap, HashSet};
use std::fs;

use boardc::drc::{ViolationKind, check_board_drc};
use boardc::fab::{FabOptions, export_fab};
use boardc::ir::{
    BoardIr, BoardSpec, DiffPairRule, Keepout, KeepoutKind, LayerDef, LayerKind, MatchGroupRule,
    NetClass, NetDef, PadDef, PadKind, PadShape, Placement, PourSpec, Pt, Side, Track, mm, um,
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

fn smd_footprint(pads: &[(&str, f64, f64)], cy: (f64, f64, f64, f64)) -> FootprintSpec {
    let (x0, y0, x1, y1) = cy;
    FootprintSpec::Custom {
        pads: pads
            .iter()
            .map(|&(name, x_mm, y_mm)| PadDef {
                name: name.into(),
                kind: PadKind::Smd,
                shape: PadShape::Rect {
                    width: mm(0.25),
                    height: mm(0.25),
                },
                pos: Pt::new(mm(x_mm), mm(y_mm)),
                rot_deg: 0.0,
                drill_nm: None,
                drill_size_nm: None,
                layers: vec!["F.Cu".into(), "F.Mask".into(), "F.Paste".into()],
                mask_margin_nm: None,
                paste_margin_nm: None,
            })
            .collect(),
        courtyard: vec![
            Pt::new(mm(x0), mm(y0)),
            Pt::new(mm(x1), mm(y0)),
            Pt::new(mm(x1), mm(y1)),
            Pt::new(mm(x0), mm(y1)),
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

fn fcu_track(net: &str, ax: f64, ay: f64, bx: f64, by: f64) -> Track {
    Track {
        net: net.into(),
        layer: "F.Cu".into(),
        a: Pt::new(mm(ax), mm(ay)),
        b: Pt::new(mm(bx), mm(by)),
        width: um(150.0),
        locked: false,
    }
}

fn usbc_bridged_repro_board() -> BoardIr {
    let mut spec = base_spec("usbc_bridged_repro", 50.0, 25.0);
    spec.footprints.insert(
        "USBC_DUAL".into(),
        smd_footprint(
            &[
                ("A6", 0.0, 0.6),
                ("B6", -1.377, 0.6),
                ("A7", 0.0, -1.12),
                ("B7", -0.997, -1.12),
            ],
            (-1.8, -1.5, 0.5, 1.0),
        ),
    );
    spec.footprints.insert(
        "MCU_USB".into(),
        smd_footprint(
            &[("B5", 0.0, 0.6), ("A5", 0.0, -1.12)],
            (-0.5, -1.5, 0.5, 1.0),
        ),
    );
    spec.placements.push(Placement {
        refdes: "J1".into(),
        footprint: "USBC_DUAL".into(),
        pos: Pt::new(mm(6.0), mm(12.5)),
        pin_nets: [
            ("A6".into(), "USB_DP".into()),
            ("B6".into(), "USB_DP".into()),
            ("A7".into(), "USB_DM".into()),
            ("B7".into(), "USB_DM".into()),
        ]
        .into_iter()
        .collect(),
        ..Default::default()
    });
    spec.placements.push(Placement {
        refdes: "U1".into(),
        footprint: "MCU_USB".into(),
        pos: Pt::new(mm(39.403), mm(12.5)),
        pin_nets: [
            ("B5".into(), "USB_DP".into()),
            ("A5".into(), "USB_DM".into()),
        ]
        .into_iter()
        .collect(),
        ..Default::default()
    });
    spec.constraints.diff_pairs.push(DiffPairRule {
        name: "USB_HS".into(),
        pos_net: "USB_DP".into(),
        neg_net: "USB_DM".into(),
        width_nm: Some(um(150.0)),
        gap_nm: Some(um(150.0)),
        max_skew_nm: Some(mm(1.0)),
        ..Default::default()
    });

    let mut ir = BoardIr::from_spec(&spec).unwrap();
    // USB_DP: 1.377 mm bridge stub (B6->A6) + 34.303 mm flight (A6->U1.B5) = 35.680 mm total.
    ir.tracks.push(fcu_track("USB_DP", 4.623, 13.1, 6.0, 13.1));
    ir.tracks.push(fcu_track("USB_DP", 6.0, 13.1, 6.0, 12.65));
    ir.tracks
        .push(fcu_track("USB_DP", 6.0, 12.65, 39.403, 12.65));
    ir.tracks
        .push(fcu_track("USB_DP", 39.403, 12.65, 39.403, 13.1));
    // USB_DM: 0.997 mm bridge stub (B7->A7) + 35.343 mm flight (A7->U1.A5) = 36.340 mm total.
    ir.tracks
        .push(fcu_track("USB_DM", 5.003, 11.38, 6.0, 11.38));
    ir.tracks.push(fcu_track("USB_DM", 6.0, 11.38, 6.0, 12.35));
    ir.tracks
        .push(fcu_track("USB_DM", 6.0, 12.35, 39.403, 12.35));
    ir.tracks
        .push(fcu_track("USB_DM", 39.403, 12.35, 39.403, 11.38));
    ir
}

#[test]
fn diff_pair_flight_skew_repro_usbc_bridged_pins_drc_and_tune_both_directions() {
    // Without from_refdes, total wirelength skew (0.660 mm) stays under 1.000 mm.
    let base = usbc_bridged_repro_board();
    let total_drc = check_board_drc(&base);
    assert!(
        total_drc.passed,
        "total-wirelength mode should keep backwards-compatible pass: {:?}",
        total_drc.violations
    );

    let dp_bridge = base.tracks[0].clone();
    let dm_bridge = base.tracks[4].clone();

    let configs: &[(&str, Vec<&str>, &str)] = &[
        ("J1", vec!["U1"], "diff_pair:USB_HS:J1->U1"),
        ("J1", vec![], "diff_pair:USB_HS:J1->U1"),
        ("U1", vec!["J1"], "diff_pair:USB_HS:U1->J1"),
        ("U1", vec![], "diff_pair:USB_HS:U1->J1"),
    ];

    for (src, dsts, expected_item) in configs {
        let mut ir = base.clone();
        ir.constraints.diff_pairs[0].from_refdes = Some((*src).into());
        ir.constraints.diff_pairs[0].to_refdes = dsts.iter().map(|s| (*s).into()).collect();

        let before = check_board_drc(&ir);
        let skews: Vec<_> = before
            .violations
            .iter()
            .filter(|v| v.kind == ViolationKind::DiffPairSkew)
            .collect();
        assert_eq!(
            skews.len(),
            1,
            "expected 1 DiffPairSkew for {src}->{dsts:?}: {:?}",
            before.violations
        );
        assert_eq!(skews[0].measured_nm, mm(1.04));
        assert_eq!(skews[0].required_nm, mm(1.0));
        assert_eq!(skews[0].net_a, "USB_DM");
        assert_eq!(skews[0].net_b, "USB_DP");
        assert_eq!(skews[0].item_a, *expected_item);
        assert_eq!(skews[0].item_b.as_deref(), Some("net:USB_DP"));

        let rep = tune_match_groups(&mut ir, &TuneOptions::default());
        assert!(rep.ok, "tune failed for {src}->{dsts:?}: {rep:?}");
        assert!(rep.added_meanders > 0);
        assert_eq!(rep.groups.len(), 1);
        assert_eq!(rep.groups[0].name, *expected_item);
        assert_eq!(rep.groups[0].skew_before_nm, mm(1.04));
        assert!(rep.groups[0].skew_after_nm <= mm(1.0));
        // Bridge stubs must stay untouched (meander added only on J1.A6 <-> U1.B5 path).
        assert!(
            ir.tracks.contains(&dp_bridge),
            "USB_DP bridge stub must not be meandered for {src}->{dsts:?}"
        );
        assert!(
            ir.tracks.contains(&dm_bridge),
            "USB_DM bridge stub must not be meandered for {src}->{dsts:?}"
        );

        let after = check_board_drc(&ir);
        assert!(
            after.passed,
            "post-tune DRC failed for {src}->{dsts:?}: {:?}",
            after.violations
        );
    }

    // Verify route_board_ir count_length_violations reflects fly-by DiffPairSkew when --no-tune.
    let mut locked_ir = base.clone();
    locked_ir.constraints.diff_pairs[0].from_refdes = Some("J1".into());
    locked_ir.constraints.diff_pairs[0].to_refdes = vec!["U1".into()];
    for t in &mut locked_ir.tracks {
        t.locked = true;
    }
    let summary = route_board_ir(
        &mut locked_ir,
        &RouteOptions {
            tune_match_groups: false,
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(summary.length_violations, 1);
}

#[test]
fn diff_pair_flight_skew_reversed_stub_asymmetry_and_multitarget_discovery() {
    let mut spec = base_spec("dp_asymmetric_stub", 50.0, 25.0);
    spec.footprints.insert(
        "CONN_STUB".into(),
        smd_footprint(
            &[
                ("A6", 0.0, 0.4),
                ("B6", -3.0, 0.4),
                ("A7", 0.0, -0.9),
                ("B7", -0.5, -0.9),
            ],
            (-3.4, -1.3, 0.4, 0.8),
        ),
    );
    spec.footprints.insert(
        "PAIR2".into(),
        smd_footprint(&[("1", 0.0, 0.4), ("2", 0.0, -0.9)], (-0.4, -1.3, 0.4, 0.8)),
    );
    spec.footprints.insert(
        "TP1_FP".into(),
        smd_footprint(&[("1", 0.0, 0.0)], (-0.4, -0.4, 0.4, 0.4)),
    );
    spec.placements.push(Placement {
        refdes: "J1".into(),
        footprint: "CONN_STUB".into(),
        pos: Pt::new(mm(6.0), mm(12.5)),
        pin_nets: [
            ("A6".into(), "DP_P".into()),
            ("B6".into(), "DP_P".into()),
            ("A7".into(), "DP_N".into()),
            ("B7".into(), "DP_N".into()),
        ]
        .into_iter()
        .collect(),
        ..Default::default()
    });
    spec.placements.push(Placement {
        refdes: "D1".into(),
        footprint: "PAIR2".into(),
        pos: Pt::new(mm(20.0), mm(12.5)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.placements.push(Placement {
        refdes: "U1".into(),
        footprint: "PAIR2".into(),
        pos: Pt::new(mm(40.0), mm(12.5)),
        pin_nets: [("1".into(), "DP_P".into()), ("2".into(), "DP_N".into())]
            .into_iter()
            .collect(),
        ..Default::default()
    });
    spec.placements.push(Placement {
        refdes: "TP1".into(),
        footprint: "TP1_FP".into(),
        pos: Pt::new(mm(12.0), mm(15.0)),
        pin_nets: [("1".into(), "DP_P".into())].into_iter().collect(),
        ..Default::default()
    });
    spec.constraints.diff_pairs.push(DiffPairRule {
        name: "LINK".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_nm: Some(um(150.0)),
        gap_nm: Some(um(150.0)),
        max_skew_nm: Some(um(500.0)),
        from_refdes: Some("J1".into()),
        to_refdes: Vec::new(),
        max_uncoupled_nm: Some(mm(15.0)),
        ..Default::default()
    });

    let mut ir = BoardIr::from_spec(&spec).unwrap();
    // DP_P: 3.0 mm stub (B6->A6) + 2.35 mm TP1 branch + flight J1->D1 = 14.5 mm, J1->U1 = 34.5 mm.
    let dp_stub = fcu_track("DP_P", 3.0, 12.9, 6.0, 12.9);
    let tp_branch = fcu_track("DP_P", 12.0, 12.65, 12.0, 15.0);
    ir.tracks.push(dp_stub.clone());
    ir.tracks.push(fcu_track("DP_P", 6.0, 12.9, 6.0, 12.65));
    ir.tracks.push(fcu_track("DP_P", 6.0, 12.65, 40.0, 12.65));
    ir.tracks.push(fcu_track("DP_P", 20.0, 12.65, 20.0, 12.9));
    ir.tracks.push(fcu_track("DP_P", 40.0, 12.65, 40.0, 12.9));
    ir.tracks.push(tp_branch.clone());
    // DP_N: 0.5 mm stub (B7->A7) + flight J1->D1 = 15.5 mm (+1.0 mm), J1->U1 = 35.5 mm (+1.0 mm).
    ir.tracks.push(fcu_track("DP_N", 5.5, 11.6, 6.0, 11.6));
    ir.tracks.push(fcu_track("DP_N", 6.0, 11.6, 6.0, 12.35));
    ir.tracks.push(fcu_track("DP_N", 6.0, 12.35, 40.0, 12.35));
    ir.tracks.push(fcu_track("DP_N", 20.0, 12.35, 20.0, 11.6));
    ir.tracks.push(fcu_track("DP_N", 40.0, 12.35, 40.0, 11.6));

    // Auto-discovery finds D1 and U1 (ignores single-net TP1) and identifies DP_N as longer despite DP_P having longer total wirelength.
    let before = check_board_drc(&ir);
    let skew_items: Vec<String> = before
        .violations
        .iter()
        .filter(|v| v.kind == ViolationKind::DiffPairSkew)
        .map(|v| {
            assert_eq!(v.net_a, "DP_N");
            assert_eq!(v.net_b, "DP_P");
            assert_eq!(v.measured_nm, mm(1.0));
            v.item_a.clone()
        })
        .collect();
    assert_eq!(
        skew_items,
        vec![
            "diff_pair:LINK:J1->D1".to_string(),
            "diff_pair:LINK:J1->U1".to_string()
        ]
    );

    // Explicit to_refdes = ["U1"] restricts DRC check to U1 only.
    let mut only_u1 = ir.clone();
    only_u1.constraints.diff_pairs[0].to_refdes = vec!["U1".into()];
    let u1_skews: Vec<String> = check_board_drc(&only_u1)
        .violations
        .into_iter()
        .filter(|v| v.kind == ViolationKind::DiffPairSkew)
        .map(|v| v.item_a)
        .collect();
    assert_eq!(u1_skews, vec!["diff_pair:LINK:J1->U1".to_string()]);

    // Tuning lengthens DP_P (not DP_N) without touching the bridge stub or TP1 branch.
    let dm_tracks_before: Vec<Track> = ir
        .tracks
        .iter()
        .filter(|t| t.net == "DP_N")
        .cloned()
        .collect();
    let rep = tune_match_groups(&mut ir, &TuneOptions::default());
    assert!(rep.ok, "multi-target diff_pair tune failed: {rep:?}");
    assert!(ir.tracks.contains(&dp_stub));
    assert!(ir.tracks.contains(&tp_branch));
    let dm_tracks_after: Vec<Track> = ir
        .tracks
        .iter()
        .filter(|t| t.net == "DP_N")
        .cloned()
        .collect();
    assert_eq!(
        dm_tracks_before, dm_tracks_after,
        "longer flight-length leg DP_N must not be lengthened"
    );
    let after = check_board_drc(&ir);
    assert!(
        after.passed,
        "post-tune multi-target DRC failed: {:?}",
        after.violations
    );
}

#[test]
fn diff_pair_flight_endpoints_serde_validation_and_subcircuit_expansion() {
    // Accepts both single-string and array forms of to_refdes on diff_pairs and match_groups.
    let toml_src = r#"
name = "dp_endpoints_serde"
size_nm = [40000000, 30000000]

[footprints.PAD2]
kind = "chip2_pin"
package = "0603"

[[placements]]
refdes = "J1"
footprint = "PAD2"
pos = { x = 5000000, y = 15000000 }
pin_nets = { "1" = "USB_P", "2" = "USB_N" }

[[placements]]
refdes = "U1"
footprint = "PAD2"
pos = { x = 35000000, y = 15000000 }
pin_nets = { "1" = "USB_P", "2" = "USB_N" }

[[constraints.diff_pairs]]
name = "USB_STR"
pos_net = "USB_P"
neg_net = "USB_N"
max_skew_nm = 1000000
from_refdes = "J1"
to_refdes = "U1"

[[constraints.match_groups]]
name = "MG_STR"
nets = ["USB_P", "USB_N"]
tolerance_nm = 500000
from_refdes = "J1"
to_refdes = "U1"
"#;
    let spec: BoardSpec = toml::from_str(toml_src).expect("parse single-string to_refdes");
    let ir = BoardIr::from_spec(&spec).expect("lower spec");
    assert_eq!(
        ir.constraints.diff_pairs[0].from_refdes.as_deref(),
        Some("J1")
    );
    assert_eq!(ir.constraints.diff_pairs[0].to_refdes, vec!["U1"]);
    assert_eq!(ir.constraints.match_groups[0].to_refdes, vec!["U1"]);

    // JSON and TOML round-trip preserve from_refdes and to_refdes.
    let json = serde_json::to_string(&ir).unwrap();
    let rt_json: BoardIr = serde_json::from_str(&json).unwrap();
    assert_eq!(rt_json.constraints.diff_pairs, ir.constraints.diff_pairs);
    let rt_toml_str = boardc::spec::render_spec_toml(&BoardSpec::from_ir(ir.clone())).unwrap();
    let rt_spec: BoardSpec = toml::from_str(&rt_toml_str).unwrap();
    assert_eq!(rt_spec.constraints.diff_pairs, spec.constraints.diff_pairs);

    // Omitted when unset (backwards-compatible serialization).
    let mut plain = ir.clone();
    plain.constraints.diff_pairs[0].from_refdes = None;
    plain.constraints.diff_pairs[0].to_refdes.clear();
    let plain_json = serde_json::to_string(&plain.constraints.diff_pairs[0]).unwrap();
    assert!(!plain_json.contains("from_refdes"));
    assert!(!plain_json.contains("to_refdes"));

    // Validation rejects to_refdes without from_refdes, empty/untrimmed, self-reference, and unknown refdes.
    let bad_cases: Vec<(Option<&str>, Vec<&str>, &str)> = vec![
        (None, vec!["U1"], "to_refdes without from_refdes"),
        (Some(""), vec![], "from_refdes"),
        (Some(" J1"), vec![], "from_refdes"),
        (Some("J1"), vec![""], "to_refdes"),
        (Some("J1"), vec![" U1"], "to_refdes"),
        (Some("J1"), vec!["J1"], "cannot contain from_refdes"),
        (Some("MISSING"), vec![], "unknown placement"),
        (Some("J1"), vec!["MISSING"], "unknown placement"),
    ];
    for (src, dsts, needle) in bad_cases {
        let mut s = spec.clone();
        s.constraints.diff_pairs[0].from_refdes = src.map(str::to_string);
        s.constraints.diff_pairs[0].to_refdes = dsts.into_iter().map(str::to_string).collect();
        let err = BoardIr::from_spec(&s).expect_err("expected validation failure");
        assert!(err.contains(needle), "expected '{needle}' in error: {err}");
    }

    // BoardIr JSON loader also enforces diff_pair endpoint validation.
    let tmp = std::env::temp_dir().join(format!("boardc_dp_val_{}.json", std::process::id()));
    let mut bad_ir = ir.clone();
    bad_ir.constraints.diff_pairs[0].from_refdes = Some("NO_SUCH_PART".into());
    fs::write(&tmp, serde_json::to_string(&bad_ir).unwrap()).unwrap();
    let load_err = boardc::spec::load_board_json(&tmp).expect_err("invalid IR must fail load");
    let _ = fs::remove_file(&tmp);
    assert!(load_err.contains("unknown placement"), "err: {load_err}");

    // Subcircuit expansion rewrites from_refdes and to_refdes with prefix and refdes_map.
    let sub_toml = r#"
name = "sub_dp_endpoints"
size_nm = [50000000, 40000000]

[footprints.PAD2]
kind = "chip2_pin"
package = "0603"

[subcircuits.usb_link]
ports = ["OUT_P", "OUT_N"]
[[subcircuits.usb_link.placements]]
refdes = "J1"
footprint = "PAD2"
pos = { x = 0, y = 0 }
pin_nets = { "1" = "OUT_P", "2" = "OUT_N" }
[[subcircuits.usb_link.placements]]
refdes = "D1"
footprint = "PAD2"
pos = { x = 5000000, y = 0 }
pin_nets = { "1" = "OUT_P", "2" = "OUT_N" }
[[subcircuits.usb_link.placements]]
refdes = "U1"
footprint = "PAD2"
pos = { x = 15000000, y = 0 }
pin_nets = { "1" = "OUT_P", "2" = "OUT_N" }
[[subcircuits.usb_link.constraints.diff_pairs]]
name = "HS"
pos_net = "OUT_P"
neg_net = "OUT_N"
max_skew_nm = 1000000
from_refdes = "J1"
to_refdes = ["D1", "U1"]

[[instances]]
subcircuit = "usb_link"
prefix = "CH1"
refdes_map = { J1 = "USB_CONN" }
ports = { OUT_P = "BUS_P", OUT_N = "BUS_N" }
pos = { x = 10000000, y = 20000000 }
"#;
    let sub_spec: BoardSpec = toml::from_str(sub_toml).unwrap();
    let sub_ir = BoardIr::from_spec(&sub_spec).unwrap();
    assert_eq!(sub_ir.constraints.diff_pairs.len(), 1);
    let dp = &sub_ir.constraints.diff_pairs[0];
    assert_eq!(dp.name, "CH1_HS");
    assert_eq!(dp.pos_net, "BUS_P");
    assert_eq!(dp.neg_net, "BUS_N");
    assert_eq!(dp.from_refdes.as_deref(), Some("USB_CONN"));
    assert_eq!(dp.to_refdes, vec!["CH1_D1", "CH1_U1"]);

    // Subcircuit validation rejects unknown local refdes in diff_pairs.
    let bad_sub = sub_toml.replace("to_refdes = [\"D1\", \"U1\"]", "to_refdes = [\"NOPE\"]");
    let bad_sub_spec: BoardSpec = toml::from_str(&bad_sub).unwrap();
    assert!(BoardIr::from_spec(&bad_sub_spec).is_err());
}

#[test]
fn nested_subcircuit_diff_pair_flight_endpoints() {
    let toml_src = r#"
name = "nested_sub_dp"
size_nm = [60000000, 40000000]

[footprints.PAD2]
kind = "chip2_pin"
package = "0603"

[subcircuits.rx_leaf]
ports = ["P", "N"]
[[subcircuits.rx_leaf.placements]]
refdes = "U1"
footprint = "PAD2"
pos = { x = 0, y = 0 }
pin_nets = { "1" = "P", "2" = "N" }

[subcircuits.channel]
ports = ["IN_P", "IN_N"]
[[subcircuits.channel.placements]]
refdes = "J1"
footprint = "PAD2"
pos = { x = 0, y = 0 }
pin_nets = { "1" = "IN_P", "2" = "IN_N" }
[[subcircuits.channel.instances]]
subcircuit = "rx_leaf"
prefix = "RX"
ports = { P = "IN_P", N = "IN_N" }
pos = { x = 10000000, y = 0 }
[[subcircuits.channel.instances]]
subcircuit = "rx_leaf"
prefix = "ALT"
refdes_map = { U1 = "ALT_MCU" }
ports = { P = "IN_P", N = "IN_N" }
pos = { x = 20000000, y = 0 }
[[subcircuits.channel.constraints.diff_pairs]]
name = "HS"
pos_net = "IN_P"
neg_net = "IN_N"
max_skew_nm = 500000
from_refdes = "J1"
to_refdes = ["RX_U1", "ALT_MCU"]
[[subcircuits.channel.constraints.match_groups]]
name = "MG"
nets = ["IN_P", "IN_N"]
tolerance_nm = 500000
from_refdes = "RX_U1"
to_refdes = ["ALT_MCU"]

[[instances]]
subcircuit = "channel"
prefix = "CH1"
refdes_map = { RX_U1 = "MAIN_RX" }
ports = { IN_P = "BUS_P", IN_N = "BUS_N" }
pos = { x = 10000000, y = 20000000 }
"#;
    let spec: BoardSpec = toml::from_str(toml_src).unwrap();
    let ir = BoardIr::from_spec(&spec).unwrap();
    assert_eq!(ir.constraints.diff_pairs.len(), 1);
    let dp = &ir.constraints.diff_pairs[0];
    assert_eq!(dp.name, "CH1_HS");
    assert_eq!(dp.from_refdes.as_deref(), Some("CH1_J1"));
    assert_eq!(dp.to_refdes, vec!["MAIN_RX", "CH1_ALT_MCU"]);
    assert_eq!(ir.constraints.match_groups.len(), 1);
    let mg = &ir.constraints.match_groups[0];
    assert_eq!(mg.name, "CH1_MG");
    assert_eq!(mg.from_refdes.as_deref(), Some("MAIN_RX"));
    assert_eq!(mg.to_refdes, vec!["CH1_ALT_MCU"]);

    // Unknown child refdes in a parent subcircuit with child instances still errors during expansion.
    let bad_unknown = toml_src.replace(
        "to_refdes = [\"RX_U1\", \"ALT_MCU\"]",
        "to_refdes = [\"RX_U1\", \"MISSING\"]",
    );
    let err = BoardIr::from_spec(&toml::from_str(&bad_unknown).unwrap()).unwrap_err();
    assert!(err.contains("unknown local placement"), "err: {err}");

    // Syntax and self-reference checks still reject invalid endpoints up front.
    let bad_self = toml_src.replace(
        "to_refdes = [\"RX_U1\", \"ALT_MCU\"]",
        "to_refdes = [\"J1\"]",
    );
    let self_err = BoardIr::from_spec(&toml::from_str(&bad_self).unwrap()).unwrap_err();
    assert!(
        self_err.contains("cannot contain from_refdes"),
        "err: {self_err}"
    );
}

#[test]
fn diff_pair_and_reversed_match_group_cotune_cleanly() {
    let mut spec = base_spec("dp_mg_reversed_cotune", 40.0, 35.0);
    spec.footprints.insert(
        "CONN3".into(),
        smd_footprint(
            &[("1", 0.0, 0.0), ("2", 0.0, 6.0), ("3", 0.0, 12.0)],
            (-0.4, -0.4, 0.4, 12.4),
        ),
    );
    let pins: BTreeMap<String, String> = [
        ("1".into(), "DP_P".into()),
        ("2".into(), "DP_N".into()),
        ("3".into(), "CLK".into()),
    ]
    .into_iter()
    .collect();
    spec.placements.push(Placement {
        refdes: "J1".into(),
        footprint: "CONN3".into(),
        pos: Pt::new(mm(6.0), mm(6.0)),
        pin_nets: pins.clone(),
        ..Default::default()
    });
    spec.placements.push(Placement {
        refdes: "U1".into(),
        footprint: "CONN3".into(),
        pos: Pt::new(mm(24.0), mm(6.0)),
        pin_nets: pins,
        ..Default::default()
    });
    spec.constraints.diff_pairs.push(DiffPairRule {
        name: "DP".into(),
        pos_net: "DP_P".into(),
        neg_net: "DP_N".into(),
        width_nm: Some(um(150.0)),
        gap_nm: Some(um(150.0)),
        max_skew_nm: Some(um(500.0)),
        max_uncoupled_nm: Some(mm(50.0)),
        from_refdes: Some("J1".into()),
        to_refdes: vec!["U1".into()],
        ..Default::default()
    });
    spec.constraints.match_groups.push(MatchGroupRule {
        name: "BUS".into(),
        nets: vec!["DP_N".into(), "CLK".into()],
        tolerance_nm: um(500.0),
        target_nm: None,
        from_refdes: Some("U1".into()),
        to_refdes: vec!["J1".into()],
    });

    let mut ir = BoardIr::from_spec(&spec).unwrap();
    // DP_P = 18 mm, DP_N = 21 mm, CLK = 24 mm between J1 and U1.
    ir.tracks.push(fcu_track("DP_P", 6.0, 6.0, 24.0, 6.0));
    ir.tracks.push(fcu_track("DP_N", 6.0, 12.0, 6.0, 13.5));
    ir.tracks.push(fcu_track("DP_N", 6.0, 13.5, 24.0, 13.5));
    ir.tracks.push(fcu_track("DP_N", 24.0, 13.5, 24.0, 12.0));
    ir.tracks.push(fcu_track("CLK", 6.0, 18.0, 6.0, 21.0));
    ir.tracks.push(fcu_track("CLK", 6.0, 21.0, 24.0, 21.0));
    ir.tracks.push(fcu_track("CLK", 24.0, 21.0, 24.0, 18.0));

    let before = check_board_drc(&ir);
    assert!(
        before
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::DiffPairSkew)
    );
    assert!(
        before
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::MatchGroup)
    );

    let rep = tune_match_groups(&mut ir, &TuneOptions::default());
    assert!(rep.ok, "reversed-endpoint co-tuning failed: {rep:?}");
    let after = check_board_drc(&ir);
    assert!(after.passed, "post-tune DRC failed: {:?}", after.violations);
}
