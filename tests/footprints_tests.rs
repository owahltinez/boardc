use std::collections::BTreeMap;
use std::fs;
use std::path::PathBuf;

use boardc::drc::{ViolationKind, check_board_drc};
use boardc::erc::check_board_erc;
use boardc::fab::render_ipc356;
use boardc::footprints::{
    BgaOptions, bga, bga_with_options, chip_2pin, fiducial, lqfp, mounting_hole, pin_header,
    pin_header_grid, qfn, segment_ep_paste, soic, sot23,
};
use boardc::geom::{pad_to_world_shape, point_in_polygon, point_to_polygon_edge_dist};
use boardc::ir::{
    AutoRefdes, BBoxNm, BoardIr, BoardSpec, DesignRules, FabConfig, FootprintSpec, Graphic,
    KeepoutKind, PadKind, PadShape, PinType, Placement, PourSpec, Pt, Side, mm, um,
};
use boardc::kicad_export::{render_kicad_pcb, render_kicad_pro};
use boardc::kicad_io::parse_kicad_pcb;
use boardc::pipeline::{BuildOptions, compile_board};
use boardc::route::{RouteOptions, route_board_ir};
use boardc::verify::verify_fab_outputs;
use boardc::zones::fill_zones;

fn check_pin1_dot(fp: &boardc::ir::FootprintDef, min_copper_clear_nm: f64) {
    let cy = BBoxNm::from_pts(&fp.courtyard);
    let (dot_center, dot_r) = fp
        .graphics
        .iter()
        .find_map(|g| match g {
            Graphic::Circle {
                layer,
                center,
                radius,
                fill: true,
                ..
            } if layer == "F.Silk" => Some((*center, *radius)),
            _ => None,
        })
        .expect("expected F.Silk pin-1 dot");
    assert!(
        dot_center.x - dot_r >= cy.min_x
            && dot_center.x + dot_r <= cy.max_x
            && dot_center.y - dot_r >= cy.min_y
            && dot_center.y + dot_r <= cy.max_y,
        "{} pin-1 dot {:?} r={} outside courtyard {:?}",
        fp.name,
        dot_center,
        dot_r,
        cy
    );
    let origin = Placement::default();
    for pad in &fp.pads {
        let clearance = pad_to_world_shape(pad, &origin, 16).dist_to_circle(dot_center, dot_r);
        assert!(
            clearance >= min_copper_clear_nm,
            "{} pin-1 dot clears pad {} by {clearance:.1} nm < {min_copper_clear_nm} nm",
            fp.name,
            pad.name
        );
    }
}

fn test_dir(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("boardc_fp_{name}_{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

#[test]
fn backwards_compatible_existing_footprints_and_large_chips() {
    // Existing 0201..0805 must stay bit-for-bit identical in pad coordinates and sizes.
    let c0402 = chip_2pin("0402").unwrap();
    assert_eq!(c0402.name, "C_0402");
    assert_eq!(c0402.pads[0].pos, Pt::new(-480_000, 0));
    assert_eq!(c0402.pads[1].pos, Pt::new(480_000, 0));
    assert_eq!(
        c0402.pads[0].shape,
        PadShape::RoundRect {
            width: 500_000,
            height: 560_000,
            corner_radius: 62_500
        }
    );

    let c0805 = chip_2pin("0805").unwrap();
    assert_eq!(c0805.pads[0].pos, Pt::new(-950_000, 0));
    assert_eq!(c0805.pads[1].pos, Pt::new(950_000, 0));

    // Existing bga, qfn, sot23, and 1-row pin_header remain backwards compatible.
    assert_eq!(bga(2, 2, mm(0.8), mm(0.4)).unwrap().pads.len(), 4);
    assert_eq!(qfn(4, mm(0.5), mm(3.0), mm(1.5)).unwrap().pads.len(), 17);
    assert_eq!(sot23(5).unwrap().pads.len(), 5);
    let hdr1 = pin_header(4, mm(2.54)).unwrap();
    assert_eq!(hdr1.name, "PinHeader_1x04_P2.54mm");
    assert_eq!(hdr1.pads.len(), 4);
    assert_eq!(hdr1.pads[0].pos, Pt::new(0, 0));
    assert_eq!(hdr1.pads[3].pos, Pt::new(0, -3 * mm(2.54)));

    // New 1206, 1210, 2010, 2512 packages.
    for pkg in ["1206", "1210", "2010", "2512"] {
        let fp = chip_2pin(pkg).unwrap();
        assert_eq!(fp.name, format!("C_{pkg}"));
        assert_eq!(fp.pads.len(), 2);
        assert_eq!(fp.pads[0].name, "1");
        assert_eq!(fp.pads[1].name, "2");
        assert_eq!(fp.pads[0].pos.x, -fp.pads[1].pos.x);
        assert_eq!(fp.pads[0].pos.y, 0);
        assert_eq!(fp.courtyard.len(), 4);
    }
    assert!(chip_2pin("1812").is_err());
}

#[test]
fn soic_geometry_ccw_pin_order_and_exposed_pad() {
    let s8 = soic(8, mm(1.27), mm(3.9), mm(6.0), 0, 0).unwrap();
    assert_eq!(s8.name, "SOIC-8_P1.27mm");
    assert_eq!(s8.pads.len(), 8);
    // Left column: 1..=4 top->bottom; Right column: 5..=8 bottom->top (CCW).
    let cx = s8.pads[0].pos.x.abs();
    assert!(cx > mm(1.95) && cx < mm(3.0));
    for i in 0..4 {
        assert_eq!(s8.pads[i].name, (i + 1).to_string());
        assert_eq!(s8.pads[i].pos.x, -cx);
        assert_eq!(s8.pads[4 + i].name, (5 + i).to_string());
        assert_eq!(s8.pads[4 + i].pos.x, cx);
    }
    assert!(s8.pads[0].pos.y > s8.pads[1].pos.y);
    assert!(s8.pads[2].pos.y > s8.pads[3].pos.y);
    assert_eq!(s8.pads[3].pos.y, s8.pads[4].pos.y);
    assert_eq!(s8.pads[0].pos.y, s8.pads[7].pos.y);

    // HTSSOP-20 with centered exposed pad.
    let tssop20 = soic(20, mm(0.65), mm(4.4), mm(6.4), mm(2.4), mm(3.5)).unwrap();
    assert_eq!(tssop20.pads.len(), 21);
    let ep = tssop20.pads.last().unwrap();
    assert_eq!(ep.name, "EP");
    assert_eq!(ep.pos, Pt::new(0, 0));
    assert_eq!(
        ep.shape,
        PadShape::Rect {
            width: mm(2.4),
            height: mm(3.5)
        }
    );
}

#[test]
fn lqfp_geometry_ccw_pin_order_and_exposed_pad() {
    let q48 = lqfp(12, mm(0.5), mm(7.0), mm(9.0), 0).unwrap();
    assert_eq!(q48.name, "LQFP-48_7.00mm");
    assert_eq!(q48.pads.len(), 48);
    // CCW: 1..=12 Left (top->bot), 13..=24 Bottom (L->R), 25..=36 Right (bot->top), 37..=48 Top (R->L).
    assert!(q48.pads[0].pos.x < 0 && q48.pads[0].pos.y > 0);
    assert!(q48.pads[11].pos.x < 0 && q48.pads[11].pos.y < 0);
    assert!(q48.pads[12].pos.x < 0 && q48.pads[12].pos.y < 0);
    assert!(q48.pads[23].pos.x > 0 && q48.pads[23].pos.y < 0);
    assert!(q48.pads[24].pos.x > 0 && q48.pads[24].pos.y < 0);
    assert!(q48.pads[35].pos.x > 0 && q48.pads[35].pos.y > 0);
    assert!(q48.pads[36].pos.x > 0 && q48.pads[36].pos.y > 0);
    assert!(q48.pads[47].pos.x < 0 && q48.pads[47].pos.y > 0);
    assert_eq!(q48.pads[0].pos.x, q48.pads[11].pos.x);
    assert_eq!(q48.pads[12].pos.y, q48.pads[23].pos.y);

    let q32_ep = lqfp(8, mm(0.5), mm(5.0), mm(7.0), mm(3.2)).unwrap();
    assert_eq!(q32_ep.pads.len(), 33);
    assert_eq!(q32_ep.pads[32].name, "EP");
    assert_eq!(q32_ep.pads[32].pos, Pt::new(0, 0));
}

#[test]
fn pin_header_multi_row_alternating_numbering_and_custom_row_pitch() {
    let hdr2 = pin_header_grid(2, 3, mm(2.54), None).unwrap();
    assert_eq!(hdr2.name, "PinHeader_2x03_P2.54mm");
    assert_eq!(hdr2.pads.len(), 6);
    assert!(matches!(hdr2.pads[0].shape, PadShape::RoundRect { .. }));
    for p in &hdr2.pads[1..] {
        assert!(matches!(p.shape, PadShape::Circle { .. }));
    }
    let expected = [
        ("1", Pt::new(0, 0)),
        ("2", Pt::new(mm(2.54), 0)),
        ("3", Pt::new(0, -mm(2.54))),
        ("4", Pt::new(mm(2.54), -mm(2.54))),
        ("5", Pt::new(0, -2 * mm(2.54))),
        ("6", Pt::new(mm(2.54), -2 * mm(2.54))),
    ];
    for (pad, (name, pos)) in hdr2.pads.iter().zip(expected) {
        assert_eq!(pad.name, name);
        assert_eq!(pad.pos, pos);
    }

    // Custom row pitch (e.g. 2.54mm pin pitch, 5.08mm row pitch).
    let wide = pin_header_grid(2, 2, mm(2.54), Some(mm(5.08))).unwrap();
    assert_eq!(wide.pads[1].pos, Pt::new(mm(5.08), 0));
    assert_eq!(wide.pads[3].pos, Pt::new(mm(5.08), -mm(2.54)));

    // Tight 1.27mm 2-row header still satisfies clearance and annular ring.
    let fine = pin_header_grid(2, 4, mm(1.27), None).unwrap();
    let drill = fine.pads[0].drill_nm.unwrap();
    let dia = match fine.pads[1].shape {
        PadShape::Circle { diameter } => diameter,
        _ => panic!("expected circle on pin 2"),
    };
    assert!((dia - drill) / 2 >= um(100.0));
    assert!(mm(1.27) - dia >= um(150.0));
}

#[test]
fn mounting_hole_and_fiducial_contracts() {
    // Unplated NPTH mounting hole with keepout ring.
    let npth = mounting_hole(mm(3.2), None, Some(mm(6.5))).unwrap();
    assert_eq!(npth.pads.len(), 1);
    assert_eq!(npth.pads[0].name, "");
    assert_eq!(npth.pads[0].kind, PadKind::Npth);
    assert_eq!(npth.pads[0].layers, vec!["*.Mask"]);
    assert_eq!(npth.pads[0].drill_nm, Some(mm(3.2)));
    assert_eq!(npth.keepouts.len(), 1);
    assert_eq!(npth.keepouts[0].layers, vec!["*.Cu"]);
    assert_eq!(
        npth.keepouts[0].kind,
        KeepoutKind::Custom {
            tracks: true,
            vias: true,
            copper: true,
            placement: true
        }
    );
    assert_eq!(npth.keepouts[0].poly.len(), 24);

    // Plated THT mounting hole without keepout.
    let pth = mounting_hole(mm(3.2), Some(mm(5.6)), None).unwrap();
    assert_eq!(pth.pads[0].name, "1");
    assert_eq!(pth.pads[0].kind, PadKind::Tht);
    assert_eq!(pth.pads[0].layers, vec!["*.Cu", "*.Mask"]);
    assert!(pth.keepouts.is_empty());

    // Fiducial: copper disc, mask opening, NO paste, F.Cu copper/routing keepout.
    let fid = fiducial(mm(1.0), mm(2.0)).unwrap();
    assert_eq!(fid.pads.len(), 1);
    assert_eq!(fid.pads[0].name, "");
    assert_eq!(fid.pads[0].kind, PadKind::Smd);
    assert_eq!(fid.pads[0].shape, PadShape::Circle { diameter: mm(1.0) });
    assert_eq!(fid.pads[0].layers, vec!["F.Cu", "F.Mask"]);
    assert!(!fid.pads[0].layers.iter().any(|l| l.contains("Paste")));
    assert_eq!(fid.pads[0].mask_margin_nm, Some(mm(0.5)));
    assert_eq!(fid.keepouts.len(), 1);
    assert_eq!(fid.keepouts[0].layers, vec!["F.Cu"]);
    assert_eq!(fid.keepouts[0].poly.len(), 24);
    assert!(matches!(
        fid.graphics[0],
        Graphic::Circle {
            radius,
            fill: false,
            ..
        } if radius == mm(1.0)
    ));
}

#[test]
fn invalid_dimensions_and_unknown_fields_rejected() {
    // SOIC rejections.
    assert!(soic(7, mm(1.27), mm(3.9), mm(6.0), 0, 0).is_err());
    assert!(soic(0, mm(1.27), mm(3.9), mm(6.0), 0, 0).is_err());
    assert!(soic(8, 0, mm(3.9), mm(6.0), 0, 0).is_err());
    assert!(soic(8, um(150.0), mm(3.9), mm(6.0), 0, 0).is_err());
    assert!(soic(8, mm(1.27), mm(6.0), mm(6.0), 0, 0).is_err());
    assert!(soic(8, mm(1.27), mm(3.9), mm(6.0), mm(2.0), 0).is_err());
    assert!(soic(8, mm(1.27), mm(3.9), mm(6.0), mm(4.0), mm(2.0)).is_err());
    assert!(soic(2, mm(1.27), mm(0.3), mm(0.8), 0, 0).is_err());

    // LQFP rejections.
    assert!(lqfp(0, mm(0.5), mm(7.0), mm(9.0), 0).is_err());
    assert!(lqfp(12, mm(0.5), mm(9.0), mm(9.0), 0).is_err());
    assert!(lqfp(20, mm(0.5), mm(7.0), mm(9.0), 0).is_err());
    assert!(lqfp(12, mm(0.5), mm(7.0), mm(9.0), mm(7.0)).is_err());

    // Pin header rejections.
    assert!(pin_header_grid(0, 4, mm(2.54), None).is_err());
    assert!(pin_header_grid(2, 0, mm(2.54), None).is_err());
    assert!(pin_header_grid(2, 4, 0, None).is_err());
    assert!(pin_header_grid(2, 4, mm(2.54), Some(0)).is_err());
    assert!(pin_header_grid(2, 4, mm(0.5), None).is_err());

    // Mounting hole & fiducial rejections.
    assert!(mounting_hole(0, None, None).is_err());
    assert!(mounting_hole(mm(3.0), Some(mm(3.0)), None).is_err());
    assert!(mounting_hole(mm(3.0), Some(mm(5.0)), Some(mm(4.5))).is_err());
    assert!(mounting_hole(mm(3.0), None, Some(mm(2.5))).is_err());
    assert!(fiducial(0, mm(2.0)).is_err());
    assert!(fiducial(mm(1.0), mm(1.0)).is_err());

    // deny_unknown_fields on FootprintSpec.
    let bad_toml = r#"
name = "bad_field"
size_nm = [20000000, 20000000]
[footprints.FID]
kind = "fiducial"
bogus = 123
"#;
    assert!(toml::from_str::<BoardSpec>(bad_toml).is_err());
}

#[test]
fn spec_toml_json_pin_aliases_pin_types_and_backwards_compat_parsing() {
    let toml_spec = r#"
name = "spec_roundtrip"
size_nm = [80000000, 60000000]

[footprints.R1206]
kind = "chip2_pin"
package = "1206"
pin_names = { A = "1", B = "2" }
pin_types = { A = "passive", B = "passive" }

[footprints.U_SOIC]
kind = "soic"
pins = 8
pitch_nm = 1270000
body_width_nm = 3900000
lead_span_nm = 6000000
ep_width_nm = 2000000
ep_height_nm = 2400000
pin_names = { VIN = "1", GND = "EP" }
pin_types = { VIN = "power_in", GND = "power_in" }

[footprints.U_LQFP]
kind = "lqfp"
pins_per_side = 8
pitch_nm = 500000
body_nm = 5000000
lead_span_nm = 7000000
pin_names = { VDD = "1", VSS = "2" }
pin_types = { VDD = "power_in", VSS = "power_in" }

[footprints.J_LEGACY]
kind = "pin_header"
pins = 3
pitch_nm = 2540000

[footprints.J_DUAL]
kind = "pin_header"
pins = 3
rows = 2
pitch_nm = 2540000
row_pitch_nm = 2540000
pin_names = { V5 = "1", GND = "2" }
pin_types = { V5 = "power_out", GND = "power_out" }

[footprints.MH_PTH]
kind = "mounting_hole"
drill_nm = 3200000
pad_dia_nm = 5600000
pin_names = { SHIELD = "1" }
pin_types = { SHIELD = "passive" }

[footprints.MH_NPTH]
kind = "mounting_hole"
drill_nm = 3200000
keepout_dia_nm = 6500000

[footprints.FID_DEF]
kind = "fiducial"

[footprints.FID_CUST]
kind = "fiducial"
pad_dia_nm = 1500000
mask_dia_nm = 3000000
"#;
    let parsed: BoardSpec = toml::from_str(toml_spec).expect("parse TOML");
    let json = serde_json::to_string(&parsed).expect("serialize JSON");
    let rt_json: BoardSpec = serde_json::from_str(&json).expect("deserialize JSON");
    assert_eq!(parsed, rt_json);
    let toml_out = toml::to_string(&parsed).expect("serialize TOML");
    let rt_toml: BoardSpec = toml::from_str(&toml_out).expect("re-parse TOML");
    assert_eq!(parsed, rt_toml);

    let ir = BoardIr::from_spec(&parsed).expect("BoardIr::from_spec");
    assert_eq!(ir.footprints["J_LEGACY"].pads.len(), 3);
    assert_eq!(ir.footprints["J_DUAL"].pads.len(), 6);
    assert_eq!(
        ir.footprints["FID_DEF"].pads[0].mask_margin_nm,
        Some(500_000)
    );
    assert_eq!(
        ir.footprints["FID_CUST"].pads[0].mask_margin_nm,
        Some(750_000)
    );
    assert_eq!(ir.footprints["U_SOIC"].pin_types["EP"], PinType::PowerIn);
    assert_eq!(ir.footprints["MH_PTH"].pin_types["1"], PinType::Passive);
}

#[test]
fn end_to_end_drc_erc_zones_route_fab_and_verify_all_new_footprints() {
    let toml_spec = r#"
name = "all_new_footprints_e2e"
size_nm = [80000000, 60000000]

[[layers]]
name = "F.Cu"
kind = "signal"
side = "top"

[[layers]]
name = "B.Cu"
kind = "signal"
side = "bottom"

[rules]
silk_to_mask_nm = 150000
mask_to_copper_nm = 50000

[footprints.C_1206]
kind = "chip2_pin"
package = "1206"
pin_types = { "1" = "passive", "2" = "passive" }

[footprints.C_1210]
kind = "chip2_pin"
package = "1210"
pin_types = { "1" = "passive", "2" = "passive" }

[footprints.R_2010]
kind = "chip2_pin"
package = "2010"
pin_types = { "1" = "passive", "2" = "passive" }

[footprints.R_2512]
kind = "chip2_pin"
package = "2512"
pin_types = { "1" = "passive", "2" = "passive" }

[footprints.U_SOIC8]
kind = "soic"
pins = 8
pitch_nm = 1270000
body_width_nm = 3900000
lead_span_nm = 6000000
ep_width_nm = 2000000
ep_height_nm = 2400000

[footprints.U_LQFP32]
kind = "lqfp"
pins_per_side = 8
pitch_nm = 800000
body_nm = 7000000
lead_span_nm = 9000000
ep_nm = 3600000

[footprints.J_2X3]
kind = "pin_header"
pins = 3
rows = 2
pitch_nm = 2540000
row_pitch_nm = 2540000

[footprints.MH_NPTH]
kind = "mounting_hole"
drill_nm = 3200000
keepout_dia_nm = 6500000

[footprints.MH_PTH]
kind = "mounting_hole"
drill_nm = 3200000
pad_dia_nm = 5600000

[footprints.FID]
kind = "fiducial"

[nets.VCC]
power_driven = true
pins = ["J1.1", "U1.1", "U2.1", "C1.1", "C2.1"]

[nets.GND]
power_driven = true
pins = ["J1.2", "U1.EP", "U2.EP", "C1.2", "C2.2", "H2.1"]

[nets.SIG1]
pins = ["J1.3", "R1.1", "U1.2"]

[nets.SIG2]
pins = ["R1.2", "R2.1", "U2.2"]

[nets.SIG3]
pins = ["R2.2", "J1.4"]

[[placements]]
refdes = "J1"
footprint = "J_2X3"
pos = { x = 12000000, y = 30000000 }
pin_types = { "1" = "power_out", "2" = "power_out", "3" = "out", "4" = "in" }

[[placements]]
refdes = "U1"
footprint = "U_SOIC8"
pos = { x = 30000000, y = 32000000 }
pin_types = { "1" = "power_in", "2" = "in", "EP" = "power_in" }

[[placements]]
refdes = "U2"
footprint = "U_LQFP32"
pos = { x = 54000000, y = 32000000 }
pin_types = { "1" = "power_in", "2" = "bidir", "EP" = "power_in" }

[[placements]]
refdes = "C1"
footprint = "C_1206"
pos = { x = 22000000, y = 46000000 }

[[placements]]
refdes = "C2"
footprint = "C_1210"
pos = { x = 35000000, y = 46000000 }

[[placements]]
refdes = "R1"
footprint = "R_2010"
pos = { x = 48000000, y = 46000000 }

[[placements]]
refdes = "R2"
footprint = "R_2512"
pos = { x = 62000000, y = 46000000 }

[[placements]]
refdes = "H1"
footprint = "MH_NPTH"
pos = { x = 8000000, y = 10000000 }

[[placements]]
refdes = "H2"
footprint = "MH_PTH"
pos = { x = 72000000, y = 10000000 }

[[placements]]
refdes = "FID1"
footprint = "FID"
pos = { x = 8000000, y = 52000000 }

[[placements]]
refdes = "FID2"
footprint = "FID"
pos = { x = 72000000, y = 52000000 }
side = "bottom"

[[pours]]
name = "GND_TOP"
net = "GND"
layer = "F.Cu"
outline = [
    { x = 1000000, y = 1000000 },
    { x = 79000000, y = 1000000 },
    { x = 79000000, y = 59000000 },
    { x = 1000000, y = 59000000 },
]

[[pours]]
name = "GND_BOT"
net = "GND"
layer = "B.Cu"
outline = [
    { x = 1000000, y = 1000000 },
    { x = 79000000, y = 1000000 },
    { x = 79000000, y = 59000000 },
    { x = 1000000, y = 59000000 },
]
"#;

    let spec: BoardSpec = toml::from_str(toml_spec).expect("parse e2e spec");
    let board = BoardIr::from_spec(&spec).expect("from_spec e2e");

    let erc = check_board_erc(&board);
    assert!(
        erc.passed,
        "expected 0 ERC violations, got {:?}",
        erc.violations
    );

    // Check pre-route DRC with silk_to_mask = 150um and mask_to_copper = 50um (ignoring opens).
    let pre_drc: Vec<_> = check_board_drc(&board)
        .violations
        .into_iter()
        .filter(|v| {
            !matches!(
                v.kind,
                ViolationKind::OpenNet | ViolationKind::TrackDangling | ViolationKind::ViaDangling
            )
        })
        .collect();
    assert!(
        pre_drc.is_empty(),
        "unexpected footprint DRC violations: {pre_drc:?}"
    );

    let out_dir = test_dir("e2e");
    let report = compile_board(
        board,
        &BuildOptions {
            out_dir: Some(out_dir.clone()),
            use_cache: false,
            ..Default::default()
        },
    )
    .expect("compile_board");
    assert!(
        report.drc.violations.is_empty(),
        "expected 0 DRC violations, got {:?}",
        report.drc.violations
    );
    let compiled = report.board;
    let post_erc = check_board_erc(&compiled);
    assert!(
        post_erc.passed,
        "post-compile ERC failed: {:?}",
        post_erc.violations
    );

    // Verify pours cleared fiducial optical zones (FID1 on F.Cu, FID2 on B.Cu) and H1 keepout.
    let pour_clears_disc = |pour: &boardc::ir::FilledPour, center: Pt, radius_nm: i64| {
        for poly in &pour.polys {
            if point_in_polygon(center, &poly.outer) {
                let in_hole = poly.holes.iter().any(|h| {
                    point_in_polygon(center, h)
                        && point_to_polygon_edge_dist(center, h) >= radius_nm as f64
                });
                assert!(
                    in_hole,
                    "pour on {} did not clear disc at ({}, {}) r={radius_nm}",
                    pour.layer, center.x, center.y
                );
            }
        }
    };
    for pour in &compiled.filled_pours {
        if pour.layer == "F.Cu" {
            pour_clears_disc(pour, Pt::new(mm(8.0), mm(52.0)), mm(1.0));
            pour_clears_disc(pour, Pt::new(mm(8.0), mm(10.0)), mm(3.25));
        } else if pour.layer == "B.Cu" {
            pour_clears_disc(pour, Pt::new(mm(72.0), mm(52.0)), mm(1.0));
        }
    }

    let fab_dir = out_dir.join("fab");
    let vr = verify_fab_outputs(&compiled, &fab_dir).expect("verify_fab_outputs");
    assert!(vr.passed, "fab verification failed: {:?}", vr.errors);
    assert_eq!(vr.drills.npth_expected, 1);
    assert_eq!(vr.drills.npth_matched, 1);

    // Ensure fiducial coordinates appear in F_Mask.gts (2mm opening) and NOT in F_Paste.gtp.
    let mask_top = fs::read_to_string(fab_dir.join("F_Mask.gts")).unwrap();
    assert!(
        mask_top.contains("X8000000Y52000000"),
        "expected fiducial mask opening in F_Mask.gts: {mask_top}"
    );
    let paste_top = fs::read_to_string(fab_dir.join("F_Paste.gtp")).unwrap();
    assert!(
        !paste_top.contains("X8000000Y52000000"),
        "fiducial must not emit solder paste: {paste_top}"
    );
    let _ = fs::remove_dir_all(&out_dir);
}

#[test]
fn standalone_silk_to_mask_check_across_all_new_footprints() {
    let mut footprints = BTreeMap::new();
    for pkg in ["1206", "1210", "2010", "2512"] {
        footprints.insert(
            format!("C_{pkg}"),
            FootprintSpec::Chip2Pin {
                package: pkg.into(),
                pin_types: BTreeMap::new(),
                pin_names: BTreeMap::new(),
                height_nm: None,
                cpl_offset_nm: None,
                via_at_smd: None,
            },
        );
    }
    footprints.insert(
        "SOIC8".into(),
        FootprintSpec::Soic {
            pins: 8,
            pitch_nm: mm(1.27),
            body_width_nm: mm(3.9),
            lead_span_nm: mm(6.0),
            ep_width_nm: 0,
            ep_height_nm: 0,
            ep_paste_grid: None,
            ep_paste_ratio: None,
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
        },
    );
    footprints.insert(
        "TSSOP16_EP".into(),
        FootprintSpec::Soic {
            pins: 16,
            pitch_nm: mm(0.65),
            body_width_nm: mm(4.4),
            lead_span_nm: mm(6.4),
            ep_width_nm: mm(2.4),
            ep_height_nm: mm(3.5),
            ep_paste_grid: None,
            ep_paste_ratio: None,
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
        },
    );
    footprints.insert(
        "LQFP48".into(),
        FootprintSpec::Lqfp {
            pins_per_side: 12,
            pitch_nm: mm(0.5),
            body_nm: mm(7.0),
            lead_span_nm: mm(9.0),
            ep_nm: 0,
            ep_paste_grid: None,
            ep_paste_ratio: None,
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    footprints.insert(
        "HDR_FINE".into(),
        FootprintSpec::PinHeader {
            pins: 4,
            rows: 2,
            pitch_nm: mm(1.27),
            row_pitch_nm: None,
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );

    let placements: Vec<Placement> = footprints
        .keys()
        .enumerate()
        .map(|(i, fp)| Placement {
            refdes: format!("U{}", i + 1),
            footprint: fp.clone(),
            pos: Pt::new(mm(15.0 + (i as f64) * 16.0), mm(20.0)),
            ..Default::default()
        })
        .collect();

    let spec = BoardSpec {
        name: "silk_check".into(),
        size_nm: Some([mm(150.0), mm(40.0)]),
        footprints,
        placements,
        rules: DesignRules {
            silk_to_mask_nm: Some(um(150.0)),
            mask_to_copper_nm: Some(um(50.0)),
            ..Default::default()
        },
        ..Default::default()
    };
    let board = BoardIr::from_spec(&spec).unwrap();
    let report = check_board_drc(&board);
    assert!(
        report.violations.is_empty(),
        "expected zero DRC/silk-to-mask violations, got {:?}",
        report.violations
    );
}

#[test]
fn plated_mounting_hole_with_keepout_routes_pours_and_blocks_other_parts() {
    let mh = mounting_hole(mm(3.2), Some(mm(5.6)), Some(mm(7.5))).unwrap();
    assert_eq!(mh.keepouts.len(), 1);
    assert_eq!(mh.keepouts[0].kind, KeepoutKind::Placement);
    assert_eq!(mh.keepouts[0].layers, vec!["*.Cu"]);

    let mut footprints = BTreeMap::new();
    footprints.insert(
        "MH_PTH".into(),
        FootprintSpec::MountingHole {
            drill_nm: mm(3.2),
            pad_dia_nm: Some(mm(5.6)),
            keepout_dia_nm: Some(mm(7.5)),
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    footprints.insert(
        "C_0603".into(),
        FootprintSpec::Chip2Pin {
            package: "0603".into(),
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );

    let mut nets = BTreeMap::new();
    nets.insert(
        "GND".into(),
        boardc::ir::NetDef {
            name: "GND".into(),
            power_driven: true,
            pins: vec![("H1".into(), "1".into()), ("C1".into(), "1".into())],
            ..Default::default()
        },
    );

    let spec = BoardSpec {
        name: "pth_keepout".into(),
        size_nm: Some([mm(40.0), mm(30.0)]),
        footprints,
        placements: vec![
            Placement {
                refdes: "H1".into(),
                footprint: "MH_PTH".into(),
                pos: Pt::new(mm(15.0), mm(15.0)),
                ..Default::default()
            },
            Placement {
                refdes: "C1".into(),
                footprint: "C_0603".into(),
                pos: Pt::new(mm(30.0), mm(15.0)),
                ..Default::default()
            },
        ],
        nets,
        pours: vec![PourSpec {
            name: "GND_TOP".into(),
            net: "GND".into(),
            layer: "F.Cu".into(),
            outline: vec![
                Pt::new(mm(2.0), mm(2.0)),
                Pt::new(mm(38.0), mm(2.0)),
                Pt::new(mm(38.0), mm(28.0)),
                Pt::new(mm(2.0), mm(28.0)),
            ],
            ..Default::default()
        }],
        ..Default::default()
    };

    let mut board = BoardIr::from_spec(&spec).unwrap();
    fill_zones(&mut board);
    route_board_ir(&mut board, &RouteOptions::default()).unwrap();
    let drc = check_board_drc(&board);
    assert!(
        drc.violations.is_empty(),
        "expected 0 DRC violations on GND-wired plated mounting hole with keepout, got {:?}",
        drc.violations
    );
    assert!(
        board.filled_pours[0]
            .polys
            .iter()
            .any(|p| point_in_polygon(Pt::new(mm(15.0), mm(15.0)), &p.outer)),
        "GND pour must connect to H1 pad 1"
    );

    // Placing another component on the opposite side inside keepout_dia_nm triggers Keepout.
    let mut blocked = board.clone();
    blocked.placements.push(Placement {
        refdes: "C2".into(),
        footprint: "C_0603".into(),
        pos: Pt::new(mm(18.0), mm(15.0)),
        side: Side::Bottom,
        ..Default::default()
    });
    let rep_bot = check_board_drc(&blocked);
    assert!(
        rep_bot
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::Keepout && v.item_a == "C2"),
        "expected Keepout violation for Bottom placement inside *.Cu placement keepout: {:?}",
        rep_bot.violations
    );
}

#[test]
fn soic_lqfp_pin1_dots_and_flush_edge_silk_clearance() {
    for fp in [
        soic(8, mm(1.27), mm(3.9), mm(6.0), 0, 0).unwrap(),
        soic(16, mm(0.65), mm(4.4), mm(6.4), mm(2.4), mm(3.5)).unwrap(),
        lqfp(12, mm(0.5), mm(7.0), mm(9.0), 0).unwrap(),
        lqfp(8, mm(0.5), mm(5.0), mm(7.0), mm(3.2)).unwrap(),
    ] {
        check_pin1_dot(&fp, 200_000.0);
    }

    let mut footprints = BTreeMap::new();
    footprints.insert(
        "C0402".into(),
        FootprintSpec::Chip2Pin {
            package: "0402".into(),
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    footprints.insert(
        "SOIC8".into(),
        FootprintSpec::Soic {
            pins: 8,
            pitch_nm: mm(1.27),
            body_width_nm: mm(3.9),
            lead_span_nm: mm(6.0),
            ep_width_nm: 0,
            ep_height_nm: 0,
            ep_paste_grid: None,
            ep_paste_ratio: None,
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
        },
    );
    footprints.insert(
        "LQFP48".into(),
        FootprintSpec::Lqfp {
            pins_per_side: 12,
            pitch_nm: mm(0.5),
            body_nm: mm(7.0),
            lead_span_nm: mm(9.0),
            ep_nm: 0,
            ep_paste_grid: None,
            ep_paste_ratio: None,
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );

    let fp_0402 = chip_2pin("0402").unwrap();
    let fp_soic = soic(8, mm(1.27), mm(3.9), mm(6.0), 0, 0).unwrap();
    let fp_lqfp = lqfp(12, mm(0.5), mm(7.0), mm(9.0), 0).unwrap();
    let cy_0402 = BBoxNm::from_pts(&fp_0402.courtyard);
    let cy_soic = BBoxNm::from_pts(&fp_soic.courtyard);
    let cy_lqfp = BBoxNm::from_pts(&fp_lqfp.courtyard);

    let min_edge_y = |fp: &boardc::ir::FootprintDef, cy: BBoxNm, edge_clr: i64| {
        let origin = Placement::default();
        let pad_max_y = fp
            .pads
            .iter()
            .map(|p| {
                let bb = pad_to_world_shape(p, &origin, 16).bbox();
                bb.min_y.abs().max(bb.max_y.abs())
            })
            .max()
            .unwrap_or(0);
        (pad_max_y + edge_clr).max(cy.max_y)
    };
    let min_edge_x = |fp: &boardc::ir::FootprintDef, cy: BBoxNm, edge_clr: i64| {
        let origin = Placement::default();
        let pad_max_x = fp
            .pads
            .iter()
            .map(|p| {
                let bb = pad_to_world_shape(p, &origin, 16).bbox();
                bb.min_x.abs().max(bb.max_x.abs())
            })
            .max()
            .unwrap_or(0);
        (pad_max_x + edge_clr).max(cy.max_x)
    };

    let edge_clr = um(300.0);
    let board_h = mm(60.0);
    let placements = vec![
        // Flush 0402 horizontally and vertically, plus bottom-left edge placement.
        Placement {
            refdes: "R1".into(),
            footprint: "C0402".into(),
            pos: Pt::new(
                min_edge_x(&fp_0402, cy_0402, edge_clr),
                min_edge_y(&fp_0402, cy_0402, edge_clr),
            ),
            ..Default::default()
        },
        Placement {
            refdes: "R2".into(),
            footprint: "C0402".into(),
            pos: Pt::new(
                min_edge_x(&fp_0402, cy_0402, edge_clr) + cy_0402.width(),
                min_edge_y(&fp_0402, cy_0402, edge_clr),
            ),
            ..Default::default()
        },
        Placement {
            refdes: "R3".into(),
            footprint: "C0402".into(),
            pos: Pt::new(
                min_edge_x(&fp_0402, cy_0402, edge_clr),
                min_edge_y(&fp_0402, cy_0402, edge_clr) + cy_0402.height(),
            ),
            ..Default::default()
        },
        // Flush SOIC-8 horizontally and vertically, plus top edge placement.
        Placement {
            refdes: "U1".into(),
            footprint: "SOIC8".into(),
            pos: Pt::new(mm(20.0), board_h - min_edge_y(&fp_soic, cy_soic, edge_clr)),
            ..Default::default()
        },
        Placement {
            refdes: "U2".into(),
            footprint: "SOIC8".into(),
            pos: Pt::new(
                mm(20.0) + cy_soic.width(),
                board_h - min_edge_y(&fp_soic, cy_soic, edge_clr),
            ),
            ..Default::default()
        },
        Placement {
            refdes: "U3".into(),
            footprint: "SOIC8".into(),
            pos: Pt::new(
                mm(20.0),
                board_h - min_edge_y(&fp_soic, cy_soic, edge_clr) - cy_soic.height(),
            ),
            ..Default::default()
        },
        // Flush LQFP-48 horizontally and vertically, plus top-right edge placement.
        Placement {
            refdes: "Q1".into(),
            footprint: "LQFP48".into(),
            pos: Pt::new(mm(50.0), board_h - min_edge_y(&fp_lqfp, cy_lqfp, edge_clr)),
            ..Default::default()
        },
        Placement {
            refdes: "Q2".into(),
            footprint: "LQFP48".into(),
            pos: Pt::new(
                mm(50.0) + cy_lqfp.width(),
                board_h - min_edge_y(&fp_lqfp, cy_lqfp, edge_clr),
            ),
            ..Default::default()
        },
        Placement {
            refdes: "Q3".into(),
            footprint: "LQFP48".into(),
            pos: Pt::new(
                mm(50.0),
                board_h - min_edge_y(&fp_lqfp, cy_lqfp, edge_clr) - cy_lqfp.height(),
            ),
            ..Default::default()
        },
    ];

    let spec = BoardSpec {
        name: "flush_edge_silk".into(),
        size_nm: Some([mm(80.0), board_h]),
        footprints,
        placements,
        rules: DesignRules {
            courtyard_clearance_nm: 0,
            edge_clearance_nm: edge_clr,
            mask_expansion_nm: um(50.0),
            silk_to_mask_nm: Some(um(150.0)),
            silk_to_edge_nm: Some(um(150.0)),
            ..Default::default()
        },
        fab: FabConfig {
            auto_refdes: AutoRefdes::Off,
            ..Default::default()
        },
        ..Default::default()
    };
    let board = BoardIr::from_spec(&spec).unwrap();
    let rep = check_board_drc(&board);
    assert!(
        rep.violations.is_empty(),
        "expected 0 DRC violations on flush/edge 0402/SOIC/LQFP, got {:?}",
        rep.violations
    );
}

#[test]
fn fiducial_circumscribed_keepout_clears_pour_without_chord_sag() {
    let mut footprints = BTreeMap::new();
    footprints.insert(
        "FID".into(),
        FootprintSpec::Fiducial {
            pad_dia_nm: mm(1.0),
            mask_dia_nm: mm(2.0),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    let center = Pt::new(mm(10.0), mm(10.0));
    let spec = BoardSpec {
        name: "fid_no_sag".into(),
        size_nm: Some([mm(20.0), mm(20.0)]),
        footprints,
        placements: vec![Placement {
            refdes: "FID1".into(),
            footprint: "FID".into(),
            pos: center,
            ..Default::default()
        }],
        pours: vec![PourSpec {
            name: "GND_TOP".into(),
            net: "GND".into(),
            layer: "F.Cu".into(),
            outline: vec![
                Pt::new(mm(1.0), mm(1.0)),
                Pt::new(mm(19.0), mm(1.0)),
                Pt::new(mm(19.0), mm(19.0)),
                Pt::new(mm(1.0), mm(19.0)),
            ],
            remove_islands: false,
            ..Default::default()
        }],
        rules: DesignRules {
            mask_to_copper_nm: None,
            ..Default::default()
        },
        ..Default::default()
    };
    let mut board = BoardIr::from_spec(&spec).unwrap();
    fill_zones(&mut board);
    let hole = board.filled_pours[0]
        .polys
        .iter()
        .flat_map(|p| &p.holes)
        .find(|h| point_in_polygon(center, h))
        .expect("expected fiducial keepout hole in pour");
    let min_dist = point_to_polygon_edge_dist(center, hole);
    assert!(
        min_dist >= mm(1.0) as f64,
        "fiducial pour hole sagged inside 1.0 mm mask radius: min_dist={min_dist}"
    );

    let npth = mounting_hole(mm(3.2), None, Some(mm(6.5))).unwrap();
    let ko_dist = point_to_polygon_edge_dist(Pt::new(0, 0), &npth.keepouts[0].poly);
    assert!(
        ko_dist >= mm(3.25) as f64,
        "NPTH keepout sagged inside 3.25 mm radius: ko_dist={ko_dist}"
    );
}

#[test]
fn overflowing_i64_and_small_inputs_rejected() {
    assert!(fiducial(1_000_000, 1_000_001).is_err());
    assert!(fiducial(1, 1_000_000).is_err());
    assert!(mounting_hole(1, None, None).is_err());
    assert!(soic(8, 150_001, mm(3.9), mm(6.0), 0, 0).is_err());
    assert!(pin_header_grid(1, 4, 2_540_000, Some(2_540_000)).is_err());

    assert!(pin_header_grid(2, 4, i64::MAX / 10, None).is_err());
    assert!(pin_header_grid(2, 32_768, 1_000_000_000_000_000, None).is_err());
    assert!(soic(8, i64::MAX / 10, mm(3.9), mm(6.0), 0, 0).is_err());
    assert!(soic(8, mm(1.27), mm(3.9), i64::MAX, 0, 0).is_err());
    assert!(lqfp(4, i64::MAX / 10, mm(7.0), mm(9.0), 0).is_err());
    assert!(mounting_hole(i64::MAX, None, None).is_err());
    assert!(fiducial(mm(1.0), i64::MAX).is_err());
}

#[test]
fn distinct_adjacent_nets_bottom_side_and_kicad_roundtrip() {
    let mut footprints = BTreeMap::new();
    footprints.insert(
        "SOIC8".into(),
        FootprintSpec::Soic {
            pins: 8,
            pitch_nm: mm(1.27),
            body_width_nm: mm(3.9),
            lead_span_nm: mm(6.0),
            ep_width_nm: 0,
            ep_height_nm: 0,
            ep_paste_grid: None,
            ep_paste_ratio: None,
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
        },
    );
    footprints.insert(
        "LQFP48".into(),
        FootprintSpec::Lqfp {
            pins_per_side: 12,
            pitch_nm: mm(0.5),
            body_nm: mm(7.0),
            lead_span_nm: mm(9.0),
            ep_nm: mm(3.5),
            ep_paste_grid: None,
            ep_paste_ratio: None,
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    footprints.insert(
        "HDR2X3".into(),
        FootprintSpec::PinHeader {
            pins: 3,
            pitch_nm: mm(2.54),
            rows: 2,
            row_pitch_nm: Some(mm(2.54)),
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    footprints.insert(
        "MH_PTH".into(),
        FootprintSpec::MountingHole {
            drill_nm: mm(3.2),
            pad_dia_nm: Some(mm(5.6)),
            keepout_dia_nm: Some(mm(7.0)),
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );
    footprints.insert(
        "FID".into(),
        FootprintSpec::Fiducial {
            pad_dia_nm: mm(1.0),
            mask_dia_nm: mm(2.0),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
        },
    );

    let lqfp_nets: BTreeMap<String, String> = (1..=48)
        .map(|i| (i.to_string(), format!("QNET_{i}")))
        .chain([("EP".into(), "GND".into())])
        .collect();
    let soic_nets: BTreeMap<String, String> = (1..=8)
        .map(|i| (i.to_string(), format!("SNET_{i}")))
        .collect();

    let spec = BoardSpec {
        name: "distinct_bot_kicad".into(),
        size_nm: Some([mm(80.0), mm(50.0)]),
        footprints,
        placements: vec![
            Placement {
                refdes: "U1".into(),
                footprint: "LQFP48".into(),
                pos: Pt::new(mm(20.0), mm(25.0)),
                pin_nets: lqfp_nets,
                ..Default::default()
            },
            Placement {
                refdes: "U2".into(),
                footprint: "SOIC8".into(),
                pos: Pt::new(mm(40.0), mm(25.0)),
                side: Side::Bottom,
                rot_deg: 90.0,
                pin_nets: soic_nets,
                ..Default::default()
            },
            Placement {
                refdes: "J1".into(),
                footprint: "HDR2X3".into(),
                pos: Pt::new(mm(58.0), mm(28.0)),
                side: Side::Bottom,
                pin_nets: BTreeMap::from([("1".into(), "GND".into())]),
                ..Default::default()
            },
            Placement {
                refdes: "H1".into(),
                footprint: "MH_PTH".into(),
                pos: Pt::new(mm(10.0), mm(10.0)),
                side: Side::Bottom,
                pin_nets: BTreeMap::from([("1".into(), "GND".into())]),
                ..Default::default()
            },
            Placement {
                refdes: "FID1".into(),
                footprint: "FID".into(),
                pos: Pt::new(mm(70.0), mm(10.0)),
                side: Side::Bottom,
                ..Default::default()
            },
        ],
        rules: DesignRules {
            silk_to_mask_nm: Some(um(150.0)),
            mask_to_copper_nm: Some(um(50.0)),
            ..Default::default()
        },
        ..Default::default()
    };

    let board = BoardIr::from_spec(&spec).unwrap();
    let non_open: Vec<_> = check_board_drc(&board)
        .violations
        .into_iter()
        .filter(|v| v.kind != ViolationKind::OpenNet)
        .collect();
    assert!(
        non_open.is_empty(),
        "expected 0 clearance/short/keepout violations with distinct nets & Bottom side, got {non_open:?}"
    );

    let pcb_txt = render_kicad_pcb(&board);
    let pro_txt = render_kicad_pro(&board);
    let rt = parse_kicad_pcb(&pcb_txt, Some(&pro_txt)).expect("parse exported kicad_pcb");
    assert_eq!(rt.placements.len(), board.placements.len());
    assert_eq!(rt.placements[1].side, Side::Bottom);
    assert_eq!(rt.placements[4].side, Side::Bottom);
    let rt_non_open: Vec<_> = check_board_drc(&rt)
        .violations
        .into_iter()
        .filter(|v| v.kind != ViolationKind::OpenNet)
        .collect();
    assert!(
        rt_non_open.is_empty(),
        "expected 0 DRC violations after KiCad export/import roundtrip, got {rt_non_open:?}"
    );
}

#[test]
fn qfn_pin1_dot_clears_pads_and_stays_inside_courtyard() {
    for (pins_per_side, pitch_nm, body_nm, ep_nm) in [
        (1, um(500.0), mm(1.0), 0),
        (4, um(500.0), mm(3.0), mm(1.6)),
        (12, um(400.0), mm(5.0), mm(3.2)),
        (16, um(400.0), mm(7.0), mm(4.8)),
    ] {
        let fp = qfn(pins_per_side, pitch_nm, body_nm, ep_nm).unwrap();
        check_pin1_dot(&fp, 250_000.0 - 1.0);
    }

    // QFN-16 (3x3mm) and dense QFN-32 (4x4mm, span/2 branch) pass silk_to_mask_nm = 150um (Top & Bottom).
    for (pins_per_side, body_nm, ep_nm) in [(4, mm(3.0), mm(1.6)), (8, mm(4.0), mm(2.4))] {
        let mut spec = BoardSpec {
            name: "qfn_silk_repro".into(),
            size_nm: Some([mm(20.0), mm(20.0)]),
            footprints: BTreeMap::from([(
                "U_QFN".into(),
                FootprintSpec::Qfn {
                    pins_per_side,
                    pitch_nm: um(500.0),
                    body_nm,
                    ep_nm,
                    ep_paste_grid: None,
                    ep_paste_ratio: None,
                    height_nm: None,
                    cpl_offset_nm: None,
                    via_at_smd: None,
                    pin_types: BTreeMap::new(),
                    pin_names: BTreeMap::new(),
                },
            )]),
            placements: vec![Placement {
                refdes: "U1".into(),
                footprint: "U_QFN".into(),
                pos: Pt::new(mm(10.0), mm(10.0)),
                ..Default::default()
            }],
            rules: DesignRules {
                silk_to_mask_nm: Some(um(150.0)),
                ..Default::default()
            },
            ..Default::default()
        };
        for side in [Side::Top, Side::Bottom] {
            spec.placements[0].side = side;
            let board = BoardIr::from_spec(&spec).unwrap();
            let silk_viols: Vec<_> = check_board_drc(&board)
                .violations
                .into_iter()
                .filter(|v| v.kind == ViolationKind::SilkOverCopper)
                .collect();
            assert!(
                silk_viols.is_empty(),
                "QFN ({pins_per_side}/side, {side:?}) failed silk_to_mask_nm=150um: {silk_viols:?}"
            );
        }
    }
}

#[test]
fn ep_paste_segmentation_validation_geometry_and_e2e() {
    // Reject segment_ep_paste on footprints without an EP.
    for mut no_ep in [
        qfn(4, mm(0.5), mm(3.0), 0).unwrap(),
        soic(8, mm(1.27), mm(3.9), mm(6.0), 0, 0).unwrap(),
        lqfp(8, mm(0.5), mm(5.0), mm(7.0), 0).unwrap(),
    ] {
        assert!(segment_ep_paste(&mut no_ep, Some([2, 2]), Some(0.6)).is_err());
    }

    // No-op when both grid and ratio are None.
    let mut noop_qfn = qfn(4, mm(0.5), mm(3.0), mm(1.6)).unwrap();
    let orig_len = noop_qfn.pads.len();
    segment_ep_paste(&mut noop_qfn, None, None).unwrap();
    assert_eq!(noop_qfn.pads.len(), orig_len);

    // Reject invalid (grid, ratio) combinations across QFN, SOIC, and LQFP.
    for (grid, ratio) in [
        (Some([0, 2]), None),
        (Some([2, 0]), None),
        (Some([300, 300]), None),
        (None, Some(0.0)),
        (None, Some(-0.2)),
        (None, Some(1.01)),
        (None, Some(f64::NAN)),
        (None, Some(f64::INFINITY)),
        (Some([2, 2]), Some(1.0)),
        (Some([11, 1]), Some(1.0)),
        (Some([11, 1]), Some(0.9999999)),
        (Some([2, 2]), Some(1e-12)),
    ] {
        for mut fp in [
            qfn(4, mm(0.5), mm(3.0), mm(1.6)).unwrap(),
            soic(8, mm(1.27), mm(3.9), mm(6.0), mm(2.0), mm(2.4)).unwrap(),
            lqfp(8, mm(0.5), mm(5.0), mm(7.0), mm(3.2)).unwrap(),
        ] {
            assert!(
                segment_ep_paste(&mut fp, grid, ratio).is_err(),
                "expected error for grid={grid:?} ratio={ratio:?}"
            );
        }
    }

    // Ratio-only defaults to [2, 2] when < 1.0 and [1, 1] when == 1.0; pins paste_margin_nm to 0.
    let mut q_def = qfn(4, mm(0.5), mm(3.0), mm(1.6)).unwrap();
    segment_ep_paste(&mut q_def, None, Some(0.60)).unwrap();
    assert_eq!(q_def.pads.len(), 16 + 1 + 4);
    assert_eq!(q_def.pads[16].name, "EP");
    assert_eq!(q_def.pads[16].layers, vec!["F.Cu", "F.Mask"]);
    let paste_area: f64 = q_def.pads[17..]
        .iter()
        .map(|p| {
            assert_eq!(p.name, "");
            assert_eq!(p.layers, vec!["F.Paste"]);
            assert_eq!(p.paste_margin_nm, Some(0));
            match p.shape {
                PadShape::Rect { width, height } => (width as f64) * (height as f64),
                _ => panic!("expected rect paste window"),
            }
        })
        .sum();
    let ep_area = (mm(1.6) as f64) * (mm(1.6) as f64);
    assert!(((paste_area / ep_area) - 0.60).abs() < 0.005);

    let mut q_full = qfn(4, mm(0.5), mm(3.0), mm(1.6)).unwrap();
    segment_ep_paste(&mut q_full, None, Some(1.0)).unwrap();
    assert_eq!(q_full.pads.len(), 16 + 1 + 1);
    assert_eq!(
        q_full.pads[17].shape,
        PadShape::Rect {
            width: mm(1.6),
            height: mm(1.6)
        }
    );
    assert_eq!(q_full.pads[17].paste_margin_nm, Some(0));

    // [11, 1] at 0.60 and [3, 2] on LQFP keep valid positive stencil webs.
    let mut q_11 = qfn(4, mm(0.5), mm(3.0), mm(1.6)).unwrap();
    segment_ep_paste(&mut q_11, Some([11, 1]), Some(0.60)).unwrap();
    assert_eq!(q_11.pads.len(), 16 + 1 + 11);

    let mut lqfp_seg = lqfp(8, mm(0.5), mm(5.0), mm(7.0), mm(3.2)).unwrap();
    segment_ep_paste(&mut lqfp_seg, Some([3, 2]), None).unwrap();
    assert_eq!(lqfp_seg.pads.len(), 32 + 1 + 6);
    assert_eq!(lqfp_seg.pads[32].layers, vec!["F.Cu", "F.Mask"]);

    // TOML/JSON roundtrip equality across QFN/SOIC/LQFP/BGA + skip_serializing_if on None.
    let plain_qfn = FootprintSpec::Qfn {
        pins_per_side: 4,
        pitch_nm: mm(0.5),
        body_nm: mm(3.0),
        ep_nm: mm(1.6),
        ep_paste_grid: None,
        ep_paste_ratio: None,
        height_nm: None,
        cpl_offset_nm: None,
        via_at_smd: None,
        pin_types: BTreeMap::new(),
        pin_names: BTreeMap::new(),
    };
    let plain_json = serde_json::to_string(&plain_qfn).unwrap();
    assert!(!plain_json.contains("ep_paste_grid"));
    assert!(!plain_json.contains("ep_paste_ratio"));
    let specs_rt = [
        FootprintSpec::Qfn {
            pins_per_side: 4,
            pitch_nm: mm(0.5),
            body_nm: mm(3.0),
            ep_nm: mm(1.6),
            ep_paste_grid: Some([2, 2]),
            ep_paste_ratio: Some(0.64),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
        },
        FootprintSpec::Soic {
            pins: 8,
            pitch_nm: mm(1.27),
            body_width_nm: mm(3.9),
            lead_span_nm: mm(6.0),
            ep_width_nm: mm(2.0),
            ep_height_nm: mm(2.4),
            ep_paste_grid: Some([3, 2]),
            ep_paste_ratio: Some(0.6),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
        },
        FootprintSpec::Lqfp {
            pins_per_side: 8,
            pitch_nm: mm(0.5),
            body_nm: mm(5.0),
            lead_span_nm: mm(7.0),
            ep_nm: mm(3.2),
            ep_paste_grid: Some([2, 3]),
            ep_paste_ratio: None,
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
        },
        FootprintSpec::Bga {
            rows: 13,
            cols: 13,
            pitch_nm: um(400.0),
            ball_dia_nm: None,
            pad_dia_nm: Some(um(230.0)),
            mask_margin_nm: Some(um(30.0)),
            paste_margin_nm: Some(-um(5.0)),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
        },
    ];
    for fs_item in specs_rt {
        let j: FootprintSpec =
            serde_json::from_str(&serde_json::to_string(&fs_item).unwrap()).unwrap();
        let t: FootprintSpec = toml::from_str(&toml::to_string(&fs_item).unwrap()).unwrap();
        assert_eq!(fs_item, j);
        assert_eq!(fs_item, t);
    }

    // End-to-end compile, ERC, DRC, IPC-356, fab (with global paste_margin_nm = -50um), verify, and KiCad roundtrip.
    let toml_spec = r#"
name = "ep_paste_e2e"
size_nm = [40000000, 30000000]

[[layers]]
name = "F.Cu"
kind = "signal"
side = "top"

[[layers]]
name = "B.Cu"
kind = "signal"
side = "bottom"

[rules]
silk_to_mask_nm = 100000
paste_margin_nm = -50000

[footprints.QFN16_SEG]
kind = "qfn"
pins_per_side = 4
pitch_nm = 500000
body_nm = 3000000
ep_nm = 1600000
ep_paste_grid = [2, 2]
ep_paste_ratio = 0.64

[footprints.SOIC8_SEG]
kind = "soic"
pins = 8
pitch_nm = 1270000
body_width_nm = 3900000
lead_span_nm = 6000000
ep_width_nm = 2000000
ep_height_nm = 2400000
ep_paste_grid = [3, 2]

[[placements]]
refdes = "U1"
footprint = "QFN16_SEG"
pos = { x = 12000000, y = 15000000 }
side = "top"
pin_nets = { "1" = "SIG", "EP" = "GND" }

[[placements]]
refdes = "U2"
footprint = "SOIC8_SEG"
pos = { x = 28000000, y = 15000000 }
side = "bottom"
pin_nets = { "1" = "SIG", "EP" = "GND" }

[[vias]]
net = "GND"
pos = { x = 12000000, y = 15000000 }
diameter = 400000
drill = 200000
layers = ["F.Cu", "B.Cu"]

[[vias]]
net = "GND"
pos = { x = 28000000, y = 15000000 }
diameter = 400000
drill = 200000
layers = ["F.Cu", "B.Cu"]

[[pours]]
name = "GND_BOT"
net = "GND"
layer = "B.Cu"
outline = [
    { x = 1000000, y = 1000000 },
    { x = 39000000, y = 1000000 },
    { x = 39000000, y = 29000000 },
    { x = 1000000, y = 29000000 },
]
"#;
    let spec: BoardSpec = toml::from_str(toml_spec).unwrap();
    let board = BoardIr::from_spec(&spec).unwrap();
    assert_eq!(board.footprints["QFN16_SEG"].pads.len(), 21);
    assert_eq!(board.footprints["SOIC8_SEG"].pads.len(), 15);
    assert!(check_board_erc(&board).violations.is_empty());

    let out_dir = test_dir("ep_paste_e2e");
    let compiled = compile_board(
        board,
        &BuildOptions {
            out_dir: Some(out_dir.clone()),
            use_cache: false,
            ..Default::default()
        },
    )
    .unwrap();
    assert!(
        compiled.drc.violations.is_empty(),
        "unexpected DRC violations: {:?}",
        compiled.drc.violations
    );
    let fab_dir = out_dir.join("fab");
    let vr = verify_fab_outputs(&compiled.board, &fab_dir).unwrap();
    assert!(vr.passed, "verify_fab_outputs failed: {:?}", vr.errors);

    // Copper-free segmented paste pads must never emit IPC-356 327N/C records.
    let ipc = render_ipc356(&compiled.board).unwrap();
    let smd_records: Vec<&str> = ipc.lines().filter(|l| l.starts_with("327")).collect();
    assert_eq!(smd_records.len(), 17 + 9, "unexpected 327 records:\n{ipc}");
    assert!(
        !smd_records
            .iter()
            .any(|l| l.starts_with("327N/C") && l.contains("-    ")),
        "segmented paste pads emitted bogus 327N/C records:\n{ipc}"
    );

    // Top paste emits 4 windows honoring 0.64 ratio (0.64x0.64mm) despite -50um global paste_margin_nm.
    let f_paste = fs::read_to_string(fab_dir.join("F_Paste.gtp")).unwrap();
    assert!(!f_paste.contains("X12000000Y15000000"));
    assert!(f_paste.contains("R,0.64X0.64*%"), "F_Paste.gtp:\n{f_paste}");
    for dx in [-400_000, 400_000] {
        for dy in [-400_000, 400_000] {
            let token = format!("X{}Y{}", 12_000_000 + dx, 15_000_000 + dy);
            assert!(f_paste.contains(&token), "missing {token} in F_Paste.gtp");
        }
    }
    // Bottom paste emits 6 windows honoring default 0.60 ratio (0.516397x0.929516mm) despite -50um global margin.
    let b_paste = fs::read_to_string(fab_dir.join("B_Paste.gbp")).unwrap();
    assert!(!b_paste.contains("X28000000Y15000000"));
    assert!(
        b_paste.contains("R,0.516396X0.929516*%"),
        "B_Paste.gbp:\n{b_paste}"
    );
    assert!(b_paste.contains("X27333333Y14400000"));
    assert!(b_paste.contains("X28666667Y15600000"));

    let pcb_txt = render_kicad_pcb(&compiled.board);
    let pro_txt = render_kicad_pro(&compiled.board);
    let rt = parse_kicad_pcb(&pcb_txt, Some(&pro_txt)).unwrap();
    let rt_qfn = &rt.footprints[&rt.placements[0].footprint];
    assert_eq!(rt_qfn.pads.len(), 21);
    assert_eq!(
        rt_qfn
            .pads
            .iter()
            .filter(|p| p.layers == vec!["F.Paste"])
            .count(),
        4
    );
    assert_eq!(rt.placements[1].side, Side::Bottom);
    let rt_soic = &rt.footprints[&rt.placements[1].footprint];
    assert_eq!(rt_soic.pads.len(), 15);
    assert_eq!(
        rt_soic
            .pads
            .iter()
            .filter(|p| p.layers == vec!["F.Paste"])
            .count(),
        6
    );
    let rt_drc: Vec<_> = check_board_drc(&rt)
        .violations
        .into_iter()
        .filter(|v| v.kind != ViolationKind::OpenNet)
        .collect();
    assert!(
        rt_drc.is_empty(),
        "unexpected DRC violations after KiCad roundtrip: {rt_drc:?}"
    );
    let _ = fs::remove_dir_all(&out_dir);
}

#[test]
fn bga_pad_dia_and_mask_paste_margins() {
    // Default 0.8x behavior unchanged.
    let def_bga = bga(2, 2, mm(0.8), mm(0.4)).unwrap();
    assert_eq!(
        def_bga.pads[0].shape,
        PadShape::Circle {
            diameter: um(320.0)
        }
    );
    assert_eq!(def_bga.pads[0].mask_margin_nm, None);
    assert_eq!(def_bga.pads[0].paste_margin_nm, None);

    // Exact Issue #68 VFBGA169 repro: pad_dia_nm overrides 0.8x verbatim + margins propagate.
    let vfbga = bga_with_options(
        13,
        13,
        um(400.0),
        BgaOptions {
            ball_dia_nm: Some(um(230.0)),
            pad_dia_nm: Some(um(230.0)),
            mask_margin_nm: Some(um(30.0)),
            paste_margin_nm: Some(-um(10.0)),
        },
    )
    .unwrap();
    assert_eq!(vfbga.pads.len(), 169);
    for pad in &vfbga.pads {
        assert_eq!(
            pad.shape,
            PadShape::Circle {
                diameter: um(230.0)
            }
        );
        assert_eq!(pad.mask_margin_nm, Some(um(30.0)));
        assert_eq!(pad.paste_margin_nm, Some(-um(10.0)));
    }

    // SMD BGA negative mask margin stays valid as long as pad_dia + 2 * margin >= 2.
    let smd_bga = bga_with_options(
        2,
        2,
        um(400.0),
        BgaOptions {
            ball_dia_nm: None,
            pad_dia_nm: Some(um(280.0)),
            mask_margin_nm: Some(-um(30.0)),
            paste_margin_nm: None,
        },
    )
    .unwrap();
    assert_eq!(
        smd_bga.pads[0].shape,
        PadShape::Circle {
            diameter: um(280.0)
        }
    );
    assert_eq!(smd_bga.pads[0].mask_margin_nm, Some(-um(30.0)));

    // Validation rejections: missing sizes, <2nm collapse, margins collapsing to <=1nm, i64 overflows.
    let err_cases = [
        (2, 2, um(400.0), BgaOptions::default()),
        (
            2,
            2,
            um(400.0),
            BgaOptions {
                pad_dia_nm: Some(0),
                ..Default::default()
            },
        ),
        (
            2,
            2,
            um(400.0),
            BgaOptions {
                pad_dia_nm: Some(1),
                ..Default::default()
            },
        ),
        (
            2,
            2,
            um(400.0),
            BgaOptions {
                pad_dia_nm: Some(-um(50.0)),
                ..Default::default()
            },
        ),
        (
            2,
            2,
            um(400.0),
            BgaOptions {
                pad_dia_nm: Some(um(400.0)),
                ..Default::default()
            },
        ),
        (
            2,
            2,
            um(400.0),
            BgaOptions {
                pad_dia_nm: Some(um(450.0)),
                ..Default::default()
            },
        ),
        (
            2,
            2,
            um(100.0),
            BgaOptions {
                ball_dia_nm: Some(um(80.0)),
                ..Default::default()
            },
        ),
        (
            2,
            2,
            um(100.0) + 1,
            BgaOptions {
                ball_dia_nm: Some(um(80.0)),
                ..Default::default()
            },
        ),
        (
            2,
            2,
            um(400.0),
            BgaOptions {
                pad_dia_nm: Some(um(230.0)),
                ball_dia_nm: Some(0),
                ..Default::default()
            },
        ),
        (
            2,
            2,
            um(400.0),
            BgaOptions {
                pad_dia_nm: Some(um(200.0)),
                mask_margin_nm: Some(-um(100.0)),
                ..Default::default()
            },
        ),
        (
            2,
            2,
            um(400.0),
            BgaOptions {
                pad_dia_nm: Some(200_001),
                mask_margin_nm: Some(-100_000),
                ..Default::default()
            },
        ),
        (
            2,
            2,
            um(400.0),
            BgaOptions {
                pad_dia_nm: Some(um(200.0)),
                paste_margin_nm: Some(-um(120.0)),
                ..Default::default()
            },
        ),
        (
            2,
            2,
            um(400.0),
            BgaOptions {
                pad_dia_nm: Some(200_001),
                paste_margin_nm: Some(-100_000),
                ..Default::default()
            },
        ),
        (
            2,
            2,
            um(400.0),
            BgaOptions {
                ball_dia_nm: Some(i64::MAX),
                ..Default::default()
            },
        ),
        (
            2,
            10,
            i64::MAX / 4,
            BgaOptions {
                pad_dia_nm: Some(um(200.0)),
                ..Default::default()
            },
        ),
        (
            10,
            2,
            i64::MAX / 4,
            BgaOptions {
                pad_dia_nm: Some(um(200.0)),
                ..Default::default()
            },
        ),
        (
            2,
            2,
            i64::MAX,
            BgaOptions {
                pad_dia_nm: Some(um(200.0)),
                ..Default::default()
            },
        ),
        (
            2,
            2,
            um(400.0),
            BgaOptions {
                pad_dia_nm: Some(um(200.0)),
                mask_margin_nm: Some(i64::MAX),
                ..Default::default()
            },
        ),
    ];
    for (rows, cols, pitch, opts) in err_cases {
        assert!(
            bga_with_options(rows, cols, pitch, opts).is_err(),
            "expected error for ({rows}x{cols}, pitch={pitch}, {opts:?})"
        );
    }

    // TOML/JSON parsing, KiCad margin roundtrip, and Gerber + verify_fab_outputs across Top & Bottom.
    let toml_spec = r#"
name = "bga_margins_e2e"
size_nm = [25000000, 20000000]

[[layers]]
name = "F.Cu"
kind = "signal"
side = "top"

[[layers]]
name = "B.Cu"
kind = "signal"
side = "bottom"

[rules]
mask_expansion_nm = 0
min_mask_bridge_nm = 100000

[footprints.BGA_TOP]
kind = "bga"
rows = 13
cols = 13
pitch_nm = 400000
pad_dia_nm = 230000
mask_margin_nm = 30000
paste_margin_nm = -15000

[footprints.BGA_BOT]
kind = "bga"
rows = 2
cols = 2
pitch_nm = 800000
pad_dia_nm = 280000
mask_margin_nm = -30000
paste_margin_nm = 10000

[[placements]]
refdes = "U1"
footprint = "BGA_TOP"
pos = { x = 8000000, y = 10000000 }
side = "top"

[[placements]]
refdes = "U2"
footprint = "BGA_BOT"
pos = { x = 18000000, y = 10000000 }
side = "bottom"
"#;
    let spec: BoardSpec = toml::from_str(toml_spec).unwrap();
    let json = serde_json::to_string(&spec.footprints["BGA_TOP"]).unwrap();
    assert!(!json.contains("ball_dia_nm"));
    let board = BoardIr::from_spec(&spec).unwrap();
    assert_eq!(board.footprints["BGA_TOP"].pads.len(), 169);
    assert_eq!(
        board.footprints["BGA_TOP"].pads[0].shape,
        PadShape::Circle { diameter: 230_000 }
    );
    assert_eq!(
        board.footprints["BGA_TOP"].pads[0].mask_margin_nm,
        Some(30_000)
    );
    assert_eq!(
        board.footprints["BGA_TOP"].pads[0].paste_margin_nm,
        Some(-15_000)
    );

    let pcb_txt = render_kicad_pcb(&board);
    let rt = parse_kicad_pcb(&pcb_txt, None).unwrap();
    let rt_pad = &rt.footprints[&rt.placements[0].footprint].pads[0];
    assert_eq!(rt_pad.mask_margin_nm, Some(30_000));
    assert_eq!(rt_pad.paste_margin_nm, Some(-15_000));

    let out_dir = test_dir("bga_margins_e2e");
    let compiled = compile_board(
        board,
        &BuildOptions {
            out_dir: Some(out_dir.clone()),
            use_cache: false,
            ..Default::default()
        },
    )
    .unwrap();
    assert!(
        compiled.drc.violations.is_empty(),
        "{:?}",
        compiled.drc.violations
    );
    let fab_dir = out_dir.join("fab");
    let vr = verify_fab_outputs(&compiled.board, &fab_dir).unwrap();
    assert!(vr.passed, "verify_fab_outputs failed: {:?}", vr.errors);

    let f_cu = fs::read_to_string(fab_dir.join("F_Cu.gtl")).unwrap();
    let f_mask = fs::read_to_string(fab_dir.join("F_Mask.gts")).unwrap();
    let f_paste = fs::read_to_string(fab_dir.join("F_Paste.gtp")).unwrap();
    let b_cu = fs::read_to_string(fab_dir.join("B_Cu.gbl")).unwrap();
    let b_mask = fs::read_to_string(fab_dir.join("B_Mask.gbs")).unwrap();
    let b_paste = fs::read_to_string(fab_dir.join("B_Paste.gbp")).unwrap();
    assert!(f_cu.contains("C,0.23*%"), "F_Cu:\n{f_cu}");
    assert!(f_mask.contains("C,0.29*%"), "F_Mask:\n{f_mask}");
    assert!(f_paste.contains("C,0.2*%"), "F_Paste:\n{f_paste}");
    assert!(b_cu.contains("C,0.28*%"), "B_Cu:\n{b_cu}");
    assert!(b_mask.contains("C,0.22*%"), "B_Mask:\n{b_mask}");
    assert!(b_paste.contains("C,0.3*%"), "B_Paste:\n{b_paste}");
    let _ = fs::remove_dir_all(&out_dir);
}
