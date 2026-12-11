use std::collections::{BTreeMap, HashMap, HashSet};
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use boardc::fab::{
    AssemblyPreset, BomColumnSpec, BomField, CplColumnSpec, CplField, FabManifest, FabOptions,
    export_fab, render_ipc356, render_ipc2581,
};
use boardc::ir::{
    AutoRefdes, BoardIr, BoardSpec, FabConfig, FilledPour, FootprintDef, FootprintSpec, Graphic,
    LayerDef, LayerKind, NetDef, PadDef, PadKind, PadShape, Placement, PourPoly, Pt, Side,
    Teardrop, TeardropTarget, Track, Via, ViaStitchSpec, mm, render_spec_toml,
};
use boardc::panel::{PanelConfig, RailSides, panelize_board};
use boardc::pipeline::{BuildOptions, StageKind, compile_board};
use boardc::spec::validate_board_ir_pins;

fn fresh_tmp_dir(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("boardc_fab_bundle_{name}_{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

fn crc32_ref(bytes: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &b in bytes {
        crc ^= b as u32;
        for _ in 0..8 {
            crc = if (crc & 1) != 0 {
                (crc >> 1) ^ 0xEDB8_8320
            } else {
                crc >> 1
            };
        }
    }
    !crc
}

fn parse_zip_store(bytes: &[u8]) -> BTreeMap<String, Vec<u8>> {
    assert!(bytes.len() >= 22, "zip too short");
    let eocd_off = (0..=bytes.len() - 22)
        .rev()
        .find(|&i| &bytes[i..i + 4] == b"PK\x05\x06")
        .expect("missing EOCD");
    let total_entries = u16::from_le_bytes(bytes[eocd_off + 10..eocd_off + 12].try_into().unwrap());
    let cd_size = u32::from_le_bytes(bytes[eocd_off + 12..eocd_off + 16].try_into().unwrap());
    let cd_off =
        u32::from_le_bytes(bytes[eocd_off + 16..eocd_off + 20].try_into().unwrap()) as usize;
    assert_eq!(cd_off + cd_size as usize, eocd_off);

    let mut out = BTreeMap::new();
    let mut cur = cd_off;
    for _ in 0..total_entries {
        assert_eq!(&bytes[cur..cur + 4], b"PK\x01\x02");
        let method = u16::from_le_bytes(bytes[cur + 10..cur + 12].try_into().unwrap());
        assert_eq!(method, 0);
        let mod_time = u16::from_le_bytes(bytes[cur + 12..cur + 14].try_into().unwrap());
        let mod_date = u16::from_le_bytes(bytes[cur + 14..cur + 16].try_into().unwrap());
        assert_eq!((mod_time, mod_date), (0, 0x0021));
        let crc = u32::from_le_bytes(bytes[cur + 16..cur + 20].try_into().unwrap());
        let comp_sz = u32::from_le_bytes(bytes[cur + 20..cur + 24].try_into().unwrap()) as usize;
        let uncomp_sz = u32::from_le_bytes(bytes[cur + 24..cur + 28].try_into().unwrap()) as usize;
        assert_eq!(comp_sz, uncomp_sz);
        let nlen = u16::from_le_bytes(bytes[cur + 28..cur + 30].try_into().unwrap()) as usize;
        let xlen = u16::from_le_bytes(bytes[cur + 30..cur + 32].try_into().unwrap()) as usize;
        let clen = u16::from_le_bytes(bytes[cur + 32..cur + 34].try_into().unwrap()) as usize;
        let local_off = u32::from_le_bytes(bytes[cur + 42..cur + 46].try_into().unwrap()) as usize;
        let name = std::str::from_utf8(&bytes[cur + 46..cur + 46 + nlen])
            .unwrap()
            .to_string();
        cur += 46 + nlen + xlen + clen;

        assert_eq!(&bytes[local_off..local_off + 4], b"PK\x03\x04");
        let l_nlen =
            u16::from_le_bytes(bytes[local_off + 26..local_off + 28].try_into().unwrap()) as usize;
        let l_xlen =
            u16::from_le_bytes(bytes[local_off + 28..local_off + 30].try_into().unwrap()) as usize;
        let data_start = local_off + 30 + l_nlen + l_xlen;
        let data = bytes[data_start..data_start + comp_sz].to_vec();
        assert_eq!(crc32_ref(&data), crc, "CRC mismatch for {name}");
        assert!(out.insert(name, data).is_none());
    }
    assert_eq!(cur, eocd_off);
    out
}

fn build_rich_test_board() -> BoardIr {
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
    footprints.insert(
        "HDR_2".into(),
        FootprintSpec::PinHeader {
            pins: 2,
            pitch_nm: mm(2.54),
            rows: 1,
            row_pitch_nm: None,
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
        },
    );
    footprints.insert(
        "MH_32".into(),
        FootprintSpec::MountingHole {
            drill_nm: mm(3.2),
            pad_dia_nm: None,
            keepout_dia_nm: None,
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
        },
    );
    let mut spec = BoardSpec {
        name: "bundle_test".into(),
        size_nm: Some([mm(40.0), mm(30.0)]),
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
                name: "In2.Cu".into(),
                kind: LayerKind::Signal,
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
        footprints,
        placements: vec![
            Placement {
                refdes: "R1".into(),
                footprint: "R_0603".into(),
                value: "10k".into(),
                pos: Pt::new(mm(10.0), mm(15.0)),
                rot_deg: 0.0,
                side: Side::Top,
                mpn: Some("RC0603FR-0710KL".into()),
                lcsc: Some("C25804".into()),
                pin_nets: BTreeMap::from([
                    ("1".into(), "VERY_LONG_SIGNAL_NET_NAME_01".into()),
                    ("2".into(), "GND".into()),
                ]),
                ..Default::default()
            },
            Placement {
                refdes: "R2".into(),
                footprint: "R_0603".into(),
                value: String::new(),
                pos: Pt::new(mm(16.0), mm(15.0)),
                rot_deg: 90.0,
                side: Side::Bottom,
                cpl_rotation_offset_deg: 90.0,
                pin_nets: BTreeMap::from([("1".into(), "VCC".into()), ("2".into(), "GND".into())]),
                ..Default::default()
            },
            Placement {
                refdes: "R3".into(),
                footprint: "R_0603".into(),
                value: "10k".into(),
                pos: Pt::new(mm(22.0), mm(15.0)),
                mpn: Some("RC0603FR-0710KL".into()),
                lcsc: Some("C25804".into()),
                pin_nets: BTreeMap::from([("1".into(), "VCC".into()), ("2".into(), "GND".into())]),
                ..Default::default()
            },
            Placement {
                refdes: "R_DNP".into(),
                footprint: "R_0603".into(),
                value: "4k7".into(),
                pos: Pt::new(mm(28.0), mm(15.0)),
                dnp: true,
                mpn: Some("DNP-PART".into()),
                pin_nets: BTreeMap::from([("1".into(), "VCC".into()), ("2".into(), "GND".into())]),
                ..Default::default()
            },
            Placement {
                refdes: "J1".into(),
                footprint: "HDR_2".into(),
                value: "CONN".into(),
                pos: Pt::new(mm(10.0), mm(24.0)),
                pin_nets: BTreeMap::from([
                    ("1".into(), "VERY_LONG_SIGNAL_NET_NAME_01".into()),
                    ("2".into(), "GND".into()),
                ]),
                ..Default::default()
            },
            Placement {
                refdes: "H1".into(),
                footprint: "MH_32".into(),
                pos: Pt::new(mm(5.0), mm(5.0)),
                exclude_from_bom: true,
                exclude_from_pos: true,
                ..Default::default()
            },
        ],
        tracks: vec![Track {
            net: "VERY_LONG_SIGNAL_NET_NAME_01".into(),
            layer: "F.Cu".into(),
            a: Pt::new(mm(9.25), mm(15.0)),
            b: Pt::new(mm(10.0), mm(24.0)),
            width: mm(0.25),
            locked: false,
        }],
        vias: vec![
            Via {
                net: "GND".into(),
                pos: Pt::new(mm(14.0), mm(10.0)),
                diameter: mm(0.6),
                drill: mm(0.3),
                layers: ("F.Cu".into(), "B.Cu".into()),
                locked: false,
                tented: false,
            },
            Via {
                net: "VCC".into(),
                pos: Pt::new(mm(18.0), mm(10.0)),
                diameter: mm(0.45),
                drill: mm(0.2),
                layers: ("F.Cu".into(), "In1.Cu".into()),
                locked: false,
                tented: false,
            },
            Via {
                net: "VCC".into(),
                pos: Pt::new(mm(20.0), mm(10.0)),
                diameter: mm(0.45),
                drill: mm(0.2),
                layers: ("In2.Cu".into(), "B.Cu".into()),
                locked: false,
                tented: false,
            },
            Via {
                net: "VCC".into(),
                pos: Pt::new(mm(22.0), mm(10.0)),
                diameter: mm(0.45),
                drill: mm(0.2),
                layers: ("In1.Cu".into(), "In2.Cu".into()),
                locked: false,
                tented: true,
            },
        ],
        ..Default::default()
    };
    spec.cutouts.push(vec![
        Pt::new(mm(32.0), mm(4.0)),
        Pt::new(mm(36.0), mm(4.0)),
        Pt::new(mm(36.0), mm(8.0)),
        Pt::new(mm(32.0), mm(8.0)),
    ]);

    let mut board = BoardIr::from_spec(&spec).unwrap();
    board.footprints.insert(
        "SLOT_PAD".into(),
        FootprintDef {
            name: "SLOT_PAD".into(),
            pads: vec![
                PadDef {
                    name: "1".into(),
                    kind: PadKind::Tht,
                    shape: PadShape::Oval {
                        width: mm(2.4),
                        height: mm(1.4),
                    },
                    pos: Pt::new(0, 0),
                    rot_deg: 0.0,
                    drill_nm: None,
                    drill_size_nm: Some([mm(1.6), mm(0.8)]),
                    layers: vec!["*.Cu".into(), "B.Mask".into()],
                    mask_margin_nm: None,
                    paste_margin_nm: None,
                },
                PadDef {
                    name: "2".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Poly {
                        verts: vec![
                            Pt::new(mm(-0.4), mm(-0.4)),
                            Pt::new(mm(0.5), mm(-0.4)),
                            Pt::new(mm(0.5), mm(0.4)),
                            Pt::new(mm(-0.4), mm(0.4)),
                        ],
                    },
                    pos: Pt::new(mm(3.0), 0),
                    rot_deg: 0.0,
                    drill_nm: None,
                    drill_size_nm: None,
                    layers: vec!["F.Cu".into(), "F.Mask".into(), "F.Paste".into()],
                    mask_margin_nm: None,
                    paste_margin_nm: None,
                },
            ],
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            height_nm: Some(mm(2.0)),
            cpl_offset_nm: None,
            via_at_smd: None,
            pin_types: BTreeMap::new(),
            pin_labels: BTreeMap::new(),
        },
    );
    board.placements.push(Placement {
        refdes: "S1".into(),
        footprint: "SLOT_PAD".into(),
        value: "JACK".into(),
        pos: Pt::new(mm(30.0), mm(24.0)),
        rot_deg: 90.0,
        pin_nets: BTreeMap::from([("1".into(), "GND".into()), ("2".into(), "VCC".into())]),
        ..Default::default()
    });
    board.filled_pours.push(FilledPour {
        net: "GND".into(),
        layer: "In1.Cu".into(),
        priority: 0,
        polys: vec![PourPoly {
            outer: vec![
                Pt::new(mm(1.0), mm(1.0)),
                Pt::new(mm(39.0), mm(1.0)),
                Pt::new(mm(39.0), mm(29.0)),
                Pt::new(mm(1.0), mm(29.0)),
            ],
            holes: vec![vec![
                Pt::new(mm(31.5), mm(3.5)),
                Pt::new(mm(36.5), mm(3.5)),
                Pt::new(mm(36.5), mm(8.5)),
                Pt::new(mm(31.5), mm(8.5)),
            ]],
        }],
    });
    board.filled_teardrops.push(Teardrop {
        net: "VERY_LONG_SIGNAL_NET_NAME_01".into(),
        layer: "F.Cu".into(),
        target: TeardropTarget::Pad,
        anchor: Pt::new(mm(9.25), mm(15.0)),
        poly: vec![
            Pt::new(mm(9.0), mm(14.8)),
            Pt::new(mm(9.5), mm(14.8)),
            Pt::new(mm(9.25), mm(15.3)),
        ],
    });
    board.nets.insert(
        "VCC".into(),
        NetDef {
            name: "VCC".into(),
            ..Default::default()
        },
    );
    board
}

#[test]
fn zip_bundling_is_deterministic_and_matches_disk_files() {
    let board = build_rich_test_board();
    let dir1 = fresh_tmp_dir("zip1");
    let dir2 = fresh_tmp_dir("zip2");
    let opts = FabOptions {
        zip: true,
        ipc356: true,
        ipc2581: true,
        assembly: true,
        step: true,
        ..Default::default()
    };
    let m1 = export_fab(&board, &dir1, &opts).unwrap();
    let m2 = export_fab(&board, &dir2, &opts).unwrap();

    let z1 = m1.zip_file.as_ref().expect("zip_file");
    let z2 = m2.zip_file.as_ref().expect("zip_file");
    assert!(m1.all_files().contains(z1));
    let bytes1 = fs::read(z1).unwrap();
    let bytes2 = fs::read(z2).unwrap();
    assert_eq!(bytes1, bytes2, "ZIP output must be byte-deterministic");

    let entries = parse_zip_store(&bytes1);
    let mut expected_paths: Vec<PathBuf> = Vec::new();
    expected_paths.extend(m1.gerber_files.iter().cloned());
    expected_paths.extend(m1.drill_files.iter().cloned());
    expected_paths.push(m1.gbrjob.clone());
    expected_paths.push(m1.ipc356_file.clone().unwrap());

    assert_eq!(entries.len(), expected_paths.len());
    for p in expected_paths {
        let name = p.file_name().unwrap().to_str().unwrap();
        let disk = fs::read(&p).unwrap();
        assert_eq!(entries.get(name).unwrap(), &disk, "mismatch for {name}");
    }
    assert!(!entries.contains_key("bundle_test_bom.csv"));
    assert!(!entries.contains_key("bundle_test_cpl.csv"));
    assert!(!entries.contains_key("bundle_test-ipc2581.xml"));
    assert!(!entries.contains_key("bundle_test.step"));
    assert!(!entries.contains_key("bundle_test-assembly-top.svg"));
}

#[test]
fn bom_cpl_presets_custom_templates_and_precedence() {
    let mut board = build_rich_test_board();
    assert!(board.fab.is_default());
    assert!(!serde_json::to_string(&board).unwrap().contains("\"fab\""));

    let dir_jlc = fresh_tmp_dir("bom_jlc");
    let m_jlc = export_fab(&board, &dir_jlc, &FabOptions::default()).unwrap();
    let bom_jlc = fs::read_to_string(&m_jlc.bom_csv).unwrap();
    let cpl_jlc = fs::read_to_string(&m_jlc.cpl_csv).unwrap();
    assert_eq!(
        bom_jlc,
        "Comment,Designator,Footprint,LCSC Part #,MPN,Qty\n\
10k,\"R1,R3\",R_0603,C25804,RC0603FR-0710KL,2\n\
CONN,J1,HDR_2,,,1\n\
JACK,S1,SLOT_PAD,,,1\n\
R_0603,R2,R_0603,,,1\n"
    );
    assert_eq!(
        cpl_jlc,
        "Designator,Mid X,Mid Y,Layer,Rotation\n\
J1,10.0000,24.0000,Top,0.00\n\
R1,10.0000,15.0000,Top,0.00\n\
R2,16.0000,15.0000,Bottom,180.00\n\
R3,22.0000,15.0000,Top,0.00\n\
S1,30.0000,24.0000,Top,90.00\n"
    );

    let dir_pcb = fresh_tmp_dir("bom_pcbway");
    let m_pcb = export_fab(
        &board,
        &dir_pcb,
        &FabOptions {
            bom_preset: Some(AssemblyPreset::Pcbway),
            cpl_preset: Some(AssemblyPreset::Pcbway),
            ..Default::default()
        },
    )
    .unwrap();
    let bom_pcb = fs::read_to_string(&m_pcb.bom_csv).unwrap();
    let cpl_pcb = fs::read_to_string(&m_pcb.cpl_csv).unwrap();
    assert!(bom_pcb.starts_with(
        "Item #,Designator,Qty,Mfg Part #,Description / Value,Package/Footprint,Type,LCSC Part #\n"
    ));
    assert!(bom_pcb.contains(",\"R1,R3\",2,RC0603FR-0710KL,10k,R_0603,SMD,C25804\n"));
    assert!(bom_pcb.contains(",J1,1,,CONN,HDR_2,Through-Hole,\n"));
    assert!(bom_pcb.contains(",S1,1,,JACK,SLOT_PAD,Mixed,\n"));
    assert!(
        cpl_pcb.starts_with("Designator,Footprint,Mid X(mm),Mid Y(mm),Layer,Rotation,Comment\n")
    );
    assert!(cpl_pcb.contains("R2,R_0603,16.0000,15.0000,B,180.00,\n"));

    let dir_mf = fresh_tmp_dir("bom_macrofab");
    let m_mf = export_fab(
        &board,
        &dir_mf,
        &FabOptions {
            bom_preset: Some(AssemblyPreset::Macrofab),
            cpl_preset: Some(AssemblyPreset::Macrofab),
            bom_include_dnp: Some(true),
            cpl_include_dnp: Some(true),
            ..Default::default()
        },
    )
    .unwrap();
    let bom_mf = fs::read_to_string(&m_mf.bom_csv).unwrap();
    let cpl_mf = fs::read_to_string(&m_mf.cpl_csv).unwrap();
    assert!(bom_mf.starts_with("Designator,MPN,Value,Footprint,Qty,Populate\n"));
    assert!(bom_mf.contains("R_DNP,DNP-PART,4k7,R_0603,1,0\n"));
    assert!(cpl_mf.starts_with(
        "Designator,X-Loc,Y-Loc,Rotation,Side,Type,X-Size,Y-Size,Value,Footprint,Populate,MPN\n"
    ));
    assert!(cpl_mf.contains("R1,393.70,590.55,0.00,Top,SMD,"));
    assert!(cpl_mf.contains("J1,393.70,944.88,0.00,Top,PTH,"));
    assert!(cpl_mf.contains("R_DNP,1102.36,590.55,0.00,Top,SMD,"));
    let r1_row = cpl_mf.lines().find(|l| l.starts_with("R1,")).unwrap();
    let r1_cols: Vec<&str> = r1_row.split(',').collect();
    let w_mil: f64 = r1_cols[6].parse().unwrap();
    let h_mil: f64 = r1_cols[7].parse().unwrap();
    assert!(
        w_mil > 50.0 && h_mil > 30.0,
        "expected mils, got {w_mil}x{h_mil}"
    );

    let dir_ipc = fresh_tmp_dir("bom_ipc");
    let m_ipc = export_fab(
        &board,
        &dir_ipc,
        &FabOptions {
            bom_preset: Some(AssemblyPreset::Ipc),
            cpl_preset: Some(AssemblyPreset::Ipc),
            bom_include_dnp: Some(true),
            ..Default::default()
        },
    )
    .unwrap();
    let bom_ipc = fs::read_to_string(&m_ipc.bom_csv).unwrap();
    let cpl_ipc = fs::read_to_string(&m_ipc.cpl_csv).unwrap();
    assert!(bom_ipc.starts_with("Item,Designator,Qty,Value,Footprint,MPN,MountType,DNP\n"));
    assert!(bom_ipc.contains(",R_DNP,1,4k7,R_0603,DNP-PART,SMD,yes\n"));
    assert!(cpl_ipc.starts_with("Designator,Value,Footprint,PosX,PosY,Rotation,Side\n"));
    assert!(cpl_ipc.contains("R2,,R_0603,16.0000,15.0000,180.00,bottom\n"));

    let spec_toml = r#"
name = "tmpl"
size_nm = [20000000, 10000000]
[fab]
bom_preset = "ipc"
cpl_preset = "pcbway"
bom_include_dnp = true
[[fab.bom_columns]]
header = "PartRef"
field = "designator"
[[fab.bom_columns]]
header = "MountSide"
field = "side"
[[fab.cpl_columns]]
header = "Ref"
field = "designator"
[[fab.cpl_columns]]
header = "X"
field = "x_mm"
"#;
    let parsed_spec: BoardSpec = toml::from_str(spec_toml).unwrap();
    let round_toml = toml::to_string(&parsed_spec).unwrap();
    let re_spec: BoardSpec = toml::from_str(&round_toml).unwrap();
    assert_eq!(re_spec.fab, parsed_spec.fab);

    board.fab.bom_columns = vec![BomColumnSpec {
        header: "Refs".into(),
        field: BomField::Designator,
    }];
    board.fab.cpl_columns = vec![CplColumnSpec {
        header: "Part".into(),
        field: CplField::Designator,
    }];
    let dir_prec = fresh_tmp_dir("bom_prec");
    let m_prec = export_fab(
        &board,
        &dir_prec,
        &FabOptions {
            bom_columns: Some(vec![BomColumnSpec {
                header: "OverrideRef".into(),
                field: BomField::Designator,
            }]),
            ..Default::default()
        },
    )
    .unwrap();
    assert!(
        fs::read_to_string(&m_prec.bom_csv)
            .unwrap()
            .starts_with("OverrideRef\n")
    );
    assert!(
        fs::read_to_string(&m_prec.cpl_csv)
            .unwrap()
            .starts_with("Part\n")
    );

    let bad_fab = FabConfig {
        bom_columns: vec![BomColumnSpec {
            header: "   ".into(),
            field: BomField::Qty,
        }],
        ..Default::default()
    };
    assert!(bad_fab.validate().is_err());
}

#[test]
fn ipc356_fixed_columns_aliasing_vias_masks_and_slots() {
    let board = build_rich_test_board();
    let text = render_ipc356(&board).unwrap();
    assert!(text.ends_with("999\n"));
    assert!(text.contains("P  UNITS CUST 1\n"));
    assert!(text.contains("P  NNAME00001 VERY_LONG_SIGNAL_NET_NAME_01\n"));

    let mut recs: HashMap<String, Vec<&str>> = HashMap::new();
    for line in text.lines() {
        assert!(line.len() <= 80, "line too long: {line}");
        if line.starts_with("317")
            || line.starts_with("327")
            || line.starts_with("307")
            || line.starts_with("367")
        {
            let expected_len = if line.starts_with("307") { 80 } else { 74 };
            assert_eq!(line.len(), expected_len, "bad record length: '{line}'");
            assert_eq!(&line[17..20], "   ");
            assert_eq!(line.as_bytes()[41] as char, 'X');
            assert_eq!(line.as_bytes()[49] as char, 'Y');
            assert_eq!(line.as_bytes()[57] as char, 'X');
            assert_eq!(line.as_bytes()[62] as char, 'Y');
            assert_eq!(line.as_bytes()[67] as char, 'R');
            assert_eq!(line.as_bytes()[71] as char, ' ');
            let rtype = line[0..3].to_string();
            recs.entry(rtype).or_default().push(line);
        }
    }
    assert!(!recs["327"].is_empty());
    assert!(!recs["317"].is_empty());
    assert!(!recs["307"].is_empty());
    assert!(!recs["367"].is_empty());

    let npth_line = recs["367"][0];
    assert_eq!(&npth_line[3..17], "N/C           ");
    assert_eq!(&npth_line[32..38], "D3200U");
    assert_eq!(&npth_line[38..41], "A00");
    assert_eq!(&npth_line[41..57], "X+005000Y+005000");
    assert_eq!(&npth_line[62..67], "Y0000");

    let blind_top = recs["307"]
        .iter()
        .find(|l| &l[41..57] == "X+018000Y+010000")
        .unwrap();
    assert_eq!(&blind_top[38..41], "A01");
    assert_eq!(&blind_top[62..67], "Y0000");
    assert_eq!(&blind_top[72..74], "S2");
    assert_eq!(&blind_top[74..80], "L01L02");

    let blind_bot = recs["307"]
        .iter()
        .find(|l| &l[41..57] == "X+020000Y+010000")
        .unwrap();
    assert_eq!(&blind_bot[38..41], "A02");
    assert_eq!(&blind_bot[72..74], "S1");
    assert_eq!(&blind_bot[74..80], "L03L04");

    let buried = recs["307"]
        .iter()
        .find(|l| &l[41..57] == "X+022000Y+010000")
        .unwrap();
    assert_eq!(&buried[38..41], "   ");
    assert_eq!(&buried[72..74], "S3");
    assert_eq!(&buried[74..80], "L02L03");

    let tht_missing_fmask = recs["317"]
        .iter()
        .find(|l| l[20..26].trim() == "S1")
        .unwrap();
    assert_eq!(&tht_missing_fmask[72..74], "S1");
    assert_eq!(&tht_missing_fmask[67..71], "R090");
    assert!(text.contains("C  SLOT S1-1"));
}

fn validate_balanced_xml(xml: &str) {
    assert!(xml.starts_with("<?xml version=\"1.0\" encoding=\"UTF-8\"?>"));
    let mut stack: Vec<String> = Vec::new();
    let bytes = xml.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'<' {
            let end = xml[i + 1..].find('>').expect("unclosed tag") + i + 1;
            let tag = &xml[i + 1..end];
            if tag.starts_with('?') || tag.starts_with('!') {
                i = end + 1;
                continue;
            }
            if let Some(rest) = tag.strip_prefix('/') {
                let name = rest.split_whitespace().next().unwrap();
                let popped = stack.pop().expect("unexpected closing tag");
                assert_eq!(popped, name, "mismatched XML tag");
            } else {
                let self_close = tag.ends_with('/');
                let name = tag
                    .trim_end_matches('/')
                    .split_whitespace()
                    .next()
                    .unwrap()
                    .to_string();
                if !self_close {
                    stack.push(name);
                }
            }
            i = end + 1;
        } else {
            i += 1;
        }
    }
    assert!(stack.is_empty(), "unclosed XML tags: {stack:?}");
}

#[test]
fn ipc2581_xml_validates_tags_escapes_and_sections() {
    let mut board = build_rich_test_board();
    board.name = "A&B <Rev> \"1\" 'test'".into();
    board.placements[0].value = "10k <1%> & Co".into();
    let xml = render_ipc2581(&board).unwrap();
    validate_balanced_xml(&xml);

    assert!(xml.contains("<IPC-2581 revision=\"B\" xmlns=\"http://webstds.ipc.org/2581\">"));
    assert!(xml.contains("A&amp;B &lt;Rev&gt; &quot;1&quot; &apos;test&apos;"));
    assert!(xml.contains("10k &lt;1%&gt; &amp; Co"));
    assert!(!xml.contains("<Surface>"));
    for required in [
        "<Content roleRef=\"Owner\">",
        "<DictionaryStandard units=\"MILLIMETER\">",
        "<Circle ",
        "<RectRound ",
        "<Oval ",
        "<Contour>",
        "<DictionaryLineDesc units=\"MILLIMETER\">",
        "<LogisticHeader>",
        "<HistoryRecord ",
        "<Bom ",
        "<Ecad ",
        "<Stackup ",
        "<Profile>",
        "<Cutout>",
        "<Package ",
        "<Component ",
        "<LogicalNet ",
        "<LayerFeature layerRef=\"F.Cu\">",
        "<Hole ",
        "<SlotCavity ",
    ] {
        assert!(
            xml.contains(required),
            "missing IPC-2581 section {required}"
        );
    }
}

#[test]
fn cli_fab_flags_zip_ipc356_ipc2581_and_formats() {
    let board = build_rich_test_board();
    let dir = fresh_tmp_dir("cli");
    let in_path = dir.join("board.json");
    let out_dir = dir.join("fab");
    boardc::ir::save_board_json(&board, &in_path).unwrap();

    let out = Command::new(env!("CARGO_BIN_EXE_boardc"))
        .args([
            "fab",
            in_path.to_str().unwrap(),
            "-o",
            out_dir.to_str().unwrap(),
            "--zip",
            "--ipc356",
            "--ipc2581",
            "--bom-format",
            "pcbway",
            "--cpl-format",
            "ipc",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let man: FabManifest = serde_json::from_slice(&out.stdout).unwrap();
    assert!(man.zip_file.as_ref().unwrap().exists());
    assert!(man.ipc356_file.as_ref().unwrap().exists());
    assert!(man.ipc2581_file.as_ref().unwrap().exists());
    let zip_entries = parse_zip_store(&fs::read(man.zip_file.unwrap()).unwrap());
    assert!(zip_entries.contains_key("bundle_test.ipc"));
    assert!(!zip_entries.contains_key("bundle_test-ipc2581.xml"));
    assert!(
        fs::read_to_string(&man.bom_csv)
            .unwrap()
            .starts_with("Item #,")
    );
    assert!(
        fs::read_to_string(&man.cpl_csv)
            .unwrap()
            .starts_with("Designator,Value,Footprint,PosX,PosY,Rotation,Side")
    );
}

#[test]
fn bom_cpl_fab_config_does_not_bust_zones_or_drc_cache() {
    let mut board = build_rich_test_board();
    board.filled_pours.clear();
    board.filled_teardrops.clear();
    board.rules.silk_to_mask_nm = Some(mm(0.15));
    board.via_stitching.push(ViaStitchSpec {
        net: "GND".into(),
        tented: false,
        ..Default::default()
    });
    let cache_dir = fresh_tmp_dir("pipeline_fab_cache");
    let opts = BuildOptions {
        cache_dir: cache_dir.clone(),
        use_cache: true,
        emit_outputs: false,
        ..Default::default()
    };
    let r1 = compile_board(board.clone(), &opts).unwrap();
    assert!(!r1.stage_hit(StageKind::Zones));
    assert!(!r1.stage_hit(StageKind::Drc));

    board.fab.bom_preset = AssemblyPreset::Macrofab;
    board.fab.cpl_preset = AssemblyPreset::Ipc;
    board.fab.bom_include_dnp = true;
    board.fab.cpl_include_dnp = true;
    board.fab.cpl_preset_offsets = true;
    board.fab.bom_columns = vec![BomColumnSpec {
        header: "Ref".into(),
        field: BomField::Designator,
    }];
    board.fab.cpl_columns = vec![CplColumnSpec {
        header: "Ref".into(),
        field: CplField::Designator,
    }];
    let r2 = compile_board(board.clone(), &opts).unwrap();
    assert!(
        r2.stage_hit(StageKind::Zones),
        "Zones cache busted by BOM/CPL edit: r1={:?}, r2={:?}",
        r1.stages,
        r2.stages
    );
    assert!(
        r2.stage_hit(StageKind::Drc),
        "DRC cache busted by BOM/CPL edit: r1={:?}, r2={:?}",
        r1.stages,
        r2.stages
    );

    board.fab.auto_refdes = AutoRefdes::Off;
    let r3 = compile_board(board, &opts).unwrap();
    assert!(
        !r3.stage_hit(StageKind::Zones),
        "Zones cache must bust on auto_refdes change"
    );
    assert!(
        !r3.stage_hit(StageKind::Drc),
        "DRC cache must bust on auto_refdes change"
    );
}

#[test]
fn ipc356_net_bijection_zero_drill_poly_center_and_wrapping() {
    let long_net = format!("NET_{}", "A123456789".repeat(8));
    let mut footprints = BTreeMap::new();
    footprints.insert(
        "TEST_FP".into(),
        FootprintDef {
            name: "TEST_FP".into(),
            pads: vec![
                PadDef {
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
                },
                PadDef {
                    name: "2".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Rect {
                        width: mm(1.0),
                        height: mm(0.6),
                    },
                    pos: Pt::new(mm(2.0), 0),
                    rot_deg: 0.0,
                    drill_nm: None,
                    drill_size_nm: None,
                    layers: vec!["F.Cu".into(), "F.Mask".into()],
                    mask_margin_nm: None,
                    paste_margin_nm: None,
                },
                PadDef {
                    name: "3".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Poly {
                        verts: vec![
                            Pt::new(0, mm(-0.2)),
                            Pt::new(mm(2.0), mm(-0.2)),
                            Pt::new(mm(2.0), mm(0.2)),
                            Pt::new(0, mm(0.2)),
                        ],
                    },
                    pos: Pt::new(mm(1.0), 0),
                    rot_deg: 0.0,
                    drill_nm: None,
                    drill_size_nm: None,
                    layers: vec!["F.Cu".into(), "F.Mask".into()],
                    mask_margin_nm: None,
                    paste_margin_nm: None,
                },
                PadDef {
                    name: "4".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Circle { diameter: mm(0.8) },
                    pos: Pt::new(mm(4.0), 0),
                    rot_deg: 0.0,
                    drill_nm: None,
                    drill_size_nm: None,
                    layers: vec!["F.Cu".into(), "F.Mask".into()],
                    mask_margin_nm: None,
                    paste_margin_nm: None,
                },
                PadDef {
                    name: "5".into(),
                    kind: PadKind::Smd,
                    shape: PadShape::Circle { diameter: mm(0.8) },
                    pos: Pt::new(mm(6.0), 0),
                    rot_deg: 0.0,
                    drill_nm: None,
                    drill_size_nm: None,
                    layers: vec!["F.Cu".into(), "F.Mask".into()],
                    mask_margin_nm: None,
                    paste_margin_nm: None,
                },
            ],
            courtyard: Vec::new(),
            graphics: Vec::new(),
            keepouts: Vec::new(),
            models: Vec::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
            pin_types: BTreeMap::new(),
            pin_labels: BTreeMap::new(),
        },
    );
    let board = BoardIr {
        name: "ipc356_edge".into(),
        title: None,
        revision: None,
        outline: vec![
            Pt::new(0, 0),
            Pt::new(mm(30.0), 0),
            Pt::new(mm(30.0), mm(20.0)),
            Pt::new(0, mm(20.0)),
        ],
        cutouts: Vec::new(),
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
        placements: vec![Placement {
            refdes: "U1".into(),
            footprint: "TEST_FP".into(),
            pos: Pt::new(mm(10.0), mm(10.0)),
            rot_deg: 90.0,
            pin_nets: BTreeMap::from([
                ("1".into(), "VIN 5V".into()),
                ("2".into(), "VIN_5V".into()),
                ("3".into(), "N/C".into()),
                ("4".into(), long_net.clone()),
            ]),
            ..Default::default()
        }],
        keepouts: Vec::new(),
        pours: Vec::new(),
        filled_pours: Vec::new(),
        tracks: Vec::new(),
        vias: vec![Via {
            net: "VIN_5V".into(),
            pos: Pt::new(mm(5.0), mm(5.0)),
            diameter: mm(0.5),
            drill: 0,
            layers: ("F.Cu".into(), "B.Cu".into()),
            locked: false,
            tented: false,
        }],
        via_stitching: Vec::new(),
        teardrops: Default::default(),
        filled_teardrops: Vec::new(),
        net_classes: BTreeMap::new(),
        nets: BTreeMap::new(),
        rules: Default::default(),
        constraints: Default::default(),
        graphics: Vec::new(),
        stackup: Default::default(),
        fab: Default::default(),
    };
    let text = render_ipc356(&board).unwrap();
    for line in text.lines() {
        assert!(line.len() <= 80, "line exceeds 80 cols: {line}");
    }
    assert!(
        text.contains("\n0  "),
        "expected 0   continuation line for >66-char net:\n{text}"
    );
    assert!(
        !text.contains("D0001P"),
        "zero-drill via must be skipped:\n{text}"
    );
    let u1_1 = text.lines().find(|l| l.contains("U1    -1")).unwrap();
    let u1_2 = text.lines().find(|l| l.contains("U1    -2")).unwrap();
    let u1_3 = text.lines().find(|l| l.contains("U1    -3")).unwrap();
    let u1_5 = text.lines().find(|l| l.contains("U1    -5")).unwrap();
    assert_eq!(&u1_2[3..17], "VIN_5V        ");
    assert_ne!(&u1_1[3..17], &u1_2[3..17]);
    assert_ne!(&u1_3[3..17], "N/C           ");
    assert_eq!(&u1_5[3..17], "N/C           ");
    assert_eq!(&u1_1[62..67], "Y0000");
    assert_ne!(&u1_2[62..67], "Y0000");
    assert_eq!(&u1_3[41..57], "X+010000Y+012000");
}

#[test]
fn ipc2581_xform_nets_layers_masks_graphics_and_control_chars() {
    let fp_pads = vec![
        PadDef {
            name: "1".into(),
            kind: PadKind::Smd,
            shape: PadShape::Rect {
                width: mm(1.2),
                height: mm(0.6),
            },
            pos: Pt::new(mm(-1.0), 0),
            rot_deg: 10.0,
            drill_nm: None,
            drill_size_nm: None,
            layers: vec!["*.Cu".into(), "F.Mask".into(), "F.Paste".into()],
            mask_margin_nm: Some(mm(-1.0)),
            paste_margin_nm: None,
        },
        PadDef {
            name: "2".into(),
            kind: PadKind::Smd,
            shape: PadShape::Rect {
                width: mm(1.2),
                height: mm(0.6),
            },
            pos: Pt::new(mm(1.0), 0),
            rot_deg: 0.0,
            drill_nm: None,
            drill_size_nm: None,
            layers: vec!["*.Cu".into(), "F.Mask".into(), "F.Paste".into()],
            mask_margin_nm: None,
            paste_margin_nm: None,
        },
    ];
    let mut footprints = BTreeMap::new();
    footprints.insert(
        "FP_ROT".into(),
        FootprintDef {
            name: "FP_ROT".into(),
            pads: fp_pads,
            courtyard: Vec::new(),
            graphics: vec![
                Graphic::Line {
                    layer: "F.Cu".into(),
                    a: Pt::new(0, 0),
                    b: Pt::new(mm(0.5), 0),
                    width: mm(0.15),
                },
                Graphic::Line {
                    layer: "F.Mask".into(),
                    a: Pt::new(0, 0),
                    b: Pt::new(mm(0.4), 0),
                    width: mm(0.15),
                },
                Graphic::Line {
                    layer: "F.Paste".into(),
                    a: Pt::new(0, 0),
                    b: Pt::new(mm(0.3), 0),
                    width: mm(0.15),
                },
            ],
            keepouts: Vec::new(),
            models: Vec::new(),
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
            pin_types: BTreeMap::new(),
            pin_labels: BTreeMap::new(),
        },
    );
    let board_1layer = BoardIr {
        name: "Ctrl\x01Char\x07Board".into(),
        title: None,
        revision: None,
        outline: vec![
            Pt::new(0, 0),
            Pt::new(mm(20.0), 0),
            Pt::new(mm(20.0), mm(20.0)),
            Pt::new(0, mm(20.0)),
        ],
        cutouts: Vec::new(),
        layers: vec![LayerDef {
            name: "TOP_CUSTOM".into(),
            kind: LayerKind::Signal,
            side: Some(Side::Top),
            thickness_nm: None,
        }],
        footprints,
        placements: vec![Placement {
            refdes: "U2".into(),
            footprint: "FP_ROT".into(),
            pos: Pt::new(mm(10.0), mm(10.0)),
            rot_deg: 30.0,
            side: Side::Bottom,
            cpl_rotation_offset_deg: 90.0,
            ..Default::default()
        }],
        keepouts: Vec::new(),
        pours: Vec::new(),
        filled_pours: Vec::new(),
        tracks: Vec::new(),
        vias: Vec::new(),
        via_stitching: Vec::new(),
        teardrops: Default::default(),
        filled_teardrops: Vec::new(),
        net_classes: BTreeMap::new(),
        nets: BTreeMap::from([(
            "NET_FROM_BOARD_NETS".into(),
            NetDef {
                name: "NET_FROM_BOARD_NETS".into(),
                pins: vec![("U2".into(), "1".into())],
                ..Default::default()
            },
        )]),
        rules: Default::default(),
        constraints: Default::default(),
        graphics: vec![Graphic::Line {
            layer: "TOP_CUSTOM".into(),
            a: Pt::new(mm(2.0), mm(2.0)),
            b: Pt::new(mm(4.0), mm(2.0)),
            width: mm(0.2),
        }],
        stackup: Default::default(),
        fab: Default::default(),
    };
    let xml = render_ipc2581(&board_1layer).unwrap();
    validate_balanced_xml(&xml);
    assert!(!xml.contains('\x01') && !xml.contains('\x07'));
    assert!(!xml.contains("<Surface>"));
    assert!(!xml.contains("<Features/>") && !xml.contains("<Features>\n          </Features>"));
    assert!(!xml.contains("layerRef=\"B.Cu\"") && !xml.contains("layerRef=\"F.Cu\""));
    assert!(xml.contains("layerRef=\"TOP_CUSTOM\""));
    assert!(xml.contains("<Xform rotation=\"160.00\" mirror=\"true\"/>"));
    assert!(xml.contains("<Xform rotation=\"150.00\" mirror=\"true\"/>"));
    assert!(xml.contains("<Set net=\"NET_FROM_BOARD_NETS\">"));
    assert!(xml.contains("<Set>\n"));
    let fmask_sec = xml
        .split("layerRef=\"F.Mask\"")
        .nth(1)
        .unwrap()
        .split("</LayerFeature>")
        .next()
        .unwrap();
    let bmask_sec = xml
        .split("layerRef=\"B.Mask\"")
        .nth(1)
        .unwrap()
        .split("</LayerFeature>")
        .next()
        .unwrap();
    assert!(!bmask_sec.contains("rotation=\"160.00\""));
    assert!(fmask_sec.contains("<Line ") || bmask_sec.contains("<Line "));
    let bpaste_sec = xml
        .split("layerRef=\"B.Paste\"")
        .nth(1)
        .unwrap()
        .split("</LayerFeature>")
        .next()
        .unwrap();
    assert!(bpaste_sec.contains("<Pad>") && bpaste_sec.contains("<Line "));
    let bsilk_sec = xml
        .split("layerRef=\"B.SilkS\"")
        .nth(1)
        .unwrap()
        .split("</LayerFeature>")
        .next()
        .unwrap();
    assert!(bsilk_sec.contains("<Line ") && bsilk_sec.contains("<Pad>"));

    let mut declared: HashSet<&str> = HashSet::new();
    for seg in xml.split("<Layer name=\"").skip(1) {
        if let Some(name) = seg.split('"').next() {
            declared.insert(name);
        }
    }
    for seg in xml.split("layerRef=\"").skip(1) {
        if let Some(lref) = seg.split('"').next() {
            assert!(declared.contains(lref), "dangling layerRef=\"{lref}\"");
        }
    }
}

#[test]
fn ipc356_refdes_bijection_collisions_wrapping_and_slots() {
    let mut board = build_rich_test_board();
    board.placements.clear();
    board.tracks.clear();
    board.filled_pours.clear();
    board.filled_teardrops.clear();

    let very_long_refdes = format!("LONG_SUBCIRCUIT_{}", "X123456789".repeat(7));
    let spoof_refdes = format!("{}REFDES RD9999 X", "A".repeat(63));
    board.name = "B".repeat(60);
    board.placements.extend([
        Placement {
            refdes: "LIML_R1".into(),
            footprint: "R_0603".into(),
            pos: Pt::new(mm(5.0), mm(5.0)),
            pin_nets: BTreeMap::from([("1".into(), "NET_A".into()), ("2".into(), "GND".into())]),
            ..Default::default()
        },
        Placement {
            refdes: "LIML_R2".into(),
            footprint: "R_0603".into(),
            pos: Pt::new(mm(10.0), mm(5.0)),
            pin_nets: BTreeMap::from([("1".into(), "NET_B".into()), ("2".into(), "GND".into())]),
            ..Default::default()
        },
        Placement {
            refdes: "LIML_R".into(),
            footprint: "R_0603".into(),
            pos: Pt::new(mm(15.0), mm(5.0)),
            pin_nets: BTreeMap::from([("1".into(), "NET_C".into()), ("2".into(), "GND".into())]),
            ..Default::default()
        },
        Placement {
            refdes: "RD0001".into(),
            footprint: "R_0603".into(),
            pos: Pt::new(mm(20.0), mm(5.0)),
            pin_nets: BTreeMap::from([("1".into(), "NET_D".into()), ("2".into(), "GND".into())]),
            ..Default::default()
        },
        Placement {
            refdes: "U 1".into(),
            footprint: "R_0603".into(),
            pos: Pt::new(mm(25.0), mm(5.0)),
            pin_nets: BTreeMap::from([("1".into(), "NET_E".into()), ("2".into(), "GND".into())]),
            ..Default::default()
        },
        Placement {
            refdes: "U_1".into(),
            footprint: "R_0603".into(),
            pos: Pt::new(mm(30.0), mm(5.0)),
            pin_nets: BTreeMap::from([("1".into(), "NET_F".into()), ("2".into(), "GND".into())]),
            ..Default::default()
        },
        Placement {
            refdes: "VIA".into(),
            footprint: "R_0603".into(),
            pos: Pt::new(mm(35.0), mm(5.0)),
            pin_nets: BTreeMap::from([("1".into(), "NET_G".into()), ("2".into(), "GND".into())]),
            ..Default::default()
        },
        Placement {
            refdes: String::new(),
            footprint: "R_0603".into(),
            pos: Pt::new(mm(5.0), mm(12.0)),
            pin_nets: BTreeMap::from([("1".into(), "NET_H".into()), ("2".into(), "GND".into())]),
            ..Default::default()
        },
        Placement {
            refdes: very_long_refdes.clone(),
            footprint: "R_0603".into(),
            pos: Pt::new(mm(10.0), mm(12.0)),
            pin_nets: BTreeMap::from([("1".into(), "NET_I".into()), ("2".into(), "GND".into())]),
            ..Default::default()
        },
        Placement {
            refdes: spoof_refdes.clone(),
            footprint: "R_0603".into(),
            pos: Pt::new(mm(15.0), mm(12.0)),
            pin_nets: BTreeMap::from([("1".into(), "NET_J".into()), ("2".into(), "GND".into())]),
            ..Default::default()
        },
        Placement {
            refdes: "SLOT_LONG_REFDES".into(),
            footprint: "SLOT_PAD".into(),
            pos: Pt::new(mm(25.0), mm(20.0)),
            rot_deg: 90.0,
            pin_nets: BTreeMap::from([("1".into(), "GND".into()), ("2".into(), "VCC".into())]),
            ..Default::default()
        },
    ]);

    let text = render_ipc356(&board).unwrap();
    let gen_line = text
        .lines()
        .find(|l| l.starts_with("C  Generated by boardc "))
        .expect("generator header line");
    assert!(
        gen_line.len() <= 80,
        "header line exceeds 80 cols: {gen_line}"
    );
    for line in text.lines() {
        assert!(line.len() <= 80, "line exceeds 80 cols: {line}");
        if line.starts_with("317")
            || line.starts_with("327")
            || line.starts_with("307")
            || line.starts_with("367")
        {
            let expected_len = if line.starts_with("307") { 80 } else { 74 };
            assert_eq!(line.len(), expected_len, "bad record length: '{line}'");
        }
    }

    let mut alias_to_raw: HashMap<String, String> = HashMap::new();
    let mut raw_to_alias: HashMap<String, String> = HashMap::new();
    let lines: Vec<&str> = text.lines().collect();
    let mut i = 0;
    while i < lines.len() {
        if let Some(rest) = lines[i].strip_prefix("C  REFDES ") {
            let (alias, mut raw_acc) = match rest.split_once(' ') {
                Some((a, r)) => (a.to_string(), r.to_string()),
                None => {
                    assert!(
                        !lines[i].ends_with(' '),
                        "empty raw refdes must not have trailing space: {:?}",
                        lines[i]
                    );
                    (rest.to_string(), String::new())
                }
            };
            while i + 1 < lines.len() && lines[i + 1].starts_with("C  REFDES+ ") {
                i += 1;
                raw_acc.push_str(&lines[i][11..]);
            }
            assert_eq!(alias.len(), 6, "alias must be 6 chars: {alias}");
            assert_ne!(alias, "VIA");
            assert_ne!(alias, "RD0001", "literal RD0001 must remain reserved");
            assert!(
                alias_to_raw
                    .insert(alias.clone(), raw_acc.clone())
                    .is_none()
            );
            assert!(raw_to_alias.insert(raw_acc, alias).is_none());
        }
        i += 1;
    }

    let long_alias = raw_to_alias.get(&very_long_refdes).expect("long alias");
    assert!(
        text.contains(&format!("C  REFDES {long_alias} ")),
        "expected C  REFDES header for long refdes:\n{text}"
    );
    assert!(
        text.contains("C  REFDES+ REFDES RD9999 X\n"),
        "expected C  REFDES+ continuation for spoof refdes:\n{text}"
    );
    assert!(raw_to_alias.contains_key(&spoof_refdes));
    assert!(!raw_to_alias.contains_key("X"));
    assert!(!alias_to_raw.contains_key("RD9999"));
    let r1_alias = raw_to_alias.get("LIML_R1").unwrap();
    let r2_alias = raw_to_alias.get("LIML_R2").unwrap();
    assert_ne!(r1_alias, r2_alias);
    assert_ne!(r1_alias, "LIML_R");
    assert_ne!(r2_alias, "LIML_R");
    assert!(!raw_to_alias.contains_key("LIML_R"));
    assert!(!raw_to_alias.contains_key("RD0001"));
    assert!(!raw_to_alias.contains_key("U_1"));
    assert!(raw_to_alias.contains_key("U 1"));
    assert!(raw_to_alias.contains_key("VIA"));
    assert!(raw_to_alias.contains_key(""));

    let slot_alias = raw_to_alias.get("SLOT_LONG_REFDES").unwrap();
    assert!(
        text.contains(&format!("C  SLOT {slot_alias}-1 X=1.600mm Y=0.800mm R=090")),
        "expected C  SLOT using aliased token {slot_alias}:\n{text}"
    );

    let mut seen_ref_pin: HashMap<(String, String), String> = HashMap::new();
    for line in &lines {
        if line.starts_with("317") || line.starts_with("327") {
            let net = line[3..17].trim().to_string();
            let refdes = line[20..26].trim().to_string();
            let pin = line[27..31].trim().to_string();
            if refdes != "VIA" {
                let prev = seen_ref_pin.insert((refdes.clone(), pin.clone()), net.clone());
                assert!(
                    prev.is_none(),
                    "duplicate (RefDes, Pin) ({refdes}, {pin}) across nets {prev:?} and {net}"
                );
            }
        }
    }
    let net_a_rec = lines
        .iter()
        .find(|l| l.starts_with("327NET_A"))
        .expect("NET_A record");
    let net_b_rec = lines
        .iter()
        .find(|l| l.starts_with("327NET_B"))
        .expect("NET_B record");
    assert_eq!(net_a_rec[20..26].trim(), r1_alias);
    assert_eq!(net_b_rec[20..26].trim(), r2_alias);
}

#[test]
fn jlcpcb_cpl_preset_offsets_sot23_and_cli_toml_precedence() {
    let mut footprints = BTreeMap::new();
    footprints.insert(
        "SOT23_3".into(),
        FootprintSpec::Sot23 {
            pin_count: 3,
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
        },
    );
    footprints.insert(
        "SOT23_5".into(),
        FootprintSpec::Sot23 {
            pin_count: 5,
            height_nm: None,
            cpl_offset_nm: None,
            via_at_smd: None,
            pin_types: BTreeMap::new(),
            pin_names: BTreeMap::new(),
        },
    );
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
    let spec = BoardSpec {
        name: "sot23_cpl".into(),
        size_nm: Some([mm(30.0), mm(20.0)]),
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
        placements: vec![
            Placement {
                refdes: "Q1".into(),
                footprint: "SOT23_3".into(),
                pos: Pt::new(mm(5.0), mm(10.0)),
                rot_deg: 0.0,
                side: Side::Top,
                ..Default::default()
            },
            Placement {
                refdes: "Q2".into(),
                footprint: "SOT23_3".into(),
                pos: Pt::new(mm(10.0), mm(10.0)),
                rot_deg: 90.0,
                side: Side::Top,
                ..Default::default()
            },
            Placement {
                refdes: "Q3".into(),
                footprint: "SOT23_3".into(),
                pos: Pt::new(mm(15.0), mm(10.0)),
                rot_deg: 0.0,
                side: Side::Bottom,
                ..Default::default()
            },
            Placement {
                refdes: "Q4".into(),
                footprint: "SOT23_3".into(),
                pos: Pt::new(mm(20.0), mm(10.0)),
                rot_deg: 0.0,
                side: Side::Top,
                cpl_rotation_offset_deg: 90.0,
                ..Default::default()
            },
            Placement {
                refdes: "R1".into(),
                footprint: "R_0603".into(),
                pos: Pt::new(mm(5.0), mm(5.0)),
                rot_deg: 0.0,
                side: Side::Top,
                ..Default::default()
            },
            Placement {
                refdes: "U1".into(),
                footprint: "SOT23_5".into(),
                pos: Pt::new(mm(25.0), mm(10.0)),
                rot_deg: 0.0,
                side: Side::Top,
                ..Default::default()
            },
        ],
        ..Default::default()
    };
    let board = BoardIr::from_spec(&spec).unwrap();
    assert!(board.fab.is_default());

    let cpl_rots = |path: &PathBuf| -> HashMap<String, String> {
        fs::read_to_string(path)
            .unwrap()
            .lines()
            .skip(1)
            .map(|l| {
                let cols: Vec<&str> = l.split(',').collect();
                (cols[0].to_string(), cols[4].to_string())
            })
            .collect()
    };

    let dir_off = fresh_tmp_dir("cpl_off");
    let m_off = export_fab(&board, &dir_off, &FabOptions::default()).unwrap();
    let rots_off = cpl_rots(&m_off.cpl_csv);
    assert_eq!(rots_off["Q1"], "0.00");
    assert_eq!(rots_off["Q2"], "90.00");
    assert_eq!(rots_off["Q3"], "180.00");
    assert_eq!(rots_off["Q4"], "90.00");
    assert_eq!(rots_off["R1"], "0.00");
    assert_eq!(rots_off["U1"], "0.00");

    let dir_on = fresh_tmp_dir("cpl_on");
    let m_on = export_fab(
        &board,
        &dir_on,
        &FabOptions {
            cpl_preset_offsets: Some(true),
            ..Default::default()
        },
    )
    .unwrap();
    let rots_on = cpl_rots(&m_on.cpl_csv);
    assert_eq!(rots_on["Q1"], "270.00");
    assert_eq!(rots_on["Q2"], "0.00");
    assert_eq!(rots_on["Q3"], "90.00");
    assert_eq!(rots_on["Q4"], "0.00");
    assert_eq!(rots_on["R1"], "0.00");
    assert_eq!(rots_on["U1"], "0.00");

    for (name, preset) in [
        ("pcbway", AssemblyPreset::Pcbway),
        ("ipc", AssemblyPreset::Ipc),
    ] {
        let dir_p = fresh_tmp_dir(&format!("cpl_{name}"));
        let m_p = export_fab(
            &board,
            &dir_p,
            &FabOptions {
                cpl_preset: Some(preset),
                cpl_preset_offsets: Some(true),
                ..Default::default()
            },
        )
        .unwrap();
        let cpl_text = fs::read_to_string(&m_p.cpl_csv).unwrap();
        let q1_row = cpl_text.lines().find(|l| l.starts_with("Q1,")).unwrap();
        assert!(
            q1_row.contains(",0.00"),
            "unexpected offset for {name}: {q1_row}"
        );
    }

    let toml_src = r#"
name = "sot23_toml"
size_nm = [20000000, 10000000]
[fab]
cpl_preset_offsets = true
[footprints.SOT23_3]
kind = "sot23"
pin_count = 3
[[placements]]
refdes = "Q1"
footprint = "SOT23_3"
pos = [10000000, 5000000]
"#;
    let parsed: BoardSpec = toml::from_str(toml_src).unwrap();
    assert!(parsed.fab.cpl_preset_offsets);
    let round_toml = toml::to_string(&parsed).unwrap();
    let reparsed: BoardSpec = toml::from_str(&round_toml).unwrap();
    assert!(reparsed.fab.cpl_preset_offsets);

    let dir_cli = fresh_tmp_dir("cpl_cli");
    let spec_path = dir_cli.join("board.toml");
    fs::write(&spec_path, toml_src).unwrap();
    let fab_from_toml = dir_cli.join("fab_toml");
    let out_toml = Command::new(env!("CARGO_BIN_EXE_boardc"))
        .args([
            "fab",
            spec_path.to_str().unwrap(),
            "-o",
            fab_from_toml.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(out_toml.status.success());
    let man_toml: FabManifest = serde_json::from_slice(&out_toml.stdout).unwrap();
    assert_eq!(cpl_rots(&man_toml.cpl_csv)["Q1"], "270.00");

    let fab_no_off = dir_cli.join("fab_no_off");
    let out_no_off = Command::new(env!("CARGO_BIN_EXE_boardc"))
        .args([
            "fab",
            spec_path.to_str().unwrap(),
            "-o",
            fab_no_off.to_str().unwrap(),
            "--no-cpl-preset-offsets",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(out_no_off.status.success());
    let man_no_off: FabManifest = serde_json::from_slice(&out_no_off.stdout).unwrap();
    assert_eq!(cpl_rots(&man_no_off.cpl_csv)["Q1"], "0.00");

    let json_path = dir_cli.join("board.json");
    boardc::ir::save_board_json(&board, &json_path).unwrap();
    let fab_flag = dir_cli.join("fab_flag");
    let out_flag = Command::new(env!("CARGO_BIN_EXE_boardc"))
        .args([
            "fab",
            json_path.to_str().unwrap(),
            "-o",
            fab_flag.to_str().unwrap(),
            "--cpl-preset-offsets",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(out_flag.status.success());
    let man_flag: FabManifest = serde_json::from_slice(&out_flag.stdout).unwrap();
    let rots_flag = cpl_rots(&man_flag.cpl_csv);
    assert_eq!(rots_flag["Q1"], "270.00");
    assert_eq!(rots_flag["Q3"], "90.00");
    assert_eq!(rots_flag["U1"], "0.00");

    let mut bad_board = board.clone();
    bad_board.placements[0].cpl_rotation_offset_deg = f64::NAN;
    let dir_nan = fresh_tmp_dir("cpl_nan");
    let nan_err = export_fab(&bad_board, &dir_nan, &FabOptions::default()).unwrap_err();
    assert!(
        nan_err.contains("non-finite"),
        "unexpected error: {nan_err}"
    );
}

#[test]
fn cpl_offset_nm_transforms_presets_roundtrip_panel_and_bounds() {
    use Side::{Bottom, Top};
    fn xy<'a>(m: &'a HashMap<String, Vec<String>>, r: &str) -> (&'a str, &'a str) {
        (m[r][1].as_str(), m[r][2].as_str())
    }
    let def = FabOptions::default();
    let export_cpl = |b: &BoardIr, tag: &str, opts: &FabOptions| -> HashMap<String, Vec<String>> {
        let csv =
            fs::read_to_string(export_fab(b, &fresh_tmp_dir(tag), opts).unwrap().cpl_csv).unwrap();
        csv.lines()
            .skip(1)
            .map(|l| {
                let c: Vec<String> = l.split(',').map(str::to_string).collect();
                (c[0].clone(), c)
            })
            .collect()
    };

    let off = Pt::new(mm(-0.95), mm(1.43));
    let mut spec: BoardSpec = toml::from_str(
        "name=\"cpl_off\"\nsize_nm=[50000000,40000000]\n\
         [footprints.OFF]\nkind=\"sot23\"\npin_count=3\ncpl_offset_nm=[-950000,1430000]\n\
         [footprints.R]\nkind=\"chip2_pin\"\npackage=\"0603\"\n",
    )
    .unwrap();
    let mk = |r: &str, fp: &str, side, rot_deg, cpl_offset_nm, cpl_rotation_offset_deg| Placement {
        refdes: r.into(),
        footprint: fp.into(),
        pos: Pt::new(mm(20.0), mm(15.0)),
        rot_deg,
        side,
        cpl_offset_nm,
        cpl_rotation_offset_deg,
        ..Default::default()
    };
    let rot_cases = [
        ("T0", Top, 0.0, "19.0500", "16.4300", "270.00"),
        ("T90", Top, 90.0, "18.5700", "14.0500", "0.00"),
        ("T180", Top, 180.0, "20.9500", "13.5700", "90.00"),
        ("T270", Top, 270.0, "21.4300", "15.9500", "180.00"),
        ("T45", Top, 45.0, "18.3171", "15.3394", "315.00"),
        ("B0", Bottom, 0.0, "19.0500", "13.5700", "90.00"),
        ("B90", Bottom, 90.0, "21.4300", "14.0500", "0.00"),
        ("B180", Bottom, 180.0, "20.9500", "16.4300", "270.00"),
        ("B270", Bottom, 270.0, "18.5700", "15.9500", "180.00"),
        ("B45", Bottom, 45.0, "20.3394", "13.3171", "45.00"),
    ];
    let ovr = Some(Pt::new(mm(2.0), mm(-0.5)));
    let r_ovr = Some(Pt::new(mm(0.5), mm(-0.25)));
    spec.placements = rot_cases
        .iter()
        .map(|&(r, s, rot, ..)| mk(r, "OFF", s, rot, None, 0.0))
        .chain([
            mk("Q_ROT", "OFF", Top, 90.0, None, 45.0),
            mk("OVR", "OFF", Top, 90.0, ovr, 0.0),
            mk("ZERO", "OFF", Bottom, 90.0, Some(Pt::new(0, 0)), 0.0),
            mk("R_PLAIN", "R", Top, 90.0, None, 0.0),
            mk("R_OVR", "R", Bottom, 270.0, r_ovr, 0.0),
        ])
        .collect();
    let board = BoardIr::from_spec(&spec).unwrap();

    // JLCPCB mm + preset offsets: cpl_offset_nm rotates by physical pl.rot_deg only.
    let jlc_o = FabOptions {
        cpl_preset_offsets: Some(true),
        ..Default::default()
    };
    let jlc = export_cpl(&board, "cpl_off_jlc", &jlc_o);
    let extra = [
        ("Q_ROT", "18.5700", "14.0500", "45.00"),
        ("OVR", "20.5000", "17.0000", "0.00"),
        ("ZERO", "20.0000", "15.0000", "0.00"),
        ("R_PLAIN", "20.0000", "15.0000", "90.00"),
        ("R_OVR", "20.2500", "14.5000", "270.00"),
    ];
    for (r, ex, ey, erot) in rot_cases
        .iter()
        .map(|&(r, _, _, x, y, t)| (r, x, y, t))
        .chain(extra)
    {
        assert_eq!((xy(&jlc, r), jlc[r][4].as_str()), ((ex, ey), erot), "{r}");
    }

    // MacroFab mil preset emits transformed coordinates in mils (2dp).
    let mf_o = FabOptions {
        cpl_preset: Some(AssemblyPreset::Macrofab),
        ..Default::default()
    };
    let mf = export_cpl(&board, "cpl_off_mf", &mf_o);
    assert_eq!(xy(&mf, "T0"), ("750.00", "646.85"));
    assert_eq!(xy(&mf, "B90"), ("843.70", "553.15"));
    assert_eq!(xy(&mf, "ZERO"), ("787.40", "590.55"));

    // Panelization preserves footprint-level and placement-level cpl_offset_nm across copies.
    let pan_cfg = PanelConfig {
        rows: 1,
        cols: 2,
        rail_sides: RailSides::None,
        tooling_holes: false,
        fiducials: false,
        ..Default::default()
    };
    let pan = export_cpl(
        &panelize_board(&board, &pan_cfg).unwrap().0,
        "cpl_off_pan",
        &def,
    );
    assert_eq!(xy(&pan, "P1_T0"), ("19.0500", "16.4300"));
    assert_eq!(xy(&pan, "P2_T0"), ("69.0500", "16.4300"));
    assert_eq!(xy(&pan, "P2_OVR"), ("70.5000", "17.0000"));
    assert_eq!(xy(&pan, "P2_ZERO"), ("70.0000", "15.0000"));

    // TOML/JSON/BoardSpec::from_ir round-trip and rotated bottom subcircuit (footprint + placement offsets).
    let parsed: BoardSpec = toml::from_str(
        "name=\"rt\"\nsize_nm=[40000000,30000000]\n\
         instances=[{subcircuit=\"PORT\",prefix=\"S1\",pos=[10000000,10000000],rot_deg=90.0,side=\"bottom\"}]\n\
         placements=[{refdes=\"U2\",footprint=\"OFF\",pos=[20000000,15000000],cpl_offset_nm={x=0,y=0}}]\n\
         [footprints.OFF]\nkind=\"sot23\"\npin_count=3\ncpl_offset_nm={x=-950000,y=1430000}\n\
         [footprints.PLAIN]\nkind=\"chip2_pin\"\npackage=\"0603\"\n\
         [subcircuits.PORT]\nplacements=[\
           {refdes=\"J1\",footprint=\"OFF\",pos=[2000000,1000000],rot_deg=90.0},\
           {refdes=\"J2\",footprint=\"PLAIN\",pos=[3000000,0],cpl_offset_nm=[-500000,250000]}]\n",
    )
    .unwrap();
    let (s_toml, s_json) = (
        render_spec_toml(&parsed).unwrap(),
        serde_json::to_string(&parsed).unwrap(),
    );
    assert_eq!(parsed, toml::from_str(&s_toml).unwrap());
    assert_eq!(parsed, serde_json::from_str(&s_json).unwrap());
    let ir = BoardIr::from_spec(&parsed).unwrap();
    assert_eq!(
        ir,
        serde_json::from_str(&serde_json::to_string(&ir).unwrap()).unwrap()
    );
    let back = BoardIr::from_spec(&BoardSpec::from_ir(ir.clone())).unwrap();
    assert_eq!(back.footprints["OFF"].cpl_offset_nm, Some(off));
    let offs: HashMap<_, _> = back
        .placements
        .iter()
        .map(|p| (p.refdes.as_str(), p.cpl_offset_nm))
        .collect();
    assert_eq!(offs["S1_J2"], Some(Pt::new(-500_000, 250_000)));
    assert_eq!(offs["U2"], Some(Pt::new(0, 0)));
    let sub = export_cpl(&ir, "cpl_off_sub", &def);
    assert_eq!(xy(&sub, "S1_J1"), ("10.0500", "10.5700"));
    assert_eq!(xy(&sub, "S1_J2"), ("10.2500", "12.5000"));
    assert_eq!(xy(&sub, "U2"), ("20.0000", "15.0000"));

    // Omit cpl_offset_nm on serialization when None.
    let plain: BoardSpec = toml::from_str(
        "name=\"p\"\nsize_nm=[10000000,10000000]\nplacements=[{refdes=\"R1\",footprint=\"R\",pos=[5000000,5000000]}]\n\
         [footprints.R]\nkind=\"chip2_pin\"\npackage=\"0603\"\n",
    )
    .unwrap();
    let mut bad_ir = BoardIr::from_spec(&plain).unwrap();
    for s in [
        render_spec_toml(&plain).unwrap(),
        serde_json::to_string(&plain).unwrap(),
        serde_json::to_string(&bad_ir).unwrap(),
    ] {
        assert!(!s.contains("cpl_offset_nm"));
    }

    // Reject extreme/overflow cpl_offset_nm in spec validation, IR validation, and direct export_fab.
    let base = "name=\"b\"\nsize_nm=[10000000,10000000]\n[footprints.R]\nkind=\"chip2_pin\"\npackage=\"0603\"\n";
    for (pre, post) in [
        ("", "cpl_offset_nm=[1000000001,0]\n"),
        (
            "placements=[{refdes=\"R1\",footprint=\"R\",pos=[0,0],cpl_offset_nm=[0,-1000000001]}]\n",
            "",
        ),
        (
            "",
            "[subcircuits.S]\nplacements=[{refdes=\"R1\",footprint=\"R\",pos=[0,0],cpl_offset_nm=[-1000000001,0]}]\n",
        ),
    ] {
        let err = BoardIr::from_spec(&toml::from_str(&format!("{pre}{base}{post}")).unwrap())
            .unwrap_err();
        assert!(err.contains("cpl_offset_nm"), "{err}");
    }
    let fab_err = |b: &BoardIr, tag| export_fab(b, &fresh_tmp_dir(tag), &def).unwrap_err();
    for (fp_off, pl_off, tag) in [
        (Some(Pt::new(i64::MAX, 0)), None, "cpl_bad_fp"),
        (None, Some(Pt::new(i64::MIN, 0)), "cpl_bad_pl"),
    ] {
        bad_ir.footprints.get_mut("R").unwrap().cpl_offset_nm = fp_off;
        bad_ir.placements[0].cpl_offset_nm = pl_off;
        let ir_err = validate_board_ir_pins(&bad_ir, Path::new("m.json")).unwrap_err();
        assert!(ir_err.contains("cpl_offset_nm"), "{ir_err}");
        assert!(fab_err(&bad_ir, tag).contains("cpl_offset_nm"));
    }
    bad_ir.placements[0].pos = Pt::new(i64::MAX, 0);
    bad_ir.placements[0].cpl_offset_nm = Some(Pt::new(mm(1.0), 0));
    assert!(fab_err(&bad_ir, "cpl_pos_ov").contains("overflow"));
}
