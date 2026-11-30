use std::collections::{BTreeMap, HashMap, HashSet};
use std::fs;
use std::path::PathBuf;
use std::process::Command;

use boardc::fab::{
    AssemblyPreset, BomColumnSpec, BomField, CplColumnSpec, CplField, FabManifest, FabOptions,
    export_fab, render_ipc356, render_ipc2581,
};
use boardc::ir::{
    AutoRefdes, BoardIr, BoardSpec, FabConfig, FilledPour, FootprintDef, FootprintSpec, Graphic,
    LayerDef, LayerKind, NetDef, PadDef, PadKind, PadShape, Placement, PourPoly, Pt, Side,
    Teardrop, TeardropTarget, Track, Via, ViaStitchSpec, mm,
};
use boardc::pipeline::{BuildOptions, StageKind, compile_board};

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
