use std::collections::{BTreeMap, HashMap, HashSet};
use std::fs;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

use crate::ir::{
    BBoxNm, BoardIr, BoardSpec, FootprintDef, NetDef, Nm, PadKind, PinType, Placement,
    default_two_layer_stackup, mm,
};
use crate::kicad_io::{KicadNetlist, load_kicad_net, parse_kicad_pcb};
use crate::kicad_lib::{
    LibLookup, bare_footprint_name, collect_footprint_libs, has_ext, list_sorted_entries,
    resolve_footprint_from_libs,
};
use crate::kicad_pro::parse_kicad_pro;
use crate::shapes::fp_pads_local_bbox;

/// Options controlling unified KiCad project ingestion.
#[derive(Debug, Clone, Default)]
pub struct KicadImportOptions {
    pub pcb: Option<PathBuf>,
    pub pro: Option<PathBuf>,
    pub net: Option<PathBuf>,
    pub footprint_libs: Vec<PathBuf>,
    pub board_size_nm: Option<[Nm; 2]>,
}

/// Summary returned by `import_kicad_project`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct KicadImportReport {
    pub board_name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pcb: Option<PathBuf>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pro: Option<PathBuf>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub net: Option<PathBuf>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub footprint_libs: Vec<PathBuf>,
    pub footprints: usize,
    pub placements: usize,
    pub unplaced: usize,
    pub nets: usize,
}

struct DiscoveredProject {
    pcb: Option<PathBuf>,
    pro: Option<PathBuf>,
    net: Option<PathBuf>,
    libs: Vec<PathBuf>,
}

fn validate_file_opt(path: Option<&PathBuf>, label: &str) -> Result<Option<PathBuf>, String> {
    let Some(p) = path else {
        return Ok(None);
    };
    if !p.is_file() {
        return Err(format!("{label} file '{}' not found", p.display()));
    }
    Ok(Some(p.clone()))
}

fn parent_dir(path: &Path) -> &Path {
    path.parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."))
}

fn file_stem_str(path: &Path) -> &str {
    path.file_stem().and_then(|s| s.to_str()).unwrap_or("")
}

fn find_sibling_in(entries: &[PathBuf], stem: &str, exts: &[&str]) -> Option<PathBuf> {
    if stem.is_empty() {
        return None;
    }
    for ext in exts {
        if let Some(p) = entries
            .iter()
            .find(|p| p.is_file() && file_stem_str(p) == stem && has_ext(p, ext))
        {
            return Some(p.clone());
        }
    }
    None
}

fn existing_sibling(dir: &Path, stem: &str, exts: &[&str]) -> Option<PathBuf> {
    if stem.is_empty() {
        return None;
    }
    for ext in exts {
        let fast = dir.join(format!("{stem}.{ext}"));
        if fast.is_file() {
            return Some(fast);
        }
    }
    let entries = list_sorted_entries(dir).ok()?;
    find_sibling_in(&entries, stem, exts)
}

fn discover_project(input: &Path, opts: &KicadImportOptions) -> Result<DiscoveredProject, String> {
    if !input.exists() {
        return Err(format!("KiCad input '{}' not found", input.display()));
    }
    let mut pcb = validate_file_opt(opts.pcb.as_ref(), "--pcb")?;
    let mut pro = validate_file_opt(opts.pro.as_ref(), "--pro")?;
    let mut net = validate_file_opt(opts.net.as_ref(), "--net")?;

    let base_dir: &Path;
    if input.is_dir() {
        base_dir = input;
        let entries = list_sorted_entries(input)?;
        let pcbs: Vec<PathBuf> = entries
            .iter()
            .filter(|p| p.is_file() && has_ext(p, "kicad_pcb"))
            .cloned()
            .collect();
        let pros: Vec<PathBuf> = entries
            .iter()
            .filter(|p| p.is_file() && has_ext(p, "kicad_pro"))
            .cloned()
            .collect();
        let nets: Vec<PathBuf> = entries
            .iter()
            .filter(|p| p.is_file() && (has_ext(p, "net") || has_ext(p, "kicad_net")))
            .cloned()
            .collect();

        if pcb.is_none() {
            match pcbs.as_slice() {
                [] => {}
                [one] => pcb = Some(one.clone()),
                _ => {
                    return Err(format!(
                        "multiple .kicad_pcb files found in '{}'; pass the target file directly or --pcb",
                        input.display()
                    ));
                }
            }
        }
        let stem = pcb
            .as_deref()
            .or(net.as_deref())
            .or_else(|| (nets.len() == 1).then(|| nets[0].as_path()))
            .or(pro.as_deref())
            .or_else(|| (pros.len() == 1).then(|| pros[0].as_path()))
            .map(file_stem_str)
            .unwrap_or("")
            .to_string();
        if pro.is_none() {
            pro = if let Some(ref pcb_path) = pcb {
                let pdir = parent_dir(pcb_path);
                let pcb_sib = existing_sibling(pdir, file_stem_str(pcb_path), &["kicad_pro"]);
                let same_dir = fs::canonicalize(pdir).ok() == fs::canonicalize(input).ok();
                pcb_sib.or_else(|| (same_dir && pros.len() == 1).then(|| pros[0].clone()))
            } else {
                find_sibling_in(&pros, &stem, &["kicad_pro"])
                    .or_else(|| (pros.len() == 1).then(|| pros[0].clone()))
            };
        }
        if net.is_none() {
            net = find_sibling_in(&nets, &stem, &["net", "kicad_net"]).or_else(|| {
                if nets.len() == 1 {
                    Some(nets[0].clone())
                } else {
                    None
                }
            });
            if pcb.is_none() && net.is_none() && nets.len() > 1 {
                return Err(format!(
                    "multiple .net/.kicad_net files found in '{}'; pass the target file directly or --net",
                    input.display()
                ));
            }
        }
    } else {
        base_dir = parent_dir(input);
        let stem = file_stem_str(input);
        let mut discover_pcb = false;
        if has_ext(input, "kicad_pcb") {
            if pcb.is_some() {
                return Err("cannot specify both a .kicad_pcb input and --pcb".into());
            }
            pcb = Some(input.to_path_buf());
        } else if has_ext(input, "net") || has_ext(input, "kicad_net") {
            if net.is_some() {
                return Err("cannot specify both a netlist input and --net".into());
            }
            net = Some(input.to_path_buf());
        } else if has_ext(input, "kicad_pro") {
            if pro.is_some() {
                return Err("cannot specify both a .kicad_pro input and --pro".into());
            }
            pro = Some(input.to_path_buf());
            discover_pcb = true;
        } else {
            return Err(format!(
                "unsupported KiCad input '{}': expected a project directory, .kicad_pcb, .net/.kicad_net, or .kicad_pro",
                input.display()
            ));
        }

        if discover_pcb && pcb.is_none() {
            pcb = existing_sibling(base_dir, stem, &["kicad_pcb"]);
        }
        if pro.is_none() {
            pro = if let Some(ref pcb_path) = pcb {
                existing_sibling(
                    parent_dir(pcb_path),
                    file_stem_str(pcb_path),
                    &["kicad_pro"],
                )
            } else {
                existing_sibling(base_dir, stem, &["kicad_pro"])
            };
        }
        if net.is_none() {
            net = existing_sibling(base_dir, stem, &["net", "kicad_net"]);
        }
    }

    if pcb.is_none() && net.is_none() {
        return Err(format!(
            "no .kicad_pcb or .net/.kicad_net file found for '{}'",
            input.display()
        ));
    }

    let mut auto_dirs = vec![base_dir];
    if let Some(ref pcb_path) = pcb {
        auto_dirs.push(parent_dir(pcb_path));
    }
    let libs = collect_footprint_libs(&opts.footprint_libs, &auto_dirs)?;
    Ok(DiscoveredProject {
        pcb,
        pro,
        net,
        libs,
    })
}

fn is_virtual_refdes(refdes: &str) -> bool {
    refdes.starts_with('#')
}

fn merge_netlist_into_ir(
    ir: &mut BoardIr,
    nl: &KicadNetlist,
    libs: &[PathBuf],
) -> Result<(), String> {
    let pcb_fp_keys: HashSet<String> = ir.footprints.keys().cloned().collect();
    let existing_refs: HashSet<String> = ir.placements.iter().map(|p| p.refdes.clone()).collect();

    for comp in nl.components.values() {
        if comp.exclude_from_board
            || is_virtual_refdes(&comp.refdes)
            || existing_refs.contains(&comp.refdes)
        {
            continue;
        }
        let raw_fp = comp.footprint.trim();
        if raw_fp.is_empty() {
            return Err(format!(
                "netlist component '{}' has no footprint assigned",
                comp.refdes
            ));
        }
        let fp_name = if ir.footprints.contains_key(raw_fp) {
            raw_fp.to_string()
        } else {
            match resolve_footprint_from_libs(raw_fp, libs)? {
                LibLookup::Found(fp) => {
                    ir.footprints.insert(raw_fp.to_string(), *fp);
                    raw_fp.to_string()
                }
                LibLookup::LibraryMatchedMissing => {
                    return Err(format!(
                        "netlist component '{}' requires footprint '{}', which was not found in its matched library",
                        comp.refdes, raw_fp
                    ));
                }
                LibLookup::NotFound => {
                    let bare = bare_footprint_name(raw_fp);
                    if pcb_fp_keys.contains(bare) {
                        bare.to_string()
                    } else {
                        return Err(format!(
                            "netlist component '{}' requires footprint '{}', which was not found in the PCB or --footprint-lib paths",
                            comp.refdes, raw_fp
                        ));
                    }
                }
            }
        };
        ir.placements.push(Placement {
            refdes: comp.refdes.clone(),
            footprint: fp_name,
            unplaced: true,
            ..Default::default()
        });
    }

    for p in &mut ir.placements {
        let Some(comp) = nl.components.get(&p.refdes) else {
            continue;
        };
        if p.value.trim().is_empty() && !comp.value.is_empty() {
            p.value = comp.value.clone();
        }
        p.mpn = p.mpn.take().or_else(|| comp.mpn.clone());
        p.lcsc = p.lcsc.take().or_else(|| comp.lcsc.clone());
        p.dnp |= comp.dnp;
        p.exclude_from_bom |= comp.exclude_from_bom;
        if let Some(fp) = ir.footprints.get(&p.footprint) {
            for pad in &fp.pads {
                if pad.kind == PadKind::Npth || pad.name.is_empty() {
                    continue;
                }
                if let Some(&pt) = comp.pin_types.get(&pad.name) {
                    p.pin_types.entry(pad.name.clone()).or_insert(pt);
                }
                if let Some(lbl) = comp.pin_labels.get(&pad.name) {
                    p.pin_labels
                        .entry(pad.name.clone())
                        .or_insert_with(|| lbl.clone());
                }
            }
        }
    }

    let by_ref: HashMap<String, usize> = ir
        .placements
        .iter()
        .enumerate()
        .map(|(i, p)| (p.refdes.clone(), i))
        .collect();
    for nl_net in &nl.nets {
        if nl_net.name.trim().is_empty() {
            continue;
        }
        let mut net_used = false;
        let mut pwr_flag_driven = false;
        for (refdes, pin) in &nl_net.nodes {
            if let Some(&idx) = by_ref.get(refdes.as_str()) {
                net_used = true;
                ir.placements[idx]
                    .pin_nets
                    .entry(pin.clone())
                    .or_insert_with(|| nl_net.name.clone());
            } else if is_virtual_refdes(refdes)
                && nl.components.get(refdes).and_then(|c| c.pin_types.get(pin))
                    == Some(&PinType::PowerOut)
            {
                pwr_flag_driven = true;
            }
        }
        let has_class = nl_net.class != "Default" && !nl_net.class.is_empty();
        if net_used && (has_class || pwr_flag_driven) {
            let entry = ir
                .nets
                .entry(nl_net.name.clone())
                .or_insert_with(|| NetDef {
                    name: nl_net.name.clone(),
                    ..Default::default()
                });
            if entry.class == "Default" && has_class {
                entry.class = nl_net.class.clone();
            }
            entry.power_driven |= pwr_flag_driven;
        }
    }
    Ok(())
}

fn default_board_size_nm(
    footprints: &BTreeMap<String, FootprintDef>,
    placements: &[Placement],
) -> [Nm; 2] {
    let mut total_area_mm2 = 0.0_f64;
    let mut max_dim_nm: Nm = 0;
    for p in placements {
        let Some(fp) = footprints.get(&p.footprint) else {
            continue;
        };
        let bb = if fp.courtyard.len() >= 3 {
            BBoxNm::from_pts(&fp.courtyard)
        } else {
            fp_pads_local_bbox(fp).unwrap_or(BBoxNm::new(0, 0, mm(1.0), mm(1.0)))
        };
        let w = bb.width().max(mm(1.0));
        let h = bb.height().max(mm(1.0));
        max_dim_nm = max_dim_nm.max(w).max(h);
        total_area_mm2 += (w as f64 / 1e6) * (h as f64 / 1e6);
    }
    let area_side_mm = (total_area_mm2 * 3.0).sqrt();
    let min_dim_mm = max_dim_nm as f64 / 1e6 + 10.0;
    let raw_mm = area_side_mm.max(min_dim_mm).max(30.0);
    let rounded_mm = (raw_mm / 5.0).ceil() * 5.0;
    let side = mm(rounded_mm);
    [side, side]
}

/// Ingests a KiCad project directory or files into a standalone, validated `BoardSpec`.
pub fn import_kicad_project(
    input: &Path,
    opts: &KicadImportOptions,
) -> Result<(BoardSpec, KicadImportReport), String> {
    let proj = discover_project(input, opts)?;
    let mut ir = if let Some(ref pcb_path) = proj.pcb {
        if opts.board_size_nm.is_some() {
            return Err("--size-mm is only valid when importing without a .kicad_pcb".into());
        }
        let src = fs::read_to_string(pcb_path)
            .map_err(|e| format!("failed to read '{}': {e}", pcb_path.display()))?;
        let mut ir = parse_kicad_pcb(&src, None)?;
        if ir.name == "kicad_board" {
            let stem = file_stem_str(pcb_path);
            if !stem.is_empty() {
                ir.name = stem.to_string();
            }
        }
        ir
    } else {
        let net_path = proj
            .net
            .as_deref()
            .ok_or("no .kicad_pcb or .net/.kicad_net file found")?;
        let board_name = match file_stem_str(net_path).trim() {
            "" => "kicad_board".to_string(),
            s => s.to_string(),
        };
        BoardIr {
            name: board_name,
            layers: default_two_layer_stackup(),
            ..Default::default()
        }
    };

    if let Some(ref net_path) = proj.net {
        let nl = load_kicad_net(net_path)?;
        merge_netlist_into_ir(&mut ir, &nl, &proj.libs)?;
    }

    if let Some(ref pro_path) = proj.pro {
        let pro_src = fs::read_to_string(pro_path)
            .map_err(|e| format!("failed to read '{}': {e}", pro_path.display()))?;
        let mut pro_assignments = HashMap::new();
        parse_kicad_pro(
            &pro_src,
            &mut ir.rules,
            &mut ir.net_classes,
            &mut pro_assignments,
        )?;
        if !pro_assignments.is_empty() {
            let mut active_nets: HashSet<String> = ir.nets.keys().cloned().collect();
            for p in &ir.placements {
                active_nets.extend(p.pin_nets.values().cloned());
            }
            for net_name in active_nets {
                if let Some(cls) = pro_assignments.get(&net_name) {
                    let entry = ir.nets.entry(net_name.clone()).or_insert_with(|| NetDef {
                        name: net_name,
                        ..Default::default()
                    });
                    entry.class = cls.clone();
                }
            }
        }
    }

    let size_nm = if proj.pcb.is_none() {
        Some(if let Some([w, h]) = opts.board_size_nm {
            if w <= 0 || h <= 0 {
                return Err("board size dimensions must be > 0".into());
            }
            [w, h]
        } else {
            default_board_size_nm(&ir.footprints, &ir.placements)
        })
    } else {
        None
    };

    let mut spec = BoardSpec::from_ir(ir);
    if let Some(sz) = size_nm {
        spec.outline.clear();
        spec.size_nm = Some(sz);
    }

    // Validate the emitted BoardSpec lowers cleanly into BoardIr before returning.
    let verified = BoardIr::from_spec(&spec)?;
    let unplaced = verified.placements.iter().filter(|p| p.unplaced).count();
    let report = KicadImportReport {
        board_name: verified.name,
        pcb: proj.pcb,
        pro: proj.pro,
        net: proj.net,
        footprint_libs: proj.libs,
        footprints: verified.footprints.len(),
        placements: verified.placements.len(),
        unplaced,
        nets: verified.nets.len(),
    };
    Ok((spec, report))
}
