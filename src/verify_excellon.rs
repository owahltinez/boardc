use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::fs;
use std::path::Path;

use crate::geom::{
    GridQueryScratch, SpatialGrid, UnionFind, pad_copper_layers, pad_to_world_shape,
};
use crate::ir::{BBoxNm, BoardIr, Nm, PadKind, Pt};
use crate::poly_index::IndexedPour;
use crate::shapes::ResolvedShape;
use crate::verify::ConnectivityCheck;

pub(crate) struct GerberIsland {
    pub(crate) layer: String,
    pub(crate) indexed: IndexedPour,
}

#[derive(Debug, Default, Clone)]
pub(crate) struct DrillHits {
    pub(crate) holes: Vec<(Nm, Pt)>,
    pub(crate) slots: Vec<(Nm, Pt, Pt)>,
}

fn parse_excellon_coord(token: &str, metric: bool) -> Result<Nm, String> {
    let scale = if metric { 1_000_000.0 } else { 25_400_000.0 };
    if token.contains('.') {
        let val: f64 = token
            .parse()
            .map_err(|e| format!("invalid Excellon coord '{token}': {e}"))?;
        if !val.is_finite() {
            return Err(format!("non-finite Excellon coord '{token}'"));
        }
        return Ok((val * scale).round() as Nm);
    }
    let (sign, digits) = if let Some(rest) = token.strip_prefix('-') {
        (-1, rest)
    } else if let Some(rest) = token.strip_prefix('+') {
        (1, rest)
    } else {
        (1, token)
    };
    if digits.is_empty() || !digits.bytes().all(|b| b.is_ascii_digit()) {
        return Err(format!("invalid Excellon digits '{token}'"));
    }
    let raw: i64 = digits
        .parse()
        .map_err(|e| format!("invalid Excellon digits '{token}': {e}"))?;
    let val = raw as f64 / 10_000.0;
    Ok(sign * (val * scale).round() as Nm)
}

fn parse_xy(token: &str, metric: bool, def_x: Nm, def_y: Nm) -> Result<(Nm, Nm), String> {
    let mut s = token.trim();
    if s.is_empty() {
        return Err("missing X/Y coordinates".into());
    }
    let (mut x, mut y) = (None, None);
    while !s.is_empty() {
        let axis = s.as_bytes()[0];
        if axis != b'X' && axis != b'Y' {
            return Err(format!("unexpected coordinate token '{token}'"));
        }
        s = &s[1..];
        let next = s.find(['X', 'Y']).unwrap_or(s.len());
        let val = parse_excellon_coord(&s[..next], metric)?;
        match axis {
            b'X' if x.is_none() => x = Some(val),
            b'Y' if y.is_none() => y = Some(val),
            _ => return Err(format!("duplicate axis in '{token}'")),
        }
        s = &s[next..];
    }
    Ok((x.unwrap_or(def_x), y.unwrap_or(def_y)))
}

pub(crate) fn parse_excellon_file(path: &Path) -> Result<DrillHits, String> {
    let text = fs::read_to_string(path)
        .map_err(|e| format!("failed to read Excellon '{}': {e}", path.display()))?;
    let mut metric = true;
    let mut in_body = false;
    let mut in_drill_mode = true;
    let mut cur_x: Nm = 0;
    let mut cur_y: Nm = 0;
    let mut tools: HashMap<u32, Nm> = HashMap::new();
    let mut cur_tool: Option<u32> = None;
    let mut hits = DrillHits::default();

    for raw_line in text.lines() {
        let mut line = raw_line.trim();
        if line.is_empty() || line.starts_with(';') {
            continue;
        }
        if line == "%" {
            in_body = true;
            continue;
        }
        if line.starts_with("METRIC") {
            metric = true;
            continue;
        }
        if line.starts_with("INCH") {
            metric = false;
            continue;
        }
        if line == "M30" {
            break;
        }
        if let Some(rest) = line.strip_prefix('T') {
            if let Some(c_pos) = rest.find('C') {
                let tid: u32 = rest[..c_pos]
                    .parse()
                    .map_err(|e| format!("invalid tool id in '{line}': {e}"))?;
                let dia_val: f64 = rest[c_pos + 1..]
                    .split(|ch: char| !ch.is_ascii_digit() && ch != '.')
                    .next()
                    .unwrap_or("")
                    .parse()
                    .map_err(|e| format!("invalid tool diameter in '{line}': {e}"))?;
                let scale = if metric { 1_000_000.0 } else { 25_400_000.0 };
                tools.insert(tid, (dia_val * scale).round() as Nm);
            } else if !rest.is_empty() && rest.chars().all(|c| c.is_ascii_digit()) {
                let tid: u32 = rest
                    .parse()
                    .map_err(|e| format!("invalid tool select '{line}': {e}"))?;
                if tid == 0 {
                    cur_tool = None;
                } else {
                    if !tools.contains_key(&tid) {
                        return Err(format!("undefined tool T{tid} in '{}'", path.display()));
                    }
                    cur_tool = Some(tid);
                    in_body = true;
                }
            }
            continue;
        }
        if let Some(rest) = line.strip_prefix("G05") {
            in_drill_mode = true;
            line = rest.trim();
            if line.is_empty() {
                continue;
            }
        }
        if in_body && (line.starts_with('X') || line.starts_with('Y') || line.contains("G85")) {
            let tid = cur_tool.ok_or_else(|| {
                format!(
                    "drill hit '{line}' before tool selection in '{}'",
                    path.display()
                )
            })?;
            let dia = tools[&tid];
            if let Some(g85_pos) = line.find("G85") {
                let prefix = line[..g85_pos].trim();
                let suffix = line[g85_pos + 3..].trim();
                let (x1, y1) = if prefix.is_empty() {
                    (cur_x, cur_y)
                } else {
                    parse_xy(prefix, metric, cur_x, cur_y)?
                };
                let (x2, y2) = parse_xy(suffix, metric, x1, y1)?;
                if (x1, y1) == (x2, y2) {
                    return Err(format!(
                        "zero-length G85 slot '{line}' in '{}'",
                        path.display()
                    ));
                }
                cur_x = x2;
                cur_y = y2;
                in_drill_mode = false;
                hits.slots.push((dia, Pt::new(x1, y1), Pt::new(x2, y2)));
            } else {
                if !in_drill_mode {
                    return Err(format!(
                        "round drill hit '{line}' after G85 without G05 in '{}'",
                        path.display()
                    ));
                }
                let (x, y) = parse_xy(line, metric, cur_x, cur_y)?;
                cur_x = x;
                cur_y = y;
                hits.holes.push((dia, Pt::new(x, y)));
            }
        }
    }
    Ok(hits)
}

fn match_hits<T>(
    expected: &[T],
    parsed: &[T],
    tol_nm: Nm,
    bbox_fn: impl Fn(&T) -> BBoxNm,
    dist_fn: impl Fn(&T, &T) -> Option<f64>,
) -> (usize, usize) {
    if tol_nm < 0 {
        return (0, expected.len() + parsed.len());
    }
    let grid = SpatialGrid::new(parsed.iter().map(&bbox_fn), tol_nm.max(500_000));
    let mut scratch = GridQueryScratch::default();
    let mut cands = Vec::new();
    let mut used = vec![false; parsed.len()];
    let mut matched = 0usize;
    let mut mismatches = 0usize;
    for exp in expected {
        grid.query_with(bbox_fn(exp).expand(tol_nm), &mut scratch, &mut cands);
        let best = cands
            .iter()
            .copied()
            .filter_map(|idx| {
                (!used[idx])
                    .then(|| dist_fn(exp, &parsed[idx]).map(|d| (d, idx)))
                    .flatten()
            })
            .min_by(|&(da, ia), &(db, ib)| da.total_cmp(&db).then(ia.cmp(&ib)));
        if let Some((_, idx)) = best {
            used[idx] = true;
            matched += 1;
        } else {
            mismatches += 1;
        }
    }
    let extra = used.iter().filter(|u| !**u).count();
    (matched, mismatches + extra)
}

pub(crate) fn match_drill_lists(
    expected: &[(Nm, Pt)],
    parsed: &[(Nm, Pt)],
    tol_nm: Nm,
) -> (usize, usize) {
    match_hits(
        expected,
        parsed,
        tol_nm,
        |&(_, p)| BBoxNm::from_pt(p, 0),
        |&(ed, ep), &(pd, pp)| {
            ((pd - ed).abs() <= tol_nm)
                .then(|| ep.dist(pp))
                .filter(|&d| d <= tol_nm as f64)
        },
    )
}

pub(crate) fn match_slot_lists(
    expected: &[(Nm, Pt, Pt)],
    parsed: &[(Nm, Pt, Pt)],
    tol_nm: Nm,
) -> (usize, usize) {
    match_hits(
        expected,
        parsed,
        tol_nm,
        |&(_, a, b)| BBoxNm::from_pts(&[a, b]),
        |&(ed, ea, eb), &(pd, pa, pb)| {
            ((pd - ed).abs() <= tol_nm)
                .then(|| {
                    ea.dist(pa)
                        .max(eb.dist(pb))
                        .min(ea.dist(pb).max(eb.dist(pa)))
                })
                .filter(|&d| d <= tol_nm as f64)
        },
    )
}

fn island_near_shape(shape: &ResolvedShape, island: &GerberIsland, tol_nm: f64) -> bool {
    let tol_int = tol_nm.ceil().max(0.0) as Nm;
    island.indexed.dist_to_shape_bounded(shape, tol_int) <= tol_nm
}

fn island_contains_or_near(pt: Pt, island: &GerberIsland, tol_nm: f64) -> bool {
    if island.indexed.contains_pt(pt) {
        return true;
    }
    let shape = ResolvedShape::Circle {
        center: pt,
        radius: 0,
    };
    island_near_shape(&shape, island, tol_nm)
}

pub(crate) fn check_gerber_connectivity(
    board: &BoardIr,
    islands: &[GerberIsland],
    pth_groups: &[(Vec<String>, DrillHits)],
) -> ConnectivityCheck {
    let cu_layers = board.copper_layer_names();
    let mut layer_indices: HashMap<&str, Vec<usize>> = HashMap::new();
    for (idx, isl) in islands.iter().enumerate() {
        layer_indices
            .entry(isl.layer.as_str())
            .or_default()
            .push(idx);
    }
    let by_layer: HashMap<&str, (Vec<usize>, SpatialGrid)> = layer_indices
        .into_iter()
        .map(|(layer, idxs)| {
            let grid = SpatialGrid::new(
                idxs.iter().map(|&idx| islands[idx].indexed.outer.bbox),
                2_000_000,
            );
            (layer, (idxs, grid))
        })
        .collect();
    let mut scratch = GridQueryScratch::default();
    let mut cands = Vec::new();

    let mut uf = UnionFind::new(islands.len());
    for (span_layers, hits) in pth_groups {
        let barrels = hits
            .holes
            .iter()
            .map(|&(dia, center)| ResolvedShape::Circle {
                center,
                radius: dia / 2,
            })
            .chain(
                hits.slots
                    .iter()
                    .map(|&(dia, a, b)| ResolvedShape::Capsule {
                        a,
                        b,
                        radius: dia / 2,
                    }),
            );
        for barrel_shape in barrels {
            let qbb = barrel_shape.bbox().expand(2_000);
            let mut first: Option<usize> = None;
            for layer in span_layers {
                let Some((idxs, grid)) = by_layer.get(layer.as_str()) else {
                    continue;
                };
                grid.query_with(qbb, &mut scratch, &mut cands);
                for &li in &cands {
                    let idx = idxs[li];
                    let isl = &islands[idx];
                    if isl.indexed.outer.bbox.intersects(qbb)
                        && island_near_shape(&barrel_shape, isl, 2_000.0)
                    {
                        match first {
                            Some(f) => uf.union(f, idx),
                            None => first = Some(idx),
                        }
                    }
                }
            }
        }
    }

    let mut comp_nets: HashMap<usize, BTreeSet<String>> = HashMap::new();
    let mut net_pad_comps: BTreeMap<String, Vec<(String, usize)>> = BTreeMap::new();
    let mut missing_pad_copper = Vec::new();

    for pl in &board.placements {
        let Some(fp) = board.footprints.get(&pl.footprint) else {
            continue;
        };
        for pad in &fp.pads {
            if pad.kind == PadKind::Npth {
                continue;
            }
            let shape = pad_to_world_shape(pad, pl, 16);
            let qbb = shape.bbox().expand(5_000);
            let layers = pad_copper_layers(pad, pl.side, &cu_layers);
            let net = pl.pin_nets.get(&pad.name).cloned().unwrap_or_default();
            let label = format!("{}.{}", pl.refdes, pad.name);
            let mut found_comp: Option<usize> = None;

            for layer in &layers {
                let mut layer_hit: Option<usize> = None;
                if let Some((idxs, grid)) = by_layer.get(layer.as_str()) {
                    grid.query_with(qbb, &mut scratch, &mut cands);
                    cands.sort_unstable();
                    for &li in &cands {
                        let idx = idxs[li];
                        if island_near_shape(&shape, &islands[idx], 5_000.0) {
                            layer_hit = Some(idx);
                            break;
                        }
                    }
                }
                if let Some(idx) = layer_hit {
                    let root = uf.find(idx);
                    if !net.is_empty() {
                        comp_nets.entry(root).or_default().insert(net.clone());
                    }
                    found_comp.get_or_insert(root);
                } else {
                    missing_pad_copper.push(format!("{label} on {layer}"));
                }
            }

            if !net.is_empty()
                && let Some(comp) = found_comp
            {
                net_pad_comps.entry(net).or_default().push((label, comp));
            }
        }
    }

    // Tag track capsules and spanned via layers so padless copper shorts are caught accurately.
    for tr in &board.tracks {
        if tr.net.is_empty() {
            continue;
        }
        let shape = ResolvedShape::Capsule {
            a: tr.a,
            b: tr.b,
            radius: tr.width / 2,
        };
        if let Some((idxs, grid)) = by_layer.get(tr.layer.as_str()) {
            grid.query_with(shape.bbox().expand(5_000), &mut scratch, &mut cands);
            for &li in &cands {
                let idx = idxs[li];
                if island_near_shape(&shape, &islands[idx], 5_000.0) {
                    comp_nets
                        .entry(uf.find(idx))
                        .or_default()
                        .insert(tr.net.clone());
                }
            }
        }
    }
    for via in &board.vias {
        if via.net.is_empty() {
            continue;
        }
        let qbb = BBoxNm::from_pt(via.pos, 5_000);
        for layer in via.spanned_layers(&cu_layers, &board.layers) {
            let Some((idxs, grid)) = by_layer.get(layer.as_str()) else {
                continue;
            };
            grid.query_with(qbb, &mut scratch, &mut cands);
            for &li in &cands {
                let idx = idxs[li];
                if island_contains_or_near(via.pos, &islands[idx], 5_000.0) {
                    comp_nets
                        .entry(uf.find(idx))
                        .or_default()
                        .insert(via.net.clone());
                }
            }
        }
    }

    let mut missing_teardrop_copper = Vec::new();
    for (idx, td) in board.filled_teardrops.iter().enumerate() {
        if td.poly.len() < 3 {
            continue;
        }
        let td_shape = ResolvedShape::polygon(td.poly.clone());
        let qbb = td_shape.bbox().expand(5_000);
        if let Some((idxs, grid)) = by_layer.get(td.layer.as_str()) {
            grid.query_with(qbb, &mut scratch, &mut cands);
            if !td.net.is_empty() {
                for &li in &cands {
                    let idx_isl = idxs[li];
                    if island_near_shape(&td_shape, &islands[idx_isl], 5_000.0) {
                        comp_nets
                            .entry(uf.find(idx_isl))
                            .or_default()
                            .insert(td.net.clone());
                    }
                }
            }
            let n = td.poly.len();
            let all_covered = (0..n).all(|i| {
                let a = td.poly[i];
                let b = td.poly[(i + 1) % n];
                [0.0_f64, 0.25, 0.50, 0.75, 0.85].into_iter().all(|t| {
                    let pt = Pt::new(
                        a.x + ((b.x - a.x) as f64 * t).round() as Nm,
                        a.y + ((b.y - a.y) as f64 * t).round() as Nm,
                    );
                    cands
                        .iter()
                        .any(|&li| island_contains_or_near(pt, &islands[idxs[li]], 5_000.0))
                })
            });
            if !all_covered {
                missing_teardrop_copper
                    .push(format!("teardrop#{idx} ({}) on {}", td.net, td.layer));
            }
        } else {
            missing_teardrop_copper.push(format!("teardrop#{idx} ({}) on {}", td.net, td.layer));
        }
    }

    let mut shorts = Vec::new();
    for nets in comp_nets.values() {
        if nets.len() > 1 {
            let list: Vec<&str> = nets.iter().map(String::as_str).collect();
            shorts.push(format!(
                "shorted nets in Gerber copper: {}",
                list.join(" <-> ")
            ));
        }
    }

    let mut opens = Vec::new();
    for (net, pads) in &net_pad_comps {
        if pads.len() <= 1 || board.nets.get(net).is_some_and(|nd| nd.ignore_route) {
            continue;
        }
        let roots: BTreeSet<usize> = pads.iter().map(|(_, c)| uf.find(*c)).collect();
        if roots.len() > 1 {
            opens.push(format!(
                "open net '{net}' across {} disconnected Gerber copper islands ({} pads)",
                roots.len(),
                pads.len()
            ));
        }
    }

    let passed = shorts.is_empty()
        && opens.is_empty()
        && missing_pad_copper.is_empty()
        && missing_teardrop_copper.is_empty();
    ConnectivityCheck {
        passed,
        island_count: islands.len(),
        checked_nets: net_pad_comps.len(),
        shorts,
        opens,
        missing_pad_copper,
        missing_teardrop_copper,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ir::mm;

    #[test]
    fn match_drill_lists_preserves_lowest_index_tie_breaking() {
        let tol = 1_000;
        let parsed = vec![
            (mm(0.3), Pt::new(1_001_000, 1_000_000)),
            (mm(0.3), Pt::new(999_000, 1_000_000)),
            (mm(0.3), Pt::new(501_000, 500_000)),
            (mm(0.3), Pt::new(499_500, 500_000)),
        ];
        let expected = vec![
            (mm(0.3), Pt::new(1_000_000, 1_000_000)),
            (mm(0.3), Pt::new(1_001_000, 1_000_000)),
            (mm(0.3), Pt::new(500_000, 500_000)),
        ];
        // First expected drill ties between parsed[0] and parsed[1] and must claim parsed[0].
        // Third expected drill sits on the 500_000 cell boundary and claims nearer parsed[3].
        assert_eq!(match_drill_lists(&expected, &parsed, tol), (2, 3));
    }
}
