use std::collections::{BTreeMap, BTreeSet, HashMap, VecDeque};

use crate::drc::{Severity, Violation, ViolationKind};
use crate::drc_scene::{DrcInputs, PadItem, PourItem, TrackItem, ViaItem};
use crate::electrical::{
    TraceThermalContext, ipc2152_barrel_max_current_ma, ipc2152_min_trace_width_nm,
    ipc2152_trace_max_current_ma, ipc2152_via_max_current_ma, resolve_thermal_context,
};
use crate::geom::{GridQueryScratch, SpatialGrid, UnionFind};
use crate::ir::{BBoxNm, BoardIr, DEFAULT_VIA_PLATING_NM, Nm, PadKind, Pt, nm_to_um};
use crate::poly_index::IndexedPour;
use crate::shapes::ResolvedShape;

const TOUCH_TOL_NM: f64 = 1.0;
const MAX_FLOW_UA: u64 = u64::MAX / 8;
const INF_FLOW: u64 = u64::MAX / 4;

pub(crate) fn check_electrical_rules(
    board: &BoardIr,
    inputs: &DrcInputs<'_>,
    out: &mut Vec<Violation>,
) {
    if board.nets.values().any(|nd| nd.max_current_ma.is_some())
        || board
            .net_classes
            .values()
            .any(|nc| nc.max_current_ma.is_some())
    {
        check_trace_current_capacity(board, inputs, out);
        check_via_current_capacity(board, inputs, out);
    }
}

fn check_trace_current_capacity(board: &BoardIr, inputs: &DrcInputs<'_>, out: &mut Vec<Violation>) {
    let layer_ctxs: Vec<TraceThermalContext> = inputs
        .cu_layers
        .iter()
        .map(|l| resolve_thermal_context(board, l))
        .collect();
    let mut extra_ctxs: HashMap<&str, TraceThermalContext> = HashMap::new();
    for tr in inputs.tracks {
        let Some(req_ma) = board.net_max_current_ma(tr.net) else {
            continue;
        };
        let ctx = match tr.layer_idx {
            Some(li) => &layer_ctxs[li],
            None => extra_ctxs
                .entry(tr.layer)
                .or_insert_with(|| resolve_thermal_context(board, tr.layer)),
        };
        let dt = board.net_max_temp_rise_c(tr.net);
        let min_w = ipc2152_min_trace_width_nm(ctx, req_ma, dt);
        if tr.width < min_w {
            let cap_ma = ipc2152_trace_max_current_ma(ctx, tr.width, dt);
            let cu_um = nm_to_um(ctx.copper_thickness_nm);
            out.push(Violation {
                kind: ViolationKind::CurrentCapacity,
                severity: Severity::Error,
                layer: tr.layer.to_string(),
                pos_nm: tr.a.midpoint(tr.b),
                measured_nm: tr.width,
                required_nm: min_w,
                item_a: tr.label.clone(),
                item_b: None,
                net_a: tr.net.to_string(),
                net_b: String::new(),
                message: format!(
                    "{} width {} nm carries {cap_ma:.0} mA < {req_ma:.0} mA required (min {min_w} nm at {dt:.0}C rise on {cu_um:.0} um Cu)",
                    tr.label, tr.width
                ),
            });
        }
    }
}

enum NodeKind<'a> {
    Shape(&'a ResolvedShape),
    Pour(&'a IndexedPour),
    Via(&'a ResolvedShape),
}

struct LayerNode<'a>(BBoxNm, NodeKind<'a>);

impl<'a> LayerNode<'a> {
    fn shape(&self) -> Option<&ResolvedShape> {
        match self.1 {
            NodeKind::Shape(s) | NodeKind::Via(s) => Some(s),
            NodeKind::Pour(_) => None,
        }
    }

    fn touches(&self, other: &Self) -> bool {
        if !self.0.expand(2).intersects(other.0) {
            return false;
        }
        match (&self.1, &other.1) {
            (NodeKind::Pour(a), NodeKind::Pour(b)) => a.dist_to_pour_bounded(b, 2) <= TOUCH_TOL_NM,
            (NodeKind::Pour(p), _) => other
                .shape()
                .is_some_and(|s| p.dist_to_shape_bounded(s, 2) <= TOUCH_TOL_NM),
            (_, NodeKind::Pour(p)) => self
                .shape()
                .is_some_and(|s| p.dist_to_shape_bounded(s, 2) <= TOUCH_TOL_NM),
            _ => self
                .shape()
                .zip(other.shape())
                .is_some_and(|(a, b)| a.dist_to_shape(b) <= TOUCH_TOL_NM),
        }
    }
}

type BridgeEdge = (usize, usize, u64, Option<usize>);

fn edmonds_karp(n: usize, edges: &[BridgeEdge], s: usize, t: usize) -> (u64, Vec<bool>) {
    let mut adj: Vec<Vec<(usize, usize, u64)>> = vec![Vec::new(); n];
    for &(u, v, cap_ua, _) in edges {
        let (fwd, rev) = (adj[u].len(), adj[v].len());
        adj[u].push((v, rev, cap_ua));
        adj[v].push((u, fwd, cap_ua));
    }
    let mut flow = 0u64;
    let mut parent = vec![(usize::MAX, usize::MAX); n];
    let mut q = VecDeque::new();
    loop {
        parent.fill((usize::MAX, usize::MAX));
        parent[s] = (s, 0);
        q.clear();
        q.push_back(s);
        while let Some(u) = q.pop_front() {
            if u == t {
                break;
            }
            for (ei, &(to, _, cap)) in adj[u].iter().enumerate() {
                if parent[to].0 == usize::MAX && cap > 0 {
                    parent[to] = (u, ei);
                    q.push_back(to);
                }
            }
        }
        if parent[t].0 == usize::MAX {
            let reachable = parent.iter().map(|&(p, _)| p != usize::MAX).collect();
            return (flow, reachable);
        }
        let (mut aug, mut cur) = (u64::MAX, t);
        while cur != s {
            let (p, ei) = parent[cur];
            aug = aug.min(adj[p][ei].2);
            cur = p;
        }
        cur = t;
        while cur != s {
            let (p, ei) = parent[cur];
            let rev = adj[p][ei].1;
            adj[p][ei].2 -= aug;
            adj[cur][rev].2 = adj[cur][rev].2.saturating_add(aug);
            cur = p;
        }
        flow = flow.saturating_add(aug);
    }
}

fn cut_via_indices(edges: &[BridgeEdge], reachable: &[bool]) -> Vec<usize> {
    let mut vias: Vec<usize> = edges
        .iter()
        .filter_map(|&(u, v, _, vi)| (reachable[u] != reachable[v]).then_some(vi).flatten())
        .collect();
    vias.sort_unstable();
    vias.dedup();
    vias
}

fn eval_flow_pair(
    n_nodes: usize,
    edges: &[BridgeEdge],
    orig_len: usize,
    s: usize,
    t: usize,
    req_ua: u64,
) -> Option<(u64, Vec<usize>)> {
    let (flow_ua, reachable) = edmonds_karp(n_nodes, edges, s, t);
    if flow_ua >= req_ua {
        return None;
    }
    let vias = cut_via_indices(&edges[..orig_len], &reachable);
    if !vias.is_empty() {
        return Some((flow_ua, vias));
    }
    let mut boosted = edges.to_vec();
    for e in &mut boosted[..orig_len] {
        if e.3.is_none() {
            e.2 = e.2.max(req_ua);
        }
    }
    let (flow2, r2) = edmonds_karp(n_nodes, &boosted, s, t);
    let vias2 = if flow2 < req_ua {
        cut_via_indices(&boosted[..orig_len], &r2)
    } else {
        Vec::new()
    };
    (!vias2.is_empty()).then_some((flow2, vias2))
}

#[derive(Default)]
struct NetItems<'a> {
    pads: Vec<&'a PadItem>,
    tracks: Vec<&'a TrackItem<'a>>,
    pours: Vec<&'a PourItem<'a>>,
    vias: Vec<(usize, &'a ViaItem)>,
}

fn net_items<'a, 'm>(
    by_net: &'m mut BTreeMap<&'a str, (f64, NetItems<'a>)>,
    board: &BoardIr,
    net: &'a str,
) -> Option<&'m mut NetItems<'a>> {
    let req = (!net.is_empty()).then(|| board.net_max_current_ma(net))??;
    Some(
        &mut by_net
            .entry(net)
            .or_insert_with(|| (req, NetItems::default()))
            .1,
    )
}

fn add_bridge_chain(
    isls: &[usize],
    cap_ma: f64,
    via_idx: Option<usize>,
    degree: &mut [usize],
    edges: &mut Vec<BridgeEdge>,
) {
    let cap_ua = (cap_ma * 1000.0).round().clamp(1.0, MAX_FLOW_UA as f64) as u64;
    for w in isls.windows(2) {
        degree[w[0]] += 1;
        degree[w[1]] += 1;
        edges.push((w[0], w[1], cap_ua, via_idx));
    }
}

fn check_via_current_capacity(board: &BoardIr, inputs: &DrcInputs<'_>, out: &mut Vec<Violation>) {
    let mut by_net: BTreeMap<&str, (f64, NetItems<'_>)> = BTreeMap::new();
    for pad in inputs.pads {
        if pad.kind != PadKind::Npth
            && let Some(it) = net_items(&mut by_net, board, &pad.net)
        {
            it.pads.push(pad);
        }
    }
    for tr in inputs.tracks {
        if let Some(it) = net_items(&mut by_net, board, tr.net) {
            it.tracks.push(tr);
        }
    }
    for pour in inputs.pours {
        if let Some(it) = net_items(&mut by_net, board, pour.net) {
            it.pours.push(pour);
        }
    }
    for (vi, via) in inputs.vias.iter().enumerate() {
        if let Some(it) = net_items(&mut by_net, board, &via.net) {
            it.vias.push((vi, via));
        }
    }

    let cu_layers = inputs.cu_layers;
    let use_mask = cu_layers.len() <= 64;
    let mut scratch = GridQueryScratch::default();
    let mut candidates = Vec::new();

    for (net, (req_ma, items)) in by_net {
        if items.vias.is_empty() {
            continue;
        }
        let dt = board.net_max_temp_rise_c(net);
        let mut n_islands = 0usize;
        let mut via_islands: Vec<Vec<usize>> = vec![Vec::new(); items.vias.len()];
        let mut pad_islands: Vec<Vec<usize>> = vec![Vec::new(); items.pads.len()];

        for (li, layer) in cu_layers.iter().enumerate() {
            let lbit = if use_mask { 1u64 << li } else { 0 };
            let mut nodes: Vec<LayerNode<'_>> = Vec::new();
            let mut pad_node_map: Vec<(usize, usize)> = Vec::new();
            let mut via_node_map: Vec<(usize, usize)> = Vec::new();

            for (local_pi, &pad) in items.pads.iter().enumerate() {
                let on_cu = if use_mask {
                    (pad.layer_mask & lbit) != 0
                } else {
                    pad.layers.iter().any(|l| l == layer)
                };
                if let Some((bbox, shape)) = if on_cu {
                    Some((pad.bbox, &pad.shape))
                } else if pad.kind == PadKind::Tht {
                    pad.drill_shape.as_ref().map(|ds| (ds.bbox(), ds))
                } else {
                    None
                } {
                    pad_node_map.push((local_pi, nodes.len()));
                    nodes.push(LayerNode(bbox, NodeKind::Shape(shape)));
                }
            }
            for tr in &items.tracks {
                if tr.layer == layer {
                    nodes.push(LayerNode(tr.bbox, NodeKind::Shape(&tr.shape)));
                }
            }
            for pour in &items.pours {
                if pour.layer == layer {
                    nodes.push(LayerNode(pour.bbox, NodeKind::Pour(&pour.indexed)));
                }
            }
            for (local_vi, &(raw_vi, via)) in items.vias.iter().enumerate() {
                let touches = if use_mask {
                    (via.layer_mask & lbit) != 0
                } else {
                    board.vias[raw_vi].touches_layer(layer, &board.layers)
                };
                if touches {
                    via_node_map.push((local_vi, nodes.len()));
                    nodes.push(LayerNode(via.bbox, NodeKind::Via(&via.shape)));
                }
            }
            if nodes.is_empty() {
                continue;
            }
            let mut uf = UnionFind::new(nodes.len());
            let grid = SpatialGrid::new(nodes.iter().map(|n| n.0), 2_000_000);
            for i in 0..nodes.len() {
                grid.query_with(nodes[i].0.expand(10), &mut scratch, &mut candidates);
                for &j in &candidates {
                    if j > i && uf.find(i) != uf.find(j) && nodes[i].touches(&nodes[j]) {
                        uf.union(i, j);
                    }
                }
            }
            let mut comp_size = vec![0usize; nodes.len()];
            for i in 0..nodes.len() {
                comp_size[uf.find(i)] += 1;
            }
            let mut root_to_island: HashMap<usize, usize> = HashMap::new();
            for (i, n) in nodes.iter().enumerate() {
                let r = uf.find(i);
                if (comp_size[r] > 1 || !matches!(n.1, NodeKind::Via(_)))
                    && !root_to_island.contains_key(&r)
                {
                    root_to_island.insert(r, n_islands);
                    n_islands += 1;
                }
            }
            for (map, target) in [
                (via_node_map, &mut via_islands),
                (pad_node_map, &mut pad_islands),
            ] {
                for (idx, ni) in map {
                    if let Some(&isl) = root_to_island.get(&uf.find(ni))
                        && target[idx].last() != Some(&isl)
                    {
                        target[idx].push(isl);
                    }
                }
            }
        }

        if n_islands < 2 {
            continue;
        }
        let mut edges: Vec<BridgeEdge> = Vec::new();
        let mut degree = vec![0usize; n_islands];
        let mut via_caps = vec![0.0_f64; items.vias.len()];
        for (local_vi, isls) in via_islands.iter().enumerate() {
            if isls.len() >= 2 {
                let cap_ma = ipc2152_via_max_current_ma(
                    items.vias[local_vi].1.drill,
                    DEFAULT_VIA_PLATING_NM,
                    dt,
                );
                via_caps[local_vi] = cap_ma;
                add_bridge_chain(isls, cap_ma, Some(local_vi), &mut degree, &mut edges);
            }
        }
        for (local_pi, isls) in pad_islands.iter().enumerate() {
            let pad = items.pads[local_pi];
            if pad.kind == PadKind::Tht
                && isls.len() >= 2
                && let Some(ds) = pad.drill_size_nm
            {
                let cap_ma = ipc2152_barrel_max_current_ma(ds, DEFAULT_VIA_PLATING_NM, dt);
                add_bridge_chain(isls, cap_ma, None, &mut degree, &mut edges);
            }
        }
        if edges.is_empty() {
            continue;
        }

        let mut comp_uf = UnionFind::new(n_islands);
        for &(u, v, _, _) in &edges {
            comp_uf.union(u, v);
        }
        let req_ua = (req_ma * 1000.0).round().clamp(1.0, MAX_FLOW_UA as f64) as u64;
        let mut worst_by_comp: BTreeMap<usize, (u64, Vec<usize>)> = BTreeMap::new();
        let orig_len = edges.len();
        let mut eval = |comp: usize, n_nodes: usize, g: &[BridgeEdge], s: usize, t: usize| {
            if let Some((f, v)) = eval_flow_pair(n_nodes, g, orig_len, s, t, req_ua)
                && worst_by_comp.get(&comp).is_none_or(|(b, _)| f < *b)
            {
                worst_by_comp.insert(comp, (f, v));
            }
        };

        let mut active_sets: BTreeSet<Vec<usize>> = BTreeSet::new();
        for mut isls in pad_islands {
            if !isls.is_empty() {
                isls.sort_unstable();
                isls.dedup();
                active_sets.insert(isls);
            }
        }
        let mut single_by_comp: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        let (mut single_islands, mut multi_pad_sets) = (Vec::new(), Vec::new());
        if items.pads.is_empty() {
            for isl in (0..n_islands).filter(|&i| degree[i] > 0) {
                single_by_comp
                    .entry(comp_uf.find(isl))
                    .or_default()
                    .push(isl);
            }
        } else {
            for set in active_sets {
                if set.len() == 1 {
                    single_islands.push(set[0]);
                    single_by_comp
                        .entry(comp_uf.find(set[0]))
                        .or_default()
                        .push(set[0]);
                } else {
                    multi_pad_sets.push(set);
                }
            }
        }
        for (comp, terms) in single_by_comp {
            for &t in terms.iter().skip(1) {
                eval(comp, n_islands, &edges, terms[0], t);
            }
        }
        let (s_virt, t_virt) = (n_islands, n_islands + 1);
        for (ai, set_a) in multi_pad_sets.iter().enumerate() {
            let mut check_multi = |set_b: &[usize]| {
                if set_a.iter().any(|ia| set_b.contains(ia)) {
                    return;
                }
                if let Some(comp) = set_a.iter().find_map(|&ia| {
                    let ca = comp_uf.find(ia);
                    set_b.iter().any(|&ib| comp_uf.find(ib) == ca).then_some(ca)
                }) {
                    let mut virt = edges.clone();
                    virt.extend(set_a.iter().map(|&ia| (s_virt, ia, INF_FLOW, None)));
                    virt.extend(set_b.iter().map(|&ib| (ib, t_virt, INF_FLOW, None)));
                    eval(comp, n_islands + 2, &virt, s_virt, t_virt);
                }
            };
            for &isl in &single_islands {
                check_multi(&[isl]);
            }
            for set_b in &multi_pad_sets[(ai + 1)..] {
                check_multi(set_b);
            }
        }

        for (min_ua, cut_vias) in worst_by_comp.into_values() {
            let min_ma = min_ua as f64 / 1000.0;
            if min_ma >= req_ma - 1e-3 {
                continue;
            }
            let cnt = cut_vias.len();
            let (mut sum_x, mut sum_y, mut sum_cap) = (0i128, 0i128, 0.0_f64);
            for &vi in &cut_vias {
                let p = items.vias[vi].1.pos;
                sum_x += p.x as i128;
                sum_y += p.y as i128;
                sum_cap += via_caps[vi];
            }
            let pos_nm = Pt::new((sum_x / cnt as i128) as Nm, (sum_y / cnt as i128) as Nm);
            let avg_via_ma = (sum_cap / cnt as f64).max(1.0);
            let extra = ((req_ma - min_ma) / avg_via_ma)
                .ceil()
                .clamp(1.0, (Nm::MAX as f64) * 0.5) as usize;
            let req_vias = cnt.saturating_add(extra).min(Nm::MAX as usize);
            out.push(Violation {
                kind: ViolationKind::ViaCurrentCapacity,
                severity: Severity::Error,
                layer: String::new(),
                pos_nm,
                measured_nm: cnt as Nm,
                required_nm: req_vias as Nm,
                item_a: format!("net:{net}"),
                item_b: Some(items.vias[cut_vias[0]].1.label.clone()),
                net_a: net.to_string(),
                net_b: net.to_string(),
                message: format!(
                    "net {net} via transition carries {min_ma:.0} mA ({cnt} via(s)) < {req_ma:.0} mA required (~{req_vias} vias at {dt:.0}C rise)"
                ),
            });
        }
    }
}
