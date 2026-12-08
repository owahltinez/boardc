use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet, VecDeque};

use crate::drc::Violation;
use crate::drc_plane_split::{pad_on_layer, push_plane_split_violation, via_touches_layer};
use crate::drc_scene::{DrcInputs, PadItem, TrackItem, ViaItem, cu_spans_overlap, via_ply_span};
use crate::geom::{EPS_NM, point_to_segment_dist, segment_pair_midpoint};
use crate::ir::{BBoxNm, BoardIr, Nm, PadKind, Pt};

pub(crate) type BridgeKey<'a> = (&'a str, &'a str, (Nm, Nm), &'a str, &'a str);
pub(crate) type ObsByNetRef<'a> = BTreeMap<&'a str, BTreeMap<&'a str, Vec<TrackRefObs<'a>>>>;

pub(crate) struct TrackRefObs<'a> {
    pub(crate) ti: usize,
    pub(crate) first: &'a str,
    pub(crate) last: &'a str,
}

fn has_two_distinct_nets(obs: &[TrackRefObs<'_>]) -> bool {
    let Some(o0) = obs.first() else {
        return false;
    };
    obs.iter()
        .any(|o| o.first != o0.first || o.last != o0.first)
}

#[inline]
fn pad_bbox_with_drill(pad: &PadItem) -> BBoxNm {
    if pad.kind == PadKind::Tht {
        pad.drill_shape
            .as_ref()
            .map_or(pad.bbox, |d| pad.bbox.union(d.bbox()))
    } else {
        pad.bbox
    }
}

fn pad_touches_track(pad: &PadItem, pad_bb: BBoxNm, tr: &TrackItem<'_>, use_mask: bool) -> bool {
    if !pad_bb.expand(2).intersects(tr.bbox) {
        return false;
    }
    if pad_on_layer(pad, tr.layer, tr.layer_mask, use_mask)
        && pad.shape.dist_to_capsule(tr.a, tr.b, tr.width / 2) <= EPS_NM
    {
        return true;
    }
    pad.kind == PadKind::Tht
        && pad
            .drill_shape
            .as_ref()
            .is_some_and(|d| d.dist_to_capsule(tr.a, tr.b, tr.width / 2) <= EPS_NM)
}

fn pad_touches_via(
    board: &BoardIr,
    pad: &PadItem,
    pad_bb: BBoxNm,
    vi: usize,
    via: &ViaItem,
    use_mask: bool,
) -> bool {
    if !pad_bb.expand(2).intersects(via.bbox) {
        return false;
    }
    let copper_overlap = if use_mask {
        (pad.layer_mask & via.layer_mask) != 0
    } else {
        pad.layers
            .iter()
            .any(|l| board.vias[vi].touches_layer(l, &board.layers))
    };
    if copper_overlap && pad.shape.dist_to_circle(via.pos, via.dia / 2) <= EPS_NM {
        return true;
    }
    pad.kind == PadKind::Tht
        && pad
            .drill_shape
            .as_ref()
            .is_some_and(|d| d.dist_to_circle(via.pos, via.dia / 2) <= EPS_NM)
}

fn track_contact_pt(tu: &TrackItem<'_>, tv: &TrackItem<'_>) -> Pt {
    if tu.a == tv.a || tu.a == tv.b {
        tu.a
    } else if tu.b == tv.a || tu.b == tv.b {
        tu.b
    } else {
        segment_pair_midpoint(tu.a, tu.b, tv.a, tv.b)
    }
}

struct NetCopperGraph {
    n_tracks: usize,
    global_to_local: HashMap<usize, usize>,
    adj: Vec<Vec<(usize, Pt)>>,
    bridge_pos: Vec<Pt>,
}

fn build_net_copper_graph(
    board: &BoardIr,
    inputs: &DrcInputs<'_>,
    net_tracks: &[usize],
    net_vias: &[usize],
    net_pads: &[usize],
) -> NetCopperGraph {
    let use_mask = inputs.cu_layers.len() <= 64;
    let n_tracks = net_tracks.len();
    let n_vias = net_vias.len();
    let n_pads = net_pads.len();
    let n_nodes = n_tracks + n_vias + n_pads;
    let mut adj = vec![Vec::new(); n_nodes];
    let mut bridge_pos = Vec::with_capacity(n_vias + n_pads);
    for &vi in net_vias {
        bridge_pos.push(inputs.vias[vi].pos);
    }
    for &pi in net_pads {
        bridge_pos.push(inputs.pads[pi].center);
    }

    let mut global_to_local = HashMap::with_capacity(n_tracks);
    let mut by_layer: BTreeMap<&str, Vec<usize>> = BTreeMap::new();
    for (u, &ti) in net_tracks.iter().enumerate() {
        global_to_local.insert(ti, u);
        by_layer.entry(inputs.tracks[ti].layer).or_default().push(u);
    }

    for (_, idxs) in by_layer {
        for i in 0..idxs.len() {
            for j in (i + 1)..idxs.len() {
                let (u, v) = (idxs[i], idxs[j]);
                let tu = &inputs.tracks[net_tracks[u]];
                let tv = &inputs.tracks[net_tracks[v]];
                if tu.bbox.expand(2).intersects(tv.bbox)
                    && tu.shape.dist_to_shape(&tv.shape) <= EPS_NM
                {
                    let pt = track_contact_pt(tu, tv);
                    adj[u].push((v, pt));
                    adj[v].push((u, pt));
                }
            }
        }
    }

    let via_spans: Vec<(usize, usize)> = if use_mask {
        Vec::new()
    } else {
        net_vias
            .iter()
            .map(|&vi| via_ply_span(&board.vias[vi], inputs.cu_layers, &board.layers))
            .collect()
    };

    for (vi_l, &vi) in net_vias.iter().enumerate() {
        let via = &inputs.vias[vi];
        let v_node = n_tracks + vi_l;
        for (u, &ti) in net_tracks.iter().enumerate() {
            let tr = &inputs.tracks[ti];
            if via_touches_layer(board, vi, via, tr.layer, tr.layer_mask, use_mask)
                && tr.bbox.expand(2).intersects(via.bbox)
                && point_to_segment_dist(via.pos, tr.a, tr.b)
                    <= (tr.width as f64 + via.dia as f64) * 0.5 + EPS_NM
            {
                adj[u].push((v_node, via.pos));
                adj[v_node].push((u, via.pos));
            }
        }
        for vi2_l in (vi_l + 1)..n_vias {
            let via2 = &inputs.vias[net_vias[vi2_l]];
            let overlap = if use_mask {
                (via.layer_mask & via2.layer_mask) != 0
            } else {
                cu_spans_overlap(via_spans[vi_l], via_spans[vi2_l])
            };
            if overlap
                && via.bbox.expand(2).intersects(via2.bbox)
                && via.pos.dist(via2.pos) <= (via.dia as f64 + via2.dia as f64) * 0.5 + EPS_NM
            {
                let v2_node = n_tracks + vi2_l;
                adj[v_node].push((v2_node, via2.pos));
                adj[v2_node].push((v_node, via.pos));
            }
        }
    }

    for (pi_l, &pi) in net_pads.iter().enumerate() {
        let pad = &inputs.pads[pi];
        let pad_bb = pad_bbox_with_drill(pad);
        let p_node = n_tracks + n_vias + pi_l;
        for (u, &ti) in net_tracks.iter().enumerate() {
            if pad_touches_track(pad, pad_bb, &inputs.tracks[ti], use_mask) {
                adj[u].push((p_node, pad.center));
                adj[p_node].push((u, pad.center));
            }
        }
        for (vi_l, &vi) in net_vias.iter().enumerate() {
            let via = &inputs.vias[vi];
            if pad_touches_via(board, pad, pad_bb, vi, via, use_mask) {
                let v_node = n_tracks + vi_l;
                adj[p_node].push((v_node, via.pos));
                adj[v_node].push((p_node, pad.center));
            }
        }
    }

    NetCopperGraph {
        n_tracks,
        global_to_local,
        adj,
        bridge_pos,
    }
}

pub(crate) fn check_via_bridged_plane_hops<'a>(
    board: &BoardIr,
    inputs: &'a DrcInputs<'a>,
    obs_by_net_ref: &ObsByNetRef<'a>,
    reported_bridges: &mut HashSet<BridgeKey<'a>>,
    out: &mut Vec<Violation>,
) {
    let mut active_nets: BTreeSet<&'a str> = BTreeSet::new();
    for (&net, ref_map) in obs_by_net_ref {
        if ref_map.values().any(|obs| has_two_distinct_nets(obs)) {
            active_nets.insert(net);
        }
    }
    if active_nets.is_empty() {
        return;
    }

    let mut tracks_by_net: HashMap<&'a str, Vec<usize>> = HashMap::new();
    for (ti, tr) in inputs.tracks.iter().enumerate() {
        if let Some(&net) = active_nets.get(tr.net) {
            tracks_by_net.entry(net).or_default().push(ti);
        }
    }
    let mut vias_by_net: HashMap<&'a str, Vec<usize>> = HashMap::new();
    for (vi, via) in inputs.vias.iter().enumerate() {
        if let Some(&net) = active_nets.get(via.net.as_str()) {
            vias_by_net.entry(net).or_default().push(vi);
        }
    }
    let mut pads_by_net: HashMap<&'a str, Vec<usize>> = HashMap::new();
    for (pi, pad) in inputs.pads.iter().enumerate() {
        if pad.kind != PadKind::Npth
            && let Some(&net) = active_nets.get(pad.net.as_str())
        {
            pads_by_net.entry(net).or_default().push(pi);
        }
    }

    for (&net, ref_map) in obs_by_net_ref {
        if !active_nets.contains(net) {
            continue;
        }
        let net_tracks = tracks_by_net.get(net).map_or(&[][..], Vec::as_slice);
        let net_vias = vias_by_net.get(net).map_or(&[][..], Vec::as_slice);
        let net_pads = pads_by_net.get(net).map_or(&[][..], Vec::as_slice);
        if net_tracks.is_empty() || (net_vias.is_empty() && net_pads.is_empty()) {
            continue;
        }
        let g = build_net_copper_graph(board, inputs, net_tracks, net_vias, net_pads);
        let n_nodes = g.adj.len();

        for (&ref_layer, obs) in ref_map {
            if !has_two_distinct_nets(obs) {
                continue;
            }
            let mut track_obs: Vec<Option<(&'a str, &'a str)>> = vec![None; g.n_tracks];
            for o in obs {
                track_obs[g.global_to_local[&o.ti]] = Some((o.first, o.last));
            }

            let mut unlabeled_comp = vec![usize::MAX; g.n_tracks];
            let mut queue = VecDeque::new();
            let mut comp_id = 0usize;
            for s in 0..g.n_tracks {
                if track_obs[s].is_some() || unlabeled_comp[s] != usize::MAX {
                    continue;
                }
                unlabeled_comp[s] = comp_id;
                queue.push_back(s);
                while let Some(u) = queue.pop_front() {
                    for &(v, _) in &g.adj[u] {
                        if v < g.n_tracks
                            && track_obs[v].is_none()
                            && unlabeled_comp[v] == usize::MAX
                        {
                            unlabeled_comp[v] = comp_id;
                            queue.push_back(v);
                        }
                    }
                }
                comp_id += 1;
            }

            let mut visited = vec![false; n_nodes];
            let mut node_anchor = vec![Pt::new(0, 0); n_nodes];
            let mut contacts: Vec<(&'a str, usize, Pt, Option<usize>)> = Vec::new();
            for start in g.n_tracks..n_nodes {
                if visited[start] {
                    continue;
                }
                visited[start] = true;
                node_anchor[start] = g.bridge_pos[start - g.n_tracks];
                queue.push_back(start);
                contacts.clear();
                while let Some(u) = queue.pop_front() {
                    for &(v, contact_pt) in &g.adj[u] {
                        if v < g.n_tracks {
                            if let Some((first, last)) = track_obs[v] {
                                let tr = &inputs.tracks[net_tracks[v]];
                                let side_net = if contact_pt.dist(tr.a) <= contact_pt.dist(tr.b) {
                                    first
                                } else {
                                    last
                                };
                                let anchor = node_anchor[u];
                                let src_comp = (u < g.n_tracks).then(|| unlabeled_comp[u]);
                                contacts.push((side_net, v, anchor, src_comp));
                            } else if !visited[v] {
                                visited[v] = true;
                                node_anchor[v] = node_anchor[u];
                                queue.push_back(v);
                            }
                        } else if !visited[v] {
                            visited[v] = true;
                            node_anchor[v] = g.bridge_pos[v - g.n_tracks];
                            queue.push_back(v);
                        }
                    }
                }
                contacts.sort_unstable_by_key(|c| (c.1, c.2.x, c.2.y, c.0));
                for i in 0..contacts.len() {
                    let (net_a, _, _, comp_a) = contacts[i];
                    for &(net_b, v_b, anchor_b, comp_b) in &contacts[(i + 1)..] {
                        if net_a == net_b
                            || matches!((comp_a, comp_b), (Some(ca), Some(cb)) if ca == cb)
                        {
                            continue;
                        }
                        let key = (
                            net,
                            ref_layer,
                            (anchor_b.x, anchor_b.y),
                            net_a.min(net_b),
                            net_a.max(net_b),
                        );
                        if reported_bridges.insert(key) {
                            let tr = &inputs.tracks[net_tracks[v_b]];
                            push_plane_split_violation(
                                out,
                                tr,
                                anchor_b,
                                1,
                                Some(format!("plane:{ref_layer}")),
                                format!(
                                    "controlled track {} (net {}) on {} switches reference plane {ref_layer} from {net_a} to {net_b} across layer transition/via",
                                    tr.label, tr.net, tr.layer
                                ),
                            );
                        }
                    }
                }
            }
        }
    }
}
