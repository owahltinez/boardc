use std::collections::{BTreeMap, BTreeSet};

use crate::drc::{Severity, Violation, ViolationKind};
use crate::drc_mask::{MaskOpening, MaskOwner};
use crate::geom::{EPS_NM, GridQueryScratch, SpatialGrid, UnionFind};
use crate::ir::{Nm, Pt, Side};

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum ElectricalGroup<'a> {
    Net(&'a str),
    UnnamedPin(usize, &'a str),
    AnonPad(usize, usize),
}

fn electrical_group(op: &MaskOpening) -> Option<ElectricalGroup<'_>> {
    if !op.net.is_empty() {
        return Some(ElectricalGroup::Net(op.net.as_str()));
    }
    match op.owner {
        MaskOwner::Pad {
            pad_idx,
            pl_idx,
            mask_only: false,
            is_npth: false,
        } => Some(if !op.pad_name.is_empty() {
            ElectricalGroup::UnnamedPin(pl_idx, op.pad_name.as_str())
        } else {
            ElectricalGroup::AnonPad(pl_idx, pad_idx)
        }),
        _ => None,
    }
}

pub(crate) fn check_mask_bridge(
    req: Nm,
    top: &[MaskOpening],
    bot: &[MaskOpening],
    out: &mut Vec<Violation>,
) {
    let mut scratch = GridQueryScratch::default();
    let mut candidates = Vec::new();
    for (side, openings) in [(Side::Top, top), (Side::Bottom, bot)] {
        if openings.len() < 2 {
            continue;
        }
        let mask_layer = side.mask_layer();
        let grid = SpatialGrid::new(openings.iter().map(|o| o.bbox), 2_000_000);
        let mut uf = UnionFind::new(openings.len());
        let mut first_by_owner: BTreeMap<MaskOwner, usize> = BTreeMap::new();
        for (i, op) in openings.iter().enumerate() {
            if let Some(&first) = first_by_owner.get(&op.owner) {
                uf.union(first, i);
            } else {
                first_by_owner.insert(op.owner, i);
            }
        }

        let mut worst: BTreeMap<(MaskOwner, MaskOwner), (usize, usize, f64, Pt)> = BTreeMap::new();
        let mut has_direct_merge = vec![false; openings.len()];
        let mut sliver_candidates: Vec<(usize, usize, f64)> = Vec::new();
        for (i, a) in openings.iter().enumerate() {
            let q = a.bbox.expand(req);
            grid.query_with(q, &mut scratch, &mut candidates);
            for &j in &candidates {
                let b = &openings[j];
                if j <= i || a.owner == b.owner || !q.intersects(b.bbox) {
                    continue;
                }
                let (dist, merged) = if req > 0 {
                    let d = a.shape.dist_to_shape(&b.shape);
                    (d, d <= EPS_NM)
                } else {
                    (0.0, a.shape.violates_clearance(&b.shape, 0).is_some())
                };
                if merged {
                    uf.union(i, j);
                    if let (Some(ga), Some(gb)) = (electrical_group(a), electrical_group(b))
                        && ga != gb
                    {
                        has_direct_merge[i] = true;
                        has_direct_merge[j] = true;
                        let key = (a.owner.min(b.owner), a.owner.max(b.owner));
                        worst
                            .entry(key)
                            .or_insert_with(|| (i, j, 0.0, a.shape.pair_midpoint(&b.shape)));
                    }
                } else if req > 0 && dist < req as f64 - EPS_NM {
                    sliver_candidates.push((i, j, dist));
                }
            }
        }

        // Catch gang-mask bridges spanning distinct electrical groups via non-electrical openings.
        let mut elec_components: BTreeMap<usize, Vec<(usize, ElectricalGroup<'_>)>> =
            BTreeMap::new();
        for (i, op) in openings.iter().enumerate() {
            if let Some(g) = electrical_group(op) {
                elec_components.entry(uf.find(i)).or_default().push((i, g));
            }
        }
        for members in elec_components.into_values() {
            let groups: BTreeSet<ElectricalGroup<'_>> = members.iter().map(|&(_, g)| g).collect();
            if groups.len() < 2 {
                continue;
            }
            for &(i, gi) in &members {
                if has_direct_merge[i] {
                    continue;
                }
                let mut nearest: Option<(usize, f64)> = None;
                for &(j, gj) in &members {
                    if gi == gj {
                        continue;
                    }
                    let d = openings[i].shape.dist_to_shape(&openings[j].shape);
                    if nearest.is_none_or(|(_, bd)| d < bd) {
                        nearest = Some((j, d));
                    }
                }
                if let Some((j, _)) = nearest {
                    let (a, b) = (&openings[i], &openings[j]);
                    let key = (a.owner.min(b.owner), a.owner.max(b.owner));
                    worst
                        .entry(key)
                        .or_insert_with(|| (i, j, 0.0, a.shape.pair_midpoint(&b.shape)));
                }
            }
        }

        for (i, j, dist) in sliver_candidates {
            if uf.find(i) == uf.find(j) {
                continue;
            }
            let (a, b) = (&openings[i], &openings[j]);
            let key = (a.owner.min(b.owner), a.owner.max(b.owner));
            let pos_nm = a.shape.pair_midpoint(&b.shape);
            worst
                .entry(key)
                .and_modify(|e| {
                    if dist < e.2 {
                        *e = (i, j, dist, pos_nm);
                    }
                })
                .or_insert((i, j, dist, pos_nm));
        }

        for (i, j, dist, pos_nm) in worst.into_values() {
            let (a, b) = (&openings[i], &openings[j]);
            let meas = dist.max(0.0).round() as Nm;
            let message = match (req, meas) {
                (0, _) => format!(
                    "solder mask openings {} and {} overlap (0 nm bridge required)",
                    a.label, b.label
                ),
                (_, 0) => format!(
                    "solder mask openings {} and {} merge/overlap (0 nm < {req} nm bridge)",
                    a.label, b.label
                ),
                _ => format!(
                    "solder mask bridge between {} and {} is {meas} nm < {req} nm",
                    a.label, b.label
                ),
            };
            out.push(Violation {
                kind: ViolationKind::SolderMaskBridge,
                severity: Severity::Error,
                layer: mask_layer.to_string(),
                pos_nm,
                measured_nm: meas,
                required_nm: req,
                item_a: a.label.clone(),
                item_b: Some(b.label.clone()),
                net_a: a.net.clone(),
                net_b: b.net.clone(),
                message,
            });
        }
    }
}
