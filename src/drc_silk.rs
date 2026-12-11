use std::collections::BTreeMap;

use crate::drc::{Severity, Violation, ViolationKind};
use crate::drc_mask::{MaskOpening, MaskOwner};
use crate::drc_scene::{BoardEdgeIndex, ClearanceHit, push_clearance_violation};
use crate::fab_silk::{SilkElement, for_each_silk_element, push_graphic_mask_shapes};
use crate::geom::{EPS_NM, GridQueryScratch, SpatialGrid, local_to_board};
use crate::ir::{BBoxNm, BoardIr, Graphic, Nm, Placement, Pt, Side};
use crate::poly_index::{IndexedRing, indexed_shape_edge_clearance};
use crate::shapes::ResolvedShape;

#[derive(Clone, Copy, PartialEq, Eq)]
enum SilkOwner {
    FootprintArt(usize),
    FootprintText(usize, usize),
    Pin1Dot(usize),
    Refdes(usize),
    BoardArt,
    BoardText(usize),
}

struct SilkItem {
    label: String,
    owner: SilkOwner,
    bbox: BBoxNm,
    shapes: Vec<ResolvedShape>,
}

fn push_silk_item(
    items: &mut Vec<SilkItem>,
    label: String,
    owner: SilkOwner,
    shapes: Vec<ResolvedShape>,
) {
    let Some(bbox) = shapes.iter().map(ResolvedShape::bbox).reduce(BBoxNm::union) else {
        return;
    };
    items.push(SilkItem {
        label,
        owner,
        bbox,
        shapes,
    });
}

fn silk_graphic_label(pl: Option<(usize, &Placement)>, idx: usize) -> String {
    match pl {
        Some((_, pl)) => format!("{}.silk#{idx}", pl.refdes),
        None => format!("silk#{idx}"),
    }
}

fn push_silk_element(items: &mut Vec<SilkItem>, elem: SilkElement<'_>) {
    match elem {
        SilkElement::Graphic { pl, idx, graphic } => {
            let mut shapes = Vec::new();
            push_graphic_mask_shapes(graphic, pl.map(|(_, p)| p), &mut shapes);
            let is_text = matches!(graphic, Graphic::Text { .. });
            let label = silk_graphic_label(pl, idx);
            let owner = match pl {
                Some((pi, _)) if is_text => SilkOwner::FootprintText(pi, idx),
                Some((pi, _)) => SilkOwner::FootprintArt(pi),
                None if is_text => SilkOwner::BoardText(idx),
                None => SilkOwner::BoardArt,
            };
            push_silk_item(items, label, owner, shapes);
        }
        SilkElement::Pin1Dot {
            pl_idx,
            refdes,
            center,
            radius,
        } => {
            push_silk_item(
                items,
                format!("{refdes}.pin1_dot"),
                SilkOwner::Pin1Dot(pl_idx),
                vec![ResolvedShape::Circle { center, radius }],
            );
        }
        SilkElement::Refdes {
            pl_idx,
            refdes,
            segs,
            stroke_nm,
            ..
        } => {
            let ref_r = stroke_nm.max(10_000) / 2;
            let shapes = segs
                .into_iter()
                .map(|(a, b)| ResolvedShape::Capsule {
                    a,
                    b,
                    radius: ref_r,
                })
                .collect();
            push_silk_item(
                items,
                format!("{refdes}.refdes"),
                SilkOwner::Refdes(pl_idx),
                shapes,
            );
        }
    }
}

fn check_silk_element_size(
    elem: &SilkElement<'_>,
    silk_layer: &str,
    text_h_req: Option<Nm>,
    stroke_req: Option<Nm>,
    out: &mut Vec<Violation>,
) {
    let (height_nm, stroke_nm) = match elem {
        SilkElement::Graphic {
            graphic:
                Graphic::Text {
                    text,
                    height_nm,
                    stroke_nm,
                    ..
                },
            ..
        } if !text.trim().is_empty() => (*height_nm, *stroke_nm),
        SilkElement::Refdes {
            height_nm,
            stroke_nm,
            ..
        } => (*height_nm, *stroke_nm),
        _ => return,
    };
    let fail_h = text_h_req.filter(|&req| height_nm < req);
    let fail_s = stroke_req.filter(|&req| stroke_nm < req);
    if fail_h.is_none() && fail_s.is_none() {
        return;
    }
    let (label, pos_nm) = match elem {
        SilkElement::Graphic {
            pl,
            idx,
            graphic: Graphic::Text { pos, .. },
        } => {
            let world_pos = match pl {
                Some((_, p)) => local_to_board(*pos, p.pos.x, p.pos.y, p.rot_deg, p.side),
                None => *pos,
            };
            (silk_graphic_label(*pl, *idx), world_pos)
        }
        SilkElement::Refdes { refdes, center, .. } => (format!("{refdes}.refdes"), *center),
        _ => return,
    };
    for (kind, what, measured_nm, req) in [
        (
            ViolationKind::SilkTextHeight,
            "silk text height",
            height_nm,
            fail_h,
        ),
        (
            ViolationKind::SilkStrokeWidth,
            "silk text stroke width",
            stroke_nm,
            fail_s,
        ),
    ] {
        if let Some(required_nm) = req {
            out.push(Violation {
                kind,
                severity: Severity::Error,
                layer: silk_layer.to_string(),
                pos_nm,
                measured_nm,
                required_nm,
                message: format!("{label} {what} {measured_nm} nm < min {required_nm} nm"),
                item_a: label.clone(),
                item_b: None,
                net_a: String::new(),
                net_b: String::new(),
            });
        }
    }
}

pub(crate) fn collect_silk_shapes(board: &BoardIr, side: Side) -> Vec<(ResolvedShape, BBoxNm)> {
    let mut items = Vec::new();
    for_each_silk_element(board, side, &board.fab, |elem| {
        push_silk_element(&mut items, elem);
    });
    items
        .into_iter()
        .flat_map(|item| {
            item.shapes.into_iter().map(|s| {
                let bb = s.bbox();
                (s, bb)
            })
        })
        .collect()
}

fn check_silk_to_mask(
    silk_items: &[SilkItem],
    openings: &[MaskOpening],
    silk_layer: &str,
    req: Nm,
    out: &mut Vec<Violation>,
) {
    if openings.is_empty() {
        return;
    }
    let mask_grid = SpatialGrid::new(openings.iter().map(|o| o.bbox), 2_000_000);
    let mut scratch = GridQueryScratch::default();
    let mut candidates = Vec::new();

    for item in silk_items {
        let mut best_by_mask: BTreeMap<MaskOwner, (usize, f64, Pt)> = BTreeMap::new();
        for sh in &item.shapes {
            let q = sh.bbox().expand(req);
            mask_grid.query_with(q, &mut scratch, &mut candidates);
            for &mi in &candidates {
                let op = &openings[mi];
                if !op.bbox.intersects(q) {
                    continue;
                }
                if let Some(dist) = sh.violates_clearance(&op.shape, req) {
                    let pos_nm = sh.pair_midpoint(&op.shape);
                    best_by_mask
                        .entry(op.owner)
                        .and_modify(|e| {
                            if dist < e.1 {
                                *e = (mi, dist, pos_nm);
                            }
                        })
                        .or_insert((mi, dist, pos_nm));
                }
            }
        }
        for (mi, dist, pos_nm) in best_by_mask.into_values() {
            let op = &openings[mi];
            push_clearance_violation(
                out,
                ClearanceHit {
                    kind: ViolationKind::SilkOverCopper,
                    layer: silk_layer,
                    pos_nm,
                    dist,
                    required_nm: req,
                    item_a: &item.label,
                    item_b: &op.label,
                    net_a: "",
                    net_b: &op.net,
                    prefix: "silk ",
                },
            );
        }
    }
}

fn check_silk_overlap(
    silk_items: &[SilkItem],
    silk_layer: &str,
    req: Nm,
    out: &mut Vec<Violation>,
) {
    if silk_items.len() < 2 {
        return;
    }
    let grid = SpatialGrid::new(silk_items.iter().map(|s| s.bbox), 2_000_000);
    let mut scratch = GridQueryScratch::default();
    let mut candidates = Vec::new();
    for (i, a) in silk_items.iter().enumerate() {
        let q = a.bbox.expand(req);
        grid.query_with(q, &mut scratch, &mut candidates);
        for &j in &candidates {
            if j <= i {
                continue;
            }
            let b = &silk_items[j];
            if a.owner == b.owner || !q.intersects(b.bbox) {
                continue;
            }
            let mut best: Option<(f64, Pt)> = None;
            for sa in &a.shapes {
                let sq = sa.bbox().expand(req);
                if !sq.intersects(b.bbox) {
                    continue;
                }
                for sb in &b.shapes {
                    if sq.intersects(sb.bbox())
                        && let Some(dist) = sa.violates_clearance(sb, req)
                        && best.is_none_or(|(bd, _)| dist < bd)
                    {
                        best = Some((dist, sa.pair_midpoint(sb)));
                    }
                }
            }
            if let Some((dist, pos_nm)) = best {
                push_clearance_violation(
                    out,
                    ClearanceHit {
                        kind: ViolationKind::SilkOverlap,
                        layer: silk_layer,
                        pos_nm,
                        dist,
                        required_nm: req,
                        item_a: &a.label,
                        item_b: &b.label,
                        net_a: "",
                        net_b: "",
                        prefix: "silk ",
                    },
                );
            }
        }
    }
}

fn check_silk_to_edge(
    silk_items: &[SilkItem],
    outline: &IndexedRing,
    cutouts: &[IndexedRing],
    silk_layer: &str,
    req: Nm,
    out: &mut Vec<Violation>,
) {
    for item in silk_items {
        let mut worst: Option<(bool, f64, Pt)> = None;
        for sh in &item.shapes {
            let (dist, off) = indexed_shape_edge_clearance(sh, outline, cutouts, req);
            if (off || dist < req as f64 - EPS_NM)
                && worst.is_none_or(|(wo, wd, _)| (off && !wo) || (off == wo && dist < wd))
            {
                worst = Some((off, dist, sh.center()));
            }
        }
        if let Some((off, dist, pos_nm)) = worst {
            let meas = if off { 0 } else { dist.max(0.0).round() as Nm };
            let message = if off && req == 0 {
                format!("{} silk extends off board/cutout edge", item.label)
            } else {
                format!(
                    "{label} silk edge clearance {meas} nm < {req} nm",
                    label = item.label
                )
            };
            out.push(Violation {
                kind: ViolationKind::SilkEdgeClearance,
                severity: Severity::Error,
                layer: silk_layer.to_string(),
                pos_nm,
                measured_nm: meas,
                required_nm: req,
                item_a: item.label.clone(),
                item_b: Some("board_edge".into()),
                net_a: String::new(),
                net_b: String::new(),
                message,
            });
        }
    }
}

pub(crate) fn check_silkscreen(
    board: &BoardIr,
    edge_idx: Option<&BoardEdgeIndex>,
    shared_openings: Option<(&[MaskOpening], &[MaskOpening])>,
    out: &mut Vec<Violation>,
) {
    let mask_req = board.rules.silk_to_mask_nm.filter(|&v| v >= 0);
    let edge_req = board.rules.silk_to_edge_nm.filter(|&v| v >= 0);
    let silk_req = board.rules.silk_to_silk_nm.filter(|&v| v >= 0);
    let text_h_req = board.rules.min_silk_text_height_nm.filter(|&v| v >= 0);
    let stroke_req = board.rules.min_silk_stroke_nm.filter(|&v| v >= 0);
    let needs_geom = (mask_req.is_some() && shared_openings.is_some())
        || (edge_req.is_some() && edge_idx.is_some())
        || silk_req.is_some();
    if !needs_geom && text_h_req.is_none() && stroke_req.is_none() {
        return;
    }

    for side in [Side::Top, Side::Bottom] {
        let silk_layer = side.silk_layer();
        let mut silk_items = Vec::new();
        for_each_silk_element(board, side, &board.fab, |elem| {
            if text_h_req.is_some() || stroke_req.is_some() {
                check_silk_element_size(&elem, silk_layer, text_h_req, stroke_req, out);
            }
            if needs_geom {
                push_silk_element(&mut silk_items, elem);
            }
        });
        if !needs_geom || silk_items.is_empty() {
            continue;
        }
        if let (Some(req), Some((top, bot))) = (mask_req, shared_openings) {
            let openings = match side {
                Side::Top => top,
                Side::Bottom => bot,
            };
            check_silk_to_mask(&silk_items, openings, silk_layer, req, out);
        }
        if let (Some(req), Some(e)) = (edge_req, edge_idx) {
            check_silk_to_edge(&silk_items, &e.outline, &e.cutouts, silk_layer, req, out);
        }
        if let Some(req) = silk_req {
            check_silk_overlap(&silk_items, silk_layer, req, out);
        }
    }
}
