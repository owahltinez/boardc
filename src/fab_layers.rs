use std::path::Path;

use gerber_types::{ExtendedPosition, FileFunction, Polarity, Position, Profile};

use crate::fab_gerber::{GerberBuilder, pad_anchor_world, pad_world_shape_with_margin};
use crate::fab_silk::push_graphic_mask_shapes;
use crate::geom::{pad_copper_layers, pad_world_layers, polygon_area, remap_layer_for_side};
use crate::ir::{
    BoardIr, FootprintDef, LayerKind, PadKind, Placement, PourPoly, Side, VSCORE_LAYER,
};
use crate::shapes::{ResolvedShape, pad_to_world_shape};

fn copper_file_function(
    board: &BoardIr,
    layer_name: &str,
    idx: usize,
    total: usize,
) -> FileFunction {
    let pos = if idx == 0 {
        ExtendedPosition::Top
    } else if idx + 1 == total {
        ExtendedPosition::Bottom
    } else {
        ExtendedPosition::Inner
    };
    let copper_type = board
        .layers
        .iter()
        .find(|l| l.name == layer_name)
        .map(|l| match l.kind {
            LayerKind::Signal => gerber_types::CopperType::Signal,
            LayerKind::Plane => gerber_types::CopperType::Plane,
            LayerKind::Mixed => gerber_types::CopperType::Mixed,
        });
    FileFunction::Copper {
        layer: (idx + 1) as i32,
        pos,
        copper_type,
    }
}

fn emit_board_graphics(b: &mut GerberBuilder, board: &BoardIr, target_layer: &str) {
    for g in &board.graphics {
        if g.layer() == target_layer {
            b.emit_graphic(g, None);
        }
    }
}

fn emit_fp_graphics(b: &mut GerberBuilder, fp: &FootprintDef, pl: &Placement, target_layer: &str) {
    for g in &fp.graphics {
        if remap_layer_for_side(g.layer(), pl.side) == target_layer {
            b.emit_graphic(g, Some(pl));
        }
    }
}

pub(crate) fn emit_copper_layer(
    board: &BoardIr,
    cu_layers: &[String],
    idx: usize,
    out_path: &Path,
) -> Result<(), String> {
    let layer = &cu_layers[idx];
    let mut b = GerberBuilder::new(copper_file_function(board, layer, idx, cu_layers.len()));

    // Emit filled pours FIRST sorted by outer area descending so clear holes never erase nested copper.
    let mut layer_polys: Vec<&PourPoly> = board
        .filled_pours
        .iter()
        .filter(|fp| &fp.layer == layer)
        .flat_map(|fp| fp.polys.iter())
        .collect();
    layer_polys.sort_by(|a, b| polygon_area(&b.outer).total_cmp(&polygon_area(&a.outer)));
    for poly in layer_polys {
        b.fill_region(&poly.outer, Polarity::Dark);
        for hole in &poly.holes {
            b.fill_region(hole, Polarity::Clear);
        }
    }

    for tr in &board.tracks {
        if &tr.layer == layer {
            b.stroke_segment(tr.a, tr.b, tr.width);
        }
    }
    for pl in &board.placements {
        let Some(fp) = board.footprints.get(&pl.footprint) else {
            continue;
        };
        for pad in &fp.pads {
            if pad.kind == PadKind::Npth {
                continue;
            }
            if pad_copper_layers(pad, pl.side, cu_layers)
                .iter()
                .any(|l| l == layer)
            {
                let shape = pad_to_world_shape(pad, pl, 16);
                b.flash_shape(&shape, pad_anchor_world(pad, pl));
            }
        }
        emit_fp_graphics(&mut b, fp, pl, layer);
    }
    emit_board_graphics(&mut b, board, layer);
    for via in &board.vias {
        if via.touches_layer(layer, &board.layers) {
            b.flash_circle(via.pos, via.diameter);
        }
    }
    for td in &board.filled_teardrops {
        if &td.layer == layer && td.poly.len() >= 3 {
            b.fill_region(&td.poly, Polarity::Dark);
        }
    }
    b.write_file(out_path)
}

pub(crate) fn emit_mask_layer(
    board: &BoardIr,
    cu_layers: &[String],
    side: Side,
    out_path: &Path,
    collect_openings: bool,
) -> Result<Vec<ResolvedShape>, String> {
    let mask_name = side.mask_layer();
    let pos = match side {
        Side::Top => Position::Top,
        Side::Bottom => Position::Bottom,
    };
    let mut b = GerberBuilder::new(FileFunction::SolderMask { pos, index: None });
    let mut openings = Vec::new();
    for pl in &board.placements {
        let Some(fp) = board.footprints.get(&pl.footprint) else {
            continue;
        };
        for pad in &fp.pads {
            if !pad_world_layers(pad, pl.side, cu_layers)
                .iter()
                .any(|l| l == mask_name)
            {
                continue;
            }
            let margin = pad.mask_margin_nm.unwrap_or(board.rules.mask_expansion_nm);
            if let Some(shape) = pad_world_shape_with_margin(pad, pl, margin) {
                b.flash_shape(&shape, pad_anchor_world(pad, pl));
                if collect_openings {
                    openings.push(shape);
                }
            }
        }
        for g in &fp.graphics {
            if remap_layer_for_side(g.layer(), pl.side) == mask_name {
                b.emit_graphic(g, Some(pl));
                if collect_openings {
                    push_graphic_mask_shapes(g, Some(pl), &mut openings);
                }
            }
        }
    }
    for g in &board.graphics {
        if g.layer() == mask_name {
            b.emit_graphic(g, None);
            if collect_openings {
                push_graphic_mask_shapes(g, None, &mut openings);
            }
        }
    }
    for via in &board.vias {
        if !via.tented && via.touches_layer(side.cu_layer(), &board.layers) {
            let dia = via.diameter + 2 * board.rules.mask_expansion_nm;
            if dia > 0 {
                b.flash_circle(via.pos, dia);
                if collect_openings {
                    openings.push(ResolvedShape::Circle {
                        center: via.pos,
                        radius: dia / 2,
                    });
                }
            }
        }
    }
    b.write_file(out_path)?;
    Ok(openings)
}

pub(crate) fn emit_paste_layer(
    board: &BoardIr,
    cu_layers: &[String],
    side: Side,
    out_path: &Path,
) -> Result<(), String> {
    let paste_name = side.paste_layer();
    let pos = match side {
        Side::Top => Position::Top,
        Side::Bottom => Position::Bottom,
    };
    let mut b = GerberBuilder::new(FileFunction::Paste(pos));
    for pl in &board.placements {
        if pl.dnp {
            continue;
        }
        let Some(fp) = board.footprints.get(&pl.footprint) else {
            continue;
        };
        for pad in &fp.pads {
            if pad.kind != PadKind::Smd {
                continue;
            }
            if !pad_world_layers(pad, pl.side, cu_layers)
                .iter()
                .any(|l| l == paste_name)
            {
                continue;
            }
            let margin = pad.paste_margin_nm.unwrap_or(board.rules.paste_margin_nm);
            if let Some(shape) = pad_world_shape_with_margin(pad, pl, margin) {
                b.flash_shape(&shape, pad_anchor_world(pad, pl));
            }
        }
        emit_fp_graphics(&mut b, fp, pl, paste_name);
    }
    emit_board_graphics(&mut b, board, paste_name);
    b.write_file(out_path)
}

pub(crate) fn emit_edge_cuts(board: &BoardIr, out_path: &Path) -> Result<(), String> {
    let mut b = GerberBuilder::new(FileFunction::Profile(Some(Profile::NonPlated)));
    let w = 50_000;
    b.stroke_closed_poly(&board.outline, w);
    for cut in &board.cutouts {
        b.stroke_closed_poly(cut, w);
    }
    b.write_file(out_path)
}

pub(crate) fn emit_vscore_layer(board: &BoardIr, out_path: &Path) -> Result<(), String> {
    let mut b = GerberBuilder::new(FileFunction::VCut(None));
    emit_board_graphics(&mut b, board, VSCORE_LAYER);
    b.write_file(out_path)
}
