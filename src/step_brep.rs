use crate::geom::{orient_i128, polygon_signed_area_2};
use crate::ir::{Nm, Pt, nm_to_mm};
use crate::step_writer::{StepWriter, fmt_real};

#[derive(Clone)]
pub(crate) enum StepHole {
    Poly(Vec<Pt>),
    Circle { center: Pt, radius_nm: Nm },
    Slot { a: Pt, b: Pt, radius_nm: Nm },
}

pub(crate) fn sanitize_ccw_ring(raw: &[Pt]) -> Option<Vec<Pt>> {
    let mut pts = raw.to_vec();
    loop {
        let before = pts.len();
        pts.dedup();
        if pts.len() > 1 && pts.first() == pts.last() {
            pts.pop();
        }
        let n = pts.len();
        if n < 3 {
            return None;
        }
        let mut filtered = Vec::with_capacity(n);
        for i in 0..n {
            let (a, b, c) = (pts[(i + n - 1) % n], pts[i], pts[(i + 1) % n]);
            if orient_i128(a, b, c) != 0 {
                filtered.push(b);
            }
        }
        let changed = filtered.len() != before;
        pts = filtered;
        if !changed {
            break;
        }
    }
    let area2 = polygon_signed_area_2(&pts);
    if pts.len() < 3 || area2 == 0 {
        return None;
    }
    if area2 < 0 {
        pts.reverse();
    }
    Some(pts)
}

struct LoopRing {
    top_edges: Vec<(u32, bool)>,
    bot_edges: Vec<(u32, bool)>,
    side_faces: Vec<u32>,
}

fn emit_poly_ring(w: &mut StepWriter, pts: &[Pt], is_hole: bool, z0: f64, z1: f64) -> LoopRing {
    let n = pts.len();
    let coords: Vec<[f64; 2]> = pts.iter().map(|p| [nm_to_mm(p.x), nm_to_mm(p.y)]).collect();
    let vt: Vec<u32> = coords.iter().map(|c| w.vertex(c[0], c[1], z1)).collect();
    let vb: Vec<u32> = coords.iter().map(|c| w.vertex(c[0], c[1], z0)).collect();
    let ev: Vec<u32> = (0..n)
        .map(|i| {
            w.line_edge(
                vb[i],
                vt[i],
                [coords[i][0], coords[i][1], z0],
                [coords[i][0], coords[i][1], z1],
            )
        })
        .collect();
    let mut ring_edges = |verts: &[u32], z: f64| -> Vec<u32> {
        (0..n)
            .map(|i| {
                let j = (i + 1) % n;
                w.line_edge(
                    verts[i],
                    verts[j],
                    [coords[i][0], coords[i][1], z],
                    [coords[j][0], coords[j][1], z],
                )
            })
            .collect()
    };
    let et = ring_edges(&vt, z1);
    let eb = ring_edges(&vb, z0);
    let mut side_faces = Vec::with_capacity(n);
    for i in 0..n {
        let j = (i + 1) % n;
        let (dx, dy) = (coords[j][0] - coords[i][0], coords[j][1] - coords[i][1]);
        let (nx, ny, rx, ry, edges) = if is_hole {
            (
                -dy,
                dx,
                -dx,
                -dy,
                [(eb[i], false), (ev[i], true), (et[i], true), (ev[j], false)],
            )
        } else {
            (
                dy,
                -dx,
                dx,
                dy,
                [(eb[i], true), (ev[j], true), (et[i], false), (ev[i], false)],
            )
        };
        let plane = w.plane(
            [coords[i][0], coords[i][1], z0],
            [nx, ny, 0.0],
            [rx, ry, 0.0],
        );
        side_faces.push(w.quad_face(plane, true, edges));
    }
    let (top_edges, bot_edges) = if is_hole {
        (
            (0..n).rev().map(|i| (et[i], false)).collect(),
            (0..n).map(|i| (eb[i], true)).collect(),
        )
    } else {
        (
            (0..n).map(|i| (et[i], true)).collect(),
            (0..n).rev().map(|i| (eb[i], false)).collect(),
        )
    };
    LoopRing {
        top_edges,
        bot_edges,
        side_faces,
    }
}

fn emit_cyl_ring(
    w: &mut StepWriter,
    cx: f64,
    cy: f64,
    r: f64,
    z0: f64,
    z1: f64,
    outward: bool,
) -> LoopRing {
    let r_str = fmt_real(r);
    let (t0, t1) = (w.vertex(cx + r, cy, z1), w.vertex(cx - r, cy, z1));
    let (b0, b1) = (w.vertex(cx + r, cy, z0), w.vertex(cx - r, cy, z0));
    let v0 = w.line_edge(b0, t0, [cx + r, cy, z0], [cx + r, cy, z1]);
    let v1 = w.line_edge(b1, t1, [cx - r, cy, z0], [cx - r, cy, z1]);
    let ax_top = w.axis2([cx, cy, z1], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let c_top = w.add_fmt(format_args!("CIRCLE('',#{ax_top},{r_str})"));
    let ax_bot = w.axis2([cx, cy, z0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let c_bot = w.add_fmt(format_args!("CIRCLE('',#{ax_bot},{r_str})"));
    let te = [w.circle_edge(t0, t1, c_top), w.circle_edge(t1, t0, c_top)];
    let be = [w.circle_edge(b0, b1, c_bot), w.circle_edge(b1, b0, c_bot)];
    let cyl = w.add_fmt(format_args!("CYLINDRICAL_SURFACE('',#{ax_bot},{r_str})"));
    if outward {
        LoopRing {
            top_edges: vec![(te[0], true), (te[1], true)],
            bot_edges: vec![(be[1], false), (be[0], false)],
            side_faces: vec![
                w.quad_face(
                    cyl,
                    true,
                    [(be[0], true), (v1, true), (te[0], false), (v0, false)],
                ),
                w.quad_face(
                    cyl,
                    true,
                    [(be[1], true), (v0, true), (te[1], false), (v1, false)],
                ),
            ],
        }
    } else {
        LoopRing {
            top_edges: vec![(te[1], false), (te[0], false)],
            bot_edges: vec![(be[0], true), (be[1], true)],
            side_faces: vec![
                w.quad_face(
                    cyl,
                    false,
                    [(be[0], false), (v0, true), (te[0], true), (v1, false)],
                ),
                w.quad_face(
                    cyl,
                    false,
                    [(be[1], false), (v1, true), (te[1], true), (v0, false)],
                ),
            ],
        }
    }
}

fn emit_slot_hole_ring(
    w: &mut StepWriter,
    a: Pt,
    b: Pt,
    radius_nm: Nm,
    z0: f64,
    z1: f64,
) -> Option<LoopRing> {
    if radius_nm <= 0 {
        return None;
    }
    let (ax, ay, bx, by) = (nm_to_mm(a.x), nm_to_mm(a.y), nm_to_mm(b.x), nm_to_mm(b.y));
    let (dx, dy) = (bx - ax, by - ay);
    let len = (dx * dx + dy * dy).sqrt();
    let r = nm_to_mm(radius_nm);
    if len <= 1e-5 {
        return Some(emit_cyl_ring(w, ax, ay, r, z0, z1, false));
    }
    let (ux, uy) = (dx / len, dy / len);
    let (nx, ny) = (-uy, ux);
    let r_str = fmt_real(r);
    let p2 = [
        [bx - r * nx, by - r * ny],
        [bx + r * nx, by + r * ny],
        [ax + r * nx, ay + r * ny],
        [ax - r * nx, ay - r * ny],
    ];
    let vt: [u32; 4] = std::array::from_fn(|i| w.vertex(p2[i][0], p2[i][1], z1));
    let vb: [u32; 4] = std::array::from_fn(|i| w.vertex(p2[i][0], p2[i][1], z0));
    let vv: [u32; 4] = std::array::from_fn(|i| {
        w.line_edge(
            vb[i],
            vt[i],
            [p2[i][0], p2[i][1], z0],
            [p2[i][0], p2[i][1], z1],
        )
    });
    let mut make_cap_edges = |verts: &[u32; 4], z: f64| -> ([u32; 4], u32, u32) {
        let ax_b = w.axis2([bx, by, z], [0.0, 0.0, 1.0], [-nx, -ny, 0.0]);
        let ax_a = w.axis2([ax, ay, z], [0.0, 0.0, 1.0], [nx, ny, 0.0]);
        let cb = w.add_fmt(format_args!("CIRCLE('',#{ax_b},{r_str})"));
        let ca = w.add_fmt(format_args!("CIRCLE('',#{ax_a},{r_str})"));
        let edges = [
            w.circle_edge(verts[0], verts[1], cb),
            w.line_edge(
                verts[1],
                verts[2],
                [p2[1][0], p2[1][1], z],
                [p2[2][0], p2[2][1], z],
            ),
            w.circle_edge(verts[2], verts[3], ca),
            w.line_edge(
                verts[3],
                verts[0],
                [p2[3][0], p2[3][1], z],
                [p2[0][0], p2[0][1], z],
            ),
        ];
        (edges, ax_b, ax_a)
    };
    let (te, _, _) = make_cap_edges(&vt, z1);
    let (be, ax_bb, ax_ab) = make_cap_edges(&vb, z0);
    let cyl_b = w.add_fmt(format_args!("CYLINDRICAL_SURFACE('',#{ax_bb},{r_str})"));
    let cyl_a = w.add_fmt(format_args!("CYLINDRICAL_SURFACE('',#{ax_ab},{r_str})"));
    let p1 = w.plane([p2[1][0], p2[1][1], z0], [-nx, -ny, 0.0], [ux, uy, 0.0]);
    let p3 = w.plane([p2[3][0], p2[3][1], z0], [nx, ny, 0.0], [-ux, -uy, 0.0]);
    let surfs = [(cyl_b, false), (p1, true), (cyl_a, false), (p3, true)];
    let side_faces = (0..4)
        .map(|i| {
            let j = (i + 1) % 4;
            w.quad_face(
                surfs[i].0,
                surfs[i].1,
                [(be[i], false), (vv[i], true), (te[i], true), (vv[j], false)],
            )
        })
        .collect();
    Some(LoopRing {
        top_edges: vec![
            (te[3], false),
            (te[2], false),
            (te[1], false),
            (te[0], false),
        ],
        bot_edges: vec![(be[0], true), (be[1], true), (be[2], true), (be[3], true)],
        side_faces,
    })
}

pub(crate) fn emit_extruded_poly_solid(
    w: &mut StepWriter,
    name: &str,
    outer_ccw: &[Pt],
    holes: &[StepHole],
    z0_mm: f64,
    z1_mm: f64,
) -> Option<u32> {
    if z1_mm <= z0_mm {
        return None;
    }
    let outer = sanitize_ccw_ring(outer_ccw)?;
    let outer_ring = emit_poly_ring(w, &outer, false, z0_mm, z1_mm);
    let (mut top_inners, mut bot_inners, mut all_faces) =
        (Vec::new(), Vec::new(), outer_ring.side_faces);
    for hole in holes {
        let ring = match hole {
            StepHole::Poly(pts) => {
                sanitize_ccw_ring(pts).map(|c| emit_poly_ring(w, &c, true, z0_mm, z1_mm))
            }
            StepHole::Circle { center, radius_nm } => (*radius_nm > 0).then(|| {
                emit_cyl_ring(
                    w,
                    nm_to_mm(center.x),
                    nm_to_mm(center.y),
                    nm_to_mm(*radius_nm),
                    z0_mm,
                    z1_mm,
                    false,
                )
            }),
            StepHole::Slot { a, b, radius_nm } => {
                emit_slot_hole_ring(w, *a, *b, *radius_nm, z0_mm, z1_mm)
            }
        };
        if let Some(r) = ring {
            top_inners.push(r.top_edges);
            bot_inners.push(r.bot_edges);
            all_faces.extend(r.side_faces);
        }
    }
    let p0 = [nm_to_mm(outer[0].x), nm_to_mm(outer[0].y)];
    let surf_top = w.plane([p0[0], p0[1], z1_mm], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let surf_bot = w.plane([p0[0], p0[1], z0_mm], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]);
    all_faces.push(w.planar_face(surf_top, &outer_ring.top_edges, &top_inners));
    all_faces.push(w.planar_face(surf_bot, &outer_ring.bot_edges, &bot_inners));
    Some(w.closed_shell_solid(name, &all_faces))
}

pub(crate) fn emit_extruded_cylinder_solid(
    w: &mut StepWriter,
    name: &str,
    center: Pt,
    radius_nm: Nm,
    z0_mm: f64,
    z1_mm: f64,
) -> Option<u32> {
    if radius_nm <= 0 || z1_mm <= z0_mm {
        return None;
    }
    let (cx, cy, r) = (nm_to_mm(center.x), nm_to_mm(center.y), nm_to_mm(radius_nm));
    let ring = emit_cyl_ring(w, cx, cy, r, z0_mm, z1_mm, true);
    let surf_top = w.plane([cx, cy, z1_mm], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]);
    let surf_bot = w.plane([cx, cy, z0_mm], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]);
    let mut faces = ring.side_faces;
    faces.push(w.planar_face(surf_top, &ring.top_edges, &[]));
    faces.push(w.planar_face(surf_bot, &ring.bot_edges, &[]));
    Some(w.closed_shell_solid(name, &faces))
}
