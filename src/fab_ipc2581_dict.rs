use std::collections::BTreeMap;
use std::fmt::Write as _;

use crate::ir::{Nm, PadShape, Pt, nm_to_mm};

#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum PrimKey {
    Circle(Nm),
    Rect(Nm, Nm),
    Oval(Nm, Nm),
    RoundRect(Nm, Nm, Nm),
    Contour(Vec<(Nm, Nm)>),
}

#[derive(Default)]
pub(crate) struct DictBuilder {
    prims: BTreeMap<PrimKey, String>,
    lines: BTreeMap<Nm, String>,
    contour_seq: usize,
}

impl DictBuilder {
    pub(crate) fn prim_for_shape(&mut self, shape: &PadShape) -> &str {
        let key = match shape {
            PadShape::Circle { diameter } => PrimKey::Circle((*diameter).max(1_000)),
            PadShape::Rect { width, height } => {
                PrimKey::Rect((*width).max(1_000), (*height).max(1_000))
            }
            PadShape::Oval { width, height } => {
                PrimKey::Oval((*width).max(1_000), (*height).max(1_000))
            }
            PadShape::RoundRect {
                width,
                height,
                corner_radius,
            } => {
                let w = (*width).max(1_000);
                let h = (*height).max(1_000);
                let r = (*corner_radius).clamp(0, w.min(h) / 2);
                PrimKey::RoundRect(w, h, r)
            }
            PadShape::Poly { verts } if verts.len() >= 3 => {
                PrimKey::Contour(verts.iter().map(|p| (p.x, p.y)).collect())
            }
            PadShape::Poly { .. } => PrimKey::Circle(1_000),
        };
        let contour_seq = &mut self.contour_seq;
        self.prims
            .entry(key)
            .or_insert_with_key(|k| match k {
                PrimKey::Circle(d) => format!("PRIM_C_{d}"),
                PrimKey::Rect(w, h) => format!("PRIM_R_{w}_{h}"),
                PrimKey::Oval(w, h) => format!("PRIM_O_{w}_{h}"),
                PrimKey::RoundRect(w, h, r) => format!("PRIM_RR_{w}_{h}_{r}"),
                PrimKey::Contour(_) => {
                    *contour_seq += 1;
                    format!("PRIM_P_{}", *contour_seq)
                }
            })
            .as_str()
    }

    pub(crate) fn prim_circle(&mut self, diameter: Nm) -> &str {
        self.prim_for_shape(&PadShape::Circle { diameter })
    }

    pub(crate) fn prim_oval(&mut self, width: Nm, height: Nm) -> &str {
        self.prim_for_shape(&PadShape::Oval { width, height })
    }

    pub(crate) fn line_desc(&mut self, width: Nm) -> &str {
        let w = width.max(10_000);
        self.lines
            .entry(w)
            .or_insert_with(|| format!("LINE_{w}"))
            .as_str()
    }

    pub(crate) fn write_dictionaries(&self, out: &mut String) {
        out.push_str("    <DictionaryStandard units=\"MILLIMETER\">\n");
        for (key, id) in &self.prims {
            let _ = writeln!(out, "      <EntryStandard id=\"{id}\">");
            match key {
                PrimKey::Circle(d) => {
                    let _ = writeln!(out, "        <Circle diameter=\"{:.4}\"/>", nm_to_mm(*d));
                }
                PrimKey::Rect(w, h) => {
                    let _ = writeln!(
                        out,
                        "        <RectCenter width=\"{:.4}\" height=\"{:.4}\"/>",
                        nm_to_mm(*w),
                        nm_to_mm(*h)
                    );
                }
                PrimKey::Oval(w, h) => {
                    let _ = writeln!(
                        out,
                        "        <Oval width=\"{:.4}\" height=\"{:.4}\"/>",
                        nm_to_mm(*w),
                        nm_to_mm(*h)
                    );
                }
                PrimKey::RoundRect(w, h, r) => {
                    let _ = writeln!(
                        out,
                        "        <RectRound width=\"{:.4}\" height=\"{:.4}\" radius=\"{:.4}\"/>",
                        nm_to_mm(*w),
                        nm_to_mm(*h),
                        nm_to_mm(*r)
                    );
                }
                PrimKey::Contour(pts) if pts.len() >= 3 => {
                    out.push_str("        <Contour>\n");
                    let v: Vec<Pt> = pts.iter().map(|&(x, y)| Pt::new(x, y)).collect();
                    write_polygon_elem(out, &v, "Polygon", "          ");
                    out.push_str("        </Contour>\n");
                }
                PrimKey::Contour(_) => {}
            }
            out.push_str("      </EntryStandard>\n");
        }
        out.push_str("    </DictionaryStandard>\n");
        out.push_str("    <DictionaryLineDesc units=\"MILLIMETER\">\n");
        for (w, id) in &self.lines {
            let _ = writeln!(out, "      <EntryLineDesc id=\"{id}\">");
            let _ = writeln!(
                out,
                "        <LineDesc lineEnd=\"ROUND\" lineWidth=\"{:.4}\"/>",
                nm_to_mm(*w)
            );
            out.push_str("      </EntryLineDesc>\n");
        }
        out.push_str("    </DictionaryLineDesc>\n");
    }
}

pub(crate) fn write_polygon_elem(out: &mut String, pts: &[Pt], tag: &str, indent: &str) {
    if pts.len() < 3 {
        return;
    }
    let _ = writeln!(out, "{indent}<{tag}>");
    let _ = writeln!(
        out,
        "{indent}  <PolyBegin x=\"{:.4}\" y=\"{:.4}\"/>",
        nm_to_mm(pts[0].x),
        nm_to_mm(pts[0].y)
    );
    for &p in &pts[1..] {
        let _ = writeln!(
            out,
            "{indent}  <PolyStepSegment x=\"{:.4}\" y=\"{:.4}\"/>",
            nm_to_mm(p.x),
            nm_to_mm(p.y)
        );
    }
    let _ = writeln!(
        out,
        "{indent}  <PolyStepSegment x=\"{:.4}\" y=\"{:.4}\"/>",
        nm_to_mm(pts[0].x),
        nm_to_mm(pts[0].y)
    );
    let _ = writeln!(out, "{indent}</{tag}>");
}
