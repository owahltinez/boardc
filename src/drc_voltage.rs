use crate::drc::{Severity, Violation, ViolationKind};
use crate::drc_scene::{PadItem, ViaItem};
use crate::electrical::{ConductorSurface, ipc2221_min_clearance_nm, is_outer_layer};
use crate::geom::EPS_NM;
use crate::ir::{BoardIr, Nm, Pt};

pub(crate) fn layer_mask_side_bit(cu_layers: &[String], layer: &str) -> u8 {
    match cu_layers.iter().position(|l| l == layer) {
        Some(0) if cu_layers.len() == 1 && layer == "B.Cu" => 0b10,
        Some(0) => 0b01,
        Some(i) if i + 1 == cu_layers.len() => 0b10,
        Some(_) => 0,
        None => match layer {
            "F.Cu" => 0b01,
            "B.Cu" => 0b10,
            _ => 0,
        },
    }
}

pub(crate) struct VoltageHit<'a> {
    pub layer: &'a str,
    pub pos_nm: Pt,
    pub dist: f64,
    pub v_req: Nm,
    pub dv: f64,
    pub code: &'static str,
    pub item_a: &'a str,
    pub item_b: &'a str,
    pub net_a: &'a str,
    pub net_b: &'a str,
}

pub(crate) struct VoltageCtx<'a> {
    pub max_v_clr_nm: Nm,
    cu_layers: &'a [String],
}

impl<'a> VoltageCtx<'a> {
    pub(crate) fn new(board: &BoardIr, cu_layers: &'a [String]) -> Option<Self> {
        let mut lo = 0.0_f64;
        let mut hi = 0.0_f64;
        for nd in board.nets.values() {
            if let Some(v_hi) = nd.voltage_v {
                lo = lo.min(nd.min_voltage_v.unwrap_or(v_hi));
                hi = hi.max(v_hi);
            }
        }
        for nc in board.net_classes.values() {
            if let Some(v_hi) = nc.voltage_v {
                lo = lo.min(nc.min_voltage_v.unwrap_or(v_hi));
                hi = hi.max(v_hi);
            }
        }
        let max_v_clr_nm = ipc2221_min_clearance_nm(hi - lo, ConductorSurface::ExternalUncoated);
        (max_v_clr_nm > 0).then_some(Self {
            max_v_clr_nm,
            cu_layers,
        })
    }

    pub(crate) fn is_outer(&self, layer: &str) -> bool {
        is_outer_layer(self.cu_layers, layer)
    }

    pub(crate) fn surface(
        &self,
        layer: &str,
        exposed_a: bool,
        exposed_b: bool,
    ) -> (ConductorSurface, &'static str) {
        if !is_outer_layer(self.cu_layers, layer) {
            (ConductorSurface::Internal, "B1")
        } else if exposed_a || exposed_b {
            (ConductorSurface::ExternalUncoated, "B2")
        } else {
            (ConductorSurface::ExternalCoated, "B4")
        }
    }

    pub(crate) fn pad_exposed(&self, pad: &PadItem, layer: &str) -> bool {
        (pad.mask_sides & layer_mask_side_bit(self.cu_layers, layer)) != 0
    }

    pub(crate) fn via_exposed(&self, via: &ViaItem, layer: &str) -> bool {
        !via.tented && is_outer_layer(self.cu_layers, layer)
    }

    pub(crate) fn worst_shared_surface_and_layer<'b>(
        &self,
        layers: impl Iterator<Item = &'b str>,
        exposed_a: impl Fn(&str) -> bool,
        exposed_b: impl Fn(&str) -> bool,
    ) -> Option<(&'b str, ConductorSurface, &'static str)> {
        let mut best: Option<(&'b str, ConductorSurface, &'static str, u8)> = None;
        for l in layers {
            let (surf, code) = self.surface(l, exposed_a(l), exposed_b(l));
            let rank = match surf {
                ConductorSurface::Internal => 0,
                ConductorSurface::ExternalCoated => 1,
                ConductorSurface::ExternalUncoated => 2,
            };
            if best.is_none_or(|(_, _, _, br)| rank > br) {
                best = Some((l, surf, code, rank));
                if rank == 2 {
                    break;
                }
            }
        }
        best.map(|(l, s, c, _)| (l, s, c))
    }

    pub(crate) fn pair_req(
        &self,
        board: &BoardIr,
        net_a: &str,
        net_b: &str,
        surface: ConductorSurface,
        rule_req: Nm,
    ) -> Option<(Nm, f64)> {
        let dv = board.pair_voltage_diff_v(net_a, net_b)?;
        let v_req = ipc2221_min_clearance_nm(dv, surface);
        (v_req > rule_req).then_some((v_req, dv))
    }

    pub(crate) fn clamp_req(
        &self,
        board: &BoardIr,
        net_a: &str,
        net_b: &str,
        surface: ConductorSurface,
        req: Nm,
    ) -> Nm {
        self.pair_req(board, net_a, net_b, surface, req)
            .map_or(req, |(vr, _)| vr)
    }

    pub(crate) fn maybe_push(&self, out: &mut Vec<Violation>, hit: VoltageHit<'_>) {
        if hit.dist < hit.v_req as f64 - EPS_NM {
            let meas = hit.dist.max(0.0).round() as Nm;
            out.push(Violation {
                kind: ViolationKind::VoltageClearance,
                severity: Severity::Error,
                layer: hit.layer.to_string(),
                pos_nm: hit.pos_nm,
                measured_nm: meas,
                required_nm: hit.v_req,
                item_a: hit.item_a.to_string(),
                item_b: Some(hit.item_b.to_string()),
                net_a: hit.net_a.to_string(),
                net_b: hit.net_b.to_string(),
                message: format!(
                    "{} to {} voltage clearance {meas} nm < {} nm (IPC-2221B {} for dV={:.1} V)",
                    hit.item_a, hit.item_b, hit.v_req, hit.code, hit.dv
                ),
            });
        }
    }
}
