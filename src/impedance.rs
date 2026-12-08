use std::f64::consts::{E, PI};

use serde::{Deserialize, Serialize};

use crate::ir::{BoardIr, LayerKind, Nm, series_dielectric_props};

const ETA0: f64 = 376.730313668;
const C0_MM_PER_PS: f64 = 0.299792458;
const MIN_SOLVE_WIDTH_NM: Nm = 1_000;
const MAX_SOLVE_WIDTH_NM: Nm = 100_000_000;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TransmissionTopology {
    Microstrip,
    EmbeddedMicrostrip,
    Stripline,
    OffsetStripline,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RefPlaneSource {
    Explicit,
    Plane,
    Pour,
    Adjacent,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LayerImpedanceGeometry {
    pub layer: String,
    pub topology: TransmissionTopology,
    pub ref_layers: Vec<String>,
    pub ref_source: RefPlaneSource,
    pub copper_thickness_nm: Nm,
    pub h1_nm: Nm,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub h2_nm: Option<Nm>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub h_above_nm: Option<Nm>,
    pub er: f64,
    pub loss_tangent: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ImpedanceResult {
    pub layer: String,
    pub topology: TransmissionTopology,
    pub ref_layers: Vec<String>,
    pub ref_source: RefPlaneSource,
    pub copper_thickness_nm: Nm,
    pub h1_nm: Nm,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub h2_nm: Option<Nm>,
    pub er: f64,
    pub er_eff: f64,
    pub loss_tangent: f64,
    pub width_nm: Nm,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gap_nm: Option<Nm>,
    pub z0_ohm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub zdiff_ohm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub zeven_ohm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub zodd_ohm: Option<f64>,
    pub delay_ps_per_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub target_ohm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub solved_width_nm: Option<Nm>,
}

fn series_gap(
    cu: &[(&str, Nm)],
    diel_nm: &[Nm],
    diel_er: &[f64],
    diel_tan_d: &[f64],
    a: usize,
    b: usize,
) -> (Nm, f64, f64) {
    let diel_sum: Nm = diel_nm[a..b].iter().sum();
    let inter_cu: Nm = cu[(a + 1)..b].iter().map(|(_, t)| *t).sum();
    let total_h = (diel_sum + inter_cu).max(1);
    let (er, tan_d) =
        series_dielectric_props((a..b).map(|k| (diel_nm[k], diel_er[k], diel_tan_d[k])));
    (total_h, er, tan_d)
}

fn pick_nearest_refs(
    layer_idx: usize,
    n: usize,
    mut pred: impl FnMut(usize) -> bool,
) -> (Option<usize>, Option<usize>) {
    let above = (0..layer_idx).rev().find(|&i| pred(i));
    let below = ((layer_idx + 1)..n).find(|&i| pred(i));
    (above, below)
}

fn layer_has_plane_or_pour(board: &BoardIr, idx: usize, name: &str) -> bool {
    board
        .layers
        .get(idx)
        .is_some_and(|l| l.kind == LayerKind::Plane)
        || board.pours.iter().any(|p| p.layer == name)
        || board.filled_pours.iter().any(|p| p.layer == name)
}

/// Filters rule `ref_layers` for `layer`, dropping self-references and shielded layers on unscoped rules.
pub fn effective_rule_refs(
    board: &BoardIr,
    layer: &str,
    rule_layers_empty: bool,
    ref_layers: &[String],
) -> Vec<String> {
    let distinct: Vec<String> = ref_layers
        .iter()
        .filter(|rl| rl.as_str() != layer)
        .cloned()
        .collect();
    if !rule_layers_empty || distinct.is_empty() {
        return distinct;
    }
    let cu = board.copper_layer_names();
    let Some(layer_idx) = cu.iter().position(|c| c == layer) else {
        return distinct;
    };
    distinct
        .into_iter()
        .filter(|rl| {
            let Some(ref_idx) = cu.iter().position(|c| c == rl) else {
                return true;
            };
            let (lo, hi) = (layer_idx.min(ref_idx), layer_idx.max(ref_idx));
            !(lo + 1..hi).any(|k| layer_has_plane_or_pour(board, k, &cu[k]))
        })
        .collect()
}

/// Resolves stackup transmission-line geometry and reference plane(s) for a signal layer.
pub fn resolve_layer_geometry(
    board: &BoardIr,
    layer: &str,
    explicit_ref_layers: &[String],
    allow_adjacent_fallback: bool,
) -> Result<LayerImpedanceGeometry, String> {
    let (cu, diel_nm) = board.resolved_stackup_thicknesses();
    let (diel_er, diel_tan_d) = board.resolved_dielectric_props();
    if cu.len() < 2 {
        return Err(format!(
            "controlled impedance requires at least 2 copper layers (board has {})",
            cu.len()
        ));
    }
    let layer_idx = cu
        .iter()
        .position(|(name, _)| *name == layer)
        .ok_or_else(|| format!("unknown copper layer '{layer}'"))?;
    let cu_thick = cu[layer_idx].1;
    let is_plane = |i: usize| {
        board
            .layers
            .get(i)
            .is_some_and(|l| l.kind == LayerKind::Plane)
    };

    let (above_idx, below_idx, ref_source) = if !explicit_ref_layers.is_empty() {
        let mut ref_indices = Vec::with_capacity(explicit_ref_layers.len());
        for rl in explicit_ref_layers {
            if rl == layer {
                return Err(format!(
                    "reference layer '{rl}' cannot equal signal layer '{layer}'"
                ));
            }
            let idx = cu
                .iter()
                .position(|(name, _)| *name == rl)
                .ok_or_else(|| format!("unknown reference layer '{rl}'"))?;
            ref_indices.push(idx);
        }
        let (a, b) = pick_nearest_refs(layer_idx, cu.len(), |i| ref_indices.contains(&i));
        (a, b, RefPlaneSource::Explicit)
    } else {
        let (ra, rb) = pick_nearest_refs(layer_idx, cu.len(), |i| {
            layer_has_plane_or_pour(board, i, cu[i].0)
        });
        if ra.is_some() || rb.is_some() {
            let src = if ra.into_iter().chain(rb).all(is_plane) {
                RefPlaneSource::Plane
            } else {
                RefPlaneSource::Pour
            };
            (ra, rb, src)
        } else if allow_adjacent_fallback {
            let adj_a = layer_idx.checked_sub(1);
            let adj_b = (layer_idx + 1 < cu.len()).then_some(layer_idx + 1);
            (adj_a, adj_b, RefPlaneSource::Adjacent)
        } else {
            (None, None, RefPlaneSource::Adjacent)
        }
    };

    let (topology, ref_layers, h1_nm, h2_nm, h_above_nm, er, loss_tangent) =
        match (above_idx, below_idx) {
            (Some(a), Some(b)) => {
                let (h1, er1, td1) = series_gap(&cu, &diel_nm, &diel_er, &diel_tan_d, a, layer_idx);
                let (h2, er2, td2) = series_gap(&cu, &diel_nm, &diel_er, &diel_tan_d, layer_idx, b);
                let inv1 = 1.0 / h1 as f64;
                let inv2 = 1.0 / h2 as f64;
                let er_avg = (er1 * inv1 + er2 * inv2) / (inv1 + inv2);
                let td_avg = (er1 * inv1 * td1 + er2 * inv2 * td2) / (er1 * inv1 + er2 * inv2);
                let topo = if (h1 - h2).abs() <= 1_000 {
                    TransmissionTopology::Stripline
                } else {
                    TransmissionTopology::OffsetStripline
                };
                (
                    topo,
                    vec![cu[a].0.to_string(), cu[b].0.to_string()],
                    h1,
                    Some(h2),
                    None,
                    er_avg,
                    td_avg,
                )
            }
            (Some(r), None) | (None, Some(r)) => {
                let (ga, gb, is_outer, ea, eb) = if r < layer_idx {
                    (
                        r,
                        layer_idx,
                        layer_idx + 1 == cu.len(),
                        layer_idx,
                        cu.len() - 1,
                    )
                } else {
                    (layer_idx, r, layer_idx == 0, 0, layer_idx)
                };
                let (h1, er, td) = series_gap(&cu, &diel_nm, &diel_er, &diel_tan_d, ga, gb);
                let (topo, h_above) = if is_outer {
                    (TransmissionTopology::Microstrip, None)
                } else {
                    let (ha, _, _) = series_gap(&cu, &diel_nm, &diel_er, &diel_tan_d, ea, eb);
                    (TransmissionTopology::EmbeddedMicrostrip, Some(ha))
                };
                (topo, vec![cu[r].0.to_string()], h1, None, h_above, er, td)
            }
            (None, None) => {
                return Err(format!("no reference plane found for layer '{layer}'"));
            }
        };

    Ok(LayerImpedanceGeometry {
        layer: layer.to_string(),
        topology,
        ref_layers,
        ref_source,
        copper_thickness_nm: cu_thick,
        h1_nm,
        h2_nm,
        h_above_nm,
        er,
        loss_tangent,
    })
}

fn z01(u: f64) -> f64 {
    let u = u.max(1e-6);
    let fu = 6.0 + (2.0 * PI - 6.0) * (-(30.666 / u).powf(0.7528)).exp();
    (ETA0 / (2.0 * PI)) * (fu / u + (1.0 + (2.0 / u).powi(2)).sqrt()).ln()
}

fn er_eff_hj(u: f64, er: f64) -> f64 {
    let u = u.max(1e-6);
    let u4 = u.powi(4);
    let a = 1.0
        + (1.0 / 49.0) * ((u4 + (u / 52.0).powi(2)) / (u4 + 0.432)).ln()
        + (1.0 / 18.7) * (1.0 + (u / 18.1).powi(3)).ln();
    let b = 0.564 * ((er - 0.9) / (er + 3.0)).powf(0.053);
    0.5 * (er + 1.0) + 0.5 * (er - 1.0) * (1.0 + 10.0 / u).powf(-a * b)
}

fn microstrip_thickness_deltas(u: f64, th: f64, er: f64) -> (f64, f64) {
    if th <= 0.0 {
        return (0.0, 0.0);
    }
    let tanh_arg = (6.517 * u).sqrt().tanh();
    let coth = if tanh_arg > 1e-12 {
        1.0 / tanh_arg
    } else {
        1e12
    };
    let du1 = (th / PI) * (4.0 * E / (th * coth * coth)).ln_1p();
    let dur = 0.5 * (1.0 + 1.0 / (er - 1.0).max(0.0).sqrt().cosh()) * du1;
    (du1, dur)
}

fn microstrip_homogeneous_single(w: f64, h: f64, t: f64, er: f64) -> f64 {
    let u = (w / h).max(1e-6);
    let th = (t / h).max(0.0);
    let (du1, _) = microstrip_thickness_deltas(u, th, er);
    z01(u + du1) / er.sqrt()
}

fn microstrip_single(w: f64, h: f64, t: f64, er: f64) -> (f64, f64) {
    let u = (w / h).max(1e-6);
    let th = (t / h).max(0.0);
    let (du1, dur) = microstrip_thickness_deltas(u, th, er);
    let u1 = u + du1;
    let ur = u + dur;
    let er0 = er_eff_hj(ur, er);
    let z0 = z01(ur) / er0.sqrt();
    let er_eff = er0 * (z01(u1) / z01(ur)).powi(2);
    (z0, er_eff)
}

fn safe_pow10_log(g: f64, c: f64) -> f64 {
    if g <= c {
        10.0 * g.ln() - (g / c).powi(10).ln_1p()
    } else {
        10.0 * c.ln() - (c / g).powi(10).ln_1p()
    }
}

fn microstrip_coupled(w: f64, s: f64, h: f64, t: f64, er: f64) -> (f64, f64, f64, f64, f64, f64) {
    let u = (w / h).max(1e-6);
    let g = (s / h).max(1e-6);
    let g_kj = g.clamp(0.05, 10.0);
    let th = (t / h).max(0.0);
    let (du1, dur) = microstrip_thickness_deltas(u, th, er);
    let u1 = u + du1;
    let ur = u + dur;
    let er_s0 = er_eff_hj(ur, er);
    let z0_s = z01(ur) / er_s0.sqrt();
    let thick_factor = (z01(u1) / z01(ur)).powi(2);

    let v = ur * (20.0 + g_kj * g_kj) / (10.0 + g_kj * g_kj) + g_kj * (-g_kj).exp();
    let mut er_even = er_eff_hj(v, er);

    let d_o = 0.593 + 0.694 * (-0.562 * ur).exp();
    let b_o = 0.747 * er / (0.15 + er);
    let c_o = b_o - (b_o - 0.207) * (-0.414 * ur).exp();
    let a_o = 0.7287 * (er_s0 - 0.5 * (er + 1.0)) * (1.0 - (-0.179 * ur).exp());
    let mut er_odd = (0.5 * (er + 1.0) + a_o - er_s0) * (-c_o * g_kj.powf(d_o)).exp() + er_s0;

    let q1 = 0.8695 * ur.powf(0.194);
    let q2 = 1.0 + 0.7519 * g_kj + 0.189 * g_kj.powf(2.31);
    let q3 =
        0.1975 + (16.6 + (8.4 / g_kj).powi(6)).powf(-0.387) + safe_pow10_log(g_kj, 3.4) / 241.0;
    let q4 = (2.0 * q1 / q2) / ((-g_kj).exp() * ur.powf(q3) + (2.0 - (-g_kj).exp()) * ur.powf(-q3));

    let q5 = 1.794 + 1.14 * (0.638 / (g_kj + 0.517 * g_kj.powf(2.43))).ln_1p();
    let q6 = 0.2305 + safe_pow10_log(g_kj, 5.8) / 281.3 + (0.598 * g_kj.powf(1.154)).ln_1p() / 5.1;
    let q7 = (10.0 + 190.0 * g_kj * g_kj) / (1.0 + 82.3 * g_kj.powi(3));
    let q8 = (-6.5 - 0.95 * g_kj.ln() - (g_kj / 0.15).powi(5)).exp();
    let q9 = (q7.ln() * (q8 + 1.0 / 16.5)).max(0.0);
    let exp_arg = (ur.ln() * q6 * ur.powf(-q9)).clamp(-700.0, 50.0);
    let q10 = (1.0 / q2) * (q2 * q4 - q5 * exp_arg.exp());

    let mut fe = (z0_s / ETA0) * er_s0.sqrt() * q4;
    let mut fo = (z0_s / ETA0) * er_s0.sqrt() * q10;
    if g > 10.0 {
        let decay = (10.0 / g).powi(2);
        er_even = er_s0 + (er_even - er_s0) * decay;
        er_odd = er_s0 + (er_odd - er_s0) * decay;
        fe *= decay;
        fo *= decay;
    }

    let ze = z0_s * (er_s0 / er_even).sqrt() / (1.0 - fe).max(0.05);
    let zo_0 = z0_s * (er_s0 / er_odd).sqrt() / (1.0 - fo).max(0.05);
    let mut dy_odd = if th > 0.0 {
        (2.0 * th / g) / (ETA0 * er_odd.sqrt())
    } else {
        0.0
    };
    if g < 0.05 {
        dy_odd += (2.0 / PI) * (0.05 / g).ln() * (0.5 * (er + 1.0)) / (ETA0 * er_odd.sqrt());
    }
    let zo = 1.0 / (1.0 / zo_0 + dy_odd);
    (
        z0_s,
        ze,
        zo,
        er_s0 * thick_factor,
        er_even * thick_factor,
        er_odd * thick_factor,
    )
}

fn stripline_single(w: f64, b: f64, t: f64, er: f64) -> (f64, f64) {
    let h_eff = (b - t).max(1e-9);
    let m = 6.0 * h_eff / (3.0 * b - 2.0 * t);
    let dw = if t > 0.0 {
        let term1 = (t / (2.0 * b - t)).powi(2);
        let term2 = (1.0 / (4.0 * PI) / (w / t + 1.1)).powf(m);
        (t / PI) * (E / (term1 + term2).sqrt()).ln()
    } else {
        0.0
    };
    let wp = (w + dw).max(1e-9);
    let ratio = (4.0 / PI) * (h_eff / wp);
    let z0 = (30.0 / er.sqrt())
        * (ratio * (2.0 * ratio + ((2.0 * ratio).powi(2) + 6.27).sqrt())).ln_1p();
    (z0, er)
}

fn agm(mut a: f64, mut b: f64) -> f64 {
    for _ in 0..20 {
        let an = 0.5 * (a + b);
        let bn = (a * b).sqrt();
        if (an - bn).abs() <= 1e-15 * an {
            return an;
        }
        a = an;
        b = bn;
    }
    0.5 * (a + b)
}

fn stripline_k_ratios(w: f64, s: f64, b: f64) -> (f64, f64, f64) {
    let a = PI * w / (2.0 * b);
    let d = PI * s / (2.0 * b);
    if a > 10.0 {
        let base = w / b + (2.0 / PI) * 2.0_f64.ln();
        let k0_r = base;
        let ke_r = base - (1.0 / PI) * (-2.0 * d).exp().ln_1p();
        let ko_r = base - (1.0 / PI) * (-(-2.0 * d).exp_m1()).max(1e-300).ln();
        return (k0_r, ke_r, ko_r);
    }
    let ea = (-2.0 * a).exp();
    let ec = (-2.0 * (a + d)).exp();
    let ta = (1.0 - ea) / (1.0 + ea);
    let tc = (1.0 - ec) / (1.0 + ec);
    let kp0 = (4.0 * ea).sqrt() / (1.0 + ea);
    let ke = ta * tc;
    let om_ke = 2.0 * (ea + ec) / ((1.0 + ea) * (1.0 + ec));
    let kp_e = (om_ke * (1.0 + ke)).max(1e-300).sqrt();
    let ko = ta / tc;
    let om_ko = 2.0 * ea * (-(-2.0 * d).exp_m1()) / ((1.0 + ea) * (1.0 - ec));
    let kp_o = (om_ko * (1.0 + ko)).max(1e-300).sqrt();
    (
        agm(1.0, ta) / agm(1.0, kp0),
        agm(1.0, ke) / agm(1.0, kp_e),
        agm(1.0, ko) / agm(1.0, kp_o),
    )
}

fn stripline_coupled(w: f64, s: f64, b: f64, t: f64, er: f64) -> (f64, f64, f64) {
    let (k0_r, ke_r, ko_r) = stripline_k_ratios(w, s, b);
    let z0_0 = 30.0 * PI / (er.sqrt() * k0_r);
    let ze0 = 30.0 * PI / (er.sqrt() * ke_r);
    let zo0 = 30.0 * PI / (er.sqrt() * ko_r);
    if t > 0.0 {
        let (z0_t, _) = stripline_single(w, b, t, er);
        let d_y0 = 1.0 / z0_t - 1.0 / z0_0;
        let ze = 1.0 / (1.0 / ze0 + d_y0 * (z0_0 / ze0));
        let zo = 1.0 / (1.0 / zo0 + d_y0 * (z0_0 / zo0) + (2.0 * t / s) * er.sqrt() / ETA0);
        (z0_t, ze, zo)
    } else {
        (z0_0, ze0, zo0)
    }
}

impl LayerImpedanceGeometry {
    fn eval_single_z(&self, width_nm: Nm) -> (f64, f64) {
        let w = width_nm as f64;
        let t = self.copper_thickness_nm as f64;
        let h1 = self.h1_nm as f64;
        match self.topology {
            TransmissionTopology::Microstrip => microstrip_single(w, h1, t, self.er),
            TransmissionTopology::EmbeddedMicrostrip => {
                let (z0_ms, er_ms) = microstrip_single(w, h1, t, self.er);
                let h_above = self.h_above_nm.unwrap_or(0) as f64;
                let er_emb = er_ms + (self.er - er_ms) * (1.0 - (-1.55 * h_above / h1).exp());
                (z0_ms * (er_ms / er_emb).sqrt(), er_emb)
            }
            TransmissionTopology::Stripline => stripline_single(w, 2.0 * h1 + t, t, self.er),
            TransmissionTopology::OffsetStripline => {
                let h2 = self.h2_nm.unwrap_or(self.h1_nm) as f64;
                let s1 = h1.min(h2);
                let s2 = h1.max(h2);
                let alpha = (s1 / s2).powf(1.45);
                let (z_sym, _) = stripline_single(w, 2.0 * s1 + t, t, self.er);
                let z_inf = microstrip_homogeneous_single(w, s1, t, self.er);
                let z0 = 1.0 / (1.0 / z_inf + (1.0 / z_sym - 1.0 / z_inf) * alpha);
                (z0, self.er)
            }
        }
    }

    fn eval_diff_z(&self, width_nm: Nm, gap_nm: Nm) -> (f64, f64, f64, f64) {
        let w = width_nm as f64;
        let s = gap_nm as f64;
        let t = self.copper_thickness_nm as f64;
        let h1 = self.h1_nm as f64;
        match self.topology {
            TransmissionTopology::Microstrip => {
                let (z0_s, ze, zo, _, _, er_odd) = microstrip_coupled(w, s, h1, t, self.er);
                (z0_s, ze, zo, er_odd)
            }
            TransmissionTopology::EmbeddedMicrostrip => {
                let (z0_ms, ze_ms, zo_ms, er_ms, er_even_ms, er_odd_ms) =
                    microstrip_coupled(w, s, h1, t, self.er);
                let h_above = self.h_above_nm.unwrap_or(0) as f64;
                let k = 1.0 - (-1.55 * h_above / h1).exp();
                let er_emb = er_ms + (self.er - er_ms) * k;
                let er_even_emb = er_even_ms + (self.er - er_even_ms) * k;
                let er_odd_emb = er_odd_ms + (self.er - er_odd_ms) * k;
                (
                    z0_ms * (er_ms / er_emb).sqrt(),
                    ze_ms * (er_even_ms / er_even_emb).sqrt(),
                    zo_ms * (er_odd_ms / er_odd_emb).sqrt(),
                    er_odd_emb,
                )
            }
            TransmissionTopology::Stripline => {
                let (z0_t, ze, zo) = stripline_coupled(w, s, 2.0 * h1 + t, t, self.er);
                (z0_t, ze, zo, self.er)
            }
            TransmissionTopology::OffsetStripline => {
                let h2 = self.h2_nm.unwrap_or(self.h1_nm) as f64;
                let s1 = h1.min(h2);
                let s2 = h1.max(h2);
                let alpha = (s1 / s2).powf(1.45);
                let (z_sym, ze_sym, zo_sym) = stripline_coupled(w, s, 2.0 * s1 + t, t, self.er);
                let (z0_air, ze_air, zo_air, _, _, _) = microstrip_coupled(w, s, s1, t, 1.0);
                let inv_sq_er = 1.0 / self.er.sqrt();
                let interp = |zs: f64, z_air: f64| {
                    let zi = z_air * inv_sq_er;
                    1.0 / (1.0 / zi + (1.0 / zs - 1.0 / zi) * alpha)
                };
                (
                    interp(z_sym, z0_air),
                    interp(ze_sym, ze_air),
                    interp(zo_sym, zo_air),
                    self.er,
                )
            }
        }
    }

    fn build_result(
        &self,
        width_nm: Nm,
        gap_nm: Option<Nm>,
        z0_ohm: f64,
        er_eff: f64,
        diff: Option<(f64, f64)>,
    ) -> ImpedanceResult {
        ImpedanceResult {
            layer: self.layer.clone(),
            topology: self.topology,
            ref_layers: self.ref_layers.clone(),
            ref_source: self.ref_source,
            copper_thickness_nm: self.copper_thickness_nm,
            h1_nm: self.h1_nm,
            h2_nm: self.h2_nm,
            er: self.er,
            er_eff,
            loss_tangent: self.loss_tangent,
            width_nm,
            gap_nm,
            z0_ohm,
            zdiff_ohm: diff.map(|(_, zo)| 2.0 * zo),
            zeven_ohm: diff.map(|(ze, _)| ze),
            zodd_ohm: diff.map(|(_, zo)| zo),
            delay_ps_per_mm: er_eff.sqrt() / C0_MM_PER_PS,
            target_ohm: None,
            solved_width_nm: None,
        }
    }

    /// Evaluates single-ended impedance `Z0` at `width_nm`.
    pub fn eval_single(&self, width_nm: Nm) -> Result<ImpedanceResult, String> {
        if width_nm <= 0 {
            return Err(format!("trace width_nm ({width_nm}) must be > 0"));
        }
        let (z0, er_eff) = self.eval_single_z(width_nm);
        Ok(self.build_result(width_nm, None, z0, er_eff, None))
    }

    /// Evaluates edge-coupled differential impedance `(Zdiff, Zeven, Zodd)` at `(width_nm, gap_nm)`.
    pub fn eval_diff(&self, width_nm: Nm, gap_nm: Nm) -> Result<ImpedanceResult, String> {
        if width_nm <= 0 {
            return Err(format!("trace width_nm ({width_nm}) must be > 0"));
        }
        if gap_nm <= 0 {
            return Err(format!("differential gap_nm ({gap_nm}) must be > 0"));
        }
        let (z0, ze, zo, er_eff) = self.eval_diff_z(width_nm, gap_nm);
        Ok(self.build_result(width_nm, Some(gap_nm), z0, er_eff, Some((ze, zo))))
    }

    /// Solves trace width in nanometers for a target single-ended (`gap_nm = None`) or differential (`gap_nm = Some`) impedance.
    pub fn solve_width_for_target(
        &self,
        target_ohm: f64,
        gap_nm: Option<Nm>,
    ) -> Result<Nm, String> {
        if !target_ohm.is_finite() || target_ohm <= 0.0 {
            return Err(format!("target_ohm ({target_ohm}) must be finite and > 0"));
        }
        if let Some(gap) = gap_nm
            && gap <= 0
        {
            return Err(format!("differential gap_nm ({gap}) must be > 0"));
        }
        let z_at = |w: Nm| -> f64 {
            match gap_nm {
                Some(gap) => 2.0 * self.eval_diff_z(w, gap).2,
                None => self.eval_single_z(w).0,
            }
        };
        let z_lo = z_at(MIN_SOLVE_WIDTH_NM);
        let z_hi = z_at(MAX_SOLVE_WIDTH_NM);
        if !z_lo.is_finite() || !z_hi.is_finite() || target_ohm > z_lo || target_ohm < z_hi {
            return Err(format!(
                "target impedance {target_ohm:.2} ohm on layer '{}' is outside achievable range [{z_hi:.2}, {z_lo:.2}] ohm",
                self.layer
            ));
        }
        let mut lo = MIN_SOLVE_WIDTH_NM;
        let mut hi = MAX_SOLVE_WIDTH_NM;
        while lo + 1 < hi {
            let mid = lo + (hi - lo) / 2;
            if z_at(mid) > target_ohm {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        if (z_at(lo) - target_ohm).abs() <= (z_at(hi) - target_ohm).abs() {
            Ok(lo)
        } else {
            Ok(hi)
        }
    }
}

/// Computes single-ended characteristic impedance `Z0` for a trace on `layer`.
pub fn solve_single_ended(
    board: &BoardIr,
    layer: &str,
    width_nm: Nm,
    explicit_ref_layers: &[String],
    allow_adjacent_fallback: bool,
) -> Result<ImpedanceResult, String> {
    if width_nm <= 0 {
        return Err(format!("trace width_nm ({width_nm}) must be > 0"));
    }
    resolve_layer_geometry(board, layer, explicit_ref_layers, allow_adjacent_fallback)?
        .eval_single(width_nm)
}

/// Computes edge-coupled differential impedance `(Zdiff, Zeven, Zodd)` on `layer`.
pub fn solve_differential(
    board: &BoardIr,
    layer: &str,
    width_nm: Nm,
    gap_nm: Nm,
    explicit_ref_layers: &[String],
    allow_adjacent_fallback: bool,
) -> Result<ImpedanceResult, String> {
    if width_nm <= 0 {
        return Err(format!("trace width_nm ({width_nm}) must be > 0"));
    }
    if gap_nm <= 0 {
        return Err(format!("differential gap_nm ({gap_nm}) must be > 0"));
    }
    resolve_layer_geometry(board, layer, explicit_ref_layers, allow_adjacent_fallback)?
        .eval_diff(width_nm, gap_nm)
}

/// Solves trace width in nanometers for a target single-ended (`gap_nm = None`) or differential (`gap_nm = Some`) impedance.
pub fn solve_width_for_target(
    board: &BoardIr,
    layer: &str,
    target_ohm: f64,
    gap_nm: Option<Nm>,
    explicit_ref_layers: &[String],
    allow_adjacent_fallback: bool,
) -> Result<Nm, String> {
    resolve_layer_geometry(board, layer, explicit_ref_layers, allow_adjacent_fallback)?
        .solve_width_for_target(target_ohm, gap_nm)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ir::{BoardSpec, LayerDef, Side, Stackup, mm, um};

    fn four_layer_board(er: f64) -> BoardIr {
        let spec = BoardSpec {
            name: "jlc4".into(),
            size_nm: Some([mm(20.0), mm(20.0)]),
            layers: vec![
                LayerDef {
                    name: "F.Cu".into(),
                    kind: LayerKind::Signal,
                    side: Some(Side::Top),
                    thickness_nm: Some(35_000),
                },
                LayerDef {
                    name: "In1.Cu".into(),
                    kind: LayerKind::Plane,
                    side: None,
                    thickness_nm: Some(17_500),
                },
                LayerDef {
                    name: "In2.Cu".into(),
                    kind: LayerKind::Plane,
                    side: None,
                    thickness_nm: Some(17_500),
                },
                LayerDef {
                    name: "B.Cu".into(),
                    kind: LayerKind::Signal,
                    side: Some(Side::Bottom),
                    thickness_nm: Some(35_000),
                },
            ],
            stackup: Stackup {
                thickness_nm: 1_600_000,
                dielectric_nm: vec![210_400, 1_065_000, 210_400],
                dielectric_er: vec![er],
                ..Default::default()
            },
            ..Default::default()
        };
        BoardIr::from_spec(&spec).unwrap()
    }

    #[test]
    fn microstrip_embedded_and_stripline_accuracy_and_limits() {
        let b4 = four_layer_board(4.6);
        let res = solve_single_ended(&b4, "F.Cu", um(350.0), &[], false).unwrap();
        assert_eq!(res.topology, TransmissionTopology::Microstrip);
        assert_eq!(res.ref_layers, vec!["In1.Cu"]);
        assert!((res.z0_ohm - 50.7).abs() < 1.5, "got {}", res.z0_ohm);

        let diff = solve_differential(&b4, "F.Cu", um(250.0), um(200.0), &[], false).unwrap();
        let ze = diff.zeven_ohm.unwrap();
        let zo = diff.zodd_ohm.unwrap();
        assert!(ze > diff.z0_ohm && diff.z0_ohm > zo);
        assert!((diff.zdiff_ohm.unwrap() - 100.25).abs() < 2.0);

        let wide = solve_differential(&b4, "F.Cu", um(250.0), mm(20.0), &[], false).unwrap();
        assert!((wide.zeven_ohm.unwrap() - wide.z0_ohm).abs() < 0.05);
        assert!((wide.zodd_ohm.unwrap() - wide.z0_ohm).abs() < 0.05);

        let w50 = solve_width_for_target(&b4, "F.Cu", 50.0, None, &[], false).unwrap();
        let check = solve_single_ended(&b4, "F.Cu", w50, &[], false).unwrap();
        assert!((check.z0_ohm - 50.0).abs() < 0.1);

        // Embedded microstrip continuously approaches surface microstrip as h_above -> 0.
        let (z_surf, er_surf) = microstrip_single(250_000.0, 210_400.0, 35_000.0, 4.6);
        let geom_emb_0 = LayerImpedanceGeometry {
            layer: "In1.Cu".into(),
            topology: TransmissionTopology::EmbeddedMicrostrip,
            ref_layers: vec!["In2.Cu".into()],
            ref_source: RefPlaneSource::Plane,
            copper_thickness_nm: 35_000,
            h1_nm: 210_400,
            h2_nm: None,
            h_above_nm: Some(0),
            er: 4.6,
            loss_tangent: 0.02,
        };
        let r0 = geom_emb_0.eval_single(250_000).unwrap();
        assert!((r0.z0_ohm - z_surf).abs() < 1e-9);
        assert!((r0.er_eff - er_surf).abs() < 1e-9);

        // Stripline even > single > odd and offset smoothly approaches symmetric.
        let (z_sl, ze_sl, zo_sl) =
            stripline_coupled(150_000.0, 150_000.0, 400_000.0, 17_500.0, 4.5);
        assert!(ze_sl > z_sl && z_sl > zo_sl);
        let (_, ze_wide, zo_wide) =
            stripline_coupled(150_000.0, 5_000_000.0, 400_000.0, 17_500.0, 4.5);
        assert!((ze_wide - z_sl).abs() < 0.15);
        assert!((zo_wide - z_sl).abs() < 0.15);
    }

    #[test]
    fn regression_microstrip_coupled_stripline_offset_and_embedded() {
        // 1a. 2-layer 2oz copper 3-mil gap: Zdiff strictly decreases across w=0.1..3.0mm.
        let mut prev = f64::INFINITY;
        for step in 1..=30 {
            let w = step as f64 * 100_000.0;
            let (_, ze, zo, _, _, _) = microstrip_coupled(w, 75_000.0, 1_510_000.0, 70_000.0, 4.5);
            let zdiff = 2.0 * zo;
            assert!(
                zdiff.is_finite() && ze > zo && zdiff < prev,
                "w={w}: {zdiff} >= {prev}"
            );
            prev = zdiff;
        }
        // 1b. 4-layer 3oz narrow gap: Zdiff strictly decreases across w=0.05..0.5mm.
        let mut prev = f64::INFINITY;
        for step in 1..=10 {
            let w = step as f64 * 50_000.0;
            let (_, ze, zo, _, _, _) = microstrip_coupled(w, 60_000.0, 210_400.0, 105_000.0, 4.6);
            let zdiff = 2.0 * zo;
            assert!(
                zdiff.is_finite() && ze > zo && zdiff < prev,
                "w={w}: {zdiff} >= {prev}"
            );
            prev = zdiff;
        }
        // 1c. Wide trace w=20mm, s=20mm: Zdiff matches 2 * Z0 within 1%.
        let (z0_w, _, zo_w, _, _, _) =
            microstrip_coupled(20_000_000.0, 20_000_000.0, 210_400.0, 35_000.0, 4.6);
        let rel = ((2.0 * zo_w - 2.0 * z0_w) / (2.0 * z0_w)).abs();
        assert!(
            rel < 0.01,
            "wide microstrip Zdiff={} vs 2*Z0={}",
            2.0 * zo_w,
            2.0 * z0_w
        );

        // 2. Stripline wide-trace monotonicity up to 100mm and low target solve.
        let mut prev_zo = f64::INFINITY;
        for w_um in [100, 500, 1_000, 5_000, 20_000, 50_000, 100_000] {
            let (z0, ze, zo) =
                stripline_coupled(um(w_um as f64) as f64, 150_000.0, 400_000.0, 17_500.0, 4.5);
            assert!(
                ze >= z0 && z0 >= zo && zo < prev_zo,
                "w_um={w_um}: {ze}/{z0}/{zo}"
            );
            prev_zo = zo;
        }
        let geom_sl = LayerImpedanceGeometry {
            layer: "In2.Cu".into(),
            topology: TransmissionTopology::Stripline,
            ref_layers: vec!["In1.Cu".into(), "In3.Cu".into()],
            ref_source: RefPlaneSource::Plane,
            copper_thickness_nm: 17_500,
            h1_nm: 191_250,
            h2_nm: Some(191_250),
            h_above_nm: None,
            er: 4.5,
            loss_tangent: 0.02,
        };
        let w_3ohm = geom_sl.solve_width_for_target(3.0, Some(150_000)).unwrap();
        let chk_3ohm = geom_sl.eval_diff(w_3ohm, 150_000).unwrap();
        assert!((chk_3ohm.zdiff_ohm.unwrap() - 3.0).abs() < 0.1);

        // 3. OffsetStripline bounded between Z_sym and Z_inf, monotonic in h2 (~54.76 ohm at 6L dual-stripline).
        let z_sym = stripline_single(150_000.0, 2.0 * 150_000.0 + 17_500.0, 17_500.0, 4.5).0;
        let z_inf = microstrip_homogeneous_single(150_000.0, 150_000.0, 17_500.0, 4.5);
        let mut prev_off = z_sym;
        for h2 in [200_000, 500_000, 1_067_500, 5_000_000, 50_000_000] {
            let g_off = LayerImpedanceGeometry {
                layer: "In2.Cu".into(),
                topology: TransmissionTopology::OffsetStripline,
                ref_layers: vec!["In1.Cu".into(), "In3.Cu".into()],
                ref_source: RefPlaneSource::Plane,
                copper_thickness_nm: 17_500,
                h1_nm: 150_000,
                h2_nm: Some(h2),
                h_above_nm: None,
                er: 4.5,
                loss_tangent: 0.02,
            };
            let z = g_off.eval_single(150_000).unwrap().z0_ohm;
            assert!(
                z > prev_off && z < z_inf,
                "h2={h2}: {z_sym} < {z} < {z_inf}"
            );
            if h2 == 1_067_500 {
                assert!((z - 54.76).abs() / 54.76 < 0.03, "got {z}");
            }
            prev_off = z;
        }

        // 4. EmbeddedMicrostrip differential scales with er_odd_emb toward homogeneous limit.
        let (z0_s, ze_s, zo_s, er_s, er_es, er_os) =
            microstrip_coupled(250_000.0, 200_000.0, 210_400.0, 35_000.0, 4.6);
        let g_emb_far = LayerImpedanceGeometry {
            layer: "In1.Cu".into(),
            topology: TransmissionTopology::EmbeddedMicrostrip,
            ref_layers: vec!["In2.Cu".into()],
            ref_source: RefPlaneSource::Plane,
            copper_thickness_nm: 35_000,
            h1_nm: 210_400,
            h2_nm: None,
            h_above_nm: Some(20_000_000),
            er: 4.6,
            loss_tangent: 0.02,
        };
        let r_far = g_emb_far.eval_diff(250_000, 200_000).unwrap();
        assert!((r_far.er_eff - 4.6).abs() < 1e-4);
        assert!((r_far.z0_ohm - z0_s * (er_s / 4.6).sqrt()).abs() < 1e-3);
        assert!((r_far.zeven_ohm.unwrap() - ze_s * (er_es / 4.6).sqrt()).abs() < 1e-3);
        assert!((r_far.zodd_ohm.unwrap() - zo_s * (er_os / 4.6).sqrt()).abs() < 1e-3);
        assert!((r_far.zdiff_ohm.unwrap() - 2.0 * zo_s * (er_os / 4.6).sqrt()).abs() < 1e-3);
    }
}
