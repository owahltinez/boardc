use std::collections::{BTreeMap, HashMap};

use crate::schematic::{NetMeta, NetRole, PinSide, SchComponent, SchGroup, SchPin, pin_type_badge};

pub(crate) const STUB_LEN: f64 = 24.0;
pub(crate) const PIN_ROW_H: f64 = 22.0;
pub(crate) const FIRST_PIN_Y: f64 = 58.0;
const BOX_HDR_H: f64 = 48.0;
const TRACK_STEP: f64 = 12.0;
const ALLEY_STEP: f64 = 18.0;
const ALLEY_TOP_PAD: f64 = 18.0;
const GROUP_PAD: f64 = 20.0;
const GROUP_HDR_H: f64 = 28.0;

pub(crate) struct CompBox {
    pub comp_idx: usize,
    pub x: f64,
    pub y: f64,
    pub w: f64,
    pub h: f64,
}

pub(crate) struct RouteSeg {
    pub color: &'static str,
    pub label: String,
    pub label_pos: (f64, f64),
    pub segments: Vec<(f64, f64, f64, f64)>,
    pub junctions: Vec<(f64, f64)>,
}

pub(crate) struct GroupLayout {
    pub width: f64,
    pub height: f64,
    pub boxes: Vec<CompBox>,
    pub routes: Vec<RouteSeg>,
}

fn pin_inside_len(p: &SchPin) -> usize {
    let badge = pin_type_badge(p.pin_type);
    let lbl = p.label.as_deref().map_or(0, |s| s.chars().count());
    match (lbl > 0, !badge.is_empty()) {
        (true, true) => lbl + badge.len() + 3,
        (true, false) => lbl,
        (false, true) => badge.len() + 2,
        (false, false) => 0,
    }
}

fn pin_outside_ext(p: &SchPin, nets: &BTreeMap<String, NetMeta>) -> f64 {
    let num_w = (p.num.chars().count() as f64) * 6.0 + 6.0;
    match &p.net {
        Some(net) => match nets.get(net) {
            Some(meta) => match meta.role {
                NetRole::Ground => STUB_LEN + (net.chars().count() as f64) * 6.8 + 26.0,
                NetRole::Power => {
                    let extra = meta.tag.as_deref().map_or(0, |t| t.chars().count() + 3);
                    STUB_LEN + ((net.chars().count() + extra) as f64) * 6.8 + 26.0
                }
                NetRole::GlobalFlag => {
                    let extra = meta.tag.as_deref().map_or(0, |t| t.chars().count() + 3);
                    STUB_LEN + ((net.chars().count() + extra) as f64) * 6.5 + 24.0
                }
                NetRole::LocalWired => (STUB_LEN + 18.0).max(num_w + 18.0),
            },
            None => STUB_LEN + 16.0,
        },
        None => {
            STUB_LEN
                + if p.pin_type == Some(crate::ir::PinType::Nc) {
                    26.0
                } else {
                    12.0
                }
        }
    }
}

fn measure_comp(c: &SchComponent, nets: &BTreeMap<String, NetMeta>) -> (f64, f64, f64, f64) {
    let ref_chars = c.refdes.chars().count() + if c.dnp { 6 } else { 0 };
    let hdr_chars = ref_chars
        .max(c.value.chars().count())
        .max(c.footprint.chars().count());
    let hdr_w = (hdr_chars as f64) * 7.8 + 28.0;
    let l_in = c.left_pins.iter().map(pin_inside_len).max().unwrap_or(0);
    let r_in = c.right_pins.iter().map(pin_inside_len).max().unwrap_or(0);
    let box_w = hdr_w.max(((l_in + r_in) as f64) * 6.4 + 34.0).max(136.0);
    let rows = c.left_pins.len().max(c.right_pins.len()).max(1);
    let box_h = BOX_HDR_H + (rows as f64) * PIN_ROW_H + 10.0;
    let l_ext = c
        .left_pins
        .iter()
        .map(|p| pin_outside_ext(p, nets))
        .fold(STUB_LEN + 14.0, f64::max);
    let r_ext = c
        .right_pins
        .iter()
        .map(|p| pin_outside_ext(p, nets))
        .fold(STUB_LEN + 14.0, f64::max);
    (box_w, box_h, l_ext, r_ext)
}

struct PinEnd {
    col: usize,
    side: PinSide,
    stub_x: f64,
    pin_y: f64,
}

fn push_channel_spine(
    segments: &mut Vec<(f64, f64, f64, f64)>,
    vx: f64,
    ch_ends: &[&PinEnd],
    init_y: Option<f64>,
) -> (f64, f64) {
    let (mut min_y, mut max_y) = init_y.map_or((f64::INFINITY, f64::NEG_INFINITY), |y| (y, y));
    for e in ch_ends {
        segments.push((e.stub_x, e.pin_y, vx, e.pin_y));
        min_y = min_y.min(e.pin_y);
        max_y = max_y.max(e.pin_y);
    }
    if (max_y - min_y).abs() > 0.1 {
        segments.push((vx, min_y, vx, max_y));
    }
    (min_y, max_y)
}

fn collect_junctions(segments: &[(f64, f64, f64, f64)]) -> Vec<(f64, f64)> {
    let q = |v: f64| (v * 10.0).round() as i64;
    let mut pts: BTreeMap<(i64, i64), (f64, f64)> = BTreeMap::new();
    for &(ax, ay, bx, by) in segments {
        pts.entry((q(ax), q(ay))).or_insert((ax, ay));
        pts.entry((q(bx), q(by))).or_insert((bx, by));
    }
    let mut junctions = Vec::new();
    for ((px, py), pt) in pts {
        let mut inc = 0usize;
        for &(ax, ay, bx, by) in segments {
            let (qax, qay, qbx, qby) = (q(ax), q(ay), q(bx), q(by));
            if qax == qbx && qay == qby {
                continue;
            }
            if (px == qax && py == qay) || (px == qbx && py == qby) {
                inc += 1;
            } else if (qax == qbx && px == qax && py > qay.min(qby) && py < qay.max(qby))
                || (qay == qby && py == qay && px > qax.min(qbx) && px < qax.max(qbx))
            {
                inc += 2;
            }
        }
        if inc >= 3 {
            junctions.push(pt);
        }
    }
    junctions
}

pub(crate) fn layout_group(
    comps: &[SchComponent],
    grp: &SchGroup,
    nets: &BTreeMap<String, NetMeta>,
) -> GroupLayout {
    let n = grp.comp_indices.len();
    let cols = (n as f64).sqrt().ceil().clamp(1.0, 4.0) as usize;
    let rows = n.div_ceil(cols).max(1);
    let dims: Vec<_> = grp
        .comp_indices
        .iter()
        .map(|&ci| measure_comp(&comps[ci], nets))
        .collect();

    let mut col_l_ext = vec![STUB_LEN + 14.0; cols];
    let mut col_w = vec![136.0_f64; cols];
    let mut col_r_ext = vec![STUB_LEN + 14.0; cols];
    let mut row_h = vec![80.0_f64; rows];
    for (slot, &(bw, bh, le, re)) in dims.iter().enumerate() {
        let (r, c) = (slot / cols, slot % cols);
        col_w[c] = col_w[c].max(bw);
        col_l_ext[c] = col_l_ext[c].max(le);
        col_r_ext[c] = col_r_ext[c].max(re);
        row_h[r] = row_h[r].max(bh);
    }

    let mut local_net_pins: BTreeMap<String, Vec<(usize, PinSide, usize)>> = BTreeMap::new();
    for (slot, &ci) in grp.comp_indices.iter().enumerate() {
        let comp = &comps[ci];
        for (side, pins) in [
            (PinSide::Left, &comp.left_pins),
            (PinSide::Right, &comp.right_pins),
        ] {
            for (pi, p) in pins.iter().enumerate() {
                if let Some(ref net) = p.net
                    && nets.get(net).is_some_and(|m| m.role == NetRole::LocalWired)
                {
                    local_net_pins
                        .entry(net.clone())
                        .or_default()
                        .push((slot, side, pi));
                }
            }
        }
    }

    let mut chan_tracks = vec![0usize; cols + 1];
    let mut alley_tracks = vec![0usize; rows];
    let mut max_half_lw = vec![0.0_f64; cols + 1];
    let mut net_v_slots: HashMap<(&str, usize), usize> = HashMap::new();
    let mut net_h_slot: HashMap<&str, (usize, usize)> = HashMap::new();

    for (net, pins) in &local_net_pins {
        let mut used_chans: Vec<usize> = Vec::new();
        let mut min_row = usize::MAX;
        for &(slot, side, _) in pins {
            let (r, c) = (slot / cols, slot % cols);
            min_row = min_row.min(r);
            let ch = if side == PinSide::Left { c } else { c + 1 };
            if !used_chans.contains(&ch) {
                used_chans.push(ch);
            }
        }
        for &ch in &used_chans {
            let tid = chan_tracks[ch];
            chan_tracks[ch] += 1;
            net_v_slots.insert((net.as_str(), ch), tid);
        }
        if used_chans.len() == 1 {
            let half_lw = ((net.chars().count().max(1) as f64) * 6.2 + 8.0) * 0.5;
            max_half_lw[used_chans[0]] = max_half_lw[used_chans[0]].max(half_lw);
        } else if used_chans.len() > 1 {
            let alley = min_row.min(rows - 1);
            let tid = alley_tracks[alley];
            alley_tracks[alley] += 1;
            net_h_slot.insert(net.as_str(), (alley, tid));
        }
    }

    let left_pad = (max_half_lw[0] - 8.0).max(0.0);
    let chan_w: Vec<f64> = chan_tracks
        .iter()
        .enumerate()
        .map(|(ch, &cnt)| {
            let base = ((cnt.max(1) + 1) as f64) * TRACK_STEP + 8.0;
            if ch == 0 {
                base.max(
                    left_pad + (cnt.saturating_sub(1) as f64) * TRACK_STEP + 8.0 + max_half_lw[0],
                )
            } else if ch == cols {
                base.max(8.0 + (cnt.saturating_sub(1) as f64) * TRACK_STEP + max_half_lw[cols])
            } else {
                base
            }
        })
        .collect();
    let alley_h: Vec<f64> = alley_tracks
        .iter()
        .map(|&cnt| (cnt.max(1) as f64) * ALLEY_STEP + ALLEY_TOP_PAD)
        .collect();

    let mut chan_x = vec![0.0_f64; cols + 1];
    let mut box_x_of_col = vec![0.0_f64; cols];
    let mut cur_x = GROUP_PAD;
    for c in 0..cols {
        chan_x[c] = cur_x;
        cur_x += chan_w[c] + col_l_ext[c];
        box_x_of_col[c] = cur_x;
        cur_x += col_w[c] + col_r_ext[c];
    }
    chan_x[cols] = cur_x;
    cur_x += chan_w[cols] + GROUP_PAD;

    let mut alley_y = vec![0.0_f64; rows];
    let mut row_y = vec![0.0_f64; rows];
    let mut cur_y = if grp.has_frame {
        GROUP_HDR_H + GROUP_PAD
    } else {
        GROUP_PAD
    } + 12.0;
    for r in 0..rows {
        row_y[r] = cur_y;
        cur_y += row_h[r];
        alley_y[r] = cur_y;
        cur_y += alley_h[r];
    }
    let total_h = cur_y + GROUP_PAD;

    let boxes: Vec<CompBox> = grp
        .comp_indices
        .iter()
        .enumerate()
        .map(|(slot, &ci)| CompBox {
            comp_idx: ci,
            x: box_x_of_col[slot % cols],
            y: row_y[slot / cols],
            w: col_w[slot % cols],
            h: dims[slot].1,
        })
        .collect();

    let mut routes = Vec::with_capacity(local_net_pins.len());
    for (net, pins) in &local_net_pins {
        let ends: Vec<PinEnd> = pins
            .iter()
            .map(|&(slot, side, pi)| {
                let b = &boxes[slot];
                let stub_x = if side == PinSide::Left {
                    b.x - STUB_LEN
                } else {
                    b.x + b.w + STUB_LEN
                };
                PinEnd {
                    col: slot % cols,
                    side,
                    stub_x,
                    pin_y: b.y + FIRST_PIN_Y + (pi as f64) * PIN_ROW_H,
                }
            })
            .collect();

        let mut by_chan: BTreeMap<usize, Vec<&PinEnd>> = BTreeMap::new();
        for e in &ends {
            let ch = if e.side == PinSide::Left {
                e.col
            } else {
                e.col + 1
            };
            by_chan.entry(ch).or_default().push(e);
        }

        let chan_vx = |ch: usize| {
            let pad = if ch == 0 { left_pad } else { 0.0 };
            chan_x[ch] + 8.0 + pad + (net_v_slots[&(net.as_str(), ch)] as f64) * TRACK_STEP
        };

        let mut segments = Vec::new();
        let label_pos = if by_chan.len() == 1 {
            let (&ch, ch_ends) = by_chan.iter().next().unwrap();
            let vx = chan_vx(ch);
            let (min_y, max_y) = push_channel_spine(&mut segments, vx, ch_ends, None);
            (vx, (min_y + max_y) * 0.5 - 5.0)
        } else {
            let (alley, h_tid) = net_h_slot[net.as_str()];
            let hy = alley_y[alley] + ALLEY_TOP_PAD + (h_tid as f64) * ALLEY_STEP;
            let mut min_vx = f64::INFINITY;
            let mut max_vx = f64::NEG_INFINITY;
            for (&ch, ch_ends) in &by_chan {
                let vx = chan_vx(ch);
                min_vx = min_vx.min(vx);
                max_vx = max_vx.max(vx);
                push_channel_spine(&mut segments, vx, ch_ends, Some(hy));
            }
            segments.push((min_vx, hy, max_vx, hy));
            ((min_vx + max_vx) * 0.5, hy - 5.0)
        };
        let junctions = collect_junctions(&segments);
        routes.push(RouteSeg {
            color: nets.get(net).map_or("#1d4ed8", |m| m.color),
            label: net.clone(),
            label_pos,
            segments,
            junctions,
        });
    }

    GroupLayout {
        width: cur_x,
        height: total_h,
        boxes,
        routes,
    }
}
