//! Asymmetric per-stream TX overflow scheduler over two 100BASE-TX ports.
//!
//! Enforces legal FPGA `fpp` (`8`, `16`, `32`) and per-`fpp` channel caps (`40/22/11`),
//! accounts for concurrent AES67 TX streams and switch bridge reserves, preserves live
//! slot indices across LAG promotion, and parks overflow streams until dual-port TX opens.

use crate::fpga::{Port, PortMode, HW_TX_STREAMS};
use soundflex_protocol::control::{TxStreamCfg, MAX_TX_STREAMS};

pub const PORT_BUDGET_BPS: u32 = 85_000_000;
pub const CTRL_RESERVE_BPS: u32 = 500_000;
pub const AES67_STREAM_BPS: u32 = 9_840_000;
pub const BRIDGE_RESERVE_BPS: u32 = 15_000_000;

const WIRE_EXTRA_BYTES: u32 = 24;
const FRAME_HEADER_BYTES: u32 = 48;
const MIN_FRAME_BYTES: u32 = 60;
pub const MAX_AUDIO_PAYLOAD: u32 = 1500 - 34;

/// Maximum legal channel count for a hardware-supported `fpp`.
pub const fn max_channels_for_fpp(fpp: u16) -> Option<u16> {
    match fpp {
        8 => Some(40),
        16 => Some(22),
        32 => Some(11),
        _ => None,
    }
}

pub fn validate_tx_stream(s: &TxStreamCfg) -> bool {
    let Some(max_ch) = max_channels_for_fpp(s.fpp) else {
        return false;
    };
    s.channel_count <= max_ch && s.channels().len() == usize::from(s.channel_count)
}

pub fn stream_bps(channels: u16, fpp: u16, sample_rate: u32) -> Option<u32> {
    let max_ch = max_channels_for_fpp(fpp)?;
    if channels > max_ch || sample_rate == 0 {
        return None;
    }
    let payload = u32::from(channels) * u32::from(fpp) * 4;
    if payload > MAX_AUDIO_PAYLOAD {
        return None;
    }
    let frame = (FRAME_HEADER_BYTES + payload).max(MIN_FRAME_BYTES) + WIRE_EXTRA_BYTES;
    Some(frame * 8 * sample_rate / u32::from(fpp))
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RejectReason {
    TableFull,
    OverBudget,
    Invalid,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Assign {
    Port { port: Port, slot: u8 },
    Rejected(RejectReason),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SlotPin {
    pub dst_mac: [u8; 6],
    pub dst_stream_id: u16,
    pub fpp: u16,
    pub channel_count: u16,
    pub port: Port,
    pub slot: u8,
}

impl SlotPin {
    pub const EMPTY: Self = Self {
        dst_mac: [0; 6],
        dst_stream_id: 0,
        fpp: 0,
        channel_count: 0,
        port: Port::A,
        slot: 0xFF,
    };

    pub fn matches(&self, s: &TxStreamCfg) -> bool {
        self.slot < HW_TX_STREAMS as u8
            && self.dst_mac == s.dst_mac.0
            && self.dst_stream_id == s.dst_stream_id
            && self.fpp == s.fpp
            && self.channel_count == s.channel_count
    }
}

#[derive(Clone, Copy, Debug)]
pub struct SchedCtx {
    pub primary: Port,
    pub can_tx: [bool; 2],
    pub aes67_streams_on: [u8; 2],
    pub bridge_active: bool,
}

impl SchedCtx {
    pub const fn from_mode(mode: PortMode) -> Self {
        Self {
            primary: mode.primary(),
            can_tx: [mode.can_tx(Port::A), mode.can_tx(Port::B)],
            aes67_streams_on: [0, 0],
            bridge_active: false,
        }
    }

    pub fn port_capacity(&self, port: Port) -> u32 {
        let idx = port as usize;
        if !self.can_tx[idx] {
            return 0;
        }
        let ctrl = if port == self.primary { CTRL_RESERVE_BPS } else { 0 };
        let aes67 = u32::from(self.aes67_streams_on[idx]).saturating_mul(AES67_STREAM_BPS);
        let bridge = if self.bridge_active { BRIDGE_RESERVE_BPS } else { 0 };
        PORT_BUDGET_BPS.saturating_sub(ctrl.saturating_add(aes67).saturating_add(bridge))
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Plan {
    pub assign: [Assign; MAX_TX_STREAMS],
    pub count: usize,
    pub load_bps: [u32; 2],
    pub pins: [SlotPin; HW_TX_STREAMS],
}

impl Plan {
    pub const EMPTY: Self = Self {
        assign: [Assign::Rejected(RejectReason::Invalid); MAX_TX_STREAMS],
        count: 0,
        load_bps: [0, 0],
        pins: [SlotPin::EMPTY; HW_TX_STREAMS],
    };

    pub fn rejected(&self) -> usize {
        self.assign[..self.count]
            .iter()
            .filter(|a| matches!(a, Assign::Rejected(_)))
            .count()
    }

    pub fn parked(&self) -> usize {
        self.assign[..self.count]
            .iter()
            .filter(|a| matches!(a, Assign::Rejected(RejectReason::OverBudget)))
            .count()
    }
}

#[derive(Clone, Copy)]
struct Cand {
    idx: u8,
    ch: u8,
    bps: u32,
    pin_port: u8,
    pin_slot: u8,
}

impl Cand {
    const EMPTY: Self = Self { idx: 0, ch: 0, bps: 0, pin_port: 0xFF, pin_slot: 0xFF };
}

#[derive(Clone, Copy)]
struct Cur {
    rem: [u32; 2],
    k0: u32,
    k1: u32,
    pri_m: u32,
    used_m: u32,
    pb_m: u32,
    slots: u8,
}

struct SearchCtx<'a> {
    cands: &'a [Cand],
    pri: u8,
    cur: Cur,
    best_k: [u32; 4],
    best_used: u32,
    best_pb: u32,
    has_best: bool,
    nodes: u16,
}

fn dfs(ctx: &mut SearchCtx<'_>, pos: usize, prev_skipped: bool) {
    if ctx.cur.slots == 0 || pos >= ctx.cands.len() {
        let sc = [ctx.cur.k0, ctx.cur.k1, ctx.cur.rem[0].max(ctx.cur.rem[1]), ctx.cur.pri_m];
        let mut better = !ctx.has_best;
        if !better {
            for i in 0..4 {
                if sc[i] != ctx.best_k[i] {
                    better = sc[i] > ctx.best_k[i];
                    break;
                }
            }
        }
        if better {
            ctx.has_best = true;
            ctx.best_k = sc;
            ctx.best_used = ctx.cur.used_m;
            ctx.best_pb = ctx.cur.pb_m;
        }
        return;
    }
    if ctx.nodes >= 2_048 {
        return;
    }
    ctx.nodes += 1;
    let tail = &ctx.cands[pos..];
    if ctx.has_best {
        let sl = usize::from(ctx.cur.slots);
        let max_rem = ctx.cur.rem[0].max(ctx.cur.rem[1]);
        let mut min_bps = u32::MAX;
        let mut avail_clk = 0usize;
        for item in tail {
            if item.bps <= max_rem {
                if item.bps < min_bps {
                    min_bps = item.bps;
                }
                if item.ch == 0 {
                    avail_clk += 1;
                }
            }
        }
        let fit = if min_bps == u32::MAX {
            0
        } else {
            ((ctx.cur.rem[0] / min_bps) + (ctx.cur.rem[1] / min_bps)).min(sl as u32) as usize
        };
        let rem_clk = avail_clk.min(fit);
        let need_clk = (ctx.best_k[0] >> 28).saturating_sub(ctx.cur.k0 >> 28) as usize;
        let aud_cap = fit.saturating_sub(need_clk);
        let (mut add_live, mut add_new, mut lt, mut nt) = (0u32, 0u32, 0usize, 0usize);
        for item in tail {
            if item.ch == 0 || item.bps > max_rem {
                continue;
            }
            if item.pin_port < 2 {
                if lt < aud_cap {
                    add_live += u32::from(item.ch);
                    lt += 1;
                }
            } else if nt < aud_cap {
                add_new += u32::from(item.ch);
                nt += 1;
            }
        }
        let take = (lt + nt).min(aud_cap) as u32;
        let ub_k0 = ctx.cur.k0
            + ((rem_clk as u32) << 28)
            + (add_live << 16)
            + ((add_live + add_new) << 4)
            + take;
        if ub_k0 < ctx.best_k[0] {
            return;
        }
    }

    let c = tail[0];
    let dominated = prev_skipped
        && pos > 0
        && c.pin_port >= 2
        && ctx.cands[pos - 1].pin_port >= 2
        && c.ch == ctx.cands[pos - 1].ch
        && c.bps == ctx.cands[pos - 1].bps;
    if !dominated {
        let bit = 1u32 << pos;
        let pbit = 1u32 << (31 - c.idx);
        let dk0 = if c.ch == 0 {
            1u32 << 28
        } else {
            let ch = u32::from(c.ch);
            ((if c.pin_port < 2 { ch } else { 0 }) << 16) | (ch << 4) | 1
        };
        let p0 = if c.pin_port < 2 { c.pin_port } else { ctx.pri };
        let saved = ctx.cur;
        for act in 0..2u8 {
            let port = p0 ^ act;
            let pu = port as usize;
            if c.bps <= saved.rem[pu] {
                let same = u32::from(c.pin_port == port);
                let dk1 = (same << 8)
                    + if c.ch == 0 { (same << 4) + u32::from(port == ctx.pri) } else { 0 };
                ctx.cur.rem[pu] -= c.bps;
                ctx.cur.slots -= 1;
                ctx.cur.k0 += dk0;
                ctx.cur.k1 += dk1;
                ctx.cur.used_m |= bit;
                ctx.cur.pb_m |= if port == 1 { bit } else { 0 };
                ctx.cur.pri_m |= if port == ctx.pri { pbit } else { 0 };
                dfs(ctx, pos + 1, false);
                ctx.cur = saved;
            }
        }
    }
    dfs(ctx, pos + 1, true);
}

#[inline(never)]
fn solve_cands(cands: &mut [Cand], capacity: [u32; 2], pri: u8, out: &mut Plan) {
    // Stable insertion sort into 3 segments:
    //   clock-only (pinned first), pinned live audio by ch desc, new audio by ch desc (tie: bps asc).
    let rank = |c: Cand| -> u16 {
        let grp = if c.ch == 0 { 0u16 } else { 2 } + u16::from(c.pin_port >= 2);
        (grp << 8) | u16::from(if c.ch == 0 { 0 } else { 255 - c.ch })
    };
    for i in 1..cands.len() {
        let key = cands[i];
        let kr = rank(key);
        let mut j = i;
        while j > 0 {
            let a = cands[j - 1];
            let ar = rank(a);
            if ar < kr || (ar == kr && a.bps <= key.bps) {
                break;
            }
            cands[j] = a;
            j -= 1;
        }
        cands[j] = key;
    }

    let mut ctx = SearchCtx {
        cands,
        pri,
        cur: Cur {
            rem: capacity,
            k0: 0,
            k1: 0,
            pri_m: 0,
            used_m: 0,
            pb_m: 0,
            slots: HW_TX_STREAMS as u8,
        },
        best_k: [0; 4],
        best_used: 0,
        best_pb: 0,
        has_best: false,
        nodes: 0,
    };
    dfs(&mut ctx, 0, false);

    let best_used = ctx.best_used;
    let best_pb = ctx.best_pb;
    let full = best_used.count_ones() >= HW_TX_STREAMS as u32;

    // Keep exact prev_pins.slot for pinned & migrated streams first (preserves FPGA slot_keep
    // for unchanged streams and guarantees clean old-port drain on migration).
    let mut slot_mask = 0u8;
    for pass in 0..2 {
        for (k, c) in cands.iter().enumerate() {
            let bit = 1u32 << k;
            let Some(dst) = out.assign.get_mut(usize::from(c.idx)) else { continue };
            if (best_used & bit) == 0 {
                if pass == 0 && full {
                    *dst = Assign::Rejected(RejectReason::TableFull);
                }
                continue;
            }
            if matches!(*dst, Assign::Port { .. }) {
                continue;
            }
            let sl = if pass == 0 {
                if c.pin_slot < HW_TX_STREAMS as u8 && (slot_mask & (1u8 << c.pin_slot)) == 0 {
                    c.pin_slot
                } else {
                    continue;
                }
            } else {
                let s = slot_mask.trailing_ones() as u8;
                if s >= HW_TX_STREAMS as u8 {
                    continue;
                }
                s
            };
            slot_mask |= 1u8 << sl;
            let p = usize::from((best_pb & bit) != 0);
            out.load_bps[p] += c.bps;
            *dst = Assign::Port { port: if p == 0 { Port::A } else { Port::B }, slot: sl };
        }
    }
}

/// Optimal two-port / 8-slot bin packer with minimal-migration pin preservation.
pub fn plan_with_ctx(
    streams: &[TxStreamCfg],
    sample_rate: u32,
    ctx: SchedCtx,
    prev_pins: Option<&[SlotPin; HW_TX_STREAMS]>,
) -> Plan {
    plan_iter(streams.iter(), sample_rate, ctx, prev_pins)
}

// Single-pass extraction + Branch-and-Bound over up to MAX_TX_STREAMS candidates
// targeting HW_TX_STREAMS (8) hardware slots and 2 Ethernet ports.
#[inline(never)]
pub(crate) fn plan_iter<T: core::borrow::Borrow<TxStreamCfg>>(
    streams: impl ExactSizeIterator<Item = T> + Clone,
    sample_rate: u32,
    ctx: SchedCtx,
    prev_pins: Option<&[SlotPin; HW_TX_STREAMS]>,
) -> Plan {
    let n = streams.len().min(MAX_TX_STREAMS);
    let capacity = [ctx.port_capacity(Port::A), ctx.port_capacity(Port::B)];
    let max_cap = capacity[0].max(capacity[1]);
    let mut out = Plan::EMPTY;
    out.count = n;

    let mut cands = [Cand::EMPTY; MAX_TX_STREAMS];
    let mut m = 0usize;
    let mut pin_claimed = [false; HW_TX_STREAMS];

    for pass in 0..2u8 {
        if pass == 1 {
            if m == 0 {
                return out;
            }
            solve_cands(&mut cands[..m], capacity, ctx.primary as u8, &mut out);
        }
        for (i, entry) in streams.clone().take(n).enumerate() {
            let s = entry.borrow();
            if pass == 0 {
                if !validate_tx_stream(s) {
                    out.assign[i] = Assign::Rejected(RejectReason::Invalid);
                    continue;
                }
                let Some(bps) = stream_bps(s.channel_count, s.fpp, sample_rate) else {
                    out.assign[i] = Assign::Rejected(RejectReason::Invalid);
                    continue;
                };
                out.assign[i] = Assign::Rejected(RejectReason::OverBudget);
                if bps > max_cap {
                    continue;
                }
                let mut pin_port = 0xFFu8;
                let mut pin_slot = 0xFFu8;
                if let Some(prev) = prev_pins {
                    for (pi, p) in prev.iter().enumerate() {
                        if !pin_claimed[pi] && p.matches(s) {
                            pin_claimed[pi] = true;
                            pin_port = p.port as u8;
                            pin_slot = p.slot;
                            break;
                        }
                    }
                }
                cands[m] = Cand { idx: i as u8, ch: s.channel_count as u8, bps, pin_port, pin_slot };
                m += 1;
            } else if let Assign::Port { port, slot } = out.assign[i] {
                out.pins[usize::from(slot)] = SlotPin {
                    dst_mac: s.dst_mac.0,
                    dst_stream_id: s.dst_stream_id,
                    fpp: s.fpp,
                    channel_count: s.channel_count,
                    port,
                    slot,
                };
            }
        }
    }
    out
}

/// Stateless optimal two-port / 8-slot bin packer.
pub fn plan(streams: &[TxStreamCfg], sample_rate: u32, mode: PortMode) -> Plan {
    plan_with_ctx(streams, sample_rate, SchedCtx::from_mode(mode), None)
}
