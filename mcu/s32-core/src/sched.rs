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

fn next_free_slot(slot_used: &[bool; HW_TX_STREAMS]) -> Option<u8> {
    for (idx, &u) in slot_used.iter().enumerate() {
        if !u {
            return Some(idx as u8);
        }
    }
    None
}

/// Slot-stable two-pass greedy bin packer (preserves live slots across repacks).
pub fn plan_with_ctx(
    streams: &[TxStreamCfg],
    sample_rate: u32,
    ctx: SchedCtx,
    prev_pins: Option<&[SlotPin; HW_TX_STREAMS]>,
) -> Plan {
    plan_iter(streams.iter(), sample_rate, ctx, prev_pins)
}

// The compact node yields entries on demand. Rewind without a stack copy of the table.
pub(crate) fn plan_iter<T: core::borrow::Borrow<TxStreamCfg>>(
    streams: impl ExactSizeIterator<Item = T> + Clone,
    sample_rate: u32,
    ctx: SchedCtx,
    prev_pins: Option<&[SlotPin; HW_TX_STREAMS]>,
) -> Plan {
    let n = streams.len().min(MAX_TX_STREAMS);

    let capacity = [ctx.port_capacity(Port::A), ctx.port_capacity(Port::B)];
    let mut out = Plan::EMPTY;
    out.count = n;
    let mut slot_used = [false; HW_TX_STREAMS];
    let mut placed = [false; MAX_TX_STREAMS];

    // Pass 0: keep previously admitted streams pinned to their exact FPGA slot index
    // if their assigned port is still TX-enabled and within the updated budget.
    if let Some(prev) = prev_pins {
        for pass_clock_only in [true, false] {
            for (i, entry) in streams.clone().take(n).enumerate() {
                let s = entry.borrow();
                if placed[i] || (s.channel_count == 0) != pass_clock_only {
                    continue;
                }
                if !validate_tx_stream(s) {
                    out.assign[i] = Assign::Rejected(RejectReason::Invalid);
                    placed[i] = true;
                    continue;
                }
                let Some(bps) = stream_bps(s.channel_count, s.fpp, sample_rate) else {
                    out.assign[i] = Assign::Rejected(RejectReason::Invalid);
                    placed[i] = true;
                    continue;
                };
                if let Some(pin) = prev.iter().find(|p| p.matches(s)) {
                    let p_idx = pin.port as usize;
                    let slot_idx = usize::from(pin.slot);
                    if slot_idx < HW_TX_STREAMS
                        && !slot_used[slot_idx]
                        && ctx.can_tx[p_idx]
                        && out.load_bps[p_idx].saturating_add(bps) <= capacity[p_idx]
                    {
                        slot_used[slot_idx] = true;
                        placed[i] = true;
                        out.load_bps[p_idx] += bps;
                        out.assign[i] = Assign::Port { port: pin.port, slot: pin.slot };
                        out.pins[slot_idx] = *pin;
                    }
                }
            }
        }
    }

    // Pass 1: pack remaining streams (clock-only first, then configuration order).
    for pass_clock_only in [true, false] {
        for (i, entry) in streams.clone().take(n).enumerate() {
            let s = entry.borrow();
            if placed[i] || (s.channel_count == 0) != pass_clock_only {
                continue;
            }
            if !validate_tx_stream(s) {
                out.assign[i] = Assign::Rejected(RejectReason::Invalid);
                placed[i] = true;
                continue;
            }
            let Some(bps) = stream_bps(s.channel_count, s.fpp, sample_rate) else {
                out.assign[i] = Assign::Rejected(RejectReason::Invalid);
                placed[i] = true;
                continue;
            };
            let Some(slot) = next_free_slot(&slot_used) else {
                out.assign[i] = Assign::Rejected(RejectReason::TableFull);
                placed[i] = true;
                continue;
            };
            let mut chosen = None;
            for port in [ctx.primary, ctx.primary.other()] {
                let p_idx = port as usize;
                if ctx.can_tx[p_idx] && out.load_bps[p_idx].saturating_add(bps) <= capacity[p_idx] {
                    chosen = Some(port);
                    break;
                }
            }
            match chosen {
                Some(port) => {
                    let p_idx = port as usize;
                    let s_idx = usize::from(slot);
                    slot_used[s_idx] = true;
                    placed[i] = true;
                    out.load_bps[p_idx] += bps;
                    out.assign[i] = Assign::Port { port, slot };
                    out.pins[s_idx] = SlotPin {
                        dst_mac: s.dst_mac.0,
                        dst_stream_id: s.dst_stream_id,
                        fpp: s.fpp,
                        channel_count: s.channel_count,
                        port,
                        slot,
                    };
                }
                None => {
                    out.assign[i] = Assign::Rejected(RejectReason::OverBudget);
                    placed[i] = true;
                }
            }
        }
    }
    out
}

/// Stateless two-pass greedy bin packer (clock-only streams first, then config order).
pub fn plan(streams: &[TxStreamCfg], sample_rate: u32, mode: PortMode) -> Plan {
    plan_with_ctx(streams, sample_rate, SchedCtx::from_mode(mode), None)
}
