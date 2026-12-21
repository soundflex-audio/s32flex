//! MusicGroup AES50 Aux UART protocol (`0x05` 16 B heartbeat, `0x10` 408 B status, `0x01` preamp RX).
//!
//! TX uses hardware `aux_tx_commit` gating so each message transmits as a single unbroken
//! Aux frame. RX streams bytes through a bounded reassembler that validates target device
//! char, length, checksum, and all 32 steps `< 20` before returning an atomic commit,
//! discarding partial frames on `aux_rx_gap_sticky`, `aux_rx_ovf`, or primary switch.

use crate::config::PrimaryProto;
use crate::fpga::FpgaPort;
use crate::gain::ANALOG_STEPS;
use crate::regs::*;

pub const AUX_SOF: u8 = 0xFE;
pub const AUX_CMD_PREAMP: u8 = 0x01;
pub const AUX_CMD_HEARTBEAT: u8 = 0x05;
pub const AUX_CMD_STATUS: u8 = 0x10;

pub const AUX_HEARTBEAT_LEN: usize = 16;
pub const AUX_STATUS_LEN: usize = 408;
pub const AUX_PREAMP_PAYLOAD_LEN: usize = 32;
pub const AUX_TX_PERIOD_MS: u32 = 1_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AuxPreampCommit {
    pub steps: [u8; 32],
    pub phantom_mask: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RxState {
    WaitSof,
    ReadCmd,
    ReadDev,
    ReadLenLo,
    ReadLenHi,
    ReadPayload,
    ReadChecksum,
}

pub struct Aes50Aux {
    device_char: u8,
    last_tx_ms: u32,
    tx_phase: u8, // 0 -> send 0x05, 1 -> send 0x10
    rx_state: RxState,
    rx_cmd: u8,
    rx_dev: u8,
    rx_len: u16,
    rx_pos: u16,
    rx_sum: u8,
    rx_buf: [u8; AUX_PREAMP_PAYLOAD_LEN],
    pub rx_commits: u32,
    pub rx_rejected: u32,
    pub tx_messages: u32,
}

impl Aes50Aux {
    pub const fn new() -> Self {
        Self {
            device_char: b'W',
            last_tx_ms: 0,
            tx_phase: 0,
            rx_state: RxState::WaitSof,
            rx_cmd: 0,
            rx_dev: 0,
            rx_len: 0,
            rx_pos: 0,
            rx_sum: 0,
            rx_buf: [0; AUX_PREAMP_PAYLOAD_LEN],
            rx_commits: 0,
            rx_rejected: 0,
            tx_messages: 0,
        }
    }

    pub fn set_device_char(&mut self, ch: u8) {
        if (b'W'..=b'Z').contains(&ch) {
            self.device_char = ch;
        }
    }

    pub const fn device_char(&self) -> u8 {
        self.device_char
    }

    /// Discard any partial RX frame (called on primary switch, gap, or overflow).
    pub fn reset_rx(&mut self) {
        self.rx_state = RxState::WaitSof;
        self.rx_pos = 0;
        self.rx_sum = 0;
    }

    /// Build the 16-byte `0x05` heartbeat message.
    /// Carries `"222200"` iff `Primary == AES50`, otherwise `"000000"`.
    pub fn encode_heartbeat(&self, primary: PrimaryProto) -> [u8; AUX_HEARTBEAT_LEN] {
        let mut msg = [0u8; AUX_HEARTBEAT_LEN];
        msg[0] = AUX_SOF;
        msg[1] = AUX_CMD_HEARTBEAT;
        msg[2] = self.device_char;
        msg[3] = 10; // payload length LE low
        msg[4] = 0;  // payload length LE high
        let cap: &[u8; 6] = if primary == PrimaryProto::Aes50 {
            b"222200"
        } else {
            b"000000"
        };
        msg[5..11].copy_from_slice(cap);
        msg[11..15].copy_from_slice(b"S32\0");
        msg[15] = aux_checksum(&msg[1..15]);
        msg
    }

    /// Build the 408-byte `0x10` status message with strict `0..407` bounds.
    pub fn encode_status(
        &self,
        primary: PrimaryProto,
        steps: &[u8; 32],
        phantom_applied: u32,
        out: &mut [u8; AUX_STATUS_LEN],
    ) {
        out.fill(0);
        out[0] = AUX_SOF;
        out[1] = AUX_CMD_STATUS;
        out[2] = self.device_char;
        let plen: u16 = (AUX_STATUS_LEN - 6) as u16; // 402 bytes at indices 5..407
        out[3..5].copy_from_slice(&plen.to_le_bytes());
        out[5..11].copy_from_slice(if primary == PrimaryProto::Aes50 {
            b"222200"
        } else {
            b"000000"
        });
        out[11..19].copy_from_slice(b"S32-v1.0");
        for (ch, &st) in steps.iter().enumerate() {
            let ph = if (phantom_applied & (1u32 << ch)) != 0 { 0x80 } else { 0 };
            out[20 + ch] = (st.min(ANALOG_STEPS - 1)) | ph;
        }
        out[AUX_STATUS_LEN - 1] = aux_checksum(&out[1..AUX_STATUS_LEN - 1]);
    }

    /// Build a `0x01` preamp command frame (for testing or peer emulation).
    pub fn encode_preamp_cmd(
        target_dev: u8,
        steps: &[u8; 32],
        phantom_mask: u32,
    ) -> [u8; 38] {
        let mut msg = [0u8; 38];
        msg[0] = AUX_SOF;
        msg[1] = AUX_CMD_PREAMP;
        msg[2] = target_dev;
        msg[3..5].copy_from_slice(&(AUX_PREAMP_PAYLOAD_LEN as u16).to_le_bytes());
        for ch in 0..32 {
            let ph = if (phantom_mask & (1u32 << ch)) != 0 { 0x80 } else { 0 };
            msg[5 + ch] = steps[ch] | ph;
        }
        msg[37] = aux_checksum(&msg[1..37]);
        msg
    }

    /// Poll 1 Hz TX (`0x05` + `0x10`) and streaming RX from FPGA Aux UART registers.
    /// `allow_commit` must be true ONLY when `Primary == AES50 && !trial_attach`.
    pub fn poll<F: FpgaPort>(
        &mut self,
        now_ms: u32,
        primary: PrimaryProto,
        allow_commit: bool,
        steps: &[u8; 32],
        phantom_applied: u32,
        fpga: &mut F,
        scratch: &mut [u8],
    ) -> Option<AuxPreampCommit> {
        let stat = fpga.read_smart_stat();
        let bcast = fpga.read_smart_bcast();
        if (bcast & BCAST_AES50_ACTIVE) == 0 {
            self.reset_rx();
            return None;
        }

        // 1. Check overflow or gap sticky flags first and discard partial RX frame cleanly.
        let peek0 = fpga.aes50_aux_rx_peek();
        if (stat & SMART_AUX_RX_OVF) != 0 || (peek0 & AUX_RX_GAP_STICKY) != 0 {
            self.reset_rx();
            fpga.write_smart_clr(SMART_CLR_AUX_OVF);
        }

        // 2. Drain bounded bytes from hardware Aux RX FIFO.
        let mut committed = None;
        for _ in 0..48 {
            let v = fpga.aes50_aux_rx_peek();
            if (v & AUX_RX_GAP_STICKY) != 0 {
                self.reset_rx();
                fpga.write_smart_clr(SMART_CLR_AUX_OVF);
                break;
            }
            if (v & AUX_RX_VALID) == 0 {
                break;
            }
            let byte = (v & 0xFF) as u8;
            fpga.aes50_aux_rx_pop();
            if let Some(c) = self.feed_rx_byte(byte, allow_commit) {
                committed = Some(c);
            }
        }

        // 3. 1 Hz TX (0x05 16 B then 0x10 408 B) using aux_tx_commit on final byte.
        let tx_busy = (stat & SMART_AUX_TX_BUSY) != 0;
        if !tx_busy && (bcast & BCAST_A50_FRESH_OK) != 0 {
            if self.tx_phase == 0 && now_ms.wrapping_sub(self.last_tx_ms) >= AUX_TX_PERIOD_MS {
                let hb = self.encode_heartbeat(primary);
                write_aux_msg(fpga, &hb);
                self.tx_messages = self.tx_messages.wrapping_add(1);
                self.last_tx_ms = now_ms;
                self.tx_phase = 1;
            } else if self.tx_phase == 1 && scratch.len() >= AUX_STATUS_LEN {
                let buf: &mut [u8; AUX_STATUS_LEN] = (&mut scratch[..AUX_STATUS_LEN]).try_into().unwrap();
                self.encode_status(primary, steps, phantom_applied, buf);
                write_aux_msg(fpga, buf);
                self.tx_messages = self.tx_messages.wrapping_add(1);
                self.tx_phase = 0;
            }
        }

        committed
    }

    /// Feed one RX byte into the streaming reassembler.
    pub fn feed_rx_byte(&mut self, b: u8, allow_commit: bool) -> Option<AuxPreampCommit> {
        match self.rx_state {
            RxState::WaitSof => {
                if b == AUX_SOF {
                    self.rx_state = RxState::ReadCmd;
                    self.rx_sum = 0;
                    self.rx_pos = 0;
                }
            }
            RxState::ReadCmd => {
                self.rx_cmd = b;
                self.rx_sum = self.rx_sum.wrapping_add(b);
                self.rx_state = RxState::ReadDev;
            }
            RxState::ReadDev => {
                self.rx_dev = b;
                self.rx_sum = self.rx_sum.wrapping_add(b);
                self.rx_state = RxState::ReadLenLo;
            }
            RxState::ReadLenLo => {
                self.rx_len = u16::from(b);
                self.rx_sum = self.rx_sum.wrapping_add(b);
                self.rx_state = RxState::ReadLenHi;
            }
            RxState::ReadLenHi => {
                self.rx_len |= u16::from(b) << 8;
                self.rx_sum = self.rx_sum.wrapping_add(b);
                if self.rx_len > 512 {
                    self.rx_rejected = self.rx_rejected.wrapping_add(1);
                    self.reset_rx();
                } else if self.rx_len == 0 {
                    self.rx_state = RxState::ReadChecksum;
                } else {
                    self.rx_pos = 0;
                    self.rx_state = RxState::ReadPayload;
                }
            }
            RxState::ReadPayload => {
                self.rx_sum = self.rx_sum.wrapping_add(b);
                if self.rx_cmd == AUX_CMD_PREAMP && usize::from(self.rx_pos) < AUX_PREAMP_PAYLOAD_LEN {
                    self.rx_buf[usize::from(self.rx_pos)] = b;
                }
                self.rx_pos += 1;
                if self.rx_pos >= self.rx_len {
                    self.rx_state = RxState::ReadChecksum;
                }
            }
            RxState::ReadChecksum => {
                let csum_ok = b == self.rx_sum;
                let cmd = self.rx_cmd;
                let dev = self.rx_dev;
                let len = self.rx_len;
                let buf = self.rx_buf;
                self.reset_rx();
                if !csum_ok {
                    self.rx_rejected = self.rx_rejected.wrapping_add(1);
                    return None;
                }
                if cmd == AUX_CMD_PREAMP && dev == self.device_char {
                    if usize::from(len) != AUX_PREAMP_PAYLOAD_LEN {
                        self.rx_rejected = self.rx_rejected.wrapping_add(1);
                        return None;
                    }
                    // Validate all 32 steps < 20 BEFORE committing a single channel.
                    let mut steps = [0u8; 32];
                    let mut phantom_mask = 0u32;
                    for (ch, &raw) in buf.iter().enumerate() {
                        let step = raw & 0x7F;
                        if step >= ANALOG_STEPS {
                            self.rx_rejected = self.rx_rejected.wrapping_add(1);
                            return None;
                        }
                        steps[ch] = step;
                        if (raw & 0x80) != 0 {
                            phantom_mask |= 1u32 << ch;
                        }
                    }
                    if !allow_commit {
                        return None;
                    }
                    self.rx_commits = self.rx_commits.wrapping_add(1);
                    return Some(AuxPreampCommit { steps, phantom_mask });
                }
            }
        }
        None
    }
}

impl Default for Aes50Aux {
    fn default() -> Self {
        Self::new()
    }
}

pub fn aux_checksum(data: &[u8]) -> u8 {
    let mut sum = 0u8;
    for &b in data {
        sum = sum.wrapping_add(b);
    }
    sum
}

fn write_aux_msg<F: FpgaPort>(fpga: &mut F, msg: &[u8]) {
    if msg.is_empty() {
        return;
    }
    let last = msg.len() - 1;
    for (i, &b) in msg.iter().enumerate() {
        fpga.aes50_aux_tx_write(b, i == last);
    }
}
