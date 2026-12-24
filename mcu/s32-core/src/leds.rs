//! Front-panel bicolor status LED controller (`PC9..PC6`).
//!
//! Hardware pin mapping (confirmed on S32 hardware):
//! - Port A: bit 0 (`PC9`) = green, bit 1 (`PC8`) = red
//! - Port B: bit 2 (`PC7`) = green, bit 3 (`PC6`) = red
//!
//! Color semantics:
//! - Off: Ethernet link down (non-AES50 port)
//! - Green (solid): AES50 active and locked (`!trial && a50_fresh_ok`)
//! - Red (solid): any fault (AES50 trial/unlocked, SmartPort breaker/failure, global PLL fault)
//! - Yellow (green + red): Ethernet port up; blinks at activity rhythm on active ports,
//!   solid without blinking on manual standby / unused policy-single ports
//! - Identify: 2-LED red -> yellow -> green offset chase (120 ms per step)

use crate::fpga::{LinkStatus, Port};
use crate::smart_port::{EffectivePortRole, StandbyReason};

pub const LED_OFF: u8 = 0b00;
pub const LED_GREEN: u8 = 0b01;
pub const LED_RED: u8 = 0b10;
pub const LED_YELLOW: u8 = 0b11;

pub const LED_FAULT_BOTH: u32 = pack_led_mask(LED_RED, LED_RED);

const BLINK_HALF_MS: u32 = 50;
const ACT_HOLD_MS: u32 = 120;
const IDENTIFY_STEP_MS: u32 = 120;

const IDENTIFY_CHASE: [u32; 3] = [
    pack_led_mask(LED_RED, LED_GREEN),
    pack_led_mask(LED_YELLOW, LED_RED),
    pack_led_mask(LED_GREEN, LED_YELLOW),
];

pub const fn pack_led_mask(a: u8, b: u8) -> u32 {
    ((a & 0b11) as u32) | (((b & 0b11) as u32) << 2)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LedInput {
    pub role: EffectivePortRole,
    pub links: LinkStatus,
    pub a50_fresh_ok: bool,
    pub global_fault: bool,
    pub identify: bool,
    pub act_a: u16,
    pub act_b: u16,
}

#[derive(Clone, Copy, Debug)]
pub struct StatusLeds {
    act_init: bool,
    last_act_a: u16,
    last_act_b: u16,
    act_until_a: Option<u32>,
    act_until_b: Option<u32>,
    last_blink_ms: u32,
    blink_off: bool,
    identify_active: bool,
    identify_since_ms: u32,
}

impl StatusLeds {
    pub const fn new() -> Self {
        Self {
            act_init: false,
            last_act_a: 0,
            last_act_b: 0,
            act_until_a: None,
            act_until_b: None,
            last_blink_ms: 0,
            blink_off: false,
            identify_active: false,
            identify_since_ms: 0,
        }
    }

    pub fn update(&mut self, now_ms: u32, input: LedInput) -> u32 {
        if !self.act_init {
            self.act_init = true;
            self.last_act_a = input.act_a;
            self.last_act_b = input.act_b;
            self.last_blink_ms = now_ms;
        } else {
            if input.act_a != self.last_act_a {
                self.last_act_a = input.act_a;
                self.act_until_a = Some(now_ms.wrapping_add(ACT_HOLD_MS));
            }
            if input.act_b != self.last_act_b {
                self.last_act_b = input.act_b;
                self.act_until_b = Some(now_ms.wrapping_add(ACT_HOLD_MS));
            }
            if now_ms.wrapping_sub(self.last_blink_ms) >= BLINK_HALF_MS {
                self.last_blink_ms = now_ms;
                self.blink_off = !self.blink_off;
            }
        }

        if let Some(until) = self.act_until_a {
            if until.wrapping_sub(now_ms) >= 0x8000_0000 {
                self.act_until_a = None;
            }
        }
        if let Some(until) = self.act_until_b {
            if until.wrapping_sub(now_ms) >= 0x8000_0000 {
                self.act_until_b = None;
            }
        }

        if input.identify {
            if !self.identify_active {
                self.identify_active = true;
                self.identify_since_ms = now_ms;
            }
            let step = (now_ms.wrapping_sub(self.identify_since_ms) / IDENTIFY_STEP_MS) as usize;
            return IDENTIFY_CHASE[step % IDENTIFY_CHASE.len()];
        }
        self.identify_active = false;

        if input.global_fault {
            return LED_FAULT_BOTH;
        }

        let a = port_color(
            Port::A,
            input.links.a_up,
            input.role,
            input.a50_fresh_ok,
            self.act_until_a.is_some(),
            self.blink_off,
        );
        let b = port_color(
            Port::B,
            input.links.b_up,
            input.role,
            input.a50_fresh_ok,
            self.act_until_b.is_some(),
            self.blink_off,
        );
        pack_led_mask(a, b)
    }
}

impl Default for StatusLeds {
    fn default() -> Self {
        Self::new()
    }
}

fn port_color(
    port: Port,
    link_up: bool,
    role: EffectivePortRole,
    a50_fresh_ok: bool,
    active_traffic: bool,
    blink_off: bool,
) -> u8 {
    if let EffectivePortRole::Aes50 { aes50_port, trial, .. } = role {
        if port == aes50_port {
            return if !trial && a50_fresh_ok { LED_GREEN } else { LED_RED };
        }
    }

    if !link_up {
        return LED_OFF;
    }

    match role {
        EffectivePortRole::ActiveStandby { active, reason } if port != active => {
            if reason == StandbyReason::Policy {
                LED_YELLOW
            } else {
                LED_RED
            }
        }
        EffectivePortRole::Single(active) if port != active => LED_YELLOW,
        _ => {
            if active_traffic && blink_off {
                LED_OFF
            } else {
                LED_YELLOW
            }
        }
    }
}
