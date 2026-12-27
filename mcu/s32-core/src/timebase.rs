//! Audio-domain time base.
//!
//! `NodeCore` keeps its clock in microseconds. On the S32 those microseconds are
//! derived from the FPGA `PLL_OUT` tick counter (`49.152 MHz` for 48/96 kHz,
//! `45.1584 MHz` for 44.1/88.2 kHz), never from the 12 MHz MCU crystal, so
//! `sample_time`, audio streams and `sync.beacon` share one source.

/// `PLL_OUT` frequency at 48/96 kHz (`1024 * 48k = 512 * 96k`).
pub const PLL_OUT_HZ: u32 = 49_152_000;
/// `PLL_OUT` frequency at 44.1/88.2 kHz (`1024 * 44.1k = 512 * 88.2k`).
pub const PLL_OUT_HZ_44K1: u32 = 45_158_400;
/// `PLL_OUT` ticks per audio sample at 48 kHz.
pub const TICKS_PER_SAMPLE: u32 = 1024;
/// Ticks per 100 ms audio-domain period at 48/96 kHz.
pub const TICKS_PER_100MS: u64 = 4_915_200;
/// Ticks per 100 ms audio-domain period at 44.1/88.2 kHz.
pub const TICKS_PER_100MS_44K1: u64 = 4_515_840;

/// 48/96 kHz: `us = ticks * 125 / 6144` (`49.152 MHz = 6144 / 125` ticks/us).
const US_NUM_48K: u32 = 125;
const US_DEN_48K: u32 = 6144;
const HI_Q_48K: u64 = 87_381_333; // floor(2^32 * 125 / 6144)
const HI_R_48K: u32 = 2048;       // (2^32 * 125) % 6144

/// 44.1/88.2 kHz: `us = ticks * 625 / 28224` (`45.1584 MHz = 28224 / 625` ticks/us).
const US_NUM_44K1: u32 = 625;
const US_DEN_44K1: u32 = 28_224;
const HI_Q_44K1: u64 = 95_108_934; // floor(2^32 * 625 / 28224)
const HI_R_44K1: u32 = 6_784;      // (2^32 * 625) % 28224

/// Exact incremental `PLL_OUT` tick to microsecond converter using only 32-bit division.
#[derive(Clone, Copy, Debug)]
pub struct TickClock {
    base_tick: u64,
    base_us: u64,
    rem: u32,
    is_44k1: bool,
}

impl TickClock {
    pub const fn new() -> Self {
        Self {
            base_tick: 0,
            base_us: 0,
            rem: 0,
            is_44k1: false,
        }
    }

    const fn ratio(&self) -> (u32, u32, u64, u32, u64, u64) {
        if self.is_44k1 {
            let max_step = ((u32::MAX - US_DEN_44K1) / US_NUM_44K1) as u64;
            (US_NUM_44K1, US_DEN_44K1, HI_Q_44K1, HI_R_44K1, max_step, 1451)
        } else {
            let max_step = ((u32::MAX - US_DEN_48K) / US_NUM_48K) as u64;
            (US_NUM_48K, US_DEN_48K, HI_Q_48K, HI_R_48K, max_step, 1333)
        }
    }

    /// Switch `PLL_OUT` clock family (`45.1584 MHz` vs `49.152 MHz`) while keeping
    /// `base_us` monotonic from the current anchor tick.
    pub fn set_44k1(&mut self, is_44k1: bool) {
        if self.is_44k1 == is_44k1 {
            return;
        }
        let old_den = if self.is_44k1 { US_DEN_44K1 } else { US_DEN_48K };
        let new_den = if is_44k1 { US_DEN_44K1 } else { US_DEN_48K };
        self.rem = ((u64::from(self.rem) * u64::from(new_den)) / u64::from(old_den)) as u32;
        self.is_44k1 = is_44k1;
    }

    pub const fn is_44k1(&self) -> bool {
        self.is_44k1
    }

    /// Re-anchor so that `tick` maps to exact microseconds at the current clock family.
    pub fn reset(&mut self, tick: u64) {
        self.base_tick = 0;
        self.base_us = 0;
        self.rem = 0;
        self.advance(tick);
    }

    /// Advance to `tick` (monotonic) and return the current microsecond value.
    pub fn advance(&mut self, tick: u64) -> u64 {
        let delta = tick.wrapping_sub(self.base_tick);
        if delta > (1u64 << 63) {
            // Counter went backwards (FPGA reload): keep time monotonic.
            self.base_tick = tick;
            return self.base_us;
        }
        let (num, den, hi_q, hi_r, max_step, _) = self.ratio();
        // Fold 2^32-tick blocks in O(1) using strictly 32-bit division.
        let hi = (delta >> 32) as u32;
        if hi > 0 {
            let q_hi = hi / den;
            let r_hi = hi % den;
            let rem_sum = self.rem + r_hi * hi_r;
            self.base_us += u64::from(hi) * hi_q
                + u64::from(q_hi) * u64::from(hi_r)
                + u64::from(rem_sum / den);
            self.rem = rem_sum % den;
        }
        let mut lo = delta as u32;
        while lo > 0 {
            let step = lo.min(max_step as u32);
            let x = self.rem + step * num;
            self.base_us += u64::from(x / den);
            self.rem = x % den;
            lo -= step;
        }
        self.base_tick = tick;
        self.base_us
    }

    /// Microsecond value of an earlier or later `tick` without moving the anchor.
    ///
    /// Used for RX frame timestamps latched by the FPGA, which are slightly in the past.
    pub fn us_at(&self, tick: u64) -> u64 {
        let (num, den, _, _, max_step, approx_q16) = self.ratio();
        if tick >= self.base_tick {
            let delta = tick - self.base_tick;
            if delta > max_step {
                let mut c = *self;
                return c.advance(tick);
            }
            let x = self.rem + (delta as u32) * num;
            self.base_us + u64::from(x / den)
        } else {
            let back = self.base_tick - tick;
            if back > max_step / 2 {
                // Older than ~75..350 ms: never expected; approximate without 64-bit division.
                return self.base_us.saturating_sub((back * approx_q16) >> 16);
            }
            // floor((rem - back * num) / den); fits i32 because back <= max_step / 2.
            let y = self.rem as i32 - (back as i32) * (num as i32);
            let d = den as i32;
            let q = if y >= 0 { y / d } else { -((-y + d - 1) / d) };
            if q < 0 {
                self.base_us.saturating_sub(q.unsigned_abs() as u64)
            } else {
                self.base_us + q as u64
            }
        }
    }
}

impl Default for TickClock {
    fn default() -> Self {
        Self::new()
    }
}
