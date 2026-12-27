//! Closed-loop `PLL_OUT` phase servo and `Internal` / `SoE` hand-over state machine.
//! Uses `beacon.sample_time` against 64-bit SFD ticks (immune to software master jitter/loss).

use crate::regs::{NCO_STEP_44K1, NCO_STEP_NOMINAL};

pub const STEPS_PER_PPM_Q16: i64 = NCO_STEP_NOMINAL as i64 * 65_536 / 1_000_000;
pub const MAX_PULL_PPM: i64 = 120;
const MAX_PULL_Q16: i64 = MAX_PULL_PPM * STEPS_PER_PPM_Q16;
pub const RAMP_Q16_PER_100MS: i64 = NCO_STEP_NOMINAL as i64 * 65_536 * 5 / 100_000_000;

pub const TICKS_PER_SAMPLE_1X: i64 = 1024;
pub const TICKS_PER_SAMPLE_2X: i64 = 512;
const OUTLIER_SAMPLES: i64 = 96;
pub const OUTLIER_TICKS: i64 = OUTLIER_SAMPLES * TICKS_PER_SAMPLE_1X;
pub const OUTLIER_REJAM: u8 = 5;
const MAX_PHASE_TICKS: i64 = 1 << 24;
const LOCK_COUNT: u16 = 20;
const ACQUIRE_MAX_WINDOWS: u16 = 80;

pub const FILL_DEADBAND_SAMPLES: i32 = 2;
pub const FILL_TRIM_TICKS: i64 = 16;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gains {
    pub kp_q16: i64,
    pub ki_q16: i64,
    pub window: u8,
}

pub const GAINS_ACQUIRE: Gains = Gains { kp_q16: 110_520, ki_q16: 8_681, window: 5 };
pub const GAINS_TRACK: Gains = Gains { kp_q16: 6_252, ki_q16: 556, window: 50 };

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ServoMode {
    Internal,
    Acquire,
    Track,
    Holdover,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BeaconOutcome {
    Ignored,
    Accumulated,
    Referenced,
    Step(u32),
    Rejected,
    Rejam,
}

#[derive(Clone, Debug)]
pub struct ClockServo {
    mode: ServoMode,
    ticks_per_sample: i64,
    nominal_q16: i64,
    max_pull_q16: i64,
    ramp_q16: i64,
    freq_q16: i64,
    out_q16: i64,
    reference: Option<(u64, i64)>,
    s_ext: i64,
    last_st: u32,
    last_err: i64,
    accepted: u32,
    win_min: i64,
    win_count: u8,
    setpoint: i64,
    lock_count: u16,
    acq_windows: u16,
    outlier_run: u8,
    outliers: u32,
}

impl ClockServo {
    pub const fn new() -> Self {
        Self {
            mode: ServoMode::Internal,
            ticks_per_sample: TICKS_PER_SAMPLE_1X,
            nominal_q16: (NCO_STEP_NOMINAL as i64) << 16,
            max_pull_q16: MAX_PULL_Q16,
            ramp_q16: RAMP_Q16_PER_100MS,
            freq_q16: 0,
            out_q16: 0,
            reference: None,
            s_ext: 0,
            last_st: 0,
            last_err: 0,
            accepted: 0,
            win_min: i64::MAX,
            win_count: 0,
            setpoint: 0,
            lock_count: 0,
            acq_windows: 0,
            outlier_run: 0,
            outliers: 0,
        }
    }

    pub const fn mode(&self) -> ServoMode { self.mode }
    pub const fn step(&self) -> u32 { ((self.nominal_q16 + self.out_q16 + 0x8000) >> 16) as u32 }
    pub const fn offset_q16(&self) -> i64 { self.out_q16 }
    pub const fn last_error_ticks(&self) -> i64 { self.last_err }
    pub const fn integrator_q16(&self) -> i64 { self.freq_q16 }
    pub const fn setpoint_ticks(&self) -> i64 { self.setpoint }
    pub const fn outliers(&self) -> u32 { self.outliers }

    pub fn set_nominal(&mut self, step: u32) {
        self.nominal_q16 = i64::from(step) << 16;
        let steps_per_ppm = i64::from(step) * 65_536 / 1_000_000;
        self.max_pull_q16 = MAX_PULL_PPM * steps_per_ppm;
        self.ramp_q16 = i64::from(step) * 65_536 * 5 / 100_000_000;
    }

    /// Reconfigure nominal NCO step and sample-period tick scaling for 44.1 / 48 / 88.2 / 96 kHz.
    pub fn set_sample_rate(&mut self, hz: u32) {
        let (nom, tps) = match hz {
            44_100 => (NCO_STEP_44K1, TICKS_PER_SAMPLE_1X),
            88_200 => (NCO_STEP_44K1, TICKS_PER_SAMPLE_2X),
            96_000 => (NCO_STEP_NOMINAL, TICKS_PER_SAMPLE_2X),
            _ => (NCO_STEP_NOMINAL, TICKS_PER_SAMPLE_1X),
        };
        let nom_q16 = i64::from(nom) << 16;
        if self.nominal_q16 == nom_q16 && self.ticks_per_sample == tps {
            return;
        }
        self.set_nominal(nom);
        self.ticks_per_sample = tps;
        self.freq_q16 = 0;
        self.out_q16 = 0;
        self.reference = None;
        self.setpoint = 0;
        self.lock_count = 0;
        self.acq_windows = 0;
        self.outlier_run = 0;
        self.accepted = 0;
        self.win_min = i64::MAX;
        self.win_count = 0;
        if matches!(self.mode, ServoMode::Track | ServoMode::Holdover) {
            self.mode = ServoMode::Acquire;
        }
    }

    const fn outlier_ticks(&self) -> i64 { OUTLIER_SAMPLES * self.ticks_per_sample }
    const fn max_phase_ticks(&self) -> i64 { MAX_PHASE_TICKS * self.ticks_per_sample / TICKS_PER_SAMPLE_1X }
    const fn lock_ticks(&self) -> i64 { self.ticks_per_sample / 2 }
    const fn unlock_ticks(&self) -> i64 { 32 * self.ticks_per_sample }
    const fn max_setpoint_ticks(&self) -> i64 { 64 * self.ticks_per_sample }

    pub fn enter_internal(&mut self) {
        self.mode = ServoMode::Internal;
        self.freq_q16 = self.out_q16;
        self.reference = None;
    }

    pub fn enter_soe(&mut self) {
        self.mode = ServoMode::Acquire;
        self.freq_q16 = self.out_q16;
        self.reference = None;
        self.setpoint = 0;
        self.lock_count = 0;
        self.acq_windows = 0;
        self.outlier_run = 0;
        self.accepted = 0;
        self.win_min = i64::MAX;
        self.win_count = 0;
    }

    pub fn on_master_lost(&mut self) -> Option<u32> {
        if matches!(self.mode, ServoMode::Acquire | ServoMode::Track) {
            self.mode = ServoMode::Holdover;
            self.out_q16 = self.freq_q16;
            return Some(self.step());
        }
        None
    }

    pub fn on_100ms(&mut self) -> Option<u32> {
        if self.mode != ServoMode::Internal || self.out_q16 == 0 {
            return None;
        }
        let before = self.step();
        let delta = self.out_q16.clamp(-self.ramp_q16, self.ramp_q16);
        self.out_q16 -= delta;
        self.freq_q16 = self.out_q16;
        let after = self.step();
        (after != before).then_some(after)
    }

    pub fn on_rx_fill(&mut self, fill_error_samples: i32) {
        if self.mode != ServoMode::Track {
            return;
        }
        let lim = self.max_setpoint_ticks();
        if fill_error_samples > FILL_DEADBAND_SAMPLES {
            self.setpoint = (self.setpoint + FILL_TRIM_TICKS).min(lim);
        } else if fill_error_samples < -FILL_DEADBAND_SAMPLES {
            self.setpoint = (self.setpoint - FILL_TRIM_TICKS).max(-lim);
        }
    }

    fn set_reference(&mut self, arrival_tick: u64, master_st: u32) {
        self.reference = Some((arrival_tick, 0));
        self.s_ext = 0;
        self.last_st = master_st;
        self.last_err = 0;
        self.accepted = 0;
        self.win_min = i64::MAX;
        self.win_count = 0;
        self.outlier_run = 0;
    }

    /// Shift the tracked master sample-time origin by `delta_samples` after a calibrated
    /// `load_sample_time` step, preserving the exact sub-sample tick reference, mode, and
    /// frequency integrator.
    pub fn shift_reference_samples(&mut self, delta_samples: i32) {
        if self.mode != ServoMode::Internal && self.reference.is_some() {
            self.last_st = self.last_st.wrapping_add(delta_samples as u32);
        }
    }

    pub fn on_master_beacon(&mut self, arrival_tick: u64, master_st: u32) -> BeaconOutcome {
        match self.mode {
            ServoMode::Internal => return BeaconOutcome::Ignored,
            ServoMode::Holdover => self.mode = ServoMode::Acquire,
            ServoMode::Acquire | ServoMode::Track => {}
        }
        let Some((t0, s0)) = self.reference else {
            self.set_reference(arrival_tick, master_st);
            return BeaconOutcome::Referenced;
        };
        let d = master_st.wrapping_sub(self.last_st) as i32;
        if d <= 0 {
            return BeaconOutcome::Ignored;
        }
        self.s_ext += i64::from(d);
        self.last_st = master_st;
        let raw = arrival_tick.wrapping_sub(t0) as i64 - (self.s_ext - s0) * self.ticks_per_sample;
        let e = raw - self.setpoint;

        let jump = e - self.last_err;
        if e.abs() > self.max_phase_ticks() || jump.abs() > self.outlier_ticks() {
            self.outliers = self.outliers.wrapping_add(1);
            self.outlier_run += 1;
            if self.outlier_run >= OUTLIER_REJAM || e.abs() > self.max_phase_ticks() {
                // Re-anchor directly on this beacon so only a single load_sample_time occurs.
                self.set_reference(arrival_tick, master_st);
                self.mode = ServoMode::Acquire;
                self.lock_count = 0;
                self.acq_windows = 0;
                return BeaconOutcome::Rejam;
            }
            return BeaconOutcome::Rejected;
        }
        self.outlier_run = 0;
        self.accepted = self.accepted.wrapping_add(1);

        let g = if self.mode == ServoMode::Track { GAINS_TRACK } else { GAINS_ACQUIRE };
        self.win_min = self.win_min.min(e);
        self.win_count += 1;
        if self.win_count < g.window {
            return BeaconOutcome::Accumulated;
        }
        let e = self.win_min;
        self.win_min = i64::MAX;
        self.win_count = 0;
        self.apply_pi_step(e, g);
        BeaconOutcome::Step(self.step())
    }

    /// Drive the single NCO servo directly from a phase error in 49.152 MHz ticks.
    ///
    /// Positive `err_ticks` means the local clock is ahead/fast relative to the master
    /// reference, matching the sign convention of `on_master_beacon`.
    pub fn on_phase_error_ticks(&mut self, err_ticks: i64) -> Option<u32> {
        match self.mode {
            ServoMode::Internal => return None,
            ServoMode::Holdover => self.mode = ServoMode::Acquire,
            ServoMode::Acquire | ServoMode::Track => {}
        }
        if err_ticks.abs() > self.max_phase_ticks() {
            self.outliers = self.outliers.wrapping_add(1);
            return None;
        }
        let g = if self.mode == ServoMode::Track { GAINS_TRACK } else { GAINS_ACQUIRE };
        self.apply_pi_step(err_ticks, g);
        Some(self.step())
    }

    fn apply_pi_step(&mut self, e: i64, g: Gains) {
        self.last_err = e;

        let integ = self.freq_q16 - e * g.ki_q16;
        let out = integ - e * g.kp_q16;
        let max_pull = self.max_pull_q16;
        if out.abs() <= max_pull {
            self.freq_q16 = integ;
            self.out_q16 = out;
        } else {
            if integ.abs() < self.freq_q16.abs() {
                self.freq_q16 = integ;
            }
            self.out_q16 = out.clamp(-max_pull, max_pull);
        }

        match self.mode {
            ServoMode::Acquire => {
                self.acq_windows = self.acq_windows.saturating_add(1);
                if e.abs() < self.lock_ticks() {
                    self.lock_count += 1;
                } else {
                    self.lock_count = 0;
                }
                if self.lock_count >= LOCK_COUNT || self.acq_windows >= ACQUIRE_MAX_WINDOWS {
                    self.mode = ServoMode::Track;
                    self.win_min = i64::MAX;
                    self.win_count = 0;
                }
            }
            ServoMode::Track if e.abs() > self.unlock_ticks() => {
                self.mode = ServoMode::Acquire;
                self.lock_count = 0;
                self.acq_windows = 0;
            }
            _ => {}
        }
    }
}

impl Default for ClockServo {
    fn default() -> Self { Self::new() }
}
