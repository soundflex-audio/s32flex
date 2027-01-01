//! Pure offline unit tests for `PtpEngine` RTP timestamp alignment, offset invariance,
//! rounding, negative timestamps, slave step/track behavior, and wraparound.

use s32_core::ptp::{PtpEngine, PtpOutcome, PtpRole};

const MAC_M: [u8; 6] = [0x02, 0x53, 0x11, 0x22, 0x33, 0x44];
const GM_ID: [u8; 8] = [0x00, 0x11, 0x22, 0xFF, 0xFE, 0x33, 0x44, 0x55];
const GM_PORT: [u8; 10] = [0x00, 0x11, 0x22, 0xFF, 0xFE, 0x33, 0x44, 0x55, 0x00, 0x01];

fn encode_ptp_ts(ns_total: u64, out: &mut [u8]) {
    let sec = ns_total / 1_000_000_000;
    let ns = (ns_total % 1_000_000_000) as u32;
    out[0] = (sec >> 40) as u8;
    out[1] = (sec >> 32) as u8;
    out[2] = (sec >> 24) as u8;
    out[3] = (sec >> 16) as u8;
    out[4] = (sec >> 8) as u8;
    out[5] = sec as u8;
    out[6..10].copy_from_slice(&ns.to_be_bytes());
}

fn make_announce(src_port: [u8; 10], gm_id: [u8; 8]) -> [u8; 64] {
    let mut ann = [0u8; 64];
    ann[0] = 0x0B;
    ann[1] = 2;
    ann[2..4].copy_from_slice(&64u16.to_be_bytes());
    ann[20..30].copy_from_slice(&src_port);
    ann[47] = 64; // priority1 better than own 248
    ann[48] = 128;
    ann[49] = 0x20;
    ann[52] = 128;
    ann[53..61].copy_from_slice(&gm_id);
    ann
}

fn make_one_step_sync(src_port: [u8; 10], seq: u16, origin_ns: u64) -> [u8; 44] {
    let mut sync = [0u8; 44];
    sync[0] = 0x00;
    sync[1] = 2;
    sync[2..4].copy_from_slice(&44u16.to_be_bytes());
    sync[6] = 0x00; // one-step
    sync[20..30].copy_from_slice(&src_port);
    sync[30..32].copy_from_slice(&seq.to_be_bytes());
    encode_ptp_ts(origin_ns, &mut sync[34..44]);
    sync
}

#[test]
fn tx_and_rx_ptp_offset_invariant_across_all_rates_and_phases() {
    let cases = [
        (48_000u32, 10u32, 4_915_200u64),
        (96_000, 9, 4_915_200),
        (44_100, 10, 4_515_840),
        (88_200, 9, 4_515_840),
    ];
    // Include 0, fractional-ns (19), exact half-sample (256/512), near-boundary (1023), and large ticks.
    let start_ticks = [0u64, 1, 19, 255, 256, 511, 512, 767, 1023, 1_000_000_123];

    for (rate, shift, ticks_100ms) in cases {
        let mask = (1u64 << shift) - 1;
        for start in start_ticks {
            let mut ptp = PtpEngine::new();
            ptp.init(MAC_M, start, true);
            ptp.set_sample_rate(rate);

            let off0 = ptp.tx_ptp_offset(start);
            let base_st: u32 = 0xFFFF_FFE0;
            let rx0 = ptp.rx_ptp_offset(start, base_st);

            let mut t = start;
            for k in 1..=200u64 {
                // Prime delta sweeps every sub-sample phase across 100 ms updates.
                t = t.wrapping_add(ticks_100ms + k * 37);
                let s_delta = (t >> shift).wrapping_sub(start >> shift) as u32;
                let st_now = base_st.wrapping_add(s_delta);
                assert_eq!(
                    ptp.tx_ptp_offset(t),
                    off0,
                    "pre-advance tx_ptp_offset drifted: rate={rate} start={start} k={k}"
                );
                assert_eq!(
                    ptp.rx_ptp_offset(t, st_now),
                    rx0,
                    "pre-advance rx_ptp_offset drifted: rate={rate} start={start} k={k}"
                );
                ptp.advance_tick(t);
                assert_eq!(
                    ptp.tx_ptp_offset(t),
                    off0,
                    "post-advance tx_ptp_offset drifted: rate={rate} start={start} k={k}"
                );
                assert_eq!(
                    ptp.rx_ptp_offset(t, st_now),
                    rx0,
                    "post-advance rx_ptp_offset drifted: rate={rate} start={start} k={k}"
                );
            }

            // Sweep every single phase inside one sample window.
            let sample_base = t & !mask;
            for p in 0..=mask {
                assert_eq!(
                    ptp.tx_ptp_offset(sample_base + p),
                    off0,
                    "phase sweep failed: rate={rate} start={start} p={p}"
                );
            }
        }
    }
}

#[test]
fn simulated_aes67_tx_stream_has_zero_47_49_jumps_over_8100_packets() {
    // Model 48 kHz packetization (`trig_ts = (phys_now - 48) + ptp_off`) while MCU updates
    // `REG_AES67_TX_PTP_OFF` every ~100 ms at drifting sub-sample tick phases.
    let start_tick = 1024u64 * 12_345 + 512;
    let mut ptp = PtpEngine::new();
    ptp.init(MAC_M, start_tick, true);

    let mut phys_now: u32 = (start_tick >> 10) as u32;
    let mut ptp_off = ptp.tx_ptp_offset(start_tick);
    let mut next_poll_tick = start_tick + 4_915_200 + 271;
    let mut prev_ts: Option<u32> = None;

    for pkt in 0..8100u32 {
        let trig_tick = (u64::from(phys_now) << 10) + 17;
        if trig_tick >= next_poll_tick {
            ptp.advance_tick(next_poll_tick);
            ptp_off = ptp.tx_ptp_offset(next_poll_tick);
            next_poll_tick += 4_915_200 + 379;
        }
        let rtp_ts = phys_now.wrapping_sub(48).wrapping_add(ptp_off);
        if let Some(last) = prev_ts {
            assert_eq!(
                rtp_ts.wrapping_sub(last),
                48,
                "RTP delta jumped at pkt={pkt}"
            );
        }
        prev_ts = Some(rtp_ts);
        phys_now = phys_now.wrapping_add(48);
    }
}

#[test]
fn slave_step_updates_offset_then_pi_tracking_stays_constant() {
    let mut slave = PtpEngine::new();
    let start_tick = 1024u64 * 50 + 512; // exact half-sample phase
    slave.init(MAC_M, start_tick, false);
    slave.advance_tick(start_tick);

    let ann = make_announce(GM_PORT, GM_ID);
    assert_eq!(slave.on_udp(100, start_tick, &ann), PtpOutcome::None);
    assert_eq!(slave.role(), PtpRole::Slave);

    // Step to a half-sample-shifted epoch (2026-era TAI ns + 10_417 ns ≈ +0.5 sample at 48 kHz).
    let gm_origin = 1_798_800_000_000_010_417u64;
    let sync_step = make_one_step_sync(GM_PORT, 1, gm_origin);
    assert_eq!(slave.on_udp(120, start_tick, &sync_step), PtpOutcome::Stepped);

    let off_after_step = slave.tx_ptp_offset(start_tick);
    let rx_after_step = slave.rx_ptp_offset(start_tick, 0x1000);

    // Small sub-2ms tracking updates must not perturb TX/RX offsets across drifting phases.
    let mut t = start_tick;
    for k in 1..=60u64 {
        t += 4_915_200 + k * 53;
        slave.advance_tick(t);
        let local_ns = slave.ptp_ns_at(t) as u64;
        let err_ns = if k % 2 == 0 { 500i64 } else { -500i64 };
        let gm_ns = (local_ns as i64 - err_ns) as u64;
        let sync = make_one_step_sync(GM_PORT, 1 + k as u16, gm_ns);
        let out = slave.on_udp(120 + k as u32 * 100, t, &sync);
        assert!(
            matches!(out, PtpOutcome::PhaseErrorTicks(_)),
            "expected PhaseErrorTicks at k={k}, got {out:?}"
        );
        let st_now = 0x1000u32.wrapping_add(((t >> 10) - (start_tick >> 10)) as u32);
        assert_eq!(slave.tx_ptp_offset(t), off_after_step, "slave tx drifted at k={k}");
        assert_eq!(slave.rx_ptp_offset(t, st_now), rx_after_step, "slave rx drifted at k={k}");
    }
}

#[test]
fn negative_ptp_timestamp_wraps_cleanly_without_u64_cast_glitch() {
    let mut ptp = PtpEngine::new();
    ptp.init(MAC_M, 1024, true);
    ptp.advance_tick(1024);

    assert_eq!(ptp.rtp_ts_at(1024), 0);
    assert_eq!(ptp.rtp_ts_at(1023), u32::MAX);
    assert_eq!(ptp.rtp_ts_at(0), u32::MAX);

    // Step epoch slightly negative (-1 ns) and verify floor(-1 * 48000 / 1e9) = -1 (0xFFFF_FFFF).
    let mut slave = PtpEngine::new();
    slave.init(MAC_M, 1024, false);
    slave.advance_tick(1024);
    slave.on_udp(100, 1024, &make_announce(GM_PORT, GM_ID));
    let sync = make_one_step_sync(GM_PORT, 1, 0);
    // Feed t2_ns = 10_000_000 ns (> 2 ms) ahead of t1_ns = 0 to force negative epoch_offset_ns.
    let rx_tick = 1024 + 491_520;
    slave.advance_tick(rx_tick);
    assert_eq!(slave.on_udp(110, rx_tick, &sync), PtpOutcome::Stepped);
    assert_eq!(slave.rtp_ts_at(1024), u32::MAX.wrapping_sub(479));
    let off = slave.tx_ptp_offset(1024);
    for p in 0..1024u64 {
        assert_eq!(slave.tx_ptp_offset(1024 + p), off);
    }
}

#[test]
fn sample_and_u64_tick_wraparound_and_same_family_rate_switch() {
    // 32-bit phys_sample wrap (0xFFFF_FFE0 -> 0x0000_0020) at 48 kHz and 96 kHz.
    for (rate, shift) in [(48_000u32, 10u32), (96_000, 9)] {
        let base_tick = 0xFFFF_FFE0u64 << shift;
        let mut ptp = PtpEngine::new();
        ptp.init(MAC_M, base_tick, true);
        ptp.set_sample_rate(rate);
        let off0 = ptp.tx_ptp_offset(base_tick);
        for s in 1..=64u64 {
            let t = base_tick + (s << shift) + ((s * 73) & ((1u64 << shift) - 1));
            ptp.advance_tick(t);
            assert_eq!(ptp.tx_ptp_offset(t), off0, "rate={rate} s={s}");
        }
    }

    // 64-bit tick counter wraparound across u64::MAX -> 0.
    let start = u64::MAX - 500;
    let mut ptp = PtpEngine::new();
    ptp.init(MAC_M, start, true);
    let off0 = ptp.tx_ptp_offset(start);
    for k in 1..=64u64 {
        let t = start.wrapping_add(k * 1024 + k * 29);
        ptp.advance_tick(t);
        assert_eq!(ptp.tx_ptp_offset(t), off0, "u64 wrap k={k}");
    }

    // Same-family switch (48k -> 96k -> 48k) preserves fractional ns remainder and TX offset.
    let start2 = 500u64;
    let mut ptp2 = PtpEngine::new();
    ptp2.init(MAC_M, start2, true);
    let off_48 = ptp2.tx_ptp_offset(start2);
    ptp2.advance_tick(start2 + 19);
    ptp2.set_sample_rate(96_000);
    ptp2.advance_tick(start2 + 19 + 49_152_000);
    ptp2.set_sample_rate(48_000);
    assert_eq!(ptp2.tx_ptp_offset(start2 + 19 + 49_152_000 + 777), off_48);
}
