`timescale 1ns/1ps

// Minimal ECP5 IO stubs so rtl/clock.sv compiles standalone without vendor libs.
module ODDRX1F(input SCLK, input RST, input D0, input D1, output reg Q);
 initial Q = 0;
 always @(posedge SCLK) Q <= D0;
 always @(negedge SCLK) Q <= D1;
endmodule

module IDDRX1F(input SCLK, input RST, input D, output reg Q0, output reg Q1);
 initial begin Q0 = 0; Q1 = 0; end
 always @(posedge SCLK) Q0 <= D;
 always @(negedge SCLK) Q1 <= D;
endmodule

// Standalone offline testbench verifying media_time + aes67_tx epoch alignment:
// - 1x baseline (cycles[41:10] == cyc_now == phys_now, phase[9:0] == cycles[9:0]),
// - 48/44.1 <-> 96/88.2 switches with even (2, 4, 48) and odd (1, 3, 49) 2x sample counts,
// - 4-stream staggered AES67 TX wire RTP timestamps, cross-stream deltas (12/24/36),
//   mid-frame ptp_off latch, CRC-32 FCS, Port A/B routing, and phys_now[5:0] PCM ring index,
// - rx_ptp_offset sub-sample phase invariance (no +-1 jitter across phase <512 and >=512),
// - ST_LOAD +1024 jam isolation, legacy 2x cyc_now == phys_now, mid-merge 2x re-entry,
// - 32-bit wrap-around of phys_sample, cycles[41:10], trig_ts, and cycles[31:0].
// Compile/run:
//   iverilog -g2012 -Irtl -o build/tb_aes67_epoch.vvp rtl/clock.sv rtl/aes67_tx.sv tb/tb_aes67_epoch.sv
//   vvp build/tb_aes67_epoch.vvp
module tb_aes67_epoch;
 `include "common.vh"

 reg  aud = 1'b0;
 reg  clk = 1'b0;
 real aud_half = 10.1725; // 49.152 MHz
 initial forever #(aud_half) aud = ~aud;
 initial forever #10.0 clk = ~clk; // 50 MHz

 reg         dbl_net = 1'b0, r44_net = 1'b0;
 reg         load_req = 1'b0;
 reg  [63:0] load_tick = 64'd0;
 reg  [31:0] load_val = 32'd0;
 wire [9:0]  phase;
 wire [31:0] local_st, phys_sample, now, phys_now, cyc_now;
 wire        tick, beat, st_jam, dbl_aud, r44_aud;
 wire [63:0] gray64;

 media_time dut_mt(
  .aud(aud),
  .net(clk),
  .dbl_net(dbl_net),
  .r44_net(r44_net),
  .load_req(load_req),
  .load_tick(load_tick),
  .load_val(load_val),
  .phase(phase),
  .aud_st(local_st),
  .phys_sample(phys_sample),
  .now(now),
  .phys_now(phys_now),
  .tick(tick),
  .beat(beat),
  .st_jam(st_jam),
  .gray64(gray64),
  .dbl_aud(dbl_aud),
  .r44_aud(r44_aud),
  .cyc_now(cyc_now)
 );

 reg  [63:0] gray_snap = 64'd0;
 wire [63:0] gray_dec;
 gray64_dec u_gdec(
  .clk(clk),
  .x(gray_snap),
  .y(gray_dec)
 );

 reg         aes67_tx_en = 1'b0;
 reg         cfg_wr = 1'b0;
 reg  [3:0]  cfg_en_in = 4'd0, cfg_port_in = 4'b1010; // s0,s2 -> Port A; s1,s3 -> Port B
 reg  [31:0] ptp_off = 32'h0123_4567;
 wire [10:0] hist_addr;
 wire [23:0] hist_pcm = {hist_addr, hist_addr, 2'b00};
 wire        req_a, req_b, tx_active_a, tx_active_b;
 wire [2:0]  tx_a, tx_b;
 wire [3:0]  act_en_out, act_port_out;
 wire [31:0] tx_pkts;
 wire        grant_a = req_a && !tx_active_a && !tx_active_b;
 wire        grant_b = req_b && !tx_active_a && !tx_active_b;

 aes67_tx dut_a67(
  .clk(clk),
  .aes67_tx_en(aes67_tx_en),
  .tick(tick),
  .phys_now(phys_now),
  .mac(48'h0267_aabb_ccdd),
  .port_a_ok(1'b1),
  .port_b_ok(1'b1),
  .swap_pulse(1'b0),
  .apply_sh(1'b0),
  .sh_en(4'd0),
  .sh_port(4'd0),
  .cfg_wr(cfg_wr),
  .cfg_en_in(cfg_en_in),
  .cfg_port_in(cfg_port_in),
  .rtp_pt(8'd98),
  .udp_dport(16'd5004),
  .src_ip(32'hc0a8_010a),
  .mcast_base_ip(32'hef45_0001),
  .ptp_off(ptp_off),
  .hist_addr(hist_addr),
  .hist_valid(1'b1),
  .hist_pcm(hist_pcm),
  .grant_a(grant_a),
  .grant_b(grant_b),
  .req_a(req_a),
  .req_b(req_b),
  .tx_active_a(tx_active_a),
  .tx_active_b(tx_active_b),
  .tx_a(tx_a),
  .tx_b(tx_b),
  .act_en_out(act_en_out),
  .act_port_out(act_port_out),
  .tx_pkts(tx_pkts),
  .cyc_now(cyc_now)
 );

 integer errors = 0;
 reg     poke_guard = 1'b0;
 reg     mon_en = 1'b0;
 reg     allow_mid_off_chg = 1'b0;

 reg [31:0] prev_phys = 32'd0;
 reg [31:0] tb_epoch_latched = 32'h0123_4567;
 reg [31:0] exp_ts[0:3];
 reg [5:0]  exp_row[0:3];
 reg [3:0]  exp_port = 4'b1010;
 reg [3:0]  exp_pend = 4'd0;
 reg [3:0]  seen_ts = 4'd0;
 reg [31:0] prev_ts[0:3];
 reg [15:0] prev_seq[0:3];
 integer    rx_cnt[0:3];
 reg [31:0] frame_ts[0:3];
 reg [3:0]  frame_seen = 4'd0;
 integer    aligned_frames = 0;
 integer    jam_seen_cnt = 0;

 // Dual-port RMII TX decoder state
 reg        in_fr[0:1];
 reg        sfd_ok[0:1];
 reg [1:0]  dbit[0:1];
 reg [7:0]  shb[0:1];
 reg [31:0] crc_r[0:1];
 integer    bcnt[0:1];
 reg [7:0]  pkt_a[0:1279];
 reg [7:0]  pkt_b[0:1279];

 integer ii;
 initial begin
  for (ii = 0; ii < 4; ii = ii + 1) begin
   exp_ts[ii] = 32'd0; exp_row[ii] = 6'd0;
   prev_ts[ii] = 32'd0; prev_seq[ii] = 16'd0;
   rx_cnt[ii] = 0; frame_ts[ii] = 32'd0;
  end
  for (ii = 0; ii < 2; ii = ii + 1) begin
   in_fr[ii] = 1'b0; sfd_ok[ii] = 1'b0; dbit[ii] = 2'd0;
   shb[ii] = 8'd0; crc_r[ii] = 32'hffff_ffff; bcnt[ii] = 0;
  end
 end

 task automatic check(input cond, input [1023:0] msg);
  begin
   if (!cond) begin
    $display("FAIL: %0s (t=%0t phys=%0d cyc=%0d cyc_ref=%0d ph=%0d dbl=%0d)",
             msg, $time, phys_now, cyc_now, dut_mt.cycles[41:10], dut_mt.phase, dut_mt.dbl_aud);
    errors = errors + 1;
    if (errors >= 16) $fatal(1, "Too many errors");
   end
  end
 endtask

 // Continuous audio-domain invariants: monotonic phys_sample and phase/cycles alignment
 always @(posedge aud) begin
  if (!poke_guard) begin
   check(dut_mt.phys_sample == prev_phys || dut_mt.phys_sample == (prev_phys + 32'd1),
         "phys_sample must remain strictly monotonic (+0 or +1)");
   prev_phys <= dut_mt.phys_sample;
   if (!dut_mt.dbl_aud)
    check(dut_mt.phase[9:0] === dut_mt.cycles[9:0], "1x invariant phase[9:0] == cycles[9:0]");
   else
    check(dut_mt.phase[8:0] === dut_mt.cycles[8:0], "2x invariant phase[8:0] == cycles[8:0]");
  end else begin
   prev_phys <= dut_mt.phys_sample;
  end
 end

 // Expected trigger tracker + ST_PRE internal row/timestamp/port check
 always @(posedge clk) begin : trig_mon
  integer s_idx;
  reg [31:0] ref_cyc, eff_off;
  if (st_jam) jam_seen_cnt <= jam_seen_cnt + 1;

  if (tick && aes67_tx_en) begin
   if (dut_a67.p_phase == 6'd0) tb_epoch_latched <= ptp_off;
   eff_off = (dut_a67.p_phase == 6'd0) ? ptp_off : tb_epoch_latched;
   if (mon_en && !dut_mt.dbl_aud) begin
    ref_cyc = dut_mt.cycles[41:10];
    check(cyc_now === ref_cyc, "tick cyc_now matches cycles[41:10] at physical boundary");
    if (dut_a67.p_phase == 6'd0 || dut_a67.p_phase == 6'd12 ||
        dut_a67.p_phase == 6'd24 || dut_a67.p_phase == 6'd36) begin
     s_idx = dut_a67.p_phase / 12;
     if (dut_a67.eff_en[s_idx]) begin
      check(!exp_pend[s_idx], "previous trigger for stream completed before next trigger");
      exp_ts[s_idx]   <= (ref_cyc - 32'd48) + eff_off;
      exp_row[s_idx]  <= phys_now[5:0] - 6'd48;
      exp_pend[s_idx] <= 1'b1;
     end
    end
   end
  end

  if (mon_en && dut_a67.st == 2'd1 && dut_a67.bidx == 11'd0 && dut_a67.dibit == 2'd0) begin
   check(dut_a67.cur_base === exp_row[dut_a67.cur_s], "PCM hist row stays indexed by phys_now[5:0]-48");
   check(dut_a67.cur_rtp_ts === exp_ts[dut_a67.cur_s], "cur_rtp_ts matches cycles[41:10]-48+epoch_off");
   check(dut_a67.cur_port === exp_port[dut_a67.cur_s], "stream routed to expected port");
  end
 end

 task automatic handle_rmii_byte_end(input integer pno, input port_bit);
  integer sid;
  reg [7:0]  b33, b42, b43, b44, b45, b46, b47, b48, b49;
  reg [31:0] wts;
  reg [15:0] wseq;
  begin
   check(sfd_ok[pno] && bcnt[pno] == 1210, "AES67 RMII frame length == 1210 bytes (body+FCS)");
   check(crc_r[pno] == 32'hdebb20e3, "AES67 RMII frame FCS valid");
   if (pno == 0) begin
    b33 = pkt_a[33]; b42 = pkt_a[42]; b43 = pkt_a[43];
    b44 = pkt_a[44]; b45 = pkt_a[45];
    b46 = pkt_a[46]; b47 = pkt_a[47]; b48 = pkt_a[48]; b49 = pkt_a[49];
   end else begin
    b33 = pkt_b[33]; b42 = pkt_b[42]; b43 = pkt_b[43];
    b44 = pkt_b[44]; b45 = pkt_b[45];
    b46 = pkt_b[46]; b47 = pkt_b[47]; b48 = pkt_b[48]; b49 = pkt_b[49];
   end
   check(b42 == 8'h80 && b43 == 8'd98, "RTP header v2 and PT=98");
   sid = b33 - 8'd1;
   check(sid >= 0 && sid < 4, "AES67 stream id in 0..3");
   wts  = {b46, b47, b48, b49};
   wseq = {b44, b45};
   if (mon_en && sid >= 0 && sid < 4) begin
    check(exp_pend[sid], "wire packet matches armed trigger");
    check(exp_port[sid] == port_bit, "wire packet emerged on assigned port");
    check(wts === exp_ts[sid], "wire RTP timestamp equals cycles[41:10]-48+epoch_off");
    if (seen_ts[sid]) begin
     if (!allow_mid_off_chg)
      check((wts - prev_ts[sid]) == 32'd48, "intra-stream wire RTP delta == 48");
     check(wseq == (prev_seq[sid] + 16'd1), "intra-stream RTP seq increments by +1");
    end
    prev_ts[sid]  = wts;
    prev_seq[sid] = wseq;
    seen_ts[sid]  = 1'b1;
    exp_pend[sid] = 1'b0;
    rx_cnt[sid]   = rx_cnt[sid] + 1;
    if (sid == 0) begin
     frame_ts[0] = wts;
     frame_seen  = 4'b0001;
    end else begin
     frame_ts[sid]   = wts;
     frame_seen[sid] = 1'b1;
     if (sid == 3 && frame_seen == 4'b1111) begin
      check((frame_ts[1] - frame_ts[0]) == 32'd12, "cross-stream alignment s1-s0 == 12");
      check((frame_ts[2] - frame_ts[0]) == 32'd24, "cross-stream alignment s2-s0 == 24");
      check((frame_ts[3] - frame_ts[0]) == 32'd36, "cross-stream alignment s3-s0 == 36");
      aligned_frames = aligned_frames + 1;
     end
    end
   end
  end
 endtask

 always @(posedge clk) begin : rmii_mon
  integer pno;
  reg [2:0] txs;
  reg [7:0] oct;
  for (pno = 0; pno < 2; pno = pno + 1) begin
   txs = (pno == 0) ? tx_a : tx_b;
   if (txs[2]) begin
    if (!in_fr[pno]) begin
     in_fr[pno]  = 1'b1;
     sfd_ok[pno] = 1'b0;
     dbit[pno]   = 2'd0;
     bcnt[pno]   = 0;
     crc_r[pno]  = 32'hffff_ffff;
    end
    if (!sfd_ok[pno]) begin
     if (txs[1:0] == 2'b11) begin
      sfd_ok[pno] = 1'b1;
      dbit[pno]   = 2'd0;
     end else begin
      check(txs[1:0] == 2'b01, "RMII preamble dibit == 01");
     end
    end else begin
     crc_r[pno] = crc2(crc_r[pno], txs[1:0]);
     if (dbit[pno] == 2'd3) begin
      oct = {txs[1:0], shb[pno][7:2]};
      if (bcnt[pno] < 1280) begin
       if (pno == 0) pkt_a[bcnt[pno]] = oct;
       else          pkt_b[bcnt[pno]] = oct;
      end
      bcnt[pno] = bcnt[pno] + 1;
      dbit[pno] = 2'd0;
     end else begin
      shb[pno]  = {txs[1:0], shb[pno][7:2]};
      dbit[pno] = dbit[pno] + 2'd1;
     end
    end
   end else if (in_fr[pno]) begin
    handle_rmii_byte_end(pno, (pno == 1));
    in_fr[pno] = 1'b0;
   end
  end
 end

 task automatic wait_ticks(input integer n);
  integer k;
  begin
   for (k = 0; k < n; k = k + 1) begin
    @(posedge clk);
    while (!tick) @(posedge clk);
   end
  end
 endtask

 task automatic arm_cfg(input [3:0] en_m, input [3:0] port_m);
  begin
   @(negedge clk);
   cfg_en_in   = en_m;
   cfg_port_in = port_m;
   exp_port    = port_m;
   cfg_wr      = 1'b1;
   @(posedge clk);
   @(negedge clk);
   cfg_wr      = 1'b0;
  end
 endtask

 task automatic reset_mon_stats;
  integer s;
  begin
   exp_pend       = 4'd0;
   seen_ts        = 4'd0;
   frame_seen     = 4'd0;
   aligned_frames = 0;
   for (s = 0; s < 4; s = s + 1) rx_cnt[s] = 0;
  end
 endtask

 task automatic start_wire_capture;
  begin
   aes67_tx_en = 1'b1;
   arm_cfg(4'b1111, 4'b1010);
   @(posedge clk);
   while (!(act_en_out == 4'b1111 && !tx_active_a && !tx_active_b && !dut_a67.s_pend && dut_a67.p_phase == 6'd46))
    @(posedge clk);
   @(negedge clk);
   reset_mon_stats();
   mon_en = 1'b1;
  end
 endtask

 task automatic stop_wire_capture;
  begin
   @(negedge clk);
   mon_en      = 1'b0;
   aes67_tx_en = 1'b0;
   arm_cfg(4'd0, 4'b1010);
   while (tx_active_a || tx_active_b || dut_a67.s_pend) @(posedge clk);
   wait_ticks(2);
  end
 endtask

 task automatic verify_n_frames(input integer min_frames, input [1023:0] label);
  begin
   while (aligned_frames < min_frames) @(posedge clk);
   check(rx_cnt[0] >= min_frames && rx_cnt[1] >= min_frames &&
         rx_cnt[2] >= min_frames && rx_cnt[3] >= min_frames, label);
  end
 endtask

 task automatic check_rx_offset_phases(input integer case_id);
  integer pi;
  reg [9:0]  target_ph;
  reg [63:0] g_snap;
  reg [31:0] st_snap, off_val, off_ref;
  begin
   off_ref = 32'd0;
   for (pi = 0; pi < 6; pi = pi + 1) begin
    case (pi)
     0: target_ph = 10'd16;
     1: target_ph = 10'd250;
     2: target_ph = 10'd500;
     3: target_ph = 10'd525;
     4: target_ph = 10'd750;
     default: target_ph = 10'd1005;
    endcase
    @(posedge clk);
    while (!(dut_mt.dbl_aud == 1'b0 && dut_mt.phase >= target_ph && dut_mt.phase <= target_ph + 10'd12))
     @(posedge clk);
    g_snap    = gray64;
    st_snap   = now;
    gray_snap <= g_snap;
    @(posedge clk); @(posedge clk); @(posedge clk);
    off_val = gray_dec[41:10] - st_snap;
    if (pi == 0) off_ref = off_val;
    else check(off_val === off_ref, "rx_ptp_offset invariant across phase <512 and >=512");
   end
   $display("INFO: rx_offset invariant (case=%0d off=0x%08x)", case_id, off_ref);
  end
 endtask

 task automatic run_2x_and_return(input integer n_2x, input r44_after, input real aud_half_after);
  integer k;
  reg [31:0] phys_b, cyc_b, phys_a, cyc_a;
  reg [31:0] diff_b, diff_a, delta_diff;
  begin
   check(n_2x >= 1, "run_2x_and_return requires n_2x >= 1");
   @(negedge aud);
   while (!(dut_mt.dbl_aud == 1'b0 && dut_mt.phase == 10'd64)) @(negedge aud);
   phys_b = dut_mt.phys_sample;
   cyc_b  = dut_mt.cyc_sample;

   dbl_net = 1'b1;
   @(negedge aud);
   while (!(dut_mt.dbl_aud == 1'b1 && dut_mt.phase == 10'd16)) @(negedge aud);
   for (k = 1; k < n_2x; k = k + 1) begin
    while (!(dut_mt.phase == 10'd300)) @(negedge aud);
    while (!(dut_mt.phase == 10'd16))  @(negedge aud);
   end
   while (!(dut_mt.phase == 10'd64)) @(negedge aud);
   check(dut_mt.dbl_aud === 1'b1, "still in 2x before exiting");
   dbl_net  = 1'b0;
   r44_net  = r44_after;
   aud_half = aud_half_after;

   @(negedge aud);
   while (!(dut_mt.dbl_aud == 1'b0 && dut_mt.phase == 10'd64)) @(negedge aud);
   phys_a     = dut_mt.phys_sample;
   cyc_a      = dut_mt.cyc_sample;
   diff_b     = phys_b - cyc_b;
   diff_a     = phys_a - cyc_a;
   delta_diff = diff_a - diff_b;
   check(dut_mt.r44_aud === r44_after, "r44_aud updated on return to 1x");
   check(dut_mt.phase[9:0] === dut_mt.cycles[9:0], "phase[9:0] == cycles[9:0] after 2x->1x");
   check(cyc_a === dut_mt.cycles[41:10], "cyc_sample == cycles[41:10] after 2x->1x");
   check(delta_diff === (n_2x >> 1), "phys-cyc offset grew by exact n_2x>>1");
   wait_ticks(2);
   check(cyc_now === dut_mt.cycles[41:10], "cyc_now settled to cycles[41:10] in net domain");
   $display("INFO: 2x->1x ok (n_2x=%0d r44=%0d phys_now=%0d cyc_now=%0d phys-cyc=%0d)",
            n_2x, r44_after, phys_now, cyc_now, (phys_now - cyc_now));
  end
 endtask

 integer case_list[0:5];
 integer ci, n2x_cur;
 reg [31:0] st_before, phys_before, cyc_before, exp_next_off;
 reg [31:0] prev_phys_m;
 integer jams_before, prev_aligned;

 initial begin
  case_list[0] = 1;
  case_list[1] = 2;
  case_list[2] = 3;
  case_list[3] = 4;
  case_list[4] = 48;
  case_list[5] = 49;

  // TEST 1: Baseline 48 kHz invariant + 4-stream wire capture
  wait_ticks(4);
  check(cyc_now === phys_now, "TEST1: baseline cyc_now == phys_now");
  check(cyc_now === dut_mt.cycles[41:10], "TEST1: baseline cyc_now == cycles[41:10]");
  check_rx_offset_phases(0);
  start_wire_capture();
  verify_n_frames(2, "TEST1: 4-stream baseline wire frames");
  stop_wire_capture();
  $display("PASS [1] Baseline 48 kHz invariant & 4-stream alignment");

  // TEST 2: Cumulative odd/even 2x excursions (1, 2, 3, 4, 48, 49) returning to 48 kHz
  for (ci = 0; ci < 6; ci = ci + 1) begin
   n2x_cur = case_list[ci];
   run_2x_and_return(n2x_cur, 1'b0, 10.1725);
   check_rx_offset_phases(n2x_cur);
   start_wire_capture();
   verify_n_frames(2, "TEST2: post-2x 4-stream frames match cycles[41:10]");
   stop_wire_capture();
  end
  check((phys_now - cyc_now) >= 32'd50, "TEST2: cumulative phys_now - cyc_now diverged by >=50 samples");
  $display("PASS [2] Odd/even 2x->48k excursions (1,2,3,4,48,49), phys-cyc=%0d", (phys_now - cyc_now));

  // TEST 3: Mid-frame ptp_off change + ST_LOAD +1024 jam isolation while phys_now != cyc_now
  start_wire_capture();
  // Change ptp_off between stream 0 and stream 1; frame must keep old offset across s0..s3
  allow_mid_off_chg = 1'b1;
  @(posedge clk);
  while (!(tick && dut_a67.p_phase == 6'd6)) @(posedge clk);
  @(negedge clk);
  exp_next_off = ptp_off + 32'h0000_0200;
  ptp_off      = exp_next_off;
  verify_n_frames(2, "TEST3a: mid-frame ptp_off latch preserves cross-stream 12/24/36");
  allow_mid_off_chg = 1'b0;

  // Inject +1024 ST_LOAD jam using gray64 snapshot
  jams_before = jam_seen_cnt;
  @(posedge clk);
  while (!(dut_mt.dbl_aud == 1'b0 && dut_mt.phase >= 10'd100 && dut_mt.phase <= 10'd300)) @(posedge clk);
  gray_snap   <= gray64;
  st_before   = now;
  phys_before = phys_now;
  cyc_before  = cyc_now;
  @(posedge clk); @(posedge clk); @(posedge clk);
  @(negedge clk);
  load_tick = gray_dec;
  load_val  = st_before + 32'd1024;
  load_req  = ~load_req;
  wait_ticks(4);
  check(jam_seen_cnt == jams_before + 1, "TEST3b: ST_LOAD pulsed st_jam once");
  check((now - st_before) >= 32'd1024 && (now - st_before) <= 32'd1040, "TEST3b: SG now jumped by +1024");
  check((phys_now - phys_before) <= 32'd16, "TEST3b: phys_now unaffected by ST_LOAD");
  check((cyc_now - cyc_before) <= 32'd16, "TEST3b: cyc_now unaffected by ST_LOAD");
  prev_aligned = aligned_frames;
  while (aligned_frames < (prev_aligned + 2)) @(posedge clk);
  stop_wire_capture();
  $display("PASS [3] Mid-frame ptp_off latch and ST_LOAD +1024 isolation");

  // TEST 4a: 32-bit phys_sample wrap (0xFFFF_FFE0 -> 0x0000_0040) while cycles[41:10] != phys_sample
  poke_guard = 1'b1;
  @(negedge aud);
  while (!(dut_mt.dbl_aud == 1'b0 && dut_mt.phase == 10'd64)) @(negedge aud);
  dut_mt.phys_sample = 32'hffff_ffe0;
  dut_mt.cycles      = {22'd0, 32'h0000_1234, dut_mt.phase};
  dut_mt.cyc_sample  = 32'h0000_1234;
  wait_ticks(2);
  poke_guard = 1'b0;
  start_wire_capture();
  verify_n_frames(2, "TEST4a: 4-stream aligned across phys_sample 32-bit wrap");
  check(phys_now[31] == 1'b0 && cyc_now >= 32'h0000_1234, "TEST4a: phys_now wrapped while cyc_now stayed continuous");
  stop_wire_capture();
  $display("PASS [4a] phys_sample 32-bit wrap (0xFFFF_FFE0 -> 0x%08x)", phys_now);

  // TEST 4b: 32-bit cycles[41:10] wrap (0xFFFF_FFE0 -> 0x0000_0040) while phys_sample != cycles[41:10]
  poke_guard = 1'b1;
  @(negedge aud);
  while (!(dut_mt.dbl_aud == 1'b0 && dut_mt.phase == 10'd64)) @(negedge aud);
  dut_mt.phys_sample = 32'h0000_5678;
  dut_mt.cycles      = {22'd0, 32'hffff_ffe0, dut_mt.phase};
  dut_mt.cyc_sample  = 32'hffff_ffe0;
  wait_ticks(2);
  poke_guard = 1'b0;
  start_wire_capture();
  verify_n_frames(2, "TEST4b: 4-stream aligned across cycles[41:10] 32-bit wrap");
  check(cyc_now[31] == 1'b0 && phys_now >= 32'h0000_5678, "TEST4b: cyc_now wrapped while phys_now stayed continuous");
  stop_wire_capture();
  $display("PASS [4b] cycles[41:10] 32-bit wrap (0xFFFF_FFE0 -> 0x%08x)", cyc_now);

  // TEST 4c: RTP trig_ts 32-bit wrap (0xFFFF_FFE2 -> 0x0000_0006 cross-stream & intra-stream)
  aes67_tx_en = 1'b1;
  arm_cfg(4'b1111, 4'b1010);
  @(posedge clk);
  while (!(act_en_out == 4'b1111 && !tx_active_a && !tx_active_b && !dut_a67.s_pend && dut_a67.p_phase == 6'd46))
   @(posedge clk);
  @(negedge clk);
  ptp_off = (32'd0 - cyc_now) + 32'd16; // at p_phase==0 (+2 ticks): trig_ts = 0xFFFF_FFE2
  reset_mon_stats();
  mon_en = 1'b1;
  verify_n_frames(2, "TEST4c: 4-stream aligned across trig_ts 32-bit wrap");
  check(frame_ts[0][31] == 1'b0 && prev_ts[0][31] == 1'b0, "TEST4c: trig_ts wrapped into 0x0000_xxxx");
  stop_wire_capture();
  $display("PASS [4c] RTP trig_ts 32-bit wrap verified");

  // TEST 4d: cycles[31:0] wrap (0x0000_0000_FFFF_F800 -> 0x0000_0001_...) + gray64_dec check
  poke_guard = 1'b1;
  @(negedge aud);
  while (!(dut_mt.dbl_aud == 1'b0 && dut_mt.phase == 10'd64)) @(negedge aud);
  dut_mt.phys_sample = 32'h0040_0100;
  dut_mt.cycles      = {22'd0, 32'h003f_fffe, dut_mt.phase}; // cycles[31:0] wraps in 2 samples
  dut_mt.cyc_sample  = 32'h003f_fffe;
  wait_ticks(2);
  poke_guard = 1'b0;
  wait_ticks(6);
  @(posedge clk);
  while (!(dut_mt.dbl_aud == 1'b0 && dut_mt.phase >= 10'd100 && dut_mt.phase <= 10'd200)) @(posedge clk);
  gray_snap <= gray64;
  @(posedge clk); @(posedge clk); @(posedge clk);
  check(gray_dec[32] == 1'b1 && gray_dec[41:10] === cyc_now,
        "TEST4d: gray64_dec matches cyc_now across cycles[31:0] wrap");
  $display("PASS [4d] cycles[31:0] wrap & gray64_dec alignment (cyc_now=0x%08x)", cyc_now);

  // TEST 4e: 44.1 / 88.2 kHz family switches (48 -> 88.2 odd N=5 -> 44.1 -> 88.2 even N=6 -> 48)
  run_2x_and_return(5, 1'b1, 11.0721);
  check_rx_offset_phases(441);
  start_wire_capture();
  verify_n_frames(2, "TEST4e: 44.1 kHz post-88.2 odd 4-stream frames");
  stop_wire_capture();
  run_2x_and_return(6, 1'b0, 10.1725);
  check_rx_offset_phases(480);
  start_wire_capture();
  verify_n_frames(2, "TEST4e: 48 kHz post-88.2 even 4-stream frames");
  stop_wire_capture();
  $display("PASS [4e] 44.1/88.2 kHz odd/even return verified");

  // TEST 5: Legacy 2x contract (cyc_now == phys_now in 2x) + mid-merge dbl_net 0->1 re-entry
  @(negedge aud);
  while (!(dut_mt.dbl_aud == 1'b0 && dut_mt.phase == 10'd64)) @(negedge aud);
  dbl_net = 1'b1;
  @(negedge aud);
  while (!(dut_mt.dbl_aud == 1'b1 && dut_mt.phase == 10'd64)) @(negedge aud);
  prev_phys_m = dut_mt.phys_sample;
  dbl_net     = 1'b0;
  while (!(dut_mt.dbl_aud == 1'b0 && dut_mt.phase == 10'd600)) @(negedge aud);
  check(dut_mt.phys_sample === prev_phys_m, "TEST5: merge_2x_to_1x keeps phys_sample monotonic without half-step");
  check(dut_mt.phase[9:0] === dut_mt.cycles[9:0], "TEST5: phase[9:0] == cycles[9:0] inside merge window");
  dbl_net = 1'b1; // re-enter 2x mid-merge
  while (!(dut_mt.dbl_aud == 1'b1 && dut_mt.phase == 10'd64)) @(negedge aud);
  check(dut_mt.phase[8:0] === dut_mt.cycles[8:0], "TEST5: 2x phase[8:0] == cycles[8:0] after mid-merge re-entry");
  check(dut_mt.cyc_sample === dut_mt.phys_sample, "TEST5: legacy 2x cyc_sample == phys_sample");
  wait_ticks(2);
  check(cyc_now === phys_now, "TEST5: legacy 2x cyc_now == phys_now");
  // Exit cleanly back to 1x
  @(negedge aud);
  while (!(dut_mt.dbl_aud == 1'b1 && dut_mt.phase == 10'd64)) @(negedge aud);
  dbl_net = 1'b0;
  while (!(dut_mt.dbl_aud == 1'b0 && dut_mt.phase == 10'd64)) @(negedge aud);
  wait_ticks(2);
  start_wire_capture();
  verify_n_frames(2, "TEST5: post mid-merge re-entry 4-stream frames");
  stop_wire_capture();
  $display("PASS [5] Legacy 2x contract & mid-merge 2x re-entry verified");

  if (errors == 0) begin
   $display("ALL 5 AES67 EPOCH ALIGNMENT TESTS PASSED");
   $finish;
  end else begin
   $fatal(1, "tb_aes67_epoch FAILED with %0d errors", errors);
  end
 end
endmodule
