// AES50 wrapper around unmodified third_party/AES50v2 (aes50_par_core + Aux UART encoder/decoder):
// - A/B symmetric 2:1 RMII + 45/78 mux with clean forward/reverse cutover (48-cycle idle IFG),
// - 4 independent 10 ms 3.072 MHz +-5% rising-edge frequency monitors (reused for remote_pair_48k),
// - Active 3.072 MHz probe clock auto-gated off by eth_seen or aes50_active,
// - 100-cycle (2 us) fast watchdog + a50_fresh_ok (>=8 good 0x46 blocks <2 ms),
// - Reads shared top-level 64x32 float32 history at phys_now-2 via 4-slot TDM + to_pcm (0 local TX RAM),
// - Monotonic 6-sample RX grid with [4, 240] candidate window & gap unanchoring,
// - Message-gated Aux TX (enc G_FIFO_AW=10, 64-cycle commit hold) and 128-cycle paced Aux RX + 512 B SPI FIFO.
module aes50_wrap(
 input        clk,
 input        aud,
 input [9:0]  phase,
 input [31:0] now,
 input [5:0]  phys_now,
 input [1:0]  primary_proto,
 input        aes50_en,
 input        aes50_port,
 input [1:0]  aes50_sys_mode,
 input        clk_src_aes50,
 input        aes50_clk_rx_en,
 input        a50a_probe_clk_en,
 input        a50b_probe_clk_en,
 input        a50_probe_pair,
 input        eth_seen_a,
 input        eth_seen_b,
 input        pll_lock_n,
 input        clk_active_aes50,
 input        ring_clearing,
 input        port_a_idle48,
 input        port_b_idle48,
 input        port_a_arb_idle,
 input        port_b_arb_idle,
 input [2:0]  ra,
 input [2:0]  rb,
 input        a_clk1_rx,
 input        a_clk2_rx,
 input        b_clk1_rx,
 input        b_clk2_rx,
 output [10:0] hist_addr,
 input         hist_req_slot,
 input         hist_valid,
 input  [23:0] hist_pcm,
 input        clr_cnt,
 input        clr_aux_rx,
 input        aux_tx_wr,
 input [7:0]  aux_tx_byte,
 input        aux_tx_commit,
 input        aux_tx_abort,
 input        aux_rx_pop,
 output reg       aes50_active,
 output reg       aes50_port_active,
 output           cutover_busy,
 output           port_a_block,
 output           port_b_block,
 output reg       flush_a,
 output reg       flush_b,
 output [2:0]     a50_rmii_tx,
 output           a_clk1_rx_nen,
 output           a_clk1_tx_en,
 output           a_clk1_tx,
 output           a_clk2_rx_nen,
 output           a_clk2_tx_en,
 output           a_clk2_tx,
 output           b_clk1_rx_nen,
 output           b_clk1_tx_en,
 output           b_clk1_tx,
 output           b_clk2_rx_nen,
 output           b_clk2_tx_en,
 output           b_clk2_tx,
 output           sel_a50_clk,
 output           a50_clk_to_pll,
 output reg       a50_play_we,
 output reg [10:0] a50_play_st,
 output reg [4:0]  a50_play_ch,
 output reg [23:0] a50_play_pcm,
 output reg        a50_p16_we,
 output reg [10:0] a50_p16_st,
 output reg [3:0]  a50_p16_ch,
 output reg [21:0] a50_p16_pcm,
 output           a50a_clk_48k,
 output           a50b_clk_48k,
 output reg       a50a_clk1_48k,
 output reg       a50a_clk2_48k,
 output reg       a50b_clk1_48k,
 output reg       a50b_clk2_48k,
 output           a50_rx_ok,
 output           a50_aes_ok,
 output           a50_tx_started,
 output reg       a50_rx_assm_sticky,
 output [7:0]     a50_fmt,
 output [7:0]     a50_user_rx,
 output           a50_fresh_ok,
 output [31:0]    fec_cnt,
 output [31:0]    err_cnt,
 output           aux_tx_busy,
 output           aux_rx_avail,
 output reg       aux_rx_ovf,
 output reg       aux_rx_gap_sticky,
 output [7:0]     aux_rx_byte,
 output [7:0]     aux_rx_cnt_sat
);
 initial begin
  aes50_active = 0; aes50_port_active = 0; flush_a = 0; flush_b = 0;
  a50_play_we = 0; a50_play_st = 0; a50_play_ch = 0; a50_play_pcm = 0;
  a50_p16_we = 0; a50_p16_st = 0; a50_p16_ch = 0; a50_p16_pcm = 0;
  a50a_clk1_48k = 0; a50a_clk2_48k = 0; a50b_clk1_48k = 0; a50b_clk2_48k = 0;
  a50_rx_assm_sticky = 0; aux_rx_ovf = 0; aux_rx_gap_sticky = 0;
 end

 // Clean forward/reverse cutover FSM (never touches shared phy_rst_n_out)
 localparam [2:0]
  CO_ETH      = 3'd0,
  CO_FWD_WAIT = 3'd1,
  CO_A50      = 3'd2,
  CO_MODE_RST = 3'd3,
  CO_REV_CLK  = 3'd4,
  CO_REV_IDLE = 3'd5,
  CO_REV_RST  = 3'd6;

 reg [2:0] co_st = CO_ETH;
 reg [1:0] mode_latched = 2'b00;
 reg [3:0] rst_cnt = 4'd0;
 reg       core_rst_req = 1'b1;
 reg       rev_tx_gate = 1'b0;

 wire [1:0] eff_mode_req      = (aes50_sys_mode == 2'b01) ? 2'b01 : 2'b00;
 wire       sel_port_idle     = aes50_port_active ? port_b_idle48   : port_a_idle48;
 wire       sel_port_arb_idle = aes50_port_active ? port_b_arb_idle : port_a_arb_idle;

 assign cutover_busy = (co_st != CO_ETH) && (co_st != CO_A50);
 assign port_a_block = ((co_st != CO_ETH) && !aes50_port_active) || ((co_st == CO_ETH) && aes50_en && !aes50_port);
 assign port_b_block = ((co_st != CO_ETH) &&  aes50_port_active) || ((co_st == CO_ETH) && aes50_en &&  aes50_port);

 // Core interface wires
 wire       core_rmii_tx_en;
 wire [1:0] core_rmii_txd;
 wire       core_clk_a_tx, core_clk_a_tx_en, core_clk_b_tx, core_clk_b_tx_en;
 wire       core_clk_to_pll;
 wire       core_sample_tick;
 wire       core_par_out_valid;
 wire [5:0] core_par_out_ch;
 wire [23:0] core_par_out_sample;
 wire       core_aux_tx_req;
 wire [5:0] core_aux_rx_count;
 wire       core_aux_rx_first, core_aux_rx_gap;
 wire [15:0] core_aux_rx_data;
 wire       core_rx_frame_err, core_rx_fec_corr, core_rx_fec_uncorr;
 wire       core_rx_block, core_rx_block_drop, core_rx_assm;
 wire [7:0] core_fmt, core_user_rx;

 assign a50_rmii_tx    = (aes50_active && !rev_tx_gate) ? {core_rmii_tx_en, core_rmii_txd} : 3'd0;
 assign a50_clk_to_pll = core_clk_to_pll;
 assign a50_fmt        = core_fmt;
 assign a50_user_rx    = core_user_rx;

 always @(posedge clk) begin
  flush_a <= 1'b0;
  flush_b <= 1'b0;

  case (co_st)
   CO_ETH: begin
    aes50_active <= 1'b0;
    core_rst_req <= 1'b1;
    rev_tx_gate  <= 1'b0;
    if (aes50_en) begin
     aes50_port_active <= aes50_port;
     mode_latched      <= eff_mode_req;
     co_st             <= CO_FWD_WAIT;
    end
   end
   CO_FWD_WAIT: begin
    if (!aes50_en) begin
     co_st <= CO_ETH;
    end else if (sel_port_idle && sel_port_arb_idle) begin
     flush_a      <= !aes50_port_active;
     flush_b      <=  aes50_port_active;
     aes50_active <= 1'b1;
     core_rst_req <= 1'b0;
     rev_tx_gate  <= 1'b0;
     co_st        <= CO_A50;
    end
   end
   CO_A50: begin
    if (!aes50_en) begin
     co_st <= CO_REV_CLK;
    end else if (eff_mode_req != mode_latched) begin
     core_rst_req <= 1'b1;
     rst_cnt      <= 4'd15;
     co_st        <= CO_MODE_RST;
    end
   end
   CO_MODE_RST: begin
    core_rst_req <= 1'b1;
    if (!aes50_en) begin
     co_st <= CO_REV_CLK;
    end else if (rst_cnt != 4'd0) begin
     rst_cnt <= rst_cnt - 4'd1;
    end else begin
     mode_latched <= eff_mode_req;
     core_rst_req <= 1'b0;
     co_st        <= CO_A50;
    end
   end
   CO_REV_CLK: begin
    if (!clk_active_aes50) begin
     co_st <= CO_REV_IDLE;
    end
   end
   CO_REV_IDLE: begin
    if (!core_rmii_tx_en) rev_tx_gate <= 1'b1;
    if (rev_tx_gate && sel_port_idle) begin
     core_rst_req <= 1'b1;
     rst_cnt      <= 4'd4;
     co_st        <= CO_REV_RST;
    end
   end
   CO_REV_RST: begin
    core_rst_req <= 1'b1;
    if (rst_cnt != 4'd0) begin
     rst_cnt <= rst_cnt - 4'd1;
    end else begin
     flush_a      <= !aes50_port_active;
     flush_b      <=  aes50_port_active;
     aes50_active <= 1'b0;
     rev_tx_gate  <= 1'b0;
     co_st        <= CO_ETH;
    end
   end
   default: co_st <= CO_ETH;
  endcase
 end

 // 45/78 pin mux & active probe clock (auto-gated off when eth_seen or aes50_active)
 wire eff_probe_a    = a50a_probe_clk_en && !eth_seen_a && !aes50_active && !cutover_busy;
 wire eff_probe_b    = a50b_probe_clk_en && !eth_seen_b && !aes50_active && !cutover_busy;
 wire probe_clk_3072 = phase[3];

 wire a_is_a50 = aes50_active && !aes50_port_active;
 wire b_is_a50 = aes50_active &&  aes50_port_active;

 assign a_clk1_rx_nen = !(a_is_a50 || aes50_clk_rx_en || eff_probe_a);
 assign a_clk2_rx_nen = a_clk1_rx_nen;
 assign b_clk1_rx_nen = !(b_is_a50 || aes50_clk_rx_en || eff_probe_b);
 assign b_clk2_rx_nen = b_clk1_rx_nen;

 assign a_clk1_tx_en = a_is_a50 ? core_clk_a_tx_en : (eff_probe_a && !a50_probe_pair);
 assign a_clk1_tx    = a_is_a50 ? core_clk_a_tx    : ((eff_probe_a && !a50_probe_pair) ? probe_clk_3072 : 1'b0);
 assign a_clk2_tx_en = a_is_a50 ? core_clk_b_tx_en : (eff_probe_a &&  a50_probe_pair);
 assign a_clk2_tx    = a_is_a50 ? core_clk_b_tx    : ((eff_probe_a &&  a50_probe_pair) ? probe_clk_3072 : 1'b0);

 assign b_clk1_tx_en = b_is_a50 ? core_clk_a_tx_en : (eff_probe_b && !a50_probe_pair);
 assign b_clk1_tx    = b_is_a50 ? core_clk_a_tx    : ((eff_probe_b && !a50_probe_pair) ? probe_clk_3072 : 1'b0);
 assign b_clk2_tx_en = b_is_a50 ? core_clk_b_tx_en : (eff_probe_b &&  a50_probe_pair);
 assign b_clk2_tx    = b_is_a50 ? core_clk_b_tx    : ((eff_probe_b &&  a50_probe_pair) ? probe_clk_3072 : 1'b0);

 wire core_clk_a_rx = aes50_port_active ? b_clk1_rx : a_clk1_rx;
 wire core_clk_b_rx = aes50_port_active ? b_clk2_rx : a_clk2_rx;
 wire [2:0] core_rx = aes50_port_active ? rb : ra;

 // 4 independent 10 ms rising-edge 3.072 MHz +-5% counters (29,184=0x7200 .. 32,256=0x7E00 edges / 10 ms)
 // Selected remote RX pair reuses the same 10 ms window after >=1 full clean post-change window completes.
 function automatic in_48k_range(input [15:0] e);
  in_48k_range = (e[15:12] == 4'h7) && (((e[11:9] >= 3'd1) && (e[11:9] <= 3'd6)) || (e[11:0] == 12'he00));
 endfunction

 (* async_reg="true" *) reg [2:0] sa1 = 0, sa2 = 0, sb1 = 0, sb2 = 0;
 reg [18:0] win_cnt = 0;
 reg [15:0] ec_a1 = 0, ec_a2 = 0, ec_b1 = 0, ec_b2 = 0;
 reg        prev_probe_pair = 0;

 wire re_a1 = (sa1[2:1] == 2'b01);
 wire re_a2 = (sa2[2:1] == 2'b01);
 wire re_b1 = (sb1[2:1] == 2'b01);
 wire re_b2 = (sb2[2:1] == 2'b01);

 assign a50a_clk_48k = (a50a_clk1_48k || a50a_clk2_48k) && !a50a_probe_clk_en;
 assign a50b_clk_48k = (a50b_clk1_48k || a50b_clk2_48k) && !a50b_probe_clk_en;

 wire rem_pair_valid = aes50_active && !core_rst_req && (core_clk_a_tx_en ^ core_clk_b_tx_en);
 wire rem_pair_is_2  = core_clk_a_tx_en; // mdix=0 -> TX on clk1, RX remote on clk2

 reg        prev_rem_pair = 0, rem_clean = 0, remote_pair_48k = 0;
 (* async_reg="true" *) reg [2:0] wd_s = 0;
 reg [6:0]  wd_cnt = 0;
 reg        a50_clk_alive_fast = 0;

 reg [3:0]  fresh_cnt = 0;
 reg [16:0] fresh_age = 0;

 assign a50_fresh_ok = aes50_active && !core_rst_req && (fresh_cnt == 4'd8) && (fresh_age != 17'd0);
 assign sel_a50_clk  = (primary_proto == 2'd2) && clk_src_aes50 && aes50_active && !cutover_busy &&
                       (mode_latched == 2'b00) && remote_pair_48k && a50_clk_alive_fast;

 wire next_a1 = in_48k_range(ec_a1);
 wire next_a2 = in_48k_range(ec_a2);
 wire next_b1 = in_48k_range(ec_b1);
 wire next_b2 = in_48k_range(ec_b2);
 wire next_rem_ok = aes50_port_active ? (rem_pair_is_2 ? next_b2 : next_b1)
                                      : (rem_pair_is_2 ? next_a2 : next_a1);

 always @(posedge clk) begin
  sa1 <= {sa1[1:0], a_clk1_rx};
  sa2 <= {sa2[1:0], a_clk2_rx};
  sb1 <= {sb1[1:0], b_clk1_rx};
  sb2 <= {sb2[1:0], b_clk2_rx};
  prev_probe_pair <= a50_probe_pair;
  prev_rem_pair   <= rem_pair_is_2;

  // Synchronous clear of all 4 frequency counters and flags on probe pair toggle
  if (a50_probe_pair != prev_probe_pair) begin
   win_cnt         <= 19'd0;
   ec_a1           <= 16'd0;
   ec_a2           <= 16'd0;
   ec_b1           <= 16'd0;
   ec_b2           <= 16'd0;
   a50a_clk1_48k   <= 1'b0;
   a50a_clk2_48k   <= 1'b0;
   a50b_clk1_48k   <= 1'b0;
   a50b_clk2_48k   <= 1'b0;
   rem_clean       <= 1'b0;
   remote_pair_48k <= 1'b0;
  end else begin
   if (!rem_pair_valid || (rem_pair_is_2 != prev_rem_pair)) begin
    rem_clean       <= 1'b0;
    remote_pair_48k <= 1'b0;
   end
   if (win_cnt == 19'd499999) begin
    win_cnt       <= 19'd0;
    a50a_clk1_48k <= next_a1;
    a50a_clk2_48k <= next_a2;
    a50b_clk1_48k <= next_b1;
    a50b_clk2_48k <= next_b2;
    ec_a1         <= 16'd0;
    ec_a2         <= 16'd0;
    ec_b1         <= 16'd0;
    ec_b2         <= 16'd0;
    if (rem_pair_valid && (rem_pair_is_2 == prev_rem_pair)) begin
     if (rem_clean) remote_pair_48k <= next_rem_ok;
     else begin rem_clean <= 1'b1; remote_pair_48k <= 1'b0; end
    end
   end else begin
    win_cnt <= win_cnt + 19'd1;
    if (re_a1 && !(&ec_a1)) ec_a1 <= ec_a1 + 16'd1;
    if (re_a2 && !(&ec_a2)) ec_a2 <= ec_a2 + 16'd1;
    if (re_b1 && !(&ec_b1)) ec_b1 <= ec_b1 + 16'd1;
    if (re_b2 && !(&ec_b2)) ec_b2 <= ec_b2 + 16'd1;
   end
  end

  // 100-cycle (2 us) fast watchdog on clk_to_pll_o
  wd_s <= {wd_s[1:0], core_clk_to_pll};
  if (!aes50_active || core_rst_req) begin
   wd_cnt             <= 7'd0;
   a50_clk_alive_fast <= 1'b0;
  end else if (wd_s[2] != wd_s[1]) begin
   wd_cnt             <= 7'd100;
   a50_clk_alive_fast <= 1'b1;
  end else if (wd_cnt != 7'd0) begin
   wd_cnt <= wd_cnt - 7'd1;
  end else begin
   a50_clk_alive_fast <= 1'b0;
  end

  // Fresh-block proof: >= 8 consecutive post-attach good 0x46 blocks, last < 2 ms ago
  if (!aes50_active || core_rst_req || !a50_rx_ok) begin
   fresh_cnt <= 4'd0;
   fresh_age <= 17'd0;
  end else begin
   if (core_rx_block && (core_fmt == 8'h46) && !core_rx_frame_err) begin
    if (fresh_cnt < 4'd8) fresh_cnt <= fresh_cnt + 4'd1;
    fresh_age <= 17'd100000;
   end else if (core_rx_frame_err || core_rx_block_drop) begin
    fresh_cnt <= 4'd0;
   end else if (fresh_age != 17'd0) begin
    fresh_age <= fresh_age - 17'd1;
   end
  end
 end

 // Saturating FEC/error counters + sticky ASSM flag
 reg [15:0] cnt_fec_corr = 0, cnt_fec_uncorr = 0, cnt_frame_err = 0, cnt_blk_drop = 0;
 assign fec_cnt = {cnt_fec_uncorr, cnt_fec_corr};
 assign err_cnt = {cnt_blk_drop, cnt_frame_err};

 always @(posedge clk) begin
  if (clr_cnt) begin
   cnt_fec_corr       <= 16'd0;
   cnt_fec_uncorr     <= 16'd0;
   cnt_frame_err      <= 16'd0;
   cnt_blk_drop       <= 16'd0;
   a50_rx_assm_sticky <= 1'b0;
  end else if (aes50_active && !core_rst_req) begin
   if (core_rx_fec_corr   && !(&cnt_fec_corr))   cnt_fec_corr   <= cnt_fec_corr   + 16'd1;
   if (core_rx_fec_uncorr && !(&cnt_fec_uncorr)) cnt_fec_uncorr <= cnt_fec_uncorr + 16'd1;
   if (core_rx_frame_err  && !(&cnt_frame_err))  cnt_frame_err  <= cnt_frame_err  + 16'd1;
   if (core_rx_block_drop && !(&cnt_blk_drop))   cnt_blk_drop   <= cnt_blk_drop   + 16'd1;
   if (core_rx_assm) a50_rx_assm_sticky <= 1'b1;
  end
 end

 // TX audio reader from shared top-level 64x32 float32 history at phys_now - 2 (0 local RAM).
 // Streams slots 0..31 on 4-slot TDM hist_valid (128 clk50 cycles << 1,042/sample), slots 32..47 zero-filled.
 reg        tx_streaming = 0, tx_armed = 0;
 reg [5:0]  tx_slot = 0, tx_row = 0;

 assign hist_addr = {tx_row, tx_slot[4:0]};
 wire        tx_is_audio   = (tx_slot < 6'd32);
 wire        tx_par_we     = tx_streaming && (tx_is_audio ? (tx_armed && hist_valid) : 1'b1);
 wire [23:0] tx_par_sample = tx_is_audio ? hist_pcm : 24'd0;

 always @(posedge clk) begin
  if (!aes50_active || core_rst_req) begin
   tx_streaming <= 1'b0;
   tx_armed     <= 1'b0;
   tx_slot      <= 6'd0;
  end else if (core_sample_tick) begin
   tx_streaming <= 1'b1;
   tx_armed     <= 1'b0;
   tx_row       <= phys_now - 6'd2;
   tx_slot      <= 6'd0;
  end else if (tx_streaming) begin
   if (tx_is_audio) begin
    if (hist_req_slot) tx_armed <= 1'b1;
    if (tx_armed && hist_valid) tx_slot <= tx_slot + 6'd1;
   end else begin
    if (tx_slot == 6'd47) tx_streaming <= 1'b0;
    else tx_slot <= tx_slot + 6'd1;
   end
  end
 end

 // RX monotonic 6-sample grid (16-bit modular math exact for <= 240-sample window & <= 60-sample gaps)
 reg        anchored = 0, blk_play_ok = 0;
 reg [15:0] a50_rx_st = 0, last_blk_now = 0;
 reg [2:0]  blk_sidx = 0;

 wire [15:0] d_now = now[15:0] - last_blk_now;
 wire        d_hi_zero = (d_now[15:6] == 10'd0);
 wire [5:0]  d6 = d_now[5:0];
 reg  [5:0]  step6;
 reg         cand_ok_pre;
 always @* begin
  step6       = 6'd6;
  cand_ok_pre = 1'b0;
  if (d_hi_zero) begin
   if (!core_aux_rx_gap && (d6 >= 6'd3) && (d6 <= 6'd9)) begin
    step6       = 6'd6;
    cand_ok_pre = 1'b1;
   end else if (core_aux_rx_gap && (d6 >= 6'd10) && (d6 <= 6'd60)) begin
    cand_ok_pre = 1'b1;
    if      (d6 <= 6'd14) step6 = 6'd12;
    else if (d6 <= 6'd20) step6 = 6'd18;
    else if (d6 <= 6'd26) step6 = 6'd24;
    else if (d6 <= 6'd32) step6 = 6'd30;
    else if (d6 <= 6'd38) step6 = 6'd36;
    else if (d6 <= 6'd44) step6 = 6'd42;
    else if (d6 <= 6'd50) step6 = 6'd48;
    else if (d6 <= 6'd56) step6 = 6'd54;
    else                  step6 = 6'd60;
   end
  end
 end
 wire [15:0] cand_st    = a50_rx_st + {10'd0, step6};
 wire [15:0] cand_ahead = cand_st - now[15:0];
 wire        cand_valid = cand_ok_pre && (cand_ahead[15:8] == 8'd0) &&
                          (cand_ahead[7:0] >= 8'd4) && (cand_ahead[7:0] <= 8'd240);

 always @(posedge clk) begin
  a50_play_we <= 1'b0;
  a50_p16_we  <= 1'b0;
  if (!aes50_active || core_rst_req || !a50_rx_ok || ring_clearing) begin
   anchored    <= 1'b0;
   blk_play_ok <= 1'b0;
   blk_sidx    <= 3'd0;
  end else begin
   if (core_rx_block) begin
    blk_sidx <= 3'd0;
    if (!anchored) begin
     a50_rx_st    <= now[15:0] + 16'd12;
     last_blk_now <= now[15:0];
     anchored     <= 1'b1;
     blk_play_ok  <= 1'b1;
    end else if (cand_valid) begin
     a50_rx_st    <= cand_st;
     last_blk_now <= now[15:0];
     blk_play_ok  <= 1'b1;
    end else begin
     anchored    <= 1'b0;
     blk_play_ok <= 1'b0;
    end
   end

   if (core_par_out_valid) begin
    if (blk_play_ok && (primary_proto == 2'd2) && (core_par_out_ch < 6'd32)) begin
     a50_play_we  <= 1'b1;
     a50_play_st  <= a50_rx_st[10:0] + {8'd0, blk_sidx};
     a50_play_ch  <= core_par_out_ch[4:0];
     a50_play_pcm <= core_par_out_sample;
    end
    if (blk_play_ok && (primary_proto == 2'd2) && (core_par_out_ch >= 6'd32) && (core_par_out_ch < 6'd48)) begin
     a50_p16_we  <= 1'b1;
     a50_p16_st  <= a50_rx_st[10:0] + {8'd0, blk_sidx};
     a50_p16_ch  <= core_par_out_ch[3:0];
     a50_p16_pcm <= core_par_out_sample[23:2];
    end
    if (core_par_out_ch == 6'd47) blk_sidx <= blk_sidx + 3'd1;
   end
  end
 end

 // Aux TX bridge: REG_AES50_AUX_TX -> aes50_uart_tx (clks_per_bit=6) -> aes50_aux_uart_enc (G_FIFO_AW=10, timeout=0)
 reg [6:0]  commit_wait = 0;
 reg [3:0]  pages_left = 0;
 reg [9:0]  tx_msg_bytes = 0;
 reg [1:0]  enc_rst_cnt = 0;
 reg        uart_tx_start = 0;
 reg [7:0]  uart_tx_data = 0;
 wire       uart_tx_busy, uart_tx_line;
 wire       enc_aux_we, enc_done, enc_ovf;
 wire [7:0] enc_aux_addr;
 wire [15:0] enc_aux_data;

 wire enc_rst   = core_rst_req || (enc_rst_cnt != 2'd0);
 wire enc_req_i = core_aux_tx_req && (commit_wait == 7'd0) && (pages_left != 4'd0);

 assign aux_tx_busy = uart_tx_busy || (commit_wait != 7'd0) || (pages_left != 4'd0) || (enc_rst_cnt != 2'd0);

 aes50_uart_tx u_aux_utx(
  .clk_i(clk),
  .clks_per_bit_i(enc_rst ? 16'd0 : 16'd6),
  .start_i(uart_tx_start),
  .data_i(uart_tx_data),
  .busy_o(uart_tx_busy),
  .tx_o(uart_tx_line)
 );

 aes50_aux_uart_enc u_aux_enc(
  .clk_i(clk),
  .rst_i(enc_rst),
  .uart_i(uart_tx_line),
  .clks_per_bit_i(enc_rst ? 16'd0 : 16'd6),
  .timeout_clks_i(24'd0),
  .fs48_i(1'b1),
  .req_i(enc_req_i),
  .req_page_i(1'b0),
  .aux_we_o(enc_aux_we),
  .aux_addr_o(enc_aux_addr),
  .aux_data_o(enc_aux_data),
  .done_o(enc_done),
  .overflow_o(enc_ovf)
 );

 always @(posedge clk) begin
  uart_tx_start <= 1'b0;
  if (enc_rst_cnt != 2'd0) enc_rst_cnt <= enc_rst_cnt - 2'd1;

  if (core_rst_req || (aux_tx_wr && aux_tx_abort)) begin
   commit_wait  <= 7'd0;
   pages_left   <= 4'd0;
   tx_msg_bytes <= 10'd0;
   if (aux_tx_wr && aux_tx_abort) enc_rst_cnt <= 2'd2;
  end else begin
   if (commit_wait != 7'd0) commit_wait <= commit_wait - 7'd1;
   if (enc_done && (pages_left != 4'd0)) begin
    pages_left <= pages_left - 4'd1;
    // Reset encoder back to delim_bit=0 after final committed page so the next message
    // always starts with a complete 11-bit opening delimiter after framer idle blocks.
    if (pages_left == 4'd1) enc_rst_cnt <= 2'd2;
   end

   if (aux_tx_wr && !aux_tx_abort) begin
    uart_tx_start <= 1'b1;
    uart_tx_data  <= aux_tx_byte;
    if (aux_tx_commit) begin
     commit_wait  <= 7'd64;
     pages_left   <= ({1'b0, tx_msg_bytes[9:6]} >= 5'd13) ? 4'd15 : (tx_msg_bytes[9:6] + 4'd2);
     tx_msg_bytes <= 10'd0;
    end else if (!(&tx_msg_bytes)) begin
     tx_msg_bytes <= tx_msg_bytes + 10'd1;
    end
   end
  end
 end

 // Aux RX bridge: 128-cycle paced word read -> aes50_aux_uart_dec (G_FIFO_AW=4) -> aes50_uart_rx -> 512 B SPI FIFO
 reg [6:0]  rx_pace = 0;
 reg        core_aux_rx_rd = 0;
 reg        rx_word_valid = 0;
 wire       dec_uart_o, dec_ovf;
 wire       urx_valid;
 wire [7:0] urx_data;

 aes50_aux_uart_dec u_aux_dec(
  .clk_i(clk),
  .rst_i(core_rst_req),
  .aux_we_i(rx_word_valid),
  .aux_data_i(core_aux_rx_data),
  .aux_start_i(rx_word_valid && core_aux_rx_first),
  .aux_resync_i(rx_word_valid && core_aux_rx_first && core_aux_rx_gap),
  .clks_per_bit_i(core_rst_req ? 16'd0 : 16'd6),
  .uart_o(dec_uart_o),
  .overflow_o(dec_ovf)
 );

 aes50_uart_rx u_aux_urx(
  .clk_i(clk),
  .rx_i(dec_uart_o),
  .clks_per_bit_i(core_rst_req ? 16'd0 : 16'd6),
  .valid_o(urx_valid),
  .data_o(urx_data)
 );

 // 512 B SPI Aux RX FIFO (1 DP16KD)
 reg [7:0] rx_fifo[0:511];
 reg [9:0] rx_wr = 0, rx_rd = 0;
 reg [7:0] rx_fifo_q = 0;
 wire [9:0] rx_cnt = rx_wr - rx_rd;
 wire rx_pop_ok = aux_rx_pop && (rx_cnt != 10'd0);
 wire [8:0] rx_rd_next = rx_pop_ok ? (rx_rd[8:0] + 9'd1) : rx_rd[8:0];

 assign aux_rx_avail   = (rx_cnt != 10'd0);
 assign aux_rx_byte    = rx_fifo_q;
 assign aux_rx_cnt_sat = (rx_cnt > 10'd255) ? 8'd255 : rx_cnt[7:0];

 always @(posedge clk) begin
  rx_fifo_q      <= rx_fifo[rx_rd_next];
  core_aux_rx_rd <= 1'b0;
  rx_word_valid  <= core_aux_rx_rd;

  if (clr_aux_rx) begin
   aux_rx_ovf        <= 1'b0;
   aux_rx_gap_sticky <= 1'b0;
  end

  if (core_rst_req) begin
   rx_pace <= 7'd0;
   rx_wr   <= 10'd0;
   rx_rd   <= 10'd0;
  end else begin
   if (dec_ovf) aux_rx_ovf <= 1'b1;

   if (core_rx_block) begin
    rx_pace <= 7'd0;
    if (core_aux_rx_gap) begin
     aux_rx_gap_sticky <= 1'b1;
     rx_rd             <= rx_wr;
    end
   end else if (core_aux_rx_count != 6'd0) begin
    if (rx_pace == 7'd0) begin
     core_aux_rx_rd <= 1'b1;
     rx_pace        <= 7'd127;
    end else begin
     rx_pace <= rx_pace - 7'd1;
    end
   end

   if (urx_valid && !(core_rx_block && core_aux_rx_gap)) begin
    if (rx_cnt >= 10'd511) begin
     aux_rx_ovf <= 1'b1;
    end else begin
     rx_fifo[rx_wr[8:0]] <= urx_data;
     rx_wr               <= rx_wr + 10'd1;
    end
   end

   if (rx_pop_ok && !(core_rx_block && core_aux_rx_gap)) begin
    rx_rd <= rx_rd + 10'd1;
   end
  end
 end

 // Unmodified third_party/AES50v2 parallel core (G_FEC_ENABLE=true, G_AUX_WORDS_PER_PAGE=48)
 aes50_par_core u_core(
  .clk50_i(clk),
  .rst_i(core_rst_req),
  .fs96_i(1'b0),
  .sys_mode_i(mode_latched),
  .rmii_crs_dv_i(core_rx[2]),
  .rmii_rxd_i(core_rx[1:0]),
  .rmii_tx_en_o(core_rmii_tx_en),
  .rmii_txd_o(core_rmii_txd),
  .phy_rst_n_o(),
  .aes50_clk_a_rx_i(core_clk_a_rx),
  .aes50_clk_a_tx_o(core_clk_a_tx),
  .aes50_clk_a_tx_en_o(core_clk_a_tx_en),
  .aes50_clk_b_rx_i(core_clk_b_rx),
  .aes50_clk_b_tx_o(core_clk_b_tx),
  .aes50_clk_b_tx_en_o(core_clk_b_tx_en),
  .clk_1024xfs_from_pll_i(aud),
  .pll_lock_n_i(pll_lock_n),
  .clk_to_pll_o(core_clk_to_pll),
  .sample_tick_o(core_sample_tick),
  .par_in_we_i(tx_par_we),
  .par_in_ch_i(tx_slot),
  .par_in_sample_i(tx_par_sample),
  .par_out_valid_o(core_par_out_valid),
  .par_out_ch_o(core_par_out_ch),
  .par_out_phase_o(),
  .par_out_sample_o(core_par_out_sample),
  .aux_tx_req_o(core_aux_tx_req),
  .aux_tx_we_i(enc_aux_we),
  .aux_tx_data_i(enc_aux_data),
  .aux_rx_count_o(core_aux_rx_count),
  .aux_rx_rd_i(core_aux_rx_rd),
  .aux_rx_first_o(core_aux_rx_first),
  .aux_rx_data_o(core_aux_rx_data),
  .aux_rx_gap_o(core_aux_rx_gap),
  .aes_ok_o(a50_aes_ok),
  .rx_ok_o(a50_rx_ok),
  .tx_started_o(a50_tx_started),
  .tx_frame_o(),
  .rx_frame_ok_o(),
  .rx_frame_err_o(core_rx_frame_err),
  .rx_frame_short_o(),
  .rx_fec_corr_o(core_rx_fec_corr),
  .rx_fec_uncorr_o(core_rx_fec_uncorr),
  .rx_block_o(core_rx_block),
  .rx_block_drop_o(core_rx_block_drop),
  .rx_assm_o(core_rx_assm),
  .fmt_valid_o(),
  .fmt_bad_o(),
  .fmt_o(core_fmt),
  .user_octet_tx_i(8'h00),
  .user_octet_rx_o(core_user_rx)
 );
endmodule
