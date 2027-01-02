module top(
 input fpgaclk,
 input PLL_OUT,
 input PLL_AUX,
 output PLL_IN,
 output PLL_nCS,
 output PLL_CCLK,
 output PLL_CDATA,
 input SPI_nCS,
 input SPI_CLK,
 input SPI_MOSI,
 output SPI_MISO,
 input MCU_PLL_nCS,
 input MCU_PA4,
 input MCU_PA2,
 output AD_MCLK,
 output AD_BCLK,
 output AD_FSYNC,
 input AD_DATA0,
 input AD_DATA1,
 input AD_DATA2,
 input AD_DATA3,
 output AD_nRESET,
 output DA_MCLK,
 output DA_BCLK,
 output DA_FSYNC,
 output DA_DATA0,
 output DA_DATA1,
 output DA_nRESET,
 output DL_MCLK,
 output DL_BCLK,
 output DL_LRCK,
 output [7:0] DL_DATA,
 output P16_A_TXP,
 output P16_A_TXM,
 output P16_B_TXP,
 output P16_B_TXM,
 output AES3_A_TXP,
 output AES3_A_TXM,
 output AES3_B_TXP,
 output AES3_B_TXM,
 output ADAT1_TX,
 output ADAT2_TX,
 output [3:0] STOCK_HI,
 output phy_rst_n_out,
 output phy_mdc_out,
 inout phy_mdio,
 output aes50a_rmii_clk_out,
 output aes50a_rmii_tx_en_out,
 output aes50a_rmii_txd_0_out,
 output aes50a_rmii_txd_1_out,
 input aes50a_rmii_crs_dv_in,
 input aes50a_rmii_rxd_0_in,
 input aes50a_rmii_rxd_1_in,
 input aes50a_rmii_rx_er_in,
 input aes50a_clk1_rx_in,
 output aes50a_clk1_rx_nen_out,
 output aes50a_clk1_tx_en_out,
 output aes50a_clk1_tx_out,
 input aes50a_clk2_rx_in,
 output aes50a_clk2_rx_nen_out,
 output aes50a_clk2_tx_en_out,
 output aes50a_clk2_tx_out,
 output aes50b_rmii_clk_out,
 output aes50b_rmii_tx_en_out,
 output aes50b_rmii_txd_0_out,
 output aes50b_rmii_txd_1_out,
 input aes50b_rmii_crs_dv_in,
 input aes50b_rmii_rxd_0_in,
 input aes50b_rmii_rxd_1_in,
 input aes50b_rmii_rx_er_in,
 input aes50b_clk1_rx_in,
 output aes50b_clk1_rx_nen_out,
 output aes50b_clk1_tx_en_out,
 output aes50b_clk1_tx_out,
 input aes50b_clk2_rx_in,
 output aes50b_clk2_rx_nen_out,
 output aes50b_clk2_tx_en_out,
 output aes50b_clk2_tx_out
);
 `include "regs.vh"

 // Stock S32/DL32 3.1 bitstream drives D2/E2/F2/E19 statically HIGH (LVCMOS33 8 mA).
 assign STOCK_HI = 4'b1111;

 wire clk_50MHz, sys, lock, done;
 wire clk = clk_50MHz;
 pll clocks(fpgaclk, sys, clk_50MHz, lock);
 cs2000 configure(clk, lock, PLL_nCS, PLL_CCLK, PLL_CDATA, done);

 // Shared PHY management (REG_PHY_MDIO): bit-banged MDIO + software reset hold.
 reg [3:0] phy_ctrl = 0;
 (* async_reg="true" *) reg [1:0] mdio_sync = 0;
 wire phy_run = done && !phy_ctrl[3];
 assign phy_rst_n_out = phy_run;
 assign phy_mdc_out   = phy_run && phy_ctrl[0];
 assign phy_mdio      = (phy_run && phy_ctrl[2]) ? phy_ctrl[1] : 1'bz;
 always @(posedge clk) mdio_sync <= {mdio_sync[0], phy_mdio};

 // All back-panel outputs (XLR, ADAT1/2, AES3 A/B, UltraNet P16 A/B) are driven by `outputs`.

 // Dual RMII pads pinned to ECP5 SIOLOGIC (bit 3 = RX_ER, bit 2 = CRS_DV, bits 1:0 = RXD)
 wire [3:0] ra, rb;
 wire [2:0] ta, tb;
 pads ioa(clk,
  {aes50a_rmii_rx_er_in, aes50a_rmii_crs_dv_in, aes50a_rmii_rxd_1_in, aes50a_rmii_rxd_0_in}, ra,
  ta, {aes50a_rmii_tx_en_out, aes50a_rmii_txd_1_out, aes50a_rmii_txd_0_out},
  aes50a_rmii_clk_out);
 pads iob(clk,
  {aes50b_rmii_rx_er_in, aes50b_rmii_crs_dv_in, aes50b_rmii_rxd_1_in, aes50b_rmii_rxd_0_in}, rb,
  tb, {aes50b_rmii_tx_en_out, aes50b_rmii_txd_1_out, aes50b_rmii_txd_0_out},
  aes50b_rmii_clk_out);

 // Audio-domain 64-bit time base + ST_LOAD + monotonic phys_sample
 reg load_req = 0;
 reg [63:0] load_tick = 0;
 reg [31:0] load_val = 0;
 reg        rate_dbl = 0, rate_44k1 = 0;
 wire [9:0]  phase;
 wire [31:0] local_st, phys_sample, now, phys_now, cyc_now;
 wire        tick, beat, st_jam, dbl_aud, r44_aud;
 wire [63:0] gray64;

 media_time media(
  PLL_OUT, clk, rate_dbl, rate_44k1, load_req, load_tick, load_val,
  phase, local_st, phys_sample, now, phys_now, tick, beat, st_jam, gray64, dbl_aud, r44_aud,
  cyc_now
 );

 // TDM8 converter clocks (MCLK = BCLK = 256*Fs: 12.288/11.2896 MHz 1x, 24.576/22.5792 MHz 2x)
 // Registered lookahead from phase[1:0] preserves exact zero-cycle phase alignment with phase[1]/phase[0]
 // while eliminating combinational mux glitches and minimizing clock-to-out skew.
 wire conv_clk_next = dbl_aud ? ~phase[0] : (phase[1] ^ phase[0]);
 (* keep = "true" *) reg ad_bclk_q = 0, ad_mclk_q = 0, da_bclk_q = 0, da_mclk_q = 0;
 reg fs = 0;
 always @(posedge PLL_OUT) begin
  ad_bclk_q <= conv_clk_next;
  ad_mclk_q <= conv_clk_next;
  da_bclk_q <= conv_clk_next;
  da_mclk_q <= conv_clk_next;
  if (dbl_aud ? (phase == 10'd509) : (phase == 10'd1019)) fs <= 1'b1;
  if (dbl_aud ? (phase == 10'd253) : (phase == 10'd507))  fs <= 1'b0;
 end
 assign AD_BCLK  = ad_bclk_q;
 assign AD_MCLK  = ad_mclk_q;
 assign DA_BCLK  = da_bclk_q;
 assign DA_MCLK  = da_mclk_q;
 assign AD_FSYNC = fs;
 assign DA_FSYNC = fs;

 // 100 MHz oversampled SPI slave bridged cleanly into 50 MHz net domain
 wire [14:0] rd_addr, wr_addr;
 wire [31:0] wd;
 wire        wr, tick_latch;
 reg  [31:0] rd = 0;
 spi_port bus(sys, clk, SPI_nCS, SPI_CLK, SPI_MOSI, SPI_MISO,
  rd_addr, rd, wr, wr_addr, wd, tick_latch);

 // Shared 6-cycle Gray64 -> binary64 decoder serving BOTH REG_TICK_LO/HI and egress SFD REG_TX_TS_LO/HI
 reg [63:0] gdec_reg = 0, tick_hold = 0, tx_ts_hold = 0, tick_bin = 0, tx_ts_bin = 0;
 wire [63:0] gdec_bin;
 gray64_dec gdec(clk, gdec_reg, gdec_bin);
 reg [2:0]  gdec_step = 0;
 reg        gdec_is_tx = 0, tick_pend = 0, tx_ts_pend = 0;
 reg        tx_ts_valid = 0, tx_ts_port = 0;
 wire [31:0] tick_lo_latch = tick_bin[31:0];
 wire [31:0] tick_hi_latch = tick_bin[63:32];
 wire [31:0] tx_ts_lo      = tx_ts_bin[31:0];
 wire [31:0] tx_ts_hi      = tx_ts_bin[63:32];

 // Control registers
 reg [7:0]  ctrl = 8'h50; // default: Port A TX/RX enabled, beacon off, codec reset held
 reg [47:0] mac = 0;
 reg [31:0] step = NCO_STEP_NOMINAL;
 reg [31:0] trans_state = 0, trans_value = 0;
 reg [31:0] shadow_token = 0, active_token = 0, prev_token = 0;
 reg [31:0] act_st = 0;
 reg        act_armed = 0, act_now = 0, act_apply_a67 = 0, active_bank = 0, swap_pulse = 0;
 reg [15:0] swap_count = 0;
 reg        nreq = 0, greq = 0, gain_staged = 0, sreq = 0;
 reg [4:0]  gain_index = 0;
 reg [23:0] goal = 24'd1048576, delta = 0, shadow_gain = 24'd1048576;
 reg        arm_b0_req = 0, arm_b1_req = 0;
 reg [15:0] exec_t0 = 0, exec_t1 = 0;

 // REG_TRI_CTRL (0x0040, reset 0 defaults to SoundGrid mode)
 reg [1:0]  primary_proto = 2'd0;
 reg        aes50_en = 0, aes67_tx_en = 0, switch_fwd_en = 0, clk_src_aes50 = 0;
 reg [1:0]  aes50_sys_mode = 2'd0;
 reg        ip_ctrl_rx_en = 0, aes50_clk_rx_en = 0, aes50_port = 0;
 reg        fade_out = 0, dig_mute = 0, in_mute = 0, pll_aux_inv = 0;
 reg        a50a_probe_clk_en = 0, a50b_probe_clk_en = 0, a50_probe_pair = 0;
 reg        sg_rx_mask_a = 0, sg_rx_mask_b = 0;

 // AES67 TX config registers
 reg [7:0]  aes67_tx_sh = 0;
 reg [31:0] aes67_src_ip = 0, aes67_tx_mcast = 0, aes67_tx_ptp_off = 0, aes67_rx_pt = 0;
 reg [7:0]  aes67_tx_rtp_pt = 8'd98;
 reg [15:0] aes67_tx_udp_dport = 16'd5004;

 // PLL lock polarity + sticky unlock
 (* async_reg="true" *) reg [1:0] aux = 0;
 wire pll_lock_n = aux[1] ^ pll_aux_inv;
 wire pll_locked = !pll_lock_n;
 reg  pll_unlock_sticky = 0;

 // NCO + glitch-free AES50 PLL_IN reference mux
 wire nco_ref, sel_a50_clk, a50_clk_to_pll, clk_active_aes50_sys;
 nco osc(sys, nreq, step, nco_ref);
 pll_ref_mux refmux(sys, nco_ref, a50_clk_to_pll, sel_a50_clk, PLL_IN, clk_active_aes50_sys);
 reg clk_active_aes50 = 0;
 always @(posedge clk) clk_active_aes50 <= clk_active_aes50_sys;

 // SMART_CLR one-cycle pulses
 wire smart_clr_wr = wr && (wr_addr == REG_SMART_CLR);
 wire clr_flap       = smart_clr_wr && wd[0];
 wire clr_dup_bcast  = smart_clr_wr && wd[1];
 wire clr_a50_cnt    = smart_clr_wr && wd[2];
 wire clr_tx_ts      = smart_clr_wr && wd[3];
 wire clr_aux_rx     = smart_clr_wr && wd[4];
 wire clr_tx_aborted = smart_clr_wr && wd[5];
 wire clr_bcast_tbl  = smart_clr_wr && wd[6];
 wire clr_probe_echo = smart_clr_wr && wd[7];
 wire clr_eth_seen_a = smart_clr_wr && wd[8];
 wire clr_eth_seen_b = smart_clr_wr && wd[9];
 wire clr_a50_cand   = smart_clr_wr && wd[10];
 wire clr_pll_unlock = smart_clr_wr && wd[11];

 // Forward wires for AES50 wrapper & switch
 wire aes50_active, aes50_port_active, cutover_busy;
 wire port_a_block, port_b_block, flush_a, flush_b;
 wire [2:0] a50_rmii_tx;
 wire a50_play_we;
 wire [10:0] a50_play_st;
 wire [4:0]  a50_play_ch;
 wire [23:0] a50_play_pcm;
 wire        a50_p16_we;
 wire [10:0] a50_p16_st;
 wire [3:0]  a50_p16_ch;
 wire [21:0] a50_p16_pcm;
 wire a50a_clk_48k, a50b_clk_48k, a50a_clk1_48k, a50a_clk2_48k, a50b_clk1_48k, a50b_clk2_48k;
 wire a50_rx_ok, a50_aes_ok, a50_tx_started, a50_rx_assm_sticky, a50_fresh_ok;
 wire [7:0] a50_fmt, a50_user_rx, aux_rx_byte, aux_rx_cnt_sat;
 wire [31:0] a50_fec_cnt, a50_err_cnt;
 wire aux_tx_busy, aux_rx_avail, aux_rx_ovf, aux_rx_gap_sticky;

 wire porta_aes50_owned = (aes50_en && !aes50_port) || (aes50_active && !aes50_port_active);
 wire portb_aes50_owned = (aes50_en &&  aes50_port) || (aes50_active &&  aes50_port_active);
 wire port_a_eth_rx_en  = ctrl[6] && !(aes50_active && !aes50_port_active);
 wire port_b_eth_rx_en  = ctrl[7] && !(aes50_active &&  aes50_port_active);
 wire port_a_eth_tx_ok  = ctrl[4] && !porta_aes50_owned && !port_a_block;
 wire port_b_eth_tx_ok  = ctrl[5] && !portb_aes50_owned && !port_b_block;

 // Shared 256 x 32 x 36-bit playback ring (16 DP16KD) + 8192-cycle hardware clear sweep
 reg ring_clearing = 0;
 reg [12:0] clr_idx = 0;
 wire ring_clear_trig = (wr && (wr_addr == REG_TRI_CTRL) && wd[12]) || st_jam;

 // Dual-port RX classifier & 8 KiB control byte ring
 wire rx_write_play;
 wire [10:0] rx_play_at;
 wire [31:0] rx_incoming;
 wire [4:0]  rx_dest;
 wire        fill_valid;
 wire [15:0] fill_err, rx_ctrl_status;
 wire [31:0] rx_ts_lo, rx_ts_hi;
 wire [31:0] bad_a, bad_b, drop_a, drop_b, rejected, accepted, ctrl_drops;
 wire [31:0] aes67_rx_pkts, aes67_rx_drop;
 wire [7:0]  ctrl_rx_byte;
 wire dup_bcast_alert, probe_echo_lock, eth_seen_a, eth_seen_b, a50_cand_a, a50_cand_b, rx_bank_busy;
 wire [7:0] bcast_uniq_a, bcast_uniq_b;
 wire ing_ok_a, ing_ok_b, ing_is_a50_a, ing_is_a50_b;
 wire [47:0] ing_src_a, ing_src_b;
 wire sw_sof_a, sw_we_a, sw_eof_ok_a, sw_eof_bad_a, sw_l2_blk_a, sw_storm_a;
 wire sw_sof_b, sw_we_b, sw_eof_ok_b, sw_eof_bad_b, sw_l2_blk_b, sw_storm_b;
 wire [7:0] sw_byte_a, sw_byte_b;

 wire rx_cfg_wr    = wr && (wr_addr[14:7] == 8'h03); // 0x0180..0x01FF
 wire a67_wr_hit   = (wr_addr[14:4] == 11'h005 && wr_addr[3]) || (wr_addr[14:2] == 13'h0018);
 wire a67_rd_hit   = (rd_addr[14:4] == 11'h005 && rd_addr[3]) || (rd_addr[14:2] == 13'h0018);
 wire a67_rx_wr    = wr && a67_wr_hit;
 wire [3:0] a67_rx_waddr = wr_addr[3:0] - 4'd8; // 0x58..0x5F -> 0..7, 0x60..0x63 -> 8..11
 wire [3:0] a67_rx_raddr = rd_addr[3:0] - 4'd8;
 wire [31:0] a67_rx_rdata;

 wire [31:0] sg_window, token_rej;
 wire sg_playing;
 receiver rx(
  clk, port_a_eth_rx_en, port_b_eth_rx_en, flush_a, flush_b, ra, rb, gray64, now,
  active_token, active_bank, swap_pulse, tick, act_armed, act_now, act_st, shadow_token, mac,
  primary_proto, ip_ctrl_rx_en, sg_rx_mask_a, sg_rx_mask_b, ring_clearing,
  clr_dup_bcast, clr_bcast_tbl, clr_probe_echo, clr_eth_seen_a, clr_eth_seen_b, clr_a50_cand,
  rx_cfg_wr, wr_addr[6:0], wd,
  aes67_rx_pt, a67_rx_wr, a67_rx_waddr, wd, a67_rx_raddr, a67_rx_rdata,
  rx_write_play, rx_play_at, rx_dest, rx_incoming,
  fill_valid, fill_err,
  bad_a, bad_b, drop_a, drop_b, rejected, sg_window, token_rej, sg_playing, accepted, aes67_rx_pkts, aes67_rx_drop,
  wr && (wr_addr == REG_RX_CTRL), rd_addr[10:0], ctrl_rx_byte,
  rx_ctrl_status, rx_ts_lo, rx_ts_hi, ctrl_drops,
  dup_bcast_alert, probe_echo_lock, eth_seen_a, eth_seen_b, a50_cand_a, a50_cand_b,
  bcast_uniq_a, bcast_uniq_b, rx_bank_busy,
  ing_ok_a, ing_ok_b, ing_src_a, ing_src_b, ing_is_a50_a, ing_is_a50_b,
  sw_sof_a, sw_we_a, sw_byte_a, sw_eof_ok_a, sw_eof_bad_a, sw_l2_blk_a, sw_storm_a,
  sw_sof_b, sw_we_b, sw_byte_b, sw_eof_ok_b, sw_eof_bad_b, sw_l2_blk_b, sw_storm_b
 );

 // Shared playback ring write mux (Priority: clear sweep > active primary audio > row retire)
 wire write_play       = !ring_clearing && ((primary_proto == 2'd2) ? a50_play_we : rx_write_play);
 wire [10:0] play_at   = (primary_proto == 2'd2) ? a50_play_st : rx_play_at;
 wire [4:0]  dest      = (primary_proto == 2'd2) ? a50_play_ch : rx_dest;
 wire [31:0] incoming  = (primary_proto == 2'd2) ? {8'd0, a50_play_pcm} : rx_incoming;

 reg [35:0] ring[0:8191];
 reg [35:0] played = 0;
 integer ri;
 initial for (ri = 0; ri < 2048; ri = ri + 1) begin
  ring[ri] = 0; ring[ri + 2048] = 0; ring[ri + 4096] = 0; ring[ri + 6144] = 0;
 end
 reg [5:0] retire = 6'd32;
 reg [7:0] row = 0;
 wire [4:0] ch;
 wire [12:0] wa = ring_clearing ? clr_idx
                : (write_play ? {play_at[7:0], dest} : {row, retire[4:0]});

 always @(posedge clk) begin
  if (ring_clear_trig) begin
   ring_clearing <= 1'b1;
   clr_idx       <= 13'd0;
  end else if (ring_clearing) begin
   if (clr_idx == 13'd8191) ring_clearing <= 1'b0;
   else clr_idx <= clr_idx + 13'd1;
  end

  if (tick) begin row <= now[7:0] - 8'd1; retire <= 0; end
  else if (!ring_clearing && !write_play && !retire[5]) retire <= retire + 6'd1;

  if (ring_clearing || write_play || !retire[5])
   ring[wa] <= (!ring_clearing && write_play) ? {1'b1, play_at[10:8], incoming} : 36'd0;
 end

 (* async_reg="true" *) reg [1:0] clr_aud_sync = 0;
 always @(posedge PLL_OUT) begin
  clr_aud_sync <= {clr_aud_sync[0], ring_clearing};
  played       <= ring[{local_st[7:0], ch}];
 end
 wire play_valid = !clr_aud_sync[1] && played[35] && (played[34:32] == local_st[10:8]);

 // Dedicated 128 x 16 x 27-bit AES50 UltraNet side ring (3 DP16KD) for RX channels 32..47.
 (* ram_style = "block" *) reg [26:0] p16_ring[0:2047];
 reg [26:0] p16_played_a = 0, p16_played_b = 0;
 reg [4:0]  p16_ret = 5'd16;
 reg [6:0]  p16_row = 0;
 wire [2:0] p16_rd_ch;
 wire [10:0] p16_ahead = a50_p16_st - now[10:0];
 wire p16_wr_ok = !ring_clearing && a50_p16_we && (p16_ahead < 11'd120);
 wire p16_clr_hit = ring_clearing && (clr_idx < 13'd2048);
 wire [10:0] p16_wa = p16_clr_hit ? clr_idx[10:0]
                    : (p16_wr_ok ? {a50_p16_st[6:0], a50_p16_ch} : {p16_row, p16_ret[3:0]});

 always @(posedge clk) begin
  if (tick) begin p16_row <= now[6:0] - 7'd1; p16_ret <= 5'd0; end
  else if (!ring_clearing && !p16_wr_ok && !p16_ret[4]) p16_ret <= p16_ret + 5'd1;

  if (p16_clr_hit || p16_wr_ok || !p16_ret[4])
   p16_ring[p16_wa] <= (!ring_clearing && p16_wr_ok) ? {1'b1, a50_p16_st[10:7], a50_p16_pcm} : 27'd0;
 end

 // Fetch P16 A (ch 32..39) on phase[1:0]==0 and P16 B (ch 40..47) on phase[1:0]==1 into 2 regs.
 // Note: single read port multiplexed per phase[0]; both settle well before ultranet_tx bc==3.
 reg [26:0] p16_q = 0;
 wire p16_q_ok = !clr_aud_sync[1] && p16_q[26] && (p16_q[25:22] == local_st[10:7]);
 always @(posedge PLL_OUT) begin
  p16_q <= p16_ring[{local_st[6:0], phase[0], p16_rd_ch}];
  if (!phase[0]) p16_played_b <= p16_q_ok ? p16_q : 27'd0;
  else           p16_played_a <= p16_q_ok ? p16_q : 27'd0;
 end

 wire is_aes50 = (primary_proto == 2'd2);

 // Audio engine and back-panel digital outputs.
 wire [23:0] meter, rendered, tx_pcm24;
 wire        snap_ack, tx_we, out_we, mute_aud;
 wire        arm_b0_ack, arm_b1_ack, pend_b0_aud, pend_b1_aud;
 wire [31:0] fp, misses;
 (* async_reg="true" *) reg [1:0] enable = 0, ack = 0;
 (* async_reg="true" *) reg [1:0] ab0_ack_s = 0, ab1_ack_s = 0, pb0_s = 0, pb1_s = 0;
 reg codecs = 0;
 always @(posedge clk) codecs <= ctrl[3] && done;
 always @(posedge PLL_OUT) enable <= {enable[0], codecs};
 assign AD_nRESET = enable[1];
 assign DA_nRESET = enable[1];

 wire pending_b0_stat = (arm_b0_req != ab0_ack_s[1]) || pb0_s[1];
 wire pending_b1_stat = (arm_b1_req != ab1_ack_s[1]) || pb1_s[1];

 engine audio(
  PLL_OUT, clk, phase, dbl_aud, {AD_DATA3, AD_DATA2, AD_DATA1, AD_DATA0}, phys_sample, enable[1],
  (primary_proto != 2'd0), is_aes50, sg_playing || (primary_proto != 0), fade_out, dig_mute, in_mute,
  played[31:0], play_valid && enable[1],
  greq, gain_staged, gain_index, goal, delta,
  arm_b0_req, exec_t0, arm_b1_req, exec_t1,
  arm_b0_ack, arm_b1_ack, pend_b0_aud, pend_b1_aud,
  sreq, rd_addr[6:0], meter, snap_ack,
  ch, fp, tx_pcm24, tx_we, out_we, rendered, mute_aud, misses
 );

 outputs back(
  PLL_OUT, phase, dbl_aud, r44_aud, phys_sample[0], out_we, ch, rendered,
  is_aes50, mute_aud || !enable[1], p16_played_a[21:0], p16_played_b[21:0], p16_rd_ch,
  {DA_DATA1, DA_DATA0}, ADAT1_TX, ADAT2_TX, AES3_A_TXP, AES3_B_TXP,
  P16_A_TXP, P16_A_TXM, P16_B_TXP, P16_B_TXM
 );
 dl32_dac dl_dac(
  PLL_OUT, phase, dbl_aud, mute_aud || !enable[1], out_we, ch, rendered,
  DL_MCLK, DL_BCLK, DL_LRCK, DL_DATA
 );
 assign AES3_A_TXM = ~AES3_A_TXP;
 assign AES3_B_TXM = ~AES3_B_TXP;

 // Unified 64 x 32 x 32-bit float32 input history buffer (4 DP16KD) + fixed 4-slot TDM reader + shared to_pcm.
 // Clients: slot 0=porta (SG), slot 1=portb (SG), slot 2=a67tx (PCM24), slot 3=aes50 (PCM24).
 reg [31:0] hist_ram[0:2047];
 always @(posedge PLL_OUT) if (tx_we) hist_ram[{phys_sample[5:0], ch}] <= fp;

 wire [10:0] hist_addr_a, hist_addr_b, hist_addr_a67, hist_addr_a50;
 reg  [1:0]  tdm_slot = 0, tdm_slot_d = 0;
 reg  [31:0] hist_q = 0;
 wire [10:0] hist_raddr = (tdm_slot == 2'd0) ? hist_addr_a
                        : (tdm_slot == 2'd1) ? hist_addr_b
                        : (tdm_slot == 2'd2) ? hist_addr_a67
                        :                      hist_addr_a50;
 always @(posedge clk) begin
  tdm_slot   <= tdm_slot + 2'd1;
  tdm_slot_d <= tdm_slot;
  hist_q     <= hist_ram[hist_raddr];
 end
 wire [23:0] hist_pcm_q;
 to_pcm hist_conv(hist_q, hist_pcm_q);

 // 2-port hardware bridge + unified 3-breaker hardware kill (reuses rx.sv ingress byte stream)
 wire sw_flap_alert, sw_idle;
 wire [31:0] sw_bcast_drops;
 wire eff_switch_fwd_en = switch_fwd_en && !aes50_en && !aes50_active &&
                          !sw_flap_alert && !dup_bcast_alert && !probe_echo_lock;
 wire sw_ab_req, sw_ab_active, sw_ba_req, sw_ba_active;
 wire [2:0] sw_ab_tx, sw_ba_tx;
 wire sw_ab_grant, sw_ba_grant;

 switch_bridge sw(
  clk, eff_switch_fwd_en, flush_a, flush_b, mac,
  sw_sof_a, sw_we_a, sw_byte_a, sw_eof_ok_a, sw_eof_bad_a, sw_l2_blk_a, sw_storm_a,
  sw_sof_b, sw_we_b, sw_byte_b, sw_eof_ok_b, sw_eof_bad_b, sw_l2_blk_b, sw_storm_b,
  ing_ok_a, ing_ok_b, ing_src_a, ing_src_b, ing_is_a50_a, ing_is_a50_b,
  clr_flap,
  sw_ab_req, sw_ab_grant, sw_ab_active, sw_ab_tx,
  sw_ba_req, sw_ba_grant, sw_ba_active, sw_ba_tx,
  sw_bcast_drops, sw_flap_alert, sw_idle
 );

 // AES67 TX engine (4 x 8ch 1 ms L24, staggered, reads shared hist_ram via TDM slot 2)
 wire a67_req_a, a67_req_b, a67_act_a, a67_act_b;
 wire a67_grant_a, a67_grant_b;
 wire [2:0] a67_tx_a, a67_tx_b;
 wire [3:0] a67_act_en, a67_act_port;
 wire [31:0] aes67_tx_pkts;

 aes67_tx a67tx(
  clk, aes67_tx_en, tick, phys_now, mac,
  port_a_eth_tx_ok, port_b_eth_tx_ok,
  swap_pulse, act_apply_a67, aes67_tx_sh[3:0], aes67_tx_sh[7:4],
  wr && (wr_addr == REG_AES67_TX_CFG), wd[3:0], wd[7:4],
  aes67_tx_rtp_pt, aes67_tx_udp_dport, aes67_src_ip, aes67_tx_mcast, aes67_tx_ptp_off,
  hist_addr_a67, (tdm_slot_d == 2'd2), hist_pcm_q,
  a67_grant_a, a67_grant_b,
  a67_req_a, a67_req_b, a67_act_a, a67_act_b, a67_tx_a, a67_tx_b,
  a67_act_en, a67_act_port, aes67_tx_pkts,
  cyc_now
 );

 // Shared control TX buffer + busy-safe REG_TX_CTRL + egress SFD timestamping
 reg [7:0]  ctrl_ram[0:2047];
 reg [7:0]  cb = 0;
 reg        sending = 0, tx_started = 0, tx_aborted = 0;
 reg        tx_link = 0, tx_patch_en = 0, tx_ts_armed = 0;
 reg [10:0] tx_bytes = 0, tx_patch_off = 0;
 wire [10:0] ia, ib;
 wire finish_a, finish_b, sfd_a, sfd_b;
 wire sg_req_a, ctrl_req_a, tx_act_a, tx_bb_a;
 wire sg_req_b, ctrl_req_b, tx_act_b, tx_bb_b;
 wire sg_grant_a, ctrl_grant_a, sg_grant_b, ctrl_grant_b;
 wire [2:0] sg_tx_a, sg_tx_b;
 wire [31:0] lost_a, lost_b, sent_a, sent_b;

 wire ctrl_target_ok_wd = wd[11] ? (ctrl[5] && !portb_aes50_owned) : (ctrl[4] && !porta_aes50_owned);
 wire ctrl_owner_lost   = tx_link ? (!ctrl[5] || portb_aes50_owned) : (!ctrl[4] || porta_aes50_owned);

 always @(posedge clk) begin
  if (wr && (wr_addr[14:11] == 4'd2) && !sending) ctrl_ram[wr_addr[10:0]] <= wd[7:0];
  cb <= ctrl_ram[tx_link ? ib : ia];

  if (clr_tx_aborted) tx_aborted <= 1'b0;
  if (clr_tx_ts)      tx_ts_valid <= 1'b0;

  if (finish_a || finish_b) begin
   sending     <= 1'b0;
   tx_started  <= 1'b0;
   tx_ts_armed <= 1'b0;
  end else if (sending && !tx_started) begin
   if (ctrl_grant_a || ctrl_grant_b) begin
    tx_started <= 1'b1;
   end else if (ctrl_owner_lost) begin
    sending     <= 1'b0;
    tx_aborted  <= 1'b1;
    tx_ts_armed <= 1'b0;
   end
  end

  if (wr && (wr_addr == REG_TX_CTRL) && !sending) begin
   if ((wd[10:0] >= 11'd60) && (wd[10:0] <= 11'd1518) && ctrl_target_ok_wd && !(wd[27] && tx_ts_valid)) begin
    sending      <= 1'b1;
    tx_started   <= 1'b0;
    tx_aborted   <= 1'b0;
    tx_link      <= wd[11];
    tx_bytes     <= wd[10:0];
    tx_patch_en  <= wd[15];
    tx_patch_off <= wd[26:16];
    tx_ts_armed  <= wd[27];
   end else begin
    tx_aborted   <= 1'b1;
   end
  end

  // Shared 6-cycle Gray64 decoder (serves tick_latch and egress SFD tx_ts_armed)
  if (tick_latch) begin
   tick_hold <= gray64;
   tick_pend <= 1'b1;
  end
  if (tx_ts_armed && !tx_ts_valid && (sfd_a || sfd_b)) begin
   tx_ts_hold <= gray64;
   tx_ts_port <= sfd_b;
   tx_ts_pend <= 1'b1;
  end

  if (gdec_step == 3'd0) begin
   if (tick_pend) begin
    gdec_reg   <= tick_hold;
    gdec_is_tx <= 1'b0;
    tick_pend  <= 1'b0;
    gdec_step  <= 3'd1;
   end else if (tx_ts_pend) begin
    gdec_reg   <= tx_ts_hold;
    gdec_is_tx <= 1'b1;
    tx_ts_pend <= 1'b0;
    gdec_step  <= 3'd1;
   end
  end else if (gdec_step == 3'd6) begin
   if (gdec_is_tx) begin
    tx_ts_bin   <= gdec_bin;
    tx_ts_valid <= 1'b1;
   end else begin
    tick_bin    <= gdec_bin;
   end
   gdec_step <= 3'd0;
  end else begin
   gdec_step <= gdec_step + 3'd1;
  end
 end

 wire beacon_sent_a, beacon_sent_b;
 reg  beacon_en_d = 0;
 reg  [1:0] beacon_sticky_cnt = 0;
 always @(posedge clk) begin
  beacon_en_d <= ctrl[0];
  if (!ctrl[0]) begin
   beacon_sticky_cnt <= 2'd0;
  end else if (!beacon_en_d) begin
   beacon_sticky_cnt <= (beacon_sent_a || beacon_sent_b) ? 2'd1 : 2'd2;
  end else if ((beacon_sent_a || beacon_sent_b) && (beacon_sticky_cnt != 2'd0)) begin
   beacon_sticky_cnt <= beacon_sticky_cnt - 2'd1;
  end
 end
 wire beacon_sticky_now = (ctrl[0] && !beacon_en_d) || (beacon_sticky_cnt != 2'd0);

 wire drain_a, drain_b;
 wire tx_cfg_wr = wr && (wr_addr[14:7] == 8'h02); // 0x0100..0x017F
 tx_port #(.PORT(0)) porta(
  clk, port_a_eth_tx_ok, st_jam, now, phys_now[5:0], active_token, prev_token, active_bank, swap_pulse, mac,
  tick, beat, ctrl[0], ctrl[1], ctrl[2], beacon_sticky_now, act_armed, shadow_token, act_st,
  rate_dbl, rate_44k1, trans_state, trans_value,
  tx_cfg_wr, wr_addr[6:0], wd,
  hist_addr_a, (tdm_slot_d == 2'd0), hist_q,
  sending && !tx_link && !tx_started, tx_bytes, tx_patch_en, tx_patch_off, ia, cb, finish_a, sfd_a, beacon_sent_a,
  sg_grant_a, ctrl_grant_a, sg_req_a, ctrl_req_a, tx_act_a, tx_bb_a, drain_b, drain_a,
  sg_tx_a, lost_a, sent_a
 );
 tx_port #(.PORT(1)) portb(
  clk, port_b_eth_tx_ok, st_jam, now, phys_now[5:0], active_token, prev_token, active_bank, swap_pulse, mac,
  tick, beat, ctrl[0], ctrl[1], ctrl[2], beacon_sticky_now, act_armed, shadow_token, act_st,
  rate_dbl, rate_44k1, trans_state, trans_value,
  tx_cfg_wr, wr_addr[6:0], wd,
  hist_addr_b, (tdm_slot_d == 2'd1), hist_q,
  sending &&  tx_link && !tx_started, tx_bytes, tx_patch_en, tx_patch_off, ib, cb, finish_b, sfd_b, beacon_sent_b,
  sg_grant_b, ctrl_grant_b, sg_req_b, ctrl_req_b, tx_act_b, tx_bb_b, drain_a, drain_b,
  sg_tx_b, lost_b, sent_b
 );

 // Per-port non-preempting egress arbiters (strict priority: AES67 > SG audio > MCU ctrl / bridge)
 localparam [2:0] ARB_IDLE = 3'd0, ARB_A67 = 3'd1, ARB_SG = 3'd2, ARB_CTRL = 3'd3, ARB_SW = 3'd4;
 reg [2:0] arb_a = ARB_IDLE, arb_b = ARB_IDLE;
 reg       rr_cs_a = 0, rr_cs_b = 0;
 reg [5:0] idle_cnt_a = 6'd48, idle_cnt_b = 6'd48;

 wire port_a_idle48 = !ta[2] && (idle_cnt_a == 6'd48);
 wire port_b_idle48 = !tb[2] && (idle_cnt_b == 6'd48);

 wire a_can_grant = (arb_a == ARB_IDLE) && port_a_idle48 && !porta_aes50_owned && !port_a_block;
 wire b_can_grant = (arb_b == ARB_IDLE) && port_b_idle48 && !portb_aes50_owned && !port_b_block;

 assign a67_grant_a  = a_can_grant && a67_req_a;
 assign sg_grant_a   = a_can_grant && !a67_req_a && sg_req_a;
 wire   pick_sw_a    = sw_ba_req && (!ctrl_req_a || rr_cs_a);
 assign ctrl_grant_a = a_can_grant && !a67_req_a && !sg_req_a && ctrl_req_a && !pick_sw_a;
 assign sw_ba_grant  = a_can_grant && !a67_req_a && !sg_req_a && pick_sw_a;

 assign a67_grant_b  = b_can_grant && a67_req_b;
 assign sg_grant_b   = b_can_grant && !a67_req_b && sg_req_b;
 wire   pick_sw_b    = sw_ab_req && (!ctrl_req_b || rr_cs_b);
 assign ctrl_grant_b = b_can_grant && !a67_req_b && !sg_req_b && ctrl_req_b && !pick_sw_b;
 assign sw_ab_grant  = b_can_grant && !a67_req_b && !sg_req_b && pick_sw_b;

 wire [2:0] eth_ta = (arb_a == ARB_A67)  ? a67_tx_a
                   : (arb_a == ARB_SG || arb_a == ARB_CTRL) ? sg_tx_a
                   : (arb_a == ARB_SW)   ? sw_ba_tx : 3'd0;
 wire [2:0] eth_tb = (arb_b == ARB_A67)  ? a67_tx_b
                   : (arb_b == ARB_SG || arb_b == ARB_CTRL) ? sg_tx_b
                   : (arb_b == ARB_SW)   ? sw_ab_tx : 3'd0;

 assign ta = (aes50_active && !aes50_port_active) ? a50_rmii_tx : eth_ta;
 assign tb = (aes50_active &&  aes50_port_active) ? a50_rmii_tx : eth_tb;

 // Per-port ETH frame activity counters (rising edge of RX CRS_DV or ETH TX_EN while ETH-owned)
 reg [15:0] port_act_a = 16'd0, port_act_b = 16'd0;
 reg        port_act_a_d = 1'b0, port_act_b_d = 1'b0;
 wire       port_act_a_now = !porta_aes50_owned && (ra[2] || eth_ta[2]);
 wire       port_act_b_now = !portb_aes50_owned && (rb[2] || eth_tb[2]);

 wire bridge_idle = sw_idle && (arb_a != ARB_SW) && (arb_b != ARB_SW) &&
                    (!sw_ba_req) && (!sw_ab_req);

 always @(posedge clk) begin
  port_act_a_d <= port_act_a_now;
  port_act_b_d <= port_act_b_now;
  if (port_act_a_now && !port_act_a_d) port_act_a <= port_act_a + 16'd1;
  if (port_act_b_now && !port_act_b_d) port_act_b <= port_act_b + 16'd1;
  if (ta[2]) idle_cnt_a <= 6'd0;
  else if (idle_cnt_a < 6'd48) idle_cnt_a <= idle_cnt_a + 6'd1;

  if (tb[2]) idle_cnt_b <= 6'd0;
  else if (idle_cnt_b < 6'd48) idle_cnt_b <= idle_cnt_b + 6'd1;

  case (arb_a)
   ARB_IDLE: begin
    if (a67_grant_a)       arb_a <= ARB_A67;
    else if (sg_grant_a)   arb_a <= ARB_SG;
    else if (ctrl_grant_a) begin arb_a <= ARB_CTRL; rr_cs_a <= 1'b1; end
    else if (sw_ba_grant)  begin arb_a <= ARB_SW;   rr_cs_a <= 1'b0; end
   end
   ARB_A67:  if (!a67_act_a)  arb_a <= ARB_IDLE;
   ARB_SG:   if (!tx_act_a)   arb_a <= ARB_IDLE;
   ARB_CTRL: if (!tx_act_a)   arb_a <= ARB_IDLE;
   ARB_SW:   if (!sw_ba_active) arb_a <= ARB_IDLE;
   default:  arb_a <= ARB_IDLE;
  endcase

  case (arb_b)
   ARB_IDLE: begin
    if (a67_grant_b)       arb_b <= ARB_A67;
    else if (sg_grant_b)   arb_b <= ARB_SG;
    else if (ctrl_grant_b) begin arb_b <= ARB_CTRL; rr_cs_b <= 1'b1; end
    else if (sw_ab_grant)  begin arb_b <= ARB_SW;   rr_cs_b <= 1'b0; end
   end
   ARB_A67:  if (!a67_act_b)  arb_b <= ARB_IDLE;
   ARB_SG:   if (!tx_act_b)   arb_b <= ARB_IDLE;
   ARB_CTRL: if (!tx_act_b)   arb_b <= ARB_IDLE;
   ARB_SW:   if (!sw_ab_active) arb_b <= ARB_IDLE;
   default:  arb_b <= ARB_IDLE;
  endcase
 end

 // AES50 wrapper (48 kHz only: gated off when rate_dbl || rate_44k1)
 wire non_48k = rate_dbl || rate_44k1;
 aes50_wrap aes50(
  clk, PLL_OUT, phase, now, phys_now[5:0],
  primary_proto, aes50_en && !non_48k, aes50_port, aes50_sys_mode,
  clk_src_aes50 && !non_48k, aes50_clk_rx_en && !non_48k,
  a50a_probe_clk_en && !non_48k, a50b_probe_clk_en && !non_48k, a50_probe_pair,
  eth_seen_a, eth_seen_b, pll_lock_n, clk_active_aes50, ring_clearing,
  port_a_idle48, port_b_idle48,
  (arb_a == ARB_IDLE), (arb_b == ARB_IDLE),
  ra[2:0], rb[2:0],
  aes50a_clk1_rx_in, aes50a_clk2_rx_in, aes50b_clk1_rx_in, aes50b_clk2_rx_in,
  hist_addr_a50, (tdm_slot == 2'd3), (tdm_slot_d == 2'd3), hist_pcm_q,
  clr_a50_cnt, clr_aux_rx,
  wr && (wr_addr == REG_AES50_AUX_TX), wd[7:0], wd[8], wd[9],
  wr && (wr_addr == REG_AES50_AUX_RX),
  aes50_active, aes50_port_active, cutover_busy, port_a_block, port_b_block, flush_a, flush_b,
  a50_rmii_tx,
  aes50a_clk1_rx_nen_out, aes50a_clk1_tx_en_out, aes50a_clk1_tx_out,
  aes50a_clk2_rx_nen_out, aes50a_clk2_tx_en_out, aes50a_clk2_tx_out,
  aes50b_clk1_rx_nen_out, aes50b_clk1_tx_en_out, aes50b_clk1_tx_out,
  aes50b_clk2_rx_nen_out, aes50b_clk2_tx_en_out, aes50b_clk2_tx_out,
  sel_a50_clk, a50_clk_to_pll,
  a50_play_we, a50_play_st, a50_play_ch, a50_play_pcm,
  a50_p16_we, a50_p16_st, a50_p16_ch, a50_p16_pcm,
  a50a_clk_48k, a50b_clk_48k, a50a_clk1_48k, a50a_clk2_48k, a50b_clk1_48k, a50b_clk2_48k,
  a50_rx_ok, a50_aes_ok, a50_tx_started, a50_rx_assm_sticky, a50_fmt, a50_user_rx, a50_fresh_ok,
  a50_fec_cnt, a50_err_cnt,
  aux_tx_busy, aux_rx_avail, aux_rx_ovf, aux_rx_gap_sticky, aux_rx_byte, aux_rx_cnt_sat
 );

 // Register read/write + atomic ACT_ST bank swap + 2-stage 4-group hierarchical SPI readback
 reg [31:0] miss_snap = 0;
 reg [31:0] rd_g0 = 0, rd_g1 = 0, rd_g2 = 0, rd_g3 = 0;
 reg [1:0]  rd_grp = 0;
 wire act_reached = ($signed(now - act_st) >= 0);
 wire bank_busy   = tx_bb_a || tx_bb_b || rx_bank_busy;

 wire [1:0] rd_grp_next =
  (rd_addr[14:7] == 8'h04 || rd_addr[14:11] == 4'd1 || a67_rd_hit ||
   (rd_addr[14:4] == 11'h005 && !rd_addr[3])) ? 2'd3 :
  (rd_addr[14:4] == 11'h004 && rd_addr[3:0] != 4'h9) ? 2'd2 :
  ((rd_addr >= REG_CNT_BAD_A && rd_addr <= REG_SG_TOKEN_REJ) || rd_addr == REG_SW_BCAST_DROP) ? 2'd1 :
  2'd0;

 always @(posedge clk) begin
  ack       <= {ack[0], snap_ack};
  aux       <= {aux[0], PLL_AUX};
  ab0_ack_s <= {ab0_ack_s[0], arm_b0_ack};
  ab1_ack_s <= {ab1_ack_s[0], arm_b1_ack};
  pb0_s     <= {pb0_s[0], pend_b0_aud};
  pb1_s     <= {pb1_s[0], pend_b1_aud};

  if (clr_pll_unlock) pll_unlock_sticky <= 1'b0;
  else if (done && !pll_locked) pll_unlock_sticky <= 1'b1;

  swap_pulse <= 1'b0;
  if (tick) begin
   miss_snap <= misses;
   if (act_now || (act_armed && act_reached)) begin
    active_bank  <= ~active_bank;
    prev_token   <= active_token;
    active_token <= shadow_token;
    swap_count   <= swap_count + 16'd1;
    act_now      <= 1'b0;
    act_armed    <= 1'b0;
    swap_pulse   <= 1'b1;
   end
  end
  if (swap_pulse) act_apply_a67 <= 1'b0;

  if (wr) case (wr_addr)
   REG_CTRL:         ctrl <= wd[7:0];
   REG_MAC_HI:       mac[47:16] <= wd;
   REG_MAC_LO:       mac[15:0]  <= wd[15:0];
   REG_NCO_STEP:     if ((wd >= NCO_STEP_MIN && wd <= NCO_STEP_MAX) ||
                         (wd >= NCO_STEP_44K1_MIN && wd <= NCO_STEP_44K1_MAX)) begin
                      step <= wd; nreq <= ~nreq;
                     end
   REG_ST_LOAD_TLO:  load_tick[31:0]  <= wd;
   REG_ST_LOAD_THI:  load_tick[63:32] <= wd;
   REG_ST_LOAD_VAL:  begin load_val <= wd; load_req <= ~load_req; end
   REG_BEACON_TRANS: trans_state  <= wd;
   REG_BEACON_VAL:   trans_value  <= wd;
   REG_SHADOW_TOKEN: shadow_token <= wd;
   REG_ACT_ST:       act_st       <= wd;
   REG_ACT_CTRL:     begin
    act_apply_a67 <= wd[2];
    if (wd[1]) begin act_now <= 1'b1; act_armed <= 1'b0; end
    else if (wd[0]) begin act_armed <= 1'b1; act_now <= 1'b0; end
    else begin act_armed <= 1'b0; act_now <= 1'b0; act_apply_a67 <= 1'b0; end
   end
   REG_GAIN_TARGET:  shadow_gain <= wd[23:0];
   REG_GAIN_COMMIT:  begin
    goal        <= shadow_gain;
    delta       <= wd[23:0];
    gain_index  <= wd[28:24];
    gain_staged <= wd[29];
    greq        <= ~greq;
   end
   REG_GAIN_EXEC:    begin
    if (wd[16]) begin exec_t0 <= wd[15:0]; arm_b0_req <= ~arm_b0_req; end
    if (wd[17]) begin exec_t1 <= wd[15:0]; arm_b1_req <= ~arm_b1_req; end
   end
   REG_METER_CTRL:   if (sreq == ack[1]) sreq <= ~sreq;
   REG_PHY_MDIO:     phy_ctrl <= wd[3:0];
   REG_TRI_CTRL:     begin
    primary_proto     <= (wd[1:0] == 2'd3) ? 2'd0 : wd[1:0];
    aes67_tx_en       <= wd[3];
    switch_fwd_en     <= wd[4];
    aes50_sys_mode    <= wd[7] ? 2'b00 : wd[7:6];
    ip_ctrl_rx_en     <= wd[8];
    if (!aes50_active && !cutover_busy) aes50_port <= wd[10];
    fade_out          <= wd[22];
    dig_mute          <= wd[11];
    pll_aux_inv       <= wd[13];
    a50_probe_pair    <= wd[16];
    sg_rx_mask_a      <= wd[17];
    sg_rx_mask_b      <= wd[18];
    in_mute           <= wd[19];
    // Hardware 48 kHz <-> AES50 mutual interlock:
    // - While AES50 is active/cutting over, rate stays locked to 48 kHz.
    // - Whenever non-48 kHz is selected (or active), AES50 enable/clock/probe bits are forced 0
    //   so porta/portb_aes50_owned and eff_switch_fwd_en never falsely block Ethernet.
    if (aes50_active || cutover_busy) begin
     aes50_en          <= wd[2];
     clk_src_aes50     <= wd[5];
     aes50_clk_rx_en   <= wd[9];
     a50a_probe_clk_en <= wd[14];
     a50b_probe_clk_en <= wd[15];
    end else if (wd[20] || wd[21]) begin
     rate_dbl          <= wd[20];
     rate_44k1         <= wd[21];
     aes50_en          <= 1'b0;
     clk_src_aes50     <= 1'b0;
     aes50_clk_rx_en   <= 1'b0;
     a50a_probe_clk_en <= 1'b0;
     a50b_probe_clk_en <= 1'b0;
    end else begin
     rate_dbl          <= 1'b0;
     rate_44k1         <= 1'b0;
     aes50_en          <= wd[2];
     clk_src_aes50     <= wd[5];
     aes50_clk_rx_en   <= wd[9];
     a50a_probe_clk_en <= wd[14];
     a50b_probe_clk_en <= wd[15];
    end
   end
   REG_AES67_TX_SH:      aes67_tx_sh <= wd[7:0];
   REG_AES67_SRC_IP:     aes67_src_ip <= wd;
   REG_AES67_TX_CFG:     begin aes67_tx_rtp_pt <= wd[15:8]; aes67_tx_udp_dport <= wd[31:16]; end
   REG_AES67_TX_MCAST:   aes67_tx_mcast <= wd;
   REG_AES67_TX_PTP_OFF: aes67_tx_ptp_off <= wd;
   REG_AES67_RX_PT:      aes67_rx_pt <= wd;
   default: ;
  endcase

  // Hardware safety breaker hard-kill: clear switch_fwd_en so W1C alert clear never auto-re-enables bridging
  if (sw_flap_alert || dup_bcast_alert || probe_echo_lock)
   switch_fwd_en <= 1'b0;

  // Stage 1: 4 localized registered SPI readback sub-buses
  rd_grp <= rd_grp_next;

  case (rd_addr[4:0])
   5'h00: rd_g0 <= REG_ID_MAGIC;
   5'h01: rd_g0 <= {13'd0, aux[1], lock, done, 8'd0, ctrl};
   5'h02: rd_g0 <= mac[47:16];
   5'h03: rd_g0 <= {16'd0, mac[15:0]};
   5'h04: rd_g0 <= step;
   5'h05: rd_g0 <= tick_lo_latch;
   5'h06: rd_g0 <= tick_hi_latch;
   5'h07: rd_g0 <= now;
   5'h0B: rd_g0 <= trans_state;
   5'h0C: rd_g0 <= trans_value;
   5'h0D: rd_g0 <= shadow_token;
   5'h0E: rd_g0 <= act_st;
   5'h0F: rd_g0 <= {swap_count, 14'd0, active_bank, act_armed};
   5'h12: rd_g0 <= {30'd0, ack[1], sreq};
   5'h13: rd_g0 <= {26'd0, phy_run, mdio_sync[1], phy_ctrl};
   5'h14: rd_g0 <= {16'd0, rx_ctrl_status};
   5'h15: rd_g0 <= rx_ts_lo;
   5'h16: rd_g0 <= rx_ts_hi;
   5'h17: rd_g0 <= {30'd0, tx_aborted, sending};
   5'h18: rd_g0 <= {fill_valid, 15'd0, fill_err};
   5'h19: rd_g0 <= active_token;
   default: rd_g0 <= 32'd0;
  endcase
  if (rd_addr[14:5] != 10'd0) rd_g0 <= 32'd0;

  case (rd_addr[3:0])
   4'hA: rd_g1 <= bad_a;
   4'hB: rd_g1 <= bad_b;
   4'hC: rd_g1 <= drop_a;
   4'hD: rd_g1 <= drop_b;
   4'hE: rd_g1 <= rejected;
   4'hF: rd_g1 <= accepted;
   4'h0: rd_g1 <= lost_a;
   4'h1: rd_g1 <= lost_b;
   4'h2: rd_g1 <= ctrl_drops;
   4'h3: rd_g1 <= miss_snap;
   4'h4: rd_g1 <= sg_window;
   4'h5: rd_g1 <= token_rej;
   4'h9: rd_g1 <= sw_bcast_drops;
   default: rd_g1 <= 32'd0;
  endcase

  case (rd_addr[3:0])
   4'h0: rd_g2 <= {
    9'd0, fade_out,
    rate_44k1, rate_dbl,
    in_mute, sg_rx_mask_b, sg_rx_mask_a, a50_probe_pair, a50b_probe_clk_en, a50a_probe_clk_en,
    pll_aux_inv, 1'b0, dig_mute, aes50_port, aes50_clk_rx_en, ip_ctrl_rx_en,
    aes50_sys_mode, clk_src_aes50, switch_fwd_en, aes67_tx_en, aes50_en, primary_proto
   };
   4'h1: rd_g2 <= tx_ts_lo;
   4'h2: rd_g2 <= tx_ts_hi;
   4'h3: rd_g2 <= {
    ring_clearing, clk_active_aes50, pll_locked, tx_ts_port, tx_ts_valid,
    aux_rx_ovf, aux_rx_avail, aux_tx_busy,
    a50_user_rx, a50_fmt,
    a50_rx_assm_sticky, a50_tx_started, a50_aes_ok, a50_rx_ok,
    a50b_clk_48k, a50a_clk_48k, dup_bcast_alert, sw_flap_alert
   };
   4'h5: rd_g2 <= a50_fec_cnt;
   4'h6: rd_g2 <= a50_err_cnt;
   4'h8: rd_g2 <= {14'd0, aux_rx_gap_sticky, aux_rx_avail, aux_rx_cnt_sat, aux_rx_byte};
   4'hA: rd_g2 <= REG_CAP_TRI_V1;
   4'hB: rd_g2 <= {
    cutover_busy, pll_unlock_sticky, a50_fresh_ok,
    a50_cand_b, a50_cand_a, eth_seen_b, eth_seen_a,
    bridge_idle,
    a50b_clk2_48k, a50b_clk1_48k, a50a_clk2_48k, a50a_clk1_48k,
    aes50_port_active, bank_busy, aes50_active, probe_echo_lock,
    bcast_uniq_b, bcast_uniq_a
   };
   4'hC: rd_g2 <= {14'd0, pending_b1_stat, pending_b0_stat, phys_now[15:0]};
   4'hD: rd_g2 <= {24'd0, aes67_tx_sh};
   4'hE: rd_g2 <= {port_act_b, port_act_a};
   default: rd_g2 <= 32'd0;
  endcase

  if (rd_addr[14:7] == 8'h04)      rd_g3 <= {{8{meter[23]}}, meter};
  else if (rd_addr[14:11] == 4'd1) rd_g3 <= {24'd0, ctrl_rx_byte};
  else if (a67_rd_hit)             rd_g3 <= a67_rx_rdata;
  else case (rd_addr[2:0])
   3'd0: rd_g3 <= aes67_src_ip;
   3'd1: rd_g3 <= {aes67_tx_udp_dport, aes67_tx_rtp_pt, a67_act_port, a67_act_en};
   3'd2: rd_g3 <= aes67_tx_mcast;
   3'd3: rd_g3 <= aes67_tx_pkts;
   3'd4: rd_g3 <= aes67_rx_pkts;
   3'd5: rd_g3 <= aes67_rx_drop;
   3'd6: rd_g3 <= aes67_tx_ptp_off;
   3'd7: rd_g3 <= aes67_rx_pt;
  endcase

  // Stage 2: 4:1 final SPI read mux
  case (rd_grp)
   2'd0: rd <= rd_g0;
   2'd1: rd <= rd_g1;
   2'd2: rd <= rd_g2;
   default: rd <= rd_g3;
  endcase
 end
endmodule
