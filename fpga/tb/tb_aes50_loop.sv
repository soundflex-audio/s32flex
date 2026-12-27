`timescale 1ns/1ps

// Functional models for Lattice ECP5 primitives in Icarus Verilog simulation
module EHXPLLL #(
 parameter integer CLKI_DIV = 1, CLKFB_DIV = 1,
 parameter integer CLKOP_DIV = 1, CLKOS_DIV = 1,
 parameter integer CLKOP_CPHASE = 0, CLKOS_CPHASE = 0,
 parameter integer CLKOP_FPHASE = 0, CLKOS_FPHASE = 0,
 parameter FEEDBK_PATH = "CLKOP",
 parameter CLKOP_ENABLE = "ENABLED", CLKOS_ENABLE = "ENABLED",
 parameter CLKOP_TRIM_POL = "FALLING", CLKOP_TRIM_DELAY = 0,
 parameter CLKOS_TRIM_POL = "FALLING", CLKOS_TRIM_DELAY = 0,
 parameter OUTDIVIDER_MUXA = "DIVA", OUTDIVIDER_MUXB = "DIVB",
 parameter OUTDIVIDER_MUXC = "DIVC", OUTDIVIDER_MUXD = "DIVD",
 parameter PLL_LOCK_MODE = 0,
 parameter PLLRST_ENA = "DISABLED",
 parameter INTFB_WAKE = "DISABLED",
 parameter STDBY_ENABLE = "DISABLED",
 parameter DPHASE_SOURCE = "DISABLED",
 parameter PLUW_ENABLE = "DISABLED"
)(
 input CLKI, input CLKFB, input PHASESEL1, input PHASESEL0, input PHASEDIR,
 input PHASESTEP, input PHASELOADREG, input STDBY, input PLLWAKESYNC,
 input RST, input ENCLKOP, input ENCLKOS, input ENCLKOS2, input ENCLKOS3,
 output reg CLKOP, output reg CLKOS, output CLKOS2, output CLKOS3,
 output reg LOCK, output INTLOCK, output REFCLK, output CLKINTFB
);
 initial begin CLKOP = 0; CLKOS = 0; LOCK = 0; #100 LOCK = 1; end
 always #5  CLKOP = ~CLKOP; // 100 MHz
 always @(posedge CLKOP) CLKOS <= ~CLKOS; // 50 MHz phase-aligned 2:1
 assign CLKOS2 = 0; assign CLKOS3 = 0; assign INTLOCK = LOCK; assign REFCLK = CLKI; assign CLKINTFB = CLKOP;
endmodule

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

// End-to-end zero-fake-peripheral AES50 hardware loopback testbench:
// Connects top dut Port B RMII + 45/78 RS-485 clock pairs directly to an unmodified
// peer aes50_par_core (G_FEC_ENABLE=true, G_AUX_WORDS_PER_PAGE=48) + peer Aux UART enc/dec.
module tb_aes50_loop;
 `include "regs.vh"

 reg fpgaclk = 0;
 reg pll_out = 0;
 reg pll_aux = 0; // active-low CS2000 lock when pll_aux_inv=0 => pll_lock_n=0 (locked)
 always #31.25  fpgaclk = ~fpgaclk; // 16 MHz
 always #10.1725 pll_out = ~pll_out; // ~49.152 MHz (1024 * 48 kHz)

 wire pll_in, pll_ncs, pll_cclk, pll_cdata;
 reg  spi_ncs = 1, spi_clk = 0, spi_mosi = 0;
 wire spi_miso;
 wire ad_mclk, ad_bclk, ad_fsync, ad_nrst;
 wire da_mclk, da_bclk, da_fsync, da_nrst;
 reg  [3:0] ad_data = 0;
 wire da_data0, da_data1;
 wire dl_mclk, dl_bclk, dl_lrck;
 wire [7:0] dl_data;
 wire p16_ap, p16_am, p16_bp, p16_bm;
 wire aes_ap, aes_am, aes_bp, aes_bm, adat1, adat2;
 wire phy_rst_n, phy_mdc;
 tri1 phy_mdio;

 wire a_clk, a_txen, a_txd0, a_txd1;
 wire b_clk, b_txen, b_txd0, b_txd1;
 wire a_clk1_rx_nen, a_clk1_tx_en, a_clk1_tx, a_clk2_rx_nen, a_clk2_tx_en, a_clk2_tx;
 wire b_clk1_rx_nen, b_clk1_tx_en, b_clk1_tx, b_clk2_rx_nen, b_clk2_tx_en, b_clk2_tx;

 // Peer AES50 Master signals
 reg         peer_rst = 1'b1;
 wire        peer_rmii_tx_en;
 wire [1:0]  peer_rmii_txd;
 wire        peer_clk_a_tx, peer_clk_a_tx_en, peer_clk_b_tx, peer_clk_b_tx_en;
 wire        peer_clk_to_pll, peer_sample_tick;
 wire        peer_par_out_valid, peer_par_out_phase;
 wire [5:0]  peer_par_out_ch;
 wire [23:0] peer_par_out_sample;
 wire        peer_aux_tx_req;
 wire [5:0]  peer_aux_rx_count;
 wire        peer_aux_rx_first, peer_aux_rx_gap;
 wire [15:0] peer_aux_rx_data;
 wire        peer_aes_ok, peer_rx_ok, peer_tx_started, peer_tx_frame;
 wire        peer_rx_frame_ok, peer_rx_frame_err, peer_rx_block, peer_rx_block_drop, peer_rx_assm;
 wire [7:0]  peer_fmt, peer_user_rx;

 // Fault injection controls on the physical wire between peer and dut Port B
 reg peer_disconnect    = 1'b0; // disconnect peer from RS-485 pairs (for A50-4 probe pair test)
 reg clk_force_en       = 1'b0; // force remote 45/78 clock pair stuck-high / stuck-low (A50-3)
 reg clk_force_val      = 1'b0;
 reg corrupt_rmii_en    = 1'b0; // corrupt peer->dut RMII frame body+FCS to drop AES50 blocks (A50-4)

 // Physical RS-485 pairs (crossed straight between dut Port B and peer Master)
 // Pair 1 (dut clk1 <-> peer clk_b), Pair 2 (dut clk2 <-> peer clk_a)
 wire wire_p1 = (b_clk1_tx_en ? b_clk1_tx : 1'b0) |
                ((!peer_disconnect && peer_clk_b_tx_en) ? peer_clk_b_tx : 1'b0);
 wire wire_p2_raw = (b_clk2_tx_en ? b_clk2_tx : 1'b0) |
                    ((!peer_disconnect && peer_clk_a_tx_en) ? peer_clk_a_tx : 1'b0);
 wire wire_p2 = clk_force_en ? clk_force_val : wire_p2_raw;

 wire dut_b_clk1_rx = (!b_clk1_rx_nen) ? wire_p1 : 1'b0;
 wire dut_b_clk2_rx = (!b_clk2_rx_nen) ? wire_p2 : 1'b0;

 // RMII wire peer -> dut Port B (with optional multi-bit corruption to force uncorrectable block drop)
 reg [12:0] peer_tx_cyc = 0;
 always @(posedge dut.clk) begin
  if (peer_rmii_tx_en) peer_tx_cyc <= peer_tx_cyc + 13'd1;
  else                 peer_tx_cyc <= 13'd0;
 end
 // Flip rxd during mid-frame audio payload (cycles 200..400, >2 errors per row -> uncorrectable FEC + bad FCS)
 wire [1:0] wire_peer_rxd = (corrupt_rmii_en && peer_rmii_tx_en && (peer_tx_cyc >= 13'd200) && (peer_tx_cyc <= 13'd400))
                          ? (peer_rmii_txd ^ 2'b11) : peer_rmii_txd;

 top dut(
  .fpgaclk(fpgaclk), .PLL_OUT(pll_out), .PLL_AUX(pll_aux),
  .PLL_IN(pll_in), .PLL_nCS(pll_ncs), .PLL_CCLK(pll_cclk), .PLL_CDATA(pll_cdata),
  .SPI_nCS(spi_ncs), .SPI_CLK(spi_clk), .SPI_MOSI(spi_mosi), .SPI_MISO(spi_miso),
  .MCU_PLL_nCS(1'b1), .MCU_PA4(1'b0), .MCU_PA2(1'b0),
  .AD_MCLK(ad_mclk), .AD_BCLK(ad_bclk), .AD_FSYNC(ad_fsync),
  .AD_DATA0(ad_data[0]), .AD_DATA1(ad_data[1]), .AD_DATA2(ad_data[2]), .AD_DATA3(ad_data[3]),
  .AD_nRESET(ad_nrst),
  .DA_MCLK(da_mclk), .DA_BCLK(da_bclk), .DA_FSYNC(da_fsync),
  .DA_DATA0(da_data0), .DA_DATA1(da_data1), .DA_nRESET(da_nrst),
  .DL_MCLK(dl_mclk), .DL_BCLK(dl_bclk), .DL_LRCK(dl_lrck), .DL_DATA(dl_data),
  .P16_A_TXP(p16_ap), .P16_A_TXM(p16_am), .P16_B_TXP(p16_bp), .P16_B_TXM(p16_bm),
  .AES3_A_TXP(aes_ap), .AES3_A_TXM(aes_am), .AES3_B_TXP(aes_bp), .AES3_B_TXM(aes_bm),
  .ADAT1_TX(adat1), .ADAT2_TX(adat2), .STOCK_HI(),
  .phy_rst_n_out(phy_rst_n), .phy_mdc_out(phy_mdc), .phy_mdio(phy_mdio),
  .aes50a_rmii_clk_out(a_clk), .aes50a_rmii_tx_en_out(a_txen), .aes50a_rmii_txd_0_out(a_txd0), .aes50a_rmii_txd_1_out(a_txd1),
  .aes50a_rmii_crs_dv_in(1'b0), .aes50a_rmii_rxd_0_in(1'b0), .aes50a_rmii_rxd_1_in(1'b0), .aes50a_rmii_rx_er_in(1'b0),
  .aes50a_clk1_rx_in(1'b0), .aes50a_clk1_rx_nen_out(a_clk1_rx_nen), .aes50a_clk1_tx_en_out(a_clk1_tx_en), .aes50a_clk1_tx_out(a_clk1_tx),
  .aes50a_clk2_rx_in(1'b0), .aes50a_clk2_rx_nen_out(a_clk2_rx_nen), .aes50a_clk2_tx_en_out(a_clk2_tx_en), .aes50a_clk2_tx_out(a_clk2_tx),
  .aes50b_rmii_clk_out(b_clk), .aes50b_rmii_tx_en_out(b_txen), .aes50b_rmii_txd_0_out(b_txd0), .aes50b_rmii_txd_1_out(b_txd1),
  .aes50b_rmii_crs_dv_in(peer_rmii_tx_en), .aes50b_rmii_rxd_0_in(wire_peer_rxd[0]), .aes50b_rmii_rxd_1_in(wire_peer_rxd[1]), .aes50b_rmii_rx_er_in(1'b0),
  .aes50b_clk1_rx_in(dut_b_clk1_rx), .aes50b_clk1_rx_nen_out(b_clk1_rx_nen), .aes50b_clk1_tx_en_out(b_clk1_tx_en), .aes50b_clk1_tx_out(b_clk1_tx),
  .aes50b_clk2_rx_in(dut_b_clk2_rx), .aes50b_clk2_rx_nen_out(b_clk2_rx_nen), .aes50b_clk2_tx_en_out(b_clk2_tx_en), .aes50b_clk2_tx_out(b_clk2_tx)
 );

 // Peer audio loopback feeder (feeds peer_rx_audio[0..31] back into peer TX on every sample_tick)
 reg [23:0] peer_rx_audio[0:47];
 reg        peer_rx_audio_seen = 1'b0;
 reg        peer_par_in_we = 1'b0;
 reg [5:0]  peer_par_in_ch = 6'd0;
 reg [23:0] peer_par_in_sample = 24'd0;
 reg        peer_tx_aud_busy = 1'b0;

 // Peer RX audio verifier counters
 integer peer_rx_blocks = 0;
 integer peer_ch0_31_good = 0;
 integer peer_ch0_31_bad = 0;
 integer peer_ch32_47_nonzero = 0;
 reg     peer_check_audio_en = 1'b0;

 // Peer Aux TX (real aes50_uart_tx + aes50_aux_uart_enc; reset enc when pages finish just like aes50_wrap)
 reg        peer_utx_start = 1'b0;
 reg [7:0]  peer_utx_data = 8'd0;
 wire       peer_utx_busy, peer_utx_line;
 reg        peer_aux_tx_arm = 1'b0;
 reg [3:0]  peer_aux_pages_left = 4'd0;
 reg [1:0]  peer_enc_rst_cnt = 2'd0;
 wire       peer_enc_rst = peer_rst || (peer_enc_rst_cnt != 2'd0);
 wire       peer_enc_aux_we, peer_enc_done, peer_enc_ovf;
 wire [7:0] peer_enc_aux_addr;
 wire [15:0] peer_enc_aux_data;

 aes50_uart_tx u_peer_utx(
  .clk_i(dut.clk),
  .clks_per_bit_i(peer_enc_rst ? 16'd0 : 16'd6),
  .start_i(peer_utx_start),
  .data_i(peer_utx_data),
  .busy_o(peer_utx_busy),
  .tx_o(peer_utx_line)
 );

 aes50_aux_uart_enc u_peer_enc(
  .clk_i(dut.clk),
  .rst_i(peer_enc_rst),
  .uart_i(peer_utx_line),
  .clks_per_bit_i(peer_enc_rst ? 16'd0 : 16'd6),
  .timeout_clks_i(24'd0),
  .fs48_i(1'b1),
  .req_i(peer_aux_tx_req && peer_aux_tx_arm && (peer_aux_pages_left != 4'd0)),
  .req_page_i(1'b0),
  .aux_we_o(peer_enc_aux_we),
  .aux_addr_o(peer_enc_aux_addr),
  .aux_data_o(peer_enc_aux_data),
  .done_o(peer_enc_done),
  .overflow_o(peer_enc_ovf)
 );

 always @(posedge dut.clk) begin
  if (peer_enc_rst_cnt != 2'd0) peer_enc_rst_cnt <= peer_enc_rst_cnt - 2'd1;
  if (peer_rst) begin
   peer_aux_pages_left <= 4'd0;
   peer_enc_rst_cnt    <= 2'd0;
  end else if (peer_enc_done && peer_aux_pages_left != 4'd0) begin
   peer_aux_pages_left <= peer_aux_pages_left - 4'd1;
   if (peer_aux_pages_left == 4'd1) peer_enc_rst_cnt <= 2'd2;
  end
 end

 // Peer Aux RX (128-cycle paced read -> real aes50_aux_uart_dec -> real aes50_uart_rx)
 reg [6:0]  peer_rx_pace = 7'd0;
 reg        peer_aux_rx_rd = 1'b0;
 reg        peer_rx_word_valid = 1'b0;
 wire       peer_dec_uart_o, peer_dec_ovf;
 wire       peer_urx_valid;
 wire [7:0] peer_urx_data;

 always @(posedge dut.clk) begin
  peer_aux_rx_rd     <= 1'b0;
  peer_rx_word_valid <= peer_aux_rx_rd;
  if (peer_rst) begin
   peer_rx_pace <= 7'd0;
  end else if (peer_rx_block) begin
   peer_rx_pace <= 7'd0;
  end else if (peer_aux_rx_count != 6'd0) begin
   if (peer_rx_pace == 7'd0) begin
    peer_aux_rx_rd <= 1'b1;
    peer_rx_pace   <= 7'd127;
   end else begin
    peer_rx_pace <= peer_rx_pace - 7'd1;
   end
  end
 end

 aes50_aux_uart_dec u_peer_dec(
  .clk_i(dut.clk),
  .rst_i(peer_rst),
  .aux_we_i(peer_rx_word_valid),
  .aux_data_i(peer_aux_rx_data),
  .aux_start_i(peer_rx_word_valid && peer_aux_rx_first),
  .aux_resync_i(peer_rx_word_valid && peer_aux_rx_first && peer_aux_rx_gap),
  .clks_per_bit_i(16'd6),
  .uart_o(peer_dec_uart_o),
  .overflow_o(peer_dec_ovf)
 );

 aes50_uart_rx u_peer_urx(
  .clk_i(dut.clk),
  .rx_i(peer_dec_uart_o),
  .clks_per_bit_i(16'd6),
  .valid_o(peer_urx_valid),
  .data_o(peer_urx_data)
 );

 // Unmodified peer aes50_par_core (Master, 48 kHz, G_FEC_ENABLE=true, G_AUX_WORDS_PER_PAGE=48)
 aes50_par_core peer(
  .clk50_i(dut.clk),
  .rst_i(peer_rst),
  .fs96_i(1'b0),
  .sys_mode_i(2'b01), // Master
  .rmii_crs_dv_i(b_txen),
  .rmii_rxd_i({b_txd1, b_txd0}),
  .rmii_tx_en_o(peer_rmii_tx_en),
  .rmii_txd_o(peer_rmii_txd),
  .phy_rst_n_o(),
  .aes50_clk_a_rx_i(wire_p2),
  .aes50_clk_a_tx_o(peer_clk_a_tx),
  .aes50_clk_a_tx_en_o(peer_clk_a_tx_en),
  .aes50_clk_b_rx_i(wire_p1),
  .aes50_clk_b_tx_o(peer_clk_b_tx),
  .aes50_clk_b_tx_en_o(peer_clk_b_tx_en),
  .clk_1024xfs_from_pll_i(pll_out),
  .pll_lock_n_i(1'b0),
  .clk_to_pll_o(peer_clk_to_pll),
  .sample_tick_o(peer_sample_tick),
  .par_in_we_i(peer_par_in_we),
  .par_in_ch_i(peer_par_in_ch),
  .par_in_sample_i(peer_par_in_sample),
  .par_out_valid_o(peer_par_out_valid),
  .par_out_ch_o(peer_par_out_ch),
  .par_out_phase_o(peer_par_out_phase),
  .par_out_sample_o(peer_par_out_sample),
  .aux_tx_req_o(peer_aux_tx_req),
  .aux_tx_we_i(peer_enc_aux_we),
  .aux_tx_data_i(peer_enc_aux_data),
  .aux_rx_count_o(peer_aux_rx_count),
  .aux_rx_rd_i(peer_aux_rx_rd),
  .aux_rx_first_o(peer_aux_rx_first),
  .aux_rx_data_o(peer_aux_rx_data),
  .aux_rx_gap_o(peer_aux_rx_gap),
  .aes_ok_o(peer_aes_ok),
  .rx_ok_o(peer_rx_ok),
  .tx_started_o(peer_tx_started),
  .tx_frame_o(peer_tx_frame),
  .rx_frame_ok_o(peer_rx_frame_ok),
  .rx_frame_err_o(peer_rx_frame_err),
  .rx_frame_short_o(),
  .rx_fec_corr_o(),
  .rx_fec_uncorr_o(),
  .rx_block_o(peer_rx_block),
  .rx_block_drop_o(peer_rx_block_drop),
  .rx_assm_o(peer_rx_assm),
  .fmt_valid_o(),
  .fmt_bad_o(),
  .fmt_o(peer_fmt),
  .user_octet_tx_i(8'h00),
  .user_octet_rx_o(peer_user_rx)
 );

 // TDM8 ADC & DAC behavioral models (identical to tb_integrated)
 reg [23:0] adc_val[0:31];
 reg [7:0]  tdm_bit = 0;
 reg        prev_fs = 0;
 reg [23:0] dac_cap[0:15];
 reg [23:0] dac_sr0 = 0, dac_sr1 = 0;
 reg [7:0]  dac_bit = 0;
 reg        prev_dfs = 0;

 always @(posedge ad_bclk) begin
  if (ad_fsync && !prev_fs) tdm_bit <= 0;
  else tdm_bit <= tdm_bit + 8'd1;
  prev_fs <= ad_fsync;
 end
 always @(negedge ad_bclk) begin
  #18;
  if (tdm_bit[4:0] < 5'd24) begin
   ad_data[0] <= adc_val[0  + (7 - tdm_bit[7:5])][23 - tdm_bit[4:0]];
   ad_data[1] <= adc_val[8  + (7 - tdm_bit[7:5])][23 - tdm_bit[4:0]];
   ad_data[2] <= adc_val[16 + (7 - tdm_bit[7:5])][23 - tdm_bit[4:0]];
   ad_data[3] <= adc_val[24 + (7 - tdm_bit[7:5])][23 - tdm_bit[4:0]];
  end else begin
   ad_data <= 4'b0;
  end
 end

 always @(posedge da_bclk) begin
  if (da_fsync && !prev_dfs) begin
   dac_bit <= 0;
  end else begin
   dac_sr0 <= {dac_sr0[22:0], da_data0};
   dac_sr1 <= {dac_sr1[22:0], da_data1};
   if (dac_bit[4:0] == 5'd23) begin
    dac_cap[dac_bit[7:5]]     <= {dac_sr0[22:0], da_data0};
    dac_cap[8 + dac_bit[7:5]] <= {dac_sr1[22:0], da_data1};
   end
   dac_bit <= dac_bit + 8'd1;
  end
  prev_dfs <= da_fsync;
 end

 // Peer audio capture + loopback
 integer pi;
 initial for (pi = 0; pi < 48; pi = pi + 1) peer_rx_audio[pi] = 24'd0;

 always @(posedge dut.clk) begin
  if (peer_rx_block) peer_rx_blocks <= peer_rx_blocks + 1;
  if (peer_par_out_valid) begin
   peer_rx_audio[peer_par_out_ch] <= peer_par_out_sample;
   if (peer_par_out_ch == 6'd31) peer_rx_audio_seen <= 1'b1;
   if (peer_check_audio_en) begin
    if (peer_par_out_ch < 6'd32) begin
     if (peer_par_out_sample == adc_val[peer_par_out_ch])
      peer_ch0_31_good <= peer_ch0_31_good + 1;
     else
      peer_ch0_31_bad <= peer_ch0_31_bad + 1;
    end else begin
     if (peer_par_out_sample != 24'd0)
      peer_ch32_47_nonzero <= peer_ch32_47_nonzero + 1;
    end
   end
  end

  // Feed peer TX parallel audio on every sample_tick (ch 32..47 carry distinct UltraNet test pattern)
  peer_par_in_we <= 1'b0;
  if (peer_rst) begin
   peer_tx_aud_busy <= 1'b0;
   peer_par_in_ch   <= 6'd0;
  end else if (peer_sample_tick) begin
   peer_tx_aud_busy   <= 1'b1;
   peer_par_in_we     <= 1'b1;
   peer_par_in_ch     <= 6'd0;
   peer_par_in_sample <= peer_rx_audio_seen ? peer_rx_audio[0] : 24'd0;
  end else if (peer_tx_aud_busy) begin
   if (peer_par_in_ch == 6'd47) begin
    peer_tx_aud_busy <= 1'b0;
   end else begin
    peer_par_in_we     <= 1'b1;
    peer_par_in_ch     <= peer_par_in_ch + 6'd1;
    peer_par_in_sample <= !peer_rx_audio_seen ? 24'd0
                        : (peer_par_in_ch + 6'd1 < 6'd32) ? peer_rx_audio[peer_par_in_ch + 6'd1]
                        : (24'h200000 + ({18'd0, (peer_par_in_ch + 6'd1 - 6'd32)} << 12));
   end
  end
 end

 // Peer Aux RX byte capture + wire-level Aux delimiter monitor (proves zero mid-message splits!)
 reg [7:0]  peer_aux_cap[0:511];
 integer    peer_aux_cap_len = 0;
 integer    peer_dec_bv_cnt = 0;
 reg [10:0] peer_delim_win = 11'd0;
 integer    peer_delim_mid_hits = 0;
 reg        peer_monitor_unbroken = 1'b0;

 always @(posedge dut.clk) begin
  if (peer_urx_valid) begin
   if (peer_aux_cap_len < 512) peer_aux_cap[peer_aux_cap_len] <= peer_urx_data;
   peer_aux_cap_len <= peer_aux_cap_len + 1;
  end
  if (u_peer_dec.byte_valid) peer_dec_bv_cnt <= peer_dec_bv_cnt + 1;
  // Scan raw 16-bit Aux words bit-by-bit (LSB first) for the unique 11-bit delimiter 0_111111111_0
  // Compare against u_peer_dec.byte_valid count (zero UART lag) so the closing delimiter after byte 407 is excluded.
  if (peer_rx_word_valid) begin : delim_scan
   integer b;
   reg [10:0] w;
   w = peer_delim_win;
   for (b = 0; b < 16; b = b + 1) begin
    w = {w[9:0], peer_aux_rx_data[b]};
    if (w == 11'b01111111110) begin
     if (peer_monitor_unbroken && peer_dec_bv_cnt >= 2 && peer_dec_bv_cnt < 406)
      peer_delim_mid_hits <= peer_delim_mid_hits + 1;
    end
   end
   peer_delim_win <= w;
  end
 end

 // SPI Master (realistic slow ~7.5 MHz Mode 0 -> 133 ns/bit, >7.5 us per 32-bit write, spans multiple AES50 blocks)
 task automatic spi_byte(input [7:0] tx_b, output [7:0] rx_b);
  integer k;
  begin
   rx_b = 0;
   for (k = 7; k >= 0; k = k - 1) begin
    spi_mosi = tx_b[k];
    #66;
    spi_clk = 1'b1;
    rx_b[k] = spi_miso;
    #66;
    spi_clk = 1'b0;
   end
  end
 endtask

 task automatic spi_w32(input [14:0] a, input [31:0] v);
  reg [7:0] d;
  begin
   spi_ncs = 1'b0; #120;
   spi_byte({1'b1, a[14:8]}, d);
   spi_byte(a[7:0], d);
   spi_byte(8'h00, d);
   spi_byte(v[31:24], d); spi_byte(v[23:16], d); spi_byte(v[15:8], d); spi_byte(v[7:0], d);
   #120; spi_ncs = 1'b1; #180;
  end
 endtask

 task automatic spi_r32(input [14:0] a, output [31:0] v);
  reg [7:0] d, b3, b2, b1, b0;
  begin
   spi_ncs = 1'b0; #120;
   spi_byte({1'b0, a[14:8]}, d);
   spi_byte(a[7:0], d);
   spi_byte(8'h00, d);
   spi_byte(8'h00, b3); spi_byte(8'h00, b2); spi_byte(8'h00, b1); spi_byte(8'h00, b0);
   v = {b3, b2, b1, b0};
   #120; spi_ncs = 1'b1; #180;
  end
 endtask

 // Helper: feed one byte into peer_aux_utx
 task automatic peer_send_aux_byte(input [7:0] b);
  begin
   wait (peer_utx_busy === 1'b0);
   @(posedge dut.clk);
   peer_utx_data  <= b;
   peer_utx_start <= 1'b1;
   @(posedge dut.clk);
   peer_utx_start <= 1'b0;
   @(posedge dut.clk);
   wait (peer_utx_busy === 1'b0);
  end
 endtask

 integer errors = 0;
 task automatic check(input cond, input [511:0] msg);
  begin
   if (!cond) begin
    $display("FAIL: %0s", msg);
    errors = errors + 1;
   end
  end
 endtask

 // Count PLL_IN rising edges over a window
 integer pll_in_edges = 0;
 always @(posedge pll_in) pll_in_edges <= pll_in_edges + 1;

 integer i, k, got_cnt, mismatch;
 reg [31:0] r, r2;
 reg [7:0]  msg16[0:15];
 reg [7:0]  msg408[0:407];
 reg [7:0]  peer_msg72[0:71];
 reg [7:0]  peer_msg_gap[0:199];
 reg [7:0]  peer_msg_post[0:31];
 reg [7:0]  dut_aux_rx_buf[0:255];

 // Global simulation timeout watchdog so no wait(...) can ever hang silently
 initial begin
  #25_000_000;
  $display("TIMEOUT WATCHDOG at %0t: aes50_active=%b core_rst_req=%b dut_phy_rst=%0d peer_phy_rst=%0d dut_clk_ok=%0d peer_clk_ok=%0d a50_aes_ok=%b peer_aes_ok=%b a50_rx_ok=%b peer_rx_ok=%b a50_tx_started=%b peer_tx_started=%b a50_fresh_ok=%b fresh_cnt=%0d peer_rx_blocks=%0d dut_rx_cnt=%0d aux_rx_gap=%b clk_active_a50=%b",
           $time, dut.aes50_active, dut.aes50.core_rst_req,
           dut.aes50.u_core.n697, peer.n697,
           dut.aes50.u_core.u_link.n980, peer.u_link.n980,
           dut.a50_aes_ok, peer_aes_ok, dut.a50_rx_ok, peer_rx_ok,
           dut.a50_tx_started, peer_tx_started, dut.a50_fresh_ok,
           dut.aes50.fresh_cnt, peer_rx_blocks, dut.aes50.rx_cnt,
           dut.aux_rx_gap_sticky, dut.clk_active_aes50);
  $fflush();
  $fatal(1);
 end

 initial begin
  // ECP5 flip-flops power up to 0 (GSR); initialize the unreset regs in ghdl-generated AES50v2 Verilog
  dut.aes50.u_core.u_clk.n1426 = 3'd0;
  dut.aes50.u_core.u_clk.n1435 = 3'd0;
  peer.u_clk.n1426             = 3'd0;
  peer.u_clk.n1435             = 3'd0;
  dut.aes50.u_aux_dec.n326     = 2'd0;
  dut.aes50.u_aux_dec.n324     = 1'b0;
  dut.aes50.u_aux_dec.n323     = 1'b0;
  u_peer_dec.n326              = 2'd0;
  u_peer_dec.n324              = 1'b0;
  u_peer_dec.n323              = 1'b0;
  for (i = 0; i < 32; i = i + 1) adc_val[i] = 24'h100000 + (i << 12);

  // Build test Aux payloads (including 0xFF runs to stress bit-stuffing & scrambling)
  msg16[0] = 8'h05;
  for (i = 1; i < 16; i = i + 1) msg16[i] = (i == 7) ? 8'hff : (8'h30 + i[7:0]);

  msg408[0] = 8'h10;
  for (i = 1; i < 408; i = i + 1) begin
   if ((i % 29) == 0 || (i % 29) == 1) msg408[i] = 8'hff; // 16 consecutive 1s -> forces stuffing
   else if ((i % 23) == 0)             msg408[i] = 8'h00;
   else                                msg408[i] = ((i * 37) ^ 8'h5a) & 8'hff;
  end

  // Peer -> DUT 32-ch 0x01 message (72 bytes)
  peer_msg72[0] = 8'h01;
  peer_msg72[1] = 8'h20; // 32 channels
  for (i = 2; i < 72; i = i + 1)
   peer_msg72[i] = ((i == 15) || (i == 16)) ? 8'hff : ((i * 53 + 7) & 8'hff);

  // Peer -> DUT 200-byte message interrupted mid-flight in A50-4
  peer_msg_gap[0] = 8'h10;
  for (i = 1; i < 200; i = i + 1) peer_msg_gap[i] = (8'h80 + i[7:0]);

  // Peer -> DUT 32-byte clean post-gap message in A50-4
  peer_msg_post[0] = 8'h05;
  for (i = 1; i < 32; i = i + 1) peer_msg_post[i] = (8'hc0 ^ i[7:0]);

  // Skip 20 ms CS2000 warm-up counter (same as tb_integrated.sv)
  #200;
  dut.configure.warm = 20'hffff0;
  wait (dut.done === 1'b1);
  #1000;

  // Enable codecs (AD/DA nRESET=1) + Port A/B TX/RX
  spi_w32(REG_CTRL, 32'h0000_00f8);
  // Configure DUT Port B as AES50 Slave:
  // primary_proto=2 (bits 1:0), aes50_en=1 (bit 2), clk_src_aes50=1 (bit 5),
  // aes50_sys_mode=0 (bits 7:6), aes50_port=1 (bit 10), ring_clear_req=1 (bit 12)
  spi_w32(REG_TRI_CTRL, (32'd1 << 12) | (32'd1 << 10) | (32'd1 << 5) | (32'd1 << 2) | 32'd2);
  peer_rst = 1'b0;

  // Wait until cutover attaches Port B and releases core_rst_req
  wait (dut.aes50_active === 1'b1 && dut.aes50.core_rst_req === 1'b0);
  $display("[A50] stage=cutover_done t=%0t", $time); $fflush();
  #200;
  // Fast-forward ONLY the pure power-on reset hold timers (phy_rst_cnt: 50,000 -> 16)
  @(negedge dut.clk);
  dut.aes50.u_core.n697 = 16'd16;
  peer.n697             = 16'd16;

  // Wait until BOTH cores genuinely see both RS-485 sync pairs + PLL lock (clk_ok_cnt counting!)
  wait (dut.aes50.u_core.u_link.n980 >= 20'd200 && peer.u_link.n980 >= 20'd200);
  $display("[A50] stage=clk_ok_counting t=%0t", $time); $fflush();
  // Fast-forward ONLY the 10 ms clk_ok_cnt settle timer (500,000 -> 499,980)
  @(negedge dut.clk);
  dut.aes50.u_core.u_link.n980 = 20'd499980;
  peer.u_link.n980             = 20'd499980;
  wait (dut.a50_aes_ok === 1'b1 && peer_aes_ok === 1'b1);
  $display("[A50] stage=aes_ok t=%0t", $time); $fflush();

  // Verify dut.aes50.ec_b2 is genuinely counting real 3.072 MHz remote clock edges!
  #100000; // 100 us (~307 rising edges at 3.072 MHz)
  check(dut.aes50.ec_b2 >= 16'd270 && dut.aes50.ec_b2 <= 16'd340,
        "A50-setup: dut.aes50.ec_b2 counted real 3.072 MHz remote edges on Port B Pair 2");

  // Fast-forward ONLY the two 10 ms startup windows so remote_pair_48k asserts via real in_48k_range()
  @(negedge dut.clk);
  dut.aes50.win_cnt = 19'd499990;
  repeat (20) @(negedge dut.clk);
  check(dut.aes50.rem_clean === 1'b1, "A50-setup: rem_clean asserted after 1st clean window");
  dut.aes50.ec_b2   = 16'd30720;
  dut.aes50.win_cnt = 19'd499990;
  repeat (40) @(negedge dut.clk);

  // Fast-forward peer Master's initial 42.67 ms ASSM counter so first ASSM pulse fires promptly
  @(negedge pll_out);
  peer.u_clk.n1419 = 17'h1fffc;
  $display("[A50] stage=assm_ff t=%0t ec_b2=%0d rem48k=%b sel_a50=%b clk_act=%b",
           $time, dut.aes50.ec_b2, dut.aes50.remote_pair_48k, dut.sel_a50_clk, dut.clk_active_aes50);
  $fflush();

  // Wait for real ASSM sync, TX start on both sides, then fast-forward initial 341-block ASSM frame wait
  wait (peer_tx_started === 1'b1 && dut.a50_tx_started === 1'b1);
  $display("[A50] stage=tx_started t=%0t", $time); $fflush();
  @(negedge dut.clk);
  peer.n710             = 10'd1022;
  dut.aes50.u_core.n710 = 10'd1022;
  wait (dut.a50_fresh_ok === 1'b1);
  $display("[A50] stage=fresh_ok t=%0t peer_rx_blocks=%0d", $time, peer_rx_blocks); $fflush();
  wait (peer_rx_blocks >= 4);
  $display("[A50] stage=peer_rx_blocks_ready t=%0t", $time); $fflush();
  // Allow audio to populate hist_ram -> peer -> loopback -> dut ring -> DAC fade ramp
  peer_check_audio_en = 1'b1;
  #1200000; // 1.2 ms (~9.6 AES50 blocks, ~57 audio samples -> DAC fade >= 40)
  peer_check_audio_en = 1'b0;

  // ==================== A50-1: End-to-End Audio ====================
  spi_r32(REG_SMART_STAT, r);
  spi_r32(REG_SMART_BCAST, r2);
  check(r[30] == 1'b1,  "A50-1: clk_active_aes50 == 1 (locked to peer Master 3.072 MHz)");
  check(r[29] == 1'b1,  "A50-1: pll_locked == 1");
  check(r[4]  == 1'b1 && r[5] == 1'b1 && r[6] == 1'b1, "A50-1: a50_rx_ok & a50_aes_ok & a50_tx_started all 1");
  check(r[15:8] == 8'h46, "A50-1: a50_fmt == 0x46 (48 kHz)");
  check(r2[29] == 1'b1, "A50-1: a50_fresh_ok == 1");

  spi_r32(REG_AES50_ERR_CNT, r);
  check(r == 32'd0, "A50-1: REG_AES50_ERR_CNT == 0");

  check(peer_ch0_31_good >= 32 * 6 * 6 && peer_ch0_31_bad == 0,
        "A50-1: peer received all DUT ADC ch 0..31 accurately from shared hist_ram -> to_pcm");
  check(peer_ch32_47_nonzero == 0,
        "A50-1: peer received strictly 24'd0 on AES50 TX slots 32..47");

  // Snapshot and verify DUT output meters (ch 0..27) and live TDM8 DAC outputs (ch 0..15)
  spi_w32(REG_METER_CTRL, 32'd1); #45000;
  spi_w32(REG_METER_CTRL, 32'd1); #45000;
  spi_r32(REG_METER_BASE + 40 + 0, r);
  spi_r32(REG_METER_BASE + 40 + 15, r2);
  check(r > 32'h0001_0000 && r2 > r, "A50-1: DUT output meters ch0 & ch15 non-zero and accurately scaled");
  spi_r32(REG_METER_BASE + 40 + 27, r);
  check(r > r2, "A50-1: DUT output meter ch27 non-zero and strictly > ch15 (accurate 28-ch mapping)");
  check(dac_cap[0] > 24'h010000 && dac_cap[15] > dac_cap[0],
        "A50-1: DUT live TDM8 DAC pins capture accurate non-zero looped-back audio");
  $display("PASS [A50-1] End-to-End Audio verified (peer_good=%0d bad=%0d slot32_47_nz=%0d dac0=0x%06x dac15=0x%06x)",
           peer_ch0_31_good, peer_ch0_31_bad, peer_ch32_47_nonzero, dac_cap[0], dac_cap[15]);
  $fflush();

  // ==================== A50-5: Wire-Level AES3 Mirror, ADAT1/2, and UltraNet P16 A/B ====================
  begin : test_a50_5_outputs
   reg [23:0] a1_ch[0:7], a2_ch[0:7];
   reg [21:0] p16a_ch[0:7], p16b_ch[0:7];
   reg [1:0]  p16a_pair[0:7], p16b_pair[0:7];
   reg [23:0] aesa_l, aesa_r, aesb_l, aesb_r;
   reg [23:0] dl_l[0:7], dl_r[0:7];
   integer    ok_a1, ok_a2, ok_p16a, ok_p16b, ok_aesa, ok_aesb, bad_comp, bad_par, bad_vu, dl_pad_err, dl_mute_nz;
   integer    c, bit_i, sub_i, grp_i, hc_i;
   reg        prev_b, cur_b, ebit, in_f, found;
   reg [15:0] asr;
   reg [7:0]  bsr;
   reg [27:0] word28;
   reg [23:0] tmp24;

   // Helper task behavior inlined via small wait loops to decode fresh wire frames
   // 1) Decode 1 complete ADAT1 frame (ch 16..23) & 1 ADAT2 frame (ch 24..31)
   ok_a1 = 0; ok_a2 = 0;
   for (c = 0; c < 8; c = c + 1) begin a1_ch[c] = 0; a2_ch[c] = 0; end
   // ADAT1
   asr = 16'hFFFF; prev_b = adat1; found = 1'b0;
   for (bit_i = 0; bit_i < 600 && !found; bit_i = bit_i + 1) begin
    @(negedge pll_out); while (dut.phase[1:0] != 2'd1) @(negedge pll_out);
    cur_b = adat1; ebit = cur_b ^ prev_b; prev_b = cur_b;
    asr = {asr[14:0], ebit};
    if (asr == 16'h0021) found = 1'b1;
   end
   if (found) begin
    ok_a1 = 1;
    for (c = 0; c < 8; c = c + 1) begin
     tmp24 = 0;
     for (grp_i = 0; grp_i < 6; grp_i = grp_i + 1) begin
      for (sub_i = 0; sub_i < 4; sub_i = sub_i + 1) begin
       @(negedge pll_out); while (dut.phase[1:0] != 2'd1) @(negedge pll_out);
       cur_b = adat1; ebit = cur_b ^ prev_b; prev_b = cur_b;
       tmp24 = {tmp24[22:0], ebit};
      end
      @(negedge pll_out); while (dut.phase[1:0] != 2'd1) @(negedge pll_out);
      cur_b = adat1; ebit = cur_b ^ prev_b; prev_b = cur_b;
      if (!ebit) ok_a1 = 0;
     end
     a1_ch[c] = tmp24;
    end
   end
   // ADAT2
   asr = 16'hFFFF; prev_b = adat2; found = 1'b0;
   for (bit_i = 0; bit_i < 600 && !found; bit_i = bit_i + 1) begin
    @(negedge pll_out); while (dut.phase[1:0] != 2'd1) @(negedge pll_out);
    cur_b = adat2; ebit = cur_b ^ prev_b; prev_b = cur_b;
    asr = {asr[14:0], ebit};
    if (asr == 16'h0021) found = 1'b1;
   end
   if (found) begin
    ok_a2 = 1;
    for (c = 0; c < 8; c = c + 1) begin
     tmp24 = 0;
     for (grp_i = 0; grp_i < 6; grp_i = grp_i + 1) begin
      for (sub_i = 0; sub_i < 4; sub_i = sub_i + 1) begin
       @(negedge pll_out); while (dut.phase[1:0] != 2'd1) @(negedge pll_out);
       cur_b = adat2; ebit = cur_b ^ prev_b; prev_b = cur_b;
       tmp24 = {tmp24[22:0], ebit};
      end
      @(negedge pll_out); while (dut.phase[1:0] != 2'd1) @(negedge pll_out);
      cur_b = adat2; ebit = cur_b ^ prev_b; prev_b = cur_b;
      if (!ebit) ok_a2 = 0;
     end
     a2_ch[c] = tmp24;
    end
   end
   check(ok_a1 == 1 && a1_ch[0] > 24'h010000 && a1_ch[7] > a1_ch[0],
         "A50-5: ADAT1_TX NRZI-decoded ch 16..23 valid and increasing");
   check(ok_a2 == 1 && a2_ch[0] > a1_ch[7] && a2_ch[7] > a2_ch[0],
         "A50-5: ADAT2_TX NRZI-decoded ch 24..31 valid, > ADAT1[7], and increasing");
   // Verify exact channel identity modulo fade step (adc_val[k] = (0x100 + k) << 12, fade/256 => *(0x100+k)*16)
   for (c = 0; c < 8; c = c + 1) begin
    check((a1_ch[c] % ((24'h110 + c) << 4)) == 24'd0 && (a1_ch[c] / ((24'h110 + c) << 4)) >= 24'd64,
          "A50-5: ADAT1 channel matches exact AES50 RX 16..23 identity");
    check((a2_ch[c] % ((24'h118 + c) << 4)) == 24'd0 && (a2_ch[c] / ((24'h118 + c) << 4)) >= 24'd64,
          "A50-5: ADAT2 channel matches exact AES50 RX 24..31 identity");
   end

   // 2) Decode AES3_A (ch 12/13 mirror) and AES3_B (ch 14/15 mirror)
   ok_aesa = 0; ok_aesb = 0; aesa_l = 0; aesa_r = 0; aesb_l = 0; aesb_r = 0;
   bsr = 8'd0; prev_b = aes_ap; found = 1'b0;
   for (bit_i = 0; bit_i < 40000 && !found; bit_i = bit_i + 1) begin
    @(negedge pll_out); while (dut.phase[2:0] != 3'd1) @(negedge pll_out);
    cur_b = aes_ap; ebit = cur_b ^ prev_b; prev_b = cur_b;
    bsr = {bsr[6:0], ebit};
    if (bsr == 8'h9C || bsr == 8'h93) found = 1'b1; // Z or X -> subframe A (L)
   end
   if (found) begin
    word28 = 0; ok_aesa = 1;
    for (hc_i = 0; hc_i < 56; hc_i = hc_i + 1) begin
     @(negedge pll_out); while (dut.phase[2:0] != 3'd1) @(negedge pll_out);
     cur_b = aes_ap; ebit = cur_b ^ prev_b; prev_b = cur_b;
     if (aes_ap !== ~aes_am) ok_aesa = 0;
     if (hc_i[0]) word28[hc_i >> 1] = ebit;
    end
    aesa_l = word28[23:0];
    // Next 8 transitions = Y preamble for subframe B (R)
    for (hc_i = 0; hc_i < 8; hc_i = hc_i + 1) begin
     @(negedge pll_out); while (dut.phase[2:0] != 3'd1) @(negedge pll_out);
     cur_b = aes_ap; prev_b = cur_b;
    end
    word28 = 0;
    for (hc_i = 0; hc_i < 56; hc_i = hc_i + 1) begin
     @(negedge pll_out); while (dut.phase[2:0] != 3'd1) @(negedge pll_out);
     cur_b = aes_ap; ebit = cur_b ^ prev_b; prev_b = cur_b;
     if (aes_ap !== ~aes_am) ok_aesa = 0;
     if (hc_i[0]) word28[hc_i >> 1] = ebit;
    end
    aesa_r = word28[23:0];
   end
   // AES3_B
   bsr = 8'd0; prev_b = aes_bp; found = 1'b0;
   for (bit_i = 0; bit_i < 40000 && !found; bit_i = bit_i + 1) begin
    @(negedge pll_out); while (dut.phase[2:0] != 3'd1) @(negedge pll_out);
    cur_b = aes_bp; ebit = cur_b ^ prev_b; prev_b = cur_b;
    bsr = {bsr[6:0], ebit};
    if (bsr == 8'h9C || bsr == 8'h93) found = 1'b1;
   end
   if (found) begin
    word28 = 0; ok_aesb = 1;
    for (hc_i = 0; hc_i < 56; hc_i = hc_i + 1) begin
     @(negedge pll_out); while (dut.phase[2:0] != 3'd1) @(negedge pll_out);
     cur_b = aes_bp; ebit = cur_b ^ prev_b; prev_b = cur_b;
     if (aes_bp !== ~aes_bm) ok_aesb = 0;
     if (hc_i[0]) word28[hc_i >> 1] = ebit;
    end
    aesb_l = word28[23:0];
    for (hc_i = 0; hc_i < 8; hc_i = hc_i + 1) begin
     @(negedge pll_out); while (dut.phase[2:0] != 3'd1) @(negedge pll_out);
     cur_b = aes_bp; prev_b = cur_b;
    end
    word28 = 0;
    for (hc_i = 0; hc_i < 56; hc_i = hc_i + 1) begin
     @(negedge pll_out); while (dut.phase[2:0] != 3'd1) @(negedge pll_out);
     cur_b = aes_bp; ebit = cur_b ^ prev_b; prev_b = cur_b;
     if (aes_bp !== ~aes_bm) ok_aesb = 0;
     if (hc_i[0]) word28[hc_i >> 1] = ebit;
    end
    aesb_r = word28[23:0];
   end
   check(ok_aesa == 1 && ok_aesb == 1 &&
         (aesa_l % (24'h10c << 4)) == 24'd0 && (aesa_l / (24'h10c << 4)) >= 24'd64 &&
         (aesa_r % (24'h10d << 4)) == 24'd0 && (aesa_r / (24'h10d << 4)) >= 24'd64 &&
         (aesb_l % (24'h10e << 4)) == 24'd0 && (aesb_l / (24'h10e << 4)) >= 24'd64 &&
         (aesb_r % (24'h10f << 4)) == 24'd0 && (aesb_r / (24'h10f << 4)) >= 24'd64,
         "A50-5: AES3_A/B mirror exact AES50 ch 12..15 identity with complementary P/M");

   // 3) Decode UltraNet P16_A (AES50 ch 32..39) & P16_B (AES50 ch 40..47)
   bad_comp = 0; bad_par = 0; bad_vu = 0; ok_p16a = 0; ok_p16b = 0;
   bsr = 8'd0; prev_b = p16_ap; found = 1'b0;
   for (bit_i = 0; bit_i < 40000 && !found; bit_i = bit_i + 1) begin
    @(negedge pll_out); while (dut.phase[0] != 1'b0) @(negedge pll_out);
    cur_b = p16_ap; ebit = cur_b ^ prev_b; prev_b = cur_b;
    bsr = {bsr[6:0], ebit};
    if (bsr == 8'h9C) found = 1'b1; // Z preamble = ch 0
   end
   if (found) begin
    ok_p16a = 1;
    for (c = 0; c < 8; c = c + 1) begin
     if (c > 0) begin
      for (hc_i = 0; hc_i < 8; hc_i = hc_i + 1) begin
       @(negedge pll_out); while (dut.phase[0] != 1'b0) @(negedge pll_out);
       prev_b = p16_ap;
      end
     end
     word28 = 0;
     for (hc_i = 0; hc_i < 56; hc_i = hc_i + 1) begin
      @(negedge pll_out); while (dut.phase[0] != 1'b0) @(negedge pll_out);
      cur_b = p16_ap; ebit = cur_b ^ prev_b; prev_b = cur_b;
      if (p16_ap !== ~p16_am) bad_comp = bad_comp + 1;
      if (hc_i[0]) word28[hc_i >> 1] = ebit;
     end
     if (^word28) bad_par = bad_par + 1;
     if (word28[25:24] != 2'b01) bad_vu = bad_vu + 1; // U=0, V=1
     p16a_pair[c] = word28[1:0];
     p16a_ch[c]   = word28[23:2];
    end
   end
   bsr = 8'd0; prev_b = p16_bp; found = 1'b0;
   for (bit_i = 0; bit_i < 40000 && !found; bit_i = bit_i + 1) begin
    @(negedge pll_out); while (dut.phase[0] != 1'b0) @(negedge pll_out);
    cur_b = p16_bp; ebit = cur_b ^ prev_b; prev_b = cur_b;
    bsr = {bsr[6:0], ebit};
    if (bsr == 8'h9C) found = 1'b1;
   end
   if (found) begin
    ok_p16b = 1;
    for (c = 0; c < 8; c = c + 1) begin
     if (c > 0) begin
      for (hc_i = 0; hc_i < 8; hc_i = hc_i + 1) begin
       @(negedge pll_out); while (dut.phase[0] != 1'b0) @(negedge pll_out);
       prev_b = p16_bp;
      end
     end
     word28 = 0;
     for (hc_i = 0; hc_i < 56; hc_i = hc_i + 1) begin
      @(negedge pll_out); while (dut.phase[0] != 1'b0) @(negedge pll_out);
      cur_b = p16_bp; ebit = cur_b ^ prev_b; prev_b = cur_b;
      if (p16_bp !== ~p16_bm) bad_comp = bad_comp + 1;
      if (hc_i[0]) word28[hc_i >> 1] = ebit;
     end
     if (^word28) bad_par = bad_par + 1;
     if (word28[25:24] != 2'b01) bad_vu = bad_vu + 1;
     p16b_pair[c] = word28[1:0];
     p16b_ch[c]   = word28[23:2];
    end
   end
   check(ok_p16a == 1 && ok_p16b == 1 && bad_comp == 0 && bad_par == 0 && bad_vu == 0,
         "A50-5: P16_A/B biphase framing, parity, V=1, U=0, and P/M complement valid");
   for (c = 0; c < 8; c = c + 1) begin
    check(p16a_pair[c] == c[2:1] && p16a_ch[c] == ((24'h200000 + (c << 12)) >> 2),
          "A50-5: P16_A decoded channel matches exact AES50 RX 32..39 top 22 bits");
    check(p16b_pair[c] == c[2:1] && p16b_ch[c] == ((24'h208000 + (c << 12)) >> 2),
          "A50-5: P16_B decoded channel matches exact AES50 RX 40..47 top 22 bits");
   end

   // 4) Decode DL32 8-lane I2S DAC (AES50 RX ch 0..15) and verify same-frame L/R alignment
   dl_pad_err = 0;
   for (c = 0; c < 8; c = c + 1) begin dl_l[c] = 0; dl_r[c] = 0; end
   @(negedge dl_lrck);
   for (bit_i = 0; bit_i < 32; bit_i = bit_i + 1) begin
    @(posedge dl_bclk);
    if (bit_i == 0 || bit_i >= 25) begin
     if (dl_data !== 8'd0) dl_pad_err = dl_pad_err + 1;
    end else begin
     for (c = 0; c < 8; c = c + 1) dl_l[c] = {dl_l[c][22:0], dl_data[c]};
    end
   end
   @(posedge dl_lrck);
   for (bit_i = 0; bit_i < 32; bit_i = bit_i + 1) begin
    @(posedge dl_bclk);
    if (bit_i == 0 || bit_i >= 25) begin
     if (dl_data !== 8'd0) dl_pad_err = dl_pad_err + 1;
    end else begin
     for (c = 0; c < 8; c = c + 1) dl_r[c] = {dl_r[c][22:0], dl_data[c]};
    end
   end
   check(dl_pad_err == 0, "A50-5: DL32 8-lane I2S framing (1-BCLK delay, 7-bit zero tail) valid");
   for (c = 0; c < 8; c = c + 1) begin
    check((dl_l[c] % ((24'h100 + (c * 2)) << 4)) == 24'd0 &&
          (dl_r[c] % ((24'h100 + (c * 2) + 1) << 4)) == 24'd0 &&
          (dl_l[c] / ((24'h100 + (c * 2)) << 4)) >= 24'd64 &&
          (dl_l[c] / ((24'h100 + (c * 2)) << 4)) == (dl_r[c] / ((24'h100 + (c * 2) + 1) << 4)),
          "A50-5: DL32 I2S lane L/R matches exact AES50 RX ch 0..15 identity on same sample frame");
   end

   // 5) dig_mute zeroes P16_A/B, ADAT2, and DL32 I2S wire audio immediately in AES50 mode
   spi_w32(REG_TRI_CTRL, (32'd1 << 11) | (32'd1 << 10) | (32'd1 << 5) | (32'd1 << 2) | 32'd2);
   #100000;
   dl_mute_nz = 0;
   @(negedge dl_lrck);
   for (bit_i = 0; bit_i < 64; bit_i = bit_i + 1) begin
    @(posedge dl_bclk);
    if (dl_data !== 8'd0) dl_mute_nz = dl_mute_nz + 1;
   end
   check(dl_mute_nz == 0, "A50-5: dig_mute zeroes all 8 DL32 I2S DAC lanes");
   bsr = 8'd0; prev_b = p16_ap; found = 1'b0;
   for (bit_i = 0; bit_i < 40000 && !found; bit_i = bit_i + 1) begin
    @(negedge pll_out); while (dut.phase[0] != 1'b0) @(negedge pll_out);
    cur_b = p16_ap; ebit = cur_b ^ prev_b; prev_b = cur_b;
    bsr = {bsr[6:0], ebit};
    if (bsr == 8'h9C) found = 1'b1;
   end
   word28 = 0;
   for (hc_i = 0; hc_i < 56; hc_i = hc_i + 1) begin
    @(negedge pll_out); while (dut.phase[0] != 1'b0) @(negedge pll_out);
    cur_b = p16_ap; ebit = cur_b ^ prev_b; prev_b = cur_b;
    if (hc_i[0]) word28[hc_i >> 1] = ebit;
   end
   check(found && word28[23:2] == 22'd0 && (^word28) == 1'b0,
         "A50-5: dig_mute zeroes P16_A wire payload with valid parity");
   // Clear dig_mute back to 0 so subsequent tests run unmuted
   spi_w32(REG_TRI_CTRL, (32'd1 << 10) | (32'd1 << 5) | (32'd1 << 2) | 32'd2);
   #60000;
   $display("PASS [A50-5] AES50 wire decode: AES3=0x%06x/0x%06x/0x%06x/0x%06x ADAT1[0]=0x%06x ADAT2[0]=0x%06x P16A[0]=0x%06x P16B[7]=0x%06x",
            aesa_l, aesa_r, aesb_l, aesb_r, a1_ch[0], a2_ch[0], p16a_ch[0], p16b_ch[7]);
   $fflush();
  end

  // ==================== A50-2: Aux Whole-Message TX & 128-Cycle RX ====================
  // 2a) Send 16 B 0x05 message from DUT -> Peer via REG_AES50_AUX_TX (commit on final byte only)
  peer_aux_cap_len      = 0;
  peer_delim_mid_hits   = 0;
  peer_monitor_unbroken = 1'b0;
  for (i = 0; i < 16; i = i + 1) begin
   spi_w32(REG_AES50_AUX_TX, ((i == 15) ? 32'h0000_0100 : 32'd0) | {24'd0, msg16[i]});
  end
  // Wait for peer to receive all 16 bytes and DUT aux_tx_busy to drop
  #500000;
  spi_r32(REG_SMART_STAT, r);
  check(r[24] == 1'b0, "A50-2a: aux_tx_busy returned 0 after 16 B 0x05 message");
  check(peer_aux_cap_len == 16, "A50-2a: peer received exact 16 bytes for 0x05 message");
  mismatch = 0;
  for (i = 0; i < 16; i = i + 1) if (peer_aux_cap[i] !== msg16[i]) mismatch = mismatch + 1;
  check(mismatch == 0 && peer_dec_ovf === 1'b0, "A50-2a: 16 B 0x05 payload exact byte match");

  // 2b) Send complete 408 B 0x10 message with realistic slow SPI spacing (~7.5 us/byte -> spans ~24 AES50 blocks!)
  peer_aux_cap_len      = 0;
  peer_dec_bv_cnt       = 0;
  peer_delim_mid_hits   = 0;
  peer_monitor_unbroken = 1'b1;
  for (i = 0; i < 408; i = i + 1) begin
   spi_w32(REG_AES50_AUX_TX, ((i == 407) ? 32'h0000_0100 : 32'd0) | {24'd0, msg408[i]});
   // Verify peer receives ZERO bytes before commit on byte 407!
   if (i == 200) check(peer_aux_cap_len == 0, "A50-2b: whole-message gating holds all bytes before aux_tx_commit=1");
  end
  // Wait up to 1.8 ms for the 8 committed Aux pages (~1.0 ms) to transmit and decode on peer
  #1800000;
  peer_monitor_unbroken = 1'b0;
  spi_r32(REG_SMART_STAT, r);
  check(r[24] == 1'b0, "A50-2b: aux_tx_busy returned 0 after 408 B 0x10 message");
  check(peer_aux_cap_len == 408, "A50-2b: peer received all 408 bytes of 0x10 message");
  check(peer_delim_mid_hits == 0, "A50-2b: 408 B 0x10 arrived as ONE unbroken Aux frame (zero mid-message delimiters/splits)");
  mismatch = 0;
  for (i = 0; i < 408; i = i + 1) begin
   if (peer_aux_cap[i] !== msg408[i]) begin
    if (mismatch < 8)
     $display("DBG-2b MISMATCH idx=%0d exp=0x%02x got=0x%02x", i, msg408[i], peer_aux_cap[i]);
    mismatch = mismatch + 1;
   end
  end
  if (mismatch != 0 || peer_dec_ovf !== 1'b0)
   $display("DBG-2b SUMMARY: cap_len=%0d mismatch=%0d peer_dec_ovf=%b dut_enc_ovf=%b",
            peer_aux_cap_len, mismatch, peer_dec_ovf, dut.aes50.enc_ovf);
  $fflush();
  check(mismatch == 0 && peer_dec_ovf === 1'b0, "A50-2b: 408 B 0x10 payload exact byte-for-byte match");

  // 2c) Send 32-ch 0x01 message (72 B) from Peer -> DUT and read all bytes out of REG_AES50_AUX_RX
  spi_w32(REG_SMART_CLR, (32'd1 << 4)); // clear aux_rx_ovf & aux_rx_gap_sticky
  peer_aux_tx_arm = 1'b0;
  for (i = 0; i < 72; i = i + 1) peer_send_aux_byte(peer_msg72[i]);
  repeat (70) @(posedge dut.clk); // let final byte settle in peer_enc FIFO
  peer_aux_pages_left = 4'd3;
  peer_aux_tx_arm     = 1'b1;
  #600000; // wait ~4.8 blocks for all 72 bytes to arrive into DUT 512B RX FIFO
  peer_aux_tx_arm = 1'b0;

  got_cnt = 0;
  for (i = 0; i < 80; i = i + 1) begin
   spi_r32(REG_AES50_AUX_RX, r);
   if (r[16]) begin
    dut_aux_rx_buf[got_cnt] = r[7:0];
    got_cnt = got_cnt + 1;
    spi_w32(REG_AES50_AUX_RX, 32'd1); // pop
   end
  end
  spi_r32(REG_SMART_STAT, r);
  check(got_cnt == 72, "A50-2c: DUT REG_AES50_AUX_RX received exact 72 bytes of 32-ch 0x01 message");
  check(r[26] == 1'b0, "A50-2c: aux_rx_ovf == 0");
  mismatch = 0;
  for (i = 0; i < 72; i = i + 1) if (dut_aux_rx_buf[i] !== peer_msg72[i]) mismatch = mismatch + 1;
  check(mismatch == 0, "A50-2c: 32-ch 0x01 payload read from REG_AES50_AUX_RX exact match");
  $display("PASS [A50-2] Aux whole-message TX (16B 0x05 + 408B 0x10 unbroken, splits=%0d) & 128-cycle RX (72B 0x01, ovf=0) verified",
           peer_delim_mid_hits);
  $fflush();

  // ==================== A50-4a: Gap Re-Anchor + aux_rx_gap_sticky Flush ====================
  begin : test_a50_4a_gap
   reg [15:0] st_before, st_after;
   integer dropped_cnt;
   spi_w32(REG_SMART_CLR, (32'd1 << 4) | (32'd1 << 2)); // clear aux_rx & a50 err counters
   // Start sending a 200-byte Aux message from peer -> DUT (spans 3 blocks)
   peer_aux_tx_arm = 1'b0;
   for (i = 0; i < 200; i = i + 1) peer_send_aux_byte(peer_msg_gap[i]);
   repeat (70) @(posedge dut.clk);
   peer_aux_pages_left = 4'd5;
   peer_aux_tx_arm     = 1'b1;

   // Wait until DUT has received partial Aux bytes (mid-Aux message!)
   wait (dut.aes50.rx_cnt >= 10'd30);
   // Corrupt 2 consecutive peer TX frames on the wire (using actual RMII TX_EN posedge/negedge!)
   fork
    begin : corrupt_two
     wait (peer_rmii_tx_en === 1'b0);
     @(posedge dut.clk);
     corrupt_rmii_en = 1'b1;
     dropped_cnt = 0;
     while (dropped_cnt < 2) begin
      @(posedge peer_rmii_tx_en);
      @(negedge peer_rmii_tx_en);
      dropped_cnt = dropped_cnt + 1;
     end
     @(posedge dut.clk);
     corrupt_rmii_en = 1'b0;
    end
    begin : track_drop
     wait (dut.aes50.cnt_blk_drop >= 16'd1);
     st_before = dut.aes50.a50_rx_st;
     check(dut.aes50.rx_cnt >= 10'd30 && dut.aes50.anchored === 1'b1,
           "A50-4a: DUT is mid-Aux message and anchored when 2-block drop begins");
     wait (dut.aes50.cnt_blk_drop >= 16'd2);
    end
   join

   // Now wait for the next good block (block N+3) to arrive with core_aux_rx_gap == 1!
   @(posedge dut.aes50.core_rx_block);
   @(posedge dut.clk);
   @(negedge dut.clk); // sample after posedge clk NBA updates a50_rx_st
   st_after = dut.aes50.a50_rx_st;
   // 2 dropped blocks + 1 good block = 3 blocks = 18 samples -> exact +18 re-anchor!
   check((st_after - st_before) == 16'd18 && dut.aes50.anchored === 1'b1 && dut.aes50.blk_play_ok === 1'b1,
         "A50-4a: a50_rx_st re-anchored smoothly by +18 across 2-block gap");

   spi_r32(REG_AES50_AUX_RX, r);
   check(r[17] == 1'b1, "A50-4a: aux_rx_gap_sticky latched to 1 on block gap");
   check(r[16] == 1'b0 && r[15:8] == 8'd0, "A50-4a: partial pre-gap Aux bytes flushed from RX FIFO");

   spi_r32(REG_AES50_ERR_CNT, r);
   check(r[31:16] >= 16'd2, "A50-4a: REG_AES50_ERR_CNT recorded >= 2 dropped blocks");

   // Wait for remaining pages of interrupted message to drain out (discarded by u_aux_dec resync until delimiter)
   #500000;
   peer_aux_tx_arm = 1'b0;
   // Clear aux_rx_gap_sticky & drain any post-gap idle/delimiter residue if any (should be 0!)
   spi_r32(REG_AES50_AUX_RX, r);
   check(r[16] == 1'b0, "A50-4a: u_aux_dec resync discarded post-gap tail bytes until next delimiter");
   spi_w32(REG_SMART_CLR, (32'd1 << 4));
   spi_r32(REG_AES50_AUX_RX, r);
   check(r[17] == 1'b0, "A50-4a: W1C clr_aux_rx cleared aux_rx_gap_sticky");

   // Now send a fresh complete 32-byte Aux message from peer -> DUT and verify exact arrival
   for (i = 0; i < 32; i = i + 1) peer_send_aux_byte(peer_msg_post[i]);
   repeat (70) @(posedge dut.clk);
   peer_aux_pages_left = 4'd2;
   peer_aux_tx_arm     = 1'b1;
   #450000;
   peer_aux_tx_arm = 1'b0;

   got_cnt = 0;
   for (i = 0; i < 40; i = i + 1) begin
    spi_r32(REG_AES50_AUX_RX, r);
    if (r[16]) begin
     dut_aux_rx_buf[got_cnt] = r[7:0];
     got_cnt = got_cnt + 1;
     spi_w32(REG_AES50_AUX_RX, 32'd1);
    end
   end
   check(got_cnt == 32, "A50-4a: subsequent complete 32 B Aux message arrived cleanly after gap");
   mismatch = 0;
   for (i = 0; i < 32; i = i + 1) if (dut_aux_rx_buf[i] !== peer_msg_post[i]) mismatch = mismatch + 1;
   check(mismatch == 0, "A50-4a: post-gap Aux message byte-exact match");
   $display("PASS [A50-4a] 2-block gap re-anchor (+%0d samples), aux_rx_gap_sticky flush, and post-gap Aux recovery verified",
            (st_after - st_before));
   $fflush();
  end

  // ==================== A50-3: Fast 2 us Clock Loss Fallback (Stuck-High & Stuck-Low) ====================
  begin : test_a50_3_clk_loss
   realtime t0, dt_hi, dt_lo;
   integer e0, e1;
   spi_r32(REG_SMART_STAT, r);
   check(r[30] == 1'b1, "A50-3: clk_active_aes50 == 1 before stuck-high fault");

   // 3a) Force remote AES50 clock pin stuck-high (1)
   t0 = $realtime;
   clk_force_val = 1'b1;
   clk_force_en  = 1'b1;
   fork
    begin : wait_hi
     wait (dut.clk_active_aes50 === 1'b0);
     dt_hi = $realtime - t0;
     disable to_hi;
    end
    begin : to_hi
     #5000;
     dt_hi = 5000.0;
     disable wait_hi;
    end
   join
   check(dut.clk_active_aes50 === 1'b0 && dt_hi <= 2500.0,
         "A50-3a: stuck-high dropped clk_active_aes50 to 0 within <= 2.5 us");
   // Verify PLL_IN resumes toggling from NCO cleanly without stalling
   e0 = pll_in_edges;
   #2000; // 2 us (~6.1 edges at 3.072 MHz)
   e1 = pll_in_edges;
   check((e1 - e0) >= 4 && (e1 - e0) <= 9, "A50-3a: PLL_IN resumed clean NCO toggling after stuck-high fallback");

   // Restore remote clock -> clk_active_aes50 returns to 1
   clk_force_en = 1'b0;
   #3000;
   check(dut.clk_active_aes50 === 1'b1, "A50-3: clk_active_aes50 restored to 1 before stuck-low fault");

   // 3b) Force remote AES50 clock pin stuck-low (0)
   t0 = $realtime;
   clk_force_val = 1'b0;
   clk_force_en  = 1'b1;
   fork
    begin : wait_lo
     wait (dut.clk_active_aes50 === 1'b0);
     dt_lo = $realtime - t0;
     disable to_lo;
    end
    begin : to_lo
     #5000;
     dt_lo = 5000.0;
     disable wait_lo;
    end
   join
   check(dut.clk_active_aes50 === 1'b0 && dt_lo <= 2500.0,
         "A50-3b: stuck-low dropped clk_active_aes50 to 0 within <= 2.5 us");
   e0 = pll_in_edges;
   #2000;
   e1 = pll_in_edges;
   check((e1 - e0) >= 4 && (e1 - e0) <= 9, "A50-3b: PLL_IN resumed clean NCO toggling after stuck-low fallback");
   clk_force_en = 1'b0;
   $display("PASS [A50-3] Fast 2 us clock loss fallback verified (stuck-high=%.1f ns, stuck-low=%.1f ns, NCO PLL_IN live)",
            dt_hi, dt_lo);
   $fflush();
  end

  // ==================== A50-4b: a50_probe_pair Toggle Counter & Flag Clear ====================
  begin : test_a50_4b_probe_pair
   reg [15:0] ec_b1_0, ec_b2_0;
   // Exit AES50 mode cleanly and disconnect peer so only local RS-485 self-loopback is present
   peer_disconnect = 1'b1;
   peer_rst        = 1'b1;
   spi_w32(REG_TRI_CTRL, 32'd0);
   #150000; // allow any in-flight 115 us AES50 Ethernet frame + 48-cycle IFG to drain cleanly in CO_REV_IDLE
   check(dut.aes50_active === 1'b0, "A50-4b: reverse cutover exited AES50 cleanly");
   spi_w32(REG_SMART_CLR, 32'h0000_0fff); // clear eth_seen_a/b

   // Enable Port B active probe clock on Pair 1 (a50b_probe_clk_en=1, a50_probe_pair=0)
   spi_w32(REG_TRI_CTRL, (32'd1 << 15));
   #1000;
   ec_b1_0 = dut.aes50.ec_b1;
   ec_b2_0 = dut.aes50.ec_b2;
   #100000; // 100 us (~307 real self-loopback edges on b_clk1_rx, 0 new edges on b_clk2_rx)
   check((dut.aes50.ec_b1 - ec_b1_0) >= 16'd270 && (dut.aes50.ec_b2 == ec_b2_0),
         "A50-4b: Pair 1 probe self-loopback counted on ec_b1 only (0 new edges on ec_b2)");

   // Complete the 10 ms window with valid 48k count on Pair 1 to latch a50b_clk1_48k=1
   @(negedge dut.clk);
   dut.aes50.ec_b1   = 16'd30720;
   dut.aes50.win_cnt = 19'd499990;
   repeat (20) @(negedge dut.clk);
   spi_r32(REG_SMART_BCAST, r);
   spi_r32(REG_SMART_STAT, r2);
   check(r[22] == 1'b1 && r[23] == 1'b0 && r2[3] == 1'b0,
         "A50-4b: a50b_clk1_48k latched 1 from Pair 1 self-loopback (a50b_clk_48k gated 0 during probe)");

   // Now toggle a50_probe_pair 0 -> 1 (switch probe TX to Pair 2)
   spi_w32(REG_TRI_CTRL, (32'd1 << 16) | (32'd1 << 15));
   #500;
   spi_r32(REG_SMART_BCAST, r);
   check(r[22] == 1'b0 && r[23] == 1'b0 && dut.aes50.ec_b1 == 16'd0 && dut.aes50.win_cnt < 19'd500,
         "A50-4b: toggling a50_probe_pair synchronously cleared all 10 ms counters & flags");

   // Run 100 us on Pair 2 and verify Pair 1 (opposite pair) stays strictly 0 (never false-triggers echo!)
   #100000;
   check(dut.aes50.ec_b1 == 16'd0 && dut.aes50.ec_b2 >= 16'd270,
         "A50-4b: after pair toggle, prior Pair 1 self-loopback stays 0 while Pair 2 counts fresh");
   spi_w32(REG_TRI_CTRL, 32'd0);
   $display("PASS [A50-4b] a50_probe_pair toggle synchronous clear of 10 ms counters & flags verified");
  end

  if (errors == 0) begin
   $display("ALL 5 AES50 HARDWARE LOOPBACK TESTS PASSED");
  end else begin
   $display("AES50 HARDWARE LOOPBACK TESTS FAILED: %0d errors", errors);
   $fatal(1);
  end
  $finish;
 end
endmodule
