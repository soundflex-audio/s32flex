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

module tb_integrated;
 `include "regs.vh"
 `include "common.vh"

 reg fpgaclk = 0;
 reg pll_out = 0;
 reg pll_aux = 1;
 always #31.25 fpgaclk = ~fpgaclk; // 16 MHz
 always #10.1725 pll_out = ~pll_out; // ~49.152 MHz

 wire pll_in, pll_ncs, pll_cclk, pll_cdata;
 reg  spi_ncs = 1, spi_clk = 0, spi_mosi = 0;
 wire spi_miso;
 wire ad_mclk, ad_bclk, ad_fsync, ad_nrst;
 wire da_mclk, da_bclk, da_fsync, da_nrst;
 reg  [3:0] ad_data = 0;
 wire da_data0, da_data1;
 wire p16_ap, p16_am, p16_bp, p16_bm;
 wire aes_ap, aes_am, aes_bp, aes_bm, adat1, adat2;
 wire phy_rst_n, phy_mdc;
 tri1 phy_mdio;
 reg  mdio_drv_en = 0, mdio_drv_val = 0;
 assign phy_mdio = mdio_drv_en ? mdio_drv_val : 1'bz;

 wire a_clk, a_txen, a_txd0, a_txd1;
 wire b_clk, b_txen, b_txd0, b_txd1;
 reg  loop_ab = 0; // 1 = cross-connect Port A TX -> Port B RX and Port B TX -> Port A RX
 reg  loop_aa = 0; // 1 = loop Port A TX -> Port A RX
 reg  loop_bb = 0; // 1 = loop Port B TX -> Port B RX
 reg  inj_a_en = 0; reg [2:0] inj_a = 0;
 reg  inj_b_en = 0; reg [2:0] inj_b = 0;

 wire a_crs = inj_a_en ? inj_a[2] : (loop_aa ? a_txen : (loop_ab ? b_txen : 1'b0));
 wire a_rx0 = inj_a_en ? inj_a[0] : (loop_aa ? a_txd0 : (loop_ab ? b_txd0 : 1'b0));
 wire a_rx1 = inj_a_en ? inj_a[1] : (loop_aa ? a_txd1 : (loop_ab ? b_txd1 : 1'b0));
 wire b_crs = inj_b_en ? inj_b[2] : (loop_bb ? b_txen : (loop_ab ? a_txen : 1'b0));
 wire b_rx0 = inj_b_en ? inj_b[0] : (loop_bb ? b_txd0 : (loop_ab ? a_txd0 : 1'b0));
 wire b_rx1 = inj_b_en ? inj_b[1] : (loop_bb ? b_txd1 : (loop_ab ? a_txd1 : 1'b0));

 wire [11:0] unused_aux;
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
  .P16_A_TXP(p16_ap), .P16_A_TXM(p16_am), .P16_B_TXP(p16_bp), .P16_B_TXM(p16_bm),
  .AES3_A_TXP(aes_ap), .AES3_A_TXM(aes_am), .AES3_B_TXP(aes_bp), .AES3_B_TXM(aes_bm),
  .ADAT1_TX(adat1), .ADAT2_TX(adat2),
  .phy_rst_n_out(phy_rst_n), .phy_mdc_out(phy_mdc), .phy_mdio(phy_mdio),
  .aes50a_rmii_clk_out(a_clk), .aes50a_rmii_tx_en_out(a_txen), .aes50a_rmii_txd_0_out(a_txd0), .aes50a_rmii_txd_1_out(a_txd1),
  .aes50a_rmii_crs_dv_in(a_crs), .aes50a_rmii_rxd_0_in(a_rx0), .aes50a_rmii_rxd_1_in(a_rx1),
  .aes50a_clk1_rx_in(1'b0), .aes50a_clk1_rx_nen_out(unused_aux[0]), .aes50a_clk1_tx_en_out(unused_aux[1]), .aes50a_clk1_tx_out(unused_aux[2]),
  .aes50a_clk2_rx_in(1'b0), .aes50a_clk2_rx_nen_out(unused_aux[3]), .aes50a_clk2_tx_en_out(unused_aux[4]), .aes50a_clk2_tx_out(unused_aux[5]),
  .aes50b_rmii_clk_out(b_clk), .aes50b_rmii_tx_en_out(b_txen), .aes50b_rmii_txd_0_out(b_txd0), .aes50b_rmii_txd_1_out(b_txd1),
  .aes50b_rmii_crs_dv_in(b_crs), .aes50b_rmii_rxd_0_in(b_rx0), .aes50b_rmii_rxd_1_in(b_rx1),
  .aes50b_clk1_rx_in(1'b0), .aes50b_clk1_rx_nen_out(unused_aux[6]), .aes50b_clk1_tx_en_out(unused_aux[7]), .aes50b_clk1_tx_out(unused_aux[8]),
  .aes50b_clk2_rx_in(1'b0), .aes50b_clk2_rx_nen_out(unused_aux[9]), .aes50b_clk2_tx_en_out(unused_aux[10]), .aes50b_clk2_tx_out(unused_aux[11])
 );

 // Fast-forward CS2000 warm-up counter in simulation and record all 12 SPI commands
 reg [23:0] cs2000_cmds[0:15];
 integer cs2000_cnt = 0;
 reg [23:0] cs2000_sh = 0;
 always @(posedge pll_cclk) if (!pll_ncs) cs2000_sh <= {cs2000_sh[22:0], pll_cdata};
 always @(posedge pll_ncs) begin
  if (cs2000_cnt < 16) begin
   cs2000_cmds[cs2000_cnt] <= cs2000_sh;
   cs2000_cnt <= cs2000_cnt + 1;
  end
 end

 // Realistic 4.5 MHz SPI Mode 0 master (~111 ns half-period)
 task automatic spi_byte(input [7:0] tx_b, output [7:0] rx_b);
  integer k;
  begin
   rx_b = 0;
   for (k = 7; k >= 0; k = k - 1) begin
    spi_mosi = tx_b[k];
    #111;
    spi_clk = 1'b1;
    rx_b[k] = spi_miso;
    #111;
    spi_clk = 1'b0;
   end
  end
 endtask

 task automatic spi_w32(input [14:0] a, input [31:0] v);
  reg [7:0] d;
  begin
   spi_ncs = 1'b0; #150;
   spi_byte({1'b1, a[14:8]}, d);
   spi_byte(a[7:0], d);
   spi_byte(8'h00, d);
   spi_byte(v[31:24], d); spi_byte(v[23:16], d); spi_byte(v[15:8], d); spi_byte(v[7:0], d);
   #150; spi_ncs = 1'b1; #250;
  end
 endtask

 task automatic spi_r32(input [14:0] a, output [31:0] v);
  reg [7:0] d, b3, b2, b1, b0;
  begin
   spi_ncs = 1'b0; #150;
   spi_byte({1'b0, a[14:8]}, d);
   spi_byte(a[7:0], d);
   spi_byte(8'h00, d);
   spi_byte(8'h00, b3); spi_byte(8'h00, b2); spi_byte(8'h00, b1); spi_byte(8'h00, b0);
   v = {b3, b2, b1, b0};
   #150; spi_ncs = 1'b1; #250;
  end
 endtask

 task automatic spi_r64_tick(output [63:0] t);
  reg [7:0] d, b3, b2, b1, b0;
  reg [31:0] lo, hi;
  begin
   // Burst read 2 words starting at REG_TICK_LO (0x0005, 0x0006) in ONE CS!
   spi_ncs = 1'b0; #150;
   spi_byte({1'b0, REG_TICK_LO[14:8]}, d);
   spi_byte(REG_TICK_LO[7:0], d);
   spi_byte(8'h00, d);
   spi_byte(8'h00, b3); spi_byte(8'h00, b2); spi_byte(8'h00, b1); spi_byte(8'h00, b0);
   lo = {b3, b2, b1, b0};
   spi_byte(8'h00, b3); spi_byte(8'h00, b2); spi_byte(8'h00, b1); spi_byte(8'h00, b0);
   hi = {b3, b2, b1, b0};
   #150; spi_ncs = 1'b1; #250;
   t = {hi, lo};
  end
 endtask

 reg [7:0] tx_frame[0:255];
 reg [7:0] rx_frame[0:255];

 task automatic spi_write_ctrl_tx(input integer nbytes);
  integer k; reg [7:0] d;
  begin
   spi_ncs = 1'b0; #150;
   spi_byte({1'b1, REG_TX_WIN_BASE[14:8]}, d);
   spi_byte(REG_TX_WIN_BASE[7:0], d);
   spi_byte(8'h00, d);
   for (k = 0; k < nbytes; k = k + 1) spi_byte(tx_frame[k], d);
   #150; spi_ncs = 1'b1; #250;
  end
 endtask

 task automatic spi_read_ctrl_rx(input integer nbytes);
  integer k; reg [7:0] d;
  begin
   spi_ncs = 1'b0; #150;
   spi_byte({1'b0, REG_RX_WIN_BASE[14:8]}, d);
   spi_byte(REG_RX_WIN_BASE[7:0], d);
   spi_byte(8'h00, d);
   for (k = 0; k < nbytes; k = k + 1) spi_byte(8'h00, rx_frame[k]);
   #150; spi_ncs = 1'b1; #250;
  end
 endtask

 // TDM8 ADC behavioral model (CS5368: updates on falling AD_BCLK, 20 ns propagation delay)
 // Note: AD_REVERSED means hardware slot s carries logical channel (line*8 + (7 - s)).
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
  // 18 ns CS5368 t_d + board delay; verifies rising-edge capture at phase[1:0] == 2.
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

 // Wire-level biphase-mark decoder on AES3_A_TXP (6.144 MHz half-cell clock = PLL_OUT / 8).
 reg [7:0] aes_sr = 0;
 reg [5:0] aes_hc = 0;
 reg [3:0] aes_sub_a_idx = 0;
 reg       aes_in_sub_a = 0;
 reg       aes_cs_done = 0;
 reg [7:0] aes_cs_byte0 = 0;
 always @(negedge pll_out) if (dut.phase[2:0] == 3'd0) begin
  aes_sr <= {aes_sr[6:0], aes_ap};
  if (!aes_cs_done) begin
   if (aes_in_sub_a) begin
    if (aes_hc == 6'd53) begin
     // Half-cells 52..53 carry body bit 26 (Channel Status C); transition mid-cell => 1.
     aes_cs_byte0[aes_sub_a_idx[2:0]] <= aes_sr[0] ^ aes_ap;
    end
    if (aes_hc == 6'd55) begin
     aes_in_sub_a <= 1'b0;
     if (aes_sub_a_idx == 4'd7) aes_cs_done <= 1'b1;
     else aes_sub_a_idx <= aes_sub_a_idx + 4'd1;
    end else begin
     aes_hc <= aes_hc + 6'd1;
    end
   end else if (aes_sub_a_idx == 4'd0) begin
    // Z-preamble (frame 0, subframe A): 11101000 or complement 00010111
    if ({aes_sr[6:0], aes_ap} == 8'he8 || {aes_sr[6:0], aes_ap} == 8'h17) begin
     aes_in_sub_a <= 1'b1;
     aes_hc <= 6'd0;
    end
   end else begin
    // X-preamble (frames 1..7, subframe A): 11100010 or complement 00011101
    if ({aes_sr[6:0], aes_ap} == 8'he2 || {aes_sr[6:0], aes_ap} == 8'h1d) begin
     aes_in_sub_a <= 1'b1;
     aes_hc <= 6'd0;
    end
   end
  end
 end

 // Helpers
 integer i, errors = 0;
 reg [31:0] r, r2, st0, st1, st_loaded;
 reg [63:0] tk0, tk1, rx_ts;
 reg [31:0] meters[0:67];

 task automatic check(input cond, input [255:0] msg);
  begin
   if (!cond) begin
    $display("FAIL: %0s", msg);
    errors = errors + 1;
   end
  end
 endtask

 // Generic valid-FCS RMII frame injector on Port A (port_sel=0) or Port B (port_sel=1)
 reg [7:0] inj_buf[0:127];
 task automatic inject_good_frame(input port_sel, input integer nbytes);
  integer b, db;
  reg [31:0] fcs_crc;
  reg [7:0] cur;
  reg [1:0] d2;
  begin
   fcs_crc = 32'hffffffff;
   if (!port_sel) begin inj_a_en = 1; inj_a = 0; end
   else           begin inj_b_en = 1; inj_b = 0; end
   @(posedge dut.clk);
   for (b = 0; b < 7; b = b + 1) for (db = 0; db < 4; db = db + 1) begin
    if (!port_sel) inj_a = 3'b101; else inj_b = 3'b101;
    @(posedge dut.clk);
   end
   for (db = 0; db < 3; db = db + 1) begin
    if (!port_sel) inj_a = 3'b101; else inj_b = 3'b101;
    @(posedge dut.clk);
   end
   if (!port_sel) inj_a = 3'b111; else inj_b = 3'b111;
   @(posedge dut.clk);
   for (b = 0; b < nbytes; b = b + 1) begin
    cur = inj_buf[b];
    for (db = 0; db < 4; db = db + 1) begin
     d2 = cur[db*2 +: 2];
     fcs_crc = crc2(fcs_crc, d2);
     if (!port_sel) inj_a = {1'b1, d2}; else inj_b = {1'b1, d2};
     @(posedge dut.clk);
    end
   end
   for (b = 0; b < 4; b = b + 1) begin
    for (db = 0; db < 4; db = db + 1) begin
     d2 = ~fcs_crc[1:0];
     fcs_crc = fcs_crc >> 2;
     if (!port_sel) inj_a = {1'b1, d2}; else inj_b = {1'b1, d2};
     @(posedge dut.clk);
    end
   end
   if (!port_sel) inj_a = 0; else inj_b = 0;
   @(posedge dut.clk); @(posedge dut.clk);
   if (!port_sel) inj_a_en = 0; else inj_b_en = 0;
  end
 endtask

 // Frame injector on Port A with deliberate bad FCS
 task automatic inject_bad_fcs_a();
  integer b, db;
  reg [7:0] cur;
  begin
   inj_a_en = 1; inj_a = 0;
   @(posedge dut.clk);
   // Preamble + SFD
   for (b = 0; b < 7; b = b + 1) for (db = 0; db < 4; db = db + 1) begin
    inj_a = {1'b1, (db[0] ? 2'b01 : 2'b01)}; @(posedge dut.clk);
   end
   for (db = 0; db < 3; db = db + 1) begin inj_a = 3'b101; @(posedge dut.clk); end
   inj_a = 3'b111; @(posedge dut.clk);
   // 64 bytes with bad FCS (all 0xFF dst + garbage)
   for (b = 0; b < 64; b = b + 1) begin
    cur = (b < 6) ? 8'hff : (b == 12 ? 8'h89 : (b == 13 ? 8'h08 : b[7:0]));
    for (db = 0; db < 4; db = db + 1) begin
     inj_a = {1'b1, cur[db*2 +: 2]}; @(posedge dut.clk);
    end
   end
   inj_a = 0; @(posedge dut.clk); @(posedge dut.clk);
   inj_a_en = 0;
  end
 endtask

 // Monitor for P0-1 regression: record when gain_toggle is consumed on slot == 5
 reg saw_gain_slot5 = 0;
 always @(posedge pll_out) begin
  if ((dut.audio.gs[1] != dut.audio.gs[2]) && (dut.audio.slot == 4'd5))
   saw_gain_slot5 <= 1'b1;
 end

 // Simultaneous valid-FCS dual-port injector (Port A from inj_buf, Port B from inj_buf_b)
 reg [7:0] inj_buf_b[0:127];
 task automatic inject_good_frame_dual(input integer nbytes);
  integer b, db;
  reg [31:0] crc_a, crc_b;
  reg [7:0] cur_a, cur_b;
  reg [1:0] d2_a, d2_b;
  begin
   crc_a = 32'hffffffff;
   crc_b = 32'hffffffff;
   inj_a_en = 1; inj_a = 0;
   inj_b_en = 1; inj_b = 0;
   @(posedge dut.clk);
   for (b = 0; b < 7; b = b + 1) for (db = 0; db < 4; db = db + 1) begin
    inj_a = 3'b101; inj_b = 3'b101;
    @(posedge dut.clk);
   end
   for (db = 0; db < 3; db = db + 1) begin
    inj_a = 3'b101; inj_b = 3'b101;
    @(posedge dut.clk);
   end
   inj_a = 3'b111; inj_b = 3'b111;
   @(posedge dut.clk);
   for (b = 0; b < nbytes; b = b + 1) begin
    cur_a = inj_buf[b];
    cur_b = inj_buf_b[b];
    for (db = 0; db < 4; db = db + 1) begin
     d2_a = cur_a[db*2 +: 2];
     d2_b = cur_b[db*2 +: 2];
     crc_a = crc2(crc_a, d2_a);
     crc_b = crc2(crc_b, d2_b);
     inj_a = {1'b1, d2_a};
     inj_b = {1'b1, d2_b};
     @(posedge dut.clk);
    end
   end
   for (b = 0; b < 4; b = b + 1) begin
    for (db = 0; db < 4; db = db + 1) begin
     d2_a = ~crc_a[1:0]; crc_a = crc_a >> 2;
     d2_b = ~crc_b[1:0]; crc_b = crc_b >> 2;
     inj_a = {1'b1, d2_a};
     inj_b = {1'b1, d2_b};
     @(posedge dut.clk);
    end
   end
   inj_a = 0; inj_b = 0;
   @(posedge dut.clk); @(posedge dut.clk);
   inj_a_en = 0; inj_b_en = 0;
  end
 endtask

 initial begin
  for (i = 0; i < 32; i = i + 1) adc_val[i] = 24'h100000 + (i << 12);
  // Skip 20 ms CS2000 warm-up wait in simulation
  #200;
  dut.configure.warm = 20'hffff0;
  wait (dut.done === 1'b1);
  #2000;

  // TEST 1: CS2000 sequence (verify Reg 0x17 = 0x18 ClkOutUnl=1 and Ratio = 16.0)
  check(cs2000_cnt == 12, "CS2000 sent 12 commands");
  check(cs2000_cmds[2] == 24'h9e1718, "CS2000 Reg 0x17 == 0x18 (ClkOutUnl=1)");
  check(cs2000_cmds[6] == 24'h9e0601, "CS2000 Ratio MSB == 0x01 (16.0)");
  $display("PASS [1] CS2000 init verified (0x17=0x18, ratio=16.0)");

  // TEST 2: 100 MHz SPI ID + 64-bit TICK burst read + MDIO bit-bang
  spi_r32(REG_ID, r);
  check(r == REG_ID_MAGIC, "REG_ID == 0x53333202");
  spi_r64_tick(tk0);
  #5000;
  spi_r64_tick(tk1);
  // One 11-byte 4.5 MHz SPI read takes ~20 us + 5 us delay => ~1225 PLL_OUT ticks
  check(tk1 > tk0 && (tk1 - tk0) > 800 && (tk1 - tk0) < 2000, "64-bit PLL_OUT tick monotonic");

  // Atomic 64-bit latch across 32-bit wrap: cur_tick[31:0] wraps during the SPI dummy byte.
  dut.media.cycles = 64'h0000_0001_ffff_ff20;
  spi_r64_tick(tk0);
  spi_r64_tick(tk1);
  check(tk0 >= 64'h0000_0001_ffff_ff20 && tk0 < 64'h0000_0002_0000_0400, "64-bit tick atomic across 32-bit wrap");
  check(tk1 > tk0 && (tk1 - tk0) < 2000, "64-bit tick monotonic after 32-bit wrap");

  // MDIO bit-bang drive 1, drive 0, read external 1/0, and phy_rst_force
  spi_w32(REG_PHY_MDIO, 32'h00000008); // assert reset
  #200; check(phy_rst_n === 1'b0, "phy_rst_n forced low");
  spi_w32(REG_PHY_MDIO, 32'h00000000); // release reset
  #200; check(phy_rst_n === 1'b1, "phy_rst_n released");
  spi_w32(REG_PHY_MDIO, 32'h00000005); // OE=1, OUT=0, MDC=1
  #200; check(phy_mdc === 1'b1 && phy_mdio === 1'b0, "MDIO drives 0 with MDC=1");
  spi_w32(REG_PHY_MDIO, 32'h00000000); // release OE
  mdio_drv_en = 1; mdio_drv_val = 0; #200;
  spi_r32(REG_PHY_MDIO, r);
  check(r[4] == 1'b0 && r[5] == 1'b1, "MDIO reads external 0");
  mdio_drv_val = 1; #200;
  spi_r32(REG_PHY_MDIO, r);
  check(r[4] == 1'b1, "MDIO reads external 1");
  mdio_drv_en = 0;
  $display("PASS [2] 100 MHz SPI, 64-bit tick burst, and MDIO BIDIR verified");

  // TEST 3: ST_LOAD exact phase jam with past tick
  spi_r64_tick(tk0);
  #25000; // ~1.2 samples later
  spi_w32(REG_ST_LOAD_TLO, tk0[31:0]);
  spi_w32(REG_ST_LOAD_THI, tk0[63:32]);
  spi_w32(REG_ST_LOAD_VAL, 32'h12340000);
  #45000; // wait > 2 audio samples
  spi_r32(REG_ST_NOW, st_loaded);
  check(st_loaded >= 32'h12340002 && st_loaded <= 32'h12340008, "ST_LOAD jumped sample_time accurately");
  $display("PASS [3] ST_LOAD phase jam verified (st=0x%08x)", st_loaded);

  // TEST 4: 0x88B5 LAG probe A -> B + 64-bit SFD tick + Port B RX gate blocking
  spi_w32(REG_MAC_HI, 32'h0267aabb);
  spi_w32(REG_MAC_LO, 32'h0000ccdd);
  // Enable Port A TX/RX + Port B RX (ProbeA mode) + codec_nrst
  spi_w32(REG_CTRL, 32'h000000d8);
  loop_ab = 1;
  for (i = 0; i < 60; i = i + 1) tx_frame[i] = 8'h00;
  for (i = 0; i < 6; i = i + 1) tx_frame[i] = 8'hff;
  tx_frame[6]=8'h02; tx_frame[7]=8'h67; tx_frame[8]=8'haa; tx_frame[9]=8'hbb; tx_frame[10]=8'hcc; tx_frame[11]=8'hdd;
  tx_frame[12]=8'h88; tx_frame[13]=8'hb5;
  tx_frame[14]="S"; tx_frame[15]="3"; tx_frame[16]="2"; tx_frame[17]="L"; tx_frame[18]="A"; tx_frame[19]="G";
  tx_frame[20]=8'h78; tx_frame[21]=8'h56; tx_frame[22]=8'h34; tx_frame[23]=8'h12;
  spi_write_ctrl_tx(60);
  spi_r64_tick(tk0);
  spi_w32(REG_TX_CTRL, 32'd60); // Port A, len 60, no patch
  #25000;
  spi_r32(REG_RX_CTRL, r);
  check(r[15:12] == 4'd1 && r[11] == 1'b1 && r[10:0] == 11'd60, "0x88B5 probe received on Port B");
  spi_r32(REG_RX_TS_LO, r); spi_r32(REG_RX_TS_HI, r2);
  rx_ts = {r2, r};
  check(rx_ts > tk0 && (rx_ts - tk0) < 2000, "0x88B5 probe carries valid 64-bit SFD tick");
  spi_read_ctrl_rx(24);
  check(rx_frame[12] == 8'h88 && rx_frame[13] == 8'hb5 && rx_frame[20] == 8'h78, "0x88B5 payload exact");
  spi_w32(REG_RX_CTRL, 32'd1); // pop

  // Now disable Port B RX (SingleA mode) and resend probe -> must NOT enter FIFO!
  spi_w32(REG_CTRL, 32'h00000058); // Port A TX/RX only, Port B RX=0
  spi_w32(REG_TX_CTRL, 32'd60);
  #25000;
  spi_r32(REG_RX_CTRL, r);
  check(r[15:12] == 4'd0, "Port B RX gate blocks looped broadcast probe");
  $display("PASS [4] 0x88B5 probe + 64-bit SFD tick + Port B RX gate verified");

  // TEST 5: sync.03 t3 SFD hardware patch (with live FCS recalculation)
  spi_w32(REG_CTRL, 32'h000000f8); // Dual TX+RX + codec_nrst
  for (i = 0; i < 64; i = i + 1) tx_frame[i] = 8'h00;
  tx_frame[0]=8'h02; tx_frame[1]=8'h67; tx_frame[2]=8'haa; tx_frame[3]=8'hbb; tx_frame[4]=8'hcc; tx_frame[5]=8'hdd;
  tx_frame[6]=8'h02; tx_frame[7]=8'h67; tx_frame[8]=8'haa; tx_frame[9]=8'hbb; tx_frame[10]=8'hcc; tx_frame[11]=8'hdd;
  tx_frame[12]=8'h89; tx_frame[13]=8'h08;
  tx_frame[14]=8'h01; tx_frame[15]=8'h05; // proto 0x0501
  tx_frame[20]=8'h09; tx_frame[22]=8'h09; tx_frame[24]=8'h03; // SVC_SYNC OP_SYNC_03
  spi_write_ctrl_tx(64);
  spi_r32(REG_ST_NOW, st0);
  // Send on Port A with patch_st_en=1 at byte offset 56
  spi_w32(REG_TX_CTRL, (32'd56 << 16) | (32'd1 << 15) | 32'd64);
  #25000;
  spi_r32(REG_RX_CTRL, r);
  check(r[15:12] == 4'd1 && r[10:0] == 11'd64, "Patched sync.03 passed live FCS check on RX");
  spi_read_ctrl_rx(64);
  r2 = {rx_frame[59], rx_frame[58], rx_frame[57], rx_frame[56]};
  check(r2 >= st0 && r2 <= st0 + 32'd4, "Patched sync.03 t3 matches SFD sample_time");
  spi_w32(REG_RX_CTRL, 32'd1); // pop
  $display("PASS [5] sync.03 t3 SFD patch + live FCS verified (st0=0x%08x, t3=0x%08x)", st0, r2);

  // TEST 6: Bad FCS frame dropped with zero playback / control pollution
  loop_ab = 0;
  inject_bad_fcs_a();
  #2000;
  spi_r32(REG_CNT_BAD_A, r);
  spi_r32(REG_RX_CTRL, r2);
  check(r == 32'd1 && r2[15:12] == 4'd0, "Bad FCS counted and blocked from FIFO");
  $display("PASS [6] Bad FCS rejection verified");

  // TEST 7: Beacon on Port B (beacon_port=1) with active_token -> arrives on Port A control FIFO
  loop_ab = 1;
  spi_w32(REG_SHADOW_TOKEN, 32'hcafebabe);
  spi_w32(REG_BEACON_TRANS, 32'd2);
  spi_w32(REG_BEACON_VAL,   32'h12345678);
  spi_w32(REG_ACT_CTRL, 32'd2); // swap immediately to promote shadow_token -> active_token
  #45000;
  spi_r32(REG_ACTIVE_TOKEN, r);
  check(r == 32'hcafebabe, "Immediate bank swap promoted active_token");
  // Fast-forward beat divider to trigger beacon on Port B immediately
  dut.media.div = 13'd4798;
  spi_w32(REG_CTRL, 32'h000000fd); // beacon_en=1, vlan=0, beacon_port=1 (Port B), codec_nrst=1, Dual TX/RX
  #55000;
  spi_w32(REG_CTRL, 32'h000000f8); // turn off beacon_en
  spi_r32(REG_RX_CTRL, r);
  check(r[15:12] == 4'd1 && r[11] == 1'b0 && r[10:0] == 11'd84, "Port B beacon received on Port A control FIFO");
  spi_read_ctrl_rx(84);
  r2 = {rx_frame[67], rx_frame[66], rx_frame[65], rx_frame[64]};
  check(r2 == 32'hcafebabe, "Beacon carries active_token");
  spi_w32(REG_RX_CTRL, 32'd1); // pop
  $display("PASS [7] Selectable Port B hardware beacon verified");

  // TEST 8: ACT_ST bank swap, non-contiguous ch_map across word boundary, Q4.20 gain, and 68-slot meters.
  // Shadow bank TX stream 0 on Port A: fpp=8 (mode 0), 6 channels, ch_map = [0, 7, 15, 31, 0xFF, 3]
  spi_w32(REG_TX_TABLE_BASE + 0, (32'd6 << 4) | 32'd1); // en=1, port=A, fpp=8, ch=6
  spi_w32(REG_TX_TABLE_BASE + 1, 32'h0267aabb);
  spi_w32(REG_TX_TABLE_BASE + 2, 32'hccdd0011); // sid=0x0011
  spi_w32(REG_TX_TABLE_BASE + 4, 32'h1f0f0700); // ch_map[0..3] = [0, 7, 15, 31]
  spi_w32(REG_TX_TABLE_BASE + 5, 32'hffff03ff); // ch_map[4..7] = [0xFF, 3, 0xFF, 0xFF]

  // Shadow bank RX stream 0 (receives from Port B): fpp=8, 6 ch, latency=16, ch_map = [0, 1, 2, 3, 4, 5]
  spi_w32(REG_RX_TABLE_BASE + 0, (32'd16 << 10) | (32'd6 << 4) | 32'd1);
  spi_w32(REG_RX_TABLE_BASE + 1, 32'h0267aabb);
  spi_w32(REG_RX_TABLE_BASE + 2, 32'hccdd0011);
  spi_w32(REG_RX_TABLE_BASE + 4, 32'h03020100);
  spi_w32(REG_RX_TABLE_BASE + 5, 32'hffff0504);

  // Set ch 0 digital gain to +6 dB (~2.0 = 0x200000) with immediate step (delta=0)
  spi_w32(REG_GAIN_TARGET, 32'h00200000);
  spi_w32(REG_GAIN_COMMIT, 32'h00000000);

  // Arm ACT_ST 12 samples in the future with new token 0xdeadbeef
  spi_w32(REG_SHADOW_TOKEN, 32'hdeadbeef);
  spi_r32(REG_ST_NOW, st0);
  spi_w32(REG_ACT_ST, st0 + 32'd12);
  spi_w32(REG_ACT_CTRL, 32'd1); // arm scheduled swap
  spi_r32(REG_ACT_CTRL, r);
  check(r[0] == 1'b1, "ACT_ST swap armed");

  // Wait for ACT_ST swap + several fpp=8 frames + 16 samples playback
  #1200000; // 1.2 ms (~57 audio samples)
  spi_r32(REG_ACTIVE_TOKEN, r);
  check(r == 32'hdeadbeef, "ACT_ST atomic swap activated new token");
  spi_r32(REG_CNT_RX_ACC, r);
  check(r >= 32'd4, "Non-contiguous ch_map TX->RX audio frames accepted");
  spi_r32(REG_RX_FILL, r);
  check(r[31] == 1'b1, "REG_RX_FILL valid flag asserted after RX audio");

  // Snapshot and burst-read all 68 meter slots in ONE SPI transaction!
  spi_w32(REG_METER_CTRL, 32'd1);
  #45000;
  spi_r32(REG_METER_CTRL, r);
  check(r[0] == r[1], "Meter snapshot ack matched");
  spi_ncs = 1'b0; #150;
  begin : burst_meters
   reg [7:0] d, b3, b2, b1, b0;
   spi_byte({1'b0, REG_METER_BASE[14:8]}, d);
   spi_byte(REG_METER_BASE[7:0], d);
   spi_byte(8'h00, d);
   for (i = 0; i < 68; i = i + 1) begin
    spi_byte(8'h00, b3); spi_byte(8'h00, b2); spi_byte(8'h00, b1); spi_byte(8'h00, b0);
    meters[i] = {b3, b2, b1, b0};
   end
  end
  #150; spi_ncs = 1'b1; #250;
  // Ch 0 input had adc_val[0]=0x100000 * 2.0 gain => 0x200000; Ch 32..39 (AES IN) must be 0
  check(meters[0] == 32'h00200000, "Input meter[0] reflects AD_REVERSED + 2.0x Q4.20 gain");
  check(meters[32] == 32'd0 && meters[39] == 32'd0, "AES IN meter slots 32..39 are zero");
  // Output meter[40] (RX phys 0) non-zero; meter[44] (mapped from 0xFF) == 0; meter[45] (ch_map[5]=3) non-zero.
  check(meters[40] > 32'd0, "Output meter[40] non-zero");
  check(meters[44] == 32'd0, "Output meter[44] (mapped from 0xFF) is silent");
  check(meters[45] > 32'd0, "Output meter[45] (cross-word ch_map[5]=3) non-zero");
  $display("PASS [8] ACT_ST swap, non-contiguous ch_map (incl. 0xFF & cross-word), +6dB Q4.20 gain, 68-slot burst meters verified");

  // TEST 9: AES3_A_TXP biphase-mark decoded Channel Status Byte 0 == 0x91 (Pro, PCM, No Emphasis, 48 kHz).
  check(aes_cs_done && aes_cs_byte0 == 8'h91, "AES3_A_TXP BMC-decoded Channel Status Byte 0 == 0x91");
  $display("PASS [9] AES3_A_TXP BMC-decoded Channel Status Byte 0 == 0x%02x verified", aes_cs_byte0);

  // ==================== TRI-PROTOCOL HARDWARE SMOKE TESTS ====================

  // TEST 10: REG_CAP_ID, REG_TX_CTRL busy-safe/abort/egress SFD timestamping
  spi_r32(REG_CAP_ID, r);
  check(r == REG_CAP_TRI_V1, "REG_CAP_ID == 0x54524901");
  // Stop SG streams first so Port A/B are quiet for control tests
  spi_w32(REG_TX_TABLE_BASE + 0, 32'd0);
  spi_w32(REG_RX_TABLE_BASE + 0, 32'd0);
  spi_w32(REG_ACT_CTRL, 32'd2);
  #45000;
  // Invalid length (< 60) must reject with tx_aborted=1 and sending=0
  spi_w32(REG_TX_CTRL, 32'd40);
  spi_r32(REG_TX_CTRL, r);
  check(r[0] == 1'b0 && r[1] == 1'b1, "REG_TX_CTRL rejects len<60 with tx_aborted=1");
  spi_w32(REG_SMART_CLR, 32'h0000_0020); // clear tx_aborted
  spi_r32(REG_TX_CTRL, r);
  check(r[1] == 1'b0, "REG_SMART_CLR[5] clears tx_aborted");
  // Valid submit with tx_ts_arm=1 captures sticky egress SFD timestamp
  spi_r64_tick(tk0);
  spi_w32(REG_TX_CTRL, (32'd1 << 27) | 32'd60); // Port A, len 60, tx_ts_arm=1
  // Busy-safe: immediate second write while sending must be ignored (not set tx_aborted)
  spi_w32(REG_TX_CTRL, 32'd40);
  #25000;
  spi_r32(REG_SMART_STAT, r);
  check(r[27] == 1'b1 && r[28] == 1'b0, "tx_ts_valid=1 on Port A after tx_ts_arm frame");
  spi_r32(REG_TX_TS_LO, r); spi_r32(REG_TX_TS_HI, r2);
  rx_ts = {r2, r};
  check(rx_ts > tk0 && (rx_ts - tk0) < 3000, "Egress SFD timestamp within expected range");
  // Second tx_ts_arm while tx_ts_valid==1 must be rejected with tx_aborted=1
  spi_w32(REG_TX_CTRL, (32'd1 << 27) | 32'd60);
  spi_r32(REG_TX_CTRL, r);
  check(r[0] == 1'b0 && r[1] == 1'b1, "REG_TX_CTRL rejects tx_ts_arm while tx_ts_valid==1");
  spi_w32(REG_SMART_CLR, 32'h0000_0028); // clear tx_ts_valid & tx_aborted
  spi_r32(REG_SMART_STAT, r);
  check(r[27] == 1'b0, "REG_SMART_CLR[3] clears tx_ts_valid");
  $display("PASS [10] REG_CAP_ID, REG_TX_CTRL busy/abort, and egress SFD TS verified");

  // TEST 11: 0x88DD isolation, wire-FCS broadcast mirror, and MAC_S self-echo bridge kill
  loop_ab = 0;
  // Drain any queued control RX frames
  for (i = 0; i < 8; i = i + 1) spi_w32(REG_RX_CTRL, 32'd1);
  // Clear all smart flags & enable switch_fwd_en + ip_ctrl_rx_en
  spi_w32(REG_SMART_CLR, 32'h0000_0fff);
  spi_w32(REG_TRI_CTRL, (32'd1 << 8) | (32'd1 << 4)); // ip_ctrl_rx_en=1, switch_fwd_en=1
  // Inject valid-FCS EtherType 0x88DD frame on Port A -> must set a50_cand_a, NOT eth_seen_a, NOT ctrl FIFO
  for (i = 0; i < 64; i = i + 1) inj_buf[i] = 8'h11 + i[7:0];
  for (i = 0; i < 6; i = i + 1) inj_buf[i] = 8'hff;
  inj_buf[6]=8'h00; inj_buf[7]=8'h11; inj_buf[8]=8'h22; inj_buf[9]=8'h33; inj_buf[10]=8'h44; inj_buf[11]=8'h55;
  inj_buf[12]=8'h88; inj_buf[13]=8'hdd;
  inject_good_frame(1'b0, 64);
  #2000;
  spi_r32(REG_SMART_BCAST, r);
  spi_r32(REG_RX_CTRL, r2);
  check(r[27] == 1'b1 && r[25] == 1'b0 && r2[15:12] == 4'd0, "0x88DD sets a50_cand_a only (no eth_seen_a, no ctrl FIFO)");
  // Inject identical non-self broadcast ARP on Port A then Port B -> must latch dup_bcast_alert + eth_seen_a/b
  inj_buf[12]=8'h08; inj_buf[13]=8'h06; inj_buf[20]=8'haa;
  inject_good_frame(1'b0, 64);
  #2000;
  spi_r32(REG_SMART_BCAST, r);
  check(r[25] == 1'b1 && r[7:0] == 8'd1, "Port A broadcast increments bcast_uniq_a and sets eth_seen_a");
  inject_good_frame(1'b1, 64);
  #2000;
  spi_r32(REG_SMART_STAT, r);
  spi_r32(REG_SMART_BCAST, r2);
  check(r[1] == 1'b1 && r2[26] == 1'b1 && r2[15:8] == 8'd1, "Mirrored wire-FCS broadcast latches dup_bcast_alert");
  // Inject self-echo from MAC_S (MAC_M ^ 0x0080_0000_0000 = 02:E7:aa:bb:cc:dd) -> probe_echo_lock + bridge_idle
  spi_w32(REG_SMART_CLR, 32'h0000_0082); // clear dup_bcast & probe_echo
  inj_buf[6]=8'h02; inj_buf[7]=8'he7; inj_buf[8]=8'haa; inj_buf[9]=8'hbb; inj_buf[10]=8'hcc; inj_buf[11]=8'hdd;
  inj_buf[20]=8'h55;
  inject_good_frame(1'b0, 64);
  #2000;
  spi_r32(REG_SMART_BCAST, r);
  check(r[16] == 1'b1 && r[24] == 1'b1, "MAC_S self-echo latches probe_echo_lock and keeps bridge_idle");
  spi_w32(REG_TRI_CTRL, 32'd0);
  spi_w32(REG_SMART_CLR, 32'h0000_0fff);
  for (i = 0; i < 8; i = i + 1) spi_w32(REG_RX_CTRL, 32'd1);
  $display("PASS [11] 0x88DD isolation, wire-FCS mirror alert, and MAC_S self-echo kill verified");

  // TEST 12: Slot-preserving bank swap (unchanged Port A stream 0 preserves queue across LAG promotion)
  loop_ab = 1;
  // Program stream 0 on Port A in shadow bank & swap it active
  spi_w32(REG_TX_TABLE_BASE + 0, (32'd4 << 4) | 32'd1); // en=1, port=A, fpp=8, ch=4
  spi_w32(REG_TX_TABLE_BASE + 1, 32'h0267aabb);
  spi_w32(REG_TX_TABLE_BASE + 2, 32'hccdd0022);
  spi_w32(REG_TX_TABLE_BASE + 4, 32'h03020100);
  spi_w32(REG_ACT_CTRL, 32'd2);
  #250000;
  // Mirror identical stream 0 + add stream 1 on Port B into shadow bank, then swap
  spi_w32(REG_TX_TABLE_BASE + 0, (32'd4 << 4) | 32'd1);
  spi_w32(REG_TX_TABLE_BASE + 1, 32'h0267aabb);
  spi_w32(REG_TX_TABLE_BASE + 2, 32'hccdd0022);
  spi_w32(REG_TX_TABLE_BASE + 4, 32'h03020100);
  spi_w32(REG_TX_TABLE_BASE + 16 + 0, (32'd4 << 4) | 32'd3); // en=1, port=B, fpp=8, ch=4
  spi_w32(REG_TX_TABLE_BASE + 16 + 1, 32'h0267aabb);
  spi_w32(REG_TX_TABLE_BASE + 16 + 2, 32'hccdd0023);
  spi_w32(REG_TX_TABLE_BASE + 16 + 4, 32'h07060504);
  spi_w32(REG_ACT_CTRL, 32'd2);
  #300000;
  spi_r32(REG_CNT_TX_LOST_A, r);
  spi_r32(REG_SMART_BCAST, r2);
  check(r == 32'd0 && r2[18] == 1'b0, "Slot-preserving swap kept Port A stream 0 with 0 lost and bank_busy=0");
  // Disable SG TX streams cleanly
  spi_w32(REG_TX_TABLE_BASE + 0, 32'd0);
  spi_w32(REG_TX_TABLE_BASE + 16 + 0, 32'd0);
  spi_w32(REG_ACT_CTRL, 32'd2);
  #45000;
  $display("PASS [12] Slot-preserving bank swap verified");

  // TEST 13: Bank 0/1 synchronized REG_GAIN_EXEC (incl. ch0 phase==0) & dig_mute
  // Stage ch0 (Bank 0) to 1.0x (0x100000) and ch16 (Bank 1) to 2.0x (0x200000)
  spi_w32(REG_GAIN_TARGET, 32'h00100000);
  spi_w32(REG_GAIN_COMMIT, (32'd1 << 29) | (32'd0 << 24) | 32'd0);
  spi_w32(REG_GAIN_TARGET, 32'h00200000);
  spi_w32(REG_GAIN_COMMIT, (32'd1 << 29) | (32'd16 << 24) | 32'd0);
  spi_r32(REG_GAIN_EXEC, r);
  // Arm both Bank 0 and Bank 1 at phys_sample + 4
  spi_w32(REG_GAIN_EXEC, (32'd3 << 16) | ((r[15:0] + 16'd4) & 16'hffff));
  spi_r32(REG_GAIN_EXEC, r2);
  check(r2[16] == 1'b1 && r2[17] == 1'b1, "REG_GAIN_EXEC shows pending_b0=1 & pending_b1=1");
  #160000; // ~8 audio samples
  spi_r32(REG_GAIN_EXEC, r2);
  check(r2[16] == 1'b0 && r2[17] == 1'b0, "REG_GAIN_EXEC pending_b0/b1 cleared after target phys_sample");
  // Trigger meter snapshot twice to read fresh post-commit input peaks for ch0 & ch16
  spi_w32(REG_METER_CTRL, 32'd1); #45000;
  spi_w32(REG_METER_CTRL, 32'd1); #45000;
  spi_r32(REG_METER_BASE + 0, r);
  spi_r32(REG_METER_BASE + 16, r2);
  // adc_val[0]=0x100000 * 1.0 = 0x100000; adc_val[16]=0x110000 * 2.0 = 0x220000
  check(r == 32'h00100000 && r2 == 32'h00220000, "Bank 0 ch0 & Bank 1 ch16 staged gains committed cleanly");
  $display("PASS [13] Bank 0/1 REG_GAIN_EXEC synchronized commit verified");

  // TEST 14: AES67 TX -> RX loopback with 28-ch clamp (base=24, count=8 -> outputs 24..27) + atomic shadow commit
  loop_ab = 1;
  spi_w32(REG_AES67_SRC_IP, 32'hc0a8010a);     // 192.168.1.10
  spi_w32(REG_AES67_TX_MCAST, 32'hef450001);   // 239.69.0.1
  spi_w32(REG_AES67_TX_PTP_OFF, 32'h00010000); // ptp_off = 0x10000
  spi_w32(REG_AES67_TX_CFG, (32'd5004 << 16) | (32'd98 << 8)); // port 5004, PT 98, en=0
  spi_w32(REG_AES67_RX_PT, 32'h00000062);      // slot 0 expects PT 98
  // Match RX offset so rtp_ts - rx_off = now - 48 -> compute rx_off = (phys_now + 0x10000) - now
  spi_r32(REG_ST_NOW, st0);
  spi_r32(REG_GAIN_EXEC, r); // phys_now[15:0]
  // Note: use exact dut.phys_now to set exact PTP->ST offset in sim
  spi_w32(REG_AES67_RX_OFF0, (dut.phys_now + 32'h00010000) - st0);
  // Slot 0: dst=239.69.0.1, port=5004, base=24, count=8, lat/4=24 (96 samples -> ahead=48)
  spi_w32(REG_AES67_RX_BASE + 1, (32'd24 << 25) | (32'd8 << 21) | (32'd24 << 16) | 32'd5004);
  spi_w32(REG_AES67_RX_BASE + 0, 32'hef450001);
  // Enable primary_proto=1 (AES67) + aes67_tx_en=1 + ring_clear_req
  spi_w32(REG_TRI_CTRL, (32'd1 << 12) | (32'd1 << 3) | 32'd1);
  #200000; // wait for 8192-cycle ring clear (164 us)
  spi_r32(REG_SMART_STAT, r);
  check(r[31] == 1'b0, "ring_clearing finished cleanly");
  // Atomic shadow commit of Stream 0 on Port A via REG_AES67_TX_SH + ACT_CTRL[2]=1
  spi_w32(REG_AES67_TX_SH, 32'h00000001); // stream 0 enabled on Port A
  spi_w32(REG_ACT_CTRL, 32'd6);           // swap_now=1 + apply_aes67_shadow=1
  #2500000; // 2.5 ms (>= 2 AES67 1 ms packets + playback)
  spi_r32(REG_AES67_TX_PKTS, r);
  spi_r32(REG_AES67_RX_PKTS, r2);
  check(r >= 32'd2 && r2 >= 32'd2, "AES67 TX->RX loopback passed 2+ packets (28-ch clamp base=24 count=8)");
  spi_w32(REG_METER_CTRL, 32'd1); #45000;
  spi_w32(REG_METER_CTRL, 32'd1); #45000;
  spi_r32(REG_METER_BASE + 64, r); // output ch 24 (meter slot 40+24=64)
  check(r > 32'd0, "AES67 RX output ch24 meter non-zero");
  // Test dig_mute forces output meter to 0 while input meter stays non-zero
  spi_w32(REG_TRI_CTRL, (32'd1 << 11) | (32'd1 << 3) | 32'd1); // dig_mute=1
  #100000;
  spi_w32(REG_METER_CTRL, 32'd1); #45000;
  spi_w32(REG_METER_CTRL, 32'd1); #45000;
  spi_r32(REG_METER_BASE + 64, r);
  spi_r32(REG_METER_BASE + 0, r2);
  check(r == 32'd0 && r2 > 32'd0, "dig_mute zeroes output ch24 while keeping input ch0 meter live");
  $display("PASS [14] AES67 TX/RX 28-ch clamp, atomic shadow commit, and dig_mute verified");

  // TEST 15: AES50 Port B forward/reverse cutover + pll_aux_inv & pll_unlock_sticky
  spi_w32(REG_TRI_CTRL, (32'd1 << 10) | (32'd1 << 2) | 32'd2); // primary=AES50, aes50_en=1, aes50_port=B
  #5000;
  spi_r32(REG_SMART_BCAST, r);
  check(r[17] == 1'b1 && r[19] == 1'b1 && r[31] == 1'b0, "AES50 forward cutover attached cleanly to Port B");
  // Reverse cutover back to Ethernet
  spi_w32(REG_TRI_CTRL, 32'd0);
  #5000;
  spi_r32(REG_SMART_BCAST, r);
  check(r[17] == 1'b0 && r[31] == 1'b0, "AES50 reverse cutover returned cleanly to Ethernet");
  // Verify pll_aux_inv polarity & pll_unlock_sticky (tb drives pll_aux=1, so pll_aux_inv=0 => unlocked, inv=1 => locked)
  spi_w32(REG_TRI_CTRL, (32'd1 << 13)); // pll_aux_inv=1 -> pll_lock_n = 1^1 = 0 -> locked!
  spi_w32(REG_SMART_CLR, (32'd1 << 11)); // clear pll_unlock_sticky
  #500;
  spi_r32(REG_SMART_STAT, r);
  spi_r32(REG_SMART_BCAST, r2);
  check(r[29] == 1'b1 && r2[30] == 1'b0, "pll_aux_inv=1 reports pll_locked=1 and clears pll_unlock_sticky");
  spi_w32(REG_TRI_CTRL, 32'd0); // pll_aux_inv=0 -> unlocked -> latches pll_unlock_sticky=1
  #500;
  spi_r32(REG_SMART_STAT, r);
  spi_r32(REG_SMART_BCAST, r2);
  check(r[29] == 1'b0 && r2[30] == 1'b1, "Unlock latches pll_unlock_sticky=1");
  $display("PASS [15] AES50 Port B forward/reverse cutover and pll_aux_inv/sticky verified");

  // ==================== R1 CODE-REVIEW REGRESSION TESTS ====================

  // TEST 16 (P0-1): Gain commit across all 16 arrival phases (explicitly hitting slot == 5)
  begin : test_p0_1_gain_slot5
   integer ph;
   reg [23:0] exp_goal, exp_delta;
   saw_gain_slot5 = 1'b0;
   for (ph = 0; ph < 24; ph = ph + 1) begin
    exp_goal  = 24'h00110000 + (ph[23:0] << 12);
    exp_delta = 24'h00001000 + ph[23:0];
    spi_w32(REG_GAIN_TARGET, {8'd0, exp_goal});
    wait (dut.audio.slot == ph[3:0]);
    @(posedge pll_out);
    spi_w32(REG_GAIN_COMMIT, (32'd3 << 24) | {8'd0, exp_delta});
    #2000;
    check(dut.audio.g_ram[32 + 3] == exp_goal && dut.audio.g_ram[64 + 3] == exp_delta,
          "P0-1 direct gain commit wrote BOTH goal and delta across all slot phases");
   end
   check(saw_gain_slot5 == 1'b1, "P0-1 direct gain commit sweep hit slot == 5 arrival phase");

   saw_gain_slot5 = 1'b0;
   for (ph = 0; ph < 24; ph = ph + 1) begin
    exp_goal  = 24'h00120000 + (ph[23:0] << 12);
    exp_delta = 24'h00002000 + ph[23:0];
    spi_w32(REG_GAIN_TARGET, {8'd0, exp_goal});
    wait (dut.audio.slot == ph[3:0]);
    @(posedge pll_out);
    spi_w32(REG_GAIN_COMMIT, (32'd1 << 29) | (32'd4 << 24) | {8'd0, exp_delta});
    #2000;
    check(dut.audio.g_ram[96 + 4] == exp_goal && dut.audio.g_ram[128 + 4] == exp_delta && dut.audio.stg_dirty[4] == 1'b1,
          "P0-1 staged gain commit wrote BOTH stg_goal, stg_delta, and stg_dirty across all slot phases");
   end
   check(saw_gain_slot5 == 1'b1, "P0-1 staged gain commit sweep hit slot == 5 arrival phase");
  end
  $display("PASS [16] P0-1 gain commit 2-step state (slot == 5 direct & staged) verified");

  // TEST 17 (P1-4): IGMP with IPv4 Router Alert (IHL=6) accepted to ctrl FIFO; invalid IHL/frag & AES67 IHL=6 rejected
  loop_ab = 0;
  for (i = 0; i < 8; i = i + 1) spi_w32(REG_RX_CTRL, 32'd1);
  spi_w32(REG_TRI_CTRL, (32'd1 << 8) | 32'd1); // ip_ctrl_rx_en=1, primary_proto=1 (AES67)
  for (i = 0; i < 64; i = i + 1) inj_buf[i] = 8'h00;
  // Dst MAC 01:00:5e:00:00:01, Src MAC 00:11:22:33:44:66, EtherType 0x0800
  inj_buf[0]=8'h01; inj_buf[1]=8'h00; inj_buf[2]=8'h5e; inj_buf[3]=8'h00; inj_buf[4]=8'h00; inj_buf[5]=8'h01;
  inj_buf[6]=8'h00; inj_buf[7]=8'h11; inj_buf[8]=8'h22; inj_buf[9]=8'h33; inj_buf[10]=8'h44; inj_buf[11]=8'h66;
  inj_buf[12]=8'h08; inj_buf[13]=8'h00;
  // IPv4 Ver=4 IHL=6 (0x46), len=32 (24B IP hdr + 8B IGMP), flags/frag=0x0000, proto=2 (IGMP), dst=224.0.0.1
  inj_buf[14]=8'h46; inj_buf[16]=8'h00; inj_buf[17]=8'h20;
  inj_buf[20]=8'h00; inj_buf[21]=8'h00; inj_buf[22]=8'h01; inj_buf[23]=8'd2;
  inj_buf[26]=8'hc0; inj_buf[27]=8'ha8; inj_buf[28]=8'h01; inj_buf[29]=8'h01;
  inj_buf[30]=8'he0; inj_buf[31]=8'h00; inj_buf[32]=8'h00; inj_buf[33]=8'h01;
  // Router Alert option (94 04 00 00) + IGMPv2 Query (11 64 ee 9b 00 00 00 00)
  inj_buf[34]=8'h94; inj_buf[35]=8'h04; inj_buf[36]=8'h00; inj_buf[37]=8'h00;
  inj_buf[38]=8'h11; inj_buf[39]=8'h64; inj_buf[40]=8'hee; inj_buf[41]=8'h9b;
  inject_good_frame(1'b0, 60);
  #3000;
  spi_r32(REG_RX_CTRL, r);
  check(r[15:12] == 4'd1 && r[10:0] == 11'd60, "P1-4 IGMPv2 with Router Alert (IHL=6) entered ctrl RX FIFO");
  spi_read_ctrl_rx(42);
  check(rx_frame[14] == 8'h46 && rx_frame[23] == 8'd2 && rx_frame[34] == 8'h94, "P1-4 IGMPv2 IHL=6 bytes intact");
  spi_w32(REG_RX_CTRL, 32'd1);
  // Invalid IHL=4 (0x44) must be rejected
  inj_buf[14]=8'h44;
  inject_good_frame(1'b0, 60);
  #3000;
  spi_r32(REG_RX_CTRL, r);
  check(r[15:12] == 4'd0, "P1-4 IGMP with invalid IHL=4 rejected");
  // Fragmented IHL=6 (MF=1) must be rejected
  inj_buf[14]=8'h46; inj_buf[20]=8'h20;
  inject_good_frame(1'b0, 60);
  #3000;
  spi_r32(REG_RX_CTRL, r);
  check(r[15:12] == 4'd0, "P1-4 fragmented IGMP IHL=6 rejected");
  // AES67 media RX with IHL=6 must remain strictly rejected (8'h45 only)
  spi_r32(REG_AES67_RX_PKTS, r2);
  inj_buf[14]=8'h46; inj_buf[20]=8'h40; inj_buf[23]=8'd17;
  inj_buf[30]=8'hef; inj_buf[31]=8'h45; inj_buf[32]=8'h00; inj_buf[33]=8'h01;
  inj_buf[36]=8'h13; inj_buf[37]=8'h8c; // 5004
  inj_buf[42]=8'h80; inj_buf[43]=8'd98;
  inject_good_frame(1'b0, 60);
  #3000;
  spi_r32(REG_AES67_RX_PKTS, r);
  check(r == r2, "P1-4 AES67 media RX keeps strict IHL=5 (8'h45)");
  $display("PASS [17] P1-4 IGMP Router Alert (IHL=6) accept & strict AES67 IHL=5 verified");

  // TEST 18 (P1-1): Forward AES50 cutover racing with same-cycle Ethernet TX grant (while TX_EN is still 0)
  loop_ab = 1;
  spi_w32(REG_TRI_CTRL, (32'd1 << 8)); // ip_ctrl_rx_en=1, aes50_en=0
  for (i = 0; i < 8; i = i + 1) spi_w32(REG_RX_CTRL, 32'd1);
  for (i = 0; i < 60; i = i + 1) tx_frame[i] = 8'h00;
  for (i = 0; i < 6; i = i + 1) tx_frame[i] = 8'hff;
  tx_frame[6]=8'h02; tx_frame[7]=8'h67; tx_frame[8]=8'haa; tx_frame[9]=8'hbb; tx_frame[10]=8'hcc; tx_frame[11]=8'hdd;
  tx_frame[12]=8'h88; tx_frame[13]=8'hb5; tx_frame[20]=8'h5a;
  spi_write_ctrl_tx(60);
  begin : test_p1_1_cutover_race
   reg cutover_premature;
   cutover_premature = 1'b0;
   fork
    begin
     spi_w32(REG_TX_CTRL, 32'd60); // Port A, len 60
    end
    begin
     wait (dut.ctrl_grant_a === 1'b1);
     // Request AES50 cutover on Port A on the exact grant cycle (before TX_EN rises!)
     @(posedge dut.clk);
     dut.aes50_en   <= 1'b1;
     dut.aes50_port <= 1'b0;
     // Verify aes50_active never asserts while arb_a is non-IDLE
     while (dut.arb_a != 3'd0) begin
      @(posedge dut.clk);
      if (dut.aes50_active) cutover_premature = 1'b1;
     end
    end
   join
   #15000;
   check(!cutover_premature, "P1-1 aes50_active stayed 0 while Ethernet TX arb_a != ARB_IDLE");
   check(dut.aes50_active === 1'b1 && dut.aes50_port_active === 1'b0, "P1-1 AES50 cutover completed cleanly after drain");
   spi_r32(REG_RX_CTRL, r);
   check(r[15:12] == 4'd1 && r[11] == 1'b1 && r[10:0] == 11'd60, "P1-1 in-flight Ethernet frame arrived intact on Port B");
   spi_w32(REG_RX_CTRL, 32'd1);
  end
  spi_w32(REG_TRI_CTRL, 32'd0); // reverse cutover back to Ethernet
  #5000;
  check(dut.aes50_active === 1'b0, "P1-1 reverse cutover returned to Ethernet");
  $display("PASS [18] P1-1 forward AES50 cutover arb+idle48 drain race verified");

  // TEST 19 (P1-9): AES67 TX in-flight snapshot of src_ip / rtp_pt / udp_dport across mid-frame writes
  loop_ab = 1;
  spi_w32(REG_AES67_SRC_IP, 32'hc0a8010a);
  spi_w32(REG_AES67_TX_CFG, (32'd5004 << 16) | (32'd98 << 8) | 32'h01);
  spi_w32(REG_TRI_CTRL, (32'd1 << 3) | 32'd1); // aes67_tx_en=1, primary_proto=1
  wait (dut.a67tx.st == 2'd1); // ST_PRE right after grant
  check(dut.a67tx.cur_src_ip == 32'hc0a8010a && dut.a67tx.cur_pt == 8'd98 && dut.a67tx.cur_udp_dport == 16'd5004,
        "P1-9 AES67 TX latched initial src_ip/pt/dport at grant");
  // Mutate live registers mid-frame (1206 B frame ~96.5 us >> 26 us for 2 SPI writes)
  spi_w32(REG_AES67_SRC_IP, 32'h0a000001);
  spi_w32(REG_AES67_TX_CFG, (32'd5006 << 16) | (32'd99 << 8) | 32'h01);
  check(dut.a67tx.st == 2'd2 && dut.a67tx.cur_src_ip == 32'hc0a8010a &&
        dut.a67tx.cur_pt == 8'd98 && dut.a67tx.cur_udp_dport == 16'd5004,
        "P1-9 mid-frame SPI writes did not tear in-flight AES67 header snapshot");
  // Wait for next packet grant and verify it picks up the updated values
  wait (dut.a67tx.st == 2'd0);
  wait (dut.a67tx.st == 2'd1);
  check(dut.a67tx.cur_src_ip == 32'h0a000001 && dut.a67tx.cur_pt == 8'd99 && dut.a67tx.cur_udp_dport == 16'd5006,
        "P1-9 subsequent AES67 packet latched updated src_ip/pt/dport cleanly");
  spi_w32(REG_TRI_CTRL, 32'd0);
  #120000;
  $display("PASS [19] P1-9 AES67 TX grant-cycle header snapshot verified");

  // TEST 20 (P2-1): Switch storm bucket tokens==1 simultaneous dual-port arbitration
  loop_ab = 0;
  spi_w32(REG_SMART_CLR, 32'h0000_0fff);
  spi_w32(REG_TRI_CTRL, (32'd1 << 4)); // switch_fwd_en=1
  #2000;
  spi_r32(REG_SW_BCAST_DROP, r2);
  for (i = 0; i < 64; i = i + 1) begin inj_buf[i] = 8'h20 + i[7:0]; inj_buf_b[i] = 8'h60 + i[7:0]; end
  for (i = 0; i < 6; i = i + 1) begin inj_buf[i] = 8'hff; inj_buf_b[i] = 8'hff; end
  // Distinct non-self src MACs, EtherType 0x0806 (storm-subject broadcast)
  inj_buf[6]=8'h00;   inj_buf[7]=8'haa;   inj_buf[8]=8'h11;   inj_buf[9]=8'h22;   inj_buf[10]=8'h33;   inj_buf[11]=8'h01;
  inj_buf_b[6]=8'h00; inj_buf_b[7]=8'hbb; inj_buf_b[8]=8'h11; inj_buf_b[9]=8'h22; inj_buf_b[10]=8'h33; inj_buf_b[11]=8'h02;
  inj_buf[12]=8'h08;   inj_buf[13]=8'h06;
  inj_buf_b[12]=8'h08; inj_buf_b[13]=8'h06;
  dut.sw.tokens  = 6'd1;
  dut.sw.ref_cnt = 17'd0;
  dut.sw.tok_rr  = 1'b0;
  inject_good_frame_dual(64);
  #2000;
  spi_r32(REG_SW_BCAST_DROP, r);
  check(dut.sw.tokens == 6'd0 && dut.sw.tok_rr == 1'b1 && r == r2 + 32'd1,
        "P2-1 tokens==1 simultaneous burst granted only 1 direction and counted 1 drop (round 1)");
  // Round 2: priority alternates
  inj_buf[20] = 8'h91; inj_buf_b[20] = 8'h92;
  dut.sw.tokens  = 6'd1;
  dut.sw.ref_cnt = 17'd0;
  inject_good_frame_dual(64);
  #2000;
  spi_r32(REG_SW_BCAST_DROP, r);
  check(dut.sw.tokens == 6'd0 && dut.sw.tok_rr == 1'b0 && r == r2 + 32'd2,
        "P2-1 tokens==1 simultaneous burst toggled priority and counted 2nd drop (round 2)");
  spi_w32(REG_TRI_CTRL, 32'd0);
  $display("PASS [20] P2-1 storm bucket single-token dual-port arbitration verified");

  // TEST 21: 32-bit ST_NOW wrap-around across 0xFFFF_FFFF -> 0x0000_0000 (ACT_ST, SG TX->RX, AES67 TX->RX)
  begin : test21_wrap
   reg [31:0] r3, r4;
   // Clear any residual TX streams left in the inactive bank by earlier tests before enabling loopback
   loop_ab = 0;
   spi_w32(REG_TX_TABLE_BASE + 0, 32'd0);
   spi_w32(REG_TX_TABLE_BASE + 16 + 0, 32'd0);
   spi_w32(REG_RX_TABLE_BASE + 0, 32'd0);
   spi_w32(REG_ACT_CTRL, 32'd2);
   #45000;
   loop_ab = 1;
   spi_w32(REG_CTRL, 32'h000000f8); // Dual TX+RX + codec_nrst
   // Jam ST_NOW to 0xFFFF_FFE0 (32 samples before 32-bit wrap)
   spi_r64_tick(tk0);
   spi_w32(REG_ST_LOAD_TLO, tk0[31:0]);
   spi_w32(REG_ST_LOAD_THI, tk0[63:32]);
   spi_w32(REG_ST_LOAD_VAL, 32'hffff_ffe0);
   #60000; // ~3 samples so jam takes effect cleanly
   spi_r32(REG_ST_NOW, st0);
   check(st0 >= 32'hffff_ffe0, "ST_LOAD jammed near 32-bit wrap boundary (0xFFFF_FFE0+)");

   // Program SG TX+RX stream 0 in shadow bank (and ensure slot 1 is disabled) and arm ACT_ST across 0 at 0x0000_0008
   spi_w32(REG_SHADOW_TOKEN, 32'h57524150); // "WRAP"
   spi_w32(REG_TX_TABLE_BASE + 16 + 0, 32'd0);
   spi_w32(REG_TX_TABLE_BASE + 0, (32'd4 << 4) | 32'd1); // en=1, port=A, fpp=8, ch=4
   spi_w32(REG_TX_TABLE_BASE + 1, 32'h0267aabb);
   spi_w32(REG_TX_TABLE_BASE + 2, 32'hccdd0055); // sid=0x0055
   spi_w32(REG_TX_TABLE_BASE + 4, 32'h03020100);
   spi_w32(REG_RX_TABLE_BASE + 0, (32'd16 << 10) | (32'd4 << 4) | 32'd1); // lat=16, 4ch, fpp=8
   spi_w32(REG_RX_TABLE_BASE + 1, 32'h0267aabb);
   spi_w32(REG_RX_TABLE_BASE + 2, 32'hccdd0055);
   spi_w32(REG_RX_TABLE_BASE + 4, 32'h03020100);

   spi_r32(REG_CNT_RX_ACC, r2);
   spi_r32(REG_CNT_RX_REJ, r);
   spi_w32(REG_ACT_ST, 32'h0000_0008);
   spi_w32(REG_ACT_CTRL, 32'd1); // arm scheduled swap across wrap
   #40000; // still in 0xFFFF_FFxx -> MUST NOT fire early!
   spi_r32(REG_ACT_CTRL, r3);
   spi_r32(REG_ST_NOW, st0);
   check(r3[0] == 1'b1 && st0[31] == 1'b1, "ACT_ST across wrap did NOT fire prematurely while ST in 0xFFFF_FFxx");

   // Advance ~2.0 ms (~96 samples) across 0xFFFF_FFFF -> 0x0000_0040
   #2000000;
   spi_r32(REG_ST_NOW, st0);
   spi_r32(REG_ACT_CTRL, r3);
   spi_r32(REG_ACTIVE_TOKEN, r4);
   check(st0 < 32'h0000_1000 && r3[0] == 1'b0 && r4 == 32'h57524150,
         "ACT_ST fired accurately after 32-bit ST wrap to 0x0000_0008");
   spi_r32(REG_CNT_RX_ACC, r3);
   spi_r32(REG_CNT_RX_REJ, r4);
   $display("INFO [21a] post-ACT wrap: st=0x%08x acc=%0d->%0d rej=%0d->%0d", st0, r2, r3, r, r4);
   check(r3 >= r2 + 32'd4 && r4 == r,
         "SG TX->RX after wrap ACT_ST accepted 4+ frames with 0 rejects");

   // Now jam ST_NOW back to 0xFFFF_FFE0 while SG TX+RX stream is ALREADY ACTIVE so live frames cross 0xFFFF_FFFF -> 0x0000_0000!
   spi_r64_tick(tk0);
   spi_w32(REG_ST_LOAD_TLO, tk0[31:0]);
   spi_w32(REG_ST_LOAD_THI, tk0[63:32]);
   spi_w32(REG_ST_LOAD_VAL, 32'hffff_ffe0);
   #60000;
   spi_r32(REG_CNT_RX_ACC, r2);
   spi_r32(REG_CNT_RX_REJ, r);
   #1500000; // ~72 samples directly across 0xFFFF_FFE0 -> 0x0000_0028
   spi_r32(REG_ST_NOW, st0);
   spi_r32(REG_CNT_RX_ACC, r3);
   spi_r32(REG_CNT_RX_REJ, r4);
   $display("INFO [21b] live SG wrap: st=0x%08x acc=%0d->%0d rej=%0d->%0d", st0, r2, r3, r, r4);
   check(st0 < 32'h0000_1000 && r3 >= r2 + 32'd6 && r4 == r,
         "Live SG TX->RX accepted 6+ frames continuously across 32-bit ST wrap with 0 rejects");

   // Disable SG stream and test AES67 TX->RX across 32-bit ST wrap (0xFFFF_FFC0 -> 0x0000_0040)
   spi_w32(REG_TX_TABLE_BASE + 0, 32'd0);
   spi_w32(REG_RX_TABLE_BASE + 0, 32'd0);
   spi_w32(REG_ACT_CTRL, 32'd2);
   #45000;
   spi_r64_tick(tk0);
   spi_w32(REG_ST_LOAD_TLO, tk0[31:0]);
   spi_w32(REG_ST_LOAD_THI, tk0[63:32]);
   spi_w32(REG_ST_LOAD_VAL, 32'hffff_ffc0);
   #60000;
   spi_r32(REG_ST_NOW, st0);
   spi_w32(REG_AES67_SRC_IP, 32'hc0a8010a);
   spi_w32(REG_AES67_TX_MCAST, 32'hef450001);
   spi_w32(REG_AES67_TX_PTP_OFF, 32'h00010000);
   spi_w32(REG_AES67_TX_CFG, (32'd5004 << 16) | (32'd98 << 8) | 32'h01);
   spi_w32(REG_AES67_RX_PT, 32'h00000062);
   spi_w32(REG_AES67_RX_OFF0, (dut.phys_now + 32'h00010000) - st0);
   spi_w32(REG_AES67_RX_BASE + 0, 32'd0); // disable before re-enable to reset bind
   spi_w32(REG_AES67_RX_BASE + 1, (32'd24 << 25) | (32'd8 << 21) | (32'd0 << 16) | 32'd5004);
   spi_w32(REG_AES67_RX_BASE + 0, 32'hef450001);
   spi_r32(REG_AES67_RX_PKTS, r2);
   spi_r32(REG_AES67_RX_DROP, r);
   spi_w32(REG_TRI_CTRL, (32'd1 << 12) | (32'd1 << 3) | 32'd1); // primary=AES67, tx_en=1, ring_clr
   #2600000; // 2.6 ms (~125 samples, crossing 0xFFFF_FFFF -> 0x0000_0040)
   spi_r32(REG_ST_NOW, st0);
   spi_r32(REG_AES67_RX_PKTS, r3);
   spi_r32(REG_AES67_RX_DROP, r4);
   check(st0 < 32'h0000_1000 && r3 >= r2 + 32'd2 && r4 == r,
         "AES67 TX->RX accepted 2+ packets across 32-bit ST wrap with 0 drops");
   spi_w32(REG_TRI_CTRL, 32'd0);
   $display("PASS [21] 32-bit ST_NOW wrap-around (0xFFFF_FFFF -> 0x0000_0000) verified across ACT_ST, SG, and AES67");
  end

  if (errors == 0) begin
   $display("ALL 9 INTEGRATED FPGA TESTS PASSED");
   $display("ALL 21 TRI-PROTOCOL + LEGACY + REGRESSION FPGA TESTS PASSED");
  end else begin
   $display("INTEGRATED FPGA TESTS FAILED: %0d errors", errors);
   $fatal(1);
  end
  $finish;
 end
endmodule
