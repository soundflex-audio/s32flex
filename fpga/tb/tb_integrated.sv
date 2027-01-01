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
 wire dl_mclk, dl_bclk, dl_lrck;
 wire [7:0] dl_data;
 wire p16_ap, p16_am, p16_bp, p16_bm;
 wire aes_ap, aes_am, aes_bp, aes_bm, adat1, adat2;
 wire [3:0] stock_hi;
 wire phy_rst_n, phy_mdc;
 tri1 phy_mdio;
 reg  mdio_drv_en = 0, mdio_drv_val = 0;
 assign phy_mdio = mdio_drv_en ? mdio_drv_val : 1'bz;

 wire a_clk, a_txen, a_txd0, a_txd1;
 wire b_clk, b_txen, b_txd0, b_txd1;
 reg  loop_ab = 0; // 1 = cross-connect Port A TX -> Port B RX and Port B TX -> Port A RX
 reg  loop_aa = 0; // 1 = loop Port A TX -> Port A RX
 reg  loop_bb = 0; // 1 = loop Port B TX -> Port B RX
 reg  inj_a_en = 0; reg [2:0] inj_a = 0; reg inj_a_er = 0;
 reg  inj_b_en = 0; reg [2:0] inj_b = 0; reg inj_b_er = 0;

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
  .DL_MCLK(dl_mclk), .DL_BCLK(dl_bclk), .DL_LRCK(dl_lrck), .DL_DATA(dl_data),
  .P16_A_TXP(p16_ap), .P16_A_TXM(p16_am), .P16_B_TXP(p16_bp), .P16_B_TXM(p16_bm),
  .AES3_A_TXP(aes_ap), .AES3_A_TXM(aes_am), .AES3_B_TXP(aes_bp), .AES3_B_TXM(aes_bm),
  .ADAT1_TX(adat1), .ADAT2_TX(adat2), .STOCK_HI(stock_hi),
  .phy_rst_n_out(phy_rst_n), .phy_mdc_out(phy_mdc), .phy_mdio(phy_mdio),
  .aes50a_rmii_clk_out(a_clk), .aes50a_rmii_tx_en_out(a_txen), .aes50a_rmii_txd_0_out(a_txd0), .aes50a_rmii_txd_1_out(a_txd1),
  .aes50a_rmii_crs_dv_in(a_crs), .aes50a_rmii_rxd_0_in(a_rx0), .aes50a_rmii_rxd_1_in(a_rx1), .aes50a_rmii_rx_er_in(inj_a_er),
  .aes50a_clk1_rx_in(1'b0), .aes50a_clk1_rx_nen_out(unused_aux[0]), .aes50a_clk1_tx_en_out(unused_aux[1]), .aes50a_clk1_tx_out(unused_aux[2]),
  .aes50a_clk2_rx_in(1'b0), .aes50a_clk2_rx_nen_out(unused_aux[3]), .aes50a_clk2_tx_en_out(unused_aux[4]), .aes50a_clk2_tx_out(unused_aux[5]),
  .aes50b_rmii_clk_out(b_clk), .aes50b_rmii_tx_en_out(b_txen), .aes50b_rmii_txd_0_out(b_txd0), .aes50b_rmii_txd_1_out(b_txd1),
  .aes50b_rmii_crs_dv_in(b_crs), .aes50b_rmii_rxd_0_in(b_rx0), .aes50b_rmii_rxd_1_in(b_rx1), .aes50b_rmii_rx_er_in(inj_b_er),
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

 reg [7:0] tx_frame[0:1535];
 reg [7:0] rx_frame[0:1535];

 task automatic spi_byte_fast(input [7:0] tx_b, output [7:0] rx_b);
  integer k;
  begin
   rx_b = 0;
   for (k = 7; k >= 0; k = k - 1) begin
    spi_mosi = tx_b[k];
    #50;
    spi_clk = 1'b1;
    rx_b[k] = spi_miso;
    #50;
    spi_clk = 1'b0;
   end
  end
 endtask

 task automatic spi_write_ctrl_tx_fast(input integer nbytes);
  integer k; reg [7:0] d;
  begin
   spi_ncs = 1'b0; #100;
   spi_byte_fast({1'b1, REG_TX_WIN_BASE[14:8]}, d);
   spi_byte_fast(REG_TX_WIN_BASE[7:0], d);
   spi_byte_fast(8'h00, d);
   for (k = 0; k < nbytes; k = k + 1) spi_byte_fast(tx_frame[k], d);
   #100; spi_ncs = 1'b1; #150;
  end
 endtask

 task automatic spi_read_ctrl_rx_fast(input integer nbytes);
  integer k; reg [7:0] d;
  begin
   spi_ncs = 1'b0; #100;
   spi_byte_fast({1'b0, REG_RX_WIN_BASE[14:8]}, d);
   spi_byte_fast(REG_RX_WIN_BASE[7:0], d);
   spi_byte_fast(8'h00, d);
   for (k = 0; k < nbytes; k = k + 1) spi_byte_fast(8'h00, rx_frame[k]);
   #100; spi_ncs = 1'b1; #150;
  end
 endtask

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

 task automatic check(input cond, input [511:0] msg);
  begin
   if (!cond) begin
    $display("FAIL: %0s", msg);
    errors = errors + 1;
   end
  end
 endtask

 // Generic valid-FCS RMII frame injector on Port A (port_sel=0) or Port B (port_sel=1)
 reg [7:0] inj_buf[0:1535];
 reg [31:0] last_inj_fcs = 0;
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
   last_inj_fcs = ~fcs_crc;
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

 // Wire-level RMII TX decoder on Port B (verifies live forwarded payload & wire FCS in TEST 23)
 integer    mon_b_txen_cycles = 0;
 integer    mon_b_frames = 0;
 reg [7:0]  mon_b_buf[0:1535];
 integer    mon_b_len = 0;
 reg        mon_b_fcs_ok = 0;
 reg        mon_b_in = 0;
 reg [4:0]  mon_b_pre = 0;
 reg [1:0]  mon_b_di = 0;
 reg [7:0]  mon_b_sh = 0;
 reg [31:0] mon_b_crc = 32'hffffffff;
 integer    mon_b_idx = 0;

 always @(negedge dut.clk) begin
  if (b_txen) mon_b_txen_cycles <= mon_b_txen_cycles + 1;
  if (!mon_b_in) begin
   if ({b_txen, b_txd1, b_txd0} == 3'b101) begin
    if (mon_b_pre != 5'd31) mon_b_pre <= mon_b_pre + 5'd1;
   end else begin
    mon_b_pre <= 5'd0;
    if ({b_txen, b_txd1, b_txd0} == 3'b111 && mon_b_pre >= 5'd7) begin
     mon_b_in  <= 1'b1;
     mon_b_di  <= 2'd0;
     mon_b_idx <= 0;
     mon_b_crc <= 32'hffffffff;
    end
   end
  end else if (!b_txen) begin
   mon_b_in     <= 1'b0;
   mon_b_len    <= mon_b_idx;
   mon_b_fcs_ok <= (mon_b_di == 2'd0) && (mon_b_idx >= 64) && (mon_b_crc == 32'hdebb20e3);
   mon_b_frames <= mon_b_frames + 1;
  end else begin
   mon_b_crc <= crc2(mon_b_crc, {b_txd1, b_txd0});
   mon_b_sh  <= {b_txd1, b_txd0, mon_b_sh[7:2]};
   if (mon_b_di == 2'd3) begin
    mon_b_di <= 2'd0;
    if (mon_b_idx < 1536) mon_b_buf[mon_b_idx] <= {b_txd1, b_txd0, mon_b_sh[7:2]};
    mon_b_idx <= mon_b_idx + 1;
   end else begin
    mon_b_di <= mon_b_di + 2'd1;
   end
  end
 end

 // Wire-level RMII TX decoder on Port A (verifies FCS, AES67 seq/ts/IP csum, SG st in TEST 24 & 25)
 reg        mon_a_en = 0;
 integer    mon_a_fcs_bad = 0;
 integer    mon_a_ip_csum_bad = 0;
 integer    mon_a_sg_cnt = 0;
 reg [31:0] mon_a_sg_last_st = 0;
 integer    mon_a_a67_cnt[0:3];
 integer    mon_a_a67_seq_drops[0:3];
 reg [15:0] mon_a_a67_last_seq[0:3];
 reg [31:0] mon_a_a67_ts_log[0:15];
 reg [15:0] mon_a_a67_seq_log[0:15];
 integer    mon_a_a67_s0_log_cnt = 0;
 reg [7:0]  mon_a_buf[0:1535];
 reg        mon_a_in = 0;
 reg [4:0]  mon_a_pre = 0;
 reg [1:0]  mon_a_di = 0;
 reg [7:0]  mon_a_sh = 0;
 reg [31:0] mon_a_crc = 32'hffffffff;
 integer    mon_a_idx = 0;

 always @(negedge dut.clk) begin
  if (!mon_a_en) begin
   mon_a_in  <= 1'b0;
   mon_a_pre <= 5'd0;
  end else if (!mon_a_in) begin
   if ({a_txen, a_txd1, a_txd0} == 3'b101) begin
    if (mon_a_pre != 5'd31) mon_a_pre <= mon_a_pre + 5'd1;
   end else begin
    mon_a_pre <= 5'd0;
    if ({a_txen, a_txd1, a_txd0} == 3'b111 && mon_a_pre >= 5'd7) begin
     mon_a_in  <= 1'b1;
     mon_a_di  <= 2'd0;
     mon_a_idx <= 0;
     mon_a_crc <= 32'hffffffff;
    end
   end
  end else if (!a_txen) begin : mon_a_eof
   integer k, sid_a67;
   reg [19:0] ip_sum;
   reg [15:0] rseq;
   reg [31:0] rts;
   mon_a_in <= 1'b0;
   if (mon_a_di != 2'd0 || mon_a_idx < 64 || mon_a_crc != 32'hdebb20e3) begin
    mon_a_fcs_bad <= mon_a_fcs_bad + 1;
   end else if (mon_a_buf[12] == 8'h89 && mon_a_buf[13] == 8'h08 &&
                mon_a_buf[20] == 8'h01 && mon_a_buf[21] == 8'h00 &&
                mon_a_buf[22] == 8'h01 && mon_a_buf[23] == 8'h00 && mon_a_buf[24] == 8'h00) begin
    mon_a_sg_cnt     <= mon_a_sg_cnt + 1;
    mon_a_sg_last_st <= {mon_a_buf[43], mon_a_buf[42], mon_a_buf[41], mon_a_buf[40]};
   end else if (mon_a_buf[12] == 8'h08 && mon_a_buf[13] == 8'h00 &&
                mon_a_buf[14] == 8'h45 && mon_a_buf[23] == 8'd17 &&
                mon_a_buf[30] == 8'hef && mon_a_buf[31] == 8'h45 && mon_a_buf[42] == 8'h80) begin
    // Verify RFC 791 IPv4 header checksum
    ip_sum = 20'd0;
    for (k = 14; k < 34; k = k + 2) ip_sum = ip_sum + {4'd0, mon_a_buf[k], mon_a_buf[k+1]};
    ip_sum = {4'd0, ip_sum[15:0]} + {16'd0, ip_sum[19:16]};
    ip_sum = {4'd0, ip_sum[15:0]} + {16'd0, ip_sum[19:16]};
    if (ip_sum[15:0] != 16'hffff) mon_a_ip_csum_bad <= mon_a_ip_csum_bad + 1;
    sid_a67 = mon_a_buf[33] - 8'd1;
    if (sid_a67 >= 0 && sid_a67 < 4) begin
     rseq = {mon_a_buf[44], mon_a_buf[45]};
     rts  = {mon_a_buf[46], mon_a_buf[47], mon_a_buf[48], mon_a_buf[49]};
     if (mon_a_a67_cnt[sid_a67] > 0 && rseq != (mon_a_a67_last_seq[sid_a67] + 16'd1))
      mon_a_a67_seq_drops[sid_a67] <= mon_a_a67_seq_drops[sid_a67] + 1;
     mon_a_a67_last_seq[sid_a67] <= rseq;
     mon_a_a67_cnt[sid_a67]      <= mon_a_a67_cnt[sid_a67] + 1;
     if (sid_a67 == 0 && mon_a_a67_s0_log_cnt < 16) begin
      mon_a_a67_ts_log[mon_a_a67_s0_log_cnt]  <= rts;
      mon_a_a67_seq_log[mon_a_a67_s0_log_cnt] <= rseq;
      mon_a_a67_s0_log_cnt                    <= mon_a_a67_s0_log_cnt + 1;
     end
    end
   end
  end else begin
   mon_a_crc <= crc2(mon_a_crc, {a_txd1, a_txd0});
   mon_a_sh  <= {a_txd1, a_txd0, mon_a_sh[7:2]};
   if (mon_a_di == 2'd3) begin
    mon_a_di <= 2'd0;
    if (mon_a_idx < 1536) mon_a_buf[mon_a_idx] <= {a_txd1, a_txd0, mon_a_sh[7:2]};
    mon_a_idx <= mon_a_idx + 1;
   end else begin
    mon_a_di <= mon_a_di + 2'd1;
   end
  end
 end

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

 // Record when gain_toggle is consumed on slot == 5
 reg saw_gain_slot5 = 0;
 always @(posedge pll_out) begin
  if ((dut.audio.gs[1] != dut.audio.gs[2]) && (dut.audio.slot == 3'd5))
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
  // Restore hardware invariant cycles == {phys_sample, phase} after the wrap test poke.
  @(negedge pll_out);
  dut.media.cycles     = {22'd0, dut.media.phys_sample, dut.media.phase};
  dut.media.cyc_sample = dut.media.phys_sample;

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

  // TEST 7: Port B hardware beacon (SFD timestamp, 2-beacon sticky, w8/w9 activation, trans_state=5 guard)
  loop_ab = 1;
  spi_w32(REG_SHADOW_TOKEN, 32'hcafebabe);
  spi_w32(REG_BEACON_TRANS, 32'd2);
  spi_w32(REG_BEACON_VAL,   32'h12345678);
  spi_w32(REG_ACT_CTRL, 32'd2);
  #45000;
  spi_r32(REG_ACTIVE_TOKEN, r);
  check(r == 32'hcafebabe, "Immediate bank swap promoted active_token");
  // Beacon #1: beacon_en rising edge
  dut.media.div = 13'd4798;
  spi_w32(REG_CTRL, 32'h000000fd);
  #55000;
  spi_r32(REG_RX_CTRL, r);
  check(r[15:12] == 4'd1 && r[11] == 1'b0 && r[10:0] == 11'd84, "Port B beacon #1 received on Port A control FIFO");
  spi_read_ctrl_rx(84);
  check({rx_frame[59], rx_frame[58], rx_frame[57], rx_frame[56]} == 32'd1, "Beacon #1 carries sticky=1");
  check({rx_frame[67], rx_frame[66], rx_frame[65], rx_frame[64]} == 32'hcafebabe, "Beacon #1 carries active_token");
  check({rx_frame[71], rx_frame[70], rx_frame[69], rx_frame[68]} == 32'd0, "Beacon #1 idle next_token=0");
  check({rx_frame[75], rx_frame[74], rx_frame[73], rx_frame[72]} == 32'd1, "Beacon #1 idle activation_at=1");
  check({rx_frame[79], rx_frame[78], rx_frame[77], rx_frame[76]} == 32'd2, "Beacon #1 transition_state=2");
  check({rx_frame[83], rx_frame[82], rx_frame[81], rx_frame[80]} == 32'h12345678, "Beacon #1 transition_value");
  spi_w32(REG_RX_CTRL, 32'd1);

  // Beacon #2: armed future activation
  spi_r32(REG_ST_NOW, r);
  r2 = r + 32'd2048;
  spi_w32(REG_SHADOW_TOKEN, 32'hbeefa122);
  spi_w32(REG_ACT_ST, r2);
  spi_w32(REG_ACT_CTRL, 32'd1);
  spi_w32(REG_BEACON_TRANS, 32'd5);
  spi_w32(REG_BEACON_VAL, r2);
  dut.media.div = 13'd4798;
  #55000;
  spi_r32(REG_RX_CTRL, r);
  check(r[15:12] == 4'd1 && r[11] == 1'b0 && r[10:0] == 11'd84, "Port B beacon #2 received on Port A control FIFO");
  spi_read_ctrl_rx(84);
  check({rx_frame[59], rx_frame[58], rx_frame[57], rx_frame[56]} == 32'd1, "Beacon #2 carries sticky=1");
  check({rx_frame[67], rx_frame[66], rx_frame[65], rx_frame[64]} == 32'hcafebabe, "Beacon #2 keeps active_token");
  check({rx_frame[71], rx_frame[70], rx_frame[69], rx_frame[68]} == 32'hbeefa122, "Beacon #2 carries w8 next_token");
  check({rx_frame[75], rx_frame[74], rx_frame[73], rx_frame[72]} == r2, "Beacon #2 carries w9 activation_at");
  check({rx_frame[79], rx_frame[78], rx_frame[77], rx_frame[76]} == 32'd5, "Beacon #2 transition_state=5");
  check({rx_frame[83], rx_frame[82], rx_frame[81], rx_frame[80]} == r2, "Beacon #2 transition_value=act_st");
  spi_w32(REG_RX_CTRL, 32'd1);

  // Beacon #3: disarmed while trans_state == 5
  spi_w32(REG_ACT_CTRL, 32'd0);
  dut.media.div = 13'd4798;
  #55000;
  spi_w32(REG_CTRL, 32'h000000f8);
  spi_r32(REG_RX_CTRL, r);
  check(r[15:12] == 4'd1 && r[11] == 1'b0 && r[10:0] == 11'd84, "Port B beacon #3 received on Port A control FIFO");
  spi_read_ctrl_rx(84);
  check({rx_frame[59], rx_frame[58], rx_frame[57], rx_frame[56]} == 32'd0, "Beacon #3 clears sticky=0");
  check({rx_frame[71], rx_frame[70], rx_frame[69], rx_frame[68]} == 32'd0, "Beacon #3 clears w8 next_token");
  check({rx_frame[75], rx_frame[74], rx_frame[73], rx_frame[72]} == 32'd1, "Beacon #3 resets w9 activation_at=1");
  check({rx_frame[79], rx_frame[78], rx_frame[77], rx_frame[76]} == 32'd0, "Beacon #3 guards stale trans_state=5 -> 0");
  check({rx_frame[83], rx_frame[82], rx_frame[81], rx_frame[80]} == 32'd1, "Beacon #3 guards stale trans_value -> 1");
  spi_w32(REG_RX_CTRL, 32'd1);
  spi_w32(REG_SHADOW_TOKEN, 32'hcafebabe);
  spi_w32(REG_BEACON_TRANS, 32'd0);
  spi_w32(REG_BEACON_VAL, 32'd1);
  $display("PASS [7] Selectable Port B hardware beacon (sticky, w8/w9, anti-tear) verified");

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

  check(dut.rx.retiring && dut.rx_bank_busy, "retired descriptors protected");
  @(negedge dut.clk);
  force dut.rx.retired_st = 32'h00000004;
  force dut.rx.st = 32'hfffffffc;
  force dut.rx.session = 32'hcafebabe;
  #1; check(dut.rx.token_ok && dut.rx.use_shadow, "late old packet across wrap");
  force dut.rx.st = 32'h00000004;
  #1; check(!dut.rx.token_ok, "old token rejected at cutover");
  force dut.rx.session = 32'hdeadbeef;
  #1; check(dut.rx.token_ok && !dut.rx.use_shadow, "new token at cutover");
  release dut.rx.session; release dut.rx.st; release dut.rx.retired_st;
  spi_w32(REG_TRI_CTRL, 32'd1 << 22);
  #3000000;
  check(dut.audio.fade[0] == 0, "planned fade reaches zero");
  spi_w32(REG_TRI_CTRL, 0);
  #2600000;
  check(!dut.rx.retiring && dut.audio.fade[0] > 0, "retired bank released and gain recovering");
  check(dut.sg_playing, "active SG descriptor expects audio");
  begin : rx_diagnostics
   reg [31:0] n0, n1;
   spi_r32(REG_CNT_MISSES, n0);
   force dut.sg_playing = 1'b0;
   #500;
   force dut.audio.play_ok = 1'b0;
   #60000;
   spi_r32(REG_CNT_MISSES, n1);
   check(n1 == n0, "intentional stop excluded from misses");
   release dut.audio.play_ok;
   release dut.sg_playing;
   #80000;
   force dut.rx.token_ok = 0;
   #350000;
   release dut.rx.token_ok;
   spi_r32(REG_SG_TOKEN_REJ,n1);
   check(n1 != 0, "token reject counter");
   spi_r32(REG_CNT_MISSES,n1);
   check(n1 > n0, "unplanned loss still counted");
   force dut.rx.sg_win_ok = 0;
   force dut.rx.calc_ahead = -32'sd30;
   #350000;
   force dut.rx.calc_ahead = 32'd256;
   #350000;
   release dut.rx.calc_ahead;
   release dut.rx.sg_win_ok;
   spi_r32(REG_SG_WINDOW,n1);
   check(n1[31:16] != 0 && n1[15:0] != 0, "late and early counters");
  end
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
  // Test in_mute (MUTE ALL) zeroes input ch0 meter alongside dig_mute
  spi_w32(REG_TRI_CTRL, (32'd1 << 19) | (32'd1 << 11) | (32'd1 << 3) | 32'd1); // in_mute=1, dig_mute=1
  #100000;
  spi_w32(REG_METER_CTRL, 32'd1); #45000;
  spi_w32(REG_METER_CTRL, 32'd1); #45000;
  spi_r32(REG_METER_BASE + 64, r);
  spi_r32(REG_METER_BASE + 0, r2);
  check(r == 32'd0 && r2 == 32'd0, "in_mute zeroes input ch0 meter alongside dig_mute");
  $display("PASS [14] AES67 TX/RX 28-ch clamp, atomic shadow commit, dig_mute, and in_mute verified");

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

  // ==================== EDGE-CASE & ARBITRATION TESTS ====================

  // TEST 16: Gain commit across all arrival phases (including slot == 5)
  begin : test_gain_slot5
   integer ph;
   reg [23:0] exp_goal, exp_delta;
   saw_gain_slot5 = 1'b0;
   for (ph = 0; ph < 24; ph = ph + 1) begin
    exp_goal  = 24'h00110000 + (ph[23:0] << 12);
    exp_delta = 24'h00001000 + ph[23:0];
    spi_w32(REG_GAIN_TARGET, {8'd0, exp_goal});
    wait (dut.audio.slot == ph[2:0]);
    @(posedge pll_out);
    spi_w32(REG_GAIN_COMMIT, (32'd3 << 24) | {8'd0, exp_delta});
    #2000;
    check(dut.audio.g_ram[32 + 3] == exp_goal && dut.audio.g_ram[64 + 3] == exp_delta,
          "Direct gain commit wrote BOTH goal and delta across all slot phases");
   end
   check(saw_gain_slot5 == 1'b1, "Direct gain commit sweep hit slot == 5 arrival phase");

   saw_gain_slot5 = 1'b0;
   for (ph = 0; ph < 24; ph = ph + 1) begin
    exp_goal  = 24'h00120000 + (ph[23:0] << 12);
    exp_delta = 24'h00002000 + ph[23:0];
    spi_w32(REG_GAIN_TARGET, {8'd0, exp_goal});
    wait (dut.audio.slot == ph[2:0]);
    @(posedge pll_out);
    spi_w32(REG_GAIN_COMMIT, (32'd1 << 29) | (32'd4 << 24) | {8'd0, exp_delta});
    #2000;
    check(dut.audio.g_ram[96 + 4] == exp_goal && dut.audio.g_ram[128 + 4] == exp_delta && dut.audio.stg_dirty[4] == 1'b1,
          "Staged gain commit wrote BOTH stg_goal, stg_delta, and stg_dirty across all slot phases");
   end
   check(saw_gain_slot5 == 1'b1, "Staged gain commit sweep hit slot == 5 arrival phase");
  end
  $display("PASS [16] Gain commit 2-step state (slot == 5 direct & staged) verified");

  // TEST 17: IGMP with IPv4 Router Alert (IHL=6) accepted to ctrl FIFO; invalid IHL/frag & AES67 IHL=6 rejected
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
  check(r[15:12] == 4'd1 && r[10:0] == 11'd60, "IGMPv2 with Router Alert (IHL=6) entered ctrl RX FIFO");
  spi_read_ctrl_rx(42);
  check(rx_frame[14] == 8'h46 && rx_frame[23] == 8'd2 && rx_frame[34] == 8'h94, "IGMPv2 IHL=6 bytes intact");
  spi_w32(REG_RX_CTRL, 32'd1);
  inj_buf[14]=8'h44;
  inject_good_frame(1'b0, 60);
  #3000;
  spi_r32(REG_RX_CTRL, r);
  check(r[15:12] == 4'd0, "IGMP with invalid IHL=4 rejected");
  inj_buf[14]=8'h46; inj_buf[20]=8'h20;
  inject_good_frame(1'b0, 60);
  #3000;
  spi_r32(REG_RX_CTRL, r);
  check(r[15:12] == 4'd0, "Fragmented IGMP IHL=6 rejected");
  spi_r32(REG_AES67_RX_PKTS, r2);
  inj_buf[14]=8'h46; inj_buf[20]=8'h40; inj_buf[23]=8'd17;
  inj_buf[30]=8'hef; inj_buf[31]=8'h45; inj_buf[32]=8'h00; inj_buf[33]=8'h01;
  inj_buf[36]=8'h13; inj_buf[37]=8'h8c; // 5004
  inj_buf[42]=8'h80; inj_buf[43]=8'd98;
  inject_good_frame(1'b0, 60);
  #3000;
  spi_r32(REG_AES67_RX_PKTS, r);
  check(r == r2, "AES67 media RX keeps strict IHL=5 (8'h45)");
  $display("PASS [17] IGMP Router Alert (IHL=6) accept & strict AES67 IHL=5 verified");

  // TEST 18: Forward AES50 cutover racing with same-cycle Ethernet TX grant (while TX_EN is still 0)
  loop_ab = 1;
  spi_w32(REG_TRI_CTRL, (32'd1 << 8)); // ip_ctrl_rx_en=1, aes50_en=0
  for (i = 0; i < 8; i = i + 1) spi_w32(REG_RX_CTRL, 32'd1);
  for (i = 0; i < 60; i = i + 1) tx_frame[i] = 8'h00;
  for (i = 0; i < 6; i = i + 1) tx_frame[i] = 8'hff;
  tx_frame[6]=8'h02; tx_frame[7]=8'h67; tx_frame[8]=8'haa; tx_frame[9]=8'hbb; tx_frame[10]=8'hcc; tx_frame[11]=8'hdd;
  tx_frame[12]=8'h88; tx_frame[13]=8'hb5; tx_frame[20]=8'h5a;
  spi_write_ctrl_tx(60);
  begin : test_cutover_race
   reg cutover_premature;
   cutover_premature = 1'b0;
   fork
    begin
     spi_w32(REG_TX_CTRL, 32'd60); // Port A, len 60
    end
    begin
     wait (dut.ctrl_grant_a === 1'b1);
     // Request AES50 cutover on Port A on the exact grant cycle (before TX_EN rises)
     @(posedge dut.clk);
     dut.aes50_en   <= 1'b1;
     dut.aes50_port <= 1'b0;
     while (dut.arb_a != 3'd0) begin
      @(posedge dut.clk);
      if (dut.aes50_active) cutover_premature = 1'b1;
     end
    end
   join
   #15000;
   check(!cutover_premature, "aes50_active stayed 0 while Ethernet TX arb_a != ARB_IDLE");
   check(dut.aes50_active === 1'b1 && dut.aes50_port_active === 1'b0, "AES50 cutover completed cleanly after drain");
   spi_r32(REG_RX_CTRL, r);
   check(r[15:12] == 4'd1 && r[11] == 1'b1 && r[10:0] == 11'd60, "In-flight Ethernet frame arrived intact on Port B");
   spi_w32(REG_RX_CTRL, 32'd1);
  end
  spi_w32(REG_TRI_CTRL, 32'd0);
  #5000;
  check(dut.aes50_active === 1'b0, "Reverse cutover returned to Ethernet");
  $display("PASS [18] Forward AES50 cutover arb+idle48 drain race verified");

  // TEST 19: AES67 TX in-flight snapshot of src_ip / rtp_pt / udp_dport across mid-frame writes
  loop_ab = 1;
  spi_w32(REG_AES67_SRC_IP, 32'hc0a8010a);
  spi_w32(REG_AES67_TX_CFG, (32'd5004 << 16) | (32'd98 << 8) | 32'h01);
  spi_w32(REG_TRI_CTRL, (32'd1 << 3) | 32'd1); // aes67_tx_en=1, primary_proto=1
  wait (dut.a67tx.st == 2'd1); // ST_PRE right after grant
  check(dut.a67tx.cur_src_ip == 32'hc0a8010a && dut.a67tx.cur_pt == 8'd98 && dut.a67tx.cur_udp_dport == 16'd5004,
        "AES67 TX latched initial src_ip/pt/dport at grant");
  // Mutate live registers mid-frame (1206 B frame ~96.5 us >> 26 us for 2 SPI writes)
  spi_w32(REG_AES67_SRC_IP, 32'h0a000001);
  spi_w32(REG_AES67_TX_CFG, (32'd5006 << 16) | (32'd99 << 8) | 32'h01);
  check(dut.a67tx.st == 2'd2 && dut.a67tx.cur_src_ip == 32'hc0a8010a &&
        dut.a67tx.cur_pt == 8'd98 && dut.a67tx.cur_udp_dport == 16'd5004,
        "Mid-frame SPI writes did not tear in-flight AES67 header snapshot");
  wait (dut.a67tx.st == 2'd0);
  wait (dut.a67tx.st == 2'd1);
  check(dut.a67tx.cur_src_ip == 32'h0a000001 && dut.a67tx.cur_pt == 8'd99 && dut.a67tx.cur_udp_dport == 16'd5006,
        "Subsequent AES67 packet latched updated src_ip/pt/dport cleanly");
  spi_w32(REG_TRI_CTRL, 32'd0);
  #120000;
  $display("PASS [19] AES67 TX grant-cycle header snapshot verified");

  // TEST 20: Switch storm bucket tokens==1 simultaneous dual-port arbitration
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
        "tokens==1 simultaneous burst granted only 1 direction and counted 1 drop (round 1)");
  inj_buf[20] = 8'h91; inj_buf_b[20] = 8'h92;
  dut.sw.tokens  = 6'd1;
  dut.sw.ref_cnt = 17'd0;
  inject_good_frame_dual(64);
  #2000;
  spi_r32(REG_SW_BCAST_DROP, r);
  check(dut.sw.tokens == 6'd0 && dut.sw.tok_rr == 1'b0 && r == r2 + 32'd2,
        "tokens==1 simultaneous burst toggled priority and counted 2nd drop (round 2)");
  spi_w32(REG_TRI_CTRL, 32'd0);
  $display("PASS [20] Storm bucket single-token dual-port arbitration verified");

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

  // ==================== HARDWARE STRESS & EDGE-CASE TESTS (22..25) ====================

  // TEST 22: rx.control 8 KiB byte-ring wrap-around (0x1FFF -> 0x0000) & overflow recovery
  begin : test22_ctrl_ring
   integer f, b, bad_b, saw_wrap;
   reg [31:0] drop0, r3;
   reg [12:0] rbase;
   loop_ab = 0;
   spi_w32(REG_TRI_CTRL, 32'd0);
   spi_w32(REG_CTRL, 32'h0000_00f8);
   for (i = 0; i < 8; i = i + 1) spi_w32(REG_RX_CTRL, 32'd1);

   // 22a) Inject 11 x 1,000-byte valid SG control frames, popping each so writes wrap cleanly across 0x1FFF -> 0x0000
   saw_wrap = 0;
   for (f = 0; f < 11; f = f + 1) begin
    // Build deterministic 1000-byte SG non-audio control frame addressed to MAC_M
    inj_buf[0]=8'h02; inj_buf[1]=8'h67; inj_buf[2]=8'haa; inj_buf[3]=8'hbb; inj_buf[4]=8'hcc; inj_buf[5]=8'hdd;
    inj_buf[6]=8'h00; inj_buf[7]=8'h11; inj_buf[8]=8'h22; inj_buf[9]=8'h33; inj_buf[10]=8'h44; inj_buf[11]=8'h77;
    inj_buf[12]=8'h89; inj_buf[13]=8'h08; inj_buf[14]=8'h01; inj_buf[15]=8'h05;
    inj_buf[16]=8'h00; inj_buf[17]=8'h00; inj_buf[18]=8'h00; inj_buf[19]=8'h00;
    inj_buf[20]=8'h02; inj_buf[21]=8'h00; inj_buf[22]=8'h02; inj_buf[23]=8'h00; inj_buf[24]=8'h05;
    inj_buf[25]=f[7:0];
    for (b = 26; b < 1000; b = b + 1) inj_buf[b] = ((f * 37 + b * 13) ^ 8'ha5) & 8'hff;
    inject_good_frame(1'b0, 1000);
    #30000;
    spi_r32(REG_RX_CTRL, r);
    check(r[15:12] == 4'd1 && r[11] == 1'b0 && r[10:0] == 11'd1000,
          "TEST 22a: 1000-byte control frame received on Port A");
    rbase = dut.rx.c_rd_base;
    if (({1'b0, rbase} + 14'd1000) > 14'd8192) begin
     // Straddles 0x1FFF -> 0x0000: verify ALL 1,000 bytes via REG_RX_WIN_BASE!
     saw_wrap = saw_wrap + 1;
     spi_read_ctrl_rx_fast(1000);
     bad_b = 0;
     for (b = 0; b < 1000; b = b + 1) if (rx_frame[b] !== inj_buf[b]) bad_b = bad_b + 1;
     check(bad_b == 0, "TEST 22a: 1000-byte frame straddling 0x1FFF->0x0000 read back byte-exact");
    end else begin
     spi_read_ctrl_rx_fast(32);
     check(rx_frame[25] == f[7:0] && rx_frame[31] == inj_buf[31],
           "TEST 22a: non-wrapping 1000-byte frame header intact");
    end
    spi_w32(REG_RX_CTRL, 32'd1); // pop
   end
   check(saw_wrap >= 1, "TEST 22a: rx.control 8 KiB byte-ring actually wrapped across 0x1FFF->0x0000");

   // 22b) Stop popping -> overflow 8 KiB byte-ring (6x1200B=7200B fits, 7th drops) AND 8-slot desc FIFO (2x64B fits, 3rd drops)
   spi_r32(REG_CNT_CTRL_DROP, drop0);
   for (f = 0; f < 7; f = f + 1) begin
    inj_buf[25] = 8'h40 + f[7:0];
    for (b = 26; b < 1200; b = b + 1) inj_buf[b] = ((f * 53 + b * 7) ^ 8'h3c) & 8'hff;
    inject_good_frame(1'b0, 1200);
    #35000;
   end
   spi_r32(REG_CNT_CTRL_DROP, r);
   spi_r32(REG_RX_CTRL, r2);
   check(r == drop0 + 32'd1 && r2[15:12] == 4'd6,
         "TEST 22b: 7th 1200 B frame dropped on 8 KiB byte-ring overflow (fill=6, drop+1)");

   for (f = 0; f < 3; f = f + 1) begin
    inj_buf[25] = 8'h80 + f[7:0];
    for (b = 26; b < 64; b = b + 1) inj_buf[b] = ((f * 19 + b) ^ 8'h5a) & 8'hff;
    inject_good_frame(1'b0, 64);
    #10000;
   end
   spi_r32(REG_CNT_CTRL_DROP, r);
   spi_r32(REG_RX_CTRL, r2);
   check(r == drop0 + 32'd2 && r2[15:12] == 4'd8,
         "TEST 22b: 3rd 64 B frame dropped on 8-slot descriptor FIFO overflow (fill=8, drop+2)");

   // Verify already-queued frames remain byte-exact intact as we drain all 8 slots
   for (f = 0; f < 6; f = f + 1) begin
    spi_r32(REG_RX_CTRL, r);
    check(r[10:0] == 11'd1200, "TEST 22b: queued 1200 B frame length preserved");
    if (f == 0 || f == 5) begin
     spi_read_ctrl_rx_fast(1200);
     bad_b = 0;
     if (rx_frame[25] !== (8'h40 + f[7:0])) bad_b = bad_b + 1;
     for (b = 26; b < 1200; b = b + 1)
      if (rx_frame[b] !== (((f * 53 + b * 7) ^ 8'h3c) & 8'hff)) bad_b = bad_b + 1;
     check(bad_b == 0, "TEST 22b: queued 1200 B frame remained 100% byte-exact after overflow");
    end else begin
     spi_read_ctrl_rx_fast(32);
     check(rx_frame[25] == (8'h40 + f[7:0]), "TEST 22b: queued middle 1200 B frame tag intact");
    end
    spi_w32(REG_RX_CTRL, 32'd1);
   end
   for (f = 0; f < 2; f = f + 1) begin
    spi_r32(REG_RX_CTRL, r);
    check(r[10:0] == 11'd64, "TEST 22b: queued 64 B frame length preserved");
    spi_read_ctrl_rx_fast(64);
    bad_b = 0;
    if (rx_frame[25] !== (8'h80 + f[7:0])) bad_b = bad_b + 1;
    for (b = 26; b < 64; b = b + 1)
     if (rx_frame[b] !== (((f * 19 + b) ^ 8'h5a) & 8'hff)) bad_b = bad_b + 1;
    check(bad_b == 0, "TEST 22b: queued 64 B frame remained 100% byte-exact after overflow");
    spi_w32(REG_RX_CTRL, 32'd1);
   end

   // Verify popping restores normal reception immediately
   inj_buf[25] = 8'hfe;
   for (b = 26; b < 1000; b = b + 1) inj_buf[b] = ((b * 29) ^ 8'h96) & 8'hff;
   inject_good_frame(1'b0, 1000);
   #30000;
   spi_r32(REG_RX_CTRL, r);
   spi_r32(REG_CNT_CTRL_DROP, r3);
   check(r[15:12] == 4'd1 && r[10:0] == 11'd1000 && r3 == drop0 + 32'd2,
         "TEST 22b: popping restored normal 1000 B control reception immediately");
   spi_read_ctrl_rx_fast(1000);
   bad_b = 0;
   for (b = 0; b < 1000; b = b + 1) if (rx_frame[b] !== inj_buf[b]) bad_b = bad_b + 1;
   check(bad_b == 0, "TEST 22b: post-recovery 1000 B control frame byte-exact");
   spi_w32(REG_RX_CTRL, 32'd1);
   $display("PASS [22] rx.control 8 KiB ring wrap (wraps=%0d) & byte/slot overflow recovery verified", saw_wrap);
  end

  // TEST 23: switch.sv live cross-port forwarding, L2 filtering & sw_flap_alert hard kill
  begin : test23_switch
   integer b, bad_b;
   reg [31:0] wire_fcs;
   loop_ab = 0;
   spi_w32(REG_SMART_CLR, 32'h0000_0fff);
   spi_w32(REG_CTRL, 32'h0000_00f8);
   spi_w32(REG_TRI_CTRL, (32'd1 << 4)); // switch_fwd_en=1
   #2000;

   // 23a) Live unicast forwarding Port A -> Port B wire output (payload + wire FCS match!)
   mon_b_txen_cycles = 0;
   mon_b_frames      = 0;
   inj_buf[0]=8'h00; inj_buf[1]=8'h22; inj_buf[2]=8'h33; inj_buf[3]=8'h44; inj_buf[4]=8'h55; inj_buf[5]=8'h66;
   inj_buf[6]=8'h00; inj_buf[7]=8'haa; inj_buf[8]=8'hbb; inj_buf[9]=8'hcc; inj_buf[10]=8'hdd; inj_buf[11]=8'h01;
   inj_buf[12]=8'h08; inj_buf[13]=8'h00;
   for (b = 14; b < 128; b = b + 1) inj_buf[b] = ((b * 41) ^ 8'h7e) & 8'hff;
   inject_good_frame(1'b0, 128);
   #25000;
   check(mon_b_frames == 1 && mon_b_len == 132 && mon_b_fcs_ok == 1'b1,
         "TEST 23a: unicast frame forwarded Port A -> Port B with valid wire FCS");
   bad_b = 0;
   for (b = 0; b < 128; b = b + 1) if (mon_b_buf[b] !== inj_buf[b]) bad_b = bad_b + 1;
   wire_fcs = {mon_b_buf[131], mon_b_buf[130], mon_b_buf[129], mon_b_buf[128]};
   check(bad_b == 0 && wire_fcs == last_inj_fcs,
         "TEST 23a: Port B wire output matches payload byte-for-byte AND exact wire FCS");

   // 23b) L2 filtering: LACP (01:80:C2:00:00:02), 0x88DD (AES50), own MAC_M, own MAC_S -> ZERO bytes on Port B!
   mon_b_txen_cycles = 0;
   mon_b_frames      = 0;
   // LACP 01:80:C2:00:00:02
   inj_buf[0]=8'h01; inj_buf[1]=8'h80; inj_buf[2]=8'hc2; inj_buf[3]=8'h00; inj_buf[4]=8'h00; inj_buf[5]=8'h02;
   inj_buf[6]=8'h00; inj_buf[7]=8'haa; inj_buf[8]=8'hbb; inj_buf[9]=8'hcc; inj_buf[10]=8'hdd; inj_buf[11]=8'h02;
   inj_buf[12]=8'h88; inj_buf[13]=8'h09;
   inject_good_frame(1'b0, 64);
   #10000;
   // AES50 0x88DD
   inj_buf[0]=8'hff; inj_buf[1]=8'hff; inj_buf[2]=8'hff; inj_buf[3]=8'hff; inj_buf[4]=8'hff; inj_buf[5]=8'hff;
   inj_buf[6]=8'h00; inj_buf[7]=8'haa; inj_buf[8]=8'hbb; inj_buf[9]=8'hcc; inj_buf[10]=8'hdd; inj_buf[11]=8'h03;
   inj_buf[12]=8'h88; inj_buf[13]=8'hdd;
   inject_good_frame(1'b0, 64);
   #10000;
   // Own MAC_M (02:67:aa:bb:cc:dd)
   inj_buf[0]=8'h02; inj_buf[1]=8'h67; inj_buf[2]=8'haa; inj_buf[3]=8'hbb; inj_buf[4]=8'hcc; inj_buf[5]=8'hdd;
   inj_buf[6]=8'h00; inj_buf[7]=8'haa; inj_buf[8]=8'hbb; inj_buf[9]=8'hcc; inj_buf[10]=8'hdd; inj_buf[11]=8'h04;
   inj_buf[12]=8'h08; inj_buf[13]=8'h00;
   inject_good_frame(1'b0, 64);
   #10000;
   // Own MAC_S (02:e7:aa:bb:cc:dd)
   inj_buf[0]=8'h02; inj_buf[1]=8'he7; inj_buf[2]=8'haa; inj_buf[3]=8'hbb; inj_buf[4]=8'hcc; inj_buf[5]=8'hdd;
   inj_buf[6]=8'h00; inj_buf[7]=8'haa; inj_buf[8]=8'hbb; inj_buf[9]=8'hcc; inj_buf[10]=8'hdd; inj_buf[11]=8'h05;
   inj_buf[12]=8'h08; inj_buf[13]=8'h00;
   inject_good_frame(1'b0, 64);
   #15000;
   check(mon_b_txen_cycles == 0 && mon_b_frames == 0,
         "TEST 23b: LACP, 0x88DD, own MAC_M, and own MAC_S blocked with ZERO bytes on Port B");

   // 23c) MAC flap (same non-self src MAC on Port A then Port B) -> sw_flap_alert=1, hard kill, NO auto-re-enable on W1C!
   inj_buf[0]=8'h00; inj_buf[1]=8'h22; inj_buf[2]=8'h33; inj_buf[3]=8'h44; inj_buf[4]=8'h55; inj_buf[5]=8'h99;
   inj_buf[6]=8'h00; inj_buf[7]=8'hde; inj_buf[8]=8'had; inj_buf[9]=8'hbe; inj_buf[10]=8'hef; inj_buf[11]=8'h01;
   inj_buf[12]=8'h08; inj_buf[13]=8'h00;
   inject_good_frame(1'b0, 64); // Port A learns 00:de:ad:be:ef:01
   #15000;
   check(mon_b_frames == 1, "TEST 23c: pre-flap frame forwarded cleanly");
   inject_good_frame(1'b1, 64); // Port B sees SAME src MAC -> flap!
   #15000;
   spi_r32(REG_SMART_STAT, r);
   spi_r32(REG_SMART_BCAST, r2);
   check(r[0] == 1'b1 && r2[24] == 1'b1, "TEST 23c: sw_flap_alert == 1 and bridge_idle == 1 after drain");

   // Subsequent frame on Port A must be blocked from forwarding
   mon_b_txen_cycles = 0;
   mon_b_frames      = 0;
   inj_buf[6]=8'h00; inj_buf[7]=8'h11; inj_buf[8]=8'h22; inj_buf[9]=8'h33; inj_buf[10]=8'h44; inj_buf[11]=8'h88;
   inject_good_frame(1'b0, 64);
   #15000;
   check(mon_b_txen_cycles == 0 && mon_b_frames == 0,
         "TEST 23c: subsequent frame blocked while sw_flap_alert == 1");

   // W1C clear sw_flap_alert ONLY (without re-writing REG_TRI_CTRL) -> MUST NOT auto-re-enable forwarding!
   spi_w32(REG_SMART_CLR, 32'h0000_0001);
   spi_r32(REG_SMART_STAT, r);
   check(r[0] == 1'b0, "TEST 23c: W1C cleared sw_flap_alert to 0");
   inj_buf[6]=8'h00; inj_buf[7]=8'h11; inj_buf[8]=8'h22; inj_buf[9]=8'h33; inj_buf[10]=8'h44; inj_buf[11]=8'h99;
   inject_good_frame(1'b0, 64);
   #15000;
   check(mon_b_txen_cycles == 0 && mon_b_frames == 0,
         "TEST 23c: W1C clearing sw_flap_alert did NOT auto-re-enable forwarding");
   spi_w32(REG_TRI_CTRL, 32'd0);
   spi_w32(REG_SMART_CLR, 32'h0000_0fff);
   $display("PASS [23] switch.sv live forwarding, L2 filtering & sw_flap_alert hard kill (no auto-re-enable) verified");
  end

  // TEST 24: Same-port 3-way egress contention (3x fpp=32 11ch SG + 2x AES67 8ch + 1518B MCU ctrl on Port A, >=3 ms)
  begin : test24_contention
   integer s, b, mcu_got;
   reg [31:0] bad_b0, lost_a0;
   loop_ab = 1;
   spi_w32(REG_CTRL, 32'h0000_00f8);
   spi_w32(REG_TRI_CTRL, 32'd0);
   spi_w32(REG_SMART_CLR, 32'h0000_0fff);
   for (i = 0; i < 8; i = i + 1) spi_w32(REG_RX_CTRL, 32'd1);

   // Clear shadow bank TX streams 0..7, then program 3 x fpp=32 11-ch SG streams on Port A (slots 0, 1, 2)
   for (s = 0; s < 8; s = s + 1) spi_w32(REG_TX_TABLE_BASE + s * 16, 32'd0);
   for (s = 0; s < 3; s = s + 1) begin
    spi_w32(REG_TX_TABLE_BASE + s * 16 + 0, (32'd11 << 4) | (32'd2 << 2) | 32'd1); // en=1, port=A, fpp=32, 11ch
    spi_w32(REG_TX_TABLE_BASE + s * 16 + 1, 32'h0267aabb);
    spi_w32(REG_TX_TABLE_BASE + s * 16 + 2, 32'hccdd0100 + s);
    spi_w32(REG_TX_TABLE_BASE + s * 16 + 4, 32'h03020100);
    spi_w32(REG_TX_TABLE_BASE + s * 16 + 5, 32'h07060504);
    spi_w32(REG_TX_TABLE_BASE + s * 16 + 6, 32'hff0a0908);
   end
   // Configure 2 staggered AES67 8-ch TX streams (Stream 0 & Stream 1) on Port A
   spi_w32(REG_AES67_SRC_IP, 32'hc0a8010a);
   spi_w32(REG_AES67_TX_MCAST, 32'hef450001);
   spi_w32(REG_AES67_TX_PTP_OFF, 32'h00020000);
   spi_w32(REG_AES67_TX_CFG, (32'd5004 << 16) | (32'd98 << 8) | 32'h03); // streams 0 & 1 on Port A

   // Prepare a 1,518-byte MCU raw control frame in ctrl_ram (SG control frame so Port B captures it!)
   tx_frame[0]=8'h02; tx_frame[1]=8'h67; tx_frame[2]=8'haa; tx_frame[3]=8'hbb; tx_frame[4]=8'hcc; tx_frame[5]=8'hdd;
   tx_frame[6]=8'h00; tx_frame[7]=8'h55; tx_frame[8]=8'h66; tx_frame[9]=8'h77; tx_frame[10]=8'h88; tx_frame[11]=8'h99;
   tx_frame[12]=8'h89; tx_frame[13]=8'h08; tx_frame[14]=8'h01; tx_frame[15]=8'h05;
   tx_frame[16]=8'h00; tx_frame[17]=8'h00; tx_frame[18]=8'h00; tx_frame[19]=8'h00;
   tx_frame[20]=8'h02; tx_frame[21]=8'h00; tx_frame[22]=8'h02; tx_frame[23]=8'h00; tx_frame[24]=8'h07;
   for (b = 25; b < 1518; b = b + 1) tx_frame[b] = (b * 17) & 8'hff;
   spi_write_ctrl_tx_fast(1518);

   // Reset wire monitor & record baselines
   mon_a_en          = 1'b0;
   mon_a_fcs_bad     = 0;
   mon_a_ip_csum_bad = 0;
   mon_a_sg_cnt      = 0;
   for (s = 0; s < 4; s = s + 1) begin mon_a_a67_cnt[s] = 0; mon_a_a67_seq_drops[s] = 0; end
   mon_a_a67_s0_log_cnt = 0;
   @(negedge dut.clk);
   mon_a_en = 1'b1;

   spi_r32(REG_CNT_BAD_B, bad_b0);
   spi_r32(REG_CNT_TX_LOST_A, lost_a0);

   // Launch all 3 SG streams + 2 AES67 streams simultaneously on Port A
   spi_w32(REG_ACT_CTRL, 32'd2);
   spi_w32(REG_TRI_CTRL, (32'd1 << 3)); // primary=SG, aes67_tx_en=1

   // Submit 1,518-byte MCU raw control frame twice during 3.3 ms heavy contention
   #650000;
   spi_w32(REG_TX_CTRL, 32'd1518); // Port A, max 1,518 B
   #1000000;
   spi_r32(REG_RX_CTRL, r);
   mcu_got = (r[15:12] >= 4'd1 && r[11] == 1'b1 && r[10:0] == 11'd1518) ? 1 : 0;
   spi_w32(REG_RX_CTRL, 32'd1);
   spi_w32(REG_TX_CTRL, 32'd1518); // 2nd max 1,518 B contention burst
   #1700000; // total >= 3.35 ms
   spi_r32(REG_RX_CTRL, r);
   if (r[15:12] >= 4'd1 && r[11] == 1'b1 && r[10:0] == 11'd1518) mcu_got = mcu_got + 1;
   spi_w32(REG_RX_CTRL, 32'd1);

   spi_r32(REG_CNT_TX_LOST_A, r);
   spi_r32(REG_CNT_BAD_B, r2);
   check(r == lost_a0 && r == 32'd0, "TEST 24: REG_CNT_TX_LOST_A == 0 under 3-way egress contention");
   check(r2 == bad_b0 && mon_a_fcs_bad == 0 && mon_a_ip_csum_bad == 0,
         "TEST 24: 0 bad FCS frames (REG_CNT_BAD_B unchanged) and 0 bad IPv4 checksums");
   check(mon_a_a67_cnt[0] >= 3 && mon_a_a67_cnt[1] >= 3 &&
         mon_a_a67_seq_drops[0] == 0 && mon_a_a67_seq_drops[1] == 0,
         "TEST 24: consecutive AES67 RTP sequence numbers with 0 drops on both streams");
   check(mon_a_sg_cnt >= 12 && mcu_got == 2,
         "TEST 24: all 3 fpp=32 SG streams and both 1518 B MCU control frames transmitted cleanly");
   $display("PASS [24] Same-port 3-way egress contention verified (SG=%0d A67_s0=%0d A67_s1=%0d MCU1518=%0d lostA=%0d badB_d=%0d)",
            mon_a_sg_cnt, mon_a_a67_cnt[0], mon_a_a67_cnt[1], mcu_got, r, r2 - bad_b0);
  end

  // TEST 25: SG ST_LOAD +1024-sample jam vs AES67 physical timebase isolation
  begin : test25_st_load_isolation
   integer k0;
   reg [31:0] sg_st_before, sg_st_after, d_ts1, d_ts2;
   // Run 1 fpp=8 SG TX stream + 1 AES67 TX stream simultaneously on Port A
   spi_w32(REG_TX_TABLE_BASE + 0, (32'd4 << 4) | 32'd1); // slot 0: fpp=8, 4ch, Port A
   spi_w32(REG_TX_TABLE_BASE + 1, 32'h0267aabb);
   spi_w32(REG_TX_TABLE_BASE + 2, 32'hccdd0200);
   spi_w32(REG_TX_TABLE_BASE + 4, 32'h03020100);
   spi_w32(REG_TX_TABLE_BASE + 16 + 0, 32'd0);
   spi_w32(REG_TX_TABLE_BASE + 32 + 0, 32'd0);
   spi_w32(REG_ACT_CTRL, 32'd2);
   spi_w32(REG_AES67_TX_CFG, (32'd5004 << 16) | (32'd98 << 8) | 32'h01); // Stream 0 on Port A only
   #150000;

   // Reset Port A monitor logs cleanly
   mon_a_en             = 1'b0;
   mon_a_fcs_bad        = 0;
   mon_a_ip_csum_bad    = 0;
   mon_a_sg_cnt         = 0;
   mon_a_a67_cnt[0]     = 0;
   mon_a_a67_seq_drops[0] = 0;
   mon_a_a67_s0_log_cnt = 0;
   @(negedge dut.clk);
   mon_a_en = 1'b1;

   // Wait for 1st AES67 packet & SG packets before injecting +1024 ST_LOAD jam
   wait (mon_a_a67_s0_log_cnt >= 1 && mon_a_sg_cnt >= 2);
   k0 = mon_a_a67_s0_log_cnt - 1;
   sg_st_before = mon_a_sg_last_st;

   // Mid-stream inject +1024 sample ST_LOAD jam!
   #150000;
   spi_r64_tick(tk0);
   spi_r32(REG_ST_NOW, st0);
   spi_w32(REG_ST_LOAD_TLO, tk0[31:0]);
   spi_w32(REG_ST_LOAD_THI, tk0[63:32]);
   spi_w32(REG_ST_LOAD_VAL, st0 + 32'd1024);

   // Wait for 2 more consecutive AES67 1 ms packets spanning the jam (k0, k0+1, k0+2)
   wait (mon_a_a67_s0_log_cnt >= (k0 + 3));
   #100000;
   sg_st_after = mon_a_sg_last_st;
   mon_a_en    = 1'b0;

   d_ts1 = mon_a_a67_ts_log[k0 + 1] - mon_a_a67_ts_log[k0];
   d_ts2 = mon_a_a67_ts_log[k0 + 2] - mon_a_a67_ts_log[k0 + 1];
   check((sg_st_after - sg_st_before) >= 32'd900 && (sg_st_after - sg_st_before) <= 32'd1300,
         "TEST 25: SG TX sample_time genuinely jumped by +1024 on ST_LOAD jam");
   check(mon_a_a67_seq_log[k0 + 1] == (mon_a_a67_seq_log[k0] + 16'd1) &&
         mon_a_a67_seq_log[k0 + 2] == (mon_a_a67_seq_log[k0 + 1] + 16'd1),
         "TEST 25: 3 consecutive AES67 packets spanning jam have consecutive RTP seq");
   check(d_ts1 == 32'd48 && d_ts2 == 32'd48,
         "TEST 25: adjacent AES67 packets spanning +1024 SG ST_LOAD jam have exact rtp_ts delta == 48");
   check(mon_a_fcs_bad == 0 && mon_a_ip_csum_bad == 0,
         "TEST 25: 0 bad FCS and 0 bad IPv4 checksums across ST_LOAD jam");
   spi_w32(REG_TRI_CTRL, 32'd0);
   $display("PASS [25] SG +1024 ST_LOAD jam (sg_st += %0d) vs AES67 physical timebase isolation (d_ts=%0d, %0d) verified",
            (sg_st_after - sg_st_before), d_ts1, d_ts2);
  end

  // TEST 26: REG_PORT_ACT (0x004E) per-port ETH frame activity counter & AES50 masking
  begin : test26_port_act
   reg [31:0] act0, act1, act2, act3;
   reg [15:0] da, db;
   // Isolate A and B (no loopback) and enable ETH TX/RX on both ports
   loop_ab = 1'b0;
   spi_w32(REG_CTRL, 32'h00F8);
   spi_w32(REG_TRI_CTRL, 32'd0);
   #2000;
   spi_r32(REG_PORT_ACT, act0);

   // Inject one frame on Port A only
   inject_good_frame(1'b0, 64);
   #2000;
   spi_r32(REG_PORT_ACT, act1);
   da = act1[15:0] - act0[15:0];
   db = act1[31:16] - act0[31:16];
   check(da >= 16'd1 && db == 16'd0,
         "TEST 26: Port A activity increments act_a only");

   // Inject one frame on Port B only
   inject_good_frame(1'b1, 64);
   #2000;
   spi_r32(REG_PORT_ACT, act2);
   da = act2[15:0] - act1[15:0];
   db = act2[31:16] - act1[31:16];
   check(da == 16'd0 && db >= 16'd1,
         "TEST 26: Port B activity increments act_b only");

   // Mask Port B as AES50-owned and verify Port B traffic does not increment act_b
   spi_w32(REG_TRI_CTRL, (32'd1 << 10) | (32'd1 << 2)); // aes50_port=B, aes50_en=1
   #2000;
   inject_good_frame(1'b1, 64);
   #2000;
   spi_r32(REG_PORT_ACT, act3);
   da = act3[15:0] - act2[15:0];
   db = act3[31:16] - act2[31:16];
   check(da == 16'd0 && db == 16'd0,
         "TEST 26: AES50-owned Port B masked from REG_PORT_ACT");
   spi_w32(REG_TRI_CTRL, 32'd0);
   $display("PASS [26] REG_PORT_ACT per-port counters and AES50 masking verified");
  end

  // TEST 27: SG/AES67 UltraNet P16 A/B mirror (ch 0..15), CS bytes 8/9, ADAT2=0, and dig_mute
  begin : test27_p16_sg_mirror
   reg [21:0] p16a_ch[0:7], p16b_ch[0:7];
   reg [23:0] dl_l[0:7], dl_r[0:7], tdm_ch[0:15];
   reg [7:0]  cs_bytes[0:10];
   reg [7:0]  bsr;
   reg [27:0] word28;
   reg        prev_b, cur_b, ebit, found, adat2_nz;
   integer    bit_i, hc_i, c, f_i, t_c, t_b, bad_comp, bad_par, bad_vu, ok_a, ok_b, dl_pad_err, dl_eq_err, dl_mute_nz;

   // Restore hardware invariant cycles[9:0] == phase (broken by TEST 2's direct cycles poke)
   dut.media.cycles = {dut.media.cycles[63:10], dut.media.phase};
   // Configure AES67 TX->RX loopback on Port A -> B for 2 streams (ch 0..7 & ch 8..15)
   // Stream 0: 239.69.0.1 -> RX slot 0 (base=0, count=8)
   // Stream 1: 239.69.0.2 -> RX slot 1 (base=8, count=8)
   loop_ab = 1'b1;
   spi_w32(REG_CTRL, 32'h00F8);
   spi_w32(REG_AES67_SRC_IP, 32'hc0a8010a);
   spi_w32(REG_AES67_TX_MCAST, 32'hef450001);
   spi_w32(REG_AES67_TX_PTP_OFF, 32'h00010000);
   spi_w32(REG_AES67_TX_CFG, (32'd5004 << 16) | (32'd98 << 8));
   spi_w32(REG_AES67_RX_PT, 32'h00006262);
   spi_r32(REG_ST_NOW, st0);
   spi_w32(REG_AES67_RX_OFF0,     (dut.phys_now + 32'h00010000) - st0);
   spi_w32(REG_AES67_RX_OFF0 + 1, (dut.phys_now + 32'h00010000) - st0);
   spi_w32(REG_AES67_RX_BASE + 0, 32'd0);
   spi_w32(REG_AES67_RX_BASE + 2, 32'd0);
   spi_w32(REG_AES67_RX_BASE + 1, (32'd24 << 25) | (32'd8 << 21) | (32'd0 << 16) | 32'd5004);
   spi_w32(REG_AES67_RX_BASE + 0, 32'hef450001);
   spi_w32(REG_AES67_RX_BASE + 3, (32'd24 << 25) | (32'd8 << 21) | (32'd8 << 16) | 32'd5004);
   spi_w32(REG_AES67_RX_BASE + 2, 32'hef450002);
   spi_w32(REG_TRI_CTRL, (32'd1 << 12) | (32'd1 << 3) | 32'd1); // primary=AES67, tx_en, ring_clear
   #200000;
   spi_w32(REG_AES67_TX_SH, 32'h00000003); // streams 0 & 1 enabled on Port A
   spi_w32(REG_ACT_CTRL, 32'd6);           // swap_now + apply_aes67_shadow
   #2500000;

   // Verify ADAT2 stays strictly 0 in non-AES50 mode
   adat2_nz = 1'b0;
   for (bit_i = 0; bit_i < 2000; bit_i = bit_i + 1) begin
    @(negedge pll_out);
    if (adat2 !== 1'b0) adat2_nz = 1'b1;
   end
   check(!adat2_nz, "TEST 27: ADAT2_TX stays strictly 0 in AES67/SG mode");

   // Decode full 384-subframe CS block on P16_A and check bytes 8=0xC0, 9=0xF3 + ch 0..7 mirror
   bad_comp = 0; bad_par = 0; bad_vu = 0; ok_a = 0; ok_b = 0;
   for (f_i = 0; f_i < 11; f_i = f_i + 1) cs_bytes[f_i] = 8'd0;
   bsr = 8'd0; prev_b = p16_ap; found = 1'b0;
   for (bit_i = 0; bit_i < 40000 && !found; bit_i = bit_i + 1) begin
    @(negedge pll_out); while (dut.phase[0] != 1'b0) @(negedge pll_out);
    cur_b = p16_ap; ebit = cur_b ^ prev_b; prev_b = cur_b;
    bsr = {bsr[6:0], ebit};
    if (bsr == 8'h9C) found = 1'b1;
   end
   if (found) begin
    ok_a = 1;
    for (f_i = 0; f_i < 88; f_i = f_i + 1) begin
     if (f_i > 0) begin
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
     if (word28[25:24] != 2'b01) bad_vu = bad_vu + 1;
     cs_bytes[f_i >> 3] = {cs_bytes[f_i >> 3][6:0], word28[26]};
     if (f_i < 8) p16a_ch[f_i] = word28[23:2];
    end
   end
   check(ok_a == 1 && bad_comp == 0 && bad_par == 0 && bad_vu == 0,
         "TEST 27: P16_A biphase framing, parity, V=1, U=0, and P/M complement valid");
   check(cs_bytes[0] == 8'h00 && cs_bytes[7] == 8'h00 &&
         cs_bytes[8] == 8'hC0 && cs_bytes[9] == 8'hF3 && cs_bytes[10] == 8'h00,
         "TEST 27: P16_A CS bytes 8=0xC0, 9=0xF3, others 0x00 verified");
   check(p16a_ch[0] > 22'h004000 && p16a_ch[7] > p16a_ch[0],
         "TEST 27: P16_A mirrors output ch 0..7 non-zero and increasing");

   // Decode P16_B ch 8..15 mirror
   bsr = 8'd0; prev_b = p16_bp; found = 1'b0;
   for (bit_i = 0; bit_i < 40000 && !found; bit_i = bit_i + 1) begin
    @(negedge pll_out); while (dut.phase[0] != 1'b0) @(negedge pll_out);
    cur_b = p16_bp; ebit = cur_b ^ prev_b; prev_b = cur_b;
    bsr = {bsr[6:0], ebit};
    if (bsr == 8'h9C) found = 1'b1;
   end
   if (found) begin
    ok_b = 1;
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
     p16b_ch[c] = word28[23:2];
    end
   end
   check(ok_b == 1 && bad_comp == 0 && bad_par == 0 &&
         p16b_ch[0] > p16a_ch[7] && p16b_ch[7] > p16b_ch[0],
         "TEST 27: P16_B mirrors output ch 8..15 (> P16_A[7]) and increasing");

   // Decode 1 full sample frame concurrently on S32 TDM8 (DA_DATA0/1) and DL32 8-lane I2S (DL_DATA[0..7])
   dl_pad_err = 0; dl_eq_err = 0;
   for (c = 0; c < 8; c = c + 1) begin dl_l[c] = 0; dl_r[c] = 0; end
   for (c = 0; c < 16; c = c + 1) tdm_ch[c] = 0;
   @(negedge dl_lrck);
   fork
    begin : cap_tdm8
     for (t_c = 0; t_c < 8; t_c = t_c + 1) begin
      for (t_b = 0; t_b < 32; t_b = t_b + 1) begin
       @(posedge da_bclk);
       if (t_b < 24) begin
        tdm_ch[t_c]     = {tdm_ch[t_c][22:0],     da_data0};
        tdm_ch[t_c + 8] = {tdm_ch[t_c + 8][22:0], da_data1};
       end
      end
     end
    end
    begin : cap_dl32_i2s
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
    end
   join
   for (c = 0; c < 8; c = c + 1) begin
    if (dl_l[c] !== tdm_ch[2 * c] || dl_r[c] !== tdm_ch[2 * c + 1]) dl_eq_err = dl_eq_err + 1;
   end
   check(dl_pad_err == 0 && dl_eq_err == 0 &&
         tdm_ch[0] > 24'h010000 && tdm_ch[7] > tdm_ch[0] &&
         tdm_ch[8] > 24'h010000 && tdm_ch[15] > tdm_ch[8],
         "TEST 27: DL32 8-lane I2S DAC matches S32 TDM8 bit-for-bit on all 16 ch (same frame)");

   // Assert dig_mute=1 and verify P16_A and DL32 I2S decode strictly 0
   spi_w32(REG_TRI_CTRL, (32'd1 << 11) | (32'd1 << 3) | 32'd1);
   #100000;
   dl_mute_nz = 0;
   @(negedge dl_lrck);
   for (bit_i = 0; bit_i < 64; bit_i = bit_i + 1) begin
    @(posedge dl_bclk);
    if (dl_data !== 8'd0) dl_mute_nz = dl_mute_nz + 1;
   end
   check(dl_mute_nz == 0, "TEST 27: dig_mute zeroes all 8 DL32 I2S DAC lanes");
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
         "TEST 27: dig_mute zeroes P16_A wire payload");
   spi_w32(REG_TRI_CTRL, 32'd0);
   $display("PASS [27] AES67/SG P16_A/B mirror (CS=0x%02x%02x, A0=0x%06x B7=0x%06x), ADAT2=0, and dig_mute verified",
            cs_bytes[8], cs_bytes[9], p16a_ch[0], p16b_ch[7]);
  end

  // TEST 28: Multi-rate (96 kHz, 44.1 kHz, 88.2 kHz): 8-cycle 4-DSP engine, 2x TDM8/DL32 I2S,
  // AES3 CS Byte 0/4 rate bits, ADAT/P16 gating at 2x, NCO 44.1k band, and AES50 48k interlock.
  begin : test28_multi_rate
   reg [23:0] dl_l[0:7], dl_r[0:7], tdm_ch[0:15];
   reg [7:0]  cs_b[0:4];
   reg [7:0]  bsr;
   reg [27:0] word28;
   reg        prev_b, cur_b, ebit, found, quiet_err;
   integer    bit_i, hc_i, c, f_i, t_c, t_b, dl_pad_err, dl_eq_err;

   // 28a) 96 kHz (dbl=1, r44=0) with AES67 2-stream loopback + attempt to set aes50_en=1 (must stay blocked)
   loop_ab = 1'b1;
   spi_w32(REG_TRI_CTRL, (32'd1 << 20) | (32'd1 << 12) | (32'd1 << 3) | 32'd1); // dbl=1, ring_clr, a67_tx, primary=AES67
   #100000;
   spi_r32(REG_TRI_CTRL, r);
   check(r[20] == 1'b1 && r[21] == 1'b0 && dut.dbl_aud == 1'b1, "TEST 28a: 96 kHz dbl_aud active");
   // Hardware AES50 interlock: writing aes50_en=1 while dbl=1 must clear aes50_en and keep Ethernet unblocked
   spi_w32(REG_TRI_CTRL, (32'd1 << 20) | (32'd1 << 3) | (32'd1 << 2) | 32'd1);
   #20000;
   spi_r32(REG_TRI_CTRL, r);
   check(r[2] == 1'b0 && dut.aes50_active == 1'b0 && dut.cutover_busy == 1'b0 &&
         dut.porta_aes50_owned == 1'b0 && dut.portb_aes50_owned == 1'b0,
         "TEST 28a: AES50 blocked & Ethernet unblocked in 96 kHz mode");
   spi_w32(REG_TRI_CTRL, (32'd1 << 20) | (32'd1 << 3) | 32'd1);
   // Refresh AES67 RX offset at 96 kHz and run loopback
   spi_r32(REG_ST_NOW, st0);
   spi_w32(REG_AES67_RX_OFF0,     (dut.phys_now + 32'h00010000) - st0);
   spi_w32(REG_AES67_RX_OFF0 + 1, (dut.phys_now + 32'h00010000) - st0);
   spi_w32(REG_AES67_TX_SH, 32'h00000003);
   spi_w32(REG_ACT_CTRL, 32'd6);
   #1600000;

   // Verify ADAT1, ADAT2, P16_A, P16_B stay strictly 0 at 96 kHz
   quiet_err = 1'b0;
   for (bit_i = 0; bit_i < 1500; bit_i = bit_i + 1) begin
    @(negedge pll_out);
    if (adat1 !== 1'b0 || adat2 !== 1'b0 || p16_ap !== 1'b0 || p16_am !== 1'b0 ||
        p16_bp !== 1'b0 || p16_bm !== 1'b0) quiet_err = 1'b1;
   end
   check(!quiet_err, "TEST 28a: ADAT1/2 and UltraNet P16 A/B held strictly quiet (0) at 96 kHz");

   // Concurrent wire-level 96 kHz S32 TDM8 vs DL32 8-lane I2S frame capture
   dl_pad_err = 0; dl_eq_err = 0;
   for (c = 0; c < 8; c = c + 1) begin dl_l[c] = 0; dl_r[c] = 0; end
   for (c = 0; c < 16; c = c + 1) tdm_ch[c] = 0;
   @(negedge dl_lrck);
   fork
    begin : cap_tdm8_96
     for (t_c = 0; t_c < 8; t_c = t_c + 1) begin
      for (t_b = 0; t_b < 32; t_b = t_b + 1) begin
       @(posedge da_bclk);
       if (t_b < 24) begin
        tdm_ch[t_c]     = {tdm_ch[t_c][22:0],     da_data0};
        tdm_ch[t_c + 8] = {tdm_ch[t_c + 8][22:0], da_data1};
       end
      end
     end
    end
    begin : cap_dl32_96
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
    end
   join
   for (c = 0; c < 8; c = c + 1) begin
    if (dl_l[c] !== tdm_ch[2 * c] || dl_r[c] !== tdm_ch[2 * c + 1]) dl_eq_err = dl_eq_err + 1;
   end
   for (c = 0; c < 16; c = c + 1) begin
    if (dac_cap[c] !== tdm_ch[c]) dl_eq_err = dl_eq_err + 1;
   end
   check(dl_pad_err == 0 && dl_eq_err == 0 &&
         tdm_ch[0] > 24'h010000 && tdm_ch[7] > tdm_ch[0] &&
         tdm_ch[8] > 24'h010000 && tdm_ch[15] > tdm_ch[8],
         "TEST 28a: 96 kHz S32 TDM8 (FSYNC-aligned + falling-BCLK launch) and DL32 I2S match bit-for-bit");

   // Decode AES3_A_TXP at 96 kHz (step on phase[1:0]==1): Byte 0 == 0x11, Byte 4 == 0x20
   for (f_i = 0; f_i < 5; f_i = f_i + 1) cs_b[f_i] = 8'd0;
   bsr = 8'd0; prev_b = aes_ap; found = 1'b0;
   for (bit_i = 0; bit_i < 30000 && !found; bit_i = bit_i + 1) begin
    @(negedge pll_out); while (dut.phase[1:0] != 2'd1) @(negedge pll_out);
    cur_b = aes_ap; ebit = cur_b ^ prev_b; prev_b = cur_b;
    bsr = {bsr[6:0], ebit};
    if (bsr == 8'h9C) found = 1'b1; // Z preamble = frame 0 subframe A
   end
   if (found) begin
    for (f_i = 0; f_i < 40; f_i = f_i + 1) begin
     if (f_i > 0) begin
      // Skip subframe B (64 half-cells) + next subframe A preamble (8 half-cells) = 72 half-cells
      for (hc_i = 0; hc_i < 72; hc_i = hc_i + 1) begin
       @(negedge pll_out); while (dut.phase[1:0] != 2'd1) @(negedge pll_out);
       prev_b = aes_ap;
      end
     end
     word28 = 0;
     for (hc_i = 0; hc_i < 56; hc_i = hc_i + 1) begin
      @(negedge pll_out); while (dut.phase[1:0] != 2'd1) @(negedge pll_out);
      cur_b = aes_ap; ebit = cur_b ^ prev_b; prev_b = cur_b;
      if (hc_i[0]) word28[hc_i >> 1] = ebit;
     end
     cs_b[f_i >> 3][f_i[2:0]] = word28[26];
    end
   end
   check(found && cs_b[0] == 8'h11 && cs_b[4] == 8'h20,
         "TEST 28a: AES3_A 96 kHz CS Byte0=0x11, Byte4=0x20 verified");

   // 28b) 88.2 kHz (dbl=1, r44=1) + NCO_STEP_44K1 acceptance + AES3 Byte0=0x11, Byte4=0x28
   spi_w32(REG_NCO_STEP, NCO_STEP_44K1);
   spi_r32(REG_NCO_STEP, r);
   check(r == NCO_STEP_44K1, "TEST 28b: REG_NCO_STEP accepts 44.1/88.2 kHz nominal step");
   spi_w32(REG_NCO_STEP, 32'd125000000); // out of both bands -> must be ignored
   spi_r32(REG_NCO_STEP, r);
   check(r == NCO_STEP_44K1, "TEST 28b: REG_NCO_STEP rejects out-of-band step");
   spi_w32(REG_TRI_CTRL, (32'd1 << 21) | (32'd1 << 20)); // dbl=1, r44=1
   #30000;
   for (f_i = 0; f_i < 5; f_i = f_i + 1) cs_b[f_i] = 8'd0;
   bsr = 8'd0; prev_b = aes_ap; found = 1'b0;
   for (bit_i = 0; bit_i < 30000 && !found; bit_i = bit_i + 1) begin
    @(negedge pll_out); while (dut.phase[1:0] != 2'd1) @(negedge pll_out);
    cur_b = aes_ap; ebit = cur_b ^ prev_b; prev_b = cur_b;
    bsr = {bsr[6:0], ebit};
    if (bsr == 8'h9C) found = 1'b1;
   end
   if (found) begin
    for (f_i = 0; f_i < 40; f_i = f_i + 1) begin
     if (f_i > 0) begin
      for (hc_i = 0; hc_i < 72; hc_i = hc_i + 1) begin
       @(negedge pll_out); while (dut.phase[1:0] != 2'd1) @(negedge pll_out);
       prev_b = aes_ap;
      end
     end
     word28 = 0;
     for (hc_i = 0; hc_i < 56; hc_i = hc_i + 1) begin
      @(negedge pll_out); while (dut.phase[1:0] != 2'd1) @(negedge pll_out);
      cur_b = aes_ap; ebit = cur_b ^ prev_b; prev_b = cur_b;
      if (hc_i[0]) word28[hc_i >> 1] = ebit;
     end
     cs_b[f_i >> 3][f_i[2:0]] = word28[26];
    end
   end
   check(found && cs_b[0] == 8'h11 && cs_b[4] == 8'h28,
         "TEST 28b: AES3_A 88.2 kHz CS Byte0=0x11, Byte4=0x28 verified");

   // 28c) 44.1 kHz (dbl=0, r44=1): AES3 Byte0=0x51, Byte4=0x00, P16_A resumes
   spi_w32(REG_TRI_CTRL, (32'd1 << 21)); // dbl=0, r44=1
   #30000;
   for (f_i = 0; f_i < 5; f_i = f_i + 1) cs_b[f_i] = 8'd0;
   bsr = 8'd0; prev_b = aes_ap; found = 1'b0;
   for (bit_i = 0; bit_i < 40000 && !found; bit_i = bit_i + 1) begin
    @(negedge pll_out); while (dut.phase[2:0] != 3'd1) @(negedge pll_out);
    cur_b = aes_ap; ebit = cur_b ^ prev_b; prev_b = cur_b;
    bsr = {bsr[6:0], ebit};
    if (bsr == 8'h9C) found = 1'b1;
   end
   if (found) begin
    for (f_i = 0; f_i < 40; f_i = f_i + 1) begin
     if (f_i > 0) begin
      for (hc_i = 0; hc_i < 72; hc_i = hc_i + 1) begin
       @(negedge pll_out); while (dut.phase[2:0] != 3'd1) @(negedge pll_out);
       prev_b = aes_ap;
      end
     end
     word28 = 0;
     for (hc_i = 0; hc_i < 56; hc_i = hc_i + 1) begin
      @(negedge pll_out); while (dut.phase[2:0] != 3'd1) @(negedge pll_out);
      cur_b = aes_ap; ebit = cur_b ^ prev_b; prev_b = cur_b;
      if (hc_i[0]) word28[hc_i >> 1] = ebit;
     end
     cs_b[f_i >> 3][f_i[2:0]] = word28[26];
    end
   end
   check(found && cs_b[0] == 8'h51 && cs_b[4] == 8'h00,
         "TEST 28c: AES3_A 44.1 kHz CS Byte0=0x51, Byte4=0x00 verified");
   // Verify P16_A resumed active differential output at 44.1 kHz
   check(p16_ap === ~p16_am, "TEST 28c: UltraNet P16_A active complementary output at 44.1 kHz");

   spi_w32(REG_TRI_CTRL, 32'd0);
   spi_w32(REG_NCO_STEP, NCO_STEP_NOMINAL);
   $display("PASS [28] Multi-rate 96/88.2/44.1 kHz (2x TDM8/DL32 I2S, AES3 CS, ADAT/P16 gate, NCO44, AES50 lock) verified");
  end

  // Verify stock constant-HIGH pins (D2/E2/F2/E19) and RMII RX_ER rejection on valid-FCS frame
  check(stock_hi === 4'b1111, "STOCK_HI pins (D2/E2/F2/E19) statically driven HIGH");
  begin : test_rx_er_reject
   reg [31:0] bad_before, bad_after, rx_stat;
   loop_ab = 0; loop_aa = 0; loop_bb = 0;
   for (i = 0; i < 8; i = i + 1) spi_w32(REG_RX_CTRL, 32'd1);
   spi_w32(REG_TRI_CTRL, (32'd1 << 8)); // ip_ctrl_rx_en=1 so valid ARP would enter ctrl FIFO
   for (i = 0; i < 64; i = i + 1) inj_buf[i] = 8'h30 + i[7:0];
   for (i = 0; i < 6; i = i + 1) inj_buf[i] = 8'hff;
   inj_buf[6]=8'h00; inj_buf[7]=8'h11; inj_buf[8]=8'h22; inj_buf[9]=8'h33; inj_buf[10]=8'h44; inj_buf[11]=8'h77;
   inj_buf[12]=8'h08; inj_buf[13]=8'h06;
   spi_r32(REG_CNT_BAD_A, bad_before);
   fork
    inject_good_frame(1'b0, 64);
    begin
     repeat (60) @(posedge dut.clk);
     inj_a_er = 1'b1;
     repeat (4) @(posedge dut.clk);
     inj_a_er = 1'b0;
    end
   join
   #2000;
   spi_r32(REG_CNT_BAD_A, bad_after);
   spi_r32(REG_RX_CTRL, rx_stat);
   check(bad_after == bad_before + 32'd1 && rx_stat[15:12] == 4'd0,
         "RMII RX_ER mid-frame rejects valid-FCS frame and increments REG_CNT_BAD_A");
   spi_w32(REG_TRI_CTRL, 32'd0);
  end

  if (errors == 0) begin
   $display("ALL 9 INTEGRATED FPGA TESTS PASSED");
   $display("ALL 28 TRI-PROTOCOL + LEGACY + REGRESSION + STRESS FPGA TESTS PASSED");
  end else begin
   $display("INTEGRATED FPGA TESTS FAILED: %0d errors", errors);
   $fatal(1);
  end
  $finish;
 end
endmodule
