// 49.152 / 45.1584 MHz audio domain time base: 64-bit free-running PLL_OUT counter,
// coherent 64-bit Gray CDC to 50 MHz net domain, monotonic phys_sample, and exact ST_LOAD phase jam.
// Single rate (44.1/48 kHz): 1024 PLL_OUT ticks/sample. Double rate (88.2/96 kHz): 512 ticks/sample.
module media_time(
 input aud,
 input net,
 input dbl_net,
 input r44_net,
 input load_req,
 input [63:0] load_tick,
 input [31:0] load_val,
 output reg [9:0] phase,
 output reg [31:0] aud_st,
 output reg [31:0] phys_sample,
 output reg [31:0] now,
 output reg [31:0] phys_now,
 output reg tick,
 output reg beat,
 output reg st_jam,
 output reg [63:0] gray64,
 output reg dbl_aud,
 output reg r44_aud,
 output reg [31:0] cyc_now
);
 initial begin
  phase = 0; aud_st = 0; phys_sample = 0; now = 0; phys_now = 0;
  tick = 0; beat = 0; st_jam = 0; gray64 = 0; dbl_aud = 0; r44_aud = 0;
  cyc_now = 0;
 end

 reg [63:0] cycles = 0, code = 0;
 reg [13:0] div = 0;
 reg event_bit = 0, is_beat = 0, jam_tgl = 0;
 (* async_reg="true" *) reg [2:0] load_sync = 0;
 (* async_reg="true" *) reg [1:0] dbl_s = 0, r44_s = 0;
 reg load_pending = 0;
 reg [63:0] load_tick_a = 0;
 reg [31:0] load_val_a = 0;
 reg [31:0] cyc_sample = 0;

 wire [63:0] cycles_next = cycles + 64'd1;
 // On odd-sample 2x->1x exit (cycles_next[9:0]==512), finish phase 512..1023 so phase[9:0]==cycles[9:0] resumes.
 wire merge_2x_to_1x = dbl_aud && !dbl_s[1] && (phase[8:0] == 9'h1ff) && (cycles_next[9:0] == 10'h200);
 wire end_sample = dbl_aud ? ((phase[8:0] == 9'h1ff) && !merge_2x_to_1x) : (phase == 10'h3ff);
 wire [13:0] beat_max = dbl_aud ? (r44_aud ? 14'd8819 : 14'd9599)
                                : (r44_aud ? 14'd4409 : 14'd4799);

 wire [31:0] elap_1x =
  cycles[41:10] - load_tick_a[41:10] - ((cycles[9:0] < load_tick_a[9:0]) ? 32'd1 : 32'd0);
 wire [31:0] elap_2x =
  cycles[40:9]  - load_tick_a[40:9]  - ((cycles[8:0] < load_tick_a[8:0]) ? 32'd1 : 32'd0);
 wire [31:0] elapsed_samples = dbl_aud ? elap_2x : elap_1x;

 always @(posedge aud) begin
  load_sync <= {load_sync[1:0], load_req};
  dbl_s     <= {dbl_s[0], dbl_net};
  r44_s     <= {r44_s[0], r44_net};
  if (load_sync[2] != load_sync[1]) begin
   load_pending <= 1'b1;
   load_tick_a  <= load_tick;
   load_val_a   <= load_val;
  end

  cycles <= cycles_next;
  code   <= cycles_next ^ (cycles_next >> 1);
  if (merge_2x_to_1x) begin
   dbl_aud <= 1'b0;
   r44_aud <= r44_s[1];
  end
  if (end_sample) begin
   phase       <= 10'd0;
   phys_sample <= phys_sample + 32'd1;
   cyc_sample  <= dbl_s[1] ? (phys_sample + 32'd1) : cycles_next[41:10];
   dbl_aud     <= dbl_s[1];
   r44_aud     <= r44_s[1];
   if (load_pending) begin
    aud_st       <= load_val_a + elapsed_samples + 32'd1;
    load_pending <= 1'b0;
    jam_tgl      <= ~jam_tgl;
   end else begin
    aud_st <= aud_st + 32'd1;
   end
   event_bit <= ~event_bit;
   is_beat   <= (div >= beat_max);
   div       <= (div >= beat_max) ? 14'd0 : (div + 14'd1);
  end else begin
   phase <= phase + 10'd1;
  end
 end

 (* async_reg="true" *) reg [2:0] sync = 0;
 (* async_reg="true" *) reg [63:0] meta = 0;
 reg jam_seen = 0;
 always @(posedge net) begin
  meta   <= code;
  gray64 <= meta;
  sync   <= {sync[1:0], event_bit};
  tick   <= 1'b0;
  beat   <= 1'b0;
  st_jam <= 1'b0;
  if (sync[2] != sync[1]) begin
   now      <= aud_st;
   phys_now <= phys_sample;
   cyc_now  <= cyc_sample;
   tick     <= 1'b1;
   beat     <= is_beat;
   if (jam_seen != jam_tgl) begin
    jam_seen <= jam_tgl;
    st_jam   <= 1'b1;
   end
  end
 end
endmodule

// Continuously running 100 MHz phase accumulator feeding CS2000-CP PLL_IN (~3.072 MHz).
module nco(
 input sys,
 input request,
 input [31:0] word,
 output refout
);
 (* async_reg="true" *) reg [2:0] s = 0;
 reg [31:0] acc = 0, step = 32'd131941395;
 always @(posedge sys) begin
  s <= {s[1:0], request};
  if (s[2] != s[1]) step <= word;
  acc <= acc + step;
 end
 assign refout = acc[31];
endmodule

// Glitch-free 100 MHz oversampled reference mux between NCO and AES50 3.072 MHz sync.
// Falls back cleanly to NCO even if AES50 reference stalls high or low.
module pll_ref_mux(
 input sys,
 input nco_ref,
 input a50_ref,
 input sel_a50,
 output reg pll_in,
 output reg active_a50
);
 initial begin pll_in = 0; active_a50 = 0; end
 (* async_reg="true" *) reg [1:0] a50_s = 0;
 reg [1:0] sel_s = 0;
 reg [1:0] state = 2'd0;
 reg [4:0] hold_cnt = 0;
 wire a50_clk = a50_s[1];

 always @(posedge sys) begin
  a50_s <= {a50_s[0], a50_ref};
  sel_s <= {sel_s[0], sel_a50};
  case (state)
   2'd0: begin // NCO active
    pll_in     <= nco_ref;
    active_a50 <= 1'b0;
    if (sel_s[1] && !nco_ref) begin
     state    <= 2'd1;
     hold_cnt <= 5'd8;
    end
   end
   2'd1: begin // Blank low before switching to AES50
    pll_in     <= 1'b0;
    active_a50 <= 1'b0;
    if (!sel_s[1]) begin
     state    <= 2'd3;
     hold_cnt <= 5'd8;
    end else if (hold_cnt != 5'd0) begin
     hold_cnt <= hold_cnt - 5'd1;
    end else if (!a50_clk) begin
     state    <= 2'd2;
     hold_cnt <= 5'd0;
    end
   end
   2'd2: begin // AES50 active
    pll_in     <= a50_clk;
    active_a50 <= 1'b1;
    if (!sel_s[1]) begin
     if (!a50_clk || hold_cnt == 5'd20) begin
      state    <= 2'd3;
      hold_cnt <= 5'd8;
     end else begin
      hold_cnt <= hold_cnt + 5'd1;
     end
    end else begin
     hold_cnt <= 5'd0;
    end
   end
   default: begin // Blank low before switching back to NCO
    pll_in     <= 1'b0;
    active_a50 <= 1'b0;
    if (hold_cnt != 5'd0) begin
     hold_cnt <= hold_cnt - 5'd1;
    end else if (!nco_ref) begin
     state <= 2'd0;
    end
   end
  endcase
 end
endmodule

// CS2000-CP SPI initializer (50 MHz / 64, MSB first, 12.20 ratio = 16.0 for 3.072 MHz -> 49.152 MHz).
// Reg 0x17 = 0x18 (ClkOutUnl = 1 + High-Accuracy) matches stock S32 so PLL_OUT never stops on unlock.
module cs2000(
 input clk,
 input ready,
 output reg cs,
 output sck,
 output mosi,
 output done
);
 initial begin cs = 1'b1; end
 reg [19:0] warm = 0;
 reg [3:0] n = 0;
 reg [4:0] bitno = 0;
 reg [5:0] div = 0;
 reg [23:0] sh = 0;
 reg [15:0] cmd;
 always @* case (n)
  4'd0:  cmd = 16'h0307; // AUX = PLL Lock + EnDevCfg1
  4'd1:  cmd = 16'h0509; // Freeze = 1 + EnDevCfg2
  4'd2:  cmd = 16'h1718; // ClkOutUnl = 1 (keep clock on unlock) + High-Accuracy
  4'd3:  cmd = 16'h1608; // RefClkDiv = 01 (16..28 MHz), ClkSkip disabled
  4'd4:  cmd = 16'h1e00; // 1 Hz loop bandwidth
  4'd5:  cmd = 16'h0401; // Hybrid-PLL mode
  4'd6:  cmd = 16'h0601; // Ratio MSB = 0x01 (16.0 in 12.20)
  4'd7:  cmd = 16'h0700;
  4'd8:  cmd = 16'h0800;
  4'd9:  cmd = 16'h0900;
  4'd10: cmd = 16'h0200; // Enable CLK_OUT and AUX_OUT
  default: cmd = 16'h0501; // Unfreeze
 endcase
 assign done = (n == 4'd12);
 assign sck  = div[5] && !cs;
 assign mosi = sh[23];
 always @(posedge clk) begin
  if (!ready) begin
   warm <= 0; n <= 0; cs <= 1'b1; div <= 0;
  end else if (!(&warm)) begin
   warm <= warm + 20'd1;
  end else if (!done) begin
   div <= div + 6'd1;
   if (&div) begin
    if (cs) begin cs <= 1'b0; sh <= {8'h9e, cmd}; bitno <= 0; end
    else begin sh <= sh << 1; bitno <= bitno + 5'd1; end
   end
   if (bitno == 5'd24 && !cs && div == 6'd15) begin
    cs <= 1'b1; n <= n + 4'd1;
   end
  end
 end
endmodule

// Compact SPI Mode 0 slave oversampled at 100 MHz (synchronous 2:1 to 50 MHz net clock).
// Supports multi-word auto-increment burst for regs (< 0x0800) and byte burst for eth windows (0x0800..0x17FF).
module spi_port(
 input sys,
 input clk50,
 input cs,
 input sck,
 input di,
 output dout,
 output reg [14:0] rd_addr,
 input [31:0] rd_data,
 output reg wr_50,
 output reg [14:0] wr_addr_50,
 output reg [31:0] wr_data_50,
 output reg tick_latch_50
);
 initial begin
  rd_addr = 0; wr_50 = 0; wr_addr_50 = 0; wr_data_50 = 0; tick_latch_50 = 0;
 end

 (* async_reg="true" *) reg [2:0] ss = 3'b111, sk = 3'b000, sd = 3'b000;
 reg [5:0] count = 0;
 reg [31:0] shr = 0, resp = 0;
 reg write_op = 0;
 reg [14:0] cur_addr = 0;

 reg wr_toggle = 0;
 reg [14:0] wr_addr_hold = 0;
 reg [31:0] wr_data_hold = 0;
 reg tick_toggle = 0;

 wire byte_burst = (cur_addr[14:11] == 4'd1) || (cur_addr[14:11] == 4'd2);
 assign dout = cs ? 1'bz : resp[31];

 always @(posedge sys) begin
  ss <= {ss[1:0], cs};
  sk <= {sk[1:0], sck};
  sd <= {sd[1:0], di};

  if (ss[2]) begin
   count <= 0;
  end else if (sk[2:1] == 2'b01) begin
   count <= count + 6'd1;
   shr   <= {shr[30:0], sd[1]};
   if (count == 6'd15) begin
    cur_addr <= {shr[13:0], sd[1]};
    rd_addr  <= {shr[13:0], sd[1]};
    write_op <= shr[14];
    if (!shr[14] && ({shr[13:0], sd[1]} == 15'h0005)) tick_toggle <= ~tick_toggle;
   end
   if (byte_burst) begin
    if (write_op && count == 6'd31) begin
     wr_addr_hold <= cur_addr;
     wr_data_hold <= {24'd0, shr[6:0], sd[1]};
     wr_toggle    <= ~wr_toggle;
    end
    if (!write_op && count == 6'd24) begin
     cur_addr[10:0] <= cur_addr[10:0] + 11'd1;
     rd_addr[10:0]  <= cur_addr[10:0] + 11'd1;
    end
   end else begin
    if (write_op && count == 6'd55) begin
     wr_addr_hold <= cur_addr;
     wr_data_hold <= {shr[30:0], sd[1]};
     wr_toggle    <= ~wr_toggle;
    end
    if (!write_op && count == 6'd24) begin
     cur_addr <= cur_addr + 15'd1;
     rd_addr  <= cur_addr + 15'd1;
    end
   end
  end else if (sk[2:1] == 2'b10) begin
   if (byte_burst && (count == 6'd24 || count == 6'd32)) begin
    resp  <= {rd_data[7:0], 24'd0};
    count <= 6'd24;
    if (write_op && count == 6'd32) begin
     cur_addr[10:0] <= cur_addr[10:0] + 11'd1;
     rd_addr[10:0]  <= cur_addr[10:0] + 11'd1;
    end
   end else if (!byte_burst && (count == 6'd24 || count == 6'd56)) begin
    resp  <= rd_data;
    count <= 6'd24;
    if (write_op && count == 6'd56) begin
     cur_addr <= cur_addr + 15'd1;
     rd_addr  <= cur_addr + 15'd1;
    end
   end else begin
    resp <= resp << 1;
   end
  end
 end

 // 100 MHz -> 50 MHz synchronous domain bridge (same EHXPLLL)
 reg wr_seen = 0, tick_seen = 0;
 always @(posedge clk50) begin
  wr_50         <= 1'b0;
  tick_latch_50 <= 1'b0;
  if (wr_toggle != wr_seen) begin
   wr_seen    <= wr_toggle;
   wr_50      <= 1'b1;
   wr_addr_50 <= wr_addr_hold;
   wr_data_50 <= wr_data_hold;
  end
  if (tick_toggle != tick_seen) begin
   tick_seen     <= tick_toggle;
   tick_latch_50 <= 1'b1;
  end
 end
endmodule

module gray64_dec(
 input clk,
 input [63:0] x,
 output [63:0] y
);
 reg [63:0] g1 = 0, g2 = 0;
 always @(posedge clk) begin
  g1 <= x  ^ (x  >> 1)  ^ (x  >> 2)  ^ (x  >> 3);
  g2 <= g1 ^ (g1 >> 4)  ^ (g1 >> 8)  ^ (g1 >> 12);
 end
 assign y = g2 ^ (g2 >> 16) ^ (g2 >> 32) ^ (g2 >> 48);
endmodule

module pads(
 input clk,
 input [3:0] pinrx,
 output [3:0] rx,
 input [2:0] tx,
 output [2:0] pintx,
 output refclk
);
 ODDRX1F forward(.SCLK(clk), .RST(1'b0), .D0(1'b0), .D1(1'b1), .Q(refclk));
 genvar i;
 generate
  for (i = 0; i < 4; i = i + 1) begin : rx_io
   IDDRX1F capture(.SCLK(clk), .RST(1'b0), .D(pinrx[i]), .Q0(), .Q1(rx[i]));
  end
  for (i = 0; i < 3; i = i + 1) begin : tx_io
   ODDRX1F launch(.SCLK(clk), .RST(1'b0), .D0(tx[i]), .D1(tx[i]), .Q(pintx[i]));
  end
 endgenerate
endmodule
