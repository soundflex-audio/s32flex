// 8-cycle/channel 4-DSP (MULT18X18D) binary32 gain & fade unit:
// Input channels: i24 -> exact binary32 * Q4.20 linear gain (24-sample ramp).
// Output channels: network binary32 (or PCM24 when use_float=0) * fade(0..256)/256 -> saturated PCM24.
// Uses 4 parallel 12x12 DSP multiplies so all 64 channels complete in 512 cycles (44.1/48/88.2/96 kHz).
module fp_gain(
 input clk,
 input [2:0] slot,
 input [23:0] pcm,
 input [23:0] gain,
 input use_float,
 input [31:0] raw,
 output reg [31:0] result
);
 initial begin result = 0; end

 function automatic [4:0] clz(input [23:0] a);
  integer i;
  begin
   clz = 5'd24;
   for (i = 0; i < 24; i = i + 1) if (a[i]) clz = 5'd23 - i[4:0];
  end
 endfunction

 reg [23:0] mag = 0, g = 0, ma = 0, mb = 0;
 reg [4:0]  za = 0, zb = 0;
 reg        sign = 0, zero = 0;
 reg [7:0]  bias = 0, exp = 0;
 reg [23:0] p00 = 0, p10 = 0, p01 = 0, p11 = 0;
 reg [47:0] sum = 0;

 wire [7:0]  raw_exp = raw[30:23];
 wire [47:0] norm    = sum[47] ? sum : (sum << 1);
 wire [24:0] rounded = {1'b0, norm[47:24]} + (norm[23] && (norm[24] || |norm[22:0]));
 wire [7:0]  en      = exp + {7'd0, sum[47]};

 always @(posedge clk) begin
  case (slot)
   3'd1: begin
    g <= gain;
    if (use_float) begin
     mag  <= (raw_exp < 8'd103 || raw_exp == 8'd255) ? 24'd0 : {1'b1, raw[22:0]};
     sign <= raw[31];
     bias <= (raw_exp > 8'd150) ? 8'd153 : (raw_exp + 8'd3);
    end else begin
     mag  <= pcm[23] ? -pcm : pcm;
     sign <= pcm[23];
     bias <= 8'd130;
    end
   end
   3'd2: begin
    za   <= clz(mag);
    zb   <= clz(g);
    zero <= !mag || !g;
   end
   3'd3: begin
    ma  <= mag << za;
    mb  <= g << zb;
    exp <= bias - za - zb;
   end
   3'd4: begin
    p00 <= ma[11:0]  * mb[11:0];
    p10 <= ma[23:12] * mb[11:0];
    p01 <= ma[11:0]  * mb[23:12];
    p11 <= ma[23:12] * mb[23:12];
   end
   3'd5: begin
    sum <= {p11, 24'd0} + ({12'd0, p10, 12'd0} + {12'd0, p01, 12'd0}) + {24'd0, p00};
   end
   3'd6: begin
    result <= zero ? 32'd0 : {sign, en + {7'd0, rounded[24]}, rounded[22:0]};
   end
   default: ;
  endcase
 end
endmodule

module to_pcm(input [31:0] f, output [23:0] pcm);
 wire [7:0] e = f[30:23];
 wire [24:0] frac = {1'b1, f[22:0], 1'b0} >> (7'd127 - e[6:0]);
 wire [23:0] mag  = frac[24:1] + frac[0];
 assign pcm = (e == 8'd255 || e < 8'd103) ? 24'd0 :
              (e >= 8'd127 || mag[23]) ? (f[31] ? 24'h800000 : 24'h7fffff) :
              (f[31] ? -mag : mag);
endmodule

// TDM8 input: single rate (AD_BCLK = phase[1], 1024 cyc/sample) & double rate (AD_BCLK = phase[0], 512 cyc/sample).
// Hardware AD_REVERSED = 1 corrected via ~tslot (7 - slot).
module tdm_input(
 input clk,
 input [9:0] phase,
 input dbl,
 input bank,
 input [3:0] ad,
 input [4:0] channel,
 output reg [23:0] pcm
);
 initial begin pcm = 0; end
 reg [23:0] sr[0:3];
 (* ram_style = "block" *) reg [23:0] frame[0:63];
 integer l;
 wire [4:0] bitin      = dbl ? phase[5:1] : phase[6:2];
 wire [2:0] tslot      = dbl ? phase[8:6] : phase[9:7];
 wire       shift_en   = dbl ? phase[0]   : (phase[1:0] == 2'd2);
 wire [1:0] wlane      = dbl ? {bitin[0], phase[0]} : phase[1:0];
 wire       write_lane = dbl ? (bitin == 5'd24 || bitin == 5'd25) : (bitin == 5'd24);
 always @(posedge clk) begin
  if (shift_en && bitin < 5'd24)
   for (l = 0; l < 4; l = l + 1) sr[l] <= {sr[l][22:0], ad[l]};
  if (write_lane)
   frame[{bank, wlane, ~tslot}] <= sr[wlane];
  pcm <= frame[{~bank, channel}];
 end
endmodule

module engine(
 input clk,
 input net,
 input [9:0] phase,
 input dbl,
 input [3:0] ad,
 input [31:0] phys_sample,
 input active,
 input play_is_pcm,
 input is_aes50,
 input expect_play, fade_out, dig_mute,
 input in_mute,
 input [31:0] play_float,
 input play_ok,
 input gain_toggle,
 input gain_staged,
 input [4:0] gi,
 input [23:0] goal,
 input [23:0] delta,
 input arm_b0_req,
 input [15:0] exec_t0,
 input arm_b1_req,
 input [15:0] exec_t1,
 output reg arm_b0_ack,
 output reg arm_b1_ack,
 output reg pend_b0_out,
 output reg pend_b1_out,
 input snap_req,
 input [6:0] meter_index,
 output reg [23:0] meter,
 output reg snap_ack,
 output [4:0] ch,
 output [31:0] fp,
 output [23:0] tx_pcm24,
 output tx_we,
 output out_we,
 output [23:0] rendered,
 output mute_aud_out,
 output reg [31:0] misses
);
 initial begin
  snap_ack = 0; misses = 0;
  arm_b0_ack = 0; arm_b1_ack = 0; pend_b0_out = 0; pend_b1_out = 0;
 end

 // Unified 8-cycle/channel schedule: runs during phase 512..1023 in 1x mode, phase 0..511 in 2x mode.
 wire       eng_en = dbl ? 1'b1 : phase[9];
 wire [5:0] id     = phase[8:3];
 wire [2:0] slot   = phase[2:0];
 assign ch = id[4:0];

 wire [23:0] src, quant;
 tdm_input input_bus(clk, phase, dbl, phys_sample[0], ad, ch, src);

 // Unified 256 x 24-bit gain RAM (1 DP16KD):
 // 0..31: current, 32..63: target, 64..95: slew, 96..127: stg_target, 128..159: stg_slew.
 (* ram_style = "block" *) reg [23:0] g_ram[0:255];
 reg [23:0] g_q = 0;
 reg [31:0] stg_dirty = 0;
 (* ram_style = "distributed" *) reg [8:0] fade[0:31];
 reg [23:0] peak[0:127], snapshot[0:127];
 integer i;
 initial begin
  for (i = 0; i < 256; i = i + 1) g_ram[i] = (i < 64 || (i >= 96 && i < 128)) ? 24'd1048576 : 24'd0;
  for (i = 0; i < 32; i = i + 1) fade[i] = 0;
  for (i = 0; i < 128; i = i + 1) begin
   peak[i] = 0; snapshot[i] = 0;
  end
 end

 (* async_reg="true" *) reg [2:0] gs = 0, ss = 0, ab0 = 0, ab1 = 0;
 (* async_reg="true" *) reg [1:0] expected_s = 0, fade_s = 0, mute_s = 0, in_mute_s = 0, pcm_s = 0;
 reg window = 0, warmed = 0;
 reg pend_b0 = 0, pend_b1 = 0;
 reg commit_b0 = 0, commit_b1 = 0;
 reg [15:0] t0_aud = 0, t1_aud = 0;
 localparam [1:0] G_IDLE = 2'd0, G_WAIT_GOAL = 2'd1, G_WAIT_DELTA = 2'd2;
 reg [1:0]  g_st = G_IDLE;
 reg        g_pend_stg = 0;
 reg [4:0]  g_pend_ch = 0;
 reg [23:0] g_pend_goal = 0, g_pend_delta = 0;
 reg [23:0] a = 0, b = 0, d = 0;
 reg        cur_use_stg = 0;

 wire mute_aud    = mute_s[1];
 wire in_mute_aud = in_mute_s[1];
 assign mute_aud_out = mute_aud;
 wire play_pcm    = pcm_s[1];
 wire use_float   = id[5] && !play_pcm;
 wire [23:0] dist_abs  = (a > b) ? (a - b) : (b - a);
 wire [23:0] next_gain = (dist_abs <= d || !d) ? b : ((a > b) ? (a - d) : (a + d));
 wire [8:0]  scale     = (mute_aud || !play_ok) ? 9'd0 :
                         fade_s[1] ? ((fade[ch] < 9'd2) ? 9'd0 : fade[ch] - 9'd2) :
                         ((fade[ch] == 9'd256) ? 9'd256 : (fade[ch] + 9'd1));
 wire [23:0] out_gain  = {3'd0, scale, 12'd0};
 wire [23:0] in_pcm    = (warmed && active && !in_mute_aud) ? src : 24'd0;
 wire [23:0] fp_pcm    = id[5] ? play_float[23:0] : in_pcm;
 wire [23:0] fp_gain_v = id[5] ? out_gain : next_gain;

 fp_gain multiply(clk, slot, fp_pcm, fp_gain_v, use_float, play_float, fp);
 to_pcm round_out(fp, quant);

 // Meter quantization registered at slot 7 and peak/snapshot updated at slot 0 of next channel.
 // Last metered channel id=59 finishes at slot 0 of id=60 (31 cycles before end_sample).
 reg [23:0] meter_q = 0, old = 0;
 reg [6:0]  meter_idx_d = 0;
 reg        meter_en_d = 0, meter_out_d = 0;
 wire [23:0] meter_val = (meter_out_d && mute_aud) ? 24'd0 : meter_q;

 assign tx_pcm24 = quant;
 assign rendered = mute_aud ? 24'd0 : quant;
 assign tx_we    = eng_en && (slot == 3'd7) && (id < 6'd32);
 assign out_we   = eng_en && (slot == 3'd7) && (id >= 6'd32) && (is_aes50 || (id < 6'd60));

 // 68 contiguous DSPro StageGrid 4000 meter slots: 0..31 ADC, 32..39 zero (AES IN), 40..67 outputs.
 wire [6:0] index = (id < 6'd32) ? {2'b00, ch} : (id + 7'd8);

 function automatic [23:0] abs24(input [23:0] u);
  abs24 = u[23] ? -u : u;
 endfunction

 // Early Bank 0/1 activation latch at phase==507 so ch0 prefetch at phase==508..510 sees it cleanly
 // (in 1x mode phase 507 belongs to current phys_sample; in 2x mode it precedes phys_sample + 1).
 wire [15:0] cmp_phys16 = dbl ? (phys_sample[15:0] + 16'd1) : phys_sample[15:0];
 wire fire_b0_next = pend_b0 && ($signed(cmp_phys16 - t0_aud) >= 0);
 wire fire_b1_next = pend_b1 && ($signed(cmp_phys16 - t1_aud) >= 0);
 wire end_sample   = dbl ? (phase[8:0] == 9'h1ff) : (phase == 10'h3ff);

 wire [4:0] ch_next   = (id == 6'd63) ? 5'd0 : (ch + 5'd1);
 wire       use_stg_n = (!ch_next[4] ? commit_b0 : commit_b1) && stg_dirty[ch_next];

 // Single registered read port for g_ram (prefetch upcoming channel during slots 4..6)
 reg [7:0] g_raddr;
 always @* begin
  case (slot)
   3'd4:    g_raddr = {3'd0, ch_next};
   3'd5:    g_raddr = {use_stg_n ? 3'd3 : 3'd1, ch_next};
   default: g_raddr = {use_stg_n ? 3'd4 : 3'd2, ch_next};
  endcase
 end

 // Single write port for g_ram (audio owns slots 1..3 while eng_en && id<32; MCU uses slots 0 and 7)
 wire mcu_wr_slot = (slot == 3'd0) || (slot == 3'd7);
 reg        g_we;
 reg [7:0]  g_waddr;
 reg [23:0] g_wdata;
 always @* begin
  g_we    = 1'b0;
  g_waddr = 8'd0;
  g_wdata = 24'd0;
  if (eng_en && id < 6'd32 && slot == 3'd1) begin
   g_we    = 1'b1;
   g_waddr = {3'd0, ch};
   g_wdata = next_gain;
  end else if (eng_en && id < 6'd32 && slot == 3'd2 && cur_use_stg) begin
   g_we    = 1'b1;
   g_waddr = {3'd1, ch};
   g_wdata = b;
  end else if (eng_en && id < 6'd32 && slot == 3'd3 && cur_use_stg) begin
   g_we    = 1'b1;
   g_waddr = {3'd2, ch};
   g_wdata = d;
  end else if (g_st == G_WAIT_GOAL && mcu_wr_slot) begin
   g_we    = 1'b1;
   g_waddr = {g_pend_stg ? 3'd3 : 3'd1, g_pend_ch};
   g_wdata = g_pend_goal;
  end else if (g_st == G_WAIT_DELTA && mcu_wr_slot) begin
   g_we    = 1'b1;
   g_waddr = {g_pend_stg ? 3'd4 : 3'd2, g_pend_ch};
   g_wdata = g_pend_delta;
  end
 end

 always @(posedge net) meter <= snapshot[meter_index];

 always @(posedge clk) begin
  gs        <= {gs[1:0], gain_toggle};
  ss        <= {ss[1:0], snap_req};
  ab0       <= {ab0[1:0], arm_b0_req};
  ab1       <= {ab1[1:0], arm_b1_req};
  expected_s <= {expected_s[0], expect_play};
  fade_s    <= {fade_s[0], fade_out};
  mute_s    <= {mute_s[0], dig_mute};
  in_mute_s <= {in_mute_s[0], in_mute};
  pcm_s     <= {pcm_s[0], play_is_pcm};

  if (g_we) g_ram[g_waddr] <= g_wdata;
  g_q <= g_ram[g_raddr];

  // Explicit 2-step MCU gain commit state machine using conflict-free slots 0 and 7.
  if (gs[1] != gs[2]) begin
   g_st         <= G_WAIT_GOAL;
   g_pend_stg   <= gain_staged;
   g_pend_ch    <= gi;
   g_pend_goal  <= goal;
   g_pend_delta <= delta;
  end else if (g_st == G_WAIT_GOAL && mcu_wr_slot) begin
   g_st <= G_WAIT_DELTA;
  end else if (g_st == G_WAIT_DELTA && mcu_wr_slot) begin
   if (g_pend_stg) stg_dirty[g_pend_ch] <= 1'b1;
   g_st <= G_IDLE;
  end

  if (ab0[1] != ab0[2]) begin
   t0_aud     <= exec_t0;
   pend_b0    <= 1'b1;
   arm_b0_ack <= ab0[1];
  end
  if (ab1[1] != ab1[2]) begin
   t1_aud     <= exec_t1;
   pend_b1    <= 1'b1;
   arm_b1_ack <= ab1[1];
  end

  if (phase == 10'd0) window <= ss[2];
  if (phase == 10'd507) begin
   commit_b0 <= fire_b0_next;
   commit_b1 <= fire_b1_next;
   if (fire_b0_next) pend_b0 <= 1'b0;
   if (fire_b1_next) pend_b1 <= 1'b0;
  end
  if (end_sample) begin
   snap_ack <= window;
   warmed   <= active;
  end

  pend_b0_out <= pend_b0 || commit_b0;
  pend_b1_out <= pend_b1 || commit_b1;

  // Latch prefetched current/target/slew for upcoming input channel (slots 5..7)
  if (slot == 3'd5) a <= g_q;
  if (slot == 3'd6) begin b <= g_q; cur_use_stg <= use_stg_n; end
  if (slot == 3'd7) d <= g_q;

  if (eng_en && id < 6'd32 && slot == 3'd3 && cur_use_stg) stg_dirty[ch] <= 1'b0;

  if (eng_en && slot == 3'd1 && id >= 6'd32 && (is_aes50 || id < 6'd60)) begin
   fade[ch] <= scale;
   if (expected_s[1] && !mute_aud && !play_ok && fade[ch] != 9'd0) misses <= misses + 32'd1;
  end

  if (slot == 3'd7) begin
   old         <= peak[index];
   meter_q     <= quant;
   meter_idx_d <= index;
   meter_en_d  <= eng_en && (id < 6'd60);
   meter_out_d <= id[5];
  end
  if (slot == 3'd0 && meter_en_d) begin
   if (window != snap_ack) snapshot[meter_idx_d] <= old;
   peak[meter_idx_d] <= (window != snap_ack || abs24(meter_val) > abs24(old)) ? meter_val : old;
  end
 end
endmodule
