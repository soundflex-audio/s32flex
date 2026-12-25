// Single-DSP (MULT18X18D) binary32 gain & fade unit:
// Input channels: i24 -> exact binary32 * Q4.20 linear gain (24-sample ramp).
// Output channels: network binary32 (or PCM24 when use_float=0) * fade(0..256)/256 -> saturated PCM24.
module fp_gain(
 input clk,
 input [3:0] slot,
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

 reg [23:0] mag, g, ma, mb;
 reg [4:0] za, zb;
 reg sign, zero;
 reg [7:0] bias;
 wire [7:0] raw_exp = raw[30:23];
 reg [7:0] exp;
 reg [11:0] x, y;
 reg [23:0] p;
 reg [47:0] sum;
 reg [24:0] rounded;
 reg [7:0] en;
 wire [47:0] norm = sum[47] ? sum : (sum << 1);

 always @(posedge clk) begin
  p <= x * y;
  case (slot)
   4'd2: begin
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
   4'd3:  begin za <= clz(mag); zb <= clz(g); zero <= !mag || !g; end
   4'd4:  begin ma <= mag << za; mb <= g << zb; exp <= bias - za - zb; end
   4'd5:  begin x <= ma[11:0];  y <= mb[11:0]; end
   4'd6:  begin x <= ma[23:12]; y <= mb[11:0]; end
   4'd7:  begin x <= ma[11:0];  y <= mb[23:12]; sum <= p; end
   4'd8:  begin x <= ma[23:12]; y <= mb[23:12]; sum <= sum + {p, 12'd0}; end
   4'd9:  sum <= sum + {p, 12'd0};
   4'd10: sum <= sum + {p, 24'd0};
   4'd11: begin
    rounded <= {1'b0, norm[47:24]} + (norm[23] && (norm[24] || |norm[22:0]));
    en      <= exp + sum[47];
   end
   4'd12: result <= zero ? 32'd0 : {sign, en + {7'd0, rounded[24]}, rounded[22:0]};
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

// TDM8 input: AD_BCLK = phase[1], rising edge at phase[1:0] == 2 (CS5368).
// Hardware AD_REVERSED = 1 corrected via ~phase[9:7] (7 - slot).
module tdm_input(
 input clk,
 input [9:0] phase,
 input bank,
 input [3:0] ad,
 input [4:0] channel,
 output reg [23:0] pcm
);
 initial begin pcm = 0; end
 reg [23:0] sr[0:3];
 (* ram_style = "block" *) reg [23:0] frame[0:63];
 integer l;
 always @(posedge clk) begin
  if (phase[1:0] == 2'd2 && phase[6:2] < 5'd24)
   for (l = 0; l < 4; l = l + 1) sr[l] <= {sr[l][22:0], ad[l]};
  if (phase[6:2] == 5'd24)
   frame[{bank, phase[1:0], ~phase[9:7]}] <= sr[phase[1:0]];
  pcm <= frame[{~bank, channel}];
 end
endmodule

module engine(
 input clk,
 input net,
 input [9:0] phase,
 input [3:0] ad,
 input [31:0] phys_sample,
 input active,
 input play_is_pcm,
 input is_aes50,
 input dig_mute,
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

 wire [5:0] id   = phase[9:4];
 wire [3:0] slot = phase[3:0];
 assign ch = id[4:0];

 wire [23:0] src, quant;
 tdm_input input_bus(clk, phase, phys_sample[0], ad, ch, src);

 // Unified 256 x 24-bit gain RAM (1 DP16KD replacing 60 DPR16X4):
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
 (* async_reg="true" *) reg [1:0] mute_s = 0, in_mute_s = 0, pcm_s = 0;
 reg window = 0, warmed = 0;
 reg pend_b0 = 0, pend_b1 = 0;
 reg commit_b0 = 0, commit_b1 = 0;
 reg [15:0] t0_aud = 0, t1_aud = 0;
 localparam [1:0] G_IDLE = 2'd0, G_WAIT_GOAL = 2'd1, G_WAIT_DELTA = 2'd2;
 reg [1:0]  g_st = G_IDLE;
 reg        g_pend_stg = 0;
 reg [4:0]  g_pend_ch = 0;
 reg [23:0] g_pend_goal = 0, g_pend_delta = 0;
 reg [23:0] coeff = 24'd1048576, sample = 0, a = 0, b = 0, d = 0;
 reg        cur_use_stg = 0;
 reg [8:0]  saved_scale = 0;

 wire mute_aud    = mute_s[1];
 wire in_mute_aud = in_mute_s[1];
 assign mute_aud_out = mute_aud;
 wire play_pcm    = pcm_s[1];
 wire use_float   = id[5] && !play_pcm;
 wire [23:0] dist_abs  = (a > b) ? (a - b) : (b - a);
 wire [23:0] next_gain = (dist_abs <= d || !d) ? b : ((a > b) ? (a - d) : (a + d));
 wire [8:0] scale      = (mute_aud || !play_ok) ? 9'd0 : ((fade[ch] == 9'd256) ? 9'd256 : (fade[ch] + 9'd1));
 wire [23:0] out_gain  = {3'd0, saved_scale, 12'd0};

 fp_gain multiply(clk, slot, sample, id[5] ? out_gain : coeff, use_float, play_float, fp);
 to_pcm round_out(fp, quant);

 reg [23:0] meter_q = 0;
 wire [23:0] meter_val = (id[5] && mute_aud) ? 24'd0 : meter_q;
 assign tx_pcm24 = quant;
 assign rendered = mute_aud ? 24'd0 : quant;
 assign tx_we    = (slot == 4'd15) && (id < 6'd32);
 assign out_we   = (slot == 4'd15) && (id >= 6'd32) && (is_aes50 || (id < 6'd60));

 // 68 contiguous DSPro StageGrid 4000 meter slots: 0..31 ADC, 32..39 zero (AES IN), 40..67 outputs.
 wire [6:0] index = (id < 6'd32) ? {2'b00, ch} : (id + 7'd8);
 reg [23:0] old = 0;

 function automatic [23:0] abs24(input [23:0] u);
  abs24 = u[23] ? -u : u;
 endfunction

 // Early Bank 0/1 activation latch at phase==1019 so ch0 prefetch at phase==1020..1023 sees it cleanly
 wire [15:0] next_phys16 = phys_sample[15:0] + 16'd1;
 wire fire_b0_next = pend_b0 && ($signed(next_phys16 - t0_aud) >= 0);
 wire fire_b1_next = pend_b1 && ($signed(next_phys16 - t1_aud) >= 0);

 wire [4:0] ch_next   = (id == 6'd63) ? 5'd0 : (ch + 5'd1);
 wire       use_stg_n = (!ch_next[4] ? commit_b0 : commit_b1) && stg_dirty[ch_next];

 // Single registered read port for g_ram (prefetch upcoming channel during slots 12..14)
 reg [7:0] g_raddr;
 always @* begin
  case (slot)
   4'd12:   g_raddr = {3'd0, ch_next};
   4'd13:   g_raddr = {use_stg_n ? 3'd3 : 3'd1, ch_next};
   default: g_raddr = {use_stg_n ? 3'd4 : 3'd2, ch_next};
  endcase
 end

 // Single write port for g_ram
 reg        g_we;
 reg [7:0]  g_waddr;
 reg [23:0] g_wdata;
 always @* begin
  g_we    = 1'b0;
  g_waddr = 8'd0;
  g_wdata = 24'd0;
  if (id < 6'd32 && slot == 4'd1) begin
   g_we    = 1'b1;
   g_waddr = {3'd0, ch};
   g_wdata = next_gain;
  end else if (id < 6'd32 && slot == 4'd2 && cur_use_stg) begin
   g_we    = 1'b1;
   g_waddr = {3'd1, ch};
   g_wdata = b;
  end else if (id < 6'd32 && slot == 4'd3 && cur_use_stg) begin
   g_we    = 1'b1;
   g_waddr = {3'd2, ch};
   g_wdata = d;
  end else if (g_st == G_WAIT_GOAL && slot == 4'd5) begin
   g_we    = 1'b1;
   g_waddr = {g_pend_stg ? 3'd3 : 3'd1, g_pend_ch};
   g_wdata = g_pend_goal;
  end else if (g_st == G_WAIT_DELTA && slot == 4'd6) begin
   g_we    = 1'b1;
   g_waddr = {g_pend_stg ? 3'd4 : 3'd2, g_pend_ch};
   g_wdata = g_pend_delta;
  end
 end

 always @(posedge net) meter <= snapshot[meter_index];

 always @(posedge clk) begin
  g_q <= g_ram[g_raddr];
  if (g_we) g_ram[g_waddr] <= g_wdata;

  gs     <= {gs[1:0], gain_toggle};
  ss     <= {ss[1:0], snap_req};
  ab0    <= {ab0[1:0], arm_b0_req};
  ab1    <= {ab1[1:0], arm_b1_req};
  mute_s    <= {mute_s[0], dig_mute};
  in_mute_s <= {in_mute_s[0], in_mute};
  pcm_s     <= {pcm_s[0], play_is_pcm};

  if (gs[1] != gs[2]) begin
   g_st         <= G_WAIT_GOAL;
   g_pend_stg   <= gain_staged;
   g_pend_ch    <= gi;
   g_pend_goal  <= goal;
   g_pend_delta <= delta;
  end else if (g_st == G_WAIT_GOAL && slot == 4'd5) begin
   g_st <= G_WAIT_DELTA;
  end else if (g_st == G_WAIT_DELTA && slot == 4'd6) begin
   g_st                 <= G_IDLE;
   stg_dirty[g_pend_ch] <= g_pend_stg;
  end

  if (ab0[1] != ab0[2]) begin
   pend_b0    <= 1'b1;
   t0_aud     <= exec_t0;
   arm_b0_ack <= ab0[1];
  end
  if (ab1[1] != ab1[2]) begin
   pend_b1    <= 1'b1;
   t1_aud     <= exec_t1;
   arm_b1_ack <= ab1[1];
  end

  if (phase == 10'd0) window <= ss[2];
  if (phase == 10'd1019) begin
   commit_b0 <= fire_b0_next;
   commit_b1 <= fire_b1_next;
   if (fire_b0_next) pend_b0 <= 1'b0;
   if (fire_b1_next) pend_b1 <= 1'b0;
  end
  if (&phase) begin
   snap_ack <= window;
   warmed   <= active;
  end

  pend_b0_out <= pend_b0 || commit_b0;
  pend_b1_out <= pend_b1 || commit_b1;

  // Latch prefetched current/target/slew for upcoming input channel (slots 13..15)
  if (slot == 4'd13) a <= g_q;
  if (slot == 4'd14) begin b <= g_q; cur_use_stg <= use_stg_n; end
  if (slot == 4'd15) d <= g_q;

  if (id < 6'd32 && slot == 4'd3 && cur_use_stg) stg_dirty[ch] <= 1'b0;

  if (slot == 4'd1) begin
   saved_scale <= scale;
  end
  if (slot == 4'd1 && id < 6'd32) begin
   coeff  <= next_gain;
   sample <= (warmed && active && !in_mute_aud) ? src : 24'd0;
  end else if (slot == 4'd1 && (is_aes50 || id < 6'd60)) begin
   sample   <= play_float[23:0];
   fade[ch] <= scale;
   if (!mute_aud && !play_ok && fade[ch] != 9'd0) misses <= misses + 32'd1;
  end

  if (slot == 4'd13) begin
   old     <= peak[index];
   meter_q <= quant;
  end
  if (slot == 4'd14 && id < 6'd60) begin
   if (window != snap_ack) snapshot[index] <= old;
   peak[index] <= (window != snap_ack || abs24(meter_val) > abs24(old)) ? meter_val : old;
  end
 end
endmodule
