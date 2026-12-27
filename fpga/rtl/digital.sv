// AES3 (IEC 60958-4 professional stereo):
// Byte 0: 0x91 (48 kHz), 0x51 (44.1 kHz), 0x11 (extended rate in Byte 4).
// Byte 1 = 0x02 (2ch stereo), Byte 2 = 0x2C (24-bit max & sample length).
// Byte 4: 0x20 (96 kHz), 0x28 (88.2 kHz), 0x00 (44.1/48 kHz).
module aes_tx(
 input clk,
 input [9:0] phase,
 input dbl,
 input r44,
 input [23:0] word_in,
 output reg line
);
 initial begin line = 0; end

 function automatic [7:0] crcc(input [183:0] payload);
  integer i;
  reg [7:0] v;
  begin
   v = 8'hff;
   for (i = 0; i < 184; i = i + 1)
    v = (v >> 1) ^ ((v[0] ^ payload[i]) ? 8'hb8 : 8'h00);
   crcc = v;
  end
 endfunction

 localparam [183:0] STAT_48K  = 184'h00002c0291;
 localparam [183:0] STAT_44K1 = 184'h00002c0251;
 localparam [183:0] STAT_96K  = 184'h20002c0211;
 localparam [183:0] STAT_88K2 = 184'h28002c0211;
 localparam [191:0] CS_48K    = {crcc(STAT_48K),  STAT_48K};
 localparam [191:0] CS_44K1   = {crcc(STAT_44K1), STAT_44K1};
 localparam [191:0] CS_96K    = {crcc(STAT_96K),  STAT_96K};
 localparam [191:0] CS_88K2   = {crcc(STAT_88K2), STAT_88K2};

 reg [7:0] frame = 0, pre = 0;
 reg [27:0] body = 0;
 wire       subframe = dbl ? phase[8]   : phase[9];
 wire [5:0] h        = dbl ? phase[7:2] : phase[8:3];
 wire       step     = dbl ? (phase[1:0] == 2'd0) : (phase[2:0] == 3'd0);
 wire [7:0] pattern  = subframe ? 8'he4 : ((frame == 8'd0) ? 8'he8 : 8'he2);
 wire       c        = dbl ? (r44 ? CS_88K2[frame] : CS_96K[frame])
                           : (r44 ? CS_44K1[frame] : CS_48K[frame]);

 always @(posedge clk) if (step) begin
  if (h == 6'd0) begin
   line <= ~line;
   pre  <= (pattern ^ {8{line}}) << 1;
   body <= {^word_in ^ c, c, 2'b00, word_in};
  end else if (h < 6'd8) begin
   line <= pre[7];
   pre  <= pre << 1;
  end else if (!h[0]) begin
   line <= ~line;
  end else begin
   line <= line ^ body[0];
   body <= body >> 1;
   if (h == 6'd63 && subframe) frame <= (frame == 8'd191) ? 8'd0 : (frame + 8'd1);
  end
 end
endmodule

// 8-channel UltraNet (P16) TX at 512xFs biphase-mark rate (44.1 / 48 kHz only; disabled at 88.2 / 96 kHz).
// Carries top 22 audio bits plus 2-bit channel-pair ID in LSBs, V=1, U=0, and 384-subframe CS.
module ultranet_tx(
 input clk,
 input [9:0] phase,
 input en,
 input [21:0] sample_in,
 output p16_p,
 output p16_m
);
 reg [8:0] frame_cnt = 9'd0;
 reg [23:0] data_in = 24'd0;
 reg [7:0] out_buf = 8'd0;
 reg biphase = 1'b0;
 reg parity = 1'b0;

 wire [5:0] bc = phase[6:1];
 wire [2:0] ch_idx = phase[9:7];
 wire [8:0] next_frame = (frame_cnt == 9'd383) ? 9'd0 : (frame_cnt + 9'd1);
 // Channel status matches OpenAudioFPGA ultranet_tx (byte 8 = 0xC0, byte 9 = 0xF3, rest 0).
 wire cbit = (frame_cnt == 9'd64) || (frame_cnt == 9'd65) ||
             (frame_cnt == 9'd72) || (frame_cnt == 9'd73) ||
             (frame_cnt == 9'd74) || (frame_cnt == 9'd75) ||
             (frame_cnt == 9'd78) || (frame_cnt == 9'd79);

 always @(posedge clk) if (phase[0]) begin
  if (!en) begin
   biphase   <= 1'b0;
   frame_cnt <= 9'd0;
   out_buf   <= 8'd0;
  end else begin
   if (out_buf[7]) biphase <= ~biphase;
   parity <= (^data_in) ^ 1'b1 ^ cbit;

   if (bc == 6'd3)
    data_in <= {sample_in, ch_idx[2:1]};

   if (bc == 6'd63) begin
    frame_cnt <= next_frame;
    out_buf <= (next_frame == 9'd0) ? 8'h9C : (frame_cnt[0] ? 8'h93 : 8'h96);
   end else if (bc[2:0] == 3'd7) begin
    case (bc[5:3])
     3'd0: out_buf <= {1'b1, data_in[0],  1'b1, data_in[1],  1'b1, data_in[2],  1'b1, data_in[3]};
     3'd1: out_buf <= {1'b1, data_in[4],  1'b1, data_in[5],  1'b1, data_in[6],  1'b1, data_in[7]};
     3'd2: out_buf <= {1'b1, data_in[8],  1'b1, data_in[9],  1'b1, data_in[10], 1'b1, data_in[11]};
     3'd3: out_buf <= {1'b1, data_in[12], 1'b1, data_in[13], 1'b1, data_in[14], 1'b1, data_in[15]};
     3'd4: out_buf <= {1'b1, data_in[16], 1'b1, data_in[17], 1'b1, data_in[18], 1'b1, data_in[19]};
     3'd5: out_buf <= {1'b1, data_in[20], 1'b1, data_in[21], 1'b1, data_in[22], 1'b1, data_in[23]};
     3'd6: out_buf <= {1'b1, 1'b1,        1'b1, 1'b0,        1'b1, cbit,        1'b1, parity};
     default: out_buf <= out_buf;
    endcase
   end else begin
    out_buf <= {out_buf[6:0], 1'b0};
   end
  end
 end

 assign p16_p = en ?  biphase : 1'b0;
 assign p16_m = en ? ~biphase : 1'b0;
endmodule

// DL32: eight stereo 24-bit I2S DAC links (ch 0..15) in parallel with S32 TDM8.
// 1x mode: audio writes ch 0..15 during phase 768..895; snapshot R at 511, L at 1023.
// 2x mode: audio writes ch 0..15 during phase 256..383; snapshot R at 255, L at 511.
module dl32_dac(
 input clk,
 input [9:0] phase,
 input dbl,
 input mute,
 input we,
 input [4:0] ch,
 input [23:0] sample,
 output mclk,
 output bclk,
 output lrck,
 output reg [7:0] sd
);
 wire [9:0] p_next = (dbl ? (phase[8:0] == 9'h1ff) : (phase == 10'h3ff)) ? 10'd0 : (phase + 10'd1);
 reg mclk_q = 0, bclk_q = 0, lrck_q = 0;
 assign mclk = mclk_q; // 256 fs
 assign bclk = bclk_q; // 64 fs
 assign lrck = lrck_q; // fs (L=0, R=1)

 wire bclk_fall = dbl ? (&phase[2:0]) : (&phase[3:0]);
 wire lrck_edge = dbl ? (&phase[7:0]) : (&phase[8:0]);
 wire load_left = dbl ? phase[8]      : phase[9];

 reg [23:0] words[0:15], shift[0:7];
 integer lane;
 initial begin
  sd = 0;
  for (lane = 0; lane < 16; lane = lane + 1) words[lane] = 0;
  for (lane = 0; lane < 8; lane = lane + 1) shift[lane] = 0;
 end
 always @(posedge clk) begin
  mclk_q <= dbl ? p_next[0] : p_next[1];
  bclk_q <= dbl ? p_next[2] : p_next[3];
  lrck_q <= dbl ? p_next[8] : p_next[9];
  if (mute) begin
   for (lane = 0; lane < 16; lane = lane + 1) words[lane] <= 0;
   for (lane = 0; lane < 8; lane = lane + 1) shift[lane] <= 0;
  end else if (we && !ch[4]) begin
   words[ch[3:0]] <= sample;
  end
  // Update serial data on BCLK falling edges. Standard I2S:
  // 1 BCLK dummy 0 after each LRCK edge, then 24-bit MSB-first, then 7 zero tail bits.
  if (bclk_fall) begin
   for (lane = 0; lane < 8; lane = lane + 1) begin
    sd[lane] <= (mute || lrck_edge) ? 1'b0 : shift[lane][23];
    if (!mute) begin
     if (lrck_edge)
      shift[lane] <= load_left ? words[2*lane] : words[2*lane+1];
     else
      shift[lane] <= {shift[lane][22:0], 1'b0};
    end
   end
  end
 end
endmodule

module outputs(
 input clk,
 input [9:0] phase,
 input dbl,
 input r44,
 input bank,
 input we,
 input [4:0] ch,
 input [23:0] sample,
 input is_aes50,
 input mute_aud,
 input [21:0] a50_p16_a,
 input [21:0] a50_p16_b,
 output [2:0] p16_ch,
 output reg [1:0] da,
 output reg adat,
 output reg adat2,
 output aes_a,
 output aes_b,
 output p16_a_p,
 output p16_a_m,
 output p16_b_p,
 output p16_b_m
);
 initial begin da = 0; adat = 0; adat2 = 0; end
 // Single-read-port registered 64x24 double-bank in 1 DP16KD (0 DPR16X4).
 (* ram_style = "block" *) reg [23:0] ram[0:63];
 reg [23:0] ram_q = 0;
 integer i;
 initial for (i = 0; i < 64; i = i + 1) ram[i] = 0;

 reg [23:0] lo = 0, hi = 0;
 reg [2:0] chan = 0, group_no = 0, sub = 0;
 reg [23:0] bits = 0, bits2 = 0;
 wire [7:0] bitno = phase[9:2];
 assign p16_ch = phase[9:7];

 reg [23:0] r_left = 0, r_right = 0, r_adat2 = 0, r_aes_a = 0, r_aes_b = 0;
 reg [21:0] r_p16_a = 0, r_p16_b = 0;

 wire [2:0] da_slot      = dbl ? phase[8:6] : phase[9:7];
 wire       da_step      = dbl ? (phase[0] == 1'b1) : (phase[1:0] == 2'd0);
 wire       da_load      = dbl ? (phase[5:0] == 6'd63) : (phase[6:2] == 5'd0);
 wire       wrap_bank    = dbl ? (phase[8:3] == 6'd63) : ((phase[9:2] == 8'hff) || (phase[9:2] == 8'hfe));
 wire       r_bank_next  = wrap_bank ? bank : ~bank;
 wire [2:0] next_da_slot = (dbl ? (phase[5:2] == 4'd15) : (phase[6:2] == 5'd31)) ? (da_slot + 3'd1) : da_slot;
 wire       next_aes_sub = dbl ? ~phase[8] : ~phase[9];
 wire [2:0] adat_ch_sel  = (bitno < 8'd16) ? 3'd0 : (chan + 3'd1);
 wire [4:0] adat_r_ch    = {2'b10, adat_ch_sel};
 wire [4:0] adat2_r_ch   = {2'b11, adat_ch_sel};
 wire [2:0] aes_group    = is_aes50 ? 3'b011 : 3'b110;
 wire       aes_slot     = dbl ? (phase[7:3] == 5'd31) : (phase[8:3] == 6'd63);
 wire       p16_slot     = !dbl && (phase[6:2] == 5'd0);

 // 4-phase registered BRAM read schedule (1-cycle latency: addr on slot k -> data latched on slot k+1).
 // Idle cycles on slot 0/1 fetch P16 mirror (0..15) in 1x mode and slot 2 fetches ADAT2 (24..31).
 reg [5:0] ram_raddr;
 always @* begin
  case (phase[1:0])
   2'd0:    ram_raddr = p16_slot ? {~bank, 2'b00, p16_ch} : {r_bank_next, 2'b00, next_da_slot};
   2'd1:    ram_raddr = p16_slot ? {~bank, 2'b01, p16_ch} : {r_bank_next, 2'b01, next_da_slot};
   2'd2:    ram_raddr = aes_slot ? {r_bank_next, aes_group, (phase[2] ? 1'b1 : 1'b0), next_aes_sub}
                                 : {~bank, adat2_r_ch};
   default: ram_raddr = {~bank, adat_r_ch};
  endcase
 end

 aes_tx a(clk, phase, dbl, r44, r_aes_a, aes_a);
 aes_tx b(clk, phase, dbl, r44, r_aes_b, aes_b);
 ultranet_tx p16a(clk, phase, !dbl, (mute_aud ? 22'd0 : (is_aes50 ? a50_p16_a : r_p16_a)), p16_a_p, p16_a_m);
 ultranet_tx p16b(clk, phase, !dbl, (mute_aud ? 22'd0 : (is_aes50 ? a50_p16_b : r_p16_b)), p16_b_p, p16_b_m);

 always @(posedge clk) begin
  if (we) ram[{bank, ch}] <= sample;
  ram_q <= ram[ram_raddr];

  case (phase[1:0])
   2'd0: ;
   2'd1: if (p16_slot) r_p16_a <= ram_q[23:2]; else r_left  <= ram_q;
   2'd2: if (p16_slot) r_p16_b <= ram_q[23:2]; else r_right <= ram_q;
   2'd3: begin
    if (aes_slot) begin
     if (!phase[2]) r_aes_a <= ram_q;
     else           r_aes_b <= ram_q;
    end else begin
     r_adat2 <= ram_q;
    end
   end
  endcase

  if (da_step) begin
   if (da_load) begin
    da <= {r_right[23], r_left[23]};
    lo <= r_left << 1;
    hi <= r_right << 1;
   end else begin
    da <= {hi[23], lo[23]};
    lo <= lo << 1;
    hi <= hi << 1;
   end
  end

  // ADAT1_TX carries physical 16..23 at 44.1/48 kHz; ADAT2_TX carries 24..31 in AES50 (48 kHz).
  // Both ADAT optical outputs are held quiet (0) in double-rate (88.2/96 kHz) modes.
  if (dbl) begin
   adat  <= 1'b0;
   adat2 <= 1'b0;
  end else if (phase[1:0] == 2'd0) begin
   if (bitno < 8'd16) begin
    chan <= 0; group_no <= 0; sub <= 0;
    if (bitno == 8'd10 || bitno == 8'd15) begin
     adat  <= ~adat;
     adat2 <= is_aes50 ? ~adat2 : 1'b0;
    end
    if (!is_aes50) adat2 <= 1'b0;
    bits  <= ram_q;   // ram_q holds adat_r_ch fetched on phase[1:0]==3
    bits2 <= r_adat2;
   end else if (sub == 3'd4) begin
    adat  <= ~adat;
    adat2 <= is_aes50 ? ~adat2 : 1'b0;
    sub   <= 0;
    if (group_no == 3'd5) begin
     group_no <= 0;
     chan     <= chan + 3'd1;
     bits     <= ram_q;
     bits2    <= r_adat2;
    end else begin
     group_no <= group_no + 3'd1;
    end
   end else begin
    adat  <= adat ^ bits[23];
    adat2 <= is_aes50 ? (adat2 ^ bits2[23]) : 1'b0;
    bits  <= bits << 1;
    bits2 <= bits2 << 1;
    sub   <= sub + 3'd1;
   end
  end
 end
endmodule
