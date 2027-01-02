// Per-PHY TX scheduler with:
// - double-buffered 8-stream table + 40-slot per-stream ch_map + active_token,
// - shared top-level 64x32 float32 history reader (4-slot fixed TDM, <=5-cycle latency),
// - slot-preserving bank swap (unchanged enabled slots keep waitq/due intact),
// - strict audio > control priority with external per-port egress arbiter,
// - control TX SFD sample_time patch (sync.03 t3) and egress SFD timestamp pulse.
module tx_port #(parameter PORT = 0)(
 input clk,
 input tx_en,
 input st_jam,
 input [31:0] now,
 input [5:0]  phys_now,
 input [31:0] active_token,
 input [31:0] prev_token,
 input active_bank,
 input swap_pulse,
 input [47:0] mac,
 input tick,
 input beat,
 input beacon_en,
 input beacon_vlan,
 input beacon_port,
 input beacon_sticky,
 input act_armed,
 input [31:0] shadow_token,
 input [31:0] act_st,
 input rate_dbl,
 input rate_44k1,
 input [31:0] trans_state,
 input [31:0] trans_value,
 input cfg_wr,
 input [6:0] cfg_addr, // 8 streams x 16 words (0x100..0x17F -> [6:4]=stream, [3:0]=word)
 input [31:0] cfg_data,
 output [10:0] hist_addr,
 input         hist_valid,
 input  [31:0] hist_data,
 input ctrl,
 input [10:0] ctrl_len,
 input ctrl_patch_en,
 input [10:0] ctrl_patch_off,
 output [10:0] ctrl_addr,
 input [7:0] ctrl_data,
 output reg ctrl_done,
 output ctrl_sfd_pulse,
 output reg beacon_sent,
 input arb_grant_sg,
 input arb_grant_ctrl,
 output sg_req,
 output ctrl_req,
 output tx_active,
 output bank_busy,
 input  peer_drain_busy,
 output drain_busy,
 output reg [2:0] tx,
 output reg [31:0] lost,
 output reg [31:0] frames
);
 initial begin ctrl_done = 0; beacon_sent = 0; tx = 0; lost = 0; frames = 0; end
 `include "common.vh"

 (* ram_style = "distributed" *) reg [9:0]  desc[0:15];
 (* ram_style = "distributed" *) reg [31:0] dst_hi[0:15], dst_id[0:15];
 reg [5:0]  due_phys[0:7];
 reg [31:0] due_st[0:7];
 reg [31:0] tx_map[0:255]; // 2 banks x 8 streams x 16 words (1 DP16KD)
 reg [9:0]  map_diff_mask[0:7]; // bit w == 1 iff tx_map[0,s,w] != tx_map[1,s,w]
 reg [7:0]  desc_diff = 0, dst_hi_diff = 0, dst_id_diff = 0;
 reg [7:0]  on_port[0:1];
 integer i;
 initial begin
  for (i = 0; i < 16; i = i + 1) begin desc[i] = 0; dst_hi[i] = 0; dst_id[i] = 0; end
  for (i = 0; i < 8; i = i + 1) begin due_phys[i] = 0; due_st[i] = 0; map_diff_mask[i] = 0; end
  for (i = 0; i < 256; i = i + 1) tx_map[i] = 32'hffffffff;
  on_port[0] = 8'd0; on_port[1] = 8'd0;
 end

 reg [7:0] waitq = 0, shortq = 0, midq = 0, q_bank = 0, hold_mig = 0;
 // Two pending blocks for FPP8/16, one for FPP32. Store only the newest
 // deadline: the previous block is exactly one span earlier on both clocks.
 // A third arrival discards the oldest block, keeping bounded latency.
 reg [7:0] backlog = 0, tail_bank = 0;
 reg [2:0] scan = 0, rr = 0, cur_stream = 0;
 reg frame_bank = 0;

 reg [31:0] stamp = 0, session = 0, transition = 0, value = 0;
 reg [31:0] next_tok_b = 0, act_at_b = 32'd1;
 reg        sticky_b = 0;
 reg [5:0]  base = 0;
 reg beacon_pending = 0;
 reg [47:0] dst = 0, src = 0;
 reg [15:0] sid = 0;
 reg [5:0]  size = 0, ch_idx = 0, si = 0;
 reg beacon = 0, raw = 0, tagged_b = 0, empty = 0;
 reg p_en = 0;
 reg [10:0] p_off = 0;
 reg [31:0] patch_st = 0;
 reg [11:0] length = 0, pos = 0;
 reg [1:0]  dibit = 0;
 reg busy = 0;

 wire [3:0]  cfg_rd_idx = cfg_wr ? {active_bank, cfg_addr[6:4]} : {q_bank[rr], rr};
 wire [31:0] d          = {22'd0, desc[cfg_rd_idx]};
 wire [31:0] dst_hi_rd  = dst_hi[cfg_rd_idx];
 wire [31:0] dst_id_rd  = dst_id[cfg_rd_idx];
 wire [31:0] poll       = {22'd0, desc[{active_bank, scan}]};
 wire [5:0]  span = fpp(poll[3:2]);
 wire eligible    = tx_en && valid_desc(poll) && (poll[1] == PORT[0]) && ((now[5:0] & (span - 6'd1)) == 6'd0);

 // 2-stage prefetch pipeline for shared top-level 64x32 float32 history RAM (4-slot TDM, <=5-cycle latency).
 // While current sample shifts out over 16 clk50 cycles (pos[1:0]=0..3), next sample is fetched during pos[1:0]=1..3 (12 cycles >> 5).
 reg [31:0] cur_pcm = 0, next_pcm = 0;
 reg        cur_mute = 0;
 reg [31:0] tx_map_q = 32'hffffffff;
 reg [31:0] map_word = 32'hffffffff;

 wire        in_body  = busy && !raw && !beacon && !pos[11] && (pos >= 12'd48);
 wire        last_s   = (si + 6'd1 == size);
 wire [5:0]  want_ch  = in_body ? (last_s ? (ch_idx + 6'd1) : ch_idx) : 6'd0;
 wire [5:0]  want_si  = in_body ? (last_s ? 6'd0 : (si + 6'd1)) : 6'd0;
 wire [7:0]  phys_ch  = map_word[want_ch[1:0] * 8 +: 8];

 assign hist_addr = {base + want_si, phys_ch[4:0]};

 // Single-port shadow vs active tx_map diff checker (uses idle cycles on tx_map read port)
 reg        chk_pend = 0, chk_rd_d = 0;
 reg [2:0]  chk_s = 0;
 reg [3:0]  chk_w = 0;
 reg [31:0] chk_data = 0;
 wire       tx_needs_map = busy && !raw && !beacon &&
                           ((pos == 12'd44) || (in_body && (pos[1:0] == 2'd0) && (dibit <= 2'd1)));
 wire       do_chk_rd    = chk_pend && !tx_needs_map;
 wire [7:0] tx_map_raddr = do_chk_rd ? {active_bank, chk_s, chk_w}
                                     : {frame_bank, cur_stream, want_ch[5:2]};

 always @(posedge clk) begin
  tx_map_q <= tx_map[tx_map_raddr];
  chk_rd_d <= do_chk_rd;
  if (chk_rd_d) begin
   map_diff_mask[chk_s][chk_w] <= (tx_map_q != chk_data);
  end else begin
   map_word <= tx_map_q;
  end
  if (hist_valid) next_pcm <= hist_data;
 end

 assign ctrl_addr = pos[10:0];
 wire [11:0] ix   = pos - (tagged_b ? 12'd4 : 12'd0);

 reg [7:0] octet;
 always @* begin
  octet = 8'd0;
  if (pos[11]) octet = (pos == 12'hfff) ? 8'hd5 : 8'h55;
  else if (raw) octet = 8'd0;
  else if (pos < 12'd6)  octet = dst[47 - pos[2:0] * 8 -: 8];
  else if (pos < 12'd12) octet = src[47 - (pos - 12'd6) * 8 -: 8];
  else if (tagged_b && pos < 12'd16) case (pos)
   12'd12: octet = 8'h81;
   12'd14: octet = 8'he0;
   default: octet = 8'd0;
  endcase
  else case (ix)
   12'd12: octet = 8'h89;
   12'd13: octet = 8'h08;
   12'd14, 12'd18: octet = 8'd1;
   12'd15: octet = 8'd5;
   12'd16: octet = beacon ? 8'd0 : 8'd3;
   12'd19: octet = beacon ? 8'd4 : 8'd16;
   12'd20, 12'd22: octet = beacon ? 8'd9 : 8'd1;
   12'd24: octet = beacon ? 8'd1 : 8'd0;
   12'd25: octet = beacon ? 8'd9 : 8'd0;
   default: if (beacon) begin
    case (ix)
     12'd36, 12'd37, 12'd38, 12'd39: octet = stamp[ix[1:0] * 8 +: 8];
     12'd52: octet = rate_44k1 ? (rate_dbl ? 8'h88 : 8'h44) : (rate_dbl ? 8'h00 : 8'h80);
     12'd53: octet = rate_44k1 ? (rate_dbl ? 8'h58 : 8'hac) : (rate_dbl ? 8'h77 : 8'hbb);
     12'd54: octet = {7'd0, rate_dbl};
     12'd56: octet = {7'd0, sticky_b};
     12'd64, 12'd65, 12'd66, 12'd67: octet = session[ix[1:0] * 8 +: 8];
     12'd68, 12'd69, 12'd70, 12'd71: octet = next_tok_b[ix[1:0] * 8 +: 8];
     12'd72, 12'd73, 12'd74, 12'd75: octet = act_at_b[ix[1:0] * 8 +: 8];
     12'd76, 12'd77, 12'd78, 12'd79: octet = transition[ix[1:0] * 8 +: 8];
     12'd80, 12'd81, 12'd82, 12'd83: octet = value[ix[1:0] * 8 +: 8];
     default: octet = 8'd0;
    endcase
   end else if (ix >= 12'd48) octet = 8'd0;
   else case (ix)
    12'd28, 12'd29, 12'd30, 12'd31: octet = session[ix[1:0] * 8 +: 8];
    12'd40, 12'd41, 12'd42, 12'd43: octet = stamp[ix[1:0] * 8 +: 8];
    12'd44: octet = {2'd0, size};
    12'd46: octet = sid[7:0];
    12'd47: octet = sid[15:8];
    default: octet = 8'd0;
   endcase
  endcase
 end

 reg [7:0]  outbyte = 0;
 reg [31:0] crc = 32'hffffffff;
 reg valid = 0, first = 0, fcs = 0;
 reg [1:0]  code = 0;
 wire [1:0] pair = outbyte[code * 2 +: 2];
 wire [1:0] data = fcs ? ~crc[1:0] : pair;
 reg [3:0]  walk = 0;
 reg [5:0]  edges = 0;

 reg [1:0]  delay_code = 0, octidx = 0;
 reg        delay_valid = 0, delay_pre = 0, delay_fcs = 0;
 reg [7:0]  header = 0;
 reg        raw_d = 0, payload_d = 0, patch_hit_d = 0;
 reg [1:0]  patch_byte_d = 0;
 reg        sfd_d1 = 0, sfd_d2 = 0;

 wire beacon_rdy = beacon_pending && beacon_en && (beacon_port == PORT[0]);
 wire start      = !st_jam && !busy && !delay_valid && !valid && !tx[2] && (walk == 4'd0) && !tick;

 assign tx_active      = busy || delay_valid || valid || tx[2];
 assign ctrl_req       = start && tx_en && ctrl && !(|(waitq & hold_mig));
 wire [7:0] drain_wait = waitq & (q_bank ^ {8{active_bank}});
 wire       drain_tx   = tx_active && !raw && !beacon && (frame_bank != active_bank);
 assign drain_busy     = (|drain_wait) || drain_tx;
 assign bank_busy      = (busy && !raw && !beacon && (frame_bank != active_bank)) || (|drain_wait);
 assign ctrl_sfd_pulse = sfd_d2;

 // Slot preservation mask at swap_pulse (symmetric bank0 != bank1 tracking; zero multi-port RAM fanout)
 reg [7:0] slot_keep, slot_drain;
 integer s_idx;
 always @* begin
  for (s_idx = 0; s_idx < 8; s_idx = s_idx + 1) begin
   slot_keep[s_idx]  = !desc_diff[s_idx] && !dst_hi_diff[s_idx] && !dst_id_diff[s_idx] &&
                       (map_diff_mask[s_idx[2:0]] == 10'd0);
   slot_drain[s_idx] = slot_keep[s_idx] || !on_port[active_bank][s_idx];
  end
 end

 // Drain pre-swap frames at highest priority (deadlock-free across mixed-FPP bidirectional swaps),
 // and hold newly-changed/migrated active slots until the peer port finishes draining.
 wire [7:0] eligible_queue = (|drain_wait) ? drain_wait : ((|(shortq & ~hold_mig)) ? shortq : ((|(midq & ~hold_mig)) ? midq : waitq));
 wire       rr_ready       = eligible_queue[rr] && !hold_mig[rr];
 assign sg_req             = start && tx_en && !cfg_wr && (beacon_rdy || rr_ready);

 // Service a pair oldest-first; the original entry remains for the next grant.
 wire [5:0] earlier = backlog[rr] ? fpp(d[3:2]) : 6'd0;
 wire pending = waitq[scan] && !(swap_pulse && !slot_drain[scan]);

 always @(posedge clk) begin
  ctrl_done   <= 1'b0;
  beacon_sent <= 1'b0;
  if (do_chk_rd) chk_pend <= 1'b0;

  // Shadow-bank stream table writes (always target ~active_bank) + symmetric diff tracking
  if (cfg_wr) begin
   if (cfg_addr[3:0] < 4'd4) begin
    case (cfg_addr[1:0])
     2'd0: begin
      desc[{~active_bank, cfg_addr[6:4]}] <= cfg_data[9:0];
      desc_diff[cfg_addr[6:4]] <= (cfg_data[9:0] != d[9:0]);
      on_port[~active_bank][cfg_addr[6:4]] <= valid_desc(cfg_data) && (cfg_data[1] == PORT[0]);
     end
     2'd1: begin
      dst_hi[{~active_bank, cfg_addr[6:4]}] <= cfg_data;
      dst_hi_diff[cfg_addr[6:4]] <= (cfg_data != dst_hi_rd);
     end
     2'd2: begin
      dst_id[{~active_bank, cfg_addr[6:4]}] <= cfg_data;
      dst_id_diff[cfg_addr[6:4]] <= (cfg_data != dst_id_rd);
     end
     default: ;
    endcase
   end else if (cfg_addr[3:0] < 4'd14) begin
    tx_map[{~active_bank, cfg_addr[6:4], cfg_addr[3:0] - 4'd4}] <= cfg_data;
    chk_pend <= 1'b1;
    chk_s    <= cfg_addr[6:4];
    chk_w    <= cfg_addr[3:0] - 4'd4;
    chk_data <= cfg_data;
   end
  end

  if (!tx_en || st_jam) begin
   waitq    <= 8'd0;
   backlog  <= 8'd0;
   shortq   <= 8'd0;
   midq     <= 8'd0;
   hold_mig <= 8'd0;
  end else if (swap_pulse) begin
   waitq    <= waitq  & slot_drain;
   backlog  <= backlog & slot_drain;
   shortq   <= shortq & slot_drain;
   midq     <= midq   & slot_drain;
   // Even an unchanged descriptor can have pre-cutover data queued.
   // Do not retag that data with the new token.
   hold_mig <= ~slot_keep & on_port[active_bank];
  end else if (!peer_drain_busy) begin
   hold_mig <= 8'd0;
  end

  if (st_jam) begin
   beacon_pending <= 1'b0;
  end else if (beat && beacon_en && tx_en && (beacon_port == PORT[0])) begin
   beacon_pending <= 1'b1;
  end else if (!beacon_en || !tx_en || (beacon_port != PORT[0])) begin
   beacon_pending <= 1'b0;
  end

  if (st_jam) begin
   edges <= 6'd0;
   walk  <= 4'd0;
  end else if (tick) begin
   scan <= 0;
   walk <= 4'd8;
   if (edges < 6'd32) edges <= edges + 6'd1;
  end else if (walk != 4'd0) begin
   walk <= walk - 4'd1;
   scan <= scan + 3'd1;
   if (eligible && (edges >= span)) begin
    if (pending && (backlog[scan] || span == 6'd32)) lost <= lost + 32'd1;
    backlog[scan]  <= pending && (span != 6'd32);
    due_phys[scan] <= phys_now - span;
    due_st[scan]   <= now;
    waitq[scan]    <= 1'b1;
    // The former tail becomes the head if a packet was already due.
    q_bank[scan]    <= pending && (span != 6'd32) ? tail_bank[scan] : active_bank;
    tail_bank[scan] <= active_bank;
    shortq[scan]   <= (span == 6'd8);
    midq[scan]     <= (span == 6'd16);
   end
  end

  // Advance round-robin pointer while idle so eligible slot surfaces immediately
  if (!busy && !rr_ready) rr <= rr + 3'd1;

  if (start && tx_en && (arb_grant_sg || arb_grant_ctrl)) begin
   busy     <= 1'b1;
   pos      <= 12'hff8;
   dibit    <= 0;
   src      <= mac;
   session  <= active_token;
   si       <= 0;
   ch_idx   <= 0;
   raw      <= 1'b0;
   beacon   <= 1'b0;
   tagged_b <= 1'b0;
   p_en     <= 1'b0;
   if (arb_grant_sg) begin
    if (beacon_rdy) begin
     beacon_pending <= 1'b0;
     beacon_sent    <= 1'b1;
     beacon         <= 1'b1;
     tagged_b       <= beacon_vlan;
     dst            <= 48'hffffffffffff;
     length         <= beacon_vlan ? 12'd88 : 12'd84;
     stamp          <= now;
     sticky_b       <= beacon_sticky;
     next_tok_b     <= act_armed ? shadow_token : 32'd0;
     act_at_b       <= act_armed ? act_st       : 32'd1;
     if (trans_state == 32'd5 && !act_armed) begin
      transition <= 32'd0;
      value      <= 32'd1;
     end else begin
      transition <= trans_state;
      value      <= trans_value;
     end
    end else begin
     backlog[rr] <= 1'b0;
     q_bank[rr]  <= tail_bank[rr];
     if (!backlog[rr]) begin
      waitq[rr]  <= 1'b0;
      shortq[rr] <= 1'b0;
      midq[rr]   <= 1'b0;
     end
     frame_bank <= q_bank[rr];
     session    <= (q_bank[rr] == active_bank) ? active_token : prev_token;
     cur_stream <= rr;
     rr         <= rr + 3'd1;
     base       <= due_phys[rr] - earlier;
     stamp      <= due_st[rr] - {26'd0, earlier};
     dst        <= {dst_hi_rd, dst_id_rd[31:16]};
     sid        <= dst_id_rd[15:0];
     size       <= fpp(d[3:2]);
     empty      <= (d[9:4] == 6'd0);
     length     <= frame_len(d[3:2], d[9:4]);
    end
   end else begin
    raw    <= 1'b1;
    length <= {1'b0, ctrl_len};
    p_en   <= ctrl_patch_en;
    p_off  <= ctrl_patch_off;
   end
  end

  if (busy) begin
   dibit <= dibit + 2'd1;
   // Latch exact sample_time at SFD end (right before byte 0 enters the wire)
   if (pos == 12'hfff && dibit == 2'd3) begin
    patch_st <= now;
    if (beacon) stamp <= now;
   end
   if (dibit == 2'd3) begin
    // Commit prefetched sample right before byte 0 of sample enters delay stage
    if (!raw && !beacon && !pos[11] && ((pos == 12'd47) || ((pos >= 12'd48) && (pos[1:0] == 2'd3)))) begin
     cur_pcm  <= next_pcm;
     cur_mute <= empty || (phys_ch >= 8'd32);
    end
    pos <= pos + 12'd1;
    if (!pos[11] && (pos >= 12'd48) && (pos[1:0] == 2'd3)) begin
     if (si + 6'd1 == size) begin
      si     <= 0;
      ch_idx <= ch_idx + 6'd1;
     end else begin
      si <= si + 6'd1;
     end
    end
    if (pos == length + 12'd3) begin
     busy      <= 1'b0;
     frames    <= frames + 32'd1;
     ctrl_done <= raw;
    end
   end
  end
 end

 wire in_patch = raw && p_en && !pos[11] && (pos[10:0] >= p_off) && (pos[10:0] < (p_off + 11'd4));
 wire [10:0] patch_rel = pos[10:0] - p_off;

 always @(posedge clk) begin
  delay_valid  <= busy;
  delay_code   <= dibit;
  delay_pre    <= pos[11];
  delay_fcs    <= !pos[11] && (pos >= length);
  header       <= octet;
  raw_d        <= raw && !pos[11];
  patch_hit_d  <= in_patch;
  patch_byte_d <= patch_rel[1:0];
  payload_d    <= !raw && !beacon && !pos[11] && (pos >= 12'd48);
  octidx       <= pos[1:0];
  sfd_d1       <= busy && raw && (pos == 12'hfff) && (dibit == 2'd3);
  sfd_d2       <= sfd_d1;

  if (delay_code == 2'd0) begin
   if (raw_d) begin
    outbyte <= patch_hit_d ? patch_st[patch_byte_d * 8 +: 8] : ctrl_data;
   end else if (payload_d) begin
    outbyte <= cur_mute ? 8'd0 : cur_pcm[octidx * 8 +: 8];
   end else begin
    outbyte <= header;
   end
  end

  valid <= delay_valid;
  code  <= delay_code;
  first <= delay_pre;
  fcs   <= delay_fcs;
  tx    <= valid ? {1'b1, data} : 3'd0;

  if (!valid || first) crc <= 32'hffffffff;
  else if (fcs)        crc <= crc >> 2;
  else                 crc <= crc2(crc, pair);
 end
endmodule
