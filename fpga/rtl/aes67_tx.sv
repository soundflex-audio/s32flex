// Staggered 4 x 8ch 1 ms L24 AES67 TX engine (reads shared top-level 64x32 float32 history via 4-slot TDM + to_pcm):
// - Indexed by phys_sample[5:0] (immune to SG ST_LOAD jams),
// - Staggered triggers at p_phase == s*12 (0, 12, 24, 36) with shared ptp_off epoch,
// - Atomic shadow commit via REG_AES67_TX_SH on swap_pulse (when ACT_CTRL[2]==1) or p_phase==0 direct write,
// - Per-stream Port A/B selection re-checked at launch, exact RFC 791 IPv4 checksum & CRC-32 FCS.
module aes67_tx(
 input        clk,
 input        aes67_tx_en,
 input        tick,
 input [31:0] phys_now,
 input [47:0] mac,
 input        port_a_ok,
 input        port_b_ok,
 input        swap_pulse,
 input        apply_sh,
 input [3:0]  sh_en,
 input [3:0]  sh_port,
 input        cfg_wr,
 input [3:0]  cfg_en_in,
 input [3:0]  cfg_port_in,
 input [7:0]  rtp_pt,
 input [15:0] udp_dport,
 input [31:0] src_ip,
 input [31:0] mcast_base_ip,
 input [31:0] ptp_off,
 output [10:0] hist_addr,
 input         hist_valid,
 input  [23:0] hist_pcm,
 input        grant_a,
 input        grant_b,
 output       req_a,
 output       req_b,
 output       tx_active_a,
 output       tx_active_b,
 output [2:0] tx_a,
 output [2:0] tx_b,
 output [3:0] act_en_out,
 output [3:0] act_port_out,
 output reg [31:0] tx_pkts,
 input [31:0] cyc_now
);
 initial begin tx_pkts = 0; end
 `include "common.vh"

 reg [23:0] ram_q = 0;
 reg [5:0]  p_phase = 0;
 reg [31:0] ptp_off_latched = 0;
 reg [3:0]  act_en = 0, act_port = 0;
 reg [3:0]  cfg_en = 0, cfg_port = 0;
 reg        cfg_dirty = 0;

 reg        s_pend = 0, s_pend_port = 0;
 reg [1:0]  s_pend_id = 0;
 reg [5:0]  s_pend_row = 0;
 reg [31:0] s_pend_ts = 0;
 reg [15:0] rtp_seq[0:3];
 integer i;
 initial begin
  for (i = 0; i < 4; i = i + 1) rtp_seq[i] = 0;
 end

 assign act_en_out   = act_en;
 assign act_port_out = act_port;

 // Effective enable/port and epoch offset on tick (handles p_phase==0 bypass & swap_pulse)
 wire [3:0] eff_en = (swap_pulse && apply_sh) ? sh_en
                   : ((p_phase == 6'd0 && cfg_dirty) ? cfg_en : act_en);
 wire [3:0] eff_port = (swap_pulse && apply_sh) ? sh_port
                     : ((p_phase == 6'd0 && cfg_dirty) ? cfg_port : act_port);
 wire [31:0] epoch_off = (p_phase == 6'd0) ? ptp_off : ptp_off_latched;
 wire [5:0]  trig_row  = phys_now[5:0] - 6'd48;
 wire [31:0] trig_ts   = (cyc_now - 32'd48) + epoch_off;

 // TX serializer FSM (shared across ports since streams stagger by 250 us > 97 us frame time)
 localparam [1:0] ST_IDLE = 2'd0, ST_PRE = 2'd1, ST_BODY = 2'd2, ST_FCS = 2'd3;
 reg [1:0]  st = ST_IDLE;
 reg        cur_port = 0;
 reg [1:0]  cur_s = 0;
 reg [5:0]  cur_base = 0;
 reg [31:0] cur_rtp_ts = 0;
 reg [15:0] cur_seq = 0;
 reg [31:0] cur_dst_ip = 0;
 reg [31:0] cur_src_ip = 0;
 reg [7:0]  cur_pt = 0;
 reg [15:0] cur_udp_dport = 0;
 reg [19:0] csum_acc = 0;
 reg [16:0] csum_fold = 0;
 reg [15:0] ip_csum = 0;

 reg [10:0] bidx = 0;
 reg [1:0]  dibit = 0;
 reg [5:0]  rd_row = 0;
 reg [2:0]  rd_ch = 0;
 reg [1:0]  rd_b = 0;
 reg [23:0] cur_pcm = 0;
 reg [31:0] crc = 32'hffffffff;
 reg [2:0]  rmii_tx = 0;

 assign hist_addr = {cur_base + rd_row, cur_s, rd_ch};

 wire pend_a = s_pend && !s_pend_port && port_a_ok;
 wire pend_b = s_pend &&  s_pend_port && port_b_ok;

 assign req_a       = (st == ST_IDLE) && pend_a;
 assign req_b       = (st == ST_IDLE) && pend_b;
 assign tx_active_a = ((st != ST_IDLE) && !cur_port) || (rmii_tx[2] && !cur_port);
 assign tx_active_b = ((st != ST_IDLE) &&  cur_port) || (rmii_tx[2] &&  cur_port);
 assign tx_a        = cur_port ? 3'd0 : rmii_tx;
 assign tx_b        = cur_port ? rmii_tx : 3'd0;

 reg [7:0] cur_byte;
 always @* begin
  case (bidx)
   11'd0:  cur_byte = 8'h01;
   11'd1:  cur_byte = 8'h00;
   11'd2:  cur_byte = 8'h5e;
   11'd3:  cur_byte = {1'b0, cur_dst_ip[22:16]};
   11'd4:  cur_byte = cur_dst_ip[15:8];
   11'd5:  cur_byte = cur_dst_ip[7:0];
   11'd6:  cur_byte = mac[47:40];
   11'd7:  cur_byte = mac[39:32];
   11'd8:  cur_byte = mac[31:24];
   11'd9:  cur_byte = mac[23:16];
   11'd10: cur_byte = mac[15:8];
   11'd11: cur_byte = mac[7:0];
   11'd12: cur_byte = 8'h08;
   11'd13: cur_byte = 8'h00;
   11'd14: cur_byte = 8'h45;
   11'd15: cur_byte = 8'hb8; // DSCP EF (46)
   11'd16: cur_byte = 8'h04; // IPv4 total len = 1192 (0x04A8)
   11'd17: cur_byte = 8'ha8;
   11'd18: cur_byte = cur_seq[15:8];
   11'd19: cur_byte = cur_seq[7:0];
   11'd20: cur_byte = 8'h40;
   11'd21: cur_byte = 8'h00;
   11'd22: cur_byte = 8'h20;
   11'd23: cur_byte = 8'h11; // UDP
   11'd24: cur_byte = ip_csum[15:8];
   11'd25: cur_byte = ip_csum[7:0];
   11'd26: cur_byte = cur_src_ip[31:24];
   11'd27: cur_byte = cur_src_ip[23:16];
   11'd28: cur_byte = cur_src_ip[15:8];
   11'd29: cur_byte = cur_src_ip[7:0];
   11'd30: cur_byte = cur_dst_ip[31:24];
   11'd31: cur_byte = cur_dst_ip[23:16];
   11'd32: cur_byte = cur_dst_ip[15:8];
   11'd33: cur_byte = cur_dst_ip[7:0];
   11'd34: cur_byte = cur_udp_dport[15:8];
   11'd35: cur_byte = cur_udp_dport[7:0];
   11'd36: cur_byte = cur_udp_dport[15:8];
   11'd37: cur_byte = cur_udp_dport[7:0];
   11'd38: cur_byte = 8'h04; // UDP len = 1172 (0x0494)
   11'd39: cur_byte = 8'h94;
   11'd40: cur_byte = 8'h00;
   11'd41: cur_byte = 8'h00;
   11'd42: cur_byte = 8'h80; // RTP v2
   11'd43: cur_byte = {1'b0, cur_pt[6:0]};
   11'd44: cur_byte = cur_seq[15:8];
   11'd45: cur_byte = cur_seq[7:0];
   11'd46: cur_byte = cur_rtp_ts[31:24];
   11'd47: cur_byte = cur_rtp_ts[23:16];
   11'd48: cur_byte = cur_rtp_ts[15:8];
   11'd49: cur_byte = cur_rtp_ts[7:0];
   11'd50: cur_byte = mac[31:24];
   11'd51: cur_byte = mac[23:16];
   11'd52: cur_byte = mac[15:8];
   11'd53: cur_byte = mac[7:0] ^ {6'd0, cur_s};
   default: cur_byte = (rd_b == 2'd0) ? cur_pcm[23:16] : ((rd_b == 2'd1) ? cur_pcm[15:8] : cur_pcm[7:0]);
  endcase
 end

 always @(posedge clk) begin
  if (hist_valid) ram_q <= hist_pcm;
  rmii_tx <= 3'd0;

  // Direct REG_AES67_TX_CFG[7:0] writes stage for next p_phase==0
  if (cfg_wr) begin
   cfg_en    <= cfg_en_in;
   cfg_port  <= cfg_port_in;
   cfg_dirty <= 1'b1;
  end

  // Atomic swap_pulse commit when ACT_CTRL[2] == 1
  if (swap_pulse && apply_sh) begin
   act_en    <= sh_en;
   act_port  <= sh_port;
   cfg_en    <= sh_en;
   cfg_port  <= sh_port;
   cfg_dirty <= 1'b0;
  end

  // Drop pending stream targeting disabled or AES50-owned port
  if (!aes67_tx_en || (s_pend && (s_pend_port ? !port_b_ok : !port_a_ok))) begin
   s_pend <= 1'b0;
  end

  if (tick) begin
   if (p_phase == 6'd0) begin
    ptp_off_latched <= ptp_off;
    if (!(swap_pulse && apply_sh) && cfg_dirty) begin
     act_en    <= cfg_en;
     act_port  <= cfg_port;
     cfg_dirty <= 1'b0;
    end
   end

   // Staggered stream trigger at p_phase == s * 12 (0, 12, 24, 36)
   if (aes67_tx_en) begin
    if (p_phase == 6'd0 && eff_en[0]) begin
     s_pend <= 1'b1; s_pend_id <= 2'd0; s_pend_port <= eff_port[0]; s_pend_row <= trig_row; s_pend_ts <= trig_ts;
    end else if (p_phase == 6'd12 && eff_en[1]) begin
     s_pend <= 1'b1; s_pend_id <= 2'd1; s_pend_port <= eff_port[1]; s_pend_row <= trig_row; s_pend_ts <= trig_ts;
    end else if (p_phase == 6'd24 && eff_en[2]) begin
     s_pend <= 1'b1; s_pend_id <= 2'd2; s_pend_port <= eff_port[2]; s_pend_row <= trig_row; s_pend_ts <= trig_ts;
    end else if (p_phase == 6'd36 && eff_en[3]) begin
     s_pend <= 1'b1; s_pend_id <= 2'd3; s_pend_port <= eff_port[3]; s_pend_row <= trig_row; s_pend_ts <= trig_ts;
    end
   end

   p_phase <= (p_phase == 6'd47) ? 6'd0 : (p_phase + 6'd1);
  end

  case (st)
   ST_IDLE: begin
    if ((grant_a && pend_a) || (grant_b && pend_b)) begin
     cur_port   <= s_pend_port;
     cur_s      <= s_pend_id;
     s_pend     <= 1'b0;
     cur_base   <= s_pend_row;
     cur_rtp_ts <= s_pend_ts;
     cur_seq    <= rtp_seq[s_pend_id];
     cur_dst_ip    <= mcast_base_ip + {30'd0, s_pend_id};
     cur_src_ip    <= src_ip;
     cur_pt        <= rtp_pt;
     cur_udp_dport <= udp_dport;
     st            <= ST_PRE;
     bidx       <= 11'd0;
     dibit      <= 2'd0;
     rd_row     <= 6'd0;
     rd_ch      <= 3'd0;
     rd_b       <= 2'd0;
     crc        <= 32'hffffffff;
    end
   end
   ST_PRE: begin
    // Compute exact RFC 791 IPv4 header checksum across preamble bytes
    if (dibit == 2'd0) begin
     case (bidx[2:0])
      3'd0: csum_acc  <= 20'h0aa71 + {4'd0, cur_seq};
      3'd1: csum_acc  <= csum_acc + {4'd0, cur_src_ip[31:16]};
      3'd2: csum_acc  <= csum_acc + {4'd0, cur_src_ip[15:0]};
      3'd3: csum_acc  <= csum_acc + {4'd0, cur_dst_ip[31:16]};
      3'd4: csum_acc  <= csum_acc + {4'd0, cur_dst_ip[15:0]};
      3'd5: csum_fold <= {1'b0, csum_acc[15:0]} + {13'd0, csum_acc[19:16]};
      3'd6: ip_csum   <= ~(csum_fold[15:0] + {15'd0, csum_fold[16]});
      default: ;
     endcase
    end
    rmii_tx <= {1'b1, (bidx == 11'd7 && dibit == 2'd3) ? 2'b11 : 2'b01};
    if (dibit == 2'd3) begin
     dibit <= 2'd0;
     if (bidx == 11'd7) begin st <= ST_BODY; bidx <= 11'd0; end
     else bidx <= bidx + 11'd1;
    end else dibit <= dibit + 2'd1;
   end
   ST_BODY: begin
    rmii_tx <= {1'b1, cur_byte[dibit * 2 +: 2]};
    crc     <= crc2(crc, cur_byte[dibit * 2 +: 2]);
    if (dibit == 2'd3) begin
     dibit <= 2'd0;
     if (bidx == 11'd53) begin
      cur_pcm <= ram_q;
      rd_ch   <= 3'd1;
      rd_b    <= 2'd0;
     end else if (bidx >= 11'd54) begin
      if (rd_b == 2'd2) begin
       rd_b    <= 2'd0;
       cur_pcm <= ram_q;
       if (rd_ch == 3'd7) begin rd_ch <= 3'd0; rd_row <= rd_row + 6'd1; end
       else rd_ch <= rd_ch + 3'd1;
      end else begin
       rd_b <= rd_b + 2'd1;
      end
     end
     if (bidx == 11'd1205) begin
      st             <= ST_FCS;
      bidx           <= 11'd0;
      rtp_seq[cur_s] <= cur_seq + 16'd1;
      tx_pkts        <= tx_pkts + 32'd1;
     end else begin
      bidx <= bidx + 11'd1;
     end
    end else dibit <= dibit + 2'd1;
   end
   ST_FCS: begin
    rmii_tx <= {1'b1, ~crc[1:0]};
    crc     <= crc >> 2;
    if (dibit == 2'd3) begin
     dibit <= 2'd0;
     if (bidx == 11'd3) begin st <= ST_IDLE; bidx <= 11'd0; end
     else bidx <= bidx + 11'd1;
    end else dibit <= dibit + 2'd1;
   end
  endcase
 end
endmodule
