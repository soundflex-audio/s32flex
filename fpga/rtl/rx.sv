// RMII ingress with per-port RX enable gate, cutover flush, CRS_DV dribble tolerance,
// post-FCS commit, real wire FCS capture, 0x88DD AES50 candidate classification, SFD Gray64 mark,
// and decoupled byte-stream + L2/storm flag tap for switch_bridge.
module ingress(
 input clk,
 input en,
 input flush,
 input [47:0] mac,
 input [3:0] rx,
 input [63:0] gray64,
 input [10:0] index,
 input pop,
 output [7:0] data,
 output available,
 output [10:0] len,
 output [63:0] mark,
 output reg [31:0] bad,
 output reg [31:0] drops,
 // Post-FCS ingress metadata pulse (fires directly on every valid frame, independent of FIFO)
 output reg        ok_pulse,
 output            ok_mcast,
 output            ok_bpdu,
 output            ok_is_a50,
 output [47:0]     ok_src,
 output [31:0]     ok_fcs,
 output reg [10:0] ok_len,
 // Decoupled byte-stream & L2/storm tap for switch_bridge (unaffected by ingress.ram full)
 output reg        sw_sof,
 output reg        sw_we,
 output reg [7:0]  sw_byte,
 output reg        sw_eof_ok,
 output reg        sw_eof_bad,
 output            sw_l2_block,
 output            sw_storm_subj
);
 initial begin
  bad = 0; drops = 0; ok_pulse = 0; ok_len = 0;
  sw_sof = 0; sw_we = 0; sw_byte = 0; sw_eof_ok = 0; sw_eof_bad = 0;
 end
 `include "common.vh"

 reg [7:0] ram[0:4095];
 reg [7:0] q = 0;
 (* ram_style = "distributed" *) reg [86:0] fifo[0:15];
 reg [3:0] head = 0, tail = 0;
 wire [11:0] rd;
 assign {mark, len, rd} = fifo[head];
 assign data = q;
 assign available = (head != tail);

 reg [11:0] start = 0;
 reg [10:0] count = 0;
 reg [31:0] crc_hold = 0, crc = 0;
 reg [31:0] fcs_sh = 0;
 reg [47:0] src_sh = 0;
 reg        dst_mcast_r = 0, dst_bpdu_r = 0, dst_own_r = 0, src_own_r = 0;
 reg        eth_a50_r = 0, eth_ipv4_r = 0, is_239_udp_r = 0;
 reg [63:0] sof = 0;
 reg [1:0] part = 0;
 reg [7:0] sh = 0;
 reg frame = 0, len_over = 0, buf_over = 0, rx_err_r = 0;
 reg [4:0] pre = 0;

 assign ok_mcast      = dst_mcast_r;
 assign ok_bpdu       = dst_bpdu_r;
 assign ok_is_a50     = eth_a50_r;
 assign ok_src        = src_sh;
 assign ok_fcs        = fcs_sh;
 assign sw_l2_block   = dst_bpdu_r || ((|mac) && (dst_own_r || src_own_r)) || eth_a50_r;
 assign sw_storm_subj = dst_mcast_r && !is_239_udp_r;

 wire [7:0] byte_in = {rx[1:0], sh[7:2]};
 wire [11:0] ptr    = start + {1'b0, count};
 wire full          = available && (ptr == rd);
 wire any_over      = len_over || buf_over;

 always @(posedge clk) begin
  q          <= ram[rd + {1'b0, index}];
  ok_pulse   <= 1'b0;
  sw_sof     <= 1'b0;
  sw_we      <= 1'b0;
  sw_eof_ok  <= 1'b0;
  sw_eof_bad <= 1'b0;
  if (pop && available) head <= head + 4'd1;
  sh <= byte_in;

  if (flush) begin
   head     <= tail;
   frame    <= 1'b0;
   pre      <= 5'd0;
   rx_err_r <= 1'b0;
  end else if (!frame) begin
   if (!en) begin
    pre <= 0;
   end else if (rx[2:0] == 3'b101 && !rx[3]) begin
    if (pre != 5'd31) pre <= pre + 5'd1;
   end else begin
    pre <= 0;
    if (rx[2:0] == 3'b111 && !rx[3] && pre >= 5'd7) begin
     frame    <= 1'b1;
     count    <= 0;
     part     <= 0;
     len_over <= 1'b0;
     buf_over <= 1'b0;
     rx_err_r <= 1'b0;
     crc      <= 32'hffffffff;
     sof      <= gray64;
     sw_sof   <= 1'b1;
    end
   end
  end else if (part[0] && !rx[2]) begin
   frame <= 1'b0;
   if (!en) begin
    sw_eof_bad <= 1'b1;
   end else if (len_over || rx_err_r || part != 2'd1 || count < 11'd64 || crc_hold != 32'hdebb20e3) begin
    sw_eof_bad <= 1'b1;
    if (len_over) drops <= drops + 32'd1;
    else          bad   <= bad + 32'd1;
   end else begin
    // Wire frame is FCS-valid: emit bridge EOF & ingress metadata regardless of ingress.ram buf_over
    sw_eof_ok <= 1'b1;
    ok_pulse  <= 1'b1;
    ok_len    <= count - 11'd4;
    if (buf_over) begin
     drops <= drops + 32'd1;
    end else if (!eth_a50_r) begin
     if (tail + 4'd1 == head) begin
      drops <= drops + 32'd1;
     end else begin
      fifo[tail] <= {sof, count - 11'd4, start};
      tail       <= tail + 4'd1;
      start      <= ptr;
     end
    end
   end
  end else begin
   part <= part + 2'd1;
   crc  <= crc2(crc, rx[1:0]);
   if (rx[3]) rx_err_r <= 1'b1;
   if (part == 2'd3) begin
    crc_hold <= crc2(crc, rx[1:0]);
    if (count >= 11'd1522) begin
     len_over <= 1'b1;
    end else if (!len_over) begin
     sw_we   <= 1'b1;
     sw_byte <= byte_in;
     if (full) buf_over <= 1'b1;
     else if (!buf_over) ram[ptr] <= byte_in;
     fcs_sh <= {fcs_sh[23:0], byte_in};
     if (count[10:5] == 6'd0) case (count[4:0])
      5'd0: begin
       dst_mcast_r <= byte_in[0];
       dst_bpdu_r  <= (byte_in == 8'h01);
       dst_own_r   <= (byte_in == mac[47:40]);
      end
      5'd1: begin
       dst_bpdu_r  <= dst_bpdu_r && (byte_in == 8'h80);
       dst_own_r   <= dst_own_r  && (byte_in[6:0] == mac[38:32]);
      end
      5'd2: begin dst_bpdu_r <= dst_bpdu_r && (byte_in == 8'hc2); dst_own_r <= dst_own_r && (byte_in == mac[31:24]); end
      5'd3: begin dst_bpdu_r <= dst_bpdu_r && (byte_in == 8'h00); dst_own_r <= dst_own_r && (byte_in == mac[23:16]); end
      5'd4: begin dst_bpdu_r <= dst_bpdu_r && (byte_in == 8'h00); dst_own_r <= dst_own_r && (byte_in == mac[15:8]);  end
      5'd5: begin dst_bpdu_r <= dst_bpdu_r && (byte_in[7:4] == 4'h0); dst_own_r <= dst_own_r && (byte_in == mac[7:0]); end
      5'd6:  begin src_sh <= {src_sh[39:0], byte_in}; src_own_r <= (byte_in == mac[47:40]); end
      5'd7:  begin src_sh <= {src_sh[39:0], byte_in}; src_own_r <= src_own_r && (byte_in[6:0] == mac[38:32]); end
      5'd8:  begin src_sh <= {src_sh[39:0], byte_in}; src_own_r <= src_own_r && (byte_in == mac[31:24]); end
      5'd9:  begin src_sh <= {src_sh[39:0], byte_in}; src_own_r <= src_own_r && (byte_in == mac[23:16]); end
      5'd10: begin src_sh <= {src_sh[39:0], byte_in}; src_own_r <= src_own_r && (byte_in == mac[15:8]);  end
      5'd11: begin src_sh <= {src_sh[39:0], byte_in}; src_own_r <= src_own_r && (byte_in == mac[7:0]);   end
      5'd12: begin eth_a50_r <= (byte_in == 8'h88); eth_ipv4_r <= (byte_in == 8'h08); end
      5'd13: begin eth_a50_r <= eth_a50_r && (byte_in == 8'hdd); eth_ipv4_r <= eth_ipv4_r && (byte_in == 8'h00); end
      5'd14: is_239_udp_r <= eth_ipv4_r && (byte_in == 8'h45);
      5'd23: is_239_udp_r <= is_239_udp_r && (byte_in == 8'd17);
      5'd30: is_239_udp_r <= is_239_udp_r && (byte_in == 8'd239);
      default: ;
     endcase
     count <= count + 11'd1;
    end
   end
  end
 end
endmodule

// Dual-port RX classifier:
// - SoundGrid RX (8-bit stream_lat, 256-row window, sg_rx_mask_a/b, frame_bank consistency),
// - AES67 RX (4 slots stored with auto-bind state in 1 single DP16KD, 100 ms silence unbind,
//   duplicate rtp_ts drop, latency/4 clamp 16..63, min(count, 28 - base) channel clamp),
// - Unioned SoundGrid / IPv4-UDP-RTP header registers,
// - 8 KiB control RX byte ring (4 DP16KD) + 8-slot descriptor FIFO,
// - Hardware self-echo lock (MAC_M/MAC_S), 0x88DD isolation, eth_seen_a/b,
// - Wire-FCS + length 8-slot per-port broadcast fingerprint table (8 ms aging, 4 ms mirror window).
module receiver(
 input clk,
 input en_a,
 input en_b,
 input flush_a,
 input flush_b,
 input [3:0] ra,
 input [3:0] rb,
 input [63:0] gray64,
 input [31:0] now,
 input [31:0] active_token,
 input active_bank,
 input swap_pulse, sample_tick, armed, immediate,
 input [31:0] cutover, next_token,
 input [47:0] mac,
 input [1:0] primary_proto,
 input ip_ctrl_rx_en,
 input sg_rx_mask_a,
 input sg_rx_mask_b,
 input ring_clearing,
 input clr_dup_bcast,
 input clr_bcast_tbl,
 input clr_probe_echo,
 input clr_eth_seen_a,
 input clr_eth_seen_b,
 input clr_a50_cand,
 input cfg_wr,
 input [6:0] cfg_addr, // 8 streams x 16 words (0x180..0x1FF)
 input [31:0] cfg_data,
 input [31:0] a67_rx_pt,
 input a67_rx_wr,
 input [3:0] a67_rx_addr, // 0..7: S0..S3 word0/word1; 8..11: OFF0..3
 input [31:0] a67_rx_data,
 input [3:0] a67_rx_rd_addr,
 output reg [31:0] a67_rx_rd_data,
 output reg we,
 output reg [10:0] when_play,
 output reg [4:0] channel,
 output [31:0] play_float,
 output reg fill_valid,
 output reg [15:0] fill_err,
 output [31:0] bad_a,
 output [31:0] bad_b,
 output [31:0] drop_a,
 output [31:0] drop_b,
 output reg [31:0] rejected,
 output [31:0] sg_window,
 output reg [31:0] token_rej,
 output sg_playing,
 output reg [31:0] accepted,
 output reg [31:0] aes67_rx_pkts,
 output reg [31:0] aes67_rx_drop,
 input ctrl_pop,
 input [10:0] ctrl_addr,
 output reg [7:0] ctrl_byte,
 output [15:0] ctrl_status,
 output [31:0] ctrl_ts_lo,
 output [31:0] ctrl_ts_hi,
 output reg [31:0] ctrl_drops,
 output reg dup_bcast_alert,
 output reg probe_echo_lock,
 output reg eth_seen_a,
 output reg eth_seen_b,
 output reg a50_cand_a,
 output reg a50_cand_b,
 output reg [7:0] bcast_uniq_a,
 output reg [7:0] bcast_uniq_b,
 output rx_bank_busy,
 // Ingress exports for switch_bridge (flap detector + byte-stream tap)
 output ing_ok_a,
 output ing_ok_b,
 output [47:0] ing_src_a,
 output [47:0] ing_src_b,
 output ing_is_a50_a,
 output ing_is_a50_b,
 output sw_sof_a,
 output sw_we_a,
 output [7:0] sw_byte_a,
 output sw_eof_ok_a,
 output sw_eof_bad_a,
 output sw_l2_blk_a,
 output sw_storm_a,
 output sw_sof_b,
 output sw_we_b,
 output [7:0] sw_byte_b,
 output sw_eof_ok_b,
 output sw_eof_bad_b,
 output sw_l2_blk_b,
 output sw_storm_b
);
 initial begin
  we = 0; when_play = 0; channel = 0;
  fill_valid = 0; fill_err = 0;
  rejected = 0; token_rej = 0; accepted = 0; ctrl_drops = 0;
  aes67_rx_pkts = 0; aes67_rx_drop = 0;
  dup_bcast_alert = 0; probe_echo_lock = 0;
  eth_seen_a = 0; eth_seen_b = 0; a50_cand_a = 0; a50_cand_b = 0;
  bcast_uniq_a = 0; bcast_uniq_b = 0;
  a67_rx_rd_data = 0;
 end
 `include "common.vh"

 // Double-buffered SoundGrid stream descriptors (bank 0 / bank 1, 8 streams each)
 (* ram_style = "distributed" *) reg [17:0] desc[0:15];
 (* ram_style = "distributed" *) reg [31:0] src_hi[0:15], src_id[0:15];
 reg [31:0] rx_map[0:255]; // 1 DP16KD

 // Unified AES67 RX config + auto-bind table in 1 DP16KD (0 DPR16X4):
 // 0..7: ip/cfg (slot*2+0/1), 8..11: off[0..3], 16..19: bind_ip, 20..23: bind_ssrc, 24..27: last_ts
 (* ram_style = "block" *) reg [31:0] a67_ram[0:31];
 reg [31:0] a67_q = 0;
 reg [3:0]  a67_bound = 0;
 reg [6:0]  a67_sil_ms[0:3];
 integer i;
 initial begin
  for (i = 0; i < 16; i = i + 1) begin desc[i] = 0; src_hi[i] = 0; src_id[i] = 0; end
  for (i = 0; i < 256; i = i + 1) rx_map[i] = 32'hffffffff;
  for (i = 0; i < 32; i = i + 1) a67_ram[i] = 0;
  for (i = 0; i < 4; i = i + 1) a67_sil_ms[i] = 0;
 end

 // 8 KiB control RX byte ring (4 DP16KD) + 8-slot descriptor FIFO
 reg [7:0] control[0:8191];
 (* ram_style = "distributed" *) reg [11:0] size[0:7];
 (* ram_style = "distributed" *) reg [12:0] cbase[0:7];
 (* ram_style = "distributed" *) reg [31:0] ts_lo[0:7], ts_hi[0:7];
 reg [3:0]  wr_ptr = 0, rd_ptr = 0;
 reg [12:0] c_wr_base = 0;
 wire [3:0] fill      = wr_ptr - rd_ptr;
 wire [12:0] c_rd_base = cbase[rd_ptr[2:0]];
 wire [13:0] c_used    = (fill == 4'd0) ? 14'd0
                       : ((c_wr_base == c_rd_base) ? 14'd8192 : {1'b0, (c_wr_base - c_rd_base)});
 wire [13:0] c_free    = 14'd8192 - c_used;

 assign ctrl_status = {fill, (fill == 4'd0) ? 12'd0 : size[rd_ptr[2:0]]};
 assign ctrl_ts_lo  = (fill == 4'd0) ? 32'd0 : ts_lo[rd_ptr[2:0]];
 assign ctrl_ts_hi  = (fill == 4'd0) ? 32'd0 : ts_hi[rd_ptr[2:0]];

 reg port = 0;
 reg [10:0] addr = 0;
 wire [7:0] da, db;
 wire ava, avb;
 wire [10:0] la, lb;
 wire [63:0] ta, tb;

 wire        ok_a, ok_b, ok_mc_a, ok_mc_b, ok_bp_a, ok_bp_b, ok_a50_a, ok_a50_b;
 wire [47:0] ok_src_a, ok_src_b;
 wire [31:0] ok_fcs_a, ok_fcs_b;
 wire [10:0] ok_len_a, ok_len_b;

 localparam [3:0]
  IDLE = 0, PRIME = 1, HEADER = 2, CLASSIFY = 3, MATCH = 4,
  SEEK = 5, COPY = 6, AUDIO = 7, FIN = 8, REJECT = 9,
  A67_MATCH = 10, A67_BIND = 11, A67_AUDIO = 12;
 reg [3:0] state = IDLE;

 ingress a(
  clk, en_a, flush_a, mac, ra, gray64, addr, (state == FIN) && !port, da, ava, la, ta, bad_a, drop_a,
  ok_a, ok_mc_a, ok_bp_a, ok_a50_a, ok_src_a, ok_fcs_a, ok_len_a,
  sw_sof_a, sw_we_a, sw_byte_a, sw_eof_ok_a, sw_eof_bad_a, sw_l2_blk_a, sw_storm_a
 );
 ingress b(
  clk, en_b, flush_b, mac, rb, gray64, addr, (state == FIN) &&  port, db, avb, lb, tb, bad_b, drop_b,
  ok_b, ok_mc_b, ok_bp_b, ok_a50_b, ok_src_b, ok_fcs_b, ok_len_b,
  sw_sof_b, sw_we_b, sw_byte_b, sw_eof_ok_b, sw_eof_bad_b, sw_l2_blk_b, sw_storm_b
 );

 assign ing_ok_a     = ok_a;
 assign ing_ok_b     = ok_b;
 assign ing_src_a    = ok_src_a;
 assign ing_src_b    = ok_src_b;
 assign ing_is_a50_a = ok_a50_a;
 assign ing_is_a50_b = ok_a50_b;

 // 1 ms timer shared by broadcast fingerprint table and AES67 RX silence unbind
 reg [15:0] ms_div = 0;
 wire ms_tick = (ms_div == 16'd49999);

 // Wire-FCS + length 8-slot per-port broadcast fingerprint table (8 ms aging, 4 ms mirror window)
 (* ram_style = "distributed" *) reg [42:0] fp_sig_a[0:7], fp_sig_b[0:7];
 reg [3:0]  fp_age_a[0:7], fp_age_b[0:7];
 reg [2:0]  fp_rr_a = 0, fp_rr_b = 0;
 reg        fp_pend_a = 0, fp_pend_b = 0, fp_seen_self = 0;
 reg [42:0] fp_q_a = 0, fp_q_b = 0;
 reg [1:0]  fp_st = 0;
 reg [2:0]  fp_idx = 0;
 integer j;
 initial begin
  for (j = 0; j < 8; j = j + 1) begin
   fp_sig_a[j] = 0; fp_sig_b[j] = 0; fp_age_a[j] = 0; fp_age_b[j] = 0;
  end
 end

 wire self_src_a = (|mac) && (((ok_src_a ^ mac) & 48'hff7f_ffff_ffff) == 48'd0);
 wire self_src_b = (|mac) && (((ok_src_b ^ mac) & 48'hff7f_ffff_ffff) == 48'd0);
 wire bcast_ev_a = ok_a && !ok_a50_a && !self_src_a && ok_mc_a && !ok_bp_a;
 wire bcast_ev_b = ok_b && !ok_a50_b && !self_src_b && ok_mc_b && !ok_bp_b;
 wire [42:0] sig_a = {ok_fcs_a, ok_len_a};
 wire [42:0] sig_b = {ok_fcs_b, ok_len_b};
 wire [42:0] fp_rd_a = fp_sig_a[fp_idx];
 wire [42:0] fp_rd_b = fp_sig_b[fp_idx];

 wire [7:0]  octet     = port ? db : da;
 wire [10:0] length    = port ? lb : la;
 wire [63:0] timestamp = port ? tb : ta;

 reg [10:0] idx = 0;
 reg [47:0] dst = 0, src = 0;
 reg [15:0] ether = 0;
 reg [63:0] bin64 = 0;
 wire [63:0] bin64_dec;
 gray64_dec rx_gdec(clk, bin64, bin64_dec);
 reg tag = 0;
 // Mirror only the RX enable bits, so selecting a bank does not require
 // eight simultaneous reads of the descriptor RAM. Empty/clock-only routes
 // terminate playback intentionally.
 reg [15:0] routed = 0;
 assign sg_playing = active_bank ? (|routed[15:8]) : (|routed[7:0]);
 reg [15:0] late_packets = 0, early_packets = 0;
 assign sg_window = {early_packets, late_packets};
 reg frame_bank = 0;

 // Unioned SoundGrid / IPv4-UDP-RTP header registers (mutually exclusive by EtherType)
 reg [31:0] h0 = 0, h1 = 0, h2 = 0, h3 = 0;
 reg [15:0] hw0 = 0, hw1 = 0, hw2 = 0;
 reg [7:0]  hb0 = 0, hb1 = 0;
 reg        ip_v4_hdr_ok = 0, ip_v4_opt_ok = 0, rtp_v2_ok = 0;

 // SoundGrid aliases
 wire [15:0] version = hw0;
 wire [15:0] service = hw1;
 wire [15:0] sp      = h2[31:16];
 wire [15:0] dp      = h2[15:0];
 wire [7:0]  op      = hb0;
 wire [31:0] session = h0;
 wire [31:0] st      = h1;
 wire [15:0] span    = h3[31:16];
 wire [15:0] sid     = h3[15:0];

 // IPv4/UDP/TCP/RTP aliases
 wire [15:0] ip_len   = hw0;
 wire [15:0] udp_len  = hw1;
 wire [15:0] l4_dport = hw2;
 wire [7:0]  ip_proto = hb0;
 wire [7:0]  rtp_mpt  = hb1;
 wire [31:0] ip_src   = h0;
 wire [31:0] ip_dst   = h1;
 wire [31:0] rtp_ts   = h2;
 wire [31:0] rtp_ssrc = h3;

 wire [10:0] ix   = idx - (tag ? 11'd4 : 11'd0);
 wire [11:0] plen = {1'b0, length} - (tag ? 12'd4 : 12'd0);

 reg [2:0]  scan = 0;
 reg [3:0]  a67_sub = 0;
 reg [1:0]  a67_bstep = 0;
 reg [31:0] a67_cfg_cur = 0;
 reg [31:0] a67_play_reg = 0, a67_now_reg = 0;
 reg        a67_fmt_ok_reg = 0;
 reg        a67_spi_pend = 0;
 reg [3:0]  a67_spi_wa = 0;
 reg [31:0] a67_spi_wd = 0;
 reg        a67_m_rd_d = 0;

 wire [3:0] act_idx    = {frame_bank, scan};
 wire [31:0] d         = {14'd0, desc[act_idx]};
 wire match_mac        = (src == {src_hi[act_idx], src_id[act_idx][31:16]}) && (sid == src_id[act_idx][15:0]);
 wire [7:0] stream_lat = (d[17:10] == 8'd0) ? 8'd64 : d[17:10];

 // Unified a67_ram read address mux (A67_MATCH sequential lookup vs SPI readback)
 wire [1:0] a67_s = scan[1:0];
 reg  [4:0] a67_raddr;
 always @* begin
  if (state == A67_MATCH) begin
   case (a67_sub)
    4'd0:    a67_raddr = {2'b00, a67_s, 1'b0}; // ip
    4'd2:    a67_raddr = {2'b00, a67_s, 1'b1}; // cfg
    4'd4:    a67_raddr = {3'b010, a67_s};      // off
    4'd6:    a67_raddr = {3'b100, a67_s};      // bind_ip
    4'd8:    a67_raddr = {3'b101, a67_s};      // bind_ssrc
    default: a67_raddr = {3'b110, a67_s};      // last_ts
   endcase
  end else begin
   a67_raddr = {1'b0, a67_rx_rd_addr};
  end
 end

 // Unified a67_ram write port (A67_BIND 3-cycle bind write vs SPI config write)
 reg        a67_we;
 reg [4:0]  a67_waddr;
 reg [31:0] a67_wdata;
 always @* begin
  a67_we    = 1'b0;
  a67_waddr = 5'd0;
  a67_wdata = 32'd0;
  if (state == A67_BIND) begin
   a67_we = 1'b1;
   case (a67_bstep)
    2'd0:    begin a67_waddr = {3'b100, a67_s}; a67_wdata = ip_src;   end
    2'd1:    begin a67_waddr = {3'b101, a67_s}; a67_wdata = rtp_ssrc; end
    default: begin a67_waddr = {3'b110, a67_s}; a67_wdata = rtp_ts;   end
   endcase
  end else if (a67_spi_pend) begin
   a67_we    = 1'b1;
   a67_waddr = {1'b0, a67_spi_wa};
   a67_wdata = a67_spi_wd;
  end else if (a67_rx_wr && (a67_rx_addr < 4'd12)) begin
   a67_we    = 1'b1;
   a67_waddr = {1'b0, a67_rx_addr};
   a67_wdata = a67_rx_data;
  end
 end

 wire [4:0]  a67_s_base  = a67_cfg_cur[20:16];
 wire [3:0]  a67_s_cnt   = a67_cfg_cur[24:21];
 wire [6:0]  a67_lat_raw = a67_cfg_cur[31:25];
 wire [6:0]  a67_lat4    = (a67_lat_raw < 7'd16) ? 7'd16 : ((a67_lat_raw > 7'd63) ? 7'd63 : a67_lat_raw);
 wire [8:0]  a67_lat     = {a67_lat4, 2'b00};
 wire [7:0]  a67_s_pt    = a67_rx_pt[a67_s * 8 +: 8];
 wire        a67_pt_ok   = (a67_s_pt == 8'd0) ? (rtp_mpt[6:0] >= 7'd96) : ({1'b0, rtp_mpt[6:0]} == a67_s_pt);
 wire [15:0] a67_exp_udp = 16'd20 + {5'd0, a67_s_cnt, 7'd0} + {8'd0, a67_s_cnt, 4'd0};
 wire        a67_fmt_ok  = a67_pt_ok && (a67_s_base < 5'd28) && (a67_s_cnt >= 4'd1) && (a67_s_cnt <= 4'd8)
                           && (udp_len == a67_exp_udp) && (ip_len == (16'd20 + udp_len))
                           && ({5'd0, length} >= (16'd14 + ip_len));

 // Playout time & shared ahead window datapath:
 // - SG (MATCH): 1-cycle (st - now) + 9-bit low-byte carry check -> sg_win_ok
 // - AES67 (A67_MATCH): pipelined across sub==4 (rtp_ts+lat), sub==5 (-a67_q, latch now), sub==6 (calc_ahead -> a67_win_ok)
 wire        in_a67_m   = (state == A67_MATCH);
 wire [31:0] ahead_a    = in_a67_m ? a67_play_reg : st;
 wire [31:0] ahead_b    = in_a67_m ? a67_now_reg  : now;
 wire [31:0] calc_ahead = ahead_a - ahead_b;
 wire [8:0]  sg_lo      = {1'b0, calc_ahead[7:0]} + {1'b0, stream_lat};
 wire        sg_hi_ok   = sg_lo[8] ? (&calc_ahead[31:8]) : (~|calc_ahead[31:8]);
 wire        sg_win_ok  = sg_hi_ok && (sg_lo[7:0] >= 8'd4) && (sg_lo[7:0] <= (8'd254 - span[7:0]));
 wire        a67_win_ok = (calc_ahead[31:8] == 24'd0) && (calc_ahead[7:0] >= 8'd4) && (calc_ahead[7:0] <= 8'd206) && !ring_clearing;

 reg [10:0] base = 0;
 reg [5:0]  si = 0, ch_idx = 0;
 reg [31:0] word_buf = 0;
 reg [23:0] s24 = 0;
 reg [1:0]  a67_b = 0;
 reg [4:0]  a67_base_ch = 0;
 reg [3:0]  a67_ch_cnt = 0;
 reg        copy = 0, is_aes67 = 0;
 reg [2:0]  fill_stream = 0;
 reg [31:0] map_word = 32'hffffffff;
 wire [7:0] phys_ch  = map_word[ch_idx[1:0] * 8 +: 8];
 wire [5:0] look_ch  = (state == AUDIO && ({10'd0, si} + 16'd1 == span) && (idx[1:0] == 2'd3))
  ? (ch_idx + 6'd1) : ch_idx;
 wire [7:0] map_raddr = (state == MATCH)
  ? {frame_bank, scan, 4'd0}
  : {frame_bank, scan, look_ch[5:2]};

 assign play_float   = word_buf;
 // Keep the retired descriptors until even the longest legal playout
 // delay has elapsed. Select once by packet start, never mid-packet.
 reg [7:0] retire_left = 0;
 reg [31:0] retired_token = 0, retired_st = 0;
 wire retiring = (retire_left != 0);
 always @(posedge clk) begin
  if (ring_clearing || primary_proto != 0 || immediate || cfg_wr)
   retire_left <= 0;
  else if (sample_tick) begin
   if (armed && $signed(now - cutover) >= 0) begin
    retired_token <= active_token;
    retired_st <= cutover;
    retire_left <= (active_token != next_token && active_token != 0) ? 8'hff : 0;
   end else if (retiring) retire_left <= retire_left - 1'b1;
  end
 end
 wire pre_arm = armed && (active_token != next_token);
 wire use_shadow = pre_arm ? ($signed(st - cutover) >= 0) :
                   retiring && ($signed(st - retired_st) < 0);
 wire token_ok = use_shadow ? (session == (pre_arm ? next_token : retired_token))
                            : (session == active_token);
 assign rx_bank_busy = retiring || ((state == MATCH || state == SEEK || state == AUDIO) && !copy && !is_aes67 && (frame_bank != active_bank));

 // L2/IPv4 classification
 wire dst_mac_m  = (|mac) && (dst == mac);
 wire dst_mac_ms = (|mac) && (((dst ^ mac) & 48'hff7f_ffff_ffff) == 48'd0);
 wire dst_bcast  = (&dst);
 wire port_sg_masked = port ? sg_rx_mask_b : sg_rx_mask_a;

 wire probe = (ether == 16'h88b5) && !tag && dst_bcast && (src == mac) && (|mac);
 wire sg    = (ether == 16'h8908) && (version == 16'h0501) && (dst_mac_m || dst_bcast);
 wire sg_audio  = sg && (sp == 16'd1) && (dp == 16'd1) && (op == 8'd0);
 wire sg_beacon = sg && (sp == 16'd9) && (dp == 16'd9) && (op == 8'd1);

 wire ip_v4_ok      = !tag && (ether == 16'h0800) && ip_v4_hdr_ok;
 wire ip_v4_igmp_ok = !tag && (ether == 16'h0800) && ip_v4_opt_ok && (ip_proto == 8'd2);
 wire ip_ctrl_match = ip_ctrl_rx_en && (
  (!tag && (ether == 16'h0806) && (dst_bcast || dst_mac_ms)) ||
  (!tag && (ether == 16'h8809)) ||
  (!tag && (ether == 16'h88cc)) ||
  (!tag && (dst == 48'h0180_c200_0000)) ||
  (ip_v4_ok && (ip_proto == 8'd1) && (dst_mac_m || dst_bcast)) ||
  ip_v4_igmp_ok ||
  (ip_v4_ok && (ip_proto == 8'd17) && (l4_dport == 16'd68) && (dst_bcast || dst_mac_ms)) ||
  (ip_v4_ok && (ip_proto == 8'd17) && ((l4_dport == 16'd319) || (l4_dport == 16'd320) || (l4_dport == 16'd9875))) ||
  (ip_v4_ok && (ip_proto == 8'd6)  && (l4_dport == 16'd80) && dst_mac_m)
 );
 wire a67_cand = (primary_proto == 2'd1) && ip_v4_ok && (ip_proto == 8'd17) && rtp_v2_ok;

 always @(posedge clk) begin
  // Unified a67_ram BRAM access
  a67_q      <= a67_ram[a67_raddr];
  a67_m_rd_d <= (state == A67_MATCH);
  if (!a67_m_rd_d) a67_rx_rd_data <= (a67_rx_rd_addr < 4'd12) ? a67_q : 32'd0;
  if (a67_we) a67_ram[a67_waddr] <= a67_wdata;

  // Queue SPI write if it coincides with 3-cycle A67_BIND
  if (a67_rx_wr && (a67_rx_addr < 4'd12)) begin
   if (state == A67_BIND) begin
    a67_spi_pend <= 1'b1;
    a67_spi_wa   <= a67_rx_addr;
    a67_spi_wd   <= a67_rx_data;
   end
   if (!a67_rx_addr[3] && !a67_rx_addr[0] && (a67_rx_data == 32'd0)) begin
    a67_bound[a67_rx_addr[2:1]]  <= 1'b0;
    a67_sil_ms[a67_rx_addr[2:1]] <= 7'd0;
   end
  end else if (a67_spi_pend && (state != A67_BIND)) begin
   a67_spi_pend <= 1'b0;
  end

  // 1 ms timer
  if (ms_tick) ms_div <= 16'd0;
  else ms_div <= ms_div + 16'd1;

  // Shadow-bank SG configuration writes (always target ~active_bank)
  if (cfg_wr) begin
   if (cfg_addr[3:0] == 0)
    routed[{~active_bank, cfg_addr[6:4]}] <= valid_desc(cfg_data) && (|cfg_data[9:4]);
   if (cfg_addr[3:0] < 4'd4) begin
    case (cfg_addr[1:0])
     2'd0: desc[{~active_bank, cfg_addr[6:4]}]   <= cfg_data[17:0];
     2'd1: src_hi[{~active_bank, cfg_addr[6:4]}] <= cfg_data;
     2'd2: src_id[{~active_bank, cfg_addr[6:4]}] <= cfg_data;
     default: ;
    endcase
   end else if (cfg_addr[3:0] < 4'd14) begin
    rx_map[{~active_bank, cfg_addr[6:4], cfg_addr[3:0] - 4'd4}] <= cfg_data;
   end
  end

  // AES67 RX 100 ms silence unbind timer
  if (ms_tick) begin : a67_sil_blk
   integer si_k;
   for (si_k = 0; si_k < 4; si_k = si_k + 1) begin
    if (a67_bound[si_k]) begin
     if (a67_sil_ms[si_k] >= 7'd99) begin
      a67_bound[si_k]  <= 1'b0;
      a67_sil_ms[si_k] <= 7'd0;
     end else begin
      a67_sil_ms[si_k] <= a67_sil_ms[si_k] + 7'd1;
     end
    end
   end
  end

  // Direct ingress sticky flags (independent of control FIFO occupancy)
  if (clr_eth_seen_a) eth_seen_a <= 1'b0;
  if (clr_eth_seen_b) eth_seen_b <= 1'b0;
  if (clr_a50_cand) begin a50_cand_a <= 1'b0; a50_cand_b <= 1'b0; end
  if (clr_probe_echo) probe_echo_lock <= 1'b0;
  if (clr_dup_bcast)  dup_bcast_alert <= 1'b0;

  if (ok_a) begin
   if (ok_a50_a) a50_cand_a <= 1'b1;
   else begin
    eth_seen_a <= 1'b1;
    if (self_src_a) probe_echo_lock <= 1'b1;
   end
  end
  if (ok_b) begin
   if (ok_a50_b) a50_cand_b <= 1'b1;
   else begin
    eth_seen_b <= 1'b1;
    if (self_src_b) probe_echo_lock <= 1'b1;
   end
  end

  // Wire-FCS broadcast fingerprint table aging, clear, same-cycle compare, and 8-cycle sequential scan
  if (clr_bcast_tbl) begin : clr_fp_blk
   integer cf_k;
   for (cf_k = 0; cf_k < 8; cf_k = cf_k + 1) begin fp_age_a[cf_k] <= 4'd0; fp_age_b[cf_k] <= 4'd0; end
   fp_rr_a <= 3'd0; fp_rr_b <= 3'd0;
   fp_pend_a <= 1'b0; fp_pend_b <= 1'b0; fp_st <= 2'd0;
   bcast_uniq_a <= 8'd0; bcast_uniq_b <= 8'd0;
  end else begin
   if (ms_tick) begin : age_fp_blk
    integer af_k;
    for (af_k = 0; af_k < 8; af_k = af_k + 1) begin
     if (fp_age_a[af_k] != 4'd0) fp_age_a[af_k] <= fp_age_a[af_k] - 4'd1;
     if (fp_age_b[af_k] != 4'd0) fp_age_b[af_k] <= fp_age_b[af_k] - 4'd1;
    end
   end
   if (bcast_ev_a && bcast_ev_b && (sig_a == sig_b)) dup_bcast_alert <= 1'b1;
   if (bcast_ev_a) begin fp_pend_a <= 1'b1; fp_q_a <= sig_a; end
   if (bcast_ev_b) begin fp_pend_b <= 1'b1; fp_q_b <= sig_b; end

   case (fp_st)
    2'd0: begin
     if (fp_pend_a) begin
      fp_pend_a    <= 1'b0;
      fp_st        <= 2'd1;
      fp_idx       <= 3'd0;
      fp_seen_self <= 1'b0;
     end else if (fp_pend_b) begin
      fp_pend_b    <= 1'b0;
      fp_st        <= 2'd2;
      fp_idx       <= 3'd0;
      fp_seen_self <= 1'b0;
     end
    end
    2'd1: begin
     if (fp_age_b[fp_idx] >= 4'd4 && fp_rd_b == fp_q_a) dup_bcast_alert <= 1'b1;
     if (fp_idx == 3'd7) begin
      if (!(fp_seen_self || (fp_age_a[fp_idx] != 4'd0 && fp_rd_a == fp_q_a))) begin
       fp_sig_a[fp_rr_a] <= fp_q_a;
       fp_age_a[fp_rr_a] <= 4'd8;
       fp_rr_a           <= fp_rr_a + 3'd1;
       if (bcast_uniq_a != 8'hff) bcast_uniq_a <= bcast_uniq_a + 8'd1;
      end
      fp_st <= 2'd0;
     end else begin
      if (fp_age_a[fp_idx] != 4'd0 && fp_rd_a == fp_q_a) fp_seen_self <= 1'b1;
      fp_idx <= fp_idx + 3'd1;
     end
    end
    default: begin
     if (fp_age_a[fp_idx] >= 4'd4 && fp_rd_a == fp_q_b) dup_bcast_alert <= 1'b1;
     if (fp_idx == 3'd7) begin
      if (!(fp_seen_self || (fp_age_b[fp_idx] != 4'd0 && fp_rd_b == fp_q_b))) begin
       fp_sig_b[fp_rr_b] <= fp_q_b;
       fp_age_b[fp_rr_b] <= 4'd8;
       fp_rr_b           <= fp_rr_b + 3'd1;
       if (bcast_uniq_b != 8'hff) bcast_uniq_b <= bcast_uniq_b + 8'd1;
      end
      fp_st <= 2'd0;
     end else begin
      if (fp_age_b[fp_idx] != 4'd0 && fp_rd_b == fp_q_b) fp_seen_self <= 1'b1;
      fp_idx <= fp_idx + 3'd1;
     end
    end
   endcase
  end

  if (swap_pulse) fill_valid <= 1'b0;

  // Synchronous BRAM reads (8 KiB control byte ring with 13-bit wraparound)
  map_word  <= rx_map[map_raddr];
  ctrl_byte <= control[c_rd_base + {2'b00, ctrl_addr}];
  if (ctrl_pop && (fill != 4'd0)) rd_ptr <= rd_ptr + 4'd1;

  we   <= 1'b0;
  idx  <= addr;
  addr <= addr + 11'd1;

  // Abort active classification if current port is flushed for cutover (auto-rolls back COPY)
  if (state != IDLE && ((!port && flush_a) || (port && flush_b))) begin
   state <= IDLE;
  end else case (state)
   IDLE: if (ava || avb) begin
    port         <= avb && (!ava || !port);
    addr         <= 0;
    tag          <= 1'b0;
    is_aes67     <= 1'b0;
    ip_v4_hdr_ok <= 1'b0;
    ip_v4_opt_ok <= 1'b0;
    rtp_v2_ok    <= 1'b0;
    state        <= PRIME;
   end
   PRIME: begin
    state <= HEADER;
    bin64 <= timestamp;
   end
   HEADER: begin
    if (idx[5:0] < 6'd6) dst <= {dst[39:0], octet};
    else if (idx[5:0] < 6'd12) src <= {src[39:0], octet};
    else if (idx[5:0] == 6'd13 && ether[7:0] == 8'h81 && octet == 8'h00) tag <= 1'b1;
    else if (ix[5:0] == 6'd12 || ix[5:0] == 6'd13) ether <= {ether[7:0], octet};
    else if (!tag && (ether == 16'h0800)) begin
     // Untagged IPv4 / UDP / TCP / RTP header capture into shared registers
     case (idx[5:0])
      6'd14: begin
       ip_v4_hdr_ok <= (octet == 8'h45);
       ip_v4_opt_ok <= (octet[7:4] == 4'h4) && (octet[3:0] >= 4'd5);
      end
      6'd16, 6'd17: hw0 <= {hw0[7:0], octet};
      6'd20: begin
       ip_v4_hdr_ok <= ip_v4_hdr_ok && ((octet & 8'h3f) == 8'd0);
       ip_v4_opt_ok <= ip_v4_opt_ok && ((octet & 8'h3f) == 8'd0);
      end
      6'd21: begin
       ip_v4_hdr_ok <= ip_v4_hdr_ok && (octet == 8'd0);
       ip_v4_opt_ok <= ip_v4_opt_ok && (octet == 8'd0);
      end
      6'd23: hb0 <= octet;
      6'd26, 6'd27, 6'd28, 6'd29: h0 <= {h0[23:0], octet};
      6'd30, 6'd31, 6'd32, 6'd33: h1 <= {h1[23:0], octet};
      6'd36, 6'd37: hw2 <= {hw2[7:0], octet};
      6'd38, 6'd39: hw1 <= {hw1[7:0], octet};
      6'd42: rtp_v2_ok <= (octet == 8'h80);
      6'd43: hb1 <= octet;
      6'd46, 6'd47, 6'd48, 6'd49: h2 <= {h2[23:0], octet};
      6'd50, 6'd51, 6'd52, 6'd53: h3 <= {h3[23:0], octet};
      default: ;
     endcase
    end else begin
     // SoundGrid header capture into shared registers
     case (ix[5:0])
      6'd14, 6'd15: hw0      <= {octet, hw0[15:8]};
      6'd18, 6'd19: hw1      <= {octet, hw1[15:8]};
      6'd20, 6'd21: h2[31:16] <= {octet, h2[31:24]};
      6'd22, 6'd23: h2[15:0]  <= {octet, h2[15:8]};
      6'd24:        hb0      <= octet;
      6'd28, 6'd29, 6'd30, 6'd31: h0 <= {octet, h0[31:8]};
      6'd40, 6'd41, 6'd42, 6'd43: h1 <= {octet, h1[31:8]};
      6'd44, 6'd45: h3[31:16] <= {octet, h3[31:24]};
      6'd46, 6'd47: h3[15:0]  <= {octet, h3[15:8]};
      default: ;
     endcase
    end
    if (ix[5:0] == 6'd53) state <= CLASSIFY;
   end
   CLASSIFY: begin
    scan       <= 0;
    a67_sub    <= 4'd0;
    frame_bank <= active_bank ^ (sg_audio && use_shadow);
    if (sg_audio) begin
     if (primary_proto == 0 && !port_sg_masked && !ring_clearing &&
         dst_mac_m && !token_ok && service == 16'h1001)
      token_rej <= token_rej + 1'b1;
     if (primary_proto == 2'd0 && !port_sg_masked && !ring_clearing &&
         dst_mac_m && token_ok && (service == 16'h1001)) begin
      state <= MATCH;
     end else begin
      state <= REJECT;
     end
    end else if (sg_beacon && port_sg_masked) begin
     state <= FIN;
    end else if (sg || probe || ip_ctrl_match) begin
     if ((fill == 4'd8) || (c_free < {3'd0, length})) begin
      ctrl_drops <= ctrl_drops + 32'd1;
      state      <= FIN;
     end else begin
      addr  <= 0;
      copy  <= 1'b1;
      state <= SEEK;
     end
    end else if (a67_cand) begin
     state <= A67_MATCH;
    end else begin
     state <= REJECT;
    end
   end
   MATCH: begin
    if (ring_clearing) begin
     state <= FIN;
    end else if (valid_desc(d) && match_mac && (span == {10'd0, fpp(d[3:2])}) && (plen == frame_len(d[3:2], d[9:4]))) begin
     if (d[9:4] == 6'd0) begin
      state <= FIN;
     end else if (!sg_win_ok) begin
      // Signed packet age plus playout delay, wrap-safe around ST=0.
      if ($signed(calc_ahead) < (32'sd4 - $signed({24'd0, stream_lat})))
       late_packets <= late_packets + 1'b1;
      else early_packets <= early_packets + 1'b1;
      state <= REJECT;
     end else begin
      base     <= st[10:0] + {3'd0, stream_lat};
      ch_idx   <= 0;
      addr     <= tag ? 11'd52 : 11'd48;
      copy     <= 1'b0;
      is_aes67 <= 1'b0;
      si       <= 0;
      if (frame_bank == active_bank && !swap_pulse && (!fill_valid || scan == fill_stream)) begin
       fill_valid  <= 1'b1;
       fill_stream <= scan;
       fill_err    <= calc_ahead[15:0];
      end
      state <= SEEK;
     end
    end else if (scan == 3'd7) begin
     state <= REJECT;
    end else begin
     scan <= scan + 3'd1;
    end
   end
   A67_MATCH: begin
    // Registered 1-cycle DP16KD reads: even sub-steps present address, odd sub-steps evaluate a67_q
    case (a67_sub)
     4'd0: a67_sub <= 4'd1;
     4'd1: begin
      if ((a67_q != 32'd0) && (a67_q == ip_dst)) a67_sub <= 4'd2;
      else if (scan[1:0] == 2'd3) state <= FIN;
      else begin scan <= scan + 3'd1; a67_sub <= 4'd0; end
     end
     4'd2: a67_sub <= 4'd3;
     4'd3: begin
      a67_cfg_cur <= a67_q;
      if (a67_q[15:0] == l4_dport) a67_sub <= 4'd4;
      else if (scan[1:0] == 2'd3) state <= FIN;
      else begin scan <= scan + 3'd1; a67_sub <= 4'd0; end
     end
     4'd4: begin
      a67_play_reg <= rtp_ts + {23'd0, a67_lat};
      a67_sub      <= 4'd5;
     end
     4'd5: begin
      a67_play_reg   <= a67_play_reg - a67_q;
      a67_now_reg    <= now;
      a67_fmt_ok_reg <= a67_fmt_ok;
      a67_sub        <= 4'd6;
     end
     4'd6: begin
      if (a67_fmt_ok_reg && a67_win_ok) begin
       base        <= a67_play_reg[10:0];
       a67_base_ch <= a67_s_base;
       a67_ch_cnt  <= a67_s_cnt;
       if (!a67_bound[a67_s]) begin
        a67_bstep <= 2'd0;
        state     <= A67_BIND;
       end else begin
        a67_sub <= 4'd7;
       end
      end else begin
       aes67_rx_drop <= aes67_rx_drop + 32'd1;
       state         <= FIN;
      end
     end
     4'd7: begin
      if (a67_q == ip_src) a67_sub <= 4'd8;
      else begin aes67_rx_drop <= aes67_rx_drop + 32'd1; state <= FIN; end
     end
     4'd8: a67_sub <= 4'd9;
     4'd9: begin
      if (a67_q == rtp_ssrc) a67_sub <= 4'd10;
      else begin aes67_rx_drop <= aes67_rx_drop + 32'd1; state <= FIN; end
     end
     4'd10: a67_sub <= 4'd11;
     default: begin // 4'd11: duplicate rtp_ts check
      if (a67_q != rtp_ts) begin
       a67_bstep <= 2'd0;
       state     <= A67_BIND;
      end else begin
       aes67_rx_drop <= aes67_rx_drop + 32'd1;
       state         <= FIN;
      end
     end
    endcase
   end
   A67_BIND: begin
    if (a67_bstep == 2'd2) begin
     a67_bound[a67_s]  <= 1'b1;
     a67_sil_ms[a67_s] <= 7'd0;
     addr              <= 11'd54;
     copy              <= 1'b0;
     is_aes67          <= 1'b1;
     ch_idx            <= 0;
     si                <= 0;
     a67_b             <= 0;
     state             <= SEEK;
    end else begin
     a67_bstep <= a67_bstep + 2'd1;
    end
   end
   SEEK: state <= copy ? COPY : (is_aes67 ? A67_AUDIO : AUDIO);
   COPY: begin
    control[c_wr_base + {2'b00, idx}] <= octet;
    if (idx == length - 11'd1) begin
     size[wr_ptr[2:0]]  <= {port, length};
     cbase[wr_ptr[2:0]] <= c_wr_base;
     ts_lo[wr_ptr[2:0]] <= bin64_dec[31:0];
     ts_hi[wr_ptr[2:0]] <= bin64_dec[63:32];
     wr_ptr             <= wr_ptr + 4'd1;
     c_wr_base          <= c_wr_base + {2'b00, length};
     state              <= FIN;
    end
   end
   AUDIO: begin
    if (ring_clearing) begin
     state <= FIN;
    end else begin
     word_buf <= {octet, word_buf[31:8]};
     if (idx[1:0] == 2'd3) begin
      if (phys_ch < 8'd28) begin
       we        <= 1'b1;
       when_play <= base + {5'd0, si};
       channel   <= phys_ch[4:0];
      end
      if ({10'd0, si} + 16'd1 == span) begin
       ch_idx <= ch_idx + 6'd1;
       si     <= 0;
      end else begin
       si <= si + 6'd1;
      end
     end
     if (idx == length - 11'd1) begin
      accepted <= accepted + 32'd1;
      state    <= FIN;
     end
    end
   end
   A67_AUDIO: begin
    if (ring_clearing) begin
     state <= FIN;
    end else begin
     s24 <= {s24[15:0], octet};
     if (a67_b == 2'd2) begin
      a67_b <= 2'd0;
      if (({1'b0, a67_base_ch} + {2'b00, ch_idx[3:0]}) < 6'd28) begin
       we        <= 1'b1;
       when_play <= base + {5'd0, si};
       channel   <= a67_base_ch + {1'b0, ch_idx[3:0]};
       word_buf  <= {8'd0, s24[15:0], octet};
      end
      if (ch_idx[3:0] + 4'd1 == a67_ch_cnt) begin
       ch_idx <= 0;
       if (si == 6'd47) begin
        aes67_rx_pkts <= aes67_rx_pkts + 32'd1;
        state         <= FIN;
       end else begin
        si <= si + 6'd1;
       end
      end else begin
       ch_idx <= ch_idx + 6'd1;
      end
     end else begin
      a67_b <= a67_b + 2'd1;
     end
    end
   end
   REJECT: begin
    rejected <= rejected + 32'd1;
    state    <= FIN;
   end
   FIN: state <= IDLE;
   default: state <= IDLE;
  endcase
 end
endmodule
