// Single-direction 4 KiB store-and-forward Ethernet bridge pipe (2 DP16KD + 8-entry distributed dfifo).
// Reuses rx.sv ingress byte stream, CRC-32 verification, and L2/storm flags, while maintaining
// independent sw_over ring-full tracking decoupled from ingress.ram backpressure.
module sw_pipe(
 input        clk,
 input        fwd_en,
 input        flush,
 input        ing_sof,
 input        ing_we,
 input [7:0]  ing_byte,
 input        ing_eof_ok,
 input        ing_eof_bad,
 input        ing_l2_block,
 input        ing_storm_subj,
 input        tok_grant,
 output       tok_req,
 output reg   tok_drop,
 output       tx_req,
 input        tx_grant,
 output       tx_active,
 output reg [2:0] tx,
 output       pipe_idle
);
 initial begin tok_drop = 0; tx = 0; end

 reg [7:0] ram[0:4095]; // 4 KiB = 2 DP16KD
 reg [7:0] q = 0;
 (* ram_style = "distributed" *) reg [22:0] dfifo[0:7]; // {len[10:0], start[11:0]}
 reg [2:0] head = 0, tail = 0;
 wire avail = (head != tail);
 wire [10:0] rd_len;
 wire [11:0] rd_base;
 assign {rd_len, rd_base} = dfifo[head];

 // RX byte-ring capture (independent sw_over; commits only on ing_eof_ok)
 reg [11:0] start = 0;
 reg [10:0] count = 0;
 reg        in_frame = 0, sw_over = 0;

 wire [11:0] ptr       = start + {1'b0, count};
 wire        ring_full = avail && (ptr == rd_base);
 wire        commit_ok = fwd_en && !flush && !ing_sof && in_frame && ing_eof_ok &&
                         !sw_over && !ing_l2_block && (count >= 11'd64) && (tail + 3'd1 != head);
 assign tok_req = commit_ok && ing_storm_subj;

 // TX drain
 localparam [1:0] TX_IDLE = 2'd0, TX_PRE = 2'd1, TX_DATA = 2'd2;
 reg [1:0]  tx_st = TX_IDLE;
 reg [11:0] tx_base = 0;
 reg [10:0] tx_idx = 0, tx_len = 0;
 reg [1:0]  tx_di = 0;

 assign tx_req    = fwd_en && !flush && (tx_st == TX_IDLE) && avail;
 assign tx_active = (tx_st != TX_IDLE) || tx[2];
 assign pipe_idle = !tx_active && !avail;

 wire [11:0] raddr = (tx_st == TX_DATA) ? (tx_base + {1'b0, tx_idx} + {11'd0, (tx_di == 2'd3)}) : rd_base;

 always @(posedge clk) begin
  q        <= ram[raddr];
  tok_drop <= 1'b0;
  tx       <= 3'd0;

  if (!fwd_en || flush) begin
   in_frame <= 1'b0;
   sw_over  <= 1'b0;
   if (tx_st == TX_IDLE) head <= tail;
   else tail <= head + 3'd1;
  end else begin
   if (ing_sof) begin
    in_frame <= 1'b1;
    count    <= 11'd0;
    sw_over  <= 1'b0;
   end else if (in_frame) begin
    if (ing_we) begin
     if (count >= 11'd1522 || ring_full) begin
      sw_over <= 1'b1;
     end else if (!sw_over) begin
      ram[ptr] <= ing_byte;
      count    <= count + 11'd1;
     end
    end
    if (ing_eof_ok || ing_eof_bad) begin
     in_frame <= 1'b0;
     if (commit_ok) begin
      if (ing_storm_subj && !tok_grant) begin
       tok_drop <= 1'b1;
      end else begin
       dfifo[tail] <= {count, start};
       tail        <= tail + 3'd1;
       start       <= ptr;
      end
     end
    end
   end
  end

  // TX drain side (lets any in-flight frame finish cleanly even if fwd_en drops)
  case (tx_st)
   TX_IDLE: begin
    if (tx_req && tx_grant) begin
     tx_st   <= TX_PRE;
     tx_base <= rd_base;
     tx_len  <= rd_len;
     tx_idx  <= 11'd0;
     tx_di   <= 2'd0;
    end
   end
   TX_PRE: begin
    tx <= {1'b1, (tx_idx == 11'd7 && tx_di == 2'd3) ? 2'b11 : 2'b01};
    if (tx_di == 2'd3) begin
     tx_di <= 2'd0;
     if (tx_idx == 11'd7) begin
      tx_st  <= TX_DATA;
      tx_idx <= 11'd0;
     end else begin
      tx_idx <= tx_idx + 11'd1;
     end
    end else begin
     tx_di <= tx_di + 2'd1;
    end
   end
   TX_DATA: begin
    tx <= {1'b1, q[tx_di * 2 +: 2]};
    if (tx_di == 2'd3) begin
     tx_di <= 2'd0;
     if (tx_idx + 11'd1 == tx_len) begin
      tx_st <= TX_IDLE;
      head  <= head + 3'd1;
     end else begin
      tx_idx <= tx_idx + 11'd1;
     end
    end else begin
     tx_di <= tx_di + 2'd1;
    end
   end
   default: tx_st <= TX_IDLE;
  endcase
 end
endmodule

// 2-port hardware bridge with 500 pps / burst-32 storm bucket and 16-entry MAC->port flap detector (2 s aging).
module switch_bridge(
 input        clk,
 input        eff_fwd_en,
 input        flush_a,
 input        flush_b,
 input [47:0] mac,
 // Reused ingress byte streams & FCS/filter flags from rx.sv
 input        sw_sof_a,
 input        sw_we_a,
 input [7:0]  sw_byte_a,
 input        sw_eof_ok_a,
 input        sw_eof_bad_a,
 input        sw_l2_blk_a,
 input        sw_storm_a,
 input        sw_sof_b,
 input        sw_we_b,
 input [7:0]  sw_byte_b,
 input        sw_eof_ok_b,
 input        sw_eof_bad_b,
 input        sw_l2_blk_b,
 input        sw_storm_b,
 input        ing_ok_a,
 input        ing_ok_b,
 input [47:0] ing_src_a,
 input [47:0] ing_src_b,
 input        ing_is_a50_a,
 input        ing_is_a50_b,
 input        clr_flap,
 output       ab_req,
 input        ab_grant,
 output       ab_active,
 output [2:0] ab_tx,
 output       ba_req,
 input        ba_grant,
 output       ba_active,
 output [2:0] ba_tx,
 output reg [31:0] bcast_drops,
 output reg        sw_flap_alert,
 output            sw_idle
);
 initial begin bcast_drops = 0; sw_flap_alert = 0; end

 // Shared 500 pps (1 token / 2 ms) burst-32 storm bucket with fair single-token arbitration
 reg [16:0] ref_cnt = 0;
 reg [5:0]  tokens = 6'd32;
 reg        tok_rr = 1'b0;
 wire tok_req_ab, tok_drop_ab, tok_req_ba, tok_drop_ba;
 wire pipe_ab_idle, pipe_ba_idle;

 wire tok_ge2      = (tokens >= 6'd2);
 wire tok_ge1      = (tokens != 6'd0);
 wire tok_grant_ab = tok_req_ab && (tok_ge2 || (tok_ge1 && (!tok_req_ba || !tok_rr)));
 wire tok_grant_ba = tok_req_ba && (tok_ge2 || (tok_ge1 && (!tok_req_ab ||  tok_rr)));

 sw_pipe pipe_ab(
  clk, eff_fwd_en, flush_a || flush_b,
  sw_sof_a, sw_we_a, sw_byte_a, sw_eof_ok_a, sw_eof_bad_a, sw_l2_blk_a, sw_storm_a,
  tok_grant_ab, tok_req_ab, tok_drop_ab,
  ab_req, ab_grant, ab_active, ab_tx, pipe_ab_idle
 );
 sw_pipe pipe_ba(
  clk, eff_fwd_en, flush_a || flush_b,
  sw_sof_b, sw_we_b, sw_byte_b, sw_eof_ok_b, sw_eof_bad_b, sw_l2_blk_b, sw_storm_b,
  tok_grant_ba, tok_req_ba, tok_drop_ba,
  ba_req, ba_grant, ba_active, ba_tx, pipe_ba_idle
 );

 assign sw_idle = pipe_ab_idle && pipe_ba_idle;

 // 16-entry direct-mapped MAC->port flap detector (2 s aging), active ONLY when eff_fwd_en == 1.
 (* ram_style = "distributed" *) reg [47:0] flap_mac[0:15];
 reg [15:0] flap_port = 0;
 reg [15:0] flap_valid = 0;
 reg [1:0]  flap_age[0:15];
 reg [25:0] sec_cnt = 0;
 reg        fa_pend = 0, fb_pend = 0;
 reg [47:0] fa_mac = 0, fb_mac = 0;
 integer i;
 initial begin
  for (i = 0; i < 16; i = i + 1) begin flap_mac[i] = 0; flap_age[i] = 0; end
 end

 wire self_a = (|mac) && (((ing_src_a ^ mac) & 48'hff7f_ffff_ffff) == 48'd0);
 wire self_b = (|mac) && (((ing_src_b ^ mac) & 48'hff7f_ffff_ffff) == 48'd0);
 wire ev_a   = eff_fwd_en && ing_ok_a && !ing_is_a50_a && !self_a;
 wire ev_b   = eff_fwd_en && ing_ok_b && !ing_is_a50_b && !self_b;

 wire        f_do   = fa_pend || fb_pend;
 wire        f_port = fa_pend ? 1'b0 : 1'b1;
 wire [47:0] f_mac  = fa_pend ? fa_mac : fb_mac;
 wire [3:0]  f_idx  = f_mac[3:0] ^ f_mac[7:4] ^ f_mac[11:8] ^ f_mac[15:12];
 wire [47:0] f_cur  = flap_mac[f_idx];

 always @(posedge clk) begin
  begin : bucket_upd
   reg [5:0] next_tok;
   reg       do_ref;
   do_ref = (ref_cnt == 17'd99999);
   if (do_ref) ref_cnt <= 17'd0;
   else ref_cnt <= ref_cnt + 17'd1;

   next_tok = tokens;
   if (do_ref && next_tok < 6'd32) next_tok = next_tok + 6'd1;
   if (tok_grant_ab && next_tok > 6'd0) next_tok = next_tok - 6'd1;
   if (tok_grant_ba && next_tok > 6'd0) next_tok = next_tok - 6'd1;
   tokens <= next_tok;
  end
  if (tok_req_ab && tok_req_ba && (tokens == 6'd1)) tok_rr <= ~tok_rr;

  if (tok_drop_ab || tok_drop_ba)
   bcast_drops <= bcast_drops + {30'd0, tok_drop_ab} + {30'd0, tok_drop_ba};

  if (clr_flap) sw_flap_alert <= 1'b0;

  if (!eff_fwd_en) begin
   flap_valid <= 16'd0;
   sec_cnt    <= 26'd0;
   fa_pend    <= 1'b0;
   fb_pend    <= 1'b0;
  end else begin
   if (sec_cnt == 26'd49999999) begin : flap_age_blk
    integer fk;
    sec_cnt <= 26'd0;
    for (fk = 0; fk < 16; fk = fk + 1) begin
     if (flap_valid[fk]) begin
      if (flap_age[fk] <= 2'd1) flap_valid[fk] <= 1'b0;
      else flap_age[fk] <= flap_age[fk] - 2'd1;
     end
    end
   end else begin
    sec_cnt <= sec_cnt + 26'd1;
   end

   if (f_do) begin
    if (fa_pend) fa_pend <= 1'b0;
    else         fb_pend <= 1'b0;
    if (flap_valid[f_idx] && (f_cur == f_mac)) begin
     if (flap_port[f_idx] != f_port) sw_flap_alert <= 1'b1;
     else flap_age[f_idx] <= 2'd2;
    end else begin
     flap_valid[f_idx] <= 1'b1;
     flap_mac[f_idx]   <= f_mac;
     flap_port[f_idx]  <= f_port;
     flap_age[f_idx]   <= 2'd2;
    end
   end

   if (ev_a && ev_b && (ing_src_a == ing_src_b)) begin
    sw_flap_alert <= 1'b1;
   end else begin
    if (ev_a) begin fa_pend <= 1'b1; fa_mac <= ing_src_a; end
    if (ev_b) begin fb_pend <= 1'b1; fb_mac <= ing_src_b; end
   end
  end
 end
endmodule
