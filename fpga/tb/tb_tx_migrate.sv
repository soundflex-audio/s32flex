`timescale 1ns/1ps
module tb_tx_migrate;
 reg clk = 0;
 always #10 clk = ~clk; // 50 MHz RMII clock

 reg tx_en = 1, st_jam = 0;
 reg [31:0] now = 32'd480;
 reg [5:0]  phys_now = 6'd0;
 reg [31:0] active_token = 32'h1111_0001;
 reg [31:0] prev_token   = 32'h0;
 reg [31:0] shadow_token = 32'h2222_0002;
 reg active_bank = 0, swap_pulse = 0;
 reg [47:0] mac = 48'h0253_1122_3344;
 reg tick = 0, beat = 0;

 reg cfg_wr = 0;
 reg [6:0] cfg_addr = 0;
 reg [31:0] cfg_data = 0;

 wire [10:0] hist_addr_a, hist_addr_b, ctrl_addr_a, ctrl_addr_b;
 wire ctrl_done_a, ctrl_done_b, sfd_a, sfd_b, bcn_a, bcn_b;
 wire sg_req_a, sg_req_b, ctrl_req_a, ctrl_req_b;
 wire tx_act_a, tx_act_b, bb_a, bb_b;
 wire drain_a, drain_b;
 wire [2:0] tx_a, tx_b;
 wire [31:0] lost_a, lost_b, frames_a, frames_b;

 // Hold Port A's grant from st=503 until st=519 to simulate congestion on Port A across swap at st=512.
 // Also briefly hold Port B from st=503 until st=513 to exercise simultaneous bidirectional A<->B drain (deadlock check).
 reg hold_a = 0, hold_b = 0;
 wire grant_a = sg_req_a && !hold_a;
 wire grant_b = sg_req_b && !hold_b;

 tx_port #(.PORT(0)) porta (
  clk, tx_en, st_jam, now, phys_now, active_token, prev_token, active_bank, swap_pulse, mac,
  tick, beat, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0, shadow_token, 32'd512,
  1'b1, 1'b0, 32'd0, 32'd1,
  cfg_wr, cfg_addr, cfg_data,
  hist_addr_a, 1'b1, 32'h3f00_0000,
  1'b0, 11'd0, 1'b0, 11'd0, ctrl_addr_a, 8'd0, ctrl_done_a, sfd_a, bcn_a,
  grant_a, 1'b0, sg_req_a, ctrl_req_a, tx_act_a, bb_a, drain_b, drain_a,
  tx_a, lost_a, frames_a
 );

 tx_port #(.PORT(1)) portb (
  clk, tx_en, st_jam, now, phys_now, active_token, prev_token, active_bank, swap_pulse, mac,
  tick, beat, 1'b0, 1'b0, 1'b0, 1'b0, 1'b0, shadow_token, 32'd512,
  1'b1, 1'b0, 32'd0, 32'd1,
  cfg_wr, cfg_addr, cfg_data,
  hist_addr_b, 1'b1, 32'h3f00_0000,
  1'b0, 11'd0, 1'b0, 11'd0, ctrl_addr_b, 8'd0, ctrl_done_b, sfd_b, bcn_b,
  grant_b, 1'b0, sg_req_b, ctrl_req_b, tx_act_b, bb_b, drain_a, drain_b,
  tx_b, lost_b, frames_b
 );

 reg [7:0] buf_a[0:255], buf_b[0:255];
 integer cnt_a = 0, cnt_b = 0;
 reg [1:0] dib_a = 0, dib_b = 0;
 reg [7:0] cur_a = 0, cur_b = 0;
 reg in_a = 0, in_b = 0, sfd_seen_a = 0, sfd_seen_b = 0;

 reg [31:0] s1_st[0:31], s1_tok[0:31], s3_st[0:31], s3_tok[0:31];
 reg        s1_port[0:31], s3_port[0:31];
 integer    s1_n = 0, s3_n = 0;
 reg        s2_sent_while_drain_a = 0;
 reg        saw_bb_after_swap = 0;

 always @(posedge clk) begin
  if (tx_a[2]) begin
   cur_a <= {tx_a[1:0], cur_a[7:2]};
   dib_a <= dib_a + 2'd1;
   if (!in_a) begin
    in_a <= 1; sfd_seen_a <= 0; cnt_a <= 0; dib_a <= 2'd1;
   end else if (dib_a == 2'd3) begin
    if (!sfd_seen_a) begin
     if ({tx_a[1:0], cur_a[7:2]} == 8'hd5) sfd_seen_a <= 1;
    end else begin
     buf_a[cnt_a] <= {tx_a[1:0], cur_a[7:2]};
     cnt_a <= cnt_a + 1;
    end
   end
  end else if (in_a) begin
   in_a <= 0;
   if (cnt_a >= 48) begin
    if ({buf_a[47], buf_a[46]} == 16'd1) begin
     s1_port[s1_n] <= 0;
     s1_tok[s1_n]  <= {buf_a[31], buf_a[30], buf_a[29], buf_a[28]};
     s1_st[s1_n]   <= {buf_a[43], buf_a[42], buf_a[41], buf_a[40]};
     s1_n <= s1_n + 1;
    end else if ({buf_a[47], buf_a[46]} == 16'd3) begin
     s3_port[s3_n] <= 0;
     s3_tok[s3_n]  <= {buf_a[31], buf_a[30], buf_a[29], buf_a[28]};
     s3_st[s3_n]   <= {buf_a[43], buf_a[42], buf_a[41], buf_a[40]};
     s3_n <= s3_n + 1;
    end
    $display("PORT_A sid=%0d tok=%08x st=%0d (drain_a=%0d drain_b=%0d)",
     {buf_a[47], buf_a[46]},
     {buf_a[31], buf_a[30], buf_a[29], buf_a[28]},
     {buf_a[43], buf_a[42], buf_a[41], buf_a[40]}, drain_a, drain_b);
   end
  end

  if (tx_b[2]) begin
   cur_b <= {tx_b[1:0], cur_b[7:2]};
   dib_b <= dib_b + 2'd1;
   if (!in_b) begin
    in_b <= 1; sfd_seen_b <= 0; cnt_b <= 0; dib_b <= 2'd1;
   end else if (dib_b == 2'd3) begin
    if (!sfd_seen_b) begin
     if ({tx_b[1:0], cur_b[7:2]} == 8'hd5) sfd_seen_b <= 1;
    end else begin
     buf_b[cnt_b] <= {tx_b[1:0], cur_b[7:2]};
     cnt_b <= cnt_b + 1;
    end
   end
  end else if (in_b) begin
   in_b <= 0;
   if (cnt_b >= 48) begin
    if ({buf_b[47], buf_b[46]} == 16'd1) begin
     s1_port[s1_n] <= 1;
     s1_tok[s1_n]  <= {buf_b[31], buf_b[30], buf_b[29], buf_b[28]};
     s1_st[s1_n]   <= {buf_b[43], buf_b[42], buf_b[41], buf_b[40]};
     s1_n <= s1_n + 1;
    end else if ({buf_b[47], buf_b[46]} == 16'd3) begin
     s3_port[s3_n] <= 1;
     s3_tok[s3_n]  <= {buf_b[31], buf_b[30], buf_b[29], buf_b[28]};
     s3_st[s3_n]   <= {buf_b[43], buf_b[42], buf_b[41], buf_b[40]};
     s3_n <= s3_n + 1;
    end else if ({buf_b[47], buf_b[46]} == 16'd2 && drain_a &&
                 {buf_b[43], buf_b[42], buf_b[41], buf_b[40]} == 32'd512) begin
     s2_sent_while_drain_a <= 1;
    end
    $display("PORT_B sid=%0d tok=%08x st=%0d (drain_a=%0d drain_b=%0d)",
     {buf_b[47], buf_b[46]},
     {buf_b[31], buf_b[30], buf_b[29], buf_b[28]},
     {buf_b[43], buf_b[42], buf_b[41], buf_b[40]}, drain_a, drain_b);
   end
  end
 end

 task write_cfg(input [6:0] addr, input [31:0] data);
  begin
   @(posedge clk); cfg_wr <= 1; cfg_addr <= addr; cfg_data <= data;
   @(posedge clk); cfg_wr <= 0;
  end
 endtask

 task step_sample(input reg do_swap);
  integer c;
  begin
   @(posedge clk);
   tick <= 1;
   @(posedge clk);
   tick <= 0;
   if (do_swap) begin
    active_bank  <= ~active_bank;
    prev_token   <= active_token;
    active_token <= shadow_token;
    swap_pulse   <= 1;
   end
   @(posedge clk);
   swap_pulse <= 0;
   for (c = 0; c < 519; c = c + 1) begin
    @(posedge clk);
    if (now >= 32'd512 && bb_a) saw_bb_after_swap <= 1;
   end
   now <= now + 32'd1;
   phys_now <= phys_now + 6'd1;
  end
 endtask

 integer s, k, found_s1, found_s3;
 initial begin
  // Bank 1 (initial active):
  //   slot 0: Port A, sid=1 (will migrate A->B)
  //   slot 1: Port B, sid=2 (unchanged on Port B)
  //   slot 2: Port B, sid=3 (will migrate B->A simultaneously -> bidirectional swap!)
  write_cfg(7'd0,  (32'd2 << 4) | 32'd1);
  write_cfg(7'd1,  32'h00112233);
  write_cfg(7'd2,  32'h44550001);
  write_cfg(7'd4,  32'h03020100);
  write_cfg(7'd16, (32'd2 << 4) | 32'd3); // slot 1: Port B, fpp=8, sid=2 (unchanged)
  write_cfg(7'd17, 32'h00112233);
  write_cfg(7'd18, 32'h44550002);
  write_cfg(7'd20, 32'h03020100);
  write_cfg(7'd32, (32'd2 << 4) | 32'd3);
  write_cfg(7'd33, 32'h00112233);
  write_cfg(7'd34, 32'h44550003);
  write_cfg(7'd36, 32'h03020100);
  @(posedge clk); tick <= 1;
  @(posedge clk); tick <= 0; active_bank <= 1; swap_pulse <= 1;
  @(posedge clk); swap_pulse <= 0;
  repeat (10) @(posedge clk);

  // Bank 0 (shadow): slot 0 -> Port B, slot 1 stays Port B, slot 2 -> Port A.
  write_cfg(7'd0,  (32'd2 << 4) | 32'd3);
  write_cfg(7'd1,  32'h00112233);
  write_cfg(7'd2,  32'h44550001);
  write_cfg(7'd4,  32'h03020100);
  write_cfg(7'd16, (32'd2 << 4) | 32'd3); // slot 1: Port B, fpp=8, sid=2 (unchanged)
  write_cfg(7'd17, 32'h00112233);
  write_cfg(7'd18, 32'h44550002);
  write_cfg(7'd20, 32'h03020100);
  write_cfg(7'd32, (32'd2 << 4) | 32'd1);
  write_cfg(7'd33, 32'h00112233);
  write_cfg(7'd34, 32'h44550003);
  write_cfg(7'd36, 32'h03020100);
  repeat (10) @(posedge clk);

  for (s = 480; s <= 532; s = s + 1) begin
   if (s == 503) hold_a = 1; // Port A congested across swap at st=512 (sid=1 st=504 waits)
   if (s == 503 && $test$plusargs("both")) hold_b = 1;
   if (s == 513) hold_b = 0;
   if (s == ($test$plusargs("both") ? 519 : 515)) hold_a = 0; // Port A unblocks: drains sid=1 st=504, then Port B emits sid=1 st=512
   step_sample(s == 512);
  end

  found_s1 = 0;
  for (k = 0; k + 3 < s1_n; k = k + 1) begin
   if (s1_st[k]   == 32'd496 && s1_port[k]   == 0 && s1_tok[k]   == 32'h1111_0001 &&
       s1_st[k+1] == 32'd504 && s1_port[k+1] == 0 && s1_tok[k+1] == 32'h1111_0001 &&
       s1_st[k+2] == 32'd512 && s1_port[k+2] == 1 && s1_tok[k+2] == 32'h2222_0002 &&
       s1_st[k+3] == 32'd520 && s1_port[k+3] == 1 && s1_tok[k+3] == 32'h2222_0002) begin
    found_s1 = 1;
   end
  end
  found_s3 = 0;
  for (k = 0; k + 3 < s3_n; k = k + 1) begin
   if (s3_st[k]   == 32'd496 && s3_port[k]   == 1 && s3_tok[k]   == 32'h1111_0001 &&
       s3_st[k+1] == 32'd504 && s3_port[k+1] == 1 && s3_tok[k+1] == 32'h1111_0001 &&
       s3_st[k+2] == 32'd512 && s3_port[k+2] == 0 && s3_tok[k+2] == 32'h2222_0002 &&
       s3_st[k+3] == 32'd520 && s3_port[k+3] == 0 && s3_tok[k+3] == 32'h2222_0002) begin
    found_s3 = 1;
   end
  end

  if (!found_s1 || !found_s3 || !s2_sent_while_drain_a || !saw_bb_after_swap || bb_a || bb_b || lost_a != 0 || lost_b != 0) begin
   $display("FAIL: s1=%0d s3=%0d s2_unblocked=%0d saw_bb=%0d bb=%0d/%0d lost=%0d/%0d",
    found_s1, found_s3, s2_sent_while_drain_a, saw_bb_after_swap, bb_a, bb_b, lost_a, lost_b);
   $fatal(1);
  end
  $display("PASS: bidirectional A<->B congested migration strictly in-order (496->504->512->520 on both), unchanged slot1 unblocked, deadlock-free, lost=0/0");
  $finish;
 end
endmodule
