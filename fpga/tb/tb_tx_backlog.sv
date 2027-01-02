// Two 100M ports; check RMII bytes, not only the internal queue counters.
// The stimulus holds a control request until it is actually granted.
// History is a 64-sample rolling ramp XORed with the physical channel ID.
`timescale 1ns/1ps
module tb_tx_backlog;
 reg clk=0, tick=0, bank=0, swap=0, wr=0, jam=0;
 reg [31:0] now=0, data=0;
 reg [6:0] addr=0;
 reg [1:0] tdm=0, delayed=0;
 wire [1:0] drain;
 wire [5:0] phys = now[5:0] + 6'd13;
 integer step, migrate, width, mode, span, block_from, block_to;
 integer control_a, control_b, inject, mixed, wrap, expect_loss, cut;
 integer next_st[0:1], seen[0:1], slots_at_start, holes, ctrl_done_count;
 reg [31:0] origin;
 always #10 clk=~clk;
 always @(posedge clk) begin
  tdm <= tdm + 1'b1;
  delayed <= tdm;
  swap <= tick && step==cut;
  if (tick && step==cut) bank <= 0;
 end

 genvar p;
 generate for(p=0;p<2;p=p+1) begin: port
  wire req,ctrlreq,ctrl_done;
  reg [5:0] idle=48;
  wire [2:0] phy;
  reg ctrl=0;
  wire [10:0] length=p==0 ? control_a[10:0] : control_b[10:0];
  wire avail=idle==48 && !phy[2] && !(p==0 && step>=block_from && step<block_to);
  wire grant=req && avail;
  wire cgrant=ctrlreq && !req && avail;
  wire [31:0] lost;
  wire [10:0] read_addr;
  reg [31:0] hist_data=0;
  wire [5:0] age=phys-read_addr[10:5];
  always @(posedge clk) begin
   if (phy[2]) idle<=0; else if(idle!=48) idle<=idle+1;
   if (tick && step==(p==0 ? inject : 513) && length!=0) ctrl<=1;
   if (cgrant) ctrl<=0;
   if (ctrl_done) ctrl_done_count=ctrl_done_count+1;
   hist_data <= (now-{26'd0,age}) ^ {3'd0,read_addr[4:0],24'd0};
  end
  tx_port #(.PORT(p)) dut(
   .clk(clk),.tx_en(1'b1),.st_jam(jam),.now(now),.phys_now(phys),
   .active_token(bank?32'd1:32'd2),.prev_token(32'd1),.peer_drain_busy(drain[1-p]),
   .drain_busy(drain[p]),.active_bank(bank),.swap_pulse(swap),.mac(48'd1),
   .tick(tick),.beat(1'b0),.beacon_en(1'b0),.beacon_vlan(1'b0),.beacon_port(1'b0),
   .beacon_sticky(1'b0),.act_armed(1'b0),.shadow_token(32'd2),.act_st(32'd512),
   .rate_dbl(1'b1),.rate_44k1(1'b0),.trans_state(32'd0),.trans_value(32'd0),
   .cfg_wr(wr),.cfg_addr(addr),.cfg_data(data),
   .hist_addr(read_addr),.hist_valid(delayed==p),.hist_data(hist_data),
   .ctrl(ctrl),.ctrl_req(ctrlreq),.ctrl_len(length),.ctrl_done(ctrl_done),
   .ctrl_patch_en(1'b0),.ctrl_patch_off(11'd0),.ctrl_data(8'd0),
   .arb_grant_sg(grant),.arb_grant_ctrl(cgrant),.tx(phy),.sg_req(req),.lost(lost));
  reg [7:0] bytes[0:1600];
  integer bits=0,i,sid,sz,n,st,idx;
  reg [31:0] tok,stamp,x,y;
  function automatic [31:0] word_at(input integer off);
   word_at={bytes[off+3],bytes[off+2],bytes[off+1],bytes[off]};
  endfunction
  always @(negedge clk) begin
   if (phy[2]) begin
    bytes[bits/8][bits%8+:2]=phy[1:0];
    bits=bits+2;
   end else if (bits!=0) begin
    if (bytes[20]==8'h89 && bytes[21]==8'h08) begin
     sid=bytes[54]; sz=bytes[52]; stamp=word_at(48); tok=word_at(36); st=stamp-origin;
     if (sid>1 || sz!=(sid==0?span:16)) $fatal(1,"bad header");
     n=sid==0?width:1;
     if (bits!=(8+48+4*n*sz+4)*8) $fatal(1,"bad frame length");
     if (st>=480) begin
      if (st!=next_st[sid]) begin
       if (st<next_st[sid] || !expect_loss) $fatal(1,"slot %0d expected %0d got %0d",sid,next_st[sid],st);
       holes=holes+(st-next_st[sid])/sz;
      end
      next_st[sid]=st+sz;
      seen[sid]=seen[sid]+1;
      if (tok!==(st<cut?32'd1:32'd2)) $fatal(1,"token mismatch st=%0d tok=%0d",st,tok);
      if (p!=(sid==1 || (migrate && st>=cut))) $fatal(1,"port mismatch st=%0d",st);
      if (sid==1 && st==512) slots_at_start=step;
      for(i=0;i<n*sz;i=i+1) begin
       x=word_at(56+4*i);
       y=(stamp-sz+i%sz)^((i/sz)<<24);
       if (x!==y) $fatal(1,"data st=%0d ch=%0d sample=%0d got=%h expected=%h",st,i/sz,i%sz,x,y);
      end
     end
    end
    bits=0;
   end
  end
 end endgenerate

 task write_cfg(input [6:0] a,input [31:0] v);
  begin
   @(negedge clk);data=v;addr=a;wr=1;
   @(negedge clk);wr=0;repeat(4) @(negedge clk);
  end
 endtask
 task setup(input integer b);
  integer j;
  begin
   write_cfg(0,width*16+1+mode*4+2*b);
   write_cfg(2,0);
   for(j=0;j<6;j=j+1) write_cfg(4+j,32'h03020100+j*32'h04040404);
   if(mixed) begin
    write_cfg(16,23);write_cfg(18,1);write_cfg(20,32'h03020100);
   end
  end
 endtask
 initial begin
  if(!$value$plusargs("move=%d",migrate))migrate=1;
  if(!$value$plusargs("width=%d",width))width=21;
  if(!$value$plusargs("mode=%d",mode))mode=0;
  if(!$value$plusargs("from=%d",block_from))block_from=0;
  if(!$value$plusargs("to=%d",block_to))block_to=0;
  if(!$value$plusargs("inject=%d",inject))inject=503;
  if(!$value$plusargs("a=%d",control_a))control_a=0;
  if(!$value$plusargs("b=%d",control_b))control_b=0;
  if(!$value$plusargs("mixed=%d",mixed))mixed=0;
  if(!$value$plusargs("wrap=%d",wrap))wrap=0;
  if(!$value$plusargs("loss=%d",expect_loss))expect_loss=0;
  if(!$value$plusargs("cut=%d",cut))cut=512;
  span=8<<mode; origin=wrap?32'hfffffe00:0;
  next_st[0]=480;next_st[1]=480;seen[0]=0;seen[1]=0;holes=0;ctrl_done_count=0;slots_at_start=9999;
  setup(0);@(negedge clk);bank=1;setup(migrate);
  for(step=416;step<=608;step=step+1)begin
   @(negedge clk);now=origin+step;tick=1;
   @(negedge clk);tick=0;
   repeat(519) @(negedge clk);
  end
  if (next_st[0]<608 || (mixed && next_st[1]<608)) $fatal(1,"incomplete");
  if (mixed && block_to==515 && slots_at_start>=515) $fatal(1,"unchanged mid blocked");
  if (drain!=0 || holes!=expect_loss || port[0].lost+port[1].lost!=expect_loss) $fatal(1,"holes=%0d losses=%0d,%0d drain=%b",holes,port[0].lost,port[1].lost,drain);
  if (ctrl_done_count!=((control_a>0)+(control_b>0))) $fatal(1,"control did not finish");
  $display("PASS fpp=%0d ch=%0d migrate=%0d ctrl=%0d/%0d holes=%0d unchanged=%0d",span,width,migrate,control_a,control_b,holes,slots_at_start);
  $finish;
 end
endmodule

