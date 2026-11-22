`timescale 1ns/1ps
`default_nettype none
module tb_ctii;
  localparam integer WD=16,LCORR=64,P=74304,MET_W=25,IDX_W=17,N=2000;
  reg clk=0,rst_n=0; always #5 clk=~clk;
  wire tr; wire [MET_W-1:0] mm; wire mvld; wire [IDX_W-1:0] ms; wire lock;
  corr_top_stream #(.WD(WD),.LCORR(LCORR),.F_FOLD(2),.P(P)) uT(
    .clk(clk),.rst_n(rst_n),.s_axis_tdata(32'h00030001),.s_axis_tvalid(1'b1),.s_axis_tready(tr),
    .m_metric(mm),.m_valid(mvld),.m_start(ms),.lock(lock));
  integer acc=0,rdy=0,cyc=0,cmax=0,cc=0,c0=-1,cN=-1;
  always @(posedge clk) if(rst_n) begin
    cyc<=cyc+1; if(tr) rdy<=rdy+1;
    if(tr) begin if(acc==0)c0<=cyc; acc<=acc+1; if(acc==N-1)cN<=cyc; cc<=cc+1; if(cc+1>cmax)cmax<=cc+1; end else cc<=0;
  end
  initial begin rst_n=0; repeat(20)@(posedge clk); rst_n=1; wait(acc>=N); repeat(5)@(posedge clk);
    $display("CTII full-chain II=%0.3f cyc/sample  tready_duty=%0d/%0d  max_consec=%0d", (cN-c0)*1.0/(N-1),rdy,cyc,cmax);
    $finish; end
endmodule
`default_nettype wire
