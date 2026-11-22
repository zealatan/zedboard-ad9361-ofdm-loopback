`timescale 1ns/1ps
`default_nettype none
module tb_ssr_tput;
  localparam integer WD=16,LCORR=64,L=2,MET_W=25,NB=1000;
  reg clk=0,rst_n=0; always #5 clk=~clk;
  wire tr; wire [L*MET_W-1:0] mm; wire [L-1:0] mv;
  preamble_corr_ssr #(.WD(WD),.LCORR(LCORR),.L(L)) uT(.clk(clk),.rst_n(rst_n),
    .s_axis_tdata(64'h0003000100040002),.s_axis_tvalid(rst_n),.s_axis_tready(tr),.m_metric(mm),.m_valid(mv));
  integer cyc=0, accs=0;
  always @(posedge clk) if(rst_n) begin cyc<=cyc+1; if(tr) accs<=accs+1; if(cyc>=NB) begin
    $display("SSR_TPUT accepts(beats)=%0d cycles=%0d  tready_duty=%0d/%0d  samples/clk=%0.3f",
             accs, cyc, accs, cyc, (accs*1.0*L)/cyc); $finish; end end
  initial begin rst_n=0; repeat(20)@(posedge clk); rst_n=1; end
endmodule
`default_nettype wire
