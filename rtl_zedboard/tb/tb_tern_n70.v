`timescale 1ns/1ps
`default_nettype none
module tb_tern_n70 #(parameter integer L=2, parameter integer NB=35, parameter integer K=7) ();
  localparam integer WD=16,LCORR=64,MET_W=25,P=74304;
  reg clk=0,rst_n=0; always #5 clk=~clk;
  reg [L*2*WD-1:0] beat[0:NB-1]; initial $readmemh("tb/tern_in.hex",beat);
  reg [63:0] gold[0:K-1]; initial $readmemh("tb/tern_gold.hex",gold);
  reg [L*2*WD-1:0] td; reg tv; wire tr; wire [L*MET_W-1:0] mm; wire [L-1:0] mv;
  wire [16:0] mstart; wire lock; integer i=0;
  corr_top_tern #(.WD(WD),.LCORR(LCORR),.L(L),.P(P)) uT(.clk(clk),.rst_n(rst_n),
    .s_axis_tdata(td),.s_axis_tvalid(tv),.s_axis_tready(tr),.m_metric(mm),.m_valid(mv),.m_start(mstart),.lock(lock));
  always @(*) begin tv=rst_n && (i<NB); td=beat[i<NB?i:0]; end
  reg [MET_W-1:0] got[0:K+10]; integer ng=0;
  always @(posedge clk) if(rst_n) begin
    if(tv&&tr) i<=i+1;
    if(mv[0]) begin got[ng]<=mm[0*MET_W+:MET_W]; ng<=ng+1; end
    if(L>1) if(mv[1]) begin got[ng+(mv[0]?1:0)]<=mm[1*MET_W+:MET_W]; ng<=ng+(mv[0]?1:0)+1; end
  end
  integer x,mism; reg [MET_W-1:0] g;
  initial begin rst_n=0; repeat(20)@(posedge clk); rst_n=1; wait(i>=NB); repeat(60)@(posedge clk);
    mism=0; for(x=0;x<K;x=x+1) begin g=gold[x][MET_W-1:0]; if(got[x]!==g) mism=mism+1; end
    $display("TERN_N70 L=%0d count=%0d expect=%0d mism=%0d  %s", L, ng, K, mism, (ng==K&&mism==0)?"PASS":"FAIL");
    $finish; end
endmodule
`default_nettype wire
