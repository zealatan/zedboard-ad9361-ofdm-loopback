`timescale 1ns/1ps
`default_nettype none
module tb_ssr_ms #(parameter integer NB=25000, parameter integer NG=8000) ();
  localparam integer WD=16,LCORR=64,L=2,MET_W=25,P=74304,TAP_OFFSET=41;
  reg clk=0,rst_n=0; always #5 clk=~clk;
  reg [L*2*WD-1:0] beat[0:NB-1]; initial $readmemh("tb/ssr_in.hex",beat);
  reg [63:0] gold[0:NG-1]; integer ngold; initial begin for(ngold=0;ngold<NG;ngold=ngold+1) gold[ngold]=64'hx; $readmemh("tb/ssr_gold.hex",gold); end
  reg [L*2*WD-1:0] td; reg tv; wire tr; wire [L*MET_W-1:0] mm; wire [L-1:0] mv;
  integer i=0;
  preamble_corr_ssr #(.WD(WD),.LCORR(LCORR),.L(L)) uT(.clk(clk),.rst_n(rst_n),.s_axis_tdata(td),.s_axis_tvalid(tv),.s_axis_tready(tr),.m_metric(mm),.m_valid(mv));
  always @(*) begin tv=rst_n && (i<NB); td=beat[i<NB?i:0]; end
  integer ng=0, mism=0, first=-1; reg [MET_W-1:0] amax; integer aidx; reg started;
  task chk(input [MET_W-1:0] v); begin
    if(ng<NG && gold[ng]!==64'hx) if(v!==gold[ng][MET_W-1:0]) begin if(first<0)first=ng; mism=mism+1; end
    if(!started || v>amax) begin amax=v; aidx=ng; started=1; end
    ng=ng+1;
  end endtask
  always @(posedge clk) if(rst_n) begin
    if(tv&&tr) i<=i+1;
    if(mv[0]) chk(mm[0*MET_W+:MET_W]);
    if(mv[1]) chk(mm[1*MET_W+:MET_W]);
  end
  integer ms;
  initial begin started=0; rst_n=0; repeat(20)@(posedge clk); rst_n=1; wait(i>=NB); repeat(80)@(posedge clk);
    ms=((aidx-TAP_OFFSET)%P+P)%P;
    $display("SSR_MS metrics=%0d  argmax_idx=%0d max=%0d m_start=%0d  prefix_mism=%0d(first@%0d)", ng, aidx, amax, ms, mism, first);
    $finish; end
endmodule
`default_nettype wire
