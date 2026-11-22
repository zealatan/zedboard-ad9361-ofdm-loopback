`timescale 1ns/1ps
`default_nettype none
module tb_ssr;
  localparam integer WD=16, LCORR=64, L=2, MET_W=25, NB=35, K=7;
  reg clk=0,rst_n=0; always #5 clk=~clk;
  reg [L*2*WD-1:0] beat [0:NB-1]; initial $readmemh("tb/ssr70.hex",beat);
  reg [63:0] gold [0:K-1]; initial $readmemh("tb/ssr70_gold.hex",gold); // loaded as hex
  reg [L*2*WD-1:0] td; reg tv; wire tr;
  wire [L*MET_W-1:0] mm; wire [L-1:0] mv;
  integer i=0;
  preamble_corr_ssr #(.WD(WD),.LCORR(LCORR),.L(L)) uT(
    .clk(clk),.rst_n(rst_n),.s_axis_tdata(td),.s_axis_tvalid(tv),.s_axis_tready(tr),
    .m_metric(mm),.m_valid(mv));
  always @(*) begin tv=rst_n && (i<NB); td=beat[i<NB?i:0]; end
  // collect interleaved stream: each clock push lane0 then lane1 when valid
  reg [MET_W-1:0] got [0:K+10];
  integer ng=0;
  always @(posedge clk) if(rst_n) begin
    if(tv&&tr) i<=i+1;
    if(mv[0]) begin got[ng]<=mm[0*MET_W +: MET_W]; ng<=ng+1; end
    if(mv[1]) begin got[ng + (mv[0]?1:0)]<=mm[1*MET_W +: MET_W]; ng<=ng + (mv[0]?1:0) + 1; end
  end
  integer x, mism; reg [MET_W-1:0] g;
  initial begin rst_n=0; repeat(20)@(posedge clk); rst_n=1; wait(i>=NB); repeat(60)@(posedge clk);
    mism=0;
    $write("SSR interleaved got[0:%0d]=", K-1);
    for(x=0;x<K;x=x+1) $write("%0d ", got[x]);
    $write("\nGOLDEN             =");
    for(x=0;x<K;x=x+1) begin g=gold[x][MET_W-1:0]; $write("%0d ", g); if(got[x]!==g) mism=mism+1; end
    $write("\n");
    $display("SSR_N70 count got=%0d expect=%0d  mismatches=%0d  %s", ng, K, mism, (ng==K&&mism==0)?"PASS":"FAIL");
    $finish; end
endmodule
`default_nettype wire
