`timescale 1ns/1ps
`default_nettype none
module tb_tern_ms #(parameter integer L=2, parameter integer NB=4100, parameter integer PT=8000) ();
  localparam integer WD=16,LCORR=64,MET_W=25;
  localparam integer IDXW=$clog2(PT);
  reg clk=0,rst_n=0; always #5 clk=~clk;
  reg [L*2*WD-1:0] beat[0:NB-1]; initial $readmemh("tb/tern_in.hex",beat);
  reg [L*2*WD-1:0] td; reg tv; wire tr; wire [L*MET_W-1:0] mm; wire [L-1:0] mv;
  wire [IDXW-1:0] mstart; wire lock; integer i=0;
  corr_top_tern #(.WD(WD),.LCORR(LCORR),.L(L),.P(PT)) uT(.clk(clk),.rst_n(rst_n),
    .s_axis_tdata(td),.s_axis_tvalid(tv),.s_axis_tready(tr),.m_metric(mm),.m_valid(mv),.m_start(mstart),.lock(lock));
  always @(*) begin tv=rst_n && (i<NB); td=beat[i<NB?i:0]; end
  integer last_ms=-1, lk=0;
  always @(posedge clk) if(rst_n) begin if(tv&&tr) i<=i+1; if(lock) begin last_ms<=mstart; lk<=1; end end
  initial begin rst_n=0; repeat(20)@(posedge clk); rst_n=1; wait(i>=NB); repeat(60)@(posedge clk);
    $display("TERN_MS L=%0d m_start=%0d lock=%0d (EXP=5003) %s", L, last_ms, lk, (last_ms==5003&&lk)?"PASS":"FAIL");
    $finish; end
endmodule
`default_nettype wire
