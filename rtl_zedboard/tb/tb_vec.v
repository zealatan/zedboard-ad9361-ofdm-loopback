`timescale 1ns/1ps
`default_nettype none
module tb_vec;
  localparam integer WD=16, LCORR=64, P=74304, MET_W=25, IDX_W=17, TAP_OFFSET=41, MAXN=7000;
  localparam integer N=6000;
  reg clk=0,rst_n=0; always #5 clk=~clk;
  reg [2*WD-1:0] cap[0:MAXN-1]; initial $readmemh("tb/vec.hex",cap);
  reg [2*WD-1:0] td; reg tv; wire tr;
  wire [MET_W-1:0] mm; wire mvld; wire [IDX_W-1:0] mstart; wire lock;
  integer i=0;
  corr_top_stream #(.WD(WD),.LCORR(LCORR),.F_FOLD(2),.P(P)) uT(
    .clk(clk),.rst_n(rst_n),.s_axis_tdata(td),.s_axis_tvalid(tv),.s_axis_tready(tr),
    .m_metric(mm),.m_valid(mvld),.m_start(mstart),.lock(lock));
  always @(*) begin tv=(i<N); td=cap[i<N?i:0]; end
  always @(posedge clk) if(rst_n) if(tv&&tr) i<=i+1;
  integer ms;
  initial begin rst_n=0; repeat(20)@(posedge clk); rst_n=1; wait(i>=N); repeat(60)@(posedge clk);
    ms=((uT.u_peak.pk_idx - TAP_OFFSET)%P + P)%P;
    $display("VEC m_start=%0d  pk_idx=%0d pk_m=%0d", ms, uT.u_peak.pk_idx, uT.u_peak.pk_m);
    $finish; end
endmodule
`default_nettype wire
