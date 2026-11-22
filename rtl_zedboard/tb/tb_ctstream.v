`timescale 1ns/1ps
`default_nettype none
module tb_ctstream;
  localparam integer WD=16, LCORR=64, N=45000, P=74304, MET_W=25, IDX_W=17, TAP_OFFSET=41;
  reg clk=0,rst_n=0; always #5 clk=~clk;
  reg [2*WD-1:0] cap[0:N-1]; initial $readmemh("tb/cap.hex",cap);
  reg [2*WD-1:0] td; reg tv; wire tr;
  wire [MET_W-1:0] mm; wire mvld; wire [IDX_W-1:0] mstart; wire lock;
  integer i=0;
  corr_top_stream #(.WD(WD),.LCORR(LCORR),.F_FOLD(2),.P(P)) uT(
    .clk(clk),.rst_n(rst_n),.s_axis_tdata(td),.s_axis_tvalid(tv),.s_axis_tready(tr),
    .m_metric(mm),.m_valid(mvld),.m_start(mstart),.lock(lock));
  always @(*) begin tv=(i<N); td=cap[i<N?i:0]; end
  // II tracking
  integer acc=0,rdy=0,cyc=0,cmax=0,cc=0,c0=-1,cN=-1;
  always @(posedge clk) if(rst_n) begin
    cyc<=cyc+1; if(tr) rdy<=rdy+1;
    if(tv&&tr) begin if(acc==0)c0<=cyc; acc<=acc+1; if(acc==N-1)cN<=cyc; cc<=cc+1; if(cc+1>cmax)cmax<=cc+1; end
    else cc<=0;
  end
  integer pk_idx_v, ms;
  initial begin rst_n=0; repeat(20)@(posedge clk); rst_n=1; wait(i>=N); repeat(60)@(posedge clk);
    pk_idx_v = uT.u_peak.pk_idx;                 // running argmax within period 0
    ms = ((pk_idx_v - TAP_OFFSET) % P + P) % P;
    $display("CTSTREAM running pk_idx=%0d pk_m=%0d -> m_start=%0d  (GOLDEN=44097) %s",
             pk_idx_v, uT.u_peak.pk_m, ms, (ms==44097)?"PASS":"FAIL");
    $display("CTSTREAM II=%0.3f cyc/sample tready_duty=%0d/%0d max_consec=%0d", (cN-c0)*1.0/(N-1), rdy, cyc, cmax);
    $finish; end
endmodule
`default_nettype wire
