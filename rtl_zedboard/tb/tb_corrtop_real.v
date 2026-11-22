`timescale 1ns/1ps
`default_nettype none
module tb_corrtop_real;
  localparam integer WD=16, LCORR=64, N=294912, P=74304;
  // corr_top MET_W/IDX_W derived same as DUT
  localparam integer MET_W=25, IDX_W=17;
  reg clk=0,rst_n=0; always #5 clk=~clk;
  reg [2*WD-1:0] cap[0:N-1]; initial $readmemh("tb/cap.hex",cap);
  reg [2*WD-1:0] td; reg tv; wire tr;
  wire [MET_W-1:0] mm; wire mvld; wire [IDX_W-1:0] mstart; wire lock;
  integer i=0;
  corr_top #(.WD(WD),.LCORR(LCORR),.F_FOLD(4),.P(P)) uT(
    .clk(clk),.rst_n(rst_n),.s_axis_tdata(td),.s_axis_tvalid(tv),.s_axis_tready(tr),
    .m_metric(mm),.m_valid(mvld),.m_start(mstart),.lock(lock));
  always @(*) begin tv=(i<N); td=cap[i<N?i:0]; end
  integer last_ms=-1, locks=0;
  always @(posedge clk) if(rst_n) begin
    if(tv&&tr) i<=i+1;
    if(lock) begin last_ms<=mstart; locks<=locks+1; end
  end
  initial begin rst_n=0; repeat(20)@(posedge clk); rst_n=1; wait(i>=N); repeat(2000)@(posedge clk);
    $display("ORIG corr_top: last m_start=%0d  lock_count=%0d  (GOLDEN=44097)  %s",
             last_ms, locks, (last_ms==44097)?"PASS":"FAIL");
    $finish; end
endmodule
`default_nettype wire
