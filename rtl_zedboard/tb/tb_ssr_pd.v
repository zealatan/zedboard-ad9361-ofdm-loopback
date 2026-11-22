`timescale 1ns/1ps
`default_nettype none
// 2-phase: (1) run SSR, collect interleaved metrics; (2) replay into the UNCHANGED scalar
// peak_detector at 1/clock. P_TEST sized to the collected length so one period boundary
// commits. Demonstrates the SSR output locks the existing peak_detector. HW L-wide peak
// tree = TODO (out of scope).
module tb_ssr_pd #(parameter integer NB=4000, parameter integer PT=7936, parameter integer EXP=5003) ();
  localparam integer WD=16,LCORR=64,L=2,MET_W=25;
  reg clk=0,rst_n=0; always #5 clk=~clk;
  reg [L*2*WD-1:0] beat[0:NB-1]; initial $readmemh("tb/ssr_in.hex",beat);
  reg [L*2*WD-1:0] td; reg tv; wire tr; wire [L*MET_W-1:0] mm; wire [L-1:0] mv;
  integer i=0;
  preamble_corr_ssr #(.WD(WD),.LCORR(LCORR),.L(L)) uT(.clk(clk),.rst_n(rst_n),.s_axis_tdata(td),.s_axis_tvalid(tv),.s_axis_tready(tr),.m_metric(mm),.m_valid(mv));
  always @(*) begin tv=rst_n && (i<NB); td=beat[i<NB?i:0]; end
  reg [MET_W-1:0] buf_[0:9000]; integer ng=0;
  reg phase=0, pd_rst=0, pd_v=0; reg [MET_W-1:0] pd_m; integer j=0;
  task push(input [MET_W-1:0] v); begin buf_[ng]=v; ng=ng+1; end endtask
  always @(posedge clk) if(rst_n && phase==0) begin
    if(tv&&tr) i<=i+1;
    if(mv[0]) push(mm[0*MET_W+:MET_W]);
    if(mv[1]) push(mm[1*MET_W+:MET_W]);
  end
  localparam integer IDXW=$clog2(PT);
  wire [IDXW-1:0] pd_start; wire pd_lock;
  peak_detector #(.MET_W(MET_W),.P(PT),.TAP_OFFSET(41),.K_FLOOR(9),.THRESHOLD(4)) PD(
    .clk(clk),.rst_n(pd_rst),.m_metric(pd_m),.m_valid(pd_v),.m_start(pd_start),.lock(pd_lock));
  integer last_ms=-1, lk=0;
  always @(posedge clk) if(phase==1) begin
    if(j<ng) begin pd_v<=1; pd_m<=buf_[j]; j<=j+1; end else pd_v<=0;
    if(pd_lock) begin last_ms<=pd_start; lk<=1; end
  end
  initial begin rst_n=0; repeat(20)@(posedge clk); rst_n=1;
    wait(i>=NB); repeat(80)@(posedge clk);          // phase1 done, metrics collected
    pd_rst=0; @(posedge clk); pd_rst=1; phase=1;      // start phase2
    wait(j>=ng); repeat(20)@(posedge clk);
    $display("SSR_PD collected=%0d  peak_detector m_start=%0d lock=%0d  (EXP=%0d) %s",
             ng, last_ms, lk, EXP, (last_ms==EXP && lk==1)?"PASS":"FAIL");
    $finish; end
endmodule
`default_nettype wire
