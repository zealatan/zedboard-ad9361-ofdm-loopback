`timescale 1ns/1ps
`default_nettype none
module tb_gold;
  localparam integer WD=16, LCORR=64, N=70, METW=(2*WD+1+6+1+1)-16;
  reg clk=0,rst_n=0; always #5 clk=~clk;
  reg [2*WD-1:0] cap[0:N-1]; initial $readmemh("tb/dbg_in.hex",cap);
  reg [2*WD-1:0] rt,st_; reg rv,sv; wire rr,sr_; wire [METW-1:0] rm,sm; wire rmv,smv;
  integer ri=0,si=0;
  preamble_corr        #(.WD(WD),.LCORR(LCORR),.F_FOLD(4)) uR(.clk(clk),.rst_n(rst_n),.s_axis_tdata(rt),.s_axis_tvalid(rv),.s_axis_tready(rr),.m_metric(rm),.m_valid(rmv));
  preamble_corr_stream #(.WD(WD),.LCORR(LCORR),.F_FOLD(2)) uS(.clk(clk),.rst_n(rst_n),.s_axis_tdata(st_),.s_axis_tvalid(sv),.s_axis_tready(sr_),.m_metric(sm),.m_valid(smv));
  always @(*) begin rv=(ri<N); rt=cap[ri<N?ri:0]; sv=(si<N); st_=cap[si<N?si:0]; end
  integer rn=0,sn=0;
  always @(posedge clk) if(rst_n) begin
    if(rv&&rr) ri<=ri+1; if(sv&&sr_) si<=si+1;
    if(rmv) begin $display("REF  #%0d = %0d", rn, rm); rn<=rn+1; end
    if(smv) begin $display("STRM #%0d = %0d", sn, sm); sn<=sn+1; end
  end
  initial begin rst_n=0; repeat(20)@(posedge clk); rst_n=1; wait(ri>=N&&si>=N); repeat(300)@(posedge clk);
    $display("TOTAL ref=%0d strm=%0d   GOLDEN=[53,38,13,64,34,38,77] K=7", rn,sn); $finish; end
endmodule
`default_nettype wire
