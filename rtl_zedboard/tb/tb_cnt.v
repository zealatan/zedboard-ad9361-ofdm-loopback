// tb_cnt.v — print internal acc_cnt at each metric emit, for the original and the stream,
// to pinpoint the +1 metric. Small N around the warmup boundary.
`timescale 1ns/1ps
`default_nettype none
module tb_cnt;
    localparam integer WD=16, LCORR=64, N=68, METW=(2*WD+1+6+1+1)-16;
    reg clk=0, rst_n=0; always #5 clk=~clk;
    reg signed [WD-1:0] ix[0:N-1], qx[0:N-1];
    integer s; initial for(s=0;s<N;s=s+1) begin ix[s]=$random; qx[s]=$random; end

    reg [2*WD-1:0] rt, st_; reg rv, sv; wire rr, sr_;
    wire [METW-1:0] rm, sm; wire rmv, smv;
    integer ri=0, si=0;
    preamble_corr        #(.WD(WD),.LCORR(LCORR),.F_FOLD(4)) uR(.clk(clk),.rst_n(rst_n),.s_axis_tdata(rt),.s_axis_tvalid(rv),.s_axis_tready(rr),.m_metric(rm),.m_valid(rmv));
    preamble_corr_stream #(.WD(WD),.LCORR(LCORR),.F_FOLD(2)) uS(.clk(clk),.rst_n(rst_n),.s_axis_tdata(st_),.s_axis_tvalid(sv),.s_axis_tready(sr_),.m_metric(sm),.m_valid(smv));

    always @(*) begin
        rv=(ri<N); rt={qx[ri<N?ri:0],ix[ri<N?ri:0]};
        sv=(si<N); st_={qx[si<N?si:0],ix[si<N?si:0]};
    end
    integer rn=0, sn=0;
    always @(posedge clk) if(rst_n) begin
        if(rv&&rr) ri<=ri+1;
        if(sv&&sr_) si<=si+1;
        if(rmv) begin $display("REF  emit #%0d  acc_cnt=%0d  metric=%0d", rn, uR.acc_cnt, rm); rn<=rn+1; end
        if(smv) begin $display("STRM emit #%0d  acc_cnt=%0d  metric=%0d", sn, uS.acc_cnt, sm); sn<=sn+1; end
    end
    initial begin
        rst_n=0; repeat(20)@(posedge clk); rst_n=1;
        wait(ri>=N && si>=N); repeat(300)@(posedge clk);
        $display("TOTAL ref=%0d strm=%0d (N=%0d, LCORR=%0d, golden K=N-L+1=%0d)", rn, sn, N, LCORR, N-LCORR+1);
        $finish;
    end
endmodule
`default_nettype wire
