`timescale 1ns/1ps
`default_nettype none
module tb_diag;
    localparam integer WD=16, LCORR=64, N=70, METW=(2*WD+1+6+1+1)-16;
    reg clk=0, rst_n=0; always #5 clk=~clk;
    reg signed [WD-1:0] ix[0:N-1], qx[0:N-1];
    integer s; initial for(s=0;s<N;s=s+1) begin ix[s]=$random; qx[s]=$random; end

    // REF (F_FOLD=4), PIPE (F_FOLD=4), STREAM (F_FOLD=2)
    reg [2*WD-1:0] rt,pt,st_; reg rv,pv,sv; wire rr,pr_,sr_;
    wire [METW-1:0] rm,pm,sm; wire rmv,pmv,smv;
    integer ri=0,pi=0,sidx=0;
    preamble_corr        #(.WD(WD),.LCORR(LCORR),.F_FOLD(4)) uR(.clk(clk),.rst_n(rst_n),.s_axis_tdata(rt),.s_axis_tvalid(rv),.s_axis_tready(rr),.m_metric(rm),.m_valid(rmv));
    preamble_corr_pipe   #(.WD(WD),.LCORR(LCORR),.F_FOLD(4)) uP(.clk(clk),.rst_n(rst_n),.s_axis_tdata(pt),.s_axis_tvalid(pv),.s_axis_tready(pr_),.m_metric(pm),.m_valid(pmv));
    preamble_corr_stream #(.WD(WD),.LCORR(LCORR),.F_FOLD(2)) uS(.clk(clk),.rst_n(rst_n),.s_axis_tdata(st_),.s_axis_tvalid(sv),.s_axis_tready(sr_),.m_metric(sm),.m_valid(smv));

    always @(*) begin
        rv=(ri<N); rt={qx[ri<N?ri:0],ix[ri<N?ri:0]};
        pv=(pi<N); pt={qx[pi<N?pi:0],ix[pi<N?pi:0]};
        sv=(sidx<N); st_={qx[sidx<N?sidx:0],ix[sidx<N?sidx:0]};
    end
    integer rn=0,pn=0,sn=0;
    always @(posedge clk) if(rst_n) begin
        if(rv&&rr) ri<=ri+1; if(pv&&pr_) pi<=pi+1; if(sv&&sr_) sidx<=sidx+1;
        if(rmv) begin $display("REF  #%0d = %0d", rn, rm); rn<=rn+1; end
        if(pmv) begin $display("PIPE #%0d = %0d", pn, pm); pn<=pn+1; end
        if(smv) begin $display("STRM #%0d = %0d", sn, sm); sn<=sn+1; end
    end
    initial begin
        rst_n=0; repeat(20)@(posedge clk); rst_n=1;
        wait(ri>=N && pi>=N && sidx>=N);
        repeat(400)@(posedge clk);
        $display("COUNTS ref=%0d pipe=%0d strm=%0d (N=%0d, LCORR=%0d)", rn,pn,sn,N,LCORR);
        $finish;
    end
endmodule
`default_nettype wire
