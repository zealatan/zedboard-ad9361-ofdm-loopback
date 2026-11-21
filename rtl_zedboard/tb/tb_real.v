// tb_real.v — gate (1) definitive: feed the real framed capture (tb/cap.hex, 74304
// samples) to the original and the streaming correlator, take argmax of each metric
// stream, and compute m_start = (argmax - TAP_OFFSET) mod P. Golden says 44097.
`timescale 1ns/1ps
`default_nettype none
module tb_real;
    localparam integer WD=16, LCORR=64, N=294912, METW=(2*WD+1+6+1+1)-16;
    localparam integer P=74304, TAP_OFFSET=41;
    reg clk=0, rst_n=0; always #5 clk=~clk;

    reg [2*WD-1:0] cap [0:N-1];
    initial $readmemh("tb/cap.hex", cap);

    // REF (original, F_FOLD=4) and STREAM (F_FOLD=2)
    reg [2*WD-1:0] rt, st_; reg rv, sv; wire rr, sr_;
    wire [METW-1:0] rm, sm; wire rmv, smv;
    integer ri=0, si=0;
    preamble_corr        #(.WD(WD),.LCORR(LCORR),.F_FOLD(4)) uR(
        .clk(clk),.rst_n(rst_n),.s_axis_tdata(rt),.s_axis_tvalid(rv),.s_axis_tready(rr),.m_metric(rm),.m_valid(rmv));
    preamble_corr_stream #(.WD(WD),.LCORR(LCORR),.F_FOLD(2)) uS(
        .clk(clk),.rst_n(rst_n),.s_axis_tdata(st_),.s_axis_tvalid(sv),.s_axis_tready(sr_),.m_metric(sm),.m_valid(smv));

    always @(*) begin
        rv=(ri<N); rt=cap[ri<N?ri:0];
        sv=(si<N); st_=cap[si<N?si:0];
    end

    // streaming argmax per DUT
    integer rk=0, sk=0;                          // metric index (0-based)
    integer r_arg=-1, s_arg=-1;
    reg [METW-1:0] r_max=0, s_max=0;
    integer r_first=1, s_first=1;

    always @(posedge clk) if (rst_n) begin
        if (rv&&rr) ri<=ri+1;
        if (sv&&sr_) si<=si+1;
        if (rmv) begin
            if (r_first || rm > r_max) begin r_max<=rm; r_arg<=rk; r_first<=0; end
            rk<=rk+1;
        end
        if (smv) begin
            if (s_first || sm > s_max) begin s_max<=sm; s_arg<=sk; s_first<=0; end
            sk<=sk+1;
        end
    end

    integer r_ms, s_ms;
    initial begin
        rst_n=0; repeat(20)@(posedge clk); rst_n=1;
        wait(ri>=N && si>=N);
        repeat(2000)@(posedge clk);              // drain both pipelines
        r_ms = ((r_arg - TAP_OFFSET) % P + P) % P;
        s_ms = ((s_arg - TAP_OFFSET) % P + P) % P;
        $display("REF   : metrics=%0d  argmax_idx=%0d  max=%0d  m_start=%0d", rk, r_arg, r_max, r_ms);
        $display("STREAM: metrics=%0d  argmax_idx=%0d  max=%0d  m_start=%0d", sk, s_arg, s_max, s_ms);
        $display("GOLDEN m_start = 44097");
        $display("REF   %s", (r_ms==44097)?"PASS":"FAIL");
        $display("STREAM %s", (s_ms==44097)?"PASS":"FAIL");
        $finish;
    end
endmodule
`default_nettype wire
