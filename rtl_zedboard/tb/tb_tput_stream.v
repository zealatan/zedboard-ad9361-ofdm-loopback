// tb_tput.v — measure sustained throughput (initiation interval) of the correlator.
// Drives s_axis_tvalid=1 CONTINUOUSLY (never deasserts) and counts, in steady state,
// how many clock cycles pass per ACCEPTED sample (II). Reports tready duty cycle and
// whether any back-pressure occurs. Runs both the original and pipelined cores.
`timescale 1ns/1ps
`default_nettype none
module tb_tput_stream;
    localparam integer WD    = 16;
    localparam integer LCORR = 64;
    localparam integer F_FOLD= 4;
    localparam integer N     = 400;           // samples to accept for the measurement
    localparam integer METW  = (2*WD+1+6+1+1) - 16;

    reg clk = 0, rst_n = 0;
    always #5 clk = ~clk;

    reg [2*WD-1:0] tdata;
    initial tdata = 32'h00030001;             // arbitrary nonzero constant sample

    // ---- REF ----
    wire r_tready; wire [METW-1:0] r_met; wire r_mv;
    preamble_corr      #(.WD(WD),.LCORR(LCORR),.F_FOLD(F_FOLD)) u_ref (
        .clk(clk),.rst_n(rst_n),.s_axis_tdata(tdata),.s_axis_tvalid(1'b1),
        .s_axis_tready(r_tready),.m_metric(r_met),.m_valid(r_mv));
    // ---- PIPE ----
    wire p_tready; wire [METW-1:0] p_met; wire p_mv;
    preamble_corr_stream #(.WD(WD),.LCORR(LCORR),.F_FOLD(2)) u_pipe (
        .clk(clk),.rst_n(rst_n),.s_axis_tdata(tdata),.s_axis_tvalid(1'b1),
        .s_axis_tready(p_tready),.m_metric(p_met),.m_valid(p_mv));

    integer r_acc=0, p_acc=0;                  // accepted-sample counters
    integer r_cyc0=-1, r_cycN=-1, p_cyc0=-1, p_cycN=-1;
    integer r_ready_hi=0, p_ready_hi=0;        // cycles tready==1
    integer r_consec_max=0, p_consec_max=0;    // longest run of consecutive accepts
    integer r_consec=0, p_consec=0;
    integer cyc=0;

    always @(posedge clk) if (rst_n) begin
        cyc <= cyc + 1;
        if (r_tready) r_ready_hi <= r_ready_hi + 1;
        if (p_tready) p_ready_hi <= p_ready_hi + 1;
        // REF accept (tvalid always 1 => accept == tready)
        if (r_tready) begin
            if (r_acc==0) r_cyc0 <= cyc;
            r_acc <= r_acc + 1;
            if (r_acc==N-1) r_cycN <= cyc;
            r_consec <= r_consec + 1;
            if (r_consec+1 > r_consec_max) r_consec_max <= r_consec+1;
        end else r_consec <= 0;
        // PIPE accept
        if (p_tready) begin
            if (p_acc==0) p_cyc0 <= cyc;
            p_acc <= p_acc + 1;
            if (p_acc==N-1) p_cycN <= cyc;
            p_consec <= p_consec + 1;
            if (p_consec+1 > p_consec_max) p_consec_max <= p_consec+1;
        end else p_consec <= 0;
    end

    initial begin
        rst_n = 0; repeat (20) @(posedge clk); rst_n = 1;
        wait (r_acc>=N && p_acc>=N);
        repeat (5) @(posedge clk);
        $display("==== THROUGHPUT (valid held high, %0d samples) ====", N);
        $display("REF : %0d cycles for %0d samples -> II=%0.3f cyc/sample  (tready duty=%0d/%0d, max consecutive accepts=%0d)",
                 r_cycN-r_cyc0, N-1, (r_cycN-r_cyc0)*1.0/(N-1), r_ready_hi, cyc, r_consec_max);
        $display("PIPE: %0d cycles for %0d samples -> II=%0.3f cyc/sample  (tready duty=%0d/%0d, max consecutive accepts=%0d)",
                 p_cycN-p_cyc0, N-1, (p_cycN-p_cyc0)*1.0/(N-1), p_ready_hi, cyc, p_consec_max);
        // sustained MSPS at the measured/relevant clocks
        $display("SUSTAIN: REF  @15.9MHz  = %0.2f MSPS", 15.9 /((r_cycN-r_cyc0)*1.0/(N-1)));
        $display("SUSTAIN: STREAM @123MHz = %0.2f MSPS  (need 30.72)", 123.0/((p_cycN-p_cyc0)*1.0/(N-1)));
        $display("SUSTAIN: PIPE @140MHz   = %0.2f MSPS  (need 30.72)", 140.0/((p_cycN-p_cyc0)*1.0/(N-1)));
        $finish;
    end
endmodule
`default_nettype wire
