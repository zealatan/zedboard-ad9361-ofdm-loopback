// tb_equiv.v — equivalence check: preamble_corr (REF, golden-verified @d320cf8)
// vs preamble_corr_stream (pipelined). Same input sample stream fed to each at its
// OWN tready pace; the m_metric value streams must match element-for-element.
// Proves pipelined == golden transitively, with no external golden/python needed.
`timescale 1ns/1ps
`default_nettype none
module tb_equiv_stream;
    localparam integer WD    = 16;
    localparam integer LCORR = 64;
    localparam integer F_FOLD= 4;
    localparam integer N     = 1200;          // input samples
    localparam integer METW  = (2*WD+1+6+1+1) - 16;   // MET_W for LCORR=64

    reg clk = 0, rst_n = 0;
    always #5 clk = ~clk;                      // 100 MHz

    // input sample memory (random, deterministic)
    reg signed [WD-1:0] ix [0:N-1];
    reg signed [WD-1:0] qx [0:N-1];
    integer s;
    initial begin
        for (s = 0; s < N; s = s + 1) begin
            ix[s] = $random;                   // low 16 bits, signed
            qx[s] = $random;
        end
    end

    // ---- REF instance ----
    reg  [2*WD-1:0] r_tdata; reg r_tvalid; wire r_tready;
    wire [METW-1:0] r_met;   wire r_mv;
    integer ri = 0;
    preamble_corr #(.WD(WD),.LCORR(LCORR),.F_FOLD(F_FOLD)) u_ref (
        .clk(clk),.rst_n(rst_n),.s_axis_tdata(r_tdata),.s_axis_tvalid(r_tvalid),
        .s_axis_tready(r_tready),.m_metric(r_met),.m_valid(r_mv));

    // ---- PIPE instance ----
    reg  [2*WD-1:0] p_tdata; reg p_tvalid; wire p_tready;
    wire [METW-1:0] p_met;   wire p_mv;
    integer pi = 0;
    preamble_corr_stream #(.WD(WD),.LCORR(LCORR),.F_FOLD(2)) u_pipe (
        .clk(clk),.rst_n(rst_n),.s_axis_tdata(p_tdata),.s_axis_tvalid(p_tvalid),
        .s_axis_tready(p_tready),.m_metric(p_met),.m_valid(p_mv));

    // drive tdata/tvalid combinationally from each index
    always @(*) begin
        r_tvalid = (ri < N);
        r_tdata  = { qx[ri < N ? ri : 0][WD-1:0], ix[ri < N ? ri : 0][WD-1:0] };
        p_tvalid = (pi < N);
        p_tdata  = { qx[pi < N ? pi : 0][WD-1:0], ix[pi < N ? pi : 0][WD-1:0] };
    end

    // collect metric streams
    reg [METW-1:0] r_stream [0:N-1];
    reg [METW-1:0] p_stream [0:N-1];
    integer rn = 0, pn = 0;

    always @(posedge clk) if (rst_n) begin
        if (r_tvalid && r_tready) ri <= ri + 1;
        if (p_tvalid && p_tready) pi <= pi + 1;
        if (r_mv) begin r_stream[rn] <= r_met; rn <= rn + 1; end
        if (p_mv) begin p_stream[pn] <= p_met; pn <= pn + 1; end
    end

    // run + compare
    integer k, mism, first, guard;
    initial begin
        rst_n = 0;
        repeat (20) @(posedge clk);
        rst_n = 1;
        // feed until BOTH have accepted all N samples
        guard = 0;
        while (!((ri >= N) && (pi >= N))) begin
            @(posedge clk);
            guard = guard + 1;
            if (guard > N*40) begin
                $display("TIMEOUT guard=%0d ri=%0d pi=%0d rn=%0d pn=%0d", guard, ri, pi, rn, pn);
                $finish;
            end
        end
        // deterministic, generous drain so both pipelines fully flush
        repeat (500) @(posedge clk);
        $display("TAIL ref last3 = %0d %0d %0d", r_stream[rn-3], r_stream[rn-2], r_stream[rn-1]);
        $display("TAIL pipe last3 = %0d %0d %0d", p_stream[pn-3], p_stream[pn-2], p_stream[pn-1]);

        $display("EQUIV_COUNTS ref_metrics=%0d pipe_metrics=%0d expect=%0d", rn, pn, N-LCORR+1);
        mism = 0; first = -1;
        for (k = 0; k < (rn < pn ? rn : pn); k = k + 1) begin
            if (r_stream[k] !== p_stream[k]) begin
                if (first < 0) first = k;
                mism = mism + 1;
            end
        end
        if (rn != pn)
            $display("EQUIV_RESULT=FAIL (count mismatch ref=%0d pipe=%0d)", rn, pn);
        else if (mism != 0)
            $display("EQUIV_RESULT=FAIL (%0d value diffs, first @k=%0d ref=%0d pipe=%0d)",
                     mism, first, r_stream[first], p_stream[first]);
        else
            $display("EQUIV_RESULT=PASS (%0d metrics bit-exact)", rn);
        $finish;
    end
endmodule
`default_nettype wire
