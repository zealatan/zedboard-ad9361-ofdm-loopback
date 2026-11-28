`timescale 1ns/1ps

// tb_async_fifo: procedural SystemVerilog testbench for axis_async_fifo.
//
// No classes/constraints (kept procedural for xsim robustness, per plan).
// Clock periods and test selection come from plusargs so one elaboration runs
// every clock ratio:
//   WRP=<ns>  RDP=<ns>  RDPH=<ns phase>  SEED=<int>  NWORDS=<int>  TEST=<name>
// Tests implemented here: T1 (smoke: stream N words, scoreboard-checked).
// The scoreboard is an SV queue of {tlast,payload}; any loss/dup/reorder shows
// as a mismatch. Prints "RESULT: PASS"/"RESULT: FAIL" and exits via $finish.

module tb_async_fifo;

    localparam integer DATA_W = 33;            // payload 32b + tlast
    localparam integer ADDR_W = 9;
    localparam integer PAY_W  = DATA_W-1;      // 32

    // ---- plusarg config ----
    real    wrp = 8.138, rdp = 10.0, rdph = 0.0;
    integer seed = 1, nwords = 4096;
    string  test = "T1";

    initial begin
        void'($value$plusargs("WRP=%f",    wrp));
        void'($value$plusargs("RDP=%f",    rdp));
        void'($value$plusargs("RDPH=%f",   rdph));
        void'($value$plusargs("SEED=%d",   seed));
        void'($value$plusargs("NWORDS=%d", nwords));
        void'($value$plusargs("TEST=%s",   test));
    end

    // ---- clocks ----
    reg s_aclk = 1'b0, m_aclk = 1'b0;
    initial         forever #(wrp/2.0) s_aclk = ~s_aclk;
    initial begin #(rdph); forever #(rdp/2.0) m_aclk = ~m_aclk; end

    // ---- DUT I/O ----
    reg               arst_n;
    reg  [PAY_W-1:0]  s_tdata;
    reg               s_tvalid, s_tlast;
    wire              s_tready;
    wire [PAY_W-1:0]  m_tdata;
    wire              m_tvalid, m_tlast;
    reg               m_tready;
    wire              overflow, overflow_sticky, almost_full, almost_empty;
    wire [ADDR_W:0]   wr_count, rd_count;
    wire              overflow_sticky_rd, drop_count_rd_valid;
    wire [15:0]       drop_count_rd;

    axis_async_fifo #(
        .DATA_W(DATA_W), .ADDR_W(ADDR_W), .SYNC_STAGES(2),
        .SRC_BACKPRESSURE(1)
    ) dut (
        .arst_n(arst_n),
        .s_axis_aclk(s_aclk), .s_axis_tdata(s_tdata), .s_axis_tvalid(s_tvalid),
        .s_axis_tready(s_tready), .s_axis_tlast(s_tlast),
        .m_axis_aclk(m_aclk), .m_axis_tdata(m_tdata), .m_axis_tvalid(m_tvalid),
        .m_axis_tready(m_tready), .m_axis_tlast(m_tlast),
        .overflow(overflow), .overflow_sticky(overflow_sticky),
        .almost_full(almost_full), .wr_count(wr_count),
        .almost_empty(almost_empty), .rd_count(rd_count),
        .stat_clear(1'b0), .overflow_sticky_rd(overflow_sticky_rd),
        .drop_count_rd(drop_count_rd), .drop_count_rd_valid(drop_count_rd_valid)
    );

    // ---- scoreboard ----
    reg [DATA_W-1:0] sb[$];                    // {tlast,payload} in fifo order
    integer sent = 0, recv = 0, errors = 0;

    // LFSR payload generator (xorshift-ish, 32b)
    function [PAY_W-1:0] next_pay(input [PAY_W-1:0] x);
        reg [PAY_W-1:0] v;
        begin
            v = x;
            v = v ^ (v << 13);
            v = v ^ (v >> 17);
            v = v ^ (v << 5);
            next_pay = v;
        end
    endfunction

    // ---- writer (write domain) ----
    reg [PAY_W-1:0] wpay;
    task automatic do_reset();
        begin
            arst_n   = 1'b0;
            s_tvalid = 1'b0; s_tdata = '0; s_tlast = 1'b0;
            m_tready = 1'b0;
            repeat (8) @(posedge s_aclk);
            @(posedge m_aclk);
            arst_n = 1'b1;
            repeat (8) @(posedge s_aclk);
        end
    endtask

    initial begin : WRITER
        @(posedge arst_n);
        repeat (4) @(posedge s_aclk);
        wpay = seed[PAY_W-1:0] | 32'h1;        // nonzero LFSR seed
        while (sent < nwords) begin
            s_tdata  <= wpay;
            s_tlast  <= ((sent % 64) == 63);   // periodic tlast
            s_tvalid <= 1'b1;
            @(posedge s_aclk);
            if (s_tvalid && s_tready) begin
                sb.push_back({((sent % 64) == 63), wpay});
                wpay  = next_pay(wpay);
                sent  = sent + 1;
            end
        end
        s_tvalid <= 1'b0;
    end

    // ---- reader (read domain) ----
    initial begin : READER
        @(posedge arst_n);
        repeat (4) @(posedge m_aclk);
        m_tready <= 1'b1;                       // smoke: always ready (drain)
        forever begin
            @(posedge m_aclk);
            if (m_tvalid && m_tready) begin
                if (sb.size() == 0) begin
                    errors = errors + 1;
                    $display("  [%0t] UNDERRUN: m beat with empty scoreboard", $time);
                end else begin
                    automatic reg [DATA_W-1:0] exp = sb.pop_front();
                    if ({m_tlast, m_tdata} !== exp) begin
                        errors = errors + 1;
                        if (errors <= 8)
                            $display("  [%0t] MISMATCH #%0d: got {%b,%h} exp {%b,%h}",
                                     $time, recv, m_tlast, m_tdata, exp[DATA_W-1], exp[PAY_W-1:0]);
                    end
                    recv = recv + 1;
                end
            end
        end
    end

    // ---- orchestration ----
    initial begin : MAIN
        do_reset();
        // wait for all words to drain
        wait (sent == nwords);
        // drain remaining
        fork : wait_drain
            begin wait (recv == nwords); end
            begin repeat (nwords*20 + 10000) @(posedge m_aclk);
                  $display("  TIMEOUT waiting for drain (sent=%0d recv=%0d)", sent, recv);
                  errors = errors + 1; end
        join_any
        disable wait_drain;

        if (sb.size() != 0) begin
            $display("  LEFTOVER in scoreboard: %0d", sb.size());
            errors = errors + 1;
        end

        $display("TEST=%s WRP=%0.3f RDP=%0.3f sent=%0d recv=%0d errors=%0d",
                 test, wrp, rdp, sent, recv, errors);
        if (errors == 0 && recv == nwords)
            $display("RESULT: PASS");
        else
            $display("RESULT: FAIL");
        $finish;
    end

endmodule
