`timescale 1ns/1ps

// tb_async_fifo: procedural SV testbench for axis_async_fifo, single snapshot.
//
// One elaboration runs every (test, ratio, seed, mode) via plusargs:
//   WRP=<ns> RDP=<ns> RDPH=<ns> SEED=<int> NWORDS=<int> TEST=<T1..T10>
// Two DUTs are instantiated (AXIS mode SRC_BACKPRESSURE=1, streaming mode
// SRC_BACKPRESSURE=0); TEST selects which one the scoreboard observes, so no
// re-elaboration is needed to change mode. async_fifo_sva.sv is bound to both
// cores and reports per-property cover counts in its `final` block.
//
// Scoreboard: SV queue of {tlast,payload}. A word is "accepted" when
// s_tvalid & ~full_sel; in streaming it is "dropped" when s_tvalid & full_sel.
// Any loss/dup/reorder shows as a mismatch. Prints "RESULT: PASS"/"FAIL".

module tb_async_fifo;

    localparam integer DATA_W = 65;        // L=2 beat: payload 64b + tlast/sideband
    localparam integer ADDR_W = 9;
    localparam integer DEPTH  = (1<<ADDR_W);
    localparam integer PAY_W  = DATA_W-1;
    localparam integer AFM    = 16;        // almost-full margin
    localparam integer AEM    = 16;        // almost-empty margin
    localparam integer SYNC   = 2;         // synchronizer stages (matches DUT SYNC_STAGES)
    // T5 tolerance is per-ratio: during the flag's sync latency of (SYNC+1)
    // destination cycles, the OPPOSITE side can move this many words.
    //   tol_full  (wr-domain flag) = ceil((SYNC+1) * T_wr / T_rd)   [reader moves]
    //   tol_empty (rd-domain flag) = ceil((SYNC+1) * T_rd / T_wr)   [writer moves]
    integer tol_full = 1000, tol_empty = 1000;   // large until MAIN computes (no early false-fail)

    // ---- plusarg config ----
    real    wrp = 8.138, rdp = 10.0, rdph = 0.0;
    integer seed = 1, nwords = 4096;
    string  test = "T1";
    integer mode = 1;                      // set per-test below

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

    // ---- shared driver signals (fed to BOTH DUTs) ----
    reg               arst_n;
    reg  [PAY_W-1:0]  s_tdata;
    reg               s_tvalid, s_tlast;
    reg               m_tready;
    reg               stat_clear;

    // ---- DUT matrix: [mode][style]; mode 1=AXIS/0=streaming, style 0=dist/1=block ----
    integer style = 0;                     // selected by plusarg STYLE (0/1)
    initial void'($value$plusargs("STYLE=%d", style));

    wire              x_tready   [0:1][0:1];
    wire              x_mtvalid  [0:1][0:1];
    wire              x_mtlast   [0:1][0:1];
    wire [PAY_W-1:0]  x_mtdata   [0:1][0:1];
    wire              x_ovf      [0:1][0:1];
    wire              x_afull    [0:1][0:1];
    wire              x_aempty   [0:1][0:1];
    wire [ADDR_W:0]   x_wcnt     [0:1][0:1];
    wire [ADDR_W:0]   x_rcnt     [0:1][0:1];
    wire              x_sticky   [0:1][0:1];
    wire [15:0]       x_dcrd     [0:1][0:1];
    wire              x_dcv      [0:1][0:1];

    genvar gm, gs;
    generate for (gm = 0; gm < 2; gm = gm + 1) begin : MD
        for (gs = 0; gs < 2; gs = gs + 1) begin : STY
            axis_async_fifo #(.DATA_W(DATA_W), .ADDR_W(ADDR_W), .SYNC_STAGES(2),
                              .SRC_BACKPRESSURE(gm), .ALMOST_FULL_MARGIN(AFM),
                              .ALMOST_EMPTY_MARGIN(AEM),
                              .RAM_STYLE(gs ? "block" : "distributed")) dut (
                .arst_n(arst_n),
                .s_axis_aclk(s_aclk), .s_axis_tdata(s_tdata), .s_axis_tvalid(s_tvalid),
                .s_axis_tready(x_tready[gm][gs]), .s_axis_tlast(s_tlast),
                .m_axis_aclk(m_aclk), .m_axis_tdata(x_mtdata[gm][gs]),
                .m_axis_tvalid(x_mtvalid[gm][gs]),
                .m_axis_tready(m_tready), .m_axis_tlast(x_mtlast[gm][gs]),
                .overflow(x_ovf[gm][gs]), .overflow_sticky(),
                .almost_full(x_afull[gm][gs]), .wr_count(x_wcnt[gm][gs]),
                .almost_empty(x_aempty[gm][gs]), .rd_count(x_rcnt[gm][gs]),
                .stat_clear(stat_clear), .overflow_sticky_rd(x_sticky[gm][gs]),
                .drop_count_rd(x_dcrd[gm][gs]), .drop_count_rd_valid(x_dcv[gm][gs]));
        end
    end endgenerate

    // ---- muxed observation (selected DUT = [mode][style]) ----
    // In streaming mode s_tready is tied high, so full is read from wr_count.
    wire sel_tready = x_tready[mode][style];
    wire sel_ovf    = x_ovf[0][style];             // streaming DUT of this style
    wire              full_now    = mode ? ~sel_tready : (x_wcnt[0][style] >= DEPTH);
    wire              m_tvalid_s  = x_mtvalid[mode][style];
    wire [PAY_W-1:0]  m_tdata_s   = x_mtdata[mode][style];
    wire              m_tlast_s   = x_mtlast[mode][style];
    wire [ADDR_W:0]   wr_count_s  = x_wcnt[mode][style];
    wire [ADDR_W:0]   rd_count_s  = x_rcnt[mode][style];
    wire              almost_full_s  = x_afull[mode][style];
    wire              almost_empty_s = x_aempty[mode][style];
    wire              sticky_rd_s    = x_sticky[mode][style];
    wire [15:0]       dc_rd_s        = x_dcrd[mode][style];
    wire              dc_valid_s     = x_dcv[mode][style];


    // ---- scoreboard + counters ----
    reg [DATA_W-1:0] sb[$];
    integer sent = 0, recv = 0, errors = 0, exp_drops = 0, flushed = 0;
    reg     tb_quiesce = 1'b0;    // pause writer/reader around a mid-run reset

    // ---- cross-domain address-collision check (block DUTs, TB level) ----
    // On every prefetch issue to RAM address X, the last write to X must be at
    // least ~2 rd periods old (conservative 2FF empty). Threshold 1.5*T_rd
    // discriminates the correct design from an "empty one stage early" mutant.
    // Watches BOTH block-style DUTs (they always receive the shared stimulus).
    integer n_coll_checks = 0;
    real    min_margin = 1.0e18;
    generate for (gm = 0; gm < 2; gm = gm + 1) begin : COLL
        real last_wr_t [0:(1<<ADDR_W)-1];
        integer k;
        initial for (k = 0; k < (1<<ADDR_W); k = k + 1) last_wr_t[k] = -1.0e18;
        always @(posedge s_aclk)
            if (MD[gm].STY[1].dut.u_fifo.do_write)
                last_wr_t[MD[gm].STY[1].dut.u_fifo.wr_bin[ADDR_W-1:0]] = $realtime;
        always @(posedge m_aclk)
            if (arst_n && MD[gm].STY[1].dut.u_fifo.dbg_issue) begin
                automatic real d = $realtime
                    - last_wr_t[MD[gm].STY[1].dut.u_fifo.rd_bin[ADDR_W-1:0]];
                n_coll_checks = n_coll_checks + 1;
                if (d < min_margin) min_margin = d;
                if (d < 1.5 * rdp) begin
                    errors = errors + 1;
                    if (errors <= 8)
                        $display("  [%0t] ADDR_COLLISION margin=%0.2fns < %0.2fns (mode=%0d)",
                                 $time, d, 1.5*rdp, gm);
                end
            end
    end endgenerate

    function [PAY_W-1:0] next_pay(input [PAY_W-1:0] x);
        reg [PAY_W-1:0] v; begin
            v = x; v = v ^ (v<<13); v = v ^ (v>>17); v = v ^ (v<<5);
            next_pay = v; end
    endfunction
    // independent LFSR for backpressure decisions
    reg [31:0] rnd = 32'hC0FFEE11;
    function bit coin(input integer num, input integer den);
        begin rnd = rnd ^ (rnd<<13); rnd = rnd ^ (rnd>>17); rnd = rnd ^ (rnd<<5);
              coin = ((rnd % den) < num); end
    endfunction

    // ---- knobs (set per test) ----
    integer wr_num=1, wr_den=1;    // writer tvalid duty
    integer rd_num=1, rd_den=1;    // reader tready duty
    bit     strm_always=1'b0;      // streaming: keep tvalid=1 regardless
    bit     reset_midrun=1'b0;

    task automatic set_knobs();
        begin
            mode=1; wr_num=1; wr_den=1; rd_num=1; rd_den=1;
            strm_always=0; reset_midrun=0;
            case (test)
              "T1": begin end                                   // smoke
              "T2": begin wr_num=1; wr_den=2; rd_num=1; rd_den=2; end // soak, bp both
              "T3": begin wr_num=1; wr_den=1; rd_num=1; rd_den=8; end // AXIS overflow pressure
              "T4": begin wr_num=1; wr_den=8; rd_num=1; rd_den=1; end // underflow
              "T5": begin wr_num=1; wr_den=1; rd_num=1; rd_den=1; end // flags (dedicated)
              "T6": begin wr_num=1; wr_den=2; rd_num=1; rd_den=2; reset_midrun=1; end
              "T7": begin wr_num=1; wr_den=1; rd_num=1; rd_den=2; end // tlast frames
              "T8": begin wr_num=1; wr_den=4; rd_num=1; rd_den=1; end // latency
              "T9": begin mode=0; strm_always=1; rd_num=1; rd_den=16; end // streaming drops
              "T10":begin mode=0; strm_always=1; rd_num=1; rd_den=16; end // status CDC
              "T11":begin mode=0; strm_always=1; rd_num=1; rd_den=1; end // full-rate soak:
                    // writer pushes EVERY wr clock, reader always ready; for the
                    // stage-3 primary case (wr 122.88 / rd 123) occupancy must
                    // hover near empty and overflows must be exactly zero.
              default: begin end
            endcase
        end
    endtask

    task automatic do_reset();
        begin
            arst_n=1'b0; s_tvalid=1'b0; s_tdata='0; s_tlast=1'b0;
            m_tready=1'b0; stat_clear=1'b0;
            repeat (8) @(posedge s_aclk);
            @(posedge m_aclk); arst_n=1'b1;
            repeat (8) @(posedge s_aclk);
        end
    endtask

    reg [PAY_W-1:0] wpay;
    integer frame_cnt;

    // ---- WRITER ----
    // Classification uses the SELECTED DUT's own handshake/overflow, sampled
    // after @(posedge) — registered outputs (full) hold their pre-edge value in
    // the Active region, so this reflects the decision the DUT actually made.
    reg present;
    initial begin : WRITER
        @(posedge arst_n); repeat (4) @(posedge s_aclk);
        wpay = PAY_W'(seed) | {{(PAY_W-1){1'b0}}, 1'b1}; frame_cnt=0;
        while (sent < nwords) begin
            if (tb_quiesce) begin
                s_tvalid <= 1'b0;
                @(posedge s_aclk);
            end else begin
                present = strm_always || coin(wr_num, wr_den);
                s_tdata  <= wpay;
                s_tlast  <= (mode==1) ? ((frame_cnt % 64)==63) : 1'b0;
                s_tvalid <= present;
                @(posedge s_aclk);
                if (present && !tb_quiesce) begin
                    if (mode==1) begin                    // AXIS: accept iff tready
                        if (sel_tready) begin
                            sb.push_back({s_tlast, wpay});
                            wpay = next_pay(wpay); frame_cnt=frame_cnt+1; sent=sent+1;
                        end
                        // else backpressured: hold same word, retry next cycle
                    end else begin                        // streaming: DUT overflow = drop
                        if (!sel_ovf) sb.push_back({1'b0, wpay});
                        else             exp_drops = exp_drops + 1;
                        wpay = next_pay(wpay); sent=sent+1;
                    end
                end
            end
        end
        s_tvalid <= 1'b0;
    end

    // ---- READER ----
    integer frame_expect;
    initial begin : READER
        @(posedge arst_n); repeat (4) @(posedge m_aclk);
        frame_expect=0;
        forever begin
            m_tready <= tb_quiesce ? 1'b0 : ((rd_den==1) ? 1'b1 : coin(rd_num, rd_den));
            @(posedge m_aclk);
            if (m_tvalid_s && m_tready && !tb_quiesce) begin
                if (sb.size()==0) begin
                    errors=errors+1;
                    if (errors<=8) $display("  [%0t] UNDERRUN empty sb", $time);
                end else begin
                    automatic reg [DATA_W-1:0] exp = sb.pop_front();
                    if ({m_tlast_s, m_tdata_s} !== exp) begin
                        errors=errors+1;
                        if (errors<=8) $display("  [%0t] MISMATCH #%0d got{%b,%h} exp{%b,%h}",
                            $time, recv, m_tlast_s, m_tdata_s, exp[DATA_W-1], exp[PAY_W-1:0]);
                    end
                    if (mode==0 && m_tlast_s!==1'b0) begin
                        errors=errors+1;
                        if (errors<=8) $display("  [%0t] STREAM tlast!=0", $time);
                    end
                    recv=recv+1;
                end
            end
        end
    end

    // ---- dedicated: T5 almost-flag checks ----
    // (a) DUT-internal consistency: the flag is an exact function of the DUT's
    //     OWN-domain occupancy count (same domain, no sync lag -> exact).
    // (b) scoreboard cross-check with a tolerance band: the TB's true occupancy
    //     is sb.size(); the flag is derived from a cross-domain-synced count, so
    //     it may lag true occupancy by up to ~sync-latency words. We only flag
    //     GROSS disagreement outside a +/-T5_TOL band around the threshold.
    always @(posedge m_aclk) if (arst_n && test=="T5") begin
        // (a) exact vs own rd-domain count
        if (almost_empty_s !== (rd_count_s <= AEM)) begin
            errors=errors+1;
            if (errors<=8) $display("  [%0t] T5 almost_empty!=own-count cnt=%0d", $time, rd_count_s);
        end
        // (b) banded vs scoreboard occupancy
        if (almost_empty_s && (sb.size() > (AEM + tol_empty))) begin
            errors=errors+1;
            if (errors<=8) $display("  [%0t] T5 almost_empty asserted but sb_occ=%0d >> AEM (tol=%0d)", $time, sb.size(), tol_empty);
        end
        if (!almost_empty_s && (sb.size() + tol_empty <= AEM)) begin
            errors=errors+1;
            if (errors<=8) $display("  [%0t] T5 almost_empty deasserted but sb_occ=%0d << AEM (tol=%0d)", $time, sb.size(), tol_empty);
        end
    end
    always @(posedge s_aclk) if (arst_n && test=="T5") begin
        // (a) exact vs own wr-domain count
        if (almost_full_s !== (wr_count_s >= (DEPTH-AFM))) begin
            errors=errors+1;
            if (errors<=8) $display("  [%0t] T5 almost_full!=own-count cnt=%0d", $time, wr_count_s);
        end
        // (b) banded vs scoreboard occupancy
        if (almost_full_s && (sb.size() + tol_full < (DEPTH-AFM))) begin
            errors=errors+1;
            if (errors<=8) $display("  [%0t] T5 almost_full asserted but sb_occ=%0d << DEPTH-AFM (tol=%0d)", $time, sb.size(), tol_full);
        end
        if (!almost_full_s && (sb.size() > (DEPTH-AFM) + tol_full)) begin
            errors=errors+1;
            if (errors<=8) $display("  [%0t] T5 almost_full deasserted but sb_occ=%0d >> DEPTH-AFM (tol=%0d)", $time, sb.size(), tol_full);
        end
    end

    // ---- dedicated: T11 occupancy distribution (wr-domain count, every wr clk) ----
    integer occ_hist [0:8];          // bins 0..7 and >=8
    integer occ_max = 0, occ_n = 0, kk;
    initial for (kk = 0; kk < 9; kk = kk + 1) occ_hist[kk] = 0;
    always @(posedge s_aclk) if (arst_n && test=="T11" && !tb_quiesce) begin
        automatic integer o = wr_count_s;
        if (o > occ_max) occ_max = o;
        occ_hist[(o > 7) ? 8 : o] = occ_hist[(o > 7) ? 8 : o] + 1;
        occ_n = occ_n + 1;
    end

    // ---- dedicated: T8 FWFT latency measurement ----
    integer t_first_write=-1, t_first_read=-1;
    always @(posedge s_aclk) if (arst_n && t_first_write<0 && s_tvalid && !full_now)
        t_first_write = $time;
    always @(posedge m_aclk) if (arst_n && t_first_read<0 && m_tvalid_s && m_tready)
        t_first_read = $time;

    // ---- dedicated: T10 status-CDC check ----
    integer t10_err=0;
    always @(posedge m_aclk) if (arst_n && test=="T10") begin
        // snapshot never exceeds expected drops seen so far (monotone, not future)
        if (dc_valid_s && (dc_rd_s > exp_drops)) begin
            t10_err=t10_err+1;
            if (t10_err<=8) $display("  [%0t] T10 snapshot %0d > exp_drops %0d",
                $time, dc_rd_s, exp_drops);
        end
    end

    // ---- MAIN ----
    integer i;
    initial begin : MAIN
        set_knobs();
        do_reset();
        // per-ratio T5 tolerance (words the opposite side moves during the
        // flag's (SYNC+1)-destination-cycle sync latency); >=1.
        tol_full  = $rtoi($ceil((SYNC+1) * wrp / rdp));
        tol_empty = $rtoi($ceil((SYNC+1) * rdp / wrp));
        if (tol_full  < 1) tol_full  = 1;
        if (tol_empty < 1) tol_empty = 1;
        if (test=="T5") $display("  T5 tol_full=%0d tol_empty=%0d (WRP=%0.3f RDP=%0.3f)",
                                 tol_full, tol_empty, wrp, rdp);

        if (reset_midrun) begin
            // quiesce both sides, assert reset, flush (FIFO content is lost),
            // release the two domain syncs on deliberately different edges.
            wait (sent >= nwords/2);
            tb_quiesce <= 1'b1;
            repeat (6) @(posedge s_aclk);     // writer/reader go idle
            @(posedge m_aclk);
            arst_n <= 1'b0;
            repeat (4) @(posedge s_aclk);
            flushed = flushed + sb.size();    // accepted-but-unread words are gone
            sb.delete();
            @(posedge m_aclk); @(posedge s_aclk);   // stagger release edges
            arst_n <= 1'b1;
            // stale-output check: writer still quiesced, so NO data may be
            // presented (block variant: RAM output reg / slots hold pre-reset
            // bits and must not be issued as valid).
            repeat (20) @(posedge m_aclk);
            if (m_tvalid_s) begin
                errors = errors + 1;
                $display("  [%0t] T6 STALE DATA: tvalid after reset w/o writes", $time);
            end
            repeat (6) @(posedge s_aclk);
            tb_quiesce <= 1'b0;
        end

        // wait for all words sent
        fork : wsend
            begin wait (sent >= nwords); end
            begin repeat (nwords*40 + 20000) @(posedge s_aclk);
                  $display("  TIMEOUT send sent=%0d", sent); errors=errors+1; end
        join_any
        disable wsend;

        // drain: recv should reach (sent - exp_drops - flushed)
        fork : wdrain
            begin wait (recv >= (sent - exp_drops - flushed)); end
            begin repeat (nwords*40 + 40000) @(posedge m_aclk);
                  $display("  TIMEOUT drain sent=%0d recv=%0d drops=%0d flushed=%0d",
                           sent, recv, exp_drops, flushed); errors=errors+1; end
        join_any
        disable wdrain;

        // settle, then force a drop_count snapshot read for T10 + issue clear
        if (test=="T10") begin
            repeat (50) @(posedge m_aclk);
            if (sticky_rd_s !== (exp_drops>0)) begin
                errors=errors+1; $display("  T10 sticky_rd=%b exp>0=%b", sticky_rd_s, (exp_drops>0));
            end
            stat_clear <= 1'b1; repeat (4) @(posedge m_aclk); stat_clear <= 1'b0;
            repeat (60) @(posedge m_aclk);
            if (sticky_rd_s !== 1'b0) begin
                errors=errors+1; $display("  T10 sticky not cleared"); end
            errors = errors + t10_err;
        end

        repeat (20) @(posedge m_aclk);
        if (sb.size()!=0) begin
            $display("  LEFTOVER sb=%0d (sent=%0d recv=%0d drops=%0d flushed=%0d)",
                     sb.size(), sent, recv, exp_drops, flushed); errors=errors+1;
        end

        // T9: drop_count must equal exp_drops exactly (read via snapshot, settle)
        if (test=="T9") begin
            repeat (60) @(posedge m_aclk);
            if (dc_rd_s !== exp_drops) begin
                errors=errors+1;
                $display("  T9 drop_count_rd=%0d exp_drops=%0d", dc_rd_s, exp_drops);
            end
            if (sticky_rd_s !== (exp_drops>0)) begin
                errors=errors+1; $display("  T9 sticky_rd=%b", sticky_rd_s); end
        end

        if (test=="T11") begin
            // amendment-2 primary case: ZERO overflows, occupancy recorded
            if (exp_drops != 0) begin
                errors=errors+1; $display("  T11 OVERFLOWS=%0d (must be 0)", exp_drops);
            end
            if (sticky_rd_s !== 1'b0) begin
                errors=errors+1; $display("  T11 sticky set (must stay 0)"); end
            $display("T11_OCC max=%0d samples=%0d hist(0..7,>=8)=%0d %0d %0d %0d %0d %0d %0d %0d %0d",
                     occ_max, occ_n, occ_hist[0], occ_hist[1], occ_hist[2], occ_hist[3],
                     occ_hist[4], occ_hist[5], occ_hist[6], occ_hist[7], occ_hist[8]);
        end

        if (test=="T8")
            $display("  T8 FWFT first_write=%0dns first_read=%0dns latency=%0dns",
                     t_first_write, t_first_read, t_first_read - t_first_write);

        if (n_coll_checks > 0)
            $display("PF_MIN_MARGIN %0.3f ns over %0d issues (thresh %0.3f)",
                     min_margin, n_coll_checks, 1.5*rdp);
        $display("SVA_COVER addr_collision %0d", n_coll_checks);
        $display("TEST=%s MODE=%0d STYLE=%0d WRP=%0.3f RDP=%0.3f sent=%0d recv=%0d drops=%0d errors=%0d",
                 test, mode, style, wrp, rdp, sent, recv, exp_drops, errors);
        if (errors==0) $display("RESULT: PASS"); else $display("RESULT: FAIL");
        $finish;
    end

endmodule
