`timescale 1ns/1ps

// async_fifo_sva: assertions + antecedent coverage, bound into async_fifo.
//
// Each property P has (a) an assertion that FAILs the gate if violated and
// (b) an antecedent counter + cover so the gate can confirm P was actually
// exercised (not vacuously passing). On any violation the module prints
// "SVA_VIOLATION <name>"; in `final` it prints "SVA_COVER <name> <count>".
// The Python gate aggregates covers across all runs and fails if any property
// never fired in any run, and fails on any SVA_VIOLATION line.
//
// Ratio-independence: every property is phrased in its own clock domain with
// disable iff(!rst). The occupancy / no-overtake properties are the
// ratio-independent CDC invariant: a synced opposite pointer is stale (behind
// the true pointer) but never a future value, so occupancy never exceeds DEPTH
// and the destination never over-reads/over-writes.

module async_fifo_sva #(
    parameter integer ADDR_W           = 9,
    parameter integer DEPTH            = 512,
    parameter integer CNT_W            = 16,
    parameter integer SRC_BACKPRESSURE = 1,
    parameter         RAM_STYLE        = "distributed"
) (
    input wire               wr_clk, wr_rst_n,
    input wire               rd_clk, rd_rst_n,
    input wire               full, empty,
    input wire               do_write, do_read,
    input wire [ADDR_W:0]    wr_gray, rd_gray,
    input wire [ADDR_W:0]    wr_bin,  rd_bin,
    input wire [ADDR_W:0]    wr_occ,  rd_occ,
    input wire [ADDR_W:0]    rd_bin_wr,          // read ptr synced into wr domain
    input wire [ADDR_W:0]    wr_bin_rd,          // write ptr synced into rd domain
    input wire               overflow,
    input wire               sticky,
    input wire               clear_wr,
    input wire [CNT_W-1:0]   drop_count,
    // block-variant prefetch observables (tied 0 in distributed)
    input wire               ext_empty,
    input wire [ADDR_W:0]    ext_count,
    input wire [1:0]         occ,
    input wire               inflight,
    input wire               issue
);
    localparam [ADDR_W:0] MASK = (2*DEPTH) - 1;  // (ADDR_W+1)-bit modulo mask

    // ---------- antecedent counters ----------
    integer c_full=0, c_empty=0, c_dowr=0, c_dord=0, c_occ_full=0,
            c_occ_data=0, c_hold=0, c_wrst=0, c_rrst=0, c_ovf=0,
            c_novr_wr=0, c_novr_rd=0, c_sticky=0;

    always @(posedge wr_clk) if (wr_rst_n) begin
        if (full)                     c_full     <= c_full+1;
        if (do_write)                 c_dowr     <= c_dowr+1;
        if (wr_occ >= (DEPTH-16))     c_occ_full <= c_occ_full+1;
        if (overflow)                 c_ovf      <= c_ovf+1;
        if (((rd_bin - rd_bin_wr) & MASK) != 0) c_novr_wr <= c_novr_wr+1;
        if (sticky)                   c_sticky   <= c_sticky+1;
    end
    always @(posedge wr_clk) if (!wr_rst_n) c_wrst <= c_wrst+1;
    always @(posedge rd_clk) if (rd_rst_n) begin
        if (empty)                    c_empty    <= c_empty+1;
        if (do_read)                  c_dord     <= c_dord+1;
        if (rd_occ!=0)                c_occ_data <= c_occ_data+1;
        if (!empty && !do_read)       c_hold     <= c_hold+1;
        if (((wr_bin - wr_bin_rd) & MASK) != 0) c_novr_rd <= c_novr_rd+1;
    end
    always @(posedge rd_clk) if (!rd_rst_n) c_rrst <= c_rrst+1;

    // ---------- assertions ----------
    a_no_write_when_full: assert property (@(posedge wr_clk) disable iff(!wr_rst_n)
        !(do_write && full))
        else $display("SVA_VIOLATION no_write_when_full");
    c_cov_full: cover property (@(posedge wr_clk) disable iff(!wr_rst_n) full);

    a_no_read_when_empty: assert property (@(posedge rd_clk) disable iff(!rd_rst_n)
        !(do_read && empty))
        else $display("SVA_VIOLATION no_read_when_empty");
    c_cov_empty: cover property (@(posedge rd_clk) disable iff(!rd_rst_n) empty);

    // gray changes by exactly one bit per increment (own domain); $past guarded
    // across the reset-release boundary.
    a_gray_onehot_wr: assert property (@(posedge wr_clk) disable iff(!wr_rst_n)
        ($past(do_write) && $past(wr_rst_n)) |-> ($countones(wr_gray ^ $past(wr_gray)) == 1))
        else $display("SVA_VIOLATION gray_onehot_wr");
    a_gray_onehot_rd: assert property (@(posedge rd_clk) disable iff(!rd_rst_n)
        ($past(do_read) && $past(rd_rst_n)) |-> ($countones(rd_gray ^ $past(rd_gray)) == 1))
        else $display("SVA_VIOLATION gray_onehot_rd");

    // occupancy never exceeds DEPTH (stale-but-never-future pointer)
    a_occ_bound_wr: assert property (@(posedge wr_clk) disable iff(!wr_rst_n) wr_occ <= DEPTH)
        else $display("SVA_VIOLATION occ_bound_wr");
    a_occ_bound_rd: assert property (@(posedge rd_clk) disable iff(!rd_rst_n) rd_occ <= DEPTH)
        else $display("SVA_VIOLATION occ_bound_rd");

    // ptr_sync_no_overtake (both directions): the synced opposite pointer is
    // monotonic (never jumps backward on its destination clock) AND never gets
    // ahead of the true source pointer (stale-only). A backward jump or an
    // overtake shows up as a modulo difference > DEPTH.
    a_ptr_mono_wr: assert property (@(posedge wr_clk) disable iff(!wr_rst_n)
        ($past(wr_rst_n)) |-> (((rd_bin_wr - $past(rd_bin_wr)) & MASK) <= DEPTH))
        else $display("SVA_VIOLATION ptr_mono_wr");
    a_no_overtake_wr: assert property (@(posedge wr_clk) disable iff(!wr_rst_n)
        ((rd_bin - rd_bin_wr) & MASK) <= DEPTH)
        else $display("SVA_VIOLATION no_overtake_wr");
    a_ptr_mono_rd: assert property (@(posedge rd_clk) disable iff(!rd_rst_n)
        ($past(rd_rst_n)) |-> (((wr_bin_rd - $past(wr_bin_rd)) & MASK) <= DEPTH))
        else $display("SVA_VIOLATION ptr_mono_rd");
    a_no_overtake_rd: assert property (@(posedge rd_clk) disable iff(!rd_rst_n)
        ((wr_bin - wr_bin_rd) & MASK) <= DEPTH)
        else $display("SVA_VIOLATION no_overtake_rd");

    // FWFT hold (core level): distributed only — in the block variant rd_bin
    // legitimately advances (prefetch) while the external word is held; the
    // external FWFT contract there is covered by axis_tvalid_hold + the
    // prefetch properties below.
    generate if (RAM_STYLE != "block") begin : g_fwft
        a_fwft_hold: assert property (@(posedge rd_clk) disable iff(!rd_rst_n)
            (!empty && !do_read) |=> (!empty && $stable(rd_bin)))
            else $display("SVA_VIOLATION fwft_hold");
    end endgenerate

    // ---- block-variant prefetch properties ----
    integer c_issue=0, c_bypass=0, c_buf2=0;
    generate if (RAM_STYLE == "block") begin : g_pf
        always @(posedge rd_clk) if (rd_rst_n) begin
            if (issue)                           c_issue  <= c_issue+1;
            if (issue && occ==2'd1 && inflight)  c_bypass <= c_bypass+1; // head-bypass window
            if (occ==2'd2)                       c_buf2   <= c_buf2+1;
        end
        a_pf_occ_bound: assert property (@(posedge rd_clk) disable iff(!rd_rst_n)
            (occ <= 2'd2) && (({1'b0,occ} + {2'b0,inflight}) <= 3'd2))
            else $display("SVA_VIOLATION pf_occ_bound");
        a_pf_no_issue_when_ram_empty: assert property (@(posedge rd_clk) disable iff(!rd_rst_n)
            !(issue && empty))   // 'empty' port is bound to ram_empty
            else $display("SVA_VIOLATION pf_no_issue_when_ram_empty");
        a_pf_inflight_follows_issue: assert property (@(posedge rd_clk) disable iff(!rd_rst_n)
            $past(rd_rst_n) |-> (inflight == $past(issue)))
            else $display("SVA_VIOLATION pf_inflight_follows_issue");
        // NOTE (xsim workaround): sampling the bound `ext_count` port inside
        // this property returned X in the streaming-block instance even though
        // its three addends sampled 0 (see design note 12.x); the equivalent
        // bound is therefore computed locally from the addends.
        localparam [ADDR_W:0] EXT_MAX = DEPTH + 3;
        wire [ADDR_W:0] ext_total = rd_occ + {{(ADDR_W-1){1'b0}}, occ} + {{ADDR_W{1'b0}}, inflight};
        a_pf_ext_count_bound: assert property (@(posedge rd_clk) disable iff(!rd_rst_n)
            ext_total <= EXT_MAX)
            else $display("SVA_VIOLATION pf_ext_count_bound");
        // the exported rd_count must equal that sum (checked procedurally,
        // reactive region, where the port samples cleanly)
        always @(posedge rd_clk) if (rd_rst_n && (ext_count !== ext_total))
            $display("SVA_VIOLATION pf_ext_count_mismatch");
        a_pf_ext_empty: assert property (@(posedge rd_clk) disable iff(!rd_rst_n)
            ext_empty == (occ == 2'd0))
            else $display("SVA_VIOLATION pf_ext_empty");
    end endgenerate

    // reset: while a domain's reset is asserted, that domain's pointers are 0.
    a_reset_ptr_wr: assert property (@(posedge wr_clk) !wr_rst_n |-> (wr_bin==0 && wr_gray==0))
        else $display("SVA_VIOLATION reset_ptr_wr");
    a_reset_ptr_rd: assert property (@(posedge rd_clk) !rd_rst_n |-> (rd_bin==0 && rd_gray==0))
        else $display("SVA_VIOLATION reset_ptr_rd");

    // sticky overflow stays set until a clear pulse (or reset).
    a_sticky_hold: assert property (@(posedge wr_clk) disable iff(!wr_rst_n)
        (sticky && !clear_wr) |=> sticky)
        else $display("SVA_VIOLATION sticky_hold");

    // drop accounting (streaming only): overflow pulse increments drop_count.
    generate if (SRC_BACKPRESSURE == 0) begin : g_drop
        a_drop_accounting: assert property (@(posedge wr_clk) disable iff(!wr_rst_n)
            (overflow && (drop_count != {CNT_W{1'b1}})) |=> (drop_count == $past(drop_count)+1))
            else $display("SVA_VIOLATION drop_accounting");
    end endgenerate

    final begin
        $display("SVA_COVER no_write_when_full %0d", c_full);
        $display("SVA_COVER no_read_when_empty %0d", c_empty);
        $display("SVA_COVER gray_onehot_wr %0d", c_dowr);
        $display("SVA_COVER gray_onehot_rd %0d", c_dord);
        $display("SVA_COVER occ_bound_wr %0d", c_occ_full);
        $display("SVA_COVER occ_bound_rd %0d", c_occ_data);
        $display("SVA_COVER no_overtake_wr %0d", c_novr_wr);
        $display("SVA_COVER no_overtake_rd %0d", c_novr_rd);
        if (RAM_STYLE != "block")
            $display("SVA_COVER fwft_hold %0d", c_hold);
        else begin
            $display("SVA_COVER pf_issue %0d", c_issue);
            $display("SVA_COVER pf_bypass_window %0d", c_bypass);
            $display("SVA_COVER pf_buf_full %0d", c_buf2);
        end
        $display("SVA_COVER reset_ptr_wr %0d", c_wrst);
        $display("SVA_COVER reset_ptr_rd %0d", c_rrst);
        $display("SVA_COVER sticky_hold %0d", c_sticky);
        if (SRC_BACKPRESSURE == 0)
            $display("SVA_COVER drop_accounting %0d", c_ovf);
    end
endmodule

bind async_fifo async_fifo_sva #(
    .ADDR_W(ADDR_W), .DEPTH(DEPTH), .CNT_W(CNT_W),
    .SRC_BACKPRESSURE(SRC_BACKPRESSURE), .RAM_STYLE(RAM_STYLE)
) u_sva (
    .wr_clk(wr_clk), .wr_rst_n(wr_rst_n), .rd_clk(rd_clk), .rd_rst_n(rd_rst_n),
    .full(full), .empty(ram_empty), .do_write(do_write), .do_read(do_read),
    .wr_gray(wr_gray), .rd_gray(rd_gray), .wr_bin(wr_bin), .rd_bin(rd_bin),
    .wr_occ(wr_occ), .rd_occ(ram_occ), .rd_bin_wr(rd_bin_wr), .wr_bin_rd(wr_bin_rd),
    .overflow(overflow), .sticky(sticky), .clear_wr(clear_wr), .drop_count(drop_count),
    .ext_empty(empty), .ext_count(rd_count), .occ(dbg_occ), .inflight(dbg_inflight),
    .issue(dbg_issue)
);

// -------------------------------------------------------------------------
// status_cdc properties: snapshot updates only on a completed handshake, and
// each clear toggle yields exactly one single-cycle wr clear pulse.
// -------------------------------------------------------------------------
module status_cdc_sva #(parameter integer CNT_W = 16) (
    input wire              wr_clk, wr_rst_n, rd_clk, rd_rst_n,
    input wire              clear_wr,
    input wire [CNT_W-1:0]  drop_count_rd,
    input wire              drop_count_rd_valid
);
    integer c_snap=0, c_clr=0;
    always @(posedge rd_clk) if (rd_rst_n && drop_count_rd_valid) c_snap <= c_snap+1;
    always @(posedge wr_clk) if (wr_rst_n && clear_wr)            c_clr  <= c_clr+1;

    // drop_count_rd only changes in a cycle where a fresh snapshot is signalled.
    a_snapshot_update: assert property (@(posedge rd_clk) disable iff(!rd_rst_n)
        (drop_count_rd != $past(drop_count_rd)) |-> drop_count_rd_valid)
        else $display("SVA_VIOLATION snapshot_update");

    // clear pulse is exactly one wr_clk wide (one pulse per toggle edge).
    a_clear_single_pulse: assert property (@(posedge wr_clk) disable iff(!wr_rst_n)
        clear_wr |=> !clear_wr)
        else $display("SVA_VIOLATION clear_single_pulse");

    final begin
        $display("SVA_COVER snapshot_update %0d", c_snap);
        $display("SVA_COVER clear_single_pulse %0d", c_clr);
    end
endmodule

bind status_cdc status_cdc_sva #(.CNT_W(CNT_W)) u_scsva (
    .wr_clk(wr_clk), .wr_rst_n(wr_rst_n), .rd_clk(rd_clk), .rd_rst_n(rd_rst_n),
    .clear_wr(clear_wr), .drop_count_rd(drop_count_rd),
    .drop_count_rd_valid(drop_count_rd_valid)
);

// -------------------------------------------------------------------------
// AXI-Stream rule at the wrapper boundary: while tvalid is high and tready is
// low, tvalid stays high and tdata/tlast are stable. This is the external
// interface contract; it complements (is stricter than) the core fwft_hold,
// which only checks the read pointer stability one level down.
// -------------------------------------------------------------------------
module axis_async_fifo_sva #(parameter integer PAY_W = 32) (
    input wire              clk, rst_n,
    input wire              tvalid, tready,
    input wire [PAY_W-1:0]  tdata,
    input wire              tlast
);
    integer c_axh=0;
    always @(posedge clk) if (rst_n && tvalid && !tready) c_axh <= c_axh+1;

    a_axis_tvalid_hold: assert property (@(posedge clk) disable iff(!rst_n)
        (tvalid && !tready) |=> (tvalid && $stable(tdata) && $stable(tlast)))
        else $display("SVA_VIOLATION axis_tvalid_hold");

    final $display("SVA_COVER axis_tvalid_hold %0d", c_axh);
endmodule

bind axis_async_fifo axis_async_fifo_sva #(.PAY_W(DATA_W-1)) u_axsva (
    .clk(m_axis_aclk), .rst_n(arst_n),
    .tvalid(m_axis_tvalid), .tready(m_axis_tready),
    .tdata(m_axis_tdata), .tlast(m_axis_tlast)
);
