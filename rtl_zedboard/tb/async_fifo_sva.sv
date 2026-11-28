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
// disable iff(!rst). The occupancy-bound properties (P4w/P4r) are the
// ratio-independent CDC invariant: a stale synced pointer may understate
// space/data but the occupancy never exceeds DEPTH and never goes "negative"
// (wraps), i.e. the destination never sees a future pointer.

module async_fifo_sva #(
    parameter integer ADDR_W           = 9,
    parameter integer DEPTH            = 512,
    parameter integer CNT_W            = 16,
    parameter integer SRC_BACKPRESSURE = 1
) (
    input wire               wr_clk, wr_rst_n,
    input wire               rd_clk, rd_rst_n,
    input wire               full, empty,
    input wire               do_write, do_read,
    input wire [ADDR_W:0]    wr_gray, rd_gray,
    input wire [ADDR_W:0]    wr_bin,  rd_bin,
    input wire [ADDR_W:0]    wr_occ,  rd_occ,
    input wire               overflow,
    input wire [CNT_W-1:0]   drop_count
);

    // ---------- antecedent counters ----------
    integer c_full=0, c_empty=0, c_dowr=0, c_dord=0, c_occ_full=0,
            c_occ_data=0, c_hold=0, c_wrst=0, c_ovf=0;

    always @(posedge wr_clk) if (wr_rst_n) begin
        if (full)                     c_full     <= c_full+1;
        if (do_write)                 c_dowr     <= c_dowr+1;
        if (wr_occ >= (DEPTH-16))     c_occ_full <= c_occ_full+1; // high-occupancy exercised
        if (overflow)                 c_ovf      <= c_ovf+1;
    end
    always @(posedge wr_clk) if (!wr_rst_n) c_wrst <= c_wrst+1;
    always @(posedge rd_clk) if (rd_rst_n) begin
        if (empty)                    c_empty    <= c_empty+1;
        if (do_read)                  c_dord     <= c_dord+1;
        if (rd_occ!=0)                c_occ_data <= c_occ_data+1;
        if (!empty && !do_read)       c_hold     <= c_hold+1;
    end

    // ---------- assertions ----------
    // P1: a write into RAM never coincides with full.
    a_no_write_when_full: assert property (@(posedge wr_clk) disable iff(!wr_rst_n)
        !(do_write && full))
        else begin $display("SVA_VIOLATION no_write_when_full"); end
    c_no_write_when_full: cover property (@(posedge wr_clk) disable iff(!wr_rst_n) full);

    // P2: a read never coincides with empty.
    a_no_read_when_empty: assert property (@(posedge rd_clk) disable iff(!rd_rst_n)
        !(do_read && empty))
        else begin $display("SVA_VIOLATION no_read_when_empty"); end
    c_no_read_when_empty: cover property (@(posedge rd_clk) disable iff(!rd_rst_n) empty);

    // P3w/P3r: gray pointer changes by exactly one bit per increment (own domain).
    // $past(wr_rst_n) guards the reset-release boundary (the prior sample must
    // also have been out of reset, else $past reaches into the reset region).
    a_gray_onehot_wr: assert property (@(posedge wr_clk) disable iff(!wr_rst_n)
        ($past(do_write) && $past(wr_rst_n)) |-> ($countones(wr_gray ^ $past(wr_gray)) == 1))
        else begin $display("SVA_VIOLATION gray_onehot_wr"); end
    a_gray_onehot_rd: assert property (@(posedge rd_clk) disable iff(!rd_rst_n)
        ($past(do_read) && $past(rd_rst_n)) |-> ($countones(rd_gray ^ $past(rd_gray)) == 1))
        else begin $display("SVA_VIOLATION gray_onehot_rd"); end

    // P4w/P4r: occupancy never exceeds DEPTH (stale-but-never-future pointer).
    a_occ_bound_wr: assert property (@(posedge wr_clk) disable iff(!wr_rst_n)
        wr_occ <= DEPTH)
        else begin $display("SVA_VIOLATION occ_bound_wr"); end
    a_occ_bound_rd: assert property (@(posedge rd_clk) disable iff(!rd_rst_n)
        rd_occ <= DEPTH)
        else begin $display("SVA_VIOLATION occ_bound_rd"); end

    // P5: FWFT hold — while a word is presented but not read, the read pointer
    // is stable (so rd_data/rd_last are stable) and stays non-empty.
    a_fwft_hold: assert property (@(posedge rd_clk) disable iff(!rd_rst_n)
        (!empty && !do_read) |=> (!empty && $stable(rd_bin)))
        else begin $display("SVA_VIOLATION fwft_hold"); end

    // P8: while reset is asserted, the write pointers are zero.
    a_reset_ptr_wr: assert property (@(posedge wr_clk) !wr_rst_n |-> (wr_bin==0 && wr_gray==0))
        else begin $display("SVA_VIOLATION reset_ptr_wr"); end

    // P10 (streaming only): each overflow pulse increments drop_count (unless saturated).
    generate if (SRC_BACKPRESSURE == 0) begin : g_drop
        a_drop_accounting: assert property (@(posedge wr_clk) disable iff(!wr_rst_n)
            (overflow && (drop_count != {CNT_W{1'b1}})) |=> (drop_count == $past(drop_count)+1))
            else begin $display("SVA_VIOLATION drop_accounting"); end
    end endgenerate

    // ---------- final coverage report ----------
    final begin
        $display("SVA_COVER no_write_when_full %0d", c_full);
        $display("SVA_COVER no_read_when_empty %0d", c_empty);
        $display("SVA_COVER gray_onehot_wr %0d", c_dowr);
        $display("SVA_COVER gray_onehot_rd %0d", c_dord);
        $display("SVA_COVER occ_bound_wr %0d", c_occ_full);
        $display("SVA_COVER occ_bound_rd %0d", c_occ_data);
        $display("SVA_COVER fwft_hold %0d", c_hold);
        $display("SVA_COVER reset_ptr_wr %0d", c_wrst);
        if (SRC_BACKPRESSURE == 0)
            $display("SVA_COVER drop_accounting %0d", c_ovf);
    end

endmodule

// Bind into every async_fifo instance.
bind async_fifo async_fifo_sva #(
    .ADDR_W(ADDR_W), .DEPTH(DEPTH), .CNT_W(CNT_W),
    .SRC_BACKPRESSURE(SRC_BACKPRESSURE)
) u_sva (
    .wr_clk(wr_clk), .wr_rst_n(wr_rst_n), .rd_clk(rd_clk), .rd_rst_n(rd_rst_n),
    .full(full), .empty(empty), .do_write(do_write), .do_read(do_read),
    .wr_gray(wr_gray), .rd_gray(rd_gray), .wr_bin(wr_bin), .rd_bin(rd_bin),
    .wr_occ(wr_occ), .rd_occ(rd_occ), .overflow(overflow), .drop_count(drop_count)
);
