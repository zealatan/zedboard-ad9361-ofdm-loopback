`timescale 1ns/1ps
// =============================================================================
//  iq_capture_multibank.v   (STREAMING FIX — three-bank capture front-end)
//
//  PURPOSE
//    Successor to iq_capture_pingpong for TRUE sustained 1-sample/clock ingest
//    of back-to-back frames. The 2026-11-18 throughput audit measured two input
//    stall mechanisms in the ping-pong front-end:
//      (a) 2-4 idle cycles at every frame boundary (capture FSM IDLE round trip
//          before the next buffer is armed);
//      (b) 645-650 idle cycles per frame because a bank stayed owned through
//          BOTH analysis (frame det + timing/CFO) AND the 4032-sample replay -
//          bank lifetime ~2.13 frame periods > what 2 banks can hide.
//    Fixes here:
//      (a) the NEXT free bank is PRE-ARMED while the current one captures; the
//          active bank switches on the tlast beat itself -> 0-cycle handover.
//      (b) THREE banks with a split ownership pipeline and TWO read ports:
//              FREE -> CAPTURING -> OCCUPIED -> ANALYSIS -> PLAYBACK -> FREE
//          so capture(k+2), analysis(k+1) and playback(k) proceed concurrently
//          (each in its own bank, each with its own read path).
//
//  OWNERSHIP / HANDOFF PROTOCOL (frac_cfo_frame_corrector_top)
//    buf_ready  : level - next-in-order captured bank waiting, analysis idle
//    buf_len    : sample count of that bank
//    ana_take   : 1-cyc - analysis claims the ready bank (read port A follows)
//    ana_pass   : 1-cyc - analysis done; bank ownership moves to the playback
//                 stage (1-deep pass queue) WITHOUT freeing it
//    ana_abort  : 1-cyc - analysis failed (no frame); bank returns to the pool
//    play_ready : level - a passed bank is waiting for the playback engine
//    play_take  : 1-cyc - playback engine claims it (read port B follows)
//    play_free  : 1-cyc - playback finished reading; bank returns to the pool
//
//  A bank is never recycled for capture while owned by analysis, the pass
//  queue, or playback, so no frame can be overwritten before it is consumed;
//  if processing ever falls behind, s_axis_tready drops (no silent loss).
//
//  Capture order == analysis order == playback order (FIFO, mod-3 pointers +
//  the 1-deep pass queue). Synthesizable Verilog-2001.
// =============================================================================
module iq_capture_multibank #(
    parameter integer DATA_WIDTH = 32,
    parameter integer CAP_AW     = 13,         // per-bank DEPTH = 2^CAP_AW
    parameter integer CAP_LEN    = 4160        // synthetic per-frame tlast (0=off)
)(
    input  wire                   aclk,
    input  wire                   aresetn,

    // ---- AXI-Stream ingest (continuous) ----
    input  wire [DATA_WIDTH-1:0]  s_axis_tdata,
    input  wire                   s_axis_tvalid,
    output wire                   s_axis_tready,
    input  wire                   s_axis_tlast,

    // ---- analysis-stage handoff ----
    output wire                   buf_ready,
    output wire [CAP_AW:0]        buf_len,
    input  wire                   ana_take,
    input  wire                   ana_pass,
    input  wire                   ana_abort,

    // ---- playback-stage handoff ----
    output wire                   play_ready,
    input  wire                   play_take,
    input  wire                   play_free,

    // ---- read port A : analysis (frame_detector / timing_frac_cfo) ----
    input  wire                   a_rd_en,
    input  wire [CAP_AW-1:0]      a_rd_addr,
    output wire [DATA_WIDTH-1:0]  a_rd_data,

    // ---- read port B : playback (corrected-slot replay) ----
    input  wire                   b_rd_en,
    input  wire [CAP_AW-1:0]      b_rd_addr,
    output wire [DATA_WIDTH-1:0]  b_rd_data,

    // ---- status / diagnostics ----
    output wire                   all_full,       // no free bank (ingest stalls)
    output reg                    cap_overflow,   // beat offered while stalled
    output wire [1:0]             dbg_active_bank,
    output wire [3:0]             dbg_bank_busy   // {play,ana} owners valid etc.
);
    localparam integer DEPTH  = (1 << CAP_AW);
    localparam integer NBANKS = 3;

    // ---- per-bank state ----
    reg  [NBANKS-1:0]  occ;            // captured, waiting for analysis
    reg  [CAP_AW:0]    len   [0:NBANKS-1];
    reg  [1:0]         cap_active;     // bank currently receiving samples
    reg                cap_active_v;
    reg  [1:0]         cap_armed;      // pre-armed next capture bank
    reg                cap_armed_v;
    reg  [1:0]         ana_next;       // FIFO: next bank to analyze
    reg  [1:0]         ana_bank;       // analysis-owned
    reg                ana_busy;
    reg  [1:0]         pass_bank;      // 1-deep analysis->playback queue
    reg                pass_v;
    reg  [1:0]         play_bank;      // playback-owned
    reg                play_busy;

    // ---- per-bank wires ----
    wire                   tready_n [0:NBANKS-1];
    wire                   cdone_n  [0:NBANKS-1];
    wire                   busy_n   [0:NBANKS-1];
    wire [CAP_AW:0]        scnt_n   [0:NBANKS-1];
    wire [DATA_WIDTH-1:0]  ardd_n   [0:NBANKS-1];
    wire [DATA_WIDTH-1:0]  brdd_n   [0:NBANKS-1];
    reg  [NBANKS-1:0]      cs;        // capture_start pulses

    // bank free = not holding/receiving/owned anywhere
    wire [NBANKS-1:0] bank_free;
    genvar gb;
    generate
        for (gb = 0; gb < NBANKS; gb = gb + 1) begin : g_free
            assign bank_free[gb] =
                !occ[gb] && !busy_n[gb] &&
                !(cap_active_v && cap_active == gb[1:0]) &&
                !(cap_armed_v  && cap_armed  == gb[1:0]) &&
                !(ana_busy     && ana_bank   == gb[1:0]) &&
                !(pass_v       && pass_bank  == gb[1:0]) &&
                !(play_busy    && play_bank  == gb[1:0]);
        end
    endgenerate

    // mod-3 increment
    function [1:0] inc3;
        input [1:0] v;
        begin
            inc3 = (v == 2'd2) ? 2'd0 : v + 2'd1;
        end
    endfunction

    // ---- ingest routing: only the ACTIVE bank sees tvalid ----
    wire vld0 = s_axis_tvalid && cap_active_v && (cap_active == 2'd0);
    wire vld1 = s_axis_tvalid && cap_active_v && (cap_active == 2'd1);
    wire vld2 = s_axis_tvalid && cap_active_v && (cap_active == 2'd2);
    assign s_axis_tready = cap_active_v ? tready_n[cap_active] : 1'b0;

    // ---- frame-boundary termination (CAP_LEN) ----
    wire             cap_accept = s_axis_tvalid && s_axis_tready;
    reg  [CAP_AW:0]  cap_cnt;
    localparam [CAP_AW:0] CAP_LEN_M1 = CAP_LEN[CAP_AW:0] - { {CAP_AW{1'b0}}, 1'b1 };
    wire             force_last = (CAP_LEN > 0) && cap_active_v &&
                                  (cap_cnt == CAP_LEN_M1);
    wire             eff_tlast  = s_axis_tlast || force_last;
    wire             frame_end  = cap_accept && eff_tlast;

    always @(posedge aclk) begin
        if (!aresetn)            cap_cnt <= {(CAP_AW+1){1'b0}};
        else if (frame_end)      cap_cnt <= {(CAP_AW+1){1'b0}};
        else if (cap_accept)     cap_cnt <= cap_cnt + 1'b1;
    end

    // ---- handoff status ----
    assign buf_ready  = !ana_busy && occ[ana_next];
    assign buf_len    = len[ana_next];
    assign play_ready = pass_v && !play_busy;
    assign all_full   = !cap_active_v;
    assign dbg_active_bank = cap_active;
    assign dbg_bank_busy   = {play_busy, pass_v, ana_busy, cap_active_v};

    // ---- control ----
    integer i;
    always @(posedge aclk) begin
        if (!aresetn) begin
            occ          <= {NBANKS{1'b0}};
            cap_active   <= 2'd0;
            cap_active_v <= 1'b0;
            cap_armed    <= 2'd0;
            cap_armed_v  <= 1'b0;
            ana_next     <= 2'd0;
            ana_bank     <= 2'd0;
            ana_busy     <= 1'b0;
            pass_bank    <= 2'd0;
            pass_v       <= 1'b0;
            play_bank    <= 2'd0;
            play_busy    <= 1'b0;
            cs           <= {NBANKS{1'b0}};
            cap_overflow <= 1'b0;
            for (i = 0; i < NBANKS; i = i + 1) len[i] <= {(CAP_AW+1){1'b0}};
        end else begin
            cs           <= {NBANKS{1'b0}};
            cap_overflow <= s_axis_tvalid && !s_axis_tready;  // audit visibility

            // -- promote: no active bank yet (cold start / fell behind) --
            if (!cap_active_v && cap_armed_v) begin
                cap_active   <= cap_armed;
                cap_active_v <= 1'b1;
                cap_armed_v  <= 1'b0;
            end

            // -- pre-arm the next capture bank (any free bank, FIFO order:
            //    the bank AFTER the active one; falls back to any free) --
            if (!cap_armed_v) begin
                if (cap_active_v) begin
                    if (bank_free[inc3(cap_active)]) begin
                        cap_armed   <= inc3(cap_active);
                        cap_armed_v <= 1'b1;
                        cs[inc3(cap_active)] <= 1'b1;
                    end
                end else begin
                    // cold start: arm bank ana_next's capture slot (bank 0 first)
                    if (bank_free[ana_next]) begin
                        cap_armed   <= ana_next;
                        cap_armed_v <= 1'b1;
                        cs[ana_next] <= 1'b1;
                    end
                end
            end

            // -- frame boundary: finish active bank, switch to pre-armed --
            if (frame_end) begin
                occ[cap_active] <= 1'b1;
                len[cap_active] <= scnt_n[cap_active] + 1'b1; // incl. this beat
                if (cap_armed_v) begin
                    cap_active   <= cap_armed;
                    cap_armed_v  <= 1'b0;   // re-armed next cycle
                    // cap_active_v stays 1 -> ZERO-cycle handover
                end else begin
                    cap_active_v <= 1'b0;   // fell behind: ingest stalls
                end
            end

            // -- analysis handoff --
            if (ana_take && !ana_busy && occ[ana_next]) begin
                ana_busy      <= 1'b1;
                ana_bank      <= ana_next;
                occ[ana_next] <= 1'b0;
                ana_next      <= inc3(ana_next);
            end
            if (ana_pass && ana_busy && !pass_v) begin
                pass_bank <= ana_bank;
                pass_v    <= 1'b1;
                ana_busy  <= 1'b0;
            end
            if (ana_abort && ana_busy) begin
                ana_busy  <= 1'b0;          // bank returns to the free pool
            end

            // -- playback handoff --
            if (play_take && pass_v && !play_busy) begin
                play_bank <= pass_bank;
                play_busy <= 1'b1;
                pass_v    <= 1'b0;
            end
            if (play_free && play_busy) begin
                play_busy <= 1'b0;          // bank returns to the free pool
            end
        end
    end

    // ---- read-port muxes (owners are stable while reads are in flight) ----
    assign a_rd_data = ardd_n[ana_bank];
    assign b_rd_data = brdd_n[play_bank];

    // ---- three capture banks, each a true-dual-read iq_frame_buffer pair ----
    // Each bank uses ONE iq_frame_buffer whose single read port serves the
    // CURRENT owner. Analysis and playback never own the same bank, and each
    // bank is read by at most one stage at a time, so per-bank port sharing is
    // conflict-free: port select = (play_busy && play_bank==i).
    genvar gk;
    generate
        for (gk = 0; gk < NBANKS; gk = gk + 1) begin : g_banks
            wire b_owns = (play_busy && play_bank == gk[1:0]);
            wire        rd_en_i   = b_owns ? b_rd_en   : a_rd_en &&
                                              (ana_busy && ana_bank == gk[1:0]);
            wire [CAP_AW-1:0] rd_addr_i = b_owns ? b_rd_addr : a_rd_addr;
            wire [DATA_WIDTH-1:0] rdd_i;
            assign ardd_n[gk] = rdd_i;
            assign brdd_n[gk] = rdd_i;

            iq_frame_buffer #(
                .DATA_WIDTH (DATA_WIDTH),
                .ADDR_WIDTH (CAP_AW),
                .DEPTH      (DEPTH)
            ) u_buf (
                .aclk          (aclk),
                .aresetn       (aresetn),
                .capture_start (cs[gk]),
                .s_axis_tdata  (s_axis_tdata),
                .s_axis_tvalid ((gk == 0) ? vld0 : (gk == 1) ? vld1 : vld2),
                .s_axis_tready (tready_n[gk]),
                .s_axis_tlast  (eff_tlast),
                .wb_en         (1'b0),
                .wb_addr       ({CAP_AW{1'b0}}),
                .wb_data       ({DATA_WIDTH{1'b0}}),
                .rd_en         (rd_en_i),
                .rd_addr       (rd_addr_i),
                .rd_data       (rdd_i),
                .wr_ptr        (),
                .sample_count  (scnt_n[gk]),
                .capture_done  (cdone_n[gk]),
                .busy          (busy_n[gk]),
                .full          ()
            );
        end
    endgenerate

    wire _unused = &{1'b0, cdone_n[0], cdone_n[1], cdone_n[2], buf_len[CAP_AW]};

endmodule
