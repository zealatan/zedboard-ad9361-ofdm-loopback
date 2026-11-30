`timescale 1ns/1ps

// async_fifo: dual-clock asynchronous FIFO, gray-coded pointers, 2FF sync.
//
// Hand-written (no XPM / FIFO IP).  Structure follows the standard
// Cummings two-clock FIFO: binary+gray write/read pointers of (ADDR_W+1) bits
// (the extra MSB distinguishes full from empty), each pointer's GRAY form is
// 2FF-synchronized into the opposite domain, and full/empty are computed in
// their own domain from the synchronized opposite pointer -- so a stale synced
// pointer is always pessimistic (never reports more space/data than exists).
//
// Output is first-word-fall-through in both RAM_STYLE variants:
//   "distributed": rd_data shows mem[rd_ptr] combinationally (LUTRAM).
//   "block":       registered-read dual-clock RAM (BRAM-inferable) + a 2-entry
//                  output prefetch stage that keeps FWFT semantics; the read
//                  pointer advances on PREFETCH ISSUE, not on external pop, so
//                  external rd_count/empty/almost_empty include the prefetch
//                  occupancy (occ+inflight) and effective capacity is
//                  DEPTH + occ + inflight (<= DEPTH+3).  See
//                  docs/fwft_prefetch_plan.md for the state table.
//
// Streaming overflow (SRC_BACKPRESSURE=0): when a write is requested while
// full, the word is dropped at the tail; `overflow` pulses, `overflow_sticky`
// latches, and `drop_count` increments (saturating).  No tlast handling in
// streaming mode -- an ADC stream has no frame boundaries (rd_last := 0).
// In AXIS mode (SRC_BACKPRESSURE=1) the upstream honors ~full, no drops occur,
// and wr_last propagates to rd_last.
//
// Reset contract: one external arst_n, synchronized separately into each
// domain (async-assert / sync-deassert).  Partial per-domain reset is not
// supported.  See docs/cdc_async_fifo_plan.md.
//
// The wr-domain status (overflow_sticky, drop_count) is crossed to the read /
// AXI-Lite domain by status_cdc (sticky 2FF, drop_count request/ack snapshot,
// clear toggle).  stat_clear is an rd-domain level request.

module async_fifo #(
    parameter integer DATA_W            = 65,   // NCH*SAMPLE_W + 1 (tlast)
    parameter integer ADDR_W            = 9,    // depth = 2^ADDR_W
    parameter integer SYNC_STAGES       = 2,
    parameter integer SRC_BACKPRESSURE  = 1,    // 1=AXIS (no drop), 0=streaming (drop)
    parameter integer ALMOST_FULL_MARGIN  = 16,
    parameter integer ALMOST_EMPTY_MARGIN = 16,
    parameter integer CNT_W             = 16,   // drop-counter width (saturating)
    parameter         RAM_STYLE         = "distributed" // "distributed" | "block"
) (
    input  wire                  arst_n,        // single async reset, both domains

    // ---- write domain ----
    input  wire                  wr_clk,
    input  wire                  wr_en,         // write request
    input  wire [DATA_W-2:0]     wr_data,       // payload (DATA_W-1 bits)
    input  wire                  wr_last,       // tlast (AXIS mode only)
    output wire                  full,
    output wire                  almost_full,
    output wire [ADDR_W:0]       wr_count,
    output wire                  overflow,         // 1-cyc pulse on drop (streaming)
    output wire                  overflow_sticky,  // wr-domain latched drop flag

    // ---- read domain ----
    input  wire                  rd_clk,
    input  wire                  rd_en,         // read request
    output wire [DATA_W-2:0]     rd_data,
    output wire                  rd_last,
    output wire                  empty,
    output wire                  almost_empty,
    output wire [ADDR_W:0]       rd_count,

    // ---- status CDC (wr status read in rd/AXI-Lite domain) ----
    input  wire                  stat_clear,            // rd-domain clear request (level)
    output wire                  overflow_sticky_rd,    // 2FF-synced sticky
    output wire [CNT_W-1:0]      drop_count_rd,         // snapshot of drop_count
    output wire                  drop_count_rd_valid    // fresh-snapshot pulse
);

    localparam integer DEPTH = (1 << ADDR_W);

    // ---------------- gray <-> binary ----------------
    function [ADDR_W:0] bin2gray;
        input [ADDR_W:0] b;
        begin
            bin2gray = b ^ (b >> 1);
        end
    endfunction

    function [ADDR_W:0] gray2bin;
        input [ADDR_W:0] g;
        integer i;
        reg   [ADDR_W:0] b;
        begin
            b = g;
            for (i = 1; i <= ADDR_W; i = i + 1)
                b = b ^ (g >> i);
            gray2bin = b;
        end
    endfunction

    // ---------------- per-domain resets ----------------
    wire wr_rst_n, rd_rst_n;
    reset_sync #(.STAGES(SYNC_STAGES)) u_wr_rst (
        .clk(wr_clk), .arst_n(arst_n), .rst_n_sync(wr_rst_n));
    reset_sync #(.STAGES(SYNC_STAGES)) u_rd_rst (
        .clk(rd_clk), .arst_n(arst_n), .rst_n_sync(rd_rst_n));

    // ---------------- storage ----------------
    // "distributed": combinational read (LUTRAM).  "block": registered read
    // (BRAM-inferable); the attribute only matters in the block branch.
    (* ram_style = RAM_STYLE *) reg [DATA_W-1:0] mem [0:DEPTH-1];

    // Pointer registers declared up front (each crosses into the other domain).
    reg  [ADDR_W:0] wr_bin, wr_gray;
    reg  [ADDR_W:0] rd_bin, rd_gray;

    // ================= WRITE DOMAIN =================
    wire [ADDR_W:0] wr_bin_next  = wr_bin + 1'b1;
    wire [ADDR_W:0] wr_gray_next = bin2gray(wr_bin_next);

    // read-gray synchronized into write domain
    (* ASYNC_REG = "TRUE" *) reg [ADDR_W:0] rd_gray_wr1, rd_gray_wr2;
    always @(posedge wr_clk or negedge wr_rst_n) begin
        if (!wr_rst_n) begin
            rd_gray_wr1 <= {(ADDR_W+1){1'b0}};
            rd_gray_wr2 <= {(ADDR_W+1){1'b0}};
        end else begin
            rd_gray_wr1 <= rd_gray;
            rd_gray_wr2 <= rd_gray_wr1;
        end
    end

    // full: next write gray equals read gray with top two bits inverted
    assign full = (wr_gray_next ==
                   {~rd_gray_wr2[ADDR_W:ADDR_W-1], rd_gray_wr2[ADDR_W-2:0]});

    wire do_write = wr_en & ~full;
    assign overflow = (SRC_BACKPRESSURE == 0) ? (wr_en & full) : 1'b0;

    always @(posedge wr_clk) begin
        if (do_write)
            mem[wr_bin[ADDR_W-1:0]] <=
                {((SRC_BACKPRESSURE == 0) ? 1'b0 : wr_last), wr_data};
    end

    always @(posedge wr_clk or negedge wr_rst_n) begin
        if (!wr_rst_n) begin
            wr_bin  <= {(ADDR_W+1){1'b0}};
            wr_gray <= {(ADDR_W+1){1'b0}};
        end else if (do_write) begin
            wr_bin  <= wr_bin_next;
            wr_gray <= wr_gray_next;
        end
    end

    // occupancy (write side): wr_bin - gray2bin(synced rd_gray)
    wire [ADDR_W:0] rd_bin_wr = gray2bin(rd_gray_wr2);
    wire [ADDR_W:0] wr_occ    = wr_bin - rd_bin_wr;
    assign wr_count    = wr_occ;
    assign almost_full = (wr_occ >= (DEPTH - ALMOST_FULL_MARGIN));

    // drop counter + sticky (write domain), cleared by status_cdc's clear pulse
    wire clear_wr;
    reg  [CNT_W-1:0] drop_count;
    reg              sticky;
    always @(posedge wr_clk or negedge wr_rst_n) begin
        if (!wr_rst_n) begin
            drop_count <= {CNT_W{1'b0}};
            sticky     <= 1'b0;
        end else if (clear_wr) begin
            drop_count <= {CNT_W{1'b0}};
            sticky     <= 1'b0;
        end else if (overflow) begin
            sticky     <= 1'b1;
            if (drop_count != {CNT_W{1'b1}})   // saturate
                drop_count <= drop_count + 1'b1;
        end
    end
    assign overflow_sticky = sticky;

    // ================= READ DOMAIN =================
    wire [ADDR_W:0] rd_bin_next  = rd_bin + 1'b1;
    wire [ADDR_W:0] rd_gray_next = bin2gray(rd_bin_next);

    // write-gray synchronized into read domain
    (* ASYNC_REG = "TRUE" *) reg [ADDR_W:0] wr_gray_rd1, wr_gray_rd2;
    always @(posedge rd_clk or negedge rd_rst_n) begin
        if (!rd_rst_n) begin
            wr_gray_rd1 <= {(ADDR_W+1){1'b0}};
            wr_gray_rd2 <= {(ADDR_W+1){1'b0}};
        end else begin
            wr_gray_rd1 <= wr_gray;
            wr_gray_rd2 <= wr_gray_rd1;
        end
    end

    // ram_empty: pointer-level empty (words still in RAM), used by both styles.
    wire ram_empty = (rd_gray == wr_gray_rd2);

    // do_read = read-pointer advance.  distributed: external pop.  block:
    // prefetch issue.  Driven from the generate branch below.
    wire do_read;

    always @(posedge rd_clk or negedge rd_rst_n) begin
        if (!rd_rst_n) begin
            rd_bin  <= {(ADDR_W+1){1'b0}};
            rd_gray <= {(ADDR_W+1){1'b0}};
        end else if (do_read) begin
            rd_bin  <= rd_bin_next;
            rd_gray <= rd_gray_next;
        end
    end

    // RAM-level occupancy (words in RAM, excludes any prefetch stage)
    wire [ADDR_W:0] wr_bin_rd = gray2bin(wr_gray_rd2);
    wire [ADDR_W:0] ram_occ   = wr_bin_rd - rd_bin;

    // Debug/bind-visible prefetch state (tied off in the distributed branch)
    wire [1:0] dbg_occ;
    wire       dbg_inflight, dbg_issue;

    generate if (RAM_STYLE == "block") begin : g_block
        // ---- registered RAM read (1 rd_clk latency; BRAM-inferable) ----
        reg [DATA_W-1:0] ram_q;
        reg  [1:0] occ;
        reg        inflight;
        reg [DATA_W-1:0] slot0, slot1;

        wire pop   = rd_en & (occ != 2'd0);
        // prefetch whenever RAM has data and the buffer will have room
        wire issue = ~ram_empty & (({1'b0, occ} + {2'b0, inflight} - {2'b0, pop}) < 3'd2);
        assign do_read   = issue;
        wire arrive      = inflight;

        always @(posedge rd_clk) begin
            if (issue)
                ram_q <= mem[rd_bin[ADDR_W-1:0]];
        end

        always @(posedge rd_clk or negedge rd_rst_n) begin
            if (!rd_rst_n) begin
                occ      <= 2'd0;
                inflight <= 1'b0;
                slot0    <= {DATA_W{1'b0}};
                slot1    <= {DATA_W{1'b0}};
            end else begin
                inflight <= issue;
                occ      <= occ - {1'b0, pop} + {1'b0, arrive};
                // head: bypass an arriving word straight into slot0 when the
                // only held word is popped this cycle; shift on pop at occ==2
                if (pop && occ == 2'd1 && arrive)      slot0 <= ram_q;
                else if (pop && occ == 2'd2)           slot0 <= slot1;
                else if (!pop && occ == 2'd0 && arrive) slot0 <= ram_q;
                // tail: fill when a word arrives and slot0 stays held
                if (!pop && occ == 2'd1 && arrive)     slot1 <= ram_q;
                else if (pop && occ == 2'd2 && arrive) slot1 <= ram_q;
            end
        end

        assign empty   = (occ == 2'd0);
        assign rd_data = slot0[DATA_W-2:0];
        assign rd_last = slot0[DATA_W-1];
        // external count includes the prefetch stage (occ+inflight)
        assign rd_count     = ram_occ + {{(ADDR_W-1){1'b0}}, occ} + {{ADDR_W{1'b0}}, inflight};
        assign almost_empty = (rd_count <= ALMOST_EMPTY_MARGIN);

        assign dbg_occ = occ; assign dbg_inflight = inflight; assign dbg_issue = issue;
    end else begin : g_dist
        // ---- FWFT combinational read (unchanged original path) ----
        assign do_read = rd_en & ~ram_empty;
        wire [DATA_W-1:0] rd_word = mem[rd_bin[ADDR_W-1:0]];
        assign empty   = ram_empty;
        assign rd_data = rd_word[DATA_W-2:0];
        assign rd_last = rd_word[DATA_W-1];
        assign rd_count     = ram_occ;
        assign almost_empty = (ram_occ <= ALMOST_EMPTY_MARGIN);
        assign dbg_occ = 2'd0; assign dbg_inflight = 1'b0; assign dbg_issue = 1'b0;
    end endgenerate

    // ================= STATUS CDC =================
    status_cdc #(.CNT_W(CNT_W), .SYNC_STAGES(SYNC_STAGES)) u_status (
        .wr_clk(wr_clk), .wr_rst_n(wr_rst_n),
        .drop_count_wr(drop_count), .sticky_wr(sticky),
        .clear_wr(clear_wr),
        .rd_clk(rd_clk), .rd_rst_n(rd_rst_n),
        .stat_clear(stat_clear),
        .sticky_rd(overflow_sticky_rd),
        .drop_count_rd(drop_count_rd),
        .drop_count_rd_valid(drop_count_rd_valid));

endmodule
