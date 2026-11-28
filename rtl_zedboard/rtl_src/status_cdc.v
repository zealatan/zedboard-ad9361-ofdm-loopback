`timescale 1ns/1ps

// status_cdc: cross the FIFO's write-domain status to the read/AXI-Lite domain
// (and the software clear back), without flat-2FF'ing a multi-bit bus.
//
// Three crossings (see docs/cdc_async_fifo_plan.md "Status-signal CDC"):
//   1. sticky_wr -> sticky_rd        : plain 2FF (single stable level).
//   2. stat_clear (rd) -> clear_wr   : toggle handshake (rising edge of the
//      rd-domain level request flips a toggle, 2FF-synced into wr, edge-
//      detected to one wr_clk clear pulse).
//   3. drop_count_wr -> drop_count_rd: request/ack snapshot handshake. The rd
//      side flips a request toggle; the wr side latches drop_count into a
//      holding register and flips an ack toggle; the rd side samples the (now
//      static) holding register once ack is seen, pulses *_valid, and issues
//      the next request. The held bus is stable during sampling, so no gray
//      coding is needed -- chosen because drop_count is polled telemetry, not
//      a control input, so a few cycles of request latency are irrelevant.
//
// All sync flops carry ASYNC_REG for placement; Phase 2 adds the matching
// set_max_delay/set_bus_skew constraints and report_cdc coverage.

module status_cdc #(
    parameter integer CNT_W       = 16,
    parameter integer SYNC_STAGES = 2
) (
    // write domain (status source)
    input  wire              wr_clk,
    input  wire              wr_rst_n,
    input  wire [CNT_W-1:0]  drop_count_wr,
    input  wire              sticky_wr,
    output wire              clear_wr,       // one-wr_clk clear pulse

    // read / AXI-Lite domain
    input  wire              rd_clk,
    input  wire              rd_rst_n,
    input  wire              stat_clear,     // level request from a register write
    output wire              sticky_rd,      // 2FF-synced sticky
    output reg  [CNT_W-1:0]  drop_count_rd,  // snapshot
    output reg               drop_count_rd_valid
);

    // ---------------- 1. sticky_wr -> rd (2FF) ----------------
    (* ASYNC_REG = "TRUE" *) reg [SYNC_STAGES-1:0] sticky_sync;
    always @(posedge rd_clk or negedge rd_rst_n) begin
        if (!rd_rst_n)
            sticky_sync <= {SYNC_STAGES{1'b0}};
        else
            sticky_sync <= {sticky_sync[SYNC_STAGES-2:0], sticky_wr};
    end
    assign sticky_rd = sticky_sync[SYNC_STAGES-1];

    // ---------------- 2. clear toggle (rd -> wr) ----------------
    reg clear_tog_rd, stat_clear_d;
    always @(posedge rd_clk or negedge rd_rst_n) begin
        if (!rd_rst_n) begin
            clear_tog_rd <= 1'b0;
            stat_clear_d <= 1'b0;
        end else begin
            stat_clear_d <= stat_clear;
            if (stat_clear & ~stat_clear_d)      // rising edge of clear request
                clear_tog_rd <= ~clear_tog_rd;
        end
    end

    (* ASYNC_REG = "TRUE" *) reg [SYNC_STAGES-1:0] clr_sync;
    reg clr_sync_d;
    always @(posedge wr_clk or negedge wr_rst_n) begin
        if (!wr_rst_n) begin
            clr_sync   <= {SYNC_STAGES{1'b0}};
            clr_sync_d <= 1'b0;
        end else begin
            clr_sync   <= {clr_sync[SYNC_STAGES-2:0], clear_tog_rd};
            clr_sync_d <= clr_sync[SYNC_STAGES-1];
        end
    end
    assign clear_wr = clr_sync[SYNC_STAGES-1] ^ clr_sync_d;   // one pulse per toggle

    // ---------------- 3. drop_count snapshot (req/ack handshake) ----------------
    // wr side: on a request-toggle edge, latch drop_count and flip ack.
    reg              req_tog_rd;               // rd domain
    reg              ack_tog_wr;               // wr domain
    reg [CNT_W-1:0]  snap_wr;                  // wr-domain holding register

    (* ASYNC_REG = "TRUE" *) reg [SYNC_STAGES-1:0] req_sync;
    reg req_sync_d;
    always @(posedge wr_clk or negedge wr_rst_n) begin
        if (!wr_rst_n) begin
            req_sync   <= {SYNC_STAGES{1'b0}};
            req_sync_d <= 1'b0;
            ack_tog_wr <= 1'b0;
            snap_wr    <= {CNT_W{1'b0}};
        end else begin
            req_sync   <= {req_sync[SYNC_STAGES-2:0], req_tog_rd};
            req_sync_d <= req_sync[SYNC_STAGES-1];
            if (req_sync[SYNC_STAGES-1] ^ req_sync_d) begin  // request edge
                snap_wr    <= drop_count_wr;                 // latch stable copy
                ack_tog_wr <= ~ack_tog_wr;
            end
        end
    end

    // rd side: when ack matches request (round complete / idle), sample and reissue.
    (* ASYNC_REG = "TRUE" *) reg [SYNC_STAGES-1:0] ack_sync;
    always @(posedge rd_clk or negedge rd_rst_n) begin
        if (!rd_rst_n) begin
            ack_sync            <= {SYNC_STAGES{1'b0}};
            req_tog_rd          <= 1'b0;
            drop_count_rd       <= {CNT_W{1'b0}};
            drop_count_rd_valid <= 1'b0;
        end else begin
            ack_sync            <= {ack_sync[SYNC_STAGES-2:0], ack_tog_wr};
            drop_count_rd_valid <= 1'b0;
            if (ack_sync[SYNC_STAGES-1] == req_tog_rd) begin // complete (or initial idle)
                drop_count_rd       <= snap_wr;              // snap_wr static here
                drop_count_rd_valid <= 1'b1;
                req_tog_rd          <= ~req_tog_rd;          // start next request
            end
        end
    end

endmodule
