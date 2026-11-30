`timescale 1ns/1ps

// axis_async_fifo: AXI-Stream wrapper around async_fifo.
//
//   s_axis_* (wr_clk)  ->  async_fifo  ->  m_axis_* (rd_clk)
//
// AXIS mode (SRC_BACKPRESSURE=1): s_axis_tready = ~full, so a compliant master
//   is backpressured and no data is dropped; s_axis_tlast rides through to
//   m_axis_tlast on the same word.
// Streaming mode (SRC_BACKPRESSURE=0): s_axis_tready is tied high (an ADC
//   source cannot be stalled); a beat arriving while full is dropped inside the
//   core and counted (overflow / overflow_sticky / drop_count). No tlast.
//
// m_axis is first-word-fall-through: tvalid = ~empty, tdata/tlast valid the
// same cycle, so no skid buffer is needed.

module axis_async_fifo #(
    parameter integer DATA_W            = 65,   // includes the tlast bit
    parameter integer ADDR_W            = 9,
    parameter integer SYNC_STAGES       = 2,
    parameter integer SRC_BACKPRESSURE  = 1,
    parameter integer ALMOST_FULL_MARGIN  = 16,
    parameter integer ALMOST_EMPTY_MARGIN = 16,
    parameter integer CNT_W             = 16,
    parameter         RAM_STYLE         = "distributed"
) (
    input  wire                  arst_n,

    // ---- slave stream (write domain) ----
    input  wire                  s_axis_aclk,
    input  wire [DATA_W-2:0]     s_axis_tdata,
    input  wire                  s_axis_tvalid,
    output wire                  s_axis_tready,
    input  wire                  s_axis_tlast,

    // ---- master stream (read domain) ----
    input  wire                  m_axis_aclk,
    output wire [DATA_W-2:0]     m_axis_tdata,
    output wire                  m_axis_tvalid,
    input  wire                  m_axis_tready,
    output wire                  m_axis_tlast,

    // ---- write-domain status ----
    output wire                  overflow,
    output wire                  overflow_sticky,
    output wire                  almost_full,
    output wire [ADDR_W:0]       wr_count,

    // ---- read-domain status / AXI-Lite plane ----
    output wire                  almost_empty,
    output wire [ADDR_W:0]       rd_count,
    input  wire                  stat_clear,
    output wire                  overflow_sticky_rd,
    output wire [CNT_W-1:0]      drop_count_rd,
    output wire                  drop_count_rd_valid
);

    wire        full, empty;
    wire [DATA_W-2:0] rd_data;
    wire        rd_last;

    // write side
    wire wr_en         = s_axis_tvalid;                     // core gates with ~full
    assign s_axis_tready = (SRC_BACKPRESSURE == 1) ? ~full : 1'b1;

    // read side
    assign m_axis_tvalid = ~empty;                          // FWFT
    assign m_axis_tdata  = rd_data;
    assign m_axis_tlast  = rd_last;
    wire rd_en           = m_axis_tvalid & m_axis_tready;

    async_fifo #(
        .DATA_W(DATA_W), .ADDR_W(ADDR_W), .SYNC_STAGES(SYNC_STAGES),
        .SRC_BACKPRESSURE(SRC_BACKPRESSURE),
        .ALMOST_FULL_MARGIN(ALMOST_FULL_MARGIN),
        .ALMOST_EMPTY_MARGIN(ALMOST_EMPTY_MARGIN),
        .CNT_W(CNT_W), .RAM_STYLE(RAM_STYLE)
    ) u_fifo (
        .arst_n(arst_n),
        .wr_clk(s_axis_aclk), .wr_en(wr_en), .wr_data(s_axis_tdata),
        .wr_last(s_axis_tlast),
        .full(full), .almost_full(almost_full), .wr_count(wr_count),
        .overflow(overflow), .overflow_sticky(overflow_sticky),
        .rd_clk(m_axis_aclk), .rd_en(rd_en), .rd_data(rd_data),
        .rd_last(rd_last), .empty(empty), .almost_empty(almost_empty),
        .rd_count(rd_count),
        .stat_clear(stat_clear), .overflow_sticky_rd(overflow_sticky_rd),
        .drop_count_rd(drop_count_rd), .drop_count_rd_valid(drop_count_rd_valid)
    );

endmodule
