// corr_top_stream.v — full-chain: preamble_corr_stream (II=F_FOLD streaming, golden
// bit-exact) + peak_detector. Canonical top (the original corr_top uses preamble_corr,
// which has a known +1 leading-metric off-by-one; kept as reference only).
// peak_detector counts per m_valid (metric index), NOT per clock, so the II=2 metric
// cadence is transparent to it.
`default_nettype none
module corr_top_stream #(
    parameter integer WD         = 16,
    parameter integer LCORR      = 64,
    parameter integer F_FOLD     = 2,                 // II = F_FOLD = 2
    parameter integer P          = 74304,
    parameter integer TAP_OFFSET = 41,
    parameter integer K_FLOOR    = 9,
    parameter integer THRESHOLD  = 4,
    parameter integer MAG_SHIFT  = 16,
    parameter integer GUARD      = 1,
    parameter integer MET_W      = (2*WD + 1 + $clog2(LCORR) + GUARD + 1) - MAG_SHIFT,
    parameter integer IDX_W      = $clog2(P)
)(
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire [2*WD-1:0]      s_axis_tdata,
    input  wire                 s_axis_tvalid,
    output wire                 s_axis_tready,
    output wire [MET_W-1:0]     m_metric,
    output wire                 m_valid,
    output wire [IDX_W-1:0]     m_start,
    output wire                 lock
);
    preamble_corr_stream #(.WD(WD), .LCORR(LCORR), .F_FOLD(F_FOLD),
                           .GUARD(GUARD), .MAG_SHIFT(MAG_SHIFT)) u_corr (
        .clk(clk), .rst_n(rst_n),
        .s_axis_tdata(s_axis_tdata), .s_axis_tvalid(s_axis_tvalid),
        .s_axis_tready(s_axis_tready),
        .m_metric(m_metric), .m_valid(m_valid)
    );
    // IDX_START=1: the streaming core drops the k=0 window during warm-up, so its first
    // emitted metric is window 1 -> the index counter must start at 1 (re-indexing, no
    // datapath/pipeline/II change). This makes m_start match golden (44097) without a
    // scheduler rework. See stream_schedule.md / synth_results.md §8 STEP 6.
    peak_detector #(.MET_W(MET_W), .P(P), .TAP_OFFSET(TAP_OFFSET),
                    .K_FLOOR(K_FLOOR), .THRESHOLD(THRESHOLD), .IDX_START(1)) u_peak (
        .clk(clk), .rst_n(rst_n),
        .m_metric(m_metric), .m_valid(m_valid),
        .m_start(m_start), .lock(lock)
    );
endmodule
`default_nettype wire
