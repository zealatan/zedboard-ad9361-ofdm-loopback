// corr_top.v — wires preamble_corr -> peak_detector for the Verilator bit-match TB.
`default_nettype none
module corr_top #(
    parameter integer WD         = 16,
    parameter integer LCORR      = 64,
    parameter integer F_FOLD     = 4,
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
    preamble_corr #(.WD(WD), .LCORR(LCORR), .F_FOLD(F_FOLD),
                    .GUARD(GUARD), .MAG_SHIFT(MAG_SHIFT)) u_corr (
        .clk(clk), .rst_n(rst_n),
        .s_axis_tdata(s_axis_tdata), .s_axis_tvalid(s_axis_tvalid),
        .s_axis_tready(s_axis_tready),
        .m_metric(m_metric), .m_valid(m_valid)
    );
    peak_detector #(.MET_W(MET_W), .P(P), .TAP_OFFSET(TAP_OFFSET),
                    .K_FLOOR(K_FLOOR), .THRESHOLD(THRESHOLD)) u_peak (
        .clk(clk), .rst_n(rst_n),
        .m_metric(m_metric), .m_valid(m_valid),
        .m_start(m_start), .lock(lock)
    );
endmodule
`default_nettype wire
