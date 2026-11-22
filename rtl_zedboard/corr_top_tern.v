// corr_top_tern.v — ternary correlator + lock detector, L-parameterized.
//   L=1: scalar peak_detector (IDX_START=0; metric[0]=window 0, no drop).
//   L=2: peak_detect_l2 (2-input compare -> periodic max-hold at 2 metrics/clock).
// Datapath = preamble_corr_tern (0 DSP, ternary sign-select). MAG_SHIFT=0, ACC_W=24.
`default_nettype none
module corr_top_tern #(
    parameter integer WD         = 16,
    parameter integer LCORR      = 64,
    parameter integer L          = 2,
    parameter integer P          = 74304,
    parameter integer TAP_OFFSET = 41,
    parameter integer K_FLOOR    = 9,
    parameter integer THRESHOLD  = 4,
    parameter integer GUARD      = 1,
    parameter integer MET_W      = (WD + 1 + $clog2(LCORR) + GUARD + 1),  // ACC_W+1, MAG_SHIFT=0
    parameter integer IDX_W      = $clog2(P)
)(
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire [L*2*WD-1:0]    s_axis_tdata,
    input  wire                 s_axis_tvalid,
    output wire                 s_axis_tready,
    output wire [L*MET_W-1:0]   m_metric,
    output wire [L-1:0]         m_valid,
    output wire [IDX_W-1:0]     m_start,
    output wire                 lock
);
    preamble_corr_tern #(.WD(WD), .LCORR(LCORR), .L(L), .MAG_SHIFT(0), .GUARD(GUARD)) u_corr (
        .clk(clk), .rst_n(rst_n),
        .s_axis_tdata(s_axis_tdata), .s_axis_tvalid(s_axis_tvalid),
        .s_axis_tready(s_axis_tready), .m_metric(m_metric), .m_valid(m_valid)
    );
    generate
    if (L == 1) begin : PD1
        peak_detector #(.MET_W(MET_W), .P(P), .TAP_OFFSET(TAP_OFFSET),
                        .K_FLOOR(K_FLOOR), .THRESHOLD(THRESHOLD), .IDX_START(0)) u_pd (
            .clk(clk), .rst_n(rst_n), .m_metric(m_metric[MET_W-1:0]),
            .m_valid(m_valid[0]), .m_start(m_start), .lock(lock));
    end else begin : PD2
        peak_detect_l2 #(.MET_W(MET_W), .P(P), .TAP_OFFSET(TAP_OFFSET),
                         .K_FLOOR(K_FLOOR), .THRESHOLD(THRESHOLD)) u_pd (
            .clk(clk), .rst_n(rst_n), .m_metric(m_metric), .m_valid(m_valid),
            .m_start(m_start), .lock(lock));
    end
    endgenerate
endmodule
`default_nettype wire
