// TB wrapper: expose preamble_corr_ssr (L=2, LCORR=64) as a named Verilator top.
// Does NOT modify the DUT.
`default_nettype none
module corr_ssr_tb #(parameter integer WD=16, parameter integer LCORR=64,
                     parameter integer L=2, parameter integer MET_W=25)(
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire [L*2*WD-1:0]    s_axis_tdata,
    input  wire                 s_axis_tvalid,
    output wire                 s_axis_tready,
    output wire [L*MET_W-1:0]   m_metric,
    output wire [L-1:0]         m_valid
);
    preamble_corr_ssr #(.WD(WD), .LCORR(LCORR), .L(L)) u (
        .clk(clk), .rst_n(rst_n),
        .s_axis_tdata(s_axis_tdata), .s_axis_tvalid(s_axis_tvalid),
        .s_axis_tready(s_axis_tready), .m_metric(m_metric), .m_valid(m_valid));
endmodule
`default_nettype wire
