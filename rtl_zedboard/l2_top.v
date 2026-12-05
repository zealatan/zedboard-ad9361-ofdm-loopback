// l2_top.v — L=2 integration top: radio-domain capture -> processing domain.
//
//   s_axis (write clk, e.g. 122.88 MHz, 2 samples/beat, no backpressure)
//     -> axis_async_fifo  (CDC, DATA_W=65 = 64b payload + sideband, streaming
//                          mode: overflow -> drop + exact count, never stall)
//     -> rate_adapter     (proc clk, halfband ÷2 cascade, D = 1/2/4/8)
//     -> sync_top_l2      (proc clk, timing + CFO estimate/correct)
//
// Both proc-domain blocks are free-running (tready high); the FIFO read side
// is therefore always-ready and the only flow control in the system is the
// FIFO's own overflow-drop policy at the write boundary.
//
// Clock plan (stage-3 operating point): write 122.88 MHz / proc 123 MHz —
// the reader is never slower on average, so steady-state occupancy stays at
// the bottom and overflow count must be zero (soaked in cdc_fifo_gates T11).
`default_nettype none
module l2_top #(
    parameter         RAM_STYLE  = "distributed",  // FIFO RAM style
    parameter integer ADDR_W     = 9,
    parameter integer WD         = 16,
    parameter integer P          = 74304,
    parameter integer TAP_OFFSET = 41,
    parameter integer NSC        = 256,
    parameter integer CP_LEN     = 32,
    parameter integer SYM_LEN    = 288,
    parameter integer M          = 4,
    parameter integer SKIP       = 2,
    parameter integer DEPTH      = 1024,
    parameter integer PHASE_W    = 16,
    parameter integer IDX_W      = $clog2(P)
)(
    input  wire                 arst_n,          // async, both domains (synced inside)

    // ---- capture / write domain ----
    input  wire                 s_axis_aclk,
    input  wire [4*WD-1:0]      s_axis_tdata,    // {q1,i1,q0,i0}
    input  wire                 s_axis_tvalid,
    output wire                 overflow,        // write-domain status
    output wire                 almost_full,
    output wire [ADDR_W:0]      wr_count,

    // ---- processing / read domain ----
    input  wire                 proc_clk,
    input  wire [1:0]           d_sel,           // 00:D=1 01:D=2 10:D=4 11:D=8
    input  wire                 stat_clear,      // read-domain status plane
    output wire                 overflow_sticky_rd,
    output wire [15:0]          drop_count_rd,
    output wire                 drop_count_rd_valid,

    output wire [4*WD-1:0]      m_axis_tdata,    // corrected stream, 2 samp/beat
    output wire                 m_axis_tvalid,
    output wire [IDX_W-1:0]     m_start,
    output wire                 lock,
    output wire signed [PHASE_W-1:0] frac_phase,
    output wire                 frac_phase_valid
);

    // processing-domain synchronous reset
    wire proc_rst_n;
    reset_sync u_rsync (.clk(proc_clk), .arst_n(arst_n), .rst_n_sync(proc_rst_n));

    // ---- CDC FIFO (streaming: source cannot be backpressured) ----
    wire [4*WD-1:0] f_tdata;
    wire            f_tvalid;
    axis_async_fifo #(
        .DATA_W(4*WD+1), .ADDR_W(ADDR_W), .SYNC_STAGES(2),
        .SRC_BACKPRESSURE(0), .RAM_STYLE(RAM_STYLE)
    ) u_fifo (
        .arst_n(arst_n),
        .s_axis_aclk(s_axis_aclk), .s_axis_tdata(s_axis_tdata),
        .s_axis_tvalid(s_axis_tvalid), .s_axis_tready(), .s_axis_tlast(1'b0),
        .m_axis_aclk(proc_clk), .m_axis_tdata(f_tdata), .m_axis_tvalid(f_tvalid),
        .m_axis_tready(1'b1), .m_axis_tlast(),
        .overflow(overflow), .overflow_sticky(), .almost_full(almost_full),
        .wr_count(wr_count), .almost_empty(), .rd_count(),
        .stat_clear(stat_clear), .overflow_sticky_rd(overflow_sticky_rd),
        .drop_count_rd(drop_count_rd), .drop_count_rd_valid(drop_count_rd_valid));

    // ---- rate adapter (free-running) ----
    wire [4*WD-1:0] r_tdata;
    wire            r_tvalid;
    rate_adapter #(.WD(WD), .L(2)) u_rate (
        .clk(proc_clk), .rst_n(proc_rst_n), .d_sel(d_sel),
        .s_axis_tdata(f_tdata), .s_axis_tvalid(f_tvalid), .s_axis_tready(),
        .m_axis_tdata(r_tdata), .m_axis_tvalid(r_tvalid));

    // ---- sync chain ----
    sync_top_l2 #(.WD(WD), .P(P), .TAP_OFFSET(TAP_OFFSET), .NSC(NSC),
                  .CP_LEN(CP_LEN), .SYM_LEN(SYM_LEN), .M(M), .SKIP(SKIP),
                  .DEPTH(DEPTH), .PHASE_W(PHASE_W)) u_sync (
        .clk(proc_clk), .rst_n(proc_rst_n),
        .s_axis_tdata(r_tdata), .s_axis_tvalid(r_tvalid), .s_axis_tready(),
        .m_axis_tdata(m_axis_tdata), .m_axis_tvalid(m_axis_tvalid),
        .m_start(m_start), .lock(lock),
        .frac_phase(frac_phase), .frac_phase_valid(frac_phase_valid));

endmodule
`default_nettype wire
