// sync_top_l1.v — L=1 synchronization chain: timing detection -> fractional CFO estimate ->
// CFO correction. AXIS in -> corrected AXIS out + {m_start, lock, frac_phase/eps, est_valid}.
//
//   corr_top_tern (canonical timing, 0 DSP) --lock/m_start--> scheduler
//   scheduler: on lock (period-boundary commit), fstart = m_start + P  (the frame in the NEXT
//              period, since the peak_detector commits at the boundary) -> arm the estimator
//   cfo_estimator: CP autocorr(M symbols) -> CORDIC -> frac_phase, step_word
//   cfo_corrector: delay FIFO (policy A) -> rotate the whole frame from fstart by exp(-j*theta)
//
// All three consume the same input stream. Corrected output lags input by the corrector FIFO
// depth. All valid/tag regs reset; tvalid ignored in reset; s_axis_tready high (no backpressure).
`default_nettype none
module sync_top_l1 #(
    parameter integer WD         = 16,
    parameter integer P          = 74304,
    parameter integer TAP_OFFSET = 41,
    parameter integer NSC        = 256,
    parameter integer CP_LEN     = 32,
    parameter integer SYM_LEN    = 288,
    parameter integer M          = 4,
    parameter integer SKIP       = 2,
    parameter integer DEPTH      = 2048,
    parameter integer PHASE_W    = 16,
    parameter integer IDX_W      = $clog2(P)
)(
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire [2*WD-1:0]      s_axis_tdata,     // {Q,I}
    input  wire                 s_axis_tvalid,
    output wire                 s_axis_tready,
    // corrected output stream
    output wire [2*WD-1:0]      m_axis_tdata,
    output wire                 m_axis_tvalid,
    // status
    output wire [IDX_W-1:0]     m_start,
    output wire                 lock,
    output reg  signed [PHASE_W-1:0] frac_phase,
    output reg                  frac_phase_valid
);
    // ---- timing: canonical ternary correlator (0 DSP) ----
    wire [PHASE_W+8:0] met_unused;    // sized loosely; corr_top_tern drives its own MET_W
    wire corr_mvalid;
    corr_top_tern #(.WD(WD), .LCORR(64), .L(1), .P(P), .TAP_OFFSET(TAP_OFFSET)) u_corr (
        .clk(clk), .rst_n(rst_n),
        .s_axis_tdata(s_axis_tdata), .s_axis_tvalid(s_axis_tvalid),
        .s_axis_tready(s_axis_tready),
        .m_metric(met_unused), .m_valid(corr_mvalid),
        .m_start(m_start), .lock(lock));

    // ---- scheduler: arm the estimator on lock rising, fstart = m_start + P (next period) ----
    reg lock_d, armed_once, arm_r;
    reg [31:0] fstart_r;
    always @(posedge clk) begin
        if (!rst_n) begin lock_d<=1'b0; armed_once<=1'b0; arm_r<=1'b0; fstart_r<=0; end
        else begin
            lock_d <= lock;
            arm_r  <= 1'b0;
            if (lock && !lock_d && !armed_once) begin
                fstart_r   <= m_start + P;          // frame in the period AFTER the boundary lock
                arm_r      <= 1'b1;
                armed_once <= 1'b1;
            end
        end
    end

    // ---- fractional CFO estimate ----
    wire signed [PHASE_W-1:0] fp_w;
    wire signed [31:0]        step_w;
    wire                      est_v;
    cfo_estimator #(.WD(WD), .NSC(NSC), .CP_LEN(CP_LEN), .SYM_LEN(SYM_LEN),
                    .M(M), .SKIP(SKIP), .PHASE_W(PHASE_W)) u_est (
        .clk(clk), .rst_n(rst_n), .s_axis_tdata(s_axis_tdata),
        .s_axis_tvalid(s_axis_tvalid), .s_axis_tready(),
        .arm(arm_r), .fstart(fstart_r),
        .frac_phase(fp_w), .step_word(step_w), .est_valid(est_v));

    always @(posedge clk) begin
        if (!rst_n) begin frac_phase<=0; frac_phase_valid<=1'b0; end
        else begin
            frac_phase_valid <= est_v;
            if (est_v) frac_phase <= fp_w;
        end
    end

    // ---- CFO correction (policy A, delay buffer) ----
    cfo_corrector #(.WD(WD), .DEPTH(DEPTH)) u_corr_rot (
        .clk(clk), .rst_n(rst_n), .s_axis_tdata(s_axis_tdata),
        .s_axis_tvalid(s_axis_tvalid), .s_axis_tready(),
        .step_word(step_w), .est_valid(est_v), .fstart(fstart_r),
        .m_axis_tdata(m_axis_tdata), .m_axis_tvalid(m_axis_tvalid));
endmodule
`default_nettype wire
