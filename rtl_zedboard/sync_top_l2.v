// sync_top_l2.v — L=2 (2 samples/clock) sync chain: timing (corr_top_tern L=2) -> fractional CFO
// estimate -> correction. AXIS in (2 samples/beat) -> corrected AXIS (2/beat) + {m_start,lock,ε}.
// De-interleaved, the corrected output equals the L=1 sync_top_l1 stream sample-for-sample.
// New file; sync_top_l1 and rtl_src/ are NOT modified. All valid/tag regs reset; tvalid ignored
// in reset; tready high (no backpressure).
`default_nettype none
module sync_top_l2 #(
    parameter integer WD         = 16,
    parameter integer P          = 74304,
    parameter integer TAP_OFFSET = 41,
    parameter integer NSC        = 256,
    parameter integer CP_LEN     = 32,
    parameter integer SYM_LEN    = 288,
    parameter integer M          = 4,
    parameter integer SKIP       = 2,
    parameter integer DEPTH      = 1024,        // corrector FIFO depth in beats
    parameter integer PHASE_W    = 16,
    parameter integer IDX_W      = $clog2(P)
)(
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire [2*2*WD-1:0]    s_axis_tdata,     // 2 samples/clock, {sample1,sample0}
    input  wire                 s_axis_tvalid,
    output wire                 s_axis_tready,
    output wire [2*2*WD-1:0]    m_axis_tdata,     // corrected, 2 samples/clock
    output wire                 m_axis_tvalid,
    output wire [IDX_W-1:0]     m_start,
    output wire                 lock,
    output reg  signed [PHASE_W-1:0] frac_phase,
    output reg                  frac_phase_valid
);
    localparam integer MET_W = WD + 1 + $clog2(64) + 1 + 1;   // corr_top_tern L param MET_W = 25
    wire [2*MET_W-1:0] met_unused;
    wire [1:0] corr_mvalid;
    corr_top_tern #(.WD(WD), .LCORR(64), .L(2), .P(P), .TAP_OFFSET(TAP_OFFSET)) u_corr (
        .clk(clk), .rst_n(rst_n),
        .s_axis_tdata(s_axis_tdata), .s_axis_tvalid(s_axis_tvalid),
        .s_axis_tready(s_axis_tready),
        .m_metric(met_unused), .m_valid(corr_mvalid),
        .m_start(m_start), .lock(lock));

    // scheduler: arm on lock rising, fstart = m_start + P (frame in the period after the boundary)
    reg lock_d, armed_once, arm_r;
    reg [31:0] fstart_r;
    always @(posedge clk) begin
        if (!rst_n) begin lock_d<=1'b0; armed_once<=1'b0; arm_r<=1'b0; fstart_r<=0; end
        else begin
            lock_d <= lock; arm_r <= 1'b0;
            if (lock && !lock_d && !armed_once) begin
                fstart_r <= m_start + P; arm_r <= 1'b1; armed_once <= 1'b1;
            end
        end
    end

    wire signed [PHASE_W-1:0] fp_w; wire signed [31:0] step_w; wire est_v;
    cfo_estimator_l2 #(.WD(WD), .NSC(NSC), .CP_LEN(CP_LEN), .SYM_LEN(SYM_LEN),
                       .M(M), .SKIP(SKIP), .PHASE_W(PHASE_W)) u_est (
        .clk(clk), .rst_n(rst_n), .s_axis_tdata(s_axis_tdata),
        .s_axis_tvalid(s_axis_tvalid), .s_axis_tready(),
        .arm(arm_r), .fstart(fstart_r),
        .frac_phase(fp_w), .step_word(step_w), .est_valid(est_v));

    always @(posedge clk) begin
        if (!rst_n) begin frac_phase<=0; frac_phase_valid<=1'b0; end
        else begin frac_phase_valid <= est_v; if (est_v) frac_phase <= fp_w; end
    end

    cfo_corrector_l2 #(.WD(WD), .DEPTH(DEPTH)) u_corr_rot (
        .clk(clk), .rst_n(rst_n), .s_axis_tdata(s_axis_tdata),
        .s_axis_tvalid(s_axis_tvalid), .s_axis_tready(),
        .step_word(step_w), .est_valid(est_v), .fstart(fstart_r),
        .m_axis_tdata(m_axis_tdata), .m_axis_tvalid(m_axis_tvalid));
endmodule
`default_nettype wire
