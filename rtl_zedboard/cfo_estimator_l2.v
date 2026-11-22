// cfo_estimator_l2.v — fractional CFO estimate for the L=2 (2 samples/clock) chain.
// Identical to cfo_estimator except the CP autocorrelation is the 2-sample cfo_cp_autocorr_l2;
// the top-32 slice, CORDIC (unmodified rtl_src/cordic_atan2), and step_word=frac_phase<<8 are the
// SAME (estimation is once per frame, rate-independent). frac_phase/step bit-identical to L=1.
`default_nettype none
module cfo_estimator_l2 #(
    parameter integer WD      = 16,
    parameter integer NSC     = 256,
    parameter integer CP_LEN  = 32,
    parameter integer SYM_LEN = 288,
    parameter integer M       = 4,
    parameter integer SKIP    = 2,
    parameter integer GUARD   = 1,
    parameter integer ACC_W   = 2*WD + 1 + $clog2(CP_LEN*M) + GUARD,
    parameter integer PHASE_W = 16,
    parameter integer CORD_LAT= 15
)(
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire [2*2*WD-1:0]    s_axis_tdata,     // 2 samples/clock
    input  wire                 s_axis_tvalid,
    output wire                 s_axis_tready,
    input  wire                 arm,
    input  wire [31:0]          fstart,
    output reg  signed [PHASE_W-1:0] frac_phase,
    output reg  signed [31:0]        step_word,
    output reg                       est_valid
);
    wire signed [ACC_W-1:0] r_i, r_q;
    wire r_valid;
    cfo_cp_autocorr_l2 #(.WD(WD), .NSC(NSC), .CP_LEN(CP_LEN), .SYM_LEN(SYM_LEN),
                         .M(M), .SKIP(SKIP), .GUARD(GUARD)) u_ac (
        .clk(clk), .rst_n(rst_n), .s_axis_tdata(s_axis_tdata),
        .s_axis_tvalid(s_axis_tvalid), .s_axis_tready(s_axis_tready),
        .arm(arm), .fstart(fstart), .r_i(r_i), .r_q(r_q), .r_valid(r_valid));

    localparam integer SH = ACC_W - 32;
    wire signed [31:0] Is = r_i >>> SH;
    wire signed [31:0] Qs = r_q >>> SH;
    reg signed [31:0] cI, cQ; reg cstart;
    always @(posedge clk) begin
        if (!rst_n) begin cI<=0; cQ<=0; cstart<=1'b0; end
        else begin cstart <= r_valid; if (r_valid) begin cI<=Is; cQ<=Qs; end end
    end
    wire [PHASE_W-1:0] cordic_phase; wire cordic_valid;
    cordic_atan2 #(.INPUT_WIDTH(32), .PHASE_WIDTH(PHASE_W), .LATENCY(CORD_LAT)) u_cordic (
        .aclk(clk), .aresetn(rst_n), .s_axis_cartesian_tdata({cQ, cI}),
        .s_axis_cartesian_tvalid(cstart), .s_axis_cartesian_tready(),
        .m_axis_dout_tdata(cordic_phase), .m_axis_dout_tvalid(cordic_valid));
    always @(posedge clk) begin
        if (!rst_n) begin frac_phase<=0; step_word<=0; est_valid<=1'b0; end
        else begin
            est_valid <= cordic_valid;
            if (cordic_valid) begin
                frac_phase <= $signed(cordic_phase);
                step_word  <= {{8{cordic_phase[PHASE_W-1]}}, cordic_phase, 8'h00};
            end
        end
    end
endmodule
`default_nettype wire
