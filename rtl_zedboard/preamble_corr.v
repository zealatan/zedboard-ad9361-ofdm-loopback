// preamble_corr.v — parameterized complex matched-filter correlator (micro-arch spec).
// Bit-exact to rtl_zedboard/corr_golden.py: S16 I/Q -> S33 complex product
// -> S(ACC_W) accumulate (ACC_W = 2*WD + 1 + clog2(LCORR) + GUARD, NOT hardcoded)
// -> alpha-max-beta-min magnitude (3/8 = >>2 + >>3) -> >> MAG_SHIFT -> metric stream.
//
// Folded structure: F_FOLD cycles/sample, P_MAC = LCORR/F_FOLD complex MACs/cycle
// (LCORR=64, F_FOLD=4 -> 16 MACs). Integer accumulation is order-independent, so the
// fold does not change the result. Functional target (Verilator); timing/area = Vivado.
// L>1 (SSR) is a future generate wrapper; this is the L=1 lane.
`default_nettype none
module preamble_corr #(
    parameter integer WD        = 16,          // input + coeff width
    parameter integer LCORR     = 64,          // correlation taps
    parameter integer F_FOLD    = 4,           // MAC fold factor (cycles/sample)
    parameter integer GUARD     = 1,
    parameter integer MAG_SHIFT = 16,
    parameter         TAP_RE_MEM = "tap_re.mem",
    parameter         TAP_IM_MEM = "tap_im.mem",
    // derived widths (do NOT override) — functions of the params, nothing hardcoded
    parameter integer ACC_W = 2*WD + 1 + $clog2(LCORR) + GUARD,   // = 40 for WD16/LCORR64
    parameter integer MAG_W = ACC_W + 1,
    parameter integer MET_W = MAG_W - MAG_SHIFT
)(
    input  wire                  clk,
    input  wire                  rst_n,
    input  wire [2*WD-1:0]       s_axis_tdata,   // {Q[WD-1:0], I[WD-1:0]}
    input  wire                  s_axis_tvalid,
    output wire                  s_axis_tready,
    output reg  [MET_W-1:0]      m_metric,
    output reg                   m_valid
);
    localparam integer P_MAC = LCORR / F_FOLD;                 // 16

    // ---- tap ROM (conj(window), S16 Q15) ----
    reg signed [WD-1:0] tap_re [0:LCORR-1];
    reg signed [WD-1:0] tap_im [0:LCORR-1];
    initial begin
        $readmemh(TAP_RE_MEM, tap_re);
        $readmemh(TAP_IM_MEM, tap_im);
    end

    // ---- sample shift register: sr[0]=newest .. sr[LCORR-1]=oldest ----
    reg signed [WD-1:0] sr_re [0:LCORR-1];
    reg signed [WD-1:0] sr_im [0:LCORR-1];

    localparam S_IDLE=2'd0, S_COMPUTE=2'd1, S_FINISH=2'd2;
    reg [1:0]  state;
    reg [7:0]  pcnt;                                // 0..F_FOLD-1
    reg signed [ACC_W-1:0] acc_re, acc_im;
    reg [63:0] acc_cnt;                             // accepted-sample count (valid gating)

    assign s_axis_tready = (state == S_IDLE);
    wire accept = (state == S_IDLE) && s_axis_tvalid;
    wire signed [WD-1:0] in_i = s_axis_tdata[WD-1:0];
    wire signed [WD-1:0] in_q = s_axis_tdata[2*WD-1:WD];

    // combinational partial sum of P_MAC complex products for the current pcnt
    integer j, t, sidx;
    reg signed [ACC_W-1:0] psum_re, psum_im;
    always @(*) begin
        psum_re = {ACC_W{1'b0}};
        psum_im = {ACC_W{1'b0}};
        for (j = 0; j < P_MAC; j = j + 1) begin
            t    = pcnt*P_MAC + j;
            sidx = LCORR-1 - t;
            psum_re = psum_re + (sr_re[sidx]*tap_re[t] - sr_im[sidx]*tap_im[t]);
            psum_im = psum_im + (sr_re[sidx]*tap_im[t] + sr_im[sidx]*tap_re[t]);
        end
    end

    // magnitude: alpha-max-beta-min on the final accumulators
    wire [ACC_W-1:0] abs_re = acc_re[ACC_W-1] ? (~acc_re + 1'b1) : acc_re;
    wire [ACC_W-1:0] abs_im = acc_im[ACC_W-1] ? (~acc_im + 1'b1) : acc_im;
    wire [ACC_W-1:0] hi = (abs_re >= abs_im) ? abs_re : abs_im;
    wire [ACC_W-1:0] lo = (abs_re >= abs_im) ? abs_im : abs_re;
    wire [MAG_W-1:0] mag = {1'b0, hi} + {1'b0, (lo >> 2)} + {1'b0, (lo >> 3)};

    integer k;
    always @(posedge clk) begin
        if (!rst_n) begin
            state <= S_IDLE; pcnt <= 0; acc_re <= 0; acc_im <= 0;
            acc_cnt <= 0; m_valid <= 1'b0; m_metric <= 0;
            for (k = 0; k < LCORR; k = k + 1) begin sr_re[k] <= 0; sr_im[k] <= 0; end
        end else begin
            m_valid <= 1'b0;
            case (state)
                S_IDLE: if (accept) begin
                    for (k = LCORR-1; k > 0; k = k - 1) begin
                        sr_re[k] <= sr_re[k-1]; sr_im[k] <= sr_im[k-1];
                    end
                    sr_re[0] <= in_i; sr_im[0] <= in_q;
                    acc_re <= 0; acc_im <= 0; pcnt <= 0;
                    acc_cnt <= acc_cnt + 1'b1;
                    state  <= S_COMPUTE;
                end
                S_COMPUTE: begin
                    acc_re <= acc_re + psum_re;
                    acc_im <= acc_im + psum_im;
                    if (pcnt == F_FOLD-1) state <= S_FINISH;
                    else pcnt <= pcnt + 1'b1;
                end
                S_FINISH: begin
                    if (acc_cnt >= LCORR) begin
                        m_metric <= mag[MAG_W-1:MAG_SHIFT];
                        m_valid  <= 1'b1;
                    end
                    state <= S_IDLE;
                end
                default: state <= S_IDLE;
            endcase
        end
    end
endmodule
`default_nettype wire
