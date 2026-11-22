// preamble_corr_tern.v — L-lane ternary {-1,0,+1} matched-filter correlator (config C).
// Multiplier-free: the complex "product" tap*x is a sign-select (+x / 0 / -x), summed in a
// registered adder tree. Ternary coeffs come from the COMPILE-TIME header taps_tern.vh
// (localparams TERN_RE/TERN_IM, 2-bit codes 01/00/11) so synthesis constant-propagates and
// PRUNES the zero-coefficient taps from the tree. 0 DSP.
//
// Structure/index convention are identical to preamble_corr_ssr (full-parallel L lanes,
// metric[k]=corr(x[k..k+LCORR-1]), metric[0] emitted, no drop/offset -> IDX_START=0). Only
// the MUL stage differs (sign-select vs multiply) and ACC_W=16+1+clog2(LCORR)+GUARD=24
// (no 16x16 product), MAG_SHIFT=0. All valid/tag registers are reset.
`default_nettype none
module preamble_corr_tern #(
    parameter integer WD        = 16,
    parameter integer LCORR     = 64,
    parameter integer L         = 2,              // samples/clock (SSR factor); L=1 or 2
    parameter integer GUARD     = 1,
    parameter integer MAG_SHIFT = 0,              // ternary magnitude ~2^22, no shift
    parameter integer ACC_W = WD + 1 + $clog2(LCORR) + GUARD,     // 24
    parameter integer MAG_W = ACC_W + 1,                          // 25
    parameter integer MET_W = MAG_W - MAG_SHIFT,                  // 25
    parameter integer TREE_LVL = $clog2(LCORR)                    // 6
)(
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire [L*2*WD-1:0]    s_axis_tdata,     // {sample_{L-1}..sample_0}, each {Q,I}
    input  wire                 s_axis_tvalid,
    output wire                 s_axis_tready,
    output wire [L*MET_W-1:0]   m_metric,
    output wire [L-1:0]         m_valid
);
    localparam integer SRD = LCORR + L - 1;
`include "taps_tern.vh"                            // localparam TERN_RE, TERN_IM

    // ---- shift register: sr[0]=newest; advance L/clock ----
    reg signed [WD-1:0] sr_re [0:SRD-1];
    reg signed [WD-1:0] sr_im [0:SRD-1];
    reg [63:0] scnt;

    assign s_axis_tready = 1'b1;
    wire accept = s_axis_tvalid;

    integer k;
    genvar gl, gv;
    always @(posedge clk) begin
        if (!rst_n) begin
            scnt <= 0;
            for (k=0;k<SRD;k=k+1) begin sr_re[k]<=0; sr_im[k]<=0; end
        end else if (accept) begin
            for (k=SRD-1;k>=L;k=k-1) begin sr_re[k]<=sr_re[k-L]; sr_im[k]<=sr_im[k-L]; end
            for (k=0;k<L;k=k+1) begin
                sr_re[L-1-k] <= s_axis_tdata[(k*2*WD)      +: WD];
                sr_im[L-1-k] <= s_axis_tdata[(k*2*WD) + WD +: WD];
            end
            scnt <= scnt + L;
        end
    end

    reg beat_v;
    always @(posedge clk) if (!rst_n) beat_v <= 1'b0; else beat_v <= accept;

    generate
    for (gl=0; gl<L; gl=gl+1) begin : LANE
        localparam integer BASE = (L-1) - gl;
        wire signed [63:0] k_lane = $signed(scnt) - LCORR - BASE;
        wire emit_mul = beat_v && (k_lane >= 0);

        // --- MUL == sign-select (no multiplier) ---
        reg signed [WD:0] a [0:LCORR-1], b [0:LCORR-1], c [0:LCORR-1], d [0:LCORR-1];
        reg mul_e; reg [1:0] crk, cik; reg signed [WD:0] xr, xi;
        always @(posedge clk) begin
            if (!rst_n) mul_e <= 1'b0; else mul_e <= emit_mul;
            for (k=0;k<LCORR;k=k+1) begin
                crk = TERN_RE[2*k +: 2];                 // compile-time per unrolled k
                cik = TERN_IM[2*k +: 2];
                xr  = {sr_re[BASE + (LCORR-1-k)][WD-1], sr_re[BASE + (LCORR-1-k)]};  // sign-ext
                xi  = {sr_im[BASE + (LCORR-1-k)][WD-1], sr_im[BASE + (LCORR-1-k)]};
                a[k] <= (crk==2'b01) ? xr : (crk==2'b11) ? -xr : {(WD+1){1'b0}};  // cr*xr
                b[k] <= (cik==2'b01) ? xi : (cik==2'b11) ? -xi : {(WD+1){1'b0}};  // ci*xi
                c[k] <= (crk==2'b01) ? xi : (crk==2'b11) ? -xi : {(WD+1){1'b0}};  // cr*xi
                d[k] <= (cik==2'b01) ? xr : (cik==2'b11) ? -xr : {(WD+1){1'b0}};  // ci*xr
            end
        end

        // --- CMB: pr = cr*xr - ci*xi ; pi = cr*xi + ci*xr ---
        reg signed [ACC_W-1:0] pr [0:LCORR-1], pi [0:LCORR-1];
        reg cmb_e;
        always @(posedge clk) begin
            if (!rst_n) cmb_e <= 1'b0; else cmb_e <= mul_e;
            for (k=0;k<LCORR;k=k+1) begin
                pr[k] <= $signed(a[k]) - $signed(b[k]);
                pi[k] <= $signed(c[k]) + $signed(d[k]);
            end
        end

        // --- TREE (registered reduction) + emit tag ---
        reg signed [ACC_W-1:0] tre [0:TREE_LVL][0:LCORR-1];
        reg signed [ACC_W-1:0] tim [0:TREE_LVL][0:LCORR-1];
        reg tg_e [0:TREE_LVL];
        integer m;
        always @(posedge clk) begin
            if (!rst_n) tg_e[0] <= 1'b0; else tg_e[0] <= cmb_e;
            for (m=0;m<LCORR;m=m+1) begin tre[0][m]<=pr[m]; tim[0][m]<=pi[m]; end
        end
        for (gv=0; gv<TREE_LVL; gv=gv+1) begin : TR
            localparam integer NOUT = (LCORR >> gv) >> 1;
            always @(posedge clk) begin
                if (!rst_n) tg_e[gv+1] <= 1'b0; else tg_e[gv+1] <= tg_e[gv];
                for (m=0;m<NOUT;m=m+1) begin
                    tre[gv+1][m] <= tre[gv][2*m] + tre[gv][2*m+1];
                    tim[gv+1][m] <= tim[gv][2*m] + tim[gv][2*m+1];
                end
            end
        end

        wire signed [ACC_W-1:0] acc_re = tre[TREE_LVL][0];
        wire signed [ACC_W-1:0] acc_im = tim[TREE_LVL][0];

        // --- MAG1/MAG2: alpha-max-beta-min, >>MAG_SHIFT ---
        wire [ACC_W-1:0] abs_re = acc_re[ACC_W-1] ? (~acc_re + 1'b1) : acc_re;
        wire [ACC_W-1:0] abs_im = acc_im[ACC_W-1] ? (~acc_im + 1'b1) : acc_im;
        wire [ACC_W-1:0] hi = (abs_re >= abs_im) ? abs_re : abs_im;
        wire [ACC_W-1:0] lo = (abs_re >= abs_im) ? abs_im : abs_re;
        reg [ACC_W-1:0] r_hi, r_lo; reg m1_e;
        always @(posedge clk) begin
            if (!rst_n) m1_e <= 1'b0; else m1_e <= tg_e[TREE_LVL];
            r_hi <= hi; r_lo <= lo;
        end
        wire [MAG_W-1:0] mag = {1'b0,r_hi} + {1'b0,(r_lo>>2)} + {1'b0,(r_lo>>3)};
        reg [MET_W-1:0] r_met; reg m2_e;
        always @(posedge clk) begin
            if (!rst_n) m2_e <= 1'b0; else m2_e <= m1_e;
            r_met <= mag[MAG_W-1:MAG_SHIFT];
        end
        assign m_metric[gl*MET_W +: MET_W] = r_met;
        assign m_valid[gl] = m2_e;
    end
    endgenerate
endmodule
`default_nettype wire
