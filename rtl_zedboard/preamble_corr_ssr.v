// preamble_corr_ssr.v — L-lane SSR (super-sample-rate) matched-filter correlator.
// Implemented/verified at L=2. See ssr_design.md for the fixed index/warm-up convention.
//
// L samples/clock in (lane-interleaved AXIS: sample_0 oldest .. sample_{L-1} newest).
// The shift register advances L positions/clock; lane l correlates the window whose
// newest sample is sr[L-1-l], so the L lanes see windows one sample apart. Interleaving
// the lanes in order l=0..L-1 within each beat gives the scalar stream
//   metric[k] = corr(x[k .. k+LCORR-1]),  k = L*n + l,  metric[0] = corr(x[0..LCORR-1]).
// NO dropped window and NO offset (unlike preamble_corr_stream) -> IDX_START=0 downstream.
//
// Full-parallel lanes (F_FOLD=1): both lanes read ONE settled SR snapshot per beat (no
// g0/g1 straddle), tready is steady 1 (accept L samples every clock). Arithmetic, tap ROM
// and ACC_W are identical to preamble_corr_stream (single datapath source of truth):
// S16*S16->S33, sum in ACC_W=40, alpha-max-beta-min, >>MAG_SHIFT. All valid/warm/tag
// registers are reset (the stream's bug was an un-reset tag).
`default_nettype none
module preamble_corr_ssr #(
    parameter integer WD        = 16,
    parameter integer LCORR     = 64,
    parameter integer L         = 2,              // samples/clock (SSR factor)
    parameter integer GUARD     = 1,
    parameter integer MAG_SHIFT = 16,
    parameter         TAP_RE_MEM = "tap_re.mem",
    parameter         TAP_IM_MEM = "tap_im.mem",
    parameter integer ACC_W = 2*WD + 1 + $clog2(LCORR) + GUARD,   // 40
    parameter integer MAG_W = ACC_W + 1,
    parameter integer MET_W = MAG_W - MAG_SHIFT,                  // 25
    parameter integer TREE_LVL = $clog2(LCORR)                    // 6 for LCORR=64
)(
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire [L*2*WD-1:0]    s_axis_tdata,     // {sample_{L-1}..sample_0}, each {Q,I}
    input  wire                 s_axis_tvalid,
    output wire                 s_axis_tready,
    output wire [L*MET_W-1:0]   m_metric,         // lane-packed, lane0 in low bits
    output wire [L-1:0]         m_valid           // per-lane: this lane emitted a real metric
);
    localparam integer SRD = LCORR + L - 1;        // shift-register depth (65 for L=2)

    // ---- tap ROM (shared across lanes) ----
    reg signed [WD-1:0] tap_re [0:LCORR-1];
    reg signed [WD-1:0] tap_im [0:LCORR-1];
    initial begin $readmemh(TAP_RE_MEM, tap_re); $readmemh(TAP_IM_MEM, tap_im); end

    // ---- shift register: sr[0]=newest; advance L/clock ----
    reg signed [WD-1:0] sr_re [0:SRD-1];
    reg signed [WD-1:0] sr_im [0:SRD-1];
    reg [63:0] scnt;                               // total samples accepted (settled)

    assign s_axis_tready = 1'b1;                    // full-parallel: accept every clock
    wire accept = s_axis_tvalid;

    integer k;
    genvar gl, gt, gv;
    always @(posedge clk) begin
        if (!rst_n) begin
            scnt <= 0;
            for (k=0;k<SRD;k=k+1) begin sr_re[k]<=0; sr_im[k]<=0; end
        end else if (accept) begin
            for (k=SRD-1;k>=L;k=k-1) begin sr_re[k]<=sr_re[k-L]; sr_im[k]<=sr_im[k-L]; end
            // insert L new samples: slot j (j=0..L-1) -> sr[L-1-j]; sample_{L-1} is newest -> sr[0]
            for (k=0;k<L;k=k+1) begin
                sr_re[L-1-k] <= s_axis_tdata[(k*2*WD)        +: WD];   // I of sample_k
                sr_im[L-1-k] <= s_axis_tdata[(k*2*WD) + WD   +: WD];   // Q of sample_k
            end
            scnt <= scnt + L;
        end
    end

    // beat_v: high the cycle AFTER an accept, i.e. when that beat's samples are settled in
    // sr and scnt has been incremented. Gates emission to ONE pulse per accepted beat (no
    // flood when input idles) and makes MUL read the post-shift (settled) SR. Reset-init.
    reg beat_v;
    always @(posedge clk) if (!rst_n) beat_v <= 1'b0; else beat_v <= accept;

    // ================= per-lane pipeline =================
    // stage MUL: 4 real products per tap, registered.  stage CMB: complex combine (ACC_W).
    // stage TREE: TREE_LVL registered adder levels.  stage MAG1/MAG2: magnitude.
    // tag carried per lane: emit_l (this lane's output is a real metric at index k_l>=0).
    generate
    for (gl=0; gl<L; gl=gl+1) begin : LANE
        localparam integer BASE = (L-1) - gl;      // sr base offset for this lane

        // emit tag at MUL time: lane gl newest sample = sr[BASE] = x[scnt-1-BASE]
        //   k = (scnt-1-BASE) - (LCORR-1) = scnt - LCORR - BASE
        wire signed [63:0] k_lane = $signed(scnt) - LCORR - BASE;
        wire emit_mul = beat_v && (k_lane >= 0);

        // --- MUL ---
        reg signed [2*WD-1:0] aa [0:LCORR-1], bb [0:LCORR-1], cc [0:LCORR-1], dd [0:LCORR-1];
        reg mul_e;
        always @(posedge clk) begin
            if (!rst_n) mul_e <= 1'b0; else mul_e <= emit_mul;
            for (k=0;k<LCORR;k=k+1) begin
                aa[k] <= sr_re[BASE + (LCORR-1-k)] * tap_re[k];
                bb[k] <= sr_im[BASE + (LCORR-1-k)] * tap_im[k];
                cc[k] <= sr_re[BASE + (LCORR-1-k)] * tap_im[k];
                dd[k] <= sr_im[BASE + (LCORR-1-k)] * tap_re[k];
            end
        end

        // --- CMB ---
        reg signed [ACC_W-1:0] pr [0:LCORR-1], pi [0:LCORR-1];
        reg cmb_e;
        always @(posedge clk) begin
            if (!rst_n) cmb_e <= 1'b0; else cmb_e <= mul_e;
            for (k=0;k<LCORR;k=k+1) begin
                pr[k] <= $signed(aa[k]) - $signed(bb[k]);
                pi[k] <= $signed(cc[k]) + $signed(dd[k]);
            end
        end

        // --- TREE (registered binary reduction) + emit tag pipeline ---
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

        // --- MAG1: abs + compare ---
        wire [ACC_W-1:0] abs_re = acc_re[ACC_W-1] ? (~acc_re + 1'b1) : acc_re;
        wire [ACC_W-1:0] abs_im = acc_im[ACC_W-1] ? (~acc_im + 1'b1) : acc_im;
        wire [ACC_W-1:0] hi = (abs_re >= abs_im) ? abs_re : abs_im;
        wire [ACC_W-1:0] lo = (abs_re >= abs_im) ? abs_im : abs_re;
        reg [ACC_W-1:0] r_hi, r_lo; reg m1_e;
        always @(posedge clk) begin
            if (!rst_n) m1_e <= 1'b0; else m1_e <= tg_e[TREE_LVL];
            r_hi <= hi; r_lo <= lo;
        end

        // --- MAG2: final add + shift ---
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
