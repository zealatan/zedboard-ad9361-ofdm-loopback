// preamble_corr_stream.v — II=F_FOLD continuous-streaming matched-filter correlator.
//
// Replaces the single-shot accept->compute->finish FSM (II=F_FOLD+2..latency) with a
// continuously-pipelined engine: the MAC runs every cycle, samples overlap, and a new
// sample is accepted every F_FOLD cycles (tready high 1-in-F_FOLD, steady) -> II=F_FOLD.
// Default F_FOLD=2 -> P_MAC=32 complex MACs/cycle (128 DSP), II=2 -> fmax/2 MSPS.
//
// Bit-exact to preamble_corr.v / corr_golden.py: same ACC_W=40 integer datapath, same
// alpha-max-beta-min magnitude, same acc_cnt>=LCORR gate. The fold groups are summed in
// two's complement (associative) through a registered tree + per-sample accumulator, so
// each accepted sample yields the identical metric value -- only later in time. The TB
// compares the metric VALUE STREAM, so added latency is transparent.
//
// Scheduling: pcnt free-runs 0..F_FOLD-1. A sample is accepted (SR shifts) at
// pcnt==F_FOLD-1; its window is then MAC'd by groups 0..F_FOLD-1 over the NEXT round
// (SR stable across that round). Each issued group carries a tag {valid,grp,warm} down
// the reduction pipeline; when the grp==F_FOLD-1 psum pops, that sample's accumulation
// is complete and flows to the 2-stage magnitude.
`default_nettype none
module preamble_corr_stream #(
    parameter integer WD        = 16,
    parameter integer LCORR     = 64,
    parameter integer F_FOLD    = 2,                 // II = F_FOLD
    parameter integer GUARD     = 1,
    parameter integer MAG_SHIFT = 16,
    parameter         TAP_RE_MEM = "tap_re.mem",
    parameter         TAP_IM_MEM = "tap_im.mem",
    parameter integer ACC_W = 2*WD + 1 + $clog2(LCORR) + GUARD,
    parameter integer MAG_W = ACC_W + 1,
    parameter integer MET_W = MAG_W - MAG_SHIFT
)(
    input  wire                  clk,
    input  wire                  rst_n,
    input  wire [2*WD-1:0]       s_axis_tdata,
    input  wire                  s_axis_tvalid,
    output wire                  s_axis_tready,
    output reg  [MET_W-1:0]      m_metric,
    output reg                   m_valid
);
    localparam integer P_MAC    = LCORR / F_FOLD;          // 32 for F_FOLD=2
    localparam integer TREE_LVL = $clog2(P_MAC);           // 5 for P_MAC=32
    localparam integer PIPE_LAT = 2 + TREE_LVL;            // MUL + CMB + tree
    localparam integer GW       = (F_FOLD <= 1) ? 1 : $clog2(F_FOLD);

    // ---- tap ROM ----
    reg signed [WD-1:0] tap_re [0:LCORR-1];
    reg signed [WD-1:0] tap_im [0:LCORR-1];
    initial begin $readmemh(TAP_RE_MEM, tap_re); $readmemh(TAP_IM_MEM, tap_im); end

    // ---- sample shift register ----
    reg signed [WD-1:0] sr_re [0:LCORR-1];
    reg signed [WD-1:0] sr_im [0:LCORR-1];

    // ---- continuous scheduler ----
    reg [GW-1:0] pcnt;                                     // free-running 0..F_FOLD-1
    reg [63:0]   acc_cnt;                                  // accepted-sample count
    reg          win_warm;                                 // warm flag for the live window
    reg          win_valid;                                // a real sample backs this round

    wire at_accept = (pcnt == F_FOLD-1);
    assign s_axis_tready = at_accept;                      // 1-in-F_FOLD, steady
    wire accept = at_accept && s_axis_tvalid;

    wire signed [WD-1:0] in_i = s_axis_tdata[WD-1:0];
    wire signed [WD-1:0] in_q = s_axis_tdata[2*WD-1:WD];

    integer k, j, t, sidx;
    always @(posedge clk) begin
        if (!rst_n) begin
            pcnt <= 0; acc_cnt <= 0; win_warm <= 1'b0; win_valid <= 1'b0;
            for (k=0;k<LCORR;k=k+1) begin sr_re[k]<=0; sr_im[k]<=0; end
        end else begin
            // pcnt wraps every F_FOLD; at wrap, latch whether the round just-started has a
            // valid/warm window (defined by the sample accepted on the prior at_accept).
            if (pcnt == F_FOLD-1) begin
                pcnt <= 0;
                win_valid <= accept;
                win_warm  <= accept && ((acc_cnt + 1) >= LCORR);
                if (accept) begin
                    for (k=LCORR-1;k>0;k=k-1) begin sr_re[k]<=sr_re[k-1]; sr_im[k]<=sr_im[k-1]; end
                    sr_re[0] <= in_i; sr_im[0] <= in_q;
                    acc_cnt <= acc_cnt + 1'b1;
                end
            end else begin
                pcnt <= pcnt + 1'b1;
            end
        end
    end

    // ---- stage MUL: P_MAC complex lanes for group pcnt (reads stable window) ----
    reg signed [2*WD-1:0] aa [0:P_MAC-1], bb [0:P_MAC-1], cc [0:P_MAC-1], dd [0:P_MAC-1];
    reg [GW-1:0] mul_grp; reg mul_v, mul_warm, mul_last;
    always @(posedge clk) begin
        if (!rst_n) begin mul_v<=1'b0; mul_warm<=1'b0; mul_grp<=0; mul_last<=1'b0; end
        else begin
            mul_v    <= win_valid;             // this round backs a real sample
            mul_grp  <= pcnt;
            mul_last <= (pcnt == F_FOLD-1);
            mul_warm <= win_warm;
        end
        for (j=0;j<P_MAC;j=j+1) begin
            t = pcnt*P_MAC + j; sidx = LCORR-1 - t;
            aa[j] <= sr_re[sidx]*tap_re[t];
            bb[j] <= sr_im[sidx]*tap_im[t];
            cc[j] <= sr_re[sidx]*tap_im[t];
            dd[j] <= sr_im[sidx]*tap_re[t];
        end
    end

    // ---- stage CMB: complex combine, sign-extend to ACC_W ----
    reg signed [ACC_W-1:0] pr [0:P_MAC-1], pi [0:P_MAC-1];
    reg [GW-1:0] cmb_grp; reg cmb_v, cmb_warm, cmb_last;
    integer m2;
    always @(posedge clk) begin
        if (!rst_n) begin cmb_v<=1'b0; cmb_warm<=1'b0; cmb_grp<=0; cmb_last<=1'b0; end
        else begin cmb_v<=mul_v; cmb_grp<=mul_grp; cmb_last<=mul_last; cmb_warm<=mul_warm; end
        for (m2=0;m2<P_MAC;m2=m2+1) begin
            pr[m2] <= $signed(aa[m2]) - $signed(bb[m2]);
            pi[m2] <= $signed(cc[m2]) + $signed(dd[m2]);
        end
    end

    // ---- stage TREE: registered binary reduction (TREE_LVL levels) + tag pipeline ----
    reg signed [ACC_W-1:0] tre [0:TREE_LVL][0:P_MAC-1];
    reg signed [ACC_W-1:0] tim [0:TREE_LVL][0:P_MAC-1];
    reg [GW-1:0] tg_grp [0:TREE_LVL];
    reg          tg_v  [0:TREE_LVL], tg_last [0:TREE_LVL], tg_warm [0:TREE_LVL];
    integer m;
    always @(posedge clk) begin
        if (!rst_n) begin tg_v[0]<=1'b0; tg_warm[0]<=1'b0; tg_grp[0]<=0; tg_last[0]<=1'b0; end
        else begin tg_v[0]<=cmb_v; tg_grp[0]<=cmb_grp; tg_last[0]<=cmb_last; tg_warm[0]<=cmb_warm; end
        for (m=0;m<P_MAC;m=m+1) begin tre[0][m]<=pr[m]; tim[0][m]<=pi[m]; end
    end
    genvar L;
    generate
        for (L=0; L<TREE_LVL; L=L+1) begin : TREEG
            localparam integer NOUT = (P_MAC >> L) >> 1;
            always @(posedge clk) begin
                if (!rst_n) begin tg_v[L+1]<=1'b0; tg_warm[L+1]<=1'b0; tg_grp[L+1]<=0; tg_last[L+1]<=1'b0; end
                else begin
                    tg_v[L+1]<=tg_v[L]; tg_grp[L+1]<=tg_grp[L];
                    tg_last[L+1]<=tg_last[L]; tg_warm[L+1]<=tg_warm[L];
                end
                for (m=0;m<NOUT;m=m+1) begin
                    tre[L+1][m] <= tre[L][2*m] + tre[L][2*m+1];
                    tim[L+1][m] <= tim[L][2*m] + tim[L][2*m+1];
                end
            end
        end
    endgenerate

    wire signed [ACC_W-1:0] psum_re = tre[TREE_LVL][0];
    wire signed [ACC_W-1:0] psum_im = tim[TREE_LVL][0];
    wire                    psum_v  = tg_v[TREE_LVL];
    wire [GW-1:0]           psum_grp= tg_grp[TREE_LVL];
    wire                    psum_last=tg_last[TREE_LVL];
    wire                    psum_warm=tg_warm[TREE_LVL];

    // ---- per-sample accumulate (groups arrive consecutively, tagged) ----
    reg signed [ACC_W-1:0] sacc_re, sacc_im;
    wire is_first = (psum_grp == 0);
    wire signed [ACC_W-1:0] base_re = is_first ? {ACC_W{1'b0}} : sacc_re;
    wire signed [ACC_W-1:0] base_im = is_first ? {ACC_W{1'b0}} : sacc_im;
    wire signed [ACC_W-1:0] sum_re  = base_re + psum_re;
    wire signed [ACC_W-1:0] sum_im  = base_im + psum_im;

    // completed per-sample accumulator -> magnitude stage 1
    reg signed [ACC_W-1:0] macc_re, macc_im;   // latched completed acc
    reg mag1_v, mag1_warm;
    always @(posedge clk) begin
        if (!rst_n) begin sacc_re<=0; sacc_im<=0; mag1_v<=1'b0; mag1_warm<=1'b0; end
        else begin
            if (psum_v) begin sacc_re <= sum_re; sacc_im <= sum_im; end
            mag1_v    <= psum_v && psum_last;          // a sample just completed
            mag1_warm <= psum_warm;
            if (psum_v && psum_last) begin macc_re <= sum_re; macc_im <= sum_im; end
        end
    end

    // ---- MAG1: abs + compare (registered) ----
    wire [ACC_W-1:0] abs_re = macc_re[ACC_W-1] ? (~macc_re + 1'b1) : macc_re;
    wire [ACC_W-1:0] abs_im = macc_im[ACC_W-1] ? (~macc_im + 1'b1) : macc_im;
    wire [ACC_W-1:0] hi = (abs_re >= abs_im) ? abs_re : abs_im;
    wire [ACC_W-1:0] lo = (abs_re >= abs_im) ? abs_im : abs_re;
    reg  [ACC_W-1:0] r_hi, r_lo; reg mag2_v, mag2_warm;
    always @(posedge clk) begin
        if (!rst_n) begin mag2_v<=1'b0; mag2_warm<=1'b0; end
        else begin
            r_hi<=hi; r_lo<=lo; mag2_v<=mag1_v; mag2_warm<=mag1_warm;
        end
    end

    // ---- MAG2: final add + shift -> metric ----
    wire [MAG_W-1:0] mag = {1'b0, r_hi} + {1'b0,(r_lo>>2)} + {1'b0,(r_lo>>3)};
    always @(posedge clk) begin
        if (!rst_n) begin m_valid<=1'b0; m_metric<=0; end
        else begin
            m_valid  <= mag2_v && mag2_warm;
            m_metric <= mag[MAG_W-1:MAG_SHIFT];
        end
    end
endmodule
`default_nettype wire
