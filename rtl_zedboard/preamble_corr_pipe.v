// preamble_corr_pipe.v — PIPELINED revision of preamble_corr for 100 MHz on xc7z020.
//
// Goal: same bit-exact integer result as preamble_corr.v (hence golden/d320cf8),
// but break the unpipelined 32-deep DSP48 cascade + 40-bit fabric-accumulate path
// that capped fmax at ~16 MHz (default) / ~77 MHz (serial).
//
// How equivalence is preserved: the result is acc = SUM over all LCORR taps of the
// complex product (sr * tap), then alpha-max-beta-min magnitude, then >>MAG_SHIFT.
// Integer two's-complement addition is associative, so computing the same products
// and summing them through a *registered* binary tree + *registered* accumulator
// yields the identical ACC_W value — only later in time. The TB compares the metric
// VALUE STREAM (not cycle alignment), so added latency is transparent.
//
// Pipeline per group (P_MAC complex MACs issued one group/cycle):
//   stage MUL : 4 real products per lane (sr_re*tap_re, sr_im*tap_im, sr_re*tap_im,
//               sr_im*tap_re), registered            -> DSP48 A/B/M registers
//   stage CMB : pr=aa-bb, pi=cc+dd (sign-ext ACC_W), registered
//   stage TREE: log2(P_MAC) registered adder levels  -> psum_re/psum_im
//   stage ACC : acc += psum (registered 40-bit add)
// Each stage is ONE operation deep -> ~100 MHz+ closes with room to spare.
`default_nettype none
module preamble_corr_pipe #(
    parameter integer WD        = 16,
    parameter integer LCORR     = 64,
    parameter integer F_FOLD    = 4,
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
    localparam integer P_MAC   = LCORR / F_FOLD;
    localparam integer TREE_LVL = $clog2(P_MAC);          // 4 for P_MAC=16 (0 if P_MAC=1)
    localparam integer PIPE_LAT = 2 + TREE_LVL;           // MUL + CMB + tree levels

    // ---- tap ROM ----
    reg signed [WD-1:0] tap_re [0:LCORR-1];
    reg signed [WD-1:0] tap_im [0:LCORR-1];
    initial begin $readmemh(TAP_RE_MEM, tap_re); $readmemh(TAP_IM_MEM, tap_im); end

    // ---- sample shift register ----
    reg signed [WD-1:0] sr_re [0:LCORR-1];
    reg signed [WD-1:0] sr_im [0:LCORR-1];

    // ---- control FSM ----
    localparam S_IDLE=3'd0, S_ISSUE=3'd1, S_DRAIN=3'd2, S_MAG1=3'd3, S_MAG2=3'd4;
    reg [2:0]  state;
    reg [7:0]  pcnt;                                      // issue group index 0..F_FOLD-1
    reg [7:0]  dcnt;                                      // # of psums accumulated
    reg signed [ACC_W-1:0] acc_re, acc_im;
    reg [63:0] acc_cnt;

    assign s_axis_tready = (state == S_IDLE);
    wire accept = (state == S_IDLE) && s_axis_tvalid;
    wire signed [WD-1:0] in_i = s_axis_tdata[WD-1:0];
    wire signed [WD-1:0] in_q = s_axis_tdata[2*WD-1:WD];

    // issue a group this cycle?
    wire issue = (state == S_ISSUE);

    // ---- stage MUL: 4 real products per lane for the current issued group ----
    integer j, t, sidx;
    reg signed [2*WD-1:0] aa [0:P_MAC-1];  // sr_re*tap_re
    reg signed [2*WD-1:0] bb [0:P_MAC-1];  // sr_im*tap_im
    reg signed [2*WD-1:0] cc [0:P_MAC-1];  // sr_re*tap_im
    reg signed [2*WD-1:0] dd [0:P_MAC-1];  // sr_im*tap_re
    reg mul_v;
    always @(posedge clk) begin
        mul_v <= issue;
        for (j = 0; j < P_MAC; j = j + 1) begin
            t    = pcnt*P_MAC + j;
            sidx = LCORR-1 - t;
            aa[j] <= sr_re[sidx] * tap_re[t];
            bb[j] <= sr_im[sidx] * tap_im[t];
            cc[j] <= sr_re[sidx] * tap_im[t];
            dd[j] <= sr_im[sidx] * tap_re[t];
        end
    end

    // ---- stage CMB: complex combine, sign-extend to ACC_W ----
    reg signed [ACC_W-1:0] pr [0:P_MAC-1];
    reg signed [ACC_W-1:0] pi [0:P_MAC-1];
    reg cmb_v;
    always @(posedge clk) begin
        cmb_v <= mul_v;
        for (j = 0; j < P_MAC; j = j + 1) begin
            pr[j] <= $signed(aa[j]) - $signed(bb[j]);
            pi[j] <= $signed(cc[j]) + $signed(dd[j]);
        end
    end

    // ---- stage TREE: registered binary reduction, TREE_LVL levels ----
    // tree_re[0] holds P_MAC inputs; each level halves. Implemented as a flat 2D array.
    genvar L, i;
    // level 0 register = CMB outputs; we re-register per level for pipelining.
    // Use arrays sized to the max width (P_MAC) and only use the active half each level.
    reg signed [ACC_W-1:0] tre [0:TREE_LVL][0:P_MAC-1];
    reg signed [ACC_W-1:0] tim [0:TREE_LVL][0:P_MAC-1];
    reg [TREE_LVL:0] tv;                                  // valid marching through the tree
    integer m;
    always @(posedge clk) begin
        // load level 0 from CMB
        tv[0] <= cmb_v;
        for (m = 0; m < P_MAC; m = m + 1) begin
            tre[0][m] <= pr[m];
            tim[0][m] <= pi[m];
        end
    end
    generate
        for (L = 0; L < TREE_LVL; L = L + 1) begin : TREEG
            localparam integer NIN  = P_MAC >> L;         // inputs at this level
            localparam integer NOUT = NIN >> 1;
            always @(posedge clk) begin
                tv[L+1] <= tv[L];
                for (m = 0; m < NOUT; m = m + 1) begin
                    tre[L+1][m] <= tre[L][2*m] + tre[L][2*m+1];
                    tim[L+1][m] <= tim[L][2*m] + tim[L][2*m+1];
                end
            end
        end
    endgenerate

    // psum for the group = top of the tree
    wire signed [ACC_W-1:0] psum_re = tre[TREE_LVL][0];
    wire signed [ACC_W-1:0] psum_im = tim[TREE_LVL][0];
    wire                    psum_v  = tv[TREE_LVL];

    // ---- stage ACC + FSM ----
    // magnitude on the finalized accumulators, PIPELINED into 2 stages:
    //   MAG1: abs + compare/mux  -> register hi/lo   (one carry chain)
    //   MAG2: hi + lo>>2 + lo>>3 -> metric           (one carry chain)
    wire [ACC_W-1:0] abs_re = acc_re[ACC_W-1] ? (~acc_re + 1'b1) : acc_re;
    wire [ACC_W-1:0] abs_im = acc_im[ACC_W-1] ? (~acc_im + 1'b1) : acc_im;
    wire [ACC_W-1:0] hi = (abs_re >= abs_im) ? abs_re : abs_im;
    wire [ACC_W-1:0] lo = (abs_re >= abs_im) ? abs_im : abs_re;
    reg  [ACC_W-1:0] r_hi, r_lo;                      // MAG1 -> MAG2 pipeline regs
    reg              r_emit;                          // acc_cnt>=LCORR gate, pipelined
    wire [MAG_W-1:0] mag = {1'b0, r_hi} + {1'b0, (r_lo >> 2)} + {1'b0, (r_lo >> 3)};

    integer k;
    always @(posedge clk) begin
        if (!rst_n) begin
            state <= S_IDLE; pcnt <= 0; dcnt <= 0;
            acc_re <= 0; acc_im <= 0; acc_cnt <= 0;
            m_valid <= 1'b0; m_metric <= 0;
            for (k = 0; k < LCORR; k = k + 1) begin sr_re[k] <= 0; sr_im[k] <= 0; end
        end else begin
            m_valid <= 1'b0;

            // accumulate any psum that pops out of the pipeline (independent of state)
            if (psum_v) begin
                acc_re <= acc_re + psum_re;
                acc_im <= acc_im + psum_im;
                dcnt   <= dcnt + 1'b1;
            end

            case (state)
                S_IDLE: if (accept) begin
                    for (k = LCORR-1; k > 0; k = k - 1) begin
                        sr_re[k] <= sr_re[k-1]; sr_im[k] <= sr_im[k-1];
                    end
                    sr_re[0] <= in_i; sr_im[0] <= in_q;
                    acc_re <= 0; acc_im <= 0; pcnt <= 0; dcnt <= 0;
                    acc_cnt <= acc_cnt + 1'b1;
                    state <= S_ISSUE;
                end
                S_ISSUE: begin
                    if (pcnt == F_FOLD-1) state <= S_DRAIN;
                    else pcnt <= pcnt + 1'b1;
                end
                S_DRAIN: begin
                    // all F_FOLD partial sums accumulated? (psum_v this cycle counts via dcnt+1)
                    if ((dcnt + (psum_v ? 1 : 0)) >= F_FOLD) state <= S_MAG1;
                end
                S_MAG1: begin                         // abs + compare registered here
                    r_hi   <= hi;
                    r_lo   <= lo;
                    r_emit <= (acc_cnt >= LCORR);
                    state  <= S_MAG2;
                end
                S_MAG2: begin                         // final add + shift -> metric
                    if (r_emit) begin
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
