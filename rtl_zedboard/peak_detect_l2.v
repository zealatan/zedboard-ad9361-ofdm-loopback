// peak_detect_l2.v — L=2 lock detector, PIPELINED for timing (100 MHz on xc7z020).
//
// Functionally identical to the earlier single-cycle chained-scalar detector (same
// m_start / lock values, same commit instants) — only the LATENCY grows. The single-cycle
// version's critical path was pk_m -> m_start (~21 levels: a 2-metric compare chain in the
// max-hold recurrence + the (pk_idx-TAP_OFFSET) mod P at commit). Laptop P&R missed 100 MHz
// by -0.509 ns there, so it is split into three stages:
//
//   Stage 1 (lane select)  : pick the larger of the beat's two lanes (input-only, OFF the
//                            recurrence) -> the max-hold recurrence now does ONE compare,
//                            not a 2-deep chain.  m0/m1 are also forwarded for the exact
//                            period-boundary split.
//   Stage 2 (max-hold)     : periodic max register (one compare), leaky floor (2-step EMA),
//                            per-valid-lane index counter; at a period boundary it latches
//                            the RAW winning index / peak / floor into a commit register.
//   Stage 3 (commit)       : only at a boundary — m_start = (pk_idx - TAP_OFFSET) mod P and
//                            the validity gate pk >= THRESHOLD*floor.  Off the recurrence.
//
// Index convention unchanged: metric[0]=window 0 (no drop); lane0 = earlier window, lane1 =
// later; the first beat emits lane1 only (warm-up), so the index advances per VALID lane.
//
// ---- Period-boundary / lane parity (GENERALIZED — either lane) ----
// A beat carries up to 2 consecutive metric indices {kcnt, kcnt+1}. The period boundary is
// index P-1; which lane it lands on depends on parity:
//   * one-beat warm-up (preamble_corr_tern) makes kcnt ODD after warm-up, so with the real
//     P=74304 (even → P-1 odd) the boundary falls on lane0 (`b0`): lane0 closes period N,
//     lane1 opens period N+1 at index 0.
//   * for an ODD P (P-1 even) the SAME warm-up puts the boundary on lane1 (`b1`): lane0 is
//     interior, lane1 closes period N, period N+1 then starts empty.
// BOTH cases are handled (b0 and b1 below), each bit-exact to the single-cycle chained-scalar
// reference, and the parity self-corrects across periods — so NO parameter is assumed about
// which lane the boundary hits. The only real requirement is that a beat span at most ONE
// boundary, i.e. P >= 2 (L=2 ⇒ 2 metrics/beat); this is checked at elaboration below.
//
// Generality is Verilator-verified against the chained oracle for even AND odd P (b0 & b1),
// with the spike placed at indices 0 / interior / P-2 / P-1 — see tb/tb_pdl2 sweep.
`default_nettype none
module peak_detect_l2 #(
    parameter integer MET_W      = 25,
    parameter integer P          = 74304,
    parameter integer TAP_OFFSET = 41,
    parameter integer K_FLOOR    = 9,
    parameter integer THRESHOLD  = 4,
    parameter integer IDX_W      = $clog2(P)
)(
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire [2*MET_W-1:0]   m_metric,      // lane0 low = earlier window
    input  wire [1:0]           m_valid,
    output reg  [IDX_W-1:0]     m_start,
    output reg                  lock
);
    // ---- elaboration guard: a beat spans up to 2 indices, so it may contain at most ONE
    //      period boundary only if P >= 2.  (P-1 must also be representable in IDX_W, which
    //      $clog2(P) guarantees.)  Violating combos error here rather than silently miscount.
    generate
        if (P < 2) $error("peak_detect_l2: P=%0d must be >= 2 (one period boundary per beat)", P);
        if (TAP_OFFSET >= P) $error("peak_detect_l2: TAP_OFFSET=%0d must be < P=%0d (single mod-P wrap)", TAP_OFFSET, P);
    endgenerate

    // ---------------- Stage 1: lane select (input-only, off recurrence) ----------------
    wire [MET_W-1:0] in0 = m_metric[0 +: MET_W];
    wire [MET_W-1:0] in1 = m_metric[MET_W +: MET_W];
    wire             iv0 = m_valid[0], iv1 = m_valid[1];
    wire             i_l1win = iv1 && (!iv0 || (in1 > in0));   // which lane is the beat max
    wire [MET_W-1:0] i_bmax  = i_l1win ? in1 : in0;

    reg             s1_v0, s1_v1, s1_l1win, s1_vany;
    reg [MET_W-1:0] s1_m0, s1_m1, s1_bmax;
    always @(posedge clk) begin
        if (!rst_n) begin
            s1_v0<=0; s1_v1<=0; s1_l1win<=0; s1_vany<=0; s1_m0<=0; s1_m1<=0; s1_bmax<=0;
        end else begin
            s1_v0<=iv0; s1_v1<=iv1; s1_l1win<=i_l1win; s1_vany<=(iv0|iv1);
            s1_m0<=in0; s1_m1<=in1; s1_bmax<=i_bmax;
        end
    end

    // ---------------- Stage 2: periodic max-hold recurrence ----------------
    reg  [IDX_W-1:0] kcnt;
    reg  [MET_W-1:0] pk_m;
    reg  [IDX_W-1:0] pk_idx;
    reg  [MET_W-1:0] floor;

    wire [IDX_W-1:0] idx0 = kcnt;
    wire [IDX_W-1:0] idx1 = kcnt + (s1_v0 ? 1'b1 : 1'b0);
    wire [1:0]       nvalid = {1'b0,s1_v0} + {1'b0,s1_v1};
    wire b0 = s1_v0 && (idx0 == P-1);      // lane0 is the period boundary (P even — e.g. 74304)
    wire b1 = s1_v1 && (idx1 == P-1);      // lane1 is the boundary (P odd — tb/pdl2_sweep verified)

    // normal (no boundary in this beat): one compare against the pre-selected beat max
    wire             win     = (s1_bmax > pk_m);
    wire [MET_W-1:0] norm_pk = win ? s1_bmax : pk_m;
    wire [IDX_W-1:0] norm_idx= win ? (s1_l1win ? idx1 : idx0) : pk_idx;

    // b0 close (lane0 only): period N max includes lane0, excludes lane1 (next period)
    wire             l0win  = s1_v0 && (s1_m0 > pk_m);
    wire [MET_W-1:0] c0_pk  = l0win ? s1_m0 : pk_m;
    wire [IDX_W-1:0] c0_idx = l0win ? idx0  : pk_idx;

    // b1 close (lane0 folded first, then lane1 closes): kept for faithfulness
    wire [MET_W-1:0] t_pk  = (s1_v0 && (s1_m0>pk_m)) ? s1_m0 : pk_m;
    wire [IDX_W-1:0] t_idx = (s1_v0 && (s1_m0>pk_m)) ? idx0  : pk_idx;
    wire             l1b1  = s1_v1 && (s1_m1 > t_pk);
    wire [MET_W-1:0] c1_pk = l1b1 ? s1_m1 : t_pk;
    wire [IDX_W-1:0] c1_idx= l1b1 ? idx1  : t_idx;

    // leaky floor — 2-step EMA (lane0 then lane1), fully-signed (so >>> stays arithmetic)
    wire signed [MET_W+1:0] f0  = $signed({2'b00, floor});
    wire signed [MET_W+1:0] fn0 = f0 + (($signed({2'b00, s1_m0}) - f0) >>> K_FLOOR);
    wire [MET_W-1:0] fa = s1_v0 ? fn0[MET_W-1:0] : floor;          // floor after lane0
    wire signed [MET_W+1:0] f1  = $signed({2'b00, fa});
    wire signed [MET_W+1:0] fn1 = f1 + (($signed({2'b00, s1_m1}) - f1) >>> K_FLOOR);
    wire [MET_W-1:0] floor_next = s1_v1 ? fn1[MET_W-1:0] : fa;     // floor after lane1

    // commit register (-> stage 3)
    reg              cm_en;
    reg [IDX_W-1:0]  cm_idx;
    reg [MET_W-1:0]  cm_pk, cm_floor;

    always @(posedge clk) begin
        if (!rst_n) begin
            kcnt<=0; pk_m<=0; pk_idx<=0; floor<=0;
            cm_en<=1'b0; cm_idx<=0; cm_pk<=0; cm_floor<=0;
        end else if (s1_vany) begin
            floor <= floor_next;
            if (b0) begin                         // lane0 closes period N
                cm_en <= 1'b1; cm_idx <= c0_idx; cm_pk <= c0_pk; cm_floor <= floor;
                pk_m  <= s1_v1 ? s1_m1 : {MET_W{1'b0}};   // lane1 opens period N+1 @ index 0
                pk_idx<= {IDX_W{1'b0}};
                kcnt  <= s1_v1 ? 17'd1 : 17'd0;
            end else if (b1) begin                // lane1 closes period N (odd-P path; verified)
                cm_en <= 1'b1; cm_idx <= c1_idx; cm_pk <= c1_pk; cm_floor <= fa;
                pk_m  <= {MET_W{1'b0}}; pk_idx <= {IDX_W{1'b0}}; kcnt <= {IDX_W{1'b0}};
            end else begin                        // no boundary this beat
                cm_en <= 1'b0;
                pk_m  <= norm_pk; pk_idx <= norm_idx; kcnt <= kcnt + nvalid;
            end
        end else begin
            cm_en <= 1'b0;                        // idle beat: no commit
        end
    end

    // ---------------- Stage 3: m_start = (pk_idx - TAP_OFFSET) mod P + validity gate ------
    wire [IDX_W:0]   sub      = {1'b0, cm_idx} - TAP_OFFSET[IDX_W:0];
    wire [IDX_W-1:0] mstart_n = sub[IDX_W] ? (sub[IDX_W-1:0] + P[IDX_W-1:0]) : sub[IDX_W-1:0];
    wire             vp       = ({8'd0, cm_pk} >= cm_floor * THRESHOLD);
    always @(posedge clk) begin
        if (!rst_n) begin
            m_start <= 0; lock <= 1'b0;
        end else if (cm_en && vp) begin
            m_start <= mstart_n; lock <= 1'b1;
        end
    end
endmodule
`default_nettype wire
