// peak_detect_l2.v — L=2 lock detector. Correct index tracking: the two lanes of a beat
// are two consecutive metrics (lane0 = earlier window, lane1 = later), BUT the first beat
// emits only lane1 (warm-up), so kcnt must advance per VALID lane, not per beat. This is
// exactly the scalar peak_detector step applied twice/clock (lane0 then lane1), chained.
// metric[0]=window 0 (no drop). Same periodic max-hold + leaky floor as the scalar.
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
    reg  [IDX_W-1:0] kcnt;
    reg  [MET_W-1:0] pk_m;
    reg  [IDX_W-1:0] pk_idx;
    reg  [MET_W-1:0] floor;

    wire [MET_W-1:0] mm [0:1];
    assign mm[0] = m_metric[0 +: MET_W];
    assign mm[1] = m_metric[MET_W +: MET_W];

    // ----- one scalar peak_detector step (combinational next-state) -----
    // inputs: state (kc,pm,pi,fl,ms,lk) + (valid, metric); outputs: next state
    function [IDX_W-1:0] mstart_of; input [IDX_W-1:0] idx; reg [IDX_W:0] s; begin
        s = {1'b0, idx} - TAP_OFFSET[IDX_W:0];
        mstart_of = s[IDX_W] ? (s[IDX_W-1:0] + P[IDX_W-1:0]) : s[IDX_W-1:0];
    end endfunction

    // lane0 step
    wire       v0 = m_valid[0];
    wire       nm0 = (mm[0] > pk_m);
    wire [MET_W-1:0] pm0 = nm0 ? mm[0] : pk_m;
    wire [IDX_W-1:0] pi0 = nm0 ? kcnt  : pk_idx;
    wire       bnd0 = (kcnt == P-1);
    wire       vp0  = ({8'd0, pm0} >= floor * THRESHOLD);
    // leaky floor — compute in a FULLY-SIGNED wire (so >>> stays arithmetic), then truncate
    // and v-gate separately. Folding this into an unsigned ternary would demote >>> to a
    // logical shift (unsigned context) and blow floor up when mm<floor.
    wire signed [MET_W+1:0] fd0 = $signed({2'b00, mm[0]}) - $signed({2'b00, floor});
    wire signed [MET_W+1:0] fn0 = $signed({2'b00, floor}) + (fd0 >>> K_FLOOR);
    wire [MET_W-1:0] fl0 = v0 ? fn0[MET_W-1:0] : floor;
    // state after lane0
    wire [MET_W-1:0] s1_pm  = !v0 ? pk_m   : (bnd0 ? {MET_W{1'b0}} : pm0);
    wire [IDX_W-1:0] s1_pi  = !v0 ? pk_idx : (bnd0 ? {IDX_W{1'b0}} : pi0);
    wire [IDX_W-1:0] s1_kc  = !v0 ? kcnt   : (bnd0 ? {IDX_W{1'b0}} : kcnt + 1'b1);
    wire [MET_W-1:0] s1_fl  = fl0;
    wire             s1_lk  = (v0 && bnd0 && vp0) ? 1'b1 : lock;
    wire [IDX_W-1:0] s1_ms  = (v0 && bnd0 && vp0) ? mstart_of(pi0) : m_start;

    // lane1 step (on state-after-lane0)
    wire       v1 = m_valid[1];
    wire       nm1 = (mm[1] > s1_pm);
    wire [MET_W-1:0] pm1 = nm1 ? mm[1] : s1_pm;
    wire [IDX_W-1:0] pi1 = nm1 ? s1_kc : s1_pi;
    wire       bnd1 = (s1_kc == P-1);
    wire       vp1  = ({8'd0, pm1} >= s1_fl * THRESHOLD);
    wire signed [MET_W+1:0] fd1 = $signed({2'b00, mm[1]}) - $signed({2'b00, s1_fl});
    wire signed [MET_W+1:0] fn1 = $signed({2'b00, s1_fl}) + (fd1 >>> K_FLOOR);
    wire [MET_W-1:0] fl1 = v1 ? fn1[MET_W-1:0] : s1_fl;
    wire [MET_W-1:0] s2_pm  = !v1 ? s1_pm : (bnd1 ? {MET_W{1'b0}} : pm1);
    wire [IDX_W-1:0] s2_pi  = !v1 ? s1_pi : (bnd1 ? {IDX_W{1'b0}} : pi1);
    wire [IDX_W-1:0] s2_kc  = !v1 ? s1_kc : (bnd1 ? {IDX_W{1'b0}} : s1_kc + 1'b1);
    wire [MET_W-1:0] s2_fl  = fl1;
    wire             s2_lk  = (v1 && bnd1 && vp1) ? 1'b1 : s1_lk;
    wire [IDX_W-1:0] s2_ms  = (v1 && bnd1 && vp1) ? mstart_of(pi1) : s1_ms;

    always @(posedge clk) begin
        if (!rst_n) begin
            kcnt<=0; pk_m<=0; pk_idx<=0; floor<=0; m_start<=0; lock<=1'b0;
        end else begin
            kcnt<=s2_kc; pk_m<=s2_pm; pk_idx<=s2_pi; floor<=s2_fl; m_start<=s2_ms; lock<=s2_lk;
        end
    end
endmodule
`default_nettype wire
