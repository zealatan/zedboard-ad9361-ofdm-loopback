`timescale 1ns/1ps
`default_nettype none

// rate_adapter — L=2 front-end decimator for the fixed-rate sync chain.
//
// Interface (both sides identical, design principle): L=2 AXI-Stream beats,
// {sample1, sample0}, each {Q,I} S16 (64-bit payload). Rate reduction is
// expressed ONLY through gapped tvalid; the beat format never changes.
// Output beat duty = 1/D (D=1 bypass: one beat out per beat in).
//
// Datapath: cascade of up to three identical halfband ÷2 stages (hb2_l2).
// The N=35 Q15 halfband (rate_adapter_golden.HB) decomposes exactly onto the
// L=2 beat: even-phase taps (9 symmetric pairs) filter the lane0 history,
// the odd phase is the single center tap 16384 (= ×0.5) on a delayed lane1
// sample — one output sample per accepted input beat, pure feedforward.
// y[m] = Σ_j h[2j]·x[2m−2j] + 16384·x[2m−17],  x[2t]=lane0(t), x[2t+1]=lane1(t)
//      = Σ_{j=0..8} h[2j]·(d0[j]+d0[17−j]) + 16384·d1[9]   (symmetry folded)
//
// Bit-exact contract vs rate_adapter_golden.decimate_by2 (integer, causal,
// zero history): delay lines are FF-based with synchronous clear, so a reset
// or D-switch gives exactly the golden's x[<0]=0 history. Rounding/saturation
// per the spec fixed-point table: (sum + 2^14) >>> 15, saturate to S16.
//
// D switching (spec §4 delta): d_sel change raises a 1-cycle flush that
// clears all delay lines, pipeline valids and the output pairing register
// (pending half-pair DISCARDED; first beat after a switch starts at an even
// output-sample index / lane0). Because the clear is single-cycle and the
// zeroed history reproduces the golden exactly, no multi-sample tvalid-low
// transient window is needed.
//
// L is a parameter in name only in this scope: only L=2 is implemented and
// verified (design principle 6; no L=4).

module hb2_l2 #(
    parameter integer WD = 16
) (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               clear,          // flush: zero history/pipe/pairing
    input  wire [4*WD-1:0]    s_tdata,        // {q1,i1,q0,i0}
    input  wire               s_tvalid,
    output wire [4*WD-1:0]    m_tdata,
    output reg                m_tvalid
);
    // halfband even-phase taps h[2j], j=0..8 (Q15; h[2j]=h[34-2j]).
    // Stored as POSITIVE magnitudes; the alternating signs
    // (+,-,+,-,+,-,+,-,+) are applied explicitly in the t3 combine — this
    // keeps every multiply signed x positive (no negative-localparam product,
    // which the impulse gate caught mis-handling) and maps naturally onto
    // DSP48 add/sub cascades.
    localparam signed [WD-1:0] HE0 = 16'sd38,    HE1 = 16'sd90,
                               HE2 = 16'sd189,   HE3 = 16'sd352,
                               HE4 = 16'sd609,   HE5 = 16'sd1019,
                               HE6 = 16'sd1724,  HE7 = 16'sd3248,
                               HE8 = 16'sd10352;

    wire signed [WD-1:0] in_i0 = s_tdata[1*WD-1:0*WD];
    wire signed [WD-1:0] in_q0 = s_tdata[2*WD-1:1*WD];
    wire signed [WD-1:0] in_i1 = s_tdata[3*WD-1:2*WD];
    wire signed [WD-1:0] in_q1 = s_tdata[4*WD-1:3*WD];

    // ---- delay lines (FF, sync clear): lane0 depth 18, lane1 depth 10 ----
    reg signed [WD-1:0] d0i [0:17];
    reg signed [WD-1:0] d0q [0:17];
    reg signed [WD-1:0] d1i [0:9];
    reg signed [WD-1:0] d1q [0:9];

    // ---- pipeline registers ----
    // t1: symmetric pre-adds (S17) + aligned center sample
    reg signed [WD:0]   psi [0:8];
    reg signed [WD:0]   psq [0:8];
    reg signed [WD-1:0] c1i, c1q;
    // t2: products (S17 x S16 -> S33) + aligned center
    reg signed [32:0]   pri [0:8];
    reg signed [32:0]   prq [0:8];
    reg signed [WD-1:0] c2i, c2q;
    // t3: partial tree sums (3x) + center
    reg signed [34:0]   t3i0, t3i1, t3i2, t3q0, t3q1, t3q2;
    reg signed [WD-1:0] c3i, c3q;
    // t4: full sum (+ center<<14)
    reg signed [35:0]   s4i, s4q;
    // valid pipe: bit k true (pre-edge) at cycle t+1+k after the beat edge t;
    // s4 settles at edge t+4, so the y latch is gated by vpipe[4] at edge t+5.
    reg [4:0] vpipe;

    // output sample (t5) + pairing
    reg signed [WD-1:0] yi, yq;
    reg                 yv;
    reg                 phase;                 // 0: next sample -> lane0 (pend)
    reg signed [WD-1:0] pend_i, pend_q;
    reg [4*WD-1:0]      m_tdata_r;

    function signed [WD-1:0] sat16; input signed [35:0] v;
        sat16 = (v > 36'sd32767)  ? 16'sd32767  :
                (v < -36'sd32768) ? -16'sd32768 : v[WD-1:0];
    endfunction

    wire signed [35:0] rndi = (s4i + 36'sd16384) >>> 15;
    wire signed [35:0] rndq = (s4q + 36'sd16384) >>> 15;

    integer k;
    always @(posedge clk) begin
        if (!rst_n || clear) begin
            for (k=0;k<18;k=k+1) begin d0i[k]<=0; d0q[k]<=0; end
            for (k=0;k<10;k=k+1) begin d1i[k]<=0; d1q[k]<=0; end
            for (k=0;k<9;k=k+1)  begin psi[k]<=0; psq[k]<=0; pri[k]<=0; prq[k]<=0; end
            c1i<=0;c1q<=0;c2i<=0;c2q<=0;c3i<=0;c3q<=0;
            t3i0<=0;t3i1<=0;t3i2<=0;t3q0<=0;t3q1<=0;t3q2<=0;
            s4i<=0; s4q<=0; vpipe<=5'b0;
            yi<=0; yq<=0; yv<=1'b0; phase<=1'b0; pend_i<=0; pend_q<=0;
            m_tvalid<=1'b0; m_tdata_r<={4*WD{1'b0}};
        end else begin
            // ---- t0: accept beat -> shift history ----
            if (s_tvalid) begin
                for (k=17;k>0;k=k-1) begin d0i[k]<=d0i[k-1]; d0q[k]<=d0q[k-1]; end
                d0i[0]<=in_i0; d0q[0]<=in_q0;
                for (k=9;k>0;k=k-1)  begin d1i[k]<=d1i[k-1]; d1q[k]<=d1q[k-1]; end
                d1i[0]<=in_i1; d1q[0]<=in_q1;
            end

            // ---- t1: 9 symmetric pre-adds + center align ----
            // (latches the post-shift lines; gapped-input staleness is
            //  discarded by the valid pipe, so II=1 with no enable gating)
            psi[0]<=d0i[0]+d0i[17]; psq[0]<=d0q[0]+d0q[17];
            psi[1]<=d0i[1]+d0i[16]; psq[1]<=d0q[1]+d0q[16];
            psi[2]<=d0i[2]+d0i[15]; psq[2]<=d0q[2]+d0q[15];
            psi[3]<=d0i[3]+d0i[14]; psq[3]<=d0q[3]+d0q[14];
            psi[4]<=d0i[4]+d0i[13]; psq[4]<=d0q[4]+d0q[13];
            psi[5]<=d0i[5]+d0i[12]; psq[5]<=d0q[5]+d0q[12];
            psi[6]<=d0i[6]+d0i[11]; psq[6]<=d0q[6]+d0q[11];
            psi[7]<=d0i[7]+d0i[10]; psq[7]<=d0q[7]+d0q[10];
            psi[8]<=d0i[8]+d0i[9];  psq[8]<=d0q[8]+d0q[9];
            c1i<=d1i[9]; c1q<=d1q[9];

            // ---- t2: products (map to DSP48 pre-add*B when inferred) ----
            pri[0]<=psi[0]*HE0; prq[0]<=psq[0]*HE0;
            pri[1]<=psi[1]*HE1; prq[1]<=psq[1]*HE1;
            pri[2]<=psi[2]*HE2; prq[2]<=psq[2]*HE2;
            pri[3]<=psi[3]*HE3; prq[3]<=psq[3]*HE3;
            pri[4]<=psi[4]*HE4; prq[4]<=psq[4]*HE4;
            pri[5]<=psi[5]*HE5; prq[5]<=psq[5]*HE5;
            pri[6]<=psi[6]*HE6; prq[6]<=psq[6]*HE6;
            pri[7]<=psi[7]*HE7; prq[7]<=psq[7]*HE7;
            pri[8]<=psi[8]*HE8; prq[8]<=psq[8]*HE8;
            c2i<=c1i; c2q<=c1q;

            // ---- t3: 9 -> 3 partial sums (tap signs applied here) ----
            t3i0<=pri[0]-pri[1]+pri[2]; t3q0<=prq[0]-prq[1]+prq[2];
            t3i1<=pri[4]-pri[3]-pri[5]; t3q1<=prq[4]-prq[3]-prq[5];
            t3i2<=pri[6]-pri[7]+pri[8]; t3q2<=prq[6]-prq[7]+prq[8];
            c3i<=c2i; c3q<=c2q;

            // ---- t4: full sum + center*16384 ----
            // ($signed(): a concat is ALWAYS unsigned in Verilog; the raw
            //  {{20{sign}},c} form silently made this whole expression
            //  unsigned and zero-extended the negative t3 partials — caught
            //  by the impulse gate as +2^35-wrapped saturations.)
            s4i<=t3i0+t3i1+t3i2 + ($signed({{20{c3i[WD-1]}},c3i}) <<< 14);
            s4q<=t3q0+t3q1+t3q2 + ($signed({{20{c3q[WD-1]}},c3q}) <<< 14);

            // ---- valid pipe ----
            vpipe <= {vpipe[3:0], s_tvalid};

            // ---- t5: round/sat -> sample; pair into beats ----
            yv <= vpipe[4];
            if (vpipe[4]) begin yi<=sat16(rndi); yq<=sat16(rndq); end

            m_tvalid <= 1'b0;
            if (yv) begin
                if (!phase) begin
                    pend_i<=yi; pend_q<=yq; phase<=1'b1;
                end else begin
                    m_tdata_r <= {yq, yi, pend_q, pend_i};
                    m_tvalid  <= 1'b1;
                    phase <= 1'b0;
                end
            end
        end
    end

    assign m_tdata = m_tdata_r;
endmodule


module rate_adapter #(
    parameter integer WD = 16,
    parameter integer L  = 2      // only L=2 implemented/verified in this scope
) (
    input  wire               clk,
    input  wire               rst_n,
    input  wire [1:0]         d_sel,          // 00:D=1 01:D=2 10:D=4 11:D=8
    input  wire [2*L*WD-1:0]  s_axis_tdata,   // {q1,i1,q0,i0}
    input  wire               s_axis_tvalid,
    output wire               s_axis_tready,  // always 1 (no backpressure)
    output reg  [2*L*WD-1:0]  m_axis_tdata,
    output reg                m_axis_tvalid
);
    assign s_axis_tready = 1'b1;

    // D-switch flush (1 cycle)
    reg [1:0] d_q;
    wire flush = (d_q != d_sel);
    always @(posedge clk) begin
        if (!rst_n) d_q <= 2'b00;
        else        d_q <= d_sel;
    end

    // stage enables: beats enter stage1 whenever D>=2; deeper stages are fed
    // by the previous stage's (already gapped) output valid.
    wire [4*WD-1:0] s1_d, s2_d, s3_d;
    wire            s1_v, s2_v, s3_v;

    hb2_l2 #(.WD(WD)) u_s1 (.clk(clk), .rst_n(rst_n), .clear(flush),
        .s_tdata(s_axis_tdata), .s_tvalid(s_axis_tvalid && (d_q != 2'b00)),
        .m_tdata(s1_d), .m_tvalid(s1_v));
    hb2_l2 #(.WD(WD)) u_s2 (.clk(clk), .rst_n(rst_n), .clear(flush),
        .s_tdata(s1_d), .s_tvalid(s1_v && d_q[1]),             // D=4 or 8
        .m_tdata(s2_d), .m_tvalid(s2_v));
    hb2_l2 #(.WD(WD)) u_s3 (.clk(clk), .rst_n(rst_n), .clear(flush),
        .s_tdata(s2_d), .s_tvalid(s2_v && (d_q == 2'b11)),     // D=8
        .m_tdata(s3_d), .m_tvalid(s3_v));

    // output select (registered once; D=1 bypass keeps beat format/order)
    always @(posedge clk) begin
        if (!rst_n || flush) begin
            m_axis_tdata  <= {2*L*WD{1'b0}};
            m_axis_tvalid <= 1'b0;
        end else begin
            case (d_q)
                2'b00: begin m_axis_tdata <= s_axis_tdata; m_axis_tvalid <= s_axis_tvalid; end
                2'b01: begin m_axis_tdata <= s1_d;         m_axis_tvalid <= s1_v;          end
                2'b10: begin m_axis_tdata <= s2_d;         m_axis_tvalid <= s2_v;          end
                2'b11: begin m_axis_tdata <= s3_d;         m_axis_tvalid <= s3_v;          end
            endcase
        end
    end
endmodule
`default_nettype wire
