// cfo_cp_autocorr_l2.v — L=2 (2 samples/clock) CP autocorrelation, M-symbol coherent average.
// Produces the SAME R as cfo_cp_autocorr (L=1): R = Σ conj(x[base+i])·x[base+i+NSC] over the M
// data-symbol CP windows. Two products/clock (lane0 = earlier sample, lane1 = later).
//
// Per-lane window detection is PARITY-AGNOSTIC: each lane's absolute index is range-checked
// against all M body-partner windows [ws_j, ws_j+CP_LEN), ws_j = fstart+(SKIP+j)*SYM_LEN+NSC
// (no "window starts on lane0" assumption — works for even OR odd fstart). Each lane feeds its
// own 4 DSP48 MACCs (8 total); the 8 sub-accumulators are combined ONCE at emit:
//   r_i = (a_rr0+a_rr1)+(a_ii0+a_ii1)   r_q = (a_ri0+a_ri1)-(a_ir0+a_ir1)
// All valid/tag regs reset; tvalid ignored in reset; s_axis_tready high (no backpressure).
`default_nettype none
module cfo_cp_autocorr_l2 #(
    parameter integer WD      = 16,
    parameter integer NSC     = 256,
    parameter integer CP_LEN  = 32,
    parameter integer SYM_LEN = 288,
    parameter integer M       = 4,
    parameter integer SKIP    = 2,
    parameter integer GUARD   = 1,
    parameter integer ACC_W   = 2*WD + 1 + $clog2(CP_LEN*M) + GUARD   // 41 for M=4
)(
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire [2*2*WD-1:0]    s_axis_tdata,     // {sample1,sample0}, each {Q,I}; lane0 earlier
    input  wire                 s_axis_tvalid,
    output wire                 s_axis_tready,
    input  wire                 arm,
    input  wire [31:0]          fstart,
    output reg  signed [ACC_W-1:0] r_i,
    output reg  signed [ACC_W-1:0] r_q,
    output reg                  r_valid
);
    assign s_axis_tready = 1'b1;
    wire accept = s_axis_tvalid;
    localparam integer DHALF = NSC/2;            // 128 beats of delay

    // ---- NSC-sample delay line, 2 samples/beat (beat shift register, depth DHALF) ----
    reg [2*2*WD-1:0] sr [0:DHALF-1];
    reg [31:0] scnt;                             // abs index of lane0 (advances by 2)
    reg        armed, started;
    reg [31:0] ws0, ws1, ws2, ws3;               // M=4 window start indices
    reg [$clog2(M*CP_LEN+1)-1:0] cnt;            // products accumulated (0..128)

    wire [2*2*WD-1:0] delb = sr[DHALF-1];        // beat NSC/2 ago (pre-shift)
    // lane0 (abs=scnt): del = x[scnt-NSC] = delb.lane0 ; cur = tdata.lane0
    wire signed [WD-1:0] dr0=$signed(delb[WD-1:0]),         di0=$signed(delb[2*WD-1:WD]);
    wire signed [WD-1:0] cr0=$signed(s_axis_tdata[WD-1:0]), ci0=$signed(s_axis_tdata[2*WD-1:WD]);
    // lane1 (abs=scnt+1): del = x[scnt+1-NSC] = delb.lane1 ; cur = tdata.lane1
    wire signed [WD-1:0] dr1=$signed(delb[2*WD +: WD]),     di1=$signed(delb[3*WD +: WD]);
    wire signed [WD-1:0] cr1=$signed(s_axis_tdata[2*2*WD-2*WD +: WD]);
    wire signed [WD-1:0] ci1=$signed(s_axis_tdata[2*2*WD-WD   +: WD]);

    function inwin; input [31:0] a; begin
        inwin = started &&
          ( (a>=ws0 && a<ws0+CP_LEN) || (a>=ws1 && a<ws1+CP_LEN) ||
            (a>=ws2 && a<ws2+CP_LEN) || (a>=ws3 && a<ws3+CP_LEN) );
    end endfunction
    wire en0 = accept && inwin(scnt);
    wire en1 = accept && inwin(scnt+1);

    // ---- pipeline ----
    reg signed [WD-1:0] m_dr0,m_di0,m_cr0,m_ci0, m_dr1,m_di1,m_cr1,m_ci1;
    reg m_en0, m_en1;
    reg signed [2*WD-1:0] prr0,pii0,pri0,pir0, prr1,pii1,pri1,pir1;
    reg a_en0, a_en1;
    reg signed [ACC_W-1:0] a_rr0,a_ii0,a_ri0,a_ir0, a_rr1,a_ii1,a_ri1,a_ir1;
    reg a_last;
    // S3a pairwise-sum registers (123 MHz fix: the old single-cycle emit
    // (a_ri0+a_ri1)-(a_ir0+a_ir1) was an 11-CARRY4 fabric chain into the
    // combine-DSP A input — the @123 critical path). Feedforward only; the
    // accumulate loop (DSP P-regs) is untouched. r_valid moves 1 cycle later.
    reg signed [ACC_W-1:0] p_rr,p_ii,p_ri,p_ir;
    reg p_v;

    function [ACC_W-1:0] sx; input signed [2*WD-1:0] v; sx={{(ACC_W-2*WD){v[2*WD-1]}},v}; endfunction

    integer k;
    always @(posedge clk) begin
        if (!rst_n) begin
            scnt<=0; armed<=1'b0; started<=1'b0; ws0<=0;ws1<=0;ws2<=0;ws3<=0; cnt<=0;
            m_en0<=1'b0; m_en1<=1'b0; a_en0<=1'b0; a_en1<=1'b0; a_last<=1'b0;
            m_dr0<=0;m_di0<=0;m_cr0<=0;m_ci0<=0; m_dr1<=0;m_di1<=0;m_cr1<=0;m_ci1<=0;
            prr0<=0;pii0<=0;pri0<=0;pir0<=0; prr1<=0;pii1<=0;pri1<=0;pir1<=0;
            a_rr0<=0;a_ii0<=0;a_ri0<=0;a_ir0<=0; a_rr1<=0;a_ii1<=0;a_ri1<=0;a_ir1<=0;
            p_rr<=0;p_ii<=0;p_ri<=0;p_ir<=0; p_v<=1'b0;
            r_i<=0; r_q<=0; r_valid<=1'b0;
            for (k=0;k<DHALF;k=k+1) sr[k]<=0;
        end else begin
            // ---- S0: arm + window detect + capture ----
            m_en0<=1'b0; m_en1<=1'b0;
            if (arm) begin
                armed<=1'b1; started<=1'b1; cnt<=0;
                ws0<=fstart+SKIP*SYM_LEN+NSC;      ws1<=fstart+SKIP*SYM_LEN+NSC+SYM_LEN;
                ws2<=fstart+SKIP*SYM_LEN+NSC+2*SYM_LEN; ws3<=fstart+SKIP*SYM_LEN+NSC+3*SYM_LEN;
                a_rr0<=0;a_ii0<=0;a_ri0<=0;a_ir0<=0; a_rr1<=0;a_ii1<=0;a_ri1<=0;a_ir1<=0;
            end
            if (accept) begin
                for (k=DHALF-1;k>0;k=k-1) sr[k]<=sr[k-1];
                sr[0]<=s_axis_tdata;
                scnt<=scnt+32'd2;
                m_dr0<=dr0; m_di0<=di0; m_cr0<=cr0; m_ci0<=ci0; m_en0<=en0;
                m_dr1<=dr1; m_di1<=di1; m_cr1<=cr1; m_ci1<=ci1; m_en1<=en1;
            end

            // ---- S1: multiply (MREG) ----
            prr0<=m_dr0*m_cr0; pii0<=m_di0*m_ci0; pri0<=m_dr0*m_ci0; pir0<=m_di0*m_cr0;
            prr1<=m_dr1*m_cr1; pii1<=m_di1*m_ci1; pri1<=m_dr1*m_ci1; pir1<=m_di1*m_cr1;
            a_en0<=m_en0; a_en1<=m_en1;

            // ---- S2: accumulate (8 DSP P-regs) + count ----
            if (a_en0) begin a_rr0<=a_rr0+sx(prr0); a_ii0<=a_ii0+sx(pii0);
                             a_ri0<=a_ri0+sx(pri0); a_ir0<=a_ir0+sx(pir0); end
            if (a_en1) begin a_rr1<=a_rr1+sx(prr1); a_ii1<=a_ii1+sx(pii1);
                             a_ri1<=a_ri1+sx(pri1); a_ir1<=a_ir1+sx(pir1); end
            a_last <= 1'b0;
            if (a_en0 | a_en1) begin
                cnt <= cnt + a_en0 + a_en1;
                if (cnt + a_en0 + a_en1 == M*CP_LEN) a_last <= 1'b1;
            end

            // ---- S3a: pairwise sums (registered) ----
            p_v <= a_last;
            if (a_last) begin
                p_rr <= a_rr0 + a_rr1;  p_ii <= a_ii0 + a_ii1;
                p_ri <= a_ri0 + a_ri1;  p_ir <= a_ir0 + a_ir1;
            end

            // ---- S3b: final combine + emit (one add/sub each) ----
            r_valid <= 1'b0;
            if (p_v) begin
                r_i <= p_rr + p_ii;
                r_q <= p_ri - p_ir;
                r_valid <= 1'b1;
            end
        end
    end
endmodule
`default_nettype wire
