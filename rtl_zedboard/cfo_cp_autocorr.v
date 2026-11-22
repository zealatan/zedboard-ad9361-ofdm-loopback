// cfo_cp_autocorr.v — m_start-triggered CP autocorrelation, M-symbol coherent average.
// PIPELINED for 123 MHz. Forward convention (bit-exact to cfo_golden.cp_autocorr_int):
//   R = Σ_{j=0}^{M-1} Σ_{i=0}^{CP_LEN-1} conj(x[base_j+i]) · x[base_j+i+NSC]
//   base_j = fstart + (SKIP+j)*SYM_LEN       (SKIP=2 preamble symbols)
// At absolute sample n = base_j+i+NSC (body partner) x[n-NSC] is the CP sample:
//   r_i = Σ ( xr[n-NSC]*xr[n] + xi[n-NSC]*xi[n] )   r_q = Σ ( xr[n-NSC]*xi[n] - xi[n-NSC]*xr[n] )
//
// Timing fix (laptop §12.3: critical path was pr DSP → acc_i, 9.358 ns, CARRY4×10, unpipelined).
// Chosen structure = FOUR native DSP48 MACCs (one per real product stream) with the per-sample
// accumulate in the DSP P-register, and the complex combine done ONCE at emit:
//   a_rr=Σ dr·cr   a_ii=Σ di·ci   a_ri=Σ dr·ci   a_ir=Σ di·cr   (each: registered mult → P-acc)
//   r_i = a_rr + a_ii ,  r_q = a_ri − a_ir       (single add, one-shot, off the per-sample path)
// vs. pre-summing (pr=dr·cr+di·ci then one accumulator): pre-summing needs a fabric adder between
// the DSP and the accumulator (the old CARRY4 path); four separate MACCs keep the add inside the
// DSP P-register, so the per-sample recurrence is one DSP accumulate and the 41-bit combine add
// moves to its own emit-time stage. Estimate unchanged; latency +3 cycles. All valid/tags reset.
// Cycle alignment: microarch_cfo.md §1.5.
`default_nettype none
module cfo_cp_autocorr #(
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
    input  wire [2*WD-1:0]      s_axis_tdata,     // {Q,I}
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

    // ---- S0: NSC delay line + window FSM ----
    reg [2*WD-1:0] sr [0:NSC-1];
    reg [31:0] scnt;
    reg        armed, started;
    reg [31:0] first;
    reg [$clog2(SYM_LEN)-1:0] symphase;
    reg [$clog2(M+1)-1:0]     symidx;

    wire [2*WD-1:0] del = sr[NSC-1];                      // x[scnt-NSC] (pre-shift)
    wire at_first = armed && !started && (scnt == first);
    wire in_win   = started && (symidx < M) && (symphase < CP_LEN);
    wire acc_now  = accept && (at_first || in_win);
    wire last_acc = acc_now && (symidx == M-1) && (symphase == CP_LEN-1);

    // ---- S0->S1 capture ----
    reg signed [WD-1:0] m_dr, m_di, m_cr, m_ci;
    reg        m_en, m_last;
    // ---- S1->S2 products (DSP MREG) ----
    reg signed [2*WD-1:0] p_rr, p_ii, p_ri, p_ir;
    reg        a_en, a_last1;
    // ---- S2 accumulators (DSP P-register) ----
    reg signed [ACC_W-1:0] a_rr, a_ii, a_ri, a_ir;
    reg        a_last2;

    function [ACC_W-1:0] sx; input signed [2*WD-1:0] v; sx = {{(ACC_W-2*WD){v[2*WD-1]}}, v}; endfunction

    integer k;
    always @(posedge clk) begin
        if (!rst_n) begin
            scnt<=0; armed<=1'b0; started<=1'b0; first<=0; symphase<=0; symidx<=0;
            m_dr<=0; m_di<=0; m_cr<=0; m_ci<=0; m_en<=1'b0; m_last<=1'b0;
            p_rr<=0; p_ii<=0; p_ri<=0; p_ir<=0; a_en<=1'b0; a_last1<=1'b0;
            a_rr<=0; a_ii<=0; a_ri<=0; a_ir<=0; a_last2<=1'b0;
            r_i<=0; r_q<=0; r_valid<=1'b0;
            for (k=0;k<NSC;k=k+1) sr[k]<=0;
        end else begin
            // ---- S0: FSM + capture ----
            m_en <= 1'b0; m_last <= 1'b0;
            if (arm) begin
                armed<=1'b1; first<=fstart + SKIP*SYM_LEN + NSC;
                started<=1'b0; symidx<=0; symphase<=0;
                a_rr<=0; a_ii<=0; a_ri<=0; a_ir<=0;   // reset accumulators (pipeline idle until 1st a_en)
            end
            if (accept) begin
                for (k=NSC-1;k>0;k=k-1) sr[k]<=sr[k-1];
                sr[0]<=s_axis_tdata;
                scnt<=scnt+32'd1;
                // capture the sample pair + tags for this window position
                m_dr <= $signed(del[WD-1:0]);   m_di <= $signed(del[2*WD-1:WD]);
                m_cr <= $signed(s_axis_tdata[WD-1:0]); m_ci <= $signed(s_axis_tdata[2*WD-1:WD]);
                m_en <= acc_now; m_last <= last_acc;
                if (at_first) begin started<=1'b1; symphase<=1'b1; symidx<=0; end
                else if (in_win || (started && symidx < M)) begin
                    if (symphase == SYM_LEN-1) begin symphase<=0; symidx<=symidx+1'b1; end
                    else symphase <= symphase + 1'b1;
                end
                if (last_acc) begin started<=1'b0; armed<=1'b0; end
            end

            // ---- S1: multiply (register products -> DSP MREG) ----
            p_rr <= m_dr*m_cr;  p_ii <= m_di*m_ci;  p_ri <= m_dr*m_ci;  p_ir <= m_di*m_cr;
            a_en <= m_en;  a_last1 <= m_last;

            // ---- S2: accumulate (DSP P-register) ----
            if (a_en) begin
                a_rr <= a_rr + sx(p_rr);  a_ii <= a_ii + sx(p_ii);
                a_ri <= a_ri + sx(p_ri);  a_ir <= a_ir + sx(p_ir);
            end
            a_last2 <= a_last1;

            // ---- S3: combine once (single add) + emit ----
            r_valid <= 1'b0;
            if (a_last2) begin
                r_i <= a_rr + a_ii;      // a_rr/a_ii already include the last product (added at S2)
                r_q <= a_ri - a_ir;
                r_valid <= 1'b1;
            end
        end
    end
endmodule
`default_nettype wire
