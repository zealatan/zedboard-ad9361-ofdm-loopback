// cfo_cp_autocorr.v — m_start-triggered CP autocorrelation with M-symbol coherent average.
// Forward convention (bit-exact to cfo_golden.cp_autocorr_int):
//   R = Σ_{j=0}^{M-1} Σ_{i=0}^{CP_LEN-1} conj(x[base_j+i]) · x[base_j+i+NSC]
//   base_j = fstart + (SKIP+j)*SYM_LEN         (SKIP=2 preamble symbols)
// At absolute sample n = base_j+i+NSC (the "body partner"), x[n-NSC] is the CP sample:
//   pr = xr[n-NSC]*xr[n] + xi[n-NSC]*xi[n]     (Re conj(del)·cur)
//   pi = xr[n-NSC]*xi[n] - xi[n-NSC]*xr[n]
// All valid/tag regs reset; tvalid ignored during reset; s_axis_tready held high (no backpressure).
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
    input  wire                 arm,              // pulse: begin watching for fstart
    input  wire [31:0]          fstart,           // absolute sample index of frame start
    output reg  signed [ACC_W-1:0] r_i,
    output reg  signed [ACC_W-1:0] r_q,
    output reg                  r_valid
);
    assign s_axis_tready = 1'b1;
    wire accept = s_axis_tvalid;

    // NSC-sample delay line: before the shift, sr[NSC-1] = x[scnt-NSC]; cur = s_axis_tdata = x[scnt]
    reg [2*WD-1:0] sr [0:NSC-1];
    reg [31:0] scnt;
    reg        armed;
    reg [31:0] first;                       // = fstart + SKIP*SYM_LEN + NSC
    reg        started;
    reg [$clog2(SYM_LEN)-1:0] symphase;
    reg [$clog2(M+1)-1:0]     symidx;
    reg signed [ACC_W-1:0] acc_i, acc_q;

    wire [2*WD-1:0] del = sr[NSC-1];
    wire signed [WD-1:0] cr = $signed(s_axis_tdata[WD-1:0]);
    wire signed [WD-1:0] ci = $signed(s_axis_tdata[2*WD-1:WD]);
    wire signed [WD-1:0] dr = $signed(del[WD-1:0]);
    wire signed [WD-1:0] di = $signed(del[2*WD-1:WD]);
    wire signed [2*WD:0] pr = dr*cr + di*ci;   // conj(del)·cur real  (S33)
    wire signed [2*WD:0] pi = dr*ci - di*cr;   // imag

    wire at_first = armed && !started && (scnt == first);
    wire in_win   = started && (symidx < M) && (symphase < CP_LEN);
    wire acc_now  = accept && (at_first || in_win);
    wire last_acc = acc_now && (symidx == M-1) && (symphase == CP_LEN-1);

    integer k;
    always @(posedge clk) begin
        if (!rst_n) begin
            scnt<=0; armed<=1'b0; first<=0; started<=1'b0; symphase<=0; symidx<=0;
            acc_i<=0; acc_q<=0; r_i<=0; r_q<=0; r_valid<=1'b0;
            for (k=0;k<NSC;k=k+1) sr[k]<=0;
        end else begin
            r_valid <= 1'b0;                    // default pulse
            if (arm) begin
                armed   <= 1'b1;
                first   <= fstart + SKIP*SYM_LEN + NSC;
                started <= 1'b0; symidx<=0; symphase<=0; acc_i<=0; acc_q<=0;
            end
            if (accept) begin
                // delay line + absolute counter
                for (k=NSC-1;k>0;k=k-1) sr[k]<=sr[k-1];
                sr[0]<=s_axis_tdata;
                scnt<=scnt+32'd1;

                if (acc_now) begin
                    acc_i <= acc_i + {{(ACC_W-(2*WD+1)){pr[2*WD]}}, pr};
                    acc_q <= acc_q + {{(ACC_W-(2*WD+1)){pi[2*WD]}}, pi};
                end
                // window phase bookkeeping
                if (at_first) begin
                    started  <= 1'b1;
                    symphase <= 1'b1;           // this sample was symphase 0 (accumulated above)
                    symidx   <= 0;
                end else if (in_win || (started && symidx < M)) begin
                    if (symphase == SYM_LEN-1) begin
                        symphase <= 0; symidx <= symidx + 1'b1;
                    end else begin
                        symphase <= symphase + 1'b1;
                    end
                end
                if (last_acc) begin
                    r_i <= acc_i + {{(ACC_W-(2*WD+1)){pr[2*WD]}}, pr};
                    r_q <= acc_q + {{(ACC_W-(2*WD+1)){pi[2*WD]}}, pi};
                    r_valid <= 1'b1;
                    started <= 1'b0; armed <= 1'b0;
                end
            end
        end
    end
endmodule
`default_nettype wire
