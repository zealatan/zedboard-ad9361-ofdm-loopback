// cfo_corrector.v — policy (A) CFO correction: delay the stream through a FIFO, then rotate the
// WHOLE frame from its start by exp(-j*phase), phase origin = fstart (one origin per frame, for
// ISAC RD coherence). Samples before fstart pass through EXACTLY (true bypass, not rotate-by-0,
// since Q1.15 1.0 is inexact). NCO ROM = nco_cos/sin.mem (emitted bit-for-bit from the vendored
// nco_phase_gen.v). Rotator arithmetic (>>>15 floor + SATURATE) = complex_mult_iq_sat; inlined
// here so the bypass and rotated paths share one register stage and stay sample-aligned.
// All valid/tag regs reset; tvalid ignored in reset; s_axis_tready held high (no backpressure).
`default_nettype none
module cfo_corrector #(
    parameter integer WD    = 16,
    parameter integer DEPTH = 2048,          // >= estimation latency (~1765 for M=4)
    parameter integer NCO_W = 32
)(
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire [2*WD-1:0]      s_axis_tdata,
    input  wire                 s_axis_tvalid,
    output wire                 s_axis_tready,
    input  wire signed [NCO_W-1:0] step_word,
    input  wire                 est_valid,    // pulse: estimate ready
    input  wire [31:0]          fstart,
    output reg  [2*WD-1:0]      m_axis_tdata,
    output reg                  m_axis_tvalid
);
    assign s_axis_tready = 1'b1;
    wire accept = s_axis_tvalid;

    // ---- NCO sin/cos ROM (Q1.15), bit-identical to nco_phase_gen.v ----
    reg signed [15:0] COS [0:255];
    reg signed [15:0] SIN [0:255];
    initial begin $readmemh("nco_cos.mem", COS); $readmemh("nco_sin.mem", SIN); end

    // ---- delay FIFO (simple RAM, read-before-write => delay = DEPTH) ----
    reg [2*WD-1:0] mem [0:DEPTH-1];
    localparam integer AW = $clog2(DEPTH);
    reg [AW-1:0] waddr;
    reg [31:0]   scnt;                        // input sample count
    reg          full;                        // delay primed (scnt reached DEPTH)

    // ---- estimate latch ----
    reg signed [NCO_W-1:0] step_l;
    reg        est_ready;

    // ---- correction phase ----
    reg [NCO_W-1:0] phase_acc;
    reg             correcting;

    wire [2*WD-1:0] dout = mem[waddr];                 // x[scnt-DEPTH] (read before write)
    wire [31:0]     out_idx = scnt - DEPTH;            // valid when full
    wire            start_cond = est_ready && full && !correcting && (out_idx == fstart);
    wire            do_rot     = est_ready && full && (correcting || start_cond);

    wire [7:0] idx = phase_acc[NCO_W-1 -: 8];
    wire signed [15:0] c = COS[idx];
    wire signed [15:0] s = SIN[idx];
    wire signed [WD-1:0] di = $signed(dout[WD-1:0]);
    wire signed [WD-1:0] dq = $signed(dout[2*WD-1:WD]);
    wire signed [2*WD:0] rI = (di*c + dq*s) >>> 15;    // (I*cos + Q*sin) >>> 15
    wire signed [2*WD:0] rQ = (dq*c - di*s) >>> 15;    // (Q*cos - I*sin) >>> 15

    function signed [15:0] sat;
        input signed [2*WD:0] v;
        begin
            if (v > 32767)       sat = 16'sd32767;
            else if (v < -32768) sat = -16'sd32768;
            else                 sat = v[15:0];
        end
    endfunction

    integer k;
    always @(posedge clk) begin
        if (!rst_n) begin
            waddr<=0; scnt<=0; full<=1'b0; step_l<=0; est_ready<=1'b0;
            phase_acc<=0; correcting<=1'b0; m_axis_tdata<=0; m_axis_tvalid<=1'b0;
        end else begin
            if (est_valid) begin step_l <= step_word; est_ready <= 1'b1; end
            m_axis_tvalid <= 1'b0;
            if (accept) begin
                // output stage (delayed sample)
                if (full) begin
                    m_axis_tvalid <= 1'b1;
                    if (do_rot) m_axis_tdata <= {sat(rQ), sat(rI)};
                    else        m_axis_tdata <= dout;            // exact bypass
                    if (start_cond) begin correcting<=1'b1; phase_acc<=step_l; end
                    else if (correcting) phase_acc <= phase_acc + step_l;
                end
                // FIFO write + counters
                mem[waddr] <= s_axis_tdata;
                waddr <= (waddr == DEPTH-1) ? {AW{1'b0}} : waddr + 1'b1;
                scnt  <= scnt + 32'd1;
                if (scnt == DEPTH-1) full <= 1'b1;
            end
        end
    end
endmodule
`default_nettype wire
