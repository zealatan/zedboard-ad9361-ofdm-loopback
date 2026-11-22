// cfo_corrector.v — policy (A) CFO correction, PIPELINED for 100 MHz (sync_top_l1 timing fix).
//
// Laptop P&R of the single-cycle version missed 100 MHz by -3.947 ns (fmax ~72 MHz): the
// critical path was waddr -> distributed-RAM FIFO read (RAMS64E + MUXF7/F8, fanout ~1047) ->
// saturating rotator (2 DSP) -> output, 13.894 ns unpipelined. This version:
//   * delay FIFO -> BRAM (ram_style="block", synchronous registered read + output register)
//   * splits FIFO read -> NCO sin/cos ROM -> rotator multiply -> sum -> saturate into one
//     register per stage (multiply gets input+output regs -> DSP48 MREG/PREG)
// Behaviour unchanged, latency only (see microarch_cfo.md §2 cycle table). Samples before
// fstart pass through EXACTLY (true bypass). Values are bit-identical to cfo_golden.correct_frame.
// All valid/tag regs reset; tvalid ignored in reset; s_axis_tready held high (no backpressure).
//
// Output pipeline (one register per stage; FIFO delay = DEPTH on top):
//   S0 addr : out_idx=scnt-DEPTH; phase for out_idx; read addr=waddr; advance phase_acc
//   S1 fifo : rd_data = x[out_idx] (BRAM registered read); carry idx/do_rot/bypass
//   S2 rom  : cos/sin = ROM[idx]; carry sample/do_rot/bypass
//   S3 mul  : four products registered (MREG)
//   S4 sum  : (sum)>>15 + saturate, mux bypass -> m_axis (PREG)
`default_nettype none
module cfo_corrector #(
    parameter integer WD    = 16,
    parameter integer DEPTH = 2048,          // >= estimation latency + output pipeline
    parameter integer NCO_W = 32
)(
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire [2*WD-1:0]      s_axis_tdata,
    input  wire                 s_axis_tvalid,
    output wire                 s_axis_tready,
    input  wire signed [NCO_W-1:0] step_word,
    input  wire                 est_valid,
    input  wire [31:0]          fstart,
    output reg  [2*WD-1:0]      m_axis_tdata,
    output reg                  m_axis_tvalid
);
    assign s_axis_tready = 1'b1;
    wire accept = s_axis_tvalid;

    // ---- NCO sin/cos ROM (Q1.15), bit-identical to nco_phase_gen.v ----
    (* rom_style = "block" *) reg signed [15:0] COS [0:255];
    (* rom_style = "block" *) reg signed [15:0] SIN [0:255];
    initial begin $readmemh("nco_cos.mem", COS); $readmemh("nco_sin.mem", SIN); end

    // ---- delay FIFO in BRAM (synchronous registered read, read-before-write => delay DEPTH) ----
    (* ram_style = "block" *) reg [2*WD-1:0] mem [0:DEPTH-1];
    localparam integer AW = $clog2(DEPTH);
    reg [AW-1:0] waddr;
    reg [31:0]   scnt;
    reg          full;

    // ---- estimate latch ----
    reg signed [NCO_W-1:0] step_l;
    reg        est_ready;

    // ---- S0: phase accumulator / control ----
    reg [NCO_W-1:0] phase_acc;
    reg             correcting;
    wire [31:0] out_idx   = scnt - DEPTH;
    wire        start_cond = est_ready && full && !correcting && (out_idx == fstart);
    wire        do_rot0    = est_ready && full && (correcting || start_cond);
    wire [7:0]  idx0       = phase_acc[NCO_W-1 -: 8];

    // ---- pipeline registers ----
    reg [2*WD-1:0] rd_data;                 // S1: BRAM read (registered)
    reg [7:0]  idx1;       reg do_rot1, ov1;
    reg [2*WD-1:0] byp2;   reg signed [15:0] cos2, sin2; reg do_rot2, ov2;
    reg signed [2*WD-1:0]  byp3;
    reg signed [2*WD-1:0]  pII3, pQQ3, pQC3, pIS3;       reg do_rot3, ov3;

    function signed [15:0] sat;
        input signed [2*WD:0] v;
        begin
            if (v > 32767)       sat = 16'sd32767;
            else if (v < -32768) sat = -16'sd32768;
            else                 sat = v[15:0];
        end
    endfunction

    wire signed [2*WD:0] sumI = ($signed(pII3) + $signed(pQQ3)) >>> 15;   // (I*cos + Q*sin) >>> 15
    wire signed [2*WD:0] sumQ = ($signed(pQC3) - $signed(pIS3)) >>> 15;   // (Q*cos - I*sin) >>> 15
    wire signed [WD-1:0] b3i = byp3[WD-1:0];
    wire signed [WD-1:0] b3q = byp3[2*WD-1:WD];

    always @(posedge clk) begin
        if (!rst_n) begin
            waddr<=0; scnt<=0; full<=1'b0; step_l<=0; est_ready<=1'b0;
            phase_acc<=0; correcting<=1'b0;
            rd_data<=0; idx1<=0; do_rot1<=1'b0; ov1<=1'b0;
            byp2<=0; cos2<=0; sin2<=0; do_rot2<=1'b0; ov2<=1'b0;
            byp3<=0; pII3<=0; pQQ3<=0; pQC3<=0; pIS3<=0; do_rot3<=1'b0; ov3<=1'b0;
            m_axis_tdata<=0; m_axis_tvalid<=1'b0;
        end else begin
            if (est_valid) begin step_l <= step_word; est_ready <= 1'b1; end
            m_axis_tvalid <= 1'b0;

            if (accept) begin                          // gap-free stream: pipeline advances per beat
                // ---- S0: read FIFO (registered) + write + advance phase ----
                rd_data <= mem[waddr];                 // x[out_idx]
                mem[waddr] <= s_axis_tdata;
                waddr <= (waddr == DEPTH-1) ? {AW{1'b0}} : waddr + 1'b1;
                scnt  <= scnt + 32'd1;
                if (scnt == DEPTH-1) full <= 1'b1;

                idx1    <= idx0;
                do_rot1 <= do_rot0;
                ov1     <= full;
                if (start_cond) begin correcting<=1'b1; phase_acc<=step_l; end
                else if (correcting) phase_acc <= phase_acc + step_l;

                // ---- S1->S2: ROM lookup ----
                byp2    <= rd_data;
                cos2    <= COS[idx1];
                sin2    <= SIN[idx1];
                do_rot2 <= do_rot1;
                ov2     <= ov1;

                // ---- S2->S3: multiply (MREG) ----
                byp3    <= byp2;
                pII3    <= $signed(byp2[WD-1:0])      * cos2;   // I*cos
                pQQ3    <= $signed(byp2[2*WD-1:WD])   * sin2;   // Q*sin
                pQC3    <= $signed(byp2[2*WD-1:WD])   * cos2;   // Q*cos
                pIS3    <= $signed(byp2[WD-1:0])      * sin2;   // I*sin
                do_rot3 <= do_rot2;
                ov3     <= ov2;

                // ---- S3->S4: sum + saturate + bypass mux (PREG / output) ----
                if (do_rot3) m_axis_tdata <= {sat(sumQ), sat(sumI)};
                else         m_axis_tdata <= {b3q, b3i};
                m_axis_tvalid <= ov3;
            end
        end
    end
endmodule
`default_nettype wire
