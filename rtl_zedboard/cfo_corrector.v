// cfo_corrector.v — policy (A) CFO correction, PIPELINED for 100 MHz (sync_top_l1 timing fix).
//
// Single-cycle version missed 100 MHz (-3.947 ns). This version:
//   * delay FIFO -> true simple-dual-port BRAM (standard template: separate write/read pointers,
//     synchronous registered read + BRAM output register; ram_style="block", shreg_extract="no"
//     so it is NOT pulled into LUTRAM/SRL). Read latency = 2 (ram_q -> rd_data).
//   * read -> NCO sin/cos ROM -> rotator multiply -> sum -> saturate split one register per stage
//     (multiply gets input+output regs -> DSP48 MREG/PREG).
// Behaviour unchanged, latency only. Samples before fstart pass through EXACTLY. Values are
// bit-identical to cfo_golden.correct_frame. All valid/tag regs reset; tvalid ignored in reset.
//
// Output pipeline (FIFO delay = DEPTH, then 5 register stages); cycle table in microarch_cfo.md §2.1:
//   S0 addr : out_idx=scnt-DEPTH; phase for out_idx; present read ptr; advance phase_acc
//   S1 bram : ram_q = mem[rptr] (BRAM read)            ; carry idx/do_rot/ov (reg 1)
//   S2 bramQ: rd_data = ram_q  (BRAM output register)  ; carry idx/do_rot/ov (reg 2) -> aligned
//   S3 rom  : cos/sin = ROM[idx]; carry sample/do_rot
//   S4 mul  : four products registered (MREG)
//   S5 sum  : (sum)>>>15 + saturate, mux bypass -> m_axis (PREG)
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

    // ---- delay FIFO: simple dual-port BRAM, separate write/read pointers ----
    (* ram_style = "block", shreg_extract = "no" *) reg [2*WD-1:0] mem [0:DEPTH-1];
    localparam integer AW = $clog2(DEPTH);
    reg [AW-1:0] wptr, rptr;              // rptr reads the slot wptr is about to overwrite (delay=DEPTH)
    reg [2*WD-1:0] ram_q, rd_data;        // BRAM read reg + output reg (2-cycle synchronous read)
    reg [31:0] scnt;
    reg        full;

    // ---- estimate latch ----
    reg signed [NCO_W-1:0] step_l;
    reg        est_ready;

    // ---- S0: phase accumulator / control ----
    reg [NCO_W-1:0] phase_acc;
    reg             correcting;
    wire [31:0] out_idx    = scnt - DEPTH;
    wire        start_cond = est_ready && full && !correcting && (out_idx == fstart);
    wire        do_rot0    = est_ready && full && (correcting || start_cond);
    wire [7:0]  idx0       = phase_acc[NCO_W-1 -: 8];

    // ---- pipeline control regs (2 to align with 2-cycle BRAM read) ----
    reg [7:0] idx1, idx2;   reg do_rot1, do_rot2, ov1, ov2;
    reg [7:0] idx3;         reg do_rot3, ov3;        // S3 ROM stage tags
    reg [2*WD-1:0] byp3;    reg signed [15:0] cos3, sin3;
    reg signed [2*WD-1:0]  byp4;
    reg signed [2*WD-1:0]  pII4, pQQ4, pQC4, pIS4;   reg do_rot4, ov4;

    function signed [15:0] sat;
        input signed [2*WD:0] v;
        begin
            if (v > 32767)       sat = 16'sd32767;
            else if (v < -32768) sat = -16'sd32768;
            else                 sat = v[15:0];
        end
    endfunction
    wire signed [2*WD:0] sumI = ($signed(pII4) + $signed(pQQ4)) >>> 15;   // (I*cos + Q*sin) >>> 15
    wire signed [2*WD:0] sumQ = ($signed(pQC4) - $signed(pIS4)) >>> 15;   // (Q*cos - I*sin) >>> 15

    always @(posedge clk) begin
        if (!rst_n) begin
            wptr<=0; rptr<=0; ram_q<=0; rd_data<=0; scnt<=0; full<=1'b0;
            step_l<=0; est_ready<=1'b0; phase_acc<=0; correcting<=1'b0;
            idx1<=0; idx2<=0; do_rot1<=1'b0; do_rot2<=1'b0; ov1<=1'b0; ov2<=1'b0;
            idx3<=0; do_rot3<=1'b0; ov3<=1'b0; byp3<=0; cos3<=0; sin3<=0;
            byp4<=0; pII4<=0; pQQ4<=0; pQC4<=0; pIS4<=0; do_rot4<=1'b0; ov4<=1'b0;
            m_axis_tdata<=0; m_axis_tvalid<=1'b0;
        end else begin
            if (est_valid) begin step_l <= step_word; est_ready <= 1'b1; end
            m_axis_tvalid <= 1'b0;

            if (accept) begin
                // ---- S0: write BRAM, read-first (ram_q gets old mem[rptr]=x[out_idx]) + advance phase
                ram_q <= mem[rptr];                // read port (read-first => x[scnt-DEPTH])
                mem[wptr] <= s_axis_tdata;          // write port
                wptr <= (wptr == DEPTH-1) ? {AW{1'b0}} : wptr + 1'b1;
                rptr <= (rptr == DEPTH-1) ? {AW{1'b0}} : rptr + 1'b1;  // rptr == wptr (read-first)
                scnt <= scnt + 32'd1;
                if (scnt == DEPTH-1) full <= 1'b1;

                idx1 <= idx0; do_rot1 <= do_rot0; ov1 <= full;
                if (start_cond) begin correcting<=1'b1; phase_acc<=step_l; end
                else if (correcting) phase_acc <= phase_acc + step_l;

                // ---- S1->S2: BRAM output register + align control ----
                rd_data <= ram_q;
                idx2 <= idx1; do_rot2 <= do_rot1; ov2 <= ov1;

                // ---- S2->S3: ROM lookup (sample rd_data now aligned with idx2) ----
                byp3 <= rd_data; cos3 <= COS[idx2]; sin3 <= SIN[idx2];
                do_rot3 <= do_rot2; ov3 <= ov2;

                // ---- S3->S4: multiply (MREG) ----
                byp4 <= byp3;
                pII4 <= $signed(byp3[WD-1:0])    * cos3;   // I*cos
                pQQ4 <= $signed(byp3[2*WD-1:WD]) * sin3;   // Q*sin
                pQC4 <= $signed(byp3[2*WD-1:WD]) * cos3;   // Q*cos
                pIS4 <= $signed(byp3[WD-1:0])    * sin3;   // I*sin
                do_rot4 <= do_rot3; ov4 <= ov3;

                // ---- S4->S5: sum + saturate + bypass mux (PREG / output) ----
                if (do_rot4) m_axis_tdata <= {sat(sumQ), sat(sumI)};
                else         m_axis_tdata <= byp4;
                m_axis_tvalid <= ov4;
            end
        end
    end
endmodule
`default_nettype wire
