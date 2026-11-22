// cfo_corrector_l2.v — L=2 (2 samples/clock) policy-(A) CFO correction. Output de-interleaves to
// the SAME per-sample stream as cfo_corrector (L=1). 64-bit delay FIFO (simple dual-port BRAM,
// 2-cycle read); phase accumulator advances 2·step/clock, lane1 phase = lane0 phase + step; two
// NCO ROM lookups + two saturating rotators. Parity-agnostic start: the frame origin (fstart,
// phase 0) lands on lane0 (even fstart) or lane1 (odd fstart) — both handled. Samples before
// fstart pass through exactly. Values bit-identical to cfo_golden.correct_frame. Pipeline mirrors
// cfo_corrector (L=1) stage-for-stage, doubled per lane: FIFO delay DEPTH beats + 5 stages.
//   S0 addr; S1 bram ram_q; S2 bram out-reg rd_data (aligned); S3 ROM; S4 mult(MREG); S5 sum+sat.
// All valid/tag regs reset; tvalid ignored in reset.
`default_nettype none
module cfo_corrector_l2 #(
    parameter integer WD    = 16,
    parameter integer DEPTH = 1024,          // beats (= 2048 samples) >= est latency + pipeline
    parameter integer NCO_W = 32
)(
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire [2*2*WD-1:0]    s_axis_tdata,     // {sample1,sample0} each {Q,I}; lane0 earlier
    input  wire                 s_axis_tvalid,
    output wire                 s_axis_tready,
    input  wire signed [NCO_W-1:0] step_word,
    input  wire                 est_valid,
    input  wire [31:0]          fstart,
    output reg  [2*2*WD-1:0]    m_axis_tdata,
    output reg                  m_axis_tvalid
);
    assign s_axis_tready = 1'b1;
    wire accept = s_axis_tvalid;

    (* rom_style = "block" *) reg signed [15:0] COS [0:255];
    (* rom_style = "block" *) reg signed [15:0] SIN [0:255];
    initial begin $readmemh("nco_cos.mem", COS); $readmemh("nco_sin.mem", SIN); end

    (* ram_style = "block", shreg_extract = "no" *) reg [2*2*WD-1:0] mem [0:DEPTH-1];
    localparam integer AW = $clog2(DEPTH);
    reg [AW-1:0] wptr, rptr;
    reg [2*2*WD-1:0] ram_q, rd_data;
    reg [31:0] scnt;                           // abs index of lane0 (advances by 2)
    reg        full;

    reg signed [NCO_W-1:0] step_l;
    reg        est_ready;
    reg [NCO_W-1:0] phase_acc;                 // lane0 phase of the current output beat
    reg             correcting;

    wire [31:0] out_idx0 = scnt - 2*DEPTH;
    wire [31:0] out_idx1 = out_idx0 + 1;
    wire start_even = est_ready && full && !correcting && (out_idx0 == fstart);
    wire start_odd  = est_ready && full && !correcting && (out_idx1 == fstart) && (out_idx0 == fstart-1);
    wire do_rot0_0  = est_ready && full && (correcting || start_even);
    wire do_rot1_0  = est_ready && full && (correcting || start_even || start_odd);
    wire [NCO_W-1:0] ph0_0 = phase_acc;
    wire [NCO_W-1:0] ph1_0 = start_odd ? {NCO_W{1'b0}} : (phase_acc + step_l);
    wire [7:0] idx0_0 = ph0_0[NCO_W-1 -: 8];
    wire [7:0] idx1_0 = ph1_0[NCO_W-1 -: 8];

    // ---- control pipeline (2 regs to align with 2-cycle BRAM read) ----
    reg [7:0] i0_1,i1_1, i0_2,i1_2;  reg r0_1,r1_1,ov_1, r0_2,r1_2,ov_2;
    // ---- S3 ROM-out + sample ----
    reg [2*2*WD-1:0] byp3;  reg signed [15:0] c0_3,s0_3,c1_3,s1_3;  reg r0_3,r1_3,ov_3;
    // ---- S4 products ----
    reg [2*2*WD-1:0] byp4;  reg r0_4,r1_4,ov_4;
    reg signed [2*WD-1:0] pII0,pQQ0,pQC0,pIS0, pII1,pQQ1,pQC1,pIS1;

    function signed [15:0] sat; input signed [2*WD:0] v; begin
        if (v>32767) sat=16'sd32767; else if (v<-32768) sat=-16'sd32768; else sat=v[15:0];
    end endfunction
    wire signed [2*WD:0] sI0=($signed(pII0)+$signed(pQQ0))>>>15, sQ0=($signed(pQC0)-$signed(pIS0))>>>15;
    wire signed [2*WD:0] sI1=($signed(pII1)+$signed(pQQ1))>>>15, sQ1=($signed(pQC1)-$signed(pIS1))>>>15;

    always @(posedge clk) begin
        if (!rst_n) begin
            wptr<=0; rptr<=0; ram_q<=0; rd_data<=0; scnt<=0; full<=1'b0;
            step_l<=0; est_ready<=1'b0; phase_acc<=0; correcting<=1'b0;
            i0_1<=0;i1_1<=0;i0_2<=0;i1_2<=0; r0_1<=0;r1_1<=0;ov_1<=0; r0_2<=0;r1_2<=0;ov_2<=0;
            byp3<=0;c0_3<=0;s0_3<=0;c1_3<=0;s1_3<=0; r0_3<=0;r1_3<=0;ov_3<=0;
            byp4<=0; r0_4<=0;r1_4<=0;ov_4<=0; pII0<=0;pQQ0<=0;pQC0<=0;pIS0<=0; pII1<=0;pQQ1<=0;pQC1<=0;pIS1<=0;
            m_axis_tdata<=0; m_axis_tvalid<=1'b0;
        end else begin
            if (est_valid) begin step_l<=step_word; est_ready<=1'b1; end
            m_axis_tvalid<=1'b0;
            if (accept) begin
                // S0: BRAM read-first + write + advance phase
                ram_q <= mem[rptr]; mem[wptr] <= s_axis_tdata;
                wptr <= (wptr==DEPTH-1)?{AW{1'b0}}:wptr+1'b1;
                rptr <= (rptr==DEPTH-1)?{AW{1'b0}}:rptr+1'b1;
                scnt <= scnt + 32'd2;
                if (scnt == 2*DEPTH-2) full <= 1'b1;
                i0_1<=idx0_0; i1_1<=idx1_0; r0_1<=do_rot0_0; r1_1<=do_rot1_0; ov_1<=full;
                if (start_even)      begin correcting<=1'b1; phase_acc<=step_l<<1; end
                else if (start_odd)  begin correcting<=1'b1; phase_acc<=step_l;    end
                else if (correcting) phase_acc <= phase_acc + (step_l<<1);
                // S1->S2: BRAM output register + align control
                rd_data<=ram_q; i0_2<=i0_1; i1_2<=i1_1; r0_2<=r0_1; r1_2<=r1_1; ov_2<=ov_1;
                // S2->S3: ROM lookup (sample rd_data now aligned with idx*_2)
                byp3<=rd_data; c0_3<=COS[i0_2]; s0_3<=SIN[i0_2]; c1_3<=COS[i1_2]; s1_3<=SIN[i1_2];
                r0_3<=r0_2; r1_3<=r1_2; ov_3<=ov_2;
                // S3->S4: multiply (MREG), per lane
                byp4<=byp3; r0_4<=r0_3; r1_4<=r1_3; ov_4<=ov_3;
                pII0<=$signed(byp3[WD-1:0])*c0_3;    pQQ0<=$signed(byp3[2*WD-1:WD])*s0_3;
                pQC0<=$signed(byp3[2*WD-1:WD])*c0_3; pIS0<=$signed(byp3[WD-1:0])*s0_3;
                pII1<=$signed(byp3[2*2*WD-2*WD +: WD])*c1_3; pQQ1<=$signed(byp3[2*2*WD-WD +: WD])*s1_3;
                pQC1<=$signed(byp3[2*2*WD-WD +: WD])*c1_3;   pIS1<=$signed(byp3[2*2*WD-2*WD +: WD])*s1_3;
                // S4->S5: sum + sat + bypass mux per lane
                m_axis_tdata[2*WD-1:0]      <= r0_4 ? {sat(sQ0),sat(sI0)} : byp4[2*WD-1:0];
                m_axis_tdata[2*2*WD-1:2*WD] <= r1_4 ? {sat(sQ1),sat(sI1)} : byp4[2*2*WD-1:2*WD];
                m_axis_tvalid <= ov_4;
            end
        end
    end
endmodule
`default_nettype wire
