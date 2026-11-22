// complex_mult_iq_sat.v — ZedBoard copy of rtl_src/complex_mult_iq.v with SATURATION on the
// 16-bit output instead of wrap. rtl_src/ is NOT modified. Only change vs the vendored module:
// the >>>SHIFT result is clamped to [-32768, 32767] (a full-scale S16 rotated at 45 deg to the
// NCO phase reaches round(32768*sqrt2)=46340 > S16; wrap would flip the sign). Arithmetic
// (products, >>>SHIFT floor) is identical. 2-cycle pipeline.
`default_nettype none
module complex_mult_iq_sat #(
    parameter integer DATA_WIDTH      = 32,
    parameter integer COMPONENT_WIDTH = 16,
    parameter integer SHIFT           = 15,
    parameter         CONJ_A          = 0,
    parameter         CONJ_B          = 0
) (
    input  wire aclk,
    input  wire aresetn,
    input  wire [DATA_WIDTH-1:0] s_axis_a_tdata,
    input  wire                  s_axis_a_tvalid,
    output wire                  s_axis_a_tready,
    input  wire                  s_axis_a_tlast,
    input  wire [DATA_WIDTH-1:0] s_axis_b_tdata,
    input  wire                  s_axis_b_tvalid,
    output wire                  s_axis_b_tready,
    input  wire                  s_axis_b_tlast,
    output reg  [DATA_WIDTH-1:0] m_axis_tdata,
    output reg                   m_axis_tvalid,
    input  wire                  m_axis_tready,
    output reg                   m_axis_tlast
);
    wire can_accept = !m_axis_tvalid || m_axis_tready;
    assign s_axis_a_tready = can_accept;
    assign s_axis_b_tready = 1'b1;

    wire signed [COMPONENT_WIDTH-1:0] Ia = $signed(s_axis_a_tdata[COMPONENT_WIDTH-1:0]);
    wire signed [COMPONENT_WIDTH-1:0] Qa = $signed(s_axis_a_tdata[DATA_WIDTH-1:COMPONENT_WIDTH]);
    wire signed [COMPONENT_WIDTH-1:0] Ib = $signed(s_axis_b_tdata[COMPONENT_WIDTH-1:0]);
    wire signed [COMPONENT_WIDTH-1:0] Qb = $signed(s_axis_b_tdata[DATA_WIDTH-1:COMPONENT_WIDTH]);
    wire signed [COMPONENT_WIDTH-1:0] Qa_eff = CONJ_A ? -Qa : Qa;
    wire signed [COMPONENT_WIDTH-1:0] Qb_eff = CONJ_B ? -Qb : Qb;

    localparam integer PROD_W = 2 * COMPONENT_WIDTH;
    localparam integer SUM_W  = PROD_W + 1;
    wire signed [PROD_W-1:0] p_II_c = Ia * Ib;
    wire signed [PROD_W-1:0] p_QQ_c = Qa_eff * Qb_eff;
    wire signed [PROD_W-1:0] p_IQ_c = Ia * Qb_eff;
    wire signed [PROD_W-1:0] p_QI_c = Qa_eff * Ib;

    reg signed [PROD_W-1:0] p_II_r, p_QQ_r, p_IQ_r, p_QI_r;
    reg                     s1_valid, s1_last;
    always @(posedge aclk) begin
        if (!aresetn) begin
            p_II_r<=0; p_QQ_r<=0; p_IQ_r<=0; p_QI_r<=0; s1_valid<=1'b0; s1_last<=1'b0;
        end else if (can_accept) begin
            p_II_r<=p_II_c; p_QQ_r<=p_QQ_c; p_IQ_r<=p_IQ_c; p_QI_r<=p_QI_c;
            s1_valid <= s_axis_a_tvalid && s_axis_b_tvalid;
            s1_last  <= s_axis_a_tlast  && s_axis_b_tvalid;
        end
    end

    wire signed [SUM_W-1:0] sum_I = {p_II_r[PROD_W-1], p_II_r} - {p_QQ_r[PROD_W-1], p_QQ_r};
    wire signed [SUM_W-1:0] sum_Q = {p_IQ_r[PROD_W-1], p_IQ_r} + {p_QI_r[PROD_W-1], p_QI_r};
    wire signed [SUM_W-1:0] shI = sum_I >>> SHIFT;
    wire signed [SUM_W-1:0] shQ = sum_Q >>> SHIFT;

    // --- SATURATE to signed COMPONENT_WIDTH (the ONLY divergence from rtl_src) ---
    localparam signed [SUM_W-1:0] SMAX = (1 <<< (COMPONENT_WIDTH-1)) - 1;   // +32767
    localparam signed [SUM_W-1:0] SMIN = -(1 <<< (COMPONENT_WIDTH-1));      // -32768
    function signed [COMPONENT_WIDTH-1:0] sat;
        input signed [SUM_W-1:0] v;
        begin
            if (v > SMAX)      sat = SMAX[COMPONENT_WIDTH-1:0];
            else if (v < SMIN) sat = SMIN[COMPONENT_WIDTH-1:0];
            else               sat = v[COMPONENT_WIDTH-1:0];
        end
    endfunction

    always @(posedge aclk) begin
        if (!aresetn) begin
            m_axis_tdata<=0; m_axis_tvalid<=1'b0; m_axis_tlast<=1'b0;
        end else if (can_accept) begin
            m_axis_tvalid <= s1_valid;
            m_axis_tlast  <= s1_last;
            m_axis_tdata  <= {sat(shQ), sat(shI)};
        end
    end
endmodule
`default_nettype wire
