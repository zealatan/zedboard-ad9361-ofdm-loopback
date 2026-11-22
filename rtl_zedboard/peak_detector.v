// peak_detector.v — streaming lock detector (micro-arch spec section 4).
// Mirrors corr_golden.py EXACTLY: leaky noise-floor (>>K_FLOOR) + periodic max-hold
// over a mod-P counter (max register + index register) + validity gate
// (pk_max >= THRESHOLD*floor). On the period boundary it commits
// m_start = (pk_idx - TAP_OFFSET) mod P and raises lock. O(1) state, no buffer.
// NOT an N-consecutive-hit plateau (that model is for CP-energy detect, not a MF spike).
`default_nettype none
module peak_detector #(
    parameter integer MET_W      = 25,
    parameter integer P          = 74304,       // framed TX period (M*SYM_LEN)
    parameter integer TAP_OFFSET = 41,
    parameter integer K_FLOOR    = 9,
    parameter integer THRESHOLD  = 4,
    parameter integer FLOOR_INIT = 0,
    parameter integer IDX_START  = 0,            // metric-index of the first m_valid:
                                                 //   0 = original (metric[0]=window 0);
                                                 //   1 = stream (warm-up drops window 0,
                                                 //       so its first output is window 1)
    parameter integer IDX_W      = $clog2(P)     // derived; 17 for P=74304 (do not override)
)(
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire [MET_W-1:0]     m_metric,
    input  wire                 m_valid,
    output reg  [IDX_W-1:0]     m_start,
    output reg                  lock
);

    reg [IDX_W-1:0]   kcnt;                      // mod-P metric index
    reg [MET_W-1:0]   pk_m;
    reg [IDX_W-1:0]   pk_idx;
    reg [MET_W-1:0]   floor;

    // new-max for THIS sample
    wire is_new_max       = (m_metric > pk_m);
    wire [MET_W-1:0] pk_m_n   = is_new_max ? m_metric : pk_m;
    wire [IDX_W-1:0] pk_idx_n = is_new_max ? kcnt     : pk_idx;
    wire boundary         = (kcnt == P-1);

    // validity: pk_m_n >= THRESHOLD*floor  (widened to avoid overflow)
    wire [MET_W+7:0] thr   = floor * THRESHOLD;
    wire valid_peak        = ({8'd0, pk_m_n} >= thr);

    // m_start = (pk_idx_n - TAP_OFFSET) mod P   (single conditional; both < P)
    wire [IDX_W:0] sub = {1'b0, pk_idx_n} - TAP_OFFSET[IDX_W:0];
    wire [IDX_W-1:0] mstart_n = sub[IDX_W] ? (sub[IDX_W-1:0] + P[IDX_W-1:0]) : sub[IDX_W-1:0];

    // leaky floor: floor += (metric - floor) >>> K_FLOOR   (signed delta)
    wire signed [MET_W+1:0] diff = $signed({2'b00, m_metric}) - $signed({2'b00, floor});
    wire signed [MET_W+1:0] floor_n = $signed({2'b00, floor}) + (diff >>> K_FLOOR);

    always @(posedge clk) begin
        if (!rst_n) begin
            // first metric after (re)reset is window IDX_START (1 for the warm-up-dropping
            // stream, 0 for the original). After the first period boundary it wraps to 0.
            kcnt <= IDX_START[IDX_W-1:0]; pk_m <= 0; pk_idx <= 0; floor <= FLOOR_INIT[MET_W-1:0];
            m_start <= 0; lock <= 1'b0;
        end else if (m_valid) begin
            if (boundary) begin
                if (valid_peak) begin
                    m_start <= mstart_n;
                    lock    <= 1'b1;
                end
                pk_m   <= 0;
                pk_idx <= 0;
                kcnt   <= 0;
            end else begin
                pk_m   <= pk_m_n;
                pk_idx <= pk_idx_n;
                kcnt   <= kcnt + 1'b1;
            end
            floor <= floor_n[MET_W-1:0];
        end
    end
endmodule
`default_nettype wire
