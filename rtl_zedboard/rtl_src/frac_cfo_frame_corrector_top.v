`timescale 1ns/1ps

// frac_cfo_frame_corrector_top: AXI-Stream capture → frame detection →
//   CP timing sync → fractional CFO estimation → fractional CFO correction.
//
// Integrates:
//   iq_capture_multibank — 3-bank continuous capture (gapless ingest)
//   frame_detector       — sliding-window energy frame start
//   timing_frac_cfo_top  — CP autocorr + timing metric + CORDIC atan2
//   frac_cfo_corrector_top — NCO + complex_rotator (frac CFO removal)
//
// C reference (synchronization()):
//   frame_index  = frame_detector(...)
//   peak_lag     = VanDeBeekAutoCorrelation(...)
//   frac_phase   = -atan2(Q[peak_lag], I[peak_lag]) / (2π) [Q1.15]
//   corrected[n] = raw[slot_start+n] × exp(-j·2π·frac_phase·n)
//
// slot_start = frame_index + peak_lag (CP start, timing-corrected)
// Output: TOTAL_SAMPLES corrected IQ samples, tlast on last.
//
// =============================================================================
// STREAMING FIX (2026-11-19, from reports/THROUGHPUT_AUDIT.md)
// =============================================================================
// The original single FSM serialized capture → analysis → 4032-sample replay
// per frame; (analysis + replay) > one 4160-sample frame period, so with
// back-to-back frames the input was refused for 645-650 cycles every frame
// (measured). This version splits the module into TWO engines pipelined over
// the 3-bank capture front-end (iq_capture_multibank):
//
//   ANALYSIS FSM (this module's `state`):
//     S_IDLE -> S_FILL(wait/claim bank) -> S_FRAME_DET -> S_TIMING_CFO
//            -> S_PASS(queue playback job, hand bank over) -> S_DONE -> S_IDLE
//     `done`/`busy` now signal ANALYSIS completion: the parent re-arms `start`
//     for frame k+1 while frame k is still being replayed.
//
//   PLAYBACK engine (`pstate`, independent):
//     P_IDLE(pop job) -> P_NCO(load/reset/warm-up) -> P_PLAY(4032-sample
//     replay through the rotator, H1b 2-deep FIFO, 1 sample/clock)
//     -> P_FREE(release bank) -> P_IDLE
//
//   1-deep job queue between them: {slot_start, frac_phase}. Bank ownership
//   follows the job (ana_pass/play_take/play_free), so no bank is ever
//   recycled before its replay has fully consumed it, and analysis(k+1)
//   reads its bank through capture port A while playback(k) streams from
//   port B concurrently.
//
// NCO step word: step = -frac_phase × 2^8  [A-FIX2]  (unchanged math)
// Playback FIFO (H1b) and all DSP paths are unchanged; only the scheduling
// moved. Synchronization is still fully estimated per frame — no oracle
// timing/CFO values are involved.
//
// FSM: see above. done fires at analysis completion (frame k's corrected
// output completes later, exactly TOTAL_SAMPLES beats with tlast on last).

module frac_cfo_frame_corrector_top #(
    parameter integer NSC          = 256,
    parameter integer CP_LEN       = 32,
    parameter integer OUTPUT_SAMPLES = 0,   // 0 = default to NSC+CP_LEN
    parameter integer BUF_AW       = 12,
    parameter integer ACC_WIDTH    = 40,
    parameter integer METRIC_WIDTH = 32,
    parameter integer INDEX_WIDTH  = 9,
    parameter integer RESULT_WIDTH = 32,
    parameter integer PHASE_WIDTH  = 16,
    parameter integer POWER_WIDTH  = 33,
    parameter integer ENERGY_WIDTH = 40,
    parameter integer WINDOW_LEN   = 25,
    parameter integer HIT_COUNT    = 10,
    parameter integer THRESHOLD    = 10240000,
    parameter integer NCO_PHASE_WIDTH = 32,
    parameter integer LATENCY         = 15,
    parameter integer ACQ_WATCHDOG_CYCLES = 0
) (
    input  wire                       aclk,
    input  wire                       aresetn,

    // AXI-Stream IQ input → capture banks
    input  wire [31:0]                s_axis_tdata,
    input  wire                       s_axis_tvalid,
    output wire                       s_axis_tready,
    input  wire                       s_axis_tlast,

    // Control (done/busy = ANALYSIS stage; see header)
    input  wire                       start,
    output reg                        done,
    output reg                        busy,
    output reg                        frame_error,
    output wire [3:0]                 error_code,

    // Frame detector run-time config (sampled at start)
    input  wire [ENERGY_WIDTH-1:0]    threshold_in,
    input  wire [6:0]                 window_len_in,
    input  wire [3:0]                 hit_count_in,

    // Status outputs (stable after done)
    output wire [BUF_AW-1:0]          frame_index,
    output wire                       frame_found,
    output wire [INDEX_WIDTH-1:0]     peak_lag,
    output wire [METRIC_WIDTH-1:0]    peak_metric,
    output wire [PHASE_WIDTH-1:0]     frac_phase,
    output wire                       frac_phase_valid,

    // Corrected IQ output: TOTAL_SAMPLES samples, tlast on last
    output wire [31:0]                m_axis_tdata,
    output wire                       m_axis_tvalid,
    input  wire                       m_axis_tready,
    output wire                       m_axis_tlast
);

    localparam integer TOTAL_SAMPLES = (OUTPUT_SAMPLES > 0) ? OUTPUT_SAMPLES : (NSC + CP_LEN);
    localparam integer PLAY_CNT_W    = $clog2(TOTAL_SAMPLES + 1);
    localparam integer NCO_WAIT      = LATENCY + 2;

    // ---- analysis FSM ----
    localparam [2:0]
        S_IDLE       = 3'd0,
        S_FILL       = 3'd1,
        S_FRAME_DET  = 3'd2,
        S_TIMING_CFO = 3'd3,
        S_PASS       = 3'd4,
        S_DONE       = 3'd6;
    reg [2:0] state;

    // ---- playback FSM ----
    localparam [1:0]
        P_IDLE = 2'd0,
        P_NCO  = 2'd1,
        P_PLAY = 2'd2,
        P_FREE = 2'd3;
    reg [1:0] pstate;

    // -----------------------------------------------------------------------
    // Acquisition watchdog (Step 43) — unchanged semantics, on S_FILL waits
    // -----------------------------------------------------------------------
    wire       iq_accept_w   = s_axis_tvalid && s_axis_tready;
    reg [15:0] acq_wdog_r;
    reg [3:0]  error_code_r;
    wire       acq_timeout_w = (ACQ_WATCHDOG_CYCLES > 0) &&
                                (state == S_FILL) &&
                                !iq_accept_w &&
                                (acq_wdog_r == ACQ_WATCHDOG_CYCLES[15:0] - 16'd1);
    assign error_code = error_code_r;

    always @(posedge aclk) begin
        if (!aresetn) begin
            acq_wdog_r <= 16'd0;
        end else if (state == S_FILL) begin
            if (iq_accept_w || acq_timeout_w)
                acq_wdog_r <= 16'd0;
            else if (ACQ_WATCHDOG_CYCLES > 0)
                acq_wdog_r <= acq_wdog_r + 16'd1;
        end else begin
            acq_wdog_r <= 16'd0;
        end
    end

    // -----------------------------------------------------------------------
    // 3-bank capture front-end
    // -----------------------------------------------------------------------
    localparam integer CAP_AW = (BUF_AW < 13) ? 13 : BUF_AW;
    wire               cap_buf_ready;
    wire [CAP_AW:0]    cap_buf_len;
    wire               cap_play_ready;
    reg                ana_take_r;
    reg                ana_pass_r;
    reg                ana_abort_r;
    reg                play_take_r;
    reg                play_free_r;

    // port A : analysis (fd / tfc), muxed by analysis state
    reg  [CAP_AW-1:0]  a_rd_addr;
    reg                a_rd_en;
    wire [31:0]        a_rd_data;
    wire signed [15:0] a_rd_data_I = $signed(a_rd_data[15:0]);
    wire signed [15:0] a_rd_data_Q = $signed(a_rd_data[31:16]);

    // port B : playback
    wire               b_rd_en;
    wire [CAP_AW-1:0]  b_rd_addr;
    wire [31:0]        b_rd_data;

    // -----------------------------------------------------------------------
    // frame_detector wires
    // -----------------------------------------------------------------------
    reg               fd_start_r;
    wire [BUF_AW-1:0] fd_buf_rd_addr;
    wire              fd_buf_rd_en;
    wire              fd_done;
    wire [BUF_AW-1:0] fd_frame_index;
    wire              fd_frame_found;

    // -----------------------------------------------------------------------
    // timing_frac_cfo_top wires
    // -----------------------------------------------------------------------
    reg               tfc_start_r;
    wire [BUF_AW-1:0] tfc_buf_rd_addr;
    wire              tfc_buf_rd_en;
    wire              tfc_done;

    // -----------------------------------------------------------------------
    // Latched analysis results + 1-deep playback job queue
    // -----------------------------------------------------------------------
    reg [BUF_AW-1:0]      frame_index_r;
    reg [INDEX_WIDTH-1:0] peak_lag_r;
    reg [PHASE_WIDTH-1:0] frac_phase_r;
    reg [CAP_AW-1:0]      slot_start_r;

    reg                   job_v;            // owned by analysis FSM
    reg [CAP_AW-1:0]      job_slot_start;
    reg [PHASE_WIDTH-1:0] job_phase;
    reg                   job_pop;          // owned by playback FSM (1-cyc)

    // -----------------------------------------------------------------------
    // NCO / corrector control — driven by the PLAYBACK engine
    // -----------------------------------------------------------------------
    reg [4:0]             pnco_cnt;
    reg [CAP_AW-1:0]      play_slot_start;
    reg [PHASE_WIDTH-1:0] play_phase;

    wire nco_load_step_w   = (pstate == P_NCO) && (pnco_cnt == 5'd0);
    wire nco_phase_reset_w = (pstate == P_NCO) && (pnco_cnt == 5'd1);
    wire nco_enable_w      = ((pstate == P_NCO) && (pnco_cnt >= 5'd2)) ||
                              (pstate == P_PLAY);

    wire signed [31:0] step_word_w = {{8{play_phase[PHASE_WIDTH-1]}}, play_phase, 8'h00};

    wire               sincos_valid;
    wire               corr_tready;

    // -----------------------------------------------------------------------
    // Playback readout (H1b 2-deep FIFO) — unchanged datapath, new FSM home
    // -----------------------------------------------------------------------
    reg [PLAY_CNT_W-1:0] play_rd_ptr;
    reg                  play_rd_pend;
    reg                  play_rd_last;
    reg                  play_hold_valid;
    reg [31:0]           play_hold_data;
    reg                  play_hold_last;
    reg                  play_hold2_valid;
    reg [31:0]           play_hold2_data;
    reg                  play_hold2_last;

    wire corr_accept = play_hold_valid && corr_tready;
    wire fifo_enq    = play_rd_pend;
    wire [1:0] fifo_occ_now = {1'b0, play_hold_valid} + {1'b0, play_hold2_valid};
    wire [2:0] fifo_occ_next = {1'b0, fifo_occ_now}
                               + {2'b0, (fifo_enq    ? 1'b1 : 1'b0)}
                               - {2'b0, (corr_accept ? 1'b1 : 1'b0)};
    wire can_issue   = (pstate == P_PLAY) &&
                       (play_rd_ptr < TOTAL_SAMPLES) &&
                       (fifo_occ_next < 3'd2);

    assign b_rd_en   = can_issue;
    assign b_rd_addr = play_slot_start + {{(CAP_AW-PLAY_CNT_W){1'b0}}, play_rd_ptr};

    // =========================================================================
    // iq_capture_multibank (3 banks, 2 read ports)
    // =========================================================================
    iq_capture_multibank #(
        .DATA_WIDTH(32),
        .CAP_AW    (CAP_AW)
    ) u_cap (
        .aclk          (aclk),
        .aresetn       (aresetn),
        .s_axis_tdata  (s_axis_tdata),
        .s_axis_tvalid (s_axis_tvalid),
        .s_axis_tready (s_axis_tready),
        .s_axis_tlast  (s_axis_tlast),
        .buf_ready     (cap_buf_ready),
        .buf_len       (cap_buf_len),
        .ana_take      (ana_take_r),
        .ana_pass      (ana_pass_r),
        .ana_abort     (ana_abort_r),
        .play_ready    (cap_play_ready),
        .play_take     (play_take_r),
        .play_free     (play_free_r),
        .a_rd_en       (a_rd_en),
        .a_rd_addr     (a_rd_addr),
        .a_rd_data     (a_rd_data),
        .b_rd_en       (b_rd_en),
        .b_rd_addr     (b_rd_addr),
        .b_rd_data     (b_rd_data),
        .all_full      (),
        .cap_overflow  (),
        .dbg_active_bank (),
        .dbg_bank_busy   ()
    );

    // =========================================================================
    // frame_detector (reads capture port A)
    // =========================================================================
    frame_detector #(
        .DATA_WIDTH   (32),
        .ADDR_WIDTH   (BUF_AW),
        .INDEX_WIDTH  (BUF_AW),
        .POWER_WIDTH  (POWER_WIDTH),
        .ENERGY_WIDTH (ENERGY_WIDTH),
        .WINDOW_LEN   (WINDOW_LEN),
        .HIT_COUNT    (HIT_COUNT),
        .THRESHOLD    (THRESHOLD)
    ) u_fd (
        .aclk          (aclk),
        .aresetn       (aresetn),
        .start         (fd_start_r),
        .threshold_in  (threshold_in),
        .window_len_in (window_len_in),
        .hit_count_in  (hit_count_in),
        .search_base   ({BUF_AW{1'b0}}),
        .search_len    ({1'b1, {BUF_AW{1'b0}}}),
        .buf_rd_addr   (fd_buf_rd_addr),
        .buf_rd_en     (fd_buf_rd_en),
        .buf_rd_data_I (a_rd_data[15:0]),
        .buf_rd_data_Q (a_rd_data[31:16]),
        .frame_index   (fd_frame_index),
        .frame_found   (fd_frame_found),
        .done          (fd_done),
        .busy          ()
    );

    assign frame_index = fd_frame_index;
    assign frame_found = fd_frame_found;

    // =========================================================================
    // frame_frac_cfo_top (reads capture port A)
    // =========================================================================
    frame_frac_cfo_top #(
        .NSC         (NSC),
        .CP_LEN      (CP_LEN),
        .ADDR_WIDTH  (BUF_AW),
        .ACC_WIDTH   (ACC_WIDTH),
        .METRIC_WIDTH(METRIC_WIDTH),
        .INDEX_WIDTH (INDEX_WIDTH),
        .RESULT_WIDTH(RESULT_WIDTH),
        .PHASE_WIDTH (PHASE_WIDTH)
    ) u_tfc (
        .aclk            (aclk),
        .aresetn         (aresetn),
        .start           (tfc_start_r),
        .base_addr       (frame_index_r),
        .done            (tfc_done),
        .busy            (),
        .buf_rd_addr     (tfc_buf_rd_addr),
        .buf_rd_en       (tfc_buf_rd_en),
        .buf_rd_data_I   (a_rd_data_I),
        .buf_rd_data_Q   (a_rd_data_Q),
        .peak_lag        (peak_lag),
        .peak_metric     (peak_metric),
        .peak_corr_i     (),
        .peak_corr_q     (),
        .peak_energy     (),
        .frac_phase      (frac_phase),
        .frac_phase_valid(frac_phase_valid)
    );

    // =========================================================================
    // frac_cfo_corrector_top — fed by the playback engine
    // =========================================================================
    frac_cfo_corrector_top #(
        .DATA_WIDTH         (32),
        .COMPONENT_WIDTH    (16),
        .SHIFT              (15),
        .NCO_PHASE_WIDTH    (NCO_PHASE_WIDTH),
        .CORDIC_PHASE_WIDTH (PHASE_WIDTH),
        .ROTATOR_COEFF_WIDTH(16),
        .LATENCY            (LATENCY)
    ) u_corr (
        .aclk             (aclk),
        .aresetn          (aresetn),
        .load_step        (nco_load_step_w),
        .step_word        (step_word_w),
        .phase_reset      (nco_phase_reset_w),
        .enable           (nco_enable_w),
        .s_axis_iq_tdata  (play_hold_data),
        .s_axis_iq_tvalid (play_hold_valid),
        .s_axis_iq_tready (corr_tready),
        .s_axis_iq_tlast  (play_hold_last),
        .m_axis_tdata     (m_axis_tdata),
        .m_axis_tvalid    (m_axis_tvalid),
        .m_axis_tready    (m_axis_tready),
        .m_axis_tlast     (m_axis_tlast),
        .phase_acc        (),
        .sin_out          (),
        .cos_out          (),
        .sincos_valid     (sincos_valid)
    );

    // =========================================================================
    // Analysis read-port mux (port A)
    // =========================================================================
    always @(*) begin
        case (state)
            S_FRAME_DET: begin
                a_rd_en   = fd_buf_rd_en;
                a_rd_addr = {{(CAP_AW-BUF_AW){1'b0}}, fd_buf_rd_addr};
            end
            S_TIMING_CFO: begin
                a_rd_en   = tfc_buf_rd_en;
                a_rd_addr = {{(CAP_AW-BUF_AW){1'b0}}, tfc_buf_rd_addr};
            end
            default: begin
                a_rd_en   = 1'b0;
                a_rd_addr = {CAP_AW{1'b0}};
            end
        endcase
    end

    // =========================================================================
    // ANALYSIS FSM
    // =========================================================================
    always @(posedge aclk) begin
        if (!aresetn) begin
            state             <= S_IDLE;
            done              <= 1'b0;
            busy              <= 1'b0;
            frame_error       <= 1'b0;
            error_code_r      <= 4'd0;
            ana_take_r        <= 1'b0;
            ana_pass_r        <= 1'b0;
            ana_abort_r       <= 1'b0;
            fd_start_r        <= 1'b0;
            tfc_start_r       <= 1'b0;
            frame_index_r     <= {BUF_AW{1'b0}};
            peak_lag_r        <= {INDEX_WIDTH{1'b0}};
            frac_phase_r      <= {PHASE_WIDTH{1'b0}};
            slot_start_r      <= {CAP_AW{1'b0}};
            job_v             <= 1'b0;
            job_slot_start    <= {CAP_AW{1'b0}};
            job_phase         <= {PHASE_WIDTH{1'b0}};
        end else begin
            done              <= 1'b0;
            ana_take_r        <= 1'b0;
            ana_pass_r        <= 1'b0;
            ana_abort_r       <= 1'b0;
            fd_start_r        <= 1'b0;
            tfc_start_r       <= 1'b0;

            if (job_pop) job_v <= 1'b0;     // playback consumed the job

            case (state)

                S_IDLE: begin
                    frame_error <= 1'b0;
                    if (start && !busy) begin
                        busy         <= 1'b1;
                        error_code_r <= 4'd0;
                        state        <= S_FILL;
                    end
                end

                S_FILL: begin   // wait for + claim the next captured bank
                    if (acq_timeout_w) begin
                        frame_error  <= 1'b1;
                        error_code_r <= 4'd6;   // INPUT_ACQ_TIMEOUT
                        state        <= S_DONE;
                    end else if (cap_buf_ready) begin
                        ana_take_r <= 1'b1;
                        fd_start_r <= 1'b1;
                        state      <= S_FRAME_DET;
                    end
                end

                S_FRAME_DET: begin
                    if (fd_done) begin
                        if (fd_frame_found) begin
                            frame_index_r <= fd_frame_index;
                            tfc_start_r   <= 1'b1;
                            state         <= S_TIMING_CFO;
                        end else begin
                            frame_error <= 1'b1;
                            ana_abort_r <= 1'b1;   // return the bank
                            state       <= S_DONE;
                        end
                    end
                end

                S_TIMING_CFO: begin
                    if (tfc_done) begin
                        peak_lag_r   <= peak_lag;
                        frac_phase_r <= frac_phase;
                        slot_start_r <= {{(CAP_AW-BUF_AW){1'b0}}, frame_index_r}
                                        + {{(CAP_AW-INDEX_WIDTH){1'b0}}, peak_lag};
                        state        <= S_PASS;
                    end
                end

                S_PASS: begin
                    // queue the playback job + hand the bank over (1-deep).
                    // job_v==1 means the previous job is still waiting; stall
                    // here (capture keeps running into the third bank).
                    if (!job_v && !job_pop) begin
                        job_v          <= 1'b1;
                        job_slot_start <= slot_start_r;
                        job_phase      <= frac_phase_r;
                        ana_pass_r     <= 1'b1;
                        state          <= S_DONE;
                    end
                end

                S_DONE: begin
                    done  <= 1'b1;
                    busy  <= 1'b0;
                    state <= S_IDLE;
                end

                default: state <= S_IDLE;

            endcase
        end
    end

    // =========================================================================
    // PLAYBACK FSM (independent engine)
    // =========================================================================
    always @(posedge aclk) begin
        if (!aresetn) begin
            pstate            <= P_IDLE;
            job_pop           <= 1'b0;
            play_take_r       <= 1'b0;
            play_free_r       <= 1'b0;
            pnco_cnt          <= 5'd0;
            play_slot_start   <= {CAP_AW{1'b0}};
            play_phase        <= {PHASE_WIDTH{1'b0}};
            play_rd_ptr       <= {PLAY_CNT_W{1'b0}};
            play_rd_pend      <= 1'b0;
            play_rd_last      <= 1'b0;
            play_hold_valid   <= 1'b0;
            play_hold_data    <= 32'b0;
            play_hold_last    <= 1'b0;
            play_hold2_valid  <= 1'b0;
            play_hold2_data   <= 32'b0;
            play_hold2_last   <= 1'b0;
        end else begin
            job_pop     <= 1'b0;
            play_take_r <= 1'b0;
            play_free_r <= 1'b0;

            case (pstate)

                P_IDLE: begin
                    if (job_v && cap_play_ready) begin
                        play_slot_start <= job_slot_start;
                        play_phase      <= job_phase;
                        job_pop         <= 1'b1;
                        play_take_r     <= 1'b1;
                        pnco_cnt        <= 5'd0;
                        pstate          <= P_NCO;
                    end
                end

                P_NCO: begin
                    if (pnco_cnt == NCO_WAIT) begin
                        play_rd_ptr      <= {PLAY_CNT_W{1'b0}};
                        play_rd_pend     <= 1'b0;
                        play_rd_last     <= 1'b0;
                        play_hold_valid  <= 1'b0;
                        play_hold_data   <= 32'b0;
                        play_hold_last   <= 1'b0;
                        play_hold2_valid <= 1'b0;
                        play_hold2_data  <= 32'b0;
                        play_hold2_last  <= 1'b0;
                        pstate           <= P_PLAY;
                    end else begin
                        pnco_cnt <= pnco_cnt + 1;
                    end
                end

                P_PLAY: begin
                    // H1b 2-deep output FIFO (unchanged datapath)
                    if (corr_accept && fifo_enq) begin
                        if (play_hold2_valid) begin
                            play_hold_data  <= play_hold2_data;
                            play_hold_last  <= play_hold2_last;
                            play_hold2_data <= b_rd_data;
                            play_hold2_last <= play_rd_last;
                        end else begin
                            play_hold_data  <= b_rd_data;
                            play_hold_last  <= play_rd_last;
                        end
                    end else if (corr_accept) begin
                        play_hold_data   <= play_hold2_data;
                        play_hold_last   <= play_hold2_last;
                        play_hold_valid  <= play_hold2_valid;
                        play_hold2_valid <= 1'b0;
                    end else if (fifo_enq) begin
                        if (play_hold_valid) begin
                            play_hold2_data  <= b_rd_data;
                            play_hold2_last  <= play_rd_last;
                            play_hold2_valid <= 1'b1;
                        end else begin
                            play_hold_data   <= b_rd_data;
                            play_hold_last   <= play_rd_last;
                            play_hold_valid  <= 1'b1;
                        end
                    end

                    if (can_issue) begin
                        play_rd_pend <= 1'b1;
                        play_rd_last <= (play_rd_ptr == TOTAL_SAMPLES - 1);
                        play_rd_ptr  <= play_rd_ptr + 1;
                    end else begin
                        play_rd_pend <= 1'b0;
                    end

                    if (corr_accept && play_hold_last) begin
                        pstate <= P_FREE;
                    end
                end

                P_FREE: begin
                    play_free_r <= 1'b1;       // release the bank to the pool
                    pstate      <= P_IDLE;
                end

                default: pstate <= P_IDLE;

            endcase
        end
    end

    wire _unused = &{1'b0, cap_buf_len, peak_lag_r, b_rd_data[0]};

endmodule
