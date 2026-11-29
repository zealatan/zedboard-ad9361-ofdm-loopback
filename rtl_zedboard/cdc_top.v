`timescale 1ns/1ps

// cdc_top: Phase 2 two-clock OOC integration top.
//
//   s_axis (l_clk, radio)  ->  axis_async_fifo (streaming)  ->  sync_top_l1 (aclk)
//                                     |
//                                 status_cdc  ->  phase3_axi_lite_regs (aclk, AXI-Lite)
//
// One CDC boundary of substance: the FIFO gray pointers cross l_clk<->aclk, and
// the FIFO status (overflow_sticky / drop_count / clear) crosses via status_cdc.
// Everything downstream of the FIFO (sync_top_l1 + register bank) is aclk.
//
// No board pinout: this is an out-of-context top carrying REAL two-clock
// constraints (cdc_top.xdc), not a pin-placed design.

module cdc_top #(
    parameter integer WD     = 16,         // per-component sample width (I or Q)
    parameter integer FIFO_AW = 9,
    parameter integer CNT_W  = 16,
    parameter integer AXI_AW = 7,
`ifdef RAMSTYLE_BLOCK
    parameter         RAM_STYLE = "block"
`else
    parameter         RAM_STYLE = "distributed"
`endif
) (
    // ---- write / radio domain ----
    input  wire                 l_clk,
    input  wire                 arst_n,
    input  wire [2*WD-1:0]      s_axis_tdata,    // {Q,I}
    input  wire                 s_axis_tvalid,
    output wire                 s_axis_tready,

    // ---- read / processing domain ----
    input  wire                 aclk,

    // sync-chain observable outputs (kept so logic is not optimized away)
    output wire [2*WD-1:0]      m_axis_tdata,
    output wire                 m_axis_tvalid,
    output wire                 sync_lock,

    // ---- AXI4-Lite slave (aclk) ----
    input  wire [AXI_AW-1:0]    s_axi_awaddr,
    input  wire                 s_axi_awvalid,
    output wire                 s_axi_awready,
    input  wire [31:0]          s_axi_wdata,
    input  wire [3:0]           s_axi_wstrb,
    input  wire                 s_axi_wvalid,
    output wire                 s_axi_wready,
    output wire [1:0]           s_axi_bresp,
    output wire                 s_axi_bvalid,
    input  wire                 s_axi_bready,
    input  wire [AXI_AW-1:0]    s_axi_araddr,
    input  wire                 s_axi_arvalid,
    output wire                 s_axi_arready,
    output wire [31:0]          s_axi_rdata,
    output wire [1:0]           s_axi_rresp,
    output wire                 s_axi_rvalid,
    input  wire                 s_axi_rready
);
    localparam integer DATA_W = 2*WD + 1;    // {tlast, Q, I}

    // ---- FIFO: l_clk (write) -> aclk (read), streaming (ADC cannot stall) ----
    wire [2*WD-1:0] fifo_m_tdata;
    wire            fifo_m_tvalid, fifo_m_tready, fifo_m_tlast;
    wire            overflow, overflow_sticky, almost_full, almost_empty;
    wire [FIFO_AW:0] wr_count, rd_count;
    wire            overflow_sticky_rd, drop_count_rd_valid, stat_clear;
    wire [CNT_W-1:0] drop_count_rd;

    axis_async_fifo #(
        .DATA_W(DATA_W), .ADDR_W(FIFO_AW), .SYNC_STAGES(2),
        .SRC_BACKPRESSURE(0), .CNT_W(CNT_W), .RAM_STYLE(RAM_STYLE)
    ) u_fifo (
        .arst_n(arst_n),
        .s_axis_aclk(l_clk), .s_axis_tdata(s_axis_tdata), .s_axis_tvalid(s_axis_tvalid),
        .s_axis_tready(s_axis_tready), .s_axis_tlast(1'b0),
        .m_axis_aclk(aclk), .m_axis_tdata(fifo_m_tdata), .m_axis_tvalid(fifo_m_tvalid),
        .m_axis_tready(fifo_m_tready), .m_axis_tlast(fifo_m_tlast),
        .overflow(overflow), .overflow_sticky(overflow_sticky),
        .almost_full(almost_full), .wr_count(wr_count),
        .almost_empty(almost_empty), .rd_count(rd_count),
        .stat_clear(stat_clear), .overflow_sticky_rd(overflow_sticky_rd),
        .drop_count_rd(drop_count_rd), .drop_count_rd_valid(drop_count_rd_valid)
    );

    // ---- sync chain (aclk) ----
    wire                 rst_n_aclk = arst_n;   // processing-domain reset (board ties FCLK reset)
    wire [16:0]          sync_m_start;
    wire signed [15:0]   sync_frac_phase;
    wire                 sync_frac_valid;

    sync_top_l1 u_sync (
        .clk(aclk), .rst_n(rst_n_aclk),
        .s_axis_tdata(fifo_m_tdata), .s_axis_tvalid(fifo_m_tvalid),
        .s_axis_tready(fifo_m_tready),
        .m_axis_tdata(m_axis_tdata), .m_axis_tvalid(m_axis_tvalid),
        .m_start(sync_m_start), .lock(sync_lock),
        .frac_phase(sync_frac_phase), .frac_phase_valid(sync_frac_valid)
    );

    // ---- AXI-Lite register bank (aclk), overflow status plane wired to FIFO ----
    phase3_axi_lite_regs #(.ADDR_WIDTH(AXI_AW)) u_regs (
        .aclk(aclk), .aresetn(arst_n),
        .s_axi_awaddr(s_axi_awaddr), .s_axi_awvalid(s_axi_awvalid), .s_axi_awready(s_axi_awready),
        .s_axi_wdata(s_axi_wdata), .s_axi_wstrb(s_axi_wstrb), .s_axi_wvalid(s_axi_wvalid),
        .s_axi_wready(s_axi_wready), .s_axi_bresp(s_axi_bresp), .s_axi_bvalid(s_axi_bvalid),
        .s_axi_bready(s_axi_bready), .s_axi_araddr(s_axi_araddr), .s_axi_arvalid(s_axi_arvalid),
        .s_axi_arready(s_axi_arready), .s_axi_rdata(s_axi_rdata), .s_axi_rresp(s_axi_rresp),
        .s_axi_rvalid(s_axi_rvalid), .s_axi_rready(s_axi_rready),
        // status plane
        .busy_i(1'b0), .done_pulse_i(1'b0), .error_i(1'b0), .error_code_i(4'h0),
        .input_count_i(32'h0), .output_count_i(32'h0),
        .cyc_total_cnt_i(32'h0), .in_tvalid_cnt_i(32'h0), .in_tready_cnt_i(32'h0),
        .frame_start_valid_i(sync_frac_valid), .frame_start_index_i(sync_m_start[11:0]),
        .peak_index_i(9'h0), .slot_start_valid_i(1'b0), .slot_start_index_i(12'h0),
        .frac_cfo_valid_i(sync_frac_valid), .frac_cfo_phase_i(sync_frac_phase),
        .int_cfo_valid_i(1'b0), .int_cfo_est_i(32'h0),
        .int_cfo_applied_i(1'b0), .int_cfo_index_i(9'h0),
        .reset_done_i(1'b0), .tlast_count_i(32'h0), .error_set_i(4'h0),
        .overflow_sticky_i(overflow_sticky_rd), .drop_count_i(drop_count_rd),
        .overflow_clear_o(stat_clear),
        .enable_o(), .soft_reset_pulse_o(),
        .bypass_enable_o(), .force_tlast_o(), .counter_clear_o(), .debug_mode_o(),
        .frame_len_samples_o(), .input_period_o()
    );

endmodule
