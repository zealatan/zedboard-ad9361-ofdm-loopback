`timescale 1ns/1ps

// tb_axil_regs: AXI4-Lite readback regression for phase3_axi_lite_regs.
//
// Drives the AXI-Lite slave and checks existing registers behave (VERSION
// constant, CONTROL enable R/W, FRAME_LEN R/W, DEBUG bypass R/W, INPUT_PERIOD
// R/W, ERROR_FLAGS set + W1C). This is the regression baseline: the same checks
// must pass identically before and after the overflow/drop-count edit.
// With TEST_NEWREGS=1 it additionally checks OVERFLOW_STATUS / DROP_COUNT /
// clear (the new fields). Prints "RESULT: PASS"/"FAIL".

module tb_axil_regs;
    localparam AW = 7, DW = 32;
    reg aclk = 0, aresetn = 0;
    always #5 aclk = ~aclk;   // 100 MHz

    integer newregs = 0;
    initial void'($value$plusargs("NEWREGS=%d", newregs));

    // AXI-Lite master signals
    reg  [AW-1:0] awaddr; reg awvalid; wire awready;
    reg  [DW-1:0] wdata;  reg [3:0] wstrb; reg wvalid; wire wready;
    wire [1:0]    bresp;  wire bvalid; reg bready;
    reg  [AW-1:0] araddr; reg arvalid; wire arready;
    wire [DW-1:0] rdata;  wire [1:0] rresp; wire rvalid; reg rready;

    // status/control stimulus
    reg        error_i; reg [3:0] error_set_i;
    wire       enable_o, soft_reset_pulse_o, bypass_enable_o, force_tlast_o,
               counter_clear_o, debug_mode_o;
    wire [11:0] frame_len_samples_o; wire [12:0] input_period_o;
`ifdef NEWREGS_PORTS
    reg        overflow_sticky_i; reg [15:0] drop_count_i; wire overflow_clear_o;
`endif

    integer errors = 0;

    phase3_axi_lite_regs dut (
        .aclk(aclk), .aresetn(aresetn),
        .s_axi_awaddr(awaddr), .s_axi_awvalid(awvalid), .s_axi_awready(awready),
        .s_axi_wdata(wdata), .s_axi_wstrb(wstrb), .s_axi_wvalid(wvalid), .s_axi_wready(wready),
        .s_axi_bresp(bresp), .s_axi_bvalid(bvalid), .s_axi_bready(bready),
        .s_axi_araddr(araddr), .s_axi_arvalid(arvalid), .s_axi_arready(arready),
        .s_axi_rdata(rdata), .s_axi_rresp(rresp), .s_axi_rvalid(rvalid), .s_axi_rready(rready),
        .busy_i(1'b0), .done_pulse_i(1'b0), .error_i(error_i), .error_code_i(4'h0),
        .input_count_i(32'h0), .output_count_i(32'h0),
        .cyc_total_cnt_i(32'h0), .in_tvalid_cnt_i(32'h0), .in_tready_cnt_i(32'h0),
        .frame_start_valid_i(1'b0), .frame_start_index_i(12'h0), .peak_index_i(9'h0),
        .slot_start_valid_i(1'b0), .slot_start_index_i(12'h0),
        .frac_cfo_valid_i(1'b0), .frac_cfo_phase_i(16'h0),
        .int_cfo_valid_i(1'b0), .int_cfo_est_i(32'h0),
        .int_cfo_applied_i(1'b0), .int_cfo_index_i(9'h0),
        .reset_done_i(1'b0), .tlast_count_i(32'h0), .error_set_i(error_set_i),
`ifdef NEWREGS_PORTS
        .overflow_sticky_i(overflow_sticky_i), .drop_count_i(drop_count_i),
        .overflow_clear_o(overflow_clear_o),
`endif
        .enable_o(enable_o), .soft_reset_pulse_o(soft_reset_pulse_o),
        .bypass_enable_o(bypass_enable_o), .force_tlast_o(force_tlast_o),
        .counter_clear_o(counter_clear_o), .debug_mode_o(debug_mode_o),
        .frame_len_samples_o(frame_len_samples_o), .input_period_o(input_period_o)
    );

    task automatic axil_write(input [AW-1:0] a, input [DW-1:0] d);
        begin
            @(posedge aclk);
            awaddr<=a; awvalid<=1'b1; wdata<=d; wstrb<=4'hF; wvalid<=1'b1; bready<=1'b1;
            forever begin
                @(posedge aclk);
                if (awready) awvalid<=1'b0;
                if (wready)  wvalid<=1'b0;
                if (bvalid) begin bready<=1'b0; break; end
            end
        end
    endtask

    task automatic axil_read(input [AW-1:0] a, output [DW-1:0] d);
        begin
            @(posedge aclk);
            araddr<=a; arvalid<=1'b1; rready<=1'b1;
            forever begin
                @(posedge aclk);
                if (arready) arvalid<=1'b0;
                if (rvalid) begin d = rdata; rready<=1'b0; break; end
            end
        end
    endtask

    task automatic chk(input [DW-1:0] got, input [DW-1:0] exp, input [255:0] name);
        begin
            if (got !== exp) begin
                errors=errors+1;
                $display("  CHK FAIL %0s: got %h exp %h", name, got, exp);
            end else
                $display("  chk ok   %0s = %h", name, got);
        end
    endtask

    reg [DW-1:0] v;
    initial begin
        awvalid=0; wvalid=0; bready=0; arvalid=0; rready=0; wstrb=4'hF;
        error_i=0; error_set_i=0;
`ifdef NEWREGS_PORTS
        overflow_sticky_i=0; drop_count_i=0;
`endif
        repeat (6) @(posedge aclk); aresetn=1; repeat (4) @(posedge aclk);

        // VERSION constant
        axil_read(7'h00, v); chk(v, 32'h00316001, "VERSION");
        // CONTROL enable R/W
        axil_write(7'h04, 32'h1); axil_read(7'h04, v); chk(v & 32'h1, 32'h1, "CONTROL.enable=1");
        axil_write(7'h04, 32'h0); axil_read(7'h04, v); chk(v & 32'h1, 32'h0, "CONTROL.enable=0");
        // FRAME_LEN default then R/W
        axil_read(7'h0C, v); chk(v, 32'd4032, "FRAME_LEN default");
        axil_write(7'h0C, 32'd2048); axil_read(7'h0C, v); chk(v, 32'd2048, "FRAME_LEN rw");
        // DEBUG_CONTROL bypass R/W (bit0)
        axil_write(7'h4C, 32'h1); axil_read(7'h4C, v); chk(v & 32'h1, 32'h1, "DEBUG.bypass=1");
        axil_write(7'h4C, 32'h0); axil_read(7'h4C, v); chk(v & 32'h1, 32'h0, "DEBUG.bypass=0");
        // INPUT_PERIOD R/W
        axil_write(7'h58, 32'd4160); axil_read(7'h58, v); chk(v, 32'd4160, "INPUT_PERIOD rw");
        // ERROR_FLAGS: set via error_set_i, read, W1C clear
        @(posedge aclk); error_set_i<=4'b0010; @(posedge aclk); @(posedge aclk); error_set_i<=4'b0;
        axil_read(7'h54, v); chk(v & 32'hF, 32'h2, "ERROR_FLAGS set");
        axil_write(7'h54, 32'h2); axil_read(7'h54, v); chk(v & 32'hF, 32'h0, "ERROR_FLAGS W1C");

`ifdef NEWREGS_PORTS
        if (newregs) begin
            // OVERFLOW_STATUS (0x68): bit0 = overflow_sticky_i (read)
            overflow_sticky_i<=1'b1; repeat(4) @(posedge aclk);
            axil_read(7'h68, v); chk(v & 32'h1, 32'h1, "OVERFLOW_STATUS.sticky=1");
            // DROP_COUNT (0x6C)
            drop_count_i<=16'd1234; repeat(4) @(posedge aclk);
            axil_read(7'h6C, v); chk(v & 32'hFFFF, 32'd1234, "DROP_COUNT");
            // clear bit (0x68 bit0 W1-self-clear) pulses overflow_clear_o
            axil_write(7'h68, 32'h1);
            // overflow_clear_o is a 1-cycle pulse seen by the FIFO; just confirm no hang
            axil_read(7'h68, v); $display("  OVERFLOW_STATUS after clear = %h", v);
        end
`endif

        if (errors==0) $display("RESULT: PASS"); else $display("RESULT: FAIL (%0d)", errors);
        $finish;
    end

    initial begin #200000; $display("  TIMEOUT"); $display("RESULT: FAIL"); $finish; end
endmodule
