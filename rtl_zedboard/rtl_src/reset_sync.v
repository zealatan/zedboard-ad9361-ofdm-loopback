`timescale 1ns/1ps

// reset_sync: async-assert / sync-deassert reset synchronizer (one domain).
//
// Takes a raw active-low reset `arst_n` (asynchronous to `clk`) and produces
// `rst_n_sync`, which asserts immediately (async) but deasserts only after
// STAGES rising edges of `clk`.  This is the standard way to release a shared
// reset into a clock domain without a reset-release race: the flops leave
// reset on one clean, edge-aligned `clk` edge.
//
// Used twice inside async_fifo (once per clock domain) so a single external
// reset resets both domains, each releasing on its own clock -- see the reset
// contract in docs/cdc_async_fifo_plan.md.  The async-assert path is the
// classic metastability-safe form: the first stage may go metastable on the
// deasserting edge, and STAGES-1 further flops resolve it before use.

module reset_sync #(
    parameter integer STAGES = 2    // resolve flops after the (async) assert stage
) (
    input  wire clk,
    input  wire arst_n,             // async active-low reset in
    output wire rst_n_sync          // sync-deasserted active-low reset out
);

    // Shift register of 1s that fills in from the MSB once arst_n is high.
    // Async clear to 0 on arst_n low -> immediate assert.  On deassert, a 1
    // walks through STAGES flops, so rst_n_sync rises STAGES edges later.
    (* ASYNC_REG = "TRUE" *) reg [STAGES-1:0] sync_ff;

    always @(posedge clk or negedge arst_n) begin
        if (!arst_n)
            sync_ff <= {STAGES{1'b0}};
        else
            sync_ff <= {sync_ff[STAGES-2:0], 1'b1};
    end

    assign rst_n_sync = sync_ff[STAGES-1];

endmodule
