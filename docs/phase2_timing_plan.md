# Phase 2 plan — real two-clock timing closure (OOC, no board pinout)

Branch `cdc-async-fifo`. Executed (not stop-for-review).

## Top (`rtl_zedboard/cdc_top.v`)
`axis_async_fifo` (streaming mode, SRC_BACKPRESSURE=0, DATA_W=33 = one 32-bit
{Q,I} sample + tlast) → `sync_top_l1` (aclk), with `phase3_axi_lite_regs`
(aclk) exposing the FIFO overflow/drop status plane. `status_cdc` is inside the
FIFO. Write clock = `l_clk`, read/processing clock = `aclk`.
- Run A: l_clk 122.88 MHz (2R2T), aclk 100 MHz.
- Run B: l_clk 61.44 MHz (1R1T), aclk 100 MHz.

CDC boundaries: FIFO gray pointers (l_clk↔aclk, both directions) and the
status_cdc crossings (sticky 2FF, clear toggle, drop_count snapshot).

## XDC (`rtl_zedboard/cdc_top.xdc`)
- `create_clock` on l_clk and aclk (two asynchronous clocks).
- `set_max_delay -datapath_only` on every gray-pointer / reset / status
  crossing = **1 destination period** (so a synced value is captured within one
  cycle; the tightest safe bound that still exempts the path from setup/hold).
- `set_bus_skew` on each gray pointer bus = **1 destination period** (bounds
  inter-bit skew so the one-bit-change coding holds at the capture flop).
- `ASYNC_REG=TRUE` is already in RTL on all synchronizer flops.
- No I/O delay / pin constraints: this is an **OOC top with real two-clock
  constraints but no board pinout** (documented as such).

## Reports (committed to out_corr/, prefix `p2_`)
report_timing_summary, report_cdc -details, report_bus_skew,
report_methodology, report_utilization -hierarchical. Each report_cdc
Critical/Warning explained; any waiver justified in the design note.

## FIFO memory inference
Check whether the FWFT combinational-read array maps to RAMB36 or distributed
RAM; if FWFT forces distributed/LUTRAM against intent, report and decide.

## Negative controls (prove the constraints/reports catch CDC errors)
1. synchronizer removed (1-FF / direct), 2. binary pointer crossed (no gray),
3. ASYNC_REG + CDC constraints removed. Table: does report_cdc /
report_methodology flag each? Report misses honestly.

## Closure loop
If timing not met: record critical path + action, iterate ≤3; else FAIL + stop.
