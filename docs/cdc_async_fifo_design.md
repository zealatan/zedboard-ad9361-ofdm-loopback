# Design note — dual-clock asynchronous FIFO (CDC)

Draft for review. Covers `rtl_zedboard/rtl_src/{reset_sync,async_fifo,status_cdc,axis_async_fifo}.v`,
verified by `tb/tb_async_fifo.sv` + `tb/async_fifo_sva.sv`, run by
`rtl_zedboard/cdc_fifo_gates.py`. Evidence grades match the repo convention:
**measured** (committed sim log/report), **estimate** (calculation),
**unverified** (needs board / Phase 2 P&R).

## 1. Purpose and placement

A hand-written (no XPM/IP) dual-clock FIFO for the one CDC boundary a board
build needs: AD9361 RX samples arrive in ADI `axi_ad9361`'s `l_clk` domain and
must enter the existing 100 MHz processing chain (`sync_top_l1`,
`phase3_sync_axis_dma_wrapper`), which today is single-clock (`clk100.xdc`).
The FIFO sits in front of the sync chain; nothing downstream changes. ADI's own
reference design puts the same-role block here (`util_ad9361_adc_fifo`); §8
compares them.

```
  l_clk (122.88 MHz, 2R2T)            aclk (100 MHz, processing)
  axi_ad9361 ──valid/channel──▶ axis_async_fifo ──AXI-Stream──▶ sync_top_l1 ...
```

## 2. Clock structure (with evidence)

- **Write side `l_clk`**: AD9361 LVDS DDR interface clock = sample_rate ×
  (number of data paths) = ×4 for 2R2T, ×2 for 1R1T (ADI AXI AD9361 HDL docs;
  EngineerZone). 30.72 MSPS 2R2T ⇒ **122.88 MHz**, per-channel valid once per
  4 l_clk cycles. 1R1T alt ⇒ 61.44 MHz. **Measured** in sim at both ratios
  (R1a/R1b). Which mode the board bitstream used is **unverified** (ADI
  binaries gitignored); design is ratio-agnostic.
- **Read side `aclk`**: 100 MHz (the closed processing clock, `synth_results.md`
  §12). At 122.88→100 the writer is faster than the reader, so overflow is the
  primary hazard (→ §6 overflow policy).

## 3. Ports, parameters, bit widths

Core `async_fifo` + wrapper `axis_async_fifo`. Key parameters:

| param | default | rationale |
|---|---|---|
| `DATA_W` | **33 as integrated and verified** (16b I + 16b Q + tlast; `cdc_top` WD=16, functional TB DATA_W=33) | one FIFO word per `adc_valid` strobe, so the FIFO runs at the per-channel-pair sample rate (30.72 MHz), not the l_clk bus rate. **Correction vs the plan**: the plan proposed a 65-bit 2R2T packing ({I0,Q0,I1,Q1}+tlast); the integration top carries **one receive chain (33b)** because `sync_top_l1` consumes a single {Q,I} stream — a second 2R2T chain would be dead payload through this FIFO (it belongs to its own consumer/DMA path). Wider packing stays a plain parameter change but is **unverified** (no 65-bit functional run) and is not claimed |
| `ADDR_W` | 9 → depth 512 | covers reader/DMA stalls; 512 words ≈ 16.6 µs at 30.72 MS/s; matches the ~650-cycle `iq_capture_pingpong` frame-gap stalls. **Memory mapping (corrected after Phase 2 synthesis):** the earlier draft claimed "fits one RAMB36"; synthesis shows the FWFT array is inferred as **distributed RAM (352 LUTRAM, 0 RAMB)**, because FWFT needs an asynchronous (combinational) read, which block RAM cannot provide — see §11.3. The `RAM_STYLE="block"` variant adds a registered-read + prefetch stage and maps to **1×RAMB18** — see §12 |
| `SYNC_STAGES` | 2 | 2FF; parameterized for the MTBF comparison (§5) |
| `SRC_BACKPRESSURE` | 1 | 1=AXIS (tready=~full, no drop); 0=streaming (ADC, drop+count) |
| `CNT_W` | 16 | saturating drop counter |

Pointers are (ADDR_W+1) bits (extra MSB separates full from empty). Memory is a
combinational-read array for first-word-fall-through (FWFT), so the wrapper
needs no skid stage.

## 4. Latency (measured, T8)

FWFT path latency from first accepted write to first available read
(includes initial fill + 2FF synchronization), per ratio:

| ratio | wr:rd (MHz) | latency |
|---|---|---|
| R1a | 122.88 : 100 | 21 ns |
| R1b | 61.44 : 100 | 26 ns |
| R2 | 100 : 122.88 | 18 ns |
| R3 | 100 : 100 (phase) | 23 ns |
| R4 | 122.88 : 30.72 | 93 ns (slow reader) |
| R5 | 25 : 100 | 25 ns |
| R6 | 122.88 : 100 (phase) | 23 ns |

This is a **measured** figure, not a contract: like ADI's `util_wfifo`, the
crossing has no fixed enable-to-enable latency. Values are
`results`-reproducible via `cdc_fifo_gates.py` (T8).

### T5 almost-flag tolerance (per-ratio, computed)

The almost-full/empty flags are derived from the opposite domain's synced
pointer, which lags the true pointer by the synchronizer latency ≈
`(SYNC_STAGES+1)` destination cycles. During that lag the opposite side moves
some words, so the scoreboard-occupancy cross-check (T5, part b) uses a
per-ratio tolerance band, not a fixed constant:

- `tol_full  = ceil((SYNC_STAGES+1) · T_wr / T_rd)`  (reader moves; wr-domain flag)
- `tol_empty = ceil((SYNC_STAGES+1) · T_rd / T_wr)`  (writer moves; rd-domain flag)

With `SYNC_STAGES=2` (so factor 3):

| ratio | wr:rd (MHz) | T_wr:T_rd (ns) | tol_full | tol_empty |
|---|---|---|---:|---:|
| R1a | 122.88:100 | 8.138:10.0 | 3 | 4 |
| R1b | 61.44:100 | 16.276:10.0 | 5 | 2 |
| R2 | 100:122.88 | 10.0:8.138 | 4 | 3 |
| R3 | 100:100 | 10.0:10.0 | 3 | 3 |
| R4 | 122.88:30.72 | 8.138:32.552 | 1 | 12 |
| R5 | 25:100 | 40.0:10.0 | 12 | 1 |
| R6 | 122.88:100 | 8.138:10.0 | 3 | 4 |

The exact same-domain check (flag == function of the DUT's own-domain count)
remains, and is tolerance-free. T5 passes all ratios with these bands.

## 5. Synchronizer depth & MTBF (estimate)

2FF is the baseline; `SYNC_STAGES` lets a 3FF build be compared.
`MTBF = e^(t_r/τ) / (T0 · f_c · f_d)`, with published 7-series ballpark
τ≈0.20 ns, T0≈25 ns (metastability window constants; **not device-measured**).
At f_c (destination) = 100 MHz, f_d (data toggle) ≈ 30.72 MHz, and a resolution
time t_r ≈ (one 100 MHz period − setup) per added stage:

- 2FF (t_r ≈ 10 ns): MTBF ≈ e^(50) / (25e-9 · 1e8 · 3.07e7) ≈ **order 10^11 s**.
- 3FF (t_r ≈ 20 ns): astronomically larger.

Labeled **estimate** — the constants are datasheet-class, not measured on this
device; RTL simulation cannot exercise metastability (§9). 2FF is adequate for
these rates; 3FF is a one-parameter change if a faster l_clk is used.

## 6. Overflow, status-CDC, and reset contracts

- **AXIS mode**: `tready=~full`; no drops (`drop_count==0`, asserted by the
  gate). `tlast` rides through to `rd_last` on the same word (T7, **measured**).
- **Streaming mode**: an ADC source cannot be stalled; a word arriving while
  full is **tail-dropped**, `overflow` pulses, `overflow_sticky` latches,
  `drop_count` saturates-counts. **No tlast** (an ADC stream has no frame
  boundaries; frames are made downstream), so `rd_last=0`. T9 asserts
  `drop_count == scoreboard drops` exactly (**measured**: e.g. R1a drops=3357
  matched).
- **Status CDC** (`status_cdc.v`): `overflow_sticky`→rd is 2FF; software clear
  is a rd→wr toggle handshake (register-write edge → toggle → 2FF → one-cycle
  wr clear); `drop_count` crosses by request/ack **snapshot** (not raw 2FF),
  chosen because it is polled telemetry. T10 checks the snapshot never reports
  a future value and that clear works (**measured**). The rd-domain side is
  exposed to the PS via `phase3_axi_lite_regs`: **OVERFLOW_STATUS (0x68)** reads
  the synced sticky and its W1 bit0 pulses the clear, **DROP_COUNT (0x6C)**
  reads the snapshot. That module had no pre-existing gate, so a new AXI-Lite
  readback TB (`tb_axil_regs.sv`) is the regression baseline: the 10 existing-
  register checks pass identically before/after the edit (no regression) and
  the new fields read back correctly (`out_corr/axil_regs_regression.log`). The
  actual FIFO↔regbank wiring lives in the block design (backlog).
- **Reset**: one external `rst_n`, synchronized separately into each domain
  (async-assert / sync-deassert); the two releases may land on different
  cycles and the FIFO still returns to empty (T6, **measured**). Single-domain
  reset is unsupported by contract.

## 7. Verification summary (measured)

- Simulator: xsim (Vivado 2024.2), single elaboration, re-run per
  (test, ratio, seed) via `-testplusarg`; one run ≈ 20 s.
- **T1 smoke / T3 overflow-pressure / T4 underflow / T5 almost-flags /
  T7 tlast / T8 latency**: PASS all 7 ratios.
- **T2 soak**: **1 000 000 words × 7 ratios × 3 seeds** (21 runs), all PASS,
  0 errors, 0 SVA violations (`out_corr/soak1m.log`). (An earlier 200k pass was
  run first for speed; the 1e6 run is the plan figure. Word count is printed in
  the log header — no silent cap.) The soak is T2-only, so it does not exercise
  `clear_single_pulse` (a T10-only property); that coverage comes from the
  functional suite, where the never-fired check is enforced.
- **T6 reset / T9 streaming-drop / T10 status-CDC**: PASS all 7 ratios.
- **SVA** (`async_fifo_sva.sv`, bound to `async_fifo`, `status_cdc`, and the
  wrapper): **16 properties**, each with an antecedent cover; across the
  functional suite every property fired (no vacuous pass) and there were 0
  violations (`out_corr/func_gate3.log`):
  no_write_when_full, no_read_when_empty, gray_onehot_wr/rd, occ_bound_wr/rd,
  **no_overtake_wr/rd** and **ptr_mono_wr/rd** (the ratio-independent CDC
  invariant: a synced pointer is stale — monotonic, never ahead of the true
  source pointer), fwft_hold, reset_ptr_wr/**rd**, **sticky_hold**,
  drop_accounting, **snapshot_update**, **clear_single_pulse**,
  **axis_tvalid_hold**. `axis_tvalid_hold` is distinct from `fwft_hold`:
  fwft_hold checks read-pointer stability inside the core; axis_tvalid_hold
  checks the external AXI-Stream contract (tvalid held + tdata/tlast stable
  under backpressure) at the wrapper boundary.

## 8. ADI reference comparison (same-role block)

ADI's FMCOMMS2/3 design crosses the identical boundary with
`util_ad9361_adc_fifo` (an instance of `util_wfifo`): `din_clk = l_clk`,
`dout_clk = divided l_clk / DMA clock`, per-channel `adc_valid/enable`, and an
overflow indication; its latency is explicitly non-deterministic.

| aspect | ADI `util_wfifo` path | this module |
|---|---|---|
| read clock | divided l_clk / DMA clock | the 100 MHz processing clock directly (feeds sync_top_l1 with no rate step) |
| primitives | vendor `util_*` library | hand-written gray-pointer core, no XPM/IP |
| interface | ADI per-channel valid/enable | standard AXI-Stream + packed sample-set |
| overflow | overflow indication | drop + sticky + exact saturating counter + status-CDC to AXI-Lite |
| verification | vendor-proven (not in this repo) | committed SVA + scoreboard gates (+ `report_cdc` in Phase 2) |

**No replacement/superiority claim**: ADI's block is the production reference;
this is a portfolio re-implementation that targets the processing domain
directly and ships its own CDC evidence.

## 9. Mutation testing (fault-injection)

Bugs were injected one at a time into a copy of the RTL (golden source
untouched; `mutate.py`), each run through the gate at ratio R1a with all
functional tests. Full output: `rtl_zedboard/out_corr/cdc_mutation.txt`.

| mutant | detected | failing tests | SVA violations (key) |
|---|---|---|---|
| M1 full−1 (early full, SAFE dir) | **NO (correct)** | — | — |
| M1b full wrap inverts 1 bit (classic broken full) | YES | T1,T3,T4,T5,T7,T8,T9,T10 | occ_bound_wr/rd, fwft_hold, axis_tvalid_hold |
| M2 empty optimistic (pre-sync pointer) | YES | T4,T6,T8 | occ_bound_rd |
| M3 RAM write not gated by full | YES | T1,T3,T5,T7,T9,T10 | no_write_when_full, occ_bound_wr/rd, fwft_hold |
| M4 gray conversion omitted (binary crosses) | YES | T1,T3–T10 | gray_onehot_wr/rd, ptr_mono_wr/rd, no_overtake_wr/rd, occ_bound_wr/rd |
| M5 drop_count misses first drop | YES | T1,T3,T5,T7,T9,T10 | drop_accounting |
| M6 write pointer ≠ 0 after reset | YES | T1,T3–T10 | reset_ptr_wr, gray_onehot_wr |
| M7 FWFT duplicate at occupancy 1 | YES | T1,T3–T10 | gray_onehot_rd |
| M8 read pointer ≠ 0 after reset | YES | T1,T3–T10 | **reset_ptr_rd**, occ_bound_wr/rd |
| M9 sticky does not hold | YES | T1,T3,T5,T7,T9,T10 | **sticky_hold** |
| M10 drop_count_rd raw (no handshake) | YES | T1,T3,T5,T7,T9,T10 | **snapshot_update** |
| M11 clear is a level not a pulse | YES | T10 | **clear_single_pulse** |
| M12 synced read ptr forced ahead (artificial) | YES | T1,T3–T10 | **no_overtake_wr**, occ_bound_wr |
| M13 read advances ignoring tready | YES | T3,T6,T7,T9,T10 | **axis_tvalid_hold** |

M8–M13 each target one of the newly added properties (bold); M11 is caught
**only** by `clear_single_pulse` + T10, M9 **only** by `sticky_hold`, M10
**only** by `snapshot_update` — confirming those properties are load-bearing,
not redundant. (M4 now additionally trips `ptr_mono`/`no_overtake` because
omitting gray also breaks pointer monotonicity across the crossing.)

Notes (no result hidden):

- **M1 (the only "NO") is not a bug.** It compares `wr_gray` instead of
  `wr_gray_next`, which asserts full one slot *early* (usable depth DEPTH−1) —
  the safe direction. The scoreboard sees no loss/dup/reorder in any test
  including overflow pressure (T3), so correctly nothing flags it. Its
  dangerous twin **M1b** (the "full one word late / wrong wrap" bug the plan
  called for) corrupts data and is caught by 8 tests + three SVA.
- **First mutation pass had a false negative.** M7's first injection
  referenced `rd_occ` before its declaration and *failed to compile*; the
  harness scored that as "not detected". `mutate.py` now classifies a
  non-compiling mutant as **BUILD_FAIL** (never a silent miss), and M7 was
  re-injected with an inline occupancy expression — now detected.
- **The CDC-metastability caveat still stands even though every mutant was
  caught functionally.** The plan anticipated that "gray omitted" (M4) might be
  invisible in zero-delay simulation. In *this* design M4 also breaks the
  full/empty arithmetic (the wrap formula assumes gray), so it fails
  functionally too — but that is incidental. The *pure* metastability failure
  (coherent binary pointer bits sampled mid-transition across the crossing)
  cannot be reproduced in 2-state, zero-delay RTL simulation by any of these
  tests. That residual gap is covered by SVA #3 (`gray_onehot_wr/rd`: proves
  only one-bit-change values ever leave a domain, the precondition that makes
  2FF safe) and, in Phase 2, by `report_cdc` + `set_bus_skew` + `ASYNC_REG`
  constraints on silicon timing.

## 10. Unverified / out of scope

- **Metastability** cannot be reproduced in RTL simulation (2-state,
  timing-ideal). Compensated by: the gray one-bit-change SVA (proves only legal
  capture windows are exposed), the phase-sweep ratios (R3/R6), the MTBF
  estimate (§5), and — in Phase 2 — `report_cdc` + `set_bus_skew`/`ASYNC_REG`
  constraints. Hardware soak stays in the backlog (board needed).
- **Board port mode** (2R2T vs 1R1T, hence 122.88 vs 61.44 MHz) is unverified;
  both are supported and tested.
- **Timing closure** of the two-clock top (real XDC, `report_timing_summary`,
  `report_cdc`) is Phase 2.

## 11. Phase 2 — two-clock P&R, CDC constraints, report_cdc (measured)

Top: `rtl_zedboard/cdc_top.v` = `axis_async_fifo` (streaming, l_clk) →
`sync_top_l1` (aclk) + `phase3_axi_lite_regs` (aclk) with the FIFO status
plane wired. Flow: `impl_cdc.tcl` — OOC synth + place + route on
xc7z020clg484-1 with **two real clocks and no board pinout** (no PACKAGE_PIN /
I/O delay constraints; I/O timing is **unverified** here — this is an OOC top
with real two-clock CDC constraints, not a pin-placed board design;
`report_methodology` TIMING-18 "missing input/output delay" ×164 is this fact
and is expected). Reports: `out_corr/p2_*` per tag.

### 11.1 Constraints as applied (`out_corr/p2_applied_*.xdc`)

- `create_clock` l_clk + aclk, deliberately **not** `set_clock_groups
  -asynchronous` (that would false-path the crossings and disable the
  bus-skew/max-delay checks we want).
- Gray pointer crossings: `set_max_delay -datapath_only` = 1 destination
  period, `-from [get_clocks <src>]` (synthesis launches the gray MSB from
  `wr_bin_reg[9]`/`rd_bin_reg[9]` since gray MSB == binary MSB — a cell-list
  `-from` missed it, found in closure iteration 2); `set_bus_skew` = 1
  destination period over the gray∪bin source set.
- **FIFO RAM data path** (FWFT LUTRAM async read → first aclk capture):
  `set_max_delay -datapath_only` = 1 aclk period to `[get_clocks aclk]`.
  Found in iteration 1 (see 11.2). Safe by the gray-pointer handshake (data at
  a cell is stable before the synced read pointer can reach it) — exactly the
  property Phase 1's `no_overtake`/`occ_bound` SVA and mutation M3/M12 verify.
- status_cdc: per-crossing `-from/-to` max_delay (sticky, clear toggle,
  req/ack, snapshot bus + bus_skew).
- reset_sync: no max_delay — async-assert has no cross-domain D path;
  ASYNC_REG + recovery/removal cover release.
- `ASYNC_REG TRUE` on all synchronizer stages (RTL + XDC).

### 11.2 Timing-closure iterations (cap 3, used 2)

| iter | WNS (A: 122.88↔100) | critical path | action |
|---|---|---|---|
| 0 | **−4.029 ns** | FIFO LUTRAM (l_clk) → `u_sync` BRAM input (aclk): the FWFT **data** crossing, analyzed as a normal inter-clock setup path against the 6 ps l_clk↔aclk alignment | add `set_max_delay -datapath_only` on the mem data path (constraint, not RTL — the path is handshake-safe by design) |
| 1 | **−0.927 ns** | `wr_bin_reg[9]` (l_clk) → `wr_gray_rd1_reg[9]` (aclk): gray MSB launched from the **binary** MSB register, missed by the cell-pattern `-from` | gray max_delay changed to `-from [get_clocks …]`; bus_skew source set = gray∪bin regs |
| 2 | **+0.191 ns — MET** (0 failing EP) | — | done |

Run B (61.44↔100): **WNS +1.168 ns MET** with the same constraint set.
Negative-control C3b (1-FF sync, constraints kept): WNS +0.721 — *timing*
passes, which is exactly why timing alone is not CDC evidence (see 11.4).

### 11.3 Utilization & memory inference (run A, hierarchical)

| block | LUT | LUTRAM | FF | RAMB36/18 | DSP |
|---|--:|--:|--:|--:|--:|
| cdc_top total | 7193 | 352 | 12146 | 2/2 | 9 |
| `u_fifo` (async_fifo+status_cdc) | 510 | 352 | 161 | 0 | 0 |
| `u_sync` (sync_top_l1) | 6577 | 0 | 11875 | 2/2 | 9 |
| `u_regs` (AXI-Lite) | 106 | 0 | 110 | 0 | 0 |

**Width/depth of the inferred memory (Run A = Run B): DATA_W=33 × depth 512.**
The 352 LUTRAM LUTs are **88 × RAM64M macros** (each 4 RAMD64E LUTs): the
33-bit × 512 array tiles as 8 depth-slices (64 deep each) × 11 three-bit
groups — visible in cell names like `mem_reg_256_319_0_2/RAMA..C` (depth range
256–319, bits 0–2). **Channel count in the 2R2T run**: one receive chain
({Q,I} = 32b + tlast) crosses the FIFO, not all four 2R2T channels — see the
`DATA_W` correction in §3. **Valid duty**: in deployment `adc_valid_i0/q0`
strobes once per 4 l_clk at 122.88 MHz (word rate 30.72 MHz); in the OOC top
`s_axis_tvalid` is an input port, so P&R is duty-independent, and the
functional TB drives duties from always-on (pessimistic vs real) down to 1/8
plus bursts, which brackets the 1-in-4 deployment pattern.

**The FIFO array infers as distributed RAM (352 LUTRAM), not RAMB36.** Cause:
FWFT uses an asynchronous (combinational) read port; block RAM is synchronous-
read only, so the tool cannot map it. The plan's "fits one RAMB36" claim was
wrong and is corrected. Decision: **keep LUTRAM** — (a) 352 LUTs of a 53k-LUT
part is cheap; (b) converting to BRAM requires a registered-read + FWFT skid
stage (new RTL + re-verification) for no functional gain at these rates;
(c) the extra l_clk→aclk mem path is already CDC-bounded. Revisit only if
depth ≥2k words is ever needed.

### 11.4 report_cdc / report_methodology / report_bus_skew

Baseline (A and B identical classes):

| ID | sev | n | explanation |
|---|---|--:|---|
| CDC-3 Info | info | 5 | the five 1-bit crossings (sticky, clear toggle, req, ack, bin-MSB gray bit), each 2FF+ASYNC_REG — correct |
| CDC-6 Warn | warn | 2 | the two gray pointer buses, 2FF+ASYNC_REG. "Warning" is report_cdc's standing caveat that plain multi-bit sync is unsafe in general; safe here **only because** the bus is gray-coded with one-bit-change (Phase 1 SVA 3) and skew-bounded (`report_bus_skew`: requirement 8.138/10.0 ns vs actual 1.04/1.12 ns, slack +7.09/+8.88; B: +15.26/+9.00) |
| CDC-13 Crit | crit | 0 Critical after a **104-endpoint waiver** (recorded in the report's Waived section) | FWFT mem data path landing on non-FD capture (BRAM DIADI/DIPADIP, DSP48 A/B input regs). **Waived with recorded justification** (handshake-safe, datapath_only-bounded, Phase-1-verified); first waiver attempt silently failed (`-quiet` hid a syntax error) and was fixed — kept in history as an honest note |
| CDC-15 Warn | warn | 48 | clock-enable-controlled crossings = the same mem/snapshot paths gated by valid/handshake enables; benign duplicates of the two classes above |
| TIMING-18 Warn | warn | 164 | no I/O delays — inherent to the no-pinout OOC top (documented, not waived) |
| SYNTH-6 Warn | warn | 4 | sync_top_l1's own BRAM pipeline note, pre-existing from Phase-1-era RTL, unrelated to CDC |

### 11.5 Negative controls — does the flow catch broken CDC?

| control | injected defect | timing | report_cdc | caught? |
|---|---|---|---|---|
| C1 `noconstr` | no CDC constraints, ASYNC_REG stripped | WNS **−3.957**, TNS −497.8 (230 EP) | CDC-2/CDC-5 "missing ASYNC_REG" ×7; methodology TIMING-6/7/8 Critical ("no common clock/node/period") | **YES** — three independent flags |
| C2 `binptr` | gray omitted (binary bus crosses) | MET (+1.014) | **identical classes to baseline** (CDC-6 on `wr_bin_reg[9:0]→wr_gray_rd1`) | **NO — honestly reported.** report_cdc sees "multi-bit, 2FF, ASYNC_REG" and cannot know the coding is not gray. This hole is covered by Phase 1: SVA `gray_onehot_wr/rd` + mutation M4 (9 tests + 10 property hits) |
| C3 `nosync` (2FF→direct, no ASYNC_REG) | unsynchronized crossing | WNS −1.227 | **CDC-4 Critical ×2 "multi-bit unknown CDC circuitry"** | **YES** |
| C3b `1ff` (1-FF sync, constraints kept) | single-flop synchronizer | MET (+0.721) | **CDC-1 Critical ×1 + CDC-4 Critical ×2** | **YES** — and note timing passed: report_cdc, not timing, is the detector |

Conclusion of 11.5: the P&R flow catches missing-synchronizer and
missing-constraint classes (C1/C3/C3b); it structurally **cannot** catch
wrong-coding (C2), which only the simulation-side evidence (SVA+mutation)
catches. The two layers are complementary, and both are committed.

### 11.6 Phase 2 unverified list

- I/O timing (no pinout; needs the block design / board — backlog).
- Actual metastability (unchanged from §10; MTBF remains an estimate).
- The 122.88 vs 61.44 MHz board port mode (both closed, mode unverified).

## 12. RAM_STYLE variants — distributed vs block (measured comparison)

`async_fifo` carries a `RAM_STYLE` parameter: `"distributed"` (original
combinational-read FWFT) and `"block"` (registered-read dual-clock RAM + a
2-entry output prefetch keeping FWFT; state machine per
`docs/fwft_prefetch_plan.md`). Both variants pass the full functional suite
(T1,T3–T10 ×7 ratios ×2 styles = **126/126**, `out_corr/func_d.log`), the 1e6
soak (21 runs per style, `out_corr/soak_s{0,1}.log`), all SVA, and mutation.

### 12.1 Count/flag definitions per variant

| signal | distributed | block |
|---|---|---|
| `empty` | RAM pointer empty | output-buffer empty (`occ==0`) |
| `rd_count` | RAM occupancy | RAM occupancy **+ occ + inflight** (all words reader-visible) |
| `almost_empty` | RAM occ ≤ margin | `rd_count` ≤ margin |
| `full` / `almost_full` / `wr_count` | RAM-based | **unchanged formulas**, but the read pointer frees RAM at prefetch, so total effective capacity = **DEPTH + occ + inflight ≤ DEPTH+3** (SVA `pf_ext_count_bound`) |
| FWFT contract | `rd_data` comb from RAM | `rd_data` = prefetch head slot; identical external semantics |

T5's exact same-domain check and the banded scoreboard cross-check pass on
**both** variants unchanged (the block definitions above are exactly what make
`almost_empty == (rd_count <= AEM)` hold same-domain-exactly).

### 12.2 P&R comparison (xc7z020, OOC)

| metric | distributed (`p2_*_A_122x100`) | block (`p2_*_Ablk_122x100`) |
|---|---|---|
| post-route WNS 122.88↔100 | +0.191 ns MET | **+1.705 ns MET** |
| post-route WNS 61.44↔100 | +1.168 ns MET (`p2_*_B_61x100`) | **+1.687 ns MET** (`p2_*_Bblk_61x100`; same RAMB18/DOREG=0/no-CDC-13 pattern) |
| FIFO memory | 352 LUTRAM (88×RAM64M), 0 RAMB | **0 LUTRAM, 1× RAMB18** |
| u_fifo LUT / FF | 510 / 161 | **109** / 212 |
| **DOA_REG/DOB_REG** | n/a | **0/0 — read latency exactly 1 cycle** (prefetch FSM assumption verified in synth) |
| report_cdc | CDC-13 Critical ×104 → **waived (104)**, CDC-15 ×48 | **CDC-13 class absent entirely (0, no waiver needed)** — the data crossing lives inside the dual-clock BRAM primitive; CDC-15 ×16 |
| report_cdc remaining | CDC-3 ×5 Info, CDC-6 ×2 Warn | identical (CDC-3 ×5, CDC-6 ×2) |
| T8 FWFT latency (R1a) | 21 ns | 41 ns (+2 rd cycles: RAM read + slot fill — as designed) |

### 12.3 Address-collision margin (TB-level cross-domain check)

For every prefetch issue to address X, the TB asserts the last write to X is
older than **1.5·T_rd**. Derivation of the safe margin: a write commits at wr
edge W; its gray pointer needs two rd edges (2FF) before `ram_empty` can
deassert, and the issue fires on the third edge → **min margin ≈ 2·T_rd**
(minus phase). Measured across the whole suite: **min 16.28 ns** (≈1.63·T_rd;
R1a/R6 phase-jitter cases), 23.28 ns at zero phase — consistent. The
**MC1 mutant** (ram_empty from the first sync stage, one cycle early) lands at
**10.7–14.5 ns < threshold** and is caught by exactly this check (plus
scoreboard failures): `out_corr/cdc_mutation.txt`.

### 12.4 Mutation summary (both variants)

17 mutants (`out_corr/mutation_d.log`): shared core mutants M1b–M13 run under
**both** styles; M7 distributed-only; MP1–MP3 + MC1 block-only. All 16 real
bugs detected; M1 (safe-direction early-full) correctly not flagged. Prefetch
mutants: MP1 (bypass-to-tail) caught by scoreboard order checks in 9 tests;
MP2 (issue off-by-one → state (2,1)) caught by `pf_occ_bound` + 5 tests;
MP3 (pointer-on-pop) caught by `no_read_when_empty`/`occ_bound`/
`pf_ext_count_bound` + 9 tests; MC1 by the §12.3 margin check.

### 12.5 xsim quirk (recorded)

While bringing up the block-variant SVA, `$sampled` of the **bound port**
`ext_count` returned X in one instance (streaming-block) at every edge even
though its three addends sampled 0 and the reactive-region value was 0. The
property now computes the sum locally from the addends (semantically
identical) and a procedural reactive-region check asserts the port equals the
sum — both committed in `tb/async_fifo_sva.sv` with the workaround note.

### 12.6 Default choice

**Recommendation: `"block"` for the board integration top; the module-level
default stays `"distributed"`.** Rationale: block wins on every deployment
metric — one RAMB18 instead of 401 LUTs/352 LUTRAM, +1.5 ns more timing
margin, and a structurally cleaner CDC story (the RAM data crossing moves
inside the BRAM primitive, eliminating the CDC-13 waiver class entirely). Its
only cost is +2 rd cycles of FWFT latency (41 vs 21 ns), irrelevant against
the frame-scale latencies of the sync chain. The module default remains
"distributed" so every previously committed result remains the default-build
behavior (no silent history rewrite); `cdc_top` selects block via
`RAMSTYLE_BLOCK` (and the deployment BD should do the same).

## 13. Stage-3 addendum — 65-bit / read-123 MHz re-verification (measured)

The L=2 integration (`l2_top`) instantiates this FIFO at `DATA_W=65` (one
L=2 beat = 64-bit `{q1,i1,q0,i0}` payload + 1 sideband bit) with the read
side at 123 MHz. Width and clock both differ from the Phase-1/2 evidence
(33-bit, read 100 MHz), so the suite was re-run at the new point rather than
assumed to carry over; the TB payload path is width-generic, only the
`DATA_W` localparam and one seed-init expression changed.

- **Functional suite (`cdc_fifo_gates.py`)**: 9 tests × 8 ratios (the new
  `R8_122.88x123` operating ratio added) × both RAM styles = **144/144 PASS,
  0 SVA violations, all 20 properties fired**. One run in the main sweep died
  without a summary when an unrelated process cleanup killed its xsim
  (operational, not a design failure) and was re-run standalone: PASS.
- **T2 soak, 65-bit**: 200k words × 8 ratios × both styles = 16/16 PASS,
  0 SVA violations.
- **T11 full-rate soak (stage-3 primary case, amendment 2)**: write 122.88 /
  read 123 MHz, writer pushing one beat **every** write clock, 2,000,000
  words per style: **0 overflows, 0 errors**, and the wr-domain occupancy
  distribution was recorded: steady state sits at **4 words for 99.8 %** of
  2M samples (occ=3: 3,446; occ=4: 1,996,553; max 4; occ≥5 never). The 4 is
  the structural constant of FWFT prefetch + 2FF pointer-sync lag as seen
  from the write domain — the 122.88-vs-123 ppm-class drift is absorbed
  entirely inside it. **Depth-512 rationale, stated plainly: steady-state
  demand is ~4 words; 512 is chosen for RAM granularity (65×512 = exactly one
  RAMB36 in the block variant) and for tolerance of transient overload
  windows under the overflow-drop policy, not for steady-state occupancy.**
