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
| `DATA_W` | 65 (2R2T: 4×16 + tlast) / 33 (1R1T) | one valid sample-set per FIFO word; one word per `adc_valid` strobe, so the FIFO runs at the per-channel sample rate, not the l_clk bus rate |
| `ADDR_W` | 9 → depth 512 | covers reader/DMA stalls; 512 words ≈ 16.6 µs at 30.72 MS/s; matches the ~650-cycle `iq_capture_pingpong` frame-gap stalls; 65b×512 fits one RAMB36 |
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
