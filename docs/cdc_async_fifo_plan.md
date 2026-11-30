# Phase 1 plan — dual-clock asynchronous FIFO (CDC)

Status: **plan, not yet implemented.** Branch `cdc-async-fifo` (from `main`
@ `6e8d0a4`). Constraints inherited from the project instructions: DUT in
Verilog-2001, no vendor primitives (no XPM/FIFO IP); testbench in
SystemVerilog with SVA; board work is out of scope (backlog).

## 1. Why / where — placement and the two real clocks

### Placement

Today every module in `rtl_zedboard/` runs on a single `aclk`
(`clk100.xdc`: one 100 MHz clock, OOC probe; `rtl_src/phase3_sync_axis_dma_wrapper.v`
is entirely `aclk`-clocked). In the intended board integration
(README "Backlog", `arch_design.md` §4) the sample source is ADI's
`axi_ad9361`, which presents RX samples **in its own clock domain** — so a
real deployment needs exactly one CDC boundary:

```
            l_clk domain (radio)              aclk domain (processing, 100 MHz)
  ┌──────────────┐   16b I + 16b Q   ┌─────────────────┐     ┌──────────────────────────────┐
  │  axi_ad9361  │──valid @30.72MS──▶│  axis_async_fifo │────▶│ rate_adapter / sync_top_l1   │
  │ (ADI IP, ref │                   │   (this phase)   │     │ phase3_sync_axis_dma_wrapper │
  │  design)     │                   └─────────────────┘     └──────────────────────────────┘
  └──────────────┘
```

The FIFO slots in **front of the existing sync chain** (upstream of
`iq_capture_*` / `phase3_sync_axis_dma_wrapper`), converting the radio-domain
valid-qualified sample stream into the 100 MHz AXI-Stream the chain already
consumes. Nothing downstream changes.

### The two clock frequencies (with evidence)

- **Write side: 122.88 MHz (`l_clk`), confirmed.** In AD9361 **LVDS** mode the
  chip↔FPGA interface runs DDR and the core clock `l_clk` out of `axi_ad9361`
  is **sample_rate × (number of data paths)**: ×2 for 1R1T, **×4 for 2R2T**
  (ADI AXI AD9361 HDL docs; EngineerZone "div_clk in ad9361"). Session A ran
  30.72 MSPS 2R2T, so **l_clk = 4 × 30.72 = 122.88 MHz**, and each channel's
  sample is valid **once every 4 l_clk cycles** (`adc_valid_i0/q0/i1/q1` from
  `axi_ad9361`; confirmed in `fmcomms2_bd.tcl` — see §7). The earlier
  "61.44 MHz" figure assumed 1R1T (×2) and is corrected here.
  - **1R1T case retained as a design target**: a 1R1T/CMOS build gives
    l_clk = 2 × f_s = 61.44 MHz with valid every 2 cycles. The repo cannot
    confirm which port mode the board bitstream used (ADI binaries are
    gitignored; `system.hwh` is not in the repo), so **both 122.88 and 61.44
    are design targets** and the design is ratio-/width-agnostic. The board
    mode stays **unverified** until integration (backlog).
- **Read side: 100 MHz.** The processing clock the whole existing RTL track is
  constrained and measured at (`clk100.xdc`; `synth_results.md` §12 closes
  `sync_top_l1` at 100 and 123 MHz), i.e. a PS fabric clock (FCLK). **Note the
  direction**: at 122.88 MHz write vs 100 MHz read the **writer is faster than
  the reader** — overflow, not underflow, is the primary hazard, which drives
  the §2 overflow policy. (ADI's own design instead reads into a divided
  l_clk/DMA domain; §7 contrasts this.)

### Testbench clock-ratio set (includes both real combinations)

| case | wr clk : rd clk | why |
|---|---|---|
| R1a | **122.88 : 100 MHz** | the confirmed 2R2T deployment combination (writer > reader → overflow path) |
| R1b | **61.44 : 100 MHz** | the 1R1T alternative (also a design target) |
| R2 | 100 : 122.88 MHz | reversed (slow writer, fast reader — empty/underflow stress) |
| R3 | 100 : 100 MHz, random initial phase | near-synchronous, worst for pointer-sync ambiguity |
| R4 | 122.88 : 30.72 MHz | ~4:1 — sustained overflow, drop-path + counter stress |
| R5 | 25 : 100 MHz | 1:4 — empty-boundary churn, single-word occupancy |
| R6 | 122.88 : 100 MHz with ±0.5 ns random jitter on both | phase-walk sweep across the real ratio |

All cases run with random backpressure on the read side and (in AXIS mode)
the write side; R1a/R4 additionally exercise the no-backpressure streaming
mode (§2).

## 2. Block structure, ports, parameters

Three new design files (Verilog-2001, hand-written, no XPM):

```
rtl_src/async_fifo.v          core: gray pointers, 2FF sync, dual-clock RAM
rtl_src/reset_sync.v          per-domain async-assert / sync-deassert reset
rtl_src/axis_async_fifo.v     AXI-Stream wrapper (s_axis @ wr_clk, m_axis @ rd_clk)
```

### `async_fifo.v` (core)

```
                 ┌──────────────────────────────────────────┐
   wr_clk ──────▶│ wr ptr (bin+gray) ──▶ [2FF sync] ──▶ rd side compare → empty
   wr_rst_n ────▶│                                          │
   wr_en ───────▶│   dual-clock RAM (inferred, 2^ADDR_W)    │◀── rd_clk
   wr_data ─────▶│                                          │◀── rd_rst_n
   full ◀───────│ rd ptr (bin+gray) ◀── [2FF sync] ◀──      │◀── rd_en
   almost_full ◀│      wr side compare → full               │──▶ rd_data
   wr_count ◀───│                                          │──▶ empty, almost_empty, rd_count
                 └──────────────────────────────────────────┘
```

| port | dir | domain | note |
|---|---|---|---|
| `wr_clk, wr_rst_n` | in | wr | rst async-assert, sync-deassert via `reset_sync` (single contract, §Reset) |
| `wr_en, wr_data[W-1:0]` | in | wr | in AXIS mode write gated by `~full`; in streaming mode write always attempted (overflow → drop, §overflow) |
| `wr_last` | in | wr | frame boundary (tlast), stored with the word |
| `full, almost_full, wr_count[ADDR_W:0]` | out | wr | count = conservative occupancy (own ptr − synced opposite ptr) |
| `overflow` | out | wr | 1-cycle pulse: a word arrived while `full` (streaming mode) |
| `overflow_sticky` | out | wr | latched until clear/reset; set on any drop (wr-domain source of truth) |
| `drop_count[CNT_W-1:0]` | out | wr | saturating count of dropped words since reset (wr-domain) |
| `rd_clk, rd_rst_n` | in | rd | — |
| `rd_en` | in | rd | read ignored when `empty` |
| `rd_data[W-1:0], rd_last, empty, almost_empty, rd_count[ADDR_W:0]` | out | rd | **FWFT** so the AXIS wrapper needs no extra skid stage; `rd_last` tied 0 in streaming mode |
| `overflow_sticky_rd` | out | rd | 2FF-synced copy of `overflow_sticky` for the AXI-Lite plane |
| `drop_count_rd[CNT_W-1:0], drop_count_rd_valid` | out | rd | handshake-snapshot of `drop_count` in the rd domain; `valid` pulses when a fresh snapshot is ready |
| `stat_clear` | in | rd | aclk-domain request (level from a register write) to clear sticky+counter; crosses to wr via toggle handshake |

| parameter | default | rationale |
|---|---|---|
| `NCH` | 4 | channels: 2R2T = {I0,Q0,I1,Q1}; 1R1T build sets 2 |
| `SAMPLE_W` | 16 | per-channel I or Q width (12-bit ADC in a 16-bit container, matching the existing RTL's S16 convention) |
| `DATA_W` | `NCH*SAMPLE_W + 1` = **65** (2R2T) / **33** (1R1T) | one valid sample-set per FIFO word + 1 tlast bit. One FIFO word per `adc_valid` strobe (the 4-cycle-spaced valid), so the FIFO runs at the per-channel sample rate, not the l_clk bus rate |
| `ADDR_W` | 9 (depth 512) | the writer (per-channel 30.72 MS/s) is slower than the 100 MHz reader *in words/s*, so steady state drains; depth covers reader stalls (DMA backpressure) and burst phase: 512 words ≈ 16.6 µs — matches the ~650-cycle frame-gap stalls measured for `iq_capture_pingpong`; at 65b×512 fits one RAMB36 (36 Kb → 512×72) |
| `SYNC_STAGES` | 2 | 2FF baseline; parameterized so the design note's MTBF table compares 2 vs 3 |
| `SRC_BACKPRESSURE` | 1 | **1 = AXIS mode** (tready = ~full, writer must honor it; no drops). **0 = streaming mode** (ADC source, tready ignored, overflow drops — see below) |
| `ALMOST_FULL_MARGIN` / `ALMOST_EMPTY_MARGIN` | 16 / 16 | words of margin before full/empty |
| `CNT_W` | 16 | drop-counter width (saturating) |

Design rules the code must follow (checked by SVA, §3): gray-coded pointers
cross domains and are the only buses that cross; binary pointers never cross;
full/empty are computed in their own domains from the synced opposite pointer
(pessimistic, never optimistic — a stale synced pointer may understate
available data/space but never overstate it); RAM write strictly gated so the
write pointer never advances past the (synced) read pointer.

### Overflow policy (write side has no backpressure in streaming mode)

The ADC source cannot be stalled: in LVDS streaming the samples keep coming
regardless of `full`. `SRC_BACKPRESSURE` selects behavior:

- **`=1` AXIS mode**: `s_axis_tready = ~full`; a compliant upstream never
  writes while full, so no drops occur. Used when a buffer/DMA upstream can
  actually backpressure. `tlast` (`wr_last`) is carried through and exits on
  the same word (T7). SVA (§3) asserts `drop_count == 0` in this mode.
- **`=0` streaming mode**: `wr_en` is honored only when `~full`; a word that
  arrives while `full` is **dropped at the tail** (the FIFO keeps the oldest
  data, which is the frame-aligned data the sync chain needs — dropping newest
  avoids corrupting an in-progress frame). On each drop: `overflow` pulses one
  wr_clk, `overflow_sticky` latches, `drop_count` increments (saturating).
  **No tlast in streaming mode**: an ADC stream has no frame boundaries — the
  downstream sync chain creates frames — so `wr_last` is ignored and the
  stored `rd_last` bit is tied 0. There is therefore no "terminating-word"
  special case; drop handling is purely tail-drop + flags + counter.

These overflow signals are exposed to the AXI-Lite status plane the existing
`phase3_axi_lite_regs.v` already defines (ERROR_FLAGS register), so overflow
is observable by the PS — matching how ADI's `util_wfifo` surfaces its own
overflow (§7). Because those signals are generated in the **write** domain but
the AXI-Lite plane lives in the **read/`aclk`** domain, their crossing is a
second CDC boundary, specified next.

### Status-signal CDC (write domain → AXI-Lite/read domain, and back)

`overflow_sticky` and `drop_count` are born in `wr_clk`; `phase3_axi_lite_regs`
reads them in `aclk`. These crossings are part of the design, verified by SVA,
and constrained + shown in `report_cdc` (Phase 2) like the pointer crossings.

- **`overflow_sticky` (1 bit, wr → rd): 2FF synchronizer.** A single latched
  level crossing is the textbook 2FF case (value is stable once set until
  cleared). Exposed to the register bank as `overflow_sticky_rd`.
- **Software clear (rd → wr): toggle handshake.** Clearing the sticky must
  originate from the PS (an AXI-Lite write in `aclk`) and act on the flag in
  `wr_clk`. A level `clear` would be a multi-cycle-wide pulse of unknown width
  across the boundary; instead the register write flips a **toggle** in `aclk`,
  the toggle is 2FF-synchronized into `wr_clk`, and an edge-detect there
  produces a one-`wr_clk` `clear` pulse that resets `overflow_sticky` and
  `drop_count`. This is a standard pulse-across-CDC via toggle handshake; it is
  rate-safe because PS clears are far slower than either clock.
- **`drop_count` (CNT_W bits, wr → rd): handshake snapshot, not raw bus.** A
  free-running multi-bit counter must **not** be flat-2FF'd (bits would be
  captured mid-change). Two candidates were considered:
  - *Gray-coded counter*: guarantees ≤1-bit change so a flat 2FF read is
    coherent. Cheap, always-live, but the reader must gray-decode and the value
    can still be one-count stale.
  - *Handshake snapshot* **(chosen)**: on an `aclk` read-request toggle,
    `wr_clk` latches the current `drop_count` into a holding register, raises an
    `ack` toggle; the `aclk` side 2FF-syncs `ack` and then reads the (now
    static) snapshot. Chosen because drops are a **diagnostic/telemetry**
    value, not a control-loop input: the PS polls it occasionally, so a
    request/ack snapshot is simpler to prove correct (the latched bus is stable
    during capture — no coding needed) and composes with the same toggle
    pattern already used for the clear. The ~2–3-cycle request latency is
    irrelevant for telemetry.

All three crossings (sticky 2FF, clear toggle, drop_count snapshot) get SVA
(§3 #11–12), XDC constraints, and `report_cdc` coverage in Phase 2.

### Reset contract

**One reset input, both domains reset together.** The module takes a single
active-low `rst_n`; internally it is fed to **two `reset_sync` instances**, one
clocked by `wr_clk` and one by `rd_clk`, each async-assert / sync-deassert.
Asserting `rst_n` therefore resets both domains; the two synchronized
deassertions land on their own clocks and **may release on different cycles**
— the design must return to a clean empty state regardless of release order
(both pointers are zeroed from their own reset, so a late-releasing side still
starts from zero and the other side sees a zero synced pointer).

**Single-domain reset is explicitly unsupported** and documented as such:
there is no port to reset only one side. Resetting one domain's pointers while
the other keeps its own would make the gray-pointer comparison momentarily
meaningless (one side thinks the FIFO is full-of-stale / wrapped). The
contract is: reset is global; partial reset is out of scope. (This matches how
ADI's FIFO wrappers take the interface reset wholesale rather than per-side.)

### `axis_async_fifo.v` (wrapper)

`s_axis_*` (tdata[DATA_W-2:0], tvalid, tready, tlast) on `wr_clk` →
`m_axis_*` on `rd_clk`. In AXIS mode `tready = ~full`; in streaming mode
`tready` is tied high and overflow handling applies. `tvalid = ~empty`
(FWFT). No data transformation. `{tlast, tdata}` packed into the DATA_W word.

## 3. Verification plan

### Simulators — choice and rationale

- **Primary: xsim (Vivado 2024.2)** — already the repo's HDL simulator
  (`xvlog/xelab/xsim` flow in `synth_results.md` §10/§13; confirmed installed
  at `~/Xilinx/Vivado/2024.2/bin`). Full IEEE 1800 SVA (concurrent
  assertions, multi-clock sequences, `$past`, `disable iff`) and
  no restriction on dual independent TB clocks. All SVA runs here.
- **Secondary (regression/CI): Verilator** — **not currently installed on
  this machine** (the existing Verilator gates ran on the DGX host;
  `run_verilator.sh` points at a DGX-local path). Verilator's concurrent-SVA
  support is a limited subset even in current releases, so it is the wrong
  tool for the assertion work; its role is the fast exit-code regression
  (scoreboard-only TB, SVA compiled out via `` `ifndef VERILATOR ``) that
  Phase 3 can run in CI without Vivado. Action item: install Verilator
  (apt/conda) and record the version; if the available version chokes on the
  SV testbench, fall back to a Verilog-2001 scoreboard TB for the CI path
  (the xsim SV/SVA TB remains the verification authority either way).

### Test cases (each = one gate, exit-code checked)

| # | case | checks |
|---|---|---|
| T1 | smoke: fill N, drain N, every ratio R1a–R6 | scoreboard exact match |
| T2 | random traffic soak (≥1e6 words/ratio, seeds {0,7,42}), AXIS mode, random backpressure both sides (valid duty 1, 1/2, 1/4, 1/8 + bursty on/off) | order, no-loss, no-dup, final count 0, `drop_count==0` |
| T3 | AXIS overflow pressure: writer saturates, reader stalled for long windows | tready backpressure holds; no word lost; `full` asserts; SVA: no RAM write while full |
| T4 | underflow pressure: reader always ready, writer sparse (R2) | `empty` behavior, no spurious tvalid, FWFT latency measured and recorded |
| T5 | almost_full / almost_empty thresholds | flags assert/deassert at exactly DEPTH−MARGIN / MARGIN (scoreboard-computed occupancy) |
| **T6** | **reset contract**: single `rst_n` asserted mid-traffic; opposite side keeps clocking/driving during assert; release the two synced resets on deliberately different clock edges | both sides return to empty regardless of release order; `full` deasserts; `drop_count`/sticky clear; **no word written before release is read after** (scoreboard flushed at reset); SVA reset properties |
| T7 | tlast integrity: frame boundaries (576-word frames, matching `iq_replay_buffer_576`) | tlast exits on the same word it entered with |
| T8 | sync-latency measurement | cycles from wr-handshake to earliest possible rd-handshake (and reverse for full release), recorded in the design note's latency table |
| **T9** | **streaming overflow / drop accounting** (`SRC_BACKPRESSURE=0`, R1a & R4): ADC-style source never stalls, reader stalled to force sustained full | scoreboard counts words it *saw dropped* (every write attempted while full); assert `drop_count == scoreboard_drops` **exactly**, `overflow_sticky==1` iff drops>0, every non-dropped word still exits in order, and `rd_last==0` throughout (no tlast in streaming mode) |
| **T10** | **status-CDC**: read `overflow_sticky_rd` and the `drop_count` snapshot through the AXI-Lite path while drops accrue; issue a software clear | synced sticky matches the wr-domain flag within sync latency; snapshot equals a wr-domain `drop_count` value that was live at capture (monotonic, never a torn/future value); after clear-toggle, both `overflow_sticky` and `drop_count` return to 0 in `wr_clk` and the cleared state propagates back to `aclk` |

### SVA list (bound to the core via `bind` in `tb/async_fifo_sva.sv`, xsim only)

Properties are written per-domain with `disable iff (!rst_n)` and `$past`
guards so they hold at **every** clock ratio (verified by re-running the SVA
under R1a/R1b/R2–R6).

1. `no_write_when_full`: RAM write strobe never fires while `full` (both modes; in streaming mode the dropped word simply does not write).
2. `no_read_when_empty`: `rd_en && empty` moves no read pointer and loads no new FWFT word.
3. `gray_onehot_change_src`: **in each pointer's own (source) domain**, `$countones(gray ^ $past(gray)) <= 1` per *source* clock. (This is the coding guarantee; it is asserted only in the source domain, because across the crossing — when the source clock is faster — several source increments can fall within one destination cycle, so the destination-side value legitimately differs by more than one bit. The earlier draft asserted this on the destination side, which is false for fast-source ratios.)
4. **`ptr_sync_no_overtake`** (replaces the old "≤1-bit change on destination"): the binary value of a synced pointer (a) advances **monotonically modulo 2^(ADDR_W+1)** on the destination clock, and (b) **never passes the true source pointer** — `(src_ptr − synced_ptr) mod 2^(ADDR_W+1) >= 0` and bounded by the max increments the source could have made in the sync latency. This is the real correctness invariant: the destination always sees a *stale-or-current*, never a *future*, pointer, which is exactly what keeps full/empty pessimistic at any ratio.
5. `axis_tvalid_hold`: `m_axis_tvalid && !m_axis_tready |=> m_axis_tvalid` with `m_axis_tdata`/`tlast` stable across the stall (AXI-Stream rule). Ratio-independent.
6. `tready_iff_not_full` (AXIS mode only), `tvalid_iff_not_empty` (wrapper consistency).
7. `full_empty_not_both`: `full` and `empty` never asserted together (their own-domain definitions make this structural; checked against the TB occupancy mirror). Ratio-independent.
8. `reset_contract`: after the synced reset releases on each side (in any order), that side's pointers are zero, `empty` holds on the read side, `full` is low, and `drop_count`/`overflow_sticky` are clear — each checked relative to its **own** reset-release edge (not a shared one).
9. `occupancy_bound`: TB-mirrored exact occupancy ∈ [0, DEPTH] at all times; `wr_count` never **understates** space used and `rd_count` never **overstates** data available (conservatism direction only, not equality — the whole point of the stale-pointer safety). Holds at every ratio.
10. `drop_accounting` (streaming mode): `overflow` pulses ⇔ a write attempted while full; `drop_count` is monotonic non-decreasing and increments exactly on those pulses (saturating at 2^CNT_W−1, which the SVA also checks).
11. `sticky_sync` (status CDC): `overflow_sticky_rd` (the 2FF-synced copy) never asserts unless `overflow_sticky` asserted first, and follows it within SYNC_STAGES+1 rd cycles; the clear toggle produces exactly one `wr_clk` clear pulse per `aclk` toggle edge (no double-clear, no missed clear).
12. `snapshot_handshake` (status CDC): while the `wr_clk` snapshot register is being captured it is stable (no concurrent counter write into the held copy); the `aclk` side only samples the snapshot after `ack` is synced (no torn multi-bit read); the snapshot value is one the wr-domain `drop_count` actually held (monotonic, never future).

### Scoreboard

SV queue in the TB: push `{tlast, tdata}` on every accepted s_axis beat, pop
and `===`-compare on every accepted m_axis beat; at end-of-test assert queue
empty and totals equal. Payload = LFSR-generated (seeded per test) so
loss/duplication/reorder all produce mismatches. The same scoreboard logic is
mirrored in the Verilator C++/Verilog-2001 fallback TB for CI.

### What simulation cannot verify (recorded as unverified)

RTL simulation is 2-state-timing-ideal: **actual metastability cannot be
exercised**. Mitigations: (a) the gray/one-bit-change SVA proves the design
only ever exposes legal capture windows, (b) R3/R6 phase-walk sweeps the
alignment space, (c) the design note computes **MTBF** for 2 vs 3 sync stages
from the standard model `MTBF = e^(t_slack/τ) / (T0 · f_clk · f_data)` using
published 7-series ballpark constants — labeled *estimate* (vendor constants,
not device-measured). Hardware soak is backlog (board needed).

## 4. CDC timing-constraint candidates and choice

| candidate | effect | verdict |
|---|---|---|
| `set_clock_groups -asynchronous` | removes **all** timing analysis between the domains, including skew among gray-pointer bits | rejected as primary: unbounded inter-bit skew can break the ≤1-bit-change guarantee at the capture flop |
| `set_false_path` per crossing | same problem, finer-grained | rejected for pointer buses; acceptable only for the single-bit reset-sync paths |
| **`set_max_delay -datapath_only` on the gray-pointer and reset crossings + `set_bus_skew` on each gray bus + `ASYNC_REG` on all sync FFs** | bounds crossing latency (≤1 destination period), bounds skew across the gray bus bits, keeps sync FFs packed/adjacent | **chosen** |

Rationale: `-datapath_only` exempts the paths from setup/hold while still
capping datapath delay, so a gray value is captured within one destination
cycle; `set_bus_skew` (Vivado-native CDC bus-skew check) enforces that the
bits of one gray pointer arrive within a bounded window — the property the
one-bit-change coding depends on; `ASYNC_REG=TRUE` keeps the 2FF pairs in
adjacent slices and tells the tools they are synchronizers. `report_cdc`
in Phase 2 must then show the crossings as "safely synchronized" with no
critical CDC-topology warnings; waivers, if any, must be justified in the
design note. (Phase 2 applies these in a real two-clock XDC and commits
`report_cdc`/`report_timing_summary` as evidence.)

## 5. Reuse vs. new

| existing asset | reuse |
|---|---|
| exit-code gate pattern (`rtl_zedboard/rtl_gapped_gates.py` style: run sim, parse, bit-compare, `sys.exit`) | **reused** as `rtl_zedboard/cdc_fifo_gates.py` driving xsim batch runs of T1–T8 and (when installed) the Verilator regression |
| xsim batch flow (`xvlog/xelab/xsim -runall`, as in `synth_results.md` §10) | **reused** verbatim for the SV TB |
| gapped-valid stimulus idea (`tb/tb_sync_gap.cpp` duty/burst patterns) | **reused** conceptually in the SV TB's backpressure generators |
| OOC synth/impl Tcl pattern (`impl_sync.tcl`) | **reused** in Phase 2 as `impl_fifo.tcl` (two `create_clock`s instead of one) |
| `run_on_wsl.sh` git-driven runner | available for Phase 2 if runs move between machines |
| ADI IP / XPM FIFO | **not used** — DUT is hand-written per the ground rules |
| `phase3_axi_lite_regs.v` | **modified** (not rewritten): add read-only OVERFLOW_STICKY + DROP_COUNT fields and a W1-type clear bit driving `stat_clear`, reusing the existing snapshot/shadow protocol. **Regression**: after the edit, re-run every existing gate that touches this module and show no diff vs the pre-edit golden (per the instruction) before relying on it |
| new files | `rtl_src/async_fifo.v`, `rtl_src/reset_sync.v`, `rtl_src/status_cdc.v` (sticky 2FF + clear toggle + drop_count snapshot handshake), `rtl_src/axis_async_fifo.v`, `tb/tb_async_fifo.sv`, `tb/async_fifo_sva.sv`, `rtl_zedboard/cdc_fifo_gates.py`, design note `docs/cdc_async_fifo_design.md` |

## 6. Effort estimate and risk points

| work item | est. |
|---|---|
| RTL (reset_sync + core + status_cdc + wrapper + axi_lite edit) | 5–7 h |
| SV TB + SVA + scoreboard, xsim bring-up | 6–8 h |
| gate runner + ratio/seed sweeps + debug margin | 3–4 h |
| design note (structure, latency table, MTBF calc, ADI comparison, unverified list) | 3–4 h |
| **total** | **16–22 h** |

Risks (things that can break the plan):

1. **Verilator absent/old on this machine** — CI-regression path may slip to
   Phase 3 or need a Verilog-2001 TB fallback. xsim remains the verification
   authority, so Phase 1's gates do not depend on this.
2. **xsim SV-TB feature friction** (e.g. randomization/class features) —
   mitigated by keeping the TB procedural (loops + LFSR + queues only).
3. **Board port mode (2R2T vs 1R1T) is unverified** — l_clk is confirmed as
   sample_rate×(paths) = 122.88 MHz for 2R2T / 61.44 MHz for 1R1T (ADI docs,
   §1), but which mode the gitignored board bitstream used is not recoverable
   from the repo. Mitigated by supporting both (R1a/R1b, parameterized NCH);
   flagged unverified until board integration.
4. **Metastability fundamentally not simulatable** — scoped out explicitly
   (§3); MTBF estimate + constraints + `report_cdc` are the compensating
   evidence; hardware soak stays in backlog.
5. **FWFT corner cases** (simultaneous near-empty read/write) are the classic
   async-FIFO bug nest — T2/R3/R5 + SVA 2/5 target exactly this; schedule
   margin included in the gate-runner line.
6. **Almost-flag cross-domain semantics** — counts are conservative by
   construction; SVA 9 checks conservatism direction, and the design note
   documents the exact guarantee (no exact occupancy promise across domains).

## 7. ADI reference design — the same-role block

ADI's own FMCOMMS2/3 reference design already places a CDC FIFO on exactly
this boundary; this module is a from-scratch, no-vendor-primitive equivalent
of it, and the design note will compare the two directly.

What the reference actually does (from `fmcomms2_bd.tcl` and the AXI AD9361
HDL docs):

- `axi_ad9361` emits RX data in the **`l_clk`** domain
  (= sample_rate × paths; 122.88 MHz for 30.72 MSPS 2R2T), with per-channel
  **valid/enable** strobes `adc_valid_i0/q0/i1/q1`, `adc_enable_*`.
- A `util_ad9361_adc_fifo` (an instance of ADI's **`util_wfifo`**) sits on the
  crossing: `din_clk = axi_ad9361/l_clk` (write), `dout_clk =
  util_ad9361_divclk/clk_out` (read). So ADI crosses **l_clk → a divided
  l_clk / DMA write clock**, then `axi_ad9361_adc_dma` (`axi_dmac`) moves it to
  memory on `fifo_wr_clk = divclk`.
- `util_wfifo` surfaces an **overflow** indication (the write side has no
  backpressure — same constraint this design addresses) and the pair
  "do not have a fixed enable-to-enable latency," i.e. ADI explicitly does not
  promise deterministic crossing latency (matching the "latency measured, not
  contracted" stance in T8).

How this module differs (and why that is the point):

| aspect | ADI `util_wfifo` path | this module |
|---|---|---|
| read-side clock | divided l_clk / DMA clock (keeps the per-channel rate) | the **100 MHz processing clock** the existing sync chain is closed at — so it hands straight to `sync_top_l1`, no extra rate step |
| primitives | vendor FIFO/`util_*` library | hand-written gray-pointer core, **no XPM/IP** (the Phase-1 ground rule — the point is to demonstrate the CDC design, not instantiate it) |
| interface | ADI's `din_valid/enable` per-channel ports | standard AXI-Stream + a packed sample-set word |
| overflow | overflow indication | explicit drop policy + sticky flag + exact drop counter + frame-terminating tlast handling (§2), wired to the AXI-Lite ERROR_FLAGS plane |
| verification shipped | (vendor-verified, not in this repo) | committed SVA + scoreboard gates + `report_cdc` (Phase 2) as outside-checkable evidence |

The design note's **"ADI reference comparison"** section will state plainly:
ADI's block is the production-proven reference; this one is a portfolio
re-implementation that (a) targets the 100 MHz processing domain directly and
(b) ships its own CDC correctness evidence. It does **not** claim to replace or
outperform `util_wfifo`.

## 8. Design-note plan (`docs/cdc_async_fifo_design.md`)

The note this phase produces (the deliverable I will hand you to edit) will
contain, with evidence grades applied the same way as the rest of the repo:

1. **Block diagram + port/parameter tables** (from §2, as built).
2. **Placement + clock structure**: the l_clk↔100 MHz boundary, with the
   122.88/61.44 derivation and the 2R2T/1R1T unverified flag (§1).
3. **Latency**: measured sync latency from T8 (cycles, both directions) — a
   measured table, not a contract.
4. **Bit widths & depth**: DATA_W/NCH/ADDR_W rationale, RAMB36 mapping (§2).
5. **Synchronizer depth & MTBF**: 2 vs 3 FF, `MTBF = e^(t_slack/τ)/(T0·f_clk·f_data)`
   with published 7-series ballpark τ/T0 — **labeled estimate** (vendor
   constants, not device-measured).
6. **Constraint choice**: `set_max_delay -datapath_only` + `set_bus_skew` +
   `ASYNC_REG`, with the rejected alternatives (§4) and, in Phase 2, the
   committed `report_cdc` / `report_timing_summary`.
7. **Overflow, status-CDC & reset contracts**: the tail-drop streaming policy
   (no tlast in streaming mode), the three status-signal crossings (sticky
   2FF, clear toggle, drop_count snapshot handshake, §2), and the
   global-reset / no-partial-reset contract, each with the test that proves it
   (T9, T10, T6).
8. **ADI reference comparison** (§7 above): same-role block, what differs, and
   the explicit no-replacement-claim.
9. **Unverified list**: metastability not simulatable (MTBF is an estimate);
   board port mode unverified; hardware soak in backlog.
