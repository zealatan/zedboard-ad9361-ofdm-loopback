# Plan — RAM_STYLE="block" FWFT prefetch stage (async_fifo)

Status: **plan, awaiting review. No implementation yet.**

## 1. Why a prefetch stage

Block RAM reads are synchronous (1 rd_clk cycle), but the FIFO's external
contract is FWFT (`rd_data` valid whenever `!empty`, zero-wait). So the
"block" variant splits the read side in two:

- **RAM side**: registered-read dual-clock RAM, `(* ram_style = "block" *)`.
  The existing gray-pointer machinery is untouched; `rd_bin/rd_gray` now
  advance on **prefetch issue** (RAM read), not on external pop.
- **Output stage**: a 2-entry output buffer (head `slot0`, tail `slot1`) that
  the prefetch FSM keeps filled. External `empty = (occ==0)`,
  `rd_data/rd_last = slot0`. 2 entries (not 1) so the 1-cycle RAM latency can
  be hidden and full 1-word/cycle drain rate is sustained without bubbles.

`RAM_STYLE="distributed"` keeps today's combinational-read path verbatim
(generate-selected); default stays TBD until the §5 comparison run.

## 2. Prefetch state (rd_clk domain)

State = `(occ, inflight)`; `occ` ∈ {0,1,2} = words in the output buffer,
`inflight` ∈ {0,1} = RAM reads issued whose data arrives next cycle.
Inputs per cycle: `ram_avail = !ram_empty` (pointer-pessimistic, unchanged
logic), `pop = rd_en && (occ>0)`, `arrive = inflight` (data always lands
exactly 1 cycle after issue).

Issue rule (the only control decision):
```
issue = ram_avail && (occ + inflight - pop < 2)
```
(i.e. prefetch whenever the RAM has data and the buffer will have room.)

Next state:
```
inflight' = issue
occ'      = occ - pop + arrive        // bounded 0..2 by the issue rule
```

State diagram (nodes = occ,inflight; `p`=pop, `a`=arrive, `i`=issue):

```
                i                     a                  i&!p
   (0,0) ─────────────▶ (0,1) ─────────────▶ (1,0) ─────────────▶ (1,1)
     ▲ └── no data: stay   │ (a, i again)▶(1,1)   │ p&!i ▶(0,0)      │
     │                     │                      │ p&i  ▶(0,1)      │ a&!p ▶ (2,0)
     │                     ▼                      ▼                  │ a&p  ▶ (1,0)|(1,1) by i
     └──────── p from (1,0) with empty RAM        (2,0): i blocked; p ▶(1,x)
```
Full transition table (all reachable states):

| (occ,inflight) | pop | arrive | issue allowed? | next |
|---|---|---|---|---|
| 0,0 | – | – | if ram_avail | (0,1) else (0,0) |
| 0,1 | – | yes | if ram_avail (room: 0+1−0<2) | (1,1) else (1,0) |
| 1,0 | 0 | – | if ram_avail | (1,1) else (1,0) |
| 1,0 | 1 | – | if ram_avail | (0,1) else (0,0) |
| 1,1 | 0 | yes | blocked (1+1−0 = 2) | (2,0) |
| 1,1 | 1 | yes | if ram_avail | (1,1) else (1,0) |
| 2,0 | 0 | – | blocked | (2,0) |
| 2,0 | 1 | – | if ram_avail | (1,1) else (1,0) |

(2,1) is unreachable — the issue rule forbids it; that becomes an SVA.

## 3. Near-empty simultaneous read/write — exact handling

The classic bug nest is `occ==1` with a pop in the same rd_clk cycle as an
arriving RAM word, while the writer may be concurrently writing new words in
the other domain. Handling:

- **Writer concurrency is already solved by the pointer scheme**: the wr side
  only moves `wr_gray`; the prefetch side sees it via the existing 2FF sync
  (`ram_avail` is pessimistic/stale-safe). The prefetch FSM never interacts
  with the write clock directly — no new CDC is introduced by this feature.
  Worst-case first-word latency after an empty FIFO gets its first write =
  (existing sync latency) + 1 rd cycle (RAM read) — T8 will measure it.
- **pop + arrive at occ==1 (state 1,1→ row `p&a`)**: the arriving word must
  land in `slot0` (head) **through a bypass mux**, because slot0 is being
  vacated this edge; writing it to slot1 would reorder, dropping it would
  lose data. Implementation: `slot0' = (pop && occ==1 && arrive) ? ram_q :
  (pop && occ==2) ? slot1 : slot0; slot1' = (!pop && occ==1 && arrive) ?
  ram_q : slot1`. This mux is the #1 mutation target (§4).
- **pop at occ==1 with nothing in flight and RAM empty**: buffer goes (0,0),
  external `empty` asserts — allowed; FWFT contract only promises data while
  `!empty`.
- **arrive at occ==1 without pop**: goes to tail `slot1` → (2,0), issue
  blocked until a pop frees space. The issue rule's `−pop` term is what lets
  a pop and an issue coexist at occ+inflight==2 without overflowing.

## 4. Verification deltas

- **All existing gates re-run on BOTH variants**: functional suite T1–T10 ×7
  ratios, 1e6 soak ×3 seeds, SVA (gate runner gets `--ramstyle` plumbing; TB
  instantiates both-variant DUTs or re-elaborates per style — decided at
  implementation by xsim elaboration cost).
- **New SVA (block variant)**: `occ<=2 && inflight<=1`; `(occ,inflight)!=(2,1)`
  (unreachable state); no issue when `ram_empty`; no arrive without prior
  issue; bypass correctness is covered functionally by the scoreboard (order).
- **Prefetch-specific mutants (≥2 required; planned 3)**:
  - MP1 bypass-to-tail: on `pop && occ==1 && arrive`, arriving word written to
    slot1 instead of bypassing to slot0 (reorders/loses head).
  - MP2 issue-rule off-by-one: `issue = ram_avail && (occ+inflight-pop < 3)`
    → reachable (2,1), output-buffer overwrite.
  - MP3 pointer-on-pop: `rd_bin` advances on external pop instead of prefetch
    issue (double-prefetch of the same cell → duplicates).
- **P&R comparison (122.88:100)**: WNS, LUT/FF/RAMB/LUTRAM, report_cdc item
  counts and waiver counts (the RAM data crossing becomes a *registered* BRAM
  read — expected to change/remove the CDC-13 class; whatever results is
  reported), T8 FWFT latency. Comparison table + default-choice rationale go
  into a new design-note section.

## 5. Risks

- xsim elaboration doubling (4 DUT instances) may slow the suite — fallback:
  per-style elaboration in the gate runner.
- The block variant adds 2×DATA_W regs + FSM to the rd side; timing impact
  expected negligible at 100 MHz but measured, not assumed.
- `ram_style="block"` inference with a true dual-clock array must be checked
  in synth (BRAM needs the registered read we are adding; if Vivado still
  refuses, report and reassess rather than force a primitive).

## 6. Approved additions (review feedback)

1. **Count/flag definitions (block variant)**: external `rd_count`,
   `almost_empty`, `empty` include prefetch occupancy — `rd_count =
   ram_occ + occ + inflight`, `empty = (occ==0)`, `almost_empty =
   (rd_count <= MARGIN)`. Write side formulas unchanged (RAM-based), but the
   read pointer now advances at prefetch, so RAM space frees up to 3 words
   early: **effective capacity = DEPTH + occ + inflight (≤ DEPTH+3)** —
   documented as a table in the design note; occupancy SVA bound becomes
   DEPTH+3 for the external count. T5 exact + banded checks must pass on both
   variants.
2. **Address-collision TB-level SVA (block)**: on every prefetch issue to
   address X, the last write to X must be ≥ one rd period old (threshold
   1.5·T_rd discriminates correct 2FF [≥ ~2·T_rd] from the early-empty mutant
   [≥ ~1·T_rd]); TB records per-address last-write timestamps (cross-domain,
   so it lives in the TB). Measured min margin goes into the design note.
   Dedicated mutant **MC1**: ram_empty computed from `wr_gray_rd1` (one stage
   early) — must be caught by this check.
3. **DOB_REG check**: synthesis run queries RAMB DOA_REG/DOB_REG = 0
   (read latency must be exactly 1, or the prefetch FSM timing is wrong).
4. **Stale-output-after-reset**: T6 asserts no m_axis_tvalid between reset
   release and the first post-reset write becoming visible.
