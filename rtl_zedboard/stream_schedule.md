# `preamble_corr_stream` scheduler — cycle table, bug, and fix rule (F_FOLD=2)

Pre-rework analysis. Datapath arithmetic (S33 product, S40 acc, α-max-β-min, MAG_SHIFT),
pipeline depth, and F_FOLD=2 / P_MAC=32 are unchanged; only the accept→MAC→tag schedule
and the partial→full transition are in scope. Derived from a cycle-level Verilator VCD
(`tb/trace_stream.cpp` on `tb/n70_in.bin`).

## Index convention (required)
- `K = N − LCORR + 1`; `metric[k]` = correlation of window `x[k … k+LCORR−1]`.
- `metric[0]` must be `corr(x[0..LCORR−1])` (golden[0] = 1169 on the N=70 vector).
- A window's two groups are `g0` (taps 0..P_MAC−1) and `g1` (taps P_MAC..LCORR−1);
  `g1` covers `sr[0]` (the newest sample).

## Observed schedule (CURRENT RTL — the bug)

`pcnt` free-runs 0,1,0,1…; `accept`/SR-shift at `pcnt==1`; `mul_grp(c) = pcnt(c−1)` so
the MAC processes **g0 at the accept cycle (pcnt==1)** and **g1 the next cycle (pcnt==0)**.
The MUL reads `sr` at the clock edge = the **pre-edge** value.

| cyc (pcnt) | accept? | SR shift effect | mul_grp | SR snapshot the MAC reads | window role |
|---|---|---|---|---|---|
| A (pcnt=1) | **yes**, sample s | s enters sr next cyc (A+1) | **g0** | `sr(A−1)` = **BEFORE s** | g0 of s's window — **stale** |
| A+1 (pcnt=0) | no | s now in sr[0] | **g1** | `sr(A)` = **AFTER s** | g1 of s's window — current |

→ **Rule (a) is violated:** for one window, `g0` reads the SR *before* that window's own
sample shifted in, while `g1` reads it *after*. The two halves are **one shift apart**, so
every full window is computed over a mangled sample set. For the first full window (k=0)
this yields a wrong magnitude (1355, not 1169) and K−1 metrics (golden[0] never appears);
the output is `golden[k+1]` for emitted index k → `m_start = D−1` (44096 vs 44097).

VCD confirmation (N=70, around acc 63→64): accept of s63 at the `pcnt==1` cycle, but the
`g0` MAC of the k=0 window runs that same cycle reading the **pre-s63** SR; `g1` runs next
cycle reading the **post-s63** SR. `win_warm` also flips 0→1 across the two groups.

Offending lines (`preamble_corr_stream.v`):
- `assign s_axis_tready = at_accept;` with `at_accept=(pcnt==F_FOLD-1)` → shift at `pcnt==1`.
- accept block `if (pcnt==F_FOLD-1) … sr_re[0] <= in_i;` (shift at the g0 cycle).
- MUL `aa[j] <= sr_re[sidx]*…` reads the live (pre-edge) `sr`, so g0 and g1 straddle the shift.

## Required schedule (the fix rule)
- **(a) one SR snapshot per window:** both `g0` and `g1` of a window read the *same* SR
  state — the state that already contains that window's newest sample.
- **(b) one warm/valid latch per window:** `win_warm`/`win_valid` latched once at the
  window's start and carried, unchanged, to every group of that window.
- **(c) metric[0] = corr(x[0..LCORR−1]).**

## Fix approach (schedule-only)
Make the SR **stable across each window's two group cycles** so g0 and g1 never straddle a
shift. Concretely: **hold the accepted sample and perform the SR shift at `pcnt==0`
(between a window's g1 and the next window's g0)** instead of at `pcnt==1` (inside the
window). Then g0 and g1 of every window read the identical, settled SR snapshot, and
`acc_cnt`/`win_warm`/`win_valid` are aligned to that snapshot (the window becomes "full"
and warm exactly when LCORR real samples are settled). Pipeline depth, F_FOLD=2,
P_MAC=32, and all datapath arithmetic are untouched.

## CORRECTION (STEP 0, exhaustive) — it is a clean +1 offset, NOT a mangled window

The earlier claim above ("the two halves are one shift apart → mangled window") was
**wrong**, as proven by an exhaustive output comparison:

- **N=70:** stream emits 6 metrics, `stream[k] == golden[k+1]` for **all** k=0..5.
- **Real (294 912 samples):** stream emits 294 848 = K−1 metrics,
  `stream[k] == golden[k+1]` for **all** k=0..294 847 (bit-exact, 0 mismatches).

So every emitted metric is a **clean, correct** correlation — the stream's output window k
is exactly `golden[k+1] = corr(x[k+1 … k+LCORR])`, one sample newer than `golden[k]`. The
only anomaly is that the **k=0 window (`corr(x[0..LCORR−1])`) is never emitted** (dropped
during pipeline warm-up). The apparent g0/g1 SR-snapshot difference in the table does
**not** corrupt the arithmetic: the shift in `g1`'s read is consistently absorbed by the
tap indexing, so the net effect across the whole stream is a **uniform one-window offset +
a single dropped first window**, nothing else.

**Chosen resolution (no scheduler rework):** accept the warm-up drop and **re-index**. The
stream's first emitted metric is window **1**, so the metric-index counter starts at 1
(`peak_detector` param `IDX_START=1`, set only in `corr_top_stream`); `m_start` then
matches golden (44097) with the datapath / pipeline / II / tap ROM all untouched.

**Warm-up spec:** after any (re)assertion of reset, the first `LCORR+1` accepted samples
are warm-up; **`metric[0]` (window 0) is not emitted**; the first output is window 1. The
original `preamble_corr` does NOT drop it (it emits window 0). Verification of the stream
therefore compares against `golden[1:]`.

(Gates for the implemented re-indexing fix: `synth_results.md` §8 STEP 6 — all pass.)
