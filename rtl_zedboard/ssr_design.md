# `preamble_corr_ssr` — L-lane SSR correlator design (L=2)

Design note written **before** the RTL (per request), so the index/warm-up convention is
fixed up front and never retrofitted (the lesson from `preamble_corr_stream`, which had to
be re-indexed afterwards — see `stream_schedule.md`). Existing modules (`preamble_corr`,
`preamble_corr_pipe`, `preamble_corr_stream`, `corr_top_stream`) are **not touched**; this
is a new `preamble_corr_ssr.v`. Functional verification here (Verilator/xsim); synthesis
and P&R are run separately on the laptop.

Parameterized in `L` (samples/clock); implemented and verified at **L=2**. `L=1`
degenerates to a scalar lane (consistent with `arch_design.md §1`).

---

## 1. Interface

| port | width | meaning |
|---|---|---|
| `s_axis_tdata` | `L·2·WD` = **64 b** (L=2, WD=16) | L samples/clock, lane-interleaved: `{sample_{L-1} … sample_0}`, each `{Q[15:0], I[15:0]}`. `sample_0` is the **oldest** of the L in this beat. |
| `s_axis_tvalid` / `s_axis_tready` | 1 | AXIS handshake. Full-parallel lanes ⇒ `tready` steady 1 (accept L samples **every** clock). |
| `m_metric_l` (l=0..L−1) | `L·MET_W` | per-lane metric bus; lane `l` = correlation of the window starting at sample `L·n + l`. |
| `m_valid` | 1 | high when the L lane metrics of a beat are valid (one warm-up-gated pulse per accepted beat). |

Interleaving the L lanes in sample order (`l = 0,1,…,L−1` within beat `n`) yields the scalar
metric stream `metric[k]`, `k = L·n + l`. A separate L-wide peak-compare tree (to pick the
max across lanes per clock before `peak_detector`) is **out of scope — TODO**; verification
interleaves the lane buses in software and feeds the existing scalar `peak_detector`.

## 2. Lane semantics & datapath

- **Shift register** advances **L positions per clock** (L new samples in, L oldest out).
  `sr[0]` = newest sample, `sr[LCORR+L-2]` = oldest needed.
- **Lane `l`** computes `acc_l = Σ_{t=0}^{LCORR−1} tap[t] · sr[(L-1-l) + (LCORR-1-t)]`, i.e.
  the 64-tap complex matched filter on the window whose newest sample is `sr[L-1-l]`.
  Lanes `0..L−1` thus see windows **one sample apart** (lane 0 newest, lane L−1 oldest).
- **Tap ROM shared** across lanes (same `tap_re`/`tap_im`, 64×S16), read by all L lanes.
- **Arithmetic identical to `preamble_corr_stream`** (single source of truth): S16·S16 → S33
  product, sign-extended and summed in `ACC_W = 2·WD+1+⌈log2 LCORR⌉+GUARD = 40`;
  magnitude = α-max-β-min `hi + (lo>>2) + (lo>>3)`; `metric = mag >> MAG_SHIFT` (16).
  Integer two's-complement, so bit-exact to `corr_golden.py`.
- **Per-lane reduction** = registered binary adder tree over the 64 complex products
  (same structure as the stream core's tree, one instance per lane). Full-parallel
  (`F_FOLD=1`) ⇒ one complete window per lane per clock.

## 3. Resource / rate table (L=2, LCORR=64, WD=16)

DSP per complex-MAC = 4 (naive, measured in §1). A lane doing `P_MAC = LCORR/F_FOLD`
complex-MACs/cycle uses `4·P_MAC` DSP; L lanes ⇒ `DSP = 4·L·LCORR/F_FOLD`. Throughput =
`L/F_FOLD` samples/clock (a folded lane needs `F_FOLD` cycles per window, so it can only
accept a new sample every `F_FOLD` cycles).

| config | LCORR | F_FOLD/lane | DSP | samp/clk | fits xc7z020 (220)? | note |
|---|---:|---:|---:|---:|---|---|
| **full L=2 SSR** | 64 | 1 | **512** | **2.0** | ❌ **RFSoC-class** (e.g. ZU28DR 4272 DSP) | the implemented+verified config |
| L=2, fold-2 | 64 | 2 | 256 | 1.0 | ❌ (>220) | still over |
| L=2, fold-4 | 64 | 4 | 128 | 0.5 | ✅ | but 0.5 spc = **no gain over the L=1 stream** |
| L=2, short | 24 | 1 | 192 | 2.0 | ✅ | true 2 spc, but LCORR=24 (weaker preamble gain) |
| L=1 stream (baseline, built) | 64 | 2 | 128 | 0.5 | ✅ | §7 — 61.5 MSPS @123 MHz |

**Reading it:** genuine L=2 SSR benefit (>1 sample/clock) at LCORR=64 costs **≥256 DSP**,
which **exceeds xc7z020 (220)** — it is an **RFSoC-class** configuration. On xc7z020 the only
L=2 options either (a) fold back to the L=1 stream's 0.5 spc (no benefit) or (b) shorten
LCORR to ~24. This matches `arch_design.md`: ZedBoard is the `L=1` special case; `L=N`
is the RFSoC expansion.

**Chosen config to implement & verify: `L=2, LCORR=64, F_FOLD=1` (full-parallel).** Rationale:
it is the *canonical* SSR primitive (2 samples/clock, `tready` steady), it keeps LCORR=64 so
the result is directly `golden`-comparable, and every xc7z020-fitting variant above shares
the **identical lane datapath and index convention** — so functional sign-off of this config
covers them. Its 512-DSP footprint is declared RFSoC-scale; the xc7z020 synthesis target is
chosen on the laptop (fold-4 to fit, or short-LCORR), not here.

## 4. Warm-up & index convention (fixed now, L=2)

Let samples be `x[0], x[1], …` fed L=2 per clock: beat `n` delivers `x[2n]` (lane-0 slot,
oldest) and `x[2n+1]` (lane-1 slot, newest).

- **Index:** `metric[k] = corr(x[k … k+LCORR−1])`, `k = 2n + l` for lane `l` of beat `n`.
  `metric[0] = corr(x[0..63]) = golden[0]`. **The interleaved SSR stream equals `golden`
  with NO offset and NO dropped window** (unlike `preamble_corr_stream`, which dropped
  window 0; the SSR is specified to emit it). `K = N − LCORR + 1` total metrics.
- **Warm-up:** window `k` needs samples `x[0 … k+LCORR−1]` present. Window 0 needs
  `x[0..63]` = 64 samples = **32 beats**. So the first beat producing valid metrics is
  `n = 32` (0-indexed), whose lanes emit windows `k = 64, 65` — **plus** windows 0 and 1
  which became computable at `n = 31`/`n = 31.5`. Precisely: a per-lane `warm_l` flag is
  asserted once that lane's window has all LCORR samples settled; `m_valid` + per-lane
  `warm_l` gate emission so the interleaved order starts exactly at `metric[0]`.
  After any reset re-assertion the same warm-up repeats; **no window is dropped**.
- **Reset convention (AXIS-standard):** `s_axis_tvalid` must be **low while `rst_n==0`**.
  The sample counter that gates `warm_l` assumes the first accepted beat is the first real
  sample pair; asserting `tvalid` during reset makes the DUT consume a beat at the
  reset-release edge and biases the count by one beat (found during verification — the one
  empirical surprise; fixed by gating `tvalid` on `rst_n` in the TBs, **no RTL change**).
  A protocol-correct upstream (`sample_gearbox`) already satisfies this.
- **Pipeline latency** (full-parallel lane = MUL→CMB→tree(⌈log2 64⌉=6)→MAG1→MAG2 ≈ 10
  clocks) only **delays** the stream in time; it does not change which `k` each metric is,
  because `k` is carried as a tag alongside the data (reset-initialized tags — the stream
  bug was an *un-reset* tag register; all SSR valid/tag/warm regs are reset).

`m_start` (via the existing `peak_detector`, fed the interleaved stream in the SW harness or
a future HW L-wide compare) = `(argmax_k metric[k] − TAP_OFFSET) mod P`, matching
`golden`’s 44097 / `D` with **`IDX_START = 0`** (no re-index needed — the SSR emits window 0).

## 5. Verification plan (Verilator preferred; output-ports only, no hierarchical refs)

1. **N=70:** interleave the two lane buses in sample order → compare to `golden[0:]`
   (the N=70 golden vector, `golden[0]=1169`). Exact, all K metrics.
2. **Real capture (294 912) + `vectors/` (8):** interleaved metric == golden; feeding the
   interleaved stream to `peak_detector` (IDX_START=0) gives `m_start`/`lock` == expected
   (44097 / `D`).
3. **Random-init, several seeds:** result invariant (all state reset).
4. **Throughput:** measured accepted-samples/clock (expect **2.0**, `tready` steady).

TODO (out of scope): hardware **L-wide peak-compare tree** feeding `peak_detector` at
L samples/clock (software interleave stands in for it during verification).

---
*Scope: `rtl_zedboard/` only; ZCU216/ISAC untouched. Arithmetic, tap ROM, and ACC_W are
shared verbatim with `preamble_corr_stream` (the single datapath source of truth).*

## Configuration for xc7z020 (L=2 tap configuration) — Python evaluation

`eval_l2_configs.py` (corr_golden.py arithmetic unchanged, only the taps replaced; RTL/golden untouched).
The full real capture `framed_empty` + the 8 `vectors/` (including AWGN 20/10/0 dB) + an SNR sweep 0→−9 dB (5 seeds).

| cfg | taps | real m_start | peak/med | vec m_start | lock-limit SNR | ACC_W | **DSP (L=2)** | adder-tree LUT (est.) | fit? |
|---|---|---|---|---|---|---|---|---|---|
| **A** | 64 × 16-bit | 44097 ✅ | **9.1** | 8/8 | **−6 dB** | 40 | **512** | ~4–6k (+DSP) | ❌ 512 DSP > 220 |
| **B** | 64 sign {−1,+1} | 44097 ✅ | 7.2 | 8/8 | 0 dB | 24 | **0** | ~9–12k | ✅ |
| **C** | 64 ternary {−1,0,+1} (69/128 nz) | 44097 ✅ | **8.4** | 8/8 | **−3 dB** | 24 | **0** | ~5–7k | ✅ |
| **D** | 24 × 16-bit | 44097 ✅ | 6.0 | **7/8** | 0 dB | 39 | **192** | ~2–3k | ✅ |

Basis of the estimates: DSP = 4·LCORR·L (naive complex, L=2). ACC_W = (16 or 2·16) + 1 + ⌈log₂LCORR⌉ + GUARD —
B/C have no multiplies, so the term width is 16-bit (not 32) and ACC_W shrinks from 40 to 24. Adder-tree LUT ≈
(active taps − 1) × ~20-bit × 2 (re, im) × 2 lanes (not measured, order of magnitude). The LUT count is far
below 53.2k for every configuration → **the binding constraint is DSP** (only A exceeds it).

### Verdict
- **A**: best detection (peak/med 9.1, −6 dB), but **512 DSP means L=2 does not fit the xc7z020** → excluded.
- **D (24-tap)**: fits (192 DSP) but has the weakest detection — peak/med 6.0, **one AWGN vector fails m_start (7/8)**,
  lock at −0 dB. The price of the short correlation length.
- **B (sign)**: 0 DSP, but peak/med 7.2 / 0 dB — the largest LUT cost (all 128 taps are summed) and detection below C.
- **C (ternary)**: **best of the configurations that fit.** 0 DSP, full-length 64-tap, peak/med 8.4 (0.7 below A),
  8/8 vectors, **locks down to −3 dB** (twice the margin of D and B at 0 dB). The deadzone zeroes the small
  (noise-like) coefficients, which **improves on pure sign (B)**. 69 active taps → a smaller adder tree than B as well.

### Recommendation: **configuration C (64-tap ternary {−1,0,+1})**
Rationale: (1) **0 DSP** — leaves all 220 DSP to other blocks such as the rate adapter and multi-RAT (A exceeds the budget, D
occupies 87%); (2) **smallest detection loss versus A** (peak/med 9.1→8.4, lock −6→−3 dB) — clearly better than D (−0 dB, 7/8);
(3) keeps full-length correlation. Next steps (separately approved): generate the C tap ROM + ternary-MAC (sign select + adder tree) RTL,
then measure LUTs with OOC synth. (This turn was a Python evaluation only; no RTL.)
