# rate_adapter — microarchitecture spec (front-end decimator for the fixed-rate sync chain)

Per `runtime_reconfig.md`: the sync chain runs at a **fixed 30.72 MSPS**; `rate_adapter` brings the
input rate down to it. This block decouples the (variable) input rate from the (fixed) sync block,
so `corr_top_tern`/`sync_top_l1`/`l2` stay a single verified, 0-DSP/123-MHz artifact. Spec + golden
landed first; the RTL (`rate_adapter.v`, L=2 per the l2-path plan) is now built and gated — see §7.
New files only — no existing module is modified.

(The golden/vectors use the framed-TX sync-rate stream as the reference; "30.72 MSPS" is the
architectural label, the numeric rate is whatever the sync block runs at.)

## 1. Scope & interface

- **Primary: integer decimation `D ∈ {1,2,4,8}`, runtime-selectable** via an AXI-Lite register.
  (`D=1` = bypass.) **Arbitrary-ratio resampling (L/M, fractional) is 2nd-scope** — a polyphase
  Farrow/rational resampler in the same AXIS slot; marked, not built.
- **Input `L_in = 2` samples/clock** (e.g. 61.44 MSPS carried 2/clock), AXIS `{sample1,sample0}`,
  each `{Q,I}` S16, one `tvalid`/beat (lane0 = earlier).
- **Output: L=2 beat, duty `1/D`** (l2-path plan delta 1 — replaces the original "≤ 1 sample/clock,
  duty 2/D" packing). The pairing stage collects two consecutive output samples (even index → lane0,
  odd → lane1; lane0 = earlier, same as input) and emits one full `{sample1,sample0}` beat; one
  output beat consumes `D` input beats, so beat duty = `1/D`. `D=1` is a **pure beat passthrough**
  (the old 2→1 serializer is deleted — it violated the ≥2-samples/clock principle and halved D=1
  throughput). The downstream `sync_top_l2` consumes this as **gapped `tvalid`** — proven bit-exact
  under arbitrary gaps (`rtl_gapped_gates.py`, L2 included).

  Mode table at the closure target F = 123 MHz (input saturated at 1 beat/clk = 2F samp/s; 246 MSPS
  figures are shown by simulation and OOC P&R, not measured on a board — AD9361 maximum is 61.44 MSPS):

  | D | input (samp/s) | output (samp/s) | output tvalid duty (beat/clk) |
  |---|---|---|---|
  | 1 (bypass) | 246 MSPS | 246 MSPS | 1 |
  | 2 | 246 MSPS | 123 MSPS | 1/2 |
  | 4 | 246 MSPS | 61.5 MSPS | 1/4 |
  | 8 | 246 MSPS | 30.75 MSPS | 1/8 |

- **Odd-sample boundary** (delta 2): beats are always 2 valid samples — the format has no per-lane valid.
  A pending half-pair (lane0 written, lane1 not yet) is held, never emitted partially. On reset or
  D-switch the pending half-pair is **discarded** and pairing restarts at lane0; the golden model
  implements the same rule, so the discard is bit-exact testable (gate (D)).
- `s_axis_tready` held high (no backpressure); `tvalid` ignored during reset; all valid/tag regs
  reset — same conventions as the sync blocks.

## 2. Filter: halfband ÷2 cascade (recommended) vs single polyphase FIR

**Recommendation: a cascade of identical halfband ÷2 stages** (1 stage for D=2, 2 for D=4, 3 for
D=8; bypass for D=1). Rationale vs a single long polyphase decimator:

| | **halfband ÷2 cascade** (recommended) | single polyphase FIR (D-to-1) |
|---|---|---|
| taps | one **N=35** halfband, reused per stage | one filter with transition at sync_Nyquist/D → for D=8 ≈ **8×** longer (~280 taps) |
| multipliers | **9/stage** (halfband: even taps 0, center=0.5 shift, odd taps symmetric → 9 unique) × ≤3 stages = **≤27** | ~½·len with symmetry ≈ **~70–140** for D=8 |
| per-stage rate | each stage runs at its own (halving) rate → later stages cheap / time-shareable | one block at the input rate |
| anti-alias | each ÷2 only needs to reject the upper half → short filter; cascade sharpens | must reject everything above sync_Nyquist/D in one shot |
| runtime D | enable 0/1/2/3 stages (mux) | re-load a different coefficient set + length per D |

Halfband is the textbook decimation choice for power-of-two ratios; the cascade reuses one short
filter and halves the rate each stage, so total multipliers grow only linearly in `log2 D`.

**Halfband design (the single ÷2 stage, `rate_adapter_golden.HB`):** N=35 remez, passband edge
0.2·(2π), transition 0.2–0.3 of Nyquist, projected to an exact halfband, **Q15 (16-bit)**:
`[38,0,−90,0,189,0,−352,0,609,0,−1019,0,1724,0,−3248,0,10352,16384,10352,0,…]` (symmetric).
Measured: **stopband 62.9 dB**, passband ripple 0.012 dB (≥ 60 dB target met). 18 non-center
nonzero taps = **9 symmetric pairs → 9 multiplies/stage**; center 16384 = ×0.5 = a right-shift.

**DSP = 0 feasibility (CSD):** the 9 unique |coeffs| = 38,90,189,352,609,1019,1724,3248,10352 have
3–9 nonzero bits; CSD (signed-digit) recoding gives ~3–5 shift-adds each → ~**35–40 adders/stage in
LUTs, 0 DSP**. Trade-off: **DSP path ≈ 9 DSP48/stage** (≤27 for D=8) vs **CSD ≈ 0 DSP, +~40 LUT
adders/stage**. Recommend DSP48 (220 free — the sync core uses 0) unless DSP-starved; expose the
choice as a build parameter. **Estimate: ≤27 DSP (D=8, DSP path) or 0 DSP (CSD) + ~1–2k LUT, BRAM 0**
(the N=35 delay lines fit in SRL/LUTRAM; coefficients are constants). *Post-P&R correction: the
estimate counted one real channel — I/Q doubles it. Measured (L=2 RTL, §7): 20 DSP48/stage
(9 pairs × I/Q + 2 from tool splitting) = **60 DSP total**, LUT 792, FF 2459, BRAM 0.*

## 3. Fixed-point table (I verify these)

| stage | expression | format | note |
|---|---|---|---|
| input sample | `x` I,Q | S16 | |
| coefficient | `h[k]` | S16 Q15 | DC gain Σh = 32790/2¹⁵ = **1.0007** (+0.006 dB; symmetric, kept — trimming one tap breaks linear phase and collapses the stopband; harmless for the amplitude-robust correlator/CFO) |
| product | `h[k]·x` | S31 | S16×S16 |
| FIR sum | `Σ_{k} h[k]·x[n−k]` (≤19 nonzero) | **S33** | `Σ|h| = 51626` (L1 norm 1.58) ⇒ `16 + ⌈log2 51626⌉ + 1 = 33` |
| round + shift | `(sum + 2¹⁴) >> 15` | S18→ | round-half-up, arithmetic floor shift (Q15 → S16 scale) |
| output | saturate to S16 | **S16** | clamp [−32768, 32767] (DC gain ≈1, overflow only on near-full-scale + ripple) |
| ↓2 | keep even output index | — | per stage |

## 4. D-switching, group delay, m_start offset, reset

- **Group delay (per ÷2 stage):** `(N−1)/2 = 17` samples at the stage input rate. Referred to the
  **output (sync) rate**, the cascade total is a per-D constant:

  | D | stages | `group_delay_out` (sync samples) | **m_start offset (gate-measured, golden chain)** | real-system offset `round(grp)` |
  |---|---|---|---|---|
  | 1 | 0 | 0.000 | **0** | 0 |
  | 2 | 1 | 8.500 | **7** | 8 |
  | 4 | 2 | 12.750 | **14** | 13 |
  | 8 | 3 | 14.875 | **15** | 15 |

  The **downstream subtracts this constant from `m_start`** per selected `D`. (The gate-measured
  value includes the test harness's `resample_poly` upsample — a sub-sample delay that shifts the
  rounding vs the pure filter `round(group_delay_out)`; the RTL, fed the same golden vectors, must
  reproduce the gate column.) The fractional part is sub-sample and absorbed by the correlator.

- **D-switch instant:** on a `D` change, **flush/clear the filter delay lines and stage-enable mux**
  (a ≤ `3·17=51`-sample transient at the input rate); mark output `tvalid=0` during the flush; the
  sync block re-locks at the next frame boundary (its mod-P max-hold tolerates the gap — proven by
  the mid-stream-reset gate). Do **not** switch `D` mid-frame if the current lock must persist;
  switch between frames. **Delta 3 (l2 path):** the switch also clears the output pairing register,
  and the first beat after a switch starts at an even output-sample index (lane0). Switching is
  allowed **only in a quiesced window** (no valid input on the switch cycle): in the RTL the 1-cycle
  flush asserts `clear` into every stage, so a beat driven concurrently with the `d_sel` change
  would be silently lost — the driver/system must idle `tvalid` around the switch (the gate drives
  idle → switch → idle and verifies the post-switch stream bit-exact from its first sample).
- **m_start mapping** (delta 4): all offset/group-delay formulas above stay in **sample** units,
  unchanged. Output sample index `s` lives at beat `s >> 1`, lane `s & 1`; `sync_top_l2` is
  parity-agnostic (even/odd fstart verified in `cfo_cp_autocorr_l2`), so m_start parity adds no new
  constraint — but the gates check odd-m_start cases through the repacked path explicitly
  (D2_D137 / D4_D5003 vectors).
- **Reset / valid / tags:** identical to the sync blocks — all valid/tag/delay-line regs reset;
  samples presented during reset are ignored; `tready` high.

## 5. L-parameter / 2nd-scope notes
- `L_in` lanes: the ÷2 halfband is a natural 2-phase polyphase — with `L_in=2` one output/clock
  needs the two input phases, already delivered per beat. Higher `L_in` → more lanes (mark only).
- Arbitrary rational L/M (non-power-of-two rates, e.g. LTE 1.4/3/5/15 MHz → 30.72) → a polyphase
  rational resampler or Farrow interpolator in this slot (2nd scope).

## 6. Golden & gates (this turn)
`rate_adapter_golden.py` — integer halfband-cascade decimator (float only in coeff design).
`gen_rate_vectors.py` — framed TX upsampled ×D (clean / +OOB tone / +AWGN), int16, `vectors/
rate_*.npz` + `manifest_rate.json`. `rate_adapter_gates.py` — **ALL PASS**:
- (1) filter response: **62.9 dB stopband**, 0.012 dB passband ripple (≥ 60 dB).
- (2) decimate → ternary correlator + `cfo_golden`: **`m_start` (offset-corrected) and `lock`
  identical to the direct sync-rate stream** for D=1/2/4/8 incl. rolled frames (D137→137,
  D5003→5003); `ε` within tolerance (clean |Δε|≤1×10⁻³ = fp −39…29; OOB/noisy ≤4×10⁻³). **Finding:**
  decimation adds a small residual CFO-estimate bias (≲6×10⁻⁴ subcarrier, from the fractional
  group delay + S16 re-quantization) — ≈0, ~15× below demod tolerance, but *not* bit-exact to the
  direct `ε`; `m_start`/`lock` are exact.
- (3) out-of-band interferer (tone at 0.70/0.80/0.85·Nyquist of the D×-rate): **lock held**
  (peak/median 7.2–8.7, ≫ ×4 threshold), tone **suppressed 66–70 dB** by the stage response.
- (4) D=1 bypass: output == input, **identity, zero added delay** (bit-exact).

## 7. RTL (`rate_adapter.v`, L=2) & RTL gates

Implementation: 3 chained `hb2_l2` halfband stages (polyphase onto the 2 lanes: even phase = 9
symmetric-pair multiplies on the lane0 history, odd phase = center tap ×16384 on the delayed lane1),
5-stage pipeline (pair-sum S17 → product S33 → 3-way partials → full sum S36 → round/sat S16),
stage enables off `d_q` (1/2/3 stages for D=2/4/8), registered output mux, D=1 beat passthrough,
1-cycle flush on `d_sel` change. FF delay lines with sync clear; DSP inference left to the tool
(see ZZZ_DSP dump in the impl log).

`rate_rtl_gates.py` (CI-runnable: numpy + scipy + Verilator, no PY_OFDM) — **ALL PASS**:
- (A) all 9 manifest vectors at their D (D=1/2/4/8, odd-m_start D137/D5003, OOB): RTL **sample-exact**
  vs the golden cascade. Streaming equivalence: RTL emits one output sample per input beat, so the
  check is `RTL == golden(x + zero-pad)[:len(RTL)]` plus a coverage bound (len ≥ un-padded golden
  length) — the driver pushes 256 zero beats so every real-data output flushes out.
- (B) D=1 bypass identity (bit-exact, zero-pad tail all-zero).
- (C) gapped input (random ~1/2, duty 1/4) == always-valid output, sample-exact.
- (D) D-switch D=4→D=2 at an odd output count: pre-switch stream is a golden(seg1,D=4) prefix
  (in-flight samples at the flush are discarded, as spec'd), pending half-pair discarded,
  post-switch stream sample-exact vs golden(seg2,D=2) from its first sample.

**What the gates caught** (recorded before fixing, per house rules): every odd output sample
saturated (+32767/−32768) while even samples were exact. Cycle dump localized it to the full-sum
stage: `s4 = t3… + ({{20{c3[15]}},c3} <<< 14)` — a **concatenation is always unsigned in Verilog**,
so the whole sum went unsigned and the negative `t3` partials were zero-extended (`2^35 − |t3|`
wrap). Fix: `$signed()` around the center-tap extension. Even outputs escaped because the impulse's
even phase kept the center term's sign irrelevant on those cycles. Two gate-side defects were also
found and fixed: the original length check demanded the convolution tail *beyond* the input (not
producible by a streaming block — semantics changed to padded-golden prefix + coverage), and the
original D-switch stimulus drove a beat on the `d_sel` change cycle, violating the quiesced-window
rule above.

OOC P&R @ 123 MHz (`impl_rate.tcl`, period 8.130 ns, xc7z020-1): **post-route WNS = +1.504 ns, MET
(iteration 1)**. Utilization: **60 DSP48** (20/stage — see the §2 correction), 792 LUT, 2459 FF,
0 BRAM. Reports: `out_corr/timing_rate_p8.130.rpt`, `util_rate_p8.130.rpt` (+ hier).
