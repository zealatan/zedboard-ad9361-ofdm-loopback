# rate_adapter — microarchitecture spec (front-end decimator for the fixed-rate sync chain)

Per `runtime_reconfig.md`: the sync chain runs at a **fixed 30.72 MSPS**; `rate_adapter` brings the
input rate down to it. This block decouples the (variable) input rate from the (fixed) sync block,
so `corr_top_tern`/`sync_top_l1`/`l2` stay a single verified, 0-DSP/123-MHz artifact. Spec + golden
only this turn; RTL next turn. New files only — no existing module is modified.

(The golden/vectors use the framed-TX sync-rate stream as the reference; "30.72 MSPS" is the
architectural label, the numeric rate is whatever the sync block runs at.)

## 1. Scope & interface

- **Primary: integer decimation `D ∈ {1,2,4,8}`, runtime-selectable** via an AXI-Lite register.
  (`D=1` = bypass.) **Arbitrary-ratio resampling (L/M, fractional) is 2nd-scope** — a polyphase
  Farrow/rational resampler in the same AXIS slot; marked, not built.
- **Input `L_in = 2` samples/clock** (e.g. 61.44 MSPS carried 2/clock), AXIS `{sample1,sample0}`,
  each `{Q,I}` S16, one `tvalid`/beat (lane0 = earlier).
- **Output ≤ 1 sample/clock + `tvalid`.** The output valid *rate* falls with `D` (≈ `2/D` of clocks
  carry a sample: D=2→1/clock, D=4→1/2, D=8→1/4). The downstream `sync_top_l1` consumes this as
  **gapped `tvalid`** — already proven bit-exact under arbitrary gaps (`rtl_gapped_gates.py`).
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
(the N=35 delay lines fit in SRL/LUTRAM; coefficients are constants).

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
  switch between frames.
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
