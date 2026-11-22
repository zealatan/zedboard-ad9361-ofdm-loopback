# Fractional CFO estimation + correction — microarchitecture spec (L=1 sync chain)

Next block after timing detection in the ZedBoard L=1 sync chain. **Timing is canonical from
`corr_top_tern` (L=1, 0 DSP, 123 MHz post-route)** — this block consumes its `m_start`/`lock`
and does NOT re-detect timing. Spec + golden only here; RTL is the next turn.

Scope: all new files under `rtl_zedboard/`. The ZCU216 MEYR tree
(`/home/messi/realtime-Gbps-OFDM-for-Wideband/RTL_SYNC_PHASE5/`) and its read-only vendored
copy (`rtl_zedboard/rtl_src/`) are **not modified** — arithmetic is copied, not edited.

OFDM geometry (fixed): `NSC=256`, `CP_LEN=32`, `SYM_LEN=288`, frame period `P=258·288=74304`
(2 preamble + 256 data symbols), `FS=20 MHz` → subcarrier spacing `Δf = FS/NSC = 78125 Hz`.

---

## 0. Reuse survey — ZCU216 MEYR → ZedBoard

Source of truth read from `rtl_src/*.v` + `RTL_SYNC_PHASE5/ref/receiver.c` +
`RTL_SYNC_PHASE5/scripts/*.py`. **Copy the arithmetic verbatim where marked ✔; change where △.**

| element | MEYR source (read-only) | arithmetic (bit width / scale / rounding) | ZedBoard |
|---|---|---|---|
| **CP autocorr product** | `complex_mult.v` | `p_i=ar·br−ai·bi`, `p_q=ar·bi+ai·br`; S16×S16, **full-precision S32, no shift/round/sat** | ✔ copy; drive with conj on the CP sample (forward convention, below) |
| **CP window sum** | `streaming_cp_autocorr.v` + `moving_avg_optimized.v` (sliding, every sample) | 32-tap sliding sum, acc `ACC_W=48` | △ **not streaming** — a single `m_start`-triggered 32-sample accumulate (+ optional M-symbol sum). No sliding window, no energy path needed |
| **autocorr → CORDIC width** | `timing_frac_cfo_top.v:127` feeds **top 32 bits** of the 48-bit phasor | arithmetic slice `acc[ACC_W-1 -: 32]` (truncate, angle-preserving) | ✔ same slice rule (parameterized to our `ACC_W`) |
| **CORDIC atan2** | `cordic_atan2.v` | vectoring CORDIC, `INPUT_WIDTH=32`, `PHASE_WIDTH=16` Q1.15 (`0x7FFF=+π`), `LATENCY=15`, `N_ITER=14`, `CORDIC_W=INPUT_WIDTH+2`; atan LUT Q1.15; **<1 LSB err** | ✔ copy verbatim (INPUT_WIDTH=32) |
| **phase → NCO step** | `frac_cfo_frame_corrector_top.v:225` | `step_word = {{8{frac_phase[15]}},frac_phase,8'h00}` = `frac_phase<<8` (sign-ext, 32-bit); `=frac_phase·2^8` for NSC=256; generally `<<(16−log2 NSC)` | ✔ copy; **sign handled by the forward convention** (no negation) |
| **NCO phase gen** | `nco_phase_gen.v` | 32-bit accumulator (`2^32=2π`), `+=step` per sample, ROM index `acc[31:24]`, 256-entry Q1.15 sin/cos ROM | ✔ copy verbatim (ROM table reused) |
| **rotator** | `complex_rotator.v` → `complex_mult_iq.v` (`CONJ_B=1`, `SHIFT=15`) | `I_out=(I·cos+Q·sin)>>>15`, `Q_out=(Q·cos−I·sin)>>>15`; arith `>>>15` (floor); MEYR **wraps** 16-bit, no sat | △ **copy arith, SATURATE instead of wrap** (new file; see §2/§3) |
| **frac_cfo_estimator FSM** | `frac_cfo_estimator.v` | reads autocorr @ peak_lag, runs CORDIC, L+2 latency | △ trigger from our `m_start`/`lock` (not a RAM peak scan); drop `peak_lag` RAM addressing |
| **timing/peak RAM scan** | `timing_frac_cfo_top.v` STREAM_OFFSET logic | blind Schmidl-Cox peak search | ✘ **not reused** — timing comes from `corr_top_tern` |

**Sign convention (critical).** The MEYR C ref (`receiver.c:296`) uses `outQ = −Im(conj(x[n])·x[n+NSC])`
and negates: `fracCFO = −atan2(outQ,outI)/2π`. The MEYR *RTL* instead uses the **forward**
product `conj(x[n−NSC])·x[n]` so its `p_q = +Im` and `step_word = +frac_phase<<8` (no negation) —
confirmed in `compare_golden_rtl.py:78` (`RTL_word = +offset·2·32768`). **We adopt the forward
convention** (so atan2 has the SAME sign as the CFO and the rotator's `exp(−jθ)` corrects in the
right direction with no extra negate). The golden pins this sign end-to-end (inject +ε → residual→0).

**Reusable golden (copy test cases, re-derive expected with our `cfo_golden.py`):**
`RTL_SYNC_PHASE5/golden/p5_rotator_golden.csv` (rotator arith, 40 cases),
`p5_frac_cfo_golden.csv` (CORDIC atan2, 30 cases, tol 64 LSB),
`golden/unit_cordic_atan2/vectors.txt`. These validate the copied CORDIC+rotator arithmetic
independently of the OFDM chain.

---

## 1. Fractional CFO estimation

### 1.1 Definition and range
A CFO of `ε` subcarrier spacings makes `x[n] = s[n]·exp(j·2π·ε·n/NSC)`. Since the CP is a copy of
the symbol-body tail, `x[base+i] == s[base+i]` and `x[base+i+NSC] == s[base+i]·exp(j·2π·ε·NSC/NSC)`,
so the per-sample product carries phase `2πε`:

```
r = Σ_{i=0}^{CP_LEN−1} conj(x[base+i]) · x[base+i+NSC]            (forward convention)
  = (Σ |x|²) · exp(j·2πε)          ⇒  angle(r) = 2πε  (mod 2π)
```
`base = m_start + j·SYM_LEN` selects the CP of symbol j. **Resolvable range `ε ∈ [−0.5, +0.5)`**
subcarrier spacings (atan2 ∈ (−π, π]) = **±39.06 kHz** at FS=20 MHz. Integer CFO (|ε|≥0.5) is OUT
of scope (would need the preamble/pilot-based integer estimator — reserved, §5).

### 1.2 Phase word → CFO
CORDIC output `frac_phase` is Q1.15 with `0x7FFF = +π`, i.e. `frac_phase = round(angle·2^15/π)`.
```
ε (subcarrier spacings) = angle/(2π) = frac_phase / 2^16        (frac_phase ∈ [−2^15, 2^15))
```
**Resolution** = 1 LSB of `frac_phase` = `2π/2^16` rad = `1/2^16 = 1.526×10⁻⁵` subcarrier
spacings (≈1.19 Hz).

**"LSB" unit — reconciling gate (f) 54 LSB vs gate (a) ~1 LSB (NOT a contradiction).** Both are
the *same* unit: 1 LSB of the Q1.15 `frac_phase` word = `1/2^16 = 1.526×10⁻⁵` subcarrier spacings.
They differ only by **input conditioning**, because the CORDIC error grows for small-magnitude
inputs (few significant bits survive the integer micro-rotations):
- **Gate (f)** compares our integer CORDIC to the *exact* float `atan2` over MEYR's 30-case
  **stress set**. The 54-LSB worst case is `(pi,pq)=(−95,130)`, magnitude `|r|≈161` — a
  deliberately tiny input. `54 LSB = 8.24×10⁻⁴` subcarrier. MEYR's own tolerance is 64 LSB.
- **Gate (a)** feeds *real OFDM autocorrelation* phasors: after the top-32 slice, `|R|≈5.7×10⁴`
  (≈16 significant bits) — ~350× larger, so the CORDIC error is **1 LSB** (`1.5×10⁻⁵`), matching
  the observed `|ε̂−ε| ≈ 1.8×10⁻⁵`.
So gate (a)'s accuracy is the operating-point number; gate (f)'s 54 LSB is the adversarial
small-signal bound. The autocorr slice is designed to keep `|R|` large (≫ the small-signal
regime), so the estimator runs in the 1-LSB region. (If `|R|` were ever tiny, more CORDIC
iterations or a wider slice would be needed — not the case here.)

### 1.3 Multi-symbol averaging (ZedBoard enhancement over MEYR)
MEYR integrates a single CP window (M=1). We **sum the complex `r_j` over `M` consecutive data
symbols before the CORDIC** (coherent averaging — valid because ε is constant across a frame):
```
R = Σ_{j=0}^{M−1} r_j ,   base_j = m_start + (2 + j)·SYM_LEN   (skip the 2 preamble symbols)
frac_phase = atan2(Im R, Re R)
```
Default **M = 4** (−6 dB estimator noise vs M=1). `M=1` reduces exactly to the MEYR estimator.
`M` is a build parameter. The energy/normalization path (`normalizedValue` in MEYR) is **not**
needed — we already have timing from `corr_top_tern`; the autocorr is used only for its phase.

### 1.4 Noise variance (expected, for the gate)
For the CP-autocorrelation phase estimator with `N = CP_LEN·M` coherently-summed product terms
at per-sample SNR `γ` (linear), the phase-estimate variance is the standard small-error result
```
var(φ̂) ≈ 1 / (2 · N · γ)     ⇒     var(ε̂) = var(φ̂)/(2π)² ≈ 1 / (8π² · CP_LEN · M · γ)
```
Expected std of `ε̂` (subcarrier spacings), `CP_LEN=32`, `M=4` (N=128):

| SNR | γ | std(φ̂) [rad] | **std(ε̂)** [subcarrier] |
|---|---:|---:|---:|
| 20 dB | 100 | 6.25×10⁻³ | **≈ 1.0×10⁻³** |
| 10 dB | 10 | 1.98×10⁻² | **≈ 3.1×10⁻³** |
| 0 dB | 1 | 6.25×10⁻² | **≈ 1.0×10⁻²** |

The golden gate checks the measured error vs these (tolerance = 3·std, generous — the formula is
an order-of-magnitude reference; CP samples share the OFDM envelope so the constant is approximate).

### 1.5 `cfo_cp_autocorr` pipeline — cycle alignment (timing fix)

Laptop §12.3 put the new critical path in `cfo_cp_autocorr` (`pr DSP → acc_i`, 9.358 ns, CARRY4×10,
unpipelined — DSP multiply, fabric combine-add, and the 41-bit accumulate all in one cycle). Fixed
by **four native DSP48 MACCs** (one per real product stream), with the per-sample accumulate in the
DSP **P-register** and the complex combine done **once** at emit:

| stage | reg | datapath | window tag carried |
|---|---|---|---|
| S0 | FSM + capture | window FSM (symphase/symidx, `scnt`, NSC delay line); latch sample pair `m_dr/m_di/m_cr/m_ci` | `m_en ← acc_now`, `m_last ← last_acc` |
| S1 | products (MREG) | `p_rr=dr·cr, p_ii=di·ci, p_ri=dr·ci, p_ir=di·cr` | `a_en ← m_en`, `a_last1 ← m_last` |
| S2 | accumulators (P-reg) | if `a_en`: `a_rr+=p_rr, a_ii+=p_ii, a_ri+=p_ri, a_ir+=p_ir` | `a_last2 ← a_last1` |
| S3 | combine (1 add) | `r_i = a_rr + a_ii`, `r_q = a_ri − a_ir`; `r_valid ← a_last2` | — |

**Why four MACCs, not pre-summed** `pr=dr·cr+di·ci` into one accumulator: pre-summing needs a fabric
adder *between* the DSP and the accumulator (exactly the old CARRY4 path). Four separate MACCs keep
the add inside the DSP P-register, so the per-sample recurrence is a single DSP accumulate and the
41-bit complex-combine add moves to its own one-shot emit stage (S3, off the per-sample path).
`a_last2` is registered through S2 so that at S3 the accumulators already include the final product
(added at S2). Estimate values unchanged; `r_valid` latency +3 cycles.

---

## 2. CFO correction (NCO + rotator)

```
step_word[31:0] = { {8{frac_phase[15]}}, frac_phase, 8'h00 }     // = frac_phase << 8  (NSC=256)
                                                                 // general: << (16 − log2 NSC)
phase_acc[31:0] += step_word      (per accepted sample; 2^32 = 2π; ROM index = phase_acc[31:24])
(cos,sin) = ROM[phase_acc[31:24]]                                // 256-entry Q1.15, 0x7FFF=+1.0
I_out = sat16( (I_in·cos + Q_in·sin) >>> 15 )   // arith shift, floor, then SATURATE to S16
Q_out = sat16( (Q_in·cos − I_in·sin) >>> 15 )   // = (I_in + jQ_in)·exp(−j·phase_acc)
```
**Divergence from MEYR (intentional):** `complex_mult_iq.v` *wraps* the 16-bit output. We
**saturate** to `[−32768, 32767]` instead. The rotator preserves magnitude, so a full-scale
S16 input at 45° to the NCO phase produces a component up to `round(32768·√2) = 46340` (verified)
— 13573 beyond S16. Wrapping flips the sign (e.g. `−46340 → +19196`, catastrophic); saturation
clamps. No effect for input ≲ −3 dBFS (our real capture is −12 dBFS → never overflows);
identical to wrap when no overflow. Implemented in a **new copy** `cfo_rotator.v` /
`complex_mult_iq_sat.v` (rtl_src/ untouched).
θ[n] accumulates `2πεn/NSC` (derivation: `n·step/2^32·2π = n·(ε·2^16·2^8)/2^32·2π = 2πεn/NSC`),
so `exp(−jθ[n])` cancels the injected `exp(+j2πεn/NSC)`. **No per-symbol reload** — a single
`step_word`/`phase_reset` at frame start, then free-run per sample.

**Residual CFO after correction** has two floors: (1) the estimate quantization `frac_phase`
(2^-16) + CORDIC (<1 LSB) ≈ few × 10⁻⁵; (2) the **NCO 256-entry ROM** phase quantization
(2π/256 ≈ 0.0245 rad step), which leaves a small `m_start`-phase-dependent residual
**≲ 1×10⁻³ subcarrier spacings** (measured: ≤ 3.2×10⁻⁴ across the vectors). Both are ~10× below
the ~10⁻² demod tolerance for 16-QAM, so correction is effective. A larger NCO ROM (or phase
dithering) would push floor (2) down if ever needed — not required here.

**Preamble-peak recovery (gate):** after correction, re-running `corr_top_tern` on the corrected
signal must restore the matched-filter peak toward its CFO=0 value (the ternary correlator's
peak/median degrades with uncorrected CFO — §4).

### 2.1 `cfo_corrector` pipeline — cycle alignment (timing fix)

The single-cycle corrector missed 100 MHz on laptop P&R (−3.947 ns, fmax ~72 MHz): the path was
`waddr → distributed-RAM FIFO read (RAMS64E+MUXF7/F8, fanout ~1047) → saturating rotator (2 DSP)
→ output`, 13.894 ns, unpipelined. The FIFO is now a **simple-dual-port BRAM** (separate write/read
pointers, synchronous registered read + **BRAM output register** → 2-cycle read; `ram_style="block"`,
`shreg_extract="no"` so it is not pulled into LUTRAM/SRL) and the read→ROM→multiply→sum→saturate
cloud is split one register per stage (multiply gets input+output regs → DSP48 `MREG`/`PREG`).
**Values unchanged; output latency grows by the pipeline depth.** The NCO phase for an output sample
must meet that sample at the multiply, so the phase index computed at the address stage is pipelined
alongside the sample — the control is registered **twice** (S1,S2) to match the 2-cycle BRAM read:

| stage | reg | datapath | phase/control carried |
|---|---|---|---|
| S0 | — | `out_idx = scnt − DEPTH`; present read ptr; advance `phase_acc` (+=step if correcting; 0 at `fstart`) | `idx0 = phase_acc[31:24]`, `do_rot0` |
| S1 | `ram_q` | BRAM read (read-first → `x[out_idx]`) | `idx1 ← idx0`, `do_rot1`, `ov1 ← full` |
| S2 | `rd_data` | BRAM output register (sample now aligned with `idx2`) | `idx2 ← idx1`, `do_rot2`, `ov2` |
| S3 | `cos3/sin3`, `byp3` | ROM lookup `cos/sin = ROM[idx2]`; carry sample | `do_rot3`, `ov3` |
| S4 | `pII/pQQ/pQC/pIS` | four products `I·cos, Q·sin, Q·cos, I·sin` (DSP `MREG`) | `byp4`, `do_rot4`, `ov4` |
| S5 | `m_axis_tdata` | `(ΣI)>>>15`, `(ΣQ)>>>15` → `sat16`; mux bypass (`do_rot4?rot:byp4`) (DSP `PREG`/out reg) | `m_axis_tvalid ← ov4` |

So the sample at `out_idx` is rotated by `phase = (out_idx − fstart)·step` because `idx0` (from
`phase_acc` at S0 for `out_idx`) travels through S1/S2 to meet `x[out_idx]` (read at S2) and its
`cos/sin` at S3 — the phase origin stays pinned to `fstart` regardless of latency. Total output
latency = `DEPTH` (FIFO) **+ 5** (2-cycle read + ROM + mult + sum). `DEPTH=2048` still covers the
estimation latency (now ~1768 after the `cfo_cp_autocorr` pipeline §1.5) + the 5 stages. All
valid/tag regs reset; `tvalid` ignored in reset.

---

## 3. Fixed-point table (I verify these)

`SAMPLE_W=16`, `CP_LEN=32`, `M` symbols, `NSC=256`, `PHASE_W=16`, `NCO_W=32`, `COEFF_W=16`.

| stage | expression | format | width grows by |
|---|---|---|---|
| input sample | `x` (I,Q) | S16 ∈[−32768,32767] | — |
| product component | `xr·xr` etc. | **S32** — the corner `(−32768)²=+2³⁰` needs 32-bit signed (S31 max is 2³⁰−1), so **not S31** | — |
| conj product `p_i,p_q` | `xr·xr+xi·xi`, `xr·xi−xi·xr` | **S33** (two S32 components, |·|≤2³¹) | +1 |
| CP-window + M-symbol acc `R` | `Σ_{CP_LEN·M} p` | **S(33+⌈log₂(CP_LEN·M)⌉)** | +⌈log₂(CP_LEN·M)⌉ |
| → `ACC_W` | `33 + ⌈log₂(CP_LEN·M)⌉ + GUARD(1)` | M=1→39, **M=4→41**, M=8→42, M=16→43 | — |
| CORDIC input | `R[ACC_W−1 −: 32]` (top 32, arith slice = truncate) | S32 (angle-preserving) | −(ACC_W−32) |
| CORDIC internal | x/y pipes | S(32+2)=S34, z Q1.15 | +2 guard |
| `frac_phase` | `atan2·2¹⁵/π` | **S16 Q1.15** (`0x7FFF=+π`) | — |
| `step_word` | `frac_phase<<8` (sign-ext) | **S32** (2³²=2π) | +16−log₂NSC=+8 |
| `phase_acc` | `+=step` per sample | U32 (wraps) | — |
| sin/cos | ROM[acc[31:24]] | S16 Q1.15 (`0x7FFF=+1`) | — |
| rotator product | `I·cos` etc. | S32 | — |
| rotator sum | `I·cos+Q·sin` | S33 | +1 |
| rotator out | `sum >>> 15` → **saturate** to S16 | **S16** (saturate [−32768,32767]) | −15, trunc, clamp |

`ACC_W` chosen so the accumulator never overflows for full-scale S16 input over `CP_LEN·M`
terms (golden asserts `need_bits ≤ ACC_W`). Default build **M=4 → ACC_W=41** (int64 golden).

---

## 4. Conventions: index / warm-up / reset

- **Trigger / validity.** Estimation starts when `corr_top_tern` raises `lock` with a valid
  `m_start`. The estimate is valid once `M` data-symbol CPs after `m_start` have streamed in:
  first `frac_phase_valid` at sample `m_start + (2+M)·SYM_LEN + CORDIC_LATENCY(17)`.

- **Correction timing — policy (A): delay buffer, correct the WHOLE frame from its start.**
  The input stream is delayed through a FIFO while the estimate is computed; once `frac_phase`
  is ready, the NCO is `phase_reset` and run from the **buffered frame-start sample** (`m_start`),
  so **every sample of the frame is rotated against one phase origin** `θ[n]=2πε(n−m_start)/NSC`.
  - **Options rejected.** (B) *correct only post-estimate samples*: the preamble + first `M`
    symbols exit un-rotated while the rest are rotated → **two phase references inside one frame**.
    (C) *apply to the next frame*: uniform per-frame but assumes CFO is stationary frame-to-frame
    and adds a full frame of latency.
  - **Why (A) for ISAC RD.** Range-Doppler needs the entire frame coherent under a single CFO
    phase origin; a mid-frame reference discontinuity (B) corrupts the slow-time/Doppler phase,
    and (C)'s stationarity assumption fails under drift. (A) gives one clean origin per frame.
  - **Cost.** Delay = estimation latency `D_est = (2+M)·SYM_LEN + CORDIC_LAT + pipe`
    ≈ `6·288 + 17 + ~20 ≈ 1765` samples. FIFO depth rounded to **2048 × 32-bit** = 1 BRAM36
    (or 2 BRAM18) of 140 — negligible. Output lags input by `D_est`; `m_start`/`lock`/`ε` status
    is emitted alongside the corrected AXIS. Within a frame the NCO never reloads (one
    `phase_reset`+`load_step` at frame start, then free-run).
- **Reset.** All valid/tag/pipeline registers reset to 0 (CORDIC x/y/z/v pipes, NCO phase_acc
  and sin/cos pipes, rotator stage regs, estimator FSM). `phase_acc` clears on `phase_reset`.
- **tvalid during reset.** Samples presented while `aresetn=0` are ignored (accumulators held in
  reset); estimation restarts from the first `lock` after reset — same convention as
  `corr_top_tern` / `preamble_corr_tern`.
- **Index.** `base_j = m_start + (2+j)·SYM_LEN`; CP window `[base_j, base_j+CP_LEN)`, body partner
  `[base_j+NSC, base_j+NSC+CP_LEN)`. `m_start` is the frame (preamble) start from `corr_top_tern`
  (already `(peak−TAP_OFFSET) mod P`-corrected).

---

## 5. L-parameter extension (mark only — not built this block)

| block | L=1 (this spec) | L→N change |
|---|---|---|
| CP autocorr | 1 product/clock, scalar 32-tap accumulate | **moving-sum recurrence**: L products/clock + L-wide adder tree into the window acc |
| CORDIC | 1 instance, triggered once per estimate | unchanged (one estimate per frame, rate-independent) |
| NCO | 1 phase accumulate/clock | **parallel phase**: L phase sub-accumulators `acc+k·step` (k=0..L−1), L ROM lookups/clock |
| rotator | 1 complex mult/clock | L complex mults/clock (L lanes) |

Integer-CFO estimator (|ε|≥0.5) is a reserved sibling (preamble FFT-bin or pilot method),
attaches after fractional correction — not in this block.

---

## 6. DSP budget

Timing detection (`corr_top_tern`) uses **0 DSP**, so all **220 DSP48E1** are free.

| block | DSP48E1 (est.) | note |
|---|---:|---|
| CP autocorr complex_mult | **4** | S16×S16 ×4 (naive complex); 1 instance, L=1 |
| CORDIC atan2 | **0** | shift-add only |
| NCO phase gen | **0** | ROM + accumulator |
| rotator (complex_mult_iq_sat) | **4** | S16×S16 ×4 (saturating) |
| **total DSP** | **≈ 8** | ~3.6 % of 220 — trivial; room for M-wide or L>1 later |

BRAM: the policy-(A) delay FIFO = **2048 × 32-bit = 1 BRAM36** (of 140); the NCO sin/cos ROM and
sample shift absorb into LUTRAM. So ≈ **1 BRAM36, ~8 DSP** total for the whole CFO block.

---

## 7. Golden & gates (this turn → `cfo_golden.py`, `gen_cfo_vectors.py`)

- `cfo_golden.py` — bit-accurate **integer** model (no float in the datapath): conj-product
  accumulate (int64, forward convention) → top-32 slice → integer CORDIC (atan LUT copied from
  `cordic_atan2.v`) → `frac_phase` → `step_word=frac_phase<<8` → integer NCO (256-entry Q1.15 ROM
  copied from `nco_phase_gen.v`) → integer rotator (`>>>15` floor, 16-bit wrap). Float allowed
  ONLY to compute the reference angle for the accuracy check, never in the datapath.
- Vectors (`gen_cfo_vectors.py`, py_ofdm_sim): framed TX + injected CFO via
  `channel.apply_cfo(sig, ε·FS/NSC, FS)`: ε ∈ {0, ±0.05, ±0.2, ±0.45}, 2 (ε,D) timing-offset
  combos, AWGN 20/10 dB (ε=0.2); fixed seeds. `vectors/cfo_*.npz` + `manifest_cfo.json`
  (injected ε, expected `frac_phase`/`ε̂`, tolerance, sha256). `run_vectors.py --cfo` re-runs
  numpy-only on the laptop.
- Gates (`cfo_gates.py` on this machine; `run_vectors.py --cfo` = laptop numpy-only subset a/b/c+sha):
  (a) noiseless `|ε̂−ε| ≤` ~2 LSB (resolution-class); (b) AWGN `|ε̂−ε| ≤ 3·std` (§1.4); (c) timing
  survives CFO (`corr_top_tern` m_start still =D); (d) residual CFO after correction ≤ 1×10⁻³
  (NCO-ROM floor) AND corrected peak still locks; (e) real capture (ε≈0) → `ε̂≈0`, correction
  harmless; (f) the copied CORDIC + rotator arithmetic matches the MEYR golden CSVs
  (`p5_frac_cfo_golden.csv` CORDIC ≤64 LSB, `p5_rotator_golden.csv` rotator ≤1 LSB).
- **Finding (gate c):** the ternary `corr_top_tern` is CFO-robust — `m_start` stays =D and
  peak/median stays ~9 for the **full tested range ε ∈ [−0.45, +0.45]** (no ε broke timing).
  So the fractional estimator never has to rescue timing; its job is clean CFO removal for demod.

- **Real-capture `ε̂`: which frame occurrence (why the two gates differ), and the residual offset.**
  The real `framed_empty` capture is a genuine HW capture of ~4 frame repetitions
  (294 912 ≈ 3.97·P). The CP-autocorr estimate (M=4 symbols) at each occurrence `k`:

  | occurrence | absolute `fstart = 44097 + k·P` | `frac_phase` | `ε̂` | used by |
  |---|---|---:|---:|---|
  | k=0 | 44097  | −49  | **−0.00075** | **golden gate** `cfo_gates.py` (estimates at the within-period `m_start` directly) |
  | k=1 | 118401 | −103 | **−0.00157** | **RTL gate** `rtl_cfo_gates.py` / `sync_top_l1` (`fstart = m_start + P`) |
  | k=2 | 192705 | −87  | −0.00133 | — |
  | k=3 | 267009 | −97  | −0.00148 | — |

  The **RTL necessarily uses k=1**: `corr_top_tern`'s peak detector commits `m_start` at the
  period *boundary*, so the chain can only act on the frame in the *next* period (§2.1, scheduler
  `fstart = m_start + P`). The standalone golden gate `cfo_gates.py` has the whole signal in memory
  and estimates at k=0. Both are correct estimates, each from its own frame — hence −0.00075 vs
  −0.00157. **Note the four occurrences are all *negative* (−49/−103/−87/−97 LSB, mean ≈ −84 LSB
  ≈ −0.0013): this is a small *consistent* offset, not zero-mean noise.** The cause is **not yet
  identified** (candidates: a true sub-LSB residual CFO in the capture, LO/IQ imbalance, or a
  timing-offset-induced phase slope across the CP window) and it has **no functional impact** — at
  ≈ −1.3×10⁻³ subcarrier spacings it is ~1/8 of the ~10⁻² 16-QAM demod tolerance, and correction
  removes it. **To be re-confirmed with a live board capture** (vs this stored empty-frame file).
  (Synthetic `cfo_*` vectors are **per-period-tiled** → every occurrence is bit-identical, so
  k=0 ≡ k=1 and golden == RTL bit-exact; only the non-tiled *real* capture shows the spread/offset.)

---

## 8. L=2 sync chain (2 samples/clock) — `sync_top_l2`

L=2 doubles throughput: `corr_top_tern(L=2)` timing + the CFO estimate/correct at 2 samples/clock.
New files only (`cfo_cp_autocorr_l2.v`, `cfo_estimator_l2.v`, `cfo_corrector_l2.v`, `sync_top_l2.v`);
**`sync_top_l1` and all L=1 modules + `rtl_src/` are unmodified** (L=1 regression = `rtl_cfo_gates.py`
unchanged). AXIS is `{sample1,sample0}` per beat, lane0 = earlier sample (abs `scnt`), lane1 = later
(`scnt+1`). De-interleaved, the corrected output equals the L=1 `cfo_golden.correct_frame` stream
**sample-for-sample** (so `cfo_golden.py` stays the single reference; the gate interleaves lane0/lane1).

### 8.1 CP autocorrelation (2 products/clock) — `cfo_cp_autocorr_l2`
Two conj products per clock (lane0, lane1). **Parity-agnostic window detection** (no "window starts
on lane0" assumption — mirrors the `peak_detect_l2` lesson): each lane's absolute index is range-
checked against ALL M body-partner windows `[ws_j, ws_j+CP_LEN)`, `ws_j = fstart+(SKIP+j)·SYM_LEN+NSC`.

| `fstart` parity | window start `ws_j` parity | first in-window sample | lanes per window |
|---|---|---|---|
| even | even | lane0 of a beat | 16 beats × {lane0,lane1} = 32 |
| odd  | odd  | lane1 of the first beat | first beat lane1 only, then 15×2, last beat lane0 only = 32 |

Each lane feeds its own 4 DSP48 **MACCs** (8 total: `a_{rr,ii,ri,ir}{0,1}`), accumulate in the P-reg;
the 8 sub-accumulators combine **once** at emit: `r_i=(a_rr0+a_rr1)+(a_ii0+a_ii1)`,
`r_q=(a_ri0+a_ri1)−(a_ir0+a_ir1)`. A product counter emits `r_valid` when exactly `M·CP_LEN=128`
products have accumulated (windows are disjoint → total is exactly 128, no overshoot). **`R` is
bit-identical to the L=1 autocorr** (verified on all 11 vectors incl. odd `fstart` 74441/79307).

### 8.2 Estimate (shared with L=1)
Per-frame, once: top-32 slice → `cordic_atan2` (unmodified `rtl_src/`) → `frac_phase` →
`step_word=frac_phase<<8`. `cfo_estimator_l2` = `cfo_estimator` with the L=2 autocorr front-end;
`frac_phase`/`step_word` bit-identical to L=1.

### 8.3 Correction (2 lanes) — `cfo_corrector_l2`
Phase accumulator advances **2·step/clock**; `lane1 phase = lane0 phase + step`. Two NCO ROM
lookups + two saturating rotators; delay FIFO is **64-bit** wide (BRAM, 2-cycle read, DEPTH beats).
The frame origin (phase 0 at `fstart`) lands on lane0 (even `fstart`) or lane1 (odd `fstart`) — both
handled. Per-beat `phase_acc` = lane0 phase; update:

| case | condition | lane0 phase | lane1 phase | `phase_acc` next |
|---|---|---|---|---|
| start_even | `out_idx0 == fstart` | 0 (rotate) | `step` | `2·step` |
| start_odd  | `out_idx1 == fstart`, `out_idx0 = fstart−1` | — (bypass) | **0** (rotate) | `step` |
| steady     | `correcting` | `phase_acc` | `phase_acc+step` | `phase_acc + 2·step` |
| pre-frame  | `out_idx < fstart` | bypass | bypass | 0 |

This yields `phase = (out_idx − fstart)·step` for every rotated sample regardless of parity (checked
against golden for D=137/5003 → odd `fstart`). Pipeline mirrors L=1 corrector stage-for-stage, doubled
per lane (FIFO delay + 5 stages). Samples before `fstart` pass through exactly.

### 8.4 Conventions / budget
Scheduler, warm-up (`fstart = m_start + P`, frame in the period after the boundary lock), reset, and
tvalid-in-reset are identical to L=1 (§2.1/§4). All valid/tag regs reset; `tready` held high.
**DSP** ≈ 16 (autocorr 8 + rotator 2×4) + CORDIC/NCO 0. **BRAM**: 64-bit delay FIFO (~1 RAMB36) +
the beat delay line in the autocorr. Functional only (Verilator); LUT/FF/DSP/BRAM and fmax pending
laptop OOC P&R.

### 8.5 Verilator gates (`rtl_cfo_l2_gates.py`, output-ports only, FULL length) — ALL PASS
11 CFO vectors + 8 existing + real capture: `frac_phase`, `m_start`/`lock` **identical to L=1**, and
the **de-interleaved corrected samples bit-exact to `cfo_golden.correct_frame`**; forced full-scale
saturation on both lanes (clamps, no wrap); 6 random-init seeds invariant; mid-stream reset → re-lock
+ re-estimate; **2.000 samples/clock**, `tready` steady. **L=1 regression** (`rtl_cfo_gates.py`)
unchanged — all pass.
