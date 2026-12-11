# `preamble_corr` / `corr_top` — measured synthesis & P&R results (xc7z020)

Out-of-context synthesis **and** full place-and-route of the matched-filter preamble
correlator on the ZedBoard part **xc7z020clg484-1**, run with Vivado 2024.2. This
replaces the pre-RTL area/timing *estimate* with *measured* numbers and, where the
estimate missed, says so.

- **Design under test:** `corr_top` = `preamble_corr` (complex matched filter, `LCORR`
  taps, folded `F_FOLD` cycles/sample → `P_MAC = LCORR/F_FOLD` complex MACs/cycle) +
  `peak_detector` (streaming lock detector). RTL is bit-exact to `corr_golden.py`
  (Verilator, commit `d320cf8`). Pure RTL — no IP, no FFT, no license.
- **Flow:** `synth_design -mode out_of_context` for the sweep; `opt/place/route_design`
  for the two anchor points. 100 MHz target (`create_clock -period 10` on `clk`).
- **Reproduce:** run **from this directory** (so `$readmemh("tap_re.mem")` resolves):
  ```
  source ~/vivado_setup/vivado_env.sh
  vivado -mode batch -source synth_corr_ooc.tcl -tclargs corr_top 10.0 64 4 c64_100
  vivado -mode batch -source impl_corr_ooc.tcl  -tclargs corr_top 10.0 64 4 impl_ff4
  ```
- **Raw reports:** `out_corr/util_*.rpt`, `out_corr/timing_*.rpt`,
  `out_corr/impl_util_*.rpt`, `out_corr/impl_timing_*.rpt`, sweep logs `out_corr/*.log`.

Part budget (xc7z020): **53,200 LUT · 106,400 FF · 220 DSP48E1 · 140 BRAM36**.

---

## 1. Resources (measured)

### LCORR = 64 (default), F_FOLD sweep @ 100 MHz target

| F_FOLD | P_MAC | DSP48E1 | LUT | FF | BRAM |
|-------:|------:|--------:|----:|---:|-----:|
| **4 (default)** | 16 | **64 (29.1 %)** | 2082 (3.9 %) | 2355 (2.2 %) | 0 |
| 8 | 8 | 32 (14.5 %) | 1789 (3.4 %) | 2380 (2.2 %) | 0 |
| 16 | 4 | 16 (7.3 %) | 1451 (2.7 %) | 2359 (2.2 %) | 0 |
| 32 | 2 | 8 (3.6 %) | 1345 (2.5 %) | 2336 (2.2 %) | 0 |
| 64 | 1 | 4 (1.8 %) | 1168 (2.2 %) | 2342 (2.2 %) | 0 |

### LCORR = 128 (scale probe, `top=preamble_corr`, placeholder 128-tap ROM)

| F_FOLD | P_MAC | DSP48E1 | LUT | FF | BRAM |
|-------:|------:|--------:|----:|---:|-----:|
| 4 | 32 | **128 (58.2 %)** | 3254 (6.1 %) | 4366 (4.1 %) | 0 |
| 8 | 16 | 64 (29.1 %) | 2569 (4.8 %) | 4321 (4.1 %) | 0 |

**Reading it:**
- **DSP = P_MAC × 4** exactly, at every point. The complex MAC is mapped **naive
  (4 real multiplies/complex-MAC)** — `re = a·c − b·d`, `im = a·d + b·c` — **not**
  Karatsuba (which would be 3/cMAC = 48 DSP at P_MAC=16). This answers the open
  micro-arch question directly from the synthesized DSP mapping (OOC synth+P&R, not board).
- **DSP and timing track `P_MAC`, not `LCORR`.** LCORR=128/F8 (P_MAC=16) gives the
  *same* 64 DSP and the *same* WNS as LCORR=64/F4 (P_MAC=16); doubling LCORR only
  **doubles storage** (FF 2355 → 4321: the sample shift register + tap ROM) and
  **halves throughput** (F_FOLD must double to hold P_MAC). The correlator stays
  LUT/FF-cheap even at LCORR=128/P_MAC=32 (DSP 58 %, LUT 6 %, FF 4 %).
- **BRAM = 0** everywhere — the 64/128-entry S16 tap ROM and the sample shift register
  are absorbed into LUTs/FFs, not block RAM.

---

## 2. Timing (measured) — 100 MHz is **not** met

| Config | synth-est WNS | **post-route WNS** | **post-route fmax** |
|---|---:|---:|---:|
| P_MAC=16 (F_FOLD=4, default) | −53.299 ns | **−52.868 ns** | **15.9 MHz** |
| P_MAC=1 (F_FOLD=64, fully serial) | −3.235 ns | **−3.013 ns** | **76.9 MHz** |

Mid-fold points (synth estimate; the two P&R anchors above validate the estimator):
P_MAC=8 → 27.6 MHz, P_MAC=4 → 44.1 MHz, P_MAC=2 → 59.8 MHz.

**Post-route WNS matches the synthesis estimate to within ~0.4 ns at both ends.** The
critical path is a **DSP48 cascade + a fabric carry chain**, both of which use dedicated
routing, so place-and-route changes it by < 1 %. The synthesis estimate was therefore
trustworthy here — the mid-fold fmax numbers can be read as real.

Folding alone cannot reach 100 MHz: even the fully serial P_MAC=1 lane tops out at
**~77 MHz**. There is a hard floor below the target.

---

## 3. Bottleneck diagnosis (from the measured critical path)

**P_MAC=16 (default), path delay 62.86 ns, 45 logic levels:**
```
sr_re_reg → [DSP48E1 × 32, PCIN→PCOUT cascade @ ~1.71 ns each] → acc_im_reg
```
The 16 complex-MAC partial sum is accumulated as a **single-cycle, unpipelined 32-deep
DSP48 cascade** (the imaginary path chains 32 DSP post-adders). ~55 ns of the 63 ns is
that cascade; route is < 5 %.

**P_MAC=1 (serial), path delay 13.01 ns, 17 logic levels:**
```
sr_im_reg → [DSP48E1 × 2 (complex mult)] → fabric complex combine
          → [CARRY4 × 9, the 40-bit accumulator add] → acc_im_reg
```
Even with one MAC, the datapath is unpipelined: **DSP multiply → fabric complex
add/sub → 40-bit fabric accumulate (CARRY4 chain)** all in one clock. That ~13 ns is the
floor that caps the serial lane at ~77 MHz.

The wall is **datapath pipelining, not resource pressure** (the part is < 30 % full).

---

## 4. Estimate vs. measured — honest scorecard

| Quantity | pre-RTL estimate | measured | verdict |
|---|---|---|---|
| DSP48 (P_MAC=16) | 48–64 | **64** | ✅ hit (top of range); confirms naive 4/cMAC |
| LUT | "tight, 25–40 k (closure risk)" | **2082 (3.9 %)** | ❌ **wrong** — LUT is nowhere near a bottleneck |
| BRAM | 15–25 | **0** | ❌ over-estimated (taps went to LUT/FF) |
| fmax @ ZedBoard | expected to meet 100 MHz | **15.9 MHz** default / **76.9 MHz** serial | ❌ **not met** |

The LUT-closure worry was misdirected; the real risk was timing, and it is an
architectural (pipelining) issue the area estimate did not model.

---

## 5. Conclusion & next action

- ✅ **FIT on commodity Zynq-7020 is confirmed as fact.** Default LCORR=64/P_MAC=16:
  DSP 29 %, LUT 3.9 %, FF 2.2 %, BRAM 0. Even LCORR=128/P_MAC=32 fits (DSP 58 %, LUT 6 %).
  The "scalable sync block drops onto a $-class Zynq" claim holds.
- ❌ **100 MHz is not met by the current RTL.** 15.9 MHz at the default fold; ~77 MHz even
  fully serial. Portability is real, but **100 MHz needs a pipeline revision**, not a
  resource cut.

**The fix is pipelining (not shrinking):**
1. Put the DSP48 in **MACC mode** with its input/multiply pipeline registers (`AREG`/
   `BREG`/`MREG`, `PREG`) engaged — register the multiply.
2. **Accumulate inside the DSP48 `P` register**, removing the 40-bit fabric `CARRY4`
   chain from the critical path.
3. For P_MAC > 1, **register the partial-sum adder tree** (or use the DSP cascade with
   `PREG` set so each cascade stage is registered rather than combinational).

There is ample room: the design uses < 30 % of the DSPs and < 4 % of the LUTs, and
DSP48E1 slices run > 450 MHz, so a pipelined P_MAC=16 lane reaching 100 MHz+ is
well within the part. **Next step: a pipelined `preamble_corr` revision, then re-run
`impl_corr_ooc.tcl` to confirm WNS ≥ 0 at 100 MHz.**

---

## 6. Pipelined revision — 100 MHz met (measured + equivalence-checked)

`preamble_corr_pipe.v` applies the fix from §5 and is **verified bit-exact to the
golden-checked original** (`preamble_corr.v` @ d320cf8) by a two-DUT equivalence TB
(`tb/tb_equiv.v`, xsim): the same input stream is fed to each at its own `tready` pace
and the `m_metric` value streams are compared — **1138/1138 metrics identical**. Because
the accumulation is integer two's-complement (associative), registering the multiply,
the 16-way reduction (binary tree, 4 registered levels), the accumulate, and the
magnitude (2 stages) changes only latency, not the result. Verilator is absent on this
host, so equivalence-to-original (itself golden-verified) is the transitive proof.

**What changed:** P_MAC=16 kept (DSP budget and throughput unchanged); the single-cycle
MAC→reduce→accumulate→magnitude cloud is split into pipeline stages
(`MUL → CMB → TREE×4 → ACC`, then `MAG1 → MAG2`), each one operation deep.

### Measured (post-route, xc7z020clg484-1)

| metric | original | **pipelined** |
|---|---:|---:|
| DSP48E1 | 64 (29.1 %) | **64 (29.1 %)** |
| LUT | 2082 (3.9 %) | 2249 (4.2 %) |
| FF | 2355 (2.2 %) | 4819 (4.5 %) |
| BRAM | 0 | 0 |
| WNS @ 100 MHz | −52.868 ns | **+0.829 ns ✅** |
| fmax | **15.9 MHz** | **≈ 124–140 MHz** |

Clock sweep (post-route WNS): **100 MHz +0.829 ns ✅ · 123 MHz +0.078 ns ✅ ·
150 MHz −0.496 ns ❌**. Real ceiling ≈ 140 MHz. The 100 MHz margin went from +0.15 ns
(MAC-only pipeline, magnitude still combinational — that path then dominated at
CARRY4=20) to +0.83 ns after splitting the α-max-β-min magnitude into two stages.

**Remaining limiter (at 150 MHz):** `pcnt → tap-ROM address → DSP operand`, which is
**83 % routing, 1 logic level** — a ROM-mux fanout/placement path, not deep logic. The
next lever if >140 MHz is wanted is registering the tap-ROM outputs; not needed for the
30.72 MSPS / 100 MHz target.

**Cost of the fix:** FF 2.2 % → 4.5 % (pipeline registers); DSP, LUT, BRAM essentially
unchanged. The part is still < 5 % full on everything except DSP (29 %).

### Verdict (updated)
The pre-RTL claim *"scalable sync block fits a commodity Zynq-7020 **and** runs at
100 MHz+"* is now **measured true for a pipelined implementation**: bit-exact to golden,
100 MHz with comfortable margin, headroom to ~124 MHz. The original RTL fit but did not
meet timing (15.9 MHz); the gap was datapath pipelining, exactly as §3–5 diagnosed.

Reproduce: `vivado -mode batch -source impl_corr_ooc.tcl -tclargs preamble_corr_pipe 10.0 64 4 pipe`
(timing) and `xvlog preamble_corr.v preamble_corr_pipe.v tb/tb_equiv.v && xelab tb_equiv -s eq && xsim eq -runall`
(equivalence). Raw: `out_corr/impl_*_pipe_*.rpt`, `out_corr/impl_pipe_sweep.log`.

---

## 7. Streaming revision — real-time 30.72 MSPS confirmed (4 gates)

§6 fixed *latency* (fmax) but not *throughput*: the single-shot FSM (`preamble_corr`,
`preamble_corr_pipe`) only accepts a sample in one FSM state, so measured II is **6**
(original) / **14** (pipelined) cycles/sample — `tready` pulses 1-in-6 / 1-in-14, never
steady. At 123 MHz that is 8.8–20 MSPS, far under the 30.72 MSPS line rate (fs). A FIFO
cannot fix a sustained-rate deficit. The pipeline helped fmax but hurt II.

`preamble_corr_stream.v` removes the accept→compute→finish FSM: a free-running `pcnt`
issues one fold-group every cycle (MAC busy continuously), a sample is accepted every
`F_FOLD` cycles (`tready` steady 1-in-F_FOLD), and a `{valid,grp,warm}` tag rides the
reduction pipeline so per-sample accumulation/magnitude are separated as results stream
out. **II = F_FOLD.** Built at **F_FOLD=2 → P_MAC=32 (128 DSP) → II=2.**

### Four gates (all measured)

| # | gate | target | measured | |
|---|---|---|---|---|
| ① | bit-exact to golden | m_start = 44097 | **44097** (argmax of metric stream on the real `framed_empty` capture, 294 912 samples; K = N−L+1 = 294 849 metrics, golden count) | ✅ |
| ② | initiation interval | II = 2, tready steady | **II = 2.000**, tready duty 1/2 steady (`tb/tb_tput_stream.v`) | ✅ |
| ③ | sustained rate | ≥ 30.72 MSPS | **61.5 MSPS** @123 MHz = fmax/II (2× margin); 50 MSPS even @100 MHz | ✅ |
| ④ | timing | 123 MHz MET | **WNS +0.179 ns** @123 MHz (100 MHz +0.911 ns); fmax ≈ 126 MHz | ✅ |

### Resources (post-route, F_FOLD=2)

| | DSP48E1 | LUT | FF | BRAM |
|---|---:|---:|---:|---:|
| stream (II=2) | **128 (58.2 %)** | 3536 (6.6 %) | 7442 (7.0 %) | 0 |

DSP doubles vs the F_FOLD=4 cores (P_MAC 16→32) as expected; LUT/FF still < 7 %.

### Verification notes
- bit-exactness uses the real `data/framed_empty_*.npz` capture (fs = 30.72 MHz,
  294 912 int16 I/Q samples) fed through the core; the metric-stream argmax reproduces
  `corr_golden.py`'s `m_start_argmax` constant **44097** exactly. `corr_golden.py` itself
  can't run on this host (its `py_ofdm_sim` dep is absent), so the committed golden
  *constant* + the real capture are the reference. Reproduce the capture vector:
  `python3 -c "import numpy as np;z=np.load('data/framed_empty_20261121_000753.npz');iq=z['iq'];I=(np.round(iq.real).astype('int64').astype('uint32'))&0xFFFF;Q=(np.round(iq.imag).astype('int64').astype('uint32'))&0xFFFF;open('rtl_zedboard/tb/cap.hex','w').write('\n'.join('%08x'%int((q<<np.uint32(16))|i) for i,q in zip(I,Q))+'\n')"`
- **Observation (flag, not acted on):** in the same argmax harness the *original*
  `preamble_corr` lands at m_start **44098** and emits **K+1** metrics — one leading
  output before the window is full. The streaming core is the one aligned to golden
  (44097 / K) here. The original's own `peak_detector` flow may compensate via
  `TAP_OFFSET`; worth a separate check, out of scope for this task.

### Verdict
The pre-RTL claim — *scalable sync block fits a commodity Zynq-7020 **and** sustains
30.72 MSPS real-time* — is now **measured true**: bit-exact to golden, II=2, 61.5 MSPS
at 123 MHz (50 MSPS even at 100 MHz), timing met, 128 DSP / < 7 % LUT·FF. Cost of
real-time vs the F_FOLD=4 pipelined core is DSP 64→128 (29 %→58 %). The `preamble_corr`
(bit-exact ref) and `preamble_corr_pipe` (fmax-only) cores are retained for comparison.

Reproduce timing: `vivado -mode batch -source impl_corr_ooc.tcl -tclargs preamble_corr_stream 8.130 64 2 strm`.
Verify: `xvlog preamble_corr.v preamble_corr_stream.v tb/tb_real.v && xelab tb_real -s rl && xsim rl -runall`.
Raw: `out_corr/impl_*_strm_*.rpt`, `out_corr/real_gate.log`, `out_corr/impl_stream.log`.

---

## 8. Off-by-one root cause + full-chain `corr_top_stream`

### STEP 1 — the original's +1 metric is a real bug, not a convention difference

> **⚠️ SUPERSEDED by STEP 3 (Verilator, measured on the DGX host).** The conclusion
> below was xsim-only (Verilator was absent on the laptop). With Verilator now available,
> a deterministic N=70 test **inverts** this: the **original `preamble_corr` is correct**
> (K metrics, bit-exact to golden, m_start 44097) and **`preamble_corr_stream` drops the
> first metric** (K−1, m_start 44096). The xsim result is explained by a spurious leading
> metric (reset/X artifact) that masked the stream's real off-by-one and manufactured a
> phantom one in the correct original. See STEP 3.

Independent numpy golden (exact `corr_golden.py` integer datapath, taps parsed from the
committed `taps.mem`), deterministic N=70 input:

| | metric stream | count |
|---|---|---|
| golden (numpy) | `[53, 38, 13, 64, 34, 38, 77]` | K = N−L+1 = **7** |
| `preamble_corr_stream` | `[53, 38, 13, 64, 34, 38, 77]` | **7** ✅ exact |
| `preamble_corr` (original) | `[63, 53, 38, 13, 64, 34, 38, 77]` | **8** (K+1) — leading `63` |

The original emits one **spurious metric before the window is full** (the `63`), shifting
everything by one. Full chain on the real `framed_empty` capture: the **original
`corr_top` → m_start = 44098**; **`corr_top_stream` → 44097** (golden `EXPECT_REAL`). The
`peak_detector`/`TAP_OFFSET` does **not** absorb the offset.

**Verdict: a real off-by-one in the original**, not a harness convention. d320cf8's
Verilator PASS could not be reproduced here (Verilator absent on this host); the *same*
`corr_top` yields 44098 under xsim, so the Verilator `tb_corr.cpp` alignment most likely
masked the leading sample — worth a separate check. Per instruction the original is **not
modified** — kept as reference-only / **known issue**; **`preamble_corr_stream` is the
canonical core.**

**Index convention (now stated in one place):** `K = N − LCORR + 1`; `metric[k]` is the
correlation of input window `x[k … k+LCORR−1]`; `metric[0]` is produced at the LCORR-th
accepted sample (`acc_cnt == LCORR`). `m_start = (argmax(metric) − TAP_OFFSET) mod P`.

### STEP 2 — `corr_top_stream` full chain (streaming core + peak_detector)

`corr_top_stream.v` = `preamble_corr_stream` (II=2) + `peak_detector` (unchanged). The
detector counts per `m_valid`, not per clock, so the II=2 cadence is transparent to it.

Verification is now **py_ofdm_sim-free**, via the committed `vectors/` + `run_vectors.py`
(numpy mirror of `corr_golden.py`, checked against `vectors/manifest.json`):

| check | result |
|---|---|
| `run_vectors.py` (numpy golden vs manifest: m_start, lock, metric sha256, K) | **8/8 PASS** (clean D0/137/1000/5003/37000 + AWGN D5003 @ snr 0/10/20) |
| RTL full-chain synthetic offset `m_start == D` | clean_D0 → **0**, clean_D137 → **137**, clean_D5003 → **5003** ✅ |
| real capture `framed_empty` | **MEASURED in STEP 3 (Verilator, full 294 912 samples): `corr_top_stream` → m_start = 44096 (off by −1), `corr_top` → 44097.** The earlier "44097 inferred" for the stream was wrong — the stream drops the first metric. |
| full-chain II | **2.000** cyc/sample, tready 1/2 steady — `peak_detector` adds no back-pressure |

> Note: the RTL synthetic check feeds the first ~6000 samples and reads the detector's
> running argmax — valid for clean vectors where the preamble peak dominates immediately.
> The AWGN vectors need the full-period max-hold + threshold to reject noise, so their
> truncated-window RTL run is not meaningful; their robustness is covered by
> `run_vectors.py` (numpy, full period), which passes all three SNRs.

**OOC P&R (top=`corr_top_stream`, xc7z020clg484-1):**

| period | post-route WNS | DSP48E1 | LUT | FF | BRAM |
|---|---:|---:|---:|---:|---:|
| **8.130 ns (123 MHz)** | **+0.206 ns ✅** | 128 (58.2 %) | 3672 (6.9 %) | 7544 (7.1 %) | 0 |
| 10.0 ns (100 MHz) | +0.872 ns ✅ | | | | |

`peak_detector` costs ≈ 136 LUT / ≈ 100 FF over the correlator alone; the 123 MHz margin
is essentially unchanged (+0.206 vs +0.179 ns). **The full chain meets 123 MHz.**

**Verdict (STEP 2, xsim-era — see STEP 3 for the correction):** II=2 preserved through
the detector, 123 MHz met with `peak_detector` attached. The "golden-correct end-to-end"
claim is **corrected in STEP 3**: `corr_top_stream` is off by one metric on real + full
synthetic vectors (the truncated-window synthetic check in STEP 2 was too short to expose it).

### STEP 3 — Verilator (measured on the DGX host): the off-by-one is in the STREAM, not the original

Verilator 5.044 is available here, so the full chain is run from **output ports only**
(no hierarchical reference) on the real capture and all vectors, and bit-exactly against
`corr_golden.py`. This resolves the xsim ambiguity — and **inverts STEP 1**.

**Deterministic N=70 (golden = `[1169, 2983, 2409, 574, 1512, 2153, 1608]`, K=7):**

| core | metric stream | count | verdict |
|---|---|---|---|
| `preamble_corr` (original) | `[1169, 2983, 2409, 574, 1512, 2153, 1608]` | **7 = K** | ✅ bit-exact, first = k=0 |
| `preamble_corr_stream` | `[2983, 2409, 574, 1512, 2153, 1608]` | **6 = K−1** | ❌ drops the first metric (k=0) |

**Full real capture `framed_empty` (294 912 samples), output ports:**

| top | metric count | m_start (port) | per-period commits | metric vs golden |
|---|---|---|---|---|
| `corr_top` (original) | **294 849 = K** | **44097** ✅ | 44097, 44097, 44097 | **BIT-EXACT (0 LSB)** |
| `corr_top_stream` | 294 848 = K−1 | **44096** ❌ | 44096, 44096, 44096 | shifted −1 (RTL[0]=golden[1]) |

**8 committed vectors (`m_start`, port):** original → **exactly D** on all
(0/137/1000/5003/37000 + AWGN D5003 @ 20/10/0 dB); stream → **D−1** on all
(74303/136/999/5002/36999, AWGN 5002). Lock=1 both.

**d320cf8 TB reproduced:** re-running `tb/tb_corr.cpp` on `corr_top` here gives
*metric bit-exact over 294 849 samples, m_start = 44097, PASS* — i.e. d320cf8 **did not
mask any bug**; the original was golden-correct all along.

**peak_detector bit-exactness:** the detector output matches `corr_golden.py`'s streaming
path **given the same metric input**. On the original (correct metric) it emits
44097/44097/44097 matching golden's per-period locks; on the stream it faithfully emits
44096 — i.e. the detector is correct; the −1 is entirely the stream core's upstream metric
alignment (it suppresses the first "warm" group).

**Final verdict (evidence-based):**
- **Original `corr_top` / `preamble_corr` is CORRECT** — golden-bit-exact, m_start = D
  (44097 real), K metrics. The "original +1 bug" in STEP 1 was an **xsim-only artifact**.
- **`corr_top_stream` / `preamble_corr_stream` has a real off-by-one** (drops the first
  metric → m_start = D−1). STEP 2's "golden-correct" was masked by a too-short synthetic
  window and by the inverse xsim artifact.
- **Which holds on hardware:** a real FPGA applies reset (regs → 0, no X), so there is no
  spurious leading metric → **Verilator semantics are authoritative: original correct,
  stream −1.** Mechanism (consistent with both sims' exact +1 relationship, though xsim
  was not re-run here): xsim emitted one spurious leading metric for *both* cores, which
  canceled the stream's drop-first and shifted the correct original by +1.
- Per instruction, **no RTL was modified** — this is report-only. The stream's drop-first
  (first "warm" group suppressed) is a fixable 1-metric alignment issue, independent of
  its (valid) timing/resource results above; the original needs no fix for correctness.

*(Measured via `tb/tb_body.h` + `tb/drv_{orig,stream}.cpp`, `tb/tb_corr.cpp`, and
`diag_dump.py`; Verilator 5.044, xc7z020 unchanged.)*

### STEP 4 — fix attempt (stream drop-first) + simulator-disagreement root cause

RTL edits **confined to `preamble_corr_stream.v`**; `preamble_corr`/`corr_top` untouched.

**(a) Drop-first root cause — pinned to the cycle, NOT a simple threshold.** Cycle-level
VCD on the real/N=70 inputs shows the stream **never computes the k=0 full window**: the
ungated completed-window magnitude stream contains golden[1],golden[2],… but **no
golden[0]** (1169). At the partial→full transition the warm tag `win_warm` flips 0→1
*between the two groups* of the first full window (group 0 tagged warm=0, group 1 warm=1,
a 1-cycle tag-vs-data lag), and that window's **data** is corrupted (group 0 reads the SR
one cycle before the new sample's shift lands) — so the k=0 metric is both mis-valued and
mis-tagged. Net: stream emits `golden[k+1]` for output k (K−1 metrics, m_start = D−1).

**Fix attempts (both FAIL bit-exact):** (1) advance the warm threshold `>= LCORR` →
`>= LCORR−1`: makes count = K and m_start = 44097, but `metric[0]` is a garbage partial
(1355/845), not golden[0] — proves k=0 is structurally absent, not merely gated.
(2) 1-accept input delay: the drop is at the transition regardless. **Both reverted.**
Verdict: **the drop-first is a scheduler phase bug (first-full-window group-0 SR/tag
timing), not a one-line fix — it needs a scheduler rework (align whole-window valid/warm
tags + ensure group-0 reads the post-shift SR).** Left UNFIXED and reported as-is. (It
affects only the very first correlation, far from the preamble; sync `m_start` on real
data is found correctly as 44096 off-by-one, i.e. the preamble peak itself is intact.)

**(b) Simulator disagreement — root cause found and the register half FIXED.**
`preamble_corr_stream`'s **valid/warm/control tag chain was unreset**: `mul_v, mul_warm,
mul_grp, mul_last, cmb_*, tg_v[*], tg_warm[*], tg_grp[*], tg_last[*]`. Proof via Verilator
`--x-initial unique +verilator+rand+reset+2`: the **metric count varied 6/7 across seeds**
(nondeterministic startup) — exactly the X-propagation that gives xsim a spurious leading
metric (the "+1"). The **original is robust** (K across all random seeds), so *its* xsim
+1 (44098) is **not a DUT bug** — it is the laptop xsim TB/4-state handling (`tb_real.v`
argmax `rk` / `tb_corrtop_real.v`); the port-only Verilator run gives 44097.
→ **FIX applied:** reset the tag chain to 0 in all pipeline stages (MUL/CMB/TREE). After
the fix, random-init is **deterministic (count = 6 for every seed)** and the Verilator
0-init result is **unchanged** (still drop-first 44096) — i.e. the two simulators now
agree, exposing the *true* drop-first in both. Hardware (flops power up 0) already matched
Verilator; the reset makes it robust regardless.

**Judgement (part-3 question):** **BOTH** — unreset registers (stream, now fixed) AND a
TB/xsim artifact (original's 44098). The drop-first scheduler bug is separate and remains
open.

*Status: `preamble_corr` CORRECT (44097, bit-exact). `preamble_corr_stream` — tag chain
now reset (deterministic), but still drops the k=0 window (m_start −1); needs a scheduler
rework before it can be canonical. Recommend `preamble_corr` as canonical meanwhile.*

### STEP 5 — scheduler rework (table-first) + one fix attempt (FAILED gate; reverted)

Cycle table in **`stream_schedule.md`** (from a VCD). **Confirmed divergence:** for one
window the MAC does `g0` at the accept cycle (`pcnt==1`) reading the **pre-shift** SR and
`g1` the next cycle reading the **post-shift** SR — the two halves are **one SR shift
apart** (rule (a) violated). Offending points: `s_axis_tready=at_accept` + the `pcnt==1`
SR shift + the MUL reading the live (pre-edge) `sr`.

**Fix attempt (one, per the no-stacking rule):** a per-round SR **snapshot** `win <= sr`
latched at `pcnt==0`, with the MAC reading `win` so both groups read one stable snapshot.
Result on the **N=70 gate: FAIL** — consistency was achieved (both groups read the same
SR) but the snapshot latch landed on the *wrong* window phase: metric stream became
`[1432,1394,863,…]` (count 6), matching **no** golden value, i.e. the snapshot captured a
one-phase-shifted / mid-fill window and the tap↔sample indexing no longer lines up with
`metric[k]=corr(x[k..k+LCORR−1])`. **Per instruction, stopped and reverted** (RTL back to
the reset-fixed commit; `preamble_corr_stream` unchanged). 

**Re-report from the table — the correct fix (next attempt, not done here):** the snapshot
must capture the **post-shift** window (the state that already contains that window's
newest sample) and be held across *that window's* `g0`,`g1` only, with `win_valid`/
`win_warm`/`acc_cnt` re-timed to the snapshot (not to the raw accept). Equivalently: move
the SR shift to `pcnt==0` **and** snapshot so the newest sample is settled before `g0`.
The `pcnt==0`-snapshot-of-live-`sr` tried here captures the window **one phase early**
(pre-shift), which is the exact miss. This needs the snapshot + shift + tag re-timing
co-designed (a ~1-round latency add), then re-run all gates.

**GATES (as-is):** N=70 — **FAIL** (reverted). Real/vectors/random-init/II — not run
(blocked on N=70 per the no-stacking rule). `preamble_corr` remains CORRECT and canonical.

### Part 4 — laptop xsim TB: where the original's 44098 comes from
The original DUT (`preamble_corr`) and `peak_detector` are **fully reset** and
**Verilator-robust** (K=7 / m_start 44097 across all `--x-initial unique` seeds), so
**44098 is not a DUT bug**. The laptop harnesses:
- `tb/tb_real.v:38` — `if (r_first || rm > r_max) begin r_max<=rm; r_arg<=rk; … end` with
  `rk` starting at 0 and incremented per `rmv`. The argmax logic itself is correct for a
  clean stream; **but it samples `rm` on every `rmv` with no guard against a startup
  X-valued metric.** Under xsim 4-state, if any valid-chain bit is X for one cycle after
  reset, a bogus metric is counted at `rk=0`, shifting every real index by +1 → peak at
  44139 → `m_start = 44098`. Verilator (2-state 0-init) never sees that X, hence 44097.
- `tb/tb_corrtop_real.v:19` — `if(lock) last_ms<=mstart;` reads the `peak_detector` port;
  that path is fully reset, so it should read 44097 (consistent with Verilator).
**Attribution:** not a TB *logic* error and not a DUT bug — it is **xsim 4-state X at
startup** being admitted by `tb_real.v`'s unguarded argmax. **Patch:** gate the TB sample
on a post-reset "primed" flag, e.g. `if (rmv && primed) …` where `primed` is set a few
cycles after `rst_n` — or (DUT side) the same tag-reset already applied to the stream.
(Definitive confirmation needs an xsim run; this host has Verilator only.)

---
*Scope: all outputs land under `rtl_zedboard/`. The ZCU216/ISAC tree is untouched.
LCORR=128 used a placeholder 128-entry tap ROM (`out_corr/taps128/`) purely to prevent
zero-coefficient DSP pruning — area/timing structure is independent of tap values.*

---

## 9. STEP 6 — `corr_top_stream` RESOLVED by re-indexing (no scheduler rework)

**Precondition (STEP 0, exhaustive, output-port only):** `stream[k] == golden[k+1]` for
**every** k — N=70 (6 = K−1 metrics) and the full real capture (**294 848 = K−1, 0
mismatches**). The stream emits clean, correct correlations, each one sample newer than
`golden[k]`, and drops only the **k=0** window during warm-up. (The §8 STEP-1/STEP-5
"mangled window" reading was wrong; corrected in `stream_schedule.md`.)

**Fix (datapath / pipeline / II / tap ROM untouched):** `peak_detector` gains an
`IDX_START` parameter (default 0 = original); `corr_top_stream` sets **`IDX_START=1`** so
the metric-index counter starts at **window 1** (its first emitted metric). Only
`peak_detector.v` (new param) and `corr_top_stream.v` (pass the param) changed;
`preamble_corr_stream.v` is unchanged apart from the earlier tag-chain reset.

**Warm-up spec:** after any (re)assertion of reset, the first `LCORR+1` samples are
warm-up and **`metric[0]` (window 0) is NOT emitted** — first output is window 1. The
original `preamble_corr` differs: it **does** emit window 0. Stream verification compares
against `golden[1:]` (`run_vectors.py --stream`).

**Gates (Verilator 5.044, output-port only) — ALL PASS:**

| gate | result |
|---|---|
| N=70: stream 6 metrics == `golden[1..6]`, index 1..6 | ✅ |
| real: `metric[k]==golden[k+1]` ∀k, **m_start = 44097**, lock=1, per-period 44097×3 | ✅ |
| 8 `vectors/`: m_start == D, metric == `golden[1:]`, `sha256(stream)==sha256(golden[1:])` | ✅ 8/8 |
| random-init (6 seeds, `--x-initial unique +rand+reset`): m_start | **44097, invariant** ✅ |
| II | **2** (scheduler untouched) ✅ |
| mid-stream reset re-lock | period-aligned (P, 2P) → **44097** ✅; non-aligned (si=100000) → 18401 = `(44097−100000) mod P` exactly (correct phase; the reset shifts the counter reference) ✅ |
| original `corr_top` regression (IDX_START default 0) | bit-exact, m_start 44097 ✅ unchanged |

**Status:** `corr_top_stream` is now correct end-to-end (m_start = D / 44097) with
datapath, pipeline, II=2, and tap ROM untouched — only `metric[0]` (window 0, far from any
preamble) is intentionally not emitted. Both tops now report the correct `m_start`.

---

## 10. L=2 SSR correlator — functional sign-off (timing/area: laptop P&R pending)

New module `preamble_corr_ssr.v` (L parameter; built/verified at **L=2, LCORR=64,
full-parallel F_FOLD=1**). Existing cores (`preamble_corr`, `preamble_corr_pipe`,
`preamble_corr_stream`, `corr_top_stream`) **unchanged**. Design fixed up front in
`ssr_design.md`; index convention chosen so the interleaved stream equals `golden` with
**no offset and no dropped window** (`metric[k] = corr(x[k..k+LCORR−1])`, `metric[0]`
emitted) → downstream `IDX_START=0`. All valid/warm/emit registers are reset.

**Config choice (justified in `ssr_design.md §3`):** genuine L=2 SSR (2 samples/clock,
LCORR=64) is **512 DSP = RFSoC-class**; it exceeds xc7z020 (220). xc7z020-fitting L=2
variants either fold back to the L=1 stream's 0.5 spc (no gain) or shorten LCORR to ~24.
The verified config is the canonical full-parallel SSR; every fitting variant shares its
lane datapath + index convention, so this sign-off covers them. Synthesis/P&R target is
picked on the laptop.

### Functional gates (xsim, output-ports only, no hierarchical refs)

| gate | result |
|---|---|
| ① N=70 interleaved == golden | **7/7 bit-exact, 0 mismatch** |
| ① clean_D0 / D137 / D5003 interleaved == golden | **7937 metrics each bit-exact, 0 mismatch**; m_start = **0 / 137 / 5003** |
| ① real `framed_empty` (46 000 samples) | prefix bit-exact (8000, 0 mismatch); argmax idx 44138 → **m_start = 44097** |
| ② peak_detector wrapper (SW-serialized into the **unchanged** scalar `peak_detector`) | clean_D5003: **m_start = 5003, lock = 1** |
| ③ random-init invariance (seeds 1, 7, 42) | **bit-exact every seed** |
| ④ throughput | **2.000 samples/clock**, `tready` steady 1 |

One empirical surprise, documented in `ssr_design.md §4`: `s_axis_tvalid` must be low
during reset (AXIS-standard); asserting it biased the warm-up count by one beat. Fixed in
the TBs (gate `tvalid` on `rst_n`) — **no RTL change**.

**TODO (out of scope):** hardware **L-wide peak-compare tree** feeding `peak_detector` at
L samples/clock; verification serialized the two lanes in software instead.

**Pending (laptop):** OOC synth + P&R of `preamble_corr_ssr` (L=2) on xc7z020 — expected
512 DSP (over budget; RFSoC-class) at full parallel, or the fitting variants from §3.
Timing/utilization to be filled in after the laptop run.

### Reproduce (xsim)
```
# N=70 interleaved == golden; random-seed invariance:
xvlog preamble_corr_ssr.v tb/tb_ssr.v && xelab tb_ssr -s ss && xsim ss -runall
# synthetic D / real m_start (feed SSR beat hex built from vectors/ or the capture):
xelab tb_ssr_ms -s sm -generic_top NB=4000 -generic_top NG=8000 && xsim sm -runall
# throughput:  xelab tb_ssr_tput -s st && xsim st -runall
# peak_detector wrapper: xelab tb_ssr_pd -s sp -generic_top PT=7936 -generic_top EXP=5003 && xsim sp -runall
```

### Verilator cross-check (DGX, output-ports only, FULL length) — confirms §10, no contradictions

Re-ran the L=2 SSR on Verilator 5.044 (2-state) to cross-check the xsim sign-off, at
**full length** (xsim §10 used 8 000-sample prefixes and 3 vectors). TB:
`tb/corr_ssr_tb.v` (wrapper) + `tb/tb_ssr.cpp`; `s_axis_tvalid` gated on `rst_n` per the
§10 warm-up note; the interleaved per-lane metric is compared to `golden`, and serialized
(SW) through the same `corr_golden` peak path for `m_start`.

| gate (Verilator, full length) | result | vs §10 (xsim) |
|---|---|---|
| N=70 interleaved == golden | **7/7 bit-exact** (incl. metric[0]=1169) | same |
| **real `framed_empty` FULL 294 912 samples** | **294 849 metrics all bit-exact**; m_start **44097**, per-period 44097×4 | **extends** §10's 8 000-prefix → full capture |
| **all 8 `vectors/` FULL 148 608 samples (incl. AWGN 20/10/0 dB)** | **148 545 metrics each bit-exact**; m_start == D (0/137/1000/5003/37000; AWGN→5003) | **extends** §10 (3 vectors, 8 k prefix, no AWGN m_start) |
| random-init (`--x-initial unique +rand+reset`, seeds 1/2/3/7/42/99) | interleaved == golden AND m_start = 44097 **every seed** | same (6 seeds vs 3; full length) |

**Difference from §10: none — no contradictions.** Everything xsim reported, Verilator
reproduces bit-for-bit, and the extended coverage (full-length real + all 8 vectors incl.
AWGN + 6 random seeds) surfaced **no** new discrepancy. (Unlike the L=1 `corr_top_stream`
case in §8 STEP 3, where Verilator *inverted* an xsim finding, the SSR core is clean in
both simulators — its valid/warm/emit registers are all reset, confirmed by random-init
invariance.) Throughput (2.0 samples/clock) is as §10; not re-measured here. RTL unchanged.

---

## 11. Ternary (config C) correlator — `L`-parameterized L=1 / L=2, 0 DSP

Config C from `ssr_design.md` ("Configuration for xc7z020") built as RTL: a single `L`-parameterized
correlator whose coefficients are ternary {−1, 0, +1}, so every tap product is a **sign-select**
(`+x / 0 / −x`) summed in a registered adder tree — **no multipliers, 0 DSP**. `L=1` and `L=2`
are the same module (`preamble_corr_tern.v`); only the lock detector differs.

Modules: `preamble_corr_tern.v` (datapath), `peak_detect_l2.v` (L=2 lock path),
`corr_top_tern.v` (`L=1`→scalar `peak_detector` IDX_START=0; `L=2`→`peak_detect_l2`).
Taps: `gen_taps.py --ternary` → `taps_tern.vh` (compile-time packed localparams
`TERN_RE`/`TERN_IM`, 2-bit codes 01/00/11). Golden: `corr_golden.py` (ternary path,
`mag_shift=0`) via `gen_tern_golden.py` → `manifest_tern.json` + `tb/tern_*.bin`.

### 11.1 Fixed-point / ACC_W derivation (ternary vs 16-bit)

| term | 16-bit taps (`preamble_corr`) | ternary (`preamble_corr_tern`) |
|---|---|---|
| sample `x` | S16 | S16 |
| tap | S16 (Q15) | ternary {−1,0,+1}, 2-bit code |
| per-tap product | S16×S16 = **S31** | sign-select = ±x = **S17** (`[WD:0]`) |
| `ACC_W` formula | `2·WD + clog2(LCORR) + GUARD` | **`WD + 1 + clog2(LCORR) + GUARD`** |
| `ACC_W` (WD=16, LCORR=64, GUARD=1) | 40 | **24** |
| `MAG_W = ACC_W+1` | 41 | **25** |
| `MAG_SHIFT` | 16 (drop Q15·energy growth) | **0** (magnitude ≈ 2²², keep all bits) |
| `MET_W = MAG_W − MAG_SHIFT` | 25 | **25** |
| magnitude | α-max-β-min (`max + 3/8·min`) | same |

`nnz = 69/128` nonzero coeffs (deadzone `thr = round(0.33·max) = 10813`); the 59 zero taps
are compile-time constants, so synthesis constant-propagates and **prunes them from the tree**.

### 11.2 Verilator gates (output-ports only, FULL length) — `L=1` and `L=2`

Bit-exact target = ternary golden (`tb/tern_*.bin`); `m_start`/`lock` vs `manifest_tern.json`.
TB `tb/tb_tern.cpp`, top `corr_top_tern` built at `-GL=1` and `-GL=2`.

| gate | L=1 | L=2 |
|---|---|---|
| N=70 interleaved == golden (incl. metric[0]) | **7/7 bit-exact** | **7/7 bit-exact** |
| real `framed_empty` FULL 294 912 → 294 849 metrics | **bit-exact**, m_start **44097**, lock 1 | **bit-exact**, m_start **44097**, lock 1 |
| all 8 `vectors/` FULL (incl. AWGN 20/10/0 dB) | **bit-exact each**, m_start == D (0/137/1000/5003/37000; AWGN→5003), lock 1 | **same, bit-exact** |
| metric sha256 (real) vs manifest `5129042bfc35c331…` | **match** | **match** |
| random-init invariance (`--x-initial unique +rand+reset+2`, seeds 1/2/7/42/1234/99999) | identical sha + m_start=44097 **every seed** | identical sha + m_start=44097 **every seed** |
| throughput, `tready` steady | **1.000 samp/clk**, tready_low=0 | **2.000 samp/clk**, tready_low=0 |
| reset with `tvalid` high | **ignored** (see 11.3) — m_start 44097 | **ignored** — m_start 44097 |

All gates **PASS**. peak/floor (per-period) from the golden: real 8.37, clean 8.99,
AWGN 20 dB 8.96, 10 dB 8.4, 0 dB 6.46 — all ≥ THRESHOLD=4, so every vector locks.

### 11.3 `L=2` lock path & the two subtle bugs found and fixed

`peak_detect_l2.v` is the scalar `peak_detector` **step applied twice per clock** (lane0 then
lane1, chained combinationally), because the SSR emits lane0 = earlier window, lane1 = later,
and the **first beat emits only lane1** (warm-up) — so the metric index must advance **per
valid lane**, not `+2`/beat. Two bugs surfaced in Verilator before it passed:

1. **`+2`/beat index** (first attempt): assumed both lanes valid every beat → `m_start` = 44098
   (off by one). Fixed by per-valid-lane `kcnt` increment (the chained-scalar formulation).
2. **Floor runaway**: the leaky-floor `floor + (fd >>> K_FLOOR)` was folded into an *unsigned*
   ternary (`v ? expr : floor`); because `floor` is unsigned the whole expression became
   unsigned context, **demoting `>>>` to a logical shift** — when `mm < floor` the negative
   `fd` shifted to a huge positive and `floor` blew up to ~2²⁵, so `valid_peak` never fired
   (lock stuck 0). Fixed by computing the floor in a **fully-signed wire** (`fn`) and
   truncating / v-gating separately, exactly like the scalar `peak_detector`. (Metric datapath
   was bit-exact throughout — this was purely in the detector.)

**Reset-with-`tvalid`-high convention:** samples presented while `rst_n=0` are **ignored**
(the reset branch clears `scnt`/shift-reg/`beat_v` unconditionally; `accept` only acts in the
non-reset branch). Correlation starts fresh from the first sample after `rst_n` deasserts —
verified bit-identical to the `tvalid`-low-during-reset run. This is the adopted convention
(no "tvalid must be low during reset" requirement on the upstream).

### 11.4 Area/timing — **measured** (laptop OOC synth + P&R, Vivado 2024.2, xc7z020clg484-1)

`corr_top_tern` (correlator + lock detector), out-of-context, `opt/place/route_design`.
**DSP = 0 confirmed** at every config — the ternary sign-select + adder tree is NOT
inferred into DSP48 (no multiplies exist); BRAM = 0 (tap codes are compile-time
constants, shift register in FFs). Post-route WNS:

| config | 100 MHz | 123 MHz | 150 MHz | 200 MHz | LUT | FF | DSP | BRAM |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| **L=1** (1 spc) | +1.248 ✅ | **+0.134 ✅** | −0.332 ❌ | −1.689 ❌ | 4797 (9.0 %) | 10038 (9.4 %) | **0** | 0 |
| L=2 — single-cycle pd (orig) | −0.509 ❌ | −2.978 ❌ | −4.071 ❌ | −6.050 ❌ | 9545 (17.9 %) | 17723 (16.7 %) | 0 | 0 |
| **L=2 — pipelined pd (`c5cf4c7`)** | **+1.187 ✅** | **+0.147 ✅** | −1.362 ❌ | — | 9437 (17.7 %) | 17870 (16.8 %) | **0** | 0 |

**L=2 fix (collaborator `c5cf4c7`, RTL unchanged by me):** the single-cycle
`peak_detect_l2` lock path was split into 3 stages (lane-select → max-hold → commit),
moving the `(pk_idx−TAP_OFFSET) mod P` + 2-metric compare off the recurrence. Re-measured
here: **100 MHz −0.509 → +1.187 ns, 123 MHz −2.978 → +0.147 ns** (now MET); LUT/FF
essentially unchanged (17.9 % → 17.7 %, 16.7 % → 16.8 %), DSP still 0. **fmax ≈ 95 → ≈125 MHz.**
The critical path **moved off the detector onto the correlator** (see below) — the detector
is no longer the limiter.

> **Re-confirmed on `55e0313`** (latest `peak_detect_l2`: d39d9e4 period-boundary
> generalization + elaboration guard, 55e0313 comments). The L=2 P&R numbers at
> `c0d13b7` were taken on the **`c5cf4c7`** RTL (the version in the tree when that run
> started; d39d9e4 arrived later via the push rebase). Re-running L=2 on `55e0313` gives
> **byte-identical results** (100 MHz +1.187, 123 MHz +0.147, 150 MHz −1.362; LUT 9437–9523,
> FF 17870, DSP 0) with the **same critical path** (`LANE[1].tre_reg[6] → r_lo_reg`). This
> is expected: the detector sits **off** the critical path after pipelining, so its
> boundary-logic tweaks are timing-neutral. Raw: `out_corr/*_tern_L2v3_*.rpt`,
> `tern_l2_v3.log`.

**fmax & throughput** (throughput = fmax × L):

| core | taps | DSP | fmax | spc | **throughput** | LUT | FF |
|---|---|---:|---:|---:|---:|---:|---:|
| **`corr_top_tern` L=1** | ternary | **0** | **123 MHz met** (≈143 ceiling) | 1 | **123 MSPS** | 4797 (9 %) | 10038 (9.4 %) |
| **`corr_top_tern` L=2** (pipelined pd) | ternary | **0** | **123 MHz met** (≈125 ceiling) | 2 | **≈247 MSPS** | 9437 (17.7 %) | 17870 (16.8 %) |
| `corr_top_stream` (reference) | 16-bit | 128 | 123 MHz met | 1 (II=2) | 61.5 MSPS | 3672 (6.9 %) | 7544 (7.1 %) |

**Critical paths (one line each):**
- **L=1** (123 MHz met, ~143 MHz ceiling): final **adder-tree stage → α-max-β-min
  magnitude** (`tre_reg[6] → r_hi_reg`, 10 levels / CARRY4=6). The reduction-tail +
  magnitude compare, not tap-select.
- **L=2, single-cycle pd (orig, fails 100 MHz by 0.509 ns):** the **lock detector
  `peak_detect_l2`** (`pk_m_reg → m_start_reg`, 21 levels / CARRY4=15) — the 2-metric/clock
  chained peak compare + `(pk_idx − TAP_OFFSET) mod P`. The HW peak path was the limiter.
- **L=2, pipelined pd (`c5cf4c7`, 123 MHz met +0.147 ns):** critical path **moved onto the
  correlator** — final **adder-tree stage → α-max-β-min magnitude**
  (`LANE[1].tre_reg[6] → LANE[1].r_lo_reg`, 11 levels / CARRY4=7), the *same* limiter as L=1.
  The detector is off the critical path; L=2 now tracks L=1's ~125 MHz ceiling.

**xsim cross-check (output-ports only) vs the Verilator gates in §11.2:**

| check | L=1 | L=2 |
|---|---|---|
| N=70 interleaved == ternary golden | **7/7 bit-exact** ✅ | **7/7 bit-exact** ✅ |
| clean_D5003 `m_start` (HW `peak_detector`/`peak_detect_l2` port) | **5003, lock=1** ✅ | **5003, lock=1** ✅ |

xsim agrees with Verilator (N=70 bit-exact; `m_start = 5003`). (Real-capture `m_start=44097`
was confirmed in Verilator §11.2; the 294 912-sample full run is impractically slow in xsim,
so the truncated `P`-override D-vector check stands in here.)

### 11.5 Canonical designation

**`corr_top_tern` is the canonical ZedBoard sync core.** For the xc7z020 real-time path,
**`L=1` is the build**: 0 DSP (frees all 128 DSP the 16-bit stream used), 123 MHz met,
**123 MSPS at 1 sample/clock** — higher throughput than the 16-bit `corr_top_stream`
(61.5 MSPS, II=2) *and* no multipliers. The 16-bit `preamble_corr_stream` / `corr_top_stream`
remain the **reference datapath model** (bit-exact anchor). **`L=2` now also meets timing**
(§11.6 pipelined `peak_detect_l2`, re-measured §11.4): **123 MHz met (+0.147 ns), ≈247 MSPS
at 2 spc, 0 DSP, 17.7 % LUT / 16.8 % FF** — its critical path moved off the detector onto the
same adder-tree→magnitude path as L=1 (~125 MHz ceiling). So the SSR L=2 ternary core is a
viable xc7z020 build too (2× throughput for ~2× LUT/FF, still no multipliers); L=1 stays the
default for the 30.72 MSPS ZedBoard requirement.

### 11.6 `peak_detect_l2` pipelined for 100 MHz (L=2 timing fix)

The §11.4 L=2 miss (**−0.509 ns**) was the single-cycle detector's `pk_m → m_start` path
(~21 levels = the 2-metric compare chain in the max-hold recurrence **+** the
`(pk_idx − TAP_OFFSET) mod P` at commit). `peak_detect_l2.v` is now a **3-stage pipeline**
(the `L=1` scalar `peak_detector` path is untouched, so §11.4's L=1 numbers stand):

| stage | work | effect on critical path |
|---|---|---|
| 1 — lane select | pick the larger of the beat's two lanes (input-only, **off** the recurrence) | max-hold now does **one** compare, not a 2-deep chain |
| 2 — max-hold | periodic max register (one compare) + leaky-floor 2-step EMA + per-valid-lane index; latch raw commit `{idx, pk, floor}` at a boundary | recurrence ≈ 1 compare + muxes |
| 3 — commit | `m_start = (pk_idx − TAP_OFFSET) mod P` + gate `pk ≥ THRESHOLD·floor` | mod-P and the vp compare moved **out** of the recurrence |

**Behaviour unchanged, latency only** — `m_start`/`lock` are delayed ~2 cycles; their VALUES
and the commit instants are identical. Verilator gates (L=2, FULL length) vs the pre-pipeline
reference, all **PASS and identical**: real 294 912 + all 8 vectors metric bit-exact, m_start
44097 / D & lock 1 (byte-for-byte the §11.2 table), 6 random-init seeds invariant (sha
`5129042bfc35`, m_start 44097 every seed), 2.0 samp/clk, reset-tvalid-high ignored, N=70
7/7 bit-exact. The exact period-boundary split (lane0 closes period N, lane1 opens N+1) is
preserved. **Laptop action: re-run L=2 P&R on this revision** to confirm the
`pk_m → m_start` path now closes ≥ 100 MHz (the §11.4 L=2 row is pre-pipeline and should be
superseded by that re-run).

**Boundary lane-parity — generalized, not assumed.** A beat carries two consecutive indices
`{kcnt, kcnt+1}`; which lane the period boundary (index `P−1`) lands on is a parity question:
with the one-beat warm-up, `P` even (P−1 odd) → boundary on **lane0** (`b0`); `P` odd →
boundary on **lane1** (`b1`). The real `P=74304` is even so only `b0` is exercised there, but
`peak_detect_l2` implements **both** paths — each bit-exact to the chained-scalar reference —
and the parity self-corrects across periods, so **no assumption is made about which lane the
boundary hits**. The one genuine requirement (a beat may span at most one boundary ⇒ `P ≥ 2`,
and `TAP_OFFSET < P` for the single mod-P wrap) is checked at **elaboration** (`generate` +
`$error` — a violating `-GP=1` or `TAP_OFFSET ≥ P` fails Verilator at elaboration).
Generality is Verilator-verified by a direct-detector sweep (`tb/tb_pdl2.cpp` +
`tb/pdl2_sweep.py`) against the chained oracle for **even P (20, 100 → b0) and odd P
(21, 101 → b1)**, spike at `0 / interior / P−2 / P−1` — **all bit-exact** (20/20 cases).

---

## 12. Fractional CFO estimation + correction RTL (`sync_top_l1`) — functional sign-off

The L=1 sync chain's CFO block, built from `microarch_cfo.md` and verified bit-exact to
`cfo_golden.py` (integer golden) on Verilator. Functional sign-off below; **area/timing
measured** (laptop Vivado OOC P&R) in **§12.1**.

**Modules** (new, under `rtl_zedboard/`; ZCU216 `rtl_src/` + ISAC untouched):
`cfo_cp_autocorr.v` (m_start-triggered, M=4-symbol coherent CP autocorrelation),
`cfo_estimator.v` (top-32 slice → **reused** `rtl_src/cordic_atan2.v` → `frac_phase`,
`step_word=frac_phase<<8`), `cfo_corrector.v` (policy-A delay FIFO + NCO ROM `nco_cos/sin.mem`
[emitted bit-for-bit from `rtl_src/nco_phase_gen.v`] + **saturating** rotator,
`complex_mult_iq_sat.v`), `sync_top_l1.v` (= `corr_top_tern` timing + scheduler + estimator +
corrector; AXIS in → corrected AXIS + `{m_start, lock, frac_phase/ε, est_valid}`).

**Scheduler / timing note:** `corr_top_tern`'s peak detector commits at the period boundary,
so `sync_top_l1` applies `m_start` to the frame in the *next* period (`fstart = m_start + P`).
The policy-A FIFO (DEPTH=2048 ≥ estimation latency ~1765) then corrects that whole frame from
its start under one phase origin. Test vectors are per-period-tiled (bit-identical periods) so
the golden (period 0) and the RTL (period 1) match bit-for-bit.

**Verilator gates (`rtl_cfo_gates.py`, output-ports only, FULL length) — ALL PASS:**

| gate | result |
|---|---|
| (1) CFO vectors ×11 (ε 0/±0.05/±0.2/±0.45, (ε,D) combos, AWGN 20/10 dB) | `frac_phase` bit-exact, m_start=D, lock=1, **corrected samples bit-exact** to `cfo_golden.correct_frame`, 1 samp/clk |
| (2) existing correlator vectors ×8 (CFO≈0) + **real capture** | m_start=D / 44097, lock=1, ε≈0 (real −0.00157 at the k=1 frame; see note), corrected samples bit-exact |
| (3) forced full-scale saturation | rotator clamps: out[32] raw −46340 → **−32768** (wrap would be 19196); 1087 rail samples; bit-exact to saturating golden — **no wrap** |
| (4) random-init ×6 seeds (`--x-initial unique +rand+reset+2`) | identical m_start / frac_phase / output-sha every seed |
| (5) mid-stream reset → re-lock + re-estimate | after reset@10000: lock=1, re-estimates same ε (−0.00157); m_start shifts with the restarted counter phase (expected) |
| throughput / backpressure | 1 sample/clock, `tready` steady (`trdy_low=0`); correction path never back-pressures |

**ε accuracy** (gate 1): noiseless `|ε̂−ε| ≤ 1.8×10⁻⁵` (≈1 Q1.15 LSB); AWGN within 3σ
(snr20 ≈1.7×10⁻³, snr10 ≈2.1×10⁻³). **Timing CFO-robustness** (finding): `corr_top_tern`
holds m_start=D across the full tested ε∈[−0.45,+0.45].

**Note — real-capture `ε̂` (−0.00157 here vs −0.00075 in the golden-only `cfo_gates.py`):** both
are correct; they estimate from *different frame occurrences* of the real capture (which has ~4
independent-noise repetitions, all true-ε≈0). The **RTL/`sync_top_l1` uses the k=1 frame**
(`fstart = m_start + P = 118401`, `frac_phase=−103` → −0.00157) because `corr_top_tern` commits
`m_start` at the period boundary and the chain acts on the *next* period; the golden gate uses the
k=0 frame (`fstart = 44097`, `frac_phase=−49` → −0.00075). **The four occurrences are all negative
(−49/−103/−87/−97 LSB, mean ≈ −84 ≈ −0.0013) — a small *consistent* offset, not zero-mean noise;
cause not yet identified (sub-LSB residual CFO / LO-IQ imbalance / CP-window phase slope), no
functional impact (~1/8 of the ~10⁻² demod tolerance), to be re-confirmed with a live board capture.**
Full table + rationale in `microarch_cfo.md §7`. Synthetic `cfo_*` vectors are per-period-tiled so
k=0≡k=1 (golden==RTL bit-exact); only the non-tiled real capture shows the spread/offset.

### 12.1 Area/timing — **measured** (laptop OOC synth + P&R, Vivado 2024.2, xc7z020clg484-1)

OOC `synth_design` + `opt/place/route_design`, top `sync_top_l1`.

**Per-block utilization @100 MHz target** (hierarchical report):

| block | module | LUT (logic) | FF | DSP | BRAM | dist-RAM |
|---|---|---:|---:|---:|---:|---:|
| `u_corr` | `corr_top_tern` (L=1, timing) | 4801 | 10089 | **0** | 0 | 0 |
| `u_est` | `cfo_estimator` | 1363 | 1666 | **4** | 0 | 0 |
| ↳ `u_ac` | `cfo_cp_autocorr` | 251 | 465 | 4 | 0 | 0 |
| ↳ `u_cordic` | `cordic_atan2` | 1112 | 1119 | **0** | 0 | 0 |
| `u_corr_rot` | `cfo_corrector` | 241 | 115 | **4** | 0 | **1024 LUTRAM** |
| (top: NCO ROM) | `nco_cos/sin.mem` | — | — | 0 | **2×RAMB18** | 0 |
| **`sync_top_l1` total** | | **6404 (12.0 %)** | **11907 (11.2 %)** | **8 (3.6 %)** | **2×RAMB18 (0.7 %)** | 1024 |

**Answers to the specific questions:**
- **DSP = 8**, matching the ≈8 estimate: 4 (`cfo_cp_autocorr` complex autocorr) + 4
  (`cfo_corrector` saturating rotator). **CORDIC = 0 DSP** (shift-add), and the **timing
  detector (`corr_top_tern` + peak) is still 0 DSP** — confirmed.
- **BRAM / distributed-RAM inference (estimate was backwards):** the **delay FIFO
  (DEPTH=2048×32) → distributed RAM (1024 LUTRAM)**, *not* BRAM; the **NCO cos/sin ROMs
  (2×256×16) → 2×RAMB18 (BRAM)**. The pre-P&R note had guessed "1 BRAM36 = the FIFO" —
  wrong both ways: the FIFO is LUTRAM and the BRAM is the NCO ROM.

**Timing — 100 MHz NOT met:**

| target | 100 MHz | 123 MHz | 150 MHz |
|---|---:|---:|---:|
| post-route WNS | **−3.947 ns ❌** | −5.999 ❌ | −7.536 ❌ |

**fmax ≈ 72 MHz** (1000/13.9 ns). Per instruction, **no RTL change attempted** — critical
path only:

> **Critical path (13.894 ns, 12 levels, in `cfo_corrector`):**
> `u_corr_rot/waddr_reg → [delay-FIFO distributed-RAM read: RAMS64E + MUXF7/MUXF8 output
> mux, waddr fanout 1047] → [saturating rotator: DSP48E1 × 2] → m_axis_tdata_reg`.
> The correction datapath does the **distributed-RAM FIFO read *and* the complex rotate +
> saturate in one cycle**, unpipelined; the wide distributed-RAM output mux (big MUXF7/F8
> tree, high-fanout write address) plus the 2-DSP rotator is the limiter. (Not the
> correlator, not the CORDIC.) A register between the FIFO read and the rotator — and/or
> mapping the FIFO to BRAM — would be the fix; left for a future revision.

**Note:** 72 MHz still clears the **30.72 MSPS** ZedBoard line rate (1 sample/clock → 72 MSPS
> 30.72) with >2× margin, so the chain is real-time-capable — it just misses the 100/123 MHz
fabric-closure target. **xsim cross-check (output-ports only) vs Verilator §12:** ε=+0.2
noiseless (`cfo_ep20_D0`) → m_start=0, lock=1, `frac_phase=13107` (ε̂=0.199997); `clean_D5003`
→ m_start=5003, lock=1, `frac_phase=1` (ε̂≈1.5×10⁻⁵) — both identical to the Verilator/golden
values.

**vs `corr_top_tern` L=1 alone** (§11.4: 9.0 % LUT / 9.4 % FF, 0 DSP, 123 MHz +0.134): the CFO
chain adds ≈ +1.6 k LUT, +1.9 k FF, +8 DSP, +2 RAMB18, and drops fmax 125 → 72 MHz — the new
bottleneck is entirely the `cfo_corrector` FIFO-read→rotate path, not the timing core.

### 12.2 `cfo_corrector` pipelined for 100 MHz (timing fix — laptop re-measure pending)

The §12.1 bottleneck (`waddr → distributed-RAM FIFO read → rotate+saturate`, 13.894 ns,
unpipelined) is addressed in `cfo_corrector.v`: the delay FIFO is now **BRAM**
(`ram_style="block"`, synchronous registered read) and the read → NCO sin/cos ROM → rotator
multiply → sum → saturate cloud is **one register per stage** (multiply gets input+output regs
→ DSP48 `MREG`/`PREG`). Cycle-alignment table in `microarch_cfo.md §2.1`. `corr_top_tern`,
`cfo_estimator`, and `rtl_src/` are untouched.

**Behaviour unchanged, latency only.** Verilator (`rtl_cfo_gates.py`, FULL length) vs the
pre-pipeline version — **ALL PASS, corrected samples bit-exact** (output delay differs by the
added pipeline depth only): 11 CFO vectors + 8 existing + real capture (ε, m_start/lock,
corrected samples bit-exact to `cfo_golden`); forced full-scale saturation (clamps, no wrap);
6 random-init seeds invariant; mid-stream reset → re-lock + re-estimate; 1 sample/clock,
`tready` steady. Output latency = `DEPTH(2048)` + 4 pipeline stages.

**Re-measured on the laptop — see §12.3** (`ec80ac7`): 100 MHz now **MET (+0.587 ns)**. One
caveat vs the design intent above: the delay FIFO **did not** map to BRAM (the
`ram_style="block"` hint was *not* honored — it stayed distributed RAM); timing closed anyway
because the staged rotate moved the critical path off the corrector (details in §12.3).

### 12.3 `sync_top_l1` re-measured on the pipelined corrector (`ec80ac7`) — **100 MHz met**

Measured commit **`ec80ac7`** ("pipeline cfo_corrector for 100 MHz"); `cfo_corrector.v` **is
the pipelined version** (BRAM-FIFO *intent* + staged rotate). Laptop OOC synth+P&R,
xc7z020clg484-1.

**Before (§12.1, `a6982bf`) ↔ after (`ec80ac7`):**

| | pre-pipeline `a6982bf` | **pipelined `ec80ac7`** |
|---|---:|---:|
| WNS @100 MHz | **−3.947 ❌** | **+0.587 ✅** |
| WNS @123 MHz | −5.999 ❌ | −1.360 ❌ |
| WNS @150 MHz | −7.536 ❌ | −2.572 ❌ |
| **fmax** | ~72 MHz | **~106 MHz** |
| LUT (logic) | 6404 (12.0 %) | 6381 (12.0 %) |
| LUT as mem | 1024 LUTRAM | 1024 LUTRAM + 583 SRL |
| FF | 11907 (11.2 %) | 12009 (11.3 %) |
| DSP | 8 | 8 |
| BRAM (RAMB18) | 2 | 2 |

**Answers to the specific questions:**
- **Delay FIFO → BRAM? NO.** Still **1024 distributed-RAM (RAMS64E)** + 583 SRL
  (391 SRL16E + 192 SRLC32E); **BRAM unchanged at 2** (the NCO cos/sin ROMs only). The
  `ram_style="block"` attribute was **not honored** by synthesis — the read-before-write
  delay-line access pattern mapped to distributed/SRL regardless. So LUTRAM did **not** go to
  0. Timing met anyway (next bullet), so this is a cosmetic miss, not a functional one.
- **Rotator multiplies use DSP48 `MREG`/`PREG`? YES.** The staged rotate engaged the DSP
  pipeline registers (from the P&R DSP-cell properties):
  `u_corr_rot/sumI0,sumQ0`: `AREG=2 BREG=1 MREG=1 PREG=0`;
  `u_corr_rot/pII3,pQC3`: `AREG=2 BREG=1 MREG=0 PREG=1`. (The `cfo_cp_autocorr` DSPs are
  `AREG=2`, no MREG/PREG — they're off the critical path.)
- **New critical path = `cfo_cp_autocorr` accumulator, not the corrector.** @100 MHz,
  9.358 ns / 13 levels (CARRY4=10, DSP48E1=1, 85 % logic):
  `u_est/u_ac/pr0 (autocorr product DSP) → u_est/u_ac/acc_i0 (coherent-sum accumulator)`.
  The corrector (previously 13.894 ns) is now off the critical path; the limiter moved to the
  M-symbol CP-autocorrelation accumulate adder chain. **Not** the corrector, **not** the
  CORDIC, **not** the ternary adder-tree/magnitude.

**123 MHz not met** (−1.360 ns, same `cfo_cp_autocorr` accumulator path). Per instruction, no
RTL change attempted — critical path reported only. fmax ≈ 106 MHz (1 sample/clock → 106 MSPS,
> 30.72 MSPS line rate).

**xsim cross-check on `ec80ac7` (output-ports only) vs Verilator §12:**
- `cfo_ep20_D0` (ε=+0.2 noiseless): m_start=0, lock=1, `frac_phase=13107` (ε̂=0.199997).
- `clean_D5003`: m_start=5003, lock=1, `frac_phase=1` (ε̂≈1.5×10⁻⁵).
- **Corrected output samples bit-exact:** the full 87 949-sample corrected stream matches
  `cfo_golden.correct_frame(xr, xi, fstart=m_start+P, 13107)` with **0 mismatches** (delay
  aligns at δ=0; the +4 pipeline latency only shortens the emitted count). Frame samples at
  out_idx 74304… = RTL (459,−136), (−118,112), … = golden exactly.

### 12.4 Second timing pass — `cfo_cp_autocorr` pipelined + corrector FIFO → BRAM template (laptop re-measure pending)

Addresses the two §12.3 findings (critical path = `cfo_cp_autocorr` accumulator; delay FIFO not in
BRAM). `corr_top_tern`, `cfo_estimator`, `rtl_src/` untouched.

- **`cfo_cp_autocorr` pipelined** (the §12.3 critical path `pr DSP → acc_i`, 9.358 ns): restructured
  to **four native DSP48 MACCs** (`a_rr=Σdr·cr, a_ii=Σdi·ci, a_ri=Σdr·ci, a_ir=Σdi·cr`) with the
  per-sample accumulate in the DSP **P-register** and the complex combine (`r_i=a_rr+a_ii`,
  `r_q=a_ri−a_ir`) done **once** at emit — moves both the multiply and the 41-bit CARRY4 combine out
  of the per-sample recurrence. Rationale (four MACCs vs pre-summed `pr`) + cycle table in
  `microarch_cfo.md §1.5`. `r_valid` latency +3.
- **`cfo_corrector` delay FIFO → simple-dual-port BRAM template** (§12.3: `ram_style="block"` was
  ignored → 1024 LUTRAM + 583 SRL): rewritten with separate write/read pointers, synchronous read +
  BRAM output register (2-cycle read), `ram_style="block"` + `shreg_extract="no"`. Read latency 1→2,
  so corrector output latency = `DEPTH + 5` (control registered twice to re-align; `microarch_cfo.md
  §2.1`). This item is **not** the timing bottleneck — the goal is to free the LUTRAM/SRL; if synthesis
  still declines BRAM, functionality is unaffected (report only, no forced change).

**Behaviour unchanged, latency only.** Verilator (`rtl_cfo_gates.py`, FULL length) vs pre-change —
**ALL PASS, corrected samples bit-exact**: 11 CFO vectors + 8 existing + real capture (ε, m_start/lock,
samples bit-exact to `cfo_golden`); forced full-scale saturation (clamps, no wrap); 6 random-init
seeds invariant; mid-stream reset → re-lock + re-estimate; 1 sample/clock, `tready` steady.

**Re-measured — see §12.5** (`643cb49`): **both goals met** — 123 MHz now closes (+0.232 ns), and the
delay FIFO moved to **BRAM (2×RAMB36)**, freeing the 1024 LUTRAM (→ 0). The §12.3 numbers are the
superseded baseline.

### 12.5 `sync_top_l1` re-measured on `643cb49` — **123 MHz met, FIFO in BRAM**

Measured commit **`643cb49`** ("pipeline cfo_cp_autocorr (4 DSP MACC) + corrector FIFO→BRAM
template"); **`cfo_cp_autocorr.v` and `cfo_corrector.v` are the `643cb49` versions** (4-MACC autocorr
+ simple-dual-port BRAM FIFO). Laptop OOC synth+P&R, xc7z020clg484-1.

**§12.3 (`ec80ac7`) ↔ §12.5 (`643cb49`):**

| | `ec80ac7` | **`643cb49`** |
|---|---:|---:|
| WNS @100 MHz | +0.587 ✅ | **+0.895 ✅** |
| WNS @123 MHz | **−1.360 ❌** | **+0.232 ✅** |
| WNS @150 MHz | −2.572 ❌ | −0.195 ❌ (just) |
| **fmax** | ~106 MHz | **~146 MHz** |
| LUT (logic) | 6381 (12.0 %) | 6167 (11.6 %) |
| LUT as dist-RAM | **1024** | **0** |
| SRL | 583 | 585 |
| FF | 12009 (11.3 %) | 11875 (11.2 %) |
| DSP | 8 | **9** |
| BRAM | 2×RAMB18 | **2×RAMB36 + 2×RAMB18** (3 tiles) |

**Answers to the specific questions:**
- **Delay FIFO → BRAM? YES (now).** The 643cb49 simple-dual-port template took: the 2048×32 delay
  FIFO maps to **2×RAMB36E1** (in `u_corr_rot/cfo_corrector`), and **LUTRAM dropped 1024 → 0**. The
  2×RAMB18 are the NCO cos/sin ROMs. SRL ≈ 585 remain (the M-symbol / pipeline delays in
  `cfo_cp_autocorr` + estimator, not the FIFO). Total BRAM 2 → 4 (3 tiles, 2.1 %).
- **`cfo_cp_autocorr` 4 MACCs → one DSP48 each, with MREG/PREG? YES.** From the P&R DSP-cell
  properties: `u_est/u_ac/a_ii_reg, a_ir_reg, a_ri_reg`: `AREG=2 BREG=1 MREG=1 PREG=1`;
  `a_rr_reg`: `AREG=1 BREG=1 MREG=1 PREG=1` — four native MACCs, multiply in **MREG**, accumulate in
  the **P-register (PREG)**. A 5th DSP (`r_i_reg`, `PREG=1`) does the registered emit combine →
  `cfo_cp_autocorr` = **5 DSP**; `cfo_corrector` rotator = 4 (`sumI0/Q0 MREG=1`, `pII4/pQC4 PREG=1`);
  **total DSP = 9** (was 8). CORDIC & `corr_top_tern` still 0 DSP.
- **New critical path = `corr_top_tern`'s peak detector**, not the CFO blocks. @100 MHz, 8.852 ns /
  10 levels (CARRY4=6, 65 % route): `u_corr/u_corr/LANE[0].r_met_reg → u_corr/PD1.u_pd/m_start_reg`
  (the metric → `m_start = (pk_idx − TAP_OFFSET) mod P` commit path in the ternary timing detector).
  Both CFO blocks (`cfo_cp_autocorr` accumulator *and* `cfo_corrector`) are now **off** the critical
  path — the limiter moved back into the timing correlator.

**123 MHz met (+0.232 ns).** 150 MHz just misses (−0.195 ns, same peak-detector path); fmax ≈ 146 MHz
(1 sample/clock → 146 MSPS). Per instruction no RTL change — 150 MHz critical path reported only.

**xsim cross-check on `643cb49` (output-ports only) vs Verilator §12:**
- `cfo_ep20_D0` (ε=+0.2 noiseless): m_start=0, lock=1, `frac_phase=13107` (ε̂=0.199997).
- `clean_D5003`: m_start=5003, lock=1, `frac_phase=1` (ε̂≈1.5×10⁻⁵).
- **Corrected output bit-exact:** the 87 948-sample stream matches
  `cfo_golden.correct_frame(xr, xi, fstart=m_start+P, 13107)` with **0 mismatches** (δ=0; one fewer
  sample than §12.3, i.e. +1 added pipeline latency from the 4-MACC autocorr). Frame samples at
  out_idx 74304… = RTL (459,−136), (−118,112), (−626,−257), (909,137) = golden exactly.

---

## 13. L=2 sync chain (`sync_top_l2`, 2 samples/clock) — functional sign-off

`sync_top_l2` = `corr_top_tern(L=2)` timing + 2-sample CFO estimate/correct. **New files only**
(`cfo_cp_autocorr_l2.v`, `cfo_estimator_l2.v`, `cfo_corrector_l2.v`, `sync_top_l2.v`); `sync_top_l1`
and all L=1 modules + `rtl_src/` **unmodified** (L=1 regression re-run, unchanged — all pass). Spec
`microarch_cfo.md §8`. **Functional only** (DGX, Verilator); timing/area pending laptop OOC P&R.

- **CP autocorr `cfo_cp_autocorr_l2`**: 2 conj products/clock; parity-agnostic window detection
  (each lane range-checked vs all M windows — handles even AND odd `fstart`); 8 DSP48 MACCs (4 per
  lane), combine once at emit. `R` bit-identical to the L=1 autocorr.
- **Estimate**: shared with L=1 (top-32 slice → reused `cordic_atan2` → `frac_phase`, `step<<8`).
- **Correct `cfo_corrector_l2`**: `phase_acc` += 2·step/clock, `lane1 = lane0 + step`; 2 ROM lookups
  + 2 saturating rotators; 64-bit BRAM delay FIFO (2-cycle read). Frame origin handled on lane0
  (even `fstart`) or lane1 (odd `fstart`).

**Verilator gates (`rtl_cfo_l2_gates.py`, output-ports only, FULL length) — ALL PASS:**

| gate | result |
|---|---|
| CFO vectors ×11 + existing ×8 + **real capture** | `frac_phase`, `m_start`/`lock` **identical to L=1**; **de-interleaved corrected samples bit-exact** to `cfo_golden.correct_frame` |
| odd-`fstart` paths (D=137 → 74441, D=5003 → 79307) | exercised, bit-exact (parity path real, not assumed) |
| forced full-scale saturation (both lanes) | clamps to ±32768, bit-exact to saturating golden, **no wrap** (1119 rail samples) |
| random-init ×6 seeds | identical m_start / frac_phase / output-sha every seed |
| mid-stream reset → re-lock + re-estimate | lock=1, same ε (−0.00157) |
| **throughput** | **2.000 samples/clock**, `tready` steady (`trdy_low=0`), no backpressure |
| **L=1 regression** (`rtl_cfo_gates.py`) | unchanged — all pass |

**DSP estimate** ≈ 16 (autocorr 8 + rotator 2×4; CORDIC/NCO 0) — **measured 20**, see §13.1.

### 13.1 Area/timing — **measured** (laptop OOC synth + P&R, Vivado 2024.2, xc7z020clg484-1)

Measured commit **`df54894`** ("sync_top_l2 — L=2 sync chain"); the L=2 modules
(`cfo_cp_autocorr_l2.v`, `cfo_estimator_l2.v`, `cfo_corrector_l2.v`, `sync_top_l2.v`) are the
`df54894` versions. OOC `synth_design` + `opt/place/route_design`, top `sync_top_l2`.

**Post-route WNS + totals, with comparison rows:**

| design | spc | WNS @100 | WNS @123 | WNS @150 | fmax | throughput | LUT | FF | DSP | BRAM |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| **`sync_top_l2`** | 2 | **+0.808 ✅** | **−0.994 ❌** | −2.764 ❌ | **~109 MHz** | **~218 MSPS** | 11304 (21.3 %) | 19786 (18.6 %) | **20** | 2×RAMB36 + 2×RAMB18 |
| `sync_top_l1` (§12.5) | 1 | +0.895 | +0.232 ✅ | −0.195 | ~146 MHz | ~146 MSPS | 6167 (11.6 %) | 11875 (11.2 %) | 9 | 2×RAMB36 + 2×RAMB18 |
| `corr_top_tern` L=2 (§11.4) | 2 | +1.187 | +0.147 ✅ | −1.362 | ~125 MHz | ~250 MSPS | 9437 (17.8 %) | 17870 (16.8 %) | 0 | 0 |

**Per-block utilization @100 MHz** (hierarchical):

| block | module | LUT (logic) | FF | DSP | BRAM |
|---|---|---:|---:|---:|---:|
| `u_corr` | `corr_top_tern` (L=2 timing) | 9447 | 17860 | **0** | 0 |
| `u_est` | `cfo_estimator_l2` | 1516 | 1531 | **12** | 0 |
| ↳ `u_ac` | `cfo_cp_autocorr_l2` | 404 | 330 | 12 | 0 |
| ↳ `u_cordic` | `cordic_atan2` | 1112 | 1119 | **0** | 0 |
| `u_corr_rot` | `cfo_corrector_l2` | 341 | 358 | **8** | 2×RAMB36 + 2×RAMB18 |
| **`sync_top_l2` total** | | **11304 (21.3 %)** | **19786 (18.6 %)** | **20 (9.1 %)** | **2 RAMB36 + 2 RAMB18** |

**Answers to the specific questions:**
- **DSP = 20** (estimate was ≈16). Breakdown: `cfo_cp_autocorr_l2` = **12** = 8 MACCs (4/lane:
  `a_rr0/1, a_ii0/1, a_ri0/1, a_ir0/1`) + 4 emit-combine DSPs (`r_i0/1, r_q0/1`); `cfo_corrector_l2`
  = **8** (2 rotators × 4). CORDIC & `corr_top_tern` = 0. The +4 over estimate is the autocorr
  emit-combine mapped to DSPs.
- **MACC & rotator use DSP48 `MREG`/`PREG`? YES.** autocorr MACCs `a_*0/1`: `AREG=2(or 1) BREG=1
  MREG=1 PREG=1` (multiply in MREG, accumulate in P-register); rotator mults `sI00,sI10,sQ00,sQ10`:
  `MREG=1`; rotator post-adds `pII0/1,pQC0/1`: `PREG=1`.
- **64-bit delay FIFO → BRAM? YES.** **LUT as distributed RAM = 0** (`cfo_corrector_l2` holds
  `RAMB36=2 + RAMB18=2`): the 2048×64 delay line is in **BRAM** (RAMB36 pair + the NCO ROMs as
  RAMB18). SRL ≈ 827 (635 SRL16E + 192 SRLC32E) are the CP-autocorr / estimator beat-delays, not the
  FIFO.
- **Critical path = the L=2 timing correlator's `peak_detect_l2`, not the CFO blocks.** @100 MHz,
  9.140 ns / 11 levels (CARRY4=6, **59 % route**): `u_corr/PD2.u_pd/pk_m_reg → .../cm_idx_reg` (the
  2-metric max-hold → commit-index path). Both CFO blocks (autocorr MACCs, corrector) are off the
  critical path. Note: `corr_top_tern` L=2 *standalone* met 123 MHz (§11.4, +0.147); inside
  `sync_top_l2` the same detector path is ~1.1 ns slower (route-dominated) — the fuller die (21 % LUT
  vs 17.8 %) congests the peak-detector routing.

**123 MHz NOT met** (−0.994 ns). Per instruction, no RTL change — critical path reported only.
fmax ≈ 109 MHz → **2 samples/clock × 109 MHz ≈ 218 MSPS** (100 MHz-closed = 200 MSPS), both ≫ the
30.72 MSPS line rate (≈ 6.5× margin).

**xsim cross-check on `df54894` (output-ports only) vs Verilator §13:**
- `cfo_ep20_D0` (ε=+0.2, even fstart=74304): m_start=0, lock=1, `frac_phase=13107` (ε̂=0.199997);
  **de-interleaved corrected output bit-exact** to `cfo_golden.correct_frame(fstart=P)`: 0/87944.
- `cfo_ep20_D137` (ε=+0.2, **odd fstart=74441**): m_start=137, lock=1, `frac_phase=13107`;
  de-interleaved corrected output **0/87944 mismatches** — the odd-parity frame-origin path is real
  and bit-exact. Frame samples at out_idx 74441… = RTL (444,179), (−163,14), (−330,−591) = golden.

---

## Appendix — report provenance: `util_sync_hier_*` (added late)

The hierarchical utilization reports of the §12 `sync_top_l1` measurement
sessions were generated by `impl_sync.tcl` (line 21) together with the
`timing_sync_*`/`util_sync_*` reports of each session, but only added to the
repo later. Mapping (established from file mtimes vs. the measurement-session
doc commits, cross-checked against the tracked sibling reports of the same
`impl_sync.tcl` invocation):

| report set | RTL measured | measurement session (doc commit) | tracked siblings from the same run |
|---|---|---|---|
| `out_corr/util_sync_hier_p{10.0,8.130,6.667}.rpt` | `a6982bf` state | §12.1 (`c13b6be`) | committed with `c13b6be` |
| `out_corr/util_sync_hier_v2_p{10.0,8.130,6.667}.rpt` | `ec80ac7` | §12.3 (`8b32b2e`) | `timing_sync_v2_*`, `util_sync_v2_*` (in `8b32b2e`) |
| `out_corr/util_sync_hier_v3_p{10.0,8.130,6.667}.rpt` | `643cb49` | §12.5 (`2d867c7`) | `timing_sync_v3_*` (in `2d867c7`) |

An empty stray `out_corr/ctstream.log` (0 bytes, no matching session —
provenance unknown) was deleted rather than committed.

### 13.2 `sync_top_l2` 123 MHz closure — emit-combine pipelined (**measured**)

The §13.1 miss (−0.994 @8.130, 66 EP, all in `u_est/u_ac`: `a_ir0_reg → r_q_reg/A`,
13 levels CARRY4×11 — the single-cycle emit `(a_ri0+a_ri1)−(a_ir0+a_ir1)` fabric
chain into the combine-DSP A input) is fixed by splitting S3 into S3a (registered
pairwise sums `p_rr/p_ii/p_ri/p_ir`) + S3b (one add/sub each into `r_i/r_q`).
Feedforward only — the 8 MACC accumulate loops (DSP P-regs) are untouched;
`r_valid` moves 1 cycle later (index-based downstream scheduling unaffected).

**Iteration 1 of 3 (cap), re-measured (`l2fix1_p8.130`): 123 MHz MET, WNS +0.109 ns,
0 failing endpoints** ("all user specified timing constraints are met").
New top path (MET) moved off the CFO blocks back to the known ~125 MHz detector
ceiling class: `u_corr/PD2.u_pd/s1_m0_reg → floor_reg`, 18 levels (CARRY4×14).
Resources: LUT 11823 (22.2 %, +519 vs §13.1), FF 19819 (+33), **DSP 21** (+1:
one S3a pairwise sum absorbed as a DSP PREG per the cell dump), BRAM unchanged.

Bit-exact re-proof on the modified RTL (Verilator 5.044): `rtl_cfo_l2_gates.py`
ALL PASS (real capture m_start=44097 / eps=−0.00157, both-lane saturating golden,
6-seed determinism, reset re-lock) and `rtl_gapped_gates.py` (L1+L2) ALL PASS.
At 2 samples/clock this makes the sync chain **246 MSPS @123 MHz — a figure shown by simulation and
OOC P&R, not a board measurement. AD9361 maximum is 61.44 MSPS.**

### 13.3 `l2_top` two-clock closure (write 122.88 / proc 123 MHz) — stage 3 (**measured**)

Integration top `l2_top` = `axis_async_fifo` (65-bit, streaming) →
`rate_adapter` → `sync_top_l2`, OOC with `create_clock` 8.138/8.130 ns and the
full Phase-2 CDC constraint/waiver set re-derived for the new read period
(`impl_l2top.tcl`; report_cdc re-run, CDC-13 waived source-only as in §
impl_cdc, WAIVER_OK).

**Iteration history (cap 3, per the stage-1 rule):**

| iter | recipe | post-route WNS (dist) | note |
|---|---|---|---|
| 1 | default `place/route` | **−0.013 FAIL** | worst path `u_sync/u_corr/PD2.u_pd/s1_m0_reg → floor_reg[24]`, 19 levels (CARRY4×15), logic 5.416 / route 2.705 ns |
| 2 | + `phys_opt_design` (default) | **−0.013 FAIL** | no gain — the depth is structural, phys_opt cannot restructure a carry chain |
| 3 | `place -directive ExtraTimingOpt` + `phys_opt -directive AggressiveExplore` + `route -directive Explore` | **+0.103 MET** | |

**WNS distribution over placement directives (same RTL/constraints, dist):**

| place directive | post-route WNS |
|---|---|
| ExtraTimingOpt | **+0.103 MET** (canonical reports: `out_corr/l2top_*_s3dist.rpt`) |
| Explore | **+0.105 MET** (`l2top_*_s3dist_p2.rpt`) |
| ExtraPostPlacementOpt | **+0.065 MET** (`l2top_*_s3dist_p3.rpt`) |

All three MET within a 0.065–0.105 ns band — consistent with the
tens-of-ps-margin characterization; no directive fails, none is comfortable.

**The integrated top's 123 MHz closure depends on implementation directives, and the margin is on the order of tens of ps.** The standalone `sync_top_l2` OOC run had +0.109 on the same clock
(§13.2); integrating the FIFO + rate_adapter into one OOC netlist consumed
that margin through placement context, and the default flow lands ~13 ps
short. The directive recipe recovers it, but this is margin management, not
headroom — recorded as such.

**Critical-path analysis (why the RTL stays untouched).** The limiting path is
the `peak_detect_l2` leaky-floor update: at L=2 the floor EMA must advance
twice per clock, `fn0 = f + ((m0−f)>>>K)` then `fn1 = fn0 + ((m1−fn0)>>>K)`,
and `floor <= fn1` — a **single-cycle recurrence** (floor feeds itself every
cycle). A pipeline register cannot be inserted: any register inside the
`f → fn0 → fn1 → f` loop changes which cycle's floor the next update reads,
i.e. it changes the arithmetic sequence itself, not just its latency.
Unrolling/flattening the two steps into parallel adders is not bit-exact
either: the lane-1 step shifts the *already-updated* `fn0`
(`(m1−fn0)>>>K`), and a flattened form must replace that with shifted sums
(`>>>` of a sum ≠ sum of `>>>`s under truncation), so the golden model —
which defines the floor as the sequential 2-step EMA — would have to be
redefined and every downstream lock/threshold vector regenerated. Out of
scope by decision; noted in the top-level README backlog.

**Block-RAM FIFO variant (same ExtraTimingOpt recipe): +0.049 MET**
(`l2top_*_s3blk.rpt`), RAMB=5 (the 65×512 FIFO = one RAMB36 + the sync
chain's 4), LUTRAM=0.

**report_cdc (both styles):** the FWFT RAM data path is the only flagged
class. In the block variant the BRAM read is registered in-domain →
**0 Critical with no data-path waiver needed**. In the distributed variant
the same physical path (LUTRAM async read → first pclk capture) splits by
destination primitive: plain-FDRE captures are rated **CDC-1 Critical ×64**
and BRAM/DSP-input-pin captures **CDC-13 ×82** (in Phase 2's cdc_top only
CDC-13 appeared). Both ids are waived source-only (`mem_reg*/CLK`) with the same
recorded justification — gray-pointer handshake safety, bounded by
set_max_delay -datapath_only, Phase-1 SVA + mutation evidence
(`impl_l2top.tcl`); the final dist report shows the two ids in the Waived
table and **0 unwaived Critical**. Remaining: CDC-3/CDC-6 Info/Warning
(ASYNC_REG-proper synchronizers) and CDC-15 Warnings (snapshot bus, by
design under the req/ack handshake).

Simulation evidence for this top (same commit): `rtl_l2top_gates.py` ALL PASS
— two-clock (8138/8130 ps) Verilator E2E, both RAM styles, D=1/2/4/8
corrected-output bit-exact vs the golden composition, ε exact, m_start equal
to the documented per-D offsets (0/7/14/15); overflow-drop window: 755 drops,
driver count == `drop_count_rd` snapshot, post-drop stream bit-exact vs
golden on the accepted samples. Defect the first E2E driver run caught
(recorded before fixing): streaming started on the arst_n edge, so the FIFO's
wr-domain reset sync silently dropped the first 2 beats (every case failed
with m_start −4) — fixed with an 8-write-clock warmup; the "tvalid ignored
during reset" contract binds the source as well.
