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
  micro-arch question directly from silicon mapping.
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
*Scope: all outputs land under `rtl_zedboard/`. The ZCU216/ISAC tree is untouched.
LCORR=128 used a placeholder 128-entry tap ROM (`out_corr/taps128/`) purely to prevent
zero-coefficient DSP pruning — area/timing structure is independent of tap values.*
