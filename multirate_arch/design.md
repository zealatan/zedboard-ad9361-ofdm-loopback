# Multi-rate / multi-RAT signal-processing architecture — space map & topic candidates

**Status:** architecture research + design only. No RTL yet. This document draws the
space before any code. Target roles: Apple modem PHY, imec, low-latency modem
(multi-RAT rate handling is a core modem problem). Existing ISAC / correlator code is
untouched; this is a new, standalone planning directory.

Resource budgets referenced throughout — **ZedBoard xc7z020clg484-1**: 220 DSP48E1,
140 BRAM36 (4.9 Mb), 53.2k LUT, 106.4k FF, ~100–150 MHz realistic fabric at speed
grade −1. All DSP/BRAM figures below are **estimates** (no synthesis run here), given
as ranges with the sizing assumption stated.

---

## 1. Why multi-rate / multi-RAT matters (industry context)

A phone modem is never single-rate. It runs **several radio access technologies at
once** — LTE, 5G NR (FR1 sub-6 and FR2 mmWave), Wi-Fi, Bluetooth, GNSS — and each
lives on a different sample rate and bandwidth. 3GPP LTE alone spans
1.92/3.84/7.68/15.36/23.04/**30.72** MHz (for 1.4–20 MHz channels); these are
`30.72e6 × 2^n × 3^m` ratios, i.e. **rational** between LTE modes. NR pushes to
122.88 / 245.76 / 491.52 MSPS for 100–400 MHz carriers. The moment two RATs must
coexist (NR + Wi-Fi 20/40/80 MHz, or any chain + GNSS), the rate ratios become
**arbitrary / irrational**, and the modem must convert between them in the digital
front-end (DFE) without a clean integer relationship.

The dominant architecture is a **wide shared ADC + a digital front-end** that (a)
**channelizes** the captured wideband into per-carrier / per-RAT subbands, and (b)
**resamples** each subband to that RAT's processing rate. Carrier aggregation (CA)
stitches several component carriers of possibly different BW; dual connectivity
(EN-DC) runs LTE and NR concurrently on shared silicon. Publicly, Qualcomm/Apple-class
modems describe DFEs built from **polyphase resamplers, polyphase-FFT channelizers,
CIC + compensation stages, and Farrow interpolators** — the exact blocks mapped below.

Two cross-cutting constraints make this an FPGA/ASIC architecture problem, not a
textbook exercise: **(i) latency** — every resampler adds filter group delay, and
URLLC / low-latency modems must minimise it (short filters, careful pipelining);
**(ii) sample rate > clock** — wideband rates (hundreds of MSPS to GSPS) exceed a
realizable fabric/ASIC clock, forcing **super-sample-rate (SSR, N samples/clock)**
parallel datapaths. Getting multi-rate *right* at SSR, at low latency, bit-exact to a
reference, is precisely the modem-PHY skill this topic is meant to demonstrate.

---

## 2. Architecture space map (the core deliverable)

Each block: what it does → principle → FPGA cost (xc7z020) → difficulty → fit → how
much it showcases the RF/DSP-algorithm **and** FPGA/verification axes.

| Block | Role | DSP48 (est.) | BRAM36 (est.) | Fits xc7z020? | Difficulty | Showcase |
|---|---|---|---|---|---|---|
| **A. Polyphase arbitrary-ratio resampler** | arbitrary L/M (and irrational) SRC between RAT rates | ~8–20 | 1–3 | ✅ easily | ◐ med | ★★★ DSP + fixed-point + golden-match |
| **B. Polyphase-FFT filterbank channelizer** | wideband → K uniform subbands (per-RAT split) | ~12–28 (+FFT) | 3–8 | ✅ (K≤32) | ● med-high | ★★★ the multi-RAT block itself |
| **C. Farrow structure** | continuously-variable fractional delay / time-varying rate | ~16–36 | 0–1 | ✅ | ◐ med | ★★★ deep interpolation theory |
| **D. SSR (N samples/clock) multirate datapath** | sustain rate when fs > fabric clock | ~N× the 1-spc block | ~N× | △ marginal (needs N≥2; ZedBoard forces N=1 @30.72) | ●● high | ★★ wideband scaling, less "algorithm" |
| **E. CIC + compensation FIR** | large integer decim/interp, multiplier-free DFE stage | ~5–10 (CFIR only) | 0–1 | ✅ trivially | ○ low-med | ★ foundational, lower wow |

### A. Polyphase arbitrary-ratio resampler
- **Principle.** Rational change L/M = upsample L → anti-image/anti-alias LPF → downsample M, but implemented as a **polyphase** filter: the N-tap prototype is split into L sub-filters of N/L taps, and **only the active branch is computed per output sample** (compute ∝ output rate, not L·fin). For **irrational** ratios, a phase accumulator (NCO) picks the nearest branch and a **Farrow/linear interpolator fills the sub-branch fraction** (see C).
- **FPGA cost.** A 64–128-tap prototype, symmetric (folds mults ~½), at 1 spc ≈ **8–20 DSP48** + 1–2 BRAM for coeff/data. Control (phase accumulator, branch index) is LUT/FF, cheap.
- **Difficulty.** Medium — datapath is a FIR; the craft is the fractional phase control and the filter design (transition band vs latency).
- **Fit / showcase.** Trivially fits; cleanest single block that shows multirate DSP + fixed-point + bit-exact verification.

### B. Polyphase-FFT filterbank channelizer
- **Principle.** Uniformly split a wideband stream into K subbands: a **polyphase prototype LPF** (K branches, T taps each) feeds a **K-point FFT**; a commutator routes input samples across branches. Critically sampled (decimate by K) packs tightest; **oversampled by 2 (decimate K/2)** keeps band edges clean for independent per-subband processing — the right choice for multi-RAT (carriers straddling bin edges).
- **FPGA cost.** K-point xfft (reuse the correlator's xfft flow) + the PFB FIR (~T MACs/clock at 1 spc). For K=16, T=8: ~**12–24 DSP** + FFT + 3–6 BRAM.
- **Difficulty.** Medium-high — PFB + FFT + commutator timing + oversampling bookkeeping.
- **Fit / showcase.** Fits for K≤32 on ZedBoard. This **is** the "wideband → per-RAT subbands" block — highest direct relevance to a modem DFE.

### C. Farrow structure (fractional delay / arbitrary rate)
- **Principle.** A continuously-variable fractional delay μ∈[0,1) realized as a fixed set of FIR sub-filters whose outputs are combined by a **polynomial in μ** (Lagrange/B-spline), evaluated by **Horner's method**. Gives arbitrary, *time-varying* resample ratio and sub-sample timing alignment — the heart of symbol-timing recovery and drifting-ratio SRC.
- **FPGA cost.** Cubic (4-branch) Farrow with Ltap=4–8 branches ≈ **16–36 DSP** (4·Ltap FIR mults + 3 Horner mults), ~0–1 BRAM.
- **Difficulty.** Medium — well-understood; μ generation is the integration point. Pairs naturally with A for irrational ratios.
- **Fit / showcase.** Fits; strongly "RF/DSP algorithm" (continuous-time interpolation on silicon).

### D. SSR (N samples/clock) multirate datapath
- **Principle.** When fs exceeds the achievable clock, process **N samples per clock** in parallel: a decim/interp FIR is re-cast as an **N-lane parallel polyphase** structure; fractional-rate SSR (misaligned lanes, μ per lane) is research-grade.
- **FPGA cost.** ≈ **N× the 1-spc block** (parallelism), N× BRAM ports.
- **Difficulty.** High — lane alignment, parallel polyphase, SSR fractional rate.
- **Fit / showcase.** On ZedBoard at 30.72 MSPS with a ~100 MHz fabric, **N=1 already suffices → SSR is not forced here**; true wideband SSR (N≥4, GSPS) belongs on RFSoC. A **small N=2 demo fits** and proves the capability, but as a *stepping stone*, not a first brick. This is the direct generalization of yesterday's **1-spc RTL correlator** toward wideband.

### E. CIC + compensation FIR
- **Principle.** CIC (cascaded integrator-comb) does large **integer** decim/interp with **no multipliers** (integrators + combs); its passband droop is corrected by a short **compensation FIR (CFIR)**. Classic first/last DFE stage ahead of a polyphase fine resampler.
- **FPGA cost.** CIC = adders/registers only (bit-growth → LUT/FF, wide accumulators); CFIR ~**5–10 DSP**. Cheapest block here.
- **Difficulty.** Low-med — textbook CIC; craft is bit-growth management + CFIR design.
- **Fit / showcase.** Trivial fit; good warm-up / supporting stage, lower standalone impact than A/B/C.

**Reading of the map for this portfolio:** A, B, C are the high-showcase blocks (algorithm depth + FPGA + verifiable). A is the atomic prerequisite for B (channelizer needs a good polyphase FIR) and for C (Farrow is A's fractional engine); D is A/B parallelized; E is a cheap supporting stage. So the dependency root is **A**.

---

## 3. Connection to the existing assets

- **ISAC is single-rate (30.72 MSPS).** The walking-detection work already did a *crude* multirate move: to lengthen the Doppler aperture it **dropped the AD9361 to 3.84 MSPS by reprogramming the chip** (8× decimation done in analog/hardware, not in the PL). A proper **on-PL resampler** would instead derive *multiple simultaneous rate streams from one 30.72 capture* — e.g. full-band comm + an on-fabric-decimated long-aperture sensing stream — turning single-rate ISAC into **multi-rate ISAC** with no RF reconfiguration. Clean, differentiated story.
- **SSR relation.** Yesterday's RTL correlator is **1 sample/clock** (and showed a ~50% duty gap at the RFSoC target). Multirate block D is exactly its **N-spc generalization**; building A/B at 1 spc first, then an N=2 SSR variant, is the natural ladder.
- **Experiment now vs new setup.** *Now, on the existing ZedBoard + AD9361:* feed real 30.72 MSPS captured I/Q into an on-PL resampler/channelizer and validate against a float golden + OFDM EVM — **no new hardware**, reuses the capture path, the `txrx_loopback`/capture tooling, and the golden-model bit-match discipline. *Needs new setup:* true concurrent **multi-RAT** (two RATs/carriers live at once) or **wideband/GSPS SSR** → an RFSoC board, out of scope for the first bricks.

---

## 4. Product-grade topic candidates (finite, end-clear)

Three candidates from the space above, each a completable unit toward the north star
("a general 6G multi-rate hardware block, verified").

### Topic A — Arbitrary-ratio polyphase resampler on ZedBoard, bit-exact
- **One line.** Put a polyphase + Farrow arbitrary-ratio SRC on xc7z020 and resample real AD9361 30.72 MSPS OFDM I/Q to an arbitrary target rate (e.g. 23.04 MSPS LTE-like, or 20.00 MSPS Wi-Fi-like), verified against a float golden and by link EVM.
- **PASS.** (1) PL output == NumPy/C float-model output within **≤2 LSB** over a fixed vector; (2) an OFDM waveform looped through the resampler decodes at **BER 0** with EVM within **≤1 dB** of the un-resampled 34.8 dB link — **measured on hardware**.
- **Size.** ~3–5 days. ~**8–20 DSP / 1–3 BRAM** → fits with huge margin.
- **Mesh fit / impact.** Hits all three positioning axes (multirate DSP algorithm + fixed-point FPGA + golden/EVM verification). Highest "modem DFE" legibility per effort.
- **ISAC reuse.** High — reuses the AD9361 capture path, the golden-model bit-match harness, and the OFDM loopback as the EVM oracle.

### Topic B — Polyphase-FFT channelizer: one capture → N subbands
- **One line.** An 8–16-channel oversampled polyphase-FFT channelizer on xc7z020 that splits the 30.72 MSPS band into subbands and cleanly separates two independently-placed narrowband carriers from a single capture.
- **PASS.** (1) Per-subband output == float golden **≤2 LSB**; (2) a tone/OFDM placed in subband *k* appears **only** in channel *k* with **≥40 dB** adjacent-channel rejection and band-edge aliasing **≤ −40 dB** (oversampled); measured on captured IQ.
- **Size.** ~5–8 days. ~**12–28 DSP + K-pt FFT / 3–8 BRAM** → fits (reuses the correlator's xfft IP flow).
- **Mesh fit / impact.** This *is* the multi-RAT channelizer — the single most on-topic block for a modem DFE role; visually compelling (N subband spectra from one capture).
- **ISAC reuse.** Medium-high — xfft flow, capture path, golden harness.

### Topic C — SSR (2 samples/clock) multirate FIR decimator
- **One line.** Re-architect a decimating FIR into a **2-sample/clock** parallel polyphase form and prove 2-spc output == 1-spc golden with timing closed — the stepping stone from the 1-spc correlator toward wideband/RFSoC.
- **PASS.** (1) 2-spc output **bit-identical** to the 1-spc reference vector; (2) timing closes at the ZedBoard clock; (3) demonstrated **2 samples/clock** sustained throughput (no duty gap).
- **Size.** ~4–6 days. Small block × 2 lanes → fits.
- **Mesh fit / impact.** Directly answers the SSR gap found in the RTL correlator; shows wideband-scaling skill — but it's more datapath plumbing than algorithm, so **lower RF/DSP-algorithm showcase** than A/B.
- **ISAC reuse.** Medium — reuses the RTL testbench + golden-vector methodology.

---

## 5. Recommendation

**Start with Topic A (arbitrary-ratio polyphase resampler).** Rationale, in priority
order: **(1) smallest clear end** — a single block, ≤2 LSB + BER-0/EVM PASS, ~days;
**(2) maximum reuse** of proven assets (AD9361 capture, golden bit-match harness, OFDM
loopback as EVM oracle) → low setup risk; **(3) all three positioning axes at once**
(multirate DSP algorithm + fixed-point FPGA + hardware verification), which is exactly
the Apple/imec/low-latency-modem profile; **(4) it is the dependency root** — B's
channelizer needs a solid polyphase FIR, C's SSR is A parallelized, so A de-risks both
follow-ons; **(5) it plugs straight back into ISAC** (on-PL multi-rate sensing instead
of reprogramming the AD9361), making the north-star narrative concrete.

Sequence: **A → B** (channelizer, the headline multi-RAT block) **→ C** (SSR, the
wideband generalization). D and E are supporting/stepping blocks pulled in as needed.
Next step after sign-off: a short A **design note** (filter spec, fixed-point plan,
golden-model + PASS harness) before any RTL.
