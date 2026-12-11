# ISAC — OFDM Range-Doppler → real human-motion sensing

> ## Status: ISAC baseline complete ✅
> End-to-end, on real ZedBoard + FMCOMMS3(AD9361) hardware. The communication OFDM
> waveform doubles as the radar illuminator; this track is now closed as a baseline
> (next: FPGA correlator track).
>
> | milestone | result | commit |
> |---|---|---|
> | JTAG bring-up + OFDM RF **loopback BER 0**/4420 | 16-QAM, 34.8 dB link SNR | [`e5f76a7`](https://github.com/zealatan/zedboard-ad9361-ofdm-loopback/commit/e5f76a7) |
> | **Range-Doppler** pipeline validated (synthetic, offset-0) | 20 MHz + 30.72 MSPS | [`34be38a`](https://github.com/zealatan/zedboard-ad9361-ofdm-loopback/commit/34be38a) · [`5373b09`](https://github.com/zealatan/zedboard-ad9361-ofdm-loopback/commit/5373b09) |
> | **MTI** residual-floor characterization | −54.6 dB empty-room floor | [`6c53eb6`](https://github.com/zealatan/zedboard-ad9361-ofdm-loopback/commit/6c53eb6) |
> | **Real human detection** (brisk walk, control-validated) | **+15.9 dB** @ +1.6 m/s | [`82d42ae`](https://github.com/zealatan/zedboard-ad9361-ofdm-loopback/commit/82d42ae) · [`e651372`](https://github.com/zealatan/zedboard-ad9361-ofdm-loopback/commit/e651372) |
> | **Timebase unified** on the (PC) preamble correlator | HW (PC)==(A) @ sample 44097 | [`a2131e3`](https://github.com/zealatan/zedboard-ad9361-ofdm-loopback/commit/a2131e3) · [`fff7a08`](https://github.com/zealatan/zedboard-ad9361-ofdm-loopback/commit/fff7a08) |

**JTAG bring-up → OFDM RF loopback → ISAC human sensing.** The same communication
OFDM waveform that gives the BER-0 loopback (see top-level `README.md`) is reused
**unchanged as a radar**: reciprocal filtering divides out the data symbols, a 2-D
FFT forms a Range-Doppler (RD) map. Two phases:

1. **Algorithm validation (synthetic IQ)** — targets recovered at offset-0 RD bins,
   verified at 20 MHz and 30.72 MSPS.
2. **Real hardware (AD9361)** — antennas on TX1A/RX1A; empty-room leakage
   characterized, then a **live walking human detected at +15.9 dB** over a static
   control.

OFDM parameters and the active-subcarrier set are read from the same config the
loopback uses (`py_ofdm_sim.config` / `py_ofdm_sim.subcarrier`), not hardcoded.

## Signal Model

The communication OFDM waveform is reused **unchanged** as the radar illuminator.
Let $X_{m,k}$ be the transmitted frequency-domain symbol on subcarrier $k$ of
OFDM frame $m$ (slow time).

**1. Synthetic channel (frequency domain), $P$ targets.** Each target $p$ adds a
delayed, Doppler-shifted, attenuated copy plus AWGN $W_{m,k}$:

$$
Y_{m,k} \;=\; \sum_{p=1}^{P} \alpha_p\, X_{m,k}\,
\underbrace{e^{-j2\pi k\,\Delta f\,\tau_p}}_{\text{delay}\to\text{range}}\,
\underbrace{e^{+j2\pi m\,T_{\mathrm{sym}}\,f_{D,p}}}_{\text{Doppler}\to\text{velocity}}
\;+\; W_{m,k},
\qquad \tau_p=\frac{2R_p}{c},\quad f_{D,p}=\frac{2 v_p f_c}{c}.
$$

The term $e^{-j2\pi k\,\Delta f\,\tau_p}$ is a **linear phase across subcarriers**
(delay/range); $e^{+j2\pi m\,T_{\mathrm{sym}} f_{D,p}}$ is a **linear phase across
frames** (Doppler/velocity). The factor $2$ in $\tau_p,f_{D,p}$ is the two-way
(there-and-back) propagation.

**2. Reciprocal filtering** divides the data symbols out (numerically stabilized):

$$
H_{m,k} \;=\; \frac{Y_{m,k}\,X_{m,k}^{*}}{\lvert X_{m,k}\rvert^{2}+\varepsilon}
\;\approx\; \sum_{p=1}^{P}\alpha_p\,
e^{-j2\pi k\,\Delta f\,\tau_p}\,
e^{+j2\pi m\,T_{\mathrm{sym}}\,f_{D,p}} .
$$

Substituting $Y_{m,k}=\sum_p \alpha_p X_{m,k}\,e^{-j2\pi k\Delta f\tau_p}e^{+j2\pi m T_{\mathrm{sym}}f_{D,p}}$ and noting
$\dfrac{X_{m,k}X_{m,k}^{*}}{\lvert X_{m,k}\rvert^{2}}=1$, the **data $X_{m,k}$ cancels exactly** (the $+\varepsilon$
only regularizes null/guard subcarriers), leaving a **pure 2-D linear phase** in
$(k,m)$ — subcarrier-linear (range) $\times$ frame-linear (Doppler). This is the exact
point where a *communication* signal becomes a *radar* signal. The RD map (§3)
is then the 2-D FFT of that phase.

**3. Range-Doppler map** — a 2-D FFT of that linear phase:

$$
\mathrm{RD}(n,l) \;=\; \Big\lvert\, \mathrm{FFT}_{m}\!\big[\, \mathrm{IFFT}_{k}\!\big[\, H_{m,k}\,\big]\big]\,\Big\rvert^{2},
$$

subcarrier-axis IFFT $\to$ range, frame-axis FFT $\to$ Doppler.

**4. Bin $\to$ physical (the numbers to check):**

$$
\Delta R=\frac{c}{2B},\ B=N_{SC}\Delta f;\quad
\Delta v=\frac{c}{2 f_c N_{\mathrm{frame}} T_{\mathrm{sym}}};\quad
v_{\max}=\pm\frac{c}{4 f_c T_{\mathrm{sym}}};\quad
R_{\text{ISI-free}}=\frac{\mathrm{CP}\cdot c}{2 F_S}.
$$

The denominator in $v_{\max}$ is **4, not 2**: $f_{D}$ already carries the two-way
factor $2$, and the unambiguous span is $\pm \mathrm{PRF}/2=\pm 1/(2T_{\mathrm{sym}})$.

| symbol | meaning |
|---|---|
| $X_{m,k},\,Y_{m,k}$ | transmitted / received freq-domain symbol, frame $m$, subcarrier $k$ |
| $\alpha_p,\ \tau_p,\ f_{D,p}$ | target $p$ complex amplitude, round-trip delay, Doppler shift |
| $R_p,\ v_p$ | target $p$ range [m], radial velocity [m/s] |
| $\Delta f$ | subcarrier spacing $=F_S/N_{SC}$ |
| $T_{\mathrm{sym}}$ | CP-inclusive OFDM frame period $=(N_{SC}+\mathrm{CP})/F_S$ |
| $N_{SC},\ N_{\mathrm{frame}}$ | FFT size (subcarriers), number of frames (slow-time aperture) |
| $f_c,\ B,\ F_S$ | RF carrier, occupied bandwidth, sample rate |
| $\varepsilon$ | reciprocal-filter regularization (guards $\lvert X\rvert\to0$ bins) |

**Honesty — what this is and is not:**
- This runs on a **cable loopback**. There is **no physical reflector / real target**.
- Targets are **synthetic**: injected in `chan_sim` with *known* $\tau_p,\,f_{D,p},\,\alpha_p$.
- The purpose of this stage is to **validate the RD algorithm against ground truth**,
  not to detect real objects.
- Because ground truth is known, detected peaks were confirmed at **offset-0 bins**
  (both range and Doppler), **correct Doppler sign**, **PASS at SNR 20 and 10 dB**.
- Real over-the-air targets — self-interference, clutter, MTI cancellation — are the
  **next stage** (see roadmap below).

## Physics
- `dR = c / (2·B)` — **range resolution**. `B = NSC·Δf = FS` (occupied band). Smaller dR = finer range.
- `dV = (1 / (N_frame·T_sym)) · c/(2·fc)` — **velocity resolution**. Longer coherent aperture `N_frame·T_sym` = finer.
- `v_max = ± c / (4·fc·T_sym)` — **max unambiguous radial velocity** (two-way Doppler; PRF = 1/T_sym).
- `ISI-free max range = CP_LEN · c/(2·FS)` — target delay must fit inside the CP, else it leaks into the next symbol.

`T_sym = (NSC + CP_LEN)/FS` is **CP-inclusive** and is used only for the Doppler
(slow-time) axis; range (fast-time) uses the per-sample grid `1/FS`. The two are
kept strictly separate in the code.

## Parameters (both rates verified)
| | 20 MHz (`OFDMConfig.FS`) | 30.72 MSPS (AD9361 HW) |
|---|---|---|
| dR (range res) | 7.50 m | 4.88 m |
| T_sym (CP incl.) | 14.40 µs | 9.375 µs |
| dV (velocity res) | 16.94 m/s | 26.02 m/s |
| v_max | ±2168.6 m/s | ±3331.0 m/s |
| ISI-free max range | 239.8 m | 156.1 m |

Common to both: NSC=256, CP=32, 16-QAM, fc=2.4 GHz, N_frame=256, active subcarriers 253/256 (DC/reserved bins [0,127,128] nulled).

## Result — judged by numbers, not by the picture
Two targets, **detected peak lands on the theoretical bin (offset 0), Doppler sign
correct, at both SNR 20 dB and 10 dB** (30.72 MSPS run shown; 20 MHz also offset 0):

| tgt | INJECTED | DETECTED | THEORY | Δbin (R,v) | sign |
|---|---|---|---|---|---|
| A (near, approaching) | 60 m, +120 m/s | 58.55 m, +130.1 m/s | 58.55 m, +130.1 m/s | 0, 0 | ✓ |
| B (far, receding) | 120 m, −240 m/s | 121.99 m, −234.2 m/s | 121.99 m, −234.2 m/s | 0, 0 | ✓ |

(Detected values equal the theoretical bin centers; the injected value is sub-bin,
so it lands within ±dR / ±dV — this is the pass criterion, asserted in code.)
`run_demo.py` prints this table and `assert`s each target within ±1 bin + correct
sign; on failure it hints to check `v_max = c/(4·fc·T_sym)` (two-way) and `delay ≤ CP`.

## Run
```bash
python isac_rd/run_demo.py                 # 20 MHz (config default)
python isac_rd/run_demo.py --fs 30.72e6     # AD9361 hardware sample rate
python isac_rd/run_demo.py --fc 5.8e9 --n-frame 512   # other overrides
```
Files: `chan_sim.py` (delay/Doppler/atten/AWGN channel), `rd_processing.py`
(stabilized reciprocal filter `Y·conj(X)/(|X|²+eps)` + active-bin mask → range
IFFT → Doppler FFT), `run_demo.py` (config read, frame gen, verification, plots).

## Results (synthetic)
![RD map 20 MHz](../results/rd_map.png)
![RD map 30.72 MSPS (HW rate)](../results/rd_map_fs30p72MSPS.png)

## Hardware measurement (real AD9361)

Antennas on TX1A/RX1A (physically isolated). The radar OFDM waveform is transmitted
cyclically (`tools/isac_setup_tx.sh`) and the RX captured RX-only (`isac_rd/capture.py`);
analysis reuses `mti_analysis.py`. For slow walking the sample rate is dropped to
**3.84 MSPS** — Doppler resolution is set by the *aperture time* $N\,T_{\mathrm{sym}}$, so a
lower $F_S$ gives $8\times$ finer $\Delta v$ (0.81 m/s) for the **same buffer/transfer**.

| measurement | result |
|---|---|
| 16-QAM OFDM RF loopback (TX1A→cable→RX1A) | **BER 0/4420**, link EVM 1.8% (34.8 dB SNR) |
| empty-room leakage stationarity | **σ = 0.0058 rad**, CFO ≈ 0 (LO-coherent) |
| MTI residual floor (leakage cancellation) | **−54.6 dB** (0-Doppler column −96.7 dB) |
| body effect (sitting next to antenna vs next room) | only **−1.1 dB** (leakage dominates) |
| **walking human — reference subtraction vs 4-static control** | **+15.9 dB @ +1.6 m/s (approaching) → (A)** |
| walking human — MTI only | **+4.7 dB** (marginal) |

**Key finding.** It is monostatic with a **shared LO** → CFO ≈ 0, so the direct TX→RX
leakage sits in a **deep 0-Doppler null**. That means leakage is removed by a *simple
empty-room reference subtraction* — **no adaptive SIC required** — and a real walking
human is then isolated at **+15.9 dB** over a 4-capture static-static control.
A 1st-order **MTI alone is *not* the robust detector** (only +4.7 dB): its high-pass
response $|1-e^{-j2\pi f_D T_{\mathrm{sym}}}| = 2\lvert\sin(\pi f_D T_{\mathrm{sym}})\rvert$ nulls the slow
walker together with the leakage. The original hypothesis was "SIC will be needed";
the measurement refined it: *adaptive* SIC is unnecessary, but **reference
subtraction (a simple static SIC), not MTI, is what detects the human.** Validation
discipline matters — a slow walk gave only +4 dB at ±1 bin (ambiguous, retracted);
the brisk walk gives +15.9 dB across multiple bins, cleared against a static control.

![walking detection vs static control](../results/walking_detection.png)

## Timebase — unified on the communication preamble correlator

ISAC now rides on **one** timebase: the same **(PC) PHY preamble correlator** the
communication link uses for frame sync (m-sequence + gold-sequence blocks,
`py_ofdm_sim.sync`, the verified port of the `RTL_SYNC_PHASE5/ref` C golden). The
framed radar waveform (`artifacts/isac/tx_radar_framed.bin`, built by `tx_framed.py`)
prepends those two sync blocks to the identical data frames; `align.py` detects the
m-block, and ISAC slices the data frames (`data_start_frame=2`) from there.

The earlier **(A) full-buffer circular cross-correlation** (`analyze_empty_room.frame_align`)
matched the *entire* known TX — it needed no preamble, which is exactly why it existed
before the waveform was framed: a **crutch** for the pre-framing era. It is **kept, not
deleted**, behind `--use-legacy-align`, because it is the independent **equivalence
reference**: both methods reduce to one integer `m_start`, so a regression simply checks
`m_start_PC == m_start_A`.

Equivalence is verified end-to-end:
- **Offline** (`verify_timebase.py`): for every circular shift the two correlators report
  the frame-0 sample identically; robust to 0 dB SNR.
- **Hardware** (`verify_timebase_hw.py`, `analyze_framed.py`): on a real empty-room
  capture (PC) locks at **peak/med 18.9** (3 periods, 0-sample spread) and **(PC)==(A) at
  sample 44097**; the preamble does not disturb RD (leakage at 0 m/0 Hz, σ = 0.0053 rad,
  1st-order MTI floor −51.3 dB — same regime as the pre-framing empty room 0.0058 / −54.6).

Run the main (PC)-based analysis (add `--use-legacy-align` to cross-check against A,
`--synth` for the 2-target offset-0 regression):
```bash
python isac_rd/analyze_framed.py data/framed_empty_*.npz      # (PC) default
python isac_rd/analyze_framed.py data/framed_empty_*.npz --use-legacy-align   # (A) reference
python isac_rd/analyze_framed.py --synth                       # synthetic 2-target offset-0
```

### Hardware troubleshooting — RF calibration
If frame correlation suddenly collapses (frame_align peak/med 304 → ~4) and the RX
spectrum goes **one-sided** (e.g. −15..+0.4 MHz instead of the full ±13 MHz) while all
settings read correct (fs 30.72, BW 30 MHz, LO 2.4 GHz, gain OK), the AD9361 **RF
quadrature / image calibration** has been corrupted by **repeated fresh JTAG reloads**
(several in a row without a cold boot). JTAG/soft reset does **not** reset the chip's RF
cal — only a **full cold power cycle** does. Recovery check: reload the original
`tx_radar.bin` and confirm `frame_align` peak/med ≈ 304 with a full-band spectrum. A
single clean load after the cold boot keeps cal good.

## Future work (not blocking)
The ISAC baseline above is **complete and frozen**; none of the following is required
for it and **none is being pursued now** (the project is moving to the FPGA correlator
track). Listed for the record:
1. **Framed walking re-verification** — re-run the +15.9 dB human detection on the
   preamble-framed waveform through the unified (PC) timebase (baseline used the
   legacy path; equivalence is already proven, so this is confirmation, not a gap).
2. **NN-based interference cancellation** — learned self-interference / clutter removal
   to push the residual floor below the −54.6 dB static-SIC level.
3. **Super-resolution (SSR)** — sub-bin range/Doppler (MUSIC/ESPRIT or compressed
   sensing) beyond the FFT grid.
4. (background, previously noted) adaptive SIC, better TX/RX antenna isolation, longer
   aperture / higher $f_c$, Ethernet + ADI Linux for streaming, camera ground-truth.
