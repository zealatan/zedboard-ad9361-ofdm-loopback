# ISAC step 1 — OFDM Range-Doppler (sim / offline validation)

Reuse this repo's OFDM loopback waveform **as a radar**: push it through a
synthetic channel and recover a **Range-Doppler (RD) map**. This step is
algorithm validation on synthetic/offline IQ — **no hardware, no GUI, no RTL**.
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

The data $X_{m,k}$ cancels, leaving a **pure 2-D linear phase** in $(k,m)$. This is
the exact point where a *communication* signal becomes a *radar* signal.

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

## Results
![RD map 20 MHz](../results/rd_map.png)
![RD map 30.72 MSPS (HW rate)](../results/rd_map_fs30p72MSPS.png)

## Next steps (roadmap — NOT done yet)
1. Feed real captured antenna IQ (reuse the loopback RX path) instead of synthetic.
2. Measure the direct TX→RX leakage.
3. Reference-based leakage cancellation + MTI clutter removal.
4. Human-motion RD (micro-Doppler).
5. Real-time pipeline.
