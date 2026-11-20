# ISAC step 1 — OFDM Range-Doppler (sim / offline validation)

Reuse this repo's OFDM loopback waveform **as a radar**: push it through a
synthetic channel and recover a **Range-Doppler (RD) map**. This step is
algorithm validation on synthetic/offline IQ — **no hardware, no GUI, no RTL**.
OFDM parameters and the active-subcarrier set are read from the same config the
loopback uses (`py_ofdm_sim.config` / `py_ofdm_sim.subcarrier`), not hardcoded.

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
