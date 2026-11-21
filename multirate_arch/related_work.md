# Multi-rate ISAC — prior-art scan & novelty assessment

**Purpose:** gauge whether a "multi-rate ISAC architecture" (one commodity radio
running full-band communication **and** a separate, on-fabric-resampled lower-rate
long-aperture sensing stream, with the rate↔Doppler-aperture tradeoff **measured**)
has an arXiv/preprint opening, or whether the space is taken.

**Caveat on method:** this is a *web-level* scan (Nov 2026), not a systematic
IEEE Xplore / full arXiv review. Treat the verdict as "plausible/narrow gap," not
"confirmed empty." A proper novelty claim needs a deeper citation search before
drafting.

---

## 1. Landscape by angle (key papers)

### (a) Hardware OFDM-ISAC measured prototypes — **crowded**
| Work | Yr | One line |
|---|---|---|
| [OpenISAC: Open-Source Real-Time OFDM-ISAC platform](https://arxiv.org/pdf/2601.03535) | 2026 | USRP B200/X400, real-time OFDM comm+sensing; open platform. **Single baseband rate.** |
| [OFDM-ISAC over Data Payloads: MSE, Constellation, Experimentation](https://arxiv.org/pdf/2608.15564) | 2026 | AD9363 SDR, 2.4 GHz, 20 MHz BW, 60 MSPS, 512 SC; OTA range-Doppler. **Single-rate.** (≈ my exact hardware class) |
| [ISAC Prototype for Multi-Domain Cooperative Networks](https://arxiv.org/html/2410.22956) | 2024 | 28 GHz, SDR + FPGA + x86, 95 MHz BW; real-time video + range/Doppler/angle/localization. |
| [SDR-Empowered Environment Sensing w/ OTFS-ISAC](https://arxiv.org/pdf/2507.01427) | 2025 | SDR OTFS-ISAC OTA validation. |
| [ofdm-isac-pluto-gnuradio](https://github.com/AmirrezaPiriMW/ofdm-isac-pluto-gnuradio) | — | ADALM-Pluto, QPSK + range-Doppler + micro-Doppler, OS-CFAR. **Sim-validated**, commodity SDR. |

→ **"Communication OFDM waveform reused as radar, measured on commodity SDR" is well
established** (incl. on AD9363/Pluto, the same class as ZedBoard+AD9361). My loopback
BER0 → RD → MTI → human detection is **solid engineering but not novel as a result.**

### (b) Lower-rate / sub-Nyquist sensing — **adjacent, different framing**
| Work | Yr | One line |
|---|---|---|
| [OTFS-ISAC with Sub-Nyquist ADC Sampling Rate](https://arxiv.org/pdf/2502.04663) | 2025 | Digital sub-Nyquist sensing, no analog-front-end change, UE-side. |
| [Phased-Array Sub-Nyquist Joint Spectrum Sensing + DoA](https://arxiv.org/pdf/1710.00773) | 2017 | Sub-Nyquist wideband sensing. |

→ The idea "lower the sampling rate for the sensing path" **exists**, but framed as
**ADC/compression savings** (sub-Nyquist, compressed sensing), **not** as a
*simultaneous dual-rate* scheme that trades rate for **Doppler aperture** at fixed
buffer. Related but not the same hook.

### (c) Bandwidth–Doppler–aperture tradeoff — **known theory**
| Work | Yr | One line |
|---|---|---|
| [Rethinking ISAC: Near Field Meets Wideband](https://arxiv.org/abs/2311.11416) | 2023 | Wideband/near-field sensing-comm tradeoff analysis. |
| [Wideband ISAC: Spectral Efficiency & Signaling](https://arxiv.org/html/2509.24097) | 2025 | Wideband sensing-comm tradeoff is sharper than narrowband; wideband needs a dedicated sensing signal. |
| [ISAC in 3GPP: Standardization, Evaluation, Experimental Validation toward 6G](https://arxiv.org/pdf/2610.22995) | 2026 | Standards + eval + experiments. |

→ "More bandwidth → finer range; longer coherent interval → finer Doppler" is
**textbook/surveyed**. The *tradeoff itself* is not novel; a **measured, on-one-radio
demonstration** of exploiting it via rate reconfiguration might be.

### (d) Polyphase channelizer / arbitrary-rate SRC on FPGA — **mature, decades old**
| Work | Yr | One line |
|---|---|---|
| [A Practical FPGA Architecture for Arbitrary-Ratio SRC](https://www.researchgate.net/publication/272040001_A_Practical_FPGA-Based_Architecture_for_Arbitrary-Ratio_Sample_Rate_Conversion) | — | Arbitrary-ratio resampler on FPGA. |
| [Polyphase Filter Banks for Embedded SR Changes in Radio Front-Ends](https://www.researchgate.net/publication/256502768) | — | harris-style PFB embedded rate change. |
| [CCAT Polyphase Synthesis FB on FPGA (sub-mm astronomy)](https://arxiv.org/pdf/2502.00231) | 2025 | Multi-rate PFB on FPGA, different domain. |
| [Reconfigurable Radar Signal Processing Accelerator for ISAC (Zynq MPSoC)](https://arxiv.org/html/2303.01702) | 2023 | ISAC RSP on Zynq; 3D localization accel. |

→ The multi-rate DSP machinery (polyphase resampler, PFB channelizer, Farrow) is
**fully mature** and used in software radio / radar / astronomy. **Not novel as DSP.**
The potential novelty is the *application* (dual-rate ISAC), not the block.

---

## 2. Does my angle overlap, or is there a gap?

My angle = **one commodity radio, one capture → full-rate communication AND an
on-fabric polyphase-decimated lower-rate long-aperture sensing stream,
simultaneously, with the rate↔aperture↔resolution tradeoff quantified by
measurement.**

Breaking it against the landscape:
- **Waveform-as-radar on SDR** → taken (a).
- **Lower-rate sensing** → taken, but as sub-Nyquist/compression (b), not dual-rate aperture.
- **Rate/aperture tradeoff** → taken as theory (c), not as a measured single-radio demo.
- **On-FPGA polyphase/channelizer** → taken as a generic block (d), not wired into an ISAC comm+sensing rate split.

**The specific *combination* — measured, commodity-SDR, dual-rate (comm full / sensing
decimated-on-fabric) ISAC that quantifies the rate↔Doppler-aperture tradeoff — I did
not find occupied.** Each ingredient exists; the assembled dish appears unclaimed.

## 3. "Measured hardware + rate tradeoff quantified" — has anyone?

Short answer from this scan: **mostly no, in this exact form.**
- The hardware ISAC prototypes (a) are **single-rate** — they pick one baseband rate
  and measure range-Doppler at it; they do not reconfigure rate to trade aperture.
- The lower-rate work (b) is largely **simulation or sub-Nyquist reconstruction**, not
  a measured "same buffer, N× longer aperture at 1/N rate" demonstration.
- The tradeoff papers (c) are **analysis/theory**, occasionally with OTA validation of
  a fixed configuration, not a *swept* rate-vs-aperture measurement.

So the empirical hook — **"on real hardware, dropping the sensing rate N× buys N×
Doppler aperture in the same transfer, and here is the measured range/velocity
resolution curve"** — looks under-served. (Consistent with my ISAC work, where the
30.72→3.84 MSPS drop for the walking capture was done crudely by reprogramming the
AD9361, not on-fabric — nobody seems to have done the on-PL simultaneous version.)

## 4. Novelty verdict

**arXiv angle: WEAK-to-MODERATE, and entirely dependent on framing.**

- ❌ **Not** publishable as: "OFDM waveform as radar on SDR" (done), "the
  bandwidth/Doppler tradeoff" (surveyed theory), "a polyphase resampler on FPGA"
  (textbook). Framed any of these ways, a reviewer says "known pieces."
- ◐ **Plausible as an experimental / systems preprint** if the hook is the
  **measurement of a reconfigurable dual-rate ISAC front-end on commodity hardware**:
  one radio, on-fabric polyphase producing comm-rate + sensing-rate streams
  concurrently, with a **swept, measured rate↔aperture↔resolution tradeoff** and a
  concrete "same buffer → N× aperture" result. That specific empirical contribution is
  what the surveyed work does not show.

**Freshest framing (most defensible):**
> *"A reconfigurable multi-rate ISAC front-end on a commodity SDR: deriving
> simultaneous full-rate communication and fabric-decimated long-aperture sensing from
> a single capture, with the sample-rate / Doppler-aperture / range-resolution tradeoff
> characterized by measurement."*
Position as **experimental architecture** (workshop / arXiv systems preprint), **not
theory**. The engineering credibility layer (JTAG-only bring-up, from-scratch libiio,
bit-exact golden verification, honest limits) strengthens the *demonstration*, though
it is not itself the novelty.

**Caveats to resolve before claiming novelty:**
1. Deeper IEEE Xplore / arXiv listing search (this was web-level only).
2. Check whether any **DFE / reconfigurable-radio** paper (not ISAC-labeled) already
   does "simultaneous multi-rate streams from one capture" — the channelizer/
   multi-standard-receiver literature (d) is the real risk of being scooped.
3. Confirm the tradeoff hasn't been *measured* (vs analyzed) in a 2025–2026 ISAC
   experimental paper not surfaced here.

**Bottom line:** there is a *narrow, experiment-shaped* opening — not a wide-open
theory gap. Worth a focused deeper search before committing; if it holds, the paper is
an **experimental systems contribution**, with the measured rate↔aperture tradeoff on
commodity hardware as the single defensible novelty.

---

## Sources
- [OpenISAC (2601.03535)](https://arxiv.org/pdf/2601.03535)
- [OFDM-ISAC over Data Payloads (2608.15564)](https://arxiv.org/pdf/2608.15564)
- [ISAC Prototype Multi-Domain (2410.22956)](https://arxiv.org/html/2410.22956)
- [SDR OTFS-ISAC sensing (2507.01427)](https://arxiv.org/pdf/2507.01427)
- [ofdm-isac-pluto-gnuradio (GitHub)](https://github.com/AmirrezaPiriMW/ofdm-isac-pluto-gnuradio)
- [OTFS-ISAC Sub-Nyquist ADC (2502.04663)](https://arxiv.org/pdf/2502.04663)
- [Sub-Nyquist Joint Spectrum/DoA (1710.00773)](https://arxiv.org/pdf/1710.00773)
- [Rethinking ISAC: Near Field Meets Wideband (2311.11416)](https://arxiv.org/abs/2311.11416)
- [Wideband ISAC Spectral Efficiency (2509.24097)](https://arxiv.org/html/2509.24097)
- [ISAC in 3GPP toward 6G (2610.22995)](https://arxiv.org/pdf/2610.22995)
- [Reconfigurable Radar SP Accelerator for ISAC, Zynq (2303.01702)](https://arxiv.org/html/2303.01702)
- [FPGA Arbitrary-Ratio SRC](https://www.researchgate.net/publication/272040001_A_Practical_FPGA-Based_Architecture_for_Arbitrary-Ratio_Sample_Rate_Conversion)
- [Polyphase FB Embedded SR Changes](https://www.researchgate.net/publication/256502768)
- [CCAT Polyphase FB on FPGA (2502.00231)](https://arxiv.org/pdf/2502.00231)
