# Flexible sync-correlator architecture — ZedBoard native, RFSoC-scalable

**Reframe of "picture 2".** Instead of force-porting the ZCU216 MEYR 512-FFT core to
xc7z020, design a **lightweight preamble-sync correlator native to ZedBoard + AD9361**,
written so that the **same architecture scales to RFSoC by parameter/instance change,
not rewrite**: `1 sample/clock → N samples/clock` via a parameter `L`, and
`single-rate → multi-rate` by inserting a reserved resampler block.

RTL comes later. This is the pre-RTL design note. The ZCU216 tree and the ISAC code
are read-only references; nothing here modifies them. All outputs live in
`rtl_zedboard/`.

Budget anchor — **xc7z020clg484-1**: 220 DSP48E1, 140 BRAM36, 53.2k LUT, ~100–150 MHz
fabric. DSP figures are estimates (no synth here).

---

## 1. Scalability principles (design-time, not retrofit)

| Principle | ZedBoard instance | RFSoC instance | Mechanism |
|---|---|---|---|
| SSR: 1 spc → N spc | `L = 1` | `L = N` | `L`-lane parallel polyphase; `L=1` degenerates to scalar |
| single-rate → multi-rate | rate-adapter = pass-through | rate-adapter = polyphase resampler(s) | reserved AXIS slot **before** the correlator |
| no hardcoding | all sizes are params | same RTL, new params | `W, LCORR, NSC, CP, SYM_LEN, P_PRE, NRAT, L` |
| ZedBoard = a special case | `L=1`, single-rate instance of the general block | — | the general block *contains* the ZedBoard config |

The target property: moving ZedBoard → RFSoC is **changing parameters and instantiating
reserved blocks**, never editing the core datapath.

---

## 2. Minimal function (what the block must do)

Lock Mesh's **framed ISAC preamble** — the m-sequence sync block (SEQ_LEN = 127, BPSK
on subcarriers 55..181 of a 256-subcarrier OFDM symbol, CP 32 → a 288-sample block)
that `tx_framed.py` prepends — and output the **frame-0 sample index** so ISAC/comm can
slice data frames from there. This is exactly what the SW **(PC)** correlator did
yesterday (`py_ofdm_sim.sync.detect_sync_start_by_correlation`, which locked the real
framed capture at sample 44097 with peak/med **18.9**). The PL block reproduces that in
hardware.

**Explicitly NOT** the full MEYR chain. MEYR adds CP auto-correlation + a 512-pt
double-FFT integer-CFO estimator. For ZedBoard sync-lock we need **only timing
acquisition** (the matched-filter peak), which is far lighter. Integer-CFO (the FFT
path) is a *reserved RFSoC expansion*, not built now.

---

## 3. Lightweight core = parameterized matched-filter correlator

The SW (PC) metric is a sliding complex cross-correlation of rx against the known
P_PRE-sample preamble block: `metric[k] = |Σ_n rx[n+k]·conj(ref[n])|`, argmax → m_start.
In hardware that is a **complex FIR matched filter** (taps = `conj(ref)`) + a streaming
peak detector. Chosen over the FFT-correlation structure because a time-domain FIR is
**the naturally SSR-parallelizable primitive** (parallel polyphase FIR is standard;
FFT-SSR is research-grade) — i.e. it scales to RFSoC cleanly, which is the whole point.

**Fit lever = `LCORR` (number of taps actually correlated).** Full length P_PRE = 288
is too large for 1 spc on xc7z020 (see §6); a shorter window trades peak sharpness for
DSP. Peak/med scales ≈ √LCORR for a white-ish reference, so from the measured 18.9 at
288:

| LCORR | est. peak/med (√ scaling from 18.9@288) | physical complex-MACs @1spc (fold F≈4) | ~DSP48 |
|---|---|---|---|
| 288 (full) | 18.9 | 72 | ~216–288 (does **not** fit) |
| 128 | ~12.6 | 32 | ~96–128 |
| **64 (ZedBoard default)** | **~8.9** | **16** | **~48–64** |
| 32 | ~6.3 | 8 | ~24–32 |

LCORR = 64 keeps peak/med (~9) comfortably above the lock threshold (we used ≥4) while
fitting easily. `LCORR` is a parameter; RFSoC (with L-lane parallelism) can run full
length.

**Folding.** fabric/clk ÷ sample-rate ≈ 150 MHz / 30.72 MHz ≈ 4.9 → one physical
complex-MAC can time-share ~4 taps/sample at 1 spc. So physical MACs ≈ ⌈LCORR/F⌉; the
tap memory is full LCORR in BRAM/LUTRAM.

---

## 4. Block diagram & module boundaries (where scaling plugs in)

```
AD9361 I/Q (16b, 30.72 MSPS, 1 spc)
        │
        ▼
┌───────────────────┐   ← RESERVED multi-rate slot. ZedBoard: identity (wire).
│   rate_adapter     │     RFSoC: polyphase resampler(s) → per-RAT rate.  AXIS in/out.
└───────────────────┘
        │  AXIS {I,Q}, rate R
        ▼
┌───────────────────┐   ← SSR slot. L=1: wire. L=N: 1→N sample gearbox (CDC optional).
│  sample_gearbox    │     emits L samples/clock.
└───────────────────┘
        │  L lanes
        ▼
┌───────────────────┐   ← CORE. params {W, LCORR, L, P_PRE, ref ROM}.
│  preamble_corr     │     L-lane polyphase complex matched filter vs conj(m-preamble).
└───────────────────┘     L=1 → scalar folded FIR; L=N → N parallel lanes + combine.
        │  |corr| stream (+ running median/threshold)
        ▼
┌───────────────────┐   params {WINDOW, HIT_COUNT, period P}.
│  peak_detector     │     streaming argmax + peak/med; emits m_start (mod period).
└───────────────────┘
        │  m_start, peak_metric, lock
        ▼
┌───────────────────┐   params {NSC, CP, SYM_LEN, DATA_START_FRAME}.
│  frame_slicer      │     m_start → data_start; AXIS-tag the data frames.
└───────────────────┘
        │
        ▼
┌───────────────────┐   ← RESERVED branch. ZedBoard: single path (ISAC/comm).
│  multi_rat_demux   │     RFSoC: route to ISAC / IRAT / NTN processors. Interface only.
└───────────────────┘
        ▼  AXI-Lite (params, status: m_start/peak/lock) + AXIS (tagged frames) → DMA/PS
```

Every boundary is an **AXI-Stream (+ AXI-Lite control)** cut, so a stage can be swapped
or widened without touching its neighbours. The two grey slots (`rate_adapter`,
`multi_rat_demux`) are **built as pass-throughs now** and populated on RFSoC.

---

## 5. Parameterization scheme

| Param | Meaning | ZedBoard | RFSoC | Scales |
|---|---|---|---|---|
| `L` | samples/clock (SSR) | 1 | N (2/4/8) — **L=1 & L=2 full sync chains verified**: timing (`preamble_corr_ssr` §10 / ternary 0-DSP `preamble_corr_tern` §11) **and end-to-end CFO est+correct** (`sync_top_l1` §12, `sync_top_l2` §13 — 2 samples/clock, de-interleaved output bit-exact to L=1) | gearbox width + corr lanes + peak compare tree + CP-autocorr lanes + NCO ×L + rotator ×L |
| `LCORR` | correlator taps | 64 | up to P_PRE (full) | MAC array + tap ROM |
| `taps` | 16-bit (DSP) **or ternary {−1,0,+1}** (sign-select, 0 DSP) | ternary fits xc7z020 at L=2 | 16-bit on RFSoC (DSP-rich) | MUL array vs adder tree |
| `W` | IQ bit width | 16 | 16–18 | datapath width |
| `NSC, CP, SYM_LEN` | OFDM geometry | 256, 32, 288 | same / reconfig | slicer + ref gen |
| `P_PRE` | preamble block length | 288 | same | ref ROM depth |
| `NRAT` | # concurrent RAT branches | 1 | ≥2 | multi_rat_demux fan-out |
| `R_IN:R_OUT` | rate-adapter ratio | 1:1 (identity) | arbitrary L/M | polyphase resampler |

Nothing is hardcoded; the ZedBoard build is `{L=1, LCORR=64, NRAT=1, rate 1:1}`.

---

## 6. RFSoC expansion points (reserved as interfaces, not built)

1. **SSR (`L=1→N`).** `sample_gearbox` + `preamble_corr` are written L-lane from day one;
   L=1 synthesizes to the scalar path. On RFSoC set L=N → N-lane parallel polyphase FIR
   + an N-wide peak-compare tree. This is the direct generalization of the 1-spc path
   (and of the ZCU216 correlator's 1-spc limitation).
   **Status: L=2 lane datapath built and functionally verified** (`preamble_corr_ssr.v`,
   interleaved metric bit-exact to golden on N=70 / synthetic D / real capture; m_start
   44097 / D; 2.0 samples/clock — `synth_results.md §10`). The 16-bit L=2 @ LCORR=64 is
   512 DSP (RFSoC-class, > xc7z020's 220). **The HW N-wide peak-compare path is now built**
   (`peak_detect_l2.v`, §11) — no longer SW serialization — and the **xc7z020-fit path is the
   ternary config C** (`preamble_corr_tern.v`, **0 DSP**, L=1 & L=2 both bit-exact, m_start
   44097/D, 1.0/2.0 spc, 6-seed invariant — §11). ZedBoard real-time stays `L=1`
   (`corr_top_stream` for 16-bit, or `corr_top_tern` L=1 for the DSP-free variant).
2. **Multi-rate (`rate_adapter`).** Reserved AXIS slot ahead of the correlator; identity
   on ZedBoard. On RFSoC insert a polyphase resampler (see `../multirate_arch/design.md`,
   Topic A) to feed the correlator at a chosen per-RAT rate — enabling the multi-rate
   ISAC (full-rate comm + decimated long-aperture sensing from one capture).
3. **Multi-RAT branch (`multi_rat_demux`).** Reserved post-sync fan-out; single path on
   ZedBoard. On RFSoC route the synchronized stream to ISAC / IRAT / NTN processors
   (NRAT≥2).
4. **Integer-CFO (optional).** If needed later, the MEYR FFT estimator attaches **after**
   `preamble_corr` as an optional sibling — reserved, not required for sync-lock.

Each is a module boundary with a defined AXIS/param contract → scaling = instantiate /
re-parameterize, **not rewrite**.

---

## 7. ZedBoard resource budget (estimate)

| Block | DSP48 | BRAM36 | Note |
|---|---|---|---|
| `rate_adapter` (identity) | 0 | 0 | wire |
| `sample_gearbox` (L=1) | 0 | 0 | wire |
| `preamble_corr` (LCORR=64, L=1) | ~48–64 | 1–2 | folded complex MF + tap ROM |
| `peak_detector` | 0 | 0–1 | running median/threshold + argmax |
| `frame_slicer` | 0 | 0–1 | counters |
| **core total** | **~48–64** | **~2–4** | **≈ 22–29% of 220 DSP** |

Leaves ample room (~150 DSP) for the `axi_ad9361` interface + AXI-DMA + headroom —
consistent with the earlier finding that LUT, not DSP, is the tight resource on xc7z020.

---

## 8. PASS criteria

1. **Hardware lock (SW→PL parity).** On the ZedBoard PL, run `preamble_corr` on the
   **real framed capture** (`data/framed_empty_20261121_000753.npz`) and recover
   `m_start` equal to the SW (PC) result (**44097 mod period**) with **peak/med ≥ 4**
   (expect ~9 at LCORR=64). I.e. do in PL what (PC) did in SW yesterday.
2. **Golden bit-match.** The PL fixed-point correlation metric matches a NumPy/C
   fixed-point golden of the same matched filter, **≤ 1–2 LSB**, over a stored stimulus
   vector (same discipline as the ZCU216 C↔NumPy↔RTL gates, but our own golden).
3. **Parameter sanity.** Build also at `L=1, LCORR=128` (and elaborate-only at `L=2`) to
   prove the parameterization compiles — evidence the RFSoC scaling path is real, not
   aspirational.

---

## 9. Next (after sign-off, still pre-RTL → then RTL)

- A one-page **micro-architecture spec** for `preamble_corr`: fixed-point plan (tap
  quantization, accumulator growth, metric width), fold schedule, tap-ROM generation
  from the framed preamble, and the golden-vector harness — then RTL.
- The golden generator reuses `isac_rd/` preamble generation (read-only) to emit the
  tap ROM + stimulus + expected metric, so PL and SW share one source of truth.
