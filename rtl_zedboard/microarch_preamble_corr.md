# `preamble_corr` micro-architecture spec (pre-RTL, final)

Core of the flexible sync correlator (`arch_design.md`, commit a870a53). Target
instance: **L=1, LCORR=64 complex matched filter + streaming peak detector**, input =
`axi_ad9361` 16-bit I/Q @ 30.72 MSPS 1 spc, reference = the m-sequence preamble
(block 0 of the framed TX, SEQ_LEN 127 on active bins 55..181). Goal: reproduce in PL
the correlation that SW **(PC)** used to lock the real capture at sample **44097**
(peak/med 18.9). RTL comes after this spec is approved. ZCU216 / ISAC code untouched.

Notation: `Sn` = signed n-bit, `Un` = unsigned n-bit. `Wd`=input width, `Wc`=coeff
width, `LCORR`=taps, `L`=samples/clock.

---

## 1. Fixed-point plan  ⟵ VERIFY THIS

### Formats
| Signal | Format | Range (magnitude) | Notes |
|---|---|---|---|
| Input I,Q (`Wd=16`) | **S16** | ≤ 2^15 | axi_ad9361; 12-bit ADC in a 16-bit container, but treated as full S16 |
| Tap coeff I,Q (`Wc=16`) | **S16, Q15** | ≤ 2^15−1 | `conj(ref)`, normalized so max(|Re|,|Im|)→ 2^15−1 (§3) |

### Bit growth (the calculation to check)
| Stage | Operation | Max magnitude | Width |
|---|---|---|---|
| real multiply | `xr·cr` (S16×S16) | 2^15 · 2^15 = **2^30** | **S32** |
| complex product (re) | `xr·cr − xi·ci` | 2·2^30 = **2^31** | **S33** |
| complex product (im) | `xr·ci + xi·cr` | 2·2^30 = **2^31** | **S33** |
| accumulate LCORR=64 | Σ of 64 S33 terms | 64·2^31 = **2^37** | needs S39 → **+1 guard = S40** |
| magnitude metric | α-max-β-min(acc_re,acc_im) | ≤ 2^37·1.375 < 2^38 | **U40** (headroom) |

**General formula (parameterized, not hardcoded):**
```
ACC_W = (2·Wd) + 1 + clog2(LCORR) + GUARD
      =   32    + 1 +     6       +   1    = 40     (for Wd=16, LCORR=64, GUARD=1)
```
- `2·Wd = 32` — real 16×16 product.
- `+1` — the complex subtract/add (one extra bit).
- `clog2(LCORR) = clog2(64) = 6` — accumulation growth.
- `GUARD = 1` — overflow margin.
- → **ACC_W = 40 bits** per real/imag component. (Independently matches the ZCU216
  wrapper's `ACC_WIDTH=40` — a cross-check.) At LCORR=128 the formula gives ACC_W=41.

DSP48E1 P-register is 48-bit, so S40 accumulates natively with 8 bits to spare — **no
intermediate rounding inside the MAC** (full precision maintained through the sum).

### Rounding / truncation points
- **None inside the complex MAC** — products (S33) and accumulation (S40) are exact.
- **Magnitude** uses the multiplier-free **α-max-β-min** approximation (no sqrt, no
  square): `|z| ≈ max(|re|,|im|) + 3/8·min(|re|,|im|)` with `3/8 = (>>2)+(>>3)`. Output
  U40. This is the ONLY approximation; it is exact-reproducible in integer (golden uses
  the identical expression), so RTL==golden is bit-exact despite the ~4% magnitude error
  vs true `|z|`.
- **Metric for the peak detector**: keep the top `Wm=24` bits of the U40 magnitude
  (`metric = mag[39:16]`, a fixed right-shift of 16). Mirrored in the golden. (Shift is a
  parameter `MAG_SHIFT`.)

### What the ≤1–2 LSB tolerance means (important)
Two different comparisons — do not conflate:
1. **RTL ⟷ fixed-point golden = BIT-EXACT (0 LSB).** Same integer ops (S16→S33→S40→
   α-max-β-min→shift). This is the real PASS gate.
2. **Fixed-point golden ⟷ SW (PC) float** — differs only by quantization. Guarantee:
   **`m_start` identical (0 samples)**; the metric peak value agrees with the float
   correlation within the input/coeff quantization (~≤2 LSB at the 16-bit coeff level).
   The peak/med *ratio* is not bit-compared (PL uses a leaky-floor, not a true median —
   §4), only the **lock decision and `m_start`** are required to match SW.

---

## 2. Fold schedule (1 spc → time-multiplexed MAC)

- Input: 30.72 MSPS, 1 spc. Fabric target **≥ 122.88 MHz** (= 4·30.72) so **F_fold = 4**
  fabric cycles per input sample. (At a conservative 100 MHz, F_fold=3 → see table.)
- A sliding matched filter emits **one 64-tap result per input sample**. Fold it onto
  `P_MAC = ⌈LCORR / F_fold⌉` physical complex-MACs, each handling F_fold taps across
  F_fold cycles into a shared accumulator; result emitted once per input sample.

| F_fold | fabric needed | P_MAC = ⌈64/F⌉ | DSP (3/cMAC Karatsuba … 4/cMAC naive) | fits 220? |
|---|---|---|---|---|
| **4** | ≥122.88 MHz | **16** | **48 … 64** | ✅ (≈22–29%) |
| 3 | ≥92.16 MHz | 22 | 66 … 88 | ✅ |
| 1 (full parallel) | ≥30.72 MHz | 64 | 192 … 256 | ✗ |

**Recommend F_fold=4** (16 complex MACs, 48–64 DSP), fabric 123–150 MHz.

**Datapath.** A `LCORR`-deep complex sample shift register (circular buffer). Each fabric
cycle the 16 MACs read 16 (sample, tap) pairs; over 4 cycles they cover all 64 taps and
dump into the S40 complex accumulator pair; the accumulator is magnitude-approximated
and handed to the peak detector; the shift register advances by 1 and the tap phase
resets. Fully pipelined — throughput = 1 corr output / 4 cycles = 1 / input sample.

**AXIS timing.** `s_axis_tready = 1` steady (fabric ≥ 4× sample rate, so the consumer is
never the bottleneck); one input accepted per 4 cycles. No backpressure to the AD9361
path in normal operation; a 2-deep skid buffer absorbs bursts. Metric/`m_start` exposed
on AXI-Lite status + an AXIS event beat on lock.

---

## 3. Tap ROM generation

- **Script** `rtl_zedboard/gen_taps.py` (Python, to be written with the RTL): import the
  **same** reference as SW (PC) — `py_ofdm_sim.sync.generate_sync_blocks(cfg)[0]` (the
  m-block, SEQ_LEN=127, active bins 55..181, scaled √(NSC/SEQ_LEN)) — take an
  `LCORR`-sample window at `TAP_OFFSET` (default: the 64 highest-energy contiguous
  samples of the 288-sample block), form `conj(window)`, quantize:
  ```
  s        = (2^15 - 1) / max(|Re(ref)|, |Im(ref)|)      # single shared scale
  tap_re[k]=  round( Re(conj_ref[k]) * s )  -> clip S16
  tap_im[k]=  round( Im(conj_ref[k]) * s )  -> clip S16
  ```
  Emits `taps.mem` (hex) + a provenance line (cfg hash, TAP_OFFSET, scale `s`). The
  golden (§5) imports the identical array → bit-match by construction.
- **ROM**: `LCORR × {Im[15:0],Re[15:0]}` = 64 × 32 bit = **2048 bit = 256 B**. Distributed
  RAM (LUT) or 1 small BRAM; `ram_style` parameter. Addressed by the fold tap-phase
  counter.

---

## 4. Peak detector (streaming, no full buffer)

- **Noise-floor estimate** (replaces SW's whole-array median): a leaky integrator
  `floor += (metric − floor) >> K_FLOOR` (K_FLOOR≈8–10) → a running mean-ish floor. (Mean
  vs median: for the bit-match gate the golden mirrors THIS estimator exactly; the SW
  median is only the algorithm reference for `m_start`.)
- **Peak + debounce**: track the running max `pk` and its sample index over a sliding
  `WINDOW` (param, ≈ SYM_LEN). Declare a candidate when `metric ≥ THRESHOLD · floor`
  (THRESHOLD param; (PC)'s peak/med≥4 → threshold on the floor-ratio, calibrated on the
  golden). A `HIT_COUNT`/`WINDOW` confirm (like ZCU216's 10/25) debounces noise.
- **Output**: on confirm, latch `m_start = sample_index mod P` (P = M·SYM_LEN =
  258·288 = **74304**) to an AXI-Lite status reg + raise `lock`. Streaming: state = {floor,
  pk, pk_idx, hit_cnt, sample_cnt} — O(1) memory, no capture buffer.

---

## 5. Golden harness

- **`rtl_zedboard/corr_golden.py`** — a **bit-accurate integer mirror** (numpy int64) of
  §1–§4: S16 in → S16 taps → S33 complex product → S40 accumulate → α-max-β-min U40 →
  `MAG_SHIFT` → leaky-floor → threshold/debounce → `m_start`. No floats in the datapath.
- **Test vectors**:
  1. **real**: `data/framed_empty_20261121_000753.npz` → expect `m_start = 44097 (mod P)`,
     `lock=1` (the SW (PC) result).
  2. **synthetic framed**: clean + AWGN sweeps (reuse `isac_rd/verify_timebase.py`-style
     rolls) → expect `m_start = D (mod P)` for injected offset D.
- **PASS**:
  1. RTL(xsim) metric stream + `m_start` + `lock` **== `corr_golden.py` bit-exact** on
     every vector.
  2. `m_start` on the real capture **== 44097** (matches SW (PC), 0-sample error).
  3. Golden `m_start` == SW (PC) `m_start` on all vectors (algorithm parity).

---

## 6. Parameter boundaries (scaling path compiles)

| Param | Role | L=1 ZedBoard | scales how |
|---|---|---|---|
| `L` | samples/clock | 1 | `generate` L lanes; acc width **per-lane unchanged (S40)**; fold `F = fabric/(fs·L)` → L=2 halves F → P_MAC doubles; peak compare becomes L-wide |
| `LCORR` | taps | 64 | `localparam ACC_W = 2*Wd + 1 + clog2(LCORR) + GUARD` (auto); tap ROM depth; P_MAC |
| `Wd` | IQ width | 16 | datapath + ACC_W |
| `TAP_OFFSET` | ref window | energy-peak 64 | ROM contents only |

**Compile-path evidence (part of PASS §8 of arch_design):** build `L=1, LCORR=64`;
build `L=1, LCORR=128` (→ ACC_W auto = 41, P_MAC=32); **elaborate** `L=2` (→ 2 lanes,
ACC_W per-lane 40, F halves). This proves ACC_W and the fold are **generate/localparam
functions of (Wd, LCORR, L)** — not hardcoded — so RFSoC scaling is parameter change,
not rewrite.

---

## 7. Next
Approve §1 bit-widths → write RTL (`preamble_corr.v` + `peak_detector.v`), `gen_taps.py`,
`corr_golden.py`, and a unit TB that runs the real-capture vector. Then the OOC synth
(reuse `synth_xc7z020_ooc.tcl` pattern, swap top to `preamble_corr`) for measured DSP/LUT.
