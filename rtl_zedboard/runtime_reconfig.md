# Runtime-reconfiguration audit — ZedBoard L=1/L=2 sync chain

Which compile-time constants in `sync_top_l1` / `sync_top_l2` (timing `corr_top_tern` + CFO
estimate/correct) would need to change across **rate / numerology / RAT**, what it costs to make
each a runtime register, and whether a **front-end rate adapter** lets us leave it fixed instead.
Doc only — no RTL change.

Target part xc7z020 (53.2k LUT, 106k FF, 220 DSP48E1, 140 BRAM36).

## 0. The constants (current values)

| symbol | value | where | role |
|---|---|---|---|
| `L` | 1 or 2 | build variant (`sync_top_l1`/`l2`) | samples/clock (datapath width) |
| `LCORR` | 64 | `corr_top_tern` | matched-filter preamble taps |
| taps (ternary) | `taps_tern.vh` localparam, nnz 69/128, thr 10813 | compile-time, **0-coeffs pruned** | correlator coefficients |
| `NSC` | 256 | all | OFDM FFT size = CFO autocorr lag |
| `CP_LEN` | 32 | autocorr, geometry | cyclic-prefix length = autocorr window |
| `SYM_LEN` | 288 | geometry | NSC+CP = symbol stride |
| `P` | 74304 | peak_detector | frame period (258·288), mod-P max-hold |
| `TAP_OFFSET` | 41 | peak_detector | preamble-energy-peak → frame-start offset |
| CFO step shift | 8 (`<<8`) | estimator | `= 16 − log2(NSC)`; phase→NCO step scale |
| `M` | 4 | autocorr | # symbols coherently averaged in the CFO estimate |
| NCO ROM | 256-entry Q1.15 | corrector | sin/cos for the rotator |
| `THRESHOLD` | 4 | peak_detector | lock gate: `pk ≥ THRESHOLD·floor` |
| `K_FLOOR` | 9 | peak_detector | leaky-floor time constant (`>>9`) |
| `WD`,`ACC_W`,`MET_W`,`MAG_SHIFT` | 16 / 41 / 25 / 0 | datapath | fixed-point widths |

## 1. Per-constant audit — (a) must it change? (b) runtime-register cost? (c) fixable by front-end decimation?

| constant | (a) changes with rate/numerology/RAT? | (b) cost as a runtime register | (c) front-end decimation avoids the change? |
|---|---|---|---|
| **`L`** | No — it's a clock/throughput choice, not numerology. Different `L` = different datapath width. | N/A — cannot be a register (structural). Pick the variant at build. | — |
| **`LCORR`** | Yes if the preamble changes (new RAT). | **Expensive**: must instantiate the max-size folded MAC/adder tree always and mask unused taps → no area win, only flexibility; +control. | Yes — same preamble at a fixed rate ⇒ fixed LCORR. |
| **taps (ternary)** | Yes if the preamble/waveform changes. | **Expensive & loses the config-C win**: today the 0-coeffs are compile-time-pruned (≈59 adders removed, 0 DSP). Runtime taps ⇒ a 128×2-bit tap-RAM + the *full* 128-tap tree (no pruning) ⇒ larger LUT, and the sign-select can no longer be constant-folded. | Yes — fixed preamble at a fixed rate ⇒ fixed taps. |
| **`NSC`** | Yes (FFT size = numerology). | **Expensive**: it is the autocorr lag = the NSC-sample delay line depth; runtime ⇒ size the delay line for max NSC (BRAM) + programmable tap. Also drives the CFO step shift. | **Yes** — the SYNC numerology is fixed (see §2); data numerology differs but the sync front-end is decimated to the sync rate. |
| **`CP_LEN`** | Yes (CP length = numerology). | **Cheap-ish**: it's the autocorr accumulate-window length = a counter limit / range bound (register compare). The MACC array size is fixed (one product/clock), so only the "# products summed" (→ `M·CP_LEN` target) changes — a register. | Yes — fixed sync numerology ⇒ fixed CP_LEN. |
| **`SYM_LEN`** | Yes (= NSC+CP). | **Cheap**: a counter stride / window spacing register. | Yes. |
| **`P`** | Yes (frame length; depends on #symbols/frame per RAT). | **Cheap**: the peak_detector mod-P boundary is a register compare (`kcnt==P-1`); `P` as a register costs a few LUT. | Partly — frame structure is RAT-specific; but at a fixed sync rate with a fixed preamble cadence, `P` is fixed. |
| **`TAP_OFFSET`** | Yes if preamble window changes. | **Cheap**: one subtractor operand (`pk_idx − TAP_OFFSET`). Trivial as a register. | Yes — fixed preamble ⇒ fixed. |
| **CFO step shift** | Yes (`= 16 − log2 NSC`). | **Cheap**: replace the hard `<<8` with a small barrel shifter (a few LUT). | Yes — fixed NSC ⇒ fixed shift. |
| **`M`** | No (free design knob: variance vs latency). | **Cheap**: a counter target register. Useful to expose (tune estimator variance in the field without resynth). | n/a — independent of rate. |
| **NCO ROM** | No — sin/cos is numerology-independent (phase is normalized, `2^32 = 2π`). | Moderate (BRAM reload port) but **never needed** — the table never changes. | n/a. |
| **`THRESHOLD`** | No (detection tuning vs SNR/channel). | **Cheap**: it multiplies the floor (`floor·THRESHOLD`); as a register it's a small constant-less multiply or a shift-add for power-of-two. Worth exposing for field calibration. | n/a. |
| **`K_FLOOR`** | No (floor time-constant tuning). | **Cheap**: replace `>>9` with a runtime barrel shift (a few LUT). Worth exposing. | n/a. |
| **widths `WD/ACC_W/…`** | Only if sample width / dynamic range changes. | **Expensive** (structural, re-pipelines DSPs). | Fixed by the ADC interface. |

**Summary of cost classes.**
- **Structural / arithmetic (expensive, and lose the 0-DSP/pruned-tap advantages):** `L`, `LCORR`,
  taps, `NSC` (delay-line depth), datapath widths. These are the *numerology/waveform* constants.
- **Counter / compare / shift (cheap — a few LUT each):** `CP_LEN`, `SYM_LEN`, `P`, `TAP_OFFSET`,
  CFO step shift, `M`, `THRESHOLD`, `K_FLOOR`. These are *bounds and tuning* constants.
- **Numerology-independent (never change):** NCO ROM.

## 2. Architecture: fixed-rate sync + front-end `rate_adapter` vs runtime-reconfigurable sync

**Real-world practice.**
- **LTE** searches PSS/SSS in the **center 6 RBs (1.08 MHz)** at a **fixed 1.92 MSPS** regardless of
  channel bandwidth (1.4–20 MHz). The UE **decimates the wideband input to 1.92 MSPS** for initial
  cell search, then switches to the full-BW sample rate only *after* acquiring timing/CFO. The PSS
  correlator is a **fixed-rate, fixed-length** block; the front end adapts the rate.
- **5G NR** places the SSB (PSS/SSS/PBCH) at a **defined SSB sub-carrier spacing** (15 or 30 kHz for
  FR1) on a sparse **sync raster**, *decoupled from the data numerology*. The UE searches the SSB at
  the SSB SCS; data can use a different SCS. Again: **sync numerology is fixed/defined**, the data
  path differs.

Both standards deliberately **fix the synchronization numerology/rate** and let everything else vary.
The sync detector never reconfigures itself per channel — the input is brought to the sync rate.

**Comparison for this design.**

| aspect | **fixed-rate sync + front-end rate_adapter** (recommended) | runtime-reconfigurable sync block |
|---|---|---|
| sync constants | all compile-time → keep **ternary 0-DSP correlator, pruned taps, 123 MHz** (§11/§12) | taps→RAM + full 128-tap tree (no prune), resizable delay line/MAC → **larger, slower, more DSP** |
| front end | one polyphase **`rate_adapter`** (decimator/resampler) ahead of the sync block (the reserved AXIS slot in `arch_design.md §6`) | none, but the sync block carries all the reconfig logic |
| matches LTE/NR | **yes** (PSS@1.92 MSPS decimate-first; SSB@fixed SCS) | no standard does this |
| verification | the sync block is **one fixed design** (the bit-exact gates here apply unchanged) | every (rate,numerology) combination is a new timing/area/functional closure |
| cost of a new rate | re-parameterize the `rate_adapter` only | re-verify + re-close the whole sync block |
| multi-RAT | run N fixed sync blocks (or time-share one) behind per-RAT rate adapters | one block mode-switching mid-stream (state/flush hazards) |

**Recommendation.**
1. **Keep the sync block fixed-rate / fixed-numerology.** All structural constants (`L`, `LCORR`,
   taps, `NSC`, widths) stay compile-time — this preserves the ternary **0-DSP, pruned-tap, 123 MHz**
   result and keeps the design a single verified artifact (the gapped-valid, bit-exact, 6-seed,
   reset gates all hold for *one* design).
2. **Put a `rate_adapter` (polyphase decimator/resampler) in front** (the reserved slot in
   `arch_design.md §6`) to bring any input rate to the sync block's native rate — exactly the LTE
   decimate-to-1.92-MSPS and NR fixed-SSB-SCS pattern. Per-RAT branches each get their own adapter.
3. **Expose ONLY the cheap *tuning* constants as runtime registers** (AXI-Lite): `THRESHOLD`,
   `K_FLOOR`, and `M`. These cost a few LUT each, do not touch the critical path or DSP/BRAM budget,
   and let the field calibrate detection/estimation vs SNR and channel without resynthesis. Leave
   `P`/`TAP_OFFSET`/`CP_LEN`/step-shift compile-time (they only move with the fixed sync numerology;
   making them registers buys flexibility we would never use under a fixed-rate sync).
4. **Do NOT** make taps / `LCORR` / `NSC` runtime — that discards the config-C advantages (pruning,
   0 DSP) and forces a per-combination re-closure for no standards-aligned benefit.

## 3. Related interface finding (from the gapped-valid gate)

The gapped-valid gate (`rtl_gapped_gates.py`) confirmed both chains are **fully insensitive to
irregular `tvalid`** (duty 1/2, 1/4, 1/8, random + multi-thousand-cycle gaps → m_start, lock, ε, and
corrected samples bit-exact to the valid-always run) — everything is gated on `accept = tvalid`.

**Limitation for `L=2`:** the AXIS carries **one `tvalid` for the whole 64-bit beat**, so a beat holds
**0 or 2** valid samples — "**1 valid sample in a beat**" is not representable. Under a fixed-rate sync
with a front-end `rate_adapter` this never arises (the adapter emits full 2-sample beats at the sync
rate). If an odd-count/partial-beat input were ever required, the fix is a **`tkeep[1:0]` per-lane
valid** on the AXIS (and lane-wise gating in `cfo_cp_autocorr_l2` / `cfo_corrector_l2` and the SSR
correlator) **or a front-end packer** that coalesces samples into full beats — the recommended
rate_adapter is exactly such a packer, so no sync-block change is needed under the recommended
architecture.
