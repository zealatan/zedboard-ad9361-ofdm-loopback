# ZedBoard + AD9361 (FMCOMMS3) — OFDM loopback, ISAC sensing, sync-chain RTL

One ZedBoard (Zynq xc7z020) + AD9361 FMC project with four tracks: a JTAG-only
bare-metal bring-up with an OFDM RF loopback and ISAC human-sensing study
(**session A**), an independent reproducible re-bring-up baseline
(**session B**), a Verilog synchronization/CFO RTL track measured through
out-of-context synthesis and P&R (`rtl_zedboard/`), and NR-NTN initial-access
simulation work on side branches. Policy: every claim in this repo carries its
evidence (log, report, data, or test), and claims whose evidence did not
survive are marked **unverified** rather than deleted. Negative results
(timing misses, failed gates, retracted measurements) are kept and labeled.

## Measured results (evidence-backed)

- **JTAG-only bare-metal bring-up** of the Zynq PS + AD9361 no-OS app, with PL
  programming over JTAG — [`logs/boot-mode.txt`](logs/boot-mode.txt),
  [`logs/pl-sram-load.txt`](logs/pl-sram-load.txt),
  [`logs/load-iio-app.txt`](logs/load-iio-app.txt)
- **Real RX IQ captures** over no-OS IIOD/UART (10 captures, 2026-11-20/21) —
  [`logs/ofdm_capture_run.log`](logs/ofdm_capture_run.log), `data/*.npz`
- **ISAC walking-human detection, +15.9 dB over a 4-static control** from real
  AD9361 captures — `data/walk_brisk*.npz`,
  [`isac_rd/analyze_walking.py`](isac_rd/analyze_walking.py),
  [`results/walking_detection.png`](results/walking_detection.png)
- **RTL timing closure on xc7z020: sync_top_l1 met 123 MHz** (WNS +0.232)
  after a commit-tracked pipelining iteration, with bit-exact golden-vector
  verification (Verilator + xsim, gapped-valid included) —
  [`rtl_zedboard/out_corr/timing_sync_v3_p8.130.rpt`](rtl_zedboard/out_corr/timing_sync_v3_p8.130.rpt),
  [`rtl_zedboard/synth_results.md`](rtl_zedboard/synth_results.md) §12
- **CDC: hand-written dual-clock async FIFO (gray pointers, 2FF, status-plane
  crossings, selectable RAM_STYLE), closed on a real two-clock OOC top** — in
  the recommended **block-RAM configuration**: 122.88↔100 MHz WNS +1.705 and 61.44↔100 MHz WNS +1.687 both MET,
  FIFO = 1×RAMB18 / 0 LUTRAM (read latency 1 cycle, DOA/DOB_REG=0), and
  report_cdc **0 Critical with no waiver needed** (the data crossing lives
  inside the dual-clock BRAM). Verified by 20 bound SVA properties, a
  1e6-word soak ×7 ratios ×3 seeds ×both variants, 17-mutant fault injection
  (16/16 real bugs caught), a cross-domain address-collision margin check
  (measured ≥16.3 ns vs 2·T_rd theory), and 4 P&R negative controls. The
  distributed variant's numbers (WNS +0.191; 104-endpoint recorded waiver) are
  in the evidence index and design note. Module default is "distributed"
  (keeps all committed history the default build); the integration top selects
  "block" — fewer LUTs, more margin, structurally cleaner report_cdc —
  [`rtl_zedboard/rtl_src/async_fifo.v`](rtl_zedboard/rtl_src/async_fifo.v),
  [`docs/cdc_async_fifo_design.md`](docs/cdc_async_fifo_design.md) §12,
  `rtl_zedboard/out_corr/p2_*`
- **Reported timing FAILs kept as results**: sync_top_l2 @123 MHz (WNS −0.994),
  ternary L2 @150 MHz —
  [`rtl_zedboard/out_corr/timing_syncl2_p8.130.rpt`](rtl_zedboard/out_corr/timing_syncl2_p8.130.rpt)

![ISAC walking-human detection: Doppler margin vs the 4-static control](results/walking_detection.png)
*Walking-human detection from real AD9361 captures: +15.9 dB margin at
+1.6 m/s over the static-control floor (measured; `isac_rd/analyze_walking.py`
on `data/walk_brisk*.npz`).*

![16-QAM constellation from the session-A RF loopback](logs/ofdm_constellation_final.png)
*Session-A RF-loopback 16-QAM constellation. Indirect evidence only: the
accompanying BER 0/4420 and EVM 1.8% figures are **unverified** (no decode log
survived; see the evidence index).*

## Evidence index

Grades: **measured** = committed log/report/data an outsider can check;
**indirect** = committed artifact implies it, no direct log; **unverified** =
claimed during a session, evidence not preserved; **estimate** = calculation.

| claim | grade | evidence |
|---|---|---|
| JTAG bring-up (TAP IDs, BOOT_MODE=JTAG, DDR probe, no-OS app resume) | measured | `logs/boot-mode.txt`, `logs/load-iio-app.txt`, `logs/rf-ps-preflight.txt` |
| PL programming over JTAG (openFPGALoader, DONE bit) | measured | `logs/pl-sram-load.txt`, `logs/pl-status-done.txt` |
| no-OS IIOD over UART serving TX/RX; real RX captures | measured | `logs/ofdm_capture_run.log`, `logs/cap_image.log`, `data/*.npz` (10 captures, 2026-11-20/21) |
| AD9361 product ID readout | indirect | direct JTAG-SPI probes timed out in every committed log (`logs/ad9361-id-*.txt`, `logs/ad9361-spi-trace.txt`); inferred from the app serving captures |
| RF loopback BER 0/4420, EVM 1.8% | **unverified** | no decode log; RX raw not in repo; indirect: `logs/ofdm_constellation_final.png`, `logs/ofdm_loopback_spectrum.png` |
| host↔board throughput 8.6 KB/s | **unverified** | committed bench log is a failed run (`logs/tput_run.log`, 0 bytes) |
| ISAC: walking-human detection +15.9 dB (4-static control) | measured | `data/walk_brisk*.npz` + `isac_rd/analyze_walking.py` + `results/walking_detection.png`; re-run requires external `py_ofdm_sim` (below) |
| RTL functional correctness (bit-exact vs golden, incl. gapped valid) | measured | `rtl_zedboard/rtl_gapped_gates.py`, `rtl_cfo_gates.py`, vectors `rtl_zedboard/vectors/*.npz`, drivers `rtl_zedboard/tb/*.cpp` |
| RTL timing closure: sync_top_l1 123 MHz met on xc7z020 | measured | `rtl_zedboard/out_corr/timing_sync_v3_p8.130.rpt` (WNS +0.232), narrative `rtl_zedboard/synth_results.md` §12 |
| RTL timing misses (sync_top_l2 @123 MHz, ternary L2 @150 MHz) | measured (reported FAILs) | `out_corr/timing_syncl2_p8.130.rpt` (WNS −0.994), `out_corr/timing_tern_L2_p6.667.rpt` |
| CDC FIFO — simulation evidence (20 SVA all exercised/0 violations; functional suite 126/126 both variants; 1e6 soak ×7 ratios ×3 seeds ×2 variants; 17 injected bugs: 16 real ones caught incl. 4 prefetch-specific, safe-direction M1 correctly not; cross-domain address-collision margin check) | measured | `rtl_zedboard/out_corr/{func_d,soak_s0,soak_s1,mutation_d}.log`, `out_corr/cdc_mutation.txt`, `tb/async_fifo_sva.sv` |
| CDC FIFO — P&R evidence, block config (two-clock closure MET; 1×RAMB18; report_cdc 0 Critical, **no waiver needed**) | measured | `out_corr/p2_timing_Ablk_122x100.rpt` (+ Bblk run), `p2_cdc_Ablk_*.rpt`, `p2_util_Ablk_*.rpt` |
| CDC FIFO — P&R evidence, distributed config (122.88/61.44↔100 WNS +0.191/+1.168 MET; report_cdc 0 Critical **after 104-endpoint recorded waiver**; bus-skew slack +7.1/+8.9 ns) | measured | `out_corr/p2_timing_A_122x100.rpt`, `p2_cdc_A/B_*.rpt` (Waived section), `p2_busskew_*`, constraints `rtl_zedboard/cdc_top.xdc` |
| CDC negative controls (no-constraints, no-sync, 1-FF caught by report_cdc/methodology; **binary-pointer mutant NOT caught by any P&R report** — covered by SVA+mutation) | measured (incl. reported miss) | `out_corr/p2_cdc_C*_*.rpt`, design note §11.5 |
| CDC unverified remainder: real metastability (MTBF is an estimate), I/O timing (no pinout), board port mode 2R2T vs 1R1T | **unverified** | design note §5, §11.6 |
| radio PHY potential ~66 Mbps | estimate | arithmetic only |

## Scope and limits

This section is the line between "operated" and "designed".

- **The bitstream that ran on the board is ADI's stock FMCOMMS2/3/4 reference
  design** — a downloaded binary release, pinned by SHA-256
  (`logs/SHA256SUMS`, `artifacts/no-os-asset.json`) and gitignored. No custom
  PL logic has ever been loaded on the board.
- **The custom RTL in `rtl_zedboard/` (Verilog-2001, ~16k lines + SV
  testbenches/SVA) is simulation- and P&R-proven only**: bit-exact
  golden-vector verification (Verilator + xsim, including random/gapped-valid
  streaming), then out-of-context synthesis + place&route on xc7z020 with
  committed timing/utilization reports (`rtl_zedboard/out_corr/`, narrative in
  `rtl_zedboard/synth_results.md`). The sync chain itself is single-clock
  (100 MHz); the **clock-domain boundary to the radio clock is handled by a
  hand-written dual-clock async FIFO** (`rtl_src/async_fifo.v`) that is closed
  on a two-clock OOC top with CDC constraints and report_cdc evidence
  (`docs/cdc_async_fifo_design.md`). It has **not** been integrated into a
  block design or run on hardware; I/O timing is unconstrained (no pinout).
- **PS software is ADI's prebuilt bare-metal no-OS ELF**, JTAG-loaded. There
  is no Linux on the PS, and no PetaLinux / device-tree / FSBL work in this
  repo. Linux appears host-side only (docker-sandboxed tools).
- **ADI's `axi_ad9361` interface is operated in this repo, not designed.**
  There is no ADC/DAC physical-interface RTL (no LVDS/IDELAY/SERDES); the
  custom RTL consumes 16-bit I/Q AXI-Stream baseband behind ADI's IP.

## Branch map

| branch | adds | state |
|---|---|---|
| `main` | bring-up sessions A/B (`tools/`, `src/`, `logs/`, `data/`), ISAC study (`isac_rd/`), custom RTL + measured P&R (`rtl_zedboard/`), architecture notes (`multirate_arch/`) | this branch |
| `ntn-sync-sim` | `ntn_sync/` — 5G-NR PSS/SSS/PBCH GNSS-free initial access, pure-NumPy, IMDEA Table-I reproduction | simulation only |
| `ntn-prach-sim` | `ntn_prach/` — two-root PRACH study (P0–P2), NTN-TDL-D waveform sim, paper LaTeX | simulation only |

## Sessions and timeline

- **Session A (2026-11-20 → 11-21)** — JTAG bring-up, OFDM RF loopback, ISAC
  Range-Doppler human sensing. Summary with per-claim evidence grades:
  [`SUMMARY.md`](SUMMARY.md). Caveat: the repo's first commit (`e5f76a7`)
  imported this session's results already working — the incremental bring-up
  history predates the repo and is not recorded.
- **Session B (fresh bring-up baseline)** — an independent redo aiming at
  reproducibility: ADI no-OS release pinned by asset ID + SHA-256, each
  authorized bench step logged. At its last recorded state, AD9361
  identification and RF loopback were **pending** — session B has not
  re-achieved session A's end state. Full write-up:
  [`docs/session_b_bringup.md`](docs/session_b_bringup.md).
- **RTL track (2026-11-22 →)** — `rtl_zedboard/`: preamble correlator → CFO
  estimation/correction → L=1 and L=2 sync chains, with an iterative,
  commit-tracked timing-closure narrative (`synth_results.md` §12–13).
- **NTN simulation track (2026-11-25 →)** — branches `ntn-sync-sim`,
  `ntn-prach-sim`.

## Reproducibility limits and external dependencies

- `tools/*.sh` were written for the original host (DGX Spark): they hardcode
  `/home/messi/zedboard-ad9361-bringup`, one FTDI cable serial, and
  `/dev/ttyACM0`. They document the procedure; they are not runnable from this
  repo unedited.
- OFDM generation/decode and the ISAC pipeline import `py_ofdm_sim` from an
  external PY_OFDM checkout that is **not** in this repo (and not on the
  current working machine). Until it is vendored or replaced, the decode-side
  numbers cannot be recomputed from the repo alone.
- ADI binaries (`artifacts/ad9361.zip`, `artifacts/iio/*`) are gitignored;
  re-download per [`docs/session_b_bringup.md`](docs/session_b_bringup.md) and
  check with `sha256sum -c logs/SHA256SUMS`.
- `rtl_zedboard/` flows need Vivado 2024.2 (synth/P&R, xsim) or Verilator
  (functional gates only, no Vivado required): see `rtl_zedboard/README.md`.

## Backlog (blocked on hardware or host access)

- **DGX host access (no board needed)**: recover `rx_ofdm16.bin` /
  `rx_img16.bin`, decode outputs, and the PY_OFDM checkout; commit them,
  re-run the decode, and restore the BER/EVM rows from unverified to measured.
- **Board needed**: re-measure loopback BER/EVM and host↔board throughput with
  logs committed this time.
- **Board needed**: integrate `rtl_zedboard/` RTL into a Zynq block design
  (PS + `axi_ad9361` + DMA + `phase3_sync_axis_dma_wrapper`) and run it on
  hardware.
- **Board needed**: PetaLinux (meta-adi) PS with a DMA capture path.
