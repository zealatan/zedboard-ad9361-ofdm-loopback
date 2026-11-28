# ZedBoard + AD9361 (FMCOMMS3) — OFDM loopback, ISAC sensing, sync-chain RTL

One ZedBoard (Zynq xc7z020) + AD9361 FMC project with four tracks: a JTAG-only
bare-metal bring-up with an OFDM RF loopback and ISAC human-sensing study
(**session A**), an independent reproducible re-bring-up baseline
(**session B**), a Verilog synchronization/CFO RTL track measured through
out-of-context synthesis and P&R (`rtl_zedboard/`), and NR-NTN initial-access
simulation work on side branches.

Policy: every claim in this repo carries its evidence (log, report, data, or
test), and claims whose evidence did not survive are marked **unverified**
rather than deleted. Negative results (timing misses, failed gates, retracted
measurements) are kept and labeled.

## Branch map

| branch | adds | state |
|---|---|---|
| `main` | bring-up sessions A/B (`tools/`, `src/`, `logs/`, `data/`), ISAC study (`isac_rd/`), custom RTL + measured P&R (`rtl_zedboard/`), architecture notes (`multirate_arch/`) | this branch |
| `ntn-sync-sim` | `ntn_sync/` — 5G-NR PSS/SSS/PBCH GNSS-free initial access, pure-NumPy, IMDEA Table-I reproduction | simulation only |
| `ntn-prach-sim` | `ntn_prach/` — two-root PRACH study (P0–P2), NTN-TDL-D waveform sim, paper LaTeX | simulation only |

## What ran on the board vs. what is design-only

Read this before anything else; it is the line between "operated" and "designed".

- **The bitstream that ran on the board is ADI's stock FMCOMMS2/3/4 reference
  design** — a downloaded binary release, pinned by SHA-256
  (`logs/SHA256SUMS`, `artifacts/no-os-asset.json`) and gitignored. No custom
  PL logic has ever been loaded on the board.
- **The custom RTL in `rtl_zedboard/` (Verilog-2001, ~16k lines) is
  simulation- and P&R-proven only**: bit-exact golden-vector verification
  (Verilator + xsim, including random/gapped-valid streaming), then
  out-of-context synthesis + place&route on xc7z020 with ~100 committed
  timing/utilization reports (`rtl_zedboard/out_corr/`,
  narrative in `rtl_zedboard/synth_results.md`). It has **not** been
  integrated into a block design or run on hardware.
- **PS software is ADI's prebuilt bare-metal no-OS ELF**, JTAG-loaded. There
  is no Linux on the PS, and no PetaLinux / device-tree / FSBL work in this
  repo. Linux appears host-side only (docker-sandboxed tools).
- **We operate ADI's `axi_ad9361` interface; we did not design one.** There is
  no ADC/DAC physical-interface RTL (no LVDS/IDELAY/SERDES) in this repo; the
  custom RTL consumes 16-bit I/Q AXI-Stream baseband behind ADI's IP.

## Sessions and timeline

- **Session A (2026-11-20 → 11-21)** — JTAG bring-up, OFDM RF loopback, ISAC
  Range-Doppler human sensing. Summary with per-claim evidence grades:
  [`SUMMARY.md`](SUMMARY.md). Caveat: the repo's first commit (`e5f76a7`)
  imported this session's results already working — the incremental bring-up
  history predates the repo and is not recorded.
- **Session B (fresh bring-up baseline)** — an independent redo aiming at
  reproducibility (asset pinning, authorized-step logging). Documented below
  in [Fresh bring-up (session B)](#fresh-bring-up-session-b). At its last
  recorded state, AD9361 identification and RF loopback were **pending** —
  session B has not re-achieved session A's end state.
- **RTL track (2026-11-22 →)** — `rtl_zedboard/`: preamble correlator → CFO
  estimation/correction → L=1 and L=2 sync chains, with an iterative,
  commit-tracked timing-closure narrative (`synth_results.md` §12–13).
- **NTN simulation track (2026-11-25 →)** — branches `ntn-sync-sim`,
  `ntn-prach-sim`.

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
| radio PHY potential ~66 Mbps | estimate | arithmetic only |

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
  re-download per session B and check with `sha256sum -c logs/SHA256SUMS`.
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

---

## Fresh bring-up (session B)

The initial target is a repeatable JTAG bring-up using the two existing USB cables. The ADI no-OS design is a new baseline. Its origin is independent of the historical loopback.

### Board measurements

OpenOCD 0.12.0 accessed the ARM memory access port at 1 MHz. The processor BOOT_MODE register at 0xF800025C read 0x00000000 (JTAG). PSS_IDCODE at 0xF8000530 read 0x23727093, matching the PL TAP, and the ARM TAP returned 0x4ba00477. The first configuration expected silicon revision 0 and warned about revision 2. The final configuration accepts the revision reported by the chip and the packaged Zynq target script. Both host USB device nodes were verified after reattaching the FTDI driver. See [final readout](logs/boot-mode.txt), [probe config](src/read_boot_mode.cfg) and [AMD BOOT_MODE register](https://docs.amd.com/r/en-US/ug585-zynq-7000-SoC-TRM/Register-slcr-BOOT_MODE).

### Reproducible baseline

ADI's no-OS release asset ID 464270168 is preserved in artifacts/ad9361.zip. The download matched the GitHub API digest in [asset metadata](artifacts/no-os-asset.json). The inspected source checkout uses commit 2d2cc28321924374f872c456607253fc77142f18. The release tag last_commit is movable. The asset ID and digest identify the binary archive used here. A local source rebuild has not been performed.

The IIO and demo variants each supply a Xilinx hardware archive, an FSBL and a 32-bit ARM application. The two hardware archives contain identical system_top.bit bytes. The XSA identifies xc7z020clg484-1. Its system.hwh includes axi_ad9361 and separate ADC and DAC DMA engines. SPI0 reaches the radio via EMIO in the programmable logic. UART1 uses MIO 48 and 49. The IIO build's source assigns its transport through iio_uart_ip. Consult [ADI's FMCOMMS2/3/4 reference design](https://developer.analog.com/docs/hdl/latest/projects/fmcomms2/index.html) and [the inspected application source](upstream/no-OS/projects/ad9361/src/main.c).

From this directory, run `sha256sum -c logs/SHA256SUMS` to check the staged files. The board-selected [FPGA bitstream](artifacts/iio/system_top.bit) is 2,541,016 bytes with SHA-256 `9adf3e1c93c16e97cb8f856f4cb1c69771d3d825a5d7a45820800feeffaffab5`.

### Bench state after authorized SRAM configuration

The operator authorized one volatile PL load. openFPGALoader used write-sram, cable serial 210248AC9116, chain index 1 and 1 MHz. The verified bitstream reached 100 percent with exit code 0. An independent OpenOCD scan checked the PL instruction-capture DONE bit, returned PL STAT 0x56107ffc (DONE bit 14 set), and read DEVCFG_INT_STS 0xf802000f (program-done event bit 2 set). The operator has not yet reported the LED visually after this load. Both USB device symlinks were present afterward. See [load log](logs/pl-sram-load.txt) and [status log](logs/pl-status-done.txt).

For the proposed finite OFDM experiment, Ubuntu Python generates the TX burst and decodes saved RX samples. A target ARM application must initialize AD9361 and exchange IQ blocks with PL DMA. The intended transport is no-OS serial IIO for bounded upload and capture. Hardware IIO transport, sample formatting and achievable rate still require verification. Stage the waveform before transmission and fetch a bounded capture after acquisition. The separate [host check](src/host_dsp_check.py) uses only the recovered waveform builder and decoder with a host memory channel. [Result](logs/host-dsp-check.txt).

The stock example configures the DAC data source during initialization. The next board milestone is a TX-quiescent AD9361 identity check followed by RX-only capture. No ARM application has been started, no QSPI writes have been made and hardware RF loopback is untested **in session B** (session A's loopback evidence is graded separately in `SUMMARY.md`).

### RF bench preflight

The [preflight register log](logs/rf-ps-preflight.txt) shows LVL_SHFTR_EN at zero. The SPI path uses PS SPI0 through EMIO. The [staged ID probe](src/read_ad9361_id.cfg) requests register 0x037 twice with a read opcode and compares the product field against 0x08 using mask 0xF8. It temporarily configures the PS SPI controller and PS/PL level shifters. The PS side of this probe must be able to reach a powered, released AD9361. Actual chip identification and RX capture are pending. Confirm the installed FMC voltage and RF connections at the bench before advancing.

The [finite waveform manifest](artifacts/rf-reference/manifest.json) identifies the two-slot 16-QAM host reference and its TX bit vector. Run src/make_rf_reference.py with PYTHONPATH pointing to the PY_OFDM checkout. One 4,420-bit slot decoded without errors in host memory. The normalized reference requires packing to the verified target scan format and an amplitude selected for the measured RF path before hardware use.
