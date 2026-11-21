# ZedBoard (xc7z020) port of the MEYR correlator — resource probe

**Goal of this slice:** turn the *estimated* utilization into a *measured* one by
running one out-of-context (OOC) synthesis of the MEYR correlator on the ZedBoard
part `xc7z020clg484-1`. No hardware, no block design yet — just utilization + timing.

## Status / blocker
- **This host is `aarch64` (DGX Spark). Vivado does not run here** — Vivado is
  x86-64 only and there is no aarch64 build. The ZCU216 flow used Windows Vivado via
  a WSL `/mnt/c` mirror; this machine has no such mirror. **So STEP 2 (running synth)
  must be done on your x86 Vivado machine** (the same one that built the ZCU216
  bitstreams, Vivado 2021.1 / 2022.2). STEP 1 — the scripts here — is complete and
  self-contained.
- The ZCU216 tree `…/RTL_SYNC_PHASE5/rtl/*.v` is **read-only**; this script only
  reads it. All outputs land in `rtl_zedboard/out/`.

## Files
| file | purpose |
|---|---|
| `synth_xc7z020_ooc.tcl` | in-memory OOC synth: regenerates the 3 xfft IPs for xc7z020, reads the correlator RTL read-only, synthesizes `phase3_sync_axis_dma_wrapper`, writes util+timing |
| `clk100.xdc` | 100 MHz on `aclk` (30.72 MSPS @1 spc → ~3.3× headroom) |

## Run (on the x86 Vivado machine)
```bash
cd rtl_zedboard
vivado -mode batch -source synth_xc7z020_ooc.tcl
# -> out/util_xc7z020.rpt, out/util_hier_xc7z020.rpt, out/timing_xc7z020.rpt
```
If the RTL tree is on a different path there, edit `SRC` / `VECTORS` at the top of
the `.tcl`. To measure the correlator **core only** (no AXI/DMA/frac chain), change
`set TOP phase3_sync_axis_dma_wrapper` → `set TOP meyr_cfo_top`.

## What to read from the output
Compare the measured numbers against the STEP-0 estimate:

| resource | estimate | xc7z020 budget | measured (fill in) |
|---|---|---|---|
| DSP48E1 | ~90–135 | 220 | |
| BRAM36 | ~15–25 | 140 | |
| LUT | ~25–40k | 53,200 | |
| FF | ~30–50k | 106,400 | |
| WNS @100 MHz | ≥ 0 expected (big headroom) | — | |

## The real risk — FFT IP regeneration on 7-series
The committed `.xci` are **part-locked to `xczu9eg` (ZCU216)** and will not open on a
7-series part, so the script **regenerates** `xfft_N` (256-pt/16-bit), `xfft_2N`
(512-pt/**32-bit**) and `xfft_IFFT` (512-pt/**32-bit**) fresh via `create_ip` with the
faithful config (pipelined-streaming, BFP scaling, truncation, `use_mults_resources`,
`use_xtremedsp_slices`, phase-factor 24).

- xfft **9.1 supports 7-series** (Zynq-7000/Artix/Kintex) and these sizes/widths are
  well within its limits (max length 65536, max input width 34), so regeneration
  **should succeed**. If it fails, the `create_ip`/`synth_ip` error names the blocker
  (IP version mismatch for your Vivado, or a config value the 7-series variant
  rejects) — **that error is the deliverable**: it is the true porting obstacle.
- The 512-pt FFTs are **32-bit input**; on DSP48E1 that is the dominant DSP cost
  (why the estimate is as high as ~135). If DSP or LUT overflows, the first reduction
  to try is **FFT input width 32→16/18** (`CONFIG.input_width` in `mk_xfft`), which
  cuts FFT DSP ~4×; the second is **time-multiplexing one FFT instance** (feasible
  because 30.72 MSPS leaves the fabric ~3× idle). Decide from the measured numbers.

## Next (only after this passes)
FITS + WNS ≥ 0 → proceed to a ZedBoard block design: `axi_ad9361` I/Q (16-bit, 1 spc,
already proven in the ISAC bring-up) straight into `s_axis`, `m_axis` → AXI-DMA, then
re-run the C↔Python↔RTL golden-vector sim against this port.
