# Fresh bring-up (session B)

*(Moved verbatim from the repo README; only the relative link paths were
adjusted for this file's location in `docs/`.)*

The initial target is a repeatable JTAG bring-up using the two existing USB cables. The ADI no-OS design is a new baseline. Its origin is independent of the historical loopback.

## Board measurements

OpenOCD 0.12.0 accessed the ARM memory access port at 1 MHz. The processor BOOT_MODE register at 0xF800025C read 0x00000000 (JTAG). PSS_IDCODE at 0xF8000530 read 0x23727093, matching the PL TAP, and the ARM TAP returned 0x4ba00477. The first configuration expected silicon revision 0 and warned about revision 2. The final configuration accepts the revision reported by the chip and the packaged Zynq target script. Both host USB device nodes were verified after reattaching the FTDI driver. See [final readout](../logs/boot-mode.txt), [probe config](../src/read_boot_mode.cfg) and [AMD BOOT_MODE register](https://docs.amd.com/r/en-US/ug585-zynq-7000-SoC-TRM/Register-slcr-BOOT_MODE).

## Reproducible baseline

ADI's no-OS release asset ID 464270168 is preserved in artifacts/ad9361.zip. The download matched the GitHub API digest in [asset metadata](../artifacts/no-os-asset.json). The inspected source checkout uses commit 2d2cc28321924374f872c456607253fc77142f18. The release tag last_commit is movable. The asset ID and digest identify the binary archive used here. A local source rebuild has not been performed.

The IIO and demo variants each supply a Xilinx hardware archive, an FSBL and a 32-bit ARM application. The two hardware archives contain identical system_top.bit bytes. The XSA identifies xc7z020clg484-1. Its system.hwh includes axi_ad9361 and separate ADC and DAC DMA engines. SPI0 reaches the radio via EMIO in the programmable logic. UART1 uses MIO 48 and 49. The IIO build's source assigns its transport through iio_uart_ip. Consult [ADI's FMCOMMS2/3/4 reference design](https://developer.analog.com/docs/hdl/latest/projects/fmcomms2/index.html) and [the inspected application source](../upstream/no-OS/projects/ad9361/src/main.c).

From the repo root, run `sha256sum -c logs/SHA256SUMS` to check the staged files. The board-selected [FPGA bitstream](../artifacts/iio/system_top.bit) is 2,541,016 bytes with SHA-256 `9adf3e1c93c16e97cb8f856f4cb1c69771d3d825a5d7a45820800feeffaffab5`.

## Bench state after authorized SRAM configuration

The operator authorized one volatile PL load. openFPGALoader used write-sram, cable serial 210248AC9116, chain index 1 and 1 MHz. The verified bitstream reached 100 percent with exit code 0. An independent OpenOCD scan checked the PL instruction-capture DONE bit, returned PL STAT 0x56107ffc (DONE bit 14 set), and read DEVCFG_INT_STS 0xf802000f (program-done event bit 2 set). The operator has not yet reported the LED visually after this load. Both USB device symlinks were present afterward. See [load log](../logs/pl-sram-load.txt) and [status log](../logs/pl-status-done.txt).

For the proposed finite OFDM experiment, Ubuntu Python generates the TX burst and decodes saved RX samples. A target ARM application must initialize AD9361 and exchange IQ blocks with PL DMA. The intended transport is no-OS serial IIO for bounded upload and capture. Hardware IIO transport, sample formatting and achievable rate still require verification. Stage the waveform before transmission and fetch a bounded capture after acquisition. The separate [host check](../src/host_dsp_check.py) uses only the recovered waveform builder and decoder with a host memory channel. [Result](../logs/host-dsp-check.txt).

The stock example configures the DAC data source during initialization. The next board milestone is a TX-quiescent AD9361 identity check followed by RX-only capture. No ARM application has been started, no QSPI writes have been made and hardware RF loopback is untested **in session B** (session A's loopback evidence is graded separately in [`SUMMARY.md`](../SUMMARY.md)).

## RF bench preflight

The [preflight register log](../logs/rf-ps-preflight.txt) shows LVL_SHFTR_EN at zero. The SPI path uses PS SPI0 through EMIO. The [staged ID probe](../src/read_ad9361_id.cfg) requests register 0x037 twice with a read opcode and compares the product field against 0x08 using mask 0xF8. It temporarily configures the PS SPI controller and PS/PL level shifters. The PS side of this probe must be able to reach a powered, released AD9361. Actual chip identification and RX capture are pending. Confirm the installed FMC voltage and RF connections at the bench before advancing.

The [finite waveform manifest](../artifacts/rf-reference/manifest.json) identifies the two-slot 16-QAM host reference and its TX bit vector. Run src/make_rf_reference.py with PYTHONPATH pointing to the PY_OFDM checkout. One 4,420-bit slot decoded without errors in host memory. The normalized reference requires packing to the verified target scan format and an amplitude selected for the measured RF path before hardware use.
