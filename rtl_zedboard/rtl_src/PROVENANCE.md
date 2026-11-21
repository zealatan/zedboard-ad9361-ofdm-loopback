# Vendored RTL — read-only snapshot

These `*.v` are a read-only copy of
`/home/messi/realtime-Gbps-OFDM-for-Wideband/RTL_SYNC_PHASE5/rtl/*.v`
(the ZCU216 MEYR correlator project), vendored here ONLY so the xc7z020 OOC
synth is self-contained on a laptop/WSL clone that does not have the ZCU216 tree.

- The upstream ZCU216 tree is NEVER modified by this port; it is read-only.
- Only the `phase3_sync_axis_dma_wrapper` hierarchy is synthesized; the other
  (TX/RX/board-top) modules here are unused by the OOC top and are dropped by
  synthesis — their internal `$readmemh` ROMs (pilot_rom.hex, W_ROM, …) are
  therefore NOT needed. The only data file required is `../bk_conj_fft512_rom.txt`.
- The 3 Xilinx xfft `.xci` are intentionally NOT vendored: they are part-locked to
  xczu9eg and are regenerated fresh for xc7z020 by `../synth_xc7z020_ooc.tcl`.
