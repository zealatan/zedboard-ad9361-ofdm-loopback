#!/usr/bin/env bash
# run_on_wsl.sh — the ONLY thing you run on the laptop (WSL + Vivado).
# You never edit here. DGX stays the single workspace; this is a git-driven
# executor: pull latest, run OOC synth, push the reports back so the DGX side
# (and Claude) reads the measured utilization. One command:  bash run_on_wsl.sh
set -e
cd "$(dirname "$0")"

# point this at your Vivado settings64.sh if vivado isn't already on PATH
VIVADO_BIN="${VIVADO_BIN:-vivado}"
command -v "$VIVADO_BIN" >/dev/null || { echo "vivado not on PATH; set VIVADO_BIN=/path/to/vivado"; exit 1; }

echo "== pull latest from DGX =="
git pull --ff-only

echo "== OOC synth on xc7z020 (minutes) =="
"$VIVADO_BIN" -mode batch -source synth_xc7z020_ooc.tcl -notrace -log out/vivado.log -journal out/vivado.jou

echo "== key numbers =="
grep -iE "Slice LUTs|LUT as Logic|Slice Registers|Block RAM Tile|RAMB36|RAMB18|DSPs|DSP48" out/util_xc7z020.rpt | head -20 || true
grep -iE "WNS|Worst Negative|Timing constraints are" out/timing_xc7z020.rpt | head -5 || true

echo "== push reports back to DGX =="
git add out/util_xc7z020.rpt out/util_hier_xc7z020.rpt out/timing_xc7z020.rpt 2>/dev/null || true
git commit -q -m "rtl_zedboard: xc7z020 OOC synth reports (measured on WSL/Vivado)" || echo "(nothing to commit)"
git push || echo "push failed — just paste out/util_xc7z020.rpt + out/timing_xc7z020.rpt to Claude"
echo "== done. DGX side can now git pull and analyze. =="
