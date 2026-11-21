#!/usr/bin/env bash
# Functional bit-match: RTL (Verilator) == corr_golden.py, on real + synthetic vectors.
# No Vivado needed (functional only; timing/area = synth_xc7z020_ooc.tcl later).
set -e
cd "$(dirname "$0")"
VERILATOR="${VERILATOR:-$HOME/miniconda3/bin/verilator}"

python3 gen_taps.py >/dev/null
python3 corr_golden.py --dump >/dev/null

"$VERILATOR" --cc --exe --build --top-module corr_top \
  -Wno-WIDTH -Wno-UNOPTFLAT -Wno-CASEINCOMPLETE -Wno-CMPCONST -Wno-fatal \
  -o Vcorr_top corr_top.v preamble_corr.v peak_detector.v tb/tb_corr.cpp >/dev/null

rc=0
for v in real synth_D0 synth_D137 synth_D5003; do
  echo "######## $v ########"
  ./obj_dir/Vcorr_top tb/${v}_in.bin tb/${v}_metric.bin tb/${v}_meta.txt || rc=1
done

echo "== parameter compile proof =="
"$VERILATOR" --lint-only -Wno-WIDTH -Wno-UNOPTFLAT -Wno-fatal -GLCORR=64  preamble_corr.v && echo "  LCORR=64  lint OK (ACC_W=40)"
"$VERILATOR" --lint-only -Wno-WIDTH -Wno-UNOPTFLAT -Wno-fatal -GLCORR=128 preamble_corr.v && echo "  LCORR=128 lint OK (ACC_W=41, P_MAC=32)"
exit $rc
