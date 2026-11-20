#!/usr/bin/env bash
# FRAMED variant of isac_setup_tx.sh (original left untouched).
# fresh-load no-OS app at 30.72 MSPS, widen RF BW, start the PREAMBLE-FRAMED radar
# OFDM cyclic TX (tx_radar_framed.bin, 74304 samp = 258 frames: 2 preamble + 256 data).
# TX keeps looping on hardware after this exits -> RX-only captures can follow.
cd /home/messi/zedboard-ad9361-bringup
DEV="--device=/dev/ttyACM0"; CAPS="--cap-drop ALL --cap-add DAC_OVERRIDE --security-opt no-new-privileges"
LIB="-e LD_LIBRARY_PATH=/bringup/tools/libiio-stage/lib"; IMG=nvidia/cuda:13.0.1-base-ubuntu22.04
AT(){ timeout 40 docker run --rm --network none $CAPS $DEV -v "$PWD:/bringup:ro" $LIB --entrypoint /bringup/tools/libiio-stage/bin/iio_attr $IMG -u serial:/dev/ttyACM0,115200 "$@" >/dev/null 2>&1; }
log(){ echo "[$(date +%H:%M:%S)] $*"; }
for a in 1 2 3; do
  log "fresh load attempt $a"; timeout 40 bash tools/run_jtag.sh reset_ps.cfg 30 >/dev/null 2>&1; sleep 2
  timeout 200 bash tools/run_openfpga.sh -b zedboard --ftdi-serial 210248AC9116 --freq 1000000 --index-chain 1 --write-sram /bringup/artifacts/iio/system_top.bit >/dev/null 2>&1
  timeout 120 bash tools/run_jtag.sh load_iio_clean.cfg 100 >/dev/null 2>&1
  ok=0; for i in $(seq 1 10); do sleep 5; timeout 30 docker run --rm --network none $CAPS $DEV -v "$PWD:/bringup:ro" $LIB --entrypoint /bringup/tools/libiio-stage/bin/iio_info $IMG -u serial:/dev/ttyACM0,115200 2>/dev/null|grep -q ad9361-phy && { ok=1; break; }; done
  [ $ok = 1 ] && { log "IIOD up"; break; }
done
[ $ok = 1 ] || { log GAVEUP; exit 1; }
AT -c ad9361-phy voltage0 rf_bandwidth 30000000; AT -c -o ad9361-phy voltage0 rf_bandwidth 30000000
log "rf_bandwidth 30 MHz set; pushing FRAMED radar OFDM cyclic TX (74304 samp = 2 preamble + 256 data, ~35s upload)"
timeout 150 docker run --rm --network none $CAPS $DEV -v "$PWD:/bringup" $LIB \
  --entrypoint /bringup/tools/txrx_loopback $IMG \
  serial:/dev/ttyACM0,115200 /bringup/artifacts/isac/tx_radar_framed.bin /bringup/logs/isac_framed_prime.bin 74304 8192
log "FRAMED radar TX cyclic running on HW; ready for RX-only empty-room capture. DONE"
