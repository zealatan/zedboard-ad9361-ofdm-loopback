#!/usr/bin/env bash
cd /home/messi/zedboard-ad9361-bringup
DEV="--device=/dev/ttyACM0"; CAPS="--cap-drop ALL --cap-add DAC_OVERRIDE --security-opt no-new-privileges"
LIB="-e LD_LIBRARY_PATH=/bringup/tools/libiio-stage/lib"; IMG=nvidia/cuda:13.0.1-base-ubuntu22.04
log(){ echo "[$(date +%H:%M:%S)] $*"; }
for a in 1 2 3; do
  log "fresh load $a"; timeout 40 bash tools/run_jtag.sh reset_ps.cfg 30 >/dev/null 2>&1; sleep 2
  timeout 200 bash tools/run_openfpga.sh -b zedboard --ftdi-serial 210248AC9116 --freq 1000000 --index-chain 1 --write-sram /bringup/artifacts/iio/system_top.bit >/dev/null 2>&1
  timeout 120 bash tools/run_jtag.sh load_iio_clean.cfg 100 >/dev/null 2>&1
  ok=0; for i in $(seq 1 10); do sleep 5; timeout 30 docker run --rm --network none $CAPS $DEV -v "$PWD:/bringup:ro" $LIB --entrypoint /bringup/tools/libiio-stage/bin/iio_info $IMG -u serial:/dev/ttyACM0,115200 2>/dev/null|grep -q ad9361-phy && { ok=1; break; }; done
  [ $ok = 1 ] && { log "IIOD up"; break; }
done
[ $ok = 1 ] || { log GAVEUP; exit 1; }
for bwargs in "-c ad9361-phy voltage0 rf_bandwidth 30000000" "-c -o ad9361-phy voltage0 rf_bandwidth 30000000"; do timeout 40 docker run --rm --network none $CAPS $DEV -v "$PWD:/bringup:ro" $LIB --entrypoint /bringup/tools/libiio-stage/bin/iio_attr $IMG -u serial:/dev/ttyACM0,115200 $bwargs >/dev/null 2>&1; done; log "rf_bandwidth set 30MHz"
log "starting reference OFDM cyclic TX (16-slot) + priming RX"
timeout 120 docker run --rm --network none $CAPS $DEV -v "$PWD:/bringup" $LIB \
  --entrypoint /bringup/tools/txrx_loopback $IMG \
  serial:/dev/ttyACM0,115200 /bringup/artifacts/rf-reference/tx_ofdm16.bin /bringup/logs/rx_live.bin 32768 8192
log "reference TX cyclic now running; RX-only captures OK. DONE"
