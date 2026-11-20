#!/usr/bin/env bash
cd /home/messi/zedboard-ad9361-bringup
DEV="--device=/dev/ttyACM0"; CAPS="--cap-drop ALL --cap-add DAC_OVERRIDE --security-opt no-new-privileges"
LIB="-e LD_LIBRARY_PATH=/bringup/tools/libiio-stage/lib"; IMG=nvidia/cuda:13.0.1-base-ubuntu22.04
log(){ echo "[$(date +%H:%M:%S)] $*"; }
for attempt in 1 2 3; do
  log "load attempt $attempt: soft-reset + reprogram PL + resume"
  timeout 40 bash tools/run_jtag.sh reset_ps.cfg 30 >/dev/null 2>&1; sleep 2
  timeout 200 bash tools/run_openfpga.sh -b zedboard --ftdi-serial 210248AC9116 --freq 1000000 --index-chain 1 --write-sram /bringup/artifacts/iio/system_top.bit >/dev/null 2>&1
  timeout 120 bash tools/run_jtag.sh load_iio_clean.cfg 100 >/dev/null 2>&1
  log "resumed; polling IIOD"
  ok=0
  for i in $(seq 1 10); do sleep 5
    if timeout 30 docker run --rm --network none $CAPS $DEV -v "$PWD:/bringup:ro" $LIB --entrypoint /bringup/tools/libiio-stage/bin/iio_info $IMG -u serial:/dev/ttyACM0,115200 2>/dev/null | grep -q ad9361-phy; then ok=1; log "IIOD ready ~$((i*5))s"; break; fi
  done
  [ $ok -eq 1 ] && break
  log "not ready; retry"
done
[ $ok -eq 1 ] || { log "GAVE UP - IIOD never up"; exit 1; }
log "OFDM capture: TX 32768 cyclic (+-2000, 16 slots), RX 16384"
timeout 200 docker run --rm --network none $CAPS $DEV -v "$PWD:/bringup" $LIB \
  --entrypoint /bringup/tools/txrx_loopback $IMG \
  serial:/dev/ttyACM0,115200 /bringup/artifacts/rf-reference/tx_ofdm16.bin /bringup/logs/rx_ofdm16.bin 32768 16384
log "capture exit $? ; file:"; ls -l logs/rx_ofdm16.bin 2>/dev/null
log "DONE"
