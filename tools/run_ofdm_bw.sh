#!/usr/bin/env bash
cd /home/messi/zedboard-ad9361-bringup
DEV="--device=/dev/ttyACM0"; CAPS="--cap-drop ALL --cap-add DAC_OVERRIDE --security-opt no-new-privileges"
LIB="-e LD_LIBRARY_PATH=/bringup/tools/libiio-stage/lib"; IMG=nvidia/cuda:13.0.1-base-ubuntu22.04
AT(){ timeout 40 docker run --rm --network none $CAPS $DEV -v "$PWD:/bringup:ro" $LIB --entrypoint /bringup/tools/libiio-stage/bin/iio_attr $IMG -u serial:/dev/ttyACM0,115200 "$@"; }
log(){ echo "[$(date +%H:%M:%S)] $*"; }
log "widen RF bandwidth to 30 MHz (RX in + TX out), set TX atten -5dB"
AT -c    ad9361-phy voltage0 rf_bandwidth 30000000 2>&1 | tail -1
AT -c -o ad9361-phy voltage0 rf_bandwidth 30000000 2>&1 | tail -1
AT -c -o ad9361-phy voltage0 hardwaregain -5 2>&1 | tail -1
log "readback:"; AT -c ad9361-phy voltage0 rf_bandwidth 2>&1|tail -1; AT -c -o ad9361-phy voltage0 rf_bandwidth 2>&1|tail -1
log "re-capture OFDM"
timeout 200 docker run --rm --network none $CAPS $DEV -v "$PWD:/bringup" $LIB \
  --entrypoint /bringup/tools/txrx_loopback $IMG \
  serial:/dev/ttyACM0,115200 /bringup/artifacts/rf-reference/tx_ofdm16.bin /bringup/logs/rx_ofdm_bw.bin 32768 16384
log "capture exit $?"; ls -l logs/rx_ofdm_bw.bin 2>/dev/null; log DONE
