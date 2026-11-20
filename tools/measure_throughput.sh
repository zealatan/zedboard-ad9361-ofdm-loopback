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
N=32768  # samples
log "timing iio_readdev of $N samples (2 ch, 4B/sample = $((N*4)) bytes) over serial"
t0=$(date +%s.%N)
timeout 120 docker run --rm --network none $CAPS $DEV -v "$PWD:/bringup" $LIB \
  --entrypoint /bringup/tools/libiio-stage/bin/iio_readdev $IMG \
  -u serial:/dev/ttyACM0,115200 -b $N -s $N cf-ad9361-lpc voltage0 voltage1 > /bringup/logs/tput_rx.bin 2>/bringup/logs/tput_err.txt
t1=$(date +%s.%N)
sz=$(stat -c%s logs/tput_rx.bin 2>/dev/null || echo 0)
log "read $sz bytes in $(echo "$t1-$t0"|bc)s"
awk -v s=$sz -v dt=$(echo "$t1-$t0"|bc) 'BEGIN{printf "[rate] %.1f KB/s = %.1f kbps raw samples; payload ~ %.1f kbps (16QAM 6.7%% eff)\n", s/dt/1024, s*8/dt/1000, s*8/dt/1000*0.067}'
log DONE
