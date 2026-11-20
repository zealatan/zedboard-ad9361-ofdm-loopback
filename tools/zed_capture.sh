#!/usr/bin/env bash
cd /home/messi/zedboard-ad9361-bringup
out=${1:-logs/rx_live.bin}; N=${2:-8192}; base=$(basename "$out")
CAPS="--cap-drop ALL --cap-add DAC_OVERRIDE --security-opt no-new-privileges"
to=$(( 60 + N/1500 )); timeout $to docker run --rm --network none $CAPS --device=/dev/ttyACM0 -v "$PWD:/bringup" \
  -e LD_LIBRARY_PATH=/bringup/tools/libiio-stage/lib --entrypoint bash nvidia/cuda:13.0.1-base-ubuntu22.04 \
  -c "/bringup/tools/libiio-stage/bin/iio_readdev -u serial:/dev/ttyACM0,115200 -b $N -s $N cf-ad9361-lpc voltage0 voltage1 > /bringup/logs/$base 2>/dev/null"
sz=$(stat -c%s "$out" 2>/dev/null || echo 0)
if [ "$sz" -lt 2048 ]; then
  sleep 1
  to=$(( 60 + N/1500 )); timeout $to docker run --rm --network none $CAPS --device=/dev/ttyACM0 -v "$PWD:/bringup" \
    -e LD_LIBRARY_PATH=/bringup/tools/libiio-stage/lib --entrypoint bash nvidia/cuda:13.0.1-base-ubuntu22.04 \
    -c "/bringup/tools/libiio-stage/bin/iio_readdev -u serial:/dev/ttyACM0,115200 -b $N -s $N cf-ad9361-lpc voltage0 voltage1 > /bringup/logs/$base 2>/dev/null"
  sz=$(stat -c%s "$out" 2>/dev/null || echo 0)
fi
echo "wrote $sz bytes to $out"
