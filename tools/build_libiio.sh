set -x
export DEBIAN_FRONTEND=noninteractive
exec > /out/build.log 2>&1
apt-get update
apt-get install -y build-essential cmake git libserialport-dev libxml2-dev pkg-config ca-certificates flex bison
cd /tmp
git clone --depth 1 -b v0.25 https://github.com/analogdevicesinc/libiio
cd libiio
cmake -DWITH_SERIAL_BACKEND=ON -DHAVE_DNS_SD=OFF -DWITH_USB_BACKEND=OFF \
      -DWITH_NETWORK_BACKEND=ON -DWITH_LOCAL_BACKEND=OFF -DWITH_IIOD=OFF -DWITH_AIO=OFF -DWITH_UTILS=ON -DWITH_TESTS=ON \
      -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/out .
make -j"$(nproc)"
make install
mkdir -p /out/lib
cp -aL /usr/lib/aarch64-linux-gnu/libserialport.so* /out/lib/ 2>/dev/null || true
cp -aL /usr/lib/aarch64-linux-gnu/libxml2.so* /out/lib/ 2>/dev/null || true
cp -aL /lib/aarch64-linux-gnu/libxml2.so* /out/lib/ 2>/dev/null || true
echo "BUILD_DONE_OK"
ls /out/bin /out/lib
