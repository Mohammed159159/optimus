#!/bin/bash
# Builds and installs the CH340 USB driver (ch341) for a Jetson whose kernel lacks it.
# Needs internet. Run without sudo. Run it again after a JetPack/kernel update.
[ "$(id -u)" = 0 ] && { echo "Run this without sudo."; exit 1; }
set -eo pipefail
trap 'echo "DRIVER INSTALL FAILED at line $LINENO"' ERR
K=$(uname -r)
if modinfo ch341 >/dev/null 2>&1; then
  echo "Driver already installed for $K"
else
  V=${K%%-*}                                   # 6.8.12-1021-tegra -> 6.8.12
  KDIR=/lib/modules/$K/build
  if [ ! -f "$KDIR/Module.symvers" ]; then
    S=$(find /usr/src/linux-headers-"$K"* -name Module.symvers 2>/dev/null | head -1)
    KDIR=${S%/Module.symvers}
  fi
  [ -n "$KDIR" ] && [ -f "$KDIR/Makefile" ] || { echo "Kernel headers for $K not found"; false; }
  echo "Kernel $K, headers $KDIR"
  sudo apt-get install -y build-essential curl
  W=$(mktemp -d); cd "$W"
  curl -sSfL -o ch341.c "https://raw.githubusercontent.com/gregkh/linux/v$V/drivers/usb/serial/ch341.c"
  echo 'obj-m := ch341.o' > Makefile
  make -C "$KDIR" M="$W" modules
  sudo install -D -m 644 ch341.ko "/lib/modules/$K/updates/ch341.ko"
  sudo depmod -a
fi
sudo modprobe ch341
sleep 2
if ls /dev/ttyUSB* 2>/dev/null; then echo "DRIVER OK"
else echo "Driver loaded, but no port yet: unplug the ESP32, plug it in again, then run: ls /dev/ttyUSB*"; fi
