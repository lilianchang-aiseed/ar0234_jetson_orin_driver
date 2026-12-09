#!/bin/bash

echo "===== 1. Running DT 有沒有 AR0234 ====="
sudo grep -Ril "ar0234" /proc/device-tree 2>/dev/null

echo
echo "===== 2. /boot 有沒有 AR0234 DTBO ====="
sudo find /boot -type f -iname '*ar0234*.dtbo' -print

echo
echo "===== 3. Jetson-IO 可辨識哪些 AR0234 overlay ====="
sudo /opt/nvidia/jetson-io/config-by-hardware.py -l | grep -i ar0234

echo
echo "===== 4. Boot config ====="
sudo grep -RniE 'overlay|dtbo|fdt' /boot/extlinux /boot/extlinux.conf 2>/dev/null

echo
echo "===== 5. 正在使用哪個 nv_ar0234 driver ====="
modinfo nv_ar0234 | grep -E 'filename|depends|alias'

echo
echo "===== 6. Driver 有沒有載入 ====="
lsmod | grep -E 'ar0234|max96712|tegra_camera'

echo
echo "===== 7. AR0234 kernel log ====="
sudo dmesg -T | grep -iE 'ar0234|onnn|onsemi'

echo
echo "===== 8. Camera / VI / NVCSI / I2C errors ====="
sudo dmesg -T | grep -iE 'tegra-cam|camrtc|nvcsi|vi5|i2c|probe' | tail -n 150

echo
echo "===== 9. I2C address 0x10 devices ====="
for d in /sys/bus/i2c/devices/*-0010; do
    [ -e "$d" ] || continue
    echo "--- $d ---"
    cat "$d/name" 2>/dev/null
    readlink -f "$d/driver" 2>/dev/null
done

echo
echo "===== 10. Video devices ====="
v4l2-ctl --list-devices