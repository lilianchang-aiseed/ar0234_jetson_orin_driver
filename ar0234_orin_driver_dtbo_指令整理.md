AR0234 on Jetson Orin GPT對話紀錄整理
使用ar0234時的環境建置
====================================

整理日期：2026-07-22
平台：NVIDIA Jetson Orin
核心版本：5.10.120-tegra
專案位置：
~/tools_color_sensor/ar0234/ar0234-jetson-driver


〇、 概念
-------------------
1. Device Tree 與 Driver 的關係

- Device Tree（裝置樹）負責描述硬體：
  - 感測器接在哪一條 I2C bus
  - I2C 位址
  - CSI port
  - MIPI lane 數量
  - reset / pwdn GPIO
  - clock
  - regulator
  - 裝置是否啟用

- Driver（驅動）負責操作硬體：
  - I2C 暫存器讀寫
  - 曝光、增益、解析度、幀率設定
  - 啟動 / 停止串流
  - 與 V4L2 / CSI / Argus 整合

兩者通常透過 compatible 配對：
Device Tree：
    compatible = "onsemi,ar0234";
Driver：
    { .compatible = "onsemi,ar0234" }

只有 Driver、沒有正確 Device Tree，Linux 不知道硬體接在哪裡。
只有 Device Tree、沒有正確 Driver，Linux 知道硬體存在，但不會操作它。


2. DTB 與 DTBO
- .dtb：完整 Device Tree
- .dtbo：Device Tree Overlay，只覆蓋或新增部分硬體設定
Jetson-IO 通常利用 DTBO 切換相機配置。

3. AR0234可以用External Trigger進行多相機同步、LiDAR/IMU 同步


一、 Driver
-------------------
備份系統中原有Driver file nv_0234.ko，改為使用Kurokesu 提供的Driver file。

1. 系統原始 Driver：
- module name：nv_ar0234
- compatible：onsemi,ar0234
- depends：max96712

推測用於 MAX96712 / GMSL 架構，不一定適合直接 MIPI CSI 的 AR0234
原 Driver 已安裝，但相機不可用（要求對應的 GMSL、channel、sync、mclk 與 Device Tree）
/dev/video0 未建立是 Driver probe 失敗，不是 GStreamer 問題


2. Kurokesu Driver
- module name：nv_ar0234
- compatible：onnn,ar0234
- 不依賴 max96712，vermagic 與 5.10.120-tegra 相符
適合直接 MIPI CSI 的 AR0234

From gitbub repo (https://github.com/Kurokesu/ar0234-jetson-driver/tree/main)
另有一分支可用 TRIG+GPIO for camera sync (https://github.com/Kurokesu/ar0234-jetson-driver/tree/feature/trigger-flash)
目前(2026/07/23)路徑：~/tools_color_sensor/ar0234/ar0234-jetson-driver/build/nv_ar0234.ko


---
指令：
---狀態確認---
確認系統內所有存在的nv_ar0234.ko：
sudo find /lib/modules /usr/src /var/lib/dkms /opt /home -type f -name 'nv_ar0234.ko' 2>/dev/null
  
確認 modprobe 會載入系統中哪一份nv_ar0234.ko：
modinfo -n nv_ar0234

更新 module database：
sudo depmod -a

確認是否已載入：
lsmod | grep '^nv_ar0234'
sudo dmesg | tail -100

確認nv_ar0234.ko metadata:
現在使用的driver
KO=$(find /lib/modules/$(uname -r) -name 'nv_ar0234.ko' | head -1)
或kurokesu driver
KO=$(~/tools_color_sensor/ar0234/ar0234-jetson-driver/build/nv_ar0234.ko)

modinfo "$KO" | grep -E 'filename|name|vermagic|depends|alias'
strings "$KO" | grep -iE 'onsemi,ar0234|onnn,ar0234|ar0234|compatible'

---備份原 Driver---

KVER=$(uname -r)
ORIG=/lib/modules/$KVER/kernel/drivers/media/i2c/nv_ar0234.ko
BACKUP=$HOME/tools_color_sensor/ar0234/ar0234-jetson-driver/nv_ar0234-backup-$(date +%Y%m%d-%H%M%S)

mkdir -p "$BACKUP"

sudo cp -a "$ORIG" "$BACKUP/nv_ar0234.original.ko"
modinfo "$ORIG" > "$BACKUP/original-modinfo.txt"
sha256sum "$ORIG" | tee "$BACKUP/original-sha256.txt"

確認備份成功：
ls -lh "$BACKUP"

---安裝新 Driver---

(少一步從.c到.ko的編譯過程)

停止服務並卸載舊 Driver：
sudo systemctl stop nvargus-daemon 2>/dev/null || true
sudo modprobe -r nv_ar0234

安裝 資料搬移並修改權限：
sudo cp -f \
  ~/tools_color_sensor/ar0234/ar0234-jetson-driver/build/nv_ar0234.ko \
  "$ORIG"

sudo chown root:root "$ORIG"
sudo chmod 644 "$ORIG"
sudo depmod -a

透過以下指令確認安裝狀態
modinfo nv_ar0234 | grep -E \
'filename|vermagic|depends|alias'
應出現
alias: of:N*T*Connn,ar0234C* (原本Connn的地方是Consemi)
alias: of:N*T*Connn,ar0234
alias: i2c:ar0234
depends:




二、 Devices Tree
-------------------

已知目前平台 compatible：

    nvidia,p3768-0000+p3767-0000
    nvidia,p3767-0000
    nvidia,tegra234
    nvidia,tegra23x

- p3767：Orin Nano / Orin NX 模組系列
- p3768：對應載板
- tegra234：Orin SoC

AR0234 DTBO 若要被 Jetson-IO 辨識，通常 compatible 至少應包含：
    compatible = "nvidia,p3768-0000+p3767-0000",
                 "nvidia,p3767-0000";

這份檔案要手動丟到build/dt-binding/裡面

2. 確認 Device Tree
檢查執行中的 Device Tree：
    sudo find /proc/device-tree -iname '*ar0234*' 2>/dev/null
    sudo find /proc/device-tree -iname '*imx219*' 2>/dev/null

更深入搜尋：
    sudo grep -Ril "ar0234" /proc/device-tree 2>/dev/null
    sudo grep -Ril "imx219" /proc/device-tree 2>/dev/null

若 Driver 已載入但沒有 AR0234 節點，Driver 不會成功綁定。

3. DTBO名稱
DTBO 頂層通常需有：

    /dts-v1/;
    /plugin/;

    / {
        overlay-name = "Camera AR0234 Renheng";
        jetson-header-name = "正確的 CSI Connector 名稱";

        compatible =
            "nvidia,p3768-0000+p3767-0000",
            "nvidia,p3767-0000";

        ...
    };

三個關鍵 metadata：
- overlay-name
- jetson-header-name
- compatible

overlay-name：
Jetson-IO 選單顯示名稱，例如：
    overlay-name = "Camera AR0234 Renheng";

jetson-header-name：
必須和目前平台其他可用相機 DTBO 使用的名稱完全一致。


4. 沒有 /boot/extlinux/extlinux.conf
這通常表示系統可能使用 UEFI / 客製 BSP 管理 Device Tree。

此時：
- /proc/device-tree 可以看目前實際生效的硬體描述
- 但不一定能直接反查原始 DTBO 檔名
- DTBO 可能由 UEFI、Jetson-IO、BSP 或刷機配置套用
- IMX219 也可能被直接整合到主 DTB

因此：
- IMX219 可以正常使用
- 但 /proc/device-tree 不一定有名稱含 imx219 的節點
- /boot 有多個 IMX219 DTBO
- 仍無法單靠檔案名稱判斷目前使用哪個

可用 media topology 驗證：
    media-ctl -p -d /dev/media0
    v4l2-ctl -d /dev/video0 --all


---
指令：

確認系統有哪些 DTBO
sudo find /boot /lib/firmware /opt -type f -iname '*.dtbo' 2>/dev/null
sudo find / -type f -iname '*ar0234*.dtbo' 2>/dev/null
只看 /boot：
ls -lh /boot/*.dtbo 2>/dev/null
ls -lh /boot/dtb/*.dtbo 2>/dev/null
ls -lh /boot/overlays/*.dtbo 2>/dev/null
注意：有 DTBO 檔，不代表目前已啟用。

確認Compatible:
grep -n 'compatible.*ar0234' \
tegra234-p3767-camera-p3768-ar0234-C.dts

(copy dt-binding 資料夾進build裡面)

編譯
make dtbo

搬移到/boot 改權限並同步
    sudo cp ar0234-renheng-overlay.dtbo /boot/
    sudo chmod 644 /boot/ar0234-renheng-overlay.dtbo
    sync
    
讓 AR0234 出現在 Jetson-IO
------------------------------
查看既有 DTBO：

for f in /boot/*.dtbo; do
  strings "$f" | grep -q "jetson-header-name" || continue
  echo "===== $f ====="
  strings "$f" | grep -E 'overlay-name|jetson-header-name|compatible'
done

也可用：
fdtdump /boot/某個.dtbo 2>/dev/null |       grep -E 'overlay-name|jetson-header-name|compatible'

編譯 DTBO：
dtc -@ -I dts -O dtb       -o ar0234-renheng-overlay.dtbo       ar0234-renheng-overlay.dts

注意 -@ 用於保留 overlay symbol / fixup 資訊。

複製到 /boot：
    sudo cp ar0234-renheng-overlay.dtbo /boot/
    sudo chmod 644 /boot/ar0234-renheng-overlay.dtbo
    sync

列出 Jetson-IO 可辨識項目：
sudo /opt/nvidia/jetson-io/config-by-hardware.py -l

啟動 Jetson-IO：
sudo /opt/nvidia/jetson-io/jetson-io.py
在圖形化界面選擇要用的camera


確認driver(參照上面)和devices tree的 compatible
tr '\0' '\n' < /proc/device-tree/cam_i2cmux/i2c@1/rbpcv3_ar0234_c@10/compatible


確認 I2C 綁定：
readlink -f /sys/bus/i2c/devices/10-0010/driver

輸出：
/sys/bus/i2c/drivers/ar0234

v4l2-ctl --list-devices 顯示：
NVIDIA Tegra Video Input Device:
    /dev/media0
vi-output, ar0234 10-0010:
    /dev/video0



三、實測影像擷取
-------------------

指令：
v4l2-ctl -d /dev/video0 \
  --set-fmt-video=width=1920,height=1200 \
  --stream-mmap \
  --stream-count=1 \
  --stream-to=/tmp/ar0234.raw

實際輸出檔案/tmp/ar0234.raw



====================================
補充：

-----CSI 孔位-------
Orin 上兩個 CSI 孔不可混用，通常對應不同
- tegra_sinterface
- port-index
- NVCSI channel
- VI endpoint
- I2C mux bus
- reset GPIO

常見錯誤：
uncorr_err: request timed out after 2500 ms
csi5_stream_close: Error in closing stream_id=1, csi_port=1
csi5_stream_open: VI channel not found for stream-1 vc-0
常為 VI/NVCSI endpoint、port-index 或 CSI 孔位設定不一致。

------GPIO hog------
開機曾出現：
gpio-486 (ar0234-c-camera-control-output-low): hogged as output/low

C DTS 同時有：
- reset-gpios
- gpio-hog

若兩者使用同一支 CAM1_PWDN，建議移除 gpio-hog，只保留：
reset-gpios = <&tegra_main_gpio CAM1_PWDN GPIO_ACTIVE_HIGH>;
原因：
Kurokesu Driver 會自行控制 reset GPIO，GPIO hog 可能造成重複占用或 power-cycle 衝突。


------恢復原 Driver------

KVER=$(uname -r)
ORIG=/lib/modules/$KVER/kernel/drivers/media/i2c/nv_ar0234.ko

sudo systemctl stop nvargus-daemon 2>/dev/null || true
sudo modprobe -r nv_ar0234 2>/dev/null || true

sudo cp -f \
  ~/nv_ar0234-backup-YYYYMMDD-HHMMSS/nv_ar0234.original.ko \
  "$ORIG"

sudo chown root:root "$ORIG"
sudo chmod 644 "$ORIG"
sudo depmod -a

恢復 .ko 後也必須恢復相符的 Device Tree compatible 與 overlay。


-------反編譯 DTBO--------
 查看metadata用
安裝工具：
    sudo apt update
    sudo apt install device-tree-compiler
反編譯：
    dtc -I dtb -O dts       -o /tmp/ar0234.dts       /boot/你的-ar0234.dtbo
查看關鍵欄位：
    grep -nEi     'ar0234|compatible|reg =|num_lanes|num-lanes|tegra_sinterface|pix_clk_hz|mclk|reset|pwdn|trigger|fsin|sync|gmsl|max92|serializer|deserializer|status|mode[0-9]'     /tmp/ar0234.dts
    
    
------快速抓錯------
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
    
