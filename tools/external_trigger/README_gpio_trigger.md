# Jetson GPIO Trigger

這個程式用 Jetson Orin 的 GPIO 輸出週期性脈衝，可透過參數指定 GPIO 實體腳位、輸出頻率、脈衝寬度與輸出次數。

## 檔案

假設程式檔名為：

```bash
gpio_trigger.py
```

## 1. 加入執行權限

```bash
chmod +x gpio_trigger.py
```

確認權限：

```bash
ls -l gpio_trigger.py
```

正常情況下會看到檔案權限包含 `x`，例如：

```text
-rwxr-xr-x
```

## 2. 基本使用方式

```bash
sudo ./gpio_trigger.py --pin <GPIO實體腳位> --hz <頻率>
```

例如，從 Jetson 40-pin 排針的實體 Pin 7 輸出 30 Hz：

```bash
sudo ./gpio_trigger.py --pin 7 --hz 30

python3 /home/nvidia/Projects/ar0234/tools/external_trigger/gpio_trigger.py --pin 7 --hz 1
```

程式使用 `GPIO.BOARD` 編號， `--pin 7` 表示 40-pin 排針的實體第 7 腳，不是 Linux GPIO line offset。

```bash
grep -n "SOC_GPIO" /usr/lib/python3/dist-packages/Jetson/GPIO/gpio_pin_data.py
``` 
程式使用 `GPIO.CVM` 'GPIO.BOARD', 'GPIO.TEGRA_SOC'，則先透過上述指令確認pin對應編號。

```bash
python gpio_i2c_trigger.py --pin 7 --hz 1 --pulse-us 10 --count 10
```
如果用yuan而不是aetina，10 pin gpio會過i2c expander，使用gpio_i2c_trigger.py 輸入改為實體板子pin腳編號(5~8)


## 3. 指定脈衝寬度

使用 `--pulse-us` 指定 HIGH 電位維持時間，單位為微秒。

例如，輸出 30 Hz、每次 HIGH 維持 100 μs：

```bash
sudo ./gpio_trigger.py --pin 7 --hz 30 --pulse-us 100
```

## 4. 指定輸出次數

使用 `--count` 指定輸出的脈衝數量。

例如，輸出 300 次：

```bash
sudo ./gpio_trigger.py --pin 7 --hz 30 --pulse-us 100 --count 300
```

若不設定 `--count`，或設定為 `0`，程式會持續輸出，直到按下 `Ctrl+C`。

```bash
sudo ./gpio_trigger.py --pin 7 --hz 30 --pulse-us 100 --count 0
```

## 5. 建議的初次測試

先使用低頻率確認接線與觸發是否正常：

```bash
sudo ./gpio_trigger.py --pin 7 --hz 1 --pulse-us 100
```

確認正常後，再提高到目標頻率，例如 30 Hz：

```bash
sudo ./gpio_trigger.py --pin 7 --hz 30 --pulse-us 100
```

## 6. 顯示說明

```bash
./gpio_trigger.py --help
```

## 7. 參數說明

```text
--pin       Jetson 40-pin 排針的實體腳位編號，必要參數
--hz        脈衝頻率，單位 Hz，必要參數
--pulse-us  每次 HIGH 的脈衝寬度，單位 μs，預設 100
--count     輸出次數，0 表示持續輸出，預設 0
```

## 8. 接線概念

```text
Jetson GPIO output ── 330 Ω～1 kΩ ── Camera TRIG
Jetson GND          ───────────────── Camera GND
```

Jetson 與相機模組必須共地。

在尚未確認相機 TRIG 輸入電壓前，不要直接接線。Jetson Orin GPIO 通常是 3.3 V 邏輯；若相機 TRIG 只接受 1.8 V，必須加入電平轉換器。

## 9. 注意事項

這個程式在 Linux userspace 執行，脈衝時間可能受系統排程影響而產生抖動。適合功能測試與低頻觸發，但不適合要求嚴格同步或精確微秒時序的用途。

目前的 `--pulse-us 100` 只是測試值，不代表 AR0234 模組的正式觸發規格。正式使用前應向模組廠商確認：

```text
TRIG 輸入電壓
有效觸發邊緣
最小脈衝寬度
最大觸發頻率
驅動是否已啟用 external trigger mode
```
