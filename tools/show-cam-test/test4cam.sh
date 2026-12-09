#!/bin/bash

set -u
shopt -s nullglob

declare -A argus_by_vi
declare -A device_by_vi

devices=(/dev/video*)
mapfile -t devices < <(printf '%s\n' "${devices[@]}" | sort -V)

argus_id=0

# 建立 VI channel → Argus sensor-id mapping
for device in "${devices[@]}"; do
    info=$(v4l2-ctl -d "$device" --info 2>/dev/null) || continue

    grep -qi "tegra-video" <<<"$info" || continue
    grep -qi "ar0234" <<<"$info" || continue

    vi_channel=$(
        sed -nE \
            's/.*Bus info[[:space:]]*:[[:space:]]*platform:tegra-capture-vi:([0-9]+).*/\1/p' \
            <<<"$info"
    )

    if [[ -z "$vi_channel" ]]; then
        echo "WARNING: $device cannot get corresponding VI channel"
        continue
    fi

    argus_by_vi["$vi_channel"]="$argus_id"
    device_by_vi["$vi_channel"]="$device"

    ((argus_id += 1))
done

# 固定檢查 logical camera 0～3
for vi_channel in 0 1 2 3; do
    echo "===== LOGICAL CAMERA $vi_channel ====="

    if [[ ! -v "argus_by_vi[$vi_channel]" ]]; then
        echo "FAILED: VI channel $vi_channel can't find AR0234"
        echo "close pipeline，no Argus sensor-id available"
        continue
    fi

    sensor_id="${argus_by_vi[$vi_channel]}"
    device="${device_by_vi[$vi_channel]}"

    echo "$device -> VI $vi_channel -> Argus sensor-id $sensor_id"
    echo "Opening GStreamer pipeline..."

    if timeout 15s gst-launch-1.0 -e \
        nvarguscamerasrc sensor-id="$sensor_id" num-buffers=1 ! \
        'video/x-raw(memory:NVMM)' ! \
        nvvidconv ! \
        'video/x-raw,format=BGRx' ! \
        videoconvert ! \
        jpegenc ! \
        filesink location="camera${vi_channel}.jpg"; then

        echo "SUCCESS: camera${vi_channel}.jpg"
    else
        status=$?

        if ((status == 124)); then
            echo "FAILED: camera $vi_channel pipeline timeout"
        else
            echo "FAILED: camera $vi_channel pipeline returned $status"
        fi
    fi
done