#!/bin/bash

# Usage:
#   ./set_trigger_mode.sh        # default mode = 2
#   ./set_trigger_mode.sh 0
#   ./set_trigger_mode.sh 1
#   ./set_trigger_mode.sh 2

MODE=${1:-2}

# trigger mode:
#   0: no trigger
#   1: external trigger
#   2: external trigger with multi-cam sync

if [[ "$MODE" != "0" && "$MODE" != "1" && "$MODE" != "2" ]]; then
    echo "Error: mode must be 0, 1, or 2"
    exit 1
fi

TRIGGER_MODE_PATH="/sys/module/nv_ar0234/parameters/trigger_mode"

echo "=== mode before ==="
cat "$TRIGGER_MODE_PATH"

echo ""
echo "=== setting mode to $MODE ==="

case "$MODE" in
    0)
        echo "Mode 0: no trigger"
        ;;
    1)
        echo "Mode 1: external trigger"
        ;;
    2)
        echo "Mode 2: external trigger with multi-cam sync"
        ;;
esac

echo "$MODE" | sudo tee "$TRIGGER_MODE_PATH"

echo ""
echo "=== mode after ==="
cat "$TRIGGER_MODE_PATH"


# ======trigger mode======
#      0: no trigger
#      1: external trigger 
#      2: external trigger
#         with multi-cam sync
# # check external trigger mode now
# echo "===mode before==="
# cat /sys/module/nv_ar0234/parameters/trigger_mode

# # switch mode to 2
# echo "===mode after==="
# echo 2 | sudo tee /sys/module/nv_ar0234/parameters/trigger_mode

# # closing external-trigger mode:
# echo 0 | sudo tee /sys/module/nv_ar0234/parameters/trigger_mode

# # for external trigger (avoid timeout)
# (https://docs.nvidia.com/jetson/archives/r35.5.0/DeveloperGuide/SD/CameraDevelopment/CameraSoftwareDevelopmentSolution.html)
# sudo systemctl stop nvargus-daemon
# sudo enableCamInfiniteTimeout=1 nvargus-daemon
