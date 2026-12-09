#!/bin/bash

if [ "$#" -ne 1 ]; then
    echo "Usage: $0 <sensor-id>"
    echo "Example: $0 0"
    exit 1
fi

ID="$1"

echo "Opening Argus sensor-id=$ID ..."

gst-launch-1.0 -e \
    nvarguscamerasrc sensor-id="$ID" aeregion="410 50 1510 1150 1.0" ! \
    'video/x-raw(memory:NVMM),format=(string)NV12' ! \
    nvvidconv ! \
    autovideosink sync=false
