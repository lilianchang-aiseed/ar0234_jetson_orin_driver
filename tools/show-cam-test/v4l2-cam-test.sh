#!/bin/bash

if [ "$#" -ne 1 ]; then
    echo "Usage: $0 <video-id>"
    echo "Example: $0 0"
    exit 1
fi

ID="$1"
DEVICE="/dev/video${ID}"

if [ ! -e "$DEVICE" ]; then
    echo "ERROR: $DEVICE does not exist"
    exit 1
fi

echo "Opening $DEVICE ..."

gst-launch-1.0 -e \
    v4l2src device="$DEVICE" ! \
    videoconvert ! \
    autovideosink sync=false
