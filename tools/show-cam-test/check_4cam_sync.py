#!/usr/bin/env python3

import cv2
import time

DEVICES = [
    "/dev/video0",
    "/dev/video1",
    "/dev/video2",
    "/dev/video3",
]

caps = []

for dev in DEVICES:
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
    cap.set(cv2.CAP_PROP_FPS, 30)

    if not cap.isOpened():
        raise RuntimeError(f"Cannot open {dev}")

    caps.append(cap)

print("Opened all cameras.")
print()
print("frame   cam0(ms)        cam1(ms)        cam2(ms)        cam3(ms)        max_diff(ms)")

for frame_idx in range(200):

    timestamps = []

    # grab first, to reduce software timing difference
    for cap in caps:
        if not cap.grab():
            raise RuntimeError("grab failed")

    # then retrieve
    for cap in caps:
        ok, frame = cap.retrieve()

        if not ok:
            raise RuntimeError("retrieve failed")

        # software timestamp immediately after receiving frame
        timestamps.append(time.monotonic_ns())

    t0 = timestamps[0]

    rel_ms = [
        (t - t0) / 1e6
        for t in timestamps
    ]

    diff_ms = (max(timestamps) - min(timestamps)) / 1e6

    print(
        f"{frame_idx:04d}    "
        f"{rel_ms[0]:10.3f}    "
        f"{rel_ms[1]:10.3f}    "
        f"{rel_ms[2]:10.3f}    "
        f"{rel_ms[3]:10.3f}    "
        f"{diff_ms:10.3f}"
    )

for cap in caps:
    cap.release()
