#!/usr/bin/env python3
"""Capture AR0234 V4L2 RAW Bayer (no ISP) and identify raw-brightness spikes.
Supports NVIDIA T_R16 RAW10 MSB replication (common on Jetson).

Requires numpy and v4l-utils. cv2/matplotlib are optional for previews/charts.
The driver must support one of: RG10/BG10/GB10/BA10 or pRAA/pBAA/pGAA/pgAA.
"""
import argparse
import csv
import json
import re
import subprocess
import sys
from pathlib import Path

import numpy as np

UNPACKED = {"RG10", "BG10", "GB10", "BA10"}
PACKED = {"pRAA", "pBAA", "pGAA", "pgAA"}
SUPPORTED = UNPACKED | PACKED


def run(cmd, capture=False):
    print("$", " ".join(map(str, cmd)), flush=True)
    return subprocess.run(cmd, check=True, text=True,
                          stdout=subprocess.PIPE if capture else None)


def get_format(device):
    output = run(["v4l2-ctl", "-d", device, "--get-fmt-video"], capture=True).stdout
    def number(key):
        m = re.search(rf"^\s*{re.escape(key)}\s*:\s*(\d+)", output, re.M | re.I)
        return int(m.group(1)) if m else None
    wh = re.search(r"^\s*Width/Height\s*:\s*(\d+)\s*/\s*(\d+)", output, re.M | re.I)
    pf = re.search(r"^\s*Pixel Format\s*:\s*'([^']+)'", output, re.M | re.I)
    if not wh or not pf:
        raise RuntimeError(f"Could not parse V4L2 capture format:\n{output}")
    return {
        "width": int(wh.group(1)), "height": int(wh.group(2)),
        "pixfmt": pf.group(1), "bytesperline": number("Bytes per Line"),
        "sizeimage": number("Size Image"),
    }


def validate_format(info):
    w, h, pf = info["width"], info["height"], info["pixfmt"]
    if pf not in SUPPORTED:
        raise RuntimeError(f"Pixel format {pf!r} is not supported RAW Bayer10; "
                           f"device may be outputting RGB/YUV. Supported: {sorted(SUPPORTED)}")
    if w % 4 != 0 and pf in PACKED:
        raise RuntimeError("Packed RAW10 decoder requires width divisible by 4.")
    min_stride = w * 2 if pf in UNPACKED else w * 5 // 4
    stride = info["bytesperline"] or min_stride
    if stride < min_stride or (pf in UNPACKED and stride % 2):
        raise RuntimeError(f"Invalid bytesperline={stride} for {w}x{h} {pf}")
    frame_bytes = info["sizeimage"] or stride * h
    if frame_bytes < stride * h:
        raise RuntimeError(f"sizeimage={frame_bytes} smaller than image rows={stride*h}")
    return stride, frame_bytes


def diagnose_unpack_alignment(frame, info, stride, requested_shift="auto"):
    """Detect RAW10 in 16-bit containers: right, left-zero, or NVIDIA T_R16.

    NVIDIA T_R16 stores (raw10 << 6) | (raw10 >> 4); the low six bits
    *replicate* the six most significant RAW10 bits, so they are not zero.
    """
    if info["pixfmt"] in PACKED:
        return 0
    w, h = info["width"], info["height"]
    data = np.frombuffer(frame, dtype="<u2", count=h * stride // 2)
    data = data.reshape(h, stride // 2)[:, :w]
    sub = data[::8, ::8].astype(np.uint32)
    maxv = int(sub.max())
    percentiles = np.percentile(sub, [1, 50, 99]).astype(int)
    high10 = sub >> 6
    low6 = sub & 0x3f
    is_replicated = low6 == (high10 >> 4)
    is_left_zero = low6 == 0
    replication_ratio = float(np.mean(is_replicated))
    zero_ratio = float(np.mean(is_left_zero))
    print(f"16-bit sample inspection: min={int(sub.min())}, max={maxv}, "
          f"p01/p50/p99={percentiles.tolist()}")
    print(f"NVIDIA T_R16 MSB replication match: {replication_ratio:.2%}; "
          f"left-aligned with zero padding match: {zero_ratio:.2%}")
    if requested_shift != "auto":
        shift = int(requested_shift)
        if maxv >> shift > 1023:
            raise RuntimeError(f"--bit-shift {shift} would exceed 10-bit range.")
        if shift == 6 and replication_ratio < 0.99 and zero_ratio < 0.99:
            print("WARNING: Bit-shift 6 forced, but RAW16 samples do not look like "
                  "NVIDIA T_R16 or zero-padded left-aligned RAW10.")
    elif maxv <= 1023:
        shift = 0
        print("Detected right-aligned RAW10 (standard V4L2 BA10).")
    elif replication_ratio >= 0.99:
        shift = 6
        print("Detected NVIDIA T_R16 RAW10 with replicated MSBs.")
    elif zero_ratio >= 0.99:
        shift = 6
        print("Detected left-aligned RAW10 with zero padding.")
    else:
        raise RuntimeError("Unknown RAW16 bit layout; avoid decoding blindly. "
                           "Please provide the replication ratios and sample values.")
    print(f"Using RAW bit shift: {shift} (raw10 = raw16 >> {shift})")
    return shift


def unpack_raw(frame, info, stride, bit_shift=0):
    """Convert a *single* frame from bytes to 2-D uint16 native RAW values (0..1023)."""
    w, h, pf = info["width"], info["height"], info["pixfmt"]
    if pf in UNPACKED:
        row = np.frombuffer(frame, dtype="<u2", count=h * stride // 2)
        raw = row.reshape(h, stride // 2)[:, :w]
        if bit_shift:
            raw = raw >> bit_shift
        if np.max(raw[::16, ::16]) > 1023:
            raise RuntimeError("RAW value >1023 even after alignment correction. "
                               "Check format, stride, and capture contents.")
        return raw
    # V4L2 packed 10-bit Bayer: 4 pixels per 5 bytes, low bits in byte 5.
    data = np.frombuffer(frame, dtype=np.uint8, count=h * stride)
    group = data.reshape(h, stride)[:, :w * 5 // 4].reshape(h, w // 4, 5)
    out = np.empty((h, w), dtype=np.uint16)
    low = group[:, :, 4].astype(np.uint16)
    for k in range(4):
        out[:, k::4] = (group[:, :, k].astype(np.uint16) << 2) | ((low >> (2*k)) & 3)
    return out


def save_frame(raw_file, idx, frame_bytes, info, stride, output_dir, label, bit_shift):
    with raw_file.open("rb") as f:
        f.seek(idx * frame_bytes)
        frame = f.read(frame_bytes)
    raw = unpack_raw(frame, info, stride, bit_shift).copy()
    np.save(output_dir / f"{label}_frame{idx:05d}.npy", raw)
    try:
        import cv2
        # Grayscale mosaic preview WITHOUT demosaicing / ISP / auto normalization.
        preview = np.clip(raw >> 2, 0, 255).astype(np.uint8)
        cv2.imwrite(str(output_dir / f"{label}_frame{idx:05d}_raw_mosaic.png"), preview)
    except ImportError:
        print("OpenCV not available: saved .npy only (no PNG preview).")


def analyze(raw_file, info, outdir, threshold, window, roi, sample, max_events, requested_shift):
    stride, frame_bytes = validate_format(info)
    size = raw_file.stat().st_size
    count, remainder = divmod(size, frame_bytes)
    if remainder:
        raise RuntimeError(
            f"RAW file size {size} not divisible by frame size {frame_bytes} "
            f"(remainder {remainder}). Check stride, format and bytesused."
        )
    if count == 0:
        raise RuntimeError("No complete frames in file.")
    w, h = info["width"], info["height"]
    if roi is None:
        x, y, rw, rh = 0, 0, w, h
    else:
        x, y, rw, rh = roi
    if x < 0 or y < 0 or rw < 1 or rh < 1 or x + rw > w or y + rh > h:
        raise ValueError("ROI must fit inside image dimensions.")

    print(f"RAW: {raw_file} | format={info['pixfmt']} | {w}x{h} | "
          f"stride={stride} | frame_bytes={frame_bytes} | frames={count}")
    print(f"ROI=({x},{y},{rw},{rh}), sample every {sample} px; "
          f"threshold={threshold}x rolling median of prior {window} frames")

    with raw_file.open("rb") as stream:
        first_frame = stream.read(frame_bytes)
    bit_shift = diagnose_unpack_alignment(first_frame, info, stride, requested_shift)
    series = []
    with raw_file.open("rb") as stream:
        for i in range(count):
            buf = stream.read(frame_bytes)
            raw = unpack_raw(buf, info, stride, bit_shift)
            pixels = raw[y:y+rh:sample, x:x+rw:sample]
            mean = float(np.mean(pixels))
            median = float(np.median(pixels))
            p95 = float(np.percentile(pixels, 95))
            clipped = float(np.mean(pixels >= 1018) * 100)
            series.append((mean, median, p95, clipped))
            if i % 100 == 0:
                print(f"Processed {i+1}/{count} frames", flush=True)

    means = np.array([v[0] for v in series], dtype=np.float64)
    baseline = np.full(count, np.nan, dtype=np.float64)
    ratio = np.full(count, np.nan, dtype=np.float64)
    spikes = []
    for i in range(1, count):
        baseline[i] = np.median(means[max(0, i-window):i])
        ratio[i] = means[i] / max(baseline[i], 1.0)
        # Rising edge of a bright episode, not each consecutive bright frame.
        if ratio[i] >= threshold and (i == 1 or not (ratio[i-1] >= threshold)):
            spikes.append(i)

    csv_path = outdir / "raw_brightness.csv"
    with csv_path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["frame", "raw_mean", "raw_median", "raw_p95",
                         "raw_saturated_percent", "rolling_mean_baseline", "brightness_ratio", "spike_start"])
        for i, (mean, med, p95, clip) in enumerate(series):
            writer.writerow([i, f"{mean:.4f}", f"{med:.4f}", f"{p95:.4f}",
                             f"{clip:.4f}",
                             "" if np.isnan(baseline[i]) else f"{baseline[i]:.4f}",
                             "" if np.isnan(ratio[i]) else f"{ratio[i]:.4f}",
                             int(i in spikes)])

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        plt.figure(figsize=(12, 4))
        plt.plot(np.arange(count), means, linewidth=1, label="RAW mean (10-bit)")
        if spikes:
            plt.scatter(spikes, means[spikes], marker="x", label="Detected spikes")
        plt.xlabel("Captured frame index (not a hardware timestamp)")
        plt.ylabel("Mean raw pixel value (0..1023)")
        plt.title("AR0234 RAW Bayer brightness")
        plt.grid(alpha=0.3)
        plt.legend()
        plt.tight_layout()
        plt.savefig(outdir / "raw_brightness.png", dpi=140)
        plt.close()
    except ImportError:
        print("matplotlib not available: graph skipped, CSV still saved.")

    for i in spikes[:max_events]:
        save_frame(raw_file, i-1, frame_bytes, info, stride, outdir, f"before_event{i:05d}", bit_shift)
        save_frame(raw_file, i, frame_bytes, info, stride, outdir, f"flash_event{i:05d}", bit_shift)

    print(f"Found {len(spikes)} brightness-spike starts at frame indices: {spikes[:30]}")
    print(f"Saved {csv_path} and up to {max_events} before/after RAW .npy pairs.")
    if not spikes:
        print("No spike detected: event may not have occurred, or threshold may be too high.")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--device", default="/dev/video0")
    p.add_argument("--pixfmt", default="BA10", choices=sorted(SUPPORTED))
    p.add_argument("--width", type=int, default=1920)
    p.add_argument("--height", type=int, default=1200)
    p.add_argument("--count", type=int, default=300, help="Number of RAW frames to capture (300 ~= 1.4 GB for 1920x1200 RG10).")
    p.add_argument("--exposure", type=int, help="Optional fixed V4L2 exposure control value (driver-specific units).")
    p.add_argument("--gain", type=int, help="Optional fixed V4L2 gain control value (driver-specific units).")
    p.add_argument("--outdir", default="./ar0234_raw_debug")
    p.add_argument("--analyze-only", metavar="RAW_FILE", help="Analyze existing file without camera capture.")
    p.add_argument("--stride", type=int, help="Bytes per line (needed only for unusual offline files).")
    p.add_argument("--frame-bytes", type=int, help="Raw bytes per frame (offline files with padding).")
    p.add_argument("--threshold", type=float, default=1.25, help="Flash if mean > threshold * previous rolling median.")
    p.add_argument("--window", type=int, default=15)
    p.add_argument("--sample", type=int, default=8, help="Compute stats on one of each N pixels in each direction.")
    p.add_argument("--roi", type=int, nargs=4, metavar=("X", "Y", "W", "H"), help="Optional fixed-region stats (avoid moving objects).")
    p.add_argument("--max-events", type=int, default=10)
    p.add_argument("--bit-shift", default="auto", choices=["auto"] + [str(i) for i in range(7)],
                   help="RAW 16-bit storage alignment. Auto detects standard BA10 and NVIDIA T_R16 MSB replication.")
    args = p.parse_args()
    if args.count < 1 or args.sample < 1 or args.window < 1 or args.threshold <= 1 or args.max_events < 0:
        p.error("Require count/sample/window > 0, threshold > 1, max-events >= 0")
    outdir = Path(args.outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    if args.analyze_only:
        raw_file = Path(args.analyze_only)
        meta = outdir / "capture_format.json"
        if meta.exists():
            info = json.loads(meta.read_text())
        else:
            info = {"width": args.width, "height": args.height, "pixfmt": args.pixfmt,
                    "bytesperline": args.stride, "sizeimage": args.frame_bytes}
        if args.stride is not None:
            info["bytesperline"] = args.stride
        if args.frame_bytes is not None:
            info["sizeimage"] = args.frame_bytes
    else:
        if not args.device.startswith("/dev/video"):
            p.error("--device should be a V4L2 video capture node, e.g. /dev/video0")
        run(["v4l2-ctl", "-d", args.device,
             f"--set-fmt-video=width={args.width},height={args.height},pixelformat={args.pixfmt}"])
        info = get_format(args.device)
        if info["pixfmt"] != args.pixfmt or info["width"] != args.width or info["height"] != args.height:
            raise RuntimeError(
                f"Requested {args.width}x{args.height} {args.pixfmt}, but driver reports "
                f"{info['width']}x{info['height']} {info['pixfmt']}. "
                "Check --list-formats-ext; the requested format was not applied."
            )
        validate_format(info)
        (outdir / "capture_format.json").write_text(json.dumps(info, indent=2) + "\n")
        raw_file = outdir / "capture.raw"
        # Reset Argus leftovers and enable explicit V4L2 capture settings.
        run(["v4l2-ctl", "-d", args.device,
             "--set-ctrl=bypass_mode=0,sensor_mode=0,override_enable=1"])
        # Set controls after format negotiation. Values/units depend on the camera driver.
        for name, value in (("exposure", args.exposure), ("gain", args.gain)):
            if value is not None:
                run(["v4l2-ctl", "-d", args.device, f"--set-ctrl={name}={value}"])
        # Under Mode 1, begin the trigger signal first. This ctrl is documented by Kurokesu.
        run(["v4l2-ctl", "-d", args.device,
             "--set-ctrl=override_capture_timeout_ms=-1"])
        run(["v4l2-ctl", "-d", args.device, "--stream-mmap=4",
             f"--stream-count={args.count}", f"--stream-to={raw_file}"])
    analyze(raw_file, info, outdir, args.threshold, args.window, args.roi,
            args.sample, args.max_events, args.bit_shift)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (RuntimeError, ValueError, subprocess.CalledProcessError, OSError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        sys.exit(1)
