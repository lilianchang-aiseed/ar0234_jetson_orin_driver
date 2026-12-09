#!/usr/bin/env python3
"""
v4l2_color_camera.py

Low-latency AR0234 camera node: reads raw Bayer frames straight from V4L2
(/dev/videoN, bypassing Argus and the ISP) and publishes small colour images
stamped with the real GPIO trigger edge.

Why: through Argus a frame reaches ROS ~53 ms after the trigger (Argus holds
each frame until the next one starts) with ~20 ms spread across cameras.
Via V4L2 in trigger mode 1 the frame ends 17.6 ms + exposure after the
trigger (20.6 ms at 3 ms) within 0.5 ms on every camera, and reaches a ROS
subscriber ~31 ms after the trigger (p95 34.4 ms, 3 cameras, 320x320
colour). Mode 2 also works but frames end ~32.5 ms after the trigger
and the sensor adds a few untriggered frames.

Pipeline per frame (~6.5 ms with 3 cameras' frames arriving together):
- frames land in USERPTR buffers (our own cached memory, see V4L2Capture),
  so the 1200x1200 crop holding the fisheye circle (same box as the Argus
  node's 320x320 output) is read in place. With the driver's MMAP buffers
  (uncached) the crop first had to be copied out, ~10 ms with 3 cameras;
- the crop is read as two 2-channel images: even sensor rows (G R) and odd
  rows (B G), i.e. "superpixel" demosaic, each 2x2 Bayer block -> one RGB
  pixel;
- each is resized 600x600 -> output size (bilinear by default; --resize area
  is sharper on fine detail but ~3.5 ms slower);
- black level, white balance, gain and gamma are applied with one 65536-entry
  lookup table per channel.

No ISP means: no noise reduction, no lens shading correction, and our own
simple auto exposure / white balance:
- exposure is fixed (--exposure-ms, default 1 ms);
- auto gain drives the sensor's analog gain (then digital gain once analog is
  maxed) so the image circle's mean brightness reaches --target;
- gray-world white balance, smoothed; --wb R,G,B fixes it instead;
- black level is measured from the dark sensor area left of the crop.
LUTs and sensor gain writes happen on a worker thread, never on the capture
path.

Stamping: header.stamp is the trigger edge read from trigger_edge_shm.py
(written by gpio_i2c_trigger.py) plus --image-time-offset-ms (default: the
middle of the exposure, ~1.8 ms at 1 ms exposure in mode 1; see
READOUT_MS). The edge is chosen as the one nearest to
(end of frame - expected delay), expected delay = --delay-base-ms + exposure.
End of frame is the driver's hardware timestamp moved onto CLOCK_MONOTONIC
by a learned offset, so a busy thread can't shift a frame onto the wrong
edge. -v logs the measured delays per camera.

Works in trigger mode 1 (frame ends 17.6 ms + exposure after the trigger)
or 2 (~32.5 ms); read from /sys/module/nv_ar0234/parameters/trigger_mode.
Exposure and gain are written after STREAMON: written before, the driver
never applies them to the powered-off sensor.

Topics match the Argus node (multi_mipi_camera_raw_ar0234_trigger.py), so
either can feed the same consumers and recordings: /camera_N/image_raw (bgr8)
and /camera_N/camera_info (size only, like the Argus node). Only one of the
two nodes can use a given camera (/dev/videoN) at a time.

Logical camera N is resolved from the stable platform:tegra-capture-vi:N bus
channel, so a missing camera does not shift the remaining ROS topic IDs.
--disable-vi-mapping restores direct logical ID = /dev/video ID mapping.

    python3 v4l2_color_camera.py -v
    python3 v4l2_color_camera.py --cameras 0 --output-size 320 --exposure-ms 1
"""

import argparse
import collections
import ctypes
import fcntl
import glob
import mmap
import os
import queue
import re
import select
import subprocess
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from numpy.lib.stride_tricks import as_strided
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image

from trigger_edge_shm import TriggerEdgeReader

NUM_CAMERAS = 4
SENSOR_W, SENSOR_H = 1920, 1200
# 1200x1200 square around the union of all units' image circles (same box the
# Argus node uses for square outputs). Even offsets keep the GRBG phase.
CROP_X0, CROP_Y0, CROP_SIZE = 350, 0, 1200
# Dark sensor strip left of the crop (outside every image circle): black level.
BLACK_ROWS, BLACK_COLS = slice(300, 900), slice(0, 200)

NUM_BUFFERS = 4
DEFAULT_EXPOSURE_MS = 1.0
# Trigger -> hardware end of frame. Only centres the +-half-period matching
# window. Mode 1: 17.6 ms + exposure (20.3..20.9 ms at 3 ms on 3 cameras;
# earlier 14.7 ms figures were taken while exposure silently stayed at the
# sensor default). Mode 2: ~32.5 ms whatever the exposure (the exposure ends
# at a fixed point after the sync pulse).
MODE1_DELAY_BASE_MS = 17.6
MODE2_DELAY_MS = 32.5

# header.stamp = trigger edge + image time offset, so the stamp is the moment
# the image shows (middle of the exposure) rather than the trigger.
# The AR0234 is global shutter: every row exposes together, then the frame is
# read out. Readout = 1200 rows x line_length 2448 / pix_clk 180 MHz
# (13.6 us/row, device tree mode 0) = 16.3 ms. With the measured end of
# frame, exposure therefore starts ~1.3 ms after the recorded trigger in
# mode 1 (17.6 - 16.3), and ends ~16.2 ms after it in mode 2 (32.5 - 16.3,
# where the exposure end is fixed and its start moves with exposure).
# Derived, not yet measured directly: confirm with a gyro vs optical flow lag
# run and adjust --image-time-offset-ms.
READOUT_MS = 16.3
MODE1_EXPOSURE_START_MS = MODE1_DELAY_BASE_MS - READOUT_MS
MODE2_EXPOSURE_END_MS = MODE2_DELAY_MS - READOUT_MS
TRIGGER_MODE_PATH = "/sys/module/nv_ar0234/parameters/trigger_mode"

# v4l2 'gain' is gain x100 (device tree: gain_factor 100, 169..1600). The
# control accepts 1601 but the driver then writes an invalid register value
# that the sensor ignores, so never go above 1600.
GAIN_MIN, GAIN_MAX = 169, 1600
DEFAULT_TARGET = 0.18               # mean linear brightness of the circle (0..1)
DIGITAL_GAIN_MAX = 8.0
AE_INTERVAL_SEC = 0.5
AE_STEP = 0.6                       # fraction of the log error corrected per step
AWB_SMOOTH = 0.3
GAMMA = 1 / 2.2
STATUS_INTERVAL_SEC = 5.0
FRAME_TIMEOUT_SEC = 1.0
# Only used if the driver refuses USERPTR and we fall back to its MMAP
# buffers: those are uncached DMA memory, processing straight from them took
# ~49 ms/frame vs 1.8 ms from a cached copy. One copy of the crop is
# bandwidth-bound (4.7 ms single-threaded); split over 4 threads it is ~2 ms.
COPY_THREADS = 4   # 8 measured no faster: total uncached read bandwidth is the limit
COPY_POOL = ThreadPoolExecutor(max_workers=COPY_THREADS, thread_name_prefix="crop_copy")
# Hardware timestamps (end of frame) are on a clock with a constant offset
# from CLOCK_MONOTONIC; the offset is learned as the minimum of
# (arrival - hw ts) over the last frames, i.e. dequeue with no CPU delay.
TS_OFFSET_WINDOW = 200
# Exposure/gain written right after STREAMON don't reliably reach the sensor
# in trigger mode 1 (it ran ~10x too dark); write them again once frames flow.
CTRL_REAPPLY_AT_FRAMES = (3, 60)

# ---------------------------------------------------------------- V4L2 ioctls
V4L2_BUF_TYPE_VIDEO_CAPTURE = 1
V4L2_MEMORY_MMAP = 1
V4L2_MEMORY_USERPTR = 2
V4L2_FIELD_NONE = 1
PIX_BA10 = ord("B") | ord("A") << 8 | ord("1") << 16 | ord("0") << 24  # SGRBG10


def _video_device_number(path):
    match = re.search(r"(\d+)$", path)
    return int(match.group(1)) if match else -1


def discover_camera_mapping(logger):
    """Map stable logical VI channel IDs to current /dev/video devices."""
    mapping = {}
    ambiguous_ids = set()
    devices = sorted(glob.glob("/dev/video*"), key=_video_device_number)

    for device in devices:
        try:
            result = subprocess.run(
                ["v4l2-ctl", "-d", device, "--info"],
                check=False,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                timeout=3.0,
            )
        except FileNotFoundError as exc:
            raise RuntimeError(
                "v4l2-ctl is required for persistent VI camera mapping"
            ) from exc
        except subprocess.TimeoutExpired:
            logger.warn(f"Timed out while inspecting {device}")
            continue

        output = result.stdout
        if result.returncode != 0:
            continue
        if "tegra-video" not in output or "ar0234" not in output.lower():
            continue

        match = re.search(
            r"Bus info\s*:\s*platform:tegra-capture-vi:(\d+)", output
        )
        if match is None:
            logger.error(f"Cannot determine VI channel for {device}; ignoring it")
            continue

        logical_id = int(match.group(1))
        if not 0 <= logical_id < NUM_CAMERAS:
            logger.error(f"Ignoring {device}: unexpected VI channel {logical_id}")
            continue
        if logical_id in mapping or logical_id in ambiguous_ids:
            logger.error(
                f"Ambiguous VI channel {logical_id}: multiple AR0234 nodes; "
                "leaving this logical camera unavailable"
            )
            mapping.pop(logical_id, None)
            ambiguous_ids.add(logical_id)
            continue

        mapping[logical_id] = device

    for logical_id in range(NUM_CAMERAS):
        device = mapping.get(logical_id)
        if device is None:
            logger.warn(f"Logical camera {logical_id}: MISSING")
        else:
            logger.info(
                f"Logical camera {logical_id}: VI channel {logical_id}, {device}"
            )

    return mapping


class v4l2_pix_format(ctypes.Structure):
    _fields_ = [(n, ctypes.c_uint32) for n in (
        "width", "height", "pixelformat", "field", "bytesperline", "sizeimage",
        "colorspace", "priv", "flags", "ycbcr_enc", "quantization", "xfer_func")]


class _fmt_union(ctypes.Union):
    # the kernel union holds pointers, so it is 8-byte aligned (fmt at offset 8)
    _fields_ = [("pix", v4l2_pix_format), ("raw_data", ctypes.c_uint8 * 200),
                ("_align", ctypes.c_void_p)]


class v4l2_format(ctypes.Structure):
    _fields_ = [("type", ctypes.c_uint32), ("fmt", _fmt_union)]


class v4l2_requestbuffers(ctypes.Structure):
    _fields_ = [("count", ctypes.c_uint32), ("type", ctypes.c_uint32),
                ("memory", ctypes.c_uint32), ("capabilities", ctypes.c_uint32),
                ("flags", ctypes.c_uint8), ("reserved", ctypes.c_uint8 * 3)]


class timeval(ctypes.Structure):
    _fields_ = [("tv_sec", ctypes.c_long), ("tv_usec", ctypes.c_long)]


class v4l2_timecode(ctypes.Structure):
    _fields_ = [("type", ctypes.c_uint32), ("flags", ctypes.c_uint32),
                ("frames", ctypes.c_uint8), ("seconds", ctypes.c_uint8),
                ("minutes", ctypes.c_uint8), ("hours", ctypes.c_uint8),
                ("userbits", ctypes.c_uint8 * 4)]


class _buf_m(ctypes.Union):
    _fields_ = [("offset", ctypes.c_uint32), ("userptr", ctypes.c_ulong),
                ("planes", ctypes.c_void_p), ("fd", ctypes.c_int32)]


class v4l2_buffer(ctypes.Structure):
    _fields_ = [("index", ctypes.c_uint32), ("type", ctypes.c_uint32),
                ("bytesused", ctypes.c_uint32), ("flags", ctypes.c_uint32),
                ("field", ctypes.c_uint32), ("timestamp", timeval),
                ("timecode", v4l2_timecode), ("sequence", ctypes.c_uint32),
                ("memory", ctypes.c_uint32), ("m", _buf_m), ("length", ctypes.c_uint32),
                ("reserved2", ctypes.c_uint32), ("request_fd", ctypes.c_int32)]


def _ioc(direction, nr, size):
    return (direction << 30) | (size << 16) | (ord("V") << 8) | nr


VIDIOC_S_FMT = _ioc(3, 5, ctypes.sizeof(v4l2_format))
VIDIOC_REQBUFS = _ioc(3, 8, ctypes.sizeof(v4l2_requestbuffers))
VIDIOC_QUERYBUF = _ioc(3, 9, ctypes.sizeof(v4l2_buffer))
VIDIOC_QBUF = _ioc(3, 15, ctypes.sizeof(v4l2_buffer))
VIDIOC_DQBUF = _ioc(3, 17, ctypes.sizeof(v4l2_buffer))
VIDIOC_STREAMON = _ioc(1, 18, ctypes.sizeof(ctypes.c_int))
VIDIOC_STREAMOFF = _ioc(1, 19, ctypes.sizeof(ctypes.c_int))
assert ctypes.sizeof(v4l2_format) == 208 and ctypes.sizeof(v4l2_buffer) == 88


def set_ctrls(dev, **ctrls):
    args = ",".join(f"{k}={v}" for k, v in ctrls.items())
    subprocess.run(["v4l2-ctl", "-d", dev, "--set-ctrl", args], check=True,
                   stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)


class V4L2Capture:
    """Minimal streaming capture of raw SGRBG10 frames.

    Uses USERPTR buffers by default: page-aligned anonymous memory we own,
    which is normal cached RAM (the capture engine reaches it through the
    SMMU; vb2 invalidates the CPU cache at dequeue). Reading it is ~7x faster
    than the driver's MMAP buffers, which are uncached DMA memory (crop copy
    0.67 vs 5.0 ms), so frames are processed in place with no copy. Falls back
    to MMAP if the driver refuses USERPTR; then `cached` is False and the
    caller should copy out first.
    """

    def __init__(self, dev, memory="userptr"):
        self.dev = dev
        self.fd = os.open(dev, os.O_RDWR | os.O_NONBLOCK)
        fmt = v4l2_format(type=V4L2_BUF_TYPE_VIDEO_CAPTURE)
        fmt.fmt.pix.width, fmt.fmt.pix.height = SENSOR_W, SENSOR_H
        fmt.fmt.pix.pixelformat, fmt.fmt.pix.field = PIX_BA10, V4L2_FIELD_NONE
        fcntl.ioctl(self.fd, VIDIOC_S_FMT, fmt)
        if (fmt.fmt.pix.width, fmt.fmt.pix.height) != (SENSOR_W, SENSOR_H):
            raise RuntimeError(f"{dev}: driver chose {fmt.fmt.pix.width}x{fmt.fmt.pix.height}")
        self.row_stride = fmt.fmt.pix.bytesperline
        self.size = fmt.fmt.pix.sizeimage
        self.maps, self.frames, self.addrs = [], [], []

        self.memory = V4L2_MEMORY_USERPTR if memory == "userptr" else V4L2_MEMORY_MMAP
        try:
            req = self._reqbufs(self.memory)
        except OSError:
            if self.memory != V4L2_MEMORY_USERPTR:
                raise
            self.memory = V4L2_MEMORY_MMAP
            req = self._reqbufs(self.memory)
        self.cached = self.memory == V4L2_MEMORY_USERPTR
        self.length = (self.size + mmap.PAGESIZE - 1) // mmap.PAGESIZE * mmap.PAGESIZE

        for i in range(req.count):
            if self.cached:
                mm = mmap.mmap(-1, self.length)   # anonymous, page aligned, cached
                self.addrs.append(ctypes.addressof(ctypes.c_char.from_buffer(mm)))
            else:
                buf = self._buf(i)
                fcntl.ioctl(self.fd, VIDIOC_QUERYBUF, buf)
                mm = mmap.mmap(self.fd, buf.length, mmap.MAP_SHARED,
                               mmap.PROT_READ | mmap.PROT_WRITE, offset=buf.m.offset)
            self.maps.append(mm)
            self.frames.append(np.ndarray((SENSOR_H, SENSOR_W), np.uint16, mm,
                                          strides=(self.row_stride, 2)))
            self.requeue(i)
        fcntl.ioctl(self.fd, VIDIOC_STREAMON, ctypes.c_int(V4L2_BUF_TYPE_VIDEO_CAPTURE))

    def _reqbufs(self, memory):
        req = v4l2_requestbuffers(count=NUM_BUFFERS, type=V4L2_BUF_TYPE_VIDEO_CAPTURE,
                                  memory=memory)
        fcntl.ioctl(self.fd, VIDIOC_REQBUFS, req)
        return req

    def _buf(self, index=0):
        return v4l2_buffer(index=index, type=V4L2_BUF_TYPE_VIDEO_CAPTURE, memory=self.memory)

    def dequeue(self, timeout):
        """(buffer index, frame array, hw end-of-frame ns) or None on timeout.
        The frame aliases the capture buffer until requeue()."""
        r, _, _ = select.select([self.fd], [], [], timeout)
        if not r:
            return None
        buf = self._buf()
        try:
            fcntl.ioctl(self.fd, VIDIOC_DQBUF, buf)
        except BlockingIOError:
            return None
        hw_ns = buf.timestamp.tv_sec * 1_000_000_000 + buf.timestamp.tv_usec * 1000
        return buf.index, self.frames[buf.index], hw_ns

    def requeue(self, index):
        buf = self._buf(index)
        if self.cached:
            buf.m.userptr = self.addrs[index]
            buf.length = self.length
        fcntl.ioctl(self.fd, VIDIOC_QBUF, buf)

    def close(self):
        try:
            fcntl.ioctl(self.fd, VIDIOC_STREAMOFF, ctypes.c_int(V4L2_BUF_TYPE_VIDEO_CAPTURE))
        except OSError:
            pass
        os.close(self.fd)   # releases the driver's hold on USERPTR pages first
        self.frames.clear()
        for mm in self.maps:
            try:
                mm.close()
            except BufferError:
                pass


# ------------------------------------------------------------ image pipeline
def build_lut(black, gain):
    """uint16 raw (10 bit in the top bits) -> gamma-encoded uint8."""
    x = (np.arange(65536, dtype=np.float32) - black) * (gain / (65535.0 - black))
    return (np.clip(x, 0.0, 1.0) ** GAMMA * 255.0 + 0.5).astype(np.uint8)


class ColorPipeline:
    def __init__(self, out_size, interp):
        self.out_size = out_size
        self.interp = interp
        half = CROP_SIZE // 2
        yy, xx = np.mgrid[0:out_size, 0:out_size]
        r = out_size * 0.38   # well inside every image circle
        self.disc = (xx - out_size / 2) ** 2 + (yy - out_size / 2) ** 2 < r * r
        self._shape = (half, half, 2)

    def _rows(self, frame, parity):
        base = frame[parity, :]   # frame: the crop, in cached memory
        rs = frame.strides[0]
        return as_strided(base, shape=self._shape, strides=(2 * rs, 4, 2), writeable=False)

    def linear(self, frame):
        """Superpixel demosaic + resize of the CROP_SIZE x CROP_SIZE crop copy:
        (B, G, R) uint16 planes at out_size."""
        size = (self.out_size, self.out_size)
        gr = cv2.resize(self._rows(frame, 0), size, interpolation=self.interp)  # G1, R
        bg = cv2.resize(self._rows(frame, 1), size, interpolation=self.interp)  # B, G2
        g = ((gr[..., 0].astype(np.uint32) + bg[..., 1]) >> 1).astype(np.uint16)
        return bg[..., 0], g, gr[..., 1]

    @staticmethod
    def to_bgr8(planes, luts):
        b, g, r = planes
        out = np.empty(b.shape + (3,), np.uint8)
        out[..., 0] = np.take(luts[0], b)
        out[..., 1] = np.take(luts[1], g)
        out[..., 2] = np.take(luts[2], r)
        return out


# ----------------------------------------------------------- per-camera loop
class CameraWorker:
    def __init__(self, node, logical_id, device, opts, pipeline, wall0, mono0, ae_queue):
        self.node = node
        self.id = logical_id
        self.dev = device
        self.opts = opts
        self.pipe = pipeline
        self.wall0, self.mono0 = wall0, mono0
        self.ae_queue = ae_queue
        self.bridge = CvBridge()
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.pub = node.create_publisher(Image, f"/camera_{logical_id}/image_raw", qos)
        self.info_pub = node.create_publisher(CameraInfo, f"/camera_{logical_id}/camera_info", qos)
        self.frame_id = f"camera_{logical_id}_optical_frame"
        self.edges = TriggerEdgeReader()

        self.exposure_us = round(opts.exposure_ms * 1000)
        self.expected_ns = round(opts.expected_delay_ms * 1e6)
        self.image_offset_ns = round(opts.image_time_offset_ms * 1e6)
        self.analog_gain = opts.gain if opts.gain else 400
        self.digital_gain = 1.0
        self.black = 2600.0
        self.wb = list(opts.wb) if opts.wb else [1.6, 1.0, 1.6]   # B, G, R
        self.luts = self._make_luts()
        self.lock = threading.Lock()

        self.crop = np.empty((CROP_SIZE, CROP_SIZE), np.uint16)
        self._chunks = np.array_split(np.arange(CROP_SIZE), COPY_THREADS)
        self.ts_offsets = collections.deque(maxlen=TS_OFFSET_WINDOW)
        self.last_seq = None
        self.n_total = 0
        self.last_ae = 0.0
        self.stat_t0 = time.monotonic()
        self.n_frames = self.n_pub = 0
        self.delays, self.lags, self.proc = [], [], []
        self.running = True
        self.thread = threading.Thread(target=self.run, daemon=True)

    def _make_luts(self):
        g = self.digital_gain
        return [build_lut(self.black, g * self.wb[0]), build_lut(self.black, g * self.wb[1]),
                build_lut(self.black, g * self.wb[2])]

    def start(self):
        set_ctrls(self.dev, bypass_mode=0)
        self.cap = V4L2Capture(self.dev, self.opts.buffers)
        if not self.cap.cached:
            self.node.get_logger().warn(f"camera {self.id}: USERPTR refused, using uncached "
                                        f"MMAP buffers (+~10 ms per frame)")
        # Only once streaming: before STREAMON the sensor is powered off and
        # tegracam does not write exposure/gain to it (they silently stay at
        # the mode table's defaults). In trigger mode 1 even a write right
        # after STREAMON is lost, so _handle() repeats it once frames flow.
        set_ctrls(self.dev, exposure=self.exposure_us, gain=self.analog_gain)
        self.node.get_logger().info(f"camera {self.id}: streaming {self.dev}")
        self.thread.start()

    def run(self):
        log = self.node.get_logger()
        while self.running and rclpy.ok():
            got = self.cap.dequeue(FRAME_TIMEOUT_SEC)
            if got is None:
                log.warn(f"camera {self.id}: no frame in {FRAME_TIMEOUT_SEC:.0f} s "
                         f"(is gpio_i2c_trigger.py running, trigger mode 1?)",
                         throttle_duration_sec=5.0)
                continue
            arrival = time.monotonic_ns()
            index, frame, hw_ns = got
            try:
                self._handle(frame, arrival, hw_ns)
            finally:
                self.cap.requeue(index)

    def _reapply_ctrls(self):
        # V4L2 skips the driver when a control is set to the value it already
        # holds, so step each one by a unit and back to force a real write.
        g = self.analog_gain
        try:
            set_ctrls(self.dev, exposure=self.exposure_us + 1, gain=g + 1 if g < GAIN_MAX else g - 1)
            set_ctrls(self.dev, exposure=self.exposure_us, gain=g)
        except subprocess.CalledProcessError as e:
            self.node.get_logger().error(f"camera {self.id}: cannot set exposure: {e}")

    def _copy_crop(self, frame):
        futs = [COPY_POOL.submit(np.copyto, self.crop[r[0]:r[-1] + 1],
                                 frame[CROP_Y0 + r[0]:CROP_Y0 + r[-1] + 1,
                                       CROP_X0:CROP_X0 + CROP_SIZE])
                for r in self._chunks]
        for f in futs:
            f.result()

    def _handle(self, frame, arrival, hw_ns):
        self.n_frames += 1
        self.n_total += 1
        if self.n_total in CTRL_REAPPLY_AT_FRAMES:
            threading.Thread(target=self._reapply_ctrls, daemon=True).start()
        # end of frame on CLOCK_MONOTONIC, immune to how late we dequeued
        self.ts_offsets.append(arrival - hw_ns)
        eof = hw_ns + min(self.ts_offsets)
        period = self.edges.period_ns()
        edge = None
        if period:
            edge = self.edges.edge_at_or_before(eof - self.expected_ns + period // 2)
        if edge is None:
            return
        seq, edge_ns = edge
        self.delays.append(eof - edge_ns)
        self.lags.append(arrival - edge_ns)
        if seq == self.last_seq or (self.opts.publish_every > 1 and seq % self.opts.publish_every):
            return
        self.last_seq = seq

        t0 = time.perf_counter()
        if self.cap.cached:
            crop = frame[CROP_Y0:CROP_Y0 + CROP_SIZE, CROP_X0:CROP_X0 + CROP_SIZE]
        else:
            self._copy_crop(frame)
            crop = self.crop
        planes = self.pipe.linear(crop)
        with self.lock:
            luts = self.luts
        bgr = ColorPipeline.to_bgr8(planes, luts)
        msg = self.bridge.cv2_to_imgmsg(bgr, encoding="bgr8")
        msg.header.stamp = Time(
            nanoseconds=self.wall0 + (edge_ns + self.image_offset_ns - self.mono0)
        ).to_msg()
        msg.header.frame_id = self.frame_id
        self.pub.publish(msg)
        info = CameraInfo()
        info.header = msg.header
        info.width, info.height = msg.width, msg.height
        info.distortion_model = "plumb_bob"
        self.info_pub.publish(info)
        self.proc.append(time.perf_counter() - t0)
        self.n_pub += 1

        now = time.monotonic()
        if now - self.last_ae >= AE_INTERVAL_SEC:
            self.last_ae = now
            black = float(np.median(np.array(frame[BLACK_ROWS, BLACK_COLS])))
            means = [float(p[self.pipe.disc].mean()) for p in planes]   # B, G, R
            self.ae_queue.put((self, black, means))
        if self.opts.verbose and now - self.stat_t0 >= STATUS_INTERVAL_SEC:
            self._status(now)

    def _status(self, now):
        dt = now - self.stat_t0
        d = np.array(self.delays) / 1e6
        lag = np.array(self.lags) / 1e6
        p = np.array(self.proc) * 1e3
        self.node.get_logger().info(
            f"camera {self.id}: {self.n_frames / dt:.2f} fps in, {self.n_pub / dt:.2f} published, "
            f"trigger->end of frame {d.min():.1f}..{d.max():.1f} ms (expected {self.expected_ns / 1e6:.1f}), "
            f"->dequeued median {np.median(lag):.1f} ms, "
            f"processing median {np.median(p):.2f} ms, analog gain {self.analog_gain}, "
            f"digital x{self.digital_gain:.2f}, wb B/G/R {self.wb[0]:.2f}/{self.wb[1]:.2f}/{self.wb[2]:.2f}, "
            f"black {self.black / 64:.1f}/1023")
        self.stat_t0, self.n_frames, self.n_pub = now, 0, 0
        self.delays, self.lags, self.proc = [], [], []

    def stop(self):
        self.running = False
        self.thread.join(timeout=2.0)
        self.cap.close()
        self.edges.close()


def ae_worker(q, opts):
    """Off the capture path: sensor gain writes and LUT rebuilds."""
    while True:
        cam, black, means = q.get()
        if cam is None:
            return
        cam.black = 0.8 * cam.black + 0.2 * black
        b, g, r = (max(m - cam.black, 1.0) for m in means)
        if not opts.wb:
            target_wb = [min(max(g / b, 0.5), 4.0), 1.0, min(max(g / r, 0.5), 4.0)]
            cam.wb = [(1 - AWB_SMOOTH) * w + AWB_SMOOTH * t for w, t in zip(cam.wb, target_wb)]
        if not opts.gain:
            level = g / (65535.0 - cam.black) * cam.digital_gain   # after digital gain
            ratio = (opts.target / max(level, 1e-4)) ** AE_STEP
            if cam.analog_gain < GAIN_MAX or ratio < 1 and cam.digital_gain <= 1.0:
                new = int(min(max(cam.analog_gain * ratio, GAIN_MIN), GAIN_MAX))
                if new != cam.analog_gain:
                    try:
                        set_ctrls(cam.dev, gain=new)
                        cam.analog_gain = new
                    except subprocess.CalledProcessError:
                        pass
            else:
                cam.digital_gain = min(max(cam.digital_gain * ratio, 1.0), DIGITAL_GAIN_MAX)
        luts = cam._make_luts()
        with cam.lock:
            cam.luts = luts


class V4L2ColorNode(Node):
    def __init__(self, opts):
        super().__init__("v4l2_color_camera")
        self.opts = opts
        interp = cv2.INTER_AREA if opts.resize == "area" else cv2.INTER_LINEAR
        self.pipeline = ColorPipeline(opts.output_size, interp)
        self.ae_queue = queue.Queue()
        self.ae_thread = threading.Thread(target=ae_worker, args=(self.ae_queue, opts), daemon=True)
        self.ae_thread.start()
        wall0, mono0 = time.time_ns(), time.monotonic_ns()
        self.cams = []

        if opts.disable_vi_mapping:
            self.get_logger().warn(
                "VI mapping disabled; logical camera IDs follow /dev/video IDs directly"
            )
            mapping = {
                logical_id: f"/dev/video{logical_id}"
                for logical_id in opts.cameras
            }
        else:
            mapping = discover_camera_mapping(self.get_logger())
            if 3 in mapping and 2 not in mapping:
                mapping[2] = mapping.pop(3)
            elif 2 in mapping and 3 in mapping:
                mapping[2], mapping[3] = mapping[3], mapping[2]

        for logical_id in opts.cameras:
            device = mapping.get(logical_id)
            if device is None:
                self.get_logger().error(
                    f"camera {logical_id}: unavailable; other cameras will continue"
                )
                continue
            cam = CameraWorker(
                self, logical_id, device, opts, self.pipeline,
                wall0, mono0, self.ae_queue
            )
            try:
                cam.start()
            except (OSError, RuntimeError, subprocess.CalledProcessError) as e:
                self.get_logger().error(
                    f"camera {logical_id}: cannot start {device}: {e}; "
                    "other cameras will continue"
                )
                if hasattr(cam, "cap"):
                    cam.cap.close()
                cam.edges.close()
                continue
            self.cams.append(cam)
        if not self.cams:
            raise RuntimeError("no camera could be started")

    def shutdown(self):
        for cam in self.cams:
            cam.stop()
        self.ae_queue.put((None, 0, 0))


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("-v", "--verbose", action="store_true", help="log rates, delays, gains every 5 s")
    p.add_argument("--cameras", default=None,
                   help="comma-separated logical VI camera IDs (default: 0,1,2,3)")
    p.add_argument(
        "--disable-vi-mapping",
        action="store_true",
        help="map logical IDs directly to /dev/video IDs instead of stable VI channels",
    )
    p.add_argument("--output-size", type=int, default=320, help="square output size (default 320)")
    p.add_argument("--resize", choices=("linear", "area"), default="linear",
                   help="downscale filter: linear ~0.6 ms, area sharper ~2.3 ms per plane pair")
    p.add_argument("--exposure-ms", type=float, default=DEFAULT_EXPOSURE_MS,
                   help="fixed exposure (default %(default)s)")
    p.add_argument("--gain", type=int, default=0,
                   help=f"fixed analog gain {GAIN_MIN}..{GAIN_MAX}; 0 = auto (default)")
    p.add_argument("--target", type=float, default=DEFAULT_TARGET,
                   help="auto gain target, mean linear brightness 0..1 (default %(default)s)")
    p.add_argument("--wb", type=lambda s: [float(v) for v in s.split(",")][::-1], default=None,
                   metavar="R,G,B", help="fixed white balance gains; default gray-world auto")
    p.add_argument("--buffers", choices=("userptr", "mmap"), default="userptr",
                   help="capture buffers: userptr = our cached memory (fast, default), "
                        "mmap = driver's uncached memory (copied out first)")
    p.add_argument("--publish-every", type=int, default=1,
                   help="publish 1 of every N trigger edges, same edges on every camera")
    p.add_argument("--image-time-offset-ms", type=float, default=None,
                   help="added to the trigger time for header.stamp, so it marks the "
                        f"middle of the exposure (default: mode 1 {MODE1_EXPOSURE_START_MS:.1f} "
                        f"+ exposure/2, mode 2 {MODE2_EXPOSURE_END_MS:.1f} - exposure/2); "
                        "0 stamps the raw trigger time")
    p.add_argument("--expected-delay-ms", type=float, default=None,
                   help="trigger -> end of frame, centres edge matching (default: "
                        f"mode 1 {MODE1_DELAY_BASE_MS} + exposure, mode 2 {MODE2_DELAY_MS})")
    args, ros_args = p.parse_known_args(argv)
    if args.cameras is None:
        args.cameras = list(range(NUM_CAMERAS))
    else:
        args.cameras = sorted({int(c) for c in args.cameras.split(",")})
    if any(c < 0 or c >= NUM_CAMERAS for c in args.cameras):
        p.error(f"--cameras IDs must be between 0 and {NUM_CAMERAS - 1}")
    if args.wb is not None and len(args.wb) != 3:
        p.error("--wb needs three values R,G,B")
    if args.output_size % 2 or not 16 <= args.output_size <= 600:
        p.error("--output-size must be even, 16..600")
    if args.gain and not GAIN_MIN <= args.gain <= GAIN_MAX:
        p.error(f"--gain must be {GAIN_MIN}..{GAIN_MAX} or 0")
    return args, ros_args


def main(argv=None):
    opts, ros_args = parse_args(argv)
    try:
        mode = open(TRIGGER_MODE_PATH).read().strip()
    except OSError:
        mode = "?"
    if opts.expected_delay_ms is None:
        if mode == "1":
            opts.expected_delay_ms = MODE1_DELAY_BASE_MS + opts.exposure_ms
        elif mode == "2":
            opts.expected_delay_ms = MODE2_DELAY_MS
        else:
            print(f"Error: trigger mode is {mode}; use 1 or 2 (switch_ext_trigger_mode), "
                  "or pass --expected-delay-ms.", file=sys.stderr)
            return 1
    if opts.image_time_offset_ms is None:
        if mode == "1":
            opts.image_time_offset_ms = MODE1_EXPOSURE_START_MS + opts.exposure_ms / 2
        else:
            opts.image_time_offset_ms = MODE2_EXPOSURE_END_MS - opts.exposure_ms / 2
    print(f"header.stamp = trigger + {opts.image_time_offset_ms:.2f} ms (middle of exposure)",
          file=sys.stderr)
    print(f"trigger mode {mode}, expected trigger -> end of frame "
          f"{opts.expected_delay_ms:.1f} ms", file=sys.stderr)
    if TriggerEdgeReader().period_ns() is None:
        print("Warning: no trigger edges yet; frames are not published until "
              "gpio_i2c_trigger.py runs.", file=sys.stderr)

    rclpy.init(args=ros_args)
    node = V4L2ColorNode(opts)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
