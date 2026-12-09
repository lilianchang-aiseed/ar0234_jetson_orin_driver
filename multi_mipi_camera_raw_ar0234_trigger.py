#!/usr/bin/env python3
"""
multi_mipi_camera_raw_ar0234_trigger.py

4x AR0234 MIPI camera node, stamped from the external GPIO trigger.

- Each camera runs its own capture thread and publishes immediately on
  every frame it reads — there is no shared poll timer and no batch/
  "all cameras new" gate, since nothing downstream depends on the four
  topics leaving the node at the same wall-clock instant anymore.
- header.stamp is NOT cap.read()'s receive time and NOT the publish
  time. gpio_i2c_trigger.py records each real GPIO edge's time (on
  CLOCK_MONOTONIC, same clock as this node) into a shared-memory ring
  buffer (trigger_edge_shm.py); each captured frame is stamped with
  the most recent edge at or before (capture time - offset) — the one
  real edge that caused it. The offset matters because Argus holds each
  frame until the next trigger's frame starts, so the trigger-to-
  cap.read() delay is about one period + 3 ms (53 ms at 20 Hz, 102 ms
  at 10 Hz): without an offset, frames got the NEXT edge's stamp. By
  default the offset is half the measured trigger period + 3 ms, which
  centres that delay in the matching window at any trigger rate;
  --edge-latency-ms fixes it instead. All cameras therefore agree exactly on the
  stamp and sequence number for a given pulse, since they're all
  reading the one real trigger log rather than each estimating its own.
  If the trigger script isn't running yet (or is restarted), frames are
  simply not published until edges are available again.
- --publish-every N publishes only one frame out of every N trigger
  edges (decimation), gated on the edge's own global sequence number
  — so every camera decimates on the same pulses as every other.
  Capture/health bookkeeping still runs on every frame regardless of
  decimation.
- QoS: BEST_EFFORT + KEEP_LAST(depth=1).
- Logical camera IDs come from stable tegra-capture-vi:N channels; current
  Argus sensor IDs may compact when a camera is missing without shifting
  the remaining ROS topic IDs.
"""

import argparse
import glob
import re
import subprocess
import sys
import threading
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    HistoryPolicy,
)

from trigger_edge_shm import TriggerEdgeReader


NUM_CAMERAS = 4

DEFAULT_FRAMERATE = 20
DEFAULT_PUBLISH_EVERY = 1

# Upper limit for Argus auto-exposure. Short exposures keep motion blur low
# and make the exposure window (which ends at a fixed point after the trigger
# in sync-sink mode) nearly instantaneous; AE raises gain instead in dim light.
# --max-exposure-ms 0 removes the limit.
DEFAULT_MAX_EXPOSURE_MS = 3.0
MIN_EXPOSURE_NS = 34000  # nvarguscamerasrc's documented lower bound example

NO_EDGE_WARN_SEC = 2.0

# Subtracted from cap.read()'s return time before looking up the trigger
# edge; a frame matches the edge whose delay falls in [offset, offset +
# period). Argus releases each frame only when the next trigger's frame
# starts, so the delay is about period + EDGE_HOLD_EXTRA_MS (measured on
# camera 0 alone: 53.3 ms at 20 Hz, 102.2 ms at 10 Hz; 4 cameras add about
# +-10 ms of spread). Offset = period / 2 + EDGE_HOLD_EXTRA_MS puts that
# delay in the middle of the window, half a period of margin either side,
# at any trigger rate. The period is measured from the edges themselves.
# Re-check with -v (logs each camera's delay range and the offset in use).
EDGE_HOLD_EXTRA_MS = 3.0
EDGE_PERIOD_REFRESH_SEC = 1.0
# -v warns when a camera's delay range covers more than this fraction of the
# period: matching by arrival time can no longer tell neighbouring edges apart.
# 4 cameras at 40 Hz filled the whole 25 ms window; 1 camera spans ~5 ms.
DELAY_SPREAD_WARN_FRACTION = 0.8

CAMERA_RETRY_SEC = 2.0
CAMERA_TIMEOUT_SEC = 1.0
CAMERA_STARTUP_GRACE_SEC = 10.0
HEALTH_CHECK_SEC = 1.0
FRAME_GAP_WARN_SEC = 0.2
STATUS_INTERVAL_SEC = 5.0

# A camera publishing fewer ticks than this fraction of the healthiest
# camera is dropping trigger edges asymmetrically (pipeline stall,
# marginal cabling, etc) -- surfaced even without -v, since silently-
# skewed drop rates are easy to miss (each camera's own stamps still
# look fine in isolation). The actual check window is this constant
# times --publish-every (see _drop_check_sec), so the window always
# covers about the same number of ticks regardless of decimation --
# otherwise a higher --publish-every shrinks the per-window sample size
# and normal binomial variance trips the threshold on noise alone.
DROP_RATE_CHECK_SEC = 5.0
DROP_RATE_WARN_RATIO = 0.7
MIN_TICKS_FOR_DROP_CHECK = 4


def _video_device_number(path):
    match = re.search(r"(\d+)$", path)
    return int(match.group(1)) if match else -1


def discover_camera_mapping(logger):
    """Resolve stable logical VI channel IDs to current Argus sensor IDs."""
    records = []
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
                "v4l2-ctl is required for persistent camera mapping"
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
        records.append({"device": device, "logical_id": int(match.group(1))})

    mapping = {}
    ambiguous_ids = set()
    for argus_sensor_id, record in enumerate(records):
        logical_id = record["logical_id"]
        if not 0 <= logical_id < NUM_CAMERAS:
            logger.error(
                f"Ignoring {record['device']}: unexpected VI channel {logical_id}"
            )
            continue
        if logical_id in mapping or logical_id in ambiguous_ids:
            logger.error(
                f"Ambiguous VI channel {logical_id}: multiple AR0234 nodes; "
                "leaving this logical camera unavailable"
            )
            mapping.pop(logical_id, None)
            ambiguous_ids.add(logical_id)
            continue

        mapping[logical_id] = {
            "argus_sensor_id": argus_sensor_id,
            "device": record["device"],
        }

    for logical_id in range(NUM_CAMERAS):
        resolved = mapping.get(logical_id)
        if resolved is None:
            logger.warn(f"Logical camera {logical_id}: MISSING")
        else:
            logger.info(
                f"Logical camera {logical_id}: Argus sensor-id "
                f"{resolved['argus_sensor_id']}, VI channel {logical_id}, "
                f"{resolved['device']}"
            )

    return mapping

# Crop box (left, top, right, bottom) in full 1920x1200 sensor pixels, applied
# in hardware by nvvidconv before scaling, so it adds no latency. It is the
# union of the fisheye image circles of all our AR0234 units (measured from
# rosbag2_2026_10_07-16_14_39: x 384..1516, y 46..1102) plus a ~32 px buffer,
# so it stays valid when cameras are swapped. Everything outside is black.
DEFAULT_CROP = (350, 14, 1550, 1134)


def fit_crop_to_aspect(crop, aspect, capture_width, capture_height):
    """Grow crop symmetrically to width/height == aspect, shifted back inside
    the sensor if it pokes out, so a fixed output size never stretches pixels
    and never cuts into the image circle. E.g. 1:1 -> (350, 0, 1550, 1200)."""
    left, top, right, bottom = crop
    w, h = right - left, bottom - top
    if w / h < aspect:
        w = round(h * aspect / 2) * 2
    else:
        h = round(w / aspect / 2) * 2
    if w > capture_width or h > capture_height:
        raise ValueError(
            "crop %s cannot be grown to aspect %.3f within %dx%d"
            % (crop, aspect, capture_width, capture_height)
        )
    left = min(max((left + right - w) // 2, 0), capture_width - w)
    top = min(max((top + bottom - h) // 2, 0), capture_height - h)
    return left, top, left + w, top + h


def gstreamer_pipeline(
    sensor_id=0,
    capture_width=1920,
    capture_height=1200,
    display_width=720,
    display_height=450,
    framerate=20,
    flip_method=0,
    crop=DEFAULT_CROP,
    output_size=None,
    show_latency=False,
    no_tnr=False,
    max_exposure_ms=DEFAULT_MAX_EXPOSURE_MS,
):
    # output_size (w, h) fixes the published size; the crop is grown to its
    # aspect ratio first. Otherwise display_width/height set the scale of the
    # full sensor frame and a crop keeps that scale, i.e. the output is the crop
    # box scaled by the same factor (1200x1120 crop at 720/1920 -> 450x420).
    if output_size is not None and crop is not None:
        crop = fit_crop_to_aspect(
            crop, output_size[0] / output_size[1], capture_width, capture_height
        )
    if output_size is not None:
        out_width, out_height = output_size
    elif crop is not None:
        out_width = round((crop[2] - crop[0]) * display_width / capture_width / 2) * 2
        out_height = round((crop[3] - crop[1]) * display_height / capture_height / 2) * 2
    else:
        out_width, out_height = display_width, display_height

    if crop is not None:
        left, top, right, bottom = crop
        crop_props = ' left=%d right=%d top=%d bottom=%d' % (left, right, top, bottom)
    else:
        crop_props = ''

    # Latency experiments. show-latency makes Argus print start-of-frame ->
    # GstBuffer push per frame (the Argus/ISP share of trigger->read delay).
    # tnr-mode=0 ee-mode=0 turns off temporal noise reduction (blends earlier
    # frames) and edge enhancement, i.e. less ISP work, slightly noisier image.
    src_props = ''
    if show_latency:
        src_props += 'show-latency=true '
    if no_tnr:
        src_props += 'tnr-mode=0 ee-mode=0 '
    if max_exposure_ms:
        src_props += 'exposuretimerange="%d %d" ' % (
            MIN_EXPOSURE_NS, round(max_exposure_ms * 1e6)
        )

    return (
        'nvarguscamerasrc '
        'sensor-id=%d '
        '%s'
        'aeregion="410 50 1510 1150 1.0" ! '
        'video/x-raw(memory:NVMM), '
        'width=(int)%d, '
        'height=(int)%d, '
        'framerate=(fraction)%d/1 ! '
        'nvvidconv flip-method=%d%s ! '
        'video/x-raw, '
        'width=(int)%d, '
        'height=(int)%d, '
        'format=(string)BGRx ! '
        'videoconvert ! '
        'video/x-raw, format=(string)BGR ! '
        'appsink drop=true max-buffers=1 sync=false'
        % (
            sensor_id,
            src_props,
            capture_width,
            capture_height,
            framerate,
            flip_method,
            crop_props,
            out_width,
            out_height,
        )
    )


class CameraStreamer:
    def __init__(
        self,
        node: Node,
        logical_id: int,
        argus_sensor_id: int,
        bridge: CvBridge,
        img_pub,
        info_pub,
        verbose: bool,
        framerate: int,
        publish_every: int,
        crop,
        output_size,
        show_latency: bool,
        no_tnr: bool,
        max_exposure_ms,
        edge_latency_ns,
        wall_at_start_ns: int,
        steady_at_start_ns: int,
    ):
        self.node = node
        self.sensor_id = logical_id
        self.argus_sensor_id = argus_sensor_id
        self._bridge = bridge
        self._img_pub = img_pub
        self._info_pub = info_pub
        self._verbose = verbose
        self._publish_every = publish_every
        self._frame_id = f"camera_{logical_id}_optical_frame"

        self._wall_at_start_ns = wall_at_start_ns
        self._steady_at_start_ns = steady_at_start_ns

        self._edge_reader = TriggerEdgeReader()
        # fixed offset (--edge-latency-ms), or None: period / 2 + hold extra
        self._fixed_offset_ns = edge_latency_ns
        self._offset_ns = edge_latency_ns
        self._period_ns = None
        self._offset_refresh_t = None
        self._last_edge_warn_t = None
        self._last_published_seq = None
        # min/max of (capture - matched edge) over the status window, for -v
        self._delay_min_ns = None
        self._delay_max_ns = None

        self._health_lock = threading.Lock()
        self._last_success_monotonic = None
        self._frame_seq = 0
        self._published_count = 0

        # Capture diagnostics
        self._count = 0
        self._t0 = time.monotonic()
        self._last_frame_t = None
        self._pipeline_open = False
        self._ever_opened = False
        self._first_frame_seen = False
        self.cap = None

        self._pipeline = gstreamer_pipeline(
            sensor_id=argus_sensor_id,
            framerate=framerate,
            crop=crop,
            output_size=output_size,
            show_latency=show_latency,
            no_tnr=no_tnr,
            max_exposure_ms=max_exposure_ms,
        )

        self.is_running = True

        self.thread = threading.Thread(
            target=self._capture_loop,
            daemon=True,
        )

        self.thread.start()

    def _open_pipeline(self):
        cap = cv2.VideoCapture(
            self._pipeline,
            cv2.CAP_GSTREAMER,
        )

        if not cap.isOpened():
            cap.release()
            return False

        self.cap = cap
        self._pipeline_open = True
        if not self._ever_opened or self._verbose:
            self.node.get_logger().info(
                f"Logical camera {self.sensor_id} pipeline opened "
                f"(Argus sensor-id {self.argus_sensor_id})"
            )
        self._ever_opened = True
        return True

    def _close_pipeline(self):
        cap = self.cap
        self.cap = None
        self._pipeline_open = False
        if cap is not None:
            cap.release()

    def _current_offset_ns(self, now: float):
        """Offset subtracted from capture time before the edge lookup, or
        None while the trigger period is still unknown. Re-measured once a
        second so a trigger rate change is picked up without a restart."""
        if (
            self._offset_refresh_t is None
            or now - self._offset_refresh_t >= EDGE_PERIOD_REFRESH_SEC
        ):
            self._offset_refresh_t = now
            period = self._edge_reader.period_ns()
            if period is not None:
                self._period_ns = period
                if self._fixed_offset_ns is None:
                    self._offset_ns = period // 2 + round(EDGE_HOLD_EXTRA_MS * 1e6)
        return self._offset_ns

    def _monotonic_to_wall_ns(self, mono_ns: int) -> int:
        return self._wall_at_start_ns + (mono_ns - self._steady_at_start_ns)

    def _capture_loop(self):
        while self.is_running and rclpy.ok():
            if not self._pipeline_open:
                if not self._open_pipeline():
                    if self._verbose:
                        self.node.get_logger().warn(
                            f"Camera {self.sensor_id} pipeline open failed; "
                            f"retrying in {CAMERA_RETRY_SEC:.1f} s"
                        )
                    time.sleep(CAMERA_RETRY_SEC)
                    continue

            ret, frame = self.cap.read()

            if not ret:
                self._close_pipeline()
                if self._verbose:
                    self.node.get_logger().warn(
                        f"Camera {self.sensor_id} pipeline read failed; "
                        f"retrying in {CAMERA_RETRY_SEC:.1f} s"
                    )
                time.sleep(CAMERA_RETRY_SEC)
                continue

            capture_ns = time.monotonic_ns()
            now = capture_ns / 1e9

            # --------------------------------------------------
            # Frame-gap monitoring
            # --------------------------------------------------
            if self._last_frame_t is not None:
                gap = now - self._last_frame_t
                if self._verbose and gap > FRAME_GAP_WARN_SEC:
                    self.node.get_logger().warn(
                        f"Camera {self.sensor_id}: "
                        f"FRAME GAP = {gap * 1000.0:.1f} ms"
                    )
            self._last_frame_t = now

            # --------------------------------------------------
            # Average actual capture FPS
            # --------------------------------------------------
            self._count += 1
            dt = now - self._t0
            if self._verbose and dt >= STATUS_INTERVAL_SEC:
                fps = self._count / dt
                delay = ""
                if self._delay_min_ns is not None and self._period_ns:
                    lo = self._offset_ns
                    hi = self._offset_ns + self._period_ns
                    # The delay is measured to the edge we matched, so it can
                    # never leave the window: when the true delays spread over
                    # a whole period, frames silently wrap onto a neighbouring
                    # edge and the measured range just fills the window. A
                    # range covering most of the window is the real signal.
                    spread = self._delay_max_ns - self._delay_min_ns
                    ok = spread < DELAY_SPREAD_WARN_FRACTION * self._period_ns
                    delay = (
                        f", trigger->read delay "
                        f"{self._delay_min_ns / 1e6:.1f}..{self._delay_max_ns / 1e6:.1f} ms, "
                        f"matching window {lo / 1e6:.1f}..{hi / 1e6:.1f} ms "
                        f"({'auto' if self._fixed_offset_ns is None else 'fixed'} offset, "
                        f"period {self._period_ns / 1e6:.1f} ms)"
                        + (
                            ""
                            if ok
                            else "  ** DELAYS FILL THE WINDOW: arrival spread ~ one "
                            "period, some frames have the wrong edge; lower the "
                            "trigger rate **"
                        )
                    )
                self.node.get_logger().info(
                    f"Camera {self.sensor_id}: "
                    f"actual capture FPS = {fps:.2f}{delay}"
                )
                self._count = 0
                self._t0 = now
                self._delay_min_ns = None
                self._delay_max_ns = None

            # --------------------------------------------------
            # Health bookkeeping — every successfully captured frame
            # counts, whether or not it ends up published below.
            # --------------------------------------------------
            with self._health_lock:
                self._last_success_monotonic = now
                self._frame_seq += 1

            if not self._first_frame_seen:
                self._first_frame_seen = True
                self.node.get_logger().info(
                    f"Camera {self.sensor_id} first frame received"
                )

            # --------------------------------------------------
            # Stamp from the real trigger edge that caused this frame:
            # the most recent edge at or before (capture time - offset).
            # Without the offset, frames whose delay exceeds one trigger
            # period got the following edge (see EDGE_HOLD_EXTRA_MS).
            # --------------------------------------------------
            offset_ns = self._current_offset_ns(now)
            edge = (
                None
                if offset_ns is None
                else self._edge_reader.edge_at_or_before(capture_ns - offset_ns)
            )
            if edge is None:
                if self._verbose and (
                    self._last_edge_warn_t is None
                    or now - self._last_edge_warn_t > NO_EDGE_WARN_SEC
                ):
                    self.node.get_logger().warn(
                        f"Camera {self.sensor_id}: no trigger edge available "
                        f"(is gpio_i2c_trigger.py running?)"
                    )
                    self._last_edge_warn_t = now
                continue

            seq, edge_ns = edge

            delay_ns = capture_ns - edge_ns
            if self._delay_min_ns is None or delay_ns < self._delay_min_ns:
                self._delay_min_ns = delay_ns
            if self._delay_max_ns is None or delay_ns > self._delay_max_ns:
                self._delay_max_ns = delay_ns

            if seq == self._last_published_seq:
                continue  # same edge as last time: this camera outran the trigger

            if self._publish_every > 1 and seq % self._publish_every != 0:
                continue

            self._last_published_seq = seq
            with self._health_lock:
                self._published_count += 1

            wall_ns = self._monotonic_to_wall_ns(edge_ns)
            stamp = Time(nanoseconds=wall_ns).to_msg()

            img_msg = self._bridge.cv2_to_imgmsg(frame, encoding="bgr8")
            img_msg.header.stamp = stamp
            img_msg.header.frame_id = self._frame_id
            self._img_pub.publish(img_msg)

            info_msg = CameraInfo()
            info_msg.header.stamp = stamp
            info_msg.header.frame_id = self._frame_id
            info_msg.width = img_msg.width
            info_msg.height = img_msg.height
            info_msg.distortion_model = "plumb_bob"
            self._info_pub.publish(info_msg)

    def seconds_since_last_frame(self, now: float):
        with self._health_lock:
            last = self._last_success_monotonic
        return None if last is None else now - last

    def published_count(self):
        with self._health_lock:
            return self._published_count

    def stop(self):
        self.is_running = False
        if self.thread.is_alive():
            self.thread.join(timeout=1.0)
        self._close_pipeline()
        self._edge_reader.close()


class MultiMipiCameraRawNode(Node):
    def __init__(
        self,
        verbose=False,
        framerate=DEFAULT_FRAMERATE,
        publish_every=DEFAULT_PUBLISH_EVERY,
        crop=DEFAULT_CROP,
        output_size=None,
        edge_latency_ms=None,
        show_latency=False,
        no_tnr=False,
        cameras=None,
        max_exposure_ms=DEFAULT_MAX_EXPOSURE_MS,
        disable_vi_mapping=False,
    ):
        super().__init__("multi_mipi_camera_raw_trigger_node")

        # Logical VI IDs to run; topic IDs remain stable if another camera is
        # missing and Argus compacts its sensor-id enumeration.
        cameras = list(range(NUM_CAMERAS)) if cameras is None else list(cameras)

        self._verbose = verbose
        self.bridge = CvBridge()
        self.streamers = []
        self._health_warned = [False] * len(cameras)
        self._drop_warned = [False] * len(cameras)
        self._last_published_counts = None
        # Each published tick is already 1-out-of-publish_every real edges,
        # so a fixed wall-clock window would see proportionally fewer
        # samples as publish_every grows -- shrinking the sample size
        # inflates the ratio's variance and trips the warning on normal
        # noise rather than a real change in drop rate. Scale the window
        # so it always covers roughly the same number of ticks.
        self._drop_check_sec = DROP_RATE_CHECK_SEC * publish_every

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Shared monotonic -> wall clock reference for all streamers, so
        # every camera's trigger-locked stamp lands on the same clock.
        wall_at_start_ns = time.time_ns()
        steady_at_start_ns = time.monotonic_ns()

        if disable_vi_mapping:
            self.get_logger().warn(
                "VI mapping disabled; logical camera IDs follow "
                "Argus sensor IDs directly"
            )
            mapping = {
                logical_id: {
                    "argus_sensor_id": logical_id,
                    "device": None,
                }
                for logical_id in cameras
            }
        else:
            mapping = discover_camera_mapping(self.get_logger())

        for logical_id in cameras:
            resolved = mapping.get(logical_id)
            if resolved is None:
                self.get_logger().error(
                    f"Logical camera {logical_id}: unavailable; "
                    "other cameras will continue"
                )
                continue

            img_pub = self.create_publisher(
                Image, f"/camera_{logical_id}/image_raw", qos
            )
            info_pub = self.create_publisher(
                CameraInfo, f"/camera_{logical_id}/camera_info", qos
            )
            self.streamers.append(
                CameraStreamer(
                    self,
                    logical_id=logical_id,
                    argus_sensor_id=resolved["argus_sensor_id"],
                    bridge=self.bridge,
                    img_pub=img_pub,
                    info_pub=info_pub,
                    verbose=self._verbose,
                    framerate=framerate,
                    publish_every=publish_every,
                    crop=crop,
                    output_size=output_size,
                    show_latency=show_latency,
                    no_tnr=no_tnr,
                    max_exposure_ms=max_exposure_ms,
                    edge_latency_ns=(
                        None if edge_latency_ms is None else round(edge_latency_ms * 1e6)
                    ),
                    wall_at_start_ns=wall_at_start_ns,
                    steady_at_start_ns=steady_at_start_ns,
                )
            )
            time.sleep(1.0)

        if not self.streamers:
            raise RuntimeError("no camera could be started")

        self._startup_deadline = time.monotonic() + CAMERA_STARTUP_GRACE_SEC
        self.create_timer(HEALTH_CHECK_SEC, self._health_check_cb)
        self.create_timer(self._drop_check_sec, self._drop_rate_check_cb)

        if self._verbose and publish_every > 1:
            self.get_logger().info(
                f"Publishing 1 frame out of every {publish_every} trigger periods"
            )

    def _health_check_cb(self):
        now = time.monotonic()
        if now < self._startup_deadline:
            return

        for i, streamer in enumerate(self.streamers):
            age = streamer.seconds_since_last_frame(now)
            stale = age is None or age > CAMERA_TIMEOUT_SEC

            if stale and not self._health_warned[i]:
                detail = (
                    "without receiving its first frame"
                    if age is None
                    else f"after {age:.2f} s without a frame"
                )
                self.get_logger().warn(
                    f"Camera {streamer.sensor_id} timed out {detail}"
                )
                self._health_warned[i] = True
            elif not stale and self._health_warned[i]:
                self.get_logger().info(f"Camera {streamer.sensor_id} recovered")
                self._health_warned[i] = False

    def _drop_rate_check_cb(self):
        now = time.monotonic()
        if now < self._startup_deadline:
            return

        counts = [s.published_count() for s in self.streamers]

        if self._last_published_counts is None:
            self._last_published_counts = counts
            return

        deltas = [c - p for c, p in zip(counts, self._last_published_counts)]
        self._last_published_counts = counts

        best = max(deltas)
        if best < MIN_TICKS_FOR_DROP_CHECK:
            return  # too little traffic this window to say anything meaningful

        for i, delta in enumerate(deltas):
            cam = self.streamers[i].sensor_id
            ratio = delta / best
            if ratio < DROP_RATE_WARN_RATIO:
                if not self._drop_warned[i]:
                    self.get_logger().warn(
                        f"Camera {cam} publishing at {ratio * 100:.0f}% of the "
                        f"healthiest camera's rate ({delta}/{best} ticks in "
                        f"{self._drop_check_sec:.0f}s) -- check its pipeline/cabling "
                        f"for dropped frames"
                    )
                self._drop_warned[i] = True
            elif self._drop_warned[i]:
                self.get_logger().info(f"Camera {cam} drop rate recovered")
                self._drop_warned[i] = False

    def destroy_node(self):
        self.get_logger().info("Shutting down cameras...")
        for streamer in self.streamers:
            streamer.stop()
        super().destroy_node()


def _parse_size(text):
    try:
        width, height = (int(v) for v in text.lower().split("x"))
    except ValueError:
        raise argparse.ArgumentTypeError("expected WxH, e.g. 320x320")
    if width <= 0 or height <= 0 or width % 2 or height % 2:
        raise argparse.ArgumentTypeError("WxH must be positive and even")
    return width, height


def _parse_cameras(text):
    try:
        ids = sorted({int(v) for v in text.split(",") if v.strip()})
    except ValueError:
        raise argparse.ArgumentTypeError("expected logical camera IDs like 0 or 0,2")
    if not ids or any(i < 0 or i >= NUM_CAMERAS for i in ids):
        raise argparse.ArgumentTypeError(
            f"logical camera IDs must be in 0..{NUM_CAMERAS - 1}"
        )
    return ids


def parse_cli_args(args=None):
    parser = argparse.ArgumentParser(
        description="Publish trigger-stamped AR0234 camera streams"
    )
    parser.add_argument(
        "-v",
        "--verbose",
        action="store_true",
        help="show FPS, frame-gap, and recovery diagnostics",
    )
    parser.add_argument(
        "--framerate",
        type=int,
        default=DEFAULT_FRAMERATE,
        help=(
            "GStreamer capture framerate cap passed to nvarguscamerasrc; "
            "only affects Argus internal buffering/timeouts, not the "
            "timestamp math, which measures the real period itself "
            "(default: %(default)s)"
        ),
    )
    parser.add_argument(
        "--publish-every",
        type=int,
        default=DEFAULT_PUBLISH_EVERY,
        help=(
            "publish only 1 frame out of every N trigger edges, gated on "
            "the edge sequence number so all cameras decimate together "
            "(default: %(default)s, i.e. publish every frame)"
        ),
    )
    parser.add_argument(
        "--no-crop",
        action="store_true",
        help=(
            "publish the full uncropped frame instead of cropping to the "
            "fisheye image circle (DEFAULT_CROP)"
        ),
    )
    parser.add_argument(
        "--output-size",
        type=_parse_size,
        default=None,
        metavar="WxH",
        help=(
            "publish at exactly WxH, e.g. 320x320; the crop is grown to that "
            "aspect ratio so pixels are not stretched (default: crop box "
            "scaled like the full frame, 450x420)"
        ),
    )
    parser.add_argument(
        "--edge-latency-ms",
        type=float,
        default=None,
        help=(
            "fixed offset subtracted from each frame's capture time before "
            "matching it to the latest trigger edge (default: auto, half the "
            f"measured trigger period + {EDGE_HOLD_EXTRA_MS:g} ms, which "
            "follows trigger rate changes); see the -v matching window"
        ),
    )
    parser.add_argument(
        "--show-latency",
        action="store_true",
        help=(
            "make nvarguscamerasrc print start-of-frame -> buffer push latency "
            "per frame (the Argus/ISP part of the trigger->read delay)"
        ),
    )
    parser.add_argument(
        "--no-tnr",
        action="store_true",
        help=(
            "turn off ISP temporal noise reduction and edge enhancement "
            "(tnr-mode=0 ee-mode=0) to test whether it lowers latency"
        ),
    )
    parser.add_argument(
        "--cameras",
        type=_parse_cameras,
        default=None,
        metavar="IDS",
        help=(
            "comma-separated logical VI camera IDs to run, e.g. 0 or 0,2 "
            f"(default: all {NUM_CAMERAS}); topic IDs remain stable"
        ),
    )
    parser.add_argument(
        "--disable-vi-mapping",
        action="store_true",
        help=(
            "skip VI discovery and map logical camera IDs directly to "
            "Argus sensor IDs"
        ),
    )
    parser.add_argument(
        "--max-exposure-ms",
        type=float,
        default=DEFAULT_MAX_EXPOSURE_MS,
        help=(
            "upper limit for auto-exposure in ms; gain is raised instead in "
            "dim light, 0 = no limit (default: %(default)s)"
        ),
    )
    cli_args = sys.argv[1:] if args is None else args
    return parser.parse_known_args(cli_args)


def main(args=None):
    options, ros_args = parse_cli_args(args)

    if options.framerate <= 0:
        print("Error: --framerate must be greater than 0.", file=sys.stderr)
        return 1

    if options.max_exposure_ms < 0 or (
        options.max_exposure_ms and options.max_exposure_ms * 1e6 <= MIN_EXPOSURE_NS
    ):
        print("Error: --max-exposure-ms must be 0 (no limit) or above 0.034.", file=sys.stderr)
        return 1

    if options.publish_every < 1:
        print("Error: --publish-every must be a positive integer.", file=sys.stderr)
        return 1

    if options.edge_latency_ms is not None and options.edge_latency_ms < 0:
        print("Error: --edge-latency-ms cannot be negative.", file=sys.stderr)
        return 1

    crop = None if options.no_crop else DEFAULT_CROP
    if crop is not None and options.output_size is not None:
        try:
            gstreamer_pipeline(crop=crop, output_size=options.output_size)
        except ValueError as e:
            print(f"Error: --output-size: {e}", file=sys.stderr)
            return 1

    rclpy.init(args=ros_args)

    node = MultiMipiCameraRawNode(
        verbose=options.verbose,
        framerate=options.framerate,
        publish_every=options.publish_every,
        crop=crop,
        output_size=options.output_size,
        edge_latency_ms=options.edge_latency_ms,
        show_latency=options.show_latency,
        no_tnr=options.no_tnr,
        cameras=options.cameras,
        max_exposure_ms=options.max_exposure_ms,
        disable_vi_mapping=options.disable_vi_mapping,
    )

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
