#!/usr/bin/env python3
"""
multi_mipi_camera_raw_ar0234.py

4x AR0234 MIPI camera node.

- GStreamer capture runs at 20 FPS.
- Each camera stores only the latest frame.
- Actual capture FPS and occasional frame gaps are monitored.
- A frame sequence counter prevents duplicate publication.
- By default, timed-out cameras are removed from the active batch and retried.
- --require-all-cameras restores strict four-camera batch publication.
- --disable-vi-mapping uses direct logical ID = Argus sensor-id mapping.
- ROS parameter publish_freq controls the topic polling/publication rate.
- Image and CameraInfo use the same per-camera timestamp.
- Trigger mode 0 stamps cap.read() receive time; modes 1/2 stamp the matched
  GPIO trigger edge exported through trigger_edge_shm.py.
- -v/--verbose enables FPS, frame-gap, recovery, and batch diagnostics.
- Logical camera IDs are resolved from stable tegra-capture-vi:N channels.
- Argus sensor IDs may change when a camera is missing; ROS topic IDs do not.
- QoS: BEST_EFFORT + KEEP_LAST(depth=1).
- ROS parameter jpeg_quality (default 90, 0 = off): every stamped frame is
  also published as /camera_N/image_raw/compressed (sensor_msgs/
  CompressedImage, format "bgr8; jpeg compressed bgr8") with the same stamp
  and frame_id as /camera_N/image_raw. Each camera has its own encoder thread
  (cv2.imencode releases the GIL, ~11 ms per 1440x900 frame) fed by a
  latest-only queue, so encoding never delays cap.read(): the read time is
  what selects the trigger edge. JPEG frames are published as soon as they
  are encoded, not gated by the four-camera raw batch.
"""

import array
import glob
import queue
import threading
import time
import argparse
import re
import subprocess
import sys

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    HistoryPolicy,
)

from trigger_edge_shm import TriggerEdgeReader


NUM_CAMERAS = 4

PUBLISH_FREQ_HZ = 20.0
JPEG_QUALITY = 90  # default of ROS parameter jpeg_quality; 0 disables JPEG
# image_transport "compressed" format string, so rqt/rviz can decode it
JPEG_FORMAT = "bgr8; jpeg compressed bgr8"
CAMERA_TIMEOUT_SEC = 1.0
CAMERA_STARTUP_GRACE_SEC = 10.0
CAMERA_RETRY_SEC = 2.0
FRAME_GAP_WARN_SEC = 0.2
STATUS_INTERVAL_SEC = 5.0
TRIGGER_MODE_PATH = "/sys/module/nv_ar0234/parameters/trigger_mode"
EDGE_HOLD_EXTRA_NS = 3_000_000
NO_EDGE_WARN_SEC = 2.0

AR0234_CROP_W = 800
AR0234_CROP_H = 600


def _video_device_number(path):
    match = re.search(r"(\d+)$", path)
    return int(match.group(1)) if match else -1


def read_trigger_mode():
    """Read the live driver mode for every captured frame."""
    try:
        with open(TRIGGER_MODE_PATH, "r", encoding="ascii") as mode_file:
            return mode_file.read().strip()
    except OSError:
        return None


def discover_camera_mapping(logger):
    """Resolve logical VI channel IDs to the current Argus sensor IDs.

    On this Jetson, Argus enumerates the available Tegra camera nodes in the
    same order as their current /dev/videoN nodes.  Unlike /dev/videoN and
    Argus sensor-id, the ``platform:tegra-capture-vi:N`` channel remains tied
    to the physical CSI pipeline when another camera is missing.
    """
    records = []
    devices = sorted(
        glob.glob("/dev/video*"),
        key=_video_device_number,
    )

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
        if "Driver name" not in output or "tegra-video" not in output:
            continue
        if "ar0234" not in output.lower():
            continue

        bus_match = re.search(
            r"Bus info\s*:\s*platform:tegra-capture-vi:(\d+)",
            output,
        )
        if bus_match is None:
            logger.error(
                f"Cannot determine the VI channel for {device}; ignoring it"
            )
            continue

        records.append(
            {
                "device": device,
                "logical_id": int(bus_match.group(1)),
            }
        )

    mapping = {}
    ambiguous_ids = set()
    for argus_sensor_id, record in enumerate(records):
        logical_id = record["logical_id"]
        if logical_id < 0 or logical_id >= NUM_CAMERAS:
            logger.error(
                f"Ignoring {record['device']}: unexpected VI channel "
                f"{logical_id}"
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


def gstreamer_pipeline(
    sensor_id=0,
    capture_width=1920,
    capture_height=1200,
    display_width=1440,
    display_height=900,
    # display_width=1920,
    # display_height=1200,
    framerate=20,
    flip_method=0,
):
    return (
        'nvarguscamerasrc '
        'sensor-id=%d '
        'aeregion="410 50 1510 1150 1.0" ! '
        'video/x-raw(memory:NVMM), '
        'width=(int)%d, '
        'height=(int)%d, '
        'framerate=(fraction)%d/1 ! '
        'nvvidconv flip-method=%d ! '
        'video/x-raw, '
        'width=(int)%d, '
        'height=(int)%d, '
        'format=(string)BGRx ! '
        'videoconvert ! '
        'video/x-raw, format=(string)BGR ! '
        'appsink drop=true max-buffers=1 sync=false'
        % (
            sensor_id,
            capture_width,
            capture_height,
            framerate,
            flip_method,
            display_width,
            display_height,
        )
    )


class CameraStreamer:
    def __init__(
        self,
        node: Node,
        logical_id: int,
        argus_sensor_id: int,
        bridge: CvBridge,
        verbose: bool,
        wall0_ns: int,
        mono0_ns: int,
        jpeg_quality: int = 0,
        jpeg_publisher=None,
    ):
        self.node = node
        self._jpeg_quality = jpeg_quality
        self._jpeg_publisher = jpeg_publisher
        # Latest-only hand-off from the capture thread to the encoder thread.
        self._jpeg_queue = queue.Queue(maxsize=1)
        self._jpeg_published = 0
        self._jpeg_dropped = 0
        self.logical_id = logical_id
        self.argus_sensor_id = argus_sensor_id
        self._bridge = bridge
        self._verbose = verbose
        self._wall0_ns = wall0_ns
        self._mono0_ns = mono0_ns
        self._edge_reader = TriggerEdgeReader()
        self._last_trigger_seq = None
        self._last_trigger_mode = None
        self._last_edge_warn_t = None

        self._latest_msg = None
        self._latest_capture_time = None
        self._last_success_monotonic = None
        self._frame_seq = 0

        self._lock = threading.Lock()

        # Capture diagnostics
        self._count = 0
        self._t0 = time.monotonic()
        self._last_frame_t = None
        self._pipeline_open = False
        self._ever_opened = False
        self._first_frame_seen = False
        self.cap = None

        pipeline = gstreamer_pipeline(sensor_id=argus_sensor_id)
        self._pipeline = pipeline

        self.is_running = True

        # Encoder first: the capture thread hands frames to it.
        self.jpeg_thread = None
        if self._jpeg_quality > 0 and self._jpeg_publisher is not None:
            self.jpeg_thread = threading.Thread(
                target=self._jpeg_loop,
                name=f"jpeg_cam{logical_id}",
                daemon=True,
            )
            self.jpeg_thread.start()

        self.thread = threading.Thread(
            target=self._capture_loop,
            daemon=True,
        )

        self.thread.start()

    def _submit_jpeg(self, frame, capture_time):
        """Hand a stamped frame to the encoder, replacing any frame the
        encoder has not started yet (never blocks the capture thread)."""
        if self.jpeg_thread is None:
            return
        try:
            self._jpeg_queue.get_nowait()
            self._jpeg_dropped += 1
        except queue.Empty:
            pass
        try:
            self._jpeg_queue.put_nowait((frame, capture_time))
        except queue.Full:
            self._jpeg_dropped += 1

    def _jpeg_loop(self):
        frame_id = f"camera_{self.logical_id}_optical_frame"
        params = [cv2.IMWRITE_JPEG_QUALITY, self._jpeg_quality]
        while self.is_running and rclpy.ok():
            try:
                frame, capture_time = self._jpeg_queue.get(timeout=0.5)
            except queue.Empty:
                continue
            ok, encoded = cv2.imencode(".jpg", frame, params)
            if not ok:
                if self._verbose:
                    self.node.get_logger().warn(
                        f"Logical camera {self.logical_id}: JPEG encode failed"
                    )
                continue
            msg = CompressedImage()
            msg.header.stamp = capture_time
            msg.header.frame_id = frame_id
            msg.format = JPEG_FORMAT
            # array.array('B') takes the setter's fast path. Plain bytes
            # makes rclpy check every byte in Python while holding the GIL:
            # 30 ms per 200 kB frame vs 0.2 ms.
            msg.data = array.array("B", encoded.tobytes())
            self._jpeg_publisher.publish(msg)
            self._jpeg_published += 1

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
                f"Logical camera {self.logical_id} pipeline opened "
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

    def _warn_no_edge(self, now, detail):
        if (
            self._last_edge_warn_t is None
            or now - self._last_edge_warn_t >= NO_EDGE_WARN_SEC
        ):
            self.node.get_logger().warn(
                f"Logical camera {self.logical_id}: {detail}; frame not published"
            )
            self._last_edge_warn_t = now

    def _timestamp_for_frame(self, capture_ns, now):
        mode = read_trigger_mode()
        if mode != self._last_trigger_mode:
            shown_mode = mode if mode is not None else "unavailable"
            self.node.get_logger().info(
                f"Logical camera {self.logical_id}: trigger mode {shown_mode}"
            )
            self._last_trigger_mode = mode
            self._last_trigger_seq = None

        if mode not in ("1", "2"):
            # Mode 0 is free-running. If sysfs is temporarily unavailable,
            # keep publishing with receive timestamps rather than blocking
            # every camera topic.
            return self.node.get_clock().now().to_msg()

        period_ns = self._edge_reader.period_ns()
        if period_ns is None:
            self._warn_no_edge(now, "trigger mode is on but no trigger period is available")
            return None

        # Argus normally releases a triggered frame about one trigger period
        # plus a few milliseconds after its edge. Subtracting half a period
        # plus the measured hold offset puts the lookup safely between the
        # triggering edge and the following edge.
        offset_ns = period_ns // 2 + EDGE_HOLD_EXTRA_NS
        edge = self._edge_reader.edge_at_or_before(capture_ns - offset_ns)
        if edge is None:
            self._warn_no_edge(now, "no matching trigger edge is available")
            return None

        seq, edge_ns = edge
        if seq == self._last_trigger_seq:
            return None
        self._last_trigger_seq = seq

        wall_ns = self._wall0_ns + (edge_ns - self._mono0_ns)
        return Time(nanoseconds=wall_ns).to_msg()

    def _capture_loop(self):
        while self.is_running and rclpy.ok():
            if not self._pipeline_open:
                if not self._open_pipeline():
                    if self._verbose:
                        self.node.get_logger().warn(
                            f"Logical camera {self.logical_id} pipeline open "
                            f"failed; "
                            f"retrying in {CAMERA_RETRY_SEC:.1f} s"
                        )
                    time.sleep(CAMERA_RETRY_SEC)
                    continue

            ret, frame = self.cap.read()

            if not ret:
                self._close_pipeline()
                if self._verbose:
                    self.node.get_logger().warn(
                        f"Logical camera {self.logical_id} pipeline read "
                        f"failed; "
                        f"retrying in {CAMERA_RETRY_SEC:.1f} s"
                    )
                time.sleep(CAMERA_RETRY_SEC)
                continue

            capture_ns = time.monotonic_ns()
            now = capture_ns / 1e9

            # h, w = frame.shape[:2]
            # x0 = (w - AR0234_CROP_W) // 2
            # y0 = (h - AR0234_CROP_H) // 2
            # frame = frame[
            #     y0:y0 + crop_h,
            #     x0:x0 + crop_w
            # ]

            # if frame.shape[:2] != (1200, 1920):
            #     self.node.get_logger().error(
            #         f"Logical camera {self.logical_id}: expected "
            #         f"1920x1200, got {frame.shape}"
            #     )
            #     continue
            # frame = frame[100:1100, 410:1410]  # 1920×1200 → 1000×1000
            # frame = cv2.resize(
            #     frame,
            #     (800, 800),
            #     interpolation=cv2.INTER_AREA,
            # ) # 1000x1000 -> 800x800

            # --------------------------------------------------
            # Frame-gap monitoring
            # 30 FPS expected interval ~= 33.3 ms
            # --------------------------------------------------
            if self._last_frame_t is not None:
                gap = now - self._last_frame_t

                if self._verbose and gap > FRAME_GAP_WARN_SEC:
                    self.node.get_logger().warn(
                        f"Logical camera {self.logical_id}: "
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

                jpeg_info = ""
                if self.jpeg_thread is not None:
                    jpeg_info = (
                        f", JPEG published {self._jpeg_published / dt:.2f} Hz"
                        f" (encoder skipped {self._jpeg_dropped})"
                    )
                    self._jpeg_published = 0
                    self._jpeg_dropped = 0
                self.node.get_logger().info(
                    f"Logical camera {self.logical_id}: "
                    f"actual capture FPS = {fps:.2f}{jpeg_info}"
                )

                self._count = 0
                self._t0 = now

            # --------------------------------------------------
            # Read trigger_mode for every frame. Free-running mode uses the
            # OpenCV receive time; external-trigger modes use the GPIO edge.
            # --------------------------------------------------
            capture_time = self._timestamp_for_frame(capture_ns, now)
            if capture_time is None:
                continue

            msg = self._bridge.cv2_to_imgmsg(
                frame,
                encoding="bgr8",
            )

            # --------------------------------------------------
            # JPEG: hand the stamped frame to this camera's encoder thread.
            # Encoding here would delay the next cap.read(), whose return
            # time selects the trigger edge.
            # --------------------------------------------------
            self._submit_jpeg(frame, capture_time)

            # --------------------------------------------------
            # Store latest frame atomically.
            # frame_seq increments once per unique captured frame.
            # --------------------------------------------------
            with self._lock:
                self._latest_msg = msg
                self._latest_capture_time = capture_time
                self._last_success_monotonic = now
                self._frame_seq += 1

            if not self._first_frame_seen:
                self._first_frame_seen = True
                self.node.get_logger().info(
                    f"Logical camera {self.logical_id} first frame received"
                )

    def get_latest_msg(self):
        with self._lock:
            return (
                self._latest_msg,
                self._latest_capture_time,
                self._last_success_monotonic,
                self._frame_seq,
            )

    def stop(self):
        self.is_running = False

        self._close_pipeline()

        if hasattr(self, "thread"):
            self.thread.join(timeout=1.0)

        if getattr(self, "jpeg_thread", None) is not None:
            self.jpeg_thread.join(timeout=1.0)

        self._edge_reader.close()


class MultiMipiCameraRawNode(Node):
    def __init__(
        self,
        verbose=False,
        require_all_cameras=False,
        disable_vi_mapping=False,
    ):
        super().__init__("multi_mipi_camera_raw_node")

        self.declare_parameter("publish_freq", PUBLISH_FREQ_HZ)
        self._publish_freq_hz = (
            self.get_parameter("publish_freq")
            .get_parameter_value()
            .double_value
        )
        if self._publish_freq_hz <= 0.0:
            raise ValueError("publish_freq must be greater than 0")

        self.declare_parameter("jpeg_quality", JPEG_QUALITY)
        self._jpeg_quality = (
            self.get_parameter("jpeg_quality")
            .get_parameter_value()
            .integer_value
        )
        if not 0 <= self._jpeg_quality <= 100:
            raise ValueError("jpeg_quality must be 0..100 (0 disables JPEG)")

        self._verbose = verbose
        self._require_all_cameras = require_all_cameras
        self.bridge = CvBridge()
        self.streamers = {}
        self._img_pubs = []
        self._info_pubs = []
        self._jpeg_pubs = []
        self._last_published_seq = [-1] * NUM_CAMERAS
        self._health_state = [None] * NUM_CAMERAS
        self._last_active_indices = None
        self._batch_count = 0
        self._batch_t0 = time.monotonic()
        wall0_ns = time.time_ns()
        mono0_ns = time.monotonic_ns()

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Publishers keep their original logical topic IDs regardless of
        # which physical cameras are currently available.
        for i in range(NUM_CAMERAS):
            self._img_pubs.append(
                self.create_publisher(Image, f"/camera_{i}/image_raw", qos)
            )
            self._info_pubs.append(
                self.create_publisher(
                    CameraInfo,
                    f"/camera_{i}/camera_info",
                    qos,
                )
            )
            if self._jpeg_quality > 0:
                self._jpeg_pubs.append(
                    self.create_publisher(
                        CompressedImage,
                        f"/camera_{i}/image_raw/compressed",
                        qos,
                    )
                )

        if self._jpeg_quality > 0:
            self.get_logger().info(
                f"JPEG on: /camera_N/image_raw/compressed, "
                f"quality {self._jpeg_quality}"
            )
        else:
            self.get_logger().info("JPEG off (jpeg_quality:=0)")

        if disable_vi_mapping:
            self.get_logger().warn(
                "VI mapping disabled; logical camera IDs follow "
                "Argus sensor IDs directly"
            )
            mapping = {
                camera_id: {
                    "argus_sensor_id": camera_id,
                    "device": None,
                }
                for camera_id in range(NUM_CAMERAS)
            }
        else:
            mapping = discover_camera_mapping(self.get_logger())

        for logical_id in sorted(mapping):
            resolved = mapping[logical_id]
            self.streamers[logical_id] = CameraStreamer(
                self,
                logical_id=logical_id,
                argus_sensor_id=resolved["argus_sensor_id"],
                bridge=self.bridge,
                verbose=self._verbose,
                wall0_ns=wall0_ns,
                mono0_ns=mono0_ns,
                jpeg_quality=self._jpeg_quality,
                jpeg_publisher=(
                    self._jpeg_pubs[logical_id] if self._jpeg_pubs else None
                ),
            )
            time.sleep(1.0)

        self._startup_deadline = (
            time.monotonic() + CAMERA_STARTUP_GRACE_SEC
        )
        self.create_timer(1.0 / self._publish_freq_hz, self._publish_cb)

        if self._verbose:
            mode = (
                "require all cameras"
                if self._require_all_cameras
                else "allow degraded camera set"
            )
            self.get_logger().info(
                f"Polling at {self._publish_freq_hz:.1f} Hz; mode: {mode}"
            )

    def _publish_cb(self):
        now = time.monotonic()
        in_startup_grace = now < self._startup_deadline

        frames = [None] * NUM_CAMERAS
        for logical_id, streamer in self.streamers.items():
            if not streamer.is_running:
                return
            frames[logical_id] = streamer.get_latest_msg()

        healthy_indices = []
        for i, frame in enumerate(frames):
            if frame is None:
                img_msg = None
                last_success = None
                frame_seq = -1
            else:
                img_msg, _capture_stamp, last_success, frame_seq = frame
            healthy = (
                img_msg is not None
                and last_success is not None
                and now - last_success <= CAMERA_TIMEOUT_SEC
            )

            previous = self._health_state[i]
            if healthy:
                healthy_indices.append(i)
                if previous is False:
                    # Do not publish the frame that caused recovery. Require
                    # one subsequent new frame before rejoining the batch.
                    self._last_published_seq[i] = frame_seq
                    self.get_logger().info(f"Camera {i} recovered")
                self._health_state[i] = True
            elif not in_startup_grace and previous is not False:
                if last_success is None:
                    detail = "without receiving its first frame"
                else:
                    detail = (
                        f"after {now - last_success:.2f} s without a frame"
                    )
                self.get_logger().warn(f"Camera {i} timed out {detail}")
                self._health_state[i] = False

        if in_startup_grace:
            active_indices = list(range(NUM_CAMERAS))
            if len(healthy_indices) != NUM_CAMERAS:
                return
        elif self._require_all_cameras:
            active_indices = list(range(NUM_CAMERAS))
            if len(healthy_indices) != NUM_CAMERAS:
                return
        else:
            active_indices = healthy_indices
            if not active_indices:
                return

        if active_indices != self._last_active_indices:
            if self._verbose or self._last_active_indices is None:
                self.get_logger().info(f"Active cameras: {active_indices}")
            self._last_active_indices = list(active_indices)

        all_new = all(
            frames[i][3] != self._last_published_seq[i]
            for i in active_indices
        )
        if not all_new:
            return

        for i in active_indices:
            img_msg, capture_stamp, _last_success, frame_seq = frames[i]
            self._last_published_seq[i] = frame_seq
            frame_id = f"camera_{i}_optical_frame"

            img_msg.header.stamp = capture_stamp
            img_msg.header.frame_id = frame_id
            self._img_pubs[i].publish(img_msg)

            info_msg = CameraInfo()
            info_msg.header.stamp = capture_stamp
            info_msg.header.frame_id = frame_id
            info_msg.width = img_msg.width
            info_msg.height = img_msg.height
            info_msg.distortion_model = "plumb_bob"
            self._info_pubs[i].publish(info_msg)

        self._batch_count += 1
        status_dt = now - self._batch_t0
        if self._verbose and status_dt >= STATUS_INTERVAL_SEC:
            batch_rate = self._batch_count / status_dt
            self.get_logger().info(
                f"Publishing cameras {active_indices}; "
                f"batch rate = {batch_rate:.2f} Hz"
            )
            self._batch_count = 0
            self._batch_t0 = now

    def destroy_node(self):
        self.get_logger().info(
            "Shutting down cameras..."
        )

        for streamer in self.streamers.values():
            streamer.stop()

        super().destroy_node()


def parse_cli_args(args=None):
    parser = argparse.ArgumentParser(
        description="Publish synchronized AR0234 camera batches"
    )
    parser.add_argument(
        "-v",
        "--verbose",
        action="store_true",
        help="show FPS, frame-gap, recovery, and batch diagnostics",
    )
    parser.add_argument(
        "--require-all-cameras",
        action="store_true",
        help="publish only when all configured cameras are healthy and new",
    )
    parser.add_argument(
        "--disable-vi-mapping",
        action="store_true",
        help=(
            "skip VI discovery and map logical camera IDs directly to "
            "Argus sensor IDs"
        ),
    )
    cli_args = sys.argv[1:] if args is None else args
    return parser.parse_known_args(cli_args)


def main(args=None):
    options, ros_args = parse_cli_args(args)
    rclpy.init(args=ros_args)

    node = MultiMipiCameraRawNode(
        verbose=options.verbose,
        require_all_cameras=options.require_all_cameras,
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
