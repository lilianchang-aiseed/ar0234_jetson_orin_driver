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
- Image and CameraInfo use the same timestamp for each published batch.
- -v/--verbose enables FPS, frame-gap, recovery, and batch diagnostics.
- QoS: BEST_EFFORT + KEEP_LAST(depth=1).
"""

import threading
import time
import argparse
import sys

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    HistoryPolicy,
)


NUM_CAMERAS = 4

PUBLISH_FREQ_HZ = 20.0
CAMERA_TIMEOUT_SEC = 1.0
CAMERA_STARTUP_GRACE_SEC = 10.0
CAMERA_RETRY_SEC = 2.0
FRAME_GAP_WARN_SEC = 0.2
STATUS_INTERVAL_SEC = 5.0

AR0234_CROP_W = 800
AR0234_CROP_H = 600


def gstreamer_pipeline(
    sensor_id=0,
    capture_width=1920,
    capture_height=1200,
    display_width=1440,
    display_height=900,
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
        sensor_id: int,
        bridge: CvBridge,
        verbose: bool,
    ):
        self.node = node
        self.sensor_id = sensor_id
        self._bridge = bridge
        self._verbose = verbose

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

        pipeline = gstreamer_pipeline(sensor_id=sensor_id)
        self._pipeline = pipeline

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
                f"Camera {self.sensor_id} pipeline opened"
            )
        self._ever_opened = True
        return True

    def _close_pipeline(self):
        cap = self.cap
        self.cap = None
        self._pipeline_open = False
        if cap is not None:
            cap.release()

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

            now = time.monotonic()

            # h, w = frame.shape[:2]
            # x0 = (w - AR0234_CROP_W) // 2
            # y0 = (h - AR0234_CROP_H) // 2
            # frame = frame[
            #     y0:y0 + crop_h,
            #     x0:x0 + crop_w
            # ]

            # if frame.shape[:2] != (1200, 1920):
            #     self.node.get_logger().error(
            #         f"Camera {self.sensor_id}: expected 1920x1200, got {frame.shape}"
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

                self.node.get_logger().info(
                    f"Camera {self.sensor_id}: "
                    f"actual capture FPS = {fps:.2f}"
                )

                self._count = 0
                self._t0 = now

            # --------------------------------------------------
            # Timestamp after cap.read() returns.
            #
            # NOTE:
            # This is NOT the hardware exposure timestamp.
            # It is the frame receive time at the OpenCV layer.
            # --------------------------------------------------
            capture_time = (
                self.node.get_clock().now().to_msg()
            )

            msg = self._bridge.cv2_to_imgmsg(
                frame,
                encoding="bgr8",
            )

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
                    f"Camera {self.sensor_id} first frame received"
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


class MultiMipiCameraRawNode(Node):
    def __init__(self, verbose=False, require_all_cameras=False):
        super().__init__("multi_mipi_camera_raw_node")

        self._verbose = verbose
        self._require_all_cameras = require_all_cameras
        self.bridge = CvBridge()
        self.streamers = []
        self._img_pubs = []
        self._info_pubs = []
        self._last_published_seq = [-1] * NUM_CAMERAS
        self._health_state = [None] * NUM_CAMERAS
        self._last_active_indices = None
        self._batch_count = 0
        self._batch_t0 = time.monotonic()

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        for i in range(NUM_CAMERAS):
            self.streamers.append(
                CameraStreamer(
                    self,
                    sensor_id=i,
                    bridge=self.bridge,
                    verbose=self._verbose,
                )
            )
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
            time.sleep(1.0)

        self._startup_deadline = (
            time.monotonic() + CAMERA_STARTUP_GRACE_SEC
        )
        self.create_timer(1.0 / PUBLISH_FREQ_HZ, self._publish_cb)

        if self._verbose:
            mode = (
                "require all cameras"
                if self._require_all_cameras
                else "allow degraded camera set"
            )
            self.get_logger().info(
                f"Polling at {PUBLISH_FREQ_HZ:.1f} Hz; mode: {mode}"
            )

    def _publish_cb(self):
        frames = []
        now = time.monotonic()
        in_startup_grace = now < self._startup_deadline

        for streamer in self.streamers:
            if not streamer.is_running:
                return
            frames.append(streamer.get_latest_msg())

        healthy_indices = []
        for i, frame in enumerate(frames):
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

        publish_stamp = self.get_clock().now().to_msg()
        for i in active_indices:
            img_msg, _capture_stamp, _last_success, frame_seq = frames[i]
            self._last_published_seq[i] = frame_seq
            frame_id = f"camera_{i}_optical_frame"

            img_msg.header.stamp = publish_stamp
            img_msg.header.frame_id = frame_id
            self._img_pubs[i].publish(img_msg)

            info_msg = CameraInfo()
            info_msg.header.stamp = publish_stamp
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

        for streamer in self.streamers:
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
    cli_args = sys.argv[1:] if args is None else args
    return parser.parse_known_args(cli_args)


def main(args=None):
    options, ros_args = parse_cli_args(args)
    rclpy.init(args=ros_args)

    node = MultiMipiCameraRawNode(
        verbose=options.verbose,
        require_all_cameras=options.require_all_cameras,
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

# #!/usr/bin/env python3
# """
# multi_mipi_camera_raw_ar0234.py

# 4x AR0234 MIPI camera node.

# - GStreamer capture runs at 20 FPS.
# - Each camera stores only the latest frame.
# - Actual capture FPS and occasional frame gaps are monitored.
# - A frame sequence counter prevents duplicate publication.
# - All 4 cameras must have a new frame before the group is published.
# - ROS header timestamps use the per-camera cap.read() receive timestamp.
# - QoS: BEST_EFFORT + KEEP_LAST(depth=1).
# """

# import threading
# import time

# import cv2
# import rclpy
# from cv_bridge import CvBridge
# from rclpy.node import Node
# from sensor_msgs.msg import CameraInfo, Image
# from rclpy.qos import (
#     QoSProfile,
#     ReliabilityPolicy,
#     HistoryPolicy,
# )


# NUM_CAMERAS = 4

# AR0234_CROP_W = 800
# AR0234_CROP_H = 600


# def gstreamer_pipeline(
#     sensor_id=0,
#     capture_width=1920,
#     capture_height=1200,
#     display_width=1440,
#     display_height=900,
#     framerate=20,
#     flip_method=0,
# ):
#     return (
#         'nvarguscamerasrc '
#         'sensor-id=%d '
#         'aeregion="410 50 1510 1150 1.0" ! '
#         'video/x-raw(memory:NVMM), '
#         'width=(int)%d, '
#         'height=(int)%d, '
#         'framerate=(fraction)%d/1 ! '
#         'nvvidconv flip-method=%d ! '
#         'video/x-raw, '
#         'width=(int)%d, '
#         'height=(int)%d, '
#         'format=(string)BGRx ! '
#         'videoconvert ! '
#         'video/x-raw, format=(string)BGR ! '
#         'appsink drop=true max-buffers=1 sync=false'
#         % (
#             sensor_id,
#             capture_width,
#             capture_height,
#             framerate,
#             flip_method,
#             display_width,
#             display_height,
#         )
#     )


# class CameraStreamer:
#     def __init__(self, node: Node, sensor_id: int, bridge: CvBridge):
#         self.node = node
#         self.sensor_id = sensor_id
#         self._bridge = bridge

#         self._latest_msg = None
#         self._latest_capture_time = None
#         self._frame_seq = 0

#         self._lock = threading.Lock()

#         # Capture diagnostics
#         self._count = 0
#         self._t0 = time.monotonic()
#         self._last_frame_t = None

#         pipeline = gstreamer_pipeline(sensor_id=sensor_id)

#         self.node.get_logger().info(
#             f"Starting camera {sensor_id}..."
#         )

#         self.cap = cv2.VideoCapture(
#             pipeline,
#             cv2.CAP_GSTREAMER,
#         )

#         if not self.cap.isOpened():
#             self.node.get_logger().error(
#                 f"Failed to open camera {sensor_id}"
#             )
#             self.is_running = False
#             return

#         self.is_running = True

#         self.thread = threading.Thread(
#             target=self._capture_loop,
#             daemon=True,
#         )

#         self.thread.start()

#     def _capture_loop(self):
#         while self.is_running and rclpy.ok():
#             ret, frame = self.cap.read()

#             if not ret:
#                 continue

#             now = time.monotonic()

#             # h, w = frame.shape[:2]
#             # x0 = (w - AR0234_CROP_W) // 2
#             # y0 = (h - AR0234_CROP_H) // 2
#             # frame = frame[
#             #     y0:y0 + crop_h,
#             #     x0:x0 + crop_w
#             # ]

#             # if frame.shape[:2] != (1200, 1920):
#             #     self.node.get_logger().error(
#             #         f"Camera {self.sensor_id}: expected 1920x1200, got {frame.shape}"
#             #     )
#             #     continue
#             # frame = frame[100:1100, 410:1410]  # 1920×1200 → 1000×1000
#             # frame = cv2.resize(
#             #     frame,
#             #     (800, 800),
#             #     interpolation=cv2.INTER_AREA,
#             # ) # 1000x1000 -> 800x800

#             # --------------------------------------------------
#             # Frame-gap monitoring
#             # 30 FPS expected interval ~= 33.3 ms
#             # --------------------------------------------------
#             if self._last_frame_t is not None:
#                 gap = now - self._last_frame_t

#                 if gap > 0.2:
#                     self.node.get_logger().warn(
#                         f"Camera {self.sensor_id}: "
#                         f"FRAME GAP = {gap * 1000.0:.1f} ms"
#                     )

#             self._last_frame_t = now

#             # --------------------------------------------------
#             # Average actual capture FPS
#             # --------------------------------------------------
#             self._count += 1

#             dt = now - self._t0

#             if dt >= 5.0:
#                 fps = self._count / dt

#                 self.node.get_logger().info(
#                     f"Camera {self.sensor_id}: "
#                     f"actual capture FPS = {fps:.2f}"
#                 )

#                 self._count = 0
#                 self._t0 = now

#             # --------------------------------------------------
#             # Timestamp after cap.read() returns.
#             #
#             # NOTE:
#             # This is NOT the hardware exposure timestamp.
#             # It is the frame receive time at the OpenCV layer.
#             # --------------------------------------------------
#             capture_time = (
#                 self.node.get_clock().now().to_msg()
#             )

#             msg = self._bridge.cv2_to_imgmsg(
#                 frame,
#                 encoding="bgr8",
#             )

#             # --------------------------------------------------
#             # Store latest frame atomically.
#             # frame_seq increments once per unique captured frame.
#             # --------------------------------------------------
#             with self._lock:
#                 self._latest_msg = msg
#                 self._latest_capture_time = capture_time
#                 self._frame_seq += 1

#     def get_latest_msg(self):
#         with self._lock:
#             return (
#                 self._latest_msg,
#                 self._latest_capture_time,
#                 self._frame_seq,
#             )

#     def stop(self):
#         self.is_running = False

#         if hasattr(self, "thread"):
#             self.thread.join(timeout=1.0)

#         if hasattr(self, "cap"):
#             self.cap.release()


# class MultiMipiCameraRawNode(Node):
#     def __init__(self):
#         super().__init__(
#             "multi_mipi_camera_raw_node"
#         )

#         self.declare_parameter(
#             "publish_freq",
#             20.0,
#         )

#         publish_freq = (
#             self.get_parameter("publish_freq")
#             .get_parameter_value()
#             .double_value
#         )

#         self.bridge = CvBridge()

#         self.streamers = []
#         self._img_pubs = []
#         self._info_pubs = []

#         # Last frame sequence successfully published
#         # for each camera.
#         self._last_published_seq = [-1] * NUM_CAMERAS

#         qos = QoSProfile(
#             reliability=ReliabilityPolicy.BEST_EFFORT,
#             history=HistoryPolicy.KEEP_LAST,
#             depth=1,
#         )

#         for i in range(NUM_CAMERAS):
#             streamer = CameraStreamer(
#                 self,
#                 sensor_id=i,
#                 bridge=self.bridge,
#             )

#             self.streamers.append(streamer)

#             self._img_pubs.append(
#                 self.create_publisher(
#                     Image,
#                     f"/camera_{i}/image_raw",
#                     qos,
#                 )
#             )

#             self._info_pubs.append(
#                 self.create_publisher(
#                     CameraInfo,
#                     f"/camera_{i}/camera_info",
#                     qos,
#                 )
#             )

#             # Allow Argus to finish camera startup.
#             time.sleep(1.0)

#         self.create_timer(
#             1.0 / publish_freq,
#             self._publish_cb,
#         )

#         self.get_logger().info(
#             f"Publishing {len(self.streamers)} cameras "
#             f"with polling frequency {publish_freq:.1f} Hz"
#         )

#     def _publish_cb(self):
#         frames = []

#         # --------------------------------------------------
#         # Snapshot latest state from all four cameras.
#         # --------------------------------------------------
#         for streamer in self.streamers:
#             if not streamer.is_running:
#                 return

#             img_msg, capture_stamp, frame_seq = (
#                 streamer.get_latest_msg()
#             )

#             if img_msg is None:
#                 return

#             frames.append(
#                 (
#                     img_msg,
#                     capture_stamp,
#                     frame_seq,
#                 )
#             )

#         # --------------------------------------------------
#         # Require a new frame from EVERY camera.
#         #
#         # If one camera did not receive a new frame,
#         # discard this publication cycle.
#         # --------------------------------------------------
#         all_new = all(
#             frames[i][2] != self._last_published_seq[i]
#             for i in range(NUM_CAMERAS)
#         )

#         if not all_new:
#             return

#         # --------------------------------------------------
#         # All 4 cameras have new frames.
#         # Publish the whole group.
#         # --------------------------------------------------
#         publish_stamp = self.get_clock().now().to_msg()
#         for i in range(NUM_CAMERAS):
#             img_msg, capture_stamp, frame_seq = frames[i]

#             self._last_published_seq[i] = frame_seq

#             frame_id = f"camera_{i}_optical_frame"

#             # Use frame receive timestamp instead of timer time.
#             # img_msg.header.stamp = capture_stamp
#             img_msg.header.stamp = publish_stamp
#             img_msg.header.frame_id = frame_id

#             self._img_pubs[i].publish(
#                 img_msg
#             )

#             info_msg = CameraInfo()

#             info_msg.header.stamp = capture_stamp
#             info_msg.header.frame_id = frame_id

#             info_msg.width = img_msg.width
#             info_msg.height = img_msg.height
#             info_msg.distortion_model = "plumb_bob"

#             self._info_pubs[i].publish(
#                 info_msg
#             )

#     def destroy_node(self):
#         self.get_logger().info(
#             "Shutting down cameras..."
#         )

#         for streamer in self.streamers:
#             streamer.stop()

#         super().destroy_node()


# def main(args=None):
#     rclpy.init(args=args)

#     node = MultiMipiCameraRawNode()

#     try:
#         rclpy.spin(node)

#     except KeyboardInterrupt:
#         pass

#     finally:
#         node.destroy_node()

#         if rclpy.ok():
#             rclpy.shutdown()


# if __name__ == "__main__":
#     main()