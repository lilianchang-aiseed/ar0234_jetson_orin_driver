#!/usr/bin/env python3
"""
multi_mipi_camera_raw_ar0234_sync_mono8.py

4x AR0234 MIPI camera node. Outputs mono8 images.

- GStreamer capture runs at 20 FPS.
- Each camera stores only the latest frame.
- Actual capture FPS and occasional frame gaps are monitored.
- A frame sequence counter prevents duplicate publication.
- All 4 cameras must have a new frame before the group is published.
- ROS header timestamps use the per-camera cap.read() receive timestamp.
- QoS: BEST_EFFORT + KEEP_LAST(depth=1).
"""

import threading
import time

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
        'video/x-raw, format=(string)GRAY8 ! '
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
    def __init__(self, node: Node, sensor_id: int, bridge: CvBridge):
        self.node = node
        self.sensor_id = sensor_id
        self._bridge = bridge

        self._latest_msg = None
        self._latest_capture_time = None
        self._frame_seq = 0

        self._lock = threading.Lock()

        # Capture diagnostics
        self._count = 0
        self._t0 = time.monotonic()
        self._last_frame_t = None

        pipeline = gstreamer_pipeline(sensor_id=sensor_id)

        self.node.get_logger().info(
            f"Starting camera {sensor_id}..."
        )

        self.cap = cv2.VideoCapture(
            pipeline,
            cv2.CAP_GSTREAMER,
        )

        if not self.cap.isOpened():
            self.node.get_logger().error(
                f"Failed to open camera {sensor_id}"
            )
            self.is_running = False
            return

        self.is_running = True

        self.thread = threading.Thread(
            target=self._capture_loop,
            daemon=True,
        )

        self.thread.start()

    def _capture_loop(self):
        while self.is_running and rclpy.ok():
            ret, frame = self.cap.read()

            if not ret:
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

                if gap > 0.2:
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

            if dt >= 5.0:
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
                encoding="mono8",
            )

            # --------------------------------------------------
            # Store latest frame atomically.
            # frame_seq increments once per unique captured frame.
            # --------------------------------------------------
            with self._lock:
                self._latest_msg = msg
                self._latest_capture_time = capture_time
                self._frame_seq += 1

    def get_latest_msg(self):
        with self._lock:
            return (
                self._latest_msg,
                self._latest_capture_time,
                self._frame_seq,
            )

    def stop(self):
        self.is_running = False

        if hasattr(self, "thread"):
            self.thread.join(timeout=1.0)

        if hasattr(self, "cap"):
            self.cap.release()


class MultiMipiCameraRawNode(Node):
    def __init__(self):
        super().__init__(
            "multi_mipi_camera_raw_node"
        )

        self.declare_parameter(
            "publish_freq",
            20.0,
        )

        publish_freq = (
            self.get_parameter("publish_freq")
            .get_parameter_value()
            .double_value
        )

        self.bridge = CvBridge()

        self.streamers = []
        self._img_pubs = []
        self._info_pubs = []

        # Last frame sequence successfully published
        # for each camera.
        self._last_published_seq = [-1] * NUM_CAMERAS

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        for i in range(NUM_CAMERAS):
            streamer = CameraStreamer(
                self,
                sensor_id=i,
                bridge=self.bridge,
            )

            self.streamers.append(streamer)

            self._img_pubs.append(
                self.create_publisher(
                    Image,
                    f"/camera_{i}/image_raw",
                    qos,
                )
            )

            self._info_pubs.append(
                self.create_publisher(
                    CameraInfo,
                    f"/camera_{i}/camera_info",
                    qos,
                )
            )

            # Allow Argus to finish camera startup.
            time.sleep(1.0)

        self.create_timer(
            1.0 / publish_freq,
            self._publish_cb,
        )

        self.get_logger().info(
            f"Publishing {len(self.streamers)} cameras "
            f"with polling frequency {publish_freq:.1f} Hz"
        )

    def _publish_cb(self):
        frames = []

        # --------------------------------------------------
        # Snapshot latest state from all four cameras.
        # --------------------------------------------------
        for streamer in self.streamers:
            if not streamer.is_running:
                return

            img_msg, capture_stamp, frame_seq = (
                streamer.get_latest_msg()
            )

            if img_msg is None:
                return

            frames.append(
                (
                    img_msg,
                    capture_stamp,
                    frame_seq,
                )
            )

        # --------------------------------------------------
        # Require a new frame from EVERY camera.
        #
        # If one camera did not receive a new frame,
        # discard this publication cycle.
        # --------------------------------------------------
        all_new = all(
            frames[i][2] != self._last_published_seq[i]
            for i in range(NUM_CAMERAS)
        )

        if not all_new:
            return

        # --------------------------------------------------
        # All 4 cameras have new frames.
        # Publish the whole group.
        # --------------------------------------------------
        publish_stamp = self.get_clock().now().to_msg()
        for i in range(NUM_CAMERAS):
            img_msg, capture_stamp, frame_seq = frames[i]

            self._last_published_seq[i] = frame_seq

            frame_id = f"camera_{i}_optical_frame"

            # Use frame receive timestamp instead of timer time.
            # img_msg.header.stamp = capture_stamp
            img_msg.header.stamp = publish_stamp
            img_msg.header.frame_id = frame_id

            self._img_pubs[i].publish(
                img_msg
            )

            info_msg = CameraInfo()

            info_msg.header.stamp = capture_stamp
            info_msg.header.frame_id = frame_id

            info_msg.width = img_msg.width
            info_msg.height = img_msg.height
            info_msg.distortion_model = "plumb_bob"

            self._info_pubs[i].publish(
                info_msg
            )

    def destroy_node(self):
        self.get_logger().info(
            "Shutting down cameras..."
        )

        for streamer in self.streamers:
            streamer.stop()

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = MultiMipiCameraRawNode()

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
