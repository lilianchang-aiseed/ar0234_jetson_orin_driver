#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data
from datetime import datetime

import subprocess
import csv
import time
import re


CAMERAS = {
    "cam0": {
        "topic": "/camera_0/image_raw",
        "device": "/dev/video0"
    },
    "cam1": {
        "topic": "/camera_1/image_raw",
        "device": "/dev/video2"
    },
    "cam2": {
        "topic": "/camera_2/image_raw",
        "device": "/dev/video4"
    },
    "cam3": {
        "topic": "/camera_3/image_raw",
        "device": "/dev/video6"
    }
}


def get_v4l2_ctrl(device, ctrl):

    try:
        output = subprocess.check_output(
            [
                "v4l2-ctl",
                "-d", device,
                "--get-ctrl", ctrl
            ],
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=1.0
        )

        match = re.search(r":\s*(-?\d+)", output)

        if match:
            return int(match.group(1))

    except (subprocess.SubprocessError, OSError):
        pass

    return None


class CameraLogger(Node):

    def __init__(self):

        super().__init__("camera_logger")

        # Generate filename using current date and time
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")

        filename = f"camera_metadata_{timestamp}.csv"

        self.csv_file = open(
            filename,
            "w",
            newline=""
        )

        self.get_logger().info(f"Saving CSV to: {filename}")

        self.writer = csv.writer(self.csv_file)

        self.writer.writerow([
            "camera",
            "frame_id",
            "ros_timestamp",
            "system_timestamp",
            "exposure",
            "gain",
            "fps"
        ])

        self.frame_count = {}
        self.last_timestamp = {}
        self.subscribers = []

        for name, config in CAMERAS.items():

            self.frame_count[name] = 0
            self.last_timestamp[name] = None

            sub = self.create_subscription(
                Image,
                config["topic"],
                lambda msg, n=name: self.image_callback(msg, n),
                qos_profile_sensor_data
            )

            self.subscribers.append(sub)

            self.get_logger().info(
                f"Subscribed {name}: {config['topic']}"
            )

    def image_callback(self, msg, camera_name):

        device = CAMERAS[camera_name]["device"]

        self.frame_count[camera_name] += 1

        frame_id = self.frame_count[camera_name]

        ros_timestamp = (
            msg.header.stamp.sec +
            msg.header.stamp.nanosec * 1e-9
        )

        system_timestamp = time.time()

        # Calculate FPS using ROS image timestamps
        last = self.last_timestamp[camera_name]

        fps = None

        if last is not None:

            dt = ros_timestamp - last

            if dt > 0:
                fps = 1.0 / dt

        self.last_timestamp[camera_name] = ros_timestamp

        # Read camera controls
        exposure = get_v4l2_ctrl(
            device,
            "exposure_absolute"
        )

        gain = get_v4l2_ctrl(
            device,
            "gain"
        )

        # Save CSV
        self.writer.writerow([
            camera_name,
            frame_id,
            ros_timestamp,
            system_timestamp,
            exposure,
            gain,
            fps
        ])

        self.csv_file.flush()

        self.get_logger().info(
            f"{camera_name} | "
            f"Frame={frame_id} | "
            f"Exposure={exposure} | "
            f"Gain={gain} | "
            f"FPS={fps}"
        )

    def destroy_node(self):

        self.csv_file.close()

        super().destroy_node()


def main():

    rclpy.init()

    node = CameraLogger()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()