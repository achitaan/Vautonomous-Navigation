"""Bounded, timestamp-keyed ROS spectator feed for the local test console."""

from collections import deque
from pathlib import Path

import cv2
import numpy as np
import rclpy
from sensor_msgs.msg import Image


def main():
    rclpy.init()
    node = rclpy.create_node("cedar_chase")
    recent = deque()
    folder = Path("/ws/chase")
    folder.mkdir(exist_ok=True)
    for old in folder.glob("*.jpg"):
        if old.stem.isdecimal():
            old.unlink()

    def frame(image):
        if image.encoding != "rgb8":
            node.get_logger().error("Expected rgb8 spectator frames")
            return
        stamp = image.header.stamp
        target = folder / f"{stamp.sec * 10**9 + stamp.nanosec}.jpg"
        data = np.frombuffer(image.data, dtype=np.uint8).reshape(
            image.height, image.step
        )
        rgb = data[:, : 3 * image.width].reshape(image.height, image.width, 3)
        temp = folder / "next.jpg"
        if cv2.imwrite(str(temp), rgb[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 90]):
            temp.replace(target)
            recent.append(target)
            if len(recent) > 10:
                recent.popleft().unlink(missing_ok=True)

    node.create_subscription(Image, "/gazebo/spectator/image_raw", frame, 5)
    rclpy.spin(node)


if __name__ == "__main__":
    main()
