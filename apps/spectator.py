"""This optional ROS node runs inside the simulator container."""
from pathlib import Path
import sys
import time
import cv2
import numpy as np
import rclpy
from sensor_msgs.msg import Image

folder = Path(sys.argv[1])
rclpy.init()
node = rclpy.create_node('cedar_spectator')
topic='/gazebo/spectator/image_raw'


def save(image):
    t=image.header.stamp
    name=str(1_000_000_000*t.sec+t.nanosec)
    if image.encoding!='rgb8':
        raise RuntimeError(image.encoding)
    pixels=np.frombuffer(image.data,dtype=np.uint8).reshape(image.height,image.step)
    rgb=pixels[:,:3*image.width].reshape(image.height,image.width,3)
    if not cv2.imwrite(str(folder/(name+'.jpg')),rgb[:,:,::-1],[cv2.IMWRITE_JPEG_QUALITY,96]):
        raise IOError('Unable to record spectator frame')


node.create_subscription(Image,topic,save,10)
while not node.count_publishers(topic):
    rclpy.spin_once(node,timeout_sec=.1)
time.sleep(.5)
(folder/'ready').touch()
while not (folder/'finish').exists():
    rclpy.spin_once(node,timeout_sec=.2)
for _ in range(5):
    rclpy.spin_once(node,timeout_sec=.1)
node.destroy_node()
rclpy.shutdown()
