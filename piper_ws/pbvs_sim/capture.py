import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

rclpy.init()
node = rclpy.create_node("pbvs_capture")
bridge = CvBridge()
received = []

def capture(msg):
    image = bridge.imgmsg_to_cv2(msg, "bgr8")
    cv2.imwrite("gazebo-frame.png", image)
    print(msg.header, image.shape, flush=True)
    received.append(True)

node.create_subscription(Image, "/pbvs/camera/image_raw", capture, qos_profile_sensor_data)
while not received:
    rclpy.spin_once(node, timeout_sec=.2)
node.destroy_node()
rclpy.shutdown()
