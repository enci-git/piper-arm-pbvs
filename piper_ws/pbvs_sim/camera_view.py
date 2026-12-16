"""Display the live Gazebo RGB feed from the PiPER wrist camera."""
import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

rclpy.init()
node = rclpy.create_node("piper_camera_view")
bridge = CvBridge()
frame = None

def update(message):
    global frame
    frame = bridge.imgmsg_to_cv2(message, "bgr8")

subscription = node.create_subscription(
    Image, "/pbvs/camera/image_raw", update, qos_profile_sensor_data)
window = "PiPER - Wrist Camera"
cv2.namedWindow(window, cv2.WINDOW_NORMAL)
cv2.resizeWindow(window, 640, 480)
shown = False
try:
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
        if frame is not None:
            cv2.imshow(window, frame)
            if not shown:
                print(f"Displaying live RGB: {frame.shape[1]}x{frame.shape[0]}", flush=True)
                shown = True
        if cv2.waitKey(1) & 255 in (27, ord("q")):
            break
        if shown and cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
            break
finally:
    cv2.destroyAllWindows()
    node.destroy_node()
    rclpy.try_shutdown()
