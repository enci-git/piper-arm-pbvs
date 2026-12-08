import json,time
import cv2,rclpy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image,CameraInfo
from rclpy.qos import qos_profile_sensor_data
rclpy.init();n=rclpy.create_node("real_capture");b=CvBridge();got=set()
def image(m):
 cv2.imwrite("real-target.png",b.imgmsg_to_cv2(m,"bgr8"));got.add("image")
def info(m):
 json.dump(dict(k=list(m.k),d=list(m.d),distortion_model=m.distortion_model,width=m.width,height=m.height,frame=m.header.frame_id),open("camera-info.json","w"),indent=2);got.add("info")
n.create_subscription(Image,"/camera/camera/color/image_raw",image,qos_profile_sensor_data)
n.create_subscription(CameraInfo,"/camera/camera/color/camera_info",info,qos_profile_sensor_data)
end=time.monotonic()+15
while len(got)<2 and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
print(got);n.destroy_node();rclpy.shutdown()
