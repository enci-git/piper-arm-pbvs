"""Synthetic RGB-D through the actual vision loop, in a private namespace on domain 98."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

if os.environ.get('ROS_DOMAIN_ID') != '98' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
    raise SystemExit('Requires isolated localhost domain 98')
ws = Path(__file__).resolve().parents[2]/'piper_ws'
prefix = '/rgbd_test_' + str(os.getpid())
calib = dict(width=640, height=480, k=[800.,0.,320.,0.,800.,240.,0.,0.,1.],
             d=[0.]*5, model='plumb_bob')
image = np.full((480,640,3), 185, np.uint8)
cv2.rectangle(image,(176,128),(464,352),(20,20,20),-1)
for x,y,color in [(206,160,(42,44,245)), (434,160,(66,227,60)),
                  (434,320,(255,106,58)), (206,320,(32,214,247))]:
    cv2.rectangle(image,(x-20,y-20),(x+20,y+20),color,-1)
bridge = CvBridge()
rgb = bridge.cv2_to_imgmsg(image, 'bgr8')
depth = bridge.cv2_to_imgmsg(np.full((480,640),400,np.uint16), '16UC1')
info = CameraInfo(width=640,height=480,k=calib['k'],d=calib['d'],distortion_model='plumb_bob')
rclpy.init()
node = rclpy.create_node('synthetic_rgbd')
results = []
node.create_subscription(String, prefix+'/vision/quality', lambda m: results.append(json.loads(m.data)),10)
with tempfile.TemporaryDirectory() as tmp:
    Path(tmp,'intrinsics.json').write_text(json.dumps(calib))
    # Inject only ROS remappings into rclpy, leaving the vision CLI unchanged.
    code = """import rclpy,vision
init = rclpy.init
rclpy.init = lambda **kw: init(args=%r, **kw)
vision.main()
"""
    topics = ['camera/camera/color/image_raw','camera/camera/aligned_depth_to_color/image_raw',
              'camera/camera/color/camera_info','vision/quality','vision/target_pose_camera',
              'vision/annotated_image','vision/target_valid','vision/target_state']
    args = ['--ros-args']
    for t in topics:
        args.extend(['-r',f'/{t}:={prefix}/{t}'])
    env = dict(os.environ, PYTHONPATH=str(ws/'camera_vision')+':'+os.environ.get('PYTHONPATH',''),
               PBVS_BACKEND='cpu', PIPER_VISION_ROOT=str(ws/'runtime/vision'))
    with subprocess.Popen([str(ws/'pbvs_sim/.venv/bin/python'),'-B','-c',code % args,
                           '--width-mm','114','--height-mm','80','--require-depth',
                           '--calibration','intrinsics.json','--seconds','4'],cwd=tmp,env=env) as proc:
        deadline = time.monotonic()+12
        while not node.count_subscribers(prefix+'/'+topics[0]) and proc.poll() is None and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.05)
        color_pub = node.create_publisher(Image,prefix+'/'+topics[0],10)
        depth_pub = node.create_publisher(Image,prefix+'/'+topics[1],qos_profile_sensor_data)
        info_pub = node.create_publisher(CameraInfo,prefix+'/'+topics[2],qos_profile_sensor_data)
        while proc.poll() is None and time.monotonic()<deadline:
            stamp = node.get_clock().now().to_msg()
            for msg,pub in [(info,info_pub),(rgb,color_pub),(depth,depth_pub)]:
                msg.header.stamp = stamp
                msg.header.frame_id = 'camera_color_optical_frame'
                pub.publish(msg)
            rclpy.spin_once(node,timeout_sec=.04)
            time.sleep(.035)
        proc.wait(timeout=3)
        assert proc.returncode == 0
node.destroy_node()
rclpy.shutdown()
valid = [r for r in results if r['state']=='TRACKING' and r['status']=='valid'
         and r['depth_status']=='valid' and r['sync_dt_ms']==0 and abs(r['depth_minus_pnp_mm'])<1.]
print('RGBD valid tracking / received',len(valid),len(results))
assert len(valid)>=5, results[:1]
