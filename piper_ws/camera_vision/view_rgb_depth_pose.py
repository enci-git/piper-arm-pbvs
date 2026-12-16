"""Display D435 RGB, aligned depth and camera-frame target pose. Run on Ubuntu."""
import time

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String


def main():
    rclpy.init()
    node = rclpy.create_node('target_rgb_depth_view')
    bridge = CvBridge()
    qos = QoSProfile(depth=3, reliability=ReliabilityPolicy.RELIABLE)
    data = {}

    def save(name):
        def callback(message):
            if name not in data:
                print("Receiving " + name, flush=True)
            data[name] = (message, time.monotonic())
        return callback

    subscriptions = []
    for topic, name in [('/camera/camera/color/image_raw', 'rgb'),
                        ('/vision/annotated_image', 'annotated'),
                        ('/camera/camera/aligned_depth_to_color/image_raw', 'depth')]:
        subscriptions.append(node.create_subscription(Image, topic, save(name), qos))
    subscriptions.append(node.create_subscription(PoseStamped, '/vision/target_pose_camera', save('pose'), 10))
    subscriptions.append(node.create_subscription(Bool, '/vision/target_valid', save('valid'), 10))
    subscriptions.append(node.create_subscription(String, '/vision/target_state', save('state'), 10))
    cv2.setNumThreads(1)
    cv2.namedWindow('D435 - RGB / depth / target pose', cv2.WINDOW_NORMAL)
    print('Q or Escape closes the viewer. Pose units are metres, in the camera optical frame.')
    window_started = time.monotonic()
    seen_visible = False
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.015)
            now = time.monotonic()
            panels = []
            rgb_item = data.get('annotated')
            if rgb_item is None or now-rgb_item[1] > 1.5:
                rgb_item = data.get('rgb')
            for name, item in [('RGB', rgb_item), ('Depth 0.15 - 1.50 m', data.get('depth'))]:
                panel = np.zeros((360, 640, 3), dtype=np.uint8)
                if item:
                    message, received = item
                    if name.startswith('Depth'):
                        z = bridge.imgmsg_to_cv2(message, 'passthrough')
                        if message.encoding not in ('16UC1', '32FC1'):
                            continue
                        z = z.astype(np.float32) * (.001 if message.encoding=='16UC1' else 1.)
                        valid = np.isfinite(z) & (z > 0)
                        scale = np.clip((np.nan_to_num(z)-.15)/1.35*255, 0, 255).astype(np.uint8)
                        image = cv2.applyColorMap(255-scale, cv2.COLORMAP_TURBO)
                        image[~valid] = 0
                    else:
                        image = bridge.imgmsg_to_cv2(message, 'bgr8')
                    panel = cv2.resize(image, (640, 360))
                    if now-received > 1.5:
                        name += ' [STALE]'
                else:
                    name += ' [waiting]'
                cv2.rectangle(panel, (0, 0), (640, 32), (25, 25, 25), -1)
                cv2.putText(panel, name, (10, 22), 0, .6, (255, 255, 255), 1)
                panels.append(panel)
            if len(panels) != 2:
                continue
            screen = np.vstack([np.hstack(panels), np.zeros((65, 1280, 3), dtype=np.uint8)])
            state = data.get('state')
            label = state[0].data if state and now-state[1]<2 else 'LOST / no vision node'
            cv2.putText(screen, label, (12, 386), 0, .6, (0, 255, 255), 1)
            pose, valid = data.get('pose'), data.get('valid')
            if pose and valid and valid[0].data and now-valid[1]<2 and now-pose[1]<2:
                p = pose[0].pose.position
                q = pose[0].pose.orientation
                text = f'XYZ m: {p.x:+.4f}, {p.y:+.4f}, {p.z:+.4f} | quaternion: {q.x:+.3f}, {q.y:+.3f}, {q.z:+.3f}, {q.w:+.3f}'
                cv2.putText(screen, text, (12, 411), 0, .5, (255, 255, 255), 1)
            cv2.imshow('D435 - RGB / depth / target pose', screen)
            if cv2.waitKey(1) & 255 in (ord('q'), 27):
                print('Viewer closed by keyboard', flush=True)
                break
            visible = cv2.getWindowProperty('D435 - RGB / depth / target pose', cv2.WND_PROP_VISIBLE)
            if visible >= 1:
                seen_visible = True
            elif seen_visible and time.monotonic()-window_started>3:
                print('Viewer window closed', flush=True)
                break
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
