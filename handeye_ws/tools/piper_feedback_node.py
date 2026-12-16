#!/usr/bin/env python3
import math
import os
import fcntl
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from piper_sdk import C_PiperInterface

class Feedback(Node):
    def __init__(self):
        super().__init__("piper_handeye_feedback")
        self.lock_fd = os.open('/tmp/piper-pbvs-owner.lock', os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
        fcntl.flock(self.lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        self.arm=C_PiperInterface(can_name="can0")
        self.arm.ConnectPort(piper_init=False)
        self.pub=self.create_publisher(JointState,"/handeye/joint_states",10)
        self.last_stamp=0.
        self.last_warning=0.
        self.create_timer(.05,self.tick)
    def tick(self):
        feedback=self.arm.GetArmJointMsgs()
        stamp=float(feedback.time_stamp)
        if not 0 <= time.time()-stamp < .5:
            if time.monotonic()-self.last_warning > 3:
                self.get_logger().warning("Waiting for fresh CAN feedback; no joint states published")
                self.last_warning=time.monotonic()
            return
        if stamp == self.last_stamp:
            return
        self.last_stamp=stamp
        msg=JointState()
        msg.header.stamp.sec=int(stamp)
        msg.header.stamp.nanosec=int((stamp-int(stamp))*1e9)
        msg.name=["joint"+str(i) for i in range(1,7)]
        msg.position=[math.radians(getattr(feedback.joint_state,"joint_"+str(i))/1000.) for i in range(1,7)]
        self.pub.publish(msg)

def main():
    rclpy.init()
    node=Feedback()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.arm.DisconnectPort()
        os.close(node.lock_fd)
        node.destroy_node()
        rclpy.try_shutdown()

if __name__=="__main__":
    main()
