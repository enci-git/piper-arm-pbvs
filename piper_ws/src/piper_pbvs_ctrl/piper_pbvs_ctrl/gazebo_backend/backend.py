from ..robot_interface import RobotInterface


class GazeboBackend(RobotInterface):
    def __init__(self, publisher):
        self.publisher = publisher

    def submit(self, reference):
        from builtin_interfaces.msg import Duration
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        reference.validate()
        sec, ns = divmod(int(reference.duration * 1e9), 10**9)
        point = JointTrajectoryPoint(positions=list(reference.q),
                                     time_from_start=Duration(sec=sec, nanosec=ns))
        self.publisher.publish(JointTrajectory(joint_names=list(reference.names), points=[point]))

    def stop(self):
        # Servo.close publishes the measured hold position before disconnecting.
        self.publisher = None
