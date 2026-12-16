"""Runtime shim for the frozen simulation CLI, with an explicit execution backend."""
import time
import optimized
from piper_pbvs_ctrl.robot_interface import Reference
from piper_pbvs_ctrl.gazebo_backend.backend import GazeboBackend


class SimulationServo(optimized.Servo):
    def __init__(self, args):
        super().__init__(args)
        self.backend = GazeboBackend(self.command)

    def publish(self, q, horizon):
        if not self.args.enable_motion:
            return False
        self.backend.submit(Reference(time.monotonic(), tuple(q.tolist()), None, horizon))
        return True

    def close(self):
        try:
            super().close()
        finally:
            self.backend.stop()


if __name__ == '__main__':
    # Bind only the CLI's factory in this child. No change to the frozen source.
    optimized.Servo = SimulationServo
    optimized.main()
