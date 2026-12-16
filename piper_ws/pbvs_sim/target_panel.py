"""Manual Gazebo target control. Ground truth is used only for display."""
from collections import deque
from pathlib import Path
import signal
import sys
from threading import Thread
import time

import numpy as np
from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import SetEntityState
from scipy.spatial.transform import Rotation
from tf2_ros import Buffer, TransformException, TransformListener

from scene import TCP_STANDOFF

# Millimetres in the initial optical frame, with screen-up positive.
LIMIT = np.array([45., 30., 20.])
KEYS = {C.Qt.Key_Left: (-1, 0, 0), C.Qt.Key_Right: (1, 0, 0),
        C.Qt.Key_Up: (0, 1, 0), C.Qt.Key_Down: (0, -1, 0),
        C.Qt.Key_Q: (0, 0, -1), C.Qt.Key_E: (0, 0, 1)}
MODES = {'stop': '目标静止', 'manual': '手动移动', 'home': '回到中心',
         'sweep': '水平往返', 'circle': '圆形跟踪', 'edge': '已到边界'}


class Motion:
    def __init__(self):
        self.pos = np.zeros(3)
        self.mode = 'stop'
        self.sweep_speed = 0.
        self.direction = 1
        self.phase = None

    def advance(self, dt, speed, keys):
        step = speed * dt
        if self.mode == 'manual':
            v = sum((np.array(KEYS[k]) for k in keys), np.zeros(3))
            self.pos += step * v / max(1., np.linalg.norm(v))
            if np.any(abs(self.pos) >= LIMIT):
                self.pos = np.clip(self.pos, -LIMIT, LIMIT)
                self.mode = 'edge'
        elif self.mode == 'circle' and self.phase is not None:
            self.phase += step / 22
            self.pos = 22 * np.array([np.cos(self.phase), np.sin(self.phase), 0.])
        elif self.mode in ('home', 'circle'):
            dest = np.zeros(3) if self.mode == 'home' else np.array([22., 0., 0.])
            delta = dest - self.pos
            distance = np.linalg.norm(delta)
            if distance > step:
                self.pos += step * delta / distance
            else:
                self.pos = dest
                if self.mode == 'home':
                    self.mode = 'stop'
                else:
                    self.phase = 0.
        elif self.mode == 'sweep':
            # Slow down before the end of each sweep instead of reversing instantly.
            acceleration = 300.  # mm/s²
            remaining = max(0., LIMIT[0] - self.direction * self.pos[0])
            self.sweep_speed = min(speed, self.sweep_speed + acceleration * dt,
                                   np.sqrt(2 * acceleration * remaining))
            travel = min(remaining, self.sweep_speed * dt)
            self.pos[0] += self.direction * travel
            if travel >= remaining:
                self.pos[0] = self.direction * LIMIT[0]
                self.direction *= -1
                self.sweep_speed = 0.


class Monitor(Node):
    def __init__(self):
        super().__init__('piper_target_panel')
        with np.load(Path(__file__).with_name('scene.npz')) as data:
            self.center = data['board_xyz']
            self.rot = Rotation.from_quat(data['board_quat'])
        self.client = self.create_client(SetEntityState, '/pbvs_truth/set_entity_state')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.actual = self.frame = None
        self.seen = -100.
        self.create_subscription(Image, '/pbvs/camera/image_raw', self.image,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(ModelStates, '/pbvs_truth/model_states', self.truth, 2)
        self.create_subscription(PoseStamped, '/pbvs/target_pose_base', self.detected, 2)

    def detected(self, msg):
        self.seen = time.monotonic()

    def image(self, msg):
        fmt = {'rgb8': G.QImage.Format_RGB888, 'bgr8': G.QImage.Format_BGR888}.get(msg.encoding)
        if fmt is not None:
            self.frame = G.QImage(bytes(msg.data), msg.width, msg.height, msg.step, fmt).copy()

    def truth(self, msg):
        if 'pbvs_target' in msg.name:
            p = msg.pose[msg.name.index('pbvs_target')].position
            self.actual = time.monotonic(), np.array([p.x, p.y, p.z])

    def move(self, pos):
        req = SetEntityState.Request()
        req.state.name = 'pbvs_target'
        req.state.reference_frame = 'world'
        p, q = req.state.pose.position, req.state.pose.orientation
        p.x, p.y, p.z = (self.center + self.rot.apply(pos * [.001, -.001, .001])).tolist()
        q.x, q.y, q.z, q.w = self.rot.as_quat().tolist()
        return self.client.call_async(req)

    def metrics(self):
        if self.actual is None or time.monotonic() - self.actual[0] > .4:
            return None
        try:
            tf = self.buffer.lookup_transform('base_link', 'piper_tcp', rclpy.time.Time())
        except TransformException:
            return None
        tcp = tf.transform.translation
        goal = self.actual[1] - self.rot.apply([0., 0., TCP_STANDOFF])
        err = np.linalg.norm(goal - [tcp.x, tcp.y, tcp.z]) * 1000
        return err, tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9


class Trace(W.QWidget):
    def __init__(self):
        super().__init__()
        self.values = deque(maxlen=160)
        self.setMinimumHeight(92)

    def paintEvent(self, event):
        p = G.QPainter(self)
        p.setRenderHint(G.QPainter.Antialiasing)
        w, h = self.width(), self.height()
        scale = (h - 12) / max(15, max(self.values, default=0))
        y = h - 6 - 5 * scale
        p.fillRect(C.QRectF(0, y, w, h-y), G.QColor('#d8f6ec'))
        p.setPen(G.QPen(G.QColor('#19836f'), 1, C.Qt.DashLine))
        p.drawLine(C.QLineF(0, y, w, y))
        p.drawText(4, int(y)-4, '5 mm')
        p.setPen(G.QPen(G.QColor('#2467cb'), 2))
        points = [C.QPointF(w-i*w/160, h-6-v*scale) for i, v in enumerate(reversed(self.values))]
        if points:
            p.drawPolyline(G.QPolygonF(points))


class Panel(W.QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.motion = Motion()
        self.keys = set()
        self.pending = None
        self.last = None
        self.sent = np.zeros(3)
        self.last_draw = 0.
        self.last_frame = None
        self.setWindowTitle('PiPER  ·  Gazebo 目标控制')
        self.setStyleSheet("""
            QWidget { background:#f2f5fa; color:#162b47; font-size:15px; }
            QPushButton { background:white; border:1px solid #ccd7e5; border-radius:8px;
                          min-height:43px; padding:0 10px; font-weight:600; }
            QPushButton:hover { border-color:#286dd7; }
            QPushButton:pressed { background:#cde3ff; }
            QPushButton#stop { background:#b43542; color:white; }
            QLabel#title { font-size:21px; font-weight:700; }
            QLabel#video { background:#132035; color:white; border-radius:10px; }
            QSlider::groove:horizontal { background:#d5deea; height:6px; }
            QSlider::sub-page:horizontal { background:#2467cb; }
            QSlider::handle:horizontal { background:#2467cb; width:18px; margin:-6px 0; border-radius:9px; }
        """)
        row = W.QHBoxLayout(self)
        row.setContentsMargins(22, 18, 22, 18)
        row.setSpacing(24)
        left, right = W.QVBoxLayout(), W.QVBoxLayout()
        row.addLayout(left, 3)
        row.addLayout(right, 2)
        self.status = W.QLabel('等待 Gazebo')
        self.status.setObjectName('title')
        header = W.QHBoxLayout()
        header.addWidget(self.status, 1)
        self.viewer = C.QProcess(self)
        self.viewer.setProcessChannelMode(C.QProcess.ForwardedChannels)
        view = self.button('打开三维视图')
        view.clicked.connect(lambda: self.viewer.start('gzclient', []))
        self.viewer.stateChanged.connect(lambda state: view.setEnabled(state == C.QProcess.NotRunning))
        self.viewer.errorOccurred.connect(lambda _: self.status.setText('三维视图启动失败'))
        header.addWidget(view)
        left.addLayout(header)
        self.video = W.QLabel('等待腕部相机')
        self.video.setAlignment(C.Qt.AlignCenter)
        self.video.setObjectName('video')
        self.video.setMinimumSize(384, 288)
        self.video.setSizePolicy(W.QSizePolicy.Ignored, W.QSizePolicy.Expanding)
        left.addWidget(self.video)
        self.error = W.QLabel('TCP 位置误差   —')
        left.addWidget(self.error)
        self.trace = Trace()
        left.addWidget(self.trace)
        self.mode = W.QLabel()
        self.mode.setObjectName('title')
        right.addWidget(self.mode)
        self.coords = W.QLabel()
        right.addWidget(self.coords)
        self.speed = W.QSlider(C.Qt.Horizontal)
        self.speed.setRange(5, 100)
        self.speed.setValue(35)
        self.speed.setFocusPolicy(C.Qt.NoFocus)
        self.speed_text = W.QLabel()
        right.addWidget(self.speed_text)
        right.addWidget(self.speed)
        right.addWidget(W.QLabel('按住移动，松开停住目标'))
        grid = W.QGridLayout()
        right.addLayout(grid)
        for key, text, i, j in [(C.Qt.Key_Up,'↑ 上',0,1),(C.Qt.Key_Left,'← 左',1,0),
                                (C.Qt.Key_Right,'右 →',1,2),(C.Qt.Key_Down,'↓ 下',2,1),
                                (C.Qt.Key_Q,'Q 拉近',2,0),(C.Qt.Key_E,'E 推远',2,2)]:
            b = self.button(text)
            b.pressed.connect(lambda k=key: self.press(k))
            b.released.connect(lambda k=key: self.release(k))
            grid.addWidget(b, i, j)
        grid.addWidget(self.button('回中', 'home'), 1, 1)
        grid.addWidget(self.button('水平往返', 'sweep'), 3, 0, 1, 2)
        grid.addWidget(self.button('圆形', 'circle'), 3, 2)
        stop = self.button('停止目标   Space', 'stop')
        stop.setObjectName('stop')
        right.addWidget(stop)
        right.addWidget(W.QLabel('方向键移动   ·   Q / E 调深度   ·   R 回中'))
        self.timer = C.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.setTimerType(C.Qt.PreciseTimer)
        self.timer.start(16)
        self.resize(960, 610)

    def button(self, text, mode=None):
        b = W.QPushButton(text)
        b.setFocusPolicy(C.Qt.NoFocus)
        if mode:
            b.clicked.connect(lambda: self.select(mode))
        return b

    def select(self, mode):
        self.keys.clear()
        self.motion.mode = mode
        self.motion.sweep_speed = 0.
        self.motion.phase = None

    def press(self, key):
        self.keys.add(key)
        self.motion.mode = 'manual'

    def release(self, key):
        self.keys.discard(key)
        if not self.keys and self.motion.mode in ('manual', 'edge'):
            self.select('stop')

    def keyPressEvent(self, e):
        if not e.isAutoRepeat():
            if e.key() in KEYS:
                self.press(e.key())
            elif e.key() in (C.Qt.Key_Space, C.Qt.Key_R):
                self.select('stop' if e.key() == C.Qt.Key_Space else 'home')

    def keyReleaseEvent(self, e):
        if not e.isAutoRepeat():
            self.release(e.key())

    def changeEvent(self, e):
        if e.type() == C.QEvent.ActivationChange and not self.isActiveWindow() and self.keys:
            self.select('stop')
        super().changeEvent(e)

    def tick(self):
        n, m = self.node, self.motion
        now = time.monotonic()
        stamp = n.get_clock().now().nanoseconds / 1e9
        dt = 0. if self.last is None else np.clip(stamp - self.last, 0., .1)
        self.last = stamp
        if self.pending is not None and self.pending.done():
            if self.pending.exception() or not self.pending.result().success:
                self.select('stop')
                self.timer.stop()
                W.QMessageBox.critical(self, 'Gazebo', '目标移动失败，请检查仿真服务。')
                self.close()
                return
            self.pending = None
        live = now - n.seen < .4
        metrics = n.metrics()
        ready = metrics is not None and n.client.service_is_ready()
        if not ready or (not live and m.mode != 'home'):
            self.select('stop')
        elif dt:
            m.advance(dt, self.speed.value(), self.keys)
            if self.pending is None and not np.array_equal(m.pos, self.sent):
                self.pending = n.move(m.pos)
                self.sent = m.pos.copy()
        if n.frame is not self.last_frame or self.video.size() != getattr(self, 'previous_size', None):
            self.last_frame = n.frame
            self.previous_size = self.video.size()
            if self.last_frame is not None:
                self.video.setPixmap(G.QPixmap.fromImage(self.last_frame).scaled(
                    self.video.size(), C.Qt.KeepAspectRatio, C.Qt.SmoothTransformation))
        if now - self.last_draw < .045:
            return
        self.last_draw = now
        self.status.setText('腕部相机   /   ' + ('等待仿真' if not ready else '视觉跟踪中' if live else '等待目标识别'))
        self.mode.setText('目标控制   /   ' + MODES[m.mode])
        self.coords.setText('指令偏移   横 {:+.0f}   竖 {:+.0f}   深 {:+.0f} mm'.format(*m.pos))
        self.speed_text.setText(f'目标速度   {self.speed.value()} mm/s    ·    {self.speed.value()/1000:.3f} m/s')
        if metrics:
            self.error.setText(f'TCP 悬停位置误差   {metrics[0]:.2f} mm     ·     绿色区域 < 5 mm')
            self.trace.values.append(metrics[0])
        else:
            self.error.setText('TCP 悬停位置误差   —')
            self.trace.values.clear()
        self.trace.update()


def main():
    app = W.QApplication(sys.argv)
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
    node = Monitor()
    worker = Thread(target=rclpy.spin, args=(node,), daemon=True)
    worker.start()
    window = Panel(node)
    window.show()
    signal.signal(signal.SIGINT, lambda *_: app.quit())
    try:
        app.exec_()
    finally:
        if window.viewer.state() != C.QProcess.NotRunning:
            window.viewer.terminate()
            if not window.viewer.waitForFinished(2000):
                window.viewer.kill()
                window.viewer.waitForFinished(1000)
        rclpy.try_shutdown()
        worker.join(timeout=3)
        node.destroy_node()


if __name__ == '__main__':
    main()
