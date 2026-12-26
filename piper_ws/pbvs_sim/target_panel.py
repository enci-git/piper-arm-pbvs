"""Manual Gazebo target control. Ground truth is used only for display."""
from collections import deque
from pathlib import Path
import xml.etree.ElementTree as ET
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

from scene import TCP_STANDOFF, TCP_OFFSET, pose_chain, PANEL_J3_GOAL_MIN

# Millimetres in the initial optical frame, with screen-up positive.
# Input envelope for combined poses. Workspace.accept checks every interpolated step.
LIMIT = np.array([400., 300., 350.])
# Single-axis endpoints from home, in panel coordinates. Not a Cartesian box.
EXCURSIONS = ((-270, 280), (-120, 115), (-170, 295), (-9, 8), (-19, 19), (-100, 125))
ANGLES = np.array([45., 60., 160.])
RADIUS = 105.
SWEEP = 265.
PATHS = ('home', 'circle', 'rotate', 'mixed', 'sweep', 'eight', 'helix', 'random')
TURN = {C.Qt.Key_W: (-1, 0, 0), C.Qt.Key_S: (1, 0, 0),
        C.Qt.Key_A: (0, -1, 0), C.Qt.Key_D: (0, 1, 0),
        C.Qt.Key_Z: (0, 0, -1), C.Qt.Key_X: (0, 0, 1)}
KEYS = {C.Qt.Key_Left: (-1, 0, 0), C.Qt.Key_Right: (1, 0, 0),
        C.Qt.Key_Up: (0, 1, 0), C.Qt.Key_Down: (0, -1, 0),
        C.Qt.Key_Q: (0, 0, -1), C.Qt.Key_E: (0, 0, 1)}
MODES = {'stop': '目标静止', 'manual': '手动移动', 'home': '回到中心',
         'sweep': '水平往返', 'circle': '圆形跟踪', 'edge': '已到边界 · 反向移动或按 R',
         'rotate': '盘面旋转', 'mixed': '平移与旋转', 'slider': '滑块定位',
         'eight': '八字', 'helix': '螺旋', 'random': '随机'}


class Motion:
    def __init__(self):
        self.pos = np.zeros(3)
        self.angles = np.zeros(3)
        self.mode = 'stop'
        self.sweep_speed = 0.
        self.direction = 1
        self.phase = None
        self.goal = np.zeros(6)
        self.rng = np.random.default_rng(582)

    @staticmethod
    def limited(delta, step):
        return delta * (step / np.linalg.norm(delta)) if np.linalg.norm(delta) > step else delta

    def advance(self, dt, speed, keys, angular=10.):
        if dt <= 0:
            return
        step, turn = speed * dt, angular * dt
        if self.mode == 'manual':
            for table, value, limit, amount in ((KEYS, self.pos, LIMIT, step),
                                                 (TURN, self.angles, ANGLES, turn)):
                direction = sum((np.array(table[k]) for k in keys if k in table), np.zeros(3))
                value += amount * self.limited(direction, 1.)
                if np.any((abs(value) >= limit) & (direction != 0)):
                    np.clip(value, -limit, limit, out=value)
                    self.mode = 'edge'
        elif self.mode == 'slider':
            self.pos += self.limited(self.goal[:3] - self.pos, step)
            self.angles += self.limited(self.goal[3:] - self.angles, turn)
        elif self.phase is None and self.mode in PATHS:
            # Enter automatic paths from a known pose without teleporting.
            radius = {'circle': RADIUS, 'helix': 85.}.get(self.mode, 0.)
            dest = np.array([radius, 0., 0.])
            # Keep translation and tilt coupled on the way back to centre.
            scale = max(1., np.linalg.norm(dest-self.pos) / step, np.linalg.norm(self.angles) / turn)
            self.pos += (dest-self.pos) / scale
            self.angles -= self.angles / scale
            if np.array_equal(self.pos, dest) and not self.angles.any():
                self.phase = 0.
                self.direction = 1
                if self.mode == 'home':
                    self.mode = 'stop'
        elif self.mode == 'circle':
            self.phase += step / RADIUS
            self.pos = RADIUS * np.array([np.cos(self.phase), np.sin(self.phase), 0.])
        elif self.mode == 'eight':
            self.phase += step / 260
            self.pos = np.array([205*np.sin(self.phase), 75*np.sin(2*self.phase), 0.])
        elif self.mode == 'helix':
            self.phase += step / 96
            a = self.phase
            self.pos = np.array([85*np.cos(a), 45*np.sin(a), 85*(1-np.cos(a/2))])
        elif self.mode == 'random':
            if self.phase == 0 or np.linalg.norm(self.goal[:3]-self.pos) < .01:
                self.goal[:3] = self.rng.uniform([-175, -65, -85], [175, 65, 145])
                self.phase = 1
            self.pos += self.limited(self.goal[:3] - self.pos, step)
        elif self.mode == 'rotate':
            self.phase += turn / 95
            self.angles[2] = 95 * np.sin(self.phase)
        elif self.mode == 'mixed':
            self.phase += min(step / 95, turn / 26)
            a = self.phase
            self.pos = np.array([80*np.sin(a), 25*np.sin(a), 30*np.sin(1.4*a)])
            self.angles = np.array([-4*np.sin(a), 8*np.sin(a), 24*np.sin(a)])
        elif self.mode == 'sweep':
            # Slow down before the end of each sweep instead of reversing instantly.
            acceleration = 300.  # mm/s²
            remaining = max(0., SWEEP - self.direction * self.pos[0])
            self.sweep_speed = min(speed, self.sweep_speed + acceleration * dt,
                                   np.sqrt(2 * acceleration * remaining))
            travel = min(remaining, self.sweep_speed * dt)
            self.pos[0] += self.direction * travel
            if travel >= remaining:
                self.pos[0] = self.direction * SWEEP
                self.direction *= -1
                self.sweep_speed = 0.


class Workspace:
    """Check the requested hover pose on the current IK branch, without driving the arm."""

    def __init__(self, root, start, board):
        self.q = start.copy()
        self.tool = board.inv() * pose_chain(root, start)[1]
        self.chain = []
        limits = []
        for i in range(1, 7):
            joint = root.find(f"joint[@name='joint{i}']")
            origin = joint.find('origin')
            self.chain.append((np.fromstring(origin.get('xyz'), sep=' '),
                               Rotation.from_euler('xyz', np.fromstring(origin.get('rpy'), sep=' ')),
                               np.fromstring(joint.find('axis').get('xyz'), sep=' ')))
            limits.append([float(joint.find('limit').get(k)) for k in ('lower', 'upper')])
        self.lower, self.upper = np.array(limits).T
        self.lower += .08
        self.lower[2] = max(self.lower[2], PANEL_J3_GOAL_MIN)
        self.upper -= .08

    def accept(self, center, board):
        target = center - board.apply([0., 0., TCP_STANDOFF])
        if min(target[2], center[2]) < .12:
            return False
        q = self.q.copy()
        for _ in range(6):
            p, r = np.zeros(3), Rotation.identity()
            origins, axes = [], []
            for angle, (offset, fixed, axis) in zip(q, self.chain):
                p = p + r.apply(offset)
                r = r * fixed
                origins.append(p)
                axes.append(r.apply(axis))
                r = r * Rotation.from_rotvec(angle * axis)
            tcp = p + r.apply(TCP_OFFSET)
            error = np.r_[target - tcp, (board * self.tool * r.inv()).as_rotvec()]
            if np.linalg.norm(error) < 1e-5:
                if np.any(q < self.lower) or np.any(q > self.upper) or abs(q[4]) < .16:
                    return False
                self.q = q
                return True
            jac = np.vstack((np.cross(axes, tcp - origins).T, np.array(axes).T))
            dq = np.linalg.lstsq(jac, error, rcond=1e-6)[0]
            if np.max(abs(dq)) > .35:
                return False
            q += dq
        return False


class Monitor(Node):
    def __init__(self):
        super().__init__('piper_target_panel')
        with np.load(Path(__file__).with_name('scene.npz')) as data:
            self.center = data['board_xyz']
            self.rot = Rotation.from_quat(data['board_quat'])
            root = ET.parse(Path(__file__).with_name('piper_camera.urdf'))
            self.workspace = Workspace(root, data['q_start'], self.rot)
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
            pose = msg.pose[msg.name.index('pbvs_target')]
            p, q = pose.position, pose.orientation
            self.actual = time.monotonic(), np.array([p.x, p.y, p.z]), Rotation.from_quat([q.x, q.y, q.z, q.w])

    def move(self, pos, angles):
        center = self.center + self.rot.apply(pos * [.001, -.001, .001])
        board = self.rot * Rotation.from_euler('xyz', angles, degrees=True)
        if not self.workspace.accept(center, board):
            return None
        req = SetEntityState.Request()
        req.state.name = 'pbvs_target'
        req.state.reference_frame = 'world'
        p, q = req.state.pose.position, req.state.pose.orientation
        p.x, p.y, p.z = center.tolist()
        q.x, q.y, q.z, q.w = board.as_quat().tolist()
        return self.client.call_async(req)

    def metrics(self):
        actual = self.actual
        if actual is None or time.monotonic() - actual[0] > .4:
            return None
        try:
            tf = self.buffer.lookup_transform('base_link', 'piper_tcp', rclpy.time.Time())
        except TransformException:
            return None
        tcp = tf.transform.translation
        goal = actual[1] - actual[2].apply([0., 0., TCP_STANDOFF])
        err = np.linalg.norm(goal - [tcp.x, tcp.y, tcp.z]) * 1000
        q = tf.transform.rotation
        measured = Rotation.from_quat([q.x, q.y, q.z, q.w])
        angle = (actual[2] * self.workspace.tool * measured.inv()).magnitude()
        return err, tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9, np.degrees(angle)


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
        self.sent = np.zeros(6)
        self.last_draw = 0.
        self.last_frame = None
        self.setWindowTitle('PiPER  ·  Gazebo 目标控制')
        self.setStyleSheet("""
            QWidget { background:#f2f5fa; color:#162b47; font-size:15px; }
            QPushButton { background:white; border:1px solid #ccd7e5; border-radius:8px;
                          min-height:32px; padding:0 10px; font-weight:600; }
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
        self.angular = W.QSlider(C.Qt.Horizontal)
        self.angular.setRange(1, 20)
        self.angular.setValue(10)
        self.angular.setFocusPolicy(C.Qt.NoFocus)
        self.angular_text = W.QLabel()
        right.addWidget(self.angular_text)
        right.addWidget(self.angular)
        self.axes = []
        controls = W.QGridLayout()
        right.addLayout(controls)
        for i, (name, bound) in enumerate(zip(('横', '竖', '深', 'X°', 'Y°', 'Z°'), np.r_[LIMIT, ANGLES])):
            slider = W.QSlider(C.Qt.Horizontal)
            slider.setRange(-int(bound), int(bound))
            low, high = EXCURSIONS[i]
            slider.setToolTip(f'从中心单轴测试范围 {low} 至 {high}，组合姿态以实时逆解为准')
            slider.setFocusPolicy(C.Qt.NoFocus)
            slider.valueChanged.connect(lambda value, axis=i: self.aim(axis, value))
            controls.addWidget(W.QLabel(name), i % 3, 2*(i//3))
            controls.addWidget(slider, i % 3, 2*(i//3)+1)
            self.axes.append(slider)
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
        for i, (label, pair) in enumerate(zip(('绕 X 倾斜', '绕 Y 倾斜', '盘面旋转'), ('WS', 'AD', 'ZX'))):
            grid.addWidget(W.QLabel(label), i+3, 1, C.Qt.AlignCenter)
            for j, key in enumerate(pair):
                b = self.button(key + ('  −' if not j else '  +'))
                b.pressed.connect(lambda k=ord(key): self.press(k))
                b.released.connect(lambda k=ord(key): self.release(k))
                grid.addWidget(b, i+3, j*2)
        auto = W.QHBoxLayout()
        for mode in ('sweep', 'circle', 'rotate', 'mixed'):
            auto.addWidget(self.button({'circle':'圆形', 'rotate':'旋转', 'mixed':'复合'}.get(mode, MODES[mode]), mode))
        right.addLayout(auto)
        extra = W.QHBoxLayout()
        for mode in ('eight', 'helix', 'random'):
            extra.addWidget(self.button(MODES[mode], mode))
        right.addLayout(extra)
        stop = self.button('停止目标   Space', 'stop')
        stop.setObjectName('stop')
        right.addWidget(stop)
        right.addWidget(W.QLabel('方向键移动   ·   Q / E 调深度   ·   R 回中'))
        self.timer = C.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.setTimerType(C.Qt.PreciseTimer)
        self.timer.start(16)
        self.resize(1080, 670)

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

    def aim(self, axis, value):
        if self.motion.mode != 'slider':
            self.select('slider')
            self.motion.goal = np.r_[self.motion.pos, self.motion.angles]
        self.motion.goal[axis] = value

    def press(self, key):
        self.keys.add(key)
        self.motion.mode = 'manual'

    def release(self, key):
        self.keys.discard(key)
        if not self.keys and self.motion.mode in ('manual', 'edge'):
            self.select('stop')

    def keyPressEvent(self, e):
        if not e.isAutoRepeat():
            if e.key() in KEYS or e.key() in TURN:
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
        elif dt and self.pending is None:
            # Slow the target before the elbow folds. At the edge a small
            # Cartesian increment can require a large joint displacement.
            reserve = n.workspace.q[2] - PANEL_J3_GOAL_MIN
            pace = np.clip(reserve / .45, .18, 1.)
            m.advance(dt * pace, self.speed.value(), self.keys, self.angular.value())
            request = np.r_[m.pos, m.angles]
            if not np.array_equal(request, self.sent):
                self.pending = n.move(m.pos, m.angles)
                if self.pending is None:
                    m.pos, m.angles = self.sent[:3].copy(), self.sent[3:].copy()
                    self.select('edge')
                else:
                    self.sent = request
        if n.frame is not self.last_frame or self.video.size() != getattr(self, 'previous_size', None):
            self.last_frame = n.frame
            self.previous_size = self.video.size()
            if self.last_frame is not None:
                self.video.setPixmap(G.QPixmap.fromImage(self.last_frame).scaled(
                    self.video.size(), C.Qt.KeepAspectRatio, C.Qt.SmoothTransformation))
        if now - self.last_draw < .045:
            return
        self.last_draw = now
        if m.mode != 'slider':
            for slider, value in zip(self.axes, np.r_[m.pos, m.angles]):
                if not slider.isSliderDown():
                    with C.QSignalBlocker(slider):
                        slider.setValue(round(value))
        self.status.setText('腕部相机   /   ' + ('等待仿真' if not ready else '视觉跟踪中' if live else '目标丢失 · 按 R 回中'))
        self.mode.setText('目标控制   /   ' + MODES[m.mode])
        self.coords.setText('指令偏移   横 {:+.0f}   竖 {:+.0f}   深 {:+.0f} mm\n绕轴角度   X {:+.1f}°   Y {:+.1f}°   Z {:+.1f}°'.format(*m.pos, *m.angles))
        self.angular_text.setText(f'角速度上限   {self.angular.value()} °/s')
        self.speed_text.setText(f'目标速度   {self.speed.value()} mm/s    ·    {self.speed.value()/1000:.3f} m/s')
        if metrics:
            self.error.setText(f'TCP 悬停位置误差   {metrics[0]:.2f} mm     ·     姿态误差   {metrics[2]:.2f}°')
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
