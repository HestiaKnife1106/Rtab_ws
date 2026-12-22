#!/usr/bin/env python3
"""Tracer 導航 demo 介面。

顯示：相機畫面、小地圖（點位、路徑、車子位置）、即時數據、任務進度、訊息。
按鈕：選任務、開始、繼續（終端機按 Enter 也可以）、自動連續跑、停止。

任務本身沿用 path.py 的 execute_mission，跟 `ros2 run navigatethroughposes path` 跑的是同一套流程，
只是把「到點按 Enter」換成介面的「繼續」按鈕。

用法（sensor.xml 和 navigation.launch.py 要先開好）：
    ros2 run navigatethroughposes demo_ui
"""
import math
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (QoSProfile, DurabilityPolicy, ReliabilityPolicy,
                       qos_profile_sensor_data)
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, OccupancyGrid, Path as PathMsg
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformListener

from PyQt5.QtCore import Qt, QTimer, QObject, pyqtSignal, QPointF
from PyQt5.QtGui import (QImage, QPixmap, QPainter, QPen, QColor, QFont, QBrush,
                         QPolygonF, QTextCursor)
from PyQt5.QtWidgets import (QApplication, QWidget, QLabel, QPushButton, QComboBox,
                             QCheckBox, QGridLayout, QVBoxLayout, QHBoxLayout,
                             QGroupBox, QListWidget, QPlainTextEdit, QSizePolicy)

from navigatethroughposes import path as mission_mod

CAMERA_TOPIC = '/camera/camera/color/image_raw'
CAMERA_WIDTH = 640          # 畫面縮到這個寬度再顯示
CAMERA_MAX_FPS = 15.0
UI_FONT = 'Noto Sans CJK TC'


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


# --------------------------------------------------------------------------------------
# ROS 端：收資料給介面用（自己一個 node，在背景執行緒 spin）
# --------------------------------------------------------------------------------------
class DataNode(Node):
    def __init__(self):
        super().__init__('demo_ui')
        self.lock = threading.Lock()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.odom_v = 0.0
        self.odom_w = 0.0
        self.odom_stamp = 0.0
        self.battery = None
        self.amcl_std = None
        self.map_img = None          # (H×W uint8 灰階, res, ox, oy)
        self.plan = []               # [(x, y)]
        self.camera = None           # (QImage, 收到時間)
        self._last_cam = 0.0
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_nav', 10)

        self.create_subscription(Odometry, '/odom', self._odom_cb, 20)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._amcl_cb, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self._map_cb, latched)
        self.create_subscription(PathMsg, '/plan', self._plan_cb, 10)
        self.create_subscription(Image, CAMERA_TOPIC, self._image_cb, qos_profile_sensor_data)
        try:
            from tracer_msgs.msg import TracerStatus
            self.create_subscription(TracerStatus, '/tracer_status', self._status_cb, 10)
        except Exception as exc:     # 沒 source workspace 時不影響其他功能
            self.get_logger().warn(f'無法訂閱 /tracer_status：{exc}')

    # --- callbacks ---
    def _odom_cb(self, m):
        with self.lock:
            self.odom_v = m.twist.twist.linear.x
            self.odom_w = m.twist.twist.angular.z
            self.odom_stamp = time.monotonic()

    def _amcl_cb(self, m):
        c = m.pose.covariance
        with self.lock:
            self.amcl_std = math.sqrt(max(c[0], 0.0) + max(c[7], 0.0))

    def _status_cb(self, m):
        with self.lock:
            self.battery = m.battery_voltage

    def _map_cb(self, m):
        g = np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        img = np.full(g.shape, 205, np.uint8)       # 未知 = 灰
        img[g == 0] = 255                           # 空地 = 白
        img[g >= 65] = 0                            # 障礙 = 黑
        with self.lock:
            self.map_img = (np.flipud(img).copy(), m.info.resolution,
                            m.info.origin.position.x, m.info.origin.position.y)

    def _plan_cb(self, m):
        with self.lock:
            self.plan = [(p.pose.position.x, p.pose.position.y) for p in m.poses]

    def _image_cb(self, m):
        now = time.monotonic()
        if now - self._last_cam < 1.0 / CAMERA_MAX_FPS:
            return
        self._last_cam = now
        try:
            import cv2
            h, w = m.height, m.width
            buf = np.frombuffer(m.data, np.uint8)
            if m.encoding in ('rgb8', 'bgr8'):
                img = buf.reshape(h, m.step)[:, :w * 3].reshape(h, w, 3)
                if m.encoding == 'bgr8':
                    img = img[:, :, ::-1]
            else:
                return
            scale = CAMERA_WIDTH / float(w)
            img = cv2.resize(img, (CAMERA_WIDTH, int(h * scale)), interpolation=cv2.INTER_AREA)
            img = np.ascontiguousarray(img)
            qimg = QImage(img.data, img.shape[1], img.shape[0], img.shape[1] * 3,
                          QImage.Format_RGB888).copy()
            with self.lock:
                self.camera = (qimg, now)
        except Exception as exc:
            self.get_logger().warn(f'相機影像轉換失敗：{exc}', throttle_duration_sec=5.0)

    # --- 查詢 ---
    def robot_pose(self):
        """車子在 map 的位置；分成 map→odom 和 odom→base_link 兩段查（跟 path.py 一樣）。"""
        try:
            a = self.tf_buffer.lookup_transform('map', 'odom', rclpy.time.Time())
            b = self.tf_buffer.lookup_transform('odom', 'base_link', rclpy.time.Time())
        except Exception:
            return None
        oyaw = yaw_of(a.transform.rotation)
        c, s = math.cos(oyaw), math.sin(oyaw)
        bx, by = b.transform.translation.x, b.transform.translation.y
        x = a.transform.translation.x + c * bx - s * by
        y = a.transform.translation.y + s * bx + c * by
        yaw = math.atan2(math.sin(oyaw + yaw_of(b.transform.rotation)),
                         math.cos(oyaw + yaw_of(b.transform.rotation)))
        return x, y, yaw

    def stop_robot(self):
        for _ in range(5):
            self.cmd_pub.publish(Twist())


# --------------------------------------------------------------------------------------
# 任務：在背景執行緒跑 path.py 的 execute_mission
# --------------------------------------------------------------------------------------
class LogStream(QObject):
    """把 print 的內容同時寫到終端機和介面。"""
    line = pyqtSignal(str)

    def __init__(self, orig, logfile=None):
        super().__init__()
        self.orig = orig
        self._buf = ''
        self.logfile = logfile

    def write(self, text):
        self.orig.write(text)
        if self.logfile is not None:
            try:
                self.logfile.write(text)
                self.logfile.flush()
            except Exception:
                pass
        self._buf += text
        while '\n' in self._buf:
            ln, self._buf = self._buf.split('\n', 1)
            if ln.strip():
                self.line.emit(ln)

    def flush(self):
        self.orig.flush()


class MissionRunner(QObject):
    state = pyqtSignal(str)          # 'running' / 'waiting' / 'idle'
    finished = pyqtSignal(bool, str)

    def __init__(self):
        super().__init__()
        self.navigator = None
        self.tf_buffer = None
        self.thread = None
        self.continue_event = threading.Event()
        self.waiting = False
        self.auto = False
        mission_mod.pause_for_measurement = self._pause     # 到點暫停改成等介面按鈕／Enter

    def busy(self):
        return self.thread is not None and self.thread.is_alive()

    def start(self, mission_key):
        if self.busy():
            return
        mission_mod.STOP_REQUESTED.clear()
        self.continue_event.clear()
        self.thread = threading.Thread(target=self._run, args=(mission_key,), daemon=True)
        self.thread.start()

    def request_continue(self):
        if self.waiting:
            self.continue_event.set()

    def request_stop(self):
        mission_mod.STOP_REQUESTED.set()
        self.continue_event.set()

    def _pause(self, point):
        if self.auto or not mission_mod._running():
            print(f"到達 {point}（自動連續跑，不暫停）")
            return
        print(f"到達 {point}，按「繼續」或在終端機按 Enter 前往下一步")
        self.continue_event.clear()
        self.waiting = True
        self.state.emit('waiting')
        while not self.continue_event.wait(0.1):
            if self.auto:
                break
        self.waiting = False
        self.state.emit('running')

    def _run(self, mission_key):
        mission = mission_mod.MISSIONS[mission_key]
        self.state.emit('running')
        ok, msg = False, ''
        try:
            from nav2_simple_commander.robot_navigator import BasicNavigator
            if self.navigator is None:
                print("連線到 Nav2 ...")
                self.navigator = BasicNavigator(node_name='demo_ui_navigator')
                self.tf_buffer = Buffer()
                # TF 用獨立 node 在背景接收，避免訊息積在 navigator 的佇列裡、讀到舊位置
                self._tf_node = rclpy.create_node('demo_ui_tf_listener')
                self._tf_listener = TransformListener(self.tf_buffer, self._tf_node, spin_thread=True)
                mission_mod.OBSTACLES = mission_mod.ObstacleWatcher(self._tf_node)
                mission_mod.SCAN_MATCHER = (mission_mod.ScanMatcher(self._tf_node)
                                            if mission_mod.RELOC_ENABLED else None)
                for _ in range(10):
                    rclpy.spin_once(self.navigator, timeout_sec=0.1)
                self.navigator.waitUntilNav2Active()
            print(f"開始 {mission['name']}")
            ok = mission_mod.execute_mission(self.navigator, self.tf_buffer, mission,
                                             mission_mod.WAYPOINTS)
            if mission_mod.STOP_REQUESTED.is_set():
                msg = '已停止'
            else:
                msg = '任務完成' if ok else '任務未完成'
        except Exception as exc:
            msg = f'錯誤：{exc}'
            print(msg)
        finally:
            try:
                if self.navigator is not None:
                    self.navigator.cancelTask()
            except Exception:
                pass
            print(msg)
            self.state.emit('idle')
            self.finished.emit(ok, msg)


# --------------------------------------------------------------------------------------
# 小地圖
# --------------------------------------------------------------------------------------
class MiniMap(QLabel):
    def __init__(self):
        super().__init__()
        self.setMinimumSize(480, 360)
        self.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.setAlignment(Qt.AlignCenter)
        self.setStyleSheet('background:#202428; color:#aaa;')
        self.setText('等待地圖 /map ...')
        self.trail = []
        self.target = None

    def render(self, data, pose):
        with data.lock:
            mp = data.map_img
            plan = list(data.plan)
        if mp is None:
            return
        img, res, ox, oy = mp
        H, W = img.shape
        wps = mission_mod.WAYPOINTS
        if pose is not None:
            if not self.trail or math.hypot(pose[0] - self.trail[-1][0], pose[1] - self.trail[-1][1]) > 0.03:
                self.trail.append((pose[0], pose[1]))
                self.trail = self.trail[-2000:]
        # 顯示範圍：所有點位外加 1.5 m
        xs = [v[0] for v in wps.values()] + ([pose[0]] if pose else [])
        ys = [v[1] for v in wps.values()] + ([pose[1]] if pose else [])
        x0, x1, y0, y1 = min(xs) - 1.5, max(xs) + 1.5, min(ys) - 1.5, max(ys) + 1.5
        i0, i1 = max(0, int((x0 - ox) / res)), min(W, int((x1 - ox) / res))
        j0, j1 = max(0, int(H - 1 - (y1 - oy) / res)), min(H, int(H - 1 - (y0 - oy) / res))
        crop = np.ascontiguousarray(img[j0:j1, i0:i1])
        qimg = QImage(crop.data, crop.shape[1], crop.shape[0], crop.shape[1],
                      QImage.Format_Grayscale8).copy()
        avail_w, avail_h = max(self.width(), 100), max(self.height(), 100)
        scale = min(avail_w / crop.shape[1], avail_h / crop.shape[0])
        pix = QPixmap.fromImage(qimg).scaled(int(crop.shape[1] * scale), int(crop.shape[0] * scale),
                                             Qt.IgnoreAspectRatio, Qt.FastTransformation)

        def to_px(x, y):
            return QPointF(((x - ox) / res - i0) * scale, ((H - 1 - (y - oy) / res) - j0) * scale)

        p = QPainter(pix)
        p.setRenderHint(QPainter.Antialiasing)
        if len(self.trail) > 1:
            p.setPen(QPen(QColor(150, 150, 150), 2))
            p.drawPolyline(QPolygonF([to_px(*t) for t in self.trail]))
        if len(plan) > 1:
            p.setPen(QPen(QColor(30, 120, 255), 3))
            p.drawPolyline(QPolygonF([to_px(*t) for t in plan[::3]] + [to_px(*plan[-1])]))
        p.setFont(QFont(UI_FONT, 13, QFont.Bold))
        for name, (x, y) in wps.items():
            pt = to_px(x, y)
            is_target = (name == self.target)
            p.setPen(QPen(QColor(0, 0, 0), 1))
            p.setBrush(QBrush(QColor(255, 140, 0) if is_target else QColor(220, 30, 30)))
            r = 8 if is_target else 6
            p.drawEllipse(pt, r, r)
            p.setPen(QPen(QColor(200, 20, 20)))
            p.drawText(pt + QPointF(9, -6), name)
        if pose is not None:
            pt = to_px(pose[0], pose[1])
            L = 0.45 / res * scale
            tip = pt + QPointF(math.cos(pose[2]) * L, -math.sin(pose[2]) * L)
            left = pt + QPointF(math.cos(pose[2] + 2.5) * L * 0.5, -math.sin(pose[2] + 2.5) * L * 0.5)
            right = pt + QPointF(math.cos(pose[2] - 2.5) * L * 0.5, -math.sin(pose[2] - 2.5) * L * 0.5)
            p.setPen(QPen(QColor(0, 0, 0), 1))
            p.setBrush(QBrush(QColor(0, 170, 80)))
            p.drawPolygon(QPolygonF([tip, left, right]))
        # 比例尺 1 m
        p.setPen(QPen(QColor(0, 0, 0), 3))
        y_bar = pix.height() - 14
        p.drawLine(QPointF(12, y_bar), QPointF(12 + scale / res, y_bar))
        p.setFont(QFont(UI_FONT, 10))
        p.drawText(QPointF(12, y_bar - 6), '1 m')
        p.end()
        self.setPixmap(pix)


# --------------------------------------------------------------------------------------
# 主視窗
# --------------------------------------------------------------------------------------
class DemoWindow(QWidget):
    def __init__(self, data, runner, log_stream):
        super().__init__()
        self.data = data
        self.runner = runner
        self.setWindowTitle('Tracer 自主導航 Demo')
        self.setStyleSheet('QWidget { font-family: "%s"; font-size: 15px; }' % UI_FONT)
        self.start_time = None
        self.target = None
        self.step_idx = -1
        self.reloc_count = 0
        self.last_reloc = '—'
        self.last_arrival = '—'

        # --- 左：相機 + 小地圖 ---
        self.camera = QLabel('等待相機畫面 ...')
        self.camera.setAlignment(Qt.AlignCenter)
        self.camera.setMinimumSize(CAMERA_WIDTH, int(CAMERA_WIDTH * 9 / 16))
        self.camera.setStyleSheet('background:#000; color:#aaa;')
        self.camera.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)   # 畫面更新時不會撐大視窗
        self.minimap = MiniMap()
        left = QVBoxLayout()
        left.addWidget(self._box('相機', self.camera))
        left.addWidget(self._box('地圖', self.minimap), 1)

        # --- 右：狀態、數據、任務、按鈕、訊息 ---
        self.status = QLabel('待命')
        self.status.setAlignment(Qt.AlignCenter)
        self.status.setStyleSheet('font-size: 26px; font-weight: bold; padding: 10px;'
                                  'background:#e8e8e8; border-radius: 8px;')
        grid = QGridLayout()
        self.values = {}
        rows = [('pos', '位置 (x, y)'), ('yaw', '朝向'), ('speed', '速度'), ('target', '目標點'),
                ('dist', '離目標'), ('loc', '定位不確定度'), ('reloc', '定位修正'),
                ('arrive', '上次到點誤差'), ('battery', '電池電壓'), ('elapsed', '任務時間')]
        for i, (k, name) in enumerate(rows):
            lab = QLabel(name)
            lab.setStyleSheet('color:#555;')
            val = QLabel('—')
            val.setStyleSheet('font-weight: bold; font-family: "DejaVu Sans Mono", "%s";' % UI_FONT)
            grid.addWidget(lab, i // 2, (i % 2) * 2)
            grid.addWidget(val, i // 2, (i % 2) * 2 + 1)
            self.values[k] = val
        data_box = QGroupBox('即時數據')
        data_box.setLayout(grid)

        self.mission_sel = QComboBox()
        for k, m in mission_mod.MISSIONS.items():
            self.mission_sel.addItem(m['name'], k)
        self.mission_sel.currentIndexChanged.connect(self._fill_steps)
        self.steps = QListWidget()
        self.steps.setMaximumHeight(170)
        mbox = QVBoxLayout()
        mbox.addWidget(self.mission_sel)
        mbox.addWidget(self.steps)
        mission_box = QGroupBox('任務')
        mission_box.setLayout(mbox)
        self._fill_steps()

        self.btn_start = QPushButton('開始')
        self.btn_continue = QPushButton('繼續（Enter）')
        self.btn_stop = QPushButton('停止')
        self.chk_auto = QCheckBox('自動連續跑（到點不暫停）')
        for b, color in [(self.btn_start, '#2e9e44'), (self.btn_continue, '#2a6fdb'),
                         (self.btn_stop, '#d62828')]:
            b.setMinimumHeight(54)
            b.setStyleSheet(f'QPushButton {{ background:{color}; color:white; font-size:20px;'
                            f' font-weight:bold; border-radius:8px; }}'
                            f'QPushButton:disabled {{ background:#b8b8b8; }}')
        self.btn_start.clicked.connect(self._on_start)
        self.btn_continue.clicked.connect(self.runner.request_continue)
        self.btn_stop.clicked.connect(self._on_stop)
        self.chk_auto.toggled.connect(self._on_auto)
        btns = QHBoxLayout()
        btns.addWidget(self.btn_start)
        btns.addWidget(self.btn_continue)
        btns.addWidget(self.btn_stop)

        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(400)
        self.log.setStyleSheet('font-family: "DejaVu Sans Mono", "%s"; font-size: 12px;' % UI_FONT)

        right = QVBoxLayout()
        right.addWidget(self.status)
        right.addWidget(data_box)
        right.addWidget(mission_box)
        right.addLayout(btns)
        right.addWidget(self.chk_auto)
        right.addWidget(self._box('訊息', self.log), 1)

        root = QHBoxLayout(self)
        root.addLayout(left, 3)
        root.addLayout(right, 2)

        log_stream.line.connect(self._on_log)
        runner.state.connect(self._on_state)
        runner.finished.connect(self._on_finished)
        self._on_state('idle')

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._refresh)
        self.timer.start(100)
        self.map_timer = QTimer(self)
        self.map_timer.timeout.connect(self._refresh_map)
        self.map_timer.start(250)

    @staticmethod
    def _box(title, w):
        g = QGroupBox(title)
        lay = QVBoxLayout(g)
        lay.setContentsMargins(4, 4, 4, 4)
        lay.addWidget(w)
        return g

    def _fill_steps(self):
        key = self.mission_sel.currentData()
        self.steps.clear()
        for action, point, angle in mission_mod.MISSIONS[key]['steps']:
            self.steps.addItem(f'前往 {point}' if action == 'move' else f'{point} 原地旋轉 {angle:+}°')
        self.step_idx = -1

    # --- 按鈕 ---
    def _on_start(self):
        self._fill_steps()
        self.start_time = time.monotonic()
        self.reloc_count = 0
        self.minimap.trail = []
        self.log.clear()
        self.runner.start(self.mission_sel.currentData())

    def _on_stop(self):
        self.runner.request_stop()
        self.data.stop_robot()
        self._set_status('停止中 ...', '#f4c7c3')

    def _on_auto(self, on):
        self.runner.auto = on
        if on:
            self.runner.request_continue()

    # --- 狀態 ---
    def _set_status(self, text, bg='#e8e8e8'):
        self.status.setText(text)
        self.status.setStyleSheet('font-size: 26px; font-weight: bold; padding: 10px;'
                                  f'background:{bg}; border-radius: 8px;')

    def _on_state(self, st):
        running = st in ('running', 'waiting')
        self.btn_start.setEnabled(not running)
        self.mission_sel.setEnabled(not running)
        self.btn_stop.setEnabled(running)
        self.btn_continue.setEnabled(st == 'waiting')
        if st == 'waiting':
            self._set_status(f'到達 {self.target or "A"}，等待繼續', '#cfe3ff')

    def _on_finished(self, ok, msg):
        self._set_status(msg, '#c9efd2' if ok else '#f4c7c3')
        self.start_time = None

    def _on_log(self, ln):
        self.log.appendPlainText(ln)
        self.log.moveCursor(QTextCursor.End)
        s = ln.strip()
        if s.startswith('==========') and '→' in s:
            self.target = s.strip('= ').split('→')[-1].strip()
            self._advance_step()
            self._set_status(f'前往 {self.target}', '#fff1c2')
        elif s.startswith('==========') and '原地旋轉' in s:
            self._advance_step()
            self._set_status(s.strip('= '), '#fff1c2')
        elif s.startswith('直線進點'):
            self._set_status(f'進點 {self.target}', '#fff1c2')
        elif s.startswith('[定位修正') and '位置差' in s:
            self.reloc_count += 1
            try:
                part = s.split('位置差')[1].split('，')[0].strip()
                self.last_reloc = part
            except Exception:
                pass
        elif s.startswith('停好後離'):
            try:
                self.last_arrival = s.split(' ')[-2] + ' m'
            except Exception:
                pass
        elif s.startswith('連線到 Nav2'):
            self._set_status('連線到 Nav2 ...', '#fff1c2')
        elif s.startswith('開始 '):
            self._set_status('出發前定位修正 ...', '#fff1c2')

    def _advance_step(self):
        self.step_idx += 1
        for i in range(self.steps.count()):
            it = self.steps.item(i)
            f = it.font()
            f.setBold(i == self.step_idx)
            it.setFont(f)
            it.setForeground(QColor('#999') if i < self.step_idx else
                             QColor('#d35400') if i == self.step_idx else QColor('#000'))
        if 0 <= self.step_idx < self.steps.count():
            self.steps.scrollToItem(self.steps.item(self.step_idx))

    # --- 定時更新 ---
    def _refresh(self):
        d = self.data
        with d.lock:
            cam = d.camera
            v, w, ost = d.odom_v, d.odom_w, d.odom_stamp
            batt, std = d.battery, d.amcl_std
        if cam is not None:
            qimg, t = cam
            pm = QPixmap.fromImage(qimg).scaled(self.camera.width(), self.camera.height(),
                                                Qt.KeepAspectRatio, Qt.SmoothTransformation)
            self.camera.setPixmap(pm)
            if time.monotonic() - t > 2.0:
                self.camera.setText('相機畫面中斷')
        pose = d.robot_pose()
        val = self.values
        if pose is not None:
            val['pos'].setText(f'{pose[0]:+.4f}, {pose[1]:+.4f} m')
            val['yaw'].setText(f'{math.degrees(pose[2]):+.1f}°')
        else:
            val['pos'].setText('（沒有定位）')
        if time.monotonic() - ost < 1.0:
            val['speed'].setText(f'{v:+.2f} m/s  {math.degrees(w):+.0f}°/s')
        else:
            val['speed'].setText('（沒有 odom）')
        tgt = self.target
        val['target'].setText(tgt or '—')
        if tgt in mission_mod.WAYPOINTS and pose is not None:
            gx, gy = mission_mod.WAYPOINTS[tgt]
            val['dist'].setText(f'{math.hypot(gx - pose[0], gy - pose[1]):.3f} m')
        else:
            val['dist'].setText('—')
        val['loc'].setText(f'±{std*100:.0f} cm' if std is not None else '—')
        val['reloc'].setText(f'{self.reloc_count} 次（上次 {self.last_reloc}）')
        val['arrive'].setText(self.last_arrival)
        val['battery'].setText(f'{batt:.1f} V' if batt else '—')
        if self.start_time is not None:
            e = int(time.monotonic() - self.start_time)
            val['elapsed'].setText(f'{e // 60:02d}:{e % 60:02d}')
        self.minimap.target = tgt
        self._pose = pose

    def _refresh_map(self):
        self.minimap.render(self.data, getattr(self, '_pose', None))

    def keyPressEvent(self, ev):
        if ev.key() in (Qt.Key_Return, Qt.Key_Enter):
            self.runner.request_continue()
        elif ev.key() == Qt.Key_Escape:
            self._on_stop()
        else:
            super().keyPressEvent(ev)

    def closeEvent(self, ev):
        if self.runner.busy():
            self.runner.request_stop()
            self.data.stop_robot()
            self.runner.thread.join(timeout=3.0)
        super().closeEvent(ev)


def _stdin_enter(runner):
    """終端機按 Enter = 按「繼續」。"""
    while True:
        try:
            ln = sys.stdin.readline()
        except Exception:
            return
        if ln == '':
            return
        runner.request_continue()


def main():
    import os
    import signal
    from rclpy.signals import SignalHandlerOptions
    # 不用 rclpy 預設的 Ctrl+C 處理（會讓 ROS 先關掉、介面卡在 KeyboardInterrupt），改由下面自己處理
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    app = QApplication(sys.argv)
    log_dir = os.path.expanduser('~/Downloads/rtab_ws_test/spin_tools/demo_logs')
    os.makedirs(log_dir, exist_ok=True)
    log_path = os.path.join(log_dir, time.strftime('demo_%Y%m%d_%H%M%S.log'))
    logfile = open(log_path, 'a', encoding='utf-8')
    log_stream = LogStream(sys.stdout, logfile)
    sys.stdout = log_stream
    print(f"訊息記錄檔：{log_path}")

    data = DataNode()
    executor = SingleThreadedExecutor()
    executor.add_node(data)
    threading.Thread(target=executor.spin, daemon=True).start()

    runner = MissionRunner()
    threading.Thread(target=_stdin_enter, args=(runner,), daemon=True).start()

    win = DemoWindow(data, runner, log_stream)
    win.resize(1500, 900)
    win.show()

    # 終端機按 Ctrl+C：停止任務、停車，然後關掉介面
    def on_sigint(*_):
        print("收到 Ctrl+C，停止任務並關閉介面")
        app.quit()
    signal.signal(signal.SIGINT, on_sigint)
    signal.signal(signal.SIGTERM, on_sigint)
    wake = QTimer()                 # Qt 事件迴圈執行時，Python 要定期醒來才收得到 Ctrl+C
    wake.timeout.connect(lambda: None)
    wake.start(200)

    rc = app.exec_()

    # 關閉：先停任務、停車，再關 ROS
    mission_mod.STOP_REQUESTED.set()
    runner.continue_event.set()
    try:
        data.stop_robot()
    except Exception:
        pass
    if runner.busy():
        runner.thread.join(timeout=3.0)
    try:
        data.stop_robot()
    except Exception:
        pass
    sys.stdout = log_stream.orig
    try:
        logfile.close()
    except Exception:
        pass
    try:
        executor.shutdown(timeout_sec=1.0)
        data.destroy_node()
        if runner.navigator is not None:
            runner.navigator.destroy_node()
    except Exception:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()
    sys.stdout.flush()
    # 背景的 TF 執行緒不是 daemon，用 os._exit 確保程式一定會結束
    os._exit(rc)


if __name__ == '__main__':
    main()
