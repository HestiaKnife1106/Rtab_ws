#!/usr/bin/env python3

import math
import cv2
import numpy as np

from rclpy.node import Node
from rqt_gui_py.plugin import Plugin
from std_msgs.msg import String
from nav_msgs.msg import Path, OccupancyGrid
from geometry_msgs.msg import PoseWithCovarianceStamped

from python_qt_binding.QtWidgets import QWidget, QLabel, QVBoxLayout
from python_qt_binding.QtCore import QTimer, Qt
from python_qt_binding.QtGui import QImage, QPixmap
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

qos = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL
)


class MapViewerNode(Node):
    """ROS2 Node handling subscriptions to map, path, and pose"""
    def __init__(self):
        super().__init__('rqt_map_viewer_node')

        self.map_sub = self.create_subscription(
            OccupancyGrid, '/map', self.map_callback, qos)
        self.path_sub = self.create_subscription(
            Path, '/plan', self.path_callback, 10)
        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.pose_callback, 10)

        self.map_data = None
        self.map_resolution = None
        self.map_origin = (0.0, 0.0)
        self.path = []
        self.pose = None

    def map_callback(self, msg: OccupancyGrid):
        print("Received /map message!")
        width = msg.info.width
        height = msg.info.height
        self.map_resolution = msg.info.resolution
        self.map_origin = (msg.info.origin.position.x,
                           msg.info.origin.position.y)

        arr = np.array(msg.data, dtype=np.int8).reshape((height, width))
        arr = np.flipud(arr)

        img = np.zeros((height, width, 3), dtype=np.uint8)
        img[arr == -1] = [128, 128, 128]  # unknown
        img[arr == 0] = [255, 255, 255]   # free
        img[arr == 100] = [0, 0, 0]       # occupied
        self.map_data = img

    def path_callback(self, msg: Path):
        self.path = msg.poses

    def pose_callback(self, msg: PoseWithCovarianceStamped):
        self.pose = msg.pose.pose


class MapWidget(QWidget):
    """Qt Widget to display map, path, and robot pose"""
    def __init__(self, node: MapViewerNode, parent=None):
        super().__init__(parent)
        self.node = node

        self.label = QLabel('Waiting for /map...')
        self.label.setAlignment(Qt.AlignCenter)
        self.label.setScaledContents(True)

        layout = QVBoxLayout()
        layout.addWidget(self.label)
        self.setLayout(layout)

        # Qt timer to refresh GUI
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(100)

    def world_to_map(self, x, y):
        res = self.node.map_resolution
        origin_x, origin_y = self.node.map_origin
        mx = int((x - origin_x) / res)
        my = int((y - origin_y) / res)
        h = self.node.map_data.shape[0]
        return mx, h - my

    def refresh(self):
        if self.node.map_data is None:
            return

        img = self.node.map_data.copy()

        # Draw path
        for pose_stamped in self.node.path:
            x = pose_stamped.pose.position.x
            y = pose_stamped.pose.position.y
            mx, my = self.world_to_map(x, y)
            if 0 <= mx < img.shape[1] and 0 <= my < img.shape[0]:
                cv2.circle(img, (mx, my), 2, (0, 0, 255), -1)

        # Draw robot
        if self.node.pose:
            x = self.node.pose.position.x
            y = self.node.pose.position.y
            mx, my = self.world_to_map(x, y)
            if 0 <= mx < img.shape[1] and 0 <= my < img.shape[0]:
                cv2.circle(img, (mx, my), 5, (0, 255, 0), -1)
                q = self.node.pose.orientation
                yaw = math.atan2(
                    2.0*(q.w*q.z + q.x*q.y),
                    1.0 - 2.0*(q.y*q.y + q.z*q.z)
                )
                end_x = int(mx + 15 * math.cos(yaw))
                end_y = int(my - 15 * math.sin(yaw))
                cv2.arrowedLine(img, (mx, my), (end_x, end_y),
                                (255, 0, 0), 2, tipLength=0.4)

        # Convert to QImage
        rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
        h, w, ch = rgb.shape
        bytes_per_line = ch * w
        qimg = QImage(rgb.data.tobytes(), w, h, bytes_per_line, QImage.Format_RGB888)
        pix = QPixmap.fromImage(qimg)
        self.label.setPixmap(pix)


class MapViewerPlugin(Plugin):
    """RQt Plugin"""
    def __init__(self, context):
        super().__init__(context)

        # Only initialize rclpy if not already initialized
        if not rclpy.ok():
            rclpy.init(args=None)

        self.node = MapViewerNode()
        self.widget = MapWidget(self.node)

        if context.serial_number() > 1:
            self.widget.setWindowTitle(self.widget.windowTitle() +
                                       f' ({context.serial_number()})')
        context.add_widget(self.widget)

        # Timer to spin ROS
        self._ros_timer = QTimer(self.widget)
        self._ros_timer.timeout.connect(self._spin_ros)
        self._ros_timer.start(10)

    def shutdown_plugin(self):
        self._ros_timer.stop()
        if self.node:
            self.node.destroy_node()
        # Do NOT call rclpy.shutdown() in plugin, to allow multiple plugins

    def save_settings(self, plugin_settings, instance_settings):
        super().save_settings(plugin_settings, instance_settings)

    def restore_settings(self, plugin_settings, instance_settings):
        super().restore_settings(plugin_settings, instance_settings)

    def _spin_ros(self):
        rclpy.spin_once(self.node, timeout_sec=0)
