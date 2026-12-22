#!/usr/bin/env python3
"""離線測試 demo_ui：發布地圖和假相機畫面，搭配 ros2 bag play，打開介面後截圖。不會連 Nav2、不會讓車子動。"""
import sys, time, threading, math, numpy as np, yaml
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import Image
from PIL import Image as PImage
from PyQt5.QtWidgets import QApplication
from PyQt5.QtCore import QTimer
import navigatethroughposes.demo_ui as ui
out = sys.argv[1]; mapyaml = sys.argv[2]
rclpy.init(); app = QApplication(sys.argv[:1])
pub_node = rclpy.create_node('demo_ui_test_pub')
q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
mp = pub_node.create_publisher(OccupancyGrid, '/map', q)
my = yaml.safe_load(open(mapyaml)); img = np.flipud(np.array(PImage.open(mapyaml.replace('.yaml', '.pgm'))))
occ = ((255 - img.astype(float)) / 255.0)
g = OccupancyGrid(); g.header.frame_id = 'map'; g.info.resolution = my['resolution']
g.info.width, g.info.height = img.shape[1], img.shape[0]; g.info.origin.position.x, g.info.origin.position.y = my['origin'][:2]
g.data = [100 if v > my['occupied_thresh'] else (0 if v < my['free_thresh'] else -1) for v in occ.flatten()]
mp.publish(g)
cam = pub_node.create_publisher(Image, ui.CAMERA_TOPIC, qos_profile_sensor_data)
def cam_cb():
    h, w = 720, 1280; t = time.time()
    a = np.zeros((h, w, 3), np.uint8); a[:, :, 0] = np.linspace(40, 200, w)[None, :]; a[:, :, 1] = 90; a[:, :, 2] = int(128 + 100 * math.sin(t))
    m = Image(); m.height, m.width, m.encoding, m.step = h, w, 'rgb8', w * 3; m.data = a.tobytes(); cam.publish(m)
pub_node.create_timer(0.1, cam_cb)
log_stream = ui.LogStream(sys.stdout); sys.stdout = log_stream
data = ui.DataNode(); ex = rclpy.executors.MultiThreadedExecutor(); ex.add_node(data); ex.add_node(pub_node)
threading.Thread(target=ex.spin, daemon=True).start()
runner = ui.MissionRunner(); win = ui.DemoWindow(data, runner, log_stream); win.resize(1500, 900); win.show()
def script():
    for ln in ["開始 任務一 A-B-C-D-C-B-A", "[定位修正 A] 吻合度 0.74 → 0.81，位置差 0.018 m，角度差 +1.2°",
               "", "========== A → B ==========", "直線進點 B（目標朝向 -31.0°）",
               "[定位修正 B 接近中] 吻合度 0.61 → 0.70，位置差 0.044 m，角度差 +2.1°", "停好後離 B 0.012 m"]:
        print(ln)
    runner.state.emit('waiting')
QTimer.singleShot(3000, script)
QTimer.singleShot(9000, lambda: (win.grab().save(out), print("saved", out), app.quit()))
app.exec_(); sys.stdout = log_stream.orig
# 輸出一些即時數據確認有更新
print({k: v.text() for k, v in win.values.items()})
ex.shutdown(); rclpy.shutdown()
