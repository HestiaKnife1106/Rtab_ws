#!/usr/bin/env python3
"""把車子停在某個點上，用 scan 對地圖比對，印出車子在地圖上的精確位置。
用來重新記錄 WAYPOINTS：把車子準確放在地上的貼紙上、朝向擺正，再執行這個程式。
只讀取，不會修正 AMCL，也不會讓車子動。

用法（sensor.xml 和 navigation.launch.py 要開著）：
  source ~/Downloads/rtab_ws_test/rtab_ws/install/setup.bash
  python3 ~/Downloads/rtab_ws_test/spin_tools/where_am_i.py
"""
import math, rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
import navigatethroughposes.path as p

rclpy.init(); n = Node('where_am_i'); buf = Buffer(); TransformListener(buf, n)
p.SCAN_MATCHER = p.ScanMatcher(n)
for _ in range(20): rclpy.spin_once(n, timeout_sec=0.1)
res = []
for i in range(5):
    r = {}
    p.relocalize(n, buf, label=f"量測 {i+1}", apply=False, result=r)
    if r: res.append(r)
if not res:
    print("比對失敗：請確認 sensor.xml 和 navigation.launch.py 有在跑"); raise SystemExit(1)
x = sum(r['x'] for r in res) / len(res); y = sum(r['y'] for r in res) / len(res)
yaw = math.atan2(sum(math.sin(r['yaw']) for r in res), sum(math.cos(r['yaw']) for r in res))
spread = max(math.hypot(r['x'] - x, r['y'] - y) for r in res)
print(f"\n地圖位置： x = {x:.4f}, y = {y:.4f}, 朝向 = {math.degrees(yaw):.1f}°   （{len(res)} 次比對，彼此最多差 {spread*100:.1f} cm，吻合度 {res[-1]['best']:.2f}）")
name, (wx, wy) = min(p.WAYPOINTS.items(), key=lambda kv: math.hypot(kv[1][0] - x, kv[1][1] - y))
dx, dy = x - wx, y - wy
print(f"最近的點位 {name} = ({wx:.4f}, {wy:.4f})，目前位置跟它差 {math.hypot(dx, dy)*100:.1f} cm（dx {dx*100:+.1f} cm, dy {dy*100:+.1f} cm）")
print(f'要把 {name} 改成目前位置的話：  "{name}": ({x:.4f}, {y:.4f}),')
