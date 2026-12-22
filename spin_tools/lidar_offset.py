#!/usr/bin/env python3
"""用原地旋轉估計 lidar 實際裝在車子中心的哪裡。
車子原地轉時中心不動（odom 位置不變），但 lidar 如果不在中心，scan 對地圖比對出的「lidar 位置」會繞圈。
est(θ) = 中心 + R(θ)·o，兩個不同朝向相減：est2 - est1 = (R(θ2) - R(θ1))·o，用最小平方法解 o。
用法：python3 lidar_offset.py <bag...>  （map 用 rtab_ws/RTABMAP/rtabmap.yaml）"""
import sys, math, bisect, numpy as np, yaml, importlib.util, os
from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions, StorageFilter
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.ndimage import distance_transform_edt
from PIL import Image
base = os.path.expanduser('~/Downloads/rtab_ws_test/rtab_ws')
spec = importlib.util.spec_from_file_location('pm', base + '/src/navigatethroughposes/navigatethroughposes/path.py'); pm = importlib.util.module_from_spec(spec); spec.loader.exec_module(pm)
my = yaml.safe_load(open(base + '/RTABMAP/rtabmap.yaml')); img = np.flipud(np.array(Image.open(base + '/RTABMAP/rtabmap.pgm')))
occ = ((255 - img.astype(float)) / 255.0) > my['occupied_thresh']; res = my['resolution']; ox, oy = my['origin'][:2]
dist = distance_transform_edt(~occ) * res
yq = lambda q: math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)); wrap = lambda a: math.atan2(math.sin(a), math.cos(a))
rows_all = []
for bag in sys.argv[1:]:
    r = SequentialReader(); r.open(StorageOptions(uri=bag, storage_id='mcap'), ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(StorageFilter(topics=['/odom', '/tf', '/velodyne_scan']))
    od, mo, sc = [], [], []
    while r.has_next():
        tp, raw, t = r.read_next(); ts = t / 1e9; m = deserialize_message(raw, get_message(types[tp]))
        if tp == '/odom': p = m.pose.pose; od.append((ts, p.position.x, p.position.y, yq(p.orientation), abs(m.twist.twist.linear.x) + abs(m.twist.twist.angular.z)))
        elif tp == '/tf':
            for tr in m.transforms:
                if tr.header.frame_id == 'map' and tr.child_frame_id == 'odom': mo.append((ts, tr.transform.translation.x, tr.transform.translation.y, yq(tr.transform.rotation)))
        else: sc.append((ts, m))
    odt = [o[0] for o in od]; mot = [x[0] for x in mo]
    def odat(t): return od[max(bisect.bisect_right(odt, t) - 1, 0)]
    def moat(t): return mo[max(bisect.bisect_right(mot, t) - 1, 0)]
    # 靜止的時段
    wins = []; s = None
    for o in od:
        still = o[4] < 0.005
        if still and s is None: s = o[0]
        if not still and s is not None:
            if o[0] - s > 0.6: wins.append((s + 0.15, o[0] - 0.05))
            s = None
    ests = []
    for a, b in wins:
        S = [m for t, m in sc if a <= t <= b][-6:]
        if len(S) < 2: continue
        o_ = odat(b); k = moat(b); c, s_ = math.cos(k[3]), math.sin(k[3])
        x0 = k[1] + c*o_[1] - s_*o_[2]; y0 = k[2] + s_*o_[1] + c*o_[2]; th0 = wrap(k[3] + o_[3])
        pts = []
        for m in S:
            an = m.angle_min + np.arange(len(m.ranges)) * m.angle_increment; rr = np.asarray(m.ranges, float)
            ok = np.isfinite(rr) & (rr >= 0.45) & (rr <= 8.0); pts.append(np.c_[rr[ok]*np.cos(an[ok]), rr[ok]*np.sin(an[ok])])
        P = np.vstack(pts); P = P[np.linspace(0, len(P)-1, min(1500, len(P))).astype(int)]
        bx, by, bth, b0, b1 = pm.match_scan_to_map(dist, ox, oy, res, P, x0, y0, th0, sigma=0.05, span=0.30, step=0.02, yaw_span_deg=6)
        ests.append((a, b, bx, by, bth, o_[1], o_[2], o_[3], b1))
    # 相鄰兩個靜止時段：odom 位置幾乎沒變、朝向差很多 = 原地旋轉
    for e1, e2 in zip(ests, ests[1:]):
        dpos = math.hypot(e2[5]-e1[5], e2[6]-e1[6]); dth = math.degrees(wrap(e2[7]-e1[7]))
        if dpos < 0.03 and abs(dth) > 30 and min(e1[8], e2[8]) > 0.5:
            rows_all.append((bag, e1, e2, dpos, dth))
print(f"找到 {len(rows_all)} 次原地旋轉")
A = []; B = []
for bag, e1, e2, dpos, dth in rows_all:
    R1 = np.array([[math.cos(e1[4]), -math.sin(e1[4])], [math.sin(e1[4]), math.cos(e1[4])]])
    R2 = np.array([[math.cos(e2[4]), -math.sin(e2[4])], [math.sin(e2[4]), math.cos(e2[4])]])
    A.append(R2 - R1); B.append(np.array([e2[2]-e1[2], e2[3]-e1[3]]))
    print(f"  {os.path.basename(bag)}: 轉了 {dth:+.0f}°（odom 位置變 {dpos*100:.1f} cm），比對出的位置移動 {math.hypot(*B[-1])*100:.1f} cm，吻合度 {e1[8]:.2f}/{e2[8]:.2f}")
if A:
    A = np.vstack(A); B = np.concatenate(B)
    o, resid, *_ = np.linalg.lstsq(A, B, rcond=None)
    pred = A @ o; err = np.sqrt(np.mean((pred - B)**2))
    print(f"\n估計 lidar 在車子座標的位置：x = {o[0]*100:+.1f} cm（前正）, y = {o[1]*100:+.1f} cm（左正）  擬合殘差 {err*100:.1f} cm")
