#!/usr/bin/env python3
"""檢查「移動中的 scan 比對」準不準。
做法：每一段到點、停好後的最後一次定位修正當作標準答案（map→odom），往前推 12 秒內的每一幀 scan
各自比對一次，看比對結果跟標準答案差多少，以及誤差跟車速、角速度的關係（= scan 時間戳的延遲）。
用法：python3 moving_match_check.py <bag> <map.yaml> <path.py>"""
import sys, math, bisect, numpy as np, yaml, importlib.util
from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions, StorageFilter
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.ndimage import distance_transform_edt
from PIL import Image
bag, mapyaml, pth = sys.argv[1:4]
spec = importlib.util.spec_from_file_location('pathmod', pth); pm = importlib.util.module_from_spec(spec); spec.loader.exec_module(pm)
my = yaml.safe_load(open(mapyaml)); img = np.flipud(np.array(Image.open(mapyaml.replace('.yaml', '.pgm'))))
occ = ((255 - img.astype(float)) / 255.0) > my['occupied_thresh']
res = my['resolution']; ox, oy = my['origin'][:2]; dist = distance_transform_edt(~occ) * res
r = SequentialReader(); r.open(StorageOptions(uri=bag, storage_id='mcap'), ConverterOptions('cdr', 'cdr'))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
r.set_filter(StorageFilter(topics=['/odom', '/velodyne_scan', '/initialpose']))
yq = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)); wrap = lambda a: math.atan2(math.sin(a), math.cos(a))
st = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9
od, scans, ips = [], [], []
while r.has_next():
    tp, raw, t = r.read_next(); m = deserialize_message(raw, get_message(types[tp]))
    if tp == '/odom':
        p = m.pose.pose; od.append((st(m.header), p.position.x, p.position.y, yq(p.orientation), m.twist.twist.linear.x, m.twist.twist.angular.z, t / 1e9))
    elif tp == '/velodyne_scan': scans.append((st(m.header), m, t / 1e9))
    else:
        p = m.pose.pose; ips.append((st(m.header), p.position.x, p.position.y, yq(p.orientation), t / 1e9))
odt = [o[0] for o in od]
def odom_at(t):
    i = bisect.bisect_right(odt, t)
    if i <= 0: return od[0][1:6]
    if i >= len(od): return od[-1][1:6]
    a, b = od[i - 1], od[i]; f = (t - a[0]) / max(b[0] - a[0], 1e-6)
    return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), wrap(a[3] + f * wrap(b[3] - a[3])), a[4], a[5])
print("odom stamp vs receive lag: %.3f s | scan stamp vs receive lag: %.3f s" % (np.median([o[6] - o[0] for o in od]), np.median([s[2] - s[0] for s in scans])))
# 標準答案：停著時的 initialpose（車速 0）→ map→odom
truth = []
for t, x, y, yw, rt in ips:
    o = odom_at(t)
    if abs(o[3]) > 0.005 or abs(o[4]) > 0.01: continue
    th = wrap(yw - o[2]); c, s = math.cos(th), math.sin(th)
    truth.append((t, x - (c * o[0] - s * o[1]), y - (s * o[0] + c * o[1]), th))
SY = 6.28; rows = []
for tt, mx, my_, mth in truth:
    for ts, m, _ in scans:
        if not (tt - 12.0 <= ts <= tt - 0.5): continue
        o = odom_at(ts)
        if abs(o[3]) < 0.03 and abs(o[4]) < 0.03: continue        # 只看移動中的
        c, s = math.cos(mth), math.sin(mth)
        x = mx + c * o[0] - s * o[1]; y = my_ + s * o[0] + c * o[1]; yaw = wrap(mth + o[2])
        a = m.angle_min + np.arange(len(m.ranges)) * m.angle_increment; rr = np.asarray(m.ranges, float)
        ok = np.isfinite(rr) & (rr >= 0.45) & (rr <= 8.0)
        lx, ly = rr[ok] * np.cos(a[ok]), rr[ok] * np.sin(a[ok])
        P = np.c_[math.cos(SY) * lx - math.sin(SY) * ly, math.sin(SY) * lx + math.cos(SY) * ly]
        if len(P) < 100: continue
        P = P[np.linspace(0, len(P) - 1, min(700, len(P))).astype(int)]
        bx, by, byaw, base, best = pm.match_scan_to_map(dist, ox, oy, res, P, x, y, yaw, sigma=0.05, span=0.16, step=0.02)
        dx, dy = bx - x, by - y
        rows.append((o[3], o[4], math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy, math.degrees(wrap(byaw - yaw)), best))
R = np.array(rows); print("moving scans matched:", len(R))
v, w, fwd, left, dyaw = R[:, 0], R[:, 1], R[:, 2], R[:, 3], R[:, 4]
for name, sel in [("直線前進 (v>0.15, |w|<0.05)", (v > 0.15) & (np.abs(w) < 0.05)), ("慢速直線 (0.03<v<0.15, |w|<0.05)", (v > 0.03) & (v <= 0.15) & (np.abs(w) < 0.05)), ("轉彎中 (|w|>0.15)", np.abs(w) > 0.15)]:
    if sel.sum() < 5: print(f"  {name}: 樣本太少 ({sel.sum()})"); continue
    print(f"  {name}: n={sel.sum()} | 前後誤差 平均 {fwd[sel].mean()*100:+.1f} cm ±{fwd[sel].std()*100:.1f} | 左右誤差 平均 {left[sel].mean()*100:+.1f} cm ±{left[sel].std()*100:.1f} | 角度誤差 平均 {dyaw[sel].mean():+.1f}° ±{dyaw[sel].std():.1f}")
# 延遲估計：前後誤差 ≈ k·v，角度誤差 ≈ k·w
kv = np.sum(fwd * v) / np.sum(v * v); kw = np.sum(np.radians(dyaw) * w) / np.sum(w * w)
print(f"  擬合：前後誤差 ≈ {kv:+.3f} s × 車速；角度誤差 ≈ {kw:+.3f} s × 角速度")
fres = fwd - kv * v; yres = dyaw - math.degrees(kw) * w
print(f"  補償延遲後剩下的誤差：前後 ±{fres.std()*100:.1f} cm，左右 ±{left.std()*100:.1f} cm，角度 ±{yres.std():.1f}°")
