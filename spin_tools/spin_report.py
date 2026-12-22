#!/usr/bin/env python3
"""分析 spintest 錄製檔：每次定位修正、每一段到點時的動作和最後誤差。

用法：python3 spin_report.py <bag 資料夾>
需要先 source /opt/ros/jazzy/setup.bash 和 rtab_ws/install/setup.bash。
位置都是「地圖座標」（AMCL 的 map→odom 加上 odom），不是實際量測值。
"""
import sys, math, bisect
from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions, StorageFilter
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

bag = sys.argv[1]
r = SequentialReader(); r.open(StorageOptions(uri=bag, storage_id='mcap'), ConverterOptions('cdr', 'cdr'))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
want = ['/odom', '/tf', '/plan', '/initialpose', '/cmd_vel_nav', '/cmd_vel']
r.set_filter(StorageFilter(topics=[w for w in want if w in types]))
yq = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
wrap = lambda a: math.atan2(math.sin(a), math.cos(a))
od, mo, plans, ips, nav, cmd = [], [], [], [], [], []
T0 = None
while r.has_next():
    tp, raw, t = r.read_next()
    if T0 is None: T0 = t
    ts = (t - T0) / 1e9
    m = deserialize_message(raw, get_message(types[tp]))
    if tp == '/odom':
        p = m.pose.pose; od.append((ts, p.position.x, p.position.y, yq(p.orientation), m.twist.twist.linear.x, m.twist.twist.angular.z))
    elif tp == '/tf':
        for tr in m.transforms:
            if tr.header.frame_id == 'map' and tr.child_frame_id == 'odom':
                mo.append((ts, tr.transform.translation.x, tr.transform.translation.y, yq(tr.transform.rotation)))
    elif tp == '/plan':
        if m.poses:
            g = m.poses[-1].pose; plans.append((ts, g.position.x, g.position.y, yq(g.orientation)))
    elif tp == '/initialpose':
        p = m.pose.pose; ips.append((ts, p.position.x, p.position.y, yq(p.orientation)))
    elif tp == '/cmd_vel_nav': nav.append((ts, m.linear.x, m.angular.z))
    elif tp == '/cmd_vel': cmd.append((ts, m.linear.x, m.angular.z))
odt = [o[0] for o in od]; mot = [x[0] for x in mo]
def odat(t): return od[max(bisect.bisect_right(odt, t) - 1, 0)]
def pmap(t):
    """車子在 map 的位置：當時最新的 map→odom ∘ odom→base_link。"""
    k = mo[max(bisect.bisect_right(mot, t) - 1, 0)]; o = odat(t)
    c, s = math.cos(k[3]), math.sin(k[3])
    return k[1] + c * o[1] - s * o[2], k[2] + s * o[1] + c * o[2], wrap(k[3] + o[3])

print(f"bag {bag}: {od[-1][0]:.0f} s, odom {len(od)}, map->odom {len(mo)}, plans {len(plans)}, initialpose {len(ips)}")
print("\n== 定位修正（/initialpose）")
for t, x, y, yw in ips:
    b = pmap(t - 0.15); o = odat(t); moving = abs(o[4]) > 0.01 or abs(o[5]) > 0.02
    print(f"  t={t:6.1f} {'移動中' if moving else '停著  '} v={o[4]:+.2f} | 修正 {math.hypot(x-b[0], y-b[1]):.3f} m, {math.degrees(wrap(yw-b[2])):+.1f}°")

# legs: 目標點換了就是新的一段
legs = []
for t, gx, gy, gyaw in plans:
    if not legs or math.hypot(gx - legs[-1][1], gy - legs[-1][2]) > 0.3:
        legs.append([t, gx, gy, gyaw])
print("\n== 每一段到點的情況")
for i, (t0, gx, gy, gyaw) in enumerate(legs):
    tn = legs[i + 1][0] if i + 1 < len(legs) else od[-1][0]
    seg = [o for o in od if t0 <= o[0] <= tn]
    # 進入 0.5 m 的時間
    ta = next((o[0] for o in seg[::5] if math.hypot(pmap(o[0])[0] - gx, pmap(o[0])[1] - gy) < 0.5), None)
    if ta is None:
        print(f"  段 {i+1} 目標 ({gx:.2f},{gy:.2f})：沒有進到 0.5 m 內"); continue
    # 到點後最長的靜止時間 = 量測時間
    arr = [o for o in seg if o[0] >= ta]; best = (0, None, None); s = None
    for o in arr:
        still = abs(o[4]) < 0.003 and abs(o[5]) < 0.01
        if still and s is None: s = o[0]
        if (not still or o is arr[-1]) and s is not None:
            if o[0] - s > best[0]: best = (o[0] - s, s, o[0])
            s = None
    ts_ = best[1] if best[1] else tn
    inplace = total = 0.0; stops = 0; was_moving = True
    for a, b in zip(arr, arr[1:]):
        if b[0] > ts_: break
        dy = abs(wrap(b[3] - a[3])); total += dy
        if abs(a[4]) < 0.02: inplace += dy
        mv = abs(a[4]) > 0.01 or abs(a[5]) > 0.03
        if was_moving and not mv: stops += 1
        was_moving = mv
    e = pmap((best[1] + best[2]) / 2) if best[1] else pmap(tn)
    # 沿目標朝向（前後）與側向誤差
    dx, dy = e[0] - gx, e[1] - gy
    fwd = math.cos(gyaw) * dx + math.sin(gyaw) * dy; left = -math.sin(gyaw) * dx + math.cos(gyaw) * dy
    vmean = sum(abs(o[4]) for o in seg if o[0] < ta) / max(1, len([o for o in seg if o[0] < ta]))
    print(f"  段 {i+1} 目標 ({gx:.2f},{gy:.2f}) 朝向 {math.degrees(gyaw):.0f}°: 0.5 m→停好 {ts_-ta:.1f} s，途中停頓 {stops} 次，"
          f"原地轉 {math.degrees(inplace):.0f}°（總轉向 {math.degrees(total):.0f}°）| 最後誤差 {math.hypot(dx,dy):.3f} m"
          f"（前後 {fwd:+.3f}、左右 {left:+.3f}），朝向誤差 {math.degrees(wrap(e[2]-gyaw)):+.1f}°")
