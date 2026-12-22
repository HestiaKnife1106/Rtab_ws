#!/usr/bin/env python3
"""模擬 drive_straight + odom 漂移 + AMCL 平順修正。真實車子每公尺車頭往左偏 DRIFT_DEG，odom 不知道；
AMCL 每 0.3 s 給一次位置（含雜訊），控制器用 odom + 平順套用的修正。用法：python3 sim_straight_drift.py <path.py>"""
import sys, math, random, importlib.util
spec = importlib.util.spec_from_file_location('pm', sys.argv[1]); pm = importlib.util.module_from_spec(spec); spec.loader.exec_module(pm)
DT, DELAY, ACC, DEC, WACC, WDEC = 0.05, 0.4, 0.3, 0.5, 0.6, 0.8
def run(L, drift_deg, noise_xy=0.02, noise_yaw=1.0, track=True, seed=1, label=""):
    random.seed(seed)
    # 真實位置（直線座標）與 odom
    tx, ty, tth = -L, 0.0, 0.0; ox, oy, oth = 0.0, 0.0, 0.0
    # 修正 = 真實 - odom（2D 剛體），用 (cx,cy,cth) 表示 map->odom
    def corr_true():
        cth = tth - oth; c, s = math.cos(cth), math.sin(cth)
        return tx - (c*ox - s*oy), ty - (s*ox + c*oy), cth
    cur = list(corr_true()); src = list(cur); tgt = list(cur); t0 = 0.0; dur = 0.0
    sv = sw = 0.0; q = [(0.0, 0.0)] * int(DELAY/DT); t = 0.0; last = -1; wz = []; maxlat = 0.0; corr_done = False
    while t < 120:
        # AMCL 讀數
        if track and t - last >= pm.STRAIGHT_AMCL_PERIOD and (dur <= 0 or t - t0 >= dur):
            last = t; ct = corr_true()
            src = list(cur); tgt = [ct[0]+random.gauss(0, noise_xy), ct[1]+random.gauss(0, noise_xy), ct[2]+math.radians(random.gauss(0, noise_yaw))]; t0 = t; dur = pm.STRAIGHT_AMCL_BLEND
        f = 1.0 if dur <= 0 else min(1.0, (t - t0)/dur)
        cur = [src[i] + f*(tgt[i]-src[i]) for i in range(3)]
        c, s = math.cos(cur[2]), math.sin(cur[2])
        ex, ey, eth = cur[0] + c*ox - s*oy, cur[1] + s*ox + c*oy, cur[2] + oth
        rem = -ex
        if rem <= pm.STRAIGHT_STOP_DIST: cv, cw, stop = 0.0, 0.0, True
        else: cv, cw = pm.straight_cmd(ex, ey, eth, rem, pm.STRAIGHT_MIN_LOOKAHEAD + pm.STRAIGHT_LOOKAHEAD_GAIN*rem); stop = False
        dv = cv - sv; l = (ACC if abs(cv) > abs(sv) else DEC)*DT; sv += max(-l, min(l, dv))
        dw = cw - sw; l = (WACC if abs(cw) > abs(sw) else WDEC)*DT; sw += max(-l, min(l, dw))
        q.append((sv, sw)); v, w = q.pop(0)
        # 真實運動有漂移，odom 沒有
        tx += v*math.cos(tth)*DT; ty += v*math.sin(tth)*DT; tth += (w + math.radians(drift_deg)*v)*DT
        ox += v*math.cos(oth)*DT; oy += v*math.sin(oth)*DT; oth += w*DT
        t += DT; wz.append(w); maxlat = max(maxlat, abs(ty))
        if stop and abs(v) < 1e-3 and all(abs(a) < 1e-3 for a, _ in q): break
    flips = sum(1 for a, b in zip(wz, wz[1:]) if a*b < 0 and abs(b) > 0.03)
    print(f"{label:40s} 真實到點 前後 {tx*100:+5.1f} cm, 側向 {ty*100:+5.1f} cm, 車頭 {math.degrees(tth):+5.1f}° | 途中最大側偏 {maxlat*100:4.1f} cm | 最大角速度 {max(abs(x) for x in wz):.2f}, 換向 {flips} 次")
run(5.5, 2.0, track=False, label="B→C 5.5 m，漂移 2°/m，只用 odom（spin_test24）")
for sd in (1, 2, 3):
    run(5.5, 2.0, seed=sd, label=f"B→C 5.5 m，漂移 2°/m，跟 AMCL（雜訊 seed {sd}）")
run(5.5, 2.0, noise_xy=0.04, noise_yaw=2.0, label="B→C，AMCL 雜訊加倍 (4 cm, 2°)")
run(1.7, 4.0, label="A→B 1.7 m，漂移 4°/m，跟 AMCL")
