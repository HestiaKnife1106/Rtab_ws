#!/usr/bin/env python3
"""模擬 demo 直線行駛（straight_cmd）：差速車 + 0.4 s 延遲 + 平滑器加減速限制 + 途中修正慢慢套用。
用法：python3 sim_straight.py <path.py>"""
import sys, math, importlib.util
spec = importlib.util.spec_from_file_location('pm', sys.argv[1]); pm = importlib.util.module_from_spec(spec); spec.loader.exec_module(pm)
DT, DELAY, ACC, DEC, WACC, WDEC = 0.05, 0.4, 0.3, 0.5, 0.6, 0.8
def run(length, ey0, eth0_deg, corr=(0.0, 0.0, 0.0), label=""):
    ex, ey, eth = -length, ey0, math.radians(eth0_deg)
    sv = sw = 0.0; q = [(0.0, 0.0)] * int(DELAY / DT); t = 0.0
    corr_t = None; applied = 0.0; wz_hist = []; eth_hist = []; maxlat = 0.0
    while t < 120:
        rem = -ex
        if corr_t is None and rem <= pm.STRAIGHT_CORR_DIST: corr_t = t
        if corr_t is not None:
            f = min(1.0, (t - corr_t) / pm.STRAIGHT_BLEND_S); d = f - applied; applied = f
            ex += corr[0] * d; ey += corr[1] * d; eth += math.radians(corr[2]) * d   # 估計值慢慢移到修正後的位置
        rem = -ex
        if rem <= pm.STRAIGHT_STOP_DIST: cv, cw, stop = 0.0, 0.0, True
        else: cv, cw = pm.straight_cmd(ex, ey, eth, rem, rem + pm.STRAIGHT_LOOKAHEAD); stop = False
        dv = cv - sv; l = (ACC if abs(cv) > abs(sv) else DEC) * DT; sv += max(-l, min(l, dv))
        dw = cw - sw; l = (WACC if abs(cw) > abs(sw) else WDEC) * DT; sw += max(-l, min(l, dw))
        q.append((sv, sw)); v, w = q.pop(0)
        ex += v * math.cos(eth) * DT; ey += v * math.sin(eth) * DT; eth += w * DT; t += DT
        wz_hist.append(w); eth_hist.append(math.degrees(eth)); maxlat = max(maxlat, abs(ey))
        if stop and abs(v) < 1e-3 and all(abs(a) < 1e-3 for a, _ in q): break
    flips = sum(1 for a, b in zip(wz_hist, wz_hist[1:]) if a * b < 0 and abs(b) > 0.02)
    # 抓擺動：車頭角度的最大值與最小值
    print(f"{label:34s} {t:5.1f} s | 到點 前後 {ex*100:+5.1f} cm, 側向 {ey*100:+5.1f} cm, 車頭差 {math.degrees(eth):+5.1f}° "
          f"| 最大角速度 {max(abs(x) for x in wz_hist):.2f}, 左右換向 {flips} 次, 途中最大側偏 {maxlat*100:.1f} cm")
run(5.2, 0.0, 0.0, label="B→C 正對直線")
run(5.2, 0.0, 6.0, label="B→C 車頭偏 6°（出發）")
run(5.2, 0.0, 0.0, corr=(0.0, 0.08, 0.0), label="途中修正 側向 8 cm")
run(5.2, 0.0, 0.0, corr=(0.0, 0.05, 3.0), label="途中修正 側向 5 cm + 3°")
run(5.2, 0.0, 0.0, corr=(0.06, 0.0, 0.0), label="途中修正 前後 6 cm")
run(1.4, 0.0, 4.0, corr=(0.0, -0.05, -2.0), label="A→B 短段 + 修正")
