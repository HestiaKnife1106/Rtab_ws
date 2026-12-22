#!/usr/bin/env python3
"""模擬 line_approach 控制器：差速車 + 指令延遲 + 速度平滑器的加減速限制。
用法：python3 sim_line_approach.py <path.py 的路徑>"""
import sys, math, importlib.util
spec = importlib.util.spec_from_file_location('pathmod', sys.argv[1]); pm = importlib.util.module_from_spec(spec); spec.loader.exec_module(pm)
DT = 0.05; DELAY = 0.4; ACC, DEC, WACC, WDEC = 0.3, 0.5, 0.6, 0.8
def run(ex, ey, eth, v0=0.0, backup=0.0, jump_at=None, jump=(0, 0), label=""):
    state = {'phase': 'backup' if backup > 0 else 'forward', 'backup_dist': backup}
    v = v0; w = 0.0; sv, sw = v0, 0.0   # sv/sw: 平滑器輸出
    q = [(v0, 0.0)] * int(DELAY / DT)
    t = 0.0; total_turn = 0.0; inplace = 0.0; jumped = False; done = False; maxlat = abs(ey)
    while t < 60:
        if jump_at is not None and not jumped and ex >= jump_at:
            ex += jump[0]; ey += jump[1]; jumped = True
        if not done:
            cv, cw, done = pm.line_approach_cmd(ex, ey, eth, state)
        else:
            cv, cw = 0.0, 0.0
        # 平滑器
        dv = cv - sv; lim = (ACC if abs(cv) > abs(sv) else DEC) * DT; sv += max(-lim, min(lim, dv))
        dw = cw - sw; lim = (WACC if abs(cw) > abs(sw) else WDEC) * DT; sw += max(-lim, min(lim, dw))
        q.append((sv, sw)); v, w = q.pop(0)
        ex += v * math.cos(eth) * DT; ey += v * math.sin(eth) * DT; eth += w * DT
        total_turn += abs(w) * DT
        if abs(v) < 0.02: inplace += abs(w) * DT
        t += DT
        if done and abs(v) < 1e-3 and abs(w) < 1e-3 and all(abs(a) < 1e-3 and abs(b) < 1e-3 for a, b in q): break
    print(f"{label:38s} {t:5.1f} s | 最後 前後 {ex*100:+5.1f} cm, 側向 {ey*100:+5.1f} cm, 朝向 {math.degrees(eth):+5.1f}° | 總轉向 {math.degrees(total_turn):4.0f}°, 原地轉 {math.degrees(inplace):3.0f}°")
run(-0.6, 0.00, 0.0, v0=0.25, label="正對目標，0.25 m/s 交棒")
run(-0.6, 0.06, math.radians(6), v0=0.25, label="側向 6 cm、車頭差 6°（像 B→C）")
run(-0.6, -0.10, math.radians(-5), v0=0.25, label="側向 -10 cm、車頭差 -5°")
run(-0.6, 0.15, 0.0, v0=0.25, label="側向 15 cm")
run(-0.6, 0.03, 0.0, v0=0.25, jump_at=-0.25, jump=(0.0, 0.05), label="剩 0.25 m 時修正，側向跳 5 cm")
run(-0.6, 0.03, 0.0, v0=0.25, jump_at=-0.25, jump=(0.05, 0.0), label="剩 0.25 m 時修正，前後跳 5 cm")
run(0.0, 0.06, 0.0, backup=0.35, label="停好後側向差 6 cm → 倒退重新進點")
run(-0.3, 0.0, math.radians(90), label="車頭差 90°（接手時歪掉）")
