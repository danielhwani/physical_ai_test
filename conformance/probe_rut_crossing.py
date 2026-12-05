"""자국 건너기 시험대 (보행기 개선용, README "보행기가 자국을 넘게"). mj_ros 환경:

    python conformance/probe_rut_crossing.py                       # 기본 조건 묶음, 프로세스 2개
    python conformance/probe_rut_crossing.py --depth 0.05 --vx 0.35 --angle 90 --t0 1.00 1.04 1.08 --detail
      --set KEY=VALUE   시나리오 값 바꾸기 (예: controller.perception.foothold.max_shift=0.1), 보행기 고친 것을 비교할 때

차 없이 평지에 상자 모양 (평평한 바닥, 가파른 벽) 자국 네 줄을 둔다 (two_cars_cross의 y = 0과 같은 1.6 m 간격: x 2.2, 3.8, 5.4, 7.0 m 중심, 폭 25 cm).
지형 인지 (front_lidar)를 켜고 lockstep으로 건넌다 (같은 조건이면 같은 결과, 실시간보다 빠르다).
바꾸는 것: 자국 깊이, 전진 명령, 자국 각도 (로봇 진행 방향과 자국 선의 각도, 90°가 직각), 출발 시각 t0 (걸음 위상과 자국에 닿는 순간이 달라진다).
결과: 건넘 (x 8 m를 지남), 넘어짐 (시각, x), 멈춤 (3초 동안 5 cm도 못 감).
--detail: 조건마다 넘어지기 전 3초 동안 다리별 접지, 발 높이, 발이 자국 벽 근처인지를 기록해 출력한다.
"""
import argparse
import contextlib
import io
import itertools
import json
import multiprocessing as mp
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

RUT_X = (2.2, 3.8, 5.4, 7.0)
WIDTH = 0.25
GOAL_X = 8.0


def scenario(depth, vx, angle_deg, t0, sets=()):
    from sim.runner import apply_overrides
    a = np.radians(angle_deg)
    d = np.array([np.cos(a), np.sin(a)])                # 자국 선 방향 (90°면 y축)
    patches = [{"kind": "rut", "start": [float(x - 6 * d[0]), float(-6 * d[1])], "end": [float(x + 6 * d[0]), float(6 * d[1])],
                "width": WIDTH, "depth": depth, "profile": "box"} for x in RUT_X]
    dur = t0 + (GOAL_X + 1.0) / vx + 6.0
    scn = {"name": "probe_rut_crossing", "duration": round(dur, 2), "seed": 2,
           "terrain": {"size": [12.0, 8.0], "window": [4.0, 4.0], "resolution": 0.05, "z_range": [-0.3, 0.4], "patches": patches},
           "controller": {"type": "trot", "period": 0.36, "swing_height": 0.08, "stand_height": 0.27,
                          "velocity_feedback": 2.0, "velocity_integral": 2.0, "velocity_cap": 1.5,   # 지형 인지 기본값. 끄기: --set controller.velocity_cap=0
                          "perception": {"sensor": "front_lidar", "foothold": None}},   # foothold: None이면 --set으로 새 키를 넣을 수 있다
           "events": [{"t": t0, "action": "set_command", "vx": vx, "yaw_rate": 0.0}]}
    return apply_overrides(scn, list(sets))


def rut_dist(x, y, angle_deg):
    """점 (x, y)에서 가장 가까운 자국 중심선까지의 거리 (자국 선에 수직, m)."""
    a = np.radians(angle_deg)
    n = np.array([np.sin(a), -np.cos(a)])               # 자국 선의 법선
    return min(abs((x - rx) * n[0] + y * n[1]) for rx in RUT_X)


def run_one(args):
    depth, vx, angle, t0, sets, detail = args
    from sim.runner import Simulation
    sim = Simulation(scenario(depth, vx, angle, t0, sets))
    d = sim.data
    hist, trace = [], []
    out = {"depth": depth, "vx": vx, "angle": angle, "t0": t0, "result": "timeout"}
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            while d.time < sim.scn["duration"]:
                _, _, roll, pitch = sim.step_control(verbose=False)
                x = float(d.qpos[0])
                hist.append((d.time, x))
                if detail:
                    feet = d.geom_xpos[sim.foot_ids]
                    trace.append([round(d.time, 2), round(x, 3), round(float(np.degrees(pitch)), 1)]
                                 + [int(c) for c in sim.foot_contacts()]
                                 + [round(float(f[2]), 3) for f in feet]
                                 + [round(rut_dist(f[0], f[1], angle) - WIDTH / 2, 3) for f in feet])
                if sim.fallen(roll, pitch):
                    out.update(result="fell", t=round(d.time, 2), x=round(x, 2))
                    break
                if x >= GOAL_X:
                    out.update(result="crossed", t=round(d.time, 2))
                    break
                k = len(hist) - 1
                j = int(np.searchsorted([h[0] for h in hist[-200:]], d.time - 3.0))
                if d.time > t0 + 3.0 and hist[-1][1] - hist[-200:][j][1] < 0.05:
                    out.update(result="stuck", t=round(d.time, 2), x=round(x, 2))
                    break
    finally:
        sim.close()
    if detail:
        t_end = hist[-1][0]
        out["trace"] = [r for r in trace if r[0] >= t_end - 3.0][::5]
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--depth", type=float, nargs="+", default=[0.03, 0.05])
    ap.add_argument("--vx", type=float, nargs="+", default=[0.25, 0.35])
    ap.add_argument("--angle", type=float, nargs="+", default=[90.0, 75.0])
    ap.add_argument("--t0", type=float, nargs="+", default=[1.00, 1.06, 1.12, 1.18, 1.24, 1.30])
    ap.add_argument("--set", action="append", default=[])
    ap.add_argument("--workers", type=int, default=2)            # 이 PC (7.7 GB, 스왑 없음): 3개와 chrome이 겹친 날 컴퓨터가 꺼졌다 (원인 미확인)
    ap.add_argument("--detail", action="store_true")
    ap.add_argument("--out", help="결과 파일 (한 줄에 실행 하나, JSON. 있으면 덧붙인다)")
    a = ap.parse_args()
    jobs = [(dp, vx, an, t0, tuple(a.set), a.detail) for dp, vx, an, t0 in itertools.product(a.depth, a.vx, a.angle, a.t0)]
    res = []
    out = Path(a.out) if a.out else None
    with mp.get_context("spawn").Pool(a.workers) as pool:       # 끝나는 대로 결과를 한 줄씩 덧붙인다 (중간에 꺼져도 남는다)
        for r in pool.imap_unordered(run_one, jobs):
            res.append(r)
            if out:
                with out.open("a") as f:
                    f.write(json.dumps(r) + "\n")
    order = {j[:4]: k for k, j in enumerate(jobs)}
    res.sort(key=lambda r: order[(r["depth"], r["vx"], r["angle"], r["t0"])])
    print(f"{'깊이':>5} {'속도':>5} {'각도':>4} | 건넘 / 실행  (넘어짐 x, 멈춤 x)")
    for (dp, vx, an), grp in itertools.groupby(res, key=lambda r: (r["depth"], r["vx"], r["angle"])):
        grp = list(grp)
        ok = sum(r["result"] == "crossed" for r in grp)
        bad = [f"{r['result'][0]}{r.get('x', '')}@t0={r['t0']}" for r in grp if r["result"] != "crossed"]
        print(f"{dp:5.2f} {vx:5.2f} {an:4.0f} | {ok} / {len(grp)}  {' '.join(bad)}")
    total = sum(r["result"] == "crossed" for r in res)
    print(f"합계 {total} / {len(res)}")
    if a.detail:
        for r in res:
            if r["result"] != "crossed":
                print(f"\n== {r['result']} 깊이 {r['depth']} 속도 {r['vx']} 각도 {r['angle']} t0 {r['t0']} (t {r.get('t')}, x {r.get('x')})")
                print("  t      x    pitch | 접지 FL FR RL RR | 발 높이 FL FR RL RR | 자국 벽까지 (음수면 자국 안) FL FR RL RR")
                for row in r["trace"]:
                    print("  " + " ".join(str(v) for v in row))


if __name__ == "__main__":
    main()
