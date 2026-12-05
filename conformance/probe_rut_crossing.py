"""자국 건너기 시험대 (보행기 개선용, README "보행기가 자국을 넘게"). mj_ros 환경:

    python conformance/probe_rut_crossing.py                       # 기본 조건 묶음, 프로세스 2개
    python conformance/probe_rut_crossing.py --depth 0.05 --vx 0.35 --angle 90 --t0 1.00 1.04 1.08 --detail
      --set KEY=VALUE   시나리오 값 바꾸기 (예: controller.perception.foothold.max_shift=0.1), 보행기 고친 것을 비교할 때

차 없이 평지에 상자 모양 (평평한 바닥, 가파른 벽) 자국 네 줄을 둔다 (two_cars_cross의 y = 0과 같은 1.6 m 간격: x 2.2, 3.8, 5.4, 7.0 m 중심, 폭 25 cm).
지형 인지 (front_lidar)를 켜고 lockstep으로 건넌다 (같은 조건이면 같은 결과, 실시간보다 빠르다).
바꾸는 것: 자국 깊이, 전진 명령, 자국 각도 (로봇 진행 방향과 자국 선의 각도, 90°가 직각), 출발 시각 t0 (걸음 위상과 자국에 닿는 순간이 달라진다).
결과: 건넘 (x 8 m를 지남), 넘어짐 (시각, x), 멈춤 (가장 멀리 간 x가 STUCK_S초 동안 5 cm도 늘지 않음. 멈춤 복구의 뒷걸음과
다시 시도 (최대 3번)를 기다린다). 멈춤 복구가 멈춤을 알아챈 횟수 / 극복한 횟수도 기록한다 (n_stuck, n_cleared).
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
from control.stuck_recovery import DEFAULTS as UNSTUCK  # noqa: E402

RUT_X = (2.2, 3.8, 5.4, 7.0)
WIDTH = 0.25
GOAL_X = 8.0
STUCK_S = 15.0


def scenario(depth, vx, angle_deg, t0, sets=()):
    from sim.runner import apply_overrides
    a = np.radians(angle_deg)
    d = np.array([np.cos(a), np.sin(a)])                # 자국 선 방향 (90°면 y축)
    patches = [{"kind": "rut", "start": [float(x - 6 * d[0]), float(-6 * d[1])], "end": [float(x + 6 * d[0]), float(6 * d[1])],
                "width": WIDTH, "depth": depth, "profile": "box"} for x in RUT_X]
    dur = t0 + (GOAL_X + 1.0) / vx + 6.0 + STUCK_S
    scn = {"name": "probe_rut_crossing", "duration": round(dur, 2), "seed": 2,
           "terrain": {"size": [12.0, 8.0], "window": [4.0, 4.0], "resolution": 0.05, "z_range": [-0.3, 0.4], "patches": patches},
           "controller": {"type": "trot", "period": 0.36, "swing_height": 0.08, "stand_height": 0.27,
                          "velocity_feedback": 2.0, "velocity_integral": 2.0, "velocity_cap": 1.5,   # 지형 인지 기본값. 끄기: --set controller.velocity_cap=0
                          "perception": {"sensor": "front_lidar", "foothold": None,    # foothold: None이면 --set으로 새 키를 넣을 수 있다
                                         "stuck_recovery": dict(UNSTUCK)}},             # 끄기: --set controller.perception.stuck_recovery=false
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
    best_x, best_t = -1e9, 0.0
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
                if x > best_x + 0.05 or d.time < t0:
                    best_x, best_t = max(x, best_x), d.time
                if d.time > t0 + STUCK_S and d.time - best_t > STUCK_S:
                    out.update(result="stuck", t=round(d.time, 2), x=round(x, 2))
                    break
    finally:
        un = getattr(getattr(sim.controller, "ctrl", None), "unstuck", None)
        if un is not None:
            out.update(n_stuck=un.stucks, n_cleared=un.cleared)
        sim.close()
    if detail:
        t_end = hist[-1][0]
        out["trace"] = [r for r in trace if r[0] >= t_end - 3.0][::5]
    return out


def mem_available_mb():
    for line in Path("/proc/meminfo").read_text().splitlines():
        if line.startswith("MemAvailable:"):
            return int(line.split()[1]) // 1024
    return 1 << 30


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--depth", type=float, nargs="+", default=[0.03, 0.05])
    ap.add_argument("--vx", type=float, nargs="+", default=[0.25, 0.35])
    ap.add_argument("--angle", type=float, nargs="+", default=[90.0, 75.0])
    ap.add_argument("--t0", type=float, nargs="+", default=[1.00, 1.06, 1.12, 1.18, 1.24, 1.30])
    ap.add_argument("--set", action="append", default=[])
    # 이 PC (7.7 GB, 스왑 없음)는 긴 비교 중 두 번 멈췄다 (3개 + chrome, 2개로 88번째 실행 뒤. 원인 미확인, 실행 하나는 약 0.6 GB)
    ap.add_argument("--workers", type=int, default=2)
    ap.add_argument("--min-mem-mb", type=int, default=1000, help="여유 메모리가 이보다 적으면 남은 실행을 멈춘다 (결과는 남는다)")
    ap.add_argument("--detail", action="store_true")
    ap.add_argument("--out", help="결과 파일 (한 줄에 실행 하나, JSON). 있으면 이미 끝난 조건은 건너뛰고 이어서 덧붙인다 (같은 --set으로)")
    a = ap.parse_args()
    jobs = [(dp, vx, an, t0, tuple(a.set), a.detail) for dp, vx, an, t0 in itertools.product(a.depth, a.vx, a.angle, a.t0)]
    order = {j[:4]: k for k, j in enumerate(jobs)}
    res = []
    out = Path(a.out) if a.out else None
    if out and out.exists():                                    # 이어 돌리기
        res = [r for r in map(json.loads, out.read_text().splitlines()) if (r["depth"], r["vx"], r["angle"], r["t0"]) in order]
        done = {(r["depth"], r["vx"], r["angle"], r["t0"]) for r in res}
        jobs = [j for j in jobs if j[:4] not in done]
        print(f"{out}: {len(res)}개는 이미 끝남, {len(jobs)}개 남음", flush=True)
    stopped = False
    # 실행마다 새 프로세스 (maxtasksperchild=1: 메모리가 쌓이지 않게), 끝나는 대로 결과를 한 줄씩 덧붙인다 (중간에 꺼져도 남는다)
    with mp.get_context("spawn").Pool(a.workers, maxtasksperchild=1) as pool:
        pending = [pool.apply_async(run_one, (j,)) for j in jobs]
        while pending:
            for p in [p for p in pending if p.ready()]:
                pending.remove(p)
                r = p.get()
                res.append(r)
                if out:
                    with out.open("a") as f:
                        f.write(json.dumps(r) + "\n")
            avail = mem_available_mb()
            if avail < a.min_mem_mb:
                print(f"여유 메모리 {avail} MB < {a.min_mem_mb} MB: 남은 {len(pending)}개를 멈춘다 (--out으로 이어 돌릴 수 있다)", flush=True)
                pool.terminate()
                stopped = True
                break
            if pending:
                pending[0].wait(1.0)
    if stopped:
        print("(일부 결과)")
    res.sort(key=lambda r: order[(r["depth"], r["vx"], r["angle"], r["t0"])])
    print(f"{'깊이':>5} {'속도':>5} {'각도':>4} | 건넘 / 실행  (넘어짐 x, 멈춤 x)")
    for (dp, vx, an), grp in itertools.groupby(res, key=lambda r: (r["depth"], r["vx"], r["angle"])):
        grp = list(grp)
        ok = sum(r["result"] == "crossed" for r in grp)
        bad = [f"{r['result'][0]}{r.get('x', '')}@t0={r['t0']}" for r in grp if r["result"] != "crossed"]
        print(f"{dp:5.2f} {vx:5.2f} {an:4.0f} | {ok} / {len(grp)}  {' '.join(bad)}")
    total = sum(r["result"] == "crossed" for r in res)
    print(f"합계 {total} / {len(res)}  (멈춤 복구: 알아챔 {sum(r.get('n_stuck', 0) for r in res)}, "
          f"극복 {sum(r.get('n_cleared', 0) for r in res)})")
    if a.detail:
        for r in res:
            if r["result"] != "crossed":
                print(f"\n== {r['result']} 깊이 {r['depth']} 속도 {r['vx']} 각도 {r['angle']} t0 {r['t0']} (t {r.get('t')}, x {r.get('x')})")
                print("  t      x    pitch | 접지 FL FR RL RR | 발 높이 FL FR RL RR | 자국 벽까지 (음수면 자국 안) FL FR RL RR")
                for row in r["trace"]:
                    print("  " + " ".join(str(v) for v in row))


if __name__ == "__main__":
    main()
