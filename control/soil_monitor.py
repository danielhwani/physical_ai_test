"""무른 흙 알아채기 (알고리즘 쪽): 발이 흙 표면 아래로 얼마나 빠졌나를 재서, 깊으면 "무른 흙" 경고를 낸다 (운용자가 설피를 신긴다).

입력은 로봇이 아는 값뿐이다: 센서 좌표 점군 (측정), 장착 위치 (로봇 명세), IMU 자세, 다리 관절로 계산한 디딘 발 접촉점.
흙 종류나 실제 침하는 모른다. 높이 추정 (odom z)은 쓰지 않는다 (무른 흙에서 틀어지기 쉬워서).
  - 흙 표면: 최신 스캔에서 몸통 앞 [x0, x1] m, 좌우 ±half_width m 안 땅 점의 높이 (몸통 기준, 수평으로 돌린 좌표) 중앙값.
    점이 min_points개 넘고 높이 범위 (10~90 %)가 max_spread 안일 때만 쓴다 (요철, 자국, 턱에서는 재지 않는다).
  - 발바닥: 디딘 발 접촉점의 몸통 기준 높이 평균 (다리 기구학, 추정기의 rel_z).
  - 빠진 깊이 = 흙 표면 - 발바닥 - offset - 지도에 보이는 패임. offset: 단단한 땅에서 잰 치우침 (접촉점이 LiDAR 땅보다 10 mm 낮다).
    패임 (depression): 그 발 자리의 LiDAR 지도 높이가 발 둘레 (0.25~0.4 m) 지도 높이보다 낮은 만큼 (바퀴 자국 안에 디딘 발).
    자국은 지도에 보이고 무른 흙은 안 보이므로, 이걸 빼면 자국을 무른 흙으로 잘못 알지 않는다 (field_soft: 차 흙 1.4 cm + 자국
    3 cm로 잘못된 경고가 나 그 자리에 40초 서 있었다). 이웃 칸끼리 비교해 높이 추정이 조금 틀어져도 차이는 맞다 (control/node.py).
  - window 초 동안의 값 중앙값이 on을 넘으면 경고 켜짐, off 아래로 내려가면 꺼짐 (켜고 끄는 기준을 달리해 깜빡이지 않게).
  - 멈춰 서기 (hold, 기본 켬): 경고가 켜지면 서서 기다린다 (맨발로 깊은 진흙을 버둥대며 걸으면 작은 시간 차이가 커져 넘어졌다,
    README "설피"). 운용자가 대응하고 (설피 신기 등) 이동 명령을 다시 보내면 걷는다. 그 뒤 grace_s 동안은 경고가 켜져 있어도
    멈추지 않는다 (깊은 구멍에서 걸어 나올 시간). 그 뒤에도 경고가 켜져 있고 빠진 깊이가 trend_s 동안 trend_drop만큼 줄지 않으면
    다시 멈춘다 (설피 없이 가라고 한 경우). 설피를 신고 구멍에서 나오는 중이면 깊이가 줄어 멈추지 않는다 (서 있던 6초 동안 9 cm까지
    빠지면 5초로는 다 못 나와 설피를 신겼는데도 다시 멈췄다).
    로봇은 설피를 신었는지 모른다: 운용자의 새 명령을 "확인했다, 가라"로 받는다. 서 있는 동안 경고가 스스로 꺼지면 (덜 빠짐)
    저절로 다시 걷는다 (go_clear). 맨발이면 서 있는 동안 더 빠져 꺼지지 않는다.
걸을 때 앞쪽 땅은 아직 안 밟은 흙이고 발은 이미 빠진 흙이라 그 차가 침하다. 서 있을 때도 같다.
MuJoCo, 시뮬레이터를 import하지 않는다.
"""
from collections import deque

import numpy as np

DEFAULTS = {"x0": 0.35, "x1": 0.8, "half_width": 0.25, "min_points": 15, "max_spread": 0.025, "offset": 0.010,
            "window": 2.0, "on": 0.03, "off": 0.02, "scan_age": 0.15, "hold": True, "grace_s": 5.0,
            "trend_s": 2.0, "trend_drop": 0.005}


class SoilMonitor:
    def __init__(self, cfg, R_mount, p_mount):
        c = dict(DEFAULTS, **(cfg if isinstance(cfg, dict) else {}))
        self.hold_on = bool(c.pop("hold"))
        self.c = {k: float(v) for k, v in c.items()}
        self.R_mount, self.p_mount = R_mount, p_mount
        self.reset()

    def reset(self):
        self.ground = None             # (스캔 시각, 흙 표면 높이: 몸통 기준, 수평 좌표)
        self.samples = deque()         # (시각, 빠진 깊이)
        self.sink = None               # window 중앙값 (m)
        self.alert = False
        self.events = []               # (시각, "soft" | "clear", 빠진 깊이 cm)
        self.sink_max = 0.0
        self.sink_sum, self.sink_n = 0.0, 0
        self.holding = False           # 멈춰 서 있나
        self.hold_seq = None           # 멈출 때의 운용자 명령 횟수 (바뀌면 다시 걷는다)
        self.grace_until = -1.0        # 이 시각까지는 다시 멈추지 않는다
        self.holds, self.hold_s = 0, 0.0
        self.hold_events = []          # (시각, "hold" | "go", 빠진 깊이 cm)
        self.sink_hist = deque()       # (시각, window 중앙값): 줄어드는 중인지

    def add_scan(self, ts, points, R_base):
        """센서 좌표 점군 (N, 3) + 스캔 시각의 추정 자세 (방향만 쓴다: IMU 자세)."""
        c = self.c
        pts = np.asarray(points, dtype=float)
        body = pts @ self.R_mount.T + self.p_mount
        yaw = np.arctan2(R_base[1, 0], R_base[0, 0])
        cy, sy = np.cos(-yaw), np.sin(-yaw)
        level = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]]) @ R_base   # 몸통 -> 수평 (요는 뺌)
        lv = body @ level.T
        sel = lv[(lv[:, 0] > c["x0"]) & (lv[:, 0] < c["x1"]) & (np.abs(lv[:, 1]) < c["half_width"])]
        if len(sel) < c["min_points"]:
            return
        z = sel[:, 2]
        lo, hi = np.percentile(z, [10, 90])
        if hi - lo > c["max_spread"]:
            return
        self.ground = (ts, float(np.median(z)))

    def update(self, t, contact_rel_z, depression=None):
        """제어 주기마다. contact_rel_z: 디딘 발의 접촉점 높이 (몸통 기준, 월드 방향) {발: 값}.
        depression: 발마다 지도에 보이는 패임 (앞쪽 땅 지도 높이 - 그 발 자리 지도 높이, 0 이상, m). 반환: 경고 중이면 True."""
        c = self.c
        dep = depression or {}
        if self.ground is not None and t - self.ground[0] <= c["scan_age"] and len(contact_rel_z) >= 2:
            sink = self.ground[1] - float(np.mean([rz + dep.get(i, 0.0) for i, rz in contact_rel_z.items()])) - c["offset"]
            self.samples.append((t, sink))
        while self.samples and self.samples[0][0] < t - c["window"]:
            self.samples.popleft()
        if len(self.samples) >= 5:
            self.sink = float(np.median([s for _, s in self.samples]))
            self.sink_hist.append((t, self.sink))
            while self.sink_hist and self.sink_hist[0][0] < t - 2 * c["trend_s"]:
                self.sink_hist.popleft()
            self.sink_max = max(self.sink_max, self.sink)
            self.sink_sum += self.sink
            self.sink_n += 1
            if not self.alert and self.sink > c["on"]:
                self.alert = True
                self.events.append((round(t, 2), "soft", round(self.sink * 100, 1)))
            elif self.alert and self.sink < c["off"]:
                self.alert = False
                self.events.append((round(t, 2), "clear", round(self.sink * 100, 1)))
        return self.alert

    def hold(self, t, dt, op_seq):
        """이번 제어 주기에 서서 기다려야 하면 True. op_seq: 지금까지 받은 운용자 이동 명령 횟수."""
        if not self.hold_on:
            return False
        cm = None if self.sink is None else round(self.sink * 100, 1)
        if self.holding and (op_seq != self.hold_seq or not self.alert):
            # 운용자가 새 명령을 주거나, 서 있는 동안 경고가 꺼지면 (덜 빠짐: 위험이 사라짐) 걷는다 (grace_s 동안 다시 멈추지 않음)
            self.holding = False
            self.grace_until = t + self.c["grace_s"]
            self.hold_events.append((round(t, 2), "go" if op_seq != self.hold_seq else "go_clear", cm))
        elif not self.holding and self.alert and t >= self.grace_until and not self._improving(t):
            self.holding, self.hold_seq = True, op_seq
            self.holds += 1
            self.hold_events.append((round(t, 2), "hold", cm))
        if self.holding:
            self.hold_s += dt
        return self.holding

    def _improving(self, t):
        """빠진 깊이가 trend_s 동안 trend_drop 넘게 줄었나 (구멍에서 나오는 중). 기록이 모자라면 False."""
        c = self.c
        old = [s for ts, s in self.sink_hist if ts <= t - c["trend_s"]]
        return bool(old) and self.sink is not None and old[-1] - self.sink > c["trend_drop"]

    def status(self):
        """상태 보고용: 빠진 깊이 (cm, 모르면 None), 경고, 멈춰 서 있나."""
        return {"sink_cm": None if self.sink is None else round(self.sink * 100, 1), "alert": self.alert,
                "holding": self.holding}

    def report(self, t):
        """별도 프로세스 두뇌 -> 관리 프로세스 짧은 보고 (SoilMirror가 받아 상태 보고·MOP를 다시 만든다)."""
        return {"t": float(t), "sink": None if self.sink is None else float(self.sink), "alert": self.alert, "holding": self.holding}

    def mop(self):
        return {"soil_sink_est_mean_m": round(self.sink_sum / self.sink_n, 4) if self.sink_n else None,
                "soil_sink_est_max_m": round(self.sink_max, 4) if self.sink_n else None,
                "soil_alerts": self.events, "soil_holds": self.holds, "soil_hold_s": round(self.hold_s, 2),
                "soil_hold_events": self.hold_events}


def event_lines(mon, printed):
    """터미널 알림: printed = [알린 경고 수, 알린 멈춤 수] (고쳐 둔다). 새 경고·멈춤 이벤트를 시각 순으로 한 줄씩."""
    out = []
    for t, k, cm in mon.events[printed[0]:]:
        depth = "" if cm is None else f" (발 {cm:.1f} cm 빠짐)"
        out.append((t, f"[t={t:6.2f}] 경고: 무른 흙{depth}" if k == "soft" else f"[t={t:6.2f}] 무른 흙 경고 해제{depth}"))
    for t, k, cm in mon.hold_events[printed[1]:]:
        out.append((t, f"[t={t:6.2f}] 무른 흙에서 멈춰 섬. 대응 (shoe on 등) 뒤 이동 명령으로 다시 출발" if k == "hold" else
                    f"[t={t:6.2f}] 다시 걷는다" + (" (경고가 풀림)" if k == "go_clear" else "")))
    printed[0], printed[1] = len(mon.events), len(mon.hold_events)
    return [s for _, s in sorted(out, key=lambda x: x[0])]


class SoilMirror:
    """관리 프로세스 쪽: 별도 프로세스 두뇌 (sim.rt_link shm·ros, sim.runner --controller-node)가 보낸 SoilMonitor.report()로
    상태 보고 (status)와 MOP (mop)를 다시 만든다. 경고·멈춤의 켜짐/꺼짐은 받은 상태가 바뀐 시각으로 기록한다
    (같은 프로세스 SoilMonitor의 기록과 시각이 한 보고 간격 안에서 같다). 침하 평균·최대는 받은 값으로 센다."""

    def __init__(self):
        self.sink, self.alert, self.holding, self.last_t = None, False, False, None
        self.events, self.hold_events = [], []
        self.sink_max, self.sink_sum, self.sink_n = 0.0, 0.0, 0
        self.holds, self.hold_s = 0, 0.0

    def update(self, r):
        """r: SoilMonitor.report() (같은 시각이나 더 이른 보고는 버린다)."""
        if r is None or (self.last_t is not None and r["t"] <= self.last_t):
            return
        t, sink = r["t"], r["sink"]
        cm = None if sink is None else round(sink * 100, 1)
        if self.holding and self.last_t is not None:
            self.hold_s += t - self.last_t
        if sink is not None:
            self.sink = sink
            self.sink_max = max(self.sink_max, sink)
            self.sink_sum += sink
            self.sink_n += 1
        if r["alert"] != self.alert:
            self.events.append((round(t, 2), "soft" if r["alert"] else "clear", cm))
        if r["holding"] != self.holding:
            if r["holding"]:
                self.holds += 1
            self.hold_events.append((round(t, 2), "hold" if r["holding"] else "go", cm))
        self.alert, self.holding, self.last_t = bool(r["alert"]), bool(r["holding"]), t

    def status(self):
        return {"sink_cm": None if self.sink is None else round(self.sink * 100, 1), "alert": self.alert,
                "holding": self.holding}

    def mop(self):
        return {"soil_sink_est_mean_m": round(self.sink_sum / self.sink_n, 4) if self.sink_n else None,
                "soil_sink_est_max_m": round(self.sink_max, 4) if self.sink_n else None,
                "soil_alerts": self.events, "soil_holds": self.holds, "soil_hold_s": round(self.hold_s, 2),
                "soil_hold_events": self.hold_events}

