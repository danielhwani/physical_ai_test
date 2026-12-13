"""무른 흙 알아채기 (알고리즘 쪽): 발이 흙 표면 아래로 얼마나 빠졌나를 재서, 깊으면 "무른 흙" 경고를 낸다 (운용자가 설피를 신긴다).

입력은 로봇이 아는 값뿐이다: 센서 좌표 점군 (측정), 장착 위치 (로봇 명세), IMU 자세, 다리 관절로 계산한 디딘 발 접촉점.
흙 종류나 실제 침하는 모른다. 높이 추정 (odom z)은 쓰지 않는다 (무른 흙에서 틀어지기 쉬워서).
  - 흙 표면: 최신 스캔에서 몸통 앞 [x0, x1] m, 좌우 ±half_width m 안 땅 점의 높이 (몸통 기준, 수평으로 돌린 좌표) 중앙값.
    점이 min_points개 넘고 높이 범위 (10~90 %)가 max_spread 안일 때만 쓴다 (요철, 자국, 턱에서는 재지 않는다).
  - 발바닥: 디딘 발 접촉점의 몸통 기준 높이 평균 (다리 기구학, 추정기의 rel_z).
  - 빠진 깊이 = 흙 표면 - 발바닥 - offset. offset: 단단한 땅에서 잰 치우침 (접촉점이 LiDAR 땅보다 10 mm 낮다).
  - window 초 동안의 값 중앙값이 on을 넘으면 경고 켜짐, off 아래로 내려가면 꺼짐 (켜고 끄는 기준을 달리해 깜빡이지 않게).
걸을 때 앞쪽 땅은 아직 안 밟은 흙이고 발은 이미 빠진 흙이라 그 차가 침하다. 서 있을 때도 같다.
MuJoCo, 시뮬레이터를 import하지 않는다.
"""
from collections import deque

import numpy as np

DEFAULTS = {"x0": 0.35, "x1": 0.8, "half_width": 0.25, "min_points": 15, "max_spread": 0.025, "offset": 0.010,
            "window": 2.0, "on": 0.03, "off": 0.02, "scan_age": 0.15}


class SoilMonitor:
    def __init__(self, cfg, R_mount, p_mount):
        c = dict(DEFAULTS, **(cfg if isinstance(cfg, dict) else {}))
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

    def update(self, t, contact_rel_z):
        """제어 주기마다. contact_rel_z: 디딘 발의 접촉점 높이 (몸통 기준, 월드 방향) {발: 값}. 반환: 경고 중이면 True."""
        c = self.c
        if self.ground is not None and t - self.ground[0] <= c["scan_age"] and len(contact_rel_z) >= 2:
            sink = self.ground[1] - float(np.mean(list(contact_rel_z.values()))) - c["offset"]
            self.samples.append((t, sink))
        while self.samples and self.samples[0][0] < t - c["window"]:
            self.samples.popleft()
        if len(self.samples) >= 5:
            self.sink = float(np.median([s for _, s in self.samples]))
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

    def status(self):
        """상태 보고용: 빠진 깊이 (cm, 모르면 None), 경고."""
        return {"sink_cm": None if self.sink is None else round(self.sink * 100, 1), "alert": self.alert}

    def mop(self):
        return {"soil_sink_est_mean_m": round(self.sink_sum / self.sink_n, 4) if self.sink_n else None,
                "soil_sink_est_max_m": round(self.sink_max, 4) if self.sink_n else None,
                "soil_alerts": self.events}
