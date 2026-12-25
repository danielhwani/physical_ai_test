"""절벽 감시 (알고리즘 쪽): LiDAR로 앞에 땅이 끊기거나 크게 내려가는 곳 (절벽, 땅 끝)이 보이면 경고하고 앞으로 가지 않는다.

입력은 로봇이 아는 값뿐이다: 센서 좌표 점군 (측정), 장착 위치 (로봇 명세), IMU 자세. 지형 참값은 모른다.
  - 점을 몸통 기준 수평 좌표 (요는 뺌)로 바꾸고, 앞쪽 통로 (|y| < half_width, x > x_near)만 본다.
  - 기준 땅: 바로 앞 [x_near, x_ref] 점 높이 중앙값 (이 구역에 점이 없으면 이미 절벽 끝: 거리 x_near).
  - 낭떠러지: 그보다 먼 점 중 기준 땅보다 drop만큼 낮은 점이 있으면 그 가장 가까운 x.
  - 땅 끊김: 광선이 아무것도 안 맞으면 점이 없다 (sensors/lidar.py). 평지라면 통로로 약 2 m까지 땅 점이 찍히는데
    (그보다 먼 곳은 LiDAR 줄 간격이 성김), 기준 땅 높이의 점이 닿는 가장 먼 x (reach)가 reach_min보다 짧고 그 너머에 아무 점도
    없으면 거기서 땅이 끊긴 것. 앞에 벽·차가 있으면 그쪽에서 점이 돌아오므로 끊김으로 보지 않는다.
  - 절벽 거리가 warn보다 가까우면 경고, stop보다 가까우면 앞으로 가지 않는다 (뒤로 가기·돌기는 허용해 돌려 나올 수 있게).
    켤 때는 on_scans번 연속 스캔, 끌 때는 off_scans번 연속 스캔 (몸이 숙여져 잠깐 짧게 보이는 것을 거른다).
    끄는 거리는 release만큼 더 멀다 (경고 1.5 m, 멈춤 1.1 m: 경계에서 켜졌다 꺼졌다 하지 않게).
MuJoCo, 시뮬레이터를 import하지 않는다.

    perception:
      cliff_guard: {}            # 켜기 (선택). 값: warn 1.3, stop 1.0, drop 0.2, half_width 0.3, reach_min 1.5 (m)
"""
import numpy as np

DEFAULTS = {"half_width": 0.3, "x_near": 0.35, "x_ref": 0.6, "drop": 0.2, "ground_band": 0.1, "reach_min": 1.5,
            "warn": 1.3, "stop": 1.0, "release": 0.2, "on_scans": 2, "off_scans": 3, "min_ref_points": 10}


def event_text(ev):
    """(시각, warn / stop / clear, 거리, 종류) -> 터미널 한 줄."""
    t, k, d, kind = ev
    what = "낭떠러지" if kind == "drop" else "땅 끝"
    dist = "" if d is None else f" {d:.2f} m"
    if k == "warn":
        return f"[t={t:6.2f}] 경고: 앞{dist}에 절벽 ({what})"
    if k == "stop":
        return f"[t={t:6.2f}] 경고: 절벽 ({what}) 앞{dist}에서 멈춤. 앞으로는 못 간다 (뒤로 가거나 돌기)"
    if k == "guard_off":
        return f"[t={t:6.2f}] 주의: 절벽 감시를 껐다 (운용자). 절벽 앞에서도 멈추지 않는다"
    if k == "guard_on":
        return f"[t={t:6.2f}] 절벽 감시를 다시 켰다"
    return f"[t={t:6.2f}] 절벽 경고 해제"


class CliffGuard:
    def __init__(self, cfg, R_mount, p_mount):
        c = dict(DEFAULTS, **(cfg if isinstance(cfg, dict) else {}))
        self.c = {k: float(v) for k, v in c.items()}
        self.R_mount, self.p_mount = R_mount, p_mount
        self.enabled = True            # 운용자가 끌 수 있다 (콘솔 cliff off, 이벤트 set_cliff_guard). 꺼도 거리는 계속 잰다
        self.reset()

    def reset(self):
        self.dist = None               # 마지막 스캔에서 본 절벽 거리 (m, 몸통 앞). 없으면 None
        self.kind = None               # "drop" (낭떠러지) | "edge" (땅 끊김)
        self.warn = self.block = False
        self._on = self._off = 0       # 연속 스캔 수 (켜기 / 끄기)
        self._block_on = self._block_off = 0
        self.events = []               # (시각, "warn" | "stop" | "clear", 거리 m, 종류)
        self.blocked_s = 0.0
        self.closest = None            # 가장 가까이 본 절벽 거리
        self.off_s = 0.0               # 꺼 둔 시간

    def measure(self, points, R_base):
        """센서 좌표 점군 (N, 3) + 추정 자세 -> (절벽 거리 m 또는 None, 종류)."""
        c = self.c
        pts = np.asarray(points, dtype=float)
        body = pts @ self.R_mount.T + self.p_mount
        yaw = np.arctan2(R_base[1, 0], R_base[0, 0])
        cy, sy = np.cos(-yaw), np.sin(-yaw)
        lv = body @ (np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]]) @ R_base).T
        sel = lv[(np.abs(lv[:, 1]) < c["half_width"]) & (lv[:, 0] > c["x_near"])]
        near = sel[sel[:, 0] < c["x_ref"]]
        if len(near) < c["min_ref_points"]:                         # 바로 앞에 땅이 없다: 이미 끝에 서 있다
            return c["x_near"], "edge"
        ref = float(np.median(near[:, 2]))
        far = sel[sel[:, 0] >= c["x_ref"]]
        out = []
        low = far[far[:, 2] < ref - c["drop"]]
        if len(low):
            out.append((float(low[:, 0].min()), "drop"))
        ground = sel[np.abs(sel[:, 2] - ref) < c["ground_band"]]
        reach = float(ground[:, 0].max()) if len(ground) else c["x_ref"]
        beyond = far[(far[:, 0] > reach + 0.05) & (far[:, 2] >= ref - c["drop"])]   # 그 너머에 돌아온 점 (벽, 차, 오르막)
        if reach < c["reach_min"] and len(beyond) == 0:
            out.append((reach, "edge"))
        return min(out) if out else (None, None)

    def set_enabled(self, on, t):
        """운용자가 절벽 감시를 켜고 끈다. 끄면 경고·멈춤을 풀고 앞으로 가는 명령을 그대로 따른다 (떨어질 수 있다)."""
        on = bool(on)
        if on == self.enabled:
            return
        self.enabled = on
        self.events.append((round(t, 2), "guard_on" if on else "guard_off", None if self.dist is None else round(self.dist, 2), self.kind))
        self.warn = self.block = False
        self._on = self._off = self._block_on = self._block_off = 0

    def add_scan(self, ts, points, R_base):
        """스캔마다: 절벽 거리를 재고 경고·멈춤 상태를 정한다 (켤 때 on_scans, 끌 때 off_scans 연속)."""
        c = self.c
        d, kind = self.measure(points, R_base)
        self.dist, self.kind = d, kind
        if not self.enabled:           # 꺼 둠: 거리만 잰다 (화면에 보여 준다)
            return
        if d is not None:
            self.closest = d if self.closest is None else min(self.closest, d)
        hw = c["release"] if self.warn else 0.0           # 끌 때는 release만큼 더 멀어져야 (경계에서 켜졌다 꺼졌다 하지 않게)
        hb = c["release"] / 2 if self.block else 0.0
        warn_now, block_now = d is not None and d < c["warn"] + hw, d is not None and d < c["stop"] + hb
        self._on, self._off = (self._on + 1, 0) if warn_now else (0, self._off + 1)
        self._block_on, self._block_off = (self._block_on + 1, 0) if block_now else (0, self._block_off + 1)
        cm = None if d is None else round(d, 2)
        if not self.warn and self._on >= c["on_scans"]:
            self.warn = True
            self.events.append((round(ts, 2), "warn", cm, kind))
        elif self.warn and self._off >= c["off_scans"]:
            self.warn = False
            self.events.append((round(ts, 2), "clear", cm, kind))
        if not self.block and self._block_on >= c["on_scans"]:
            self.block = True
            self.events.append((round(ts, 2), "stop", cm, kind))
        elif self.block and self._block_off >= c["off_scans"]:
            self.block = False

    def limit(self, vx, dt):
        """이번 제어 주기 전진 명령: 막혀 있으면 앞으로는 0 (뒤로는 그대로)."""
        if not self.enabled:
            self.off_s += dt
            return vx
        if self.block:
            self.blocked_s += dt
            return min(vx, 0.0)
        return vx

    def status(self):
        return {"dist": None if self.dist is None else round(self.dist, 2), "kind": self.kind, "warn": self.warn,
                "stop": self.block, "enabled": self.enabled}

    def report(self, t):
        """별도 프로세스 두뇌 -> 관리 프로세스 짧은 보고."""
        return {"t": float(t), "dist": self.dist, "kind": self.kind, "warn": self.warn, "stop": self.block, "enabled": self.enabled}

    def mop(self):
        return {"cliff_events": self.events, "cliff_closest_m": None if self.closest is None else round(self.closest, 2),
                "cliff_blocked_s": round(self.blocked_s, 2), "cliff_guard_off_s": round(self.off_s, 2)}


class CliffMirror:
    """관리 프로세스 쪽: 별도 프로세스 두뇌가 보낸 CliffGuard.report()로 상태 보고와 MOP를 다시 만든다 (control/soil_monitor.py SoilMirror와 같은 생각)."""

    def __init__(self):
        self.dist, self.kind, self.warn, self.block, self.last_t = None, None, False, False, None
        self.events, self.closest, self.blocked_s, self.off_s, self.enabled = [], None, 0.0, 0.0, True

    def update(self, r):
        if r is None or (self.last_t is not None and r["t"] <= self.last_t):
            return
        t, d = r["t"], r["dist"]
        if self.block and self.last_t is not None:
            self.blocked_s += t - self.last_t
        if not self.enabled and self.last_t is not None:
            self.off_s += t - self.last_t
        cm = None if d is None else round(d, 2)
        en = bool(r.get("enabled", True))
        if en != self.enabled:
            self.events.append((round(t, 2), "guard_on" if en else "guard_off", cm, r["kind"]))
            self.enabled = en
        if en and d is not None:
            self.closest = d if self.closest is None else min(self.closest, d)
        if r["warn"] != self.warn and (r["warn"] or en):
            self.events.append((round(t, 2), "warn" if r["warn"] else "clear", cm, r["kind"]))
        if r["stop"] and not self.block:
            self.events.append((round(t, 2), "stop", cm, r["kind"]))
        self.dist, self.kind, self.warn, self.block, self.last_t = d, r["kind"], bool(r["warn"]), bool(r["stop"]), t

    def status(self):
        return {"dist": None if self.dist is None else round(self.dist, 2), "kind": self.kind, "warn": self.warn, "stop": self.block,
                "enabled": self.enabled}

    def mop(self):
        return {"cliff_events": self.events, "cliff_closest_m": None if self.closest is None else round(self.closest, 2),
                "cliff_blocked_s": round(self.blocked_s, 2), "cliff_guard_off_s": round(self.off_s, 2)}

