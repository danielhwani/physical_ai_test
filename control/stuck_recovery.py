"""멈춤 복구: 앞으로 가라는데 못 나가면 살짝 물러섰다가 방향을 조금 틀어 다시 간다 (README "멈춤 복구").

    perception:
      stuck_recovery:            # 선택 기능, 기본 끔. {}면 아래 기본값으로 켠다 (시험대에서 효과가 없어 기본으로 켜지 않는다)
        window: 2.0              # 이 시간 (s) 동안
        min_ratio: 0.5           #   명령대로 갔을 거리의 이 비율도 못 나가면 버둥댐 (멈춤)
        back_speed: 0.15         # 뒷걸음 속도 (m/s)
        back_time: 0.7           # 뒷걸음 시간 (s)
        turn_deg: 15.0           # 다시 갈 때 방위를 이만큼 튼다 (시도마다 왼쪽, 오른쪽 번갈아)
        clear_dist: 0.4          # 멈춘 자리보다 이만큼 더 나가면 극복: 원래 방위로 돌아온다
        max_tries: 3             # 이만큼 해도 안 되면 포기 (제자리걸음, 명령이 바뀔 때까지)

로봇이 아는 값만 쓴다: 운용자 명령 (가속 제한 거친 값), 주행거리 위치 (odom), 추정 방위.
멈춤 판단: 자국 안에서 발이 미끄러지면 다리 주행거리는 실제로 제자리여도 "나아간다"고 계산한다 (실제 0.14 m에 추정 0.55 m).
그래도 명령만큼은 못 따라가서, 2초 동안 명령대로 갔을 거리의 절반도 못 간다. 자국 건너기 시험대에서 건넌 실행은 이 비율이
거의 늘 0.78 이상, 실패한 실행 13번 중 12번은 0.37 아래로 떨어졌다 (README "멈춤 복구").
반환: (전진 명령 vx, 방위 치우침 rad). 트롯은 vx를 명령 대신 쓰고, 치우침을 목표 방위에 더한다 (방위 유지가 천천히 돌린다).
"""
from collections import deque

import numpy as np

DEFAULTS = {"window": 2.0, "min_ratio": 0.5, "back_speed": 0.15, "back_time": 0.7, "turn_deg": 15.0,
            "clear_dist": 0.4, "max_tries": 3}
FORWARD = 0.05          # 이보다 빠른 전진 명령일 때만 본다 (차 감시로 서 있거나 운용자가 세우면 끔)
ACCEL = 0.5             # 바꾼 전진 명령의 가속 제한 (m/s^2, 보행 시계와 같음)


class StuckRecovery:
    def __init__(self, cfg=None):
        c = dict(DEFAULTS, **(cfg if isinstance(cfg, dict) else {}))
        self.window, self.min_ratio = float(c["window"]), float(c["min_ratio"])
        self.back_speed, self.back_time = float(c["back_speed"]), float(c["back_time"])
        self.turn = np.radians(float(c["turn_deg"]))
        self.clear_dist, self.max_tries = float(c["clear_dist"]), int(c["max_tries"])
        self.events = []        # (시각, "stuck" | "cleared" | "gave_up", x, y)  odom 좌표
        self.stucks = self.cleared = self.gave_up = 0
        self.reset()

    def reset(self):
        self.t = 0.0
        self.state = "walk"     # walk | back | retry | gave_up
        self.hist = deque()
        self.tries = 0
        self.offset = 0.0
        self.timer = 0.0
        self.p_stuck = self.fwd_stuck = None
        self.vx = None          # 바꾼 전진 명령 (가속 제한), None이면 운용자 명령 그대로
        self.out = 0.0          # 지난 주기에 내보낸 전진 명령
        self.want = 0.0         # 내보낸 전진 명령대로 갔을 거리의 누적 (m)

    def _log(self, kind, xy):
        self.events.append((round(self.t, 2), kind, round(float(xy[0]), 2), round(float(xy[1]), 2)))

    def _no_progress(self, xy, yaw):
        """window 동안 앞 (지금 방위)으로 나간 거리 < min_ratio x 명령대로 갔을 거리. 버둥대면 옆뒤로 흔들리므로 앞 방향 성분만 본다."""
        self.hist.append((self.t, xy.copy(), self.want))
        while self.hist and self.hist[0][0] < self.t - self.window:
            self.hist.popleft()
        t0, p0, w0 = self.hist[0]
        fwd = np.array([np.cos(yaw), np.sin(yaw)])
        want = self.want - w0
        return self.t - t0 >= self.window - 1e-6 and want > 0.1 and float(np.dot(xy - p0, fwd)) < self.min_ratio * want

    def _start_back(self, xy, yaw):
        if self.state == "walk":                     # 처음 멈춘 자리와 방향 (극복 판단 기준)
            self.p_stuck, self.fwd_stuck = xy.copy(), np.array([np.cos(yaw), np.sin(yaw)])
            self.stucks += 1
        self.tries += 1
        self._log("stuck", xy)
        if self.tries > self.max_tries:
            self.state, self.offset = "gave_up", 0.0
            self.gave_up += 1
            self._log("gave_up", xy)
        else:
            self.state, self.timer = "back", 0.0
        self.hist.clear()

    def update(self, dt, cmd_vx, xy, yaw):
        """한 제어 주기. cmd_vx: 운용자 전진 명령 (가속 제한 후). xy: odom 위치. yaw: 추정 방위. -> (vx, 방위 치우침)."""
        self.want += max(self.out, 0.0) * dt          # 지난 주기 명령대로 갔을 거리
        vx, off = self._step(dt, cmd_vx, xy, yaw)
        self.out = vx
        return vx, off

    def _step(self, dt, cmd_vx, xy, yaw):
        self.t += dt
        xy = np.asarray(xy, float)[:2]
        if cmd_vx <= FORWARD:                        # 서 있으라는 명령: 처음부터 (포기도 풀린다)
            if self.state != "walk" or self.hist:
                self.state, self.offset, self.tries = "walk", 0.0, 0
                self.hist.clear()
                self.p_stuck = None
            self.vx = None
            return cmd_vx, 0.0
        want = cmd_vx
        if self.state == "walk":
            if self._no_progress(xy, yaw):
                self._start_back(xy, yaw)
        elif self.state == "retry":
            if float(np.dot(xy - self.p_stuck, self.fwd_stuck)) > self.clear_dist:     # 극복: 원래 방위로
                self.state, self.offset, self.tries = "walk", 0.0, 0
                self.cleared += 1
                self._log("cleared", xy)
                self.hist.clear()
            elif self._no_progress(xy, yaw):
                self._start_back(xy, yaw)
        if self.state == "back":
            want = -self.back_speed
            self.timer += dt
            if self.timer >= self.back_time:         # 다시 간다: 시도마다 왼쪽, 오른쪽 번갈아 튼다
                self.state = "retry"
                self.offset = self.turn * (1.0 if self.tries % 2 else -1.0)
        elif self.state == "gave_up":
            want = 0.0
        if self.vx is None:
            self.vx = cmd_vx
        a = ACCEL * dt
        self.vx += float(np.clip(want - self.vx, -a, a))
        if self.state == "walk" and abs(self.vx - cmd_vx) < 1e-9:
            self.vx = None
            return cmd_vx, self.offset
        return self.vx, self.offset

    def mop(self):
        return {"stuck_count": self.stucks, "stuck_cleared": self.cleared, "stuck_gave_up": self.gave_up,
                "stuck_events": self.events}
